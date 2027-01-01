import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.radar_interface import TSS3_DIST_INVALID, TSS3_GEOMETRY_MSGS, TSS3_SLOTS, RadarInterface
from opendbc.car.toyota.tss3 import SIGNER_MAX_PENDING, SIGNER_TIMEOUT_NS, TSS3_AUX_BUS, TSS3_CHASSIS_BUS, TSS3_SOURCE_BUS, \
                                    SignerTransport
from opendbc.car.toyota.values import CAR, DBC, ToyotaFlags, FW_QUERY_CONFIG, \
                                      PLATFORM_CODE_ECUS, FUZZY_EXCLUDED_PLATFORMS, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu


def check_fw_version(fw_version: bytes) -> bool:
  # TODO: just use the FW patterns, need to support all chunks
  return b'?' not in fw_version and b'!' not in fw_version


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


TSS3_PLATFORMS = sorted(cars_with(ToyotaFlags.TSS3))
TSS3_PT_DBC = "toyota_tss3_pt_generated"
TSS3_RADAR_DBC = "toyota_tss3_radar_generated"
MS = 1_000_000

TSS3_EPS_STATUS = bytes.fromhex("000000ffc400201b00ffc0ff9e00003f22000000ff9e007000000000b96152f6")
TSS3_STOCK_08A = bytes.fromhex("0000000880002d47fe462afe467fff007fffff35c000100064003c005db7797f")
SIGNER_ARM, SIGNER_RELEASE = bytes.fromhex("07c9a80100000000"), bytes.fromhex("07c9a80000000000")
SIGNER_TRAILER = {"MSG_CNT_LOWER": 1, "RESET_FLAG": 2, "AUTHENTICATOR": 0x1234567}


def signer_state(responses=(), stock=None, can_valid=True, request_rejected=False, control_request_rejected=False):
  return SimpleNamespace(out=SimpleNamespace(canValid=can_valid), tss3_signer_responses=list(responses),
                         tss3_stock_control_request=stock, tss3_signer_request_rejected=request_rejected,
                         tss3_control_request_rejected=control_request_rejected)


def signer_response(seq, status=0):
  return {"SERVICE_ID": 0xC9, "SIGNER_SEQUENCE": seq, "STATUS": status, "SIGNER_SEQUENCE_INVERTED": seq ^ 0xFF, **SIGNER_TRAILER}


def signer_requests(sends):
  return [(dat, bus) for addr, dat, bus in sends if addr == 0x777 and dat[0] >= 0x80]


def published_requests(sends):
  return [dat for addr, dat, _ in sends if addr == 0x08A]


class TestToyotaInterfaces(unittest.TestCase):
  def test_car_flags(self):
    # Angle and radar-ACC cars are always TSS2 cars
    assert not (cars_with(ToyotaFlags.ANGLE_CONTROL | ToyotaFlags.RADAR_ACC) - cars_with(ToyotaFlags.TSS2))

  def test_lta_platforms(self):
    # At this time, only RAV4 2023 is expected to use LTA/angle control
    assert cars_with(ToyotaFlags.ANGLE_CONTROL) == {CAR.TOYOTA_RAV4_TSS2_2023}

  def test_tss2_dbc(self):
    # We make some assumptions about TSS2 platforms,
    # like looking up certain signals only in this DBC
    for car_model in CAR:
      if car_model.config.flags & ToyotaFlags.TSS2 and not (car_model.config.flags & ToyotaFlags.SECOC):
        assert DBC[car_model][Bus.pt] == "toyota_nodsu_pt_generated"

  def test_tss3_dbc(self):
    # TSS3 has its own CarState, CarController, and radar paths, which only read the TSS3 DBCs
    for car_model in TSS3_PLATFORMS:
      with self.subTest(car_model=car_model.value):
        assert DBC[car_model] == {Bus.pt: TSS3_PT_DBC, Bus.radar: TSS3_RADAR_DBC}
        assert not car_model.config.flags & (ToyotaFlags.TSS2 | ToyotaFlags.SECOC | ToyotaFlags.NO_DSU)

  def test_checksum_truncated_frame(self):
    # a frame ending before the bytes the CHECKSUM covers must be rejected, not raise
    parser = CANParser(TSS3_PT_DBC, [("EPS_STATUS", float("nan"))], TSS3_CHASSIS_BUS)
    self.assertEqual(parser.update([(0, [(0x030, TSS3_EPS_STATUS[:6], TSS3_CHASSIS_BUS)])]), set())
    self.assertEqual(parser.update([(0, [(0x030, TSS3_EPS_STATUS, TSS3_CHASSIS_BUS)])]), {0x030})

  def test_essential_ecus(self):
    # Asserts standard ECUs exist for each platform
    common_ecus = {Ecu.fwdRadar, Ecu.fwdCamera}
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        present_ecus = {ecu[0] for ecu in ecus}
        missing_ecus = common_ecus - present_ecus
        assert len(missing_ecus) == 0

        # Some exceptions for other common ECUs
        if car_model not in (CAR.TOYOTA_ALPHARD_TSS2,):
          assert Ecu.abs in present_ecus

        if car_model not in (CAR.TOYOTA_MIRAI,):
          assert Ecu.engine in present_ecus

        if car_model not in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH):
          assert Ecu.eps in present_ecus


class TestToyotaFingerprint(unittest.TestCase):
  def test_non_essential_ecus(self):
    # Ensures only the cars that have multiple engine ECUs are in the engine non-essential ECU list
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        engine_ecus = {ecu for ecu in ecus if ecu[0] == Ecu.engine}
        assert (len(engine_ecus) > 1) == (car_model in FW_QUERY_CONFIG.non_essential_ecus[Ecu.engine]), \
          f"Car model unexpectedly {'not ' if len(engine_ecus) > 1 else ''}in non-essential list"

  def test_valid_fw_versions(self):
    # Asserts all FW versions are valid
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for fws in ecus.values():
          for fw in fws:
            assert check_fw_version(fw), fw

  # Tests for part numbers, platform codes, and sub-versions which Toyota will use to fuzzy
  # fingerprint in the absence of full FW matches:
  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_code_ecus_available(self):
    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu == Ecu.eps and car_model in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH,):
            continue
          if platform_code_ecu == Ecu.abs and car_model in (CAR.TOYOTA_ALPHARD_TSS2,):
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU sub-versions

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = dict()
          for fw in fws:
            result = get_platform_codes([fw])
            # Check only one platform code and sub-version
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            assert 1 == len(list(result.values())[0]), f"Unable to parse FW: {fw}"
            codes |= result

          # Toyota places the ECU part number in their FW versions, assert all parsable
          # Note that there is only one unique part number per ECU across the fleet, so this
          # is not important for identification, just a sanity check.
          assert all(code.count(b"-") > 1 for code in codes), f"FW does not have part number: {fw} {codes}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"F152607171\x00\x00\x00\x00\x00\x00",
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607180\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40", b"71", b"80"}}

    results = get_platform_codes([
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G3304000\x00\x00\x00\x00",
    ])
    assert results == {b"8646F-41-04": {b"100"}}

    # Short version has no part number
    results = get_platform_codes([
      b"\x0235870000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
      b"\x0235883000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"58-70": {b"000"}, b"58-83": {b"000"}}

    results = get_platform_codes([
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x0235879000\x00\x00\x00\x00\x00\x00\x00\x00A4701000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40"}, b"8646F-41-04": {b"100"}, b"58-79": {b"000"}}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        # If a platform has multiple matches, add it and its matches
        platforms_with_shared_codes |= {str(platform), *matches}

    assert platforms_with_shared_codes == FUZZY_EXCLUDED_PLATFORMS, (len(platforms_with_shared_codes), len(FW_VERSIONS))


class TestToyotaTSS3SignerTransport(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(TSS3_PT_DBC)
    self.signer = SignerTransport(self.packer, stock_longitudinal=False)
    self.t = 1_000 * MS

  def step(self, CS=None, enabled=True, angle=1.0, accel=0.5):
    CS = CS or signer_state()
    sends = self.signer.receive(CS, enabled, self.t)
    sends += self.signer.send(CS, enabled, True, angle, True, accel, 70.0, self.t)
    self.t += 10 * MS
    return sends

  def test_probe_health_timeout_and_recovery(self):
    CS = signer_state()
    self.assertFalse(self.signer.available)
    self.signer.probe(CS, 1.0, self.t)
    self.signer.receive(signer_state([signer_response(1)]), False, self.t + 20 * MS)
    self.assertTrue(self.signer.available)

    self.t += 1_000 * MS
    self.assertTrue(signer_requests(self.signer.probe(CS, 1.0, self.t)))
    self.signer.receive(CS, False, self.t + SIGNER_TIMEOUT_NS + 1)
    self.assertFalse(self.signer.available)
    self.signer.receive(signer_state([signer_response(2)]), False, self.t + SIGNER_TIMEOUT_NS + 2)
    self.assertFalse(self.signer.available)

    self.t += 1_000 * MS
    self.signer.probe(CS, 1.0, self.t)
    self.signer.receive(signer_state([signer_response(3)]), False, self.t + 20 * MS)
    self.assertTrue(self.signer.available)

  def test_probe_result_is_not_published_on_engagement(self):
    self.signer.probe(signer_state(), 1.0, self.t)
    self.signer.receive(signer_state([signer_response(1)]), False, self.t + 20 * MS)
    self.t += 1_000 * MS
    self.signer.probe(signer_state(), 1.0, self.t)
    self.t += 20 * MS
    sends = self.step(signer_state([signer_response(2)]))
    self.assertEqual(published_requests(sends), [])
    self.assertFalse(self.signer.active)
    sends = self.step(signer_state([signer_response(3)]))
    self.assertEqual(len(published_requests(sends)), 1)
    self.assertTrue(self.signer.available)

  def test_request_fragments_and_signed_publication(self):
    sends = self.step()
    fragments = signer_requests(sends)
    self.assertEqual([dat[0] for dat, _ in fragments], [0x81, 0x90, 0xA1, 0xB0])
    self.assertTrue(all(bus == TSS3_CHASSIS_BUS for _, bus in fragments))
    application = b"".join(dat[1:] for dat, _ in fragments)

    sends = self.step(signer_state([signer_response(1)]))
    self.assertEqual(sends[0], (0x777, SIGNER_ARM, TSS3_AUX_BUS))
    frame = published_requests(sends)[0]
    self.assertEqual(frame[:28], application)
    parser = CANParser(TSS3_PT_DBC, [("CONTROL_REQUEST", float("nan"))], TSS3_CHASSIS_BUS)
    parser.update([(0, [(0x08A, frame, TSS3_CHASSIS_BUS)])])
    self.assertEqual({s: parser.vl["CONTROL_REQUEST"][s] for s in SIGNER_TRAILER}, SIGNER_TRAILER)
    self.assertEqual(parser.vl["CONTROL_REQUEST"]["LATERAL_REQUEST_ID"], 11)
    self.assertAlmostEqual(parser.vl["CONTROL_REQUEST"]["LONGITUDINAL_REQUEST_ACCEL_UPPER"], 0.5)

  def test_stock_longitudinal_only_replaces_lateral_fields_and_sequence(self):
    stock_frame = TSS3_STOCK_08A
    parser = CANParser(TSS3_PT_DBC, [("CONTROL_REQUEST", float("nan"))], TSS3_SOURCE_BUS)
    parser.update([(0, [(0x08A, stock_frame, TSS3_SOURCE_BUS)])])
    self.signer = SignerTransport(self.packer, stock_longitudinal=True)
    stock = signer_state(stock=dict(parser.vl["CONTROL_REQUEST"]))
    application = b"".join(dat[1:] for dat, _ in signer_requests(self.step(stock)))
    for i, (ours, theirs) in enumerate(zip(application, stock_frame[:28], strict=True)):
      mask = {18: 0, 19: 0, 24: 0, 25: 0, 21: 0xC0, 26: 0xC0}.get(i, 0xFF)  # as panda checks it
      self.assertEqual(ours & mask, theirs & mask, i)

  def test_pipeline_publishes_in_order_at_100hz(self):
    for _ in range(SIGNER_MAX_PENDING + 2):
      self.step()
    self.assertEqual(len(self.signer.pending), SIGNER_MAX_PENDING)

    sequences = []
    for seq in range(1, 9):
      frames = published_requests(self.step(signer_state([signer_response(seq)])))
      self.assertEqual(len(frames), 1)
      sequences.append(frames[0][26] & 0x3F)
    self.assertEqual(sequences, list(range(8)))

  def test_lost_response_drops_earlier_requests_and_keeps_request_timing(self):
    self.step()
    self.step()
    # response for the second request, the first was lost
    self.assertEqual(published_requests(self.step(signer_state([signer_response(2)])))[0][26] & 0x3F, 1)
    self.assertNotIn(1, self.signer.pending)

    self.step(signer_state([signer_response(3)]))
    # request 4 was lost, request 5 is two steps after the last published and waits 20 ms
    self.assertEqual(published_requests(self.step(signer_state([signer_response(5)]))), [])

  def test_signer_error_and_invalid_responses_are_skipped(self):
    self.step()
    bad = dict(signer_response(1), SIGNER_SEQUENCE_INVERTED=0)
    self.assertEqual(published_requests(self.step(signer_state([bad, signer_response(99)]))), [])
    assert 1 in self.signer.pending
    self.step(signer_state([signer_response(1, status=5)]))
    self.assertNotIn(1, self.signer.pending)

  def test_release_on_disable_invalid_can_and_timeout(self):
    for release in ({"enabled": False}, {"CS": signer_state(can_valid=False)}):
      with self.subTest(**{k: str(v) for k, v in release.items()}):
        self.setUp()
        self.step()
        self.step(signer_state([signer_response(1)]))
        sends = self.step(**release)
        assert (0x777, SIGNER_RELEASE, TSS3_AUX_BUS) in sends
        self.assertEqual((self.signer.active, len(self.signer.pending)), (False, 0))

    self.setUp()
    self.step()
    self.step(signer_state([signer_response(1)]))
    self.assertTrue(self.signer.available)
    for _ in range(SIGNER_TIMEOUT_NS // (10 * MS) + 1):
      sends = self.step()
    assert (0x777, SIGNER_RELEASE, TSS3_AUX_BUS) in sends
    self.assertFalse(self.signer.available)

  def test_rejected_publication_releases_and_rearms(self):
    self.step()
    self.step()
    self.step(signer_state([signer_response(1)]))
    sends = self.step(signer_state([signer_response(2)], control_request_rejected=True))
    self.assertEqual([dat for addr, dat, _ in sends if addr == 0x777 and dat[0] == 0x07], [SIGNER_RELEASE])
    self.step()
    assert (0x777, SIGNER_ARM, TSS3_AUX_BUS) in self.step(signer_state([signer_response(4)]))

  def test_angle_reference_reset(self):
    self.assertTrue(self.signer.angle_reference_reset(self.t))
    self.step()
    self.assertFalse(self.signer.angle_reference_reset(self.t))
    self.step(signer_state(request_rejected=True))
    self.assertTrue(self.signer.angle_reference_reset(self.t))
    self.assertFalse(self.signer.angle_reference_reset(self.t))
    self.assertTrue(self.signer.angle_reference_reset(self.t + 200 * MS))


class TestToyotaTSS3RadarInterface(unittest.TestCase):
  BUS = 1
  EMPTY = {'dist': TSS3_DIST_INVALID, 'lat': 0, 'vrel': 0, 'state': 0, 'new': 0, 'ended': 0}
  TRACK = {'dist': 20, 'lat': 1, 'vrel': -1, 'state': 2}

  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.TOYOTA_CAMRY_TSS3)
    CP.radarUnavailable = False
    self.ri = RadarInterface(CP)
    self.packer = CANPacker(TSS3_RADAR_DBC)
    self.t = 1_000 * MS

  def _bank_msg(self, kind, bank, objects=None):
    vals = {}
    for slot in range(TSS3_SLOTS):
      obj = self.EMPTY | (objects or {}).get(bank * TSS3_SLOTS + slot, {})
      if kind == 'OBJECT_GEOMETRY':
        vals |= {f'DIST_{slot}': obj['dist'], f'LAT_{slot}': obj['lat']}
      else:
        vals |= {f'VREL_{slot}': obj['vrel'], f'TRACK_STATE_{slot}': obj['state'],
                 f'NEW_TRACK_{slot}': obj['new'], f'TRACK_ENDED_{slot}': obj['ended']}
    return self.packer.make_can_msg(f'{kind}_{bank}', self.BUS, vals)

  def cycle(self, objects=None):
    return [self._bank_msg(kind, bank, objects)
            for bank in range(len(TSS3_GEOMETRY_MSGS)) for kind in ('OBJECT_GEOMETRY', 'OBJECT_MOTION')]

  def send(self, msgs):
    rr = self.ri.update([(self.t, list(msgs))])
    self.t += 50 * MS
    return rr

  def track_ids(self, objects=None):
    return [pt.trackId for pt in self.send(self.cycle(objects)).points]

  def test_track_lifecycle_and_missed_frames(self):
    first = self.track_ids({0: self.TRACK | {'new': 1}})
    self.assertEqual(self.track_ids({0: self.TRACK}), first)
    replaced = self.track_ids({0: self.TRACK | {'new': 1, 'ended': 1}})
    self.assertNotEqual(replaced, first)
    self.assertEqual(self.track_ids({0: self.TRACK | {'ended': 1}}), [])

    # a missed geometry frame keeps existing state unless a lifecycle flag invalidates it
    first = self.track_ids({0: self.TRACK | {'new': 1}})
    rr = self.send(self.cycle({0: self.TRACK | {'vrel': -5}})[1:])
    self.assertEqual([(p.trackId, p.dRel, p.vRel) for p in rr.points], [(first[0], 20, -1)])
    rr = self.send(self.cycle({0: self.TRACK | {'ended': 1}})[1:])
    self.assertEqual(len(rr.points), 0)
    self.assertNotEqual(self.track_ids({0: self.TRACK}), first)

  def test_batched_track_lifecycle(self):
    for event in ({'new': 1, 'ended': 1}, {'ended': 1}):
      for same_packet in (False, True):
        with self.subTest(event=event, same_packet=same_packet):
          first, = self.track_ids({0: self.TRACK | {'new': 1}})
          transition = self.cycle({0: self.TRACK | event | {'dist': 45}})
          following = self.cycle({0: self.TRACK | {'dist': 44}})
          packets = [(self.t, transition + following)] if same_packet else [(self.t, transition), (self.t + 50 * MS, following)]
          rr = self.ri.update(packets)
          self.t += 100 * MS
          self.assertFalse(rr.errors.canError)
          self.assertEqual([(p.trackId, p.dRel) for p in rr.points], [(first + 1, 44)])
