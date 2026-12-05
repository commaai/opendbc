import unittest

from opendbc.car import Bus
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.values import CAR, DBC, ToyotaFlags, FW_QUERY_CONFIG, PLATFORM_CODE_ECUS, \
                                                  FUZZY_EXCLUDED_PLATFORMS, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu


def check_fw_version(fw_version: bytes) -> bool:
  # TODO: just use the FW patterns, need to support all chunks
  return b'?' not in fw_version and b'!' not in fw_version


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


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


class TestToyotaLongitudinal(unittest.TestCase):
  """drives CarController.update() at 33 Hz with a fake PCM readback: ACCEL_NET = last command + offset"""
  def setUp(self):
    from opendbc.car.toyota.interface import CarInterface
    self.CI = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    assert self.CI.CP.openpilotLongitudinalControl
    self.t = 0

  def step(self, accel, stopping, v, standstill, pitch=0.0, offset=-0.5, acc_braking=True, readback=True, active=True):
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.vEgo, CS.out.standstill = v, standstill
    CS.pcm_accel_net = self.CI.CC.accel_hist[1] + offset if readback else None
    CS.pcm_acc_braking = acc_braking if readback else None
    CC = CarControl()
    CC.enabled = CC.longActive = active
    CC.actuators.accel = accel
    CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
    CC.orientationNED = [0.0, pitch, 0.0]
    for _ in range(3):  # ACC_CONTROL is computed every third frame
      actuators, _ = self.CI.apply(CC.as_reader(), self.t)
      self.t += 10_000_000
    return actuators.accel, self.CI.CC.permit_braking

  def hold(self, offset=-0.5, frames=30):
    for _ in range(frames):
      out = self.step(-2.0, True, 0.0, True, offset=offset)
    return out

  def test_standstill_hold(self):
    from opendbc.car.toyota.carcontroller import STANDSTILL_ACCEL
    assert self.hold() == (STANDSTILL_ACCEL, True)

  def test_hard_braking_passes_through_at_speed(self):
    for stopping in (True, False):
      accel, pb = self.step(-3.5, stopping, 3.0, False)
      assert abs(accel + 3.5) < 1e-5 and pb

  def test_stop_floor_near_zero_speed(self):
    from opendbc.car.toyota.carcontroller import STANDSTILL_ACCEL
    assert self.step(-3.5, True, 0.5, False)[0] == STANDSTILL_ACCEL

  def test_hold_without_go(self):
    self.hold()
    # out of the stopping gate but not asking to go, on an uphill: no grade feedforward at a standstill
    accel, pb = self.step(-0.2, False, 0.0, True, pitch=0.08)
    assert abs(accel + 0.2) < 1e-5 and pb

  def test_launch_releases_hold_brake(self):
    from opendbc.car.toyota.carcontroller import LAUNCH_MARGIN
    self.hold(offset=-0.6)
    # small request: no ramp, and enough to put ACCEL_NET above zero despite the frozen -0.6 offset
    accel, pb = self.step(0.2, False, 0.0, True, offset=-0.6)
    assert abs(accel - (LAUNCH_MARGIN + 0.6)) < 0.02 and pb
    # hold brake released while still stopped: keep a small positive command
    accel, _ = self.step(0.2, False, 0.0, True, offset=0.0, acc_braking=False)
    assert abs(accel - max(0.2, LAUNCH_MARGIN)) < 1e-6
    # moving: the plain request
    for _ in range(3):
      accel, _ = self.step(0.2, False, 0.1, False, offset=0.0, acc_braking=False)
    assert abs(accel - 0.2) < 0.05

  def test_gate_closes_back_to_hold(self):
    from opendbc.car.toyota.carcontroller import STANDSTILL_ACCEL
    self.hold()
    assert self.step(0.3, False, 0.0, True)[0] > 0.5
    assert self.step(-0.5, True, 0.0, True) == (STANDSTILL_ACCEL, True)

  def test_launch_uphill_adds_grade(self):
    from opendbc.car.toyota.carcontroller import LAUNCH_MARGIN
    self.hold()
    assert self.step(0.2, False, 0.0, True, pitch=0.05)[0] > LAUNCH_MARGIN + 0.5 + 0.4

  def test_no_readback_fallback(self):
    from opendbc.car.toyota.carcontroller import LAUNCH_MARGIN, DEFAULT_HOLD_OFFSET
    for _ in range(30):
      self.step(-2.0, True, 0.0, True, readback=False)
    accel, _ = self.step(0.2, False, 0.0, True, readback=False)
    assert abs(accel - (LAUNCH_MARGIN - DEFAULT_HOLD_OFFSET)) < 1e-6
    for _ in range(5):
      accel, _ = self.step(0.2, False, 0.6, False, readback=False)
    assert abs(accel - 0.2) < 0.05

  def test_inactive_passthrough(self):
    accel, pb = self.step(0.7, False, 10.0, False, active=False)
    assert abs(accel - 0.7) < 1e-5 and pb
