import random
import struct
import unittest

from opendbc.can import CANPacker
from opendbc.car.structs import CarControl, CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford import fordcan
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.lead import BIRTH_SPEED, LOST_LEAD_ARMING_FRAMES, Lead, lead_request
from opendbc.car.docs import get_all_car_docs
from opendbc.car.ford.values import CAR, DBC, FW_QUERY_CONFIG, FW_PATTERN, FordFlags, FordSafetyFlags, Footnote, \
                                    get_platform_codes, match_fw_to_car_fuzzy
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.car.ford.fingerprints import FW_VERSIONS
from opendbc.testing import fuzzy_test, parameterized

Ecu = CarParams.Ecu


ECU_ADDRESSES = {
  Ecu.eps: 0x730,          # Power Steering Control Module (PSCM)
  Ecu.abs: 0x760,          # Anti-Lock Brake System (ABS)
  Ecu.fwdRadar: 0x764,     # Cruise Control Module (CCM)
  Ecu.fwdCamera: 0x706,    # Image Processing Module A (IPMA)
  Ecu.engine: 0x7E0,       # Powertrain Control Module (PCM)
  Ecu.shiftByWire: 0x732,  # Gear Shift Module (GSM)
  Ecu.debug: 0x7D0,        # Accessory Protocol Interface Module (APIM)
}


ECU_PART_NUMBER = {
  Ecu.eps: [
    b"14D003",
  ],
  Ecu.abs: [
    b"2D053",
  ],
  Ecu.fwdRadar: [
    b"14D049",
  ],
  Ecu.fwdCamera: [
    b"14F397",  # Ford Q3
    b"14H102",  # Ford Q4
  ],
}


class TestFordFW(unittest.TestCase):
  def test_fw_query_config(self):
    for (ecu, addr, subaddr) in FW_QUERY_CONFIG.extra_ecus:
      assert ecu in ECU_ADDRESSES, "Unknown ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

  @parameterized("car_model, fw_versions", FW_VERSIONS.items())
  def test_fw_versions(self, car_model, fw_versions):
    for (ecu, addr, subaddr), fws in fw_versions.items():
      assert ecu in ECU_PART_NUMBER, "Unexpected ECU"
      assert addr == ECU_ADDRESSES[ecu], "ECU address mismatch"
      assert subaddr is None, "Unexpected ECU subaddress"

      for fw in fws:
        assert len(fw) == 24, "Expected ECU response to be 24 bytes"

        match = FW_PATTERN.match(fw)
        assert match is not None, f"Unable to parse FW: {fw!r}"
        if match:
          part_number = match.group("part_number")
          assert part_number in ECU_PART_NUMBER[ecu], f"Unexpected part number for {fw!r}"

        codes = get_platform_codes([fw])
        assert 1 == len(codes), f"Unable to parse FW: {fw!r}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"JX6A-14C204-BPL\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"NZ6T-14F397-AC\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"PJ6T-14H102-ABJ\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      b"LB5A-14C204-EAC\x00\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {(b"X6A", b"J"), (b"Z6T", b"N"), (b"J6T", b"P"), (b"B5A", b"L")}

  def test_fuzzy_match(self):
    for platform, fw_by_addr in FW_VERSIONS.items():
      # Ensure there's no overlaps in platform codes
      for _ in range(20):
        car_fw = []
        for ecu, fw_versions in fw_by_addr.items():
          ecu_name, addr, sub_addr = ecu
          fw = random.choice(fw_versions)
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

        CP = CarParams(carFw=car_fw)
        matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
        assert matches == {platform}

  def test_match_fw_fuzzy(self):
    offline_fw = {
      (Ecu.eps, 0x730, None): [
        b"L1MC-14D003-AJ\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-14D003-AL\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.abs, 0x760, None): [
        b"L1MC-2D053-BA\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"L1MC-2D053-BD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      (Ecu.fwdRadar, 0x764, None): [
        b"LB5T-14D049-AB\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"LB5T-14D049-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
      # We consider all model year hints for ECU, even with different platform codes
      (Ecu.fwdCamera, 0x706, None): [
        b"LB5T-14F397-AD\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
        b"NC5T-14F397-AF\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
      ],
    }
    expected_fingerprint = CAR.FORD_EXPLORER_MK6

    # ensure that we fuzzy match on all non-exact FW with changed revisions
    live_fw = {
      (0x730, None): {b"L1MC-14D003-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x760, None): {b"L1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x764, None): {b"LB5T-14D049-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
      (0x706, None): {b"LB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"},
    }
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert candidates == {expected_fingerprint}

    # model year hint in between the range should match
    live_fw[(0x706, None)] = {b"MB5T-14F397-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw,})
    assert candidates == {expected_fingerprint}

    # unseen model year hint should not match
    live_fw[(0x760, None)] = {b"M1MC-2D053-XX\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"}
    candidates = match_fw_to_car_fuzzy(live_fw, '', {expected_fingerprint: offline_fw})
    assert len(candidates) == 0, "Should not match new model year hint"


TRON = CAR.FORD_F_150_MK14_5
MSG_Lead_Request = 0x540
TRON_CARS = {car for car in CAR if car.config.flags & FordFlags.TRON}


def tron_params(alpha_long: bool) -> CarParams:
  fingerprint = gen_empty_fingerprint()
  fingerprint[2][0x3d6] = 16
  return CarInterface.get_params(TRON, fingerprint, [], alpha_long, False, docs=False)


class TestFordTronLongitudinal(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC[TRON][Bus.pt])

  def _frames(self, speed: float, set_speed: float, pca_on: bool, nanos: int, adaptive: bool = True, gap: int = 3,
              cruise: int = 5, ford_accel: float = -5.0):
    # the truck's speed and the set speed (mph on CAN FD), the cruise state, Pre-Collision Assist, the adaptive and
    # gap settings, and cruise's request
    return (nanos, [
      self.packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": speed * 3.6}),
      self.packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": set_speed * CV.MS_TO_MPH, "CcStat_D_Actl": cruise}),
      self.packer.make_can_msg("ACCDATA", 2, {"AccPrpl_A_Pred": ford_accel}),
      self.packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 1 if pca_on else 0, "AccMemEnbl_B_RqDrv": 1 if adaptive else 0,
                                                "AccTGap_D_Dsply": gap}),
    ])

  def _run(self, CP, CC, speed=20.0, set_speed=25.0, pca_on=False, seconds=5.0, adaptive=True, CI=None, **frames):
    CI = CI or CarInterface(CP)
    CI.update([self._frames(speed, set_speed, pca_on, 0, adaptive, **frames)])  # the parsers learn their messages
    sent = []
    for i in range(round(seconds / DT_CTRL)):
      CI.update([self._frames(speed, set_speed, pca_on, int(i * DT_CTRL * 1e9), adaptive, **frames)])
      sent += CI.apply(CC, int(i * DT_CTRL * 1e9))[1]
    return CI, sent

  @staticmethod
  def _slow_down(accel=-1.5):
    return CarControl(enabled=True, longActive=True, actuators=CarControl.Actuators(accel=accel)).as_reader()

  def test_alpha_long_available(self):
    for alpha_long in (False, True):
      CP = tron_params(alpha_long)
      self.assertTrue(CP.alphaLongitudinalAvailable)
      self.assertEqual(alpha_long, CP.openpilotLongitudinalControl)
      self.assertEqual(alpha_long, bool(CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.LONG_CONTROL))
      self.assertTrue(CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.TRON)
      # engagement comes from the car's cruise
      self.assertTrue(CP.pcmCruise)

  def test_readback(self):
    CI = CarInterface(tron_params(True))
    for pca_on, adaptive in ((False, True), (True, True), (False, False), (False, True)):
      for i in range(2):
        CI.update([self._frames(20.0, 25.0, pca_on, i, adaptive)])
      assert isinstance(CI.CS, CarState)
      self.assertEqual((not pca_on, adaptive), (CI.CS.pca_off, CI.CS.acc_adaptive))

  def test_pca_on_not_ready(self):
    # with alpha longitudinal, openpilot doesn't engage while Pre-Collision Assist is on
    for alpha_long in (False, True):
      CI = CarInterface(tron_params(alpha_long))
      for pca_on in (False, True, False):
        for i in range(2):
          CS = CI.update([self._frames(20.0, 25.0, pca_on, i)])
        self.assertEqual(alpha_long and pca_on, CS.carNotReady)

  def test_footnote(self):
    # every TRON row in the docs carries the Pre-Collision Assist footnote
    tron_docs = [doc for doc in get_all_car_docs() if doc.car_fingerprint in TRON_CARS]
    self.assertTrue(tron_docs)
    for doc in tron_docs:
      self.assertTrue(Footnote.TRON_ALPHALONG in doc.footnotes, doc.name)

  def test_lead_request_msg(self):
    CAN = fordcan.CanBus(fingerprint={0: {}})
    addr, dat, bus = fordcan.create_lead_request_msg(self.packer, CAN, Lead(40.0, -1.0))
    self.assertEqual((addr, bus), (MSG_Lead_Request, 3))
    # raw radar units, big endian, bytes 6-7 zero (the Ford safety mode's layout)
    self.assertEqual(dat, struct.pack(">HHHH", 2560, 8128, 8194, 0))
    addr, dat, bus = fordcan.create_lead_request_msg(self.packer, CAN, Lead(120.0, 5.0))
    self.assertEqual(dat, struct.pack(">HHHH", 7680, 8512, 8194, 0))

  def test_lead_kept(self):
    # kept for the drive: parked when openpilot asks for no less than the set speed gives, while the gas is pressed
    # (longitudinal not active), and disengaged, where it never closes
    cases = {
      "above the set speed's accel": (self._slow_down(0.1), {}),
      "long not active": (CarControl(enabled=True, actuators=CarControl.Actuators(accel=-1.5)).as_reader(), {}),
      "not engaged": (CarControl(actuators=CarControl.Actuators(accel=-1.5)).as_reader(), {}),
      "cruise standby": (self._slow_down(), {"cruise": 3}),
    }
    for name, (CC, frames) in cases.items():
      with self.subTest(case=name):
        # at the set speed cruise asks for 0
        _, sent = self._run(tron_params(True), CC, speed=25.0, set_speed=25.0, **frames)
        requests = [dat for addr, dat, _ in sent if addr == MSG_Lead_Request]
        self.assertEqual(round(5.0 / DT_CTRL), len(requests))
        if name in ("not engaged", "cruise standby"):
          self.assertTrue(all(struct.unpack(">H", dat[2:4])[0] >= 8192 for dat in requests))

  def test_no_lead_request(self):
    cases = {
      "pca on": (tron_params(True), {"pca_on": True}),
      "adaptive off": (tron_params(True), {"adaptive": False}),
      "no gap setting": (tron_params(True), {"gap": 0}),
      "alpha long off": (tron_params(False), {}),
    }
    for name, (CP, state) in cases.items():
      with self.subTest(case=name):
        _, sent = self._run(CP, self._slow_down(), **state)
        self.assertNotIn(MSG_Lead_Request, {addr for addr, _, _ in sent})

  def test_birth_speed(self):
    # below BIRTH_SPEED with no lead kept openpilot doesn't engage, and engaged with no lead it cancels cruise; at
    # a standstill a kept lead farther than the following gap doesn't do either
    for speed, born in ((BIRTH_SPEED - 0.1, False), (BIRTH_SPEED, True)):
      with self.subTest(speed=speed):
        CI, sent = self._run(tron_params(True), self._slow_down(), speed=speed, seconds=0.5)
        self.assertEqual(born, MSG_Lead_Request in {addr for addr, _, _ in sent})
        self.assertEqual(not born, any(addr == 0x083 for addr, _, _ in sent))
        self.assertEqual(not born, CI.update([self._frames(speed, 25.0, False, 0, cruise=3)]).carNotReady)
        self.assertTrue(CI.update([self._frames(0.0, 25.0, False, 0, cruise=3)]).carNotReady)

  def test_slow_engagement_rebirth(self):
    # parked far at 20 m/s and slowed by hand to 9 m/s: engaging gets a new lead where a birth puts it, not the far one
    CI, _ = self._run(tron_params(True), CarControl().as_reader(), speed=20.0, seconds=10.0, cruise=3)
    CI, _ = self._run(tron_params(True), CarControl().as_reader(), speed=9.0, seconds=0.05, CI=CI, cruise=3)
    CI, sent = self._run(tron_params(True), self._slow_down(), speed=9.0, seconds=0.01, CI=CI)
    expected = lead_request(-1.5, 9.0, 25.0, None)
    assert expected is not None
    self.assertAlmostEqual(expected.range, CI.CC.lead.range, delta=0.01)

  def test_lost_lead_cancel(self):
    # cruise accelerating while openpilot asks to slow: it is canceled, and openpilot alerts
    CI, _ = self._run(tron_params(True), self._slow_down(), seconds=(LOST_LEAD_ARMING_FRAMES + 50) * DT_CTRL)
    _, sent = self._run(tron_params(True), self._slow_down(), seconds=1.0, CI=CI, ford_accel=1.0)
    self.assertTrue(any(addr == 0x083 for addr, _, _ in sent))
    self.assertTrue(CI.update([self._frames(20.0, 25.0, False, 0, ford_accel=1.0)]).longitudinalLost)

  def test_safety_tx(self):
    # every frame the car controller sends passes the Ford safety mode, as in test_models, the lead request included
    CP = tron_params(True)
    safety = libsafety_py.libsafety
    self.assertEqual(0, safety.set_safety_hooks(CP.safetyConfigs[-1].safetyModel.raw, CP.safetyConfigs[-1].safetyParam))
    safety.init_tests()
    cases = [
      (False, CarControl().as_reader()),
      (False, CarControl(cruiseControl=CarControl.CruiseControl(cancel=True)).as_reader()),
      (True, CarControl(cruiseControl=CarControl.CruiseControl(resume=True)).as_reader()),
      (True, self._slow_down()),
      (True, self._slow_down(-3.5)),
    ]
    # a lead request every 10 ms in each: parked while not engaged
    requests = 0
    for controls_allowed, CC in cases:
      safety.set_controls_allowed(controls_allowed)
      safety.set_cruise_engaged_prev(True)
      _, sent = self._run(CP, CC, seconds=10.0)
      self.assertGreater(len(sent), 50)
      for addr, dat, bus in sent:
        self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus % 4, dat)), (addr, dat, bus))
      requests += sum(addr == MSG_Lead_Request for addr, _, _ in sent)
    self.assertEqual(len(cases) * round(10.0 / DT_CTRL), requests)
