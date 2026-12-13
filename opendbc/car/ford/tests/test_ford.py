import random
import struct
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import AEB_OFF_READY, AEB_OFF_START, CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.lead import ARC_RANGE_RATE, AZIMUTH_MIN_SPEED, BIRTH_SPEED, DOB_MAX, LOST_LEAD_ARMING_FRAMES, MAX_AZIMUTH, \
  MAX_AZIMUTH_RATE, MIN_RANGE, Lead, LeadBias, LostLead, arc_range, follow_accel, following, lead_azimuth, lead_request, \
  set_speed_accel
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.ford.values import CAR, DBC, FW_QUERY_CONFIG, FW_PATTERN, RADAR_ORIENT, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.car.ford.fingerprints import FW_VERSIONS
from opendbc.safety.tests.libsafety import libsafety_py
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


class TestFordTronStock(unittest.TestCase):
  def test_metric_non_adaptive_and_cancel(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], False, False, docs=False)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    CI = CarInterface(CP)

    def step(CC, t_idx: int, *, cruise: int = 5, metric: bool = True, adaptive: bool = True, iacc: bool = False):
      set_raw = 25.0 * (CV.MS_TO_KPH if metric else CV.MS_TO_MPH)
      frames = [
        packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": set_raw, "CcStat_D_Actl": cruise}),
        packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
        packer.make_can_msg("Personality_Data_FD1", 0, {"MsgCntrPersIndex_D_Rq": 3}),
        packer.make_can_msg("IPMA_Data2", 2, {"IsaVLimUnit_D_Rq": 1 if metric else 2}),
        packer.make_can_msg("ACCDATA_3", 2, {"AccMemEnbl_B_RqDrv": int(adaptive), "IaccLamp_D_Rq": int(iacc)}),
      ]
      ts = int((t_idx + 1) * DT_CTRL * 1e9)
      CS = CI.update([(ts, frames)])
      return CS, CI.apply(CC, ts)[1]

    # metric set speed & nonAdaptive from ACCDATA_3
    step(structs.CarControl().as_reader(), 0, metric=True, adaptive=False)
    CS, _ = step(structs.CarControl().as_reader(), 1, metric=True, adaptive=False)
    self.assertAlmostEqual(25.0, CS.cruiseState.speed, delta=0.5)
    self.assertTrue(CS.cruiseState.nonAdaptive)

    # 0x3E0 0x81F=0 cancels while engaged, then restores IACC (2) once cruise drops
    cancel_cc = structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(cancel=True)).as_reader()
    _, sent_off = step(cancel_cc, 2, adaptive=True, iacc=True)
    self.assertTrue((0x3E0, struct.pack(">HHB", 0x81F, 0, (3 << 5) | 0x08) + b"\x00\x00\x00", 2) in sent_off)
    restores = [m for i in range(3, 43) for m in step(structs.CarControl().as_reader(), i, cruise=3, adaptive=True)[1] if m[0] == 0x3E0]
    self.assertEqual([(0x3E0, struct.pack(">HHB", 0x81F, 2, (3 << 5) | 0x08) + b"\x00\x00\x00", 2)] * 4, restores)


class TestFordTronLong(unittest.TestCase):
  def test_lead_lifecycle_and_safety_tx(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False)
    self.assertTrue(CP.openpilotLongitudinalControl)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    CI = CarInterface(CP)
    assert isinstance(CI.CC, CarController)

    def step(CC, idx: int, *, speed: float = 20.0, cruise: int = 5, pca_on: bool = False, ford_accel: float = -1.5):
      frames = [
        packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": speed * CV.MS_TO_KPH}),
        packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": 25.0 * CV.MS_TO_MPH, "CcStat_D_Actl": cruise}),
        packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
        packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_RqCcSet": 25.0 * CV.MS_TO_KPH}),
        packer.make_can_msg("ACCDATA", 2, {"AccPrpl_A_Pred": ford_accel, "AccPrpl_A_Rq": ford_accel}),
        packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": int(pca_on), "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3}),
      ]
      ts = int((idx + 1) * DT_CTRL * 1e9)
      return CI.update([(ts, frames)]), CI.apply(CC, ts)[1]

    # PCA on blocks engagement; PCA off emits lead requests that pass Ford safety mode
    CS, _ = step(structs.CarControl().as_reader(), 0, pca_on=True)
    CS, _ = step(structs.CarControl().as_reader(), 1, pca_on=True)
    self.assertTrue(CS.carNotReady)

    safety = libsafety_py.libsafety
    cfg = CP.safetyConfigs[-1]
    self.assertEqual(0, safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam))
    safety.init_tests()
    safety.set_controls_allowed(True)
    safety.set_cruise_engaged_prev(True)
    slow_cc = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=-1.5)).as_reader()
    lead_msgs = 0
    for i in range(2, LOST_LEAD_ARMING_FRAMES + 20):
      CS, sent = step(slow_cc, i)
      for addr, dat, bus in sent:
        self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus % 4, dat)), hex(addr))
      lead_msgs += sum(addr == 0x540 for addr, _, _ in sent)
    self.assertFalse(CS.carNotReady)
    self.assertGreater(lead_msgs, LOST_LEAD_ARMING_FRAMES)

    # lost-lead detection cancels cruise and raises longitudinalLost
    for i in range(LOST_LEAD_ARMING_FRAMES + 20, LOST_LEAD_ARMING_FRAMES + 90):
      CS, sent = step(slow_cc, i, ford_accel=1.0)
    self.assertTrue(CS.longitudinalLost)
    self.assertTrue(any(addr == 0x083 for addr, _, _ in sent))

    # pure lead_request invariants: birth below 7.5 m/s blocked when engaged, parked when disengaged
    self.assertIsNone(lead_request(-1.5, 5.0, 25.0, None, engaged=True))
    parked = lead_request(0.0, 20.0, 20.0, lead_request(0.0, 20.0, 20.0, None, engaged=False), engaged=False)
    assert parked is not None
    self.assertGreaterEqual(parked.range_rate, 0.0)

  def test_platform_radar_orient(self):
    neg = {CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5, CAR.FORD_F_150_LIGHTNING_MK1,
           CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_RANGER_MK2}
    pos = {CAR.FORD_MAVERICK_MK1, CAR.FORD_EXPLORER_MK6, CAR.FORD_EXPEDITION_MK4}
    for car in CAR:
      expected = -1 if car in neg else (1 if car in pos else 0)
      self.assertEqual(expected, RADAR_ORIENT[car], car)

    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    base_cp = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    frames = [
      packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 20.0 * CV.MS_TO_KPH}),
      packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": 0.1}),
      packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": 25.0 * CV.MS_TO_MPH, "CcStat_D_Actl": 5}),
      packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
      packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_RqCcSet": 25.0 * CV.MS_TO_KPH}),
      packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 0, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3}),
    ]
    slow_cc = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=-1.5)).as_reader()

    raw_az = {}
    for platform in (CAR.FORD_F_150_MK14_5, CAR.FORD_EXPEDITION_MK4, CAR.FORD_ESCAPE_MK4_5):
      cp = base_cp.as_reader().as_builder()
      cp.carFingerprint = platform
      CI = CarInterface(base_cp.as_reader())
      CI.CC = CarController(DBC[CAR.FORD_F_150_MK14_5], cp.as_reader())
      for i in range(3):
        ts = int((i + 1) * DT_CTRL * 1e9)
        CI.update([(ts, frames)])
        sent = CI.apply(slow_cc, ts)[1]
      lead_dat = next(dat for addr, dat, _ in sent if addr == 0x540)
      raw_az[platform] = struct.unpack(">H", lead_dat[4:6])[0]

    # orient=-1 (F-150) bends opposite orient=+1 (Expedition) around straight ahead (Escape, orient=0)
    self.assertGreater(raw_az[CAR.FORD_F_150_MK14_5], raw_az[CAR.FORD_ESCAPE_MK4_5])
    self.assertLess(raw_az[CAR.FORD_EXPEDITION_MK4], raw_az[CAR.FORD_ESCAPE_MK4_5])
    self.assertEqual(raw_az[CAR.FORD_F_150_MK14_5] - raw_az[CAR.FORD_ESCAPE_MK4_5],
                     raw_az[CAR.FORD_ESCAPE_MK4_5] - raw_az[CAR.FORD_EXPEDITION_MK4])

  def test_aeb_off_and_ipmb_readback(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])

    def make_runner():
      CI = CarInterface(CP)
      assert isinstance(CI.CS, CarState)

      def step(idx: int, *, ipmb_aeb: int | None = None, menu_aeb: int | None = None):
        frames = [
          packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 20.0 * CV.MS_TO_KPH}),
          packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 1, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3}),
        ]
        if menu_aeb is not None:
          frames.append(packer.make_can_msg("Personality_Data_FD1", 0, {"MsgCntrDsplyOp_D_Rq": 2, "MsgCntrFeatNoRq": 0x840, "MsgCntrFeatConfigRq": menu_aeb}))
        if ipmb_aeb is not None:
          frames.append(packer.make_can_msg("Personality_IPMB_Data", 2, {"FeatNoIpmbActl": 0x840, "FeatConfigIpmbActl": ipmb_aeb}))
        ts = int((idx + 1) * DT_CTRL * 1e9)
        return CI.update([(ts, frames)]), CI.apply(structs.CarControl().as_reader(), ts)[1]

      return CI, step

    # early 0x3EE=0 before/at AEB_OFF_START is ignored; after AEB_OFF_START it sets CS.aeb_off & clears carNotReady early
    CI, step = make_runner()
    sends = []
    for i in range(AEB_OFF_START + 1):
      CS, sent = step(i, ipmb_aeb=0)
      sends.extend(m for m in sent if m[0] == 0x3E0)
    self.assertEqual(1, len(sends))
    self.assertFalse(CI.CS.aeb_ipmb_seen)
    self.assertFalse(CI.CS.aeb_off)
    self.assertTrue(CS.carNotReady)
    CS, _ = step(AEB_OFF_START + 1, ipmb_aeb=0)
    self.assertTrue(CI.CS.aeb_ipmb_seen)
    self.assertTrue(CI.CS.aeb_off)
    self.assertFalse(CS.carNotReady)
    # no redundant 0x3E0 retries once 0x3EE confirmed off
    extra = [m for i in range(AEB_OFF_START + 2, AEB_OFF_START + 205) for m in step(i)[1] if m[0] == 0x3E0]
    self.assertEqual([], extra)
    # driver menu ON re-blocks even if a stale 0x3EE=0 arrives
    CS, _ = step(AEB_OFF_START + 206, menu_aeb=1, ipmb_aeb=0)
    self.assertFalse(CI.CS.aeb_off)
    self.assertTrue(CS.carNotReady)

    # explicit 0x3EE nonzero after requests started blocks the 10 s fallback timer (no fail-open with live AEB)
    CI, step = make_runner()
    for i in range(AEB_OFF_START + 1):
      step(i)
    for i in range(AEB_OFF_START + 1, AEB_OFF_READY + 25):
      CS, _ = step(i, ipmb_aeb=1 if i == AEB_OFF_START + 5 else None)
    self.assertTrue(CI.CS.aeb_ipmb_seen)
    self.assertFalse(CI.CS.aeb_off)
    self.assertTrue(CS.carNotReady)
    # later 0x3EE=0 confirmation unblocks immediately
    CS, _ = step(AEB_OFF_READY + 26, ipmb_aeb=0)
    self.assertTrue(CI.CS.aeb_off)
    self.assertFalse(CS.carNotReady)

    # trims where 0x3EE for 0x840 is never seen still fall back to the 10 s timer
    CI, step = make_runner()
    for i in range(AEB_OFF_READY):
      CS, _ = step(i)
    self.assertFalse(CI.CS.aeb_ipmb_seen)
    self.assertFalse(CI.CS.aeb_off)
    self.assertTrue(CS.carNotReady)
    CS, _ = step(AEB_OFF_READY)
    self.assertTrue(CI.CS.aeb_off)
    self.assertFalse(CS.carNotReady)

  def test_dob_rebirth_and_hold_resume(self):
    # LeadBias learns calibration offset, isolates low-speed & park, and unwinds negative bias on release
    dob = LeadBias()
    lead = Lead(30.0, -3.0, age=2.0, v_ground=17.0)
    a_nom = follow_accel(lead.range, -lead.range_rate, following(20.0, 3))
    for _ in range(round(5.0 / DT_CTRL)):
      bias = dob.update(lead, a_nom, a_nom + 0.40, 20.0, 30.0, 3, engaged=True)
    self.assertAlmostEqual(0.40, bias, delta=0.06)
    stopped = lead_request(-0.4, 0.0, 15.0, Lead(6.0, 0.0, 5.0, 0.0), gap=3, bias=-0.65)
    assert stopped is not None
    self.assertEqual(0.0, stopped.v_ground)
    braking = lead_request(-0.35, 20.0, 20.0, Lead(60.0, 0.0, 5.0, 20.0), gap=3, bias=-0.50)
    assert braking is not None
    self.assertLess(braking.range_rate, 0.0)

    # stale disengaged parked lead below LOW_SPEED re-births immediately (0 ms silence)
    reborn = lead_request(0.0, 5.0, 5.0, Lead(45.0, 0.0, 5.0, 5.0), gap=3, engaged=False)
    assert reborn is not None
    self.assertAlmostEqual(BIRTH_SPEED, reborn.v_ground, places=6)

    # >30 s standstill hold expiry (AccStopMde=3, AccStopRes=1) pulses 0x083 resume while asking to pull away
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CI = CarInterface(CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False))
    assert isinstance(CI.CC, CarController)
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    hold_frames = [
      packer.make_can_msg("EngBrakeData", 0, {"CcStat_D_Actl": 5, "AccStopMde_D_Rq": 3}),
      packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 0, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3, "AccStopRes_B_Dsply": 1}),
    ]
    CI.update([(int(DT_CTRL * 1e9), hold_frames)])
    CI.CC.lead = Lead(4.0, 0.0, 5.0, 0.0)
    go_cc = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=0.5)).as_reader()
    resumes = []
    for i in range(1, 16):
      ts = int((i + 1) * DT_CTRL * 1e9)
      CI.update([(ts, hold_frames)])
      resumes += [dat for addr, dat, _ in CI.apply(go_cc, ts)[1] if addr == 0x083 and (dat[3] & 0x02)]
    self.assertTrue(resumes)

class TestFordTronLeadPath(unittest.TestCase):
  def test_arc_range(self):
    # a bend gentle enough leaves the range alone, straight ahead (orient 0) too
    for rng, v_ego, yaw_rate, orient in ((40.0, 20.0, 0.0, -1), (40.0, 20.0, 0.3, -1), (20.0, 10.0, 0.3, 1), (60.0, 10.0, 0.3, 0)):
      self.assertEqual(rng, arc_range(rng, v_ego, yaw_rate, orient))
    # 3 m/s^2 lateral at 10 m/s: the lead comes in onto the arc, at the edge of the clamp, ARC_RANGE_RATE faster at most
    on_arc = MAX_AZIMUTH / (0.5 * 0.3 / 10.0)
    step = ARC_RANGE_RATE * DT_CTRL
    for yaw_rate in (0.3, -0.3):
      for orient in (-1, 1):
        self.assertAlmostEqual(40.0 - step, arc_range(40.0, 10.0, yaw_rate, orient))
        self.assertAlmostEqual(on_arc, arc_range(on_arc + step / 2, 10.0, yaw_rate, orient))
        rng = 40.0
        for _ in range(round(10.0 / DT_CTRL)):
          rng = arc_range(rng, 10.0, yaw_rate, orient)
        self.assertAlmostEqual(on_arc, rng)
        self.assertAlmostEqual(-orient * yaw_rate / 0.3 * MAX_AZIMUTH, lead_azimuth(rng, 10.0, yaw_rate, orient))
    # no nearer than MIN_RANGE; below AZIMUTH_MIN_SPEED the curvature is taken at that speed, as lead_azimuth takes it
    self.assertEqual(MIN_RANGE, arc_range(MIN_RANGE + step / 2, 0.5, 0.6, -1))
    slow_arc = MAX_AZIMUTH / (0.5 * 0.1 / AZIMUTH_MIN_SPEED)
    self.assertAlmostEqual(slow_arc, arc_range(slow_arc + step / 2, 0.5, 0.1, -1))

  def test_azimuth_rate(self):
    step = MAX_AZIMUTH_RATE * DT_CTRL
    # with no azimuth before (a new lead), as asked
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1))
    # within a step of the last, as asked; else a step toward it
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1, 0.15 - step / 2))
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1, 0.15 + step / 2))
    self.assertAlmostEqual(0.0 + step, lead_azimuth(40.0, 20.0, 0.15, -1, 0.0))
    self.assertAlmostEqual(0.0 - step, lead_azimuth(40.0, 20.0, -0.15, -1, 0.0))
    self.assertAlmostEqual(MAX_AZIMUTH, lead_azimuth(100.0, 10.0, 0.3, -1, MAX_AZIMUTH))

    # a swerve at 20 m/s (yaw rate +0.15 then -0.15 rad/s, a second each) never moves the lead 41 m out by more than a
    # step a frame, and it ends where it would without the limit
    yaw = [0.0] * 50 + [0.15] * 100 + [-0.15] * 100 + [0.0] * 200
    last = None
    for y in yaw:
      az = lead_azimuth(41.0, 20.0, y, -1, last)
      if last is not None:
        self.assertLessEqual(abs(az - last), step + 1e-9)
      last = az
    assert last is not None
    self.assertAlmostEqual(0.0, last)

    # a bend of up to 2 m/s^2 lateral built up over 2 s at 10 m/s is followed with no lag
    last = None
    for i in range(200):
      want = lead_azimuth(25.0, 10.0, 0.2 * i / 200, -1)
      last = lead_azimuth(25.0, 10.0, 0.2 * i / 200, -1, last)
      self.assertAlmostEqual(want, last)

  def _tron_long(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False)
    return CarInterface(CP), CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])

  def test_tight_bend_lead_on_arc(self):
    # 4 m/s^2 lateral at 10 m/s: the lead sent stays on the arc, inside the clamp, and nearer than straight ahead
    CI, packer = self._tron_long()
    cc = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=0.0)).as_reader()
    sent_lead = {}
    for yaw_rate in (0.0, 0.4):
      CI, packer = self._tron_long()
      for i in range(400):
        frames = [
          packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": 10.0 * CV.MS_TO_KPH}),
          packer.make_can_msg("Yaw_Data_FD1", 0, {"VehYaw_W_Actl": yaw_rate}),
          packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": 25.0 * CV.MS_TO_MPH, "CcStat_D_Actl": 5}),
          packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
          packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_RqCcSet": 25.0 * CV.MS_TO_KPH}),
          packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 0, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3}),
        ]
        ts = int((i + 1) * DT_CTRL * 1e9)
        CS = CI.update([(ts, frames)])
        sent = CI.apply(cc, ts)[1]
      rng, _, az = struct.unpack(">HHH", next(dat for addr, dat, _ in sent if addr == 0x540)[:6])
      sent_lead[yaw_rate] = (rng * 0.015625, az * 0.0003834 - 3.1416, CS.yawRate, CS.vEgo)
    straight, bend = sent_lead[0.0], sent_lead[0.4]
    self.assertLess(bend[0], straight[0])
    self.assertLessEqual(abs(bend[1]), MAX_AZIMUTH + 0.0004)
    # on the arc: half the curvature times the range is the azimuth
    self.assertAlmostEqual(abs(0.5 * bend[2] / bend[3] * bend[0]), abs(bend[1]), delta=0.002)

  def test_ford_accel(self):
    CI, packer = self._tron_long()
    frame = [0]

    def ford_accel(pred: float, rq: float, brk_tot: float = 0.25, brk_decel: bool = False):
      frames = [packer.make_can_msg("ACCDATA", 2, {"AccPrpl_A_Pred": pred, "AccPrpl_A_Rq": rq, "AccBrkTot_A_Rq": brk_tot,
                                                   "AccBrkDecel_B_Rq": int(brk_decel)}),
                packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": 0, "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3})]
      frame[0] += 1
      CI.update([(int(frame[0] * DT_CTRL * 1e9), frames)])
      return CI.CS.ford_accel
    ford_accel(0.0, 0.0)  # the first update isn't read

    # F-150: Pred equals Rq, and the lower of the two is taken when they differ
    self.assertAlmostEqual(0.6, ford_accel(0.6, 0.6))
    self.assertAlmostEqual(0.4, ford_accel(0.6, 0.4))
    self.assertAlmostEqual(-0.8, ford_accel(-0.8, 0.3))
    # Maverick: Rq held at its inactive value while Pred is live; Pred, not the echo of aEgo
    for pred in (0.6, -0.5, -4.89):
      self.assertAlmostEqual(pred, ford_accel(pred, -4.985, brk_tot=0.25), places=2)
    # both inactive: the lower of Pred and the brake request, as before
    self.assertAlmostEqual(-5.0, ford_accel(-5.0, -5.0, brk_tot=0.25))
    # braking: the brake request
    self.assertAlmostEqual(-2.0, ford_accel(0.6, -4.985, brk_tot=-2.0, brk_decel=True), places=2)

  def test_hybrid_offset_and_lost_lead(self):
    # Ford asking a steady offset above the lead it is sent (a hybrid's pre-compensation): the lead placement takes the
    # DOB's bias, so LostLead on the raw request neither trips on the offset nor loses a dropped lead behind it. Running
    # LostLead on the request minus the bias would count the offset twice and hide the drop
    def run(offset, accel=0.0, drop_at=None, surge=0.72, v_ego=20.0, v_cruise=25.0, gap=3):
      dob, lost_lead = LeadBias(), LostLead()
      lead, ford_accel, bias = None, 0.0, 0.0
      for i in range(round(12.0 / DT_CTRL)):
        bias = dob.update(lead, accel, ford_accel, v_ego, v_cruise, gap, True)
        lead = lead_request(accel, v_ego, v_cruise, lead, gap, False, True, bias)
        assert lead is not None
        if drop_at is not None and i * DT_CTRL >= drop_at:
          ford_accel = surge  # the lead dropped: cruise resumes toward its set speed (+0.72 m/s^2 on the dense highway)
        else:
          ford_accel = min(follow_accel(lead.range, -lead.range_rate, following(v_ego, gap)), set_speed_accel(v_ego, v_cruise)) + offset
        if lost_lead.update(True, accel, ford_accel, v_ego, v_cruise):
          return i * DT_CTRL, bias
      return None, bias

    for offset in (0.0, 0.3, 0.64, DOB_MAX):
      with self.subTest(offset=offset):
        fired, bias = run(offset)
        self.assertIsNone(fired)
        self.assertAlmostEqual(offset, bias, delta=0.01)
        # a drop at 8 s is caught within a second, within half of one while openpilot asks to slow
        self.assertAlmostEqual(9.0, run(offset, drop_at=8.0)[0], delta=0.02)
        self.assertAlmostEqual(8.5, run(offset, accel=-0.5, drop_at=8.0)[0], delta=0.02)
