import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.lead import LOST_LEAD_ARMING_FRAMES
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.ford.values import CAR, DBC, FW_QUERY_CONFIG, FW_PATTERN, get_platform_codes, match_fw_to_car_fuzzy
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


class TestFordTronLong(unittest.TestCase):
  def test_lead_lifecycle_and_safety_tx(self):
    fp = gen_empty_fingerprint()
    fp[0][0x5A], fp[2][0x3D6] = 8, 16
    CP = CarInterface.get_params(CAR.FORD_F_150_MK14_5, fp, [], True, False, docs=False)
    assert CP.openpilotLongitudinalControl
    packer = CANPacker(DBC[CAR.FORD_F_150_MK14_5][Bus.pt])
    CI = CarInterface(CP)
    assert isinstance(CI.CC, CarController)

    off = structs.CarControl().as_reader()
    active = structs.CarControl(enabled=True, longActive=True, actuators=structs.CarControl.Actuators(accel=-1.5)).as_reader()

    def step(CC, *, speed=20., cruise=5, pca_on=False, ford_accel=-1.5, brake=False):
      frames = [
        packer.make_can_msg("BrakeSysFeatures", 0, {"Veh_V_ActlBrk": speed * CV.MS_TO_KPH}),
        packer.make_can_msg("EngBrakeData", 0, {"Veh_V_DsplyCcSet": 25.0 * CV.MS_TO_MPH, "CcStat_D_Actl": cruise,
                                                "BpedDrvAppl_D_Actl": 2 if brake else 1}),
        packer.make_can_msg("Cluster_Info1_FD1", 0, {"AccEnbl_B_RqDrv": 1}),
        packer.make_can_msg("EngVehicleSpThrottle2", 0, {"Veh_V_RqCcSet": 25.0 * CV.MS_TO_KPH}),
        packer.make_can_msg("ACCDATA", 2, {"AccPrpl_A_Pred": ford_accel, "AccPrpl_A_Rq": ford_accel}),
        packer.make_can_msg("ACCDATA_3", 2, {"FcwMemStat_B_Actl": int(pca_on), "AccMemEnbl_B_RqDrv": 1, "AccTGap_D_Dsply": 3}),
      ]
      ts = int((CI.CC.frame + 1) * DT_CTRL * 1e9)
      CS = CI.update([(ts, frames)])
      _, sent = CI.apply(CC, ts)
      return CS, [m for m in sent if m[0] == 0x540], any(m[0] == 0x083 for m in sent)

    # PCA on or no held lead at low speed blocks engagement.
    CS, _, _ = step(off, cruise=3, pca_on=True)
    assert CS.carNotReady
    CS, leads, _ = step(off, speed=5.)
    assert CS.carNotReady and not leads

    # Cruise enables one frame before openpilot. The parked lead must survive that frame.
    for _ in range(200):
      step(off, speed=5., cruise=3)
    CS, leads, _ = step(off, speed=5.)
    assert not CS.carNotReady and not leads
    _, leads, _ = step(active, speed=5.)
    assert len(leads) == 1 and not CI.CC.lost_lead_cancel

    step(active)
    _, leads, _ = step(active, brake=True)
    assert not leads and not CI.CC.lost_lead_cancel

    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CP.safetyConfigs[-1].safetyModel.raw, CP.safetyConfigs[-1].safetyParam)
    safety.set_controls_allowed(True)
    for _ in range(LOST_LEAD_ARMING_FRAMES + 4):
      CS, leads, _ = step(active)
      (addr, data, bus), = leads
      assert safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))
    assert not CS.longitudinalLost

    # Ford accelerates while openpilot asks to slow down. Stop requesting a lead on the first cancel.
    for _ in range(60):
      CS, leads, cancel = step(active, ford_accel=1.)
      if CI.CC.lost_lead_cancel:
        assert cancel and not leads
    assert CS.longitudinalLost
