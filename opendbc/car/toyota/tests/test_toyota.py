# math/random used by black-box longitudinal fuzzing (finite, in-bounds ACCEL_CMD across all platform classes)
import math
import random
import unittest

# CANPacker, CarControl, carcontroller, CarInterface, and CarControllerParams added for black-box longitudinal tests
from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarControl, CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.toyota import carcontroller as cc
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, DBC, CarControllerParams, ToyotaFlags, ToyotaSafetyFlags, FW_QUERY_CONFIG, PLATFORM_CODE_ECUS, \
                                      FUZZY_EXCLUDED_PLATFORMS, get_platform_codes, match_fw_to_car_fuzzy
from opendbc.car.vehicle_model import VehicleModel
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

  def test_longitudinal_config(self):
    # Universal nominal mass, SecOC neutral curve, and PI gains
    assert 1500.0 <= cc.NOMINAL_PCM_MASS <= 2200.0
    assert len(cc.SECOC_NEUTRAL_ACCEL_V) == len(cc.SECOC_NEUTRAL_ACCEL_BP)
    assert cc.ACCEL_KP > 0.0 and cc.ACCEL_KI > 0.0

    # Verify all four hybrid-detection paths (Ecu.hybrid FW, non-SecOC 0x2C9 fallback for OBD scanner UDS collisions on IS 300h,
    # SecOC 0x127 fallback for missed Sienna FW queries, and Mirai FCEV unconditional flag) plus actuator delay (0.25 gas / 0.05 hybrid).
    cp_gas = CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2)
    cp_mirai = CarInterface.get_non_essential_params(CAR.TOYOTA_MIRAI)
    cp_hyb_fw = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2, {0: {}, 1: {}, 2: {}},
                                        [CarParams.CarFw(ecu=Ecu.hybrid)], False, False, False)
    cp_hyb_2c9 = CarInterface.get_params(CAR.LEXUS_IS_TSS2, {0: {0x2C9: 8}, 1: {}, 2: {}}, [], False, False, False)
    cp_secoc_127 = CarInterface.get_params(CAR.TOYOTA_SIENNA_4TH_GEN, {0: {0x127: 8}, 1: {}, 2: {}}, [], False, False, False)
    assert abs(cp_gas.longitudinalActuatorDelay - 0.25) < 1e-6
    for cp in (cp_mirai, cp_hyb_fw, cp_hyb_2c9, cp_secoc_127):
      assert bool(cp.flags & ToyotaFlags.HYBRID.value) and abs(cp.longitudinalActuatorDelay - 0.05) < 1e-6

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


# Kept intentionally black-box (checking only public CarParams, CarState, actuators.accel, and packed 0x343 CAN bits);
# white-box internal-model sanity checks live outside opendbc so implementation refactors don't break upstream tests.
class TestToyotaLongitudinal(unittest.TestCase):
  """Black-box regression tests for Toyota longitudinal CAN parsing, limits, and standstill/engage safety."""
  def test_can_longitudinal_parsing(self):
    # Regression for non-TNGA hybrids (IS/NX/Alphard) where 0x1D2 NEUTRAL_FORCE is permanently 0: must parse 0x2C9 DRIVE_FORCE_HYBRID
    # while still reading ACCEL_NET and ACC_BRAKING from 0x1D2 PCM_CRUISE.
    cp_hyb = CarInterface.get_params(CAR.LEXUS_IS_TSS2, {0: {0x2C9: 8}, 1: {}, 2: {}},
                                     [CarParams.CarFw(ecu=Ecu.hybrid)], False, False, False)
    ci_hyb = CarInterface(cp_hyb)
    packer = CANPacker(DBC[CAR.LEXUS_IS_TSS2][Bus.pt])
    _, dat_1d2, _ = packer.make_can_msg("PCM_CRUISE", 0, {"NEUTRAL_FORCE": 0, "ACCEL_NET": -0.5, "ACC_BRAKING": 1})
    _, dat_2c9, _ = packer.make_can_msg("DRIVE_FORCE_HYBRID", 0, {"NEUTRAL_FORCE": -872})
    for ts in (0, 10_000_000):
      ci_hyb.update([(ts, [(0x1D2, dat_1d2, 0), (0x2C9, dat_2c9, 0)])])
    assert abs(ci_hyb.CS.pcm_neutral_force - (-872.0)) < 1e-3
    assert abs(ci_hyb.CS.pcm_accel_net - (-0.5)) < 1e-2 and ci_hyb.CS.pcm_acc_braking

    # Regression for Gen-2 Mirai FCEV: has HYBRID flag but broadcasts no 0x2C9 (0/9 dongles), so must read 0x1D2 NEUTRAL_FORCE
    cp_mirai = CarInterface.get_params(CAR.TOYOTA_MIRAI, {0: {}, 1: {}, 2: {}},
                                       [CarParams.CarFw(ecu=Ecu.hybrid)], False, False, False)
    ci_mirai = CarInterface(cp_mirai)
    _, dat_m, _ = CANPacker(DBC[CAR.TOYOTA_MIRAI][Bus.pt]).make_can_msg("PCM_CRUISE", 0, {"NEUTRAL_FORCE": -640})
    for ts in (0, 10_000_000):
      ci_mirai.update([(ts, [(0x1D2, dat_m, 0)])])
    assert abs(ci_mirai.CS.pcm_neutral_force - (-640.0)) < 1e-3

    # Regression for SecOC DBC & parsing: 0x177 PCM_CRUISE_3 carries ACCEL_NET, ACC_BRAKING, and atomic CRUISE_ACTIVE
    # (defeating 0x177 vs 0x176 10-30 ms engage skew), and relocated 0x1A1 VSC1S07 carries GVC.
    cp_secoc = CarInterface.get_params(CAR.TOYOTA_RAV4_PRIME, {0: {0x127: 8}, 1: {}, 2: {}}, [], False, False, False)
    ci_secoc = CarInterface(cp_secoc)
    packer_s = CANPacker(DBC[CAR.TOYOTA_RAV4_PRIME][Bus.pt])
    _, dat_177, _ = packer_s.make_can_msg("PCM_CRUISE_3", 0, {"ACCEL_NET": -1.25, "ACC_BRAKING": 1, "CRUISE_ACTIVE": 1})
    _, dat_1a1, _ = packer_s.make_can_msg("VSC1S07", 0, {"GVC": -0.64})
    for ts in (0, 10_000_000):
      ci_secoc.update([(ts, [(0x177, dat_177, 0), (0x1A1, dat_1a1, 0)])])
    assert abs(ci_secoc.CS.pcm_accel_net - (-1.25)) < 1e-2 and ci_secoc.CS.pcm_acc_braking and ci_secoc.CS.pcm_cruise_active
    assert abs(ci_secoc.CS.gvc - (-0.64)) < 1e-2

  def test_commands_within_limits_and_safe(self):
    # Fuzz across all 5 powertrain/architecture classes (gas TSS2, hybrid TSS2, default-op-long SecOC, alpha-long RADAR_ACC SecOC,
    # and lateral-only TSS-P) to ensure finite, in-bounds accel commands and zero crashes or divide-by-zero when pcm_mass == 0.
    cases = [
      (CAR.TOYOTA_COROLLA_TSS2, [], {}, False),
      (CAR.TOYOTA_RAV4_TSS2, [CarParams.CarFw(ecu=Ecu.hybrid)], {}, False),
      (CAR.TOYOTA_RAV4_PRIME, [], {0x127: 8}, False),
      (CAR.TOYOTA_YARIS, [], {0x127: 8}, True),
      (CAR.TOYOTA_COROLLA, [], {}, False),  # TSS-P lateral-only must not crash or divide by zero
    ]
    for car, fw, fp0, alpha in cases:
      CP = CarInterface.get_params(car, {0: fp0, 1: {}, 2: {}}, fw, alpha, False, False)
      CI = CarInterface(CP)
      params = CarControllerParams(CP)
      if CP.flags & ToyotaFlags.SECOC.value:
        CI.CS.secoc_synchronization = {'TRIP_CNT': 0, 'RESET_CNT': 0, 'AUTHENTICATOR': 0}
        CI.CC.secoc_key = b'\x00' * 16
      rng = random.Random(0)
      t = 0
      for _ in range(300):
        v = rng.choice([0.0, rng.uniform(0, 3), rng.uniform(0, 40)])
        CI.CS.out.vEgo, CI.CS.out.standstill = v, v == 0.0
        CI.CS.out.aEgo = CI.CS.gvc = rng.uniform(-4, 4)
        CI.CS.pcm_acc_braking = rng.random() < 0.5
        CI.CS.pcm_acc_status = rng.choice([0, 7, 8, 9, 11])
        CI.CS.pcm_neutral_force = rng.uniform(-1200, 1600)
        CI.CS.pcm_accel_net = rng.uniform(-4, 2)
        CI.CS.out.cruiseState.enabled = rng.random() < 0.9
        CC = CarControl()
        CC.enabled = CC.longActive = CI.CS.out.cruiseState.enabled
        CC.cruiseControl.cancel = rng.random() < 0.05
        CC.actuators.accel = rng.uniform(-5, 5)
        CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if rng.random() < 0.3 else CarControl.Actuators.LongControlState.pid
        CC.orientationNED = [0.0, rng.uniform(-0.15, 0.15), 0.0]
        for _ in range(3):
          act, _ = CI.apply(CC.as_reader(), t)
          t += 10_000_000
        assert math.isfinite(act.accel) and params.ACCEL_MIN - 1e-6 <= act.accel <= params.ACCEL_MAX + 1e-6

  def test_standstill_hold_and_launch(self):
    # Black-box standstill & launch regressions covering packed 0x343 PERMIT_BRAKING (byte3.bit6) and RELEASE_STANDSTILL (byte3.bit7)
    CI = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    t = 0

    def tick(enabled, cs, req, stopping, net, braking, pitch=0.0):
      nonlocal t
      CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = 0.0, 0.0, True
      CI.CS.gvc = 0.0
      CI.CS.out.cruiseState.enabled = enabled
      CI.CS.out.cruiseState.standstill = (cs == 7)
      CI.CS.pcm_acc_status = cs
      CI.CS.pcm_acc_braking = braking
      CI.CS.pcm_neutral_force = 900.0
      CI.CS.pcm_accel_net = net
      CC = CarControl()
      CC.enabled = CC.longActive = enabled
      CC.actuators.accel = req
      CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
      CC.orientationNED = [0.0, pitch, 0.0]
      pb = rs = None
      for _ in range(3):
        act, cans = CI.apply(CC.as_reader(), t)
        t += 10_000_000
        for addr, dat, _ in cans:
          if addr == 0x343:
            pb = (dat[3] >> 6) & 1
            rs = (dat[3] >> 7) & 1
      return act.accel, pb, rs

    # Engaged in PCM standstill (state 7, ACCEL_NET clamped to -4.55): must hold firmly at <= STANDSTILL_ACCEL (-2.0) with PB=1
    for _ in range(15):
      cmd, pb, _ = tick(True, 7, -0.5, True, -4.55, True)
    assert cmd <= -2.0 + 1e-6 and pb == 1
    # Regression for 000002d6 L1 UPLIM bug: while PCM is still in 7/11, RELEASE_STANDSTILL goes high immediately while ACCEL_CMD
    # stays negative (<0) so 11 -> 8 never activates RH850's +1.05 m/s^3 launch ramp or poisons pcm_offset by +2.0.
    for cs in (7, 11):
      cmd, pb, rs = tick(True, cs, 0.6, False, -4.55, True)
      assert rs == 1 and cmd < 0.0 and pb == 1
    # Once PCM enters active state 8 on flat road: immediate positive drive command with PERMIT_BRAKING cleared (snappy launch)
    cmd, pb, rs = tick(True, 8, 0.6, False, -2.0, False)
    assert rs == 1 and cmd > 0.0 and pb == 0

    # Regression for reverted b0634231 uphill PB=1 bug: steep uphill launch must drop PB immediately and command positive drive force
    # (keeping PB=1 dropped VSC brakes anyway once ACCEL_NET > 0 while delaying drive torque ~95 ms and worsening rollback).
    for _ in range(40):
      tick(True, 8, -2.0, True, -2.0, True, pitch=0.12)
    cmd, pb, _ = tick(True, 8, 0.3, False, -2.0, True, pitch=0.12)
    assert pb == 0 and cmd > 0.5, (cmd, pb)

    # Regression for b0634231 downhill PB=0 latch bug (missing else): steep downhill gentle launch keeps PB=1 to ease off brakes,
    # drops PB=0 on a brief brisk request (1.5), and must recover PB=1 when the request drops back to gentle (0.2).
    for _ in range(40):
      tick(True, 8, -2.0, True, -2.0, True, pitch=-0.10)
    cmd, pb, _ = tick(True, 8, 0.2, False, -2.0, True, pitch=-0.10)
    assert pb == 1 and cmd < 0.0, (cmd, pb)
    _, pb, _ = tick(True, 8, 1.5, False, -2.0, True, pitch=-0.10)
    assert pb == 0
    _, pb, _ = tick(True, 8, 0.2, False, -2.0, True, pitch=-0.10)
    assert pb == 1

    # Regression for hybrid/Mirai/SecOC engage-at-stop deadlock: engaging directly into CRUISE_STATE==7 (skipping 11) must set
    # pcm_standstill_seen=True so reset_offset does not hold RELEASE_STANDSTILL=0 forever.
    ci_hyb = CarInterface(CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2, {0: {}, 1: {}, 2: {}},
                                                  [CarParams.CarFw(ecu=Ecu.hybrid)], False, False, False))
    ci_hyb.CS.out.standstill = True
    ci_hyb.CS.out.cruiseState.enabled = ci_hyb.CS.out.cruiseState.standstill = True
    ci_hyb.CS.pcm_acc_status = 7
    cc_hyb = CarControl()
    cc_hyb.enabled = cc_hyb.longActive = True
    cc_hyb.actuators.accel = -0.5
    cc_hyb.actuators.longControlState = CarControl.Actuators.LongControlState.stopping
    _, cans = ci_hyb.apply(cc_hyb.as_reader(), 0)
    rs = [(dat[3] >> 7) & 1 for addr, dat, _ in cans if addr == 0x343][0]
    assert rs == 1, rs

  def test_engage_no_surge(self):
    # Regression for Bug #1 (highway engagement surge up to +0.95 m/s^2 across 19/19 TSS2 platforms, seen on 000002d4 t=45.9 s):
    # disengaged readback used to poison pcm_offset = (NF - 50)/M (-0.45 on highway hybrids); seeding drag keeps cmd <= 0.1 on engage.
    for car, fw, nf in (
      (CAR.TOYOTA_COROLLA_TSS2, [], -300.0),
      (CAR.TOYOTA_RAV4_TSS2, [CarParams.CarFw(ecu=Ecu.hybrid)], -800.0),
    ):
      CI = CarInterface(CarInterface.get_params(car, {0: {}, 1: {}, 2: {}}, fw, False, False, False))
      t = 0
      for k in range(15):
        engaged = k >= 10
        CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = 25.0, 0.0, False
        CI.CS.out.cruiseState.enabled = engaged
        CI.CS.pcm_acc_status = 8 if engaged else 0
        CI.CS.pcm_neutral_force = nf
        CI.CS.pcm_accel_net = 0.03
        CI.CS.pcm_acc_braking = False
        CC = CarControl()
        CC.enabled = CC.longActive = engaged
        CC.actuators.accel = 0.0
        CC.orientationNED = [0.0, 0.0, 0.0]
        for _ in range(3):
          act, _ = CI.apply(CC.as_reader(), t)
          t += 10_000_000
        if k == 10:
          assert act.accel <= 0.1, (car, act.accel)

  def test_gas_override_clears_pb_and_no_release_jab(self):
    # Regression for the gas-override triple bug:
    # (1) PB must stay 0 during active gas override AND across the 1-tick gasPressed=False, longActive=False pipeline lag (k=14),
    #     preventing stale PB=1 brake jabs on pedal lift (seen on 6.7-24.6% of real releases / 26.6% of 100 Hz lifts).
    # (2) pcm_offset must remain slew-limited during override (reverting to unslewed snap drops k=15 act.accel from 1.20 -> 0.50).
    CI = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    t = 0
    for k in range(25):
      override = 10 <= k < 15
      # Include a 1-tick gasPressed=False, longActive=False pipeline lag on k=14
      gas_pressed = 10 <= k < 14
      CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = 15.0, 0.5, False
      CI.CS.gvc = 0.5
      CI.CS.out.cruiseState.enabled = True
      CI.CS.out.gasPressed = gas_pressed
      CI.CS.pcm_acc_status = 8
      CI.CS.pcm_neutral_force = -200.0
      # During override ACCEL_CMD jumps to 0 while PCM down-slews ACCEL_NET slowly (would snap pcm_offset high if unslewed)
      CI.CS.pcm_accel_net = 1.5 if k < 10 else max(1.5 - 0.12 * (k - 9), 0.1)
      CI.CS.pcm_acc_braking = False
      CC = CarControl()
      CC.enabled = True
      CC.longActive = not override
      CC.actuators.accel = 0.0 if override else 1.5
      CC.orientationNED = [0.0, 0.0, 0.0]
      pb = None
      for _ in range(3):
        act, cans = CI.apply(CC.as_reader(), t)
        t += 10_000_000
        for addr, dat, _ in cans:
          if addr == 0x343:
            pb = (dat[3] >> 6) & 1
      if override:
        assert pb == 0, k
      elif k == 15:
        assert act.accel > 1.0, act.accel

    # Regression for at_floor upward-slew deadlock during gas override (caught in staged audit; 8.9% of real overrides):
    # starting from negative pcm_offset (< no-brake floor) with PB=0 and ACCEL_CMD=0 must still track readback upward
    # because ACCEL_NET + brake_rebase >> no_brake_floor; without the readback gate, release surged to 0.589 (hence tight < 0.3 assertion).
    CI2 = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    t = 0
    for k in range(35):
      override = k >= 10
      CI2.CS.out.vEgo, CI2.CS.out.aEgo, CI2.CS.out.standstill = 1.0, 0.0, False
      CI2.CS.gvc = 0.0
      CI2.CS.out.cruiseState.enabled = True
      CI2.CS.out.gasPressed = override
      CI2.CS.pcm_acc_status = 8
      CI2.CS.pcm_neutral_force = 900.0
      CI2.CS.pcm_accel_net = -1.5 if k < 10 else 0.2
      CI2.CS.pcm_acc_braking = not override
      CC = CarControl()
      CC.enabled = True
      CC.longActive = not override
      CC.actuators.accel = 0.0 if override else -0.5
      CC.orientationNED = [0.0, 0.0, 0.0]
      for _ in range(3):
        CI2.apply(CC.as_reader(), t)
        t += 10_000_000
    # On release, command must not surge from stale negative pcm_offset
    CI2.CS.out.gasPressed = False
    CC.longActive = True
    CC.actuators.accel = 0.2
    act, _ = CI2.apply(CC.as_reader(), t)
    assert act.accel < 0.3, act.accel


class TestToyotaAngleControl(unittest.TestCase):
  def setUp(self):
    CP = cc.get_safety_CP()
    self.CI = CarInterface(CP)
    self.CI.update([])
    self.VM = VehicleModel(CP)
    self.params = CarControllerParams(CP)
    self.cp = CANParser(DBC[CAR.TOYOTA_RAV4_TSS2_2023][Bus.pt], [("STEERING_LTA", 50)], 0)

  def _steer(self, v_ego, wheel_angle, desired_angle, lat_active=True, steer_rate=0.0, angle_offset=0.0):
    self.CI.CS.out.vEgo = self.CI.CS.out.vEgoRaw = v_ego
    self.CI.CS.out.steeringAngleDeg = wheel_angle - angle_offset
    self.CI.CS.out.steeringAngleOffsetDeg = angle_offset
    self.CI.CS.out.steeringRateDeg = steer_rate
    CC = CarControl(latActive=lat_active, actuators=CarControl.Actuators(steeringAngleDeg=desired_angle)).as_reader()
    actuators, can_sends = self.CI.apply(CC)
    can_sends += self.CI.apply(CC)[1]  # one LTA message every two frames
    self.cp.update([(0, can_sends)])
    msg = self.cp.vl["STEERING_LTA"]
    self.assertEqual(msg["STEER_REQUEST"], msg["STEER_REQUEST_2"])
    self.assertAlmostEqual(msg["STEER_ANGLE_CMD"], actuators.steeringAngleDeg, delta=0.03)
    return bool(msg["STEER_REQUEST"]), msg["TORQUE_WIND_DOWN"], actuators.steeringAngleDeg

  def test_safety_param(self):
    self.assertTrue(self.CI.CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)

  def test_angle_rate(self):
    # speeding up lowers the lateral accel limit, the angle can't follow faster than the jerk limit
    last = 0.0
    for v_ego in [1] * 100 + [1 + i * 0.1 for i in range(240)]:
      angle = self._steer(v_ego, last, 95)[2]
      max_delta = min(get_max_angle_delta_vm(v_ego, self.VM, self.params), self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
      self.assertLessEqual(abs(angle - last), max_delta + 1e-3)
      last = angle
    self.assertGreater(last, 0)

  def test_steer_request(self):
    max_angle = get_max_angle_vm(25, self.VM, self.params)
    for i, (v_ego, angle, lat_active, offset, expected_req) in enumerate((
      (25, -max_angle - 0.1, True, 2.0, False),  # don't start past the lateral accel limit
      (25, max_angle - 0.1, True, 2.0, False),   # 1 frame to bring last_angle inside the limit
      (25, max_angle - 0.1, True, 2.0, True),    # engage once within limits
      (25, max_angle + 1.0, True, 2.0, True),    # keep steering once active
      (25, 0.0, False, 0.0, False),              # disengage cleanly
    )):
      req, wind_down, _ = self._steer(v_ego, angle, 0, lat_active=lat_active, angle_offset=offset)
      self.assertEqual(expected_req, req, f"message {i}")
      self.assertEqual(100 if expected_req else 0, wind_down, f"message {i}")

  def test_steer_rate_fault_avoidance(self):
    # drop steer request for 1 frame after 7 active 50 Hz frames at >= 100 deg/s, repeating while fast
    for sign in (-1, 1):
      self._steer(5, 0, 0, lat_active=False)
      self.assertTrue(self._steer(5, 0, 0)[0])
      for i in range(16):
        wheel_angle = sign * (10 + i * 10)  # covers unclamped (80 deg) and STEER_ANGLE_MAX-clamped (160 deg) drops
        req, wind_down, angle = self._steer(5, wheel_angle, 0, steer_rate=sign * cc.MAX_STEER_RATE)
        expected_req = (i + 1) % (cc.MAX_LTA_STEER_RATE_FRAMES + 1) != 0
        self.assertEqual(expected_req, req, (sign, i))
        self.assertEqual(100 if expected_req else 0, wind_down, (sign, i))
        if not expected_req:
          self.assertAlmostEqual(sign * min(abs(wheel_angle), self.params.ANGLE_LIMITS.STEER_ANGLE_MAX), angle, delta=1e-3)

  def test_steer_rate_drop_past_limit(self):
    # if the wheel moved past the lateral accel limit before a drop, don't re-engage until back within limits
    max_angle = get_max_angle_vm(25, self.VM, self.params)
    self.assertTrue(self._steer(25, 0, 0)[0])
    for _ in range(cc.MAX_LTA_STEER_RATE_FRAMES):
      self.assertTrue(self._steer(25, max_angle + 5, 0, steer_rate=cc.MAX_STEER_RATE)[0])
    for i, (angle, steer_rate, expected_req) in enumerate((
      (max_angle + 5, cc.MAX_STEER_RATE, False),  # 8th frame drops to measured angle (past max_angle)
      (max_angle + 5, 0.0, False),                # stays inactive while past limit
      (max_angle - 1, 0.0, False),                # 1 frame to bring last_angle inside the limit
      (max_angle - 1, 0.0, True),                 # re-engages cleanly
    )):
      req, wind_down, cmd = self._steer(25, angle, 0, steer_rate=steer_rate)
      self.assertEqual(expected_req, req, f"message {i}")
      self.assertEqual(100 if expected_req else 0, wind_down, f"message {i}")
      if not expected_req:
        self.assertAlmostEqual(angle, cmd, delta=1e-3)


class TestToyotaARS510Radar(unittest.TestCase):
  @staticmethod
  def _make_ri():
    from opendbc.can import CANPacker
    from opendbc.car.toyota.radar_interface import RadarInterface
    CP = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2_2023, {0: {}, 1: {}, 2: {}}, [], True, False, False)
    assert not CP.radarUnavailable
    return RadarInterface(CP), CANPacker('toyota_tss2_ars510')

  @staticmethod
  def _pack_acc(packer, cnt, ts_us, present=True, d_rel=40.0, y_rel=0.2, v_rel=-2.5, tid=3, lat_wrapped=False):
    from opendbc.car.toyota.radar_interface import _ars510_acc2_crc
    acc2_vals = {
      'COUNTER': cnt, 'LONG_DIST': d_rel if present else 0.0, 'LAT_DIST': y_rel if present else 0.0, 'PRESENT': int(present),
      'TRACKER_A': 0, 'TRACKER_B': 0, 'FLAGS_1': 0, 'IN_PATH': 0, 'IN_PATH_CANDIDATE': 0, 'IN_PATH_LEVEL': 0, 'FLAGS_2': 0,
    }
    acc2_vals['CHECK_BYTE'] = _ars510_acc2_crc(acc2_vals) ^ (0x14 if lat_wrapped else 0)
    return [
      packer.make_can_msg('ACC_TARGET_1', 1, {
        'COUNTER': cnt, 'STATE': 5 if present else 1, 'REL_SPEED': v_rel, 'TARGET_ID': tid if present else 63,
      }),
      packer.make_can_msg('ACC_TARGET_2', 1, acc2_vals),
      packer.make_can_msg('ACC_TARGET_3', 1, {
        'COUNTER': cnt, 'STATE': 1 if present else 2, 'PRESENT': int(present), 'TIMESTAMP': ts_us,
      }),
    ]

  @staticmethod
  def _pack_summary_burst(packer, ts_us, summaries, fault=0, cyc_cnt=0):
    frames = [packer.make_can_msg('RADAR_CYCLE', 1, {
      'SUMMARY_COUNT': len(summaries), 'TIMESTAMP': ts_us, 'CYCLE_COUNTER': cyc_cnt & 0xF,
    })]
    for idx, (info_name, pos_name) in enumerate((('TARGET_SUMMARY_A_INFO', 'TARGET_SUMMARY_A_POS'),
                                                 ('TARGET_SUMMARY_B_INFO', 'TARGET_SUMMARY_B_POS'))):
      if idx < len(summaries):
        tc, age, d_rel, y_rel = summaries[idx]
        frames.append(packer.make_can_msg(info_name, 1, {'SCORE': 98, 'AGE': age, 'TRACK_CODE': tc}))
        frames.append(packer.make_can_msg(pos_name, 1, {'LONG_DIST': d_rel, 'LAT_DIST': y_rel}))
      else:
        frames.append(packer.make_can_msg(info_name, 1, {'SCORE': 127, 'AGE': 127, 'TRACK_CODE': 63}))
        frames.append((0x192 + idx * 2, b'\x00\xff\x00\xff', 1))
    frames.append(packer.make_can_msg('EVENT_STATE', 1, {'RADAR_FAULT': fault}))
    return frames

  def test_acc_and_summary_tracks_and_dedup(self):
    ri, packer = self._make_ri()
    rr = None
    acc_tid = None
    sum_tid = None

    # Drive 8 radar cycles (60 ms each): ACC target @ 50m closing -4 m/s (also in summary A),
    # plus second moving car in summary B @ 30m opening +3 m/s.
    for k in range(8):
      t_ns = int((k + 1) * 60_000_000)
      ts_us = 1_000_000 + k * 60_000
      d_acc = 50.0 - 4.0 * (k * 0.06)
      d_sum = 30.0 + 3.0 * (k * 0.06)
      burst = self._pack_summary_burst(packer, ts_us, [(12, 10 + k, d_acc, 0.2), (25, 20 + k, d_sum, 3.6)], cyc_cnt=k * 3)
      acc = self._pack_acc(packer, k % 16, ts_us, present=True, d_rel=d_acc, y_rel=0.2, v_rel=-4.0, tid=7)
      rr = ri.update([(t_ns, burst + acc)])
      assert rr is not None
      assert not rr.errors.canError
      assert not rr.errors.radarUnavailableTemporary

    # Exactly 2 points: ACC target (deduped against summary A) + converged summary B
    assert len(rr.points) == 2
    by_y = sorted(rr.points, key=lambda p: p.yRel)
    assert abs(by_y[0].dRel - (50.0 - 4.0 * 7 * 0.06)) < 0.05
    assert abs(by_y[0].vRel - (-4.0)) < 0.01
    assert abs(by_y[1].dRel - (30.0 + 3.0 * 7 * 0.06)) < 0.15
    assert abs(by_y[1].vRel - 3.0) < 0.35
    acc_tid, sum_tid = by_y[0].trackId, by_y[1].trackId

    # Demote ACC target to summary-only: trackId stays continuous and Doppler vRel is preserved
    k = 8
    t_ns = int((k + 1) * 60_000_000)
    ts_us = 1_000_000 + k * 60_000
    d_acc = 50.0 - 4.0 * (k * 0.06)
    d_sum = 30.0 + 3.0 * (k * 0.06)
    burst = self._pack_summary_burst(packer, ts_us, [(12, 10 + k, d_acc, 0.2), (25, 20 + k, d_sum, 3.6)], cyc_cnt=k * 3)
    acc = self._pack_acc(packer, k % 16, ts_us, present=False)
    rr = ri.update([(t_ns, burst + acc)])
    assert rr is not None and len(rr.points) == 2
    by_y = sorted(rr.points, key=lambda p: p.yRel)
    assert by_y[0].trackId == acc_tid
    assert by_y[1].trackId == sum_tid
    assert abs(by_y[0].vRel - (-4.0)) < 0.25

  def test_fault_debounce_and_sentinel_rejected(self):
    ri, packer = self._make_ri()
    # Single power-up fault cycle is ignored; sentinel summary slots produce 0 points
    rr1 = ri.update([(60_000_000, self._pack_summary_burst(packer, 100_000, [], fault=1)
                      + self._pack_acc(packer, 0, 100_000, present=False))])
    assert rr1 is not None and not rr1.errors.radarUnavailableTemporary and len(rr1.points) == 0

    # Two consecutive fault cycles raise radarUnavailableTemporary
    rr2 = ri.update([(120_000_000, self._pack_summary_burst(packer, 160_000, [], fault=1)
                      + self._pack_acc(packer, 1, 160_000, present=False))])
    assert rr2 is not None and rr2.errors.radarUnavailableTemporary and len(rr2.points) == 0

  def test_acc_lat_wrap_unwraps_and_dedups(self):
    ri, packer = self._make_ri()
    rr = None
    # Target at +30.84 m left wraps in 0x237 to -10.12 m with CRC remainder 0x14;
    # must unwrap back to +30.84 m and deduplicate against the non-wrapping summary at +30.81 m.
    for k in range(6):
      t_ns = int((k + 1) * 60_000_000)
      ts_us = 1_000_000 + k * 60_000
      burst = self._pack_summary_burst(packer, ts_us, [(9, 15 + k, 55.69, 30.81)], cyc_cnt=k * 3)
      acc = self._pack_acc(packer, k % 16, ts_us, present=True, d_rel=55.7, y_rel=-10.12, v_rel=-1.0, tid=4, lat_wrapped=True)
      rr = ri.update([(t_ns, burst + acc)])
    assert rr is not None and len(rr.points) == 1
    assert abs(rr.points[0].yRel - 30.84) < 0.02

  def test_acc_stale_counter_wrap_rejected(self):
    ri, packer = self._make_ri()
    # Valid cycle at t=60 ms with counter 3
    rr1 = ri.update([(60_000_000, self._pack_acc(packer, 3, 100_000, present=True, d_rel=40.0, y_rel=0.0, v_rel=-2.0))])
    assert rr1 is not None and len(rr1.points) == 1

    # ACC_TARGET_2 stays at t=60 ms while 0x235 & 0x239 arrive 140 ms later with matching counter 3
    # (still within CANParser's 200 ms timeout, but beyond our 100 ms spread limit -> must be rejected).
    acc_fresh = self._pack_acc(packer, 3, 240_000, present=True, d_rel=30.0, y_rel=0.0, v_rel=-8.0)
    rr2 = ri.update([(200_000_000, [acc_fresh[0], acc_fresh[2]])])
    assert ri.rcp.can_valid and rr2 is None

    # Fresh complete set at t=220 ms succeeds
    acc_ok = self._pack_acc(packer, 4, 240_000, present=True, d_rel=30.0, y_rel=0.0, v_rel=-8.0)
    rr3 = ri.update([(220_000_000, acc_ok)])
    assert rr3 is not None and len(rr3.points) == 1 and abs(rr3.points[0].dRel - 30.0) < 0.05

  def test_high_closing_dedup_no_duplicate_track_id(self):
    ri, packer = self._make_ri()
    # Summary closes at -18 m/s; ACC arrives 60 ms ahead of last summary timestamp (1.08 m delta without propagation).
    rr = None
    for k in range(6):
      t_ns = int((k + 1) * 60_000_000)
      ts_sum = 1_000_000 + k * 60_000
      d_sum = 80.0 - 18.0 * (k * 0.06)
      burst = self._pack_summary_burst(packer, ts_sum, [(5, 10 + k, d_sum, 0.1)], cyc_cnt=k * 3)
      # ACC target at ts_sum + 60 ms (one cycle ahead) -> 1.08 m closer than raw summary d_sum
      ts_acc = ts_sum + 60_000
      acc = self._pack_acc(packer, k % 16, ts_acc, present=True, d_rel=d_sum - 1.08, y_rel=0.1, v_rel=-18.0, tid=2)
      rr = ri.update([(t_ns, burst + acc)])
      assert rr is not None
      tids = [p.trackId for p in rr.points]
      assert len(tids) == len(set(tids)), f"duplicate trackIds: {tids}"
    assert rr is not None and len(rr.points) == 1

  def test_summary_burst_split_across_acc_trigger(self):
    ri, packer = self._make_ri()
    rr = None
    # Split 0x190-0x196 across an intervening 0x239 ACC trigger; summary must still update cleanly.
    for k in range(6):
      t_ns = int((k + 1) * 60_000_000)
      ts_us = 1_000_000 + k * 60_000
      d_sum = 35.0 + 2.0 * (k * 0.06)
      burst = self._pack_summary_burst(packer, ts_us, [(11, 5 + k, d_sum, -3.5)], cyc_cnt=k * 3)
      acc = self._pack_acc(packer, (k * 2) % 16, ts_us, present=False)
      acc_repeat = self._pack_acc(packer, (k * 2 + 1) % 16, ts_us, present=False)
      ri.update([(t_ns, burst[:3] + acc)])
      ri.update([(t_ns + 2_000_000, burst[3:] + acc_repeat)])
      rr = ri.update([(t_ns + 20_000_000, self._pack_acc(packer, (k * 2 + 1) % 16, ts_us + 20_000, present=False))])
    assert rr is not None and len(rr.points) == 1
    assert abs(rr.points[0].dRel - (35.0 + 2.0 * 5 * 0.06)) < 0.25
    assert abs(rr.points[0].vRel - 2.0) < 0.35
