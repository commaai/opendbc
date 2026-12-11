import math
import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.structs import CarControl, CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.toyota import carcontroller as cc
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, DBC, CarControllerParams, ToyotaFlags, FW_QUERY_CONFIG, PLATFORM_CODE_ECUS, \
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

  def test_longitudinal_config(self):
    # Every TSS2 platform must have a measured PCM mass entry, and every SecOC platform a NEUTRAL_FORCE table
    for car_model in CAR:
      if car_model.config.flags & ToyotaFlags.TSS2:
        assert car_model in cc.PCM_MASS_BY_CAR, f"missing PCM_MASS_BY_CAR entry for {car_model}"
      if car_model.config.flags & ToyotaFlags.SECOC:
        assert car_model in cc.SECOC_NEUTRAL_FORCE_V, f"missing SECOC_NEUTRAL_FORCE_V entry for {car_model}"
        assert len(cc.SECOC_NEUTRAL_FORCE_V[car_model]) == len(cc.SECOC_NEUTRAL_FORCE_BP)

    # Hybrid detection (via Ecu.hybrid or CAN fallback 0x2C9 / SecOC 0x127) and actuator delay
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


class TestToyotaLongitudinal(unittest.TestCase):
  """Black-box regression tests for Toyota longitudinal CAN parsing, limits, and standstill/engage safety."""
  def test_can_longitudinal_parsing(self):
    # Non-SecOC hybrid reads NEUTRAL_FORCE from 0x2C9 even when 0x1D2 is 0; Mirai reads 0x1D2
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

    cp_mirai = CarInterface.get_params(CAR.TOYOTA_MIRAI, {0: {}, 1: {}, 2: {}},
                                       [CarParams.CarFw(ecu=Ecu.hybrid)], False, False, False)
    ci_mirai = CarInterface(cp_mirai)
    _, dat_m, _ = CANPacker(DBC[CAR.TOYOTA_MIRAI][Bus.pt]).make_can_msg("PCM_CRUISE", 0, {"NEUTRAL_FORCE": -640})
    for ts in (0, 10_000_000):
      ci_mirai.update([(ts, [(0x1D2, dat_m, 0)])])
    assert abs(ci_mirai.CS.pcm_neutral_force - (-640.0)) < 1e-3

    # SecOC reads ACCEL_NET, ACC_BRAKING & CRUISE_ACTIVE from 0x177 (PCM_CRUISE_3) and GVC from 0x1A1 (VSC1S07)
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

    # Engaged in PCM standstill (state 7): firm hold with PERMIT_BRAKING on
    for _ in range(15):
      cmd, pb, _ = tick(True, 7, -0.5, True, -4.55, True)
    assert cmd <= -2.0 + 1e-6 and pb == 1
    # Launch request while PCM is still in standstill (7 -> 11): RELEASE_STANDSTILL goes high while command stays negative
    for cs in (7, 11):
      cmd, pb, rs = tick(True, cs, 0.6, False, -4.55, True)
      assert rs == 1 and cmd < 0.0 and pb == 1
    # Once PCM enters active state 8 on flat road: positive command with PERMIT_BRAKING cleared
    cmd, pb, rs = tick(True, 8, 0.6, False, -2.0, False)
    assert rs == 1 and cmd > 0.0 and pb == 0

    # Steep uphill launch drops PERMIT_BRAKING immediately and commands positive drive force
    for _ in range(40):
      tick(True, 8, -2.0, True, -2.0, True, pitch=0.12)
    cmd, pb, _ = tick(True, 8, 0.3, False, -2.0, True, pitch=0.12)
    assert pb == 0 and cmd > 0.5, (cmd, pb)

    # Steep downhill gentle launch keeps PERMIT_BRAKING on (and recovers it after a brief positive spike)
    for _ in range(40):
      tick(True, 8, -2.0, True, -2.0, True, pitch=-0.10)
    cmd, pb, _ = tick(True, 8, 0.2, False, -2.0, True, pitch=-0.10)
    assert pb == 1 and cmd < 0.0, (cmd, pb)
    _, pb, _ = tick(True, 8, 1.5, False, -2.0, True, pitch=-0.10)
    assert pb == 0
    _, pb, _ = tick(True, 8, 0.2, False, -2.0, True, pitch=-0.10)
    assert pb == 1

    # Hybrid engaging directly into PCM standstill (state 7) must not hold RELEASE_STANDSTILL=0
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
      # During override ACCEL_CMD jumps to 0 while PCM down-slews ACCEL_NET slowly (would snap pcm_addition high if unslewed)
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

    # Gas override starting from negative pcm_addition (< no-brake floor) must still track readback upward (no deadlock)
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
    # On release, command must not surge from stale negative pcm_addition
    CI2.CS.out.gasPressed = False
    CC.longActive = True
    CC.actuators.accel = 0.2
    act, _ = CI2.apply(CC.as_reader(), t)
    assert act.accel < 0.3, act.accel
