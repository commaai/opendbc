import unittest
import numpy as np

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
  """drives CarController.update() at 33 Hz against a stand-in PCM: ACCEL_NET = the command sent two control cycles
  earlier (as observed on non-SecOC TSS2) + offset"""
  def setUp(self):
    from opendbc.car.toyota.interface import CarInterface
    self.CI = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    assert self.CI.CP.openpilotLongitudinalControl
    self.t = 0
    self.sent = [0.0, 0.0]  # commands the controller output, oldest first

  def step(self, accel, stopping, v, standstill, pitch=0.0, offset=-0.5, acc_braking=True, active=True, turbine=None):
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.vEgo, CS.out.standstill = v, standstill
    CS.pcm_accel_net = self.sent[-2] + offset
    CS.pcm_acc_braking = acc_braking
    CS.turbine_speed = turbine
    CC = CarControl()
    CC.enabled = CC.longActive = active
    CC.actuators.accel = accel
    CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
    CC.orientationNED = [0.0, pitch, 0.0]
    for _ in range(3):  # ACC_CONTROL is computed every third frame
      actuators, cans = self.CI.apply(CC.as_reader(), self.t)
      self.t += 10_000_000
      for addr, dat, _ in cans:
        if addr == 0x343:  # ACC_CONTROL: RELEASE_STANDSTILL = 0 requests the PCM's standstill
          self.standstill_requested = not (dat[3] >> 7) & 1
    self.sent.append(actuators.accel)
    return actuators.accel, self.CI.CC.permit_braking

  def hold(self, offset=-0.5, frames=30, pitch=0.0):
    for _ in range(frames):
      out = self.step(-2.0, True, 0.0, True, offset=offset, pitch=pitch)
    return out

  def test_standstill_hold(self):
    # stopped and told to stay stopped: firm hold request with friction braking allowed
    accel, pb = self.hold()
    assert accel <= -2.0 + 1e-6 and pb

  def test_braking_requests_reach_the_car(self):
    for v in (3.0, 15.0, 30.0):
      for stopping in (True, False):
        accel, pb = self.step(-3.0, stopping, v, False, offset=0.0)
        assert abs(accel + 3.0) < 1e-5 and pb

  def test_stop_request_returns_to_hold(self):
    # mid-launch the planner stops again: the stopping request goes straight out, with friction braking allowed
    self.hold()
    self.step(0.3, False, 0.0, True)
    accel, pb = self.step(-0.5, True, 0.0, True)
    assert abs(accel + 0.5) < 1e-5 and pb

  def test_braking_permitted_right_after_accelerating(self):
    # the PCM adds nothing (offset 0); after a hard acceleration a braking request must permit friction braking at once
    # and keep it, which needs the ACCEL_NET readback lined up with the command it reflects
    for _ in range(20):
      self.step(2.0, False, 20.0, False, offset=0.0)
    for _ in range(4):
      accel, pb = self.step(-0.3, False, 20.0, False, offset=0.0)
      assert pb

  def test_braking_released_right_after_braking(self):
    # the mirror case: after hard braking, an acceleration request must stop permitting friction braking at once and
    # keep it off (a stale permit would brake against the request)
    for _ in range(20):
      self.step(-3.0, False, 20.0, False, offset=0.0)
    for _ in range(4):
      accel, pb = self.step(1.0, False, 20.0, False, offset=0.0)
      assert not pb

  def test_standstill_request_until_pcm_standstill(self):
    # at a stop, RELEASE_STANDSTILL goes to 0 and back to 1 when the PCM reports its standstill (11): leaving it zeroes the
    # offset the PCM froze at the stop, without releasing the hold
    req = []
    for k in range(14):
      self.CI.CS.pcm_acc_status = 11 if k == 6 else 8
      self.step(-2.0, True, 0.0, True)
      req.append(self.standstill_requested)
    assert req == [True] * 6 + [False] * 8

  def test_standstill_request_ends_at_go(self):
    self.CI.CS.pcm_acc_status = 8
    self.hold()
    assert self.standstill_requested
    self.step(0.5, False, 0.0, True, turbine=0.0)
    assert not self.standstill_requested

  def test_launch_lets_the_car_move(self):
    # asked to go from a stop, braking must not be permitted: with it the PCM stays in brake mode and the car doesn't move;
    # without it, it leaves brake mode within a couple of frames whatever its request
    for offset in (-0.2, -0.6, -1.2):
      self.setUp()
      self.hold(offset=offset)
      accel, pb = self.step(0.1, False, 0.0, True, offset=offset)
      assert accel > 0.0 and not pb and not self.standstill_requested

  def test_launch_gets_the_car_rolling(self):
    # a small launch request on a gas car after the PCM's offset was reset at the stop: its request must reach the level at
    # which the car starts rolling promptly (~0.4 s at 0.5-0.6; ~1 s below 0.3) until the turbine turns, then follow the plan
    self.hold(offset=0.0)
    accel, _ = self.step(0.1, False, 0.0, True, offset=0.0, turbine=0.0)
    assert accel >= 0.5
    accel, _ = self.step(0.1, False, 0.0, True, offset=0.0, acc_braking=False, turbine=150.0)
    assert abs(accel - 0.1) < 1e-6

  def test_hybrid_launch_follows_the_plan(self):
    # hybrids (no turbine speed) get going without a boost
    self.hold(offset=0.0)
    accel, pb = self.step(0.3, False, 0.0, True, offset=0.0, turbine=None)
    assert abs(accel - 0.3) < 1e-6 and not pb

  def test_commands_within_limits(self):
    import random
    from opendbc.car.toyota.values import CarControllerParams
    params = CarControllerParams(self.CI.CP)
    rng = random.Random(0)
    for _ in range(2000):
      v = rng.choice([0.0, rng.uniform(0, 3), rng.uniform(0, 40)])
      accel, _ = self.step(rng.uniform(-5, 5), rng.random() < 0.3, v, v == 0.0, pitch=rng.uniform(-0.15, 0.15),
                           offset=rng.uniform(-2, 2), acc_braking=rng.random() < 0.5,
                           active=rng.random() < 0.9, turbine=rng.choice([None, 0.0, 300.0]))
      assert params.ACCEL_MIN - 1e-6 <= accel <= params.ACCEL_MAX + 1e-6


class TestToyotaPCMModel(unittest.TestCase):
  """the Corolla TSS2 whose engine ECU (896630ZG5000) we have the PCM law for, driven against a stand-in PCM:
  force / mass = command sent two control cycles earlier + integrator + road load + creep; ACCEL_NET = that - rebase"""
  def setUp(self):
    from opendbc.car.structs import CarParams
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota import carcontroller as cc
    self.cc = cc
    CP = CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2)
    CP.carFw = [CarParams.CarFw(ecu=CarParams.Ecu.engine, fwVersion=cc.PCM_MODEL_FW[0], address=0x700)]
    self.CI = CarInterface(CP)
    assert self.CI.CC.pcm_model
    self.t = 0
    self.sent = [0.0, 0.0]

  def ff(self, v):
    return float(np.interp(v, self.cc.PCM_ROAD_LOAD_BP, self.cc.PCM_ROAD_LOAD_V) + np.interp(v, self.cc.PCM_CREEP_BP, self.cc.PCM_CREEP_V))

  def step(self, accel, v, integrator=0.0, a_ego=None, stopping=False, pitch=0.0, braking=False, neutral_force=0.0, turbine=None):
    """returns the PCM's force request over its mass after this step (what the powertrain acts on), and PERMIT_BRAKING"""
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.vEgo, CS.out.standstill = v, v == 0.0
    CS.out.aEgo = accel if a_ego is None else a_ego
    CS.pcm_acc_braking, CS.pcm_neutral_force, CS.turbine_speed = braking, neutral_force, turbine
    rebase = self.CI.CC.rebase if not (braking and not self.CI.CC.pcm_acc_braking) else (neutral_force - 100.) / self.cc.PCM_MASS
    CS.pcm_accel_net = self.sent[-2] + integrator + self.ff(v) - rebase
    CC = CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = accel
    CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
    CC.orientationNED = [0.0, pitch, 0.0]
    for _ in range(3):
      actuators, _ = self.CI.apply(CC.as_reader(), self.t)
      self.t += 10_000_000
    self.sent.append(actuators.accel)
    return actuators.accel + integrator + self.ff(v), self.CI.CC.permit_braking

  def test_pcm_integrator_cancelled(self):
    # whatever the PCM's integrator holds (wound up after a launch, or dragging after a stop), the request reaching the
    # powertrain settles to the plan plus the PCM's own road-load and creep terms
    for integrator in (-1.0, 0.0, 0.8):
      self.setUp()
      for _ in range(60):
        force, _ = self.step(0.5, 15.0, integrator=integrator)
      assert abs(force - (0.5 + self.ff(15.0))) < 0.02, (integrator, force)

  def test_launch_after_hard_stop(self):
    # the PCM froze a large negative integrator at the stop: the launch request still reaches the powertrain in full,
    # without passing through the PCM's standstill
    for _ in range(40):
      self.step(-2.0, 0.0, integrator=-1.2, stopping=True)
    force, pb = self.step(0.3, 0.0, integrator=-1.2, turbine=0.0)
    assert force >= 0.3 + self.cc.LAUNCH_ROLL_BOOST + self.ff(0.0) - 0.02 and not pb

  def test_walking_pace_braking_beats_creep(self):
    # braking at walking pace asks for extra braking to cover the idle creep; none once the car is past it
    for _ in range(30):
      slow, pb = self.step(-0.5, 0.5, braking=True, neutral_force=1200.)
    assert slow <= -0.5 + self.ff(0.5) - 0.5 and pb
    self.setUp()
    for _ in range(30):
      fast, _ = self.step(-0.5, 5.0, braking=True)
    assert abs(fast - (-0.5 + self.ff(5.0))) < 0.02

  def test_corrects_a_persistent_shortfall(self):
    # the car delivers 0.3 less than asked (wrong road load, headwind): the request rises to make up for it
    force = None
    for _ in range(400):
      req = 0.0 if force is None else force - self.ff(20.0)
      force, _ = self.step(0.0, 20.0, a_ego=req - 0.3)
    assert abs((force - self.ff(20.0)) - 0.3) < 0.05

  def test_brake_mode_rebase_does_not_move_the_request(self):
    # ACCEL_NET jumps when the PCM rebases at the start of brake mode; the request we cause must not
    for _ in range(40):
      before, _ = self.step(-1.0, 10.0, integrator=0.2)
    for _ in range(5):
      after, _ = self.step(-1.0, 10.0, integrator=0.2, braking=True, neutral_force=-400.)
    assert abs(after - before) < 0.02

  def test_pcm_standstill_exit_followed_at_once(self):
    # leaving its standstill (11 -> 8, e.g. RES after engaging at a stop) the PCM's integrator jumps: the request we cause
    # must not lag it
    self.CI.CS.pcm_acc_status = 11
    for _ in range(40):
      self.step(-2.0, 0.0, integrator=-1.2, stopping=True)
    self.CI.CS.pcm_acc_status = 8
    for _ in range(3):  # the jump shows up in the readback two control cycles later
      force, _ = self.step(0.5, 0.0, integrator=0.3, turbine=0.0)
    assert abs(force - (0.5 + self.cc.LAUNCH_ROLL_BOOST + self.ff(0.0))) < 0.02, force

  def test_commands_within_limits(self):
    import random
    from opendbc.car.toyota.values import CarControllerParams
    params = CarControllerParams(self.CI.CP)
    rng = random.Random(0)
    for _ in range(2000):
      v = rng.choice([0.0, rng.uniform(0, 3), rng.uniform(0, 40)])
      self.CI.CS.pcm_acc_status = rng.choice([8, 8, 8, 11, 7])
      self.step(rng.uniform(-5, 5), v, integrator=rng.uniform(-2, 2), a_ego=rng.uniform(-4, 4), stopping=rng.random() < 0.3,
                pitch=rng.uniform(-0.15, 0.15), braking=rng.random() < 0.5, neutral_force=rng.uniform(-800, 1400),
                turbine=rng.choice([None, 0.0, 300.0]))
      assert params.ACCEL_MIN - 1e-6 <= self.sent[-1] <= params.ACCEL_MAX + 1e-6
