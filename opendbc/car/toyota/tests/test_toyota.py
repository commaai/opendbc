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
    # mid-launch, still stopped, the planner stops again: straight back to the hold, with friction braking allowed
    self.hold()
    self.step(0.3, False, 0.0, True)
    accel, pb = self.step(-0.5, True, 0.0, True)
    assert accel <= -2.0 + 1e-6 and pb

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
  force / mass = command sent two control cycles earlier + its integrator + road load + creep (decoded tables);
  ACCEL_NET = that - rebase. Returns the force request: what the powertrain acts on."""
  ROAD_LOAD = ([0., 8.33, 16.67, 25., 33.33], [0.087, 0.099, 0.154, 0.253, 0.394])
  CREEP = ([0., 1.11, 2.22, 3.33, 4.44], [-0.521, -0.456, -0.196, -0.065, 0.])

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
    self.pb_sent = [True, True]  # PERMIT_BRAKING sent with each command

  def pcm_terms(self, v):
    return float(np.interp(v, *self.ROAD_LOAD) + np.interp(v, *self.CREEP))

  def need(self, v, slowing):
    return float(np.interp(v, self.cc.NEED_BP, self.cc.NEED_SLOWING_V if slowing else self.cc.NEED_DRIVING_V))

  def boost(self, request):
    return float(np.clip(self.cc.LAUNCH_BOOST_GAIN * (request - self.cc.LAUNCH_BOOST_FROM), 0., self.cc.LAUNCH_BOOST_MAX))

  def test_launch_boost_by_request(self):
    # small launch requests get no boost (the released creep is already more than they ask); large ones up to the max
    for req, expect in ((0.2, 0.0), (0.4, 0.0), (0.75, 0.42), (1.0, 0.72), (2.0, 0.75)):
      self.setUp()
      for _ in range(40):
        self.step(-2.0, 0.0, stopping=True)
      force, _ = self.step(req, 0.0, turbine=0.0)
      assert abs(force - min(req + expect, 2.0 + self.pcm_terms(0.0))) < 0.02, (req, force)

  def test_launch_boost_fades_after_wheels_turn(self):
    # the boost holds until the wheels turn (whatever the turbine does), then fades out over LAUNCH_BOOST_FADE
    # (0.75: 1.0 plus its boost would hit ACCEL_MAX while cancelling the stand-in PCM's creep at a standstill)
    def launch(fade):
      self.setUp()
      self.cc.LAUNCH_BOOST_FADE = fade
      for _ in range(40):
        self.step(-2.0, 0.0, stopping=True)
      out = [self.step(0.75, 0.0, turbine=150.0)[0]]
      return out + [self.step(0.75, 0.3, turbine=150.0)[0] for _ in range(round(1.5 / 0.03))]
    fade = self.cc.LAUNCH_BOOST_FADE
    try:
      extra = np.array(launch(fade)) - np.array(launch(1e-6))  # vs the boost ending as the wheels turn
    finally:
      self.cc.LAUNCH_BOOST_FADE = fade
    n = round(fade / 0.03)
    # (the first frames after the wheels turn are held by the command's fall-rate limit in both runs)
    assert abs(extra[0]) < 1e-6 and np.all(extra[1:n + 1] <= self.boost(0.75) + 1e-6)
    assert abs(extra[n // 2] - self.boost(0.75) / 2) < 0.03, extra[n // 2]
    assert np.all(np.abs(extra[n + 4:]) < 1e-6)  # (braking permission settles a couple of frames after the boost ends)
    # and it ends at once if the plan stops asking to go
    self.setUp()
    for _ in range(40):
      self.step(-2.0, 0.0, stopping=True)
    self.step(1.0, 0.0)
    self.step(1.0, 0.3)
    assert self.CI.CC.launch_moving_t is not None
    self.step(-0.5, 0.3)
    assert self.CI.CC.launch_moving_t is None

  def body(self, a_ego):
    # pitch reads the body's squat/dive as grade; with a flat road the controller takes it out
    return float(self.cc.GRADE_SCALE * 9.81 * np.sin(-self.cc.BODY_PITCH * a_ego))

  def step(self, accel, v, integrator=0.0, a_ego=None, stopping=False, pitch=0.0, braking=False, neutral_force=0.0, turbine=None, gvc=None):
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.vEgo, CS.out.standstill = v, v == 0.0
    CS.out.aEgo = (accel if v > 0.0 else 0.0) if a_ego is None else a_ego
    CS.gvc = CS.out.aEgo if gvc is None else gvc
    CS.pcm_acc_braking, CS.pcm_neutral_force, CS.turbine_speed = braking, neutral_force, turbine
    CS.out.cruiseState.enabled = True
    rebase = self.CI.CC.rebase if not (braking and not self.CI.CC.pcm_acc_braking) else (neutral_force - 100.) / self.cc.PCM_MASS
    force = self.sent[-2] + integrator + self.pcm_terms(v)
    if not self.pb_sent[-2]:  # braking not permitted: the PCM asks for no less than NEUTRAL_FORCE - 600 N
      force = max(force, (neutral_force - self.cc.PCM_NO_BRAKE_FLOOR) / self.cc.PCM_MASS)
    CS.pcm_accel_net = force - rebase
    CC = CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = accel
    CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
    CC.orientationNED = [0.0, pitch, 0.0]
    for _ in range(3):
      actuators, _ = self.CI.apply(CC.as_reader(), self.t)
      self.t += 10_000_000
    self.sent.append(actuators.accel)
    self.pb_sent.append(self.CI.CC.permit_braking)
    return actuators.accel + integrator + self.pcm_terms(v), self.CI.CC.permit_braking

  def test_rebase_read_back_while_disengaged(self):
    # disengaged, the PCM asks for NEUTRAL_FORCE - 50 N, so its rebase reads back before the first brake mode start
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.cruiseState.enabled, CS.pcm_acc_braking, CS.pcm_neutral_force, CS.pcm_accel_net = False, False, 900., 0.2
    self.CI.apply(CarControl().as_reader(), self.t)
    assert abs(self.CI.CC.rebase - ((900. - 50.) / self.cc.PCM_MASS - 0.2)) < 1e-6

  def test_braking_kept_through_a_request_jump(self):
    # 000002cd 1361 s: crept after a stop to 0.4 m/s, then the plan left stopping and its request jumped -1.7 -> -0.14.
    # We still want far less force than the idle creep gives, so braking must stay permitted
    for _ in range(30):
      self.step(-1.7, 0.4, braking=True, neutral_force=1250., stopping=True)
    for _ in range(60):
      _, pb = self.step(-0.14, 0.4, braking=True, neutral_force=1250.)
      assert pb

  def test_braking_returns_after_driving(self):
    # driving at walking pace with more than the creep asked for (braking off: the PCM floors its force), then a braking
    # request: braking comes back as soon as the command (falling at the PCM's rate) takes the force below the creep's,
    # stays, and the command doesn't run away chasing the floored readback
    for _ in range(40):
      _, pb = self.step(1.2, 0.5, neutral_force=1250.)
    assert not pb
    pbs = []
    for _ in range(60):
      force, pb = self.step(-0.3, 0.5, neutral_force=1250., braking=len(pbs) > 3 and all(pbs[-3:]))
      pbs.append(pb)
    first = pbs.index(True)
    assert first <= round(0.5 / 0.03) and all(pbs[first:]), pbs
    assert force < 0.5 and self.sent[-1] > -2.0, (force, self.sent[-1])

  def test_no_braking_while_driving_above_creep(self):
    # cruising and asking for more than the powertrain gives on its own: no friction braking
    for v, nf in ((15.0, -400.), (1.5, 900.)):
      self.setUp()
      for _ in range(40):
        _, pb = self.step(0.3 + nf / 1534., v, neutral_force=nf)
      assert not pb, v

  def test_pcm_additions_cancelled(self):
    # whatever the PCM adds (its integrator wound up or dragging, its road-load and creep terms), the force request
    # settles to the plan plus what the car needs at that speed
    for integrator in (-1.0, 0.0, 0.8):
      for v in (0.5, 3.0, 15.0):
        self.setUp()
        for _ in range(60):
          force, _ = self.step(0.5, v, integrator=integrator)
        assert abs(force - (0.5 + self.need(v, False) + self.body(0.5))) < 0.02, (integrator, v, force)

  def test_hold_command(self):
    # held at a stop: we send the hold itself, without cancelling what the PCM adds (it drops that when it leaves its
    # standstill, and the brakes must stay on then)
    for _ in range(40):
      force, pb = self.step(-2.0, 0.0, integrator=-0.4, stopping=True)
    assert abs(self.sent[-1] - self.cc.STANDSTILL_ACCEL) < 0.02 and pb

  def test_hold_at_stop_is_firm(self):
    # just stopped, the plan's request still ramping down (about -0.7) and the PCM adding braking we'd cancel:
    # still head for the full hold, so the brakes stay on when the PCM drops what it added
    for _ in range(10):
      self.step(-0.6, 0.3, integrator=-0.8, stopping=True, braking=True, neutral_force=1500.)
    for _ in range(20):
      _, pb = self.step(-0.7, 0.0, integrator=-0.8, stopping=True, braking=True, neutral_force=1500.)
    assert self.sent[-1] <= self.cc.STANDSTILL_ACCEL + 1e-6 and pb
    _, pb = self.step(0.0, 0.0, integrator=-0.8, braking=True, neutral_force=1500.)  # not asking to go: still held
    assert self.sent[-1] <= self.cc.STANDSTILL_ACCEL + 1e-6 and pb

  def test_launch_after_stop(self):
    # whatever the PCM added while held (its frozen integrator, creep terms), the launch request reaches the powertrain
    # in full, as long as cancelling it fits under ACCEL_MAX
    for _ in range(40):
      self.step(-2.0, 0.0, integrator=-0.6, stopping=True)
    force, pb = self.step(0.6, 0.0, integrator=-0.6, turbine=0.0)
    assert force >= 0.6 + self.boost(0.6) - 0.02 and not pb

  def test_slowing_at_walking_pace_beats_creep(self):
    # slowing at walking pace asks for the extra braking the idle creep needs; driving at the same speed doesn't
    for _ in range(30):
      slow, pb = self.step(-0.5, 0.5, braking=True, neutral_force=1200.)
    assert abs(slow - (-0.5 + self.need(0.5, True) + self.body(-0.5))) < 0.02 and slow < -1.0 and pb
    self.setUp()
    for _ in range(30):
      drive, _ = self.step(0.3, 0.5)
    assert abs(drive - (0.3 + self.need(0.5, False) + self.body(0.3))) < 0.02

  def test_corrects_a_persistent_shortfall(self):
    # the car delivers 0.3 less than the force request beyond its need (wrong road load, headwind): the request rises
    force = None
    for _ in range(600):
      a_ego = 0.0 if force is None else force - self.need(20.0, False) - 0.3
      force, _ = self.step(0.0, 20.0, a_ego=a_ego)
    assert abs((force - self.need(20.0, False)) - 0.3) < 0.05

  def test_integrator_measurement(self):
    # near a stop the integrator follows GVC, not aEgo, which spikes when the wheel sensors register; at speed, aEgo
    for _ in range(100):
      self.step(0.5, 0.5, a_ego=2.0, gvc=0.5)
    assert abs(self.CI.CC.accel_i) < 0.02
    self.setUp()
    for _ in range(100):
      self.step(0.5, 10.0, a_ego=0.5, gvc=2.0)
    assert abs(self.CI.CC.accel_i) < 0.02

  def test_integrator_cleared_at_stops(self):
    for _ in range(300):
      self.step(0.0, 10.0, a_ego=-0.3)   # builds up
    assert self.CI.CC.accel_i > 0.5
    self.step(-2.0, 0.0, stopping=True)
    assert self.CI.CC.accel_i == 0.0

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
    assert abs(force - (0.5 + self.boost(0.5))) < 0.02, force

  def test_runs_on_the_real_car_state(self):
    # the car state parsed from CAN (not set by hand) has everything this path reads
    from opendbc.car.structs import CarControl
    from opendbc.car.toyota.interface import CarInterface
    CI = CarInterface(self.CI.CP)
    for t in range(300):
      CI.update([])
      CC = CarControl()
      CC.enabled = CC.longActive = t > 50
      CC.actuators.accel = 0.5
      CC.orientationNED = [0.0, 0.0, 0.0]
      CI.apply(CC.as_reader(), t * 10_000_000)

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
