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


class TestToyotaLegacyLongitudinal(unittest.TestCase):
  """Verifies the restored master legacy longitudinal path on real TSS-P and SecOC platforms."""
  def _make_ci(self, car, alpha_long=False, force_op_long=False):
    from opendbc.car.toyota.interface import CarInterface
    CP = CarInterface.get_params(car, {0: {}, 1: {}, 2: {}}, [], alpha_long, False, False)
    if force_op_long:
      CP.openpilotLongitudinalControl = True
    CI = CarInterface(CP)
    assert CI.CP.openpilotLongitudinalControl and not CI.CC.pcm_model
    return CI

  def _step(self, CI, t, accel, stopping, v, standstill, pitch=0.0, a_ego=0.0, active=True):
    from opendbc.car.structs import CarControl
    CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = v, a_ego, standstill
    CI.CS.gvc = a_ego
    if CI.CP.flags & ToyotaFlags.SECOC.value:
      CI.CS.secoc_synchronization = {'TRIP_CNT': 0, 'RESET_CNT': 0, 'AUTHENTICATOR': 0}
      CI.CC.secoc_key = b'\x00' * 16
    CC = CarControl()
    CC.enabled = CC.longActive = active
    CC.actuators.accel = accel
    CC.actuators.longControlState = CarControl.Actuators.LongControlState.stopping if stopping else CarControl.Actuators.LongControlState.pid
    CC.orientationNED = [0.0, pitch, 0.0]
    standstill_req = False
    for _ in range(3):
      actuators, cans = CI.apply(CC.as_reader(), t)
      t += 10_000_000
      for addr, dat, _ in cans:
        if addr == 0x343:
          standstill_req = not (dat[3] >> 7) & 1
    return t, actuators.accel, CI.CC.permit_braking, standstill_req

  def test_secoc_and_tssp_use_master_legacy_path(self):
    # SecOC RAV4 Prime (alpha_long) and TSS-P Corolla (DSU-unplugged) both run the legacy PID with +/-4 m/s^3 rate limit and no reset_offset pulse
    for car, alpha, force_op in [(CAR.TOYOTA_RAV4_PRIME, True, False), (CAR.TOYOTA_COROLLA, False, True)]:
      CI = self._make_ci(car, alpha_long=alpha, force_op_long=force_op)
      t = 0
      # Rate limit caps single-cycle step from 0 to -3.0 at -4.0 * 0.03 = -0.12 m/s^2 (plus small PID)
      t, acc, pb, sreq = self._step(CI, t, -3.0, False, 15.0, False, a_ego=0.0)
      assert -0.25 < acc < -0.10 and pb and not sreq, (car, acc, pb, sreq)
      # Stopped with stopping=True does NOT pulse RELEASE_STANDSTILL = 0 (unlike pcm_model's reset_offset)
      CI.CS.pcm_acc_status = 8
      t, acc, pb, sreq = self._step(CI, t, -0.5, True, 0.0, True)
      assert pb and not sreq, (car, acc, pb, sreq)
      # Downhill pitch keeps PERMIT_BRAKING on when net_acceleration_request_min < 0.2
      for _ in range(100):
        t, acc, pb, _ = self._step(CI, t, 0.4, False, 20.0, False, pitch=-0.05, a_ego=0.4)
      assert pb, (car, pb)

  def test_commands_within_limits(self):
    import random
    from opendbc.car.toyota.values import CarControllerParams
    for car, alpha, force_op in [(CAR.TOYOTA_RAV4_PRIME, True, False), (CAR.TOYOTA_COROLLA, False, True)]:
      CI = self._make_ci(car, alpha_long=alpha, force_op_long=force_op)
      params = CarControllerParams(CI.CP)
      rng = random.Random(0)
      t = 0
      for _ in range(500):
        v = rng.choice([0.0, rng.uniform(0, 3), rng.uniform(0, 40)])
        t, accel, _, _ = self._step(CI, t, rng.uniform(-5, 5), rng.random() < 0.3, v, v == 0.0,
                                    pitch=rng.uniform(-0.15, 0.15), a_ego=rng.uniform(-3, 3),
                                    active=rng.random() < 0.9)
        assert params.ACCEL_MIN - 1e-6 <= accel <= params.ACCEL_MAX + 1e-6


class TestToyotaPCMModel(unittest.TestCase):
  """the Corolla TSS2 whose engine ECU (896630ZG5000) we have the PCM law for, driven against a stand-in PCM:
  force / mass = command sent two control cycles earlier + its integrator + road load + creep (decoded tables);
  ACCEL_NET = that - rebase. Returns the force request: what the powertrain acts on."""
  ROAD_LOAD = ([0., 8.33, 16.67, 25., 33.33], [0.087, 0.099, 0.154, 0.253, 0.394])
  CREEP = ([0., 1.11, 2.22, 3.33, 4.44], [-0.521, -0.456, -0.196, -0.065, 0.])

  def setUp(self):
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota import carcontroller as cc
    self.cc = cc
    CP = CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2)
    self.CI = CarInterface(CP)
    assert self.CI.CC.pcm_model
    self.t = 0
    self.sent = [0.0, 0.0]
    self.pb_sent = [True, True]  # PERMIT_BRAKING sent with each command

  def pcm_terms(self, v):
    return float(np.interp(v, *self.ROAD_LOAD) + np.interp(v, *self.CREEP))

  def drag(self, v):
    return self.cc.DRAG_C2 * v * v

  def drive_force(self, a_req, v):
    gd = float(np.interp(v, self.cc.DRIVE_GAIN_BP, self.CI.CC.drive_gain_v))
    return a_req / gd

  def brake_net(self, a_req, v, neutral_force=0.0):
    gd = float(np.interp(v, self.cc.DRIVE_GAIN_BP, self.CI.CC.drive_gain_v))
    a_neut = gd * (neutral_force / self.CI.CC.pcm_mass - self.CI.CC.pcm_brake_entry)
    return a_req - a_neut

  def test_low_speed_drive_gain_inverse(self):
    # small launch requests get an initial lead boost and then settle smoothly to 1/g_d(v) without a launch timer
    for req in (0.25, 0.5, 0.75, 1.0):
      self.setUp()
      for _ in range(40):
        self.step(-2.0, 0.0, stopping=True)
      f_init, pb = self.step(req, 0.0, turbine=0.0)
      expected = self.drive_force(req + self.drag(0.0), 0.0)
      expected = min(expected, 2.0 + self.pcm_terms(0.0))
      assert f_init > expected and not pb, (req, f_init, expected)
      for _ in range(30):
        force, pb = self.step(req, 0.0, turbine=0.0)
      assert abs(force - expected) < 0.03 and not pb, (req, force, expected)
    # as speed rises, gain approaches 1.0 smoothly (no step drop when wheels turn)
    self.setUp()
    for _ in range(40):
      self.step(-2.0, 0.0, stopping=True)
    for _ in range(25):
      f0, _ = self.step(0.8, 0.0)
    f1, _ = self.step(0.8, 0.3, a_ego=0.8)
    for _ in range(25):
      f2, _ = self.step(0.8, 3.0, a_ego=0.8)
    assert f0 > f2 + 0.15 and abs(f1 - f0) < 0.15, (f0, f1, f2)

  def test_brake_mode_targets_accel_net_independent_of_rebase(self):
    # in brake mode, VSC friction brakes follow ACCEL_NET (= F - rebase), so entering brake mode at speed (low rebase)
    # vs at walking pace (high rebase) must produce the same ACCEL_NET at 0.5 m/s
    nets = []
    for entry_nf in (-100., 1200.):
      self.setUp()
      # enter brake mode at entry_nf to latch rebase = (entry_nf - 100) / K
      self.step(-0.5, 5.0, braking=True, neutral_force=entry_nf)
      for _ in range(40):
        force, pb = self.step(-0.5, 0.5, braking=True, neutral_force=1200.)
      nets.append(force - self.CI.CC.rebase)
      assert pb
    assert abs(nets[0] - nets[1]) < 0.02, nets
    expected_net = self.brake_net(-0.5 + self.drag(0.5) + self.body(-0.5), 0.5, neutral_force=1200.)
    assert abs(nets[0] - expected_net) < 0.03, (nets[0], expected_net)

  def test_imc_no_windup_on_reversal_or_saturation(self):
    # command saturated at ACCEL_MAX: anti-windup prevents accel_i from winding up positive
    for _ in range(40):
      self.step(2.0, 2.0, integrator=-1.5, a_ego=0.5)
    assert self.CI.CC.accel_i < 0.05, self.CI.CC.accel_i
    # drive -> brake reversal: a_exp lags smoothly with brake-apply tau, so accel_i doesn't wind to -1
    self.setUp()
    for _ in range(40):
      self.step(1.0, 15.0, a_ego=1.0)
    for k in range(25):  # 0.75 s of realistic slow braking response
      a_real = 1.0 - 2.0 * min(k / 25.0, 1.0)
      self.step(-1.0, 15.0, a_ego=a_real, braking=(k >= 5), neutral_force=-100.)
    assert self.CI.CC.accel_i > -0.3, self.CI.CC.accel_i

  def body(self, a_ego):
    # pitch reads the body's squat/dive as grade; with a flat road the controller takes it out
    return float(9.81 * np.sin(-self.cc.BODY_PITCH * a_ego))

  def step(self, accel, v, integrator=0.0, a_ego=None, stopping=False, pitch=0.0, braking=False, neutral_force=0.0, turbine=None, gvc=None):
    from opendbc.car.structs import CarControl
    CS = self.CI.CS
    CS.out.vEgo, CS.out.standstill = v, v == 0.0
    CS.out.aEgo = (accel if v > 0.0 else 0.0) if a_ego is None else a_ego
    CS.gvc = CS.out.aEgo if gvc is None else gvc
    CS.pcm_acc_braking, CS.pcm_neutral_force, CS.turbine_speed = braking, neutral_force, turbine
    CS.out.cruiseState.enabled = True
    rebase = self.CI.CC.rebase if not (braking and not self.CI.CC.pcm_acc_braking) else (neutral_force - 100.) / self.CI.CC.pcm_mass
    force = self.sent[-2] + integrator + self.pcm_terms(v)
    if not self.pb_sent[-2]:  # braking not permitted: the PCM asks for no less than NEUTRAL_FORCE - 600 N
      force = max(force, (neutral_force - self.cc.PCM_NO_BRAKE_FLOOR) / self.CI.CC.pcm_mass)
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
    assert abs(self.CI.CC.rebase - ((900. - 50.) / self.CI.CC.pcm_mass - 0.2)) < 1e-6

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
    # settles to the physical drive inverse at that speed (when cancelling fits under ACCEL_MAX)
    for integrator in (-1.0, 0.0, 0.8):
      for v in (0.5, 3.0, 15.0):
        self.setUp()
        for _ in range(60):
          force, _ = self.step(0.7, v, integrator=integrator)
        expected = min(self.drive_force(0.7 + self.drag(v) + self.body(0.7), v), 2.0 + integrator + self.pcm_terms(v))
        assert abs(force - expected) < 0.02, (integrator, v, force, expected)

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
    expected = self.drive_force(0.6 + self.drag(0.0), 0.0)
    assert force >= expected - 0.02 and not pb, (force, expected)

  def test_slowing_at_walking_pace_beats_creep(self):
    # slowing at walking pace asks for the extra braking the idle creep needs; driving above creep doesn't
    for _ in range(30):
      slow, pb = self.step(-0.5, 0.5, braking=True, neutral_force=1200.)
    expected_net = self.brake_net(-0.5 + self.drag(0.5) + self.body(-0.5), 0.5, neutral_force=1200.)
    assert abs((slow - self.CI.CC.rebase) - expected_net) < 0.03 and slow - self.CI.CC.rebase < -1.0 and pb
    self.setUp()
    for _ in range(30):
      drive, _ = self.step(0.7, 0.5)
    expected_drive = self.drive_force(0.7 + self.drag(0.5) + self.body(0.7), 0.5)
    assert abs(drive - expected_drive) < 0.03, (drive, expected_drive)

  def test_corrects_a_persistent_shortfall(self):
    # the car delivers 0.3 less than the force request beyond drag (wrong road load, headwind): the request rises
    force = None
    for _ in range(600):
      a_ego = 0.0 if force is None else force - self.drag(20.0) - 0.3
      force, _ = self.step(0.0, 20.0, a_ego=a_ego)
    assert abs((force - self.drag(20.0)) - 0.3) < 0.05

  def test_integrator_measurement(self):
    # near a stop the integrator follows GVC, not aEgo, which spikes when the wheel sensors register; at speed, aEgo
    for _ in range(100):
      self.step(0.7, 0.5, a_ego=2.0, gvc=0.7)
    assert abs(self.CI.CC.accel_i) < 0.02
    self.setUp()
    for _ in range(100):
      self.step(0.7, 10.0, a_ego=0.7, gvc=2.0)
    assert abs(self.CI.CC.accel_i) < 0.02

  def test_integrator_cleared_at_stops(self):
    for _ in range(300):
      self.step(0.0, 10.0, a_ego=-0.3)   # builds up
    assert self.CI.CC.accel_i > 0.5
    self.step(-2.0, 0.0, stopping=True)
    assert self.CI.CC.accel_i == 0.0

  def test_brake_mode_rebase_does_not_move_the_request(self):
    # entering brake mode latches rebase; ACCEL_NET at braking must settle smoothly to the target without jumping
    for _ in range(40):
      self.step(-1.0, 10.0, integrator=0.2, braking=True, neutral_force=-100.)
    net_before = self.sent[-1] + 0.2 + self.pcm_terms(10.0) - self.CI.CC.rebase
    # staying in brake mode with a steady command keeps ACCEL_NET steady
    for _ in range(10):
      force, _ = self.step(-1.0, 10.0, integrator=0.2, braking=True, neutral_force=-100.)
    net_after = force - self.CI.CC.rebase
    assert abs(net_after - net_before) < 0.02, (net_before, net_after)

  def test_pcm_standstill_exit_followed_at_once(self):
    # leaving its standstill (11 -> 8, e.g. RES after engaging at a stop) the PCM's integrator jumps: pcm_addition
    # must follow at once instead of rate-limiting over a full second
    self.CI.CS.pcm_acc_status = 11
    for _ in range(40):
      self.step(-2.0, 0.0, integrator=-1.2, stopping=True)
    self.CI.CS.pcm_acc_status = 8
    for _ in range(3):  # the jump shows up in the readback two control cycles later
      force, _ = self.step(0.6, 0.0, integrator=0.3, turbine=0.0)
    assert abs(self.CI.CC.pcm_addition - (0.3 + self.pcm_terms(0.0))) < 0.02
    # once the launch lead impulse decays, force settles right on the physical drive inverse
    for _ in range(30):
      force, _ = self.step(0.6, 0.0, integrator=0.3, turbine=0.0)
    expected = self.drive_force(0.6 + self.drag(0.0), 0.0)
    assert abs(force - expected) < 0.03, (force, expected)

  def test_drive_brake_boundary_continuous(self):
    # crossing the PCM's brake-entry line (F = N - 100/1534) must have zero force jump when ACC_BRAKING latches
    nf = -100.0
    v = 10.0
    a_entry = (nf / self.CI.CC.pcm_mass - self.CI.CC.pcm_brake_entry) - self.drag(v)
    for _ in range(40):
      f_drive, pb = self.step(a_entry, v, a_ego=a_entry, braking=False, neutral_force=nf)
    assert pb
    # PCM latches rebase = (nf - 100) / pcm_mass on brake entry; force must stay continuous
    f_brake, pb2 = self.step(a_entry, v, a_ego=a_entry, braking=True, neutral_force=nf)
    assert pb2 and abs(f_brake - f_drive) < 0.02, (f_drive, f_brake)

  def test_pb_no_chatter_on_aego_noise(self):
    # noisy aEgo while cruising near neutral must never chatter PERMIT_BRAKING
    nf = -100.0
    v = 10.0
    for _ in range(30):
      self.step(-0.05, v, a_ego=-0.05, braking=False, neutral_force=nf)
    flips = 0
    prev_pb = self.CI.CC.permit_braking
    for k in range(100):
      noise = 0.4 if k % 2 == 0 else -0.4
      _, pb = self.step(-0.05, v, a_ego=-0.05 + noise, braking=False, neutral_force=nf)
      flips += int(pb != prev_pb)
      prev_pb = pb
    assert flips == 0, flips

  def test_lead_feedforward_boosts_transient_and_settles(self):
    # causal lead boosts initial response on a step and settles back to exact steady state with zero bias
    for _ in range(30):
      self.step(0.0, 5.0, a_ego=0.0)
    f_step, _ = self.step(1.0, 5.0, a_ego=0.0)
    for _ in range(40):
      f_ss, _ = self.step(1.0, 5.0, a_ego=1.0)
    expected = self.drive_force(1.0 + self.drag(5.0) + self.body(1.0), 5.0)
    assert f_step > f_ss + 0.3, (f_step, f_ss)
    assert abs(f_ss - expected) < 0.02, (f_ss, expected)

  def test_step_launch_jerk_clamped(self):
    # an instant +0.5 step from standstill caps upward lead derivative instead of slamming ACCEL_MAX
    for _ in range(40):
      self.step(-2.0, 0.0, stopping=True)
    f_step, _ = self.step(0.5, 0.0, turbine=0.0)
    max_lead = self.cc.LEAD_GAIN * (self.CI.CC.tau_drive_v[0] - self.cc.LEAD_TAU_REF) * self.cc.LEAD_JERK_UP
    expected_max = self.drive_force(0.5 + max_lead + self.drag(0.0), 0.0)
    assert f_step <= expected_max + 0.03 and self.sent[-1] < 1.8, (f_step, expected_max, self.sent[-1])

  def test_lead_anti_windup_preserves_brake_precharge_without_latching(self):
    # falling rapidly from +1.5 to -2.0 hits PCM_CMD_FALL_RATE; accel_ref_lp must stay frozen until cmd catches up,
    # preserving negative lead when brake mode starts
    for _ in range(30):
      self.step(1.5, 4.0, a_ego=1.5)
    ref_before = self.CI.CC.accel_ref_lp
    self.step(-2.0, 4.0, a_ego=1.5, braking=False)
    assert abs(self.CI.CC.accel_ref_lp - ref_before) < 1e-6, (ref_before, self.CI.CC.accel_ref_lp)
    # positive ACCEL_MAX saturation must NEVER freeze accel_ref_lp (no positive-feedback latch)
    self.setUp()
    for _ in range(30):
      self.step(0.0, 0.5, a_ego=0.0, integrator=-1.0)
    self.step(1.5, 0.5, a_ego=0.0, integrator=-1.0)
    assert self.CI.CC.accel_ref_lp > 0.1, self.CI.CC.accel_ref_lp

  def test_pcm_standstill_exit_launch_uplim_no_poison(self):
    # launching directly out of PCM standstill (11 -> 8): PCM UPLIM clamps internal cmd near 0 while accel_hist[0]
    # is positive, making raw readback addition deeply negative; pcm_addition_jump must NOT snap downward
    self.CI.CS.pcm_acc_status = 11
    for _ in range(40):
      self.step(-2.0, 0.0, integrator=-0.4, stopping=True, braking=True)
    add_before = self.CI.CC.pcm_addition
    self.CI.CS.pcm_acc_status = 8
    # Simulate UPLIM clamping internal command to 0 on launch (so readback looks like -1.5 below sent cmd)
    for _ in range(3):
      self.step(1.2, 0.0, integrator=-1.8, braking=False, turbine=0.0)
    assert self.CI.CC.pcm_addition >= add_before - 0.15, (add_before, self.CI.CC.pcm_addition)

  def test_grade_onset_outside_imc_delay(self):
    # gravity acts instantaneously (not through actuator delay): when road grade rises and aEgo drops equally
    # before the engine catches up, IMC error stays ~0 instead of winding up a fake surge
    for _ in range(40):
      self.step(0.0, 15.0, a_ego=0.0, pitch=0.0)
    for _ in range(3):
      self.step(0.0, 15.0, a_ego=-0.5, pitch=0.055)
    assert abs(self.CI.CC.accel_i) < 0.08, self.CI.CC.accel_i

  def test_mirai_and_hybrid_actuator_delay(self):
    from opendbc.car.structs import CarParams
    from opendbc.car.toyota.interface import CarInterface
    cp_gas = CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2)
    cp_mirai = CarInterface.get_non_essential_params(CAR.TOYOTA_MIRAI)
    cp_hyb = CarInterface.get_params(CAR.TOYOTA_COROLLA_TSS2, {0: {}, 1: {}, 2: {}},
                                     [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)], False, False, False)
    assert abs(cp_gas.longitudinalActuatorDelay - 0.25) < 1e-6
    assert abs(cp_mirai.longitudinalActuatorDelay - 0.05) < 1e-6
    assert abs(cp_hyb.longitudinalActuatorDelay - 0.05) < 1e-6

  def test_all_tss2_gating_and_classes(self):
    from opendbc.car.structs import CarParams
    from opendbc.car.toyota.interface import CarInterface
    # Gas Corolla & Highlander get gas class + vehicle-specific PCM mass
    ci_cor = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_COROLLA_TSS2))
    ci_hl = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_HIGHLANDER_TSS2))
    assert ci_cor.CC.pcm_model and ci_cor.CC.pcm_mass == 1534. and ci_cor.CC.tau_drive_v == [0.36, 0.18]
    assert ci_cor.CC.imc_tau_brake_v == [0.95, 0.45]
    assert ci_hl.CC.pcm_model and ci_hl.CC.pcm_mass == 2117. and ci_hl.CC.tau_drive_v == [0.36, 0.18]
    # Hybrid RAV4 gets hybrid class (zero lead via tau == LEAD_TAU_REF, flat drive_gain_v, 1871 kg)
    cp_rav4_h = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2, {0: {}, 1: {}, 2: {}},
                                        [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)], False, False, False)
    ci_rav4_h = CarInterface(cp_rav4_h)
    assert ci_rav4_h.CC.pcm_model and ci_rav4_h.CC.pcm_mass == 1871.
    assert ci_rav4_h.CC.tau_drive_v == [self.cc.LEAD_TAU_REF, self.cc.LEAD_TAU_REF]
    assert ci_rav4_h.CC.lead_tau_brake == self.cc.LEAD_TAU_REF and ci_rav4_h.CC.imc_tau_brake_v == [0.35, 0.35]
    assert ci_rav4_h.CC.drive_gain_v == [1.0, 1.0]
    # Validated rare gas platforms (IS/NX/RC/LC/Alphard), non-TNGA hybrids (via 0x2C9 NEUTRAL_FORCE), and Mirai are enabled;
    # only SecOC stays on the legacy path
    assert not CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_RAV4_PRIME)).CC.pcm_model
    ci_mirai = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_MIRAI))
    assert ci_mirai.CC.pcm_model and ci_mirai.CC.pcm_mass == 1829. and ci_mirai.CC.tau_drive_v == [self.cc.LEAD_TAU_REF, self.cc.LEAD_TAU_REF]
    ci_is = CarInterface(CarInterface.get_non_essential_params(CAR.LEXUS_IS_TSS2))
    ci_nx = CarInterface(CarInterface.get_non_essential_params(CAR.LEXUS_NX_TSS2))
    ci_rc = CarInterface(CarInterface.get_non_essential_params(CAR.LEXUS_RC_TSS2))
    ci_lc = CarInterface(CarInterface.get_non_essential_params(CAR.LEXUS_LC_TSS2))
    ci_alp = CarInterface(CarInterface.get_non_essential_params(CAR.TOYOTA_ALPHARD_TSS2))
    assert ci_is.CC.pcm_model and ci_is.CC.pcm_mass == 1923.
    assert ci_nx.CC.pcm_model and ci_nx.CC.pcm_mass == 1816.
    assert ci_rc.CC.pcm_model and ci_rc.CC.pcm_mass == 1861.
    assert ci_lc.CC.pcm_model and ci_lc.CC.pcm_mass == 2123.
    assert ci_alp.CC.pcm_model and ci_alp.CC.pcm_mass == 2231.
    for car, exp_mass in [(CAR.LEXUS_IS_TSS2, 1900.), (CAR.LEXUS_NX_TSS2, 2000.), (CAR.TOYOTA_ALPHARD_TSS2, 2375.)]:
      cp_h = CarInterface.get_params(car, {0: {}, 1: {}, 2: {}},
                                     [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)], False, False, False)
      ci_h = CarInterface(cp_h)
      assert ci_h.CC.pcm_model and ci_h.CC.pcm_mass == exp_mass and ci_h.CC.tau_drive_v == [self.cc.LEAD_TAU_REF, self.cc.LEAD_TAU_REF]
    # Every non-SecOC TSS2 platform in opendbc must have a measured PCM mass entry (no silent fallback)
    for car in CAR:
      if (car.config.flags & ToyotaFlags.TSS2) and not (car.config.flags & ToyotaFlags.SECOC):
        assert car in self.cc.PCM_MASS_BY_CAR, f"missing PCM_MASS_BY_CAR entry for {car}"
    # 0x2C9 in bus-0 fingerprint detects hybrid even when Ecu.hybrid misses the boot UDS FW query
    cp_is_2c9 = CarInterface.get_params(CAR.LEXUS_IS_TSS2, {0: {0x2C9: 8}, 1: {}, 2: {}}, [], False, False, False)
    assert bool(cp_is_2c9.flags & ToyotaFlags.HYBRID.value) and abs(cp_is_2c9.longitudinalActuatorDelay - 0.05) < 1e-6
    assert CarInterface(cp_is_2c9).CC.pcm_mass == 1900.

  def test_hybrid_0x2c9_neutral_force_parsing(self):
    # Non-SecOC, non-Mirai TSS2 hybrids read NEUTRAL_FORCE from 0x2C9 (even when 0x1D2 NEUTRAL_FORCE == 0),
    # while gas TSS2 and Mirai read it from 0x1D2.
    from opendbc.can import CANPacker
    from opendbc.car import Bus
    from opendbc.car.structs import CarParams
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota.values import DBC
    cp_is_h = CarInterface.get_params(CAR.LEXUS_IS_TSS2, {0: {0x2C9: 8}, 1: {}, 2: {}},
                                      [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)], False, False, False)
    ci_is_h = CarInterface(cp_is_h)
    packer = CANPacker(DBC[CAR.LEXUS_IS_TSS2][Bus.pt])
    _, dat_1d2, _ = packer.make_can_msg("PCM_CRUISE", 0, {"NEUTRAL_FORCE": 0, "ACCEL_NET": 0.0})
    _, dat_2c9, _ = packer.make_can_msg("DRIVE_FORCE_HYBRID", 0, {"STATUS": 1, "MAX_DRIVE_FORCE": 5000, "NEUTRAL_FORCE": -872, "DRIVE_FORCE": 630})
    # First update registers lazy-accessed CAN messages on CANParser; second parses the frames with Toyota checksum check
    for ts in (0, 10_000_000):
      ci_is_h.update([(ts, [(0x1D2, dat_1d2, 0), (0x2C9, dat_2c9, 0)])])
    assert abs(ci_is_h.CS.pcm_neutral_force - (-872.0)) < 1e-3, ci_is_h.CS.pcm_neutral_force
    # Mirai reads from 0x1D2 even when HYBRID flag is set (Mirai has no 0x2C9)
    cp_mirai = CarInterface.get_params(CAR.TOYOTA_MIRAI, {0: {}, 1: {}, 2: {}},
                                       [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)], False, False, False)
    ci_mirai = CarInterface(cp_mirai)
    packer_m = CANPacker(DBC[CAR.TOYOTA_MIRAI][Bus.pt])
    _, dat_m, _ = packer_m.make_can_msg("PCM_CRUISE", 0, {"NEUTRAL_FORCE": -640, "ACCEL_NET": 0.0})
    for ts in (0, 10_000_000):
      ci_mirai.update([(ts, [(0x1D2, dat_m, 0)])])
    assert abs(ci_mirai.CS.pcm_neutral_force - (-640.0)) < 1e-3, ci_mirai.CS.pcm_neutral_force

  def test_highway_engage_no_surge(self):
    # Disengaged at highway speed with negative hybrid regen NEUTRAL_FORCE (-800 N): ACCEL_NET ignores ACCEL_CMD and
    # reports (NF - 50)/M - rebase. Engaging must NOT poison pcm_addition to (NF - 50)/M (which caused a +0.6..+0.9 m/s^2
    # forward surge), and must snap to true engaged pcm_addition once the 2-cycle readback pipeline settles.
    from opendbc.car.structs import CarControl, CarParams
    from opendbc.car.toyota.interface import CarInterface
    for is_hyb, car, nf in [(False, CAR.TOYOTA_COROLLA_TSS2, -300.0), (True, CAR.TOYOTA_RAV4_TSS2, -800.0)]:
      fw = [CarParams.CarFw(ecu=CarParams.Ecu.hybrid)] if is_hyb else []
      CI = CarInterface(CarInterface.get_params(car, {0: {}, 1: {}, 2: {}}, fw, False, False, False))
      mass = CI.CC.pcm_mass
      true_add = 0.30
      rebase_true = (nf - 100.0) / mass
      sent = [0.0, 0.0]
      t = 0
      # 10 cycles disengaged at 25 m/s
      for _ in range(10):
        CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = 25.0, 0.0, False
        CI.CS.out.cruiseState.enabled = False
        CI.CS.pcm_neutral_force = nf
        CI.CS.pcm_accel_net = (nf - 50.0) / mass - rebase_true
        CI.CS.pcm_acc_braking = False
        CC = CarControl()
        CC.enabled = CC.longActive = False
        CC.actuators.accel = 0.0
        CC.orientationNED = [0.0, 0.0, 0.0]
        for _ in range(3):
          act, _ = CI.apply(CC.as_reader(), t)
          t += 10_000_000
        sent.append(act.accel)
      # Now engage with req = 0.0: first 2 readbacks are still disengaged; cycle 3 reflects sent[-2] + true_add
      cmds = []
      for k in range(8):
        CI.CS.out.vEgo, CI.CS.out.aEgo, CI.CS.out.standstill = 25.0, 0.0, False
        CI.CS.out.cruiseState.enabled = True
        CI.CS.pcm_neutral_force = nf
        CI.CS.pcm_accel_net = ((nf - 50.0) / mass - rebase_true) if k < 2 else (sent[-2] + true_add - rebase_true)
        CI.CS.pcm_acc_braking = False
        CC = CarControl()
        CC.enabled = CC.longActive = True
        CC.actuators.accel = 0.0
        CC.orientationNED = [0.0, 0.0, 0.0]
        for _ in range(3):
          act, _ = CI.apply(CC.as_reader(), t)
          t += 10_000_000
        sent.append(act.accel)
        cmds.append(act.accel)
      # Zero forward surge on engage frame 0 (old bug sent +0.57 on RAV4-H!) and locked onto true_add by cycle 3
      assert cmds[0] <= 0.05, f"engage surge on is_hyb={is_hyb}: cmd0={cmds[0]}"
      assert abs(CI.CC.pcm_addition - true_add) < 0.02, f"did not snap to true_add: {CI.CC.pcm_addition}"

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
