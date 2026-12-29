import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.subaru.carcontroller import get_safety_CP
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.subarucan import create_es_lkas_alert
from opendbc.car.subaru.values import CAR, DBC, CarControllerParams, SubaruFlags, SubaruSafetyFlags
from opendbc.car.vehicle_model import VehicleModel

VisualAlert = structs.CarControl.HUDControl.VisualAlert


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruAngleControl(unittest.TestCase):
  def setUp(self):
    self.CI = CarInterface(CarInterface.get_non_essential_params(CAR.SUBARU_CROSSTREK_2025))
    self.CI.update([])
    self.VM = VehicleModel(get_safety_CP())
    self.params = CarControllerParams(self.CI.CP)
    self.cp = CANParser(DBC[CAR.SUBARU_CROSSTREK_2025][Bus.pt], [("ES_LKAS_ANGLE", 50)], 0)

  def _steer(self, v_ego, wheel_angle, desired_angle, lat_active=True):
    self.CI.CS.out.vEgo = self.CI.CS.out.vEgoRaw = v_ego
    self.CI.CS.out.steeringAngleDeg = wheel_angle
    CC = structs.CarControl(latActive=lat_active, actuators=structs.CarControl.Actuators(steeringAngleDeg=desired_angle)).as_reader()
    actuators, can_sends = self.CI.apply(CC)
    can_sends += self.CI.apply(CC)[1]  # one steering message every two frames
    self.cp.update([(0, can_sends)])
    msg = self.cp.vl["ES_LKAS_ANGLE"]
    self.assertAlmostEqual(msg["LKAS_Output"], actuators.steeringAngleDeg, delta=0.01)
    return bool(msg["LKAS_Request"]), actuators.steeringAngleDeg

  def test_safety_param(self):
    self.assertTrue(self.CI.CP.safetyConfigs[0].safetyParam & SubaruSafetyFlags.LKAS_ANGLE)

  def test_angle_rate(self):
    # speeding up lowers the lateral accel limit, the angle can't follow faster than the jerk limit
    last = 0
    for v_ego in [1] * 100 + [1 + i * 0.1 for i in range(240)]:
      angle = self._steer(v_ego, last, 190)[1]
      max_angle_delta = min(get_max_angle_delta_vm(v_ego, self.VM, self.params), self.params.ANGLE_LIMITS.MAX_ANGLE_RATE)
      self.assertLessEqual(abs(angle - last), max_angle_delta + 1e-3)
      last = angle
    self.assertGreater(last, 0)

  def test_steer_request(self):
    max_angle = get_max_angle_vm(25 - 1, self.VM, self.params)
    for i, (v_ego, angle, lat_active, steer_req) in enumerate((
      (25, 0, True, False),  # one inactive message first
      (25, 0, True, True),
      (25, 0, False, False),
      (25, -max_angle - 0.1, True, False),  # don't start past the lateral accel limit
      (25, max_angle - 0.1, True, False),
      (25, max_angle - 0.1, True, True),
      (25, max_angle + 1, True, True),  # keep steering once active
      (35, 0, True, True),
      (35, 0, True, False),  # let go when the speed jumps, panda would block us
      (2, 189, True, True),
      (2, 191, True, True),
      (2, 191, True, True),
      (2, -196, True, False),  # release past the max angle
      (2, 191, True, False),  # don't start again until below it
      (2, 189, True, False),
      (2, 189, True, True),
    )):
      self.assertEqual(steer_req, self._steer(v_ego, angle, 0, lat_active)[0], f"message {i}")

  def test_low_speed_filter(self):
    for v_ego, expected in ((5, 0.3 / 16), (10, 0.3 / 6), (20, 0.3)):
      for lat_active in (False, True):
        self._steer(v_ego, 0, 0, lat_active)
      self.assertAlmostEqual(expected, self._steer(v_ego, 0, 0.3)[1], places=4)

    # turn back right away when the desired angle flips
    angles = [self._steer(5, 0, desired)[1] for desired in [190] * 20 + [-190]]
    self.assertLess(angles[-1], angles[-2])

  def test_cancel_cruise(self):
    # EyeSight gets the car's message, only the seatbelt and checksum change to cancel
    stock, unbuckled = bytes.fromhex("8bfffffffffffeff"), bytes.fromhex("8cffffffffffffff")
    self.CI.update([(0, [CanData(0x390, stock, 0)] * 2)])
    for cancel, brake, aeb, dat in ((False, False, False, stock), (True, False, False, unbuckled), (True, True, False, stock), (True, False, True, stock)):
      self.CI.CS.out.brakePressed = brake
      self.CI.CS.out.stockAeb = aeb
      CC = structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(cancel=cancel)).as_reader()
      self.assertEqual([(0x390, dat, 2)] * 2, [msg for msg in self.CI.apply(CC)[1] if msg[0] in (0x221, 0x390)])

    # nothing to forward
    self.CI.update([])
    self.assertFalse(any(msg[0] == 0x390 for msg in self.CI.apply(CC)[1]))


class TestSubaruAscentLkasAlert(unittest.TestCase):
  def _decode(self, msg):
    addr, dat, bus = msg
    assert addr == 0x3C4 and bus == 0
    parser = CANParser(DBC[CAR.SUBARU_ASCENT_2023][Bus.pt], [("ES_LKAS_Alert", 0)], 0)
    parser.update([(0, [(addr, dat, 0)])])
    return parser.vl["ES_LKAS_Alert"]

  def test_flag_detection(self):
    fp_with = {0: {}, 1: {}, 2: {0x3C4: 8}}
    cp_with = CarInterface.get_params(CAR.SUBARU_ASCENT_2023, fp_with, [], False, False, False)
    assert cp_with.flags & SubaruFlags.ASCENT_LKAS_ALERT
    assert cp_with.safetyConfigs[0].safetyParam & SubaruSafetyFlags.ASCENT_LKAS_ALERT

    fp_without = {0: {}, 1: {}, 2: {}}
    cp_without = CarInterface.get_params(CAR.SUBARU_ASCENT_2023, fp_without, [], False, False, False)
    assert not (cp_without.flags & SubaruFlags.ASCENT_LKAS_ALERT)
    assert not (cp_without.safetyConfigs[0].safetyParam & SubaruSafetyFlags.ASCENT_LKAS_ALERT)

  def test_suppress_hands_on_and_preserve_real_alerts(self):
    packer = CANPacker(DBC[CAR.SUBARU_ASCENT_2023][Bus.pt])
    base = {
      "COUNTER": 5, "Signal1": 0, "LKAS_Alert": 0, "LKAS_Alert_Msg": 1,
      "LKAS_HUD_Lights": 4, "ACC_Lead_LED": 1, "Signal2": 0,
    }

    # Hands-on popup + yellow HUD suppressed while openpilot actively steers
    out = self._decode(create_es_lkas_alert(packer, base, True, VisualAlert.none))
    assert out["COUNTER"] == 5 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0 and out["ACC_Lead_LED"] == 1

    # Red flashing hands-on + chime suppressed while openpilot actively steers
    flashing = dict(base, LKAS_Alert=28, LKAS_Alert_Msg=7, LKAS_HUD_Lights=48)
    out = self._decode(create_es_lkas_alert(packer, flashing, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Stock LKAS-disabled chime + yellow rapid flash (observed on Ascent 2023 when EyeSight drops out) suppressed
    lkas_off = dict(base, LKAS_Alert=27, LKAS_Alert_Msg=0, LKAS_HUD_Lights=2)
    out = self._decode(create_es_lkas_alert(packer, lkas_off, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Escalated hands-on beep + red 4-LED flash (observed as (30, 0, 48) on Ascent 2023) suppressed
    red_hands_on = dict(base, LKAS_Alert=30, LKAS_Alert_Msg=0, LKAS_HUD_Lights=48)
    out = self._decode(create_es_lkas_alert(packer, red_hands_on, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_Alert_Msg"] == 0 and out["LKAS_HUD_Lights"] == 0

    yellow_flash = dict(base, LKAS_Alert=0, LKAS_Alert_Msg=0, LKAS_HUD_Lights=2)
    out = self._decode(create_es_lkas_alert(packer, yellow_flash, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 0 and out["LKAS_HUD_Lights"] == 0

    # Lead car change chime (25) is preserved
    lead_chime = dict(base, LKAS_Alert=25, LKAS_Alert_Msg=0, LKAS_HUD_Lights=0)
    out = self._decode(create_es_lkas_alert(packer, lead_chime, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 25 and out["ACC_Lead_LED"] == 1

    # Passed through unchanged when disengaged or when openpilot itself asks for steering
    out = self._decode(create_es_lkas_alert(packer, base, False, VisualAlert.none))
    assert out["LKAS_Alert_Msg"] == 1 and out["LKAS_HUD_Lights"] == 4
    out = self._decode(create_es_lkas_alert(packer, base, True, VisualAlert.steerRequired))
    assert out["LKAS_Alert_Msg"] == 1 and out["LKAS_HUD_Lights"] == 4

    # Non-hands-on safety alerts (e.g., Stay_Alert / Lead_Vehicle_Start_Alert / red FCW) pass through untouched
    real_alert = dict(base, LKAS_Alert=13, LKAS_Alert_Msg=0, LKAS_HUD_Lights=16)
    out = self._decode(create_es_lkas_alert(packer, real_alert, True, VisualAlert.none))
    assert out["LKAS_Alert"] == 13 and out["LKAS_HUD_Lights"] == 16
