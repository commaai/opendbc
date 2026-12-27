import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car import Bus, structs
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.carcontroller import CarController, get_safety_CP
from opendbc.car.leapmotor.leapmotorcan import leapmotor_checksum
from opendbc.car.leapmotor.values import DBC as LEAPMOTOR_DBC, CarControllerParams

DBC_NAMES = LEAPMOTOR_DBC["LEAPMOTOR_B10"]

# Real ADDC_83 (0x83) frames from a 2025 global-market B10: stock LCC steering, ACC only, and assist off
REAL_ADAS_LKA = {
  "lcc": [
    "6D0C004666007D00007D007009E87E00375D007D000000000000000000000000",
    "600D004664007D00007D007008A67F004D53007D000000000000000000000000",
    "A808004664808900007D007008E87E004158007D000000000000000000000000",
  ],
  "acc": [
    "B90A005A64005F00007D007000A47F000178007D000008000000000000000000",
    "B40200465F802500007D007000087F000178007D000000000000000000000000",
    "BA03004A64C07100007D0070004F7E000178007D000008000000000000000000",
  ],
  "off": [
    "260500446411E100007D00700043E4000178007D000000000000000000000000",
    "4B0700446411E100007D007000A05A000178007D000000000000000000000000",
    "4008004464918900007D0070002D7E000178007D000000000000000000000000",
  ],
}
STEERING_BYTES = {12, 13, 14, 16, 17}  # addc_lka_steer_wheel_ang_req (bit 99), addc_lka_steering_wheel_angle (104|16), mode and torque limits

# Real VCU_B7 (0xB7) frames while driving with ACC engaged
REAL_POWERTRAIN_STATE = [
  "450B04401004B42C000000800000000055E2048D5E2013000000000000000000",
  "070C04401004B42C000000800000000055E204855E2A13000000000000000000",
]

# Real VCU_B6 (0xB6) frames from the VCU
REAL_VEHICLE_STATE = ["1002BE12BE1288138813001C60000000", "E10F6E126E1288138813000064000000"]

# Real frames from the filmed figure-eights at the moments of hardest right and left turn, as measured by the
# comma's own gyro (livePose.angularVelocityDevice.z: +36.6 deg/s right, -44.6 deg/s left)
HARD_RIGHT = {0x18D: "0B0602CAE4009EC5869A5E012C2C0000D5128658A3E803000000000000000000", 0x233: "4C06C88947811100"}
HARD_LEFT = {0x18D: "130E02BA1D0F644386C24D010001000004128702A3E803000000000000000000", 0x233: "7E0A43A647AD3100"}

# Real ROAD_SIGNS (0x142) frames from the camera just before and during a forward collision warning the driver reported
FCW_FRAMES = {False: "F204F4F14002001C8032120000000000", True: "050E310D4402001C8032120000000000"}


class TestLeapmotorCan(unittest.TestCase):
  def setUp(self):
    self.msg = DBC("leapmotor_b10").addr_to_msg[0x83]

  def unpack(self, dat: bytes) -> dict:
    return {n: s.get_raw_value(dat) * s.factor + s.offset for n, s in self.msg.sigs.items()}

  def test_fcw(self):
    sig = DBC("leapmotor_b10").addr_to_msg[0x142].sigs["FCW"]
    for fcw, hexdata in FCW_FRAMES.items():
      dat = bytes.fromhex(hexdata)
      self.assertEqual(sig.get_raw_value(dat), int(fcw))
      self.assertEqual(dat[0], leapmotor_checksum(0x142, None, bytearray(dat)))

  def test_sign_convention(self):
    # openpilot expects positive = left for steering angle and yaw rate
    dbc = DBC("leapmotor_b10")

    def decode(addr, hexdata, name):
      sig = dbc.addr_to_msg[addr].sigs[name]
      return sig.get_raw_value(bytes.fromhex(hexdata)) * sig.factor + sig.offset
    self.assertLess(decode(0x18D, HARD_RIGHT[0x18D], "eps_steer_wheel_angle"), -400)
    self.assertLess(decode(0x233, HARD_RIGHT[0x233], "acu_yaw_rate"), -30)
    self.assertGreater(decode(0x18D, HARD_LEFT[0x18D], "eps_steer_wheel_angle"), 400)
    self.assertGreater(decode(0x233, HARD_LEFT[0x233], "acu_yaw_rate"), 30)

  def test_dbc_covers_every_used_bit(self):
    # unpacking then packing a real frame (with its own counter) must reproduce it exactly
    packer = CANPacker("leapmotor_b10")
    for frames in REAL_ADAS_LKA.values():
      for hexdata in frames:
        dat = bytes.fromhex(hexdata)
        values = {k: v for k, v in self.unpack(dat).items() if k != "CHECKSUM"}
        self.assertEqual(bytes(packer.pack(0x83, values)), dat)

  def test_cancel_changes_only_stalk_and_counter(self):
    msg = DBC("leapmotor_b10").addr_to_msg[0xB7]
    for hexdata in REAL_POWERTRAIN_STATE:
      dat = bytes.fromhex(hexdata)
      vals = {n: s.get_raw_value(dat) * s.factor + s.offset for n, s in msg.sigs.items()}
      addr, out, bus = leapmotorcan.create_cancel(CANPacker("leapmotor_b10"), vals)
      self.assertEqual((addr, bus), (0xB7, 2))
      self.assertEqual(out[0], leapmotor_checksum(0xB7, None, bytearray(out)))
      self.assertEqual(out[1] & 0xF, (dat[1] + 1) & 0xF)
      self.assertEqual(out[5] & 0x3, 3)
      for i in range(2, len(dat)):
        if i != 5:
          self.assertEqual(out[i], dat[i], f"byte {i}")
      self.assertEqual(out[5] & ~0x3, dat[5] & ~0x3)

  def test_vehicle_state(self):
    from opendbc.car.leapmotor.carstate import CarState
    state = CarState(get_safety_CP())
    parsers = state.get_can_parsers(state.CP)
    state.update(parsers)
    for i, hexdata in enumerate(REAL_VEHICLE_STATE):
      parsers[Bus.pt].update([((i + 1) * 10_000_000, [(0xB6, bytes.fromhex(hexdata), 0)])])
      ret = state.update(parsers)
      self.assertEqual(ret.gasPressed, i == 0)
      self.assertFalse(ret.brakePressed)
      self.assertEqual(ret.gearShifter, structs.CarState.GearShifter.drive)

  def test_carstate_signals(self):
    from opendbc.car.leapmotor.carstate import CarState
    state = CarState(get_safety_CP())
    parsers = state.get_can_parsers(state.CP)
    state.update(parsers)
    packer = CANPacker("leapmotor_b10")
    for i, door in enumerate(("fl", "fr", "rl", "rr", "back", None)):
      pt = [packer.make_can_msg("HPCBCM_290", 0, {f"bcm_{door}_door_sts": 1} if door else {}),
            packer.make_can_msg("ACU_2A3", 0, {"acu_fl_seat_belt_r_st": i % 4}),
            packer.make_can_msg("IBC_185", 0, {"ibc_aeb_active": i == 2}),
            packer.make_can_msg("EPS_18D", 0, {"eps_lateral_available": i != 3, "eps_failure_sts": i == 4, "eps_steering_torque_valid_data": i == 5})]
      cam = packer.make_can_msg("ADDC_83", 2, {"addc_acc_mode": 7 if i == 5 else 3, "addc_vehicle_speed_ctl": 73.1, "addc_aeb_dec_ctrl": i == 1})
      parsers[Bus.pt].update([((i + 1) * 20_000_000, pt)])
      parsers[Bus.cam].update([((i + 1) * 20_000_000, [cam])])
      ret = state.update(parsers)
      self.assertEqual(ret.doorOpen, door is not None)
      self.assertEqual(ret.seatbeltUnlatched, i % 4 != 0)
      self.assertEqual(ret.stockAeb, i in (1, 2))
      self.assertEqual(ret.steerFaultTemporary, i in (3, 5))
      self.assertEqual(ret.steerFaultPermanent, i == 4)
      self.assertEqual(ret.accFaulted, i == 5)
      self.assertAlmostEqual(ret.cruiseState.speed, 73.1 / 3.6, places=5)

  def test_cruise_standstill(self):
    from opendbc.car.leapmotor.carstate import CarState
    from opendbc.car.leapmotor.interface import CarInterface
    packer = CANPacker("leapmotor_b10")
    for long in (False, True):
      with self.subTest(long=long):
        CP = CarInterface.get_non_essential_params("LEAPMOTOR_B10")
        CP.openpilotLongitudinalControl = long
        CS = CarState(CP)
        parsers = CS.get_can_parsers(CP)
        for i in range(20):
          frames = [packer.make_can_msg("IBC_184", 0, {"COUNTER": i % 16}),
                    packer.make_can_msg("VCU_B7", 0, {"vcu_acc_active_sts": 1, "COUNTER": i % 16}),
                    packer.make_can_msg("VCU_B6", 0, {"vcu_gear_level_pos_sts": 3, "COUNTER": i % 16})]
          parsers[Bus.pt].update([(int((i + 1) * 1e7), frames)])
          parsers[Bus.cam].update([(int((i + 1) * 1e7), [])])
          ret = CS.update(parsers)
        self.assertTrue(ret.cruiseState.enabled and ret.standstill)
        self.assertTrue(ret.cruiseState.standstill)

  def test_rebuild_changes_only_steering(self):
    for kind, frames in REAL_ADAS_LKA.items():
      for hexdata in frames:
        dat = bytes.fromhex(hexdata)
        camera = self.unpack(dat)
        for lat_active, angle in ((False, camera["addc_lka_steering_wheel_angle"]), (True, -123.46), (True, 456.78)):
          with self.subTest(kind=kind, lat_active=lat_active, angle=angle):
            packer = CANPacker("leapmotor_b10")
            ramp = 30
            addr, out, bus = leapmotorcan.create_steering_control(packer, camera, angle, lat_active, ramp)
            self.assertEqual((addr, bus), (0x83, 0))
            self.assertEqual(out[1], dat[1])
            self.assertEqual(out[0], leapmotor_checksum(0x83, None, bytearray(out)))
            for i in range(2, len(dat)):
              if i not in STEERING_BYTES:
                self.assertEqual(out[i], dat[i], f"byte {i}")
            got = self.unpack(bytes(out))
            self.assertAlmostEqual(got["addc_lka_steering_wheel_angle"], angle, delta=0.011)
            self.assertEqual(got["addc_lka_steer_wheel_ang_req"], int(lat_active))
            for sig, sign in (("addc_ang_ctrl_trq_uppr_lim", 1), ("addc_ang_ctrl_trq_lowr_lim", -1)):
              self.assertAlmostEqual(got[sig], sign * 1.5 if lat_active else camera[sig])
            self.assertEqual(out[12] & ~8, dat[12] & ~8)
            self.assertEqual(out[17] & 128, dat[17] & 128)

  def test_lcc_ramp_matches_stock(self):
    target = leapmotorcan.lcc_ramp_target(0.15, 90.)
    self.assertEqual(target, 31)
    steps = 0
    for i in range(18):
      steps = leapmotorcan.lcc_ramp_next(steps, True, target)
      self.assertEqual(steps, min(2 * (i + 1), 14 + i))
    self.assertEqual(leapmotorcan.lcc_ramp_next(steps, False, target), 0)
    self.assertEqual(leapmotorcan.lcc_ramp_next(24, True, 25), 25)
    self.assertEqual(leapmotorcan.lcc_ramp_next(31, True, 25), 30)
    for hexdata in REAL_ADAS_LKA["lcc"]:
      camera = self.unpack(bytes.fromhex(hexdata))
      upper = camera["addc_ang_ctrl_trq_uppr_lim"]
      self.assertAlmostEqual(upper, -camera["addc_ang_ctrl_trq_lowr_lim"], delta=0.051)
      self.assertTrue(1.25 <= upper <= 2.3)

  def test_ramp_boost(self):
    deepest = leapmotorcan.LCC_RAMP_STEPS_MAX
    # extra steps go deeper, never beyond the deepest stock value
    base = leapmotorcan.lcc_ramp_target(0.1, 15.0)
    self.assertEqual(leapmotorcan.lcc_ramp_target(0.1, 15.0, 3), base + 3)
    self.assertEqual(leapmotorcan.lcc_ramp_target(0.1, 15.0, 100), deepest)
    self.assertEqual(leapmotorcan.lcc_ramp_target(3.0, 120.0, 5), deepest)

    from types import SimpleNamespace
    from opendbc.car.leapmotor.carcontroller import CarController, get_safety_CP
    from opendbc.car.leapmotor.values import CarControllerParams, DBC as LEAPMOTOR_DBC
    controller = CarController(LEAPMOTOR_DBC["LEAPMOTOR_B10"], get_safety_CP())

    def cs(angle, kph, eps=0):
      return SimpleNamespace(lateral_torque=eps, out=SimpleNamespace(steeringAngleDeg=angle, vEgoRaw=kph / 3.6))
    controller.apply_angle_last = 90.
    for i in range(30):  # wheel 10 deg behind at 15 km/h: one step deeper per frame, up to the stock maximum
      controller.ramp_boost = controller.update_ramp_boost(True, cs(80., 15.))
      self.assertEqual(controller.ramp_boost, min(i + 1, leapmotorcan.LCC_RAMP_STEPS_MAX - leapmotorcan.LCC_RAMP_STEPS_MIN))
    controller.ramp_boost = controller.update_ramp_boost(True, cs(88., 15.))  # 2 deg behind: hold
    self.assertEqual(controller.ramp_boost, 21)
    controller.ramp_boost = controller.update_ramp_boost(True, cs(89.5, 15.))  # caught up: one step back
    self.assertEqual(controller.ramp_boost, 20)
    self.assertEqual(controller.update_ramp_boost(False, cs(80., 15.)), 0)  # not steering
    self.assertEqual(controller.update_ramp_boost(True, cs(80., CarControllerParams.RAMP_BOOST_MAX_SPEED + 1)), 0)  # fast

    # Stop increasing effort and then back off near the lateral torque cap, even while lagging.
    hold, back = CarControllerParams.RAMP_BOOST_EPS_TORQUE_HOLD, CarControllerParams.RAMP_BOOST_EPS_TORQUE_BACK
    controller.ramp_boost = 10
    for eps in (hold, -hold, back - 0.01, -(back - 0.01)):
      self.assertEqual(controller.update_ramp_boost(True, cs(80., 15., eps)), 10)
    for eps in (back, -back, -1.74):
      controller.ramp_boost = 10
      self.assertEqual(controller.update_ramp_boost(True, cs(80., 15., eps)), 9)
    self.assertEqual(controller.update_ramp_boost(True, cs(80., 15., hold - 0.01)), 11)  # below the hold: deeper again

  def test_nudge_and_override(self):
    from opendbc.car.leapmotor.carstate import CarState
    # Recorded B10 inputs in opposite directions, both with steering mode feedback set.
    for hexdata, torque in (("660d02bf7e0018c38d5a4e01000000000a028701a30104000000000000000000", 1.664),
                            ("750902357f00d0c48df34d010000000006028700a3e303000000000000000000", -1.856)):
      state = CarState(get_safety_CP())
      parsers = state.get_can_parsers(state.CP)
      state.update(parsers)  # subscribe to the signals before the first frame
      packer = CANPacker("leapmotor_b10")
      for i in range(9):
        dat = bytes.fromhex(hexdata) if i == 0 else packer.make_can_msg("EPS_18D", 0, {
          "eps_steering_torque": torque if i < 6 else 3., "eps_steering_mode_sw_fb": 1, "eps_column_torque": 20.,
          "COUNTER": (int(hexdata[2:4], 16) + i) % 16})[1]
        parsers[Bus.pt].update([((i + 1) * 10_000_000, [(0x18D, dat, 0)])])
        ret = state.update(parsers)
        if i < 6:
          self.assertAlmostEqual(ret.steeringTorque, torque, places=5)
        self.assertEqual(ret.steeringPressed, i >= 5)
        self.assertEqual(state.driver_override, i >= 8)

  def test_take_back(self):
    from types import SimpleNamespace
    from opendbc.car import structs as car_structs
    from opendbc.car.leapmotor.carcontroller import CarController as Controller, get_safety_CP as safety_CP
    from opendbc.car.leapmotor.values import DBC as CAR_DBC

    def steering_after_let_go(wanted, wheel, kph=25.):
      controller = Controller(CAR_DBC["LEAPMOTOR_B10"], safety_CP())
      CC = car_structs.CarControl()
      CC.latActive = True
      CC.actuators.steeringAngleDeg = wanted
      CS = SimpleNamespace(driver_override=False, adas_lka=self.unpack(bytes.fromhex(REAL_ADAS_LKA["off"][0])), camera_timestamp=1, powertrain_state=None,
                           steering_timestamp=0, lateral_torque=0.,
                           out=SimpleNamespace(steeringAngleDeg=wheel, vEgoRaw=kph / 3.6, standstill=False))
      controller.update(CC.as_reader(), CS, 0)
      return controller.lat_active_last

    # right after the driver lets go in a bend the wheel is 11-27 deg from the model's angle: take it back at once
    self.assertTrue(steering_after_let_go(100., 73.))
    self.assertTrue(steering_after_let_go(100., 100. - 44.))
    # the case the check was made for: wheel at +308 deg, model at +24, at walking pace
    self.assertFalse(steering_after_let_go(24., 308., kph=5.))

  def test_departure_blend(self):
    from types import SimpleNamespace

    CP = get_safety_CP()
    baseline, candidate = [CarController(DBC_NAMES, CP) for _ in range(2)]
    CC = structs.CarControl(latActive=True)
    CS = SimpleNamespace(driver_override=False, adas_lka=self.unpack(bytes.fromhex(REAL_ADAS_LKA["off"][0])), camera_timestamp=1, powertrain_state=None,
                         steering_timestamp=0, lateral_torque=0., out=structs.CarState(vEgoRaw=25.))
    step = 254  # paired limits change by +1 and -1 in their respective fields

    def run(frame, torque=0., wheel=0., eps_age=0):
      now = (frame + 10) * 10_000_000
      CS.out.steeringAngleDeg = wheel
      CS.steering_timestamp = now - eps_age
      CS.camera_timestamp = frame // 2 + 1
      sent = []
      for controller, driver_torque in ((baseline, 0.), (candidate, torque)):
        CS.out.steeringTorque = driver_torque
        _, frames = controller.update(CC.as_reader(), CS, now)
        sent.append(bytes(frames[0][1]) if frames else None)
      original, blended = sent
      if original is None:
        self.assertIsNone(blended)
        return None
      assert blended is not None
      self.assertEqual(original[1:16], blended[1:16])
      self.assertEqual(original[18:], blended[18:])
      self.assertEqual(blended[0], leapmotor_checksum(0x83, None, bytearray(blended)))
      return int.from_bytes(blended[16:18], 'little') - int.from_bytes(original[16:18], 'little')

    for frame in range(50):
      # Torque alone and a gap alone are insufficient.
      self.assertEqual(run(frame, torque=2. if frame < 25 else 0., wheel=0. if frame < 25 else 2.), None if frame % 2 else 0)
    self.assertEqual(run(50, torque=2., wheel=2.), 0)
    run(51, torque=2., wheel=2.)
    self.assertEqual(run(52, torque=2., wheel=2., eps_age=25_000_000), 0)
    run(53, torque=2., wheel=2.)
    self.assertEqual(run(54, torque=2., wheel=2.), 0)
    run(55, torque=2., wheel=2.)
    self.assertEqual(run(56, torque=2., wheel=2.), step)
    run(57, torque=2., wheel=2.)
    self.assertEqual(run(58, torque=2., wheel=2.), 2 * step)
    run(59)
    self.assertEqual(run(60), step)
    run(61)
    self.assertEqual(run(62), 0)

    for frame in range(63, 66):
      run(frame, torque=2., wheel=2.)
    self.assertEqual(run(66, torque=2., wheel=2.), step)
    run(67, torque=2., wheel=2.)
    CS.driver_override = True
    self.assertEqual(run(68, torque=2., wheel=2.), 0)
    self.assertFalse(candidate.lat_active_last)
    self.assertEqual(candidate.blended_lcc_ramp, leapmotorcan.LCC_RAMP_IDLE)
    run(69, torque=2., wheel=2.)
    CS.driver_override = False
    self.assertEqual(run(70, torque=2., wheel=2.), 0)
    self.assertTrue(candidate.lat_active_last)

  def test_eps_status_bit_is_not_torque(self):
    # Real EPS_18D frames from route 26e (22:19:39, openpilot steering at 60 km/h): bit 180 turns on for 1 s. Read
    # as part of the torque it added 4096, which looked like a driver torque of +264 and let go of the wheel mid-turn.
    frames = ["350B0265810000448EF25001070700002B02870FA30904000000000000000000",
              "5E0C0265810103448EF75001070700002B02870FA30814000000000000000000"]
    sigs = DBC("leapmotor_b10").addr_to_msg[0x18D].sigs
    for hexdata, (torque, status) in zip(frames, ((33, 0), (32, 1)), strict=True):
      dat = bytes.fromhex(hexdata)
      self.assertEqual(dat[0], leapmotor_checksum(0x18D, None, bytearray(dat)))
      eps = sigs["eps_lateral_ctrl_hand_torq"]
      self.assertAlmostEqual(eps.get_raw_value(dat) * eps.factor + eps.offset, -0.008 * torque)
      self.assertEqual(sigs["eps_pulse_active_sts"].get_raw_value(dat), status)

    from opendbc.car.leapmotor.carstate import CarState
    from opendbc.car.leapmotor.interface import CarInterface
    CP = CarInterface.get_non_essential_params("LEAPMOTOR_B10")
    CS = CarState(CP)
    parsers = CS.get_can_parsers(CP)
    for i in range(20):
      parsers[Bus.pt].update([(int((i + 1) * 1e7), [(0x18D, bytes.fromhex(frames[min(i, 1)]), 0)])])
      parsers[Bus.cam].update([(int((i + 1) * 1e7), [])])
      CS.update(parsers)
      self.assertLess(abs(CS.lateral_torque), 0.3)
      self.assertFalse(CS.driver_override)

  def test_accel_replaces_only_the_request(self):
    # with openpilot longitudinal, only addc_acc_target_acc changes besides the steering fields
    for hexdata in REAL_ADAS_LKA["acc"]:
      dat = bytes.fromhex(hexdata)
      camera = self.unpack(dat)
      for accel in (-3.5, -0.75, 0.0, 1.2):
        _, out, _ = leapmotorcan.create_steering_control(CANPacker("leapmotor_b10"), camera, camera["addc_lka_steering_wheel_angle"], False,
                                                         accel=accel)
        got = self.unpack(bytes(out))
        self.assertAlmostEqual(got["addc_acc_target_acc"], accel, delta=0.026)
        for i in range(2, len(dat)):
          if i not in STEERING_BYTES | {4}:
            self.assertEqual(out[i], dat[i], f"byte {i}")

  def test_long_accel(self):
    CP = get_safety_CP()
    CP.openpilotLongitudinalControl = True
    CC = structs.CarControl()
    controller = CarController(DBC_NAMES, CP)
    limits = CarControllerParams
    cases = [
      # longActive, addc_acc_mode, camera request, openpilot request -> sent (None = the camera's)
      (False, 3, -1.0, -0.5, None),  # openpilot not in control
      (True, 2, 0.0, -0.5, None),    # stock ACC not engaged
      (True, 5, 1.5, -0.5, None),    # accelerator override
      (True, 3, -1.0, -0.5, -0.5),   # openpilot may brake less than stock ACC's normal braking
      (True, 3, -1.0, 5.0, limits.ACCEL_MAX),
      (True, 3, -1.0, -9.0, limits.ACCEL_MIN),
      (True, 3, -2.0, -0.5, -2.0),   # but never less than the camera's hard braking
      (True, 3, -2.6, -3.0, -3.0),
    ]
    for long_active, acc_state, camera_accel, accel, expected in cases:
      with self.subTest(long_active=long_active, acc_state=acc_state, camera_accel=camera_accel, accel=accel):
        CC.longActive = long_active
        CC.actuators.accel = accel
        camera = dict(self.unpack(bytes.fromhex(REAL_ADAS_LKA["off"][0])), addc_acc_mode=acc_state, addc_acc_target_acc=camera_accel, addc_acc_target_acc_vd=0)
        self.assertEqual(controller.long_accel(CC, camera, False), expected)
    # without openpilot longitudinal the camera's request always goes through
    CP.openpilotLongitudinalControl = False
    CC.longActive = True
    self.assertIsNone(CarController(DBC_NAMES, CP).long_accel(CC, camera, False))

  def test_stock_hold_and_aeb(self):
    from types import SimpleNamespace
    cp = get_safety_CP()
    cp.openpilotLongitudinalControl = True
    controller = CarController(DBC_NAMES, cp)
    cc = structs.CarControl(longActive=True, latActive=True)
    cc.actuators.accel = 1.
    # B10 route 7c, segment 10: hold, drive-off request, then accelerator override (mode 5).
    camera = self.unpack(bytes.fromhex("980e00665a804300007d0070004f7e000178007d000000000000000000000000"))
    self.assertFalse(leapmotorcan.driveoff_allowed(camera))
    self.assertEqual(controller.long_accel(cc, camera, True), -0.5)
    camera = self.unpack(bytes.fromhex("ee0000565a804300007d0070004f7e000178007d000000000000000000000000"))
    self.assertTrue(leapmotorcan.driveoff_allowed(camera))
    self.assertEqual(controller.long_accel(cc, camera, True), 1.)
    override = self.unpack(bytes.fromhex("8603005a66804300007d0070004f7e000178007d000008000000000000000000"))
    self.assertEqual(override["addc_acc_mode"], 5)
    self.assertIsNone(controller.long_accel(cc, override, True))
    camera["addc_acc_hold_sts"] = 1
    self.assertEqual(controller.long_accel(cc, camera, True), -0.5)
    for mode in ("addc_aeb_mode", "addc_laeb_mode", "addc_raeb_mode", "addc_fctb_mode", "addc_rctb_mode"):
      for value in range(8):
        self.assertEqual(leapmotorcan.stock_aeb({**camera, mode: value}), value in (2, 3, 4))
    for signal in ("addc_aeb_dec_ctrl", "addc_aebl_vehiclehold", "fsc_aeb_eba_req", "addc_rctb_dec_req", "addc_raeb_dec_req", "addc_meb_dec_req"):
      active = {**camera, signal: 1}
      self.assertIsNone(controller.long_accel(cc, active, False))
      cs = SimpleNamespace(adas_lka=active, camera_timestamp=1, driver_override=False, out=structs.CarState())
      _, frames = CarController(DBC_NAMES, cp).update(cc.as_reader(), cs, 0)
      self.assertEqual(frames, [])


if __name__ == "__main__":
  unittest.main()
