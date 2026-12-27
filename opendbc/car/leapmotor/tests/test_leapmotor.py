import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car import Bus, structs
from opendbc.car.leapmotor import leapmotorcan
from opendbc.car.leapmotor.carcontroller import CarController, get_safety_CP
from opendbc.car.leapmotor.carstate import CarState, get_adas_values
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
    state = CarState(get_safety_CP())
    parsers = state.get_can_parsers(state.CP)
    state.update(parsers)
    packer = CANPacker("leapmotor_b10")
    for i, hexdata in enumerate(REAL_VEHICLE_STATE):
      wheels = packer.make_can_msg("IBC_184", 0, {"ibc_fl_wheel_speed_kph": i * 0.01})
      parsers[Bus.pt].update([((i + 1) * 10_000_000, [(0xB6, bytes.fromhex(hexdata), 0), wheels])])
      ret = state.update(parsers)
      self.assertEqual(ret.standstill, i == 0)
      self.assertEqual(ret.gasPressed, i == 0)
      self.assertFalse(ret.brakePressed)
      self.assertEqual(ret.gearShifter, structs.CarState.GearShifter.drive)

  def test_carstate_signals(self):
    state = CarState(get_safety_CP())
    parsers = state.get_can_parsers(state.CP)
    state.update(parsers)
    packer = CANPacker("leapmotor_b10")
    for i, door in enumerate(("fl", "fr", "rl", "rr", "back", None)):
      pt = [packer.make_can_msg("VCU_B7", 0, {"vcu_acc_active_sts": 1}),
            packer.make_can_msg("HPCBCM_290", 0, {f"bcm_{door}_door_sts": 1} if door else {}),
            packer.make_can_msg("ACU_2A3", 0, {"acu_fl_seat_belt_r_st": i % 4}),
            packer.make_can_msg("IBC_185", 0, {"ibc_aeb_active": i == 2}),
            packer.make_can_msg("EPS_18D", 0, {"eps_lateral_available": i != 3, "eps_failure_sts": i == 4, "eps_steering_torque_valid_data": i == 5})]
      set_speed, wheel_speed = (49., 47.2) if i % 2 else (128., 123.3)
      cam = packer.make_can_msg("ADDC_83", 2, {"addc_acc_mode": 7 if i == 5 else 3, "addc_vehicle_speed_ctl": set_speed,
                                                  "addc_aeb_dec_ctrl": i == 1, "addc_driveoff_request": i == 3})
      parsers[Bus.pt].update([((i + 1) * 20_000_000, pt)])
      parsers[Bus.cam].update([((i + 1) * 20_000_000, [cam])])
      ret = state.update(parsers)
      self.assertEqual(ret.cruiseState.standstill, i != 3)
      self.assertEqual(ret.doorOpen, door is not None)
      self.assertEqual(ret.seatbeltUnlatched, i % 4 != 0)
      self.assertEqual(ret.stockAeb, i in (1, 2))
      self.assertEqual(ret.steerFaultTemporary, i in (3, 5))
      self.assertEqual(ret.steerFaultPermanent, i == 4)
      self.assertEqual(ret.accFaulted, i == 5)
      self.assertAlmostEqual(ret.cruiseState.speedCluster * 3.6, set_speed, places=4)
      self.assertAlmostEqual(ret.cruiseState.speed * 3.6, wheel_speed, places=1)

  def test_steering_preserves_stock_fields(self):
    for kind, frames in REAL_ADAS_LKA.items():
      for hexdata in frames:
        dat = bytes.fromhex(hexdata)
        camera = self.unpack(dat)
        self.assertEqual(bytes(CANPacker("leapmotor_b10").pack(0x83, {k: v for k, v in camera.items() if k != "CHECKSUM"})), dat)
        for lat_active, angle in ((False, camera["addc_lka_steering_wheel_angle"]), (True, -123.46), (True, 456.78)):
          with self.subTest(kind=kind, lat_active=lat_active, angle=angle):
            packer = CANPacker("leapmotor_b10")
            idx = (dat[1] + 5) % 16
            addr, out, bus = leapmotorcan.create_steering_control(packer, get_adas_values(camera), angle, lat_active, 1.5, None, idx)
            self.assertEqual((addr, bus), (0x83, 0))
            self.assertEqual(out[1], idx)
            self.assertEqual(out[0], leapmotor_checksum(0x83, None, bytearray(out)))
            for i in range(2, len(dat)):
              if i not in STEERING_BYTES:
                self.assertEqual(out[i], dat[i], f"byte {i}")
            got = self.unpack(bytes(out))
            self.assertAlmostEqual(got["addc_lka_steering_wheel_angle"], angle, delta=0.011)
            self.assertEqual(got["addc_lka_steer_wheel_ang_req"], int(lat_active))
            for sig, sign in (("addc_ang_ctrl_trq_uppr_lim", 1), ("addc_ang_ctrl_trq_lowr_lim", -1)):
              self.assertAlmostEqual(got[sig], sign * 1.5 if lat_active else 0.)
            self.assertEqual(out[12] & ~8, dat[12] & ~8)
            self.assertEqual(out[17] & 128, dat[17] & 128)

  def test_torque_limit(self):
    # Raw ADDC_83 on 7c at the start and plateau of a stock steering intervention.
    start = self.unpack(bytes.fromhex("5205004672007d00007d00702bb2810005f6007d000000000000000000000000"))
    peak = self.unpack(bytes.fromhex("d304004673007d00007d00702b927f004bd3007d000000000000000000000000"))
    self.assertAlmostEqual(start["addc_ang_ctrl_trq_uppr_lim"], CarControllerParams.TORQUE_DELTA_UP)
    self.assertAlmostEqual(peak["addc_ang_ctrl_trq_uppr_lim"], 1.85)
    self.assertAlmostEqual(peak["addc_ang_ctrl_trq_lowr_lim"], -1.85)

    cp = get_safety_CP()
    controller = CarController(DBC_NAMES, cp)
    cs = CarState(cp)
    parsers = cs.get_can_parsers(cp)
    cs.update(parsers)
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 30.
    packer = CANPacker("leapmotor_b10")

    def send(returned=True, override=False, aeb=False, receive=True, brake=False, delayed=False):
      t = (controller.frame + 2) * 10_000_000
      if receive:
        camera = packer.make_can_msg("ADDC_83", 2, {"addc_aeb_dec_ctrl": aeb, "fsc_lateral_control_mode": 1, "addc_ang_ctrl_trq_lowr_lim": 0})
        parsers[Bus.cam].update([(t, [camera])])
      cs.out = cs.update(parsers)
      cs.driver_override = override
      cs.out.brakePressed = brake
      _, frames = controller.update(cc.as_reader(), cs, t)
      if delayed:
        self.assertEqual(frames, [])
        t += 10_000_000  # one tick later after a missed echo
        _, frames = controller.update(cc.as_reader(), cs, t)
      self.assertEqual(controller.update(cc.as_reader(), cs, t + 10_000_000)[1], [])
      if not frames:
        return None
      addr, dat, _ = frames[0]
      parsers[Bus.loopback].update([(t + 10_000_000, [(addr, dat, 128 if returned else 192)])])
      msg = self.unpack(dat)
      self.assertEqual(msg["addc_lka_steer_wheel_ang_req"], msg["addc_ang_ctrl_trq_uppr_lim"] > 0)
      self.assertAlmostEqual(msg["addc_ang_ctrl_trq_uppr_lim"], -msg["addc_ang_ctrl_trq_lowr_lim"])
      return msg["addc_lka_steering_wheel_angle"], round(msg["addc_ang_ctrl_trq_uppr_lim"], 2)

    self.assertEqual(send(), (0., 0.))  # synchronize before steering
    self.assertEqual(send(), (5., 0.10))
    self.assertEqual(send(returned=False), (10., 0.20))
    cc.actuators.steeringAngleDeg = -30.
    self.assertEqual(send(delayed=True), (10., 0.20))  # even if 10 degrees was transmitted, avoid a double step on reversal
    cc.actuators.steeringAngleDeg = 30.
    self.assertEqual(send(), (15., 0.30))
    send(returned=False)
    send(returned=False, delayed=True)
    self.assertEqual(send(), (0., 0.))
    for i in range(1, 25):
      self.assertAlmostEqual(send()[1], min(i * 0.10, 2.30))
    self.assertEqual(send(override=True, returned=False), (0., 0.))
    self.assertEqual(send(delayed=True), (0., 0.))  # previous active command predates the override
    self.assertEqual(send(), (5., 0.10))
    self.assertIsNone(send(aeb=True))
    self.assertEqual(send(), (0., 0.))
    self.assertEqual(send()[1], 0.10)
    self.assertEqual(send(receive=False)[1], 0.20)
    self.assertIsNone(send(receive=False))  # stop after two missed camera periods
    self.assertEqual(send(brake=True), (0., 0.))

  def test_nudge_and_override(self):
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
    def steering_after_let_go(wanted, wheel, kph=25.):
      controller = CarController(DBC_NAMES, get_safety_CP())
      CC = structs.CarControl(latActive=True)
      CC.actuators.steeringAngleDeg = wanted
      CS = SimpleNamespace(driver_override=False, adas_lka=self.unpack(bytes.fromhex(REAL_ADAS_LKA["off"][0])), camera_timestamp=1,
                           camera_aeb=False, camera_counter=0, steer_loopback_timestamp=1,
                           out=structs.CarState(steeringAngleDeg=wheel, vEgoRaw=kph / 3.6))
      CS.steer_loopback = {"COUNTER": 15, "addc_lka_steering_wheel_angle": wheel, "addc_lka_steer_wheel_ang_req": 0}
      controller.update(CC.as_reader(), CS, 0)
      return controller.lat_active_last

    self.assertTrue(steering_after_let_go(100., 73.))
    self.assertTrue(steering_after_let_go(100., 100. - 44.))
    self.assertFalse(steering_after_let_go(24., 308., kph=5.))

  def test_accel_replaces_only_the_request(self):
    # with openpilot longitudinal, only addc_acc_target_acc changes besides the steering fields
    for hexdata in REAL_ADAS_LKA["acc"]:
      dat = bytes.fromhex(hexdata)
      camera = self.unpack(dat)
      for accel in (-3.5, -0.75, 0.0, 1.2):
        _, out, _ = leapmotorcan.create_steering_control(CANPacker("leapmotor_b10"), get_adas_values(camera),
                                                         camera["addc_lka_steering_wheel_angle"], False, 0., accel, 1)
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
      cs = SimpleNamespace(adas_lka=active, camera_timestamp=1, camera_aeb=leapmotorcan.stock_aeb(active),
                           driver_override=False, steer_loopback=None, out=structs.CarState())
      _, frames = CarController(DBC_NAMES, cp).update(cc.as_reader(), cs, 0)
      self.assertEqual(frames, [])


if __name__ == "__main__":
  unittest.main()
