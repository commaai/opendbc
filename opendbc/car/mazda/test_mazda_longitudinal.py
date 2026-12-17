import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs, uds
from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.radar_session import radar_session_request
from opendbc.car.mazda.values import CAR


class TestMazdaLongitudinal(unittest.TestCase):
  def setUp(self):
    self.CI = CarInterface(CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], True, False, False))
    self.CI.update([])  # Register signals read through the parsers' lazy API.
    self.packer = CANPacker("mazda_2017")
    self.frame = 0
    self.control = structs.CarControl()

  def step(self, *, speed=0, booting=False, stock=True, engine=True, armed=False, engaged=False, hold=False, response=None):
    values = {
      "CAM_LANEINFO": {"NO_ERR_BIT": int(booting)},
      "ENGINE_DATA": {"SPEED": speed},
      "PEDALS": {"ACC_OFF": int(armed), "ACC_ACTIVE": int(engaged), "STANDSTILL": int(speed == 0)},
      "EPB": {"HOLD_STATE": 3 if hold else 2},
    }
    frames = []
    for bus in (Bus.pt, Bus.cam):
      parser = self.CI.can_parsers[bus]
      for msg in parser.message_states.values():
        if msg.name == "RADAR_UDS_RESPONSE" or (not stock and msg.name in ("CRZ_INFO", "CRZ_CTRL")):
          continue
        if not engine and msg.name == "ENGINE_DATA":
          continue
        frames.append(CanData(*self.packer.make_can_msg(msg.name, parser.bus, values.get(msg.name, {}))))
    if response is not None:
      frames.append(CanData(0x76c, response, 0))
    self.frame += 1
    now = self.frame * 10_000_000
    state = self.CI.update([(now, frames)])
    _, sends = self.CI.apply(self.control.as_reader(), now)
    return state, sends

  def test_availability_is_alpha_on_cx5_only(self):
    for car, release in ((CAR.MAZDA_CX5_2022, True), (CAR.MAZDA_CX9_2021, False), (CAR.MAZDA_CX5, False)):
      params = CarInterface.get_params(car, gen_empty_fingerprint(), [], True, release, False)
      self.assertFalse(params.openpilotLongitudinalControl)
      self.assertEqual(params.alphaLongitudinalAvailable, car == CAR.MAZDA_CX5_2022)

  def test_moving_radar_takeover_requires_ready_camera_and_ack(self):
    for conditions in ({"stock": False}, {"stock": False, "engine": False}, {"engine": False}, {"engaged": True}, {"booting": True}):
      for _ in range(105):
        state, sends = self.step(speed=10, **conditions)
        self.assertFalse(state.cruiseState.enabled)
        self.assertFalse({0x764, 0x21b, 0x361} & {msg[0] for msg in sends})

    _, sends = self.step(speed=10)
    program = radar_session_request(uds.SESSION_TYPE.PROGRAMMING)
    self.assertTrue(program in sends, sends)
    retries = 0
    for _ in range(60):
      state, sends = self.step(speed=10, stock=False, armed=True)
      self.assertFalse(state.cruiseState.available)
      self.assertFalse({0x21b, 0x361} & {msg[0] for msg in sends})
      retries += program in sends
    self.assertEqual(retries, 1)

    self.step(speed=10, stock=False, armed=True, response=bytes.fromhex("065002003201f400"))
    cruise_buses = set()
    for _ in range(3):
      state, sends = self.step(speed=10, stock=False, armed=True)
      cruise_buses.update(bus for addr, _, bus in sends if addr == 0x21b)
    self.assertTrue(state.cruiseState.available)
    self.assertEqual(cruise_buses, {0, 2})
    self.assertFalse(state.standstill)

    state, sends = self.step(speed=10, engaged=True)
    self.assertTrue(state.accFaulted)
    self.assertFalse(state.cruiseState.enabled)
    self.assertFalse({0x21b, 0x361} & {msg[0] for msg in sends})

  def test_body_hold_release_uses_one_checksummed_pulse(self):
    self.step()
    self.step(stock=False, armed=True, response=bytes.fromhex("065002003201f400"))
    for _ in range(30):
      state, _ = self.step(stock=False, armed=True)
    self.assertTrue(state.standstill)
    self.assertFalse(state.cruiseState.standstill)

    self.control.enabled = True
    self.control.longActive = True
    self.control.actuators.accel = -1
    self.control.actuators.longControlState = structs.CarControl.Actuators.LongControlState.stopping
    for _ in range(4):
      _, sends = self.step(stock=False, engaged=True, hold=True)
      for addr, dat, _ in sends:
        if addr == 0x21c:
          self.assertFalse(dat[6] & 0x10)  # ACC_ACTIVE_2 is clear while the body holds the brakes.
    self.control.actuators.accel = 0.5
    self.control.actuators.longControlState = structs.CarControl.Actuators.LongControlState.starting
    pulses = []
    for _ in range(50):
      _, sends = self.step(stock=False, engaged=True, hold=True)
      pulse = next((dat for addr, dat, bus in sends if addr == 0x21b and bus == 0 and dat[6] & 0x40), None)
      if pulse is not None:
        pulses.append(pulse)
        crz_ctrl = next(dat for addr, dat, bus in sends if addr == 0x21c and bus == 0)
        self.assertTrue(crz_ctrl[6] & 0x10)
    self.assertEqual(len(pulses), 9)
    for dat in pulses:
      self.assertEqual(dat[:6], bytes.fromhex("01ffe1ffe680"))
      self.assertFalse(dat[5] & 4)
      self.assertEqual(dat[7], ~(sum(dat[:7]) - 0x40) & 0xff)

  def test_interrupted_takeover_restores_stock_session(self):
    self.step()
    ack = bytes.fromhex("065002003201f400")
    _, sends = self.step(speed=3, stock=False, engaged=True, response=ack)
    restore = radar_session_request(uds.SESSION_TYPE.DEFAULT)
    self.assertTrue(restore in sends, sends)

    self.control.enabled = True
    self.control.longActive = True
    self.control.actuators.accel = 1.0
    standby = []
    for _ in range(6):
      state, sends = self.step(speed=3, stock=False)
      self.assertTrue(state.accFaulted)
      self.assertFalse(state.cruiseState.enabled)
      standby.extend(dat for addr, dat, _ in sends if addr == 0x21b)
    self.assertTrue(standby)
    self.assertTrue(all(not dat[4] & 2 for dat in standby))
    _, sends = self.step()
    self.assertFalse({0x21b, 0x361} & {msg[0] for msg in sends})

    sent = []
    self.CI.deinit(self.CI.CP, None, sent.extend)
    self.assertEqual(sent, [restore])
