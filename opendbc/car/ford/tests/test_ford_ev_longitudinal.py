import unittest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.ford.carcontroller import CarController, apply_creep_compensation
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC, FORD_EV_CARS


class TestFordEVLongitudinal(unittest.TestCase):
  def test_ev_skips_ice_creep_except_standstill_stop(self):
    for ev in FORD_EV_CARS:
      self.assertAlmostEqual(apply_creep_compensation(0.0, 0.5, ev, standstill=False, stopping=False), 0.0)
      self.assertAlmostEqual(apply_creep_compensation(0.1, 1.5, ev, standstill=True, stopping=False), 0.1)
      # Standstill stop hold keeps negative brake hold bias
      self.assertAlmostEqual(apply_creep_compensation(0.0, 0.0, ev, standstill=True, stopping=True), -0.6)

    # ICE cars keep full creep compensation
    self.assertAlmostEqual(apply_creep_compensation(0.0, 0.5, CAR.FORD_EXPLORER_MK6), -0.6)
    self.assertAlmostEqual(apply_creep_compensation(0.0, 0.5), -0.6)

  def test_ev_uses_regen_band_before_hydraulic_brakes(self):
    for candidate in sorted(FORD_EV_CARS):
      fp = gen_empty_fingerprint()
      fp[0][0x5A] = 8
      fp[2].update({0x3D6: 8, 0x186: 8})
      cp = CarInterface.get_params(candidate, fp, [], True, False, False)
      state = CarState(cp)
      state.update(state.get_can_parsers(cp))
      controller = CarController(DBC[candidate], cp)
      parser = CANParser(DBC[candidate][Bus.pt], [("ACCDATA", 50)], controller.CAN.main)

      # Light-to-moderate decel (-0.35 m/s^2): pure motor regen, no hydraulic precharge or brake
      controller.frame = 0
      controller.accel = -0.35
      cc = structs.CarControl(longActive=True, orientationNED=[0., 0., 0.])
      cc.actuators.accel = -0.35
      cc.actuators.longControlState = "pid"
      state.out = structs.CarState(canValid=True, vEgo=15., vEgoRaw=15.).as_reader()
      _, msgs = controller.update(cc.as_reader(), state, 20_000_000)
      parser.update([(20_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 0)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 0)

      # Precharge band (-0.45 m/s^2): precharge=1, brake decel=0
      controller.frame = 2
      controller.accel = -0.45
      cc.actuators.accel = -0.45
      _, msgs = controller.update(cc.as_reader(), state, 40_000_000)
      parser.update([(40_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 1)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 0)

      # Stronger braking (-0.60 m/s^2): both precharge and hydraulic brake active
      controller.frame = 4
      controller.accel = -0.60
      cc.actuators.accel = -0.60
      _, msgs = controller.update(cc.as_reader(), state, 60_000_000)
      parser.update([(60_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 1)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 1)

      # Releasing above -0.15 m/s^2 clears both bits cleanly
      controller.frame = 6
      controller.accel = 0.0
      cc.actuators.accel = 0.0
      _, msgs = controller.update(cc.as_reader(), state, 80_000_000)
      parser.update([(80_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 0)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 0)

      # Standstill stop hold engages precharge, brake, and AccStopStat_B_Rq
      controller.frame = 8
      controller.accel = 0.0
      cc.actuators.accel = 0.0
      cc.actuators.longControlState = "stopping"
      state.out = structs.CarState(canValid=True, vEgo=0.0, vEgoRaw=0.0, standstill=True).as_reader()
      _, msgs = controller.update(cc.as_reader(), state, 100_000_000)
      parser.update([(100_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 1)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 1)
      self.assertEqual(parser.vl["ACCDATA"]["AccStopStat_B_Rq"], 1)

  def test_ev_uphill_stop_asserts_hydraulic_brakes(self):
    for candidate in sorted(FORD_EV_CARS):
      fp = gen_empty_fingerprint()
      fp[0][0x5A] = 8
      fp[2].update({0x3D6: 8, 0x186: 8})
      cp = CarInterface.get_params(candidate, fp, [], True, False, False)
      state = CarState(cp)
      state.update(state.get_can_parsers(cp))
      controller = CarController(DBC[candidate], cp)
      parser = CANParser(DBC[candidate][Bus.pt], [("ACCDATA", 50)], controller.CAN.main)

      # Braking at -0.70 m/s^2 on an uphill grade (+0.07 rad => +0.69 m/s^2 pitch term):
      # accel_pitch_compensated is ~-0.01, but raw accel is below -0.50 so hydraulic brakes must engage.
      controller.frame = 0
      controller.accel = -0.70
      cc = structs.CarControl(longActive=True, orientationNED=[0., 0.07, 0.])
      cc.actuators.accel = -0.70
      cc.actuators.longControlState = "pid"
      state.out = structs.CarState(canValid=True, vEgo=6.7, vEgoRaw=6.7).as_reader()
      _, msgs = controller.update(cc.as_reader(), state, 20_000_000)
      parser.update([(20_000_000, [m for m in msgs if m[0] == 0x186])])
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkPrchg_B_Rq"], 1)
      self.assertEqual(parser.vl["ACCDATA"]["AccBrkDecel_B_Rq"], 1)


if __name__ == "__main__":
  unittest.main()
