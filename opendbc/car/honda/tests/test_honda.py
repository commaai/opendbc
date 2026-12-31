import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.honda.hondacan import CanBus
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC, HondaFlags


class TestHondaFingerprint(unittest.TestCase):
  def test_tja_bosch_only(self):
    for car_model in CAR:
      if car_model.config.flags & HondaFlags.BOSCH_TJA_CONTROL:
        assert car_model.config.flags & HondaFlags.BOSCH, "Nidec car found with TJA control"


class TestHondaCarState(unittest.TestCase):
  def test_bosch_stock_acc_fault(self):
    # (ACC_FAULTED, ACC_PROBLEM, FCM_PROBLEM) -> accFaulted
    cases = [
      ((0, 0, 0), False),
      ((1, 0, 0), False),  # radar starting up
      ((1, 1, 0), True),
      ((1, 0, 1), True),
      ((0, 1, 1), False),
    ]
    for car_model in CAR:
      if not car_model.config.flags & HondaFlags.BOSCH or car_model.config.flags & HondaFlags.BOSCH_RADARLESS:
        continue
      CP = CarInterface.get_params(car_model, gen_empty_fingerprint(), [], False, False, False)
      packer = CANPacker(DBC[car_model][Bus.pt])
      bus = CanBus(CP).pt
      for (acc_faulted, acc_problem, fcm_problem), expected in cases:
        with self.subTest(car_model=car_model, acc_faulted=acc_faulted, acc_problem=acc_problem, fcm_problem=fcm_problem):
          CI = CarInterface(CP)
          for i in range(3):
            msgs = [
              packer.make_can_msg("ACC_CONTROL", bus, {"ACC_FAULTED": acc_faulted}),
              packer.make_can_msg("ACC_HUD", bus, {"ACC_PROBLEM": acc_problem, "FCM_PROBLEM": fcm_problem}),
            ]
            CS = CI.update([(int(i * 1e8), [CanData(*msg) for msg in msgs])])
          self.assertEqual(CS.accFaulted, expected)
