from opendbc.car import structs, get_safety_config
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.leapmotor.carcontroller import CarController
from opendbc.car.leapmotor.carstate import CarState
from opendbc.car.leapmotor.values import LeapmotorSafetyFlags


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'leapmotor'

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.leapmotor)]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.15
    ret.steerLimitTimer = 0.4
    ret.steerAtStandstill = False

    ret.radarUnavailable = True

    # Stock ACC retains engagement, set speed and hold. Only the acceleration request changes.
    ret.alphaLongitudinalAvailable = True
    if alpha_long:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[0].safetyParam |= LeapmotorSafetyFlags.LONG_CONTROL.value
      ret.longitudinalActuatorDelay = 0.25

    return ret
