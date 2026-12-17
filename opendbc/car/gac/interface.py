from opendbc.car import structs, get_safety_config
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.gac.carcontroller import CarController
from opendbc.car.gac.carstate import CarState


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'gac'
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gac)]
    ret.dashcamOnly = True

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.1  # measured angle follows the camera command ~50-100 ms later
    ret.steerLimitTimer = 0.4
    ret.steerAtStandstill = False

    ret.radarUnavailable = True
    ret.alphaLongitudinalAvailable = False
    return ret
