import numpy as np
from opendbc.car import Bus, get_safety_config, structs, uds
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.lead import BIRTH_SPEED, FOLLOW_TABLE, lead_holds
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CarControllerParams, DBC, Ecu, FordFlags, RADAR, FordSafetyFlags, TRON_RADAR_ADDR
from opendbc.car.interfaces import CarInterfaceBase

TransmissionType = structs.CarParams.TransmissionType

# TRON radar silence: the radar is silenced at start
RADAR_SILENCE_REQUEST = bytes([uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL, uds.SESSION_TYPE.PROGRAMMING])


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.low, structs.CarState.GearShifter.manumatic)

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    # PCM doesn't allow acceleration near cruise_speed,
    # so limit limits of pid to prevent windup
    ACCEL_MAX_VALS = [CarControllerParams.ACCEL_MAX, 0.2]
    ACCEL_MAX_BP = [cruise_speed - 2., cruise_speed - .4]
    return CarControllerParams.ACCEL_MIN, np.interp(current_speed, ACCEL_MAX_BP, ACCEL_MAX_VALS)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "ford"

    ret.radarUnavailable = Bus.radar not in DBC[candidate]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 1.0
    ret.steerAtStandstill = True

    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.5]

    if not ret.radarUnavailable and DBC[candidate][Bus.radar] == RADAR.DELPHI_MRR:
      # average of 33.3 Hz radar timestep / 4 scan modes = 60 ms
      # MRR_Header_Timestamps->CAN_DET_TIME_SINCE_MEAS reports 61.3 ms
      ret.radarDelay = 0.06

    CAN = CanBus(fingerprint=fingerprint)
    cfgs = [get_safety_config(structs.CarParams.SafetyModel.ford)]
    if CAN.main >= 4:
      cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
    ret.safetyConfigs = cfgs

    # TRON: ACCDATA is signed, so alpha longitudinal silences the front radar and drives the truck with a made-up lead
    ret.alphaLongitudinalAvailable = ret.radarUnavailable
    if (alpha_long and ret.alphaLongitudinalAvailable) or not ret.radarUnavailable:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LONG_CONTROL.value
      ret.openpilotLongitudinalControl = True

    if ret.flags & FordFlags.CANFD:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.CANFD.value

      # LateralMotionControl2, ACCDATA are 16 bytes on TRON platforms
      if ret.flags & FordFlags.TRON:
        ret.dashcamOnly = is_release
        if fingerprint[CAN.camera].get(0x3d6) == 16:
          ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.TRON.value
          if ret.openpilotLongitudinalControl:
            ret.flags |= FordFlags.RADAR_SILENCE.value
            ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.RADAR_SILENCE.value
        else:
          carlog.error('dashcamOnly: expected 16 byte messages from the camera')
          ret.dashcamOnly = True
      # Other platforms with these cameras are not supported
      elif len(fingerprint[CAN.camera]):
        if fingerprint[CAN.camera].get(0x3d6) != 8 or fingerprint[CAN.camera].get(0x186) != 8:
          carlog.error('dashcamOnly: SecOC is unsupported')
          ret.dashcamOnly = True
    else:
      # Lock out if the car does not have needed lateral and longitudinal control APIs.
      # Note that we also check CAN for adaptive cruise, but no known signal for LCA exists
      pscm_config = next((fw for fw in car_fw if fw.ecu == Ecu.eps and b'\x22\xDE\x01' in fw.request), None)
      if pscm_config:
        if len(pscm_config.fwVersion) != 24:
          carlog.error('dashcamOnly: Invalid EPS FW version')
          ret.dashcamOnly = True
        else:
          config_tja = pscm_config.fwVersion[7]  # Traffic Jam Assist
          config_lca = pscm_config.fwVersion[8]  # Lane Centering Assist
          if config_tja != 0xFF or config_lca != 0xFF:
            carlog.error('dashcamOnly: Car lacks required lateral control APIs')
            ret.dashcamOnly = True

    # Auto Transmission: 0x732 ECU or Gear_Shift_by_Wire_FD1
    found_ecus = [fw.ecu for fw in car_fw]
    if Ecu.shiftByWire in found_ecus or 0x5A in fingerprint[CAN.main] or docs:
      ret.transmissionType = TransmissionType.automatic
    else:
      ret.transmissionType = TransmissionType.manual
      ret.minEnableSpeed = 20.0 * CV.MPH_TO_MS

    # BSM: Side_Detect_L_Stat, Side_Detect_R_Stat
    # TODO: detect bsm in car_fw?
    if 0x3A6 in fingerprint[CAN.main] and 0x3A7 in fingerprint[CAN.main]:
      ret.flags |= FordFlags.HAS_BSM.value

    # LCA can steer down to zero
    ret.minSteerSpeed = 0.

    ret.autoResumeSng = ret.minEnableSpeed == -1.
    ret.centerToFront = ret.wheelbase * 0.44
    return ret

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> structs.CarState:
    assert isinstance(self.CC, CarController) and isinstance(self.CS, CarState)
    ret = super().update(can_packets)
    ret.longitudinalLost = self.CC.lost_lead_cancel
    # with the radar silenced, openpilot engages once AEB/PCA is off, a valid gap is set, and (below birth speed)
    # a kept lead is within its following gap
    if self.CP.flags & FordFlags.RADAR_SILENCE and not self.CS.radar_live:
      aeb_off = not self.CS.aeb_driver_on and self.CC.aeb_off_sent and (self.CS.aeb_off or self.CS.aeb_ipmb_off)
      ret.carNotReady = not (self.CS.pca_off or aeb_off) or self.CS.acc_gap not in FOLLOW_TABLE or \
                        (ret.vEgo < BIRTH_SPEED and not lead_holds(self.CC.lead, ret.vEgo, self.CS.acc_gap))
    return ret

  @staticmethod
  def init(CP: structs.CarParams, can_recv: CanRecvCallable, can_send: CanSendCallable):
    # the programming session silences the radar, and tester present keeps it there
    if CP.flags & FordFlags.RADAR_SILENCE:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).radar, addr=TRON_RADAR_ADDR, com_cont_req=RADAR_SILENCE_REQUEST)
