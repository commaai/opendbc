from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import AEB_FEATURE, CanBus
from opendbc.car.ford.lead import FOLLOW_TABLE
from opendbc.car.ford.values import DBC, TRON_RADAR_DBC, CarControllerParams, FordFlags
from opendbc.car.interfaces import CarStateBase

# the camera's frames on the radar's pair, which the radar's frames follow
RADAR_PAIR_MSGS = ('IPMA_Radar_Clock', 'IPMA_Radar_Motion', 'IPMA_Radar_HostMotion')
# the radar's own header, each of its cycles while it still sends
RADAR_HEADER_MSG = 'MRR_Header_Detections'
# no stand-in for this long after the radar's last frame: the safety mode's 200 ms, and a frame
RADAR_LIVE_FRAMES = 25
# automatic emergency braking (the menu's feature 0x840) is asked off once a second from 5 to 30 s of a silent radar;
# the safety mode passes the request from its own 4th second. openpilot counts on it from 10 s
AEB_OFF_START = 500
AEB_OFF_STEP = 100
AEB_OFF_TRIES = 26
AEB_OFF_READY = 1000

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    if CP.transmissionType == TransmissionType.automatic:
      self.shifter_values = can_define.dv["PowertrainData_10"]["TrnRng_D_Rq"]

    self.distance_button = 0
    self.lc_button = 0
    # TRON radar silence
    self.radar_clock: dict[str, float] = {}
    self.radar_motion: dict[str, float] = {}
    self.radar_host_motion: dict[str, float] = {}
    self.radar_pair_seen = False
    self.radar_live_frames = 0
    self.radar_live = False
    self.radar_silence_frame = 0
    self.aeb_driver_on = False
    self.aeb_ipmb_seen = False
    self.aeb_ipmb_off = False
    self.aeb_off = False
    self.aeb_off_request = False
    self.pers_index = 0
    self.pca_off = False
    self.acc_adaptive = False
    self.iacc_on = False
    self.acc_gap = 3
    self.acc_set_speed = 0.0
    self.acc_hold_resume = False
    self.ford_accel = 0.0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    # Occasionally on startup, the ABS module recalibrates the steering pinion offset, so we need to block engagement
    # The vehicle usually recovers out of this state within a minute of normal driving
    ret.vehicleSensorsInvalid = cp.vl["SteeringPinion_Data"]["StePinCompAnEst_D_Qf"] != 3

    # car speed
    ret.vEgoRaw = cp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.yawRate = cp.vl["Yaw_Data_FD1"]["VehYaw_W_Actl"]
    ret.standstill = cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1

    # gas pedal
    ret.gasPressed = cp.vl["EngVehicleSpThrottle"]["ApedPos_Pc_ActlArb"] / 100. > 1e-6

    # brake pedal
    ret.brakePressed = cp.vl["EngBrakeData"]["BpedDrvAppl_D_Actl"] == 2
    ret.parkingBrake = cp.vl["DesiredTorqBrk"]["PrkBrkStatus"] in (1, 2)

    # steering wheel
    ret.steeringAngleDeg = cp.vl["SteeringPinion_Data"]["StePinComp_An_Est"]
    ret.steeringTorque = cp.vl["EPAS_INFO"]["SteeringColumnTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    ret.steerFaultTemporary = cp.vl["EPAS_INFO"]["EPAS_Failure"] == 1
    ret.steerFaultPermanent = cp.vl["EPAS_INFO"]["EPAS_Failure"] in (2, 3)
    ret.espDisabled = cp.vl["Cluster_Info1_FD1"]["DrvSlipCtlMde_D_Rq"] != 0  # 0 is default mode
    # the PSCM stops lane assist (LaActAvail_D_Actl -> 0) when ABS is active
    ret.espActive = bool(cp.vl["DesiredTorqBrk"]["AbsActv_B_Actl"])

    if self.CP.flags & FordFlags.CANFD:
      # this signal is always 0 on non-CAN FD cars
      ret.steerFaultTemporary |= cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] not in (1, 2, 3)

    # cruise state
    if self.CP.flags & FordFlags.TRON:
      is_metric = cp_cam.vl["IPMA_Data2"]["IsaVLimUnit_D_Rq"] == 1
    elif not self.CP.flags & FordFlags.CANFD:
      is_metric = cp.vl["INSTRUMENT_PANEL"]["METRIC_UNITS"] == 1
    else:
      is_metric = False
    ret.cruiseState.speed = cp.vl["EngBrakeData"]["Veh_V_DsplyCcSet"] * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    ret.cruiseState.enabled = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (4, 5)
    ret.cruiseState.available = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = cp.vl["Cluster_Info1_FD1"]["AccEnbl_B_RqDrv"] == 0
    ret.cruiseState.standstill = cp.vl["EngBrakeData"]["AccStopMde_D_Rq"] == 3
    ret.accFaulted = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (1, 2)
    if not self.CP.openpilotLongitudinalControl:
      ret.accFaulted = ret.accFaulted or cp_cam.vl["ACCDATA"]["CmbbDeny_B_Actl"] == 1

    # gear
    if self.CP.transmissionType == TransmissionType.automatic:
      gear = self.shifter_values.get(cp.vl["PowertrainData_10"]["TrnRng_D_Rq"])
      ret.gearShifter = self.parse_gear_shifter(gear)
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(cp.vl["BCM_Lamp_Stat_FD1"]["RvrseLghtOn_B_Stat"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # safety
    ret.stockFcw = bool(cp_cam.vl["ACCDATA_3"]["FcwVisblWarn_B_Rq"])
    ret.stockAeb = bool(cp_cam.vl["ACCDATA_2"]["CmbbBrkDecel_B_Rq"])

    # button presses
    ret.leftBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 1
    ret.rightBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 2
    # TODO: block this going to the camera otherwise it will enable stock TJA
    ret.genericToggle = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])
    prev_distance_button = self.distance_button
    prev_lc_button = self.lc_button
    self.distance_button = cp.vl["Steering_Data_FD1"]["AccButtnGapTogglePress"]
    self.lc_button = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])

    # lock info
    ret.doorOpen = any([cp.vl["BodyInfo_3_FD1"]["DrStatDrv_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatPsngr_B_Actl"],
                        cp.vl["BodyInfo_3_FD1"]["DrStatRl_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatRr_B_Actl"]])
    ret.seatbeltUnlatched = cp.vl["RCMStatusMessage2_FD1"]["FirstRowBuckleDriver"] == 2

    # blindspot sensors
    if self.CP.flags & FordFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & FordFlags.CANFD else cp
      ret.leftBlindspot = cp_bsm.vl["Side_Detect_L_Stat"]["SodDetctLeft_D_Stat"] != 0
      ret.rightBlindspot = cp_bsm.vl["Side_Detect_R_Stat"]["SodDetctRight_D_Stat"] != 0

    # Stock steering buttons so that we can passthru blinkers etc.
    self.buttons_stock_values = cp.vl["Steering_Data_FD1"]
    # Stock values from IPMA so that we can retain some stock functionality
    self.acc_tja_status_stock_values = cp_cam.vl["ACCDATA_3"]
    self.lkas_status_stock_values = cp_cam.vl["IPMA_Data"]

    if self.CP.flags & FordFlags.TRON:
      # adaptive/IACC state and menu profile index (default 0 until 0x3E0 arrives) drive camera-side ACC cancel
      self.acc_adaptive = cp_cam.vl["ACCDATA_3"]["AccMemEnbl_B_RqDrv"] == 1
      self.iacc_on = cp_cam.vl["ACCDATA_3"]["IaccLamp_D_Rq"] == 1
      self.pers_index = int(cp.vl["Personality_Data_FD1"]["MsgCntrPersIndex_D_Rq"])
      if cp_cam.ts_nanos["ACCDATA_3"]["AccMemEnbl_B_RqDrv"] != 0:
        ret.cruiseState.nonAdaptive = ret.cruiseState.nonAdaptive or not self.acc_adaptive

    if self.CP.flags & FordFlags.RADAR_SILENCE:
      cp_radar = can_parsers[Bus.radar]
      self.radar_clock = cp_radar.vl["IPMA_Radar_Clock"]
      self.radar_motion = cp_radar.vl["IPMA_Radar_Motion"]
      self.radar_host_motion = cp_radar.vl["IPMA_Radar_HostMotion"]
      self.radar_pair_seen = self.radar_pair_seen or all(any(cp_radar.vl_all[name].values()) for name in RADAR_PAIR_MSGS)
      # the radar still sending after the request that silences it
      radar_frame = any(cp_radar.vl_all[RADAR_HEADER_MSG].values())
      self.radar_live_frames = RADAR_LIVE_FRAMES if radar_frame else max(self.radar_live_frames - 1, 0)
      self.radar_live = self.radar_live_frames > 0
      self.pca_off = cp_cam.vl["ACCDATA_3"]["FcwMemStat_B_Actl"] == 0
      # Jerk-limited ACC acceleration request from ACCDATA (0x186, m/s^2):
      # AccBrkTot_A_Rq is the exact jerk-limited ABS brake request when AccBrkDecel_B_Rq is 1 (echoes a_ego when 0);
      # min(AccPrpl_A_Pred, AccPrpl_A_Rq) gives the jerk-limited PCM command when propulsion is active (>-4.9) while
      # stripping F-150's +1.0 m/s^2 brake-exit offset and pre-jerk-limiter spikes.
      acc_brk_decel = bool(cp_cam.vl["ACCDATA"]["AccBrkDecel_B_Rq"])
      acc_brk_tot = cp_cam.vl["ACCDATA"]["AccBrkTot_A_Rq"]
      acc_prpl_pred = cp_cam.vl["ACCDATA"]["AccPrpl_A_Pred"]
      acc_prpl_rq = cp_cam.vl["ACCDATA"]["AccPrpl_A_Rq"]
      if acc_brk_decel:
        self.ford_accel = acc_brk_tot
      elif acc_prpl_rq > -4.9:
        self.ford_accel = min(acc_prpl_pred, acc_prpl_rq)
      elif acc_prpl_pred > -4.9:
        # AccPrpl_A_Rq held at its inactive value while AccPrpl_A_Pred is live, as on the Maverick
        self.ford_accel = acc_prpl_pred
      else:
        self.ford_accel = min(acc_prpl_pred, acc_brk_tot)
      # the gap setting picks the lead's tables; the camera's set-speed controller tracks Veh_V_RqCcSet (0x202)
      # rather than cluster display speed (0x165)
      self.acc_gap = int(cp_cam.vl["ACCDATA_3"]["AccTGap_D_Dsply"])
      rq_set_kph = cp.vl["EngVehicleSpThrottle2"]["Veh_V_RqCcSet"]
      self.acc_set_speed = rq_set_kph * CV.KPH_TO_MS if 0.0 < rq_set_kph < 255.0 else ret.cruiseState.speed

      # automatic emergency braking off for this ignition, asked of the camera as the truck's menu asks it, unless the
      # driver switches it on in the menu (0x3E0 from the gateway, on its way to the camera)
      menu = cp.vl_all["Personality_Data_FD1"]
      for op, feature, value in zip(menu["MsgCntrDsplyOp_D_Rq"], menu["MsgCntrFeatNoRq"], menu["MsgCntrFeatConfigRq"], strict=True):
        if op == 2 and feature == AEB_FEATURE:
          self.aeb_driver_on = value != 0
          if self.aeb_driver_on:
            self.aeb_ipmb_off = False
      # non-blocking 0x3EE (Personality_IPMB_Data) readback confirms 0x840=0 early once requests have started;
      # an explicit nonzero readback prevents the 10 s fallback timer from assuming AEB is off
      ipmb = cp_cam.vl_all["Personality_IPMB_Data"]
      for feature, value in zip(ipmb["FeatNoIpmbActl"], ipmb["FeatConfigIpmbActl"], strict=True):
        if feature == AEB_FEATURE and self.radar_silence_frame > AEB_OFF_START:
          self.aeb_ipmb_seen = True
          self.aeb_ipmb_off = value == 0 and not self.aeb_driver_on
      # counted while the radar is silent: while it still sends, stock cruise and braking stay as the driver set them
      tries = (self.radar_silence_frame - AEB_OFF_START) // AEB_OFF_STEP
      self.aeb_off_request = not self.radar_live and not self.aeb_driver_on and \
                             (self.radar_silence_frame - AEB_OFF_START) % AEB_OFF_STEP == 0 and 0 <= tries < AEB_OFF_TRIES
      self.aeb_off = not self.aeb_driver_on and (self.aeb_ipmb_off if self.aeb_ipmb_seen else self.radar_silence_frame >= AEB_OFF_READY)
      if not self.radar_live:
        self.radar_silence_frame += 1
        # openpilot pulls away by moving its lead off; once the 30 s auto-resume hold expires
        # (AccStopRes_B_Dsply=1 or AccStopStat_D_Dsply=3), also pulse resume while openpilot asks to move
        self.acc_hold_resume = ret.cruiseState.standstill and (cp_cam.vl["ACCDATA_3"]["AccStopRes_B_Dsply"] == 1 or
                                                               cp_cam.vl["ACCDATA_3"]["AccStopStat_D_Dsply"] == 3)
        ret.cruiseState.standstill = False
      else:
        self.acc_hold_resume = False

      # no engaging with emergency braking on or no gap setting, nor slow with no lead kept (CarInterface.update)
      ret.carNotReady = not self.radar_live and (not (self.pca_off or self.aeb_off) or self.acc_gap not in FOLLOW_TABLE)

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.lc_button, prev_lc_button, {1: ButtonType.lkas}),
    ]

    return ret

  @staticmethod
  def get_can_parsers(CP):
    # the truck's menu requests come once a second, and only on some trucks; 0x3EE answers menu writes from IPMA
    pt_msgs = []
    cam_msgs = []
    if CP.flags & FordFlags.TRON:
      pt_msgs.append(("Personality_Data_FD1", float('nan')))
      cam_msgs.append(("IPMA_Data2", float('nan')))
      if CP.flags & FordFlags.RADAR_SILENCE:
        pt_msgs.append(("EngVehicleSpThrottle2", float('nan')))
        cam_msgs.append(("Personality_IPMB_Data", float('nan')))
    pt_parser = CANParser(DBC[CP.carFingerprint][Bus.pt], pt_msgs, CanBus(CP).main)
    if 0x202 in pt_parser.message_states:
      # TRON 0x202 (EngVehicleSpThrottle2) uses SecOC bytes 8-15 rather than the legacy DBC counter/checksum
      pt_parser.message_states[0x202].ignore_counter = True
      pt_parser.message_states[0x202].ignore_checksum = True
    parsers = {
      Bus.pt: pt_parser,
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CanBus(CP).camera),
    }
    if CP.flags & FordFlags.RADAR_SILENCE:
      parsers[Bus.radar] = CANParser(TRON_RADAR_DBC, [(name, float('nan')) for name in (*RADAR_PAIR_MSGS, RADAR_HEADER_MSG)],
                                     CanBus(CP).radar)
    return parsers
