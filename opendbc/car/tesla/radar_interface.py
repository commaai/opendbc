from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.tesla.values import DBC, TeslaFlags

RADAR_START_ADDR = 0x410
RADAR_MSG_COUNT = 80  # 40 points * 2 messages each

# Model S HW1 Bosch radar: RadarPoint{i}_A at 0x310 + 3 * i, RadarPoint{i}_B right after it
BOSCH_RADAR_START_ADDR = 0x310
BOSCH_RADAR_POINT_COUNT = 32
BOSCH_RADAR_FREQ = 10  # 9-12 Hz observed
# The radar takes ~5s to start sending, but the Autopilot camera's messages to it are on its CAN from the start
BOSCH_RADAR_CAN_ADDR = 0x199


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  if CP.flags & TeslaFlags.HW1:
    messages = [('TeslaRadarSguInfo', BOSCH_RADAR_FREQ)]
    point_count, freq = BOSCH_RADAR_POINT_COUNT, BOSCH_RADAR_FREQ
  else:
    messages = [('RadarStatus', 16)]
    point_count, freq = RADAR_MSG_COUNT // 2, 16

  for i in range(point_count):
    messages.extend([
      (f'RadarPoint{i}_A', freq),
      (f'RadarPoint{i}_B', freq),
    ])

  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.bosch = bool(CP.flags & TeslaFlags.HW1)
    if self.bosch:
      self.point_count = BOSCH_RADAR_POINT_COUNT
      self.trigger_msg = BOSCH_RADAR_START_ADDR + 3 * (BOSCH_RADAR_POINT_COUNT - 1) + 1  # RadarPoint31_B
    else:
      self.point_count = RADAR_MSG_COUNT // 2
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.bosch:
      radar_status = rcp.vl['TeslaRadarSguInfo']
      if radar_status['RADC_HWFail'] or radar_status['RADC_SensorDirty']:
        ret.errors.radarFault = True
    else:
      radar_status = rcp.vl['RadarStatus']
      if radar_status['shortTermUnavailable']:
        ret.errors.radarUnavailableTemporary = True
      if radar_status['sensorBlocked'] or radar_status['vehDynamicsError']:
        ret.errors.radarFault = True

    for i in range(self.point_count):
      msg_a = rcp.vl[f'RadarPoint{i}_A']
      msg_b = rcp.vl[f'RadarPoint{i}_B']

      # Make sure msg A and B are together
      if msg_a['Index'] != msg_b['Index2']:
        continue

      if not msg_a['Tracked']:
        if i in self.pts:
          del self.pts[i]
        continue

      if i not in self.pts:
        self.pts[i] = structs.RadarData.RadarPoint()
        self.pts[i].trackId = self.track_id
        self.track_id += 1

      self.pts[i].dRel = msg_a['LongDist']
      self.pts[i].yRel = msg_a['LatDist']
      self.pts[i].vRel = msg_a['LongSpeed']

    ret.points = list(self.pts.values())
    return ret
