#!/usr/bin/env python3
from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.structs import RadarData
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.car.interfaces import RadarInterfaceBase


def _create_radar_can_parser(CP):
  if CP.flags & ToyotaFlags.RADAR_ACC:
    # Continental ARS510: the target the radar's own ACC follows (50 Hz), the radar's cycle clock and its fault flag
    messages = [('ACC_TARGET_1', 50), ('ACC_TARGET_2', 50), ('ACC_TARGET_3', 50), ('EVENT_STATE', float('nan'))]
    return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)

  if CP.flags & ToyotaFlags.TSS2:
    RADAR_A_MSGS = list(range(0x180, 0x190))
    RADAR_B_MSGS = list(range(0x190, 0x1a0))
  else:
    RADAR_A_MSGS = list(range(0x210, 0x220))
    RADAR_B_MSGS = list(range(0x220, 0x230))

  messages = [(addr, 20) for addr in RADAR_A_MSGS + RADAR_B_MSGS] + [('STATUS_MSG', 10)]

  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    # radar-ACC cars (RAV4 2022-25, C-HR, Yaris) have a Continental ARS510: its ACC target becomes the one point
    self.use_ars510 = bool(CP.flags & ToyotaFlags.RADAR_ACC)
    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP)
    if self.use_ars510:
      self.trigger_msg = 0x239  # ACC_TARGET_3, last of the ACC target frames, carries the radar's cycle clock
      self.ars510_cycle = None
      self.ars510_fault_cycles = 0
      return

    if CP.flags & ToyotaFlags.TSS2:
      self.RADAR_A_MSGS = list(range(0x180, 0x190))
      self.RADAR_B_MSGS = list(range(0x190, 0x1a0))
    else:
      self.RADAR_A_MSGS = list(range(0x210, 0x220))
      self.RADAR_B_MSGS = list(range(0x220, 0x230))

    self.valid_cnt = {key: 0 for key in self.RADAR_A_MSGS}

    self.trigger_msg = self.RADAR_B_MSGS[-1]

  def _update_ars510(self, rcp, updated_messages):
    if 0x196 in updated_messages:
      # Ignore the single fault at power-up. A blocked radar holds the flag.
      self.ars510_fault_cycles = self.ars510_fault_cycles + 1 if rcp.vl['EVENT_STATE']['RADAR_FAULT'] else 0

    # The 50 Hz frames repeat until the radar recomputes the target (~60 ms).
    clock = rcp.vl['ACC_TARGET_3']
    if clock['TIMESTAMP'] == self.ars510_cycle:
      return None

    target, position = rcp.vl['ACC_TARGET_1'], rcp.vl['ACC_TARGET_2']
    can_valid = rcp.can_valid
    # Messages can span batches. Match the three frames by their shared 50 Hz counter.
    if can_valid and not (target['COUNTER'] == position['COUNTER'] == clock['COUNTER']):
      return None
    self.ars510_cycle = clock['TIMESTAMP']

    ret = RadarData()
    if not can_valid:
      ret.errors.canError = True
    elif self.ars510_fault_cycles >= 2:
      ret.errors.radarUnavailableTemporary = True
    elif target['STATE'] == 5 and position['PRESENT']:
      # The radar reuses TARGET_ID. Start a new track on a switch or after a gap.
      target_id = int(target['TARGET_ID'])
      if target_id not in self.pts:
        self.pts = {target_id: RadarData.RadarPoint(trackId=self.track_id)}
        self.track_id += 1
      pt = self.pts[target_id]
      pt.dRel = position['LONG_DIST']
      pt.yRel = position['LAT_DIST']
      pt.vRel = target['REL_SPEED']
      ret.points = [pt]
      return ret

    self.pts.clear()
    return ret

  def _update(self, rcp, updated_messages):
    if self.use_ars510:
      return self._update_ars510(rcp, updated_messages)

    ret = RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if rcp.vl['STATUS_MSG']['RADAR_STATUS'] != 1 or rcp.vl['STATUS_MSG']['RADAR_PRE_FAULT'] != 0:
      ret.errors.radarUnavailableTemporary = True

    for ii in sorted(updated_messages):
      if ii in self.RADAR_A_MSGS:
        cpt = rcp.vl[ii]

        if cpt['LONG_DIST'] >= 255 or cpt['NEW_TRACK']:
          self.valid_cnt[ii] = 0    # reset counter
        if cpt['VALID'] and cpt['LONG_DIST'] < 255:
          self.valid_cnt[ii] += 1
        else:
          self.valid_cnt[ii] = max(self.valid_cnt[ii] - 1, 0)

        score = rcp.vl[ii+16]['SCORE']
        # print ii, self.valid_cnt[ii], score, cpt['VALID'], cpt['LONG_DIST'], cpt['LAT_DIST']

        # radar point only valid if it's a valid measurement and score is above 50
        if cpt['VALID'] or (score > 50 and cpt['LONG_DIST'] < 255 and self.valid_cnt[ii] > 0):
          if ii not in self.pts or cpt['NEW_TRACK']:
            self.pts[ii] = RadarData.RadarPoint()
            self.pts[ii].trackId = self.track_id
            self.track_id += 1
          self.pts[ii].dRel = cpt['LONG_DIST']  # from front of car
          self.pts[ii].yRel = -cpt['LAT_DIST']  # in car frame's y axis, left is positive
          self.pts[ii].vRel = cpt['REL_SPEED']
        else:
          if ii in self.pts:
            del self.pts[ii]

    ret.points = list(self.pts.values())
    return ret
