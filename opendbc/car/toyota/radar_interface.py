#!/usr/bin/env python3
from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.structs import RadarData
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.car.interfaces import RadarInterfaceBase

TSS3_GEOMETRY_MSGS = [0x180, 0x181, 0x182]
TSS3_MOTION_MSGS = [0x183, 0x184, 0x185]
TSS3_SLOTS = 8
TSS3_DIST_INVALID = 0xFFF8 * 0.005


def _create_radar_can_parser(CP):
  if CP.flags & ToyotaFlags.TSS3:
    messages = [(msg, 20) for msg in TSS3_GEOMETRY_MSGS + TSS3_MOTION_MSGS]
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
    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP)
    if CP.flags & ToyotaFlags.TSS3:
      self.trigger_msg = TSS3_MOTION_MSGS[-1]
      self.prev_scan = 0
      return

    if CP.flags & ToyotaFlags.TSS2:
      self.RADAR_A_MSGS = list(range(0x180, 0x190))
      self.RADAR_B_MSGS = list(range(0x190, 0x1a0))
    else:
      self.RADAR_A_MSGS = list(range(0x210, 0x220))
      self.RADAR_B_MSGS = list(range(0x220, 0x230))

    self.valid_cnt = {key: 0 for key in self.RADAR_A_MSGS}
    self.trigger_msg = self.RADAR_B_MSGS[-1]

  def update(self, can_strings):
    if self.rcp is None or not self.CP.flags & ToyotaFlags.TSS3:
      return super().update(can_strings)

    # like CANParser.update, also accept a single (nanos, frames) entry
    if can_strings and not isinstance(can_strings[0], list | tuple):
      can_strings = [can_strings]

    ret = None
    for nanos, frames in can_strings:
      start = 0
      # Process each radar cycle before later frames overwrite its lifecycle flags.
      for end, (address, _, bus) in enumerate(frames, 1):
        if address == self.trigger_msg and bus == self.rcp.bus:
          rr = super().update([(nanos, frames[start:end])])
          if rr is not None:
            ret = rr
          start = end
      if not start or start < len(frames):
        super().update([(nanos, frames[start:] if start else frames)])
    return ret

  def _update(self, rcp, updated_messages):
    ret = RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.CP.flags & ToyotaFlags.TSS3:
      self._update_tss3_points(rcp, updated_messages, ret.errors.canError)
      ret.points = list(self.pts.values())
      return ret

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

  def _update_tss3_points(self, rcp, updated_messages, can_error):
    # a skipped scan can drop a track's lifecycle flags
    scan = rcp.vl[self.trigger_msg]['COUNTER']
    if (self.prev_scan + 1) % 256 != scan:
      self.pts.clear()
    self.prev_scan = scan

    if can_error:
      self.pts.clear()
      return

    for bank, (geometry_addr, motion_addr) in enumerate(zip(TSS3_GEOMETRY_MSGS, TSS3_MOTION_MSGS, strict=True)):
      # lifecycle flags only apply to the cycle they were received in
      if motion_addr not in updated_messages:
        continue
      geometry, motion = rcp.vl[geometry_addr], rcp.vl[motion_addr]
      for slot in range(TSS3_SLOTS):
        key = bank * TSS3_SLOTS + slot
        new, ended = motion[f'NEW_TRACK_{slot}'], motion[f'TRACK_ENDED_{slot}']
        motion_valid = motion[f'TRACK_STATE_{slot}'] != 0 and (new or not ended)

        if new or ended or not motion_valid:
          self.pts.pop(key, None)
        # only combine geometry and motion from the same scan
        if not motion_valid or geometry_addr not in updated_messages or geometry['COUNTER'] != motion['COUNTER']:
          continue

        dist = geometry[f'DIST_{slot}']
        if not 0 < dist < TSS3_DIST_INVALID:
          self.pts.pop(key, None)
          continue

        if key not in self.pts:
          self.pts[key] = RadarData.RadarPoint()
          self.pts[key].trackId = self.track_id
          self.track_id += 1
        self.pts[key].dRel = dist
        self.pts[key].yRel = geometry[f'LAT_{slot}']
        self.pts[key].vRel = motion[f'VREL_{slot}']
