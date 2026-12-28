#!/usr/bin/env python3
from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.structs import RadarData
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.car.interfaces import RadarInterfaceBase

ARS510_CYCLE_MSG = 0x190
ARS510_SUMMARY_MSGS = ((0x191, 0x192), (0x193, 0x194))
ARS510_SUMMARY_TRIGGER = 0x196
ARS510_ACC_LAT_MSG = 0x237
ARS510_ACC_TRIGGER = 0x239
ARS510_ACC_MAX_SPREAD_NS = 100_000_000  # reject 4-bit counter wrap across >100 ms dropout
ARS510_ACC_LAT_WRAP_CRC_REM = 0x14
ARS510_ACC_LAT_WRAP_OFFSET = 40.96
ARS510_SUMMARY_MIN_CYCLES = 4
ARS510_SUMMARY_MAX_AGE_S = 0.25
ARS510_SUMMARY_DIST_BIAS = 0.03125  # LONG_DIST floors to 1/16 m
ARS510_KF_Q = 3.0
ARS510_KF_R_VAR = 0.04 ** 2


def _make_crc8_j1850_table() -> tuple[int, ...]:
  table = []
  for i in range(256):
    c = i
    for _ in range(8):
      c = ((c << 1) ^ 0x1D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    table.append(c)
  return tuple(table)


_ARS510_CRC8_J1850 = _make_crc8_j1850_table()


def _ars510_acc2_crc_rem(dat: bytes) -> int:
  # 0x237 byte 0 is CRC-8/SAE-J1850 over zero-padded signal fields; remainder 0x14 flags +40.96 m LAT_DIST wrap.
  v = int.from_bytes(dat[1:8], 'big')
  payload = (
    0, (v >> 52) & 0xF, (v >> 47) & 0x1F, (v >> 39) & 0xFF,
    (v >> 35) & 0xF, (v >> 27) & 0xFF, (v >> 19) & 0xFF, (v >> 11) & 0xFF, (v >> 3) & 0xFF, 0,
  )
  crc = 0xFF
  for b in payload:
    crc = _ARS510_CRC8_J1850[crc ^ b]
  return (crc ^ 0xFF) ^ dat[0]


def _u32_dt(now_us: int, prev_us: int) -> float:
  return ((((now_us - prev_us) + 0x80000000) & 0xFFFFFFFF) - 0x80000000) * 1e-6


class _ARS510SummaryTrack:
  __slots__ = ('track_id', 'ts', 'age', 'd', 'y', 'v', 'p00', 'p01', 'p11', 'n')

  def __init__(self, track_id: int, ts: int, age: int, d: float, y: float):
    self.track_id = track_id
    self.ts = ts
    self.age = age
    self.d = d
    self.y = y
    self.v = 0.0
    self.p00 = 0.01
    self.p01 = 0.0
    self.p11 = 400.0
    self.n = 1

  def update(self, ts: int, age: int, d_meas: float, y_meas: float, dt: float) -> None:
    d_pred = self.d + self.v * dt
    q = ARS510_KF_Q ** 2
    p00 = self.p00 + 2.0 * dt * self.p01 + dt * dt * self.p11 + q * (dt ** 4) * 0.25
    p01 = self.p01 + dt * self.p11 + q * (dt ** 3) * 0.5
    p11 = self.p11 + q * dt * dt

    s = p00 + ARS510_KF_R_VAR
    k0 = p00 / s
    k1 = p01 / s
    err = d_meas - d_pred

    self.d = d_pred + k0 * err
    self.v += k1 * err
    self.p00 = p00 * (1.0 - k0)
    self.p01 = p01 * (1.0 - k0)
    self.p11 = p11 - k1 * p01
    self.y = y_meas
    self.ts = ts
    self.age = age
    self.n += 1

  def seed_acc(self, d_acc: float, y_acc: float, v_acc: float) -> None:
    # Seed summary KF from exact ACC Doppler so demotion back to summary stays accurate
    self.d = d_acc
    self.y = y_acc
    self.v = v_acc
    self.p00 = 0.01
    self.p01 = 0.0
    self.p11 = 0.04
    self.n = max(self.n, ARS510_SUMMARY_MIN_CYCLES)


def _create_radar_can_parser(CP):
  if CP.flags & ToyotaFlags.RADAR_ACC:
    # Continental ARS510: ACC target (50 Hz, 60 ms cycle clock) + up to 2 internal tracker summaries (16.7 Hz)
    messages = [
      ('ACC_TARGET_1', 50),
      ('ACC_TARGET_2', 50),
      ('ACC_TARGET_3', 50),
      ('RADAR_CYCLE', float('nan')),
      ('TARGET_SUMMARY_A_INFO', float('nan')),
      ('TARGET_SUMMARY_A_POS', float('nan')),
      ('TARGET_SUMMARY_B_INFO', float('nan')),
      ('TARGET_SUMMARY_B_POS', float('nan')),
      ('EVENT_STATE', float('nan')),
    ]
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
    self.use_ars510 = bool(CP.flags & ToyotaFlags.RADAR_ACC)
    self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP)
    if self.use_ars510:
      self.trigger_msg = ARS510_ACC_TRIGGER
      self.ars510_cycle: int | None = None
      self.ars510_summary_cycle: int | None = None
      self.ars510_fault_cycles = 0
      self.ars510_acc_lat_wrapped = False
      self.ars510_summaries: dict[int, _ARS510SummaryTrack] = {}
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
    if self.rcp is None or not self.use_ars510:
      return super().update(can_strings)

    # like CANParser.update, also accept a single (nanos, frames) entry
    if can_strings and not isinstance(can_strings[0], list | tuple):
      can_strings = [can_strings]

    ret = None
    for nanos, frames in can_strings:
      start = 0
      for end, (address, data, bus) in enumerate(frames, 1):
        if bus == self.rcp.bus and address == ARS510_ACC_LAT_MSG and len(data) == 8:
          self.ars510_acc_lat_wrapped = _ars510_acc2_crc_rem(data) == ARS510_ACC_LAT_WRAP_CRC_REM
        if bus == self.rcp.bus and address in (ARS510_SUMMARY_TRIGGER, ARS510_ACC_TRIGGER):
          self.updated_messages.update(self.rcp.update([(nanos, frames[start:end])]))
          if address == ARS510_SUMMARY_TRIGGER:
            self._update_ars510_summaries(self.rcp, self.updated_messages)
            self.updated_messages.clear()
          else:
            rr = self._update_ars510(self.rcp)
            if rr is not None:
              ret = rr
          start = end
      if not start or start < len(frames):
        self.updated_messages.update(self.rcp.update([(nanos, frames[start:] if start else frames)]))
    return ret

  def _update_ars510_summaries(self, rcp, updated_messages) -> None:
    # Ignore the single fault at power-up; a blocked radar holds the flag.
    self.ars510_fault_cycles = self.ars510_fault_cycles + 1 if rcp.vl['EVENT_STATE']['RADAR_FAULT'] else 0

    if ARS510_CYCLE_MSG not in updated_messages:
      return

    cycle = rcp.vl['RADAR_CYCLE']
    ts = int(cycle['TIMESTAMP'])
    if ts == self.ars510_summary_cycle:
      return
    self.ars510_summary_cycle = ts

    summary_count = int(cycle['SUMMARY_COUNT'])
    for idx, (info_addr, pos_addr) in enumerate(ARS510_SUMMARY_MSGS):
      if idx >= summary_count or info_addr not in updated_messages or pos_addr not in updated_messages:
        continue
      info, pos = rcp.vl[info_addr], rcp.vl[pos_addr]
      if info['SCORE'] >= 127 or info['AGE'] >= 127 or pos['LONG_DIST'] <= 0.0:
        continue

      code = int(info['TRACK_CODE'])
      age = int(info['AGE'])
      d_meas = pos['LONG_DIST'] + ARS510_SUMMARY_DIST_BIAS
      y_meas = pos['LAT_DIST']

      trk = self.ars510_summaries.get(code)
      dt = _u32_dt(ts, trk.ts) if trk is not None else 0.0
      if (trk is None or not (0.0 < dt <= ARS510_SUMMARY_MAX_AGE_S) or age < trk.age
          or abs(d_meas - (trk.d + trk.v * dt)) > 3.0 or abs(y_meas - trk.y) > 2.0):
        self.ars510_summaries[code] = _ARS510SummaryTrack(self.track_id, ts, age, d_meas, y_meas)
        self.track_id += 1
      else:
        trk.update(ts, age, d_meas, y_meas, dt)

    stale = [c for c, trk in self.ars510_summaries.items() if _u32_dt(ts, trk.ts) > ARS510_SUMMARY_MAX_AGE_S]
    for c in stale:
      del self.ars510_summaries[c]

  def _update_ars510(self, rcp):
    # The 50 Hz ACC frames repeat until the radar recomputes the target (~60 ms).
    clock = rcp.vl['ACC_TARGET_3']
    ts = int(clock['TIMESTAMP'])
    if ts == self.ars510_cycle:
      return None

    target, position = rcp.vl['ACC_TARGET_1'], rcp.vl['ACC_TARGET_2']
    can_valid = rcp.can_valid
    # Messages can span batches; require matching 50 Hz counters arriving within 100 ms
    # so a ~0.3 s dropout cannot wrap the 4-bit counter and pair stale range with fresh speed.
    ts_ns = (
      rcp.ts_nanos['ACC_TARGET_1']['COUNTER'],
      rcp.ts_nanos['ACC_TARGET_2']['COUNTER'],
      rcp.ts_nanos['ACC_TARGET_3']['COUNTER'],
    )
    if can_valid and (not (target['COUNTER'] == position['COUNTER'] == clock['COUNTER'])
                      or (max(ts_ns) - min(ts_ns)) > ARS510_ACC_MAX_SPREAD_NS):
      return None
    self.ars510_cycle = ts

    ret = RadarData()
    if not can_valid:
      ret.errors.canError = True
      self.pts.clear()
      self.ars510_summaries.clear()
      return ret
    if self.ars510_fault_cycles >= 2:
      ret.errors.radarUnavailableTemporary = True
      self.pts.clear()
      self.ars510_summaries.clear()
      return ret

    stale = [c for c, trk in self.ars510_summaries.items() if _u32_dt(ts, trk.ts) > ARS510_SUMMARY_MAX_AGE_S]
    for c in stale:
      del self.ars510_summaries[c]

    points = []
    matched_summary: int | None = None

    if target['STATE'] == 5 and position['PRESENT']:
      acc_d = position['LONG_DIST']
      acc_y = position['LAT_DIST'] + (ARS510_ACC_LAT_WRAP_OFFSET if self.ars510_acc_lat_wrapped else 0.0)
      acc_v = target['REL_SPEED']
      target_id = int(target['TARGET_ID'])

      # Deduplicate against summary tracks and keep trackId continuous across ACC <-> summary handoff
      best_dist = float('inf')
      for code, trk in self.ars510_summaries.items():
        dt = _u32_dt(ts, trk.ts)
        d_pred = trk.d + trk.v * dt if -0.08 <= dt <= 0.15 else trk.d
        dd = abs(d_pred - acc_d)
        dy = abs(trk.y - acc_y)
        if dd < 1.5 and dy < 0.75 and (dd + dy) < best_dist:
          best_dist = dd + dy
          matched_summary = code

      if target_id not in self.pts:
        if matched_summary is not None:
          tid = self.ars510_summaries[matched_summary].track_id
        else:
          tid = self.track_id
          self.track_id += 1
        self.pts = {target_id: RadarData.RadarPoint(trackId=tid)}

      pt = self.pts[target_id]
      pt.dRel = acc_d
      pt.yRel = acc_y
      pt.vRel = acc_v
      points.append(pt)

      if matched_summary is not None:
        trk = self.ars510_summaries[matched_summary]
        trk.track_id = pt.trackId
        trk.seed_acc(acc_d, acc_y, acc_v)
    else:
      self.pts.clear()

    acc_tid = next(iter(self.pts.values())).trackId if self.pts else None
    for code, trk in self.ars510_summaries.items():
      if code == matched_summary or trk.track_id == acc_tid or trk.n < ARS510_SUMMARY_MIN_CYCLES:
        continue
      dt = _u32_dt(ts, trk.ts)
      d_pred = trk.d + trk.v * dt if -0.08 <= dt <= 0.15 else trk.d
      if d_pred <= 0.0:
        continue
      points.append(RadarData.RadarPoint(trackId=trk.track_id, dRel=d_pred, yRel=trk.y, vRel=trk.v))

    ret.points = points
    return ret

  def _update(self, rcp, updated_messages):
    if self.use_ars510:
      return self._update_ars510(rcp)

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
