#!/usr/bin/env python3
from dataclasses import dataclass, field
from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.structs import RadarData
from opendbc.car.toyota.values import DBC, ToyotaFlags

ARS510_CRC8 = mk_crc8_fun(CRC8J1850, init_crc=0x00, xor_out=0xFF)
ARS510_SUMMARY_MSGS = ((0x191, 0x192), (0x193, 0x194))


def _ars510_acc2_crc(m) -> int:
  ld, lat = round(m['LONG_DIST'] / 0.025), round((m['LAT_DIST'] + 20.0) / 0.01)
  flags = (
    (int(m['PRESENT']) << 7) | (int(m['FLAGS_1']) << 6) | (int(m['IN_PATH']) << 5)
    | (int(m['IN_PATH_CANDIDATE']) << 4) | (int(m['IN_PATH_LEVEL']) << 1) | int(m['FLAGS_2'])
  )
  return ARS510_CRC8(bytes((
    0, int(m['COUNTER']), ld >> 8, ld & 0xFF, lat >> 8, lat & 0xFF, int(m['TRACKER_A']), int(m['TRACKER_B']), flags, 0,
  )))


def _u32_dt(now_us: int, prev_us: int) -> float:
  return (((now_us - prev_us + 0x80000000) & 0xFFFFFFFF) - 0x80000000) * 1e-6


@dataclass
class _ARS510Track:
  tid: int
  ts: int
  age: int
  d: float
  y: float
  v: FirstOrderFilter = field(default_factory=lambda: FirstOrderFilter(0.0, 0.2, 0.06, initialized=False))
  n: int = 1


def _create_radar_can_parser(CP):
  if CP.flags & ToyotaFlags.RADAR_ACC:
    messages = [
      ('ACC_TARGET_1', 50), ('ACC_TARGET_2', 50), ('ACC_TARGET_3', 50),
      ('RADAR_CYCLE', float('nan')), ('EVENT_STATE', float('nan')),
      ('TARGET_SUMMARY_A_INFO', float('nan')), ('TARGET_SUMMARY_A_POS', float('nan')),
      ('TARGET_SUMMARY_B_INFO', float('nan')), ('TARGET_SUMMARY_B_POS', float('nan')),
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
      self.trigger_msg = 0x239
      self.ars510_cycle: int | None = None
      self.ars510_summary_cycle: int | None = None
      self.ars510_fault_cycles = 0
      self.ars510_acc_target: tuple[int, int] | None = None
      self.ars510_summaries: dict[int, _ARS510Track] = {}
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
      self.ars510_fault_cycles = self.ars510_fault_cycles + 1 if rcp.vl['EVENT_STATE']['RADAR_FAULT'] else 0
      cycle_ns = rcp.ts_nanos['RADAR_CYCLE']['TIMESTAMP']
      ts_sum = int(rcp.vl['RADAR_CYCLE']['TIMESTAMP'])
      if cycle_ns > 0 and abs(rcp.ts_nanos['EVENT_STATE']['RADAR_FAULT'] - cycle_ns) <= 50_000_000 and ts_sum != self.ars510_summary_cycle:
        self.ars510_summary_cycle = ts_sum
        for info_addr, pos_addr in ARS510_SUMMARY_MSGS[:int(rcp.vl['RADAR_CYCLE']['SUMMARY_COUNT'])]:
          info, pos = rcp.vl[info_addr], rcp.vl[pos_addr]
          if info['SCORE'] >= 127 or info['AGE'] >= 127 or pos['LONG_DIST'] <= 0.0:
            continue
          code, age, d, y = int(info['TRACK_CODE']), int(info['AGE']), pos['LONG_DIST'], pos['LAT_DIST']
          trk = self.ars510_summaries.get(code)
          dt = _u32_dt(ts_sum, trk.ts) if trk else 0.0
          d_exp = trk.d + (trk.v.x * dt if trk.v.initialized else 0.0) if trk else 0.0
          if trk is None or not (0.0 < dt <= 0.25) or age < trk.age or abs(d - d_exp) > 3.0 or abs(y - trk.y) > 2.0:
            self.ars510_summaries[code] = _ARS510Track(self.track_id, ts_sum, age, d, y)
            self.track_id += 1
          else:
            trk.v.update_dt(dt)
            trk.v.update((d - trk.d) / dt)
            trk.ts, trk.age, trk.d, trk.y, trk.n = ts_sum, age, d, y, trk.n + 1

    # 50 Hz ACC frames repeat until the radar recomputes (~60 ms); also reject >100 ms spread (4-bit counter wrap).
    clock, target, pos = rcp.vl['ACC_TARGET_3'], rcp.vl['ACC_TARGET_1'], rcp.vl['ACC_TARGET_2']
    ts = int(clock['TIMESTAMP'])
    if ts == self.ars510_cycle:
      return None
    ts_ns = (rcp.ts_nanos['ACC_TARGET_1']['COUNTER'], rcp.ts_nanos['ACC_TARGET_2']['COUNTER'], rcp.ts_nanos['ACC_TARGET_3']['COUNTER'])
    if rcp.can_valid and (not (target['COUNTER'] == pos['COUNTER'] == clock['COUNTER']) or max(ts_ns) - min(ts_ns) > 100_000_000):
      return None
    self.ars510_cycle = ts

    ret = RadarData()
    if not rcp.can_valid or self.ars510_fault_cycles >= 2:
      ret.errors.canError = not rcp.can_valid
      ret.errors.radarUnavailableTemporary = rcp.can_valid
      self.pts.clear()
      self.ars510_acc_target = None
      self.ars510_summaries.clear()
      return ret

    self.ars510_summaries = {c: t for c, t in self.ars510_summaries.items() if _u32_dt(ts, t.ts) <= 0.25}
    d_preds = {
      c: (t.d + t.v.x * dt if -0.08 <= (dt := _u32_dt(ts, t.ts)) <= 0.15 else t.d)
      for c, t in self.ars510_summaries.items()
    }
    pts: dict[int, tuple[float, float, float]] = {}
    matched = None

    if target['STATE'] == 5 and pos['PRESENT']:
      acc_d = pos['LONG_DIST']
      # CRC remainder 0x14 on 0x237 flags a +40.96 m LAT_DIST wraparound on far-left curves.
      acc_y = pos['LAT_DIST'] + (40.96 if (_ars510_acc2_crc(pos) ^ int(pos['CHECK_BYTE'])) == 0x14 else 0.0)
      acc_v, target_id = target['REL_SPEED'], int(target['TARGET_ID'])

      cands = [
        (abs(d_preds[c] - acc_d) + abs(t.y - acc_y), c)
        for c, t in self.ars510_summaries.items()
        if abs(d_preds[c] - acc_d) < 1.5 and abs(t.y - acc_y) < 0.75
      ]
      matched = min(cands)[1] if cands else None

      if self.ars510_acc_target is not None and self.ars510_acc_target[0] == target_id:
        tid = self.ars510_acc_target[1]
      elif matched is not None:
        tid = self.ars510_summaries[matched].tid
      else:
        tid = self.track_id
        self.track_id += 1
      self.ars510_acc_target = (target_id, tid)
      pts[tid] = (acc_d, acc_y, acc_v)

      if matched is not None:
        t = self.ars510_summaries[matched]
        t.tid, t.v.x, t.v.initialized, t.n = tid, acc_v, True, max(t.n, 4)
    else:
      self.ars510_acc_target = None

    for c, t in self.ars510_summaries.items():
      if c != matched and t.tid not in pts and t.n >= 4 and d_preds[c] > 0.0:
        pts[t.tid] = (d_preds[c], t.y, t.v.x)

    self.pts = {tid: (self.pts[tid] if tid in self.pts else RadarData.RadarPoint(trackId=tid)) for tid in pts}
    for tid, (d, y, v) in pts.items():
      self.pts[tid].dRel, self.pts[tid].yRel, self.pts[tid].vRel = d, y, v
    ret.points = list(self.pts.values())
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
