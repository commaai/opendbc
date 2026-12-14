from typing import NamedTuple
import numpy as np

from opendbc.car import DT_CTRL

# Set-speed controller approximation and downward ramp when v_ego > v_cruise
SET_SPEED_KP = 0.6  # (m/s^2) / (m/s)
SET_SPEED_LIMIT = 2.0  # m/s^2
SET_SPEED_RAMP_DECEL = 0.1562  # m/s^2

# Headway and analytic inverse of Ford ACC's following law (range error + range rate + inverse TTC)
GAP = 6.0  # m
TIME_GAP = {1: 0.8, 2: 1.2, 3: 1.6, 4: 2.1}  # s, by ACC gap setting
FOLLOW_GAP_GAIN = 1.1  # m/s^2
FOLLOW_RATE_GAIN = 0.20  # 1/s
FOLLOW_TTC_GAIN = 4.5  # m/s
TRIM_KI = 0.7  # 1/s, closed-loop integral trim on (accel - ford_accel)
TRIM_LIMIT = 2.0  # m/s^2
TRIM_LEAK = 1.5  # 1/s, leak rate when parked or saturated against stale trim

RANGE_RATE_STEP = 0.05  # m/s per frame
RANGE_RATE_OPEN_STEP = 0.025  # m/s per frame
BIRTH_HOLD = 0.4  # s, a new lead keeps its birth range rate this long
MAX_LEAD_DECEL = 6.0  # m/s^2
BIRTH_SPEED = 8.0  # m/s, minimum lead ground speed at birth
DISENGAGED_BIRTH_SPEED = 3.5  # m/s, minimum ego speed for a disengaged opening birth
PARK_MARGIN = 0.2  # m/s^2
PARK_HOLD_MARGIN = 4.0  # m
PARK_HOLD_MAX_OPENING = 0.5  # m/s
PARK_MAX_CLOSING = 1.0  # m/s
LOW_SPEED = 2.0  # m/s, kinematic stop/launch below this speed
PULL_AWAY_CAP_SPEED = 6.0  # m/s, cap opening rate below this speed when accelerating
STOP_FLARE_SPEED = 9.9  # m/s, IPMA low-speed stop-flare / hold-check threshold
PULL_AWAY_SPEED = 2.0  # m/s
PULL_AWAY_ACCEL = 1.5  # m/s^2
STOP_RANGE, FAR_RANGE = 3.0, 100.0  # m
STOP_TIME = 1.0  # s

# Ford safety mode bounds
MIN_RANGE, MAX_RANGE = 2.0, 120.0  # m
MIN_RANGE_RATE, MAX_RANGE_RATE = -14.5, 5.0  # m/s
MAX_AZIMUTH = 0.32  # rad, inside the safety mode's +/-0.35 rad clamp
AZIMUTH_MIN_SPEED = 1.5  # m/s
MAX_AZIMUTH_RATE = 0.25  # rad/s
ARC_RANGE_RATE = 4.0  # m/s

LOST_LEAD_MARGIN = 0.3  # m/s^2
LOST_LEAD_TIME = 1.0  # s
LOST_LEAD_ARMING_FRAMES = round(2.5 / DT_CTRL)


class Lead(NamedTuple):
  range: float
  range_rate: float
  age: float = BIRTH_HOLD
  v_ground: float = 0.0
  trim: float = 0.0


def set_speed_accel(v_ego: float, v_cruise: float) -> float:
  return float(np.clip(-SET_SPEED_KP * (v_ego - v_cruise), -SET_SPEED_LIMIT, SET_SPEED_LIMIT))


def ramp_set_speed(v_ramp: float | None, v_ego: float, v_cruise: float, engaged: bool, override: bool = False) -> float:
  if not engaged or override or v_ramp is None or v_ego <= v_cruise:
    return v_ego
  return max(v_cruise, v_ramp - SET_SPEED_RAMP_DECEL * DT_CTRL)


def gap_range(v_lead: float, gap: int) -> float:
  return GAP + TIME_GAP[gap] * v_lead


def lead_holds(lead: Lead | None, v_ego: float, gap: int) -> bool:
  return (lead is not None and gap in TIME_GAP and lead.age >= BIRTH_HOLD - 1e-9 and
          lead.range_rate <= PARK_HOLD_MAX_OPENING and
          lead.range <= gap_range(v_ego + lead.range_rate, gap) + PARK_HOLD_MARGIN)


def follow_rate(accel: float, v_ego: float, rng: float, gap: int, trim: float = 0.0) -> float:
  r_gap = gap_range(v_ego, gap)
  a_gap = FOLLOW_GAP_GAIN * float(np.clip((rng - r_gap) / r_gap, -1.0, 1.0))
  wanted = (accel + trim - a_gap) / (FOLLOW_RATE_GAIN + FOLLOW_TTC_GAIN / max(rng, 5.0))
  return float(np.clip(wanted, -min(v_ego, max(0.0, (rng - STOP_RANGE) / STOP_TIME)), max(0.0, (FAR_RANGE - rng) / STOP_TIME)))


def lead_request(accel: float, v_ego: float, v_cruise: float, last: Lead | None, gap: int = 3,
                 override: bool = False, engaged: bool = True, ford_accel: float | None = None) -> Lead | None:
  if not engaged:
    accel, v_cruise = 0.0, v_ego
  set_speed = set_speed_accel(v_ego, v_cruise)
  park = accel >= set_speed
  if park:
    accel = set_speed + PARK_MARGIN
  if last is None:
    if v_ego < BIRTH_SPEED:
      if engaged or v_ego < DISENGAGED_BIRTH_SPEED:
        return None
      birth_rr = min(BIRTH_SPEED - v_ego, MAX_RANGE_RATE)
      birth_travel = birth_rr * BIRTH_HOLD + 0.5 * birth_rr * birth_rr / (RANGE_RATE_OPEN_STEP / DT_CTRL)
      rng = max(GAP, gap_range(v_ego, gap) - birth_travel)
      return _clip(rng, birth_rr, 0.0, v_ego)
    r_gap = gap_range(v_ego, gap)
    rng = float(np.clip(r_gap * (1.0 + float(np.clip(accel / FOLLOW_GAP_GAIN, -0.5, 0.5))), GAP, FAR_RANGE))
    return _clip(rng, 0.0, 0.0, v_ego)

  if not engaged and last.range_rate < -PARK_MAX_CLOSING:
    return None
  age = last.age + DT_CTRL
  rng = last.range + last.range_rate * DT_CTRL
  trim = last.trim if engaged else 0.0
  if age < BIRTH_HOLD - 1e-9:
    return _clip(rng, last.range_rate, age, v_ego, trim)

  ahead = min(PULL_AWAY_SPEED * float(np.clip(accel / PULL_AWAY_ACCEL, 0.0, 1.0)), max(0.0, (FAR_RANGE - rng) / STOP_TIME))
  if not engaged:
    if v_ego >= BIRTH_SPEED:
      target = max(follow_rate(accel, v_ego, rng, gap), 0.0)
    else:
      target = max(gap_range(v_ego, gap) - rng, 0.0) / STOP_TIME if v_ego > 0.0 else 0.0
    target = max(target, last.v_ground - MAX_LEAD_DECEL * DT_CTRL - v_ego)
  elif override:
    target = 0.0
    trim *= 1.0 - TRIM_LEAK * DT_CTRL
  elif v_ego < LOW_SPEED:
    v_ground = min(max(last.v_ground + accel * DT_CTRL, 0.0, v_ego - max(0.0, (rng - STOP_RANGE) / STOP_TIME)), v_ego + ahead)
    target = max(v_ground - v_ego, 0.0) if park else v_ground - v_ego
    trim *= 1.0 - TRIM_LEAK * DT_CTRL
  else:
    raw = follow_rate(accel, v_ego, rng, gap, trim)
    cap_active = v_ego < PULL_AWAY_CAP_SPEED and accel > 0.0
    if cap_active:
      raw = min(raw, ahead)
    target = max(max(raw, 0.0) if park else raw, last.v_ground - MAX_LEAD_DECEL * DT_CTRL - v_ego)
    hi_lim = min(MAX_RANGE_RATE, max(0.0, (FAR_RANGE - rng) / STOP_TIME), ahead if cap_active else MAX_RANGE_RATE)
    lo_lim = max(MIN_RANGE_RATE, -v_ego, -max(0.0, (rng - STOP_RANGE) / STOP_TIME))
    sat_hi = target > last.range_rate + RANGE_RATE_OPEN_STEP or raw >= hi_lim - 1e-3
    sat_lo = target < last.range_rate - RANGE_RATE_STEP or raw <= lo_lim + 1e-3 or (not park and target > raw)
    if park:
      trim *= 1.0 - TRIM_LEAK * DT_CTRL
    elif ford_accel is not None:
      err = accel - ford_accel
      if sat_hi and err >= 0.0:
        trim *= 1.0 - TRIM_LEAK * DT_CTRL
      elif sat_lo and err <= 0.0:
        if trim < 0.0:
          trim *= 1.0 - TRIM_LEAK * DT_CTRL
      else:
        trim = float(np.clip(trim + TRIM_KI * err * DT_CTRL, -TRIM_LIMIT, TRIM_LIMIT))
    elif sat_hi or (sat_lo and trim < 0.0):
      trim *= 1.0 - TRIM_LEAK * DT_CTRL

  step_down = RANGE_RATE_OPEN_STEP if not engaged else RANGE_RATE_STEP
  range_rate = float(np.clip(target, last.range_rate - step_down, last.range_rate + RANGE_RATE_OPEN_STEP))
  if not engaged:
    range_rate = max(range_rate, 0.0)
  return _clip(rng, range_rate, age, v_ego, trim)


def _clip(rng: float, range_rate: float, age: float, v_ego: float, trim: float = 0.0) -> Lead:
  range_rate = float(np.clip(range_rate, max(MIN_RANGE_RATE, -v_ego), MAX_RANGE_RATE))
  return Lead(float(np.clip(rng, MIN_RANGE, MAX_RANGE)), range_rate, age, v_ego + range_rate, trim)


def arc_range(rng: float, v_ego: float, yaw_rate: float, orient: int = -1) -> float:
  half_curvature = 0.5 * abs(orient * yaw_rate) / max(v_ego, AZIMUTH_MIN_SPEED)
  if half_curvature * rng <= MAX_AZIMUTH:
    return rng
  return max(MAX_AZIMUTH / half_curvature, rng - ARC_RANGE_RATE * DT_CTRL, MIN_RANGE)


def lead_azimuth(rng: float, v_ego: float, yaw_rate: float, orient: int = -1, last: float | None = None) -> float:
  # orient: -1 for F-150 TRON, 0 straight ahead
  azimuth = float(np.clip(-orient * 0.5 * yaw_rate / max(v_ego, AZIMUTH_MIN_SPEED) * rng, -MAX_AZIMUTH, MAX_AZIMUTH))
  if last is not None:
    step = MAX_AZIMUTH_RATE * DT_CTRL
    azimuth = float(np.clip(azimuth, last - step, last + step))
  return azimuth


class LostLead:
  def __init__(self):
    self.lead_frames = 0
    self.mismatch_s = 0.0

  def update(self, lead_sent: bool, accel: float, ford_accel: float, v_ego: float, v_cruise: float,
             override: bool = False) -> bool:
    self.lead_frames = self.lead_frames + 1 if lead_sent else 0
    armed = lead_sent and not override and self.lead_frames >= LOST_LEAD_ARMING_FRAMES
    if v_ego < LOW_SPEED:
      ford_min = 0.9
    elif v_ego < STOP_FLARE_SPEED:
      ford_min = -0.1 if accel < -0.5 else 0.9
    else:
      ford_min = min(-1.3, set_speed_accel(v_ego, v_cruise) - LOST_LEAD_MARGIN)

    fast = armed and accel < 0.0 and ford_accel > (0.5 if v_ego >= LOW_SPEED else 0.9)
    above = armed and ford_accel > accel + LOST_LEAD_MARGIN and ford_accel > ford_min
    if fast:
      self.mismatch_s += 2.0 * DT_CTRL
    elif above:
      self.mismatch_s += DT_CTRL
    else:
      self.mismatch_s = max(0.0, self.mismatch_s - 2.0 * DT_CTRL)
    return self.mismatch_s >= LOST_LEAD_TIME
