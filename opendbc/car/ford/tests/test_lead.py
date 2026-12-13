import unittest

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.ford.lead import (
  ARC_RANGE_RATE, AZIMUTH_MIN_SPEED, BIRTH_HOLD, BIRTH_SPEED, DISENGAGED_BIRTH_SPEED, DOB_MAX, FAR_RANGE, FOLLOW_CLOSING_BP,
  FOLLOW_RANGE_BP, FOLLOW_SPEED_BP, FOLLOW_TABLE, GAP, LOST_LEAD_ARMING_FRAMES, LOST_LEAD_DELAY_FRAMES,
  LOST_LEAD_FAST_FRAMES, LOST_LEAD_MARGIN, MAX_AZIMUTH, MAX_AZIMUTH_RATE, MIN_RANGE, PARK_HOLD_MARGIN, PARK_HOLD_MAX_OPENING,
  PARK_MAX_CLOSING, PARK_MARGIN, PULL_AWAY_SPEED, RANGE_RATE_OPEN_STEP, RANGE_RATE_STEP, SET_SPEED_RAMP_DECEL,
  STOP_RANGE, Lead, LeadBias, LostLead, arc_range, follow_accel, following, interp_rows, lead_azimuth, lead_holds,
  lead_request, ramp_set_speed, set_speed_accel
)


def request(accel: float, v_ego: float, v_cruise: float, last: Lead | None, gap: int = 3) -> Lead:
  lead = lead_request(accel, v_ego, v_cruise, last, gap)
  assert lead is not None
  return lead


def first_lost(spells, accel=-1.5, v_ego=20.0, v_cruise=25.0):
  # the frame LostLead first fires, over spells of (lead sent, cruise's request, frames[, override])
  lost_lead, frame = LostLead(), 0
  for lead_sent, ford_accel, frames, *override in spells:
    for _ in range(frames):
      if lost_lead.update(lead_sent, accel, ford_accel, v_ego, v_cruise, *override):
        return frame
      frame += 1
  return None


def ford_request(lead: Lead, v_ego: float, v_cruise: float, gap: int = 3) -> float:
  # cruise's request as the tables give it: the following term, at most the set-speed term
  follow = interp_rows(v_ego, FOLLOW_SPEED_BP[gap], FOLLOW_TABLE[gap])
  by_closing = interp_rows(lead.range, FOLLOW_RANGE_BP, follow)
  return min(float(np.interp(-lead.range_rate, FOLLOW_CLOSING_BP, by_closing)), set_speed_accel(v_ego, v_cruise))


class TestFordLead(unittest.TestCase):
  def test_parked(self):
    # asked for no less than the set-speed term, the lead isn't dropped but placed so cruise asks for that term
    for v_ego, v_cruise, gap in ((20.0, 20.0, 3), (20.0, 20.5, 3), (12.0, 12.0, 1), (30.0, 30.0, 4), (25.0, 20.0, 2)):
      with self.subTest(v_ego=v_ego, v_cruise=v_cruise, gap=gap):
        lead = None
        for _ in range(round(20 / DT_CTRL)):
          lead = request(1.5, v_ego, v_cruise, lead, gap)
        assert lead is not None
        set_speed = set_speed_accel(v_ego, v_cruise)
        self.assertGreaterEqual(lead.range_rate, 0.0)
        self.assertLessEqual(lead.range, FAR_RANGE + 0.01)
        self.assertAlmostEqual(set_speed, ford_request(lead, v_ego, v_cruise, gap), places=6)
        self.assertGreater(ford_request(lead, v_ego, 1e3, gap), set_speed + PARK_MARGIN / 2)

  def test_birth_speed(self):
    # born only with the truck at BIRTH_SPEED or faster, at its speed; then kept down to a stop
    for v_ego in (1.5, 5.0, BIRTH_SPEED - 0.01):
      self.assertIsNone(lead_request(-1.0, v_ego, 20.0, None))
    lead = request(-1.0, BIRTH_SPEED, 20.0, None)
    self.assertEqual((0.0, BIRTH_SPEED), (lead.range_rate, lead.v_ground))
    self.assertIsNotNone(lead_request(-1.0, 1.5, 20.0, lead))

  def test_override(self):
    # while the gas is pressed the lead moves with the truck
    lead = Lead(20.0, -3.0, 5.0, 12.0)
    for v_ego in np.linspace(15.0, 22.0, round(3 / DT_CTRL)):
      nxt = lead_request(0.0, v_ego, 25.0, lead, override=True)
      assert nxt is not None
      self.assertLessEqual(abs(nxt.range_rate - lead.range_rate), RANGE_RATE_STEP + 1e-6)
      lead = nxt
    self.assertEqual(0.0, lead.range_rate)

  def test_lost_lead(self):
    # openpilot asks for -1.5: above is a request more than LOST_LEAD_MARGIN over it, back is at it, near is just inside
    above, back, near = 0.0, -1.5, -1.5 + LOST_LEAD_MARGIN - 0.02
    arming = LOST_LEAD_ARMING_FRAMES
    P = arming + 50
    armed = [(True, back, P)]
    hard = [(True, -3.5, P)]
    cases = {
      'above from the start': ([(True, above, 500)], {}, arming + 98),
      'within the margin': ([(True, near, 500)], {}, None),
      'a second above': (armed + [(True, above, 100)], {}, P + 99),
      'no lead for a while': ([(True, above, P), (False, above, 20), (True, above, 500)], {}, P + 20 + arming + 98),
      'bridged by exactly 0.25 s': (armed + [(True, above, 50), (True, back, 25), (True, above, 50)], {}, P + 50 + 25 + 49),
      'a frame longer starts again': (armed + [(True, above, 99), (True, back, 26), (True, above, 99), (True, back, 26)], {}, None),
      # a request at or below LOST_LEAD_FORD_MIN (lower when the set-speed term is) doesn't count
      'at the floor, cruise at -1.3': (hard + [(True, -1.3, 300)], {'accel': -3.5}, None),
      'lost, cruise at -1.2': (hard + [(True, -1.2, 100)], {'accel': -3.5}, P + 99),
      # 6.5 m/s over the set speed, the set-speed term is -2.0
      'over the set speed': ([(True, -3.5, P), (True, -1.9, 100)], {'accel': -3.5, 'v_ego': 26.5, 'v_cruise': 20.0}, P + 99),
      'over the set speed, held': ([(True, -3.5, P), (True, -2.4, 300)], {'accel': -3.5, 'v_ego': 26.5, 'v_cruise': 20.0}, None),
      # below LOW_SPEED the held check counts a request only above LOST_LEAD_LOW_SPEED_ACCEL, or, from
      # LOST_LEAD_COAST_SPEED, above LOST_LEAD_LOW_SPEED_COAST with openpilot asking below LOST_LEAD_LOW_SPEED_SLOW
      'starting a stop from 7 m/s, cruise lagging': ([(True, -0.4, 500)], {'accel': -1.2, 'v_ego': 7.0}, None),
      'slow, cruise at -0.5': ([(True, -0.5, 500)], {'accel': -2.0, 'v_ego': 3.0}, None),
      'stopped, cruise at 0': ([(True, 0.0, 500)], {'accel': -2.0, 'v_ego': 0.0}, None),
      'slow, cruise lagging a pull-away': ([(True, 0.85, 500)], {'accel': 0.3, 'v_ego': 5.5}, None),
      'slow, lost': ([(True, 1.0, 500)], {'accel': -1.0, 'v_ego': 3.0}, arming + LOST_LEAD_FAST_FRAMES - 2),
      # slow, with the set speed near the truck's: a request of 0 while openpilot slows counts
      'slow, lost, cruise at 0': ([(True, 0.0, 500)], {'accel': -1.0, 'v_ego': 3.0, 'v_cruise': 3.5}, arming + 98),
      'slow, cruise easing to 0 for 0.5 s': ([(True, -1.0, P), (True, 0.0, 50), (True, -1.0, 100)], {'accel': -1.0, 'v_ego': 3.0}, None),
      'slow, openpilot easing off': ([(True, 0.0, 500)], {'accel': -0.4, 'v_ego': 3.0}, None),
      'near a stop, cruise at 0': ([(True, 0.0, 500)], {'accel': -1.6, 'v_ego': 1.0}, None),
      'near a stop, cruise at +0.6': ([(True, 0.6, 500)], {'accel': -2.0, 'v_ego': 0.3}, None),
      # a request above LOST_LEAD_FAST_ACCEL while openpilot asks to slow: half a second
      'accelerating against openpilot': (armed + [(True, 0.6, 100)], {}, P + LOST_LEAD_FAST_FRAMES - 1),
      'within LOST_LEAD_FAST_ACCEL': (armed + [(True, 0.5, 98)], {}, None),
      'openpilot accelerating': (armed + [(True, 1.5, 98)], {'accel': 0.5}, None),
      # nothing counts while the gas is pressed, but the lead stays armed
      'gas pressed': ([(True, back, P), (True, above, 300, True)], {}, None),
      'gas released': ([(True, back, P), (True, above, 300, True), (True, 1.0, 100)], {}, P + 300 + LOST_LEAD_FAST_FRAMES - 1),
    }
    for name, (spells, kwargs, expected) in cases.items():
      with self.subTest(case=name):
        self.assertEqual(expected, first_lost(spells, **kwargs))

  def test_disengaged(self):
    # parked for a set speed at the truck's own, never closing: a lead closing gently stops closing at once, one closing
    # faster than PARK_MAX_CLOSING is dropped
    for range_rate, kept in ((-PARK_MAX_CLOSING + 0.01, True), (-PARK_MAX_CLOSING - 0.01, False)):
      lead = lead_request(0.0, 15.0, 0.0, Lead(30.0, range_rate, 1.0, 15.0 + range_rate), engaged=False)
      self.assertEqual(kept, lead is not None)
    lead = Lead(30.0, -0.5, 1.0, 14.5)
    for frame in range(round(30.0 / DT_CTRL)):
      v_ego = 15.0 + 10.0 * np.sin(frame * DT_CTRL / 3.0)
      lead = lead_request(-2.0, v_ego, 0.0, lead, engaged=False)
      assert lead is not None
      self.assertGreaterEqual(lead.range_rate, 0.0)
    # disengaged below DISENGAGED_BIRTH_SPEED returns None; between DISENGAGED_BIRTH_SPEED and BIRTH_SPEED births
    # with ground speed == BIRTH_SPEED (range_rate > 0), holds for BIRTH_HOLD, and ramps down cleanly into lead_holds
    self.assertIsNone(lead_request(0.0, DISENGAGED_BIRTH_SPEED - 0.1, 0.0, None, engaged=False))
    for v_ego in (DISENGAGED_BIRTH_SPEED, 5.0, 7.5):
      lead = lead_request(0.0, v_ego, 0.0, None, gap=2, engaged=False)
      assert lead is not None
      self.assertAlmostEqual(BIRTH_SPEED, lead.v_ground, places=6)
      self.assertGreater(lead.range_rate, 0.0)
      self.assertFalse(lead_holds(lead, v_ego, 2))
      for _ in range(round(3.0 / DT_CTRL)):
        lead = lead_request(0.0, v_ego, 0.0, lead, gap=2, engaged=False)
        assert lead is not None
        self.assertGreaterEqual(lead.range_rate, 0.0)
      self.assertLess(lead.range_rate, 0.05)
      self.assertTrue(lead_holds(lead, v_ego, 2))
    self.assertIsNotNone(lead_request(0.0, BIRTH_SPEED, 0.0, None, engaged=False))

  def test_lead_holds(self):
    # a kept lead holds within gap_range + PARK_HOLD_MARGIN once birth hold finishes and opening rate settles
    self.assertTrue(lead_holds(Lead(3.8, 0.0), 0.0, 3))
    self.assertTrue(lead_holds(Lead(GAP + PARK_HOLD_MARGIN, 0.0), 0.0, 3))
    self.assertFalse(lead_holds(Lead(GAP + PARK_HOLD_MARGIN + 0.1, 0.0), 0.0, 3))
    self.assertTrue(lead_holds(Lead(16.58, 0.0), 7.55, 2))
    self.assertFalse(lead_holds(Lead(12.0, 0.0, age=0.1), 6.0, 3))
    self.assertFalse(lead_holds(Lead(12.0, PARK_HOLD_MAX_OPENING + 0.1), 6.0, 3))
    self.assertFalse(lead_holds(Lead(15.5, 0.0), 0.0, 1))
    self.assertFalse(lead_holds(Lead(3.8, 0.0), 0.0, 0))
    self.assertFalse(lead_holds(None, 0.0, 3))

  def test_opening_slew_limit(self):
    lead = Lead(28.4, 0.0, 5.0, 12.1)
    nxt_open = lead_request(1.0, 12.1, 20.0, lead, gap=2, engaged=True)
    assert nxt_open is not None
    self.assertAlmostEqual(RANGE_RATE_OPEN_STEP, nxt_open.range_rate - lead.range_rate, places=6)
    nxt_close = lead_request(-2.0, 12.1, 20.0, lead, gap=2, engaged=True)
    assert nxt_close is not None
    self.assertAlmostEqual(-RANGE_RATE_STEP, nxt_close.range_rate - lead.range_rate, places=6)

  def test_birth_hold(self):
    # a new lead keeps its birth range rate for BIRTH_HOLD, its range moving by it
    lead = request(-2.0, 20.0, 20.0, None)
    for frame in range(round(BIRTH_HOLD / DT_CTRL) + 1):
      held = frame < round(BIRTH_HOLD / DT_CTRL) - 1
      nxt = request(-2.0, 20.0, 20.0, lead)
      if held:
        self.assertEqual(0.0, nxt.range_rate)
      self.assertAlmostEqual(lead.range + lead.range_rate * DT_CTRL, nxt.range, places=6)
      lead = nxt
    self.assertLess(lead.range_rate, 0.0)

  def test_stop_and_go(self):
    # the lead stops in front of the truck, also when the truck brakes less than openpilot asks (it keeps STOP_RANGE),
    # then pulls away no faster than allowed
    for gain, gap in ((1.0, 3), (0.5, 3), (1.0, 4)):
      v_ego, lead = 10.0, None
      for accel in [-1.5] * round(10 / DT_CTRL) + [-2.0] * round(6 / DT_CTRL):
        v_ego = max(0.0, v_ego + gain * accel * DT_CTRL)
        nxt = request(accel, v_ego, 10.0, lead, gap)
        if lead is not None:
          self.assertLessEqual(abs(nxt.range_rate - lead.range_rate), RANGE_RATE_STEP + 1e-6)
          self.assertGreaterEqual(nxt.v_ground, -1e-6)
          self.assertGreaterEqual(nxt.range, STOP_RANGE - 0.1)
        lead = nxt
      assert lead is not None
      self.assertEqual(0.0, v_ego)
      self.assertAlmostEqual(0.0, lead.v_ground, places=6)
    # openpilot asks to go while the truck is still held: the lead gets at most PULL_AWAY_SPEED ahead, less as it asks less
    for accel, ahead in ((1.5, PULL_AWAY_SPEED), (0.75, PULL_AWAY_SPEED / 2)):
      for _ in range(round(3 / DT_CTRL)):
        lead = request(accel, 0.0, 10.0, lead)
        self.assertLessEqual(lead.v_ground, PULL_AWAY_SPEED + 1e-6)
      self.assertAlmostEqual(ahead, lead.v_ground, places=6)

  def test_ramp_set_speed(self):
    # disengaged, gas override, first frame, or v_ego <= v_cruise tracks v_ego (not a stale higher standby set speed)
    self.assertEqual(13.0, ramp_set_speed(None, 13.0, 8.9, engaged=True))
    self.assertEqual(13.0, ramp_set_speed(31.3, 13.0, 31.3, engaged=False))
    self.assertEqual(13.0, ramp_set_speed(10.0, 13.0, 8.9, engaged=True, override=True))
    self.assertEqual(13.4, ramp_set_speed(31.3, 13.4, 13.4, engaged=True))
    self.assertEqual(13.0, ramp_set_speed(20.0, 13.0, 25.0, engaged=True))

    # engaged above v_cruise decays toward v_cruise at SET_SPEED_RAMP_DECEL (0.1562 m/s^2)
    v_ramp = 13.0
    for _ in range(round(10.0 / DT_CTRL)):
      v_ramp = ramp_set_speed(v_ramp, 12.0, 8.9, engaged=True)
    self.assertAlmostEqual(13.0 - 10.0 * SET_SPEED_RAMP_DECEL, v_ramp, places=6)

    # clamps at v_cruise while v_ego > v_cruise
    self.assertEqual(8.9, ramp_set_speed(8.9001, 9.5, 8.9, engaged=True))

    # right after engaging above v_cruise (13.0 > 8.9 m/s), a -0.49 m/s^2 request must close the lead instead of parking
    lead = Lead(25.0, 0.0, 5.0, 13.0)
    v_ramp = ramp_set_speed(None, 13.0, 8.9, engaged=False)
    v_ramp = ramp_set_speed(v_ramp, 13.0, 8.9, engaged=True)
    nxt = request(-0.49, 13.0, max(8.9, v_ramp), lead, gap=2)
    self.assertLess(nxt.range_rate, 0.0)

  def test_lead_azimuth(self):
    # left turn (yaw_rate > 0): F-150 (orient=-1) uses positive raw azimuth; Maverick/Explorer (orient=+1) uses negative
    self.assertAlmostEqual(0.5 * 0.1 / 10.0 * 20.0, lead_azimuth(20.0, 10.0, 0.1, orient=-1), places=6)
    self.assertAlmostEqual(-0.5 * 0.1 / 10.0 * 20.0, lead_azimuth(20.0, 10.0, 0.1, orient=1), places=6)
    self.assertEqual(0.0, lead_azimuth(20.0, 10.0, 0.1, orient=0))
    # speed floor and safety azimuth clip
    self.assertAlmostEqual(0.5 * 0.1 / AZIMUTH_MIN_SPEED * 9.0, lead_azimuth(9.0, 1.0, 0.1), places=6)
    self.assertEqual(MAX_AZIMUTH, lead_azimuth(40.0, 8.0, 0.5, orient=-1))
    self.assertEqual(-MAX_AZIMUTH, lead_azimuth(40.0, 8.0, 0.5, orient=1))

  def test_arc_range(self):
    # a bend gentle enough leaves the range alone, straight ahead (orient 0) too
    for rng, v_ego, yaw_rate, orient in ((40.0, 20.0, 0.0, -1), (40.0, 20.0, 0.3, -1), (20.0, 10.0, 0.3, 1), (60.0, 10.0, 0.3, 0)):
      self.assertEqual(rng, arc_range(rng, v_ego, yaw_rate, orient))
    # 3 m/s^2 lateral at 10 m/s: the lead comes in onto the arc, at the edge of the clamp, ARC_RANGE_RATE faster at most
    on_arc = MAX_AZIMUTH / (0.5 * 0.3 / 10.0)
    step = ARC_RANGE_RATE * DT_CTRL
    for yaw_rate in (0.3, -0.3):
      for orient in (-1, 1):
        self.assertAlmostEqual(40.0 - step, arc_range(40.0, 10.0, yaw_rate, orient))
        self.assertAlmostEqual(on_arc, arc_range(on_arc + step / 2, 10.0, yaw_rate, orient))
        rng = 40.0
        for _ in range(round(10.0 / DT_CTRL)):
          rng = arc_range(rng, 10.0, yaw_rate, orient)
        self.assertAlmostEqual(on_arc, rng)
        self.assertAlmostEqual(-orient * yaw_rate / 0.3 * MAX_AZIMUTH, lead_azimuth(rng, 10.0, yaw_rate, orient))
    # no nearer than MIN_RANGE; below AZIMUTH_MIN_SPEED the curvature is taken at that speed, as lead_azimuth takes it
    self.assertEqual(MIN_RANGE, arc_range(MIN_RANGE + step / 2, 0.5, 0.6, -1))
    slow_arc = MAX_AZIMUTH / (0.5 * 0.1 / AZIMUTH_MIN_SPEED)
    self.assertAlmostEqual(slow_arc, arc_range(slow_arc + step / 2, 0.5, 0.1, -1))

  def test_azimuth_rate(self):
    step = MAX_AZIMUTH_RATE * DT_CTRL
    # with no azimuth before (a new lead), as asked; within a step of the last, as asked; else a step toward it
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1))
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1, 0.15 - step / 2))
    self.assertAlmostEqual(0.15, lead_azimuth(40.0, 20.0, 0.15, -1, 0.15 + step / 2))
    self.assertAlmostEqual(step, lead_azimuth(40.0, 20.0, 0.15, -1, 0.0))
    self.assertAlmostEqual(-step, lead_azimuth(40.0, 20.0, -0.15, -1, 0.0))
    self.assertAlmostEqual(MAX_AZIMUTH, lead_azimuth(100.0, 10.0, 0.3, -1, MAX_AZIMUTH))

    # a swerve at 20 m/s (yaw rate +0.15 then -0.15 rad/s, a second each) never moves the lead 41 m out by more than a
    # step a frame, and it ends where it would without the limit
    last = None
    for y in [0.0] * 50 + [0.15] * 100 + [-0.15] * 100 + [0.0] * 200:
      az = lead_azimuth(41.0, 20.0, y, -1, last)
      if last is not None:
        self.assertLessEqual(abs(az - last), step + 1e-9)
      last = az
    assert last is not None
    self.assertAlmostEqual(0.0, last)

    # a bend of up to 2 m/s^2 lateral built up over 2 s at 10 m/s is followed with no lag
    last = None
    for i in range(200):
      last = lead_azimuth(25.0, 10.0, 0.2 * i / 200, -1, last)
      self.assertAlmostEqual(lead_azimuth(25.0, 10.0, 0.2 * i / 200, -1), last)

  def test_hybrid_offset_and_lost_lead(self):
    # Ford asking a steady offset above the lead it is sent (a hybrid's pre-compensation): the lead placement takes the
    # DOB's bias, so LostLead on the raw request neither trips on the offset nor loses a dropped lead behind it. Running
    # LostLead on the request minus the bias would count the offset twice and hide the drop
    def run(offset, accel=0.0, drop_at=None, surge=0.72, v_ego=20.0, v_cruise=25.0, gap=3):
      dob, lost_lead = LeadBias(), LostLead()
      lead, ford_accel, bias = None, 0.0, 0.0
      for i in range(round(12.0 / DT_CTRL)):
        bias = dob.update(lead, accel, ford_accel, v_ego, v_cruise, gap, True)
        lead = lead_request(accel, v_ego, v_cruise, lead, gap, False, True, bias)
        assert lead is not None
        if drop_at is not None and i * DT_CTRL >= drop_at:
          ford_accel = surge  # the lead dropped: cruise resumes toward its set speed (+0.72 m/s^2 on the dense highway)
        else:
          ford_accel = min(follow_accel(lead.range, -lead.range_rate, following(v_ego, gap)), set_speed_accel(v_ego, v_cruise)) + offset
        if lost_lead.update(True, accel, ford_accel, v_ego, v_cruise):
          return i * DT_CTRL, bias
      return None, bias

    for offset in (0.0, 0.3, 0.64, DOB_MAX):
      with self.subTest(offset=offset):
        fired, bias = run(offset)
        self.assertIsNone(fired)
        self.assertAlmostEqual(offset, bias, delta=0.01)
        # a drop at 8 s is caught within a second, within half of one while openpilot asks to slow
        self.assertAlmostEqual(9.0, run(offset, drop_at=8.0)[0], delta=0.02)
        self.assertAlmostEqual(8.5, run(offset, accel=-0.5, drop_at=8.0)[0], delta=0.02)

  def test_stale_parked_lead_rebirth(self):
    # slowing disengaged below LOW_SPEED behind a far settled parked lead immediately re-births closer (0 ms silence)
    stale = Lead(45.0, 0.0, age=5.0, v_ground=5.0)
    reborn = lead_request(0.0, 5.0, 5.0, stale, gap=3, engaged=False)
    assert reborn is not None
    self.assertEqual(0.0, reborn.age)
    self.assertAlmostEqual(BIRTH_SPEED, reborn.v_ground, places=6)
    self.assertLess(reborn.range, 15.0)
    # an opening birth still settling (range_rate > PARK_HOLD_MAX_OPENING) is never re-dropped
    settling = lead_request(0.0, 5.0, 5.0, Lead(10.0, 2.0, age=BIRTH_HOLD, v_ground=7.0), gap=3, engaged=False)
    assert settling is not None
    self.assertGreater(settling.age, BIRTH_HOLD)

  def test_delay_matched_lost_lead_ramp(self):
    # sustained -1.0 m/s^3 braking ramp with realistic 0.35 s pipeline lag must NOT false-cancel
    lost = LostLead()
    for _ in range(LOST_LEAD_ARMING_FRAMES + 50):
      self.assertFalse(lost.update(True, 0.0, 0.0, 20.0, 25.0))
    history = [0.0] * (LOST_LEAD_DELAY_FRAMES + 1)
    for i in range(round(2.5 / DT_CTRL)):
      t = i * DT_CTRL
      accel = max(-1.5, -1.0 * t)
      history.append(accel)
      ford_accel = history.pop(0) + 0.15  # 0.35 s delay + 0.15 m/s^2 lag
      self.assertFalse(lost.update(True, accel, ford_accel, 20.0, 25.0))

  def test_lead_bias_dob(self):
    # matched vehicle has zero steady bias; +0.40 m/s^2 mismatched vehicle converges cleanly and unwinds on release
    dob = LeadBias()
    lead = Lead(30.0, -3.0, age=2.0, v_ground=17.0)
    a_nom = follow_accel(lead.range, -lead.range_rate, following(20.0, 3))
    for _ in range(round(3.0 / DT_CTRL)):
      bias = dob.update(lead, a_nom, a_nom, 20.0, 30.0, 3, engaged=True)
    self.assertAlmostEqual(0.0, bias, places=3)

    # +0.40 m/s^2 calibration offset converges to +0.40
    for _ in range(round(6.0 / DT_CTRL)):
      bias = dob.update(lead, a_nom, a_nom + 0.40, 20.0, 30.0, 3, engaged=True)
    self.assertAlmostEqual(0.40, bias, delta=0.05)

    # negative braking bias unwinds quickly when openpilot commands positive acceleration
    dob_neg = LeadBias()
    for _ in range(round(6.0 / DT_CTRL)):
      dob_neg.update(lead, -1.5, a_nom - 0.70, 20.0, 30.0, 3, engaged=True)
    self.assertLess(dob_neg.bias, -0.5)
    for _ in range(round(0.4 / DT_CTRL)):
      dob_neg.update(lead, 0.5, a_nom, 20.0, 30.0, 3, engaged=True)
    self.assertGreater(dob_neg.bias, -0.25)

    # gap switch resets bias cleanly; clipping stays within DOB_MAX
    self.assertEqual(0.0, dob.update(lead, a_nom, a_nom + 0.40, 20.0, 30.0, 1, engaged=True))
    for _ in range(round(8.0 / DT_CTRL)):
      bias = dob.update(lead, a_nom, a_nom + 2.0, 20.0, 30.0, 1, engaged=True)
    self.assertLessEqual(abs(bias), DOB_MAX + 1e-9)

    # set-speed-clamped camera output (ford_accel >= a_s - 0.1) must not wind up bias
    dob_ss = LeadBias()
    for _ in range(round(4.0 / DT_CTRL)):
      b = dob_ss.update(Lead(20.0, -2.0, age=2.0, v_ground=18.0), -0.1, 0.0, 20.0, 20.0, 3, engaged=True)
    self.assertEqual(0.0, b)

    # negative braking bias clears on disengage/override/low-speed (positive calibration offset is kept)
    dob_clr = LeadBias()
    dob_clr.gap, dob_clr.bias = 3, -0.60
    self.assertEqual(0.0, dob_clr.update(lead, 0.0, 0.0, 20.0, 25.0, 3, engaged=False))
    dob_clr.bias = -0.60
    self.assertEqual(0.0, dob_clr.update(lead, 0.0, 0.0, 20.0, 25.0, 3, engaged=True, override=True))
    dob_clr.bias = 0.35
    self.assertEqual(0.35, dob_clr.update(lead, 0.0, 0.0, 5.0, 25.0, 3, engaged=True))

    # stale negative braking bias near v_cruise unwinds instead of deadlocking at the set-speed ceiling
    for v_ego, v_cruise, accel in ((20.0, 20.0, -0.45), (19.8, 20.0, -0.25)):
      with self.subTest(v_ego=v_ego, accel=accel):
        dob_rec = LeadBias()
        dob_rec.gap, dob_rec.bias = 3, -0.60
        lost_rec = LostLead()
        cur_lead = Lead(40.0, 0.0, age=5.0, v_ground=v_ego)
        for _ in range(round(3.5 / DT_CTRL)):
          a_f = follow_accel(cur_lead.range, -cur_lead.range_rate, following(v_ego, 3))
          ford_a = min(a_f, set_speed_accel(v_ego, v_cruise))
          bias = dob_rec.update(cur_lead, accel, ford_a, v_ego, v_cruise, 3, engaged=True)
          cur_lead = lead_request(accel, v_ego, v_cruise, cur_lead, gap=3, bias=bias)
          assert cur_lead is not None
          self.assertFalse(lost_rec.update(True, accel, ford_a, v_ego, v_cruise))
        self.assertGreater(dob_rec.bias, -0.10)
        self.assertLess(follow_accel(cur_lead.range, -cur_lead.range_rate, following(v_ego, 3)), accel + 0.15)

  def test_bias_isolated_from_low_speed_and_park(self):
    # below LOW_SPEED, bias never enters kinematic v_ground (no standstill creep while braking, no stall on pull-away)
    stopped = Lead(6.0, 0.0, age=5.0, v_ground=0.0)
    lead_hold = stopped
    for _ in range(200):
      lead_hold = lead_request(-0.4, 0.0, 15.0, lead_hold, gap=3, bias=-0.65)
      assert lead_hold is not None
    self.assertEqual(0.0, lead_hold.v_ground)
    self.assertEqual(0.0, lead_hold.range_rate)

    lead_go = stopped
    for _ in range(100):
      lead_go = lead_request(0.4, 0.0, 15.0, lead_go, gap=3, bias=0.50)
      assert lead_go is not None
    self.assertGreater(lead_go.v_ground, 0.2)

    # above LOW_SPEED, park is decided on raw accel (never shifted by bias)
    # negative bias while braking gently below set_speed=0 must still close (not park)
    far = Lead(60.0, 0.0, age=5.0, v_ground=20.0)
    braking = lead_request(-0.35, 20.0, 20.0, far, gap=3, bias=-0.50)
    assert braking is not None
    self.assertLess(braking.range_rate, 0.0)
    # positive bias while cruising at set_speed=0 must stay parked (range_rate >= 0, never close)
    cruising = lead_request(0.10, 20.0, 20.0, far, gap=3, bias=0.50)
    assert cruising is not None
    self.assertGreaterEqual(cruising.range_rate, 0.0)


if __name__ == '__main__':
  unittest.main()
