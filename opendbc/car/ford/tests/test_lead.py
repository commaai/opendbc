import unittest

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.ford.lead import (
  AZIMUTH_MIN_SPEED, DISENGAGED_BIRTH_SPEED, GAP, MAX_AZIMUTH, PARK_HOLD_MARGIN, PARK_HOLD_MAX_OPENING,
  PARK_MAX_CLOSING, BIRTH_HOLD, BIRTH_SPEED, FAR_RANGE, FOLLOW_CLOSING_BP,
  FOLLOW_RANGE_BP, FOLLOW_SPEED_BP, FOLLOW_TABLE, LOST_LEAD_ARMING_FRAMES, LOST_LEAD_FAST_FRAMES, LOST_LEAD_MARGIN,
  PARK_MARGIN, PULL_AWAY_SPEED, RANGE_RATE_OPEN_STEP, RANGE_RATE_STEP, SET_SPEED_RAMP_DECEL, STOP_RANGE,
  Lead, LostLead, interp_rows, lead_azimuth, lead_holds, lead_request, ramp_set_speed, set_speed_accel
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
    self.assertEqual(13.0, ramp_set_speed(None, 13.0, 8.9, engaged=True))
    self.assertEqual(13.0, ramp_set_speed(31.3, 13.0, 31.3, engaged=False))
    self.assertEqual(13.0, ramp_set_speed(10.0, 13.0, 8.9, engaged=True, override=True))
    self.assertEqual(13.4, ramp_set_speed(31.3, 13.4, 13.4, engaged=True))
    self.assertEqual(13.0, ramp_set_speed(20.0, 13.0, 25.0, engaged=True))

    v_ramp = 13.0
    for _ in range(round(10.0 / DT_CTRL)):
      v_ramp = ramp_set_speed(v_ramp, 12.0, 8.9, engaged=True)
    self.assertAlmostEqual(13.0 - 10.0 * SET_SPEED_RAMP_DECEL, v_ramp, places=6)

    self.assertEqual(8.9, ramp_set_speed(8.9001, 9.5, 8.9, engaged=True))

    lead = Lead(25.0, 0.0, 5.0, 13.0)
    v_ramp = ramp_set_speed(None, 13.0, 8.9, engaged=False)
    v_ramp = ramp_set_speed(v_ramp, 13.0, 8.9, engaged=True)
    nxt = request(-0.49, 13.0, max(8.9, v_ramp), lead, gap=2)
    self.assertLess(nxt.range_rate, 0.0)

  def test_lead_azimuth(self):
    self.assertAlmostEqual(0.5 * 0.1 / 10.0 * 20.0, lead_azimuth(20.0, 10.0, 0.1, orient=-1), places=6)
    self.assertAlmostEqual(-0.5 * 0.1 / 10.0 * 20.0, lead_azimuth(20.0, 10.0, 0.1, orient=1), places=6)
    self.assertEqual(0.0, lead_azimuth(20.0, 10.0, 0.1, orient=0))
    self.assertAlmostEqual(0.5 * 0.1 / AZIMUTH_MIN_SPEED * 10.0, lead_azimuth(10.0, 1.0, 0.1), places=6)
    self.assertEqual(MAX_AZIMUTH, lead_azimuth(40.0, 8.0, 0.5, orient=-1))
    self.assertEqual(-MAX_AZIMUTH, lead_azimuth(40.0, 8.0, 0.5, orient=1))

  def test_gtw_unavailable(self):
    for gap in (1, 2, 3, 4):
      normal = lead_request(-1.0, 20.0, 25.0, None, gap, gtw_unavailable=False)
      no_gtw = lead_request(-1.0, 20.0, 25.0, None, gap, gtw_unavailable=True)
      assert normal is not None and no_gtw is not None
      self.assertGreater(no_gtw.range, normal.range + 0.5)


if __name__ == '__main__':
  unittest.main()
