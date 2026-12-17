import unittest
from types import SimpleNamespace

from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.radar_interface import (
  DELPHI_MRR_RADAR_MSG_COUNT,
  DELPHI_MRR_RADAR_RANGE_COVERAGE,
  DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES,
  RadarInterface,
)
from opendbc.car.ford.values import CAR


def _fake_mrr_rcp(scan_idx: int, dist: float = 20.0, valid: bool = True, can_valid: bool = True):
  vl = {
    "MRR_Header_InformationDetections": {"CAN_SCAN_INDEX": scan_idx},
    "MRR_Header_SensorCoverage": {"CAN_RANGE_COVERAGE": DELPHI_MRR_RADAR_RANGE_COVERAGE[scan_idx]},
  }
  for ii in range(1, DELPHI_MRR_RADAR_MSG_COUNT + 1):
    vl[f"MRR_Detection_{ii:03d}"] = {
      f"CAN_SCAN_INDEX_2LSB_{ii:02d}": scan_idx,
      f"CAN_DET_VALID_LEVEL_{ii:02d}": int(valid and ii == 1),
      f"CAN_DET_RANGE_{ii:02d}": dist if ii == 1 else 0.0,
      f"CAN_DET_AZIMUTH_{ii:02d}": 0.0,
      f"CAN_DET_RANGE_RATE_{ii:02d}": -1.5,
    }
  return SimpleNamespace(vl=vl, can_valid=can_valid)


class TestFordDelphiMRR(unittest.TestCase):
  def _make_ri(self):
    cp = CarInterface.get_non_essential_params(CAR.FORD_EXPLORER_MK6)
    return RadarInterface(cp)

  def test_publishes_both_scan_pairs_for_16hz_cadence(self):
    ri = self._make_ri()
    ri.prev_headerScanIndex = 3
    published = []
    # Full 4-scan rotation: (0, 1) publishes at 1, (2, 3) publishes at 3
    for scan_idx, dist in ((0, 18.0), (1, 55.0), (2, 18.0), (3, 55.0)):
      ret = ri._update(_fake_mrr_rcp(scan_idx, dist=dist), set())
      published.append((scan_idx, ret is not None, len(ret.points) if ret is not None else 0))
    self.assertEqual(published, [
      (0, False, 0),
      (1, True, 2),
      (2, False, 0),
      (3, True, 2),
    ])

  def test_unpaired_long_scan_does_not_publish_or_drop_close_tracks(self):
    ri = self._make_ri()
    ri.prev_headerScanIndex = 0
    # Start directly on long-range scan 1 without preceding short-range scan 0
    ret = ri._update(_fake_mrr_rcp(1, dist=55.0), set())
    self.assertIsNone(ret)
    self.assertEqual(len(ri.points), 0)

  def test_reverse_unfreeze_holds_radar_unavailable_temporarily(self):
    ri = self._make_ri()
    # Frozen scan index (5 repeated frames) trips radarUnavailableTemporary
    for _ in range(5):
      ret = ri._update(_fake_mrr_rcp(0, dist=15.0), set())
    self.assertIsNotNone(ret)
    self.assertTrue(ret.errors.radarUnavailableTemporary)

    # First DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES after un-freezing stay temporarily unavailable
    idx = 0
    for _ in range(DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES):
      idx = (idx + 1) % 4
      ret = ri._update(_fake_mrr_rcp(idx, dist=15.0), set())
      self.assertIsNotNone(ret)
      self.assertTrue(ret.errors.radarUnavailableTemporary)
      self.assertEqual(len(ret.points), 0)

    # Next complete short+long pair resumes cleanly without radarUnavailableTemporary
    seen_clean = False
    for _ in range(4):
      idx = (idx + 1) % 4
      ret = ri._update(_fake_mrr_rcp(idx, dist=45.0 if idx in (1, 3) else 15.0), set())
      if ret is not None:
        self.assertFalse(ret.errors.radarUnavailableTemporary)
        self.assertGreater(len(ret.points), 0)
        seen_clean = True
        break
    self.assertTrue(seen_clean)


if __name__ == "__main__":
  unittest.main()
