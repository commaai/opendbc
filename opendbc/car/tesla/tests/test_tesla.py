import re
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, CanData, gen_empty_fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR
from opendbc.car.tesla.values import CANBUS, CAR, DBC
from opendbc.safety.tests.libsafety import libsafety_py

Ecu = CarParams.Ecu

# Fields prefixed unknown_* we observe structurally but don't know the meaning of.
# Only `platform` has evidence-backed semantic meaning (matches car_model in FW_VERSIONS).
#
# unknown_prefix is everything before the comma; we don't split it because we don't know what its
# parts mean, but observed shape is: <family>_<package>_<triplet> (<build>), e.g.
#   TeMYG4 _ Main     _ 0.0.0 (78)     or     TeM3 _ SP_XP002p2 _ 0.0.0 (23)
#   family   package    triplet build           family  package    triplet build
#
# After the comma, the version string decomposes into:
#   platform             : E/Y/X = car model (Model 3 / Y / X). The only field with known meaning.
#   variant_code         : differentiator WITHIN a platform — hardware/trim/calibration bits packed
#                          into <digit?><letters?><3-digit series>, e.g. '4HP015', '4003', 'L014',
#                          'PR003'. We don't fully know what the parts mean individually, but the
#                          whole string identifies a specific variant within the car model.
#   software_major/minor : numeric components after the first '.' — conventional release numbers.
#                          minor is optional (e.g. 'E4S014.27' has no minor).
#
# Suspected (not confirmed): for M3/MY, `TeM3_*` outer + no-leading-digit variant_code == HW3, and
# `TeMYG4_*` outer + leading-'4' variant_code == HW4 (the 'G4' in TeMYG4 likely denotes Gen 4).
#
# Example full parse of 'TeMYG4_Main_0.0.0 (78),E4HP015.05.0':
#   unknown_prefix='TeMYG4_Main_0.0.0 (78)'
#   platform=E  variant_code=4HP015  software_major=05  software_minor=0
FW_RE = re.compile(
  rb'^(?P<unknown_prefix>.+),' +
  rb'(?P<platform>[EYX])' +
  rb'(?P<variant_code>\d?[A-Z]*\d{3})' +
  rb'\.(?P<software_major>\d+)' +
  rb'(?:\.(?P<software_minor>\d+))?$'
)

PLATFORM_TO_CAR = {
  b'E': CAR.TESLA_MODEL_3,
  b'Y': CAR.TESLA_MODEL_Y,
  b'X': CAR.TESLA_MODEL_X,
}


class TestTeslaFingerprint(unittest.TestCase):
  def test_fw_platform_code(self):
    # Every EPS FW must parse and its platform letter must match the car it's filed under.
    for car_model, ecus in FW_VERSIONS.items():
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        m = FW_RE.match(fw)

        assert m is not None, f"Unparsable FW: {fw}"
        assert PLATFORM_TO_CAR[m['platform']] == car_model, f"Platform letter {m['platform']!r} != {car_model.value}: {fw}"

  def test_radar_detection(self):
    # Test radar availability detection for cars with radar DBC defined
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_no_radar_car(self):
    # Model X doesn't have radar DBC defined, should always be unavailable
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_X, fingerprint, [], False, False, False)
      assert CP.radarUnavailable  # Always unavailable since no radar DBC


class TestTeslaAutopark(unittest.TestCase):
  def setUp(self):
    self.CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_3)
    self.CI = CarInterface(self.CP)
    assert isinstance(self.CI.CS, CarState)
    self.CS = self.CI.CS
    self.packer = CANPacker(DBC[CAR.TESLA_MODEL_3][Bus.party])

    self.safety = libsafety_py.libsafety
    cfg = self.CP.safetyConfigs[-1]
    assert self.safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
    self.safety.init_tests()

    # Register dynamic CANParser messages before feeding CAN packets
    self.CI.update([])
    self.t = 0

  def _step(self, frames: list[tuple[int, int]]):
    self.t += 10_000_000
    can_msgs = []
    for cruise_state, autopark_state in frames:
      addr, dat, bus = self.packer.make_can_msg("DI_state", CANBUS.party, {
        "DI_cruiseState": cruise_state,
        "DI_autoparkState": autopark_state,
      })
      packet = libsafety_py.make_CANPacket(addr, bus, dat)
      self.assertEqual(1, self.safety.safety_rx_hook(packet))
      can_msgs.append(CanData(addr, dat, bus))
    return self.CI.update([(self.t, can_msgs)])

  def test_autopark_multi_frame_batch_matches_safety(self):
    # Two DI_state frames in one 10ms update: cruise engages first, then Autopark rises
    CS = self._step([(2, 0), (2, 3)])
    self.assertTrue(self.safety.get_cruise_engaged_prev())
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(self.CS.autopark)

    # Empty update (no DI_state received) must preserve autopark/cruise state
    CS = self._step([])
    self.assertTrue(self.safety.get_cruise_engaged_prev())
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(self.CS.autopark)

    # Clear Autopark, then verify reverse 2-frame sequence latches Autopark
    CS = self._step([(2, 0)])
    self.assertTrue(self.safety.get_cruise_engaged_prev())
    self.assertTrue(CS.cruiseState.enabled)

    # Cruise drops first, then Autopark rises with cruise enabled in the same update
    CS = self._step([(0, 0), (2, 3)])
    self.assertFalse(self.safety.get_cruise_engaged_prev())
    self.assertFalse(CS.cruiseState.enabled)
    self.assertTrue(self.CS.autopark)

    # Empty update while Autopark is latched keeps cruise disabled
    CS = self._step([])
    self.assertFalse(self.safety.get_cruise_engaged_prev())
    self.assertFalse(CS.cruiseState.enabled)
    self.assertTrue(self.CS.autopark)

    # Autopark exiting restores cruise enabled
    CS = self._step([(2, 0)])
    self.assertTrue(self.safety.get_cruise_engaged_prev())
    self.assertTrue(CS.cruiseState.enabled)
    self.assertFalse(self.CS.autopark)
