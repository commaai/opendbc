import re
import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carstate import HW1_DOORS
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.fingerprints import FW_VERSIONS
from opendbc.car.tesla.radar_interface import RADAR_START_ADDR, BOSCH_RADAR_CAN_ADDR, RadarInterface
from opendbc.car.tesla.teslacan import tesla_hw1_checksum
from opendbc.car.tesla.values import CAR, CANBUS, TeslaFlags, TeslaSafetyFlags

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

# Model S HW1 EPS: part number from 0xF188
HW1_FW_RE = re.compile(rb'^\d{7}-\d{2}-[0-9A-Z]{3}\x00{10}$')
HW1_CARS = {CAR.TESLA_MODEL_S_HW1}


class TestTeslaFingerprint(unittest.TestCase):
  def test_fw_platform_code(self):
    # Every EPS FW must parse and its platform letter must match the car it's filed under.
    for car_model, ecus in FW_VERSIONS.items():
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        if car_model in HW1_CARS:
          assert HW1_FW_RE.match(fw) is not None, f"Unparsable HW1 FW: {fw}"
          continue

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


class TestTeslaHW1(unittest.TestCase):
  def test_hw1_fw_not_modern_format(self):
    # HW1 FW must never be mistaken for a 3/Y/X version string, and vice versa
    for car_model, ecus in FW_VERSIONS.items():
      for fw in ecus.get((Ecu.eps, 0x730, None), []):
        assert (car_model in HW1_CARS) == (HW1_FW_RE.match(fw) is not None), (car_model, fw)
        assert (car_model in HW1_CARS) == (FW_RE.match(fw) is None), (car_model, fw)

  def test_hw1_params(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[CANBUS.autopilot_party][0x488] = 4
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], False, False, False)
    assert not CP.dashcamOnly
    assert CP.radarUnavailable
    assert not CP.openpilotLongitudinalControl

  def test_hw1_no_autopilot_camera(self):
    # without the Autopilot camera's DAS_steeringControl, it's a car without Autopilot hardware
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    assert CP.dashcamOnly
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, True)
    assert not CP.dashcamOnly  # still documented

  def test_hw1_radar_detection(self):
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][BOSCH_RADAR_CAN_ADDR] = 8
      CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_hw1_radar_points(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][BOSCH_RADAR_CAN_ADDR] = 8
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], False, False, False)
    RI = RadarInterface(CP)
    packer = CANPacker("tesla_radar_bosch_generated")

    def radar_frame(t, points, hw_fail=0):
      # points: {index: (tracked, dist, lat, speed, index_bit_b)}
      msgs = [packer.make_can_msg("TeslaRadarSguInfo", 1, {"RADC_HWFail": hw_fail})]
      for i in range(32):
        tracked, dist, lat, speed, index_b = points.get(i, (0, 0, 0, 0, 0))
        msgs.append(packer.make_can_msg(f"RadarPoint{i}_A", 1, {"Tracked": tracked, "LongDist": dist, "LatDist": lat,
                                                                 "LongSpeed": speed, "Index": 0}))
        msgs.append(packer.make_can_msg(f"RadarPoint{i}_B", 1, {"Index2": index_b}))
      return RI.update([(int(t * 1e9), [CanData(*m) for m in msgs])])

    rd = radar_frame(0.1, {3: (1, 40.0, 1.5, -2.0, 0), 7: (1, 80.0, -3.0, 1.0, 1)})
    assert not rd.errors.radarFault
    assert len(rd.points) == 1  # point 7's A and B are from different cycles
    pt = rd.points[0]
    assert (pt.dRel, pt.yRel, pt.vRel) == (40.0, 1.5, -2.0)
    track_id = pt.trackId

    # the same track keeps its id, an untracked point is dropped
    rd = radar_frame(0.2, {3: (1, 39.0, 1.5, -2.0, 0)})
    assert [p.trackId for p in rd.points] == [track_id]
    rd = radar_frame(0.3, {})
    assert len(rd.points) == 0

    rd = radar_frame(0.4, {}, hw_fail=1)
    assert rd.errors.radarFault

  def test_hw1_alpha_longitudinal(self):
    for alpha_long in (False, True):
      CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], alpha_long, False, False)
      assert CP.alphaLongitudinalAvailable
      assert CP.openpilotLongitudinalControl == alpha_long
      expected_param = TeslaSafetyFlags.HW1 | (TeslaSafetyFlags.LONG_CONTROL if alpha_long else 0)
      assert CP.safetyConfigs[0].safetyParam == expected_param

  def test_hw1_seatbelt_source(self):
    for has_sdm1 in (True, False):
      fingerprint = gen_empty_fingerprint()
      if has_sdm1:
        fingerprint[0][0x201] = 5
      CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, fingerprint, [], False, False, False)
      assert bool(CP.flags & TeslaFlags.NO_SDM1) != has_sdm1

  def test_hw1_doors(self):
    # each door alone sets doorOpen, and doorOpen clears once all are closed
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    packer = CANPacker("tesla_can")
    closed = dict.fromkeys(HW1_DOORS, 0)  # 0=closed, 1=open
    for door in (*HW1_DOORS, None):
      CI = CarInterface(CP)
      values = closed | ({door: 1} if door else {})
      addr, dat, bus = packer.make_can_msg("GTW_carState", 0, values)
      # the parser starts tracking a message once carstate reads it, so the first frame only registers it
      frame = [CanData(addr, dat, bus)]
      CI.update([(int(1e9), frame)])
      CS = CI.update([(int(2e9), frame)])
      assert CS.doorOpen == (door is not None), door

  def test_hw1_esp_b_checksum(self):
    # stopped, speed quality flag 3: observed checksums are 0xF3 - 0x10 * counter
    for counter in range(16):
      dat = bytearray(8)
      dat[7] = (counter << 3) | 3
      assert tesla_hw1_checksum(0x155, None, dat) == (0xF3 - 0x10 * counter) & 0xFF

  def test_hw1_invalid_lkas_setting(self):
    # stock Autosteer, as set on the touchscreen, must be off
    CP = CarInterface.get_params(CAR.TESLA_MODEL_S_HW1, gen_empty_fingerprint(), [], False, False, False)
    packer = CANPacker("tesla_can")
    for autosteer in (0, 1):
      CI = CarInterface(CP)
      for i in range(3):
        addr, dat, bus = packer.make_can_msg("MCU_chassisControl", 0, {"MCU_latControlEnable": autosteer,
                                                                        "MCU_chassisControlCounter": i})
        CS = CI.update([(int((i + 1) * 0.5e9), [CanData(addr, dat, bus)])])
      assert CS.invalidLkasSetting == bool(autosteer)
