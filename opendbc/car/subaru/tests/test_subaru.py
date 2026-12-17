import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags

GearShifter = structs.CarState.GearShifter


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruGear(unittest.TestCase):
  # raw Transmission.Gear values on platforms with the global DBC
  PARK, REVERSE, NEUTRAL, DRIVE = 4, 3, 2, 121
  MANUAL_STEPS = [129 + 8 * step for step in range(1, 9)]  # simulated CVT steps 1-8, reported in manual (paddle) mode

  def _gear_shifter(self, platform, raw_gear):
    CI = CarInterface(CarInterface.get_non_essential_params(platform))
    packer = CANPacker(DBC[platform][Bus.pt])
    CI.update([])  # register the signals before feeding CAN
    msg = packer.make_can_msg("Transmission", 0, {"Gear": raw_gear})
    return CI.update([(0, [msg])]).gearShifter

  def test_drive_and_manual_mode_are_drive(self):
    # openpilot raises wrongGear for anything but drive, so manual mode must not decode to something else
    for platform in CAR:
      if CarInterface.get_non_essential_params(platform).flags & (SubaruFlags.PREGLOBAL | SubaruFlags.HYBRID):
        continue
      for raw in (self.DRIVE, *self.MANUAL_STEPS):
        with self.subTest(platform=platform, raw=raw):
          assert self._gear_shifter(platform, raw) == GearShifter.drive

  def test_other_gears_are_not_drive(self):
    for gear, raw in ((GearShifter.park, self.PARK), (GearShifter.reverse, self.REVERSE),
                      (GearShifter.neutral, self.NEUTRAL), (GearShifter.unknown, 0), (GearShifter.unknown, 200)):
      with self.subTest(gear=gear, raw=raw):
        assert self._gear_shifter(CAR.SUBARU_OUTBACK, raw) == gear
