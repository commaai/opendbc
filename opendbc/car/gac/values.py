from dataclasses import dataclass, field

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 1  # LKAS_CMD is 100 Hz

  # stock ICA never moves its command more than ~0.8 deg/frame (p95 0.1), the PSA limits (2.5) let low speed model
  # noise through as a jerky wheel. stricter than the panda limits, which stay as PSA
  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    530,  # deg, full lock is ~513. stock ICA was not seen above ~30 deg
    ([0., 5., 25.], [.5, .5, .2]),
    ([0., 5., 25.], [.8, .8, .3]),
  )
  # s, low-pass time constant on the angle command vs speed (m/s). route 00000083 traffic: wheel rate p95 80 -> 15 deg/s,
  # direction changes 3.6 -> 1.4/s, longest command lag 0.5 s (simulated on logged commands)
  LOW_SPEED_FILTER_TAU = ([0., 5., 8.], [.2, .2, 0.])
  # raw units of STEER_TORQUE_DRIVER: ±1-2 hands off, ±3-4 holding against stock ICA, 16 when stock ICA gave up. tune on the road
  STEER_DRIVER_ALLOWANCE = 4


@dataclass
class GACCarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Intelligent Cruise Assist (ICA)"
  # GT25 camera connector like Honda Bosch C, but the ethernet pair sits on pins 7/8 (Bosch C has PT there)
  # and pin 1 is unswitched battery (EF14), so it needs its own harness variant
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.gac_a]))


@dataclass
class GACPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'gac_aion_ut',
  })


class CAR(Platforms):
  GAC_AION_UT = GACPlatformConfig(
    [GACCarDocs("GAC AION UT 2025")],
    CarSpecs(wheelbase=2.75, steerRatio=16.4),  # 1510 kg (owner manual), steer ratio learned by paramsd (16.40, std 0.01)
  )


# no ECU answered openpilot's standard queries through the camera harness (2026-12-04): fingerprint on CAN only (like BYD)
FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
)

DBC = CAR.create_dbc_map()
