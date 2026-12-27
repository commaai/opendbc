from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.fw_query_definitions import FwQueryConfig, Request
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 2  # ADDC_83 (0x83) is sent at 50 Hz

  # Must match leapmotor.h. Keep a margin below the 522 deg mechanical stop.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    500,  # deg
    MAX_ANGLE_RATE=5,  # deg per 20 ms frame
  )

  STEER_DRIVER_ALLOWANCE = 1.5  # Nm, sustained input for a lane-change nudge
  DRIVER_OVERRIDE_TORQUE = 2.5  # Nm, release lateral control
  TAKE_BACK_MAX_ANGLE_ERROR = 45.  # deg, to avoid large wheel movements on re-engagement

  BLEND_ANGLE_DELAY_FRAMES = 10  # 100 ms of command history at 100 Hz
  BLEND_MIN_ANGLE_ERROR = 2.  # deg
  BLEND_MIN_DRIVER_TORQUE = 2.  # Nm
  BLEND_MIN_SPEED = 10.  # km/h
  BLEND_MIN_SAMPLES = 3  # consecutive 100 Hz samples
  BLEND_MAX_EPS_AGE_NS = 25_000_000
  BLEND_REDUCTION_STEPS = 2

  # Lateral acceleration alone underestimates the effort needed for tight low-speed turns.
  RAMP_BOOST_LAG = 3.  # deg
  RAMP_BOOST_CAUGHT_UP = 1.5  # deg
  RAMP_BOOST_MAX_SPEED = 60.  # km/h
  # Lateral control torque feedback, in Nm
  RAMP_BOOST_EPS_TORQUE_HOLD = 0.80
  RAMP_BOOST_EPS_TORQUE_BACK = 0.96

  # Longitudinal limits must match leapmotor.h.
  ACCEL_MIN = -3.5  # m/s^2
  ACCEL_MAX = 2.0  # m/s^2
  STOCK_BRAKE_PASSTHROUGH = -2.0  # m/s^2, preserve the camera's hard-braking requests


class LeapmotorSafetyFlags(IntFlag):
  LONG_CONTROL = 1


@dataclass
class LeapmotorCarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC) & Lane Centering Control (LCC)"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class LeapmotorPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'leapmotor_b10',
  })


class CAR(Platforms):
  # wheelbase: Italian brochure, B10 Life with the 56.2 kWh Pro battery.
  # steerRatio 15.2 is measured from slow figure-eights (steering angle vs. yaw rate / speed).
  LEAPMOTOR_B10 = LeapmotorPlatformConfig(
    [LeapmotorCarDocs("Leapmotor B10 2025")],
    CarSpecs(wheelbase=2.735, steerRatio=15.2),
  )


# Query part numbers directly. The camera fails to respond when preceded by tester present.
PART_NUMBER_REQUEST = bytes([0x22, 0xF1, 0x87])
PART_NUMBER_RESPONSE = bytes([0x62, 0xF1, 0x87])

FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    Request(
      [PART_NUMBER_REQUEST],
      [PART_NUMBER_RESPONSE],
      whitelist_ecus=[Ecu.eps, Ecu.abs, Ecu.fwdCamera],
      bus=0,
    ),
  ],
  non_essential_ecus={  # only the brake reliably answers before READY
    Ecu.eps: [CAR.LEAPMOTOR_B10],
    Ecu.fwdCamera: [CAR.LEAPMOTOR_B10],
  },
  # part numbers such as 3401100-AG01, zero-padded to 19 bytes
  fw_version_regex=br"\d{7}-[A-Z]{2}\d{2}\x00{7}",
)

DBC = CAR.create_dbc_map()
