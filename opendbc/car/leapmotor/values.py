from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, DT_CTRL, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 2  # ADDC_83 (0x83) is sent at 50 Hz

  STEER_TIMEOUT_NS = int(2 * STEER_STEP * DT_CTRL * 1e9)

  # Must match leapmotor.h. Keep a margin below the 522 deg mechanical stop.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    500,  # deg
    MAX_ANGLE_RATE=5,  # deg per 20 ms frame
  )

  STEER_DRIVER_ALLOWANCE = 1.5  # Nm, sustained input for a lane-change nudge
  DRIVER_OVERRIDE_TORQUE = 2.5  # Nm, release lateral control
  DRIVER_RELEASE_TIME_NS = 200_000_000  # 200 ms below STEER_DRIVER_ALLOWANCE
  DRIVER_RELEASE_ANGLE = 5.  # deg, align with the wheel after a takeover
  TAKE_BACK_MAX_ANGLE_ERROR = 45.  # deg, to avoid large wheel movements on re-engagement

  # Symmetric angle-control ceiling, separate from the requested steering angle.
  TORQUE_MIN = 0.10  # Nm, lowest active request observed from the camera
  TORQUE_MAX = 2.30  # Nm, matches leapmotor.h
  TORQUE_DELTA_UP = 0.10  # Nm per 50 Hz camera frame

  # Longitudinal limits must match leapmotor.h.
  ACCEL_MIN = -3.5  # m/s^2
  ACCEL_MAX = 2.0  # m/s^2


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
PART_NUMBER_DID = p16(uds.DATA_IDENTIFIER_TYPE.VEHICLE_MANUFACTURER_SPARE_PART_NUMBER)
PART_NUMBER_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + PART_NUMBER_DID
PART_NUMBER_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + PART_NUMBER_DID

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
