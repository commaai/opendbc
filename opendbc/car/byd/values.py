from dataclasses import dataclass, field

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.lateral import AngleSteeringLimitsVM, ISO_LATERAL_ACCEL
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16


# Add extra tolerance for average banked road since safety doesn't have the roll
AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation. higher actual roll lowers lateral acceleration


class CarControllerParams:
  STEER_STEP = 2  # Angle command is sent at 50 Hz

  # The EPS reports its own state in STEERING_TORQUE (0x1FC, bus 0): LKS_PREPARED is 0 while it is
  # executing our angle command (TARGET_ANGLE echoes it to 0.1 deg, MAIN_TORQUE is live) and 1 when
  # it is not. When the driver overpowers it, it fights to its MAIN_TORQUE limit of -299 and then
  # latches out of LKA: LKS_PREPARED goes to 1, TARGET_ANGLE to 0, and it ignores the command from
  # then on while the wheel sits 15-26 deg past it. A disengage/re-engage does not clear the latch.
  # MAIN_TORQUE also reaches its limit while the EPS is still steering (0.35% of samples over one
  # drive), so only dropping out of LKA *while* saturated identifies a driver override.
  EPS_TORQUE_SATURATED = 290
  EPS_SAT_HOLD_FRAMES = 50     # MAIN_TORQUE is zeroed as the EPS drops out, so hold the peak 0.5 s
  EPS_FAULT_HOLD_FRAMES = 200  # report the fault for 2 s; self-clearing so it cannot wedge

  # If the EPS is not executing after this long, cut STEER_REQ for a beat to give it a chance to
  # re-arm. LKS_PREPARED went to 0 within ~0.2 s of every normal engagement, so 1 s is generous.
  LKA_FAULT_FRAMES = 50       # at STEER_STEP, i.e. 1 s
  LKA_FAULT_CUT_FRAMES = 25   # ...then stop requesting for 0.5 s

  # A stalk press is a short pulse: the stock MCU holds a button for ~100 ms and then releases it.
  # Holding ACC_ON_BTN continuously does nothing - 206 frames over 20.6 s left the ACC engaged.
  BUTTON_PULSE_FRAMES = 10    # hold the spoofed button for 100 ms
  BUTTON_PULSE_PERIOD = 50    # ...once every 500 ms

  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    390,  # deg
    # Vehicle model angle limits
    # Add extra tolerance for average banked road since safety doesn't have the roll
    MAX_LATERAL_ACCEL=ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^2
    MAX_LATERAL_JERK=3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL),  # ~3.6 m/s^3

    # limit angle rate to both prevent a fault and for low speed comfort
    MAX_ANGLE_RATE=5,  # deg/20ms frame
  )

  # Driver torque is STEERING_TORQUE.DRIVER_TORQUE (0x1FC, signed), the EPS's torsion-bar
  # equivalent and what every other brand derives steeringPressed from. Thresholds are in the DBC's
  # scaled units (the signal is declared 0.1 "Nm"/LSB, but a two-handed hold reads only 27-30, so
  # the declared unit looks wrong - treat them as scaled counts).
  #
  # STEER_DRIVER_OVERRIDE only *reports* an override: steerOverride is a silent, textless event and
  # openpilot keeps steering through it. That is what Toyota, Honda, Hyundai, Ford, VW, GM, Subaru
  # and Mazda all do with driver torque; of every brand in opendbc only Tesla disengages on it, and
  # then on its own top-level hands-on nag rather than on a torque threshold. This used to also set
  # steeringDisengage above 20, which disengaged openpilot outright - and |DRIVER_TORQUE| > 20
  # happens on 1.67% of ordinary driving frames, so a hand resting on the wheel was enough.
  #
  # STEER_DRIVER_PAUSE is where the driver is genuinely fighting the EPS. Over the 2026-12-09 drive
  # every frame with the EPS pinned at its MAIN_TORQUE limit had |DRIVER_TORQUE| > 20 (p10 26,
  # p50 30), and > 25 covered 95% of them against a 0.28% background rate. Past it the car
  # controller stops requesting rather than disengaging, so a false positive costs a short lateral
  # pause instead of kicking the driver out.
  STEER_DRIVER_OVERRIDE = 12    # hands on the wheel: report a silent override
  STEER_DRIVER_PAUSE = 25       # fighting the EPS: stop requesting until they let go
  STEER_DRIVER_PAUSE_FRAMES = 3 # ...but only once it has held for 60 ms, because of the noise below
  STEER_DRIVER_PAUSE_HOLD = 50  # ...and for 1 s after the last one, so it does not chatter
  # The hold has to outlast the release, not just the fight: replaying the 2026-12-09 override
  # through this, |DRIVER_TORQUE| crossed 25 again and again for 4 s as the driver wound the
  # wheel back, and a 0.5 s hold let the request flicker back on three times in between. It
  # stays a plain timer rather than a lower release threshold so that a hand resting at, say,
  # 15 counts can never hold the pause on indefinitely.


@dataclass
class BydCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class BydPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'byd_atto3',
  })


class CAR(Platforms):
  BYD_ATTO_3 = BydPlatformConfig(
    [BydCarDocs("BYD Atto 3 2022-25")],
    CarSpecs(wheelbase=2.72, steerRatio=14.8),
  )


# The Atto 3's CAN message set changes with the car's own software updates, which silently
# breaks a CAN fingerprint, so fingerprint on firmware instead. The engine ECU answers a read
# of DID 0xF194 (system supplier ECU software number) on bus 0 and its version was unchanged
# across one such update. It rejects the more common 0xF181 and 0xF188 software-identification
# DIDs with a negative response, so this is the only query that yields a usable version.
BYD_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.SYSTEM_SUPPLIER_ECU_SOFTWARE_NUMBER)
BYD_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.SYSTEM_SUPPLIER_ECU_SOFTWARE_NUMBER)

FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    Request(
      [BYD_VERSION_REQUEST],
      [BYD_VERSION_RESPONSE],
      bus=0,
    ),
  ],
  fw_version_regex=br"[\x00-\xff]{9}",
)


DBC = CAR.create_dbc_map()
