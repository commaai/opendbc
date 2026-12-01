from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.fw_query_definitions import FwQueryConfig, Request
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 2  # ADAS_LKA (0x83) is sent at 50 Hz

  # Must match opendbc/safety/modes/leapmotor.h. openpilot's standard vehicle-model limits: lateral accel and
  # lateral jerk of about 3.6 (m/s^2, m/s^3), so near-full lock is allowed up to about 15 km/h (U-turns) and
  # about 50 deg at 50 km/h. Stock LCC stays below 2.3 m/s^2 on every recorded route.
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    500,  # deg; mechanical lock is about 522 deg, keep a margin so the EPS never drives into the end stop
    MAX_ANGLE_RATE=5,  # deg per 20 ms frame (250 deg/s): lock to lock in about 4 s. EPS fault rate untested
  )
  # EPS_STEERING.STEER_TORQUE_DRIVER (unit unknown) also follows the EPS's own effort: while openpilot steered and the
  # EPS flagged no override it read -1 per 16.8 of STEER_TORQUE_EPS (r -0.88, 317k frames on 2 drives). Adding that
  # share back leaves the driver's torque: above 3 on 0.14% of those frames but on 75% of frames the EPS flagged as
  # overrides. With the 5-frame debounce in carstate it caught all 3 of the driver's lane-change nudges at 125 km/h,
  # where the raw reading stayed at 1, and nothing else above 118 km/h over the 2 drives.
  # The reading lags the EPS by a few frames: when the EPS swung its torque quickly in roundabouts (e.g. +76 to -120 in
  # 0.1 s), subtracting the unlagged share left 4-6 with the driver's hands off and let go of the wheel mid-turn.
  # Refitted on 665k hands-off frames of 7 drives as a first-order lag of 0.04 s and 1 per 15.5: frames above 3 during
  # such swings fell from 18% to 2.6%. Replayed on the same drives, the false let-gos right after the EPS pushed 90 or
  # more fell from 56 to 17; every takeover that lasted 0.5 s or more was still caught (35 of 35, at most 40 ms later),
  # and so was every let-go above 110 km/h, including all of the 125 km/h nudges.
  EPS_TORQUE_PER_DRIVER_TORQUE = 15.5
  EPS_TORQUE_LAG = 0.04  # s
  STEER_DRIVER_ALLOWANCE = 3
  # While steering, the EPS often pushes 50-175, and the reading follows less of that than EPS_TORQUE_PER_DRIVER_TORQUE
  # assumes: what is left over looks like the driver turning with the EPS (3-5), and the EPS's own DRIVER_OVERRIDE flag
  # comes on with it. openpilot let go, the wheel sprang back 3-94 deg and the car drifted (route 0000000a, 12:30-12:31
  # in bends, the driver's hand resting on the wheel on the driver camera). So while the wheel follows openpilot's
  # angle within OVERRIDE_TRACKING_ERROR, torque in the EPS's own direction counts only as far as the raw reading shows
  # it, and the flag needs the driver's torque against the EPS too. A driver who steers moves the wheel off openpilot's
  # angle, and from there the previous rule applies: of 218 let-gos on 8 drives, all 101 that came with the wheel
  # already 3 deg or more off (the driver holding it straight against a 12 deg command at route 00000010 23:18:35
  # among them) are unchanged. Of the 38 after which the wheel sprang back, 37 no longer happen at that moment.
  # A model of the EPS torque needed hands-off (from speed, lateral acceleration, angle and rate) did not tell them
  # apart: at every kind of let-go the EPS was 60-70 above it.
  OVERRIDE_TRACKING_ERROR = 3.  # deg
  OVERRIDE_OPPOSING_TORQUE = 1.
  # Largest gap (deg) between openpilot's angle and the wheel's at which it takes the wheel back. It stops the case it was
  # made for: at walking pace the driver let go with the wheel at +308 deg and the model at +24, and the EPS swung it to
  # -203 deg. 10 deg was too tight: right after the driver lets go in a bend the gap is 11-27 deg, and on route 26b
  # openpilot then did not steer for 0.8-1.7 s mid-turn (5 times), drifting wide. The command still starts from the
  # wheel's angle and is rate limited, and the LCC ramp builds up the torque.
  TAKE_BACK_MAX_ANGLE_ERROR = 45.
  # The stock ramp depth follows lateral acceleration, which stays small in sharp turns at low speed: there the wheel
  # fell > 5 deg behind with the EPS near its torque ceiling (25d, 260). While the wheel is RAMP_BOOST_LAG behind the
  # command below RAMP_BOOST_MAX_SPEED, the ramp goes one step deeper per frame (up to the deepest stock value, 46 steps,
  # about +/-70 torque), and back one step per frame once within RAMP_BOOST_CAUGHT_UP. Replayed on 3 drives: active
  # 23-31% of the time below 30 km/h, 3-7% at 30-80 km/h. Not at speed, where such a lag was the driver's own nudge.
  RAMP_BOOST_LAG = 3.  # deg
  RAMP_BOOST_CAUGHT_UP = 1.5  # deg
  RAMP_BOOST_MAX_SPEED = 60.  # km/h
  # Past about 150 of STEER_TORQUE_EPS the EPS sets its own DRIVER_OVERRIDE flag with the driver's hands off, and
  # openpilot lets go like the stock LCC does: engaged frames with the flag set were 0-1% below 130, 9% at 130-160
  # and 50% above 160 (a test build ramping to 56 steps; 28% above 160 at 52 steps). In a tightening turn at 25 km/h
  # the boost drove it to -167..-218 three times, the EPS let go each time and the wheel sprang back 25-30 deg.
  # So the boost goes no deeper from RAMP_BOOST_EPS_TORQUE_HOLD and backs off from RAMP_BOOST_EPS_TORQUE_BACK. With
  # it, the EPS peaked at 136 through a 72 deg turn at 33-47 km/h and never flagged an override above 100.
  RAMP_BOOST_EPS_TORQUE_HOLD = 100
  RAMP_BOOST_EPS_TORQUE_BACK = 120

  # Longitudinal (alpha): ADAS_LKA.ACC_ACCEL_REQ, 0.05 m/s^2 per bit, raw 100 = 0. Must match opendbc/safety/modes/leapmotor.h.
  # Stock ACC never asked for less than -2.7 m/s^2 in about 5 h of engaged driving; the car follows the request
  # (-2.6 asked, -2.69 measured) and blends regen with light friction braking itself.
  ACCEL_MIN = -3.5  # m/s^2
  ACCEL_MAX = 2.0  # m/s^2
  # When the camera asks for this much braking or more, openpilot never asks for less: the camera's emergency braking
  # path is not yet known and may use this field. Stock ACC went below it on 0.02% of engaged frames.
  STOCK_BRAKE_PASSTHROUGH = -2.0  # m/s^2

  # Resume tap. After a stop behind a close lead (openpilot stopped 3.3-6.2 m behind it on 21 of 21 such stops, never
  # at 7.7 m or more) the camera holds the car, asks for -0.5 m/s^2 and waits for the accelerator. If openpilot pulls
  # away during that hold, the camera cancels ACC 3.2 s after the car moves; a stalk push does not release it. So when
  # openpilot wants to go during the hold, it shows the camera a short accelerator press (create_accel_tap).
  CAMERA_HOLD_ACCEL = -0.5  # m/s^2, the camera's request while it holds the car
  # the camera let go at once for 12% (raw 30), after 2 s for 5% (raw 13), never for 0.4-4%
  RESUME_TAP_PEDAL = 12.0  # %; must match LEAPMOTOR_TAP_MAX_PEDAL in opendbc/safety/modes/leapmotor.h
  RESUME_TAP_MAX_FRAMES = 50  # 0.5 s at 100 Hz: give up if the camera has not let go by then
  RESUME_TAP_RELEASED_FRAMES = 5  # keep pressing this long after the camera shows the override (ACC_STATE 1)
  # 1.5 s before another tap. openpilot's plan can flick to go for 0.1-0.4 s at a standstill; the camera then holds
  # again about 1 s after a tap that the car did not follow.
  RESUME_TAP_COOLDOWN_FRAMES = 150
  RESUME_TAP_MAX_SPEED = 0.5  # m/s; must match LEAPMOTOR_TAP_MAX_SPEED in opendbc/safety/modes/leapmotor.h
  RESUME_TAP_MIN_ACCEL = 0.1  # m/s^2, openpilot's request that counts as wanting to go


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


# Part number (F187), physical request = reply minus 8: EPS 0x735, brake 0x736, front camera 0x756, all confirmed by a
# read-only UDS probe on the car. No tester present first: the camera did not answer openpilot's query when it led with
# one, but answers F187 directly. At ignition, before READY, only the brake answers (the EPS stays silent until READY,
# the camera is slow), so the EPS and camera are non-essential; their part numbers are still checked when present.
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
  non_essential_ecus={
    Ecu.eps: [CAR.LEAPMOTOR_B10],
    Ecu.fwdCamera: [CAR.LEAPMOTOR_B10],
  },
  # part numbers such as 3401100-AG01, zero-padded to 19 bytes
  fw_version_regex=br"\d{7}-[A-Z]{2}\d{2}\x00{7}",
)

DBC = CAR.create_dbc_map()
