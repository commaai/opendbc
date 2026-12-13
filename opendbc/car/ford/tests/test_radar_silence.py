import gzip
import json
import os
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.lead import BIRTH_SPEED, DISENGAGED_BIRTH_SPEED, LOST_LEAD_ARMING_FRAMES, LOST_LEAD_FAST_FRAMES, \
                                  LOST_LEAD_FRAMES, LOW_SPEED, MAX_AZIMUTH, PARK_MAX_CLOSING, lead_holds, lead_request
from opendbc.car.ford.values import CAR, DBC, RADAR_ORIENT, TRON_RADAR_DBC, CarControllerParams, FordFlags, FordSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

CarControl = structs.CarControl
TRON = CAR.FORD_F_150_MK14_5
RADAR_BUS = 1
# a 2026 F-150's logs: the camera's 0x004, 0x10F and two latest 0x201 before each of 20 radar cycles
RADAR_CYCLES = os.path.join(os.path.dirname(__file__), 'tron_radar_cycles.json.gz')


def tron_params(alpha_long):
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x5A] = 8
  fingerprint[2][0x3d6] = 16
  return CarInterface.get_params(TRON, fingerprint, [], alpha_long, False, docs=False)


def slow_down(accel=-1.5):
  return CarControl(enabled=True, longActive=True, actuators=CarControl.Actuators(accel=accel)).as_reader()


def lead_in(sent):
  # the lead: slot 0 of 0x120, counted in 0x1A0
  frames = {msg.address: msg.dat for msg in sent if msg.src == RADAR_BUS}
  cp = CANParser(TRON_RADAR_DBC, [('MRR_Detection_001', float('nan')), ('MRR_Header_Detections', float('nan'))], RADAR_BUS)
  cp.update([(1, [(addr, frames[addr], RADAR_BUS) for addr in (0x120, 0x1A0)])])
  valid = cp.vl['MRR_Detection_001']['CAN_DET_VALID_LEVEL_01_01'] == 1
  assert valid == (cp.vl['MRR_Header_Detections']['CAN_NUMBER_OF_DET'] == 1)
  return valid


def detection(sent):
  # slot 0 of 0x120
  cp = CANParser(TRON_RADAR_DBC, [('MRR_Detection_001', float('nan'))], RADAR_BUS)
  cp.update([(1, [(msg.address, msg.dat, RADAR_BUS) for msg in sent if msg.address == 0x120])])
  return cp.vl['MRR_Detection_001']


class Truck:
  # a TRON F-150's frames each 10 ms step, read by the car interface
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.pt = CANPacker(DBC[TRON][Bus.pt])
    self.pair = CANPacker(TRON_RADAR_DBC)
    self.speed = 20.0
    self.set_speed = 25.0
    self.cruise = 5
    self.stop_mode = 0
    self.stop_res_dsply = 0
    self.stop_stat_dsply = 0
    self.gas = self.brake = self.pca_on = False
    self.adaptive = True
    self.iacc = False
    self.gap = 3
    self.rq_set_speed: float | None = None
    self.ford_accel = -5.0
    self.standstill = False
    self.radar_live = False
    self.menu = None  # a request in the truck's menu: (operation, feature, value)
    self.ipmb = None  # a 0x3EE readback from IPMA: (feature, value)
    self.metric = None
    self.clock_index = 1000
    self.step_count = 0
    self.read(self.car_frames())

  def car_frames(self):
    set_speed_raw = self.set_speed * (CV.MS_TO_KPH if self.metric else CV.MS_TO_MPH)
    return [CanData(*msg) for msg in (
      self.pt.make_can_msg('BrakeSysFeatures', 0, {'Veh_V_ActlBrk': self.speed * CV.MS_TO_KPH}),
      self.pt.make_can_msg('EngBrakeData', 0, {'Veh_V_DsplyCcSet': set_speed_raw, 'CcStat_D_Actl': self.cruise,
                                               'BpedDrvAppl_D_Actl': 2 if self.brake else 1, 'AccStopMde_D_Rq': self.stop_mode}),
      self.pt.make_can_msg('Cluster_Info1_FD1', 0, {'AccEnbl_B_RqDrv': 1}),
      self.pt.make_can_msg('EngVehicleSpThrottle', 0, {'ApedPos_Pc_ActlArb': 20.0 if self.gas else 0.0}),
      self.pt.make_can_msg('DesiredTorqBrk', 0, {'VehStop_D_Stat': 1 if self.standstill else 0}),
      *([self.pt.make_can_msg('EngVehicleSpThrottle2', 0, {'Veh_V_RqCcSet': self.rq_set_speed * CV.MS_TO_KPH})]
        if self.rq_set_speed is not None else []),
      *([self.pt.make_can_msg('Personality_Data_FD1', 0, {'MsgCntrDsplyOp_D_Rq': self.menu[0], 'MsgCntrFeatNoRq': self.menu[1],
                                                         'MsgCntrFeatConfigRq': self.menu[2], 'MsgCntrPersIndex_D_Rq': 3})]
        if self.menu else []),
      *([self.pt.make_can_msg('Personality_IPMB_Data', 2, {'FeatNoIpmbActl': self.ipmb[0], 'FeatConfigIpmbActl': self.ipmb[1]})]
        if self.ipmb else []),
      *([self.pt.make_can_msg('IPMA_Data2', 2, {'IsaVLimUnit_D_Rq': 1 if self.metric else 2})]
        if self.metric is not None else []),
      self.pt.make_can_msg('ACCDATA', 2, {'AccPrpl_A_Pred': self.ford_accel, 'AccPrpl_A_Rq': self.ford_accel}),
      self.pt.make_can_msg('ACCDATA_3', 2, {'FcwMemStat_B_Actl': int(self.pca_on), 'AccMemEnbl_B_RqDrv': int(self.adaptive),
                                            'IaccLamp_D_Rq': int(self.iacc), 'AccTGap_D_Dsply': self.gap,
                                            'AccStopRes_B_Dsply': self.stop_res_dsply, 'AccStopStat_D_Dsply': self.stop_stat_dsply}),
    )]

  def camera_pair(self):
    self.clock_index += 1
    return [CanData(*msg) for msg in (
      self.pair.make_can_msg('IPMA_Radar_Clock', RADAR_BUS, {'Clock_Index': self.clock_index, 'Clock_Time': 50_000 * self.clock_index}),
      self.pair.make_can_msg('IPMA_Radar_Motion', RADAR_BUS, {'Speed': 20.0}),
      self.pair.make_can_msg('IPMA_Radar_HostMotion', RADAR_BUS, {}),
      # the radar itself, when it didn't go silent
      *([self.pair.make_can_msg('MRR_Header_Detections', RADAR_BUS, {})] if self.radar_live else []),
    )]

  def read(self, frames):
    self.CS = self.CI.update([(int(self.step_count * DT_CTRL * 1e9), frames)])

  def step(self, CC, frames=None):
    # the camera's pair every 50 ms
    if frames is None:
      frames = self.car_frames() + (self.camera_pair() if self.step_count % 5 == 0 else [])
    self.read(frames)
    _, sent = self.CI.apply(CC, int(self.step_count * DT_CTRL * 1e9))
    self.step_count += 1
    return [CanData(*msg) for msg in sent]

  def run(self, CC, steps):
    return [self.step(CC) for _ in range(steps)]


class TestFordRadarSilence(unittest.TestCase):
  def test_toggle(self):
    for alpha_long in (False, True):
      CP = tron_params(alpha_long)
      self.assertEqual(alpha_long, CP.openpilotLongitudinalControl)
      self.assertEqual(alpha_long, bool(CP.flags & FordFlags.RADAR_SILENCE))
      self.assertEqual(alpha_long, bool(CP.safetyConfigs[-1].safetyParam & FordSafetyFlags.RADAR_SILENCE))
      # stop and go: openpilot's lead brings the truck to a stop and away again
      self.assertEqual(-1.0, CP.minEnableSpeed)
      self.assertTrue(CP.autoResumeSng)
    # held by cruise at a stop: openpilot waits for a resume press, but not with the radar silenced, where its lead
    # moving off releases the hold. While the radar still sends, stock cruise holds as usual
    for alpha_long, radar_live in ((False, False), (True, False), (True, True)):
      truck = Truck(tron_params(alpha_long))
      truck.stop_mode, truck.radar_live = 3, radar_live
      truck.read(truck.car_frames() + truck.camera_pair())
      self.assertEqual(not alpha_long or radar_live, truck.CS.cruiseState.standstill)
    # toggle off, nothing on the radar's pair
    truck = Truck(tron_params(False))
    self.assertFalse(any(msg.src == RADAR_BUS for sent in truck.run(slow_down(), 200) for msg in sent))

  def test_init(self):
    # the extended session, then the programming session, to the radar
    for CP, expected in ((tron_params(True), ['0210030000000000', '0210020000000000']), (tron_params(False), [])):
      sent = []

      def can_recv(wait_for_one=False, sent=sent):
        return [[CanData(0x76C, bytes.fromhex('065003003201f400'), RADAR_BUS)] if sent else []]
      CarInterface.init(CP, can_recv, sent.extend)
      self.assertEqual([CanData(0x764, bytes.fromhex(dat), RADAR_BUS) for dat in expected], sent)

  def test_lead_gates(self):
    truck = Truck(tron_params(True))
    self.assertTrue(all(lead_in(sent) for sent in truck.run(slow_down(), 100)[::5]))

    # kept for the drive: 1 m/s over the set speed cruise asks for about -0.3, while the gas is pressed openpilot's
    # longitudinal isn't active, and disengaged or braking it is parked
    gas = CarControl(enabled=True, actuators=CarControl.Actuators(accel=0.0)).as_reader()
    cases = {
      'no slowing needed': (slow_down(0.0), {'set_speed': 19.0}, True),
      'gas pressed': (gas, {'gas': True}, True),
      'not engaged': (CarControl(actuators=CarControl.Actuators(accel=-1.5)).as_reader(), {}, True),
      'cruise off': (slow_down(), {'cruise': 0}, True),
      'brake pressed': (slow_down(), {'brake': True}, True),
      'pre-collision assist on': (slow_down(), {'pca_on': True}, False),
      'adaptive off': (slow_down(), {'adaptive': False}, False),
      'no gap setting': (slow_down(), {'gap': 0}, False),
    }
    for name, (CC, state, sent) in cases.items():
      with self.subTest(case=name):
        truck = Truck(tron_params(True))
        for k, v in state.items():
          setattr(truck, k, v)
        self.assertEqual([sent] * 20, [lead_in(sent) for sent in truck.run(CC, 100)[::5]])

  def test_parked_while_disengaged(self):
    # disengaged, by the brake, cancel or with cruise off, the lead is kept and never closes; below BIRTH_SPEED
    # openpilot engages again only with a lead no farther than the following gap for it
    def cycles(steps):
      return [sent for sent in steps if any(msg.address == 0x120 for msg in sent)]

    def range_rates(steps):
      return [detection(sent)['CAN_DET_RANGE_RATE_01_01'] for sent in cycles(steps)]

    for name, state in (('brake', {'brake': True}), ('cruise standby', {'cruise': 3}), ('cruise off', {'cruise': 0})):
      with self.subTest(disengaged=name):
        # openpilot stops the truck from 10 m/s, its lead brought up to the following gap at rest
        truck = Truck(tron_params(True))
        truck.speed = 10.0
        while truck.speed > 0.0:
          truck.speed = max(truck.speed - 0.015, 0.0)
          truck.step(slow_down(-3.0))
        truck.run(slow_down(-2.0), 100)
        assert isinstance(truck.CI.CC, CarController)
        self.assertTrue(lead_holds(truck.CI.CC.lead, 0.0, truck.gap))
        for k, v in state.items():
          setattr(truck, k, v)
        steps = truck.run(CarControl().as_reader(), 300)
        self.assertTrue(all(lead_in(sent) for sent in cycles(steps)))
        self.assertTrue(all(rate >= 0.0 for rate in range_rates(steps)))
        # engaged again at rest: the lead is taken up, with no cancel
        truck.brake, truck.cruise = False, 3
        truck.run(CarControl().as_reader(), 5)
        self.assertFalse(truck.CS.carNotReady)
        truck.cruise = 5
        steps = truck.run(slow_down(-2.0), 300)
        self.assertTrue(all(lead_in(sent) for sent in cycles(steps)))
        self.assertFalse(any(msg.address == 0x083 for sent in steps for msg in sent))
        self.assertFalse(truck.CS.longitudinalLost)

    # parked at 20 m/s, then slowed by hand below LOW_SPEED: immediately re-birthed closer (0 ms silence),
    # and once stopped behind a far parked lead (below DISENGAGED_BIRTH_SPEED), openpilot doesn't engage at rest
    truck = Truck(tron_params(True))
    truck.cruise = 3
    steps = truck.run(CarControl().as_reader(), 300)
    self.assertTrue(all(lead_in(sent) for sent in cycles(steps)))
    self.assertTrue(all(rate >= 0.0 for rate in range_rates(steps)))
    truck.speed = 0.0
    truck.run(CarControl().as_reader(), 5)
    self.assertTrue(truck.CS.carNotReady)

    # parked far at 20 m/s and slowed by hand: below LOW_SPEED (while >= DISENGAGED_BIRTH_SPEED) the stale far lead is
    # immediately re-born closer while disengaged so engaging at 9 m/s already holds; at LOW_SPEED+ the far lead stays
    for speed, reborn in ((9.0, True), (LOW_SPEED + 0.5, False)):
      with self.subTest(engage_at=speed):
        truck = Truck(tron_params(True))
        truck.cruise = 3
        truck.run(CarControl().as_reader(), 1000)
        assert isinstance(truck.CI.CC, CarController)
        far_kept = truck.CI.CC.lead
        truck.speed = speed
        truck.run(CarControl().as_reader(), 60)
        kept = truck.CI.CC.lead
        assert far_kept is not None and kept is not None
        if reborn:
          self.assertLess(kept.range, far_kept.range - 5.0)
          self.assertTrue(lead_holds(kept, speed, truck.gap))
          # stays stable once re-born (no repeated rebirths)
          truck.run(CarControl().as_reader(), 60)
          assert truck.CI.CC.lead is not None
          self.assertGreater(truck.CI.CC.lead.age, kept.age + 0.5)
        else:
          truck.cruise = 5
          truck.run(slow_down(-1.5), 1)
          lead = truck.CI.CC.lead
          assert lead is not None
          self.assertLess(abs(lead.range - kept.range - kept.range_rate * DT_CTRL), 0.01)

    # closing faster than PARK_MAX_CLOSING when disengaged: dropped; born again parked at DISENGAGED_BIRTH_SPEED or faster only
    for speed, born in ((20.0, True), (DISENGAGED_BIRTH_SPEED - 0.1, False)):
      with self.subTest(speed=speed):
        truck = Truck(tron_params(True))
        truck.run(slow_down(-3.5), 300)
        self.assertLess(range_rates(truck.run(slow_down(-3.5), 5))[-1], -PARK_MAX_CLOSING)
        truck.speed, truck.brake = speed, True
        steps = truck.run(CarControl().as_reader(), 100)
        self.assertEqual(born, all(lead_in(sent) for sent in cycles(steps)[1:]))
        self.assertEqual(not born, truck.CS.carNotReady)

  def test_birth_speed(self):
    # below BIRTH_SPEED with no lead kept openpilot doesn't engage, and engaged with no lead it cancels cruise
    # at once
    for speed, born in ((BIRTH_SPEED - 0.1, False), (BIRTH_SPEED, True)):
      with self.subTest(speed=speed):
        truck = Truck(tron_params(True))
        truck.speed = speed
        truck.read(truck.car_frames())
        self.assertEqual(not born, truck.CS.carNotReady)
        steps = truck.run(slow_down(), 50)
        self.assertEqual(born, any(lead_in(sent) for sent in steps[::5]))
        self.assertEqual(not born, any(msg.address == 0x083 for msg in steps[0]))
    # a lead born at speed is kept down to a stop
    truck = Truck(tron_params(True))
    truck.run(slow_down(), 50)
    truck.speed = 0.0
    self.assertTrue(all(lead_in(sent) for sent in truck.run(slow_down(), 100)[::5]))
    self.assertFalse(truck.CS.longitudinalLost)

  def test_lost_lead_cancel(self):
    def cancels(steps):
      return [i for i, sent in enumerate(steps) if any(msg.address == 0x083 for msg in sent)]

    truck = Truck(tron_params(True))
    truck.run(slow_down(), LOST_LEAD_ARMING_FRAMES + 50)
    truck.ford_accel = 0.0
    steps, lost = [], []
    for i in range(200):
      steps.append(truck.step(slow_down()))
      if truck.CS.longitudinalLost:
        lost.append(i)
    # Cruise is canceled until it is off, with no lead, and openpilot alerts from the next step
    self.assertEqual(list(range(LOST_LEAD_FRAMES - 1, 200)), cancels(steps))
    self.assertEqual(list(range(LOST_LEAD_FRAMES, 200)), lost)
    self.assertFalse(any(lead_in(sent) for sent in steps[LOST_LEAD_FRAMES::5]))
    truck.cruise = 3
    self.assertEqual([], cancels(truck.run(slow_down(), 50)))
    self.assertFalse(truck.CS.longitudinalLost)
    # cruise accelerating while openpilot asks to slow cancels sooner
    truck = Truck(tron_params(True))
    truck.run(slow_down(), LOST_LEAD_ARMING_FRAMES + 50)
    truck.ford_accel = 1.0
    self.assertEqual(LOST_LEAD_FAST_FRAMES - 1, cancels(truck.run(slow_down(), 100))[0])

  def test_lead_azimuth(self):
    # in a bend the lead sits on the truck's own arc, inside the safety mode's azimuth bound
    for yaw_rate in (0.0, 0.03, -0.03, 0.2, -0.2):
      with self.subTest(yaw_rate=yaw_rate):
        truck = Truck(tron_params(True))
        yaw = CanData(*truck.pt.make_can_msg('Yaw_Data_FD1', 0, {'VehYaw_W_Actl': yaw_rate}))
        for _ in range(20):
          sent = truck.step(slow_down(), truck.car_frames() + truck.camera_pair() + [yaw])
        det = detection(sent)
        rng, azimuth = det['CAN_DET_RANGE_01_01'], det['CAN_DET_AZIMUTH_01_01']
        expected = min(max(0.5 * yaw_rate / 20.0 * rng, -MAX_AZIMUTH), MAX_AZIMUTH)
        self.assertAlmostEqual(expected, azimuth, delta=0.0005)
        # inside the Ford safety mode's raw azimuth bounds
        raw = int.from_bytes(next(msg.dat for msg in sent if msg.address == 0x120)[5:7], 'big') >> 2
        self.assertTrue(7673 <= raw <= 8715, raw)

  def test_tight_bend_lead_on_arc(self):
    # 4 m/s^2 lateral at 8 m/s: the lead sent stays on the arc, inside the clamp, and nearer than straight ahead
    sent_lead = {}
    for yaw_rate in (0.0, 0.5):
      truck = Truck(tron_params(True))
      truck.speed = 8.0
      yaw = CanData(*truck.pt.make_can_msg('Yaw_Data_FD1', 0, {'VehYaw_W_Actl': yaw_rate}))
      for _ in range(400):
        sent = truck.step(slow_down(), truck.car_frames() + truck.camera_pair() + [yaw])
      det = detection(sent)
      sent_lead[yaw_rate] = (det['CAN_DET_RANGE_01_01'], det['CAN_DET_AZIMUTH_01_01'], truck.CS.yawRate, truck.CS.vEgo)
    straight, bend = sent_lead[0.0], sent_lead[0.5]
    self.assertLess(bend[0], straight[0])
    self.assertLessEqual(abs(bend[1]), MAX_AZIMUTH + 0.0004)
    self.assertAlmostEqual(0.5 * bend[2] / bend[3] * bend[0], bend[1], delta=0.002)

  def test_ford_accel(self):
    truck = Truck(tron_params(True))

    def ford_accel(pred, rq, brk_tot=0.25, brk_decel=False):
      accdata = CanData(*truck.pt.make_can_msg('ACCDATA', 2, {'AccPrpl_A_Pred': pred, 'AccPrpl_A_Rq': rq, 'AccBrkTot_A_Rq': brk_tot,
                                                              'AccBrkDecel_B_Rq': int(brk_decel)}))
      truck.read([f for f in truck.car_frames() if f.address != 0x186] + [accdata])
      assert isinstance(truck.CI.CS, CarState)
      return truck.CI.CS.ford_accel

    # F-150: Pred equals Rq, and the lower of the two is taken when they differ
    self.assertAlmostEqual(0.6, ford_accel(0.6, 0.6))
    self.assertAlmostEqual(0.4, ford_accel(0.6, 0.4))
    # Maverick: Rq held at its inactive value while Pred is live; Pred, not the echo of aEgo
    for pred in (0.6, -0.5, -4.89):
      self.assertAlmostEqual(pred, ford_accel(pred, -4.985), places=2)
    # both inactive: the lower of Pred and the brake request, as before; braking: the brake request
    self.assertAlmostEqual(-5.0, ford_accel(-5.0, -5.0))
    self.assertAlmostEqual(-2.0, ford_accel(0.6, -4.985, brk_tot=-2.0, brk_decel=True), places=2)

  def test_platform_radar_orient(self):
    neg = {CAR.FORD_F_150_MK14, CAR.FORD_F_150_MK14_5, CAR.FORD_F_150_LIGHTNING_MK1,
           CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_RANGER_MK2}
    pos = {CAR.FORD_MAVERICK_MK1, CAR.FORD_EXPLORER_MK6, CAR.FORD_EXPEDITION_MK4}
    for car in CAR:
      expected = -1 if car in neg else (1 if car in pos else 0)
      self.assertEqual(expected, RADAR_ORIENT[car], car)

    az = {}
    base_cp = tron_params(True)
    for platform in (CAR.FORD_F_150_MK14_5, CAR.FORD_EXPEDITION_MK4, CAR.FORD_ESCAPE_MK4_5):
      cp = base_cp.as_reader().as_builder()
      cp.carFingerprint = platform
      truck = Truck(base_cp)
      truck.CI.CC = CarController(DBC[TRON], cp.as_reader())
      yaw = CanData(*truck.pt.make_can_msg('Yaw_Data_FD1', 0, {'VehYaw_W_Actl': 0.1}))
      for _ in range(5):
        sent = truck.step(slow_down(), truck.car_frames() + truck.camera_pair() + [yaw])
      az[platform] = detection(sent)['CAN_DET_AZIMUTH_01_01']
    self.assertGreater(az[CAR.FORD_F_150_MK14_5], 0.0)
    self.assertAlmostEqual(0.0, az[CAR.FORD_ESCAPE_MK4_5], delta=0.0005)
    self.assertAlmostEqual(-az[CAR.FORD_F_150_MK14_5], az[CAR.FORD_EXPEDITION_MK4], delta=0.001)

  def test_gap_setting(self):
    # each of the four gap settings has its own tables: openpilot engages at any, and the lead is placed by that gap's
    births = {}
    for gap in (1, 2, 3, 4):
      truck = Truck(tron_params(True))
      truck.gap = gap
      sent = truck.run(slow_down(0.0), 5)
      self.assertFalse(truck.CS.carNotReady)
      self.assertTrue(lead_in(sent[0]))
      births[gap] = detection(sent[0])['CAN_DET_RANGE_01_01']
      expected = lead_request(0.0, 20.0, truck.set_speed, None, gap)
      assert expected is not None
      self.assertAlmostEqual(expected.range, births[gap], delta=0.05)
    # the following gap grows with the setting
    self.assertTrue(all(births[gap] < births[gap + 1] for gap in (1, 2, 3)), births)

    # no gap setting shown (0) or one outside the four: openpilot doesn't engage, and cancels cruise if engaged
    for gap in (0, 5):
      truck = Truck(tron_params(True))
      truck.gap = gap
      truck.run(CarControl().as_reader(), 2)
      self.assertTrue(truck.CS.carNotReady)
    truck = Truck(tron_params(False))
    truck.gap = 0
    truck.run(CarControl().as_reader(), 2)
    self.assertFalse(truck.CS.carNotReady)

    truck = Truck(tron_params(True))
    truck.run(slow_down(), 50)
    truck.gap = 0
    steps = truck.run(slow_down(), 50)
    self.assertTrue(truck.CS.longitudinalLost)
    self.assertTrue(all(any(msg.address == 0x083 for msg in sent) for sent in steps[1:]))
    self.assertFalse(any(lead_in(sent) for sent in steps[::5]))

    # changed while engaged: the lead goes on, now at the new gap's tables, with no cancel
    truck = Truck(tron_params(True))
    truck.run(slow_down(), 50)
    truck.gap = 1
    steps = truck.run(slow_down(), 50)
    self.assertFalse(truck.CS.longitudinalLost)
    self.assertTrue(all(lead_in(sent) for sent in steps[::5]))

  def test_standstill_hold_resume(self):
    # once the 30 s auto-resume hold expires (AccStopRes_B_Dsply=1 or AccStopStat_D_Dsply=3) while openpilot asks to
    # pull away, pulse 0x083 resume while moving the lead off; silent while braking or before hold expiry
    for res_dsply, stat_dsply, accel, should_resume in (
      (0, 0, 0.5, False),
      (1, 0, 0.0, False),
      (1, 0, 0.5, True),
      (0, 3, 0.5, True),
    ):
      with self.subTest(res=res_dsply, stat=stat_dsply, accel=accel):
        truck = Truck(tron_params(True))
        truck.run(slow_down(-1.0), 20)
        truck.speed = 0.0
        truck.stop_mode = 3
        truck.stop_res_dsply = res_dsply
        truck.stop_stat_dsply = stat_dsply
        steps = truck.run(slow_down(accel), 20)
        resumes = [msg for sent in steps for msg in sent if msg.address == 0x083 and (msg.dat[3] & 0x02)]
        self.assertEqual(should_resume, bool(resumes))

  def test_acc_set_speed_from_0x202(self):
    # camera ACC set-speed controller follows Veh_V_RqCcSet (0x202), not cluster Veh_V_DsplyCcSet (0x165)
    truck = Truck(tron_params(True))
    truck.set_speed = 20.4  # display set speed (0x165)
    truck.rq_set_speed = 20.0  # actual requested set speed (0x202), ~0.4 m/s below display
    truck.run(slow_down(0.0), 5)
    assert isinstance(truck.CI.CS, CarState)
    self.assertAlmostEqual(truck.CS.cruiseState.speed, 20.4, delta=0.25)
    self.assertAlmostEqual(truck.CI.CS.acc_set_speed, 20.0, delta=0.1)

    # TRON 0x202 uses SecOC bytes 8-15 rather than legacy DBC counter/checksum: >5 frames with constant
    # VehVActlEng_No_Cnt=0 and bad VehVActlEng_No_Cs must keep counter_fail=0 and keep updating acc_set_speed
    pt_parser = truck.CI.can_parsers[Bus.pt]
    for i in range(10):
      rq_kph = (18.0 + 0.2 * i) * CV.MS_TO_KPH
      addr, dat, bus = truck.pt.make_can_msg('EngVehicleSpThrottle2', 0, {'Veh_V_RqCcSet': rq_kph})
      raw = bytearray(dat)
      raw[1] ^= 0xFF
      raw[2] &= 0x87
      truck.read([CanData(addr, bytes(raw), bus)])
    self.assertEqual(0, pt_parser.message_states[0x202].counter_fail)
    self.assertAlmostEqual(truck.CI.CS.acc_set_speed, 19.8, delta=0.15)

  def test_pre_collision_assist_on(self):
    # openpilot doesn't engage with Pre-Collision Assist on
    truck = Truck(tron_params(True))
    truck.run(CarControl().as_reader(), 2)
    self.assertFalse(truck.CS.carNotReady)
    truck.pca_on = True
    truck.run(CarControl().as_reader(), 2)
    self.assertTrue(truck.CS.carNotReady)
    self.assertFalse(truck.CS.longitudinalLost)

    # switched on while engaged: cruise is canceled until it is off, and openpilot alerts
    truck = Truck(tron_params(True))
    truck.run(slow_down(), 50)
    truck.pca_on = True
    steps = truck.run(slow_down(), 50)
    self.assertTrue(truck.CS.longitudinalLost)
    self.assertTrue(all(any(msg.address == 0x083 for msg in sent) for sent in steps[1:]))
    self.assertFalse(any(lead_in(sent) for sent in steps[::5]))
    truck.cruise = 3
    truck.run(slow_down(), 2)
    self.assertFalse(truck.CS.longitudinalLost)

  def test_radar_live(self):
    # the radar still sending after the session request: no stand-in, openpilot steers with stock cruise and
    # Pre-Collision Assist on, and at a standstill with cruise off the radar is silenced as at start
    def radar_sends(steps):
      return [(i, msg.dat.hex()) for i, sent in enumerate(steps) for msg in sent if msg.src == RADAR_BUS and msg.address != 0x764]

    def session_requests(steps):
      return [(i, msg.dat.hex()) for i, sent in enumerate(steps) for msg in sent if msg.address == 0x764 and msg.dat[1] == 0x10]

    truck = Truck(tron_params(True))
    truck.radar_live = truck.pca_on = True
    steps = truck.run(slow_down(), 300)
    self.assertEqual([], radar_sends(steps))
    self.assertFalse(truck.CS.carNotReady)
    self.assertFalse(truck.CS.longitudinalLost)
    self.assertFalse(any(msg.address == 0x083 for sent in steps for msg in sent))
    # tester present goes on
    self.assertEqual([0, 100, 200], [i for i, sent in enumerate(steps) for msg in sent if msg.address == 0x764])

    # standing with cruise on, or moving with it off: no session request
    for standstill, cruise in ((True, 5), (False, 3)):
      truck.standstill, truck.cruise = standstill, cruise
      self.assertEqual([], session_requests(truck.run(slow_down(), 200)))

    # standing with cruise off: the extended session, then the programming session 100 ms later, once a second
    truck.standstill, truck.cruise = True, 3
    steps = truck.run(CarControl().as_reader(), 200)
    first = session_requests(steps)[0][0]
    self.assertEqual([(first, '0210030000000000'), (first + 10, '0210020000000000'),
                      (first + 100, '0210030000000000'), (first + 110, '0210020000000000')], session_requests(steps)[:4])
    self.assertEqual([], radar_sends(steps))

    # no request for automatic emergency braking off while the radar still sent: stock braking stayed as set
    self.assertFalse(any(msg.address == 0x3E0 for sent in steps for msg in sent))
    # silent: the stand-in from 250 ms after the radar's last frame; Pre-Collision Assist on blocks engaging until
    # openpilot has asked automatic emergency braking off, 10 s on
    truck.radar_live = False
    steps = truck.run(CarControl().as_reader(), 40)
    self.assertTrue(all(i < 25 for i, _ in session_requests(steps)))
    stand_in = [i for i, sent in enumerate(steps) if any(msg.src == RADAR_BUS and msg.address != 0x764 for msg in sent)]
    self.assertTrue(stand_in and 20 <= stand_in[0] <= 25, stand_in)
    self.assertEqual(35, len([msg for msg in steps[stand_in[0]] if msg.src == RADAR_BUS]))
    self.assertTrue(truck.CS.carNotReady)
    steps = truck.run(CarControl().as_reader(), 1000)
    # the first request 5 s after the radar went quiet, which was 20 to 25 steps before these
    first_request = next(i for i, sent in enumerate(steps) for msg in sent if msg.address == 0x3E0)
    self.assertTrue(450 <= first_request <= 480, first_request)
    self.assertFalse(truck.CS.carNotReady)

  def test_radar_live_cancels_nothing(self):
    # a lost-lead cancel under way stops when the radar sends again: stock cruise as usual
    truck = Truck(tron_params(True))
    truck.run(slow_down(), LOST_LEAD_ARMING_FRAMES + 50)
    truck.ford_accel = 0.0
    truck.run(slow_down(), LOST_LEAD_FRAMES + 10)
    self.assertTrue(truck.CS.longitudinalLost)
    truck.radar_live = True
    steps = truck.run(slow_down(), 50)
    self.assertFalse(truck.CS.longitudinalLost)
    self.assertFalse(any(msg.address == 0x083 for sent in steps[5:] for msg in sent))

  def test_aeb_off(self):
    # automatic emergency braking asked off, as the truck's menu asks it, once a second from 5 to 30 s, on the
    # camera's bus, with the driver profile of the gateway's own frames
    def requests(steps):
      return [(i, msg.src, msg.dat.hex()) for i, sent in enumerate(steps) for msg in sent if msg.address == 0x3E0]

    truck = Truck(tron_params(True))
    truck.menu = (0, 0, 0)
    truck.pca_on = True
    steps = truck.run(CarControl().as_reader(), 3200)
    self.assertEqual([(i, 2, '0840000068000000') for i in range(499, 3000, 100)], requests(steps))
    # Pre-Collision Assist on blocks engaging only until 10 s
    self.assertFalse(truck.CS.carNotReady)
    truck = Truck(tron_params(True))
    truck.pca_on = True
    truck.run(CarControl().as_reader(), 998)
    self.assertTrue(truck.CS.carNotReady)
    # and then the lead goes with Pre-Collision Assist on
    truck.run(CarControl().as_reader(), 2)
    self.assertTrue(all(lead_in(sent) for sent in truck.run(slow_down(), 20)[::5]))
    # early confirmation via 0x3EE (Personality_IPMB_Data): ignored before 0x3E0 0x840=0 is sent, then marks ready
    # and stops redundant 0x3E0 retries once IPMA echoes 0x840=0
    truck = Truck(tron_params(True))
    assert isinstance(truck.CI.CS, CarState)
    truck.pca_on = True
    truck.ipmb = (0x840, 0)
    truck.run(CarControl().as_reader(), 495)
    self.assertTrue(truck.CS.carNotReady)
    self.assertFalse(truck.CI.CS.aeb_off)
    steps = truck.run(CarControl().as_reader(), 200)
    self.assertEqual(1, len(requests(steps)))
    self.assertTrue(truck.CI.CS.aeb_off)
    self.assertFalse(truck.CS.carNotReady)
    # explicit 0x3EE nonzero after requests started blocks the 10 s fallback timer (no fail-open with live AEB)
    truck = Truck(tron_params(True))
    assert isinstance(truck.CI.CS, CarState)
    truck.pca_on = True
    truck.ipmb = (0x840, 1)
    truck.run(CarControl().as_reader(), 1050)
    self.assertTrue(truck.CI.CS.aeb_ipmb_seen)
    self.assertFalse(truck.CI.CS.aeb_off)
    self.assertTrue(truck.CS.carNotReady)
    truck.ipmb = (0x840, 0)
    truck.run(CarControl().as_reader(), 2)
    self.assertTrue(truck.CI.CS.aeb_off)
    self.assertFalse(truck.CS.carNotReady)
    # driver switches AEB on before 5 s and off after 10 s: stays carNotReady until a 0x3E0 0x840=0 is actually sent
    truck = Truck(tron_params(True))
    truck.pca_on = True
    truck.menu = (2, 0x840, 1)
    truck.run(CarControl().as_reader(), 1020)
    self.assertTrue(truck.CS.carNotReady)
    truck.menu = (2, 0x840, 0)
    truck.run(CarControl().as_reader(), 5)
    self.assertTrue(truck.CS.carNotReady)  # no 0x3E0 sent yet, so safety.ford_aeb_off is still false
    truck.menu = (0, 0, 0)
    steps = truck.run(CarControl().as_reader(), 110)
    self.assertEqual(1, len(requests(steps)))
    self.assertFalse(truck.CS.carNotReady)
    # toggle off: no request
    self.assertEqual([], requests(Truck(tron_params(False)).run(CarControl().as_reader(), 1000)))

  def test_aeb_on_by_driver(self):
    # the driver switches automatic emergency braking on in the menu: no more requests, and with Pre-Collision Assist on
    # openpilot doesn't engage, and cancels cruise if engaged
    truck = Truck(tron_params(True))
    truck.pca_on = True
    truck.run(CarControl().as_reader(), 1000)
    truck.run(slow_down(), 100)
    self.assertFalse(truck.CS.carNotReady)
    truck.menu = (2, 0x840, 1)
    steps = truck.run(slow_down(), 50)
    truck.menu = (0, 0, 0)
    steps += truck.run(slow_down(), 2000)
    self.assertFalse(any(msg.address == 0x3E0 and msg.dat[:2] == b'\x08\x40' for sent in steps for msg in sent))
    self.assertTrue(any(msg.address == 0x3E0 and msg.dat[:4] == b'\x08\x1f\x00\x00' for sent in steps for msg in sent))
    self.assertTrue(truck.CS.carNotReady)
    self.assertTrue(truck.CS.longitudinalLost)
    self.assertFalse(any(lead_in(sent) for sent in steps[5::5]))
    # off again in the menu: openpilot may drive again
    truck.menu = (2, 0x840, 0)
    truck.cruise = 3
    truck.run(CarControl().as_reader(), 5)
    self.assertFalse(truck.CS.carNotReady)
    # with Pre-Collision Assist off it never mattered
    truck = Truck(tron_params(True))
    truck.menu = (2, 0x840, 1)
    truck.run(CarControl().as_reader(), 5)
    self.assertFalse(truck.CS.carNotReady)

  def test_acc_mode_cancel_and_restore(self):
    # cancel via 0x3E0 works for both stock longitudinal and radar silence, defaulting to profile 0 before any 0x3E0 is seen
    cancel_cc = CarControl(cruiseControl=CarControl.CruiseControl(cancel=True)).as_reader()
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long, pers="default"):
        truck = Truck(tron_params(alpha_long))
        steps = truck.run(cancel_cc, 10)
        off_msgs = [(msg.src, msg.dat.hex()) for sent in steps for msg in sent if msg.address == 0x3E0]
        self.assertTrue(off_msgs)
        self.assertTrue(all(m == (2, '081f000008000000') for m in off_msgs))
        truck.cruise = 3
        steps = truck.run(CarControl().as_reader(), 50)
        on_msgs = [(msg.src, msg.dat.hex()) for sent in steps for msg in sent if msg.address == 0x3E0]
        self.assertEqual([(2, '081f000108000000')] * 4, on_msgs)

    # once 0x3E0 is seen on bus 0, cancel echoes its profile index, then restores 1 (adaptive) or 2 (IACC) once cruise drops
    for iacc, expected_hex in ((False, '081f000168000000'), (True, '081f000268000000')):
      with self.subTest(iacc=iacc):
        truck = Truck(tron_params(True))
        truck.iacc = iacc
        truck.menu = (0, 0, 0)
        steps = truck.run(cancel_cc, 10)
        off_msgs = [(msg.src, msg.dat.hex()) for sent in steps for msg in sent if msg.address == 0x3E0]
        self.assertTrue(off_msgs)
        self.assertTrue(all(m == (2, '081f000068000000') for m in off_msgs))

        truck.cruise = 3
        steps = truck.run(CarControl().as_reader(), 50)
        on_msgs = [(msg.src, msg.dat.hex()) for sent in steps for msg in sent if msg.address == 0x3E0]
        self.assertEqual([(2, expected_hex)] * 4, on_msgs)

    # stale cancel latch expires if cruise stays engaged > 1.0 s without canceling
    truck = Truck(tron_params(True))
    truck.menu = (0, 0, 0)
    truck.run(cancel_cc, 1)
    truck.run(CarControl().as_reader(), 110)
    truck.cruise = 3
    steps = truck.run(CarControl().as_reader(), 30)
    self.assertFalse(any(msg.address == 0x3E0 for sent in steps for msg in sent))

    # never sends two 0x3E0 frames on the same 10 ms tick when AEB-off and ACC cancel coincide
    truck = Truck(tron_params(True))
    truck.run(CarControl().as_reader(), 350)  # advance to AEB_OFF_START
    steps = truck.run(cancel_cc, 60)
    self.assertTrue(all(sum(msg.address == 0x3E0 for msg in sent) <= 1 for sent in steps))

  def test_metric_and_non_adaptive(self):
    for metric in (False, True):
      with self.subTest(metric=metric):
        truck = Truck(tron_params(True))
        truck.metric = metric
        truck.run(CarControl().as_reader(), 2)
        self.assertAlmostEqual(25.0, truck.CS.cruiseState.speed, delta=0.5)

    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        truck = Truck(tron_params(alpha_long))
        truck.adaptive = True
        truck.run(CarControl().as_reader(), 2)
        self.assertFalse(truck.CS.cruiseState.nonAdaptive)
        truck.adaptive = False
        truck.run(CarControl().as_reader(), 2)
        self.assertTrue(truck.CS.cruiseState.nonAdaptive)

  def test_v_cruise_ramp_on_engage_above_set_speed(self):
    truck = Truck(tron_params(True))
    truck.speed = 13.0
    truck.set_speed = 8.9
    truck.gap = 2
    truck.cruise = 3
    truck.run(CarControl().as_reader(), 100)
    truck.cruise = 5
    truck.run(slow_down(-0.49), 50)
    assert isinstance(truck.CI.CC, CarController)
    assert truck.CI.CC.lead is not None
    self.assertLess(truck.CI.CC.lead.range_rate, 0.0)

    # engaging via SET at 13.4 m/s after highway standby at 31.3 m/s does not latch 31.3 m/s: lead stays parked
    truck = Truck(tron_params(True))
    truck.speed = 13.4
    truck.set_speed = 31.3
    truck.cruise = 3
    truck.run(CarControl().as_reader(), 100)
    truck.set_speed = 13.4
    truck.cruise = 5
    truck.run(slow_down(0.0), 200)
    assert isinstance(truck.CI.CC, CarController)
    assert truck.CI.CC.lead is not None
    self.assertGreaterEqual(truck.CI.CC.lead.range_rate, 0.0)


class TestFordRadarSilenceSafety(unittest.TestCase):
  # the car code's output for a 2026 F-150's logged camera frames, through the Ford safety mode
  @classmethod
  def setUpClass(cls):
    with gzip.open(RADAR_CYCLES, 'rt') as f:
      logged = json.load(f)
    cls.cycles = logged['cycles']
    cls.CP = tron_params(True)
    cls.safety = libsafety_py.libsafety

  def drive(self, accel, events=None, controls=None, standstill=False):
    cfg = self.CP.safetyConfigs[-1]
    self.assertEqual(0, self.safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam))
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.safety.set_cruise_engaged_prev(True)
    truck = Truck(self.CP)
    truck.standstill = standstill
    CC = slow_down(accel)
    for n, cycle in enumerate(self.cycles):
      pair = [CanData(0x004, bytes.fromhex(cycle['0x004']), RADAR_BUS), CanData(0x10F, bytes.fromhex(cycle['0x10F']), RADAR_BUS),
              *(CanData(0x201, bytes.fromhex(dat), RADAR_BUS) for dat in cycle['0x201'])]
      for i in range(5):
        step = n * 5 + i
        for k, v in (events or {}).get(step, {}).items():
          setattr(truck, k, v)
        CC = (controls or {}).get(step, CC)
        frames = truck.car_frames() + (pair if i == 0 else [])
        if truck.radar_live and i == 0:
          frames.append(CanData(*truck.pair.make_can_msg('MRR_Header_Detections', RADAR_BUS, {})))
        self.safety.set_timer(step * 10_000)
        # the safety mode sees each frame first, but the speed, whose counter and checksum aren't kept here
        for addr, dat, bus in frames:
          if addr != 0x415:
            msg = libsafety_py.make_CANPacket(addr, bus, dat)
            msg[0].fd = 1 if len(dat) > 8 or bus == RADAR_BUS else 0
            self.assertTrue(self.safety.safety_rx_hook(msg), hex(addr))
            self.safety.safety_fwd_hook(bus, addr)
        sent = truck.step(CC, frames)
        for msg in sent:
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat)), (step, hex(msg.address)))
        if i == 0:
          yield step, lead_in(sent) if any(msg.address == 0x120 for msg in sent) else None

  def test_accepted(self):
    # gently, and at openpilot's hardest command
    for accel in (-0.5, CarControllerParams.ACCEL_MIN):
      with self.subTest(accel=accel):
        self.assertTrue(all(lead for _, lead in self.drive(accel)))

  def test_pedal_mid_cycle(self):
    # pressed two steps into a cycle, released two steps into another: the lead goes on, nothing refused
    gas = CarControl(enabled=True, actuators=CarControl.Actuators(accel=0.0)).as_reader()
    leads = list(self.drive(-1.5, {17: {'gas': True}, 37: {'gas': False}}, {17: gas, 37: slow_down(-1.5)}))
    self.assertEqual([(step, True) for step in range(0, 100, 5)], leads)

  def test_disengage_and_engage_again(self):
    # the lead slowing the truck, then the brake: the panda ends controls, and the car code's lead, parked, goes on
    # through it; cruise on again: engaged with the same lead
    disengaged = CarControl(actuators=CarControl.Actuators(accel=-1.5)).as_reader()
    leads = list(self.drive(-2.0, {30: {'brake': True, 'cruise': 3}, 50: {'brake': False}, 70: {'cruise': 5}},
                            {30: disengaged, 70: slow_down(-2.0)}))
    self.assertEqual([(step, True) for step in range(0, 100, 5)], leads)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_radar_live(self):
    # the radar still sending at first, then silenced at a standstill: the safety mode takes everything the car code
    # sends, the session requests included, and the stand-in once the radar has been quiet for 200 ms
    self.safety.set_cruise_engaged_prev(False)
    leads = list(self.drive(-1.5, {0: {'radar_live': True, 'cruise': 3}, 50: {'radar_live': False, 'cruise': 5}}, standstill=True))
    self.assertFalse(self.safety.get_relay_malfunction())
    # the radar's last frame at step 45, the stand-in and its lead from step 70
    self.assertEqual([(step, step >= 70 or None) for step in range(0, 100, 5)], leads)

  def test_acc_cancel_and_restore_safety(self):
    # cancel via 0x3E0 (0x81F=0) while engaged, then restore (0x81F=1) after cruise drops: every frame passes safety
    cancel_cc = CarControl(cruiseControl=CarControl.CruiseControl(cancel=True)).as_reader()
    disengaged = CarControl().as_reader()
    leads = list(self.drive(-1.5, {0: {'menu': (0, 0, 0)}, 25: {'cruise': 3}}, {10: cancel_cc, 25: disengaged}))
    self.assertEqual(20, len(leads))


if __name__ == '__main__':
  unittest.main()
