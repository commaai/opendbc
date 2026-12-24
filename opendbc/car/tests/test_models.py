#!/usr/bin/env python3

import hashlib
import json
import os
import random
import sys
import unittest
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from urllib.parse import quote, urlparse
from urllib.request import urlopen

from opendbc.can.dbc import Signal, SignalType
from opendbc.can.packer import set_value
from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import FRAME_FINGERPRINT, interfaces
from opendbc.car.fingerprints import MIGRATION
from opendbc.car.honda.values import HondaFlags
from opendbc.car.interfaces import get_interface_attr
from opendbc.car.logreader import LogReader
from opendbc.car.structs import car
from opendbc.car.tests.routes import CarTestRoute, non_tested_cars, routes
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.car.values import PLATFORMS, Platform
from opendbc.car.volkswagen.values import VolkswagenFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.testing import FUZZ_SEED, fuzzy_test


SafetyModel = car.CarParams.SafetyModel
SteerControlType = structs.CarParams.SteerControlType

# panda safety stores angle_meas in brand-specific CAN units (angle_deg_to_can in opendbc/safety/modes/*.h).
ANGLE_DEG_TO_CAN = {
  "tesla": -10,
  "toyota": 17.452007,
  "nissan": 100,
  "psa": 10,
}
CAR_CONTROLLER_PARAMS = get_interface_attr("CarControllerParams")

NUM_JOBS = int(os.environ.get("NUM_JOBS", "1"))
JOB_ID = int(os.environ.get("JOB_ID", "0"))
RELAY_TRANSITION_TIMEOUT_US = 10_000_000
SEGMENT_POST_INIT_FRAMES = 600
SEGMENT_NO_SAFETY_MODE_FRAMES = 1500
FUZZ_SPARSE_TICKS = 60
FUZZ_RANDOM_TICKS = 60
DOWNLOAD_CACHE_ROOT = Path(os.environ.get("COMMA_CACHE", "/tmp/comma_download_cache"))
OPENPILOT_CI_URL = "https://commadataci.blob.core.windows.net/openpilotci"
COMMA_API_URL = "https://api.commadotai.com"


@dataclass
class FuzzMsg:
  addr: int
  car_bus: int
  safety_bus: int
  size: int
  rx_check: Any = None
  counter_sigs: list[Signal] = field(default_factory=list)
  checksum_sigs: list[Signal] = field(default_factory=list)
  data_sigs: list[Signal] = field(default_factory=list)
  boundary_vals: dict[str, list[int]] = field(default_factory=dict)
  qf_valid: dict[str, list[int]] = field(default_factory=dict)
  real_vals: dict[str, int] = field(default_factory=dict)
  baseline: bytearray = field(default_factory=bytearray)
  counter: int = 0

  def stamp(self, dat: bytearray) -> bytes:
    if self.counter_sigs:
      rx = self.rx_check
      max_c = int(rx.max_counter) if rx and not rx.ignore_counter and rx.max_counter else self.counter_sigs[0].max_counter
      self.counter = (self.counter + 1) % (max_c + 1)
      for sig in self.counter_sigs:
        set_value(dat, sig, self.counter >> sig.counter_shift)
    for sig in self.checksum_sigs:
      assert sig.calc_checksum is not None
      set_value(dat, sig, sig.calc_checksum(self.addr, sig, dat))
    return bytes(dat)


def _sig_neutral(sig: Signal) -> int:
  raw = round(-sig.offset / sig.factor) if sig.offset and sig.factor else 0
  return raw if 0 <= raw < (1 << sig.size) else 0


def _sig_boundaries(sig: Signal, enums: list[int], qf_valid: list[int] | None) -> list[int]:
  if qf_valid is not None:
    return list(qf_valid)
  max_raw = (1 << sig.size) - 1
  if sig.size <= 4:
    return list(range(max_raw + 1))
  half, zero = 1 << (sig.size - 1), _sig_neutral(sig)
  vals = [0, 1, 2, 3, 4, 7, 8, 9, 10, 11, 12, 13, 15, 16, half - 1, half, half + 1, max_raw - 1, max_raw,
          zero - 2, zero - 1, zero, zero + 1, zero + 2, *enums]
  for bit in range(sig.size):
    vals.extend((1 << bit, (1 << bit) - 1))
  return list(dict.fromkeys(v for v in vals if 0 <= v <= max_raw))


def get_test_cases() -> list[tuple[str, CarTestRoute | None]]:
  routes_by_car = defaultdict(set)
  for route in routes:
    routes_by_car[str(route.car_model)].add(route)

  test_cases = []
  for i, platform in enumerate(sorted(PLATFORMS)):
    if i % NUM_JOBS == JOB_ID:
      test_cases.extend(sorted((platform, route) for route in routes_by_car.get(platform, (None,))))
  return test_cases


def get_cached_segment(route: str, segment: int) -> Path:
  for filename in ("rlog.zst", "rlog.bz2"):
    url = f"{OPENPILOT_CI_URL}/{route.replace('|', '/')}/{segment}/{filename}"
    try:
      return get_cached_url(url)
    except OSError:
      pass

  canonical_route = route.replace("/", "|")
  with urlopen(f"{COMMA_API_URL}/v1/route/{quote(canonical_route, safe='')}/files") as response:
    route_files = json.load(response)
  for url in route_files["logs"]:
    path = Path(urlparse(url).path)
    if path.parent.name == str(segment) and path.name.startswith("rlog."):
      return get_cached_url(url)

  raise FileNotFoundError(f"no log found for {route}/{segment}")


def get_cached_url(url: str) -> Path:
  # the API signs its URLs again on each request
  base = url.split('?', 1)[0]
  cache_path = DOWNLOAD_CACHE_ROOT / f"{hashlib.sha256(base.encode()).hexdigest()}{Path(base).suffix}"
  if not cache_path.exists():
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = cache_path.with_suffix(f".{os.getpid()}.tmp")
    with urlopen(url) as response, open(tmp_path, "wb") as output:
      output.write(response.read())
    tmp_path.replace(cache_path)
  return cache_path


def normalize_can_buses(can: tuple[int, list[CanData]], raw_can_keys: set[tuple[int, int]]) -> tuple[int, list[CanData]]:
  timestamp, messages = can
  return timestamp, [
    CanData(msg.address, msg.dat, msg.src % 128) for msg in messages
    if msg.src < 128 or (msg.address, msg.src % 128) not in raw_can_keys
  ]


class TestCarModelBase(unittest.TestCase):
  platform: Platform | None = None
  test_route: CarTestRoute | None = None

  can_msgs: list[tuple[int, list[CanData]]]
  fingerprint: dict[int, dict[int, int]]
  elm_frame: int | None
  car_safety_mode_frame: int | None

  @classmethod
  def get_testing_data_from_logreader(cls, lr):
    car_fw = []
    can_msgs = []
    total_can_msgs = 0
    cls.elm_frame = None
    cls.car_safety_mode_frame = None
    cls.fingerprint = gen_empty_fingerprint()
    alpha_long = False

    for msg in lr:
      which = msg.which()
      if which == "can":
        target_frames = (max(cls.elm_frame, cls.car_safety_mode_frame) + SEGMENT_POST_INIT_FRAMES
                         if cls.elm_frame is not None and cls.car_safety_mode_frame is not None
                         else SEGMENT_NO_SAFETY_MODE_FRAMES)
        if total_can_msgs < target_frames:
          can_msgs.append((msg.logMonoTime, [CanData(can.address, can.dat, can.src) for can in msg.can]))
          if len(can_msgs) <= FRAME_FINGERPRINT:
            for can in msg.can:
              if can.src < 64:
                cls.fingerprint[can.src][can.address] = len(can.dat)
        total_can_msgs += 1

      elif which == "carParams":
        car_fw = msg.carParams.carFw
        alpha_long |= msg.carParams.openpilotLongitudinalControl
        if cls.platform is None:
          live_fingerprint = msg.carParams.carFingerprint
          cls.platform = MIGRATION.get(live_fingerprint, live_fingerprint)

      # Log which CAN frame panda safety left ELM327, for CAN validity checks.
      elif which in ("pandaStates", "pandaStateDEPRECATED"):
        states = msg.pandaStates if which == "pandaStates" else (msg.pandaStateDEPRECATED,)
        for panda_state in states:
          if cls.elm_frame is None and panda_state.safetyModel != SafetyModel.elm327:
            cls.elm_frame = total_can_msgs
          if cls.car_safety_mode_frame is None and panda_state.safetyModel not in (SafetyModel.elm327, SafetyModel.noOutput):
            cls.car_safety_mode_frame = total_can_msgs

    assert total_can_msgs > int(50 / DT_CTRL), "no CAN data found"
    return car_fw, can_msgs, alpha_long

  @classmethod
  def get_testing_data(cls, test_route: CarTestRoute):
    test_segments = (2, 1, 0) if test_route.segment is None else (test_route.segment,)
    for segment in test_segments:
      try:
        log_path = get_cached_segment(test_route.route, segment)
        return cls.get_testing_data_from_logreader(LogReader(str(log_path), only_union_types=True, sort_by_time=True))
      except (OSError, AssertionError):
        pass

    raise Exception(f"Route: {test_route.route!r} with segments: {test_segments} not found or no CAN messages found")

  @classmethod
  def setUpClass(cls):
    if cls.__name__.endswith("Base"):
      raise unittest.SkipTest

    if cls.test_route is None:
      if cls.platform in non_tested_cars:
        raise unittest.SkipTest(f"missing route for {cls.platform}")
      raise Exception(f"missing test route for {cls.platform}")

    car_fw, cls.can_msgs, alpha_long = cls.get_testing_data(cls.test_route)
    cls.raw_can_keys = {(msg.address, msg.src) for _, messages in cls.can_msgs for msg in messages if msg.src < 128}
    cls.CarInterface = interfaces[cls.platform]
    cls.CP = cls.CarInterface.get_params(cls.platform, cls.fingerprint, car_fw, alpha_long, False, docs=False)
    assert cls.CP
    assert cls.CP.carFingerprint == cls.platform

  @classmethod
  def tearDownClass(cls):
    del cls.can_msgs

  def setUp(self):
    self.CI = self.CarInterface(self.CP.copy())
    assert self.CI

    self.safety = libsafety_py.libsafety
    cfg = self.CP.safetyConfigs[-1]
    set_status = self.safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam)
    self.assertEqual(0, set_status, f"failed to set safetyModel {cfg}")
    self.safety.init_tests()

  def _discover_fuzz_messages(self) -> list[FuzzMsg]:
    self.CI.update([])  # prime lazy VLDict CANParsers
    parsers = {cp.bus: cp for cp in self.CI.can_parsers.values() if cp is not None}
    enums = {id(cp.dbc): {(v.address, v.name): [int(x) for x in v.def_val.split()[::2]] for v in cp.dbc.vals} for cp in parsers.values()}
    sample_real: dict[tuple[int, int], bytes] = {}
    for _, frames in self.can_msgs[:400]:
      for m in frames:
        if m.src < 64:
          sample_real.setdefault((m.address, m.src), bytes(m.dat))

    def build(addr: int, car_bus: int, safety_bus: int, size: int, rx_check=None) -> FuzzMsg:
      cp = parsers.get(car_bus)
      dbc_msg = cp.dbc.addr_to_msg.get(addr) if cp else None
      if dbc_msg is None:
        cp, dbc_msg = next(((c, c.dbc.addr_to_msg[addr]) for c in parsers.values() if addr in c.dbc.addr_to_msg), (None, None))

      fm = FuzzMsg(addr, car_bus, safety_bus, size, rx_check)
      for sig in (dbc_msg.sigs.values() if dbc_msg else ()):
        if sig.type == SignalType.COUNTER or sig.name == "COUNTER":
          fm.counter_sigs.append(sig)
        elif sig.calc_checksum is not None:
          fm.checksum_sigs.append(sig)
        else:
          fm.data_sigs.append(sig)

      base = bytearray(size)
      for sig in fm.data_sigs:
        if z := _sig_neutral(sig):
          set_value(base, sig, z)

      ref = sample_real.get((addr, car_bus)) or next(
        (d for (a, b), d in sample_real.items() if a == addr and b % 4 == safety_bus and len(d) == size), None)
      if ref is not None and len(ref) == size:
        fm.real_vals = {s.name: s.get_raw_value(ref) for s in fm.data_sigs if s.size <= 4}
        if rx_check is not None and not rx_check.ignore_quality_flag:
          qf_fn = self.safety.safety_a.setup.current_hooks.get_quality_flag_valid
          for sig in fm.data_sigs:
            if sig.size <= 4:
              probe = bytearray(ref)
              valids = [v for v in range(1 << sig.size) if (set_value(probe, sig, v), qf_fn(libsafety_py.make_CANPacket(addr, safety_bus, probe)))[1]]
              if 0 < len(valids) < (1 << sig.size):
                fm.qf_valid[sig.name] = valids
                set_value(base, sig, valids[0])
          if not qf_fn(libsafety_py.make_CANPacket(addr, safety_bus, base)):
            base = bytearray(ref)
            for sig in fm.data_sigs:
              if sig.name not in fm.qf_valid:
                set_value(base, sig, _sig_neutral(sig))

      ev = enums.get(id(cp.dbc), {}) if cp else {}
      fm.boundary_vals = {s.name: _sig_boundaries(s, ev.get((addr, s.name), []), fm.qf_valid.get(s.name)) for s in fm.data_sigs}
      fm.baseline = base
      return fm

    cfg = self.safety.safety_a.setup.current_safety_config
    known_buses = sorted(set(parsers) | set(self.fingerprint))
    msgs: list[FuzzMsg] = []
    seen: set[tuple[int, int]] = set()
    for i in range(cfg.rx_checks_len):
      cands = [(m, b) for j in range(3) if (m := cfg.rx_checks[i].msg[j]).addr != 0
               for b in ([k for k in known_buses if k % 4 == m.bus] or [m.bus])]
      if cands:
        m, car_bus = max(cands, key=lambda c: (
          c[1] in parsers and c[0].addr in parsers[c[1]].message_states,
          self.fingerprint.get(c[1], {}).get(c[0].addr) == c[0].len,
          c[0].addr in self.fingerprint.get(c[1], {}),
        ))
        msgs.append(build(m.addr, car_bus, m.bus, m.len, m))
        seen.add((m.addr, car_bus))

    for car_bus, cp in sorted(parsers.items()):
      for addr, st in sorted(cp.message_states.items()):
        size = self.fingerprint.get(car_bus, {}).get(addr, st.size)
        if (addr, car_bus) not in seen and 0 < size <= 64:
          msgs.append(build(addr, car_bus, car_bus % 4, size))
    return msgs

  def _assert_carstate_matches_safety(self, CS, controls_allowed_prev: bool, seen: set[str], ctx: str) -> bool:
    for name, cs_val, s_val in (
      ("gasPressed", CS.gasPressed, self.safety.get_gas_pressed_prev()),
      ("brakePressed", CS.brakePressed, self.safety.get_brake_pressed_prev()),
      ("regenBraking", CS.regenBraking, self.safety.get_regen_braking_prev()),
      ("steeringDisengage", CS.steeringDisengage, self.safety.get_steering_disengage_prev()),
    ):
      self.assertEqual(cs_val, s_val, f"{ctx}: {name}")
    if not self.CP.notCar:
      self.assertEqual(not CS.standstill, self.safety.get_vehicle_moving(), f"{ctx}: standstill")

    state = self.safety.safety_a.state
    if state.vehicle_speed.min != 0 or state.vehicle_speed.max != 0:
      seen.add("vehicle_speed")
    if "vehicle_speed" in seen:
      v_ego_raw = CS.vEgoRaw / self.CP.wheelSpeedFactor
      self.assertAlmostEqual(v_ego_raw, state.vehicle_speed.values[0] / 1000.0, delta=2e-3, msg=f"{ctx}: vEgoRaw")
      self.assertTrue(self.safety.get_vehicle_speed_min() - 1e-3 <= v_ego_raw <= self.safety.get_vehicle_speed_max() + 1e-3, f"{ctx}: vEgoRaw range")

    if state.angle_meas.min != 0 or state.angle_meas.max != 0:
      seen.add("angle_meas")
    if state.curvature_state.meas.min != 0 or state.curvature_state.meas.max != 0:
      seen.add("curvature_meas")
    if self.CP.steerControlType == SteerControlType.angle and not self.CP.notCar and self.CP.brand in ANGLE_DEG_TO_CAN:
      angle_offset = getattr(self.CI.CS, "angle_offset", None)
      if angle_offset is None or angle_offset.initialized:
        angle_can = (CS.steeringAngleDeg + CS.steeringAngleOffsetDeg) * ANGLE_DEG_TO_CAN[self.CP.brand]
        self.assertAlmostEqual(angle_can, state.angle_meas.values[0], delta=1.5, msg=f"{ctx}: angle_meas")
        self.assertTrue(self.safety.get_angle_meas_min() - 1 <= angle_can <= self.safety.get_angle_meas_max() + 1, f"{ctx}: angle range")

    if state.torque_driver.min != 0 or state.torque_driver.max != 0:
      seen.add("torque_driver")
    if "torque_driver" in seen:
      scale = getattr(CAR_CONTROLLER_PARAMS.get(self.CP.brand), "STEER_DRIVER_FACTOR", 1)
      self.assertAlmostEqual(CS.steeringTorque * scale, state.torque_driver.values[0], delta=1.5, msg=f"{ctx}: torque_driver")

    if state.torque_meas.min != 0 or state.torque_meas.max != 0:
      seen.add("torque_meas")
    if "torque_meas" in seen:
      self.assertAlmostEqual(CS.steeringTorqueEps, state.torque_meas.values[0], delta=1.5, msg=f"{ctx}: torque_meas")

    controls_allowed = self.safety.get_controls_allowed()
    if controls_allowed:
      seen.add("engaged")
    if controls_allowed_prev and not controls_allowed:
      seen.add("disengaged")
    if not self.CP.notCar and (CS.brakePressed or CS.regenBraking) and not CS.standstill:
      self.assertFalse(controls_allowed, f"{ctx}: brake/regen while moving left controlsAllowed")

    if self.CP.pcmCruise and not self.CP.notCar:
      self.assertEqual(CS.cruiseState.enabled, self.safety.get_cruise_engaged_prev(), f"{ctx}: cruiseState.enabled")
      if not (self.CP.brand == "honda" and not (self.CP.flags & HondaFlags.BOSCH)):
        self.assertFalse(not CS.cruiseState.enabled and controls_allowed, f"{ctx}: controlsAllowed")
    elif not self.CP.pcmCruise and controls_allowed and not controls_allowed_prev:
      self.assertTrue(CS.buttonEnable and (not CS.brakePressed or CS.standstill), f"{ctx}: unexpected controlsAllowed")

    if self.safety.get_acc_main_on():
      seen.add("acc_main_on")
    if "acc_main_on" in seen:
      self.assertEqual(CS.cruiseState.available, self.safety.get_acc_main_on(), f"{ctx}: acc_main_on")
    return controls_allowed

  def test_car_params(self):
    if self.CP.dashcamOnly:
      self.skipTest("no need to check carParams for dashcamOnly")

    self.assertGreater(self.CP.rotationalInertiaPerMass, 0)
    if self.CP.steerControlType not in (SteerControlType.angle, SteerControlType.curvature):
      tuning = self.CP.lateralTuning.which()
      if tuning == "pid":
        self.assertTrue(len(self.CP.lateralTuning.pid.kpV))
      elif tuning == "torque":
        self.assertGreater(self.CP.lateralTuning.torque.latAccelFactor, 0)
      else:
        raise Exception("unknown tuning")

  def test_car_interface(self):
    can_invalid_cnt = 0
    CC = structs.CarControl().as_reader()
    for i, msg in enumerate(self.can_msgs):
      CS = self.CI.update(normalize_can_buses(msg, self.raw_can_keys))
      self.CI.apply(CC, msg[0])
      if i > 250:
        can_invalid_cnt += not CS.canValid
    self.assertEqual(can_invalid_cnt, 0)

  def test_radar_interface(self):
    RI = self.CarInterface.RadarInterface(self.CP)
    assert RI

    error_cnt = 0
    radar_initialized = False
    for msg in self.can_msgs[self.elm_frame:]:
      rr: structs.RadarData | None = RI.update(msg)
      if rr is not None and not rr.errors.canError:
        radar_initialized = True
      if rr is not None and radar_initialized:
        error_cnt += rr.errors.canError
    self.assertTrue(radar_initialized or self.CP.radarUnavailable)
    self.assertEqual(error_cnt, 0)

  def test_panda_safety_rx_checks(self):
    if self.CP.dashcamOnly:
      self.skipTest("no need to check panda safety for dashcamOnly")

    start_ts = self.can_msgs[0][0]
    failed_addrs = Counter()
    last_relay_malfunction_us = 0.
    relay_open_inferred = False
    t = 0.0
    for can_idx, can in enumerate(self.can_msgs):
      t = (can[0] - start_ts) / 1e3
      self.safety.set_timer(int(t))

      for msg in can[1]:
        if msg.src >= 64:
          continue
        packet = libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat)
        if self.safety.safety_rx_hook(packet) != 1:
          failed_addrs[hex(msg.address)] += 1

      # Some logs contain a bus only as panda's returned bus (bus + 128).
      # Replay returned-only messages, but ignore rejected TX echoes.
      relay_malfunction = self.safety.get_relay_malfunction()
      for msg in can[1]:
        if msg.src >= 128 and (msg.address, msg.src % 128) not in self.raw_can_keys:
          packet = libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat)
          self.safety.safety_rx_hook(packet)
      self.safety.set_relay_malfunction(relay_malfunction)

      self.safety.safety_tick()
      if t > 1e6:
        self.assertTrue(self.safety.safety_config_valid())

      if self.car_safety_mode_frame is not None:
        if can_idx >= self.car_safety_mode_frame:
          self.assertFalse(self.safety.get_relay_malfunction())
        else:
          self.safety.set_relay_malfunction(False)
      elif relay_open_inferred:
        self.assertFalse(self.safety.get_relay_malfunction())
      elif self.safety.get_relay_malfunction():
        # Without recorded panda state, infer the transition once relay-check traffic disappears.
        last_relay_malfunction_us = t
        self.safety.set_relay_malfunction(False)
      elif t - last_relay_malfunction_us > RELAY_TRANSITION_TIMEOUT_US:
        relay_open_inferred = True
      else:
        self.safety.set_relay_malfunction(False)

    self.assertFalse(failed_addrs, f"panda safety RX check failed: {failed_addrs}")
    self.safety.set_timer(int(t + 2e6))
    self.safety.safety_tick()
    self.assertFalse(self.safety.safety_config_valid())

  def test_panda_safety_tx_cases(self):
    """Asserts we can transmit common messages."""
    if self.CP.dashcamOnly:
      self.skipTest("no need to check panda safety for dashcamOnly")
    if self.CP.notCar:
      self.skipTest("skipping test for notCar")
    if self.CP.flags & ToyotaFlags.SECOC:
      self.skipTest("SecOC transmit tests require the vehicle key")

    controller_params = self.CP
    if self.CP.brand == "volkswagen" and self.CP.flags & VolkswagenFlags.MLB and self.CP.openpilotLongitudinalControl:
      # Some archived MLB routes record alpha longitudinal, which current MLB safety does not support.
      controller_params = self.CarInterface.get_params(self.platform, self.fingerprint, self.CP.carFw, False, False, docs=False)

    def test_car_controller(car_control):
      now_nanos = 0
      msgs_sent = 0
      CI = self.CarInterface(controller_params)
      for _ in range(round(10.0 / DT_CTRL)):
        CI.update([])
        _, sendcan = CI.apply(car_control, now_nanos)
        now_nanos += int(DT_CTRL * 1e9)
        msgs_sent += len(sendcan)
        for addr, dat, bus in sendcan:
          packet = libsafety_py.make_CANPacket(addr, bus % 4, dat)
          self.assertTrue(self.safety.safety_tx_hook(packet), (addr, dat, bus))
      self.assertGreater(msgs_sent, 50)

    test_car_controller(structs.CarControl().as_reader())

    self.safety.set_cruise_engaged_prev(True)
    CC = structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(cancel=True))
    test_car_controller(CC.as_reader())

    self.safety.set_controls_allowed(True)
    CC = structs.CarControl(cruiseControl=structs.CarControl.CruiseControl(resume=True))
    test_car_controller(CC.as_reader())

  @fuzzy_test(max_examples=5)
  def test_panda_safety_carstate_fuzzy(self, fuzzy):
    """Full-input-space sweep (example 0) and randomized multi-message fuzzing for CarState <-> safety parity."""
    if self.CP.dashcamOnly:
      self.skipTest("no need to check panda safety for dashcamOnly")

    self.setUp()
    all_msgs = self._discover_fuzz_messages()
    parsers = {cp.bus: cp for cp in self.CI.can_parsers.values() if cp is not None}
    rng = random.Random(f"{FUZZ_SEED}:{self.id()}:{fuzzy.example_index}")
    ts, controls_allowed_prev = 1_000_000_000, False
    seen: set[str] = set()

    def step(batch: list[tuple[FuzzMsg, bytearray]], check: bool, ctx: str):
      nonlocal ts, controls_allowed_prev
      ts += int(DT_CTRL * 1e9)
      self.safety.set_timer(ts // 1000)
      can_list: list[CanData] = []
      for fm, dat in batch:
        raw = fm.stamp(bytearray(dat))
        if fm.rx_check is not None:
          ret = self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, raw))
          self.assertEqual(1, ret, f"{ctx}: safety_rx_hook failed for {hex(fm.addr)} bus={fm.safety_bus}")
        can_list.append(CanData(fm.addr, raw, fm.car_bus))
      CS = self.CI.update([(ts, can_list)])
      if check:
        controls_allowed_prev = self._assert_carstate_matches_safety(CS, controls_allowed_prev, seen, ctx)
      return CS

    for _ in range(6):
      step([(fm, fm.baseline) for fm in all_msgs], check=False, ctx="warm-up")
    self.safety.safety_tick()
    self.assertTrue(self.safety.safety_config_valid(), "safety_config_valid() False after warm-up")
    for fm in all_msgs:
      if (cp := parsers.get(fm.car_bus)) is not None and (st := cp.message_states.get(fm.addr)) is not None:
        self.assertTrue(st.timestamps and st.timestamps[-1] == ts, f"CANParser rejected {hex(fm.addr)}@{fm.car_bus}")
    if not self.CP.pcmCruise:
      self.safety.set_controls_allowed(False)
      controls_allowed_prev = False

    # Deterministic boundary, enum, edge, and walking-1 bit sweep on example 0.
    cruise_sigs: dict[int, list[Signal]] = defaultdict(list)
    if fuzzy.example_index == 0:
      queues: list[tuple[FuzzMsg, list[tuple[bytearray, Signal | None]]]] = []
      for fm in all_msgs:
        q: list[tuple[bytearray, Signal | None]] = []
        for fill in (0x00, 0xFF):
          d = bytearray([fill] * fm.size)
          for sig in fm.data_sigs:
            if sig.name in fm.qf_valid:
              set_value(d, sig, fm.qf_valid[sig.name][0])
          q.append((d, None))
        for sig in fm.data_sigs:
          rest = bytearray(fm.baseline)
          if sig.name in fm.real_vals:
            set_value(rest, sig, fm.real_vals[sig.name])
          for v in fm.boundary_vals[sig.name]:
            d = bytearray(fm.baseline)
            set_value(d, sig, v)
            q.append((d, sig))
            if fm.rx_check is not None:
              if sig.size == 1 and v == 1:
                q.extend(((bytearray(d), sig), (bytearray(fm.baseline), sig)))
              elif 2 <= sig.size <= 3:
                q.append((bytearray(rest), sig))
        if fm.rx_check is not None:
          mask = bytearray(fm.size)
          for sig in (*fm.counter_sigs, *fm.checksum_sigs, *(s for s in fm.data_sigs if s.name in fm.qf_valid)):
            set_value(mask, sig, (1 << sig.size) - 1)
          for bit in range(fm.size * 8):
            if not (mask[bit // 8] & (1 << (bit % 8))):
              d = bytearray(fm.baseline)
              d[bit // 8] ^= 1 << (bit % 8)
              q.append((d, None))
        queues.append((fm, q))

      prev_cruise = (False, False)
      for idx in range(max((len(q) for _, q in queues), default=0)):
        entries = [(fm, q[idx][0], q[idx][1]) for fm, q in queues if idx < len(q)]
        CS = step([(fm, d) for fm, d, _ in entries], check=True, ctx=f"sweep:{idx}")
        cur_cruise = (CS.cruiseState.enabled, CS.cruiseState.available)
        if cur_cruise != prev_cruise or CS.buttonEvents or CS.buttonEnable:
          for fm, _, sig in entries:
            if fm.rx_check is not None and sig is not None and sig.name not in fm.qf_valid and sig not in cruise_sigs[id(fm)]:
              cruise_sigs[id(fm)].append(sig)
        prev_cruise = cur_cruise

    # Sparse sticky mutations (exercises multi-tick engagement/disengagement state machines) + full random fuzzing.
    def clean_state() -> dict[tuple[int, int], bytearray]:
      state_map: dict[tuple[int, int], bytearray] = {}
      for fm in all_msgs:
        d = bytearray(fm.baseline)
        for sig in fm.data_sigs:
          if 2 <= sig.size <= 3 and sig.name in fm.real_vals and sig.name not in fm.qf_valid:
            set_value(d, sig, fm.real_vals[sig.name])
        state_map[(fm.addr, fm.car_bus)] = d
      return state_map

    rx_msgs = [fm for fm in all_msgs if fm.rx_check is not None]
    prev = clean_state()
    CS = step([(fm, prev[(fm.addr, fm.car_bus)]) for fm in all_msgs], check=True, ctx=f"sparse_init:{fuzzy.example_index}")
    max_sparse = 300 if fuzzy.example_index == 0 and not self.CP.notCar else FUZZ_SPARSE_TICKS
    for idx in range(max_sparse):
      if idx >= FUZZ_SPARSE_TICKS and "engaged" in seen:
        break
      if "engaged" not in seen and (CS.brakePressed or CS.regenBraking or CS.steeringDisengage or (idx > 0 and idx % 20 == 0)):
        prev = clean_state()
      order = list(all_msgs)
      rng.shuffle(order)
      cand_msgs = [fm for fm in rx_msgs if cruise_sigs.get(id(fm))] if ("engaged" not in seen and cruise_sigs) else rx_msgs
      targets = set(rng.sample(range(len(cand_msgs)), k=min(len(cand_msgs), 2))) if cand_msgs else set()
      target_ids = {id(cand_msgs[i]) for i in targets}
      batch: list[tuple[FuzzMsg, bytearray]] = []
      for fm in order:
        key = (fm.addr, fm.car_bus)
        d = bytearray(prev[key])
        if id(fm) in target_ids and fm.data_sigs:
          csigs = cruise_sigs.get(id(fm))
          small = [s for s in fm.data_sigs if s.size <= 4 and s.name not in fm.qf_valid]
          pool = csigs if ("engaged" not in seen and csigs) else (
            small if (small and rng.randrange(4) != 0) else [s for s in fm.data_sigs if s.name not in fm.qf_valid])
          if pool:
            sig = rng.choice(pool)
            v = rng.choice(fm.boundary_vals[sig.name]) if rng.randrange(2) == 0 else rng.getrandbits(sig.size)
            set_value(d, sig, v)
        prev[key] = d
        batch.append((fm, d))
      CS = step(batch, check=True, ctx=f"sparse:{fuzzy.example_index}:{idx}")

    for idx in range(FUZZ_RANDOM_TICKS):
      order = list(all_msgs)
      rng.shuffle(order)
      batch = []
      for fm in order:
        if rng.randrange(5) == 0:
          continue
        key = (fm.addr, fm.car_bus)
        if rng.randrange(4) == 0:
          d = bytearray(prev[key])
        elif idx % 2 == 0:
          d = bytearray(rng.randbytes(fm.size))
          for sig in fm.data_sigs:
            if sig.name in fm.qf_valid:
              set_value(d, sig, rng.choice(fm.qf_valid[sig.name]))
        else:
          d = bytearray(fm.baseline)
          for sig in fm.data_sigs:
            v = (rng.choice(fm.qf_valid[sig.name]) if sig.name in fm.qf_valid else
                 rng.choice(fm.boundary_vals[sig.name]) if rng.randrange(2) == 0 else rng.getrandbits(sig.size))
            set_value(d, sig, v)
        prev[key] = d
        batch.append((fm, d))
      if batch:
        step(batch, check=True, ctx=f"fuzzy:{fuzzy.example_index}:{idx}")

    if fuzzy.example_index == 0:
      if not self.CP.notCar:
        self.assertTrue("engaged" in seen, "controls_allowed never engaged during fuzzing")
        self.assertTrue("disengaged" in seen, "controls_allowed never disengaged during fuzzing")
        if self.CP.steerControlType in (SteerControlType.angle, SteerControlType.curvature):
          self.assertTrue("angle_meas" in seen or "curvature_meas" in seen, "angle/curvature meas never updated during fuzzing")

      # Fault injection: bad checksum, bad quality flag, stuck counter, and RX timeout must reject & exit controls.
      for fm in rx_msgs:
        rx = fm.rx_check
        if not rx.ignore_checksum and fm.checksum_sigs:
          self.safety.set_controls_allowed(True)
          raw = bytearray(fm.stamp(bytearray(fm.baseline)))
          sig = fm.checksum_sigs[0]
          set_value(raw, sig, (sig.get_raw_value(raw) ^ 1) & ((1 << sig.size) - 1))
          self.assertEqual(0, self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, bytes(raw))))
          self.assertFalse(self.safety.get_controls_allowed(), f"bad checksum didn't exit controls for {hex(fm.addr)}")
          self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, fm.stamp(bytearray(fm.baseline))))
        if not rx.ignore_quality_flag and fm.qf_valid:
          sig_name, valids = next(iter(fm.qf_valid.items()))
          sig = next(s for s in fm.data_sigs if s.name == sig_name)
          invalid = next(v for v in range(1 << sig.size) if v not in valids)
          self.safety.set_controls_allowed(True)
          d = bytearray(fm.baseline)
          set_value(d, sig, invalid)
          self.assertEqual(0, self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, fm.stamp(d))))
          self.assertFalse(self.safety.get_controls_allowed(), f"bad quality flag didn't exit controls for {hex(fm.addr)}")
          self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, fm.stamp(bytearray(fm.baseline))))
        if not rx.ignore_counter and fm.counter_sigs:
          self.safety.set_controls_allowed(True)
          stuck = fm.stamp(bytearray(fm.baseline))
          ret = 1
          for _ in range(6):
            ret = self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, stuck))
          self.assertEqual(0, ret, f"stuck counter accepted for {hex(fm.addr)}")
          self.assertFalse(self.safety.get_controls_allowed(), f"stuck counter didn't exit controls for {hex(fm.addr)}")
          for _ in range(5):
            self.safety.safety_rx_hook(libsafety_py.make_CANPacket(fm.addr, fm.safety_bus, fm.stamp(bytearray(fm.baseline))))

      self.safety.set_controls_allowed(True)
      self.safety.set_timer((ts // 1000) + 2_000_000)
      self.safety.safety_tick()
      self.assertFalse(self.safety.safety_config_valid())
      self.assertFalse(self.safety.get_controls_allowed())

  def test_panda_safety_carstate(self):
    if self.CP.dashcamOnly:
      self.skipTest("no need to check panda safety for dashcamOnly")

    controls_allowed_prev = False
    CS_prev = car.CarState.new_message()
    checks = defaultdict(int)
    vehicle_speed_seen = self.CP.steerControlType == SteerControlType.angle and not self.CP.notCar

    for idx, can in enumerate(self.can_msgs):
      CS = self.CI.update(can).as_reader()
      for msg in (msg for msg in can[1] if msg.src < 64):
        packet = libsafety_py.make_CANPacket(msg.address, msg.src % 4, msg.dat)
        ret = self.safety.safety_rx_hook(packet)
        self.assertEqual(1, ret, f"safety RX failed ({ret=}): {(msg.address, msg.src % 4)}")

      if idx < 300:
        if idx == 299:
          CS_prev = CS
          if not self.CP.pcmCruise:
            self.safety.set_controls_allowed(0)
        continue

      checks["gasPressed"] += CS.gasPressed != self.safety.get_gas_pressed_prev()
      checks["standstill"] += (CS.standstill == self.safety.get_vehicle_moving()) and not self.CP.notCar

      if self.safety.get_vehicle_speed_min() > 0 or self.safety.get_vehicle_speed_max() > 0:
        vehicle_speed_seen = True
      if vehicle_speed_seen:
        v_ego_raw = CS.vEgoRaw / self.CP.wheelSpeedFactor
        checks["vEgoRaw"] += (v_ego_raw > self.safety.get_vehicle_speed_max() + 1e-3 or
                              v_ego_raw < self.safety.get_vehicle_speed_min() - 1e-3)

      if self.CP.steerControlType == SteerControlType.angle and not self.CP.notCar and self.CP.brand not in ("ford", "volkswagen"):
        angle_can = (CS.steeringAngleDeg + CS.steeringAngleOffsetDeg) * ANGLE_DEG_TO_CAN[self.CP.brand]
        checks["steeringAngleDeg"] += (angle_can > self.safety.get_angle_meas_max() + 1 or
                                       angle_can < self.safety.get_angle_meas_min() - 1)

      checks["brakePressed"] += CS.brakePressed != self.safety.get_brake_pressed_prev()
      checks["regenBraking"] += CS.regenBraking != self.safety.get_regen_braking_prev()
      checks["steeringDisengage"] += CS.steeringDisengage != self.safety.get_steering_disengage_prev()

      if self.CP.pcmCruise:
        if self.CP.brand == "honda" and not (self.CP.flags & HondaFlags.BOSCH):
          if CS.cruiseState.enabled and not CS_prev.cruiseState.enabled:
            checks["controlsAllowed"] += not self.safety.get_controls_allowed()
        else:
          checks["controlsAllowed"] += not CS.cruiseState.enabled and self.safety.get_controls_allowed()
        if not self.CP.notCar:
          checks["cruiseState"] += CS.cruiseState.enabled != self.safety.get_cruise_engaged_prev()
      else:
        button_enable = CS.buttonEnable and (not CS.brakePressed or CS.standstill)
        mismatch = button_enable != (self.safety.get_controls_allowed() and not controls_allowed_prev)
        checks["controlsAllowed"] += mismatch
        controls_allowed_prev = self.safety.get_controls_allowed()
        if button_enable and not mismatch:
          self.safety.set_controls_allowed(False)

      if self.CP.brand == "honda":
        checks["mainOn"] += CS.cruiseState.available != self.safety.get_acc_main_on()
      CS_prev = CS

    failed_checks = {key: value for key, value in checks.items() if value > 0}
    self.assertFalse(failed_checks, f"panda safety doesn't agree with CarState: {failed_checks}")


DIRECTLY_CALLED = Path(sys.argv[0]).resolve() == Path(__file__).resolve()

if DIRECTLY_CALLED:
  for index, (platform, test_route) in enumerate(get_test_cases()):
    name = f"TestCarModel_{index}_{platform}"
    globals()[name] = type(name, (TestCarModelBase,), {"platform": platform, "test_route": test_route})


if __name__ == "__main__":
  from unittest_parallel.main import main

  main(["-j0", "--level", "class", "-s", str(Path(__file__).parent), "-p", Path(__file__).name])
