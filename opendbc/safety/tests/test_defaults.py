#!/usr/bin/env python3
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.libsafety.libsafety_py import ffi


class TestDefaultRxHookBase(common.SafetyTest):
  FWD_BUS_LOOKUP = {}

  def test_rx_hook(self):
    # default rx hook allows all msgs
    for bus in range(4):
      for addr in self.SCANNED_ADDRS:
        self.assertTrue(self._rx(common.make_msg(bus, addr, 8)), f"failed RX {addr=}")


class TestNoOutput(TestDefaultRxHookBase):
  SAFETY_MODEL = CarParams.SafetyModel.noOutput

  TX_MSGS = []


class TestSilent(TestNoOutput):
  """SILENT uses same hooks as NOOUTPUT"""
  SAFETY_MODEL = CarParams.SafetyModel.silent


class TestAllOutput(TestDefaultRxHookBase):
  SAFETY_MODEL = CarParams.SafetyModel.allOutput

  # Allow all messages
  TX_MSGS = [[addr, bus] for addr in common.SafetyTest.SCANNED_ADDRS
             for bus in range(4)]

  def test_spam_can_buses(self):
    # asserts tx allowed for all scanned addrs
    for bus in range(4):
      for addr in self.SCANNED_ADDRS:
        should_tx = [addr, bus] in self.TX_MSGS
        self.assertEqual(should_tx, self._tx(common.make_msg(bus, addr, 8)), f"allowed TX {addr=} {bus=}")

  def test_default_controls_not_allowed(self):
    # controls always allowed
    self.assertTrue(self.safety.get_controls_allowed())

  def test_tx_hook_on_wrong_safety_mode(self):
    # No point, since we allow all messages
    pass


class TestAllOutputPassthrough(TestAllOutput):
  SAFETY_PARAM = 1

  FWD_BLACKLISTED_ADDRS = {}
  FWD_BUS_LOOKUP = {0: 2, 2: 0}


class TestSafetyFramework(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.noOutput

  def test_unsupported_safety_mode(self):
    self.safety.set_controls_allowed(True)
    self.assertEqual(self.safety.set_safety_hooks(0xFFFF, 0), -1)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.safety_tx_hook(common.make_msg(0, 0x123)))


class TestSafetyRedundancy(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.allOutput

  def _flip_b(self, bit):
    state = common.state_buffer("safety_b")
    state[bit // 8] = bytes([state[bit // 8][0] ^ (1 << (bit % 8))])

  def _assert_fault(self):
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertEqual(common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:])
    self.safety.safety_redundancy_fault = False

  def test_rx_decision_mismatch(self):
    # wrong counters in B fail its rx check, CLU11 is a hyundai rx check with a counter and no checksum
    self.safety.set_safety_hooks(CarParams.SafetyModel.hyundai, 0)
    self.safety.set_controls_allowed(True)
    for i in range(self.safety.get_rx_checks_len()):
      self._flip_b(ffi.offsetof("SafetyState", "rx_status", i, "wrong_counters") * 8 + 3)
    self.assertTrue(self.safety.safety_rx_hook(common.make_msg(0, 0x4F1, 4)))
    self._assert_fault()

  def test_tx_decision_mismatch(self):
    self.safety.set_controls_allowed(True)
    self._flip_b(ffi.offsetof("SafetyState", "relay_malfunction") * 8)
    self.assertTrue(self.safety.safety_tx_hook(common.make_msg(0, 0x123)))
    self._assert_fault()

  def test_fwd_decision_mismatch(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.allOutput, 1)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x123), 2)
    self._flip_b(ffi.offsetof("SafetyState", "relay_malfunction") * 8)
    self.assertEqual(self.safety.safety_fwd_hook(0, 0x123), 2)
    self._assert_fault()

  def test_state_mismatch(self):
    # the tick rewrites safety_rx_checks_invalid in both copies, and a nonzero rx_checks_len makes it read the NULL rx_checks
    rewritten = ffi.offsetof("SafetyCopy", "state") + ffi.offsetof("SafetyState", "safety_rx_checks_invalid")
    config = ffi.offsetof("SafetyCopy", "setup") + ffi.offsetof("SafetyModeSetup", "current_safety_config")
    rx_checks_len = config + ffi.offsetof("safety_config", "rx_checks_len")
    for byte in range(ffi.sizeof("SafetyCopy")):
      if byte != rewritten and not (rx_checks_len <= byte < rx_checks_len + ffi.sizeof("int")):
        self.safety.set_controls_allowed(True)
        self._flip_b(byte * 8)
        self.safety.safety_tick()
        self._assert_fault()

  def test_same_time(self):
    ford_lat = common.CANPackerSafety("ford_lincoln_base_pt").make_can_msg_safety("LateralMotionControl", 0, {"LatCtl_D_Rq": 1})
    steering = {
      CarParams.SafetyModel.hyundai: (common.make_msg(0, 0x340), lambda s: s.ts_torque_check_last),
      CarParams.SafetyModel.tesla: (common.make_msg(0, 0x488, dat=b"\x40\x00\x20\x00"), lambda s: s.ts_angle_check_last),
      CarParams.SafetyModel.ford: (ford_lat, lambda s: s.curvature_state.ts_check_last),
    }
    for mode, (msg, ts_last) in steering.items():
      with self.subTest(mode=mode):
        self.safety.set_safety_hooks(mode, 0)
        self.safety.set_timer(1000000)
        self.safety.set_timer_step(1)
        self.safety.safety_rx_hook(common.make_msg(0, 0x4F1, 4))
        self.safety.set_controls_allowed(True)
        self.safety.safety_tx_hook(msg)
        self.assertEqual(ts_last(self.safety.safety_a.state), 1000002)


class TestReentry(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.noOutput

  def test_reentry_fails_closed(self):
    # an entry point that runs while another one does blocks its message, changes no state and sets the fault
    msg = common.make_msg(0, 0x123, 8)
    nested_calls = {
      "rx": (lambda: self.safety.safety_rx_hook(msg), False),
      "tx": (lambda: self.safety.safety_tx_hook(msg), False),
      "fwd": (lambda: self.safety.safety_fwd_hook(0, 0x123), -1),
      "set_safety_hooks": (lambda: self.safety.set_safety_hooks(CarParams.SafetyModel.elm327, 0), -1),
      "tick": (self.safety.safety_tick, None),
      "heartbeat": (lambda: self.safety.safety_heartbeat(True), None),
      "heartbeat_check": (self.safety.safety_heartbeat_check, None),
      "alternative_experience": (lambda: self.safety.safety_alternative_experience(1), None),
    }
    results = {}

    def state():
      return common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:]

    # cffi only prints an exception raised in a callback, so the callback records and the test asserts afterwards
    @ffi.callback("void(void)")
    def interrupt():
      for name, (call, _) in nested_calls.items():
        before = state()
        self.safety.safety_redundancy_fault = False
        ret = call()
        results[name] = (ret, self.safety.safety_redundancy_fault, before == state())

    # the entry points that read the timer, which calls the interrupt
    for outer in (lambda: self.safety.safety_rx_hook(msg), lambda: self.safety.safety_tx_hook(msg), self.safety.safety_tick):
      results.clear()
      self.safety.set_timer_interrupt(interrupt)
      outer()
      self.assertEqual(results, {name: (blocked, True, True) for name, (_, blocked) in nested_calls.items()})
      self.assertTrue(self.safety.safety_redundancy_fault)
      self.safety.safety_redundancy_fault = False

      # the entry points run again once the outer one returns
      self.assertTrue(self.safety.safety_rx_hook(msg))
      self.assertFalse(self.safety.safety_redundancy_fault)


class TestHeartbeat(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.allOutput

  def test_engaged_mismatch(self):
    for engaged in (True, False):
      self.safety.safety_heartbeat(engaged)
      self.safety.set_controls_allowed(True)
      for _ in range(3):
        self.assertTrue(self.safety.get_controls_allowed())
        self._rx(common.make_msg(0, 0x123))  # only a rising edge of controls_allowed resets the mismatches
        self.safety.safety_heartbeat_check()
      self.assertEqual(engaged, self.safety.get_controls_allowed())
      self.safety.safety_heartbeat_check()
      self.assertEqual(0, self.safety.safety_a.state.heartbeat_engaged_mismatches)


class TestHelpers(unittest.TestCase):
  def test_byte_from_end(self):
    libsafety = libsafety_py.libsafety
    msg = common.make_msg(0, 0x123, dat=bytes([1, 2, 3]))
    self.assertEqual(3, libsafety.get_byte_from_end(msg, 1))
    self.assertEqual(1, libsafety.get_byte_from_end(msg, 3))
    self.assertEqual(0, libsafety.get_byte_from_end(msg, 4))  # message is shorter
    full = common.make_msg(0, 0x123, dat=bytes(range(1, 65)))
    self.assertEqual(64, libsafety.get_byte_from_end(full, 1))
    self.assertEqual(0, libsafety.get_byte_from_end(full, 0))  # past the last byte of the largest message


class TestModeCount(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.toyota
  SAFETY_PARAM = 73

  def test_relay_malfunction_after_two_ticks(self):
    # the relay malfunction check starts once safety_mode_cnt passes 1
    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
    for _ in range(2):
      self.safety.safety_rx_hook(common.make_msg(0, 0x2E4, 8))
      self.assertFalse(self.safety.get_relay_malfunction())
      self.safety.safety_tick()
    self.safety.safety_rx_hook(common.make_msg(0, 0x2E4, 8))
    self.assertTrue(self.safety.get_relay_malfunction())


class TestSafetyConfigs(unittest.TestCase):
  def test_hooks(self):
    # every check that isn't ignored has its hook, without it safety.h would fail the check
    always_tx = (CarParams.SafetyModel.allOutput, CarParams.SafetyModel.elm327)  # tx_hook_copy whitelists everything
    libsafety = libsafety_py.libsafety  # loaded when the test runs, so a test runner can load its own build first
    for mode in CarParams.SafetyModel.schema.enumerants.values():
      if libsafety.set_safety_hooks(mode, 0) != 0:
        continue
      configs = set()
      for param in range(1 << 16):
        libsafety.set_safety_hooks(mode, param)
        hooks, cfg = libsafety.safety_a.setup.current_hooks, libsafety.safety_a.setup.current_safety_config
        self.assertTrue(cfg.rx_checks_len == 0 or hooks.rx != ffi.NULL)
        self.assertTrue((cfg.tx_msgs_len == 0 and mode not in always_tx) or hooks.tx != ffi.NULL)
        if cfg.rx_checks in configs:
          continue
        configs.add(cfg.rx_checks)
        for m in (m for i in range(cfg.rx_checks_len) for m in cfg.rx_checks[i].msg if m.addr != 0):
          self.assertGreaterEqual(m.frequency, 10, f"{mode=} {m.addr=:#x}: 10Hz minimum for safety signals")
          self.assertTrue(m.ignore_checksum or (hooks.get_checksum != ffi.NULL and hooks.compute_checksum != ffi.NULL))
          self.assertEqual(m.ignore_counter, m.max_counter == 0)
          self.assertTrue(m.ignore_counter or hooks.get_counter != ffi.NULL)
          self.assertTrue(m.ignore_quality_flag or hooks.get_quality_flag_valid != ffi.NULL)

  def _set_config(self, mode, rx_checks=ffi.NULL, tx_msgs=ffi.NULL):
    libsafety = libsafety_py.libsafety
    libsafety.set_safety_hooks(mode, 0)
    for copy in (libsafety.safety_a, libsafety.safety_b):
      copy.setup.current_safety_config.rx_checks = rx_checks
      copy.setup.current_safety_config.rx_checks_len = 0 if rx_checks == ffi.NULL else 1
      copy.setup.current_safety_config.tx_msgs = tx_msgs
      copy.setup.current_safety_config.tx_msgs_len = 0 if tx_msgs == ffi.NULL else 1

  def test_missing_hooks(self):
    libsafety = libsafety_py.libsafety
    msg = common.make_msg(0, 0x123, 8)

    # mazda has no checksum, counter or quality flag hooks, so each check fails
    for check in ("checksum", "counter", "quality_flag"):
      ignored = {"ignore_checksum": True, "ignore_counter": True, "ignore_quality_flag": True, f"ignore_{check}": False}
      rx_checks = ffi.new("RxCheck *", {"msg": [{"addr": 0x123, "bus": 0, "len": 8, "frequency": 10, "max_counter": 15, **ignored}]})
      self._set_config(CarParams.SafetyModel.mazda, rx_checks=rx_checks)
      self.assertFalse(libsafety.safety_rx_hook(msg), check)

    # noOutput has no rx or tx hook
    ignored = {"ignore_checksum": True, "ignore_counter": True, "ignore_quality_flag": True}
    rx_checks = ffi.new("RxCheck *", {"msg": [{"addr": 0x123, "bus": 0, "len": 8, "frequency": 10, "max_counter": 15, **ignored}]})
    self._set_config(CarParams.SafetyModel.noOutput, rx_checks=rx_checks)
    self.assertTrue(libsafety.safety_rx_hook(msg))
    tx_msgs = ffi.new("CanMsg *", {"addr": 0x123, "bus": 0, "len": 8})
    self._set_config(CarParams.SafetyModel.noOutput, tx_msgs=tx_msgs)
    self.assertFalse(libsafety.safety_tx_hook(msg))
    self.assertFalse(libsafety.safety_redundancy_fault)


if __name__ == "__main__":
  unittest.main()
