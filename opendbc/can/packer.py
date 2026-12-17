import math
from collections.abc import Mapping

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal, SignalType, _set_ops


class CANPacker:
  def __init__(self, dbc_name: str):
    self.dbc = DBC(dbc_name)
    self.counters: dict[int, int] = {}

  def pack(self, address: int, values: Mapping[str, float]) -> bytearray:
    msg = self.dbc.addr_to_msg.get(address)
    if msg is None:
      carlog.error(f"msg not found for {address=}")
      return bytearray()
    dat = bytearray(msg.size)
    counter_set = False
    for name, value in values.items():
      sig = msg.sigs.get(name)
      if sig is None:
        carlog.error(f"unknown signal {name=} in {msg.name}")
        continue
      ival = math.floor((value - sig.offset) / sig.factor + 0.5)
      if ival < 0:
        ival = (1 << sig.size) + ival
      set_value(dat, sig, ival)
      if sig.type == SignalType.COUNTER or sig.name == "COUNTER":
        counter_set = True
    # a counter may be split across signals
    counter_sigs = [s for s in msg.sigs.values() if s.type == SignalType.COUNTER or s.name == "COUNTER"]
    if counter_set:
      self.counters[address] = sum(s.get_raw_value(dat) << s.counter_shift for s in counter_sigs)
    elif counter_sigs:
      counter = self.counters.get(address, 0)
      for sig in counter_sigs:
        set_value(dat, sig, counter >> sig.counter_shift)
      self.counters[address] = (counter + 1) % (counter_sigs[0].max_counter + 1)
    for sig in msg.sigs.values():
      if sig.calc_checksum:
        checksum = sig.calc_checksum(address, sig, dat)
        set_value(dat, sig, checksum)
    return dat

  def make_can_msg(self, name_or_addr, bus: int, values: Mapping[str, float]):
    if isinstance(name_or_addr, int):
      addr = name_or_addr
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        carlog.error(f"msg not found for {name_or_addr=}")
        return 0, b'', bus
      addr = msg.address
    dat = self.pack(addr, values)
    if len(dat) == 0:
      return 0, b'', bus
    return addr, bytes(dat), bus


def set_value(msg: bytearray, sig: Signal, ival: int) -> None:
  for i, shift, val_mask, clear_mask, size in _set_ops(sig.lsb, sig.size, sig.is_little_endian, len(msg)):
    msg[i] = (msg[i] & clear_mask) | ((ival & val_mask) << shift)
    ival >>= size
