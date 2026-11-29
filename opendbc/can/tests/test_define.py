import unittest

from opendbc.can import CANDefine
from opendbc.can.tests import ALL_DBCS


class TestCANDefine(unittest.TestCase):
  def test_civic(self):

    dbc_file = "honda_civic_touring_2016_can_generated"
    defs = CANDefine(dbc_file)

    assert defs.dv[399] == defs.dv['STEER_STATUS']
    assert defs.dv[399] == {'STEER_STATUS':
                            {7: 'PERMANENT_FAULT',
                             6: 'TMP_FAULT',
                             5: 'FAULT_1',
                             4: 'NO_TORQUE_ALERT_2',
                             3: 'LOW_SPEED_LOCKOUT',
                             2: 'NO_TORQUE_ALERT_1',
                             1: 'DRIVER_STEERING',
                             0: 'NORMAL'}
                            }

  def test_instance_isolation(self):
    from opendbc.can.dbc import DBC
    dbc_file = "honda_civic_touring_2016_can_generated"
    d1 = CANDefine(dbc_file)
    d2 = CANDefine(dbc_file)
    assert isinstance(d1, CANDefine)
    assert d1.dv[399]['STEER_STATUS'] is d1.dv['STEER_STATUS']['STEER_STATUS']
    d1.dv['STEER_STATUS']['STEER_STATUS'][0] = 'MUTATED'
    assert d2.dv['STEER_STATUS']['STEER_STATUS'][0] == 'NORMAL'

    dbc = DBC(dbc_file)
    steer_val = next(v for v in dbc.vals if v.address == 399 and v.name == 'STEER_STATUS')
    orig_def_val = steer_val.def_val
    try:
      steer_val.def_val = orig_def_val.replace('0 NORMAL', '0 UPDATED')
      assert CANDefine(dbc_file).dv['STEER_STATUS']['STEER_STATUS'][0] == 'UPDATED'
    finally:
      steer_val.def_val = orig_def_val

  def test_all_dbcs(self):
    # Asserts no exceptions on all DBCs
    for dbc in ALL_DBCS:
      with self.subTest(dbc=dbc):
        CANDefine(dbc)
