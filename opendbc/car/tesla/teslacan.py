from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CANBUS, CarControllerParams


class TeslaCAN:
  def __init__(self, CP, packer):
    self.CP = CP
    self.packer = packer

  def create_steering_control(self, angle, enabled):
    values = {
      "DAS_steeringAngleRequest": -angle,
      "DAS_steeringHapticRequest": 0,
      "DAS_steeringControlType": 1 if enabled else 0,  # ANGLE_CONTROL
    }

    return self.packer.make_can_msg("DAS_steeringControl", CANBUS.party, values)

  def create_longitudinal_command(self, acc_state, accel, counter, v_ego, active):
    set_speed = min(max(v_ego + accel, 0) * CV.MS_TO_KPH, 400)

    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": 0,
      "DAS_jerkMin": CarControllerParams.JERK_LIMIT_MIN,
      "DAS_jerkMax": CarControllerParams.JERK_LIMIT_MAX,
      "DAS_accelMin": accel,
      "DAS_accelMax": max(accel, 0),
      "DAS_controlCounter": counter,
    }
    return self.packer.make_can_msg("DAS_control", CANBUS.party, values)

  def create_steering_allowed(self):
    values = {
      "APS_eacAllow": 1,
    }

    return self.packer.make_can_msg("APS_eacMonitor", CANBUS.party, values)


def tesla_checksum(address: int, sig, d: bytearray) -> int:
  checksum = (address & 0xFF) + ((address >> 8) & 0xFF)
  checksum_byte = sig.start_bit // 8
  for i in range(len(d)):
    if i != checksum_byte:
      checksum += d[i]
  return checksum & 0xFF


# Some Model S HW1 messages add a constant to the Tesla checksum
TESLA_HW1_CHECKSUM_OFFSETS = {
  0x108: 0xFE,  # DI_torque1
  0x118: 0xFE,  # DI_torque2
  0x218: 0x36,  # MCU_chassisControl
  0x368: 0xED,  # DI_state
}


def tesla_hw1_checksum(address: int, sig, d: bytearray) -> int:
  if address == 0x155:
    # ESP_B only covers its speed signal group: ESP_vehicleSpeed, ESP_vehicleSpeedQF and ESP_BCounter
    counter = (d[7] >> 3) & 0xF
    speed_qf = d[7] & 0x3
    return ~(d[5] + d[6] + (counter << 4) + (speed_qf << 2)) & 0xFF
  return (tesla_checksum(address, sig, d) + TESLA_HW1_CHECKSUM_OFFSETS.get(address, 0)) & 0xFF
