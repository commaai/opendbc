from opendbc.car import make_tester_present_msg, uds
from opendbc.car.can_definitions import CanData

RADAR_ADDR = 0x764
RADAR_BUS = 0
RADAR_STOCK_FRESH = 15  # 150 ms, beyond the longest observed stock CRZ_INFO gap (106 ms)
RADAR_CONFIRM_SILENCE = 25  # 250 ms before permitting engagement after the positive response
RADAR_KEEPALIVE_STEP = 50  # 2 Hz
RADAR_REQUEST_TIMEOUT = 100  # 1 s; the radar normally answers within 10 ms


def radar_session_request(session: uds.SESSION_TYPE) -> CanData:
  return CanData(RADAR_ADDR, bytes([2, uds.SERVICE_TYPE.DIAGNOSTIC_SESSION_CONTROL, session, 0, 0, 0, 0, 0]), RADAR_BUS)


class RadarSession:
  def __init__(self):
    self.request_frame = None
    self.restore_until = 0
    self.acknowledged = False
    self.replacing = False
    self.restoring = False
    self.failed = False

  def update(self, frame, *, parked, stock_engaged, camera_ready, bus_healthy, radar_age, response):
    if self.restore_until:
      self.acknowledged |= response is True
      self.restoring = self.acknowledged and radar_age >= 5 and frame < self.restore_until
      if (self.acknowledged and radar_age == 0) or frame >= self.restore_until:
        self.restore_until = 0
    elif self.replacing:
      if radar_age == 0:
        # Yield immediately to stock if it resumes broadcasting.
        self.replacing = False
        self.failed = True
      elif bus_healthy and frame % RADAR_KEEPALIVE_STEP == 0:
        return make_tester_present_msg(RADAR_ADDR, RADAR_BUS, suppress_response=True)
    elif self.request_frame is not None:
      if response is not None:
        self.acknowledged = response
      if not (parked and camera_ready and bus_healthy) or stock_engaged or response is False or \
         frame - self.request_frame >= RADAR_REQUEST_TIMEOUT:
        self.request_frame = None
        self.restore_until = frame + RADAR_REQUEST_TIMEOUT
        self.failed = True
        return radar_session_request(uds.SESSION_TYPE.DEFAULT)
      if self.acknowledged and radar_age >= 5:
        # Replace the radar promptly after the acknowledgment. Engagement has a longer guard.
        self.request_frame = None
        self.replacing = True
      elif not self.acknowledged and (frame - self.request_frame) % RADAR_KEEPALIVE_STEP == 0:
        return radar_session_request(uds.SESSION_TYPE.PROGRAMMING)
    elif not self.failed and parked and not stock_engaged and camera_ready and bus_healthy and radar_age < RADAR_STOCK_FRESH:
      # Mazda radar rejects CommunicationControl (UDS 0x28). The programming session silences it,
      # including AEB and FCW. Require a live stock radar before requesting ownership.
      self.request_frame = frame
      return radar_session_request(uds.SESSION_TYPE.PROGRAMMING)

    return None
