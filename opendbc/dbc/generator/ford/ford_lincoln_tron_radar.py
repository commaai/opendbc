#!/usr/bin/env python3

# The front radar's pair with the camera on TRON (panda bus 1), all CAN FD: the radar's frames the stand-in sends,
# and the camera's three frames they follow. Checked against a 2026 F-150's logged frames; the names are ours where
# the layout has no known name. 0x105 and 0x109 (not sent by the stand-in), 0x500 (never sent) and the
# diagnostic ids are left out

HEADER = """VERSION ""


NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    CAT_DEF_
    CAT_
    FILTER
    BA_DEF_DEF_
    EV_DATA_
    ENVVAR_DATA_
    SGTYPE_
    SGTYPE_VAL_
    BA_DEF_SGTYPE_
    BA_SGTYPE_
    SIG_TYPE_REF_
    VAL_TABLE_
    SIG_GROUP_
    SIG_VALTYPE_
    SIGTYPE_VALTYPE_
    BO_TX_BU_
    BA_DEF_REL_
    BA_REL_
    BA_DEF_DEF_REL_
    BU_SG_REL_
    BU_EV_REL_
    BU_BO_REL_
    SG_MUL_VAL_

BS_:

BU_: IPMA MRR

"""

DETECTION_FIELDS = [  # name, start bit in the slot, size, factor, offset, unit
  ('CAN_DET_VALID_LEVEL', 0, 1, 1, 0, ''),
  ('CAN_DET_AMPLITUDE', 7, 7, 1, -64, 'dBsm'),
  ('CAN_DET_RANGE_RATE', 15, 14, 0.015625, -128, 'm/s'),
  ('CAN_SCAN_INDEX_2LSB', 17, 2, 1, 0, ''),
  ('CAN_DET_RANGE', 31, 14, 0.015625, 0, 'm'),
  ('CAN_DET_CONFID_AZIMUTH', 33, 2, 1, 0, ''),
  ('CAN_DET_AZIMUTH', 47, 14, 0.0003834, -3.1416, 'rad'),
  ('CAN_DET_ND_TARGET', 48, 1, 1, 0, ''),
  ('CAN_DET_HOST_VEH_CLUTTER', 49, 1, 1, 0, ''),
  ('CAN_DET_SUPER_RES_TARGET', 56, 1, 1, 0, ''),
  ('CAN_DET_SECOND_ANGLE', 63, 7, 0.002748, -0.1745, 'rad'),
  ('CAN_DET_FLAG_64', 64, 1, 1, 0, ''),
]
DETECTION_SLOT_BITS = 72  # 9 bytes a slot, 6 slots a frame (2 in the last one)
DETECTION_FRAMES = 22  # 0x120-0x135

RADAR_PAIR_MESSAGES = '''BO_ 4 IPMA_Radar_Clock: 8 IPMA
 SG_ Clock_Index : 23|16@0+ (1,0) [0|65535] "" MRR
 SG_ Clock_Time : 39|32@0+ (1,0) [0|4294967295] "us" MRR

BO_ 271 IPMA_Radar_HostMotion: 16 IPMA
 SG_ HostMotion_1 : 7|16@0- (1,0) [-32768|32767] "" MRR
 SG_ HostMotion_2 : 23|16@0- (1,0) [-32768|32767] "" MRR
 SG_ HostMotion_3 : 39|16@0+ (1,0) [0|65535] "" MRR
 SG_ HostMotion_4 : 55|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_5 : 63|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_6 : 71|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_7 : 79|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_8 : 87|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_9 : 95|8@0+ (1,0) [0|255] "" MRR
 SG_ HostMotion_10 : 103|8@0+ (1,0) [0|255] "" MRR

BO_ 513 IPMA_Radar_Motion: 8 IPMA
 SG_ YawRate : 7|13@0+ (0.03125,-100) [-100|155.96875] "" MRR
 SG_ YawRate_Qf : 9|2@0+ (1,0) [0|3] "" MRR
 SG_ Motion_Third : 23|10@0+ (0.03125,-16) [-16|15.96875] "" MRR
 SG_ Motion_Factor : 39|16@0+ (3.05e-06,0.9) [0.9|1.1] "" MRR
 SG_ Speed : 55|14@0+ (0.01,0) [0|163.83] "m/s" MRR
 SG_ Speed_Qf : 57|2@0+ (1,0) [0|3] "" MRR

BO_ 33 MRR_Status_21: 16 MRR
 SG_ Status21_1 : 7|64@0+ (1,0) [0|1.8446744e+19] "" IPMA
 SG_ Status21_2 : 71|64@0+ (1,0) [0|1.8446744e+19] "" IPMA

BO_ 34 MRR_Status_22: 16 MRR
 SG_ Status22_1 : 7|64@0+ (1,0) [0|1.8446744e+19] "" IPMA
 SG_ Status22_2 : 71|64@0+ (1,0) [0|1.8446744e+19] "" IPMA

BO_ 35 MRR_Status_23: 8 MRR
 SG_ Status23_24 : 24|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_25 : 25|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_26 : 26|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_27 : 27|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_28 : 28|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_29 : 29|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status23_39 : 39|8@0+ (1,0) [0|255] "" IPMA
 SG_ Status23_47 : 47|8@0+ (1,0) [0|255] "" IPMA

BO_ 256 MRR_Status_Format: 8 MRR
 SG_ Detection_Format : 7|8@0+ (1,0) [0|255] "" IPMA
 SG_ Format_15 : 15|8@0+ (1,0) [0|255] "" IPMA
 SG_ Format_23 : 23|8@0+ (1,0) [0|255] "" IPMA
 SG_ Format_Version : 31|16@0+ (1,0) [0|65535] "" IPMA

BO_ 257 MRR_Status: 32 MRR
 SG_ Status_0 : 0|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status_1 : 1|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status_2 : 2|1@0+ (1,0) [0|1] "" IPMA
 SG_ Radar_Not_Operational : 6|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status_7 : 7|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status_8 : 8|1@0+ (1,0) [0|1] "" IPMA
 SG_ Status_23 : 23|1@0+ (1,0) [0|1] "" IPMA

BO_ 264 MRR_Status_SwVersion: 32 MRR

BO_ 266 MRR_Status_Identification: 64 MRR

BO_ 416 MRR_Header_Detections: 8 MRR
 SG_ CAN_LOOK_INDEX : 7|16@0+ (1,0) [0|65535] "" IPMA
 SG_ CAN_LOOK_ID : 23|3@0+ (1,0) [0|7] "" IPMA
 SG_ CAN_SCAN_INDEX : 31|16@0+ (1,0) [0|65535] "" IPMA
 SG_ CAN_NUMBER_OF_DET : 47|8@0+ (1,0) [0|255] "" IPMA

BO_ 417 MRR_Header_Timestamps: 8 MRR
 SG_ CAN_MEAS_TIME_STAMP : 7|32@0+ (1,0) [0|4294967295] "us" IPMA
 SG_ CAN_TIME_SINCE_MEAS : 39|11@0+ (0.1,0) [0|204.7] "ms" IPMA
 SG_ CAN_RESYNC_COUNT : 55|16@0+ (1,0) [0|65535] "" IPMA

BO_ 418 MRR_Header_Alignment: 8 MRR
 SG_ CAN_AUTO_ALIGN_HANGLE : 7|10@0+ (1,0) [0|1023] "" IPMA
 SG_ CAN_AUTO_ALIGN_HANGLE_REF : 11|10@0+ (1,0) [0|1023] "" IPMA
 SG_ CAN_AUTO_ALIGN_HANGLE_QF : 13|2@0+ (1,0) [0|3] "" IPMA
 SG_ CAN_AUTO_ALIGN_VANGLE : 31|10@0+ (1,0) [0|1023] "" IPMA
 SG_ CAN_AUTO_ALIGN_VANGLE_REF : 35|10@0+ (1,0) [0|1023] "" IPMA
 SG_ CAN_AUTO_ALIGN_VANGLE_QF : 37|2@0+ (1,0) [0|3] "" IPMA
 SG_ CAN_ALIGNMENT_STATUS_1 : 51|4@0+ (1,0) [0|15] "" IPMA
 SG_ CAN_ALIGNMENT_STATE_1 : 55|3@0+ (1,0) [0|7] "" IPMA
 SG_ CAN_ALIGNMENT_STATUS_2 : 59|4@0+ (1,0) [0|15] "" IPMA
 SG_ CAN_ALIGNMENT_STATE_2 : 63|3@0+ (1,0) [0|7] "" IPMA

BO_ 419 MRR_Header_SensorCoverage: 8 MRR
 SG_ CAN_RANGE_COVERAGE : 7|16@0+ (0.0078125,0) [0|511.9921875] "m" IPMA
 SG_ CAN_COVERAGE_23 : 23|8@0+ (1,0) [0|255] "" IPMA
 SG_ CAN_DOPPLER_COVERAGE : 31|16@0+ (0.0078125,0) [0|511.9921875] "m/s" IPMA
 SG_ CAN_COVERAGE_47 : 47|8@0+ (1,0) [0|255] "" IPMA

BO_ 420 MRR_HostMotion_Echo: 16 MRR
 SG_ HostMotion_1 : 7|16@0+ (1,0) [0|65535] "" IPMA
 SG_ HostMotion_2 : 23|16@0+ (1,0) [0|65535] "" IPMA
 SG_ HostMotion_3 : 39|16@0+ (1,0) [0|65535] "" IPMA
 SG_ HostMotion_4 : 55|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_5 : 63|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_6 : 71|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_7 : 79|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_8 : 87|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_9 : 95|8@0+ (1,0) [0|255] "" IPMA
 SG_ HostMotion_10 : 103|8@0+ (1,0) [0|255] "" IPMA

BO_ 421 MRR_Motion_Echo: 8 MRR
 SG_ YawRate : 7|13@0+ (0.03125,-100) [-100|155.96875] "" IPMA
 SG_ YawRate_Qf : 9|2@0+ (1,0) [0|3] "" IPMA
 SG_ Motion_Third : 23|10@0+ (0.03125,-16) [-16|15.96875] "" IPMA
 SG_ Motion_25 : 25|2@0+ (1,0) [0|3] "" IPMA
 SG_ Speed : 39|14@0+ (0.01,0) [0|163.83] "m/s" IPMA
 SG_ Speed_Qf : 41|2@0+ (1,0) [0|3] "" IPMA

'''


def generate():
  parts = [HEADER, RADAR_PAIR_MESSAGES]
  for frame in range(DETECTION_FRAMES):
    slots = 6 if frame < DETECTION_FRAMES - 1 else 2
    parts.append(f'BO_ {0x120 + frame} MRR_Detection_{frame + 1:03d}: {64 if slots == 6 else 24} MRR\n')
    for slot in range(slots):
      for name, start, size, factor, offset, unit in DETECTION_FIELDS:
        lo, hi = offset, offset + factor * ((1 << size) - 1)
        parts.append(f' SG_ {name}_{frame + 1:02d}_{slot + 1:02d} : {start + DETECTION_SLOT_BITS * slot}|{size}@0+ ' +
                     f'({factor},{offset}) [{lo:g}|{hi:g}] "{unit}" IPMA\n')
    parts.append('\n')
  return {'ford_lincoln_tron_radar.dbc': ''.join(parts)}
