#ifndef SAFETY_CAN_H
#define SAFETY_CAN_H

#include <stdint.h>

static const uint8_t dlc_to_len[] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

#define CANPACKET_DATA_SIZE_MAX 64U

// The bytes that panda and its host exchange have a layout of their own, see panda's board/can.h
typedef struct {
  unsigned int addr : 29;
  unsigned int bus : 3;
  unsigned char fd : 1;
  unsigned char data_len_code : 4;  // lookup length with dlc_to_len
  unsigned char rejected : 1;
  unsigned char returned : 1;
  unsigned char extended : 1;
  uint8_t checksum;
  uint8_t data[CANPACKET_DATA_SIZE_MAX];
} CANPacket_t;

static inline uint32_t GET_LEN(const CANPacket_t *msg) {
  return dlc_to_len[msg->data_len_code];
}

#endif
