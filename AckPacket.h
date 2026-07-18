#ifndef ACKPACKET_H
#define ACKPACKET_H

#include <Arduino.h>

constexpr uint16_t ACK_PACKET_MAGIC = 0xBEEF;

enum AckType : uint8_t {
    ACK_PID_UPDATE = 1
};

enum AckStatus : uint8_t {
    ACK_SUCCESS = 0,
    ACK_FAILED = 1
};

struct __attribute__((packed)) AckPacket {

    uint16_t magic;

    uint8_t type;

    uint8_t status;
};

#endif