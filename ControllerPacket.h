#ifndef CONTROLLERPACKET_H
#define CONTROLLERPACKET_H

#include <Arduino.h>

#pragma pack(push, 1)

constexpr uint16_t CONTROLLER_PACKET_MAGIC = 0xBEEF;
constexpr uint8_t FLAG_ARM = 0x01;
constexpr uint8_t FLAG_FAILSAFE = 0x02;

struct ControllerPacket {
    uint16_t magic;
    uint16_t throttle;

    float roll;
    float pitch;
    float yawRate;

    uint8_t flags;
};

#pragma pack(pop)

#endif