#ifndef PIDPACKET_H
#define PIDPACKET_H

#include <Arduino.h>

#pragma pack(push, 1)

constexpr uint16_t PID_PACKET_MAGIC = 0xBEEF;

struct PIDPacket {
    uint16_t magic;

    float roll_kp;
    float roll_ki;
    float roll_kd;

    float pitch_kp;
    float pitch_ki;
    float pitch_kd;
    
    float yaw_kp;
    float yaw_ki;
    float yaw_kd;
};

#pragma pack(pop)

#endif