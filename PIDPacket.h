#ifndef PIDPACKET_H
#define PIDPACKET_H

#include <Arduino.h>

#pragma pack(push, 1)

constexpr uint16_t PID_PACKET_MAGIC = 0xBEEF;

struct PIDPacket {
    uint16_t magic;

    // Roll Angle
    float rollAngle_kp;
    float rollAngle_ki;
    float rollAngle_kd;

    // Roll Rate
    float rollRate_kp;
    float rollRate_ki;
    float rollRate_kd;

    // Pitch Angle
    float pitchAngle_kp;
    float pitchAngle_ki;
    float pitchAngle_kd;

    // Pitch Rate
    float pitchRate_kp;
    float pitchRate_ki;
    float pitchRate_kd;

    // Yaw Rate
    float yawRate_kp;
    float yawRate_ki;
    float yawRate_kd;
};

#pragma pack(pop)

#endif