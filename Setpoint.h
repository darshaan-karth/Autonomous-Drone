#ifndef SETPOINT_H
#define SETPOINT_H

#include <Arduino.h>

struct Setpoint {
    uint16_t throttle;

    float roll;
    float pitch;
    float yawRate;

    uint8_t flags;
};

#endif