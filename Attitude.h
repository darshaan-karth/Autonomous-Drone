#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <Arduino.h>

struct Attitude {
    float roll;
    float pitch;
    float yaw;

    float gyroX;
    float gyroY;
    float gyroZ;
};

#endif