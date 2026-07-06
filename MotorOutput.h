#ifndef MOTOROUTPUT_H
#define MOTOROUTPUT_H

#include <Arduino.h>

struct MotorOutput {
    uint16_t frontLeft;
    uint16_t frontRight;
    uint16_t backLeft;
    uint16_t backRight;
};

#endif