#ifndef MOTORMIXER_H
#define MOTORMIXER_H

#include <Arduino.h>
#include "MotorOutput.h"
#include "Setpoint.h"
#include "ControlOutput.h"

class MotorMixer {
  public:
    MotorOutput calculate(
      const Setpoint& setpoint,
      const ControlOutput& controlOutput
    );
};

#endif