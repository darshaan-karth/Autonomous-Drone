#ifndef MOTORMIXER_H
#define MOTORMIXER_H

#include <Arduino.h>
#include "MotorOutput.h"
#include "Setpoint.h"
#include "ControlOutput.h"

class MotorMixer {
  private:
    float _lowPulse = 1000.0;
    float _highPulse = 2000.0;

  public:
    MotorOutput calculate(
      const Setpoint& setpoint,
      const ControlOutput& controlOutput
    );
};

#endif