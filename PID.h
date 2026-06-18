#ifndef PID_H
#define PID_H

#include <Arduino.h>

class PID {
  private:
    // Variable to store the PID constants
    float _kP;
    float _kI;
    float _kD;

    float _integral;
    float _previousError;

  public:
    // Constructor: initialized when creating the object
    PID(float kP, float kI, float kD);

    // Public methods
    float calculate(
      float setpoint,
      float measurement,
      float dt
    );

    void reset();
};

#endif