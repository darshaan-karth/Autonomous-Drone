#ifndef RATEPID_H
#define RATEPID_H

#include <Arduino.h>

class RatePID {
  private:
    // Variable to store the PID constants
    float _kP;
    float _kI;
    float _kD;

    float _integral;
    float _previousError;

  public:
    // Constructor: initialized when creating the object
    RatePID(float kP, float kI, float kD);

    // Public methods
    float calculate(
      float setpoint,
      float rate,
      float dt
    );

    void reset();

    void setGains(
      float kP,
      float kI,
      float kD
    );
};

#endif