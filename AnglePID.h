#ifndef ANGLEPID_H
#define ANGLEPID_H

#include <Arduino.h>

class AnglePID {
  private:
    // Variable to store the PID constants
    float _kP;
    float _kI;
    float _kD;

    float _integral;
    //float _previousError;

  public:
    // Constructor: initialized when creating the object
    AnglePID(float kP, float kI, float kD);

    // Public methods
    float calculate(
      float setpoint,
      float angle,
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