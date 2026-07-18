#include "PID.h"

// Constructor implementation
PID::PID(float kP, float kI, float kD) {
  _kP = kP;
  _kI = kI;
  _kD = kD;

  _integral = 0.0f;
  _previousError = 0.0f;
}

float PID::calculate(float setpoint, float angle, float gyroRate, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }

  // Proportional Term
  float error = setpoint - angle;

  // Integral Term
  _integral += error * dt;
  _integral = constrain(_integral, -100.0f, 100.0f);

  // Derivative Term
  float derivative = gyroRate;

  // Final Output
  float output = (_kP * error) + (_kI * _integral) + (_kD * derivative);

  _previousError = error;

  return output; 
}

void PID::reset(){
  _integral = 0.0f;
  _previousError = 0.0f;
}

void PID::setGains(float kP, float kI, float kD){
  _kP = kP;
  _kI = kI;
  _kD = kD;

  reset();
}