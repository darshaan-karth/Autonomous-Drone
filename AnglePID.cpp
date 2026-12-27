#include "AnglePID.h"

// Constructor implementation
AnglePID::AnglePID(float kP, float kI, float kD) {
  _kP = kP;
  _kI = kI;
  _kD = kD;

  _integral = 0.0f;
  //_previousError = 0.0f;
}

float AnglePID::calculate(float setpoint, float angle, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }

  // Proportional Term
  float error = setpoint - angle;

  // Integral Term
  _integral += error * dt;
  _integral = constrain(_integral, -100.0f, 100.0f);

  // Derivative Term
  //float derivative = (error - _previousError) / dt;

  // Final Output
  float output = (_kP * error) + (_kI * _integral);

  //_previousError = error;

  return output; 
}

void AnglePID::reset(){
  _integral = 0.0f;
  //_previousError = 0.0f;
}

void AnglePID::setGains(float kP, float kI, float kD){
  _kP = kP;
  _kI = kI;
  _kD = kD;

  reset();
}