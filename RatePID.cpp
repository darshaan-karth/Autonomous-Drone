#include "RatePID.h"

// Constructor implementation
RatePID::RatePID(float kP, float kI, float kD) {
  _kP = kP;
  _kI = kI;
  _kD = kD;

  _integral = 0.0f;
  _previousError = 0.0f;
}

float RatePID::calculate(float setpoint, float rate, float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }

  // Proportional Term
  float error = setpoint - rate;

  // Integral Term
  _integral += error * dt;
  _integral = constrain(_integral, -50.0f, 50.0f);

  // Derivative Term
  float derivative = (error - _previousError) / dt;

  // Final Output
  float output = (_kP * error) + (_kI * _integral) + (_kD * derivative);

  _previousError = error;

  return output; 
}

void RatePID::reset(){
  _integral = 0.0f;
  _previousError = 0.0f;
}

void RatePID::setGains(float kP, float kI, float kD){
  _kP = kP;
  _kI = kI;
  _kD = kD;

  reset();
}