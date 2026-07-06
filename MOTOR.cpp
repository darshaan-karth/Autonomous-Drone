#include "MOTOR.h"

// Constructor implementation
MOTOR::MOTOR(int motorPin) {
  _pin = motorPin;
}

bool MOTOR::begin() {

  if (!_isInitialized){
    _esc.setPeriodHertz(_periodHertz);
    _esc.attach(_pin, _lowPulse, _highPulse);
    
    _isInitialized = true;
  }

  return _isInitialized; 
}

bool MOTOR::arm() {
  if (!_isInitialized)
    return false;

  _esc.writeMicroseconds(_lowPulse);
  return true;
}

void MOTOR::setThrottle(int pwm) {
  if (!_isInitialized) {
    return;
  }
  
  pwm = constrain(pwm, _lowPulse, _highPulse);
  _esc.writeMicroseconds(pwm);
}

void MOTOR::stop() {
  if (!_isInitialized) {
    return;
  }

  _esc.writeMicroseconds(_lowPulse);
} 