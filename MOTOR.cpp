#include "MOTOR.h"

// Constructor implementation
MOTOR::MOTOR(int motorPin, int channel) {
  _pin = motorPin;
  _channel = channel;
}

bool MOTOR::begin() {

  if (!_isInitialized){
    _esc.attach(_pin, _channel, _ESCFREQ, _ESCRESOLUTION);
    _isInitialized = true;
  }

  return _isInitialized;
}

bool MOTOR::arm() {
  if (!_isInitialized)
    return false;

  setThrottle(_lowPulse);
  return true;
}

void MOTOR::setThrottle(int pwm) {
  if (!_isInitialized) 
    return;
  
  pwm = constrain(pwm, _lowPulse, _highPulse);
  int escValue = map(pwm, _lowPulse, _highPulse, _ESCMIN, _ESCMAX);

  _esc.write(escValue);
}

void MOTOR::stop() {
  if (!_isInitialized) 
    return;

  setThrottle(_lowPulse);
} 