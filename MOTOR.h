#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include <ESP32Servo.h>

class MOTOR {
  private:
    Servo _esc;
    int _pin;

    const int _lowPulse = 1000;
    const int _highPulse = 2000;
    const int _periodHertz = 50;
    bool _isInitialized = false;

  public:
    // Constructor: initialized when creating the object
    MOTOR(int motorPin);

    bool begin();
    bool arm();
    void setThrottle(int pwm);
    void stop();
};

#endif