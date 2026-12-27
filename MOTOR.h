#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include <Deneyap_Servo.h>

class MOTOR {
  private:
    ESC _esc;

    int _pin;
    int _channel;

    const int _lowPulse = 1000;
    const int _highPulse = 2000;

    const int _ESCRESOLUTION = 12; // 12-bit resolution
    const int _ESCFREQ = 50; // 50 Hz frequency
    const int _ESCMIN = 0; // low duty of 0
    const int _ESCMAX = 255; // high duty of 255

    bool _isInitialized = false;

  public:
    // Constructor: initialized when creating the object
    MOTOR(int motorPin, int channel);

    bool begin();
    bool arm();

    void setThrottle(int pwm);
    void stop();
};

#endif