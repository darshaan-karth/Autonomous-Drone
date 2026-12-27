#ifndef FLIGHTCONTROLLER_H
#define FLIGHTCONTROLLER_H

#include <Arduino.h>

#include "UDPReceiver.h"
#include "MOTOR.h"
#include "IMU.h"
#include "AnglePID.h"
#include "RatePID.h"

#include "DroneState.h"
#include "Setpoint.h"
#include "Attitude.h"
#include "ControlOutput.h"
#include "MotorMixer.h"
#include "MotorOutput.h"

class FlightController {
  private:
    UDPRECEIVER& _controller;
    IMUManager _imu;

    MotorMixer _motorMixer;
    MotorOutput _motorOutput;
    
    AnglePID _rollAnglePID;
    AnglePID _pitchAnglePID;

    RatePID _rollRatePID;
    RatePID _pitchRatePID;
    RatePID _yawRatePID;

    MOTOR frontLeft;
    MOTOR frontRight;
    MOTOR backRight;
    MOTOR backLeft;

    DroneState _state = DroneState::DISARMED;
    bool _wasArmed = false;
    bool _wasDisarmed = true;
    
    static constexpr bool DEBUG = false;

    Setpoint _setpoint;
    Attitude _attitude;
    ControlOutput _output;

    uint32_t _lastUpdateTime = 0;

    static constexpr uint32_t LOOP_PERIOD_US = 1000000 / 208; //4808 us
    uint32_t _lastLoopTime = 0;

    void updateSetpoint();
    void updateAttitude();
    void updatePID();
    void updateMotorMixer();
    void updateMotors();
    void updateState();

    void stopMotors();
    void armMotors();

    void updatePIDGains();
  
  public:
    FlightController(UDPRECEIVER& controller);

    bool begin();
    void update();
};

#endif