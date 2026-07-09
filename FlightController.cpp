#include "FlightController.h"

FlightController::FlightController(UDPRECEIVER& controller)
  : _controller(controller),
    _rollPID(0.5f, 0.0f, 0.02f),
    _pitchPID(0.5f, 0.0f, 0.02f),    
    _yawPID(0.5f, 0.0f, 0.00f),
    frontLeft(10),
    frontRight(17),
    backRight(9),
    backLeft(8)
{}

bool FlightController::begin() {
  Serial.begin(230400);

  frontLeft.begin();
  frontRight.begin();
  backLeft.begin();
  backRight.begin();

  if(!_controller.begin()){
    Serial.println("[ERROR] Controller initialization failed.");
    return false;
  }

  if(!_imu.begin()){
    Serial.println("[ERROR] IMU initialization failed.");
    return false;
  }

  _lastUpdateTime = micros();
  _lastLoopTime = micros();

  return true;
}

void FlightController::updateSetpoint() {
  const ControllerPacket& packet = _controller.getPacket();

  _setpoint.throttle = packet.throttle;
  _setpoint.roll = packet.roll;
  _setpoint.pitch = packet.pitch;
  _setpoint.yawRate = packet.yawRate;
  _setpoint.flags = packet.flags;
}

void FlightController::updateAttitude() {
  _attitude.roll = _imu.getRoll();
  _attitude.pitch = _imu.getPitch();
  _attitude.yaw = _imu.getYaw();

  _attitude.gyroX = _imu.getGyroX();
  _attitude.gyroY = _imu.getGyroY();
  _attitude.gyroZ = _imu.getGyroZ();
}

void FlightController::updatePID() {
  uint32_t currentTime = micros();
  float dt = (currentTime - _lastUpdateTime) / 1000000.0f;

  if (dt <= 0.0f)
    return;

  _output.roll = _rollPID.calculate(_setpoint.roll, _attitude.roll, dt);
  _output.pitch = _pitchPID.calculate(_setpoint.pitch, _attitude.pitch, dt);
  _output.yaw = _yawPID.calculate(_setpoint.yawRate, _attitude.gyroZ, dt);

  _lastUpdateTime = currentTime;
}

void FlightController::updateMotorMixer() {
  _motorOutput = _motorMixer.calculate(_setpoint, _output);
}

void FlightController::updateMotors() {
  frontLeft.setThrottle(_motorOutput.frontLeft);
  frontRight.setThrottle(_motorOutput.frontRight);
  backLeft.setThrottle(_motorOutput.backLeft);
  backRight.setThrottle(_motorOutput.backRight);
}

void FlightController::stopMotors() {
  frontLeft.setThrottle(1000);
  frontRight.setThrottle(1000);
  backLeft.setThrottle(1000);
  backRight.setThrottle(1000);
}

void FlightController::armMotors() {
  Serial.println("[ARM] Initializing ESCs...");

  frontLeft.setThrottle(1000);
  frontRight.setThrottle(1000);
  backLeft.setThrottle(1000);
  backRight.setThrottle(1000);

  Serial.println("[ARMED]");
}

void FlightController::updateState() {

  bool armCommand = (_setpoint.flags & FLAG_ARM);

  if (!_controller.isConnected()) {
    _state = DroneState::FAILSAFE;
    return;
  }

  if (!armCommand) {
    _state = DroneState::DISARMED;
    return;
  }

  if (armCommand && _setpoint.throttle <= 1000) {
    _state = DroneState::ARMED;
  }
}

void FlightController::update() {

  static bool led = false;
  static uint32_t lastBlink = 0;

  if (millis() - lastBlink >= 500) {
      lastBlink = millis();
      led = !led;
      digitalWrite(LED_BUILTIN, led);
  }

  uint32_t now = micros();

  if ((now - _lastLoopTime) < LOOP_PERIOD_US){
    return;
  }

  _lastLoopTime = now;

  if (_controller.update()){
    updateSetpoint();
  }

  updateState();

  bool isArmed = (_state == DroneState::ARMED);

  if (isArmed && !_wasArmed) {
    armMotors();
  }

  _wasArmed = isArmed;

  if (!isArmed){
    stopMotors();
    _rollPID.reset();
    _pitchPID.reset();
    _yawPID.reset();

    if(isArmed)
      Serial.println("[DISARMED]");

    return;
  }

  if (!_imu.update())
    return;
    
  //Collecting IMU Data
  updateAttitude();
  
  //Updating Control Output
  updatePID();

  //Updating Motor PWM
  updateMotorMixer();

  //Updating Motors
  updateMotors();

  static uint32_t lastPrint = 0;

  if (millis() - lastPrint >= 200) {   // 10 Hz
    lastPrint = millis();

    Serial.print("FLAG: ");
    Serial.print(_setpoint.flags);
    Serial.print(" | FL: ");
    Serial.print(_motorOutput.frontLeft);
    Serial.print(" | FR: ");
    Serial.print(_motorOutput.frontRight);
    Serial.print(" | BL: ");
    Serial.print(_motorOutput.backLeft);
    Serial.print(" | BR: ");
    Serial.println(_motorOutput.backRight);
  }
}