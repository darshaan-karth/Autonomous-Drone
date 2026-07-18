#include "FlightController.h"

FlightController::FlightController(UDPRECEIVER& controller)
  : _controller(controller),
    _rollPID(5.0f, 0.0f, 0.0f),
    _pitchPID(5.0f, 0.0f, 0.0f),    
    _yawPID(0.0f, 0.0f, 0.0f),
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
  const ControllerPacket& packet = _controller.getControllerPacket();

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

  _output.roll = _rollPID.calculate(_setpoint.roll, _attitude.roll, _attitude.gyroX, dt);
  _output.pitch = _pitchPID.calculate(_setpoint.pitch, _attitude.pitch, _attitude.gyroY, dt);
  _output.yaw = _yawPID.calculate(_setpoint.yawRate, _attitude.gyroZ, 0.0f, dt);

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

void FlightController::updatePIDGains(){
    const PIDPacket& packet = _controller.getPIDPacket();

    Serial.println("Applying PID gains:");

    Serial.print("Roll: ");
    Serial.print(packet.roll_kp);
    Serial.print(", ");
    Serial.print(packet.roll_ki);
    Serial.print(", ");
    Serial.println(packet.roll_kd);

    Serial.print("Pitch: ");
    Serial.print(packet.pitch_kp);
    Serial.print(", ");
    Serial.print(packet.pitch_ki);
    Serial.print(", ");
    Serial.println(packet.pitch_kd);

    Serial.print("Yaw: ");
    Serial.print(packet.yaw_kp);
    Serial.print(", ");
    Serial.print(packet.yaw_ki);
    Serial.print(", ");
    Serial.println(packet.yaw_kd);

    _rollPID.setGains(
        packet.roll_kp,
        packet.roll_ki,
        packet.roll_kd
    );

    _pitchPID.setGains(
        packet.pitch_kp,
        packet.pitch_ki,
        packet.pitch_kd
    );

    _yawPID.setGains(
        packet.yaw_kp,
        packet.yaw_ki,
        packet.yaw_kd
    );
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
    if(!_controller.hasPIDUpdate()){
      updateSetpoint();
    }
  }
  
  updateState();

  if(_controller.hasPIDUpdate()){
    if(_state == DroneState::DISARMED){
      updatePIDGains();
      _controller.clearPIDUpdate();
      _controller.sendPIDAck();
      
      Serial.println("PID Updated Successfully");
    } else {
      Serial.println("PID update rejected: Drone armed");
      _controller.clearPIDUpdate();
    }
  }

  bool isArmed = (_state == DroneState::ARMED);

  if (isArmed && !_wasArmed) {
    armMotors();
    _wasDisarmed = false;
  }

  _wasArmed = isArmed;

  if (!isArmed){
    if (!_wasDisarmed){
      Serial.println("[DISARMED]");
      _wasDisarmed = true;
    }

    stopMotors();
    _rollPID.reset();
    _pitchPID.reset();
    _yawPID.reset();

    return;
  }

  if (!_imu.update())
    return;
    
  //Collecting IMU Data
  updateAttitude();

  /////////// PID Tuning Safety Feature ///////////
  const float MAX_SAFE_ANGLE = 30.0f;

  if (abs(_attitude.roll) > MAX_SAFE_ANGLE || abs(_attitude.pitch) > MAX_SAFE_ANGLE)
  {
      Serial.println("[EMERGENCY] Excessive tilt!");

      _state = DroneState::DISARMED;

      if (!_wasDisarmed){
        Serial.println("[DISARMED]");
        _wasDisarmed = true;
      }

      stopMotors();

      return;
  }
  /////////// PID Tuning Safety Feature ///////////
  
  //Updating Control Output
  updatePID();

  //Updating Motor PWM
  updateMotorMixer();

  //Updating Motors
  updateMotors();

  static uint32_t lastPrint = 0;

  if (millis() - lastPrint >= 200 && DEBUG) {   // 10 Hz
    lastPrint = millis();

    //Serial.print(_setpoint.flags);
    //Serial.print(",");
    Serial.print(_motorOutput.frontLeft);
    Serial.print(",");
    Serial.print(_motorOutput.frontRight);
    Serial.print(",");
    Serial.print(_motorOutput.backLeft);
    Serial.print(",");
    Serial.println(_motorOutput.backRight);
    /*Serial.print(",");
    Serial.print(_setpoint.roll);
    Serial.print(",");
    Serial.print(_attitude.roll);
    Serial.print(",");
    Serial.print(_setpoint.roll - _attitude.roll);
    Serial.print(",");
    Serial.println(_output.roll);*/
  }
}