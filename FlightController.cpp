#include "FlightController.h"

FlightController::FlightController(UDPRECEIVER& controller)
  : _controller(controller),
    _rollAnglePID(6.0f, 0.0f, 0.0f),
    _pitchAnglePID(6.0f, 0.0f, 0.0f),

    _rollRatePID(0.7f, 0.0f, 0.0f),
    _pitchRatePID(0.7f, 0.0f, 0.0f),
    _yawRatePID(0.0f, 0.0f, 0.0f),

    frontLeft(D8, 0),
    frontRight(D6, 1),
    backLeft(D4, 2),
    backRight(D2, 3)
{}

bool FlightController::begin() {
  Serial.begin(230400);

  bool fl = frontLeft.begin();
  bool fr = frontRight.begin();
  bool bl = backLeft.begin();
  bool br = backRight.begin();

  if (!fl || !fr || !bl || !br) {
    Serial.println("[ERROR] Motor initialization failed.");
    return false;
  }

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

  float rollRateSetpoint = constrain(_rollAnglePID.calculate(_setpoint.roll, _attitude.roll, dt), -180.0f, 180.0f);
  float pitchRateSetpoint = constrain(_pitchAnglePID.calculate(_setpoint.pitch, _attitude.pitch, dt), -180.0f, 180.0f);

  _output.roll = _rollRatePID.calculate(rollRateSetpoint, _attitude.gyroX, dt);
  _output.pitch = _pitchRatePID.calculate(pitchRateSetpoint, _attitude.gyroY, dt);
  _output.yaw = _yawRatePID.calculate(_setpoint.yawRate, _attitude.gyroZ, dt);

  _lastUpdateTime = currentTime;

  static uint32_t lastPrint = 0;

  if (millis() - lastPrint >= 200 && DEBUG) {   // 10 Hz
    lastPrint = millis();

    Serial.print(rollRateSetpoint);
    Serial.print(",");
    Serial.print(pitchRateSetpoint);
    Serial.print(",");
    Serial.print(_output.roll);
    Serial.print(",");
    Serial.print(_output.pitch);
    Serial.print(",");
    Serial.println(_output.yaw);
  }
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

  _motorOutput.frontLeft = 1000;
  _motorOutput.frontRight = 1000;
  _motorOutput.backLeft = 1000;
  _motorOutput.backRight = 1000;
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

  static bool redState = false;
  static uint32_t lastBlink = 0;

  if(_state == DroneState::ARMED){
    if (millis() - lastBlink >= 500){
      lastBlink = millis();
      redState = !redState;

      digitalWrite(LED_RED, redState ? LOW : HIGH);
      digitalWrite(LED_GREEN, HIGH);
      digitalWrite(LED_BLUE, HIGH);
    }
  } else {
    redState = false;

    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
  }
}

void FlightController::updatePIDGains(){
    const PIDPacket& packet = _controller.getPIDPacket();

    _rollAnglePID.setGains(
        packet.rollAngle_kp,
        packet.rollAngle_ki,
        packet.rollAngle_kd);

    _rollRatePID.setGains(
        packet.rollRate_kp,
        packet.rollRate_ki,
        packet.rollRate_kd);

    _pitchAnglePID.setGains(
        packet.pitchAngle_kp,
        packet.pitchAngle_ki,
        packet.pitchAngle_kd);

    _pitchRatePID.setGains(
        packet.pitchRate_kp,
        packet.pitchRate_ki,
        packet.pitchRate_kd);

    _yawRatePID.setGains(
        packet.yawRate_kp,
        packet.yawRate_ki,
        packet.yawRate_kd);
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

  if (!_imu.update())
    return;
    
  //Collecting IMU Data
  updateAttitude();

  static uint32_t lastTelemetry = 0;

  if (millis() - lastTelemetry >= 100) {
    lastTelemetry = millis();

    _controller.sendTelemetry(
      static_cast<uint8_t>(_state),
      _attitude.roll,
      _attitude.pitch,
      _attitude.yaw,
      _attitude.gyroX,
      _attitude.gyroY,
      _attitude.gyroZ,
      _motorOutput.frontLeft,
      _motorOutput.frontRight,
      _motorOutput.backLeft,
      _motorOutput.backRight
    );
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
    _rollAnglePID.reset();
    _pitchAnglePID.reset();

    _rollRatePID.reset();
    _pitchRatePID.reset();
    _yawRatePID.reset();

    return;
  }

  /////////// PID Tuning Safety Feature ///////////
  const float MAX_SAFE_ANGLE = 60.0f;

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

    /*Serial.print(_attitude.roll);
    Serial.print(",");
    Serial.print(_attitude.pitch);
    Serial.print(",");
    Serial.println(_attitude.yaw);*/

    /*Serial.print(_motorOutput.frontLeft);
    Serial.print(",");
    Serial.print(_motorOutput.frontRight);
    Serial.print(",");
    Serial.print(_motorOutput.backLeft);
    Serial.print(",");
    Serial.println(_motorOutput.backRight);*/
  }
}