#include "IMU.h"

const float sensorRate = 104.0f;

bool IMUManager::begin() {

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);

  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);

  if (!IMU.begin()) {
    //RED for error
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);

    return false;
  }

  if (!_mag.begin_I2C()) {
    // RED for error
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);

    return false;
  }

  // BLUE for calibrating gyro
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, LOW);

  _mag.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  _mag.setDataRate(LIS3MDL_DATARATE_80_HZ);
  _mag.setRange(LIS3MDL_RANGE_4_GAUSS);

  _filter.begin(sensorRate);

  delay(5000);

  calibrateGyro();

  // YELLOW for Attitude Calibration
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_GREEN, LOW);
  digitalWrite(LED_BLUE, HIGH);

  for(int i = 0; i < 3500; i++){
    update();
    delay(5);
  }

  calibrateAttitude();

  // GREEN for IMU Calibrated
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, LOW);
  digitalWrite(LED_BLUE, HIGH);

  return true;
}

//============= GYRO CALIBRATION ================

void IMUManager::calibrateGyro(){
  const int samples = 1000;
  
  float sumX = 0.0f;
  float sumY = 0.0f;
  float sumZ = 0.0f;

  int collected = 0;

  while (collected < samples){
    if(IMU.gyroscopeAvailable()){
      float gx, gy, gz;
      IMU.readGyroscope(gx, gy, gz);

      sumX += gx;
      sumY += gy;
      sumZ += gz;

      collected++;
    }
    delay(2);
  }

  _gyroXOffset = sumX / collected;
  _gyroYOffset = sumY / collected;
  _gyroZOffset = sumZ / collected;
}

//============= ATTITUDE CALIBRATION ================

void IMUManager::calibrateAttitude(){
  const int samples = 500;

  float rollSum = 0.0f;
  float pitchSum = 0.0f;

  int collected = 0;

  while(collected < samples){
    if (update()){
      rollSum += _filter.getRoll();
      pitchSum += _filter.getPitch();

      collected++;
    }
    delay(10);
  }

  float averageRoll = rollSum / collected;
  float averagePitch = pitchSum / collected;

  _rollOffset = -averageRoll;
  _pitchOffset = -averagePitch;

  _roll = 0.0f;
  _pitch = 0.0f;
}

//============= SENSOR UPDATE ================
bool IMUManager::update() {

  if (!(IMU.accelerationAvailable() && IMU.gyroscopeAvailable())) {
    return false;
  }

  sensors_event_t magEvent;
  _mag.getEvent(&magEvent);

  _xMag = magEvent.magnetic.x;
  _yMag = magEvent.magnetic.y;
  _zMag = magEvent.magnetic.z;

  IMU.readAcceleration(_xAcc, _yAcc, _zAcc);

  IMU.readGyroscope(_xGyro, _yGyro, _zGyro);

  float correctedGyroX = _xGyro - _gyroXOffset;
  float correctedGyroY = _yGyro - _gyroYOffset;
  float correctedGyroZ = _zGyro - _gyroZOffset;

  _filter.update(
    correctedGyroX, correctedGyroY, correctedGyroZ,
    _xAcc, _yAcc, _zAcc,
    _xMag, _yMag, _zMag
  );

  _roll = _filter.getRoll() + _rollOffset;
  _pitch = _filter.getPitch() + _pitchOffset;
  _yaw = _filter.getYaw();

  return true;
}

float IMUManager::getRoll() {
  return _roll;
}

float IMUManager::getPitch() {
  return _pitch;
}

float IMUManager::getYaw() {
  return _yaw;
}

float IMUManager::getGyroX() {
  return _xGyro - _gyroXOffset;
}

float IMUManager::getGyroY() {
  return _yGyro - _gyroYOffset;
}

float IMUManager::getGyroZ() {
  return _zGyro - _gyroZOffset;
}