#include "IMU.h"

const float sensorRate = 104.0f;

bool IMUManager::begin() {

  if (!IMU.begin()) {
    return false;
  }

  if (!_mag.begin_I2C()) {
    return false;
  }

  _mag.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  _mag.setDataRate(LIS3MDL_DATARATE_80_HZ);
  _mag.setRange(LIS3MDL_RANGE_4_GAUSS);

  _filter.begin(sensorRate);

  return true;
}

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

  _filter.update(
    _xGyro, -_yGyro, -_zGyro,
    _xAcc, -_yAcc, -_zAcc,
    _xMag, -_yMag, -_zMag
  );

  _roll = _filter.getRoll();
  _pitch = _filter.getPitch();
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
  return _xGyro;
}

float IMUManager::getGyroY() {
  return _yGyro;
}

float IMUManager::getGyroZ() {
  return _zGyro;
}