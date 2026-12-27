#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Arduino_LSM6DSOX.h>
#include <Adafruit_LIS3MDL.h>
#include <MadgwickAHRS.h>

class IMUManager {
  private:
    Adafruit_LIS3MDL _mag;
    Madgwick _filter;

    float _roll;
    float _pitch;
    float _yaw;

    float _xAcc, _yAcc, _zAcc;
    float _xGyro, _yGyro, _zGyro;
    float _xMag, _yMag, _zMag;

     // Gyroscope zero offsets
    float _gyroXOffset = 0.0f;
    float _gyroYOffset = 0.0f;
    float _gyroZOffset = 0.0f;

    // Attitude zero offsets
    float _rollOffset = 0.0f;
    float _pitchOffset = 0.0f;

    void calibrateGyro();
    void calibrateAttitude();

  public:
    bool begin();
    bool update();

    float getRoll();
    float getPitch();
    float getYaw();

    float getGyroX();
    float getGyroY();
    float getGyroZ();
};

#endif