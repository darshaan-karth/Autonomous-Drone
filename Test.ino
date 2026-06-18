#include "IMU.h"
#include "PID.h"

IMUManager imu;
PID yawPID(4.0f, 0.1f, 0.05f);
PID pitchPID(4.0f, 0.1f, 0.05f);
PID rollPID(4.0f, 0.1f, 0.05f);

void setup() {
  Serial.begin(115200);

  if(!imu.begin()){
    Serial.println("IMU initialization failed!");
    while (true);
  }

  Serial.println("IMU ready!");
}

void loop() {
  if (imu.update()){

    Serial.print("Yaw: ");
    Serial.print(imu.getYaw());

    Serial.print(" Pitch: ");
    Serial.print(imu.getPitch());

    Serial.print(" Roll: ");
    Serial.println(imu.getRoll());

  }
}
