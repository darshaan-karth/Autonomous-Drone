#include "MOTOR.h"

MOTOR backLeft(8);
MOTOR backRight(9);
MOTOR frontLeft(10);
MOTOR frontRight(17);

void setup() {

  Serial.begin(115200);

  Serial.println("Arming All ESC...");

   //---------------INITIALIZING----------------

  if (!backLeft.begin()) {
    Serial.println("Back Left failed!");
    while (true);
  }

  if (!backRight.begin()) {
    Serial.println("Back Right failed!");
    while (true);
  }

  if (!frontLeft.begin()) {
    Serial.println("Front Left failed!");
    while (true);
  }

  if (!frontRight.begin()) {
    Serial.println("Front Right failed!");
    while (true);
  }

  //---------------ARMING----------------

  if (!backLeft.arm()) {
    Serial.println("Back Left failed to arm!");
    while (true);
  }

  if (!backRight.arm()) {
    Serial.println("Back Right failed to arm!");
    while (true);
  }

  if (!frontLeft.arm()) {
    Serial.println("Front Left failed to arm!");
    while (true);
  }

  if (!frontRight.arm()) {
    Serial.println("Front Right failed to arm!");
    while (true);
  }

  delay(8000);
}

void loop() {
  backLeft.setThrottle(1100);
  backRight.setThrottle(1100);
  frontLeft.setThrottle(1100);
  frontRight.setThrottle(1100);
}

/*#include "IMU.h"
#include "PID.h"
#include "ALTITUDE.h"

IMUManager imu;
ALTITUDE alt;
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

  if (!alt.begin()){
    Serial.println("Barometer initialization failed!");
    while (true);
  }

  Serial.println("Barometer ready!");
}

void loop() {
  if (imu.update()){

    Serial.print("Yaw: ");
    Serial.print(imu.getYaw());

    Serial.print(" Pitch: ");
    Serial.print(imu.getPitch());

    Serial.print(" Roll: ");
    Serial.print(imu.getRoll());

    Serial.print(" Altitude: ");
    Serial.println(alt.getRelativeAlt());
    
    delay(1000);
  }
}*/
