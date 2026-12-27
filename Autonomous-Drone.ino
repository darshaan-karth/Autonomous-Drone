/*#include "MOTOR.h"

MOTOR frontLeft(D8, 0);
MOTOR frontRight(D6, 1);
MOTOR backLeft(D4, 2);
MOTOR backRight(D2, 3);

void setup()
{
  Serial.begin(115200);

  delay(10000);

  frontLeft.begin();
  frontRight.begin();
  backLeft.begin();
  backRight.begin();

  Serial.println("Upload complete.");
  Serial.println("Connect battery now.");

  frontLeft.setThrottle(2000);
  frontRight.setThrottle(2000);
  backLeft.setThrottle(2000);
  backRight.setThrottle(2000);

  delay(5000);

  Serial.println("Sending minimum throttle.");

  frontLeft.setThrottle(1000);
  frontRight.setThrottle(1000);
  backLeft.setThrottle(1000);
  backRight.setThrottle(1000);

  Serial.println("Calibration complete.");
}

void loop()
{  
}*/

#include "UDPReceiver.h"
#include "FlightController.h"

UDPRECEIVER controller;
FlightController drone(controller);

void setup() {
  if (!drone.begin()) {
    while (true);
  }

  Serial.println("Setup Done!");
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  drone.update();
}