#include "UDPReceiver.h"
#include "FlightController.h"

UDPRECEIVER controller;
FlightController drone(controller);

void setup() {
  if (!drone.begin()) {
    while (true);
  }

  Serial.println("Setup Done!");
}

void loop() {
  drone.update();
}