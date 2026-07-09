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