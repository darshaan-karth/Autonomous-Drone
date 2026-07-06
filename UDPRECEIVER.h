#ifndef UDPRECEIVER_H
#define UDPRECEIVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "ControllerPacket.h"


class UDPRECEIVER {
  private:
    WiFiUDP _udp;
    const char* _ssid = "dawn_spectrum";
    const char* _password = "25put#her3nx";
    const int _localPort = 4210;
    unsigned long _lastPacketTime = 0;
    const unsigned long _connectionTimeout = 2000;
    ControllerPacket _packet;

  public:
    bool begin();
    bool update();
    bool isConnected();
    const ControllerPacket& getPacket();
};

#endif