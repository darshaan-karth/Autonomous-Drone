#ifndef UDPRECEIVER_H
#define UDPRECEIVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "ControllerPacket.h"
#include "PIDPacket.h"
#include "AckPacket.h"

class UDPRECEIVER {
  private:
    WiFiUDP _udp;

    const char* _ssid = "dawn_spectrum";
    const char* _password = "25put#her3nx";

    const int _localPort = 4210;
    const int _ackPort = 4211;

    IPAddress _computerIP;

    unsigned long _lastPacketTime = 0;
    const unsigned long _connectionTimeout = 2000;
    
    bool _hasPIDUpdate = false;
    ControllerPacket _controllerPacket;
    PIDPacket _pidPacket;


  public:
    bool begin();
    bool update();
    bool isConnected();
    const ControllerPacket& getControllerPacket();

    const PIDPacket& getPIDPacket();
    bool hasPIDUpdate();
    void clearPIDUpdate();
    void sendPIDAck();
};

#endif