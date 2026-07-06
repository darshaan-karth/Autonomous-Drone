#include "UDPReceiver.h"

bool UDPRECEIVER::begin() {

  WiFi.begin(_ssid, _password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }

  _udp.begin(_localPort);

  _lastPacketTime = millis();
  return true;
}

bool UDPRECEIVER::isConnected() {
  return (millis() - _lastPacketTime) <= _connectionTimeout;
}

bool UDPRECEIVER::update() {
    int packetSize = _udp.parsePacket();

    // No packet available
    if (packetSize == 0)
        return false;

    // Wrong packet size
    if (packetSize != sizeof(ControllerPacket))
        return false;

    int bytesRead = _udp.read(
        (uint8_t*)&_packet,
        sizeof(ControllerPacket)
    );

    // Read failed
    if (bytesRead != sizeof(ControllerPacket))
        return false;

    // Wrong protocol
    if (_packet.magic != CONTROLLER_PACKET_MAGIC)
        return false;
    
    _lastPacketTime = millis();
    return true;
}

const ControllerPacket& UDPRECEIVER::getPacket() {

    return _packet;
}