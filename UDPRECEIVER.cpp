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

    _computerIP = _udp.remoteIP();

    if (packetSize == sizeof(ControllerPacket)) {
        int bytesRead = _udp.read(
            (uint8_t*)&_controllerPacket,
            sizeof(ControllerPacket)
        );

        // Read failed
        if (bytesRead != sizeof(ControllerPacket))
            return false;

        // Wrong protocol
        if (_controllerPacket.magic != CONTROLLER_PACKET_MAGIC)
            return false;
        
        _lastPacketTime = millis();
        return true;

    } else if (packetSize == sizeof(PIDPacket)) {
        int bytesRead = _udp.read(
            (uint8_t*)&_pidPacket,
            sizeof(PIDPacket)
        );

        // Read failed
        if (bytesRead != sizeof(PIDPacket))
            return false;

        // Wrong protocol
        if (_pidPacket.magic != PID_PACKET_MAGIC)
            return false;

        _hasPIDUpdate = true;
        
        Serial.println("PID Packet Recieved");
        _lastPacketTime = millis();
        return true;

    } else {
        return false;
    }
}

const ControllerPacket& UDPRECEIVER::getControllerPacket() {
    return _controllerPacket;
}

const PIDPacket& UDPRECEIVER::getPIDPacket() {
    return _pidPacket;
}

bool UDPRECEIVER::hasPIDUpdate() {
    return _hasPIDUpdate;
}

void UDPRECEIVER::clearPIDUpdate() {
    _hasPIDUpdate = false;
}

void UDPRECEIVER::sendPIDAck() {
    AckPacket ack;

    ack.magic = ACK_PACKET_MAGIC;
    ack.type = ACK_PID_UPDATE;
    ack.status = ACK_SUCCESS;

    _udp.beginPacket(
        _computerIP,
        _ackPort
    );

    _udp.write(
        (uint8_t*)&ack,
        sizeof(ack)
    );

    _udp.endPacket();
}

void UDPRECEIVER::sendTelemetry(uint8_t state, float roll, float pitch, float yaw, float gyroX, float gyroY, float gyroZ, uint16_t frontLeft, uint16_t frontRight, uint16_t backLeft, uint16_t backRight) {
    TelemetryPacket tel;

    tel.magic = TELEMETRY_MAGIC;
    tel.type = TEL_UPDATE;

    tel.state = state;

    tel.roll = roll;
    tel.pitch = pitch;
    tel.yaw = yaw;

    tel.gyroX = gyroX;
    tel.gyroY = gyroY;
    tel.gyroZ = gyroZ;

    tel.frontLeft = frontLeft;
    tel.frontRight = frontRight;
    tel.backLeft = backLeft;
    tel.backRight = backRight;

    _udp.beginPacket(
        _computerIP,
        _ackPort
    );

    _udp.write(
        (uint8_t*)&tel,
        sizeof(tel)
    );

    _udp.endPacket();
}