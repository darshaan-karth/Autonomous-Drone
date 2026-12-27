#pragma pack(push,1)

constexpr uint16_t TELEMETRY_MAGIC = 0xCAFE;

enum TelType : uint8_t {
    TEL_UPDATE = 2
};

enum DroneStatePacket : uint8_t {
    STATE_DISARMED = 0,
    STATE_ARMED = 1,
    STATE_FAILSAFE = 2
};

struct TelemetryPacket
{
    uint16_t magic;
    uint8_t type;

    uint8_t state;

    float roll;
    float pitch;
    float yaw;

    float gyroX;
    float gyroY;
    float gyroZ;

    uint16_t frontLeft;
    uint16_t frontRight;
    uint16_t backLeft;
    uint16_t backRight;
};

#pragma pack(pop)