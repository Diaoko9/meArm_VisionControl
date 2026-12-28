#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <QMetaType>
#include <QString>

namespace mearm {

inline constexpr int kDb100Number = 100;
inline constexpr std::size_t kDb100Size = 80;

// Exact byte offsets from src/mearm_control/plc/DB100_MeArm.db (Non-Optimized S7-1200 DB)
namespace db100_offset {
inline constexpr std::size_t kControlByte = 0;      // DBB0
inline constexpr std::size_t kStatusByte = 1;       // DBB1
inline constexpr std::size_t kHeartbeat = 2;        // DBW2  (INT)
inline constexpr std::size_t kActX = 4;             // DBD4  (REAL)
inline constexpr std::size_t kActY = 8;             // DBD8  (REAL)
inline constexpr std::size_t kActZ = 12;            // DBD12 (REAL)
inline constexpr std::size_t kActBase = 16;         // DBD16 (REAL)
inline constexpr std::size_t kActShoulder = 20;     // DBD20 (REAL)
inline constexpr std::size_t kActElbow = 24;        // DBD24 (REAL)
inline constexpr std::size_t kActGripper = 28;      // DBD28 (REAL)

inline constexpr std::size_t kCmdBlockStart = 32;   // Bytes 32..63 (8 x REAL = 32 bytes)
inline constexpr std::size_t kCmdBlockSize = 32;
inline constexpr std::size_t kCmdX = 32;            // DBD32 (REAL)
inline constexpr std::size_t kCmdY = 36;            // DBD36 (REAL)
inline constexpr std::size_t kCmdZ = 40;            // DBD40 (REAL)
inline constexpr std::size_t kCmdBase = 44;         // DBD44 (REAL)
inline constexpr std::size_t kCmdShoulder = 48;     // DBD48 (REAL)
inline constexpr std::size_t kCmdElbow = 52;        // DBD52 (REAL)
inline constexpr std::size_t kCmdGripper = 56;      // DBD56 (REAL)
inline constexpr std::size_t kCmdDuration = 60;     // DBD60 (REAL)

inline constexpr std::size_t kCamBlockStart = 64;   // Bytes 64..77 (3 x REAL + 1 x INT = 14 bytes)
inline constexpr std::size_t kCamBlockSize = 14;
inline constexpr std::size_t kCamObjX = 64;         // DBD64 (REAL)
inline constexpr std::size_t kCamObjY = 68;         // DBD68 (REAL)
inline constexpr std::size_t kCamObjZ = 72;         // DBD72 (REAL)
inline constexpr std::size_t kCamObjColorId = 76;   // DBW76 (INT)
inline constexpr std::size_t kCmdColorFilter = 78;  // DBW78 (INT)
}  // namespace db100_offset

// Byte 0 control bit masks (DBX0.0 .. DBX0.7)
namespace db100_ctrl {
inline constexpr uint8_t kModeManual = 0x01;     // DBX0.0: 1=Manual HMI Move, 0=Auto
inline constexpr uint8_t kCmdUseXyz = 0x02;      // DBX0.1: 1=XYZ (mm), 0=Joint Angles (deg)
inline constexpr uint8_t kExecuteMove = 0x04;    // DBX0.2: Rising Edge -> Execute Move
inline constexpr uint8_t kCmdHome = 0x08;        // DBX0.3: Rising Edge -> Move to Home
inline constexpr uint8_t kCmdPickStart = 0x10;   // DBX0.4: Rising Edge -> Start Vision Pick
inline constexpr uint8_t kCmdStop = 0x20;        // DBX0.5: Rising Edge -> Stop Pick Sequence
inline constexpr uint8_t kCmdGripOpen = 0x40;    // DBX0.6: Rising Edge -> Open Gripper (90 deg)
inline constexpr uint8_t kCmdGripClose = 0x80;   // DBX0.7: Rising Edge -> Close Gripper (180 deg)
inline constexpr uint8_t kStaticMask = 0x03;     // Persistent mode bits (Mode_Manual | Cmd_Use_XYZ)
inline constexpr uint8_t kPulseMask = 0xFC;      // One-shot rising-edge command bits
}  // namespace db100_ctrl

// Byte 1 status bit masks (DBX1.0 .. DBX1.7)
namespace db100_status {
inline constexpr uint8_t kRosOnline = 0x01;      // DBX1.0: 1=Raspi 4 Bridge Active
inline constexpr uint8_t kObjDetected = 0x02;    // DBX1.1: 1=Object Visible in Pick Zone
}  // namespace db100_status

enum class ColorId : int16_t {
    NoneOrAny = 0,
    Red = 1,
    Green = 2,
    Blue = 3,
    Yellow = 4
};

QString colorIdToDetectedName(int16_t id);
QString colorIdToFilterName(int16_t id);
ColorId colorNameToId(const QString& name);

struct Db100ControlBits {
    bool modeManual = false;
    bool cmdUseXyz = true;
    bool executeMove = false;
    bool cmdHome = false;
    bool cmdPickStart = false;
    bool cmdStop = false;
    bool cmdGripOpen = false;
    bool cmdGripClose = false;

    uint8_t toByte() const;
    static Db100ControlBits fromByte(uint8_t b);
};

struct Db100StatusBits {
    bool rosOnline = false;
    bool objDetected = false;
    uint8_t rawByte = 0;

    uint8_t toByte() const;
    static Db100StatusBits fromByte(uint8_t b);
};

struct Db100Telemetry {
    int16_t heartbeat = 0;
    float actX = 0.0f;
    float actY = 138.0f;
    float actZ = 148.0f;
    float actBase = 90.0f;
    float actShoulder = 90.0f;
    float actElbow = 90.0f;
    float actGripper = 90.0f;
};

struct Db100CommandSetpoints {
    float cmdX = 0.0f;
    float cmdY = 120.0f;
    float cmdZ = 80.0f;
    float cmdBase = 90.0f;
    float cmdShoulder = 90.0f;
    float cmdElbow = 90.0f;
    float cmdGripper = 90.0f;
    float cmdDuration = 1.5f;
};

struct Db100VisionData {
    float camObjX = 0.0f;
    float camObjY = 0.0f;
    float camObjZ = 0.0f;
    int16_t camObjColorId = 0;
    int16_t cmdColorFilter = 0;
};

struct Db100Snapshot {
    Db100ControlBits control;
    Db100StatusBits status;
    Db100Telemetry telemetry;
    Db100CommandSetpoints command;
    Db100VisionData vision;
    std::array<uint8_t, kDb100Size> rawBytes{};
};

// Low-level Siemens S7 big-endian binary helpers
int16_t readS7Int(const uint8_t* data);
void writeS7Int(uint8_t* data, int16_t value);
float readS7Real(const uint8_t* data);
void writeS7Real(uint8_t* data, float value);

// Full 80-byte DB100 codec
Db100Snapshot decodeDb100(const std::array<uint8_t, kDb100Size>& buffer);
std::array<uint8_t, kDb100Size> encodeDb100(const Db100Snapshot& snap);

// Targeted slice encoders (respects DB100 ownership boundaries with Raspi 4 plc_bridge)
std::array<uint8_t, db100_offset::kCmdBlockSize> encodeCommandSetpoints(
    const Db100CommandSetpoints& cmd);
std::array<uint8_t, db100_offset::kCamBlockSize> encodeVisionDetection(
    float xMm, float yMm, float zMm, int16_t colorId);
std::array<uint8_t, 2> encodeColorFilter(int16_t filterId);
std::array<uint8_t, 31> encodeTelemetryBlock(
    const Db100StatusBits& status, const Db100Telemetry& telemetry);

}  // namespace mearm

Q_DECLARE_METATYPE(mearm::Db100Snapshot)
Q_DECLARE_METATYPE(mearm::Db100CommandSetpoints)
