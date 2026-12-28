#include "core/db100_codec.h"

#include <cstring>

namespace mearm {

QString colorIdToDetectedName(int16_t id) {
    switch (id) {
        case 1: return QStringLiteral("Red");
        case 2: return QStringLiteral("Green");
        case 3: return QStringLiteral("Blue");
        case 4: return QStringLiteral("Yellow");
        default: return QStringLiteral("None");
    }
}

QString colorIdToFilterName(int16_t id) {
    switch (id) {
        case 1: return QStringLiteral("Red");
        case 2: return QStringLiteral("Green");
        case 3: return QStringLiteral("Blue");
        case 4: return QStringLiteral("Yellow");
        default: return QStringLiteral("Any");
    }
}

ColorId colorNameToId(const QString& name) {
    const QString low = name.trimmed().toLower();
    if (low == QStringLiteral("red")) return ColorId::Red;
    if (low == QStringLiteral("green")) return ColorId::Green;
    if (low == QStringLiteral("blue")) return ColorId::Blue;
    if (low == QStringLiteral("yellow")) return ColorId::Yellow;
    return ColorId::NoneOrAny;
}

uint8_t Db100ControlBits::toByte() const {
    uint8_t b = 0;
    if (modeManual) b |= db100_ctrl::kModeManual;
    if (cmdUseXyz) b |= db100_ctrl::kCmdUseXyz;
    if (executeMove) b |= db100_ctrl::kExecuteMove;
    if (cmdHome) b |= db100_ctrl::kCmdHome;
    if (cmdPickStart) b |= db100_ctrl::kCmdPickStart;
    if (cmdStop) b |= db100_ctrl::kCmdStop;
    if (cmdGripOpen) b |= db100_ctrl::kCmdGripOpen;
    if (cmdGripClose) b |= db100_ctrl::kCmdGripClose;
    return b;
}

Db100ControlBits Db100ControlBits::fromByte(uint8_t b) {
    Db100ControlBits out;
    out.modeManual = (b & db100_ctrl::kModeManual) != 0;
    out.cmdUseXyz = (b & db100_ctrl::kCmdUseXyz) != 0;
    out.executeMove = (b & db100_ctrl::kExecuteMove) != 0;
    out.cmdHome = (b & db100_ctrl::kCmdHome) != 0;
    out.cmdPickStart = (b & db100_ctrl::kCmdPickStart) != 0;
    out.cmdStop = (b & db100_ctrl::kCmdStop) != 0;
    out.cmdGripOpen = (b & db100_ctrl::kCmdGripOpen) != 0;
    out.cmdGripClose = (b & db100_ctrl::kCmdGripClose) != 0;
    return out;
}

uint8_t Db100StatusBits::toByte() const {
    uint8_t b = rawByte & static_cast<uint8_t>(~(db100_status::kRosOnline | db100_status::kObjDetected));
    if (rosOnline) b |= db100_status::kRosOnline;
    if (objDetected) b |= db100_status::kObjDetected;
    return b;
}

Db100StatusBits Db100StatusBits::fromByte(uint8_t b) {
    Db100StatusBits out;
    out.rawByte = b;
    out.rosOnline = (b & db100_status::kRosOnline) != 0;
    out.objDetected = (b & db100_status::kObjDetected) != 0;
    return out;
}

int16_t readS7Int(const uint8_t* data) {
    const uint16_t raw = (static_cast<uint16_t>(data[0]) << 8) |
                         static_cast<uint16_t>(data[1]);
    return static_cast<int16_t>(raw);
}

void writeS7Int(uint8_t* data, int16_t value) {
    const uint16_t raw = static_cast<uint16_t>(value);
    data[0] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    data[1] = static_cast<uint8_t>(raw & 0xFF);
}

float readS7Real(const uint8_t* data) {
    const uint32_t raw = (static_cast<uint32_t>(data[0]) << 24) |
                         (static_cast<uint32_t>(data[1]) << 16) |
                         (static_cast<uint32_t>(data[2]) << 8) |
                         static_cast<uint32_t>(data[3]);
    float result = 0.0f;
    static_assert(sizeof(float) == sizeof(uint32_t), "IEEE-754 32-bit float required");
    std::memcpy(&result, &raw, sizeof(result));
    return result;
}

void writeS7Real(uint8_t* data, float value) {
    uint32_t raw = 0;
    static_assert(sizeof(float) == sizeof(uint32_t), "IEEE-754 32-bit float required");
    std::memcpy(&raw, &value, sizeof(raw));
    data[0] = static_cast<uint8_t>((raw >> 24) & 0xFF);
    data[1] = static_cast<uint8_t>((raw >> 16) & 0xFF);
    data[2] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    data[3] = static_cast<uint8_t>(raw & 0xFF);
}

Db100Snapshot decodeDb100(const std::array<uint8_t, kDb100Size>& buffer) {
    Db100Snapshot snap;
    snap.rawBytes = buffer;

    snap.control = Db100ControlBits::fromByte(buffer[db100_offset::kControlByte]);
    snap.status = Db100StatusBits::fromByte(buffer[db100_offset::kStatusByte]);

    snap.telemetry.heartbeat = readS7Int(&buffer[db100_offset::kHeartbeat]);
    snap.telemetry.actX = readS7Real(&buffer[db100_offset::kActX]);
    snap.telemetry.actY = readS7Real(&buffer[db100_offset::kActY]);
    snap.telemetry.actZ = readS7Real(&buffer[db100_offset::kActZ]);
    snap.telemetry.actBase = readS7Real(&buffer[db100_offset::kActBase]);
    snap.telemetry.actShoulder = readS7Real(&buffer[db100_offset::kActShoulder]);
    snap.telemetry.actElbow = readS7Real(&buffer[db100_offset::kActElbow]);
    snap.telemetry.actGripper = readS7Real(&buffer[db100_offset::kActGripper]);

    snap.command.cmdX = readS7Real(&buffer[db100_offset::kCmdX]);
    snap.command.cmdY = readS7Real(&buffer[db100_offset::kCmdY]);
    snap.command.cmdZ = readS7Real(&buffer[db100_offset::kCmdZ]);
    snap.command.cmdBase = readS7Real(&buffer[db100_offset::kCmdBase]);
    snap.command.cmdShoulder = readS7Real(&buffer[db100_offset::kCmdShoulder]);
    snap.command.cmdElbow = readS7Real(&buffer[db100_offset::kCmdElbow]);
    snap.command.cmdGripper = readS7Real(&buffer[db100_offset::kCmdGripper]);
    snap.command.cmdDuration = readS7Real(&buffer[db100_offset::kCmdDuration]);

    snap.vision.camObjX = readS7Real(&buffer[db100_offset::kCamObjX]);
    snap.vision.camObjY = readS7Real(&buffer[db100_offset::kCamObjY]);
    snap.vision.camObjZ = readS7Real(&buffer[db100_offset::kCamObjZ]);
    snap.vision.camObjColorId = readS7Int(&buffer[db100_offset::kCamObjColorId]);
    snap.vision.cmdColorFilter = readS7Int(&buffer[db100_offset::kCmdColorFilter]);

    return snap;
}

std::array<uint8_t, kDb100Size> encodeDb100(const Db100Snapshot& snap) {
    std::array<uint8_t, kDb100Size> buf{};
    buf[db100_offset::kControlByte] = snap.control.toByte();
    buf[db100_offset::kStatusByte] = snap.status.toByte();

    writeS7Int(&buf[db100_offset::kHeartbeat], snap.telemetry.heartbeat);
    writeS7Real(&buf[db100_offset::kActX], snap.telemetry.actX);
    writeS7Real(&buf[db100_offset::kActY], snap.telemetry.actY);
    writeS7Real(&buf[db100_offset::kActZ], snap.telemetry.actZ);
    writeS7Real(&buf[db100_offset::kActBase], snap.telemetry.actBase);
    writeS7Real(&buf[db100_offset::kActShoulder], snap.telemetry.actShoulder);
    writeS7Real(&buf[db100_offset::kActElbow], snap.telemetry.actElbow);
    writeS7Real(&buf[db100_offset::kActGripper], snap.telemetry.actGripper);

    const auto cmdSlice = encodeCommandSetpoints(snap.command);
    std::memcpy(&buf[db100_offset::kCmdBlockStart], cmdSlice.data(), cmdSlice.size());

    const auto camSlice = encodeVisionDetection(
        snap.vision.camObjX, snap.vision.camObjY, snap.vision.camObjZ, snap.vision.camObjColorId);
    std::memcpy(&buf[db100_offset::kCamBlockStart], camSlice.data(), camSlice.size());

    writeS7Int(&buf[db100_offset::kCmdColorFilter], snap.vision.cmdColorFilter);
    return buf;
}

std::array<uint8_t, db100_offset::kCmdBlockSize> encodeCommandSetpoints(
    const Db100CommandSetpoints& cmd) {
    std::array<uint8_t, db100_offset::kCmdBlockSize> out{};
    writeS7Real(&out[0], cmd.cmdX);
    writeS7Real(&out[4], cmd.cmdY);
    writeS7Real(&out[8], cmd.cmdZ);
    writeS7Real(&out[12], cmd.cmdBase);
    writeS7Real(&out[16], cmd.cmdShoulder);
    writeS7Real(&out[20], cmd.cmdElbow);
    writeS7Real(&out[24], cmd.cmdGripper);
    writeS7Real(&out[28], cmd.cmdDuration);
    return out;
}

std::array<uint8_t, db100_offset::kCamBlockSize> encodeVisionDetection(
    float xMm, float yMm, float zMm, int16_t colorId) {
    std::array<uint8_t, db100_offset::kCamBlockSize> out{};
    writeS7Real(&out[0], xMm);
    writeS7Real(&out[4], yMm);
    writeS7Real(&out[8], zMm);
    writeS7Int(&out[12], colorId);
    return out;
}

std::array<uint8_t, 2> encodeColorFilter(int16_t filterId) {
    std::array<uint8_t, 2> out{};
    writeS7Int(out.data(), filterId);
    return out;
}

std::array<uint8_t, 31> encodeTelemetryBlock(
    const Db100StatusBits& status, const Db100Telemetry& telemetry) {
    std::array<uint8_t, 31> out{};
    out[0] = status.toByte();
    writeS7Int(&out[1], telemetry.heartbeat);
    writeS7Real(&out[3], telemetry.actX);
    writeS7Real(&out[7], telemetry.actY);
    writeS7Real(&out[11], telemetry.actZ);
    writeS7Real(&out[15], telemetry.actBase);
    writeS7Real(&out[19], telemetry.actShoulder);
    writeS7Real(&out[23], telemetry.actElbow);
    writeS7Real(&out[27], telemetry.actGripper);
    return out;
}

}  // namespace mearm
