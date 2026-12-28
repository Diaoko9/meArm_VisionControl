#include "plc/s7_client_worker.h"

#include "snap7.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <QTimer>

namespace mearm {
namespace {
constexpr qint64 kReconnectBackoffMs = 3000;
constexpr qint64 kHeartbeatTimeoutMs = 2500;
constexpr qint64 kPulseLowGapMs = 120;
constexpr qint64 kVisionFreshMs = 1500;
}  // namespace

S7ClientWorker::S7ClientWorker(QObject* parent) : QObject(parent) {
    resetVirtualDb();
}

S7ClientWorker::~S7ClientWorker() {
    shutdown();
}

void S7ClientWorker::initialize() {
    if (!client_) {
        client_ = std::make_unique<TS7Client>();
    }
    if (!pollTimer_) {
        pollTimer_ = new QTimer(this);
        pollTimer_->setTimerType(Qt::PreciseTimer);
        connect(pollTimer_, &QTimer::timeout, this, &S7ClientWorker::onPollTick);
    }
}

void S7ClientWorker::shutdown() {
    disconnectPlc();
    if (pollTimer_) {
        pollTimer_->stop();
    }
    client_.reset();
}

void S7ClientWorker::connectPlc(const PlcConnectionConfig& config) {
    initialize();
    disconnectPlc();

    config_ = config;
    config_.pollRateHz = std::clamp(config_.pollRateHz, 2, 25);
    config_.pulseWidthMs = std::clamp(config_.pulseWidthMs, 150, 1000);
    active_ = true;
    heartbeatSeen_ = false;
    lastHeartbeat_ = -1;
    pulseQueue_.clear();
    pulsePhase_ = PulsePhase::Idle;
    activePulseBit_ = 0;

    const int intervalMs = std::max(40, 1000 / config_.pollRateHz);

    if (config_.simMode) {
        resetVirtualDb();
        virtualDb_[db100_offset::kControlByte] = staticControlBits_;
        connected_ = true;
        pollTimer_->start(intervalMs);
        emit connectionStateChanged(
            true, true,
            QStringLiteral("Virtual S7-1200 DB%1 Simulator Active (%2 Hz)")
                .arg(config_.dbNumber)
                .arg(config_.pollRateHz));
        emit logMessage(
            QStringLiteral("INFO"),
            QStringLiteral("Connected to Virtual S7-1200 DB%1 Simulator (offline MeArm digital twin).")
                .arg(config_.dbNumber));
        onPollTick();
        return;
    }

    const QByteArray ipUtf8 = config_.ipAddress.trimmed().toUtf8();
    const int rc = client_->ConnectTo(ipUtf8.constData(), config_.rack, config_.slot);
    if (rc == 0 && client_->Connected()) {
        connected_ = true;
        // Read current static mode bits from PLC so we don't accidentally flip Mode_Manual on attach
        std::array<uint8_t, kDb100Size> initialBuf{};
        QString errText;
        if (readDb80(initialBuf, &errText)) {
            staticControlBits_ = initialBuf[db100_offset::kControlByte] & db100_ctrl::kStaticMask;
        }
        pollTimer_->start(intervalMs);
        emit connectionStateChanged(
            true, false,
            QStringLiteral("S7-1200 %1 (Rack %2, Slot %3, DB%4)")
                .arg(config_.ipAddress)
                .arg(config_.rack)
                .arg(config_.slot)
                .arg(config_.dbNumber));
        emit logMessage(
            QStringLiteral("INFO"),
            QStringLiteral("Connected to Siemens S7-1200 at %1 (Rack %2, Slot %3, DB%4 @ %5 Hz).")
                .arg(config_.ipAddress)
                .arg(config_.rack)
                .arg(config_.slot)
                .arg(config_.dbNumber)
                .arg(config_.pollRateHz));
        onPollTick();
    } else {
        connected_ = false;
        const QString errMsg = QString::fromStdString(CliErrorText(rc));
        reconnectTimer_.start();
        pollTimer_->start(intervalMs);
        emit connectionStateChanged(
            false, false,
            QStringLiteral("Reconnecting to %1 (%2)").arg(config_.ipAddress, errMsg));
        emit logMessage(
            QStringLiteral("WARN"),
            QStringLiteral("S7-1200 connect failed (%1): %2 â€” retrying every 3s.")
                .arg(config_.ipAddress, errMsg));
    }
}

void S7ClientWorker::disconnectPlc() {
    active_ = false;
    if (pollTimer_) {
        pollTimer_->stop();
    }
    pulseQueue_.clear();
    pulsePhase_ = PulsePhase::Idle;
    activePulseBit_ = 0;

    if (client_ && client_->Connected()) {
        client_->Disconnect();
    }
    if (connected_) {
        connected_ = false;
        emit connectionStateChanged(false, config_.simMode, QStringLiteral("Disconnected"));
        emit logMessage(QStringLiteral("INFO"), QStringLiteral("PLC connection closed."));
    }
}

void S7ClientWorker::setSyncVisionToDb(bool enabled) {
    config_.syncVisionToDb = enabled;
    if (enabled) {
        visionDirty_ = true;
    }
}

void S7ClientWorker::setModeManual(bool manual) {
    if (manual) {
        staticControlBits_ |= db100_ctrl::kModeManual;
    } else {
        staticControlBits_ &= static_cast<uint8_t>(~db100_ctrl::kModeManual);
    }
    writeStaticControlByte();
    emit logMessage(
        QStringLiteral("INFO"),
        QStringLiteral("DBX0.0 Mode_Manual -> %1").arg(manual ? QStringLiteral("1 (MANUAL)") : QStringLiteral("0 (AUTO)")));
}

void S7ClientWorker::setUseXyz(bool useXyz) {
    if (useXyz) {
        staticControlBits_ |= db100_ctrl::kCmdUseXyz;
    } else {
        staticControlBits_ &= static_cast<uint8_t>(~db100_ctrl::kCmdUseXyz);
    }
    writeStaticControlByte();
}

void S7ClientWorker::executeMove(
    const Db100CommandSetpoints& setpoints, bool useXyz, bool ensureManual) {
    PendingPulse p;
    p.bitMask = db100_ctrl::kExecuteMove;
    p.writeCmdBlock = true;
    p.cmdSetpoints = setpoints;
    p.cmdSetpoints.cmdDuration = std::max(0.3f, setpoints.cmdDuration);
    p.overrideUseXyz = true;
    p.useXyzVal = useXyz;
    if (ensureManual) {
        p.overrideModeManual = true;
        p.modeManualVal = true;
    }
    if (useXyz) {
        p.label = QStringLiteral("Execute XYZ (%1, %2, %3 mm | Grip=%4 deg | %5s)")
                      .arg(setpoints.cmdX, 0, 'f', 1)
                      .arg(setpoints.cmdY, 0, 'f', 1)
                      .arg(setpoints.cmdZ, 0, 'f', 1)
                      .arg(setpoints.cmdGripper, 0, 'f', 0)
                      .arg(p.cmdSetpoints.cmdDuration, 0, 'f', 2);
    } else {
        p.label = QStringLiteral("Execute Joints (B=%1, S=%2, E=%3, G=%4 deg | %5s)")
                      .arg(setpoints.cmdBase, 0, 'f', 1)
                      .arg(setpoints.cmdShoulder, 0, 'f', 1)
                      .arg(setpoints.cmdElbow, 0, 'f', 1)
                      .arg(setpoints.cmdGripper, 0, 'f', 1)
                      .arg(p.cmdSetpoints.cmdDuration, 0, 'f', 2);
    }
    enqueuePulse(std::move(p));
}

void S7ClientWorker::triggerHome() {
    PendingPulse p;
    p.bitMask = db100_ctrl::kCmdHome;
    p.label = QStringLiteral("Cmd_Home (DBX0.3)");
    enqueuePulse(std::move(p));
}

void S7ClientWorker::triggerPickStart(int16_t colorFilterId) {
    PendingPulse p;
    p.bitMask = db100_ctrl::kCmdPickStart;
    p.writeColorFilter = true;
    p.colorFilterId = colorFilterId;
    p.label = QStringLiteral("Cmd_Pick_Start (DBX0.4, ColorFilter=%1 [%2])")
                  .arg(colorFilterId)
                  .arg(colorIdToFilterName(colorFilterId));
    enqueuePulse(std::move(p));
}

void S7ClientWorker::triggerStop() {
    // Stop is highest priority: clear any queued moves immediately
    pulseQueue_.clear();
    PendingPulse p;
    p.bitMask = db100_ctrl::kCmdStop;
    p.label = QStringLiteral("Cmd_Stop (DBX0.5)");
    enqueuePulse(std::move(p));
}

void S7ClientWorker::triggerGripOpen() {
    PendingPulse p;
    p.bitMask = db100_ctrl::kCmdGripOpen;
    p.label = QStringLiteral("Cmd_Grip_Open (DBX0.6 -> 90 deg)");
    enqueuePulse(std::move(p));
}

void S7ClientWorker::triggerGripClose() {
    PendingPulse p;
    p.bitMask = db100_ctrl::kCmdGripClose;
    p.label = QStringLiteral("Cmd_Grip_Close (DBX0.7 -> 180 deg)");
    enqueuePulse(std::move(p));
}

void S7ClientWorker::writeColorFilter(int16_t colorFilterId) {
    if (!connected_) {
        return;
    }
    const auto buf = encodeColorFilter(colorFilterId);
    QString err;
    if (!writeDbBytes(static_cast<int>(db100_offset::kCmdColorFilter), buf.data(), 2, &err)) {
        handlePlcIoError(QStringLiteral("Write DBW78 Cmd_Color_Filter"), err);
    } else {
        emit logMessage(
            QStringLiteral("INFO"),
            QStringLiteral("DBW78 Cmd_Color_Filter -> %1 (%2)")
                .arg(colorFilterId)
                .arg(colorIdToFilterName(colorFilterId)));
    }
}

void S7ClientWorker::updateVisionDetection(
    bool detected, float xMm, float yMm, float zMm, int16_t colorId) {
    visionDetected_ = detected;
    visionX_ = detected ? xMm : 0.0f;
    visionY_ = detected ? yMm : 0.0f;
    visionZ_ = detected ? zMm : 0.0f;
    visionColorId_ = detected ? colorId : 0;
    if (detected) {
        visionLastUpdate_.start();
    }
    visionDirty_ = true;
}

void S7ClientWorker::enqueuePulse(PendingPulse pulse) {
    if (!connected_) {
        emit logMessage(
            QStringLiteral("WARN"),
            QStringLiteral("Ignored '%1': PLC is not connected.").arg(pulse.label));
        return;
    }
    pulseQueue_.push_back(std::move(pulse));
    processPulseQueue();
}

void S7ClientWorker::writeStaticControlByte() {
    if (!connected_) {
        return;
    }
    const uint8_t b0 = static_cast<uint8_t>((staticControlBits_ & db100_ctrl::kStaticMask) | activePulseBit_);
    QString err;
    if (!writeDbBytes(static_cast<int>(db100_offset::kControlByte), &b0, 1, &err)) {
        handlePlcIoError(QStringLiteral("Write DBB0 Control Byte"), err);
    }
}

void S7ClientWorker::processPulseQueue() {
    if (!connected_) {
        return;
    }

    if (pulsePhase_ == PulsePhase::HoldingHigh) {
        if (pulseTimer_.elapsed() < config_.pulseWidthMs) {
            return;
        }
        // Clear the rising-edge pulse bit back to 0 while preserving static mode bits
        activePulseBit_ = 0;
        const uint8_t cleared = staticControlBits_ & db100_ctrl::kStaticMask;
        QString err;
        if (!writeDbBytes(static_cast<int>(db100_offset::kControlByte), &cleared, 1, &err)) {
            handlePlcIoError(QStringLiteral("Clear DBB0 Pulse"), err);
            return;
        }
        pulsePhase_ = PulsePhase::LowGap;
        pulseTimer_.start();
        return;
    }

    if (pulsePhase_ == PulsePhase::LowGap) {
        if (pulseTimer_.elapsed() < kPulseLowGapMs) {
            return;
        }
        pulsePhase_ = PulsePhase::Idle;
    }

    if (pulsePhase_ == PulsePhase::Idle && !pulseQueue_.empty()) {
        const PendingPulse p = std::move(pulseQueue_.front());
        pulseQueue_.pop_front();

        if (p.overrideModeManual) {
            if (p.modeManualVal) staticControlBits_ |= db100_ctrl::kModeManual;
            else staticControlBits_ &= static_cast<uint8_t>(~db100_ctrl::kModeManual);
        }
        if (p.overrideUseXyz) {
            if (p.useXyzVal) staticControlBits_ |= db100_ctrl::kCmdUseXyz;
            else staticControlBits_ &= static_cast<uint8_t>(~db100_ctrl::kCmdUseXyz);
        }

        QString err;
        // 1. Write command payload BEFORE raising the rising-edge trigger bit!
        if (p.writeCmdBlock) {
            const auto cmdBytes = encodeCommandSetpoints(p.cmdSetpoints);
            if (!writeDbBytes(
                    static_cast<int>(db100_offset::kCmdBlockStart),
                    cmdBytes.data(),
                    static_cast<int>(cmdBytes.size()),
                    &err)) {
                handlePlcIoError(QStringLiteral("Write DBD32..60 Setpoints"), err);
                return;
            }
        }
        if (p.writeColorFilter) {
            const auto filterBytes = encodeColorFilter(p.colorFilterId);
            if (!writeDbBytes(
                    static_cast<int>(db100_offset::kCmdColorFilter),
                    filterBytes.data(),
                    static_cast<int>(filterBytes.size()),
                    &err)) {
                handlePlcIoError(QStringLiteral("Write DBW78 Color Filter"), err);
                return;
            }
        }

        // 2. Raise the one-shot rising-edge bit in DBB0
        activePulseBit_ = p.bitMask;
        const uint8_t b0 = static_cast<uint8_t>((staticControlBits_ & db100_ctrl::kStaticMask) | activePulseBit_);
        if (!writeDbBytes(static_cast<int>(db100_offset::kControlByte), &b0, 1, &err)) {
            activePulseBit_ = 0;
            handlePlcIoError(QStringLiteral("Set DBB0 Trigger"), err);
            return;
        }

        pulsePhase_ = PulsePhase::HoldingHigh;
        pulseTimer_.start();
        emit logMessage(QStringLiteral("CMD"), p.label);
    }
}

void S7ClientWorker::writeVisionToPlcIfDirty() {
    if (!connected_ || !config_.syncVisionToDb || !visionDirty_) {
        return;
    }
    const auto camBytes = encodeVisionDetection(visionX_, visionY_, visionZ_, visionColorId_);
    QString err;
    if (!writeDbBytes(
            static_cast<int>(db100_offset::kCamBlockStart),
            camBytes.data(),
            static_cast<int>(camBytes.size()),
            &err)) {
        handlePlcIoError(QStringLiteral("Write DBD64..DBW76 Vision"), err);
        return;
    }
    visionDirty_ = false;
}

void S7ClientWorker::onPollTick() {
    if (!active_) {
        return;
    }

    if (!config_.simMode && !connected_) {
        if (reconnectTimer_.isValid() && reconnectTimer_.elapsed() < kReconnectBackoffMs) {
            return;
        }
        reconnectTimer_.start();
        const QByteArray ipUtf8 = config_.ipAddress.trimmed().toUtf8();
        const int rc = client_->ConnectTo(ipUtf8.constData(), config_.rack, config_.slot);
        if (rc == 0 && client_->Connected()) {
            connected_ = true;
            emit connectionStateChanged(
                true, false,
                QStringLiteral("S7-1200 %1 (Rack %2, Slot %3, DB%4)")
                    .arg(config_.ipAddress)
                    .arg(config_.rack)
                    .arg(config_.slot)
                    .arg(config_.dbNumber));
            emit logMessage(QStringLiteral("INFO"), QStringLiteral("Reconnected to Siemens S7-1200."));
        } else {
            return;
        }
    }

    QElapsedTimer rttTimer;
    rttTimer.start();

    processPulseQueue();
    writeVisionToPlcIfDirty();

    if (config_.simMode) {
        stepVirtualPlc();
    }

    std::array<uint8_t, kDb100Size> rawBuf{};
    QString err;
    if (!readDb80(rawBuf, &err)) {
        handlePlcIoError(QStringLiteral("Read DB100 (80 bytes)"), err);
        return;
    }

    const int rttMs = static_cast<int>(rttTimer.elapsed());
    const Db100Snapshot snap = decodeDb100(rawBuf);

    // Track Raspi 4 Heartbeat watchdog (DBW2)
    if (!heartbeatSeen_) {
        heartbeatSeen_ = true;
        lastHeartbeat_ = snap.telemetry.heartbeat;
        heartbeatWatchdog_.start();
    } else if (snap.telemetry.heartbeat != lastHeartbeat_) {
        lastHeartbeat_ = snap.telemetry.heartbeat;
        heartbeatWatchdog_.start();
    }

    const bool rosAlive = snap.status.rosOnline &&
                          heartbeatWatchdog_.isValid() &&
                          heartbeatWatchdog_.elapsed() < kHeartbeatTimeoutMs;

    emit snapshotUpdated(snap, rosAlive, rttMs);
}

bool S7ClientWorker::writeDbBytes(
    int startOffset, const uint8_t* data, int size, QString* errOut) {
    if (startOffset < 0 || size <= 0 ||
        static_cast<std::size_t>(startOffset + size) > kDb100Size) {
        if (errOut) *errOut = QStringLiteral("DB100 write bounds error");
        return false;
    }
    if (config_.simMode) {
        std::memcpy(&virtualDb_[static_cast<std::size_t>(startOffset)], data, static_cast<std::size_t>(size));
        return true;
    }
    if (!client_ || !client_->Connected()) {
        if (errOut) *errOut = QStringLiteral("Not connected");
        return false;
    }
    // Snap7 DBWrite takes non-const void*
    std::array<uint8_t, kDb100Size> scratch{};
    std::memcpy(scratch.data(), data, static_cast<std::size_t>(size));
    const int rc = client_->DBWrite(config_.dbNumber, startOffset, size, scratch.data());
    if (rc != 0) {
        if (errOut) *errOut = QString::fromStdString(CliErrorText(rc));
        return false;
    }
    return true;
}

bool S7ClientWorker::readDb80(std::array<uint8_t, kDb100Size>& outBuf, QString* errOut) {
    if (config_.simMode) {
        outBuf = virtualDb_;
        return true;
    }
    if (!client_ || !client_->Connected()) {
        if (errOut) *errOut = QStringLiteral("Not connected");
        return false;
    }
    const int rc = client_->DBRead(config_.dbNumber, 0, static_cast<int>(kDb100Size), outBuf.data());
    if (rc != 0) {
        if (errOut) *errOut = QString::fromStdString(CliErrorText(rc));
        return false;
    }
    return true;
}

void S7ClientWorker::handlePlcIoError(const QString& context, const QString& errText) {
    if (config_.simMode) {
        return;
    }
    emit logMessage(
        QStringLiteral("ERROR"),
        QStringLiteral("%1 failed: %2 â€” dropping connection and retrying in 3s.").arg(context, errText));
    if (client_ && client_->Connected()) {
        client_->Disconnect();
    }
    connected_ = false;
    reconnectTimer_.start();
    emit connectionStateChanged(
        false, false,
        QStringLiteral("Disconnected (%1) â€” retrying...").arg(errText));
}

void S7ClientWorker::resetVirtualDb() {
    Db100Snapshot init;
    init.control.modeManual = true;
    init.control.cmdUseXyz = true;
    init.status.rosOnline = true;
    init.status.objDetected = false;
    init.telemetry = Db100Telemetry{};
    init.command = Db100CommandSetpoints{};
    init.vision = Db100VisionData{};

    virtualDb_ = encodeDb100(init);
    simLastByte0_ = virtualDb_[db100_offset::kControlByte];
    simHeartbeat_ = 0;
    simStartJoints_ = {90.0, 90.0, 90.0, 90.0};
    simCurrentJoints_ = {90.0, 90.0, 90.0, 90.0};
    simTargetJoints_ = {90.0, 90.0, 90.0, 90.0};
    simMoving_ = false;
}

void S7ClientWorker::stepVirtualPlc() {
    // 1. Edge-detect Byte 0 exactly like src/mearm_control/mearm_control/plc_bridge_node.py
    const uint8_t byte0 = virtualDb_[db100_offset::kControlByte];
    const uint8_t rising = static_cast<uint8_t>(byte0 & static_cast<uint8_t>(~simLastByte0_));
    const bool modeManual = (byte0 & db100_ctrl::kModeManual) != 0;
    const bool cmdUseXyz = (byte0 & db100_ctrl::kCmdUseXyz) != 0;

    auto startSimMove = [this](const JointAngles& target, double durationSec) {
        simStartJoints_ = simCurrentJoints_;
        simTargetJoints_ = simKin_.clampJoints(target);
        simMoveDurationSec_ = std::max(0.25, durationSec);
        simMoving_ = true;
        simMoveTimer_.start();
    };

    if (modeManual && (rising & db100_ctrl::kExecuteMove)) {
        const float cx = readS7Real(&virtualDb_[db100_offset::kCmdX]);
        const float cy = readS7Real(&virtualDb_[db100_offset::kCmdY]);
        const float cz = readS7Real(&virtualDb_[db100_offset::kCmdZ]);
        const float cb = readS7Real(&virtualDb_[db100_offset::kCmdBase]);
        const float cs = readS7Real(&virtualDb_[db100_offset::kCmdShoulder]);
        const float ce = readS7Real(&virtualDb_[db100_offset::kCmdElbow]);
        const float cg = readS7Real(&virtualDb_[db100_offset::kCmdGripper]);
        const float cdur = std::max(0.3f, readS7Real(&virtualDb_[db100_offset::kCmdDuration]));

        if (cmdUseXyz) {
            const IkResult ik = simKin_.inverse(cx, cy, cz);
            if (ik.reachable) {
                startSimMove({ik.baseDeg, ik.shoulderDeg, ik.elbowDeg, cg}, cdur);
            } else {
                emit logMessage(
                    QStringLiteral("WARN"),
                    QStringLiteral("[Sim PLC] IK rejected XYZ(%1, %2, %3): %4")
                        .arg(cx, 0, 'f', 1).arg(cy, 0, 'f', 1).arg(cz, 0, 'f', 1).arg(ik.message));
            }
        } else {
            startSimMove({cb, cs, ce, cg}, cdur);
        }
    }

    if (rising & db100_ctrl::kCmdHome) {
        startSimMove({90.0, 90.0, 90.0, 90.0}, 1.5);
    }
    if (rising & db100_ctrl::kCmdStop) {
        simMoving_ = false;
        simTargetJoints_ = simCurrentJoints_;
    }
    if (rising & db100_ctrl::kCmdGripOpen) {
        JointAngles t = simCurrentJoints_;
        t.gripperDeg = 90.0;
        startSimMove(t, 0.5);
    } else if (rising & db100_ctrl::kCmdGripClose) {
        JointAngles t = simCurrentJoints_;
        t.gripperDeg = 180.0;
        startSimMove(t, 0.5);
    }

    simLastByte0_ = byte0;

    // 2. Smooth quintic minimum-jerk interpolation (matching hardware_driver_node.py)
    if (simMoving_) {
        const double elapsedSec = static_cast<double>(simMoveTimer_.elapsed()) / 1000.0;
        const double tau = std::clamp(elapsedSec / simMoveDurationSec_, 0.0, 1.0);
        const double s = tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau));
        simCurrentJoints_.baseDeg =
            simStartJoints_.baseDeg + s * (simTargetJoints_.baseDeg - simStartJoints_.baseDeg);
        simCurrentJoints_.shoulderDeg =
            simStartJoints_.shoulderDeg + s * (simTargetJoints_.shoulderDeg - simStartJoints_.shoulderDeg);
        simCurrentJoints_.elbowDeg =
            simStartJoints_.elbowDeg + s * (simTargetJoints_.elbowDeg - simStartJoints_.elbowDeg);
        simCurrentJoints_.gripperDeg =
            simStartJoints_.gripperDeg + s * (simTargetJoints_.gripperDeg - simStartJoints_.gripperDeg);
        if (tau >= 1.0) {
            simMoving_ = false;
        }
    }

    // 3. Write simulated telemetry bytes 1..31
    simHeartbeat_ = static_cast<int16_t>((simHeartbeat_ + 1) % 32767);
    const TipPosition tip = simKin_.forward(
        simCurrentJoints_.baseDeg, simCurrentJoints_.shoulderDeg, simCurrentJoints_.elbowDeg);

    const bool objFresh = visionDetected_ && visionLastUpdate_.isValid() &&
                          visionLastUpdate_.elapsed() < kVisionFreshMs;

    Db100StatusBits st;
    st.rosOnline = true;
    st.objDetected = objFresh;

    Db100Telemetry tel;
    tel.heartbeat = simHeartbeat_;
    tel.actX = static_cast<float>(tip.xMm);
    tel.actY = static_cast<float>(tip.yMm);
    tel.actZ = static_cast<float>(tip.zMm);
    tel.actBase = static_cast<float>(simCurrentJoints_.baseDeg);
    tel.actShoulder = static_cast<float>(simCurrentJoints_.shoulderDeg);
    tel.actElbow = static_cast<float>(simCurrentJoints_.elbowDeg);
    tel.actGripper = static_cast<float>(simCurrentJoints_.gripperDeg);

    const auto telBlock = encodeTelemetryBlock(st, tel);
    std::memcpy(&virtualDb_[db100_offset::kStatusByte], telBlock.data(), telBlock.size());
}

}  // namespace mearm
