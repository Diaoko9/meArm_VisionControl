#pragma once

#include "core/app_settings.h"
#include "core/db100_codec.h"
#include "core/mearm_kinematics.h"

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <QElapsedTimer>
#include <QObject>
#include <QString>

class QTimer;
class TS7Client;

namespace mearm {

class S7ClientWorker : public QObject {
    Q_OBJECT

public:
    explicit S7ClientWorker(QObject* parent = nullptr);
    ~S7ClientWorker() override;

public slots:
    // Lifecycle (invoke on worker thread after moveToThread)
    void initialize();
    void shutdown();

    // Connection management
    void connectPlc(const mearm::PlcConnectionConfig& config);
    void disconnectPlc();
    void setSyncVisionToDb(bool enabled);

    // Control Byte 0 static bits (DBX0.0 Mode_Manual, DBX0.1 Cmd_Use_XYZ)
    void setModeManual(bool manual);
    void setUseXyz(bool useXyz);

    // One-shot rising-edge commands (DBX0.2 .. DBX0.7)
    void executeMove(const mearm::Db100CommandSetpoints& setpoints, bool useXyz, bool ensureManual = true);
    void triggerHome();
    void triggerPickStart(int16_t colorFilterId);
    void triggerStop();
    void triggerGripOpen();
    void triggerGripClose();

    // Standalone setpoint / filter / vision writes
    void writeColorFilter(int16_t colorFilterId);
    void updateVisionDetection(bool detected, float xMm, float yMm, float zMm, int16_t colorId);

signals:
    void connectionStateChanged(bool connected, bool simMode, const QString& detail);
    void snapshotUpdated(const mearm::Db100Snapshot& snapshot, bool rosHeartbeatAlive, int rttMs);
    void logMessage(const QString& level, const QString& message);

private slots:
    void onPollTick();

private:
    struct PendingPulse {
        uint8_t bitMask = 0;
        bool writeCmdBlock = false;
        Db100CommandSetpoints cmdSetpoints{};
        bool writeColorFilter = false;
        int16_t colorFilterId = 0;
        bool overrideModeManual = false;
        bool modeManualVal = false;
        bool overrideUseXyz = false;
        bool useXyzVal = true;
        QString label;
    };

    enum class PulsePhase {
        Idle,
        HoldingHigh,
        LowGap
    };

    void enqueuePulse(PendingPulse pulse);
    void processPulseQueue();
    void writeStaticControlByte();
    void writeVisionToPlcIfDirty();

    bool writeDbBytes(int startOffset, const uint8_t* data, int size, QString* errOut = nullptr);
    bool readDb80(std::array<uint8_t, kDb100Size>& outBuf, QString* errOut = nullptr);
    void handlePlcIoError(const QString& context, const QString& errText);

    // Virtual S7-1200 + Raspi 4 ROS 2 Bridge Simulator
    void resetVirtualDb();
    void stepVirtualPlc();

    std::unique_ptr<TS7Client> client_;
    QTimer* pollTimer_ = nullptr;
    PlcConnectionConfig config_;

    bool active_ = false;
    bool connected_ = false;
    QElapsedTimer reconnectTimer_;
    QElapsedTimer heartbeatWatchdog_;
    int16_t lastHeartbeat_ = -1;
    bool heartbeatSeen_ = false;

    // Owned Byte 0 static flags (DBX0.0 | DBX0.1)
    uint8_t staticControlBits_ = db100_ctrl::kModeManual | db100_ctrl::kCmdUseXyz;
    uint8_t activePulseBit_ = 0;
    PulsePhase pulsePhase_ = PulsePhase::Idle;
    QElapsedTimer pulseTimer_;
    std::deque<PendingPulse> pulseQueue_;

    // Latest camera detection staged for DB100 bytes 64..77
    bool visionDetected_ = false;
    float visionX_ = 0.0f;
    float visionY_ = 0.0f;
    float visionZ_ = 0.0f;
    int16_t visionColorId_ = 0;
    bool visionDirty_ = false;
    QElapsedTimer visionLastUpdate_;

    // Virtual PLC & Robot Simulator state
    std::array<uint8_t, kDb100Size> virtualDb_{};
    MeArmKinematics simKin_;
    uint8_t simLastByte0_ = 0;
    int16_t simHeartbeat_ = 0;
    JointAngles simStartJoints_{90.0, 90.0, 90.0, 90.0};
    JointAngles simCurrentJoints_{90.0, 90.0, 90.0, 90.0};
    JointAngles simTargetJoints_{90.0, 90.0, 90.0, 90.0};
    bool simMoving_ = false;
    double simMoveDurationSec_ = 1.5;
    QElapsedTimer simMoveTimer_;
};

}  // namespace mearm
