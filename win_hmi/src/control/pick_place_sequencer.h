#pragma once

#include "core/app_settings.h"
#include "core/db100_codec.h"
#include "core/mearm_kinematics.h"
#include "vision/vision_types.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QVector>

class QTimer;

namespace mearm {

// 10-step non-blocking vision pick-and-place state machine (mirrors pick_and_place_node.py)
// Drives the robot via DB100 Manual XYZ / Home commands when the C270 camera runs on Windows.
class PickPlaceSequencer : public QObject {
    Q_OBJECT

public:
    explicit PickPlaceSequencer(QObject* parent = nullptr);

    void setConfig(const PickPlaceConfig& cfg);
    const PickPlaceConfig& config() const { return config_; }

    void setColorFilter(int16_t colorFilterId);
    void setAutoPick(bool enabled);
    void setSortByColor(bool enabled);
    void setPlcConnected(bool connected);

    bool isBusy() const { return busy_; }
    bool isPending() const { return pendingTrigger_ || autoPick_; }

public slots:
    void onVisionDetection(const mearm::VisionDetection& det);
    void requestSinglePick(int16_t colorFilterId);
    void stop();

signals:
    void requestMoveXyz(const mearm::Db100CommandSetpoints& setpoints);
    void requestHome();
    void statusChanged(bool busy, int stepNumber, int totalSteps, const QString& text);
    void logMessage(const QString& level, const QString& message);

private slots:
    void onTick();

private:
    struct DetectionSample {
        qint64 timestampMs = 0;
        double xMm = 0.0;
        double yMm = 0.0;
        double zMm = 80.0;
        int16_t colorId = 0;
    };

    struct SequenceStep {
        QString label;
        int waitMs = 1000;
        std::function<void()> action;
    };

    bool tryGetStableTarget(double& outX, double& outY, double& outZ, int16_t& outColorId) const;
    void buildSequence(double px, double py, double pz, int16_t colorId);
    void emitMoveXyz(double x, double y, double z, double gripDeg, double durSec);

    PickPlaceConfig config_;
    MeArmKinematics kin_;
    QTimer* tickTimer_ = nullptr;
    QElapsedTimer clock_;

    bool plcConnected_ = false;
    bool autoPick_ = false;
    bool pendingTrigger_ = false;
    int16_t requestedColorId_ = 0;

    std::deque<DetectionSample> history_;
    QVector<SequenceStep> steps_;
    int stepIndex_ = 0;
    qint64 nextStepAtMs_ = 0;
    qint64 cooldownUntilMs_ = 0;
    bool busy_ = false;
};

}  // namespace mearm
