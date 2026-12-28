#include "control/pick_place_sequencer.h"

#include <algorithm>
#include <cmath>
#include <QTimer>

namespace mearm {

PickPlaceSequencer::PickPlaceSequencer(QObject* parent) : QObject(parent) {
    clock_.start();
    tickTimer_ = new QTimer(this);
    tickTimer_->setInterval(50);
    connect(tickTimer_, &QTimer::timeout, this, &PickPlaceSequencer::onTick);
    tickTimer_->start();
}

void PickPlaceSequencer::setConfig(const PickPlaceConfig& cfg) {
    config_ = cfg;
}

void PickPlaceSequencer::setColorFilter(int16_t colorFilterId) {
    requestedColorId_ = colorFilterId;
    history_.clear();
}

void PickPlaceSequencer::setAutoPick(bool enabled) {
    autoPick_ = enabled;
    if (!enabled && !busy_) {
        emit statusChanged(false, 0, 10, QStringLiteral("Idle"));
    } else if (enabled && !busy_) {
        emit statusChanged(false, 0, 10, QStringLiteral("Auto-Pick Armed (waiting for stable object)"));
    }
    emit logMessage(
        QStringLiteral("INFO"),
        enabled ? QStringLiteral("HMI Auto-Pick continuous mode ENABLED.")
                : QStringLiteral("HMI Auto-Pick continuous mode disabled."));
}

void PickPlaceSequencer::setSortByColor(bool enabled) {
    config_.sortByColor = enabled;
}

void PickPlaceSequencer::setPlcConnected(bool connected) {
    plcConnected_ = connected;
    if (!connected && busy_) {
        stop();
    }
}

void PickPlaceSequencer::onVisionDetection(const VisionDetection& det) {
    if (!det.detected || busy_ || clock_.elapsed() < cooldownUntilMs_) {
        return;
    }
    DetectionSample sample;
    sample.timestampMs = clock_.elapsed();
    sample.xMm = det.xMm;
    sample.yMm = det.yMm;
    sample.zMm = det.zMm;
    sample.colorId = det.colorId;

    history_.push_back(sample);
    const std::size_t maxSamples = static_cast<std::size_t>(std::max(1, config_.stabilitySamples));
    while (history_.size() > maxSamples) {
        history_.pop_front();
    }
}

void PickPlaceSequencer::requestSinglePick(int16_t colorFilterId) {
    if (!plcConnected_) {
        emit logMessage(QStringLiteral("WARN"), QStringLiteral("Cannot start HMI Vision Pick: PLC not connected."));
        return;
    }
    if (busy_) {
        emit logMessage(QStringLiteral("WARN"), QStringLiteral("Pick-and-place cycle already in progress."));
        return;
    }
    requestedColorId_ = colorFilterId;
    history_.clear();
    pendingTrigger_ = true;
    emit statusChanged(
        false, 0, 10,
        QStringLiteral("Waiting for stable %1 object...")
            .arg(colorIdToFilterName(requestedColorId_)));
    emit logMessage(
        QStringLiteral("INFO"),
        QStringLiteral("HMI Vision Pick armed (filter=%1). Waiting for %2 stable frames...")
            .arg(colorIdToFilterName(requestedColorId_))
            .arg(config_.stabilitySamples));
}

void PickPlaceSequencer::stop() {
    autoPick_ = false;
    pendingTrigger_ = false;
    busy_ = false;
    steps_.clear();
    stepIndex_ = 0;
    history_.clear();
    emit statusChanged(false, 0, 10, QStringLiteral("Stopped"));
    emit logMessage(QStringLiteral("WARN"), QStringLiteral("HMI Pick-and-Place sequencer stopped."));
}

bool PickPlaceSequencer::tryGetStableTarget(
    double& outX, double& outY, double& outZ, int16_t& outColorId) const {
    const std::size_t req = static_cast<std::size_t>(std::max(1, config_.stabilitySamples));
    if (history_.size() < req) {
        return false;
    }
    const qint64 now = clock_.elapsed();
    if (now - history_.back().timestampMs > 800) {
        return false;
    }
    const int16_t latestColor = history_.back().colorId;
    if (requestedColorId_ != 0 && latestColor != requestedColorId_) {
        return false;
    }

    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    for (const auto& s : history_) {
        if (s.colorId != latestColor) {
            return false;
        }
        sumX += s.xMm;
        sumY += s.yMm;
        sumZ += s.zMm;
    }
    const double n = static_cast<double>(history_.size());
    const double meanX = sumX / n;
    const double meanY = sumY / n;
    const double meanZ = sumZ / n;

    double maxSpread = 0.0;
    for (const auto& s : history_) {
        maxSpread = std::max(maxSpread, std::hypot(s.xMm - meanX, s.yMm - meanY));
    }
    if (maxSpread > config_.stabilityTolMm) {
        return false;
    }

    outX = meanX;
    outY = meanY;
    outZ = meanZ;
    outColorId = latestColor;
    return true;
}

void PickPlaceSequencer::emitMoveXyz(double x, double y, double z, double gripDeg, double durSec) {
    Db100CommandSetpoints sp;
    sp.cmdX = static_cast<float>(x);
    sp.cmdY = static_cast<float>(y);
    sp.cmdZ = static_cast<float>(z);
    sp.cmdGripper = static_cast<float>(gripDeg);
    sp.cmdDuration = static_cast<float>(durSec);
    emit requestMoveXyz(sp);
}

void PickPlaceSequencer::buildSequence(double px, double py, double pz, int16_t colorId) {
    const double safePickZ = pz + config_.approachOffsetZMm;
    // Match pick_and_place_node.py: Green (2) and Blue (3) go Left when sortByColor is enabled
    const bool goLeft = config_.sortByColor && (colorId == 2 || colorId == 3);
    const auto& drop = goLeft ? config_.placeLeftXyzMm : config_.placeRightXyzMm;
    const double dx = drop[0];
    const double dy = drop[1];
    const double dz = drop[2];
    const double safePlaceZ = dz + config_.approachOffsetZMm;

    const double openG = config_.openGripperDeg;
    const double closeG = config_.closeGripperDeg;

    steps_.clear();
    steps_.append(SequenceStep{
        QStringLiteral("Return to Home (open gripper)"),
        1200,
        [this]() { emit requestHome(); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Approach above object (%1, %2, %3 mm)").arg(px, 0, 'f', 0).arg(py, 0, 'f', 0).arg(safePickZ, 0, 'f', 0),
        2000,
        [this, px, py, safePickZ, openG]() { emitMoveXyz(px, py, safePickZ, openG, 1.6); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Descend to grasp (%1, %2, %3 mm)").arg(px, 0, 'f', 0).arg(py, 0, 'f', 0).arg(pz, 0, 'f', 0),
        1500,
        [this, px, py, pz, openG]() { emitMoveXyz(px, py, pz, openG, 1.1); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Close gripper on object"),
        1100,
        [this, px, py, pz, closeG]() { emitMoveXyz(px, py, pz, closeG, 0.6); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Lift object vertically"),
        1500,
        [this, px, py, safePickZ, closeG]() { emitMoveXyz(px, py, safePickZ, closeG, 1.1); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Carry above %1 place zone (%2, %3, %4 mm)")
            .arg(goLeft ? QStringLiteral("LEFT") : QStringLiteral("RIGHT"))
            .arg(dx, 0, 'f', 0).arg(dy, 0, 'f', 0).arg(safePlaceZ, 0, 'f', 0),
        2100,
        [this, dx, dy, safePlaceZ, closeG]() { emitMoveXyz(dx, dy, safePlaceZ, closeG, 1.7); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Lower into place zone (%1, %2, %3 mm)").arg(dx, 0, 'f', 0).arg(dy, 0, 'f', 0).arg(dz, 0, 'f', 0),
        1500,
        [this, dx, dy, dz, closeG]() { emitMoveXyz(dx, dy, dz, closeG, 1.1); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Release object"),
        1000,
        [this, dx, dy, dz, openG]() { emitMoveXyz(dx, dy, dz, openG, 0.5); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Retract above place zone"),
        1400,
        [this, dx, dy, safePlaceZ, openG]() { emitMoveXyz(dx, dy, safePlaceZ, openG, 1.0); }
    });
    steps_.append(SequenceStep{
        QStringLiteral("Return to Home pose"),
        2000,
        [this]() { emit requestHome(); }
    });
}

void PickPlaceSequencer::onTick() {
    const qint64 now = clock_.elapsed();

    if (busy_) {
        if (now >= nextStepAtMs_) {
            if (stepIndex_ >= steps_.size()) {
                busy_ = false;
                history_.clear();
                cooldownUntilMs_ = now + 1200;
                emit statusChanged(
                    false, steps_.size(), steps_.size(),
                    autoPick_ ? QStringLiteral("Cycle complete — waiting for next object")
                              : QStringLiteral("Cycle complete"));
                emit logMessage(QStringLiteral("INFO"), QStringLiteral("HMI Pick-and-Place cycle completed!"));
                return;
            }
            const SequenceStep& step = steps_[stepIndex_];
            const int stepNum = stepIndex_ + 1;
            const int total = static_cast<int>(steps_.size());
            emit statusChanged(true, stepNum, total, step.label);
            emit logMessage(
                QStringLiteral("SEQ"),
                QStringLiteral("[Step %1/%2] %3").arg(stepNum).arg(total).arg(step.label));
            step.action();
            nextStepAtMs_ = now + step.waitMs;
            ++stepIndex_;
        }
        return;
    }

    if (!plcConnected_ || (!pendingTrigger_ && !autoPick_) || now < cooldownUntilMs_) {
        return;
    }

    double px = 0.0, py = 0.0, pz = 80.0;
    int16_t colorId = 0;
    if (!tryGetStableTarget(px, py, pz, colorId)) {
        return;
    }

    // IK reachability pre-check for both grasp pose and approach pose
    const IkResult ikPick = kin_.inverse(px, py, pz);
    const IkResult ikApproach = kin_.inverse(px, py, pz + config_.approachOffsetZMm);
    if (!ikPick.reachable || !ikApproach.reachable) {
        const QString reason = !ikPick.reachable
            ? ikPick.message
            : QStringLiteral("Approach pose: %1").arg(ikApproach.message);
        emit logMessage(
            QStringLiteral("WARN"),
            QStringLiteral("Pick rejected for %1 at (%2, %3, %4 mm): %5")
                .arg(colorIdToDetectedName(colorId))
                .arg(px, 0, 'f', 1).arg(py, 0, 'f', 1).arg(pz, 0, 'f', 1).arg(reason));
        pendingTrigger_ = false;
        history_.clear();
        emit statusChanged(false, 0, 10, QStringLiteral("Rejected: %1").arg(reason));
        return;
    }

    pendingTrigger_ = false;
    busy_ = true;
    buildSequence(px, py, pz, colorId);
    stepIndex_ = 0;
    nextStepAtMs_ = now;
    emit logMessage(
        QStringLiteral("INFO"),
        QStringLiteral("Locked %1 object at (%2, %3, %4 mm) [%5] -> starting 10-step pick!")
            .arg(colorIdToDetectedName(colorId).toUpper())
            .arg(px, 0, 'f', 1).arg(py, 0, 'f', 1).arg(pz, 0, 'f', 1).arg(ikPick.message));
}

}  // namespace mearm
