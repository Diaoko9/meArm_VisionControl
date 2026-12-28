#pragma once

#include "core/db100_codec.h"
#include "core/mearm_kinematics.h"

#include <QWidget>

namespace mearm {

// Dual 2D digital twin widget:
//   Left  -> Top-Down X-Y workspace (calibrated pick zone, place zones, detected block, arm reach)
//   Right -> Side Profile R-Z linkage (L0, L1, L2, L3 from live shoulder & elbow angles)
class ArmPreviewWidget : public QWidget {
    Q_OBJECT

public:
    explicit ArmPreviewWidget(QWidget* parent = nullptr);

    void updateSnapshot(const Db100Snapshot& snap);
    void setTargetPreview(bool valid, double xMm, double yMm, double zMm);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    void drawTopDown(QPainter& p, const QRectF& area) const;
    void drawSideProfile(QPainter& p, const QRectF& area) const;

    MeArmKinematics kin_;
    Db100Snapshot snap_;
    bool hasTargetPreview_ = false;
    double targetX_ = 0.0;
    double targetY_ = 120.0;
    double targetZ_ = 80.0;
};

}  // namespace mearm
