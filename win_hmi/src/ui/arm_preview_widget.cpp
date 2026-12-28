#include "ui/arm_preview_widget.h"

#include <algorithm>
#include <cmath>
#include <QPainter>
#include <QPainterPath>

namespace mearm {
namespace {
QColor colorIdToQtColor(int16_t id) {
    switch (id) {
        case 1: return QColor(239, 68, 68);   // Red
        case 2: return QColor(34, 197, 94);   // Green
        case 3: return QColor(59, 130, 246);  // Blue
        case 4: return QColor(234, 179, 8);   // Yellow
        default: return QColor(148, 163, 184);
    }
}
}  // namespace

ArmPreviewWidget::ArmPreviewWidget(QWidget* parent) : QWidget(parent) {
    setMinimumHeight(210);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void ArmPreviewWidget::updateSnapshot(const Db100Snapshot& snap) {
    snap_ = snap;
    update();
}

void ArmPreviewWidget::setTargetPreview(bool valid, double xMm, double yMm, double zMm) {
    hasTargetPreview_ = valid;
    targetX_ = xMm;
    targetY_ = yMm;
    targetZ_ = zMm;
    update();
}

void ArmPreviewWidget::paintEvent(QPaintEvent* /*event*/) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor(19, 23, 30));

    const double pad = 10.0;
    const double halfW = (static_cast<double>(width()) - pad * 3.0) * 0.5;
    const double h = static_cast<double>(height()) - pad * 2.0;
    if (halfW < 40.0 || h < 40.0) {
        return;
    }

    drawTopDown(p, QRectF(pad, pad, halfW, h));
    drawSideProfile(p, QRectF(pad * 2.0 + halfW, pad, halfW, h));
}

void ArmPreviewWidget::drawTopDown(QPainter& p, const QRectF& area) const {
    p.save();
    p.setPen(QColor(46, 56, 70));
    p.setBrush(QColor(24, 29, 38));
    p.drawRoundedRect(area, 6, 6);

    p.setPen(QColor(168, 184, 204));
    QFont titleFont = font();
    titleFont.setBold(true);
    titleFont.setPointSize(9);
    p.setFont(titleFont);
    p.drawText(area.adjusted(10, 6, -10, 0), Qt::AlignLeft | Qt::AlignTop,
               QStringLiteral("Top-Down Workspace (X-Y mm)"));

    // World bounds: X in [-170..170], Y in [-20..220]
    const QRectF plot = area.adjusted(12, 26, -12, -12);
    const double scale = std::min(plot.width() / 340.0, plot.height() / 240.0);
    const QPointF origin(plot.center().x(), plot.bottom() - 20.0 * scale);
    auto toScreen = [&](double xMm, double yMm) -> QPointF {
        return QPointF(origin.x() + xMm * scale, origin.y() - yMm * scale);
    };

    // Grid arcs (R = 80, 140, 200 mm)
    p.setPen(QPen(QColor(45, 55, 70), 1, Qt::DotLine));
    p.setBrush(Qt::NoBrush);
    for (double r : {80.0, 140.0, 200.0}) {
        const double sr = r * scale;
        p.drawArc(QRectF(origin.x() - sr, origin.y() - sr, sr * 2.0, sr * 2.0), 0, 180 * 16);
    }
    p.drawLine(toScreen(-160, 0), toScreen(160, 0));
    p.drawLine(toScreen(0, -10), toScreen(0, 210));

    // Calibrated pickup zone: X in [-55..55], Y in [95..140]
    const QPointF p1 = toScreen(-55, 140);
    const QPointF p3 = toScreen(55, 95);
    p.setPen(QPen(QColor(250, 204, 21), 1.6));
    p.setBrush(QColor(250, 204, 21, 28));
    p.drawRect(QRectF(p1, p3));

    // Place Right (85, 100) and Place Left (-85, 100) markers
    p.setPen(QPen(QColor(99, 102, 241), 1.2, Qt::DashLine));
    p.setBrush(QColor(99, 102, 241, 28));
    const QPointF pr = toScreen(85, 100);
    const QPointF pl = toScreen(-85, 100);
    p.drawRect(QRectF(pr.x() - 10, pr.y() - 10, 20, 20));
    p.drawRect(QRectF(pl.x() - 10, pl.y() - 10, 20, 20));

    // Detected vision object
    if (snap_.vision.camObjColorId > 0 || snap_.status.objDetected) {
        const QPointF objPt = toScreen(snap_.vision.camObjX, snap_.vision.camObjY);
        const QColor c = colorIdToQtColor(snap_.vision.camObjColorId);
        p.setPen(QPen(Qt::white, 1.5));
        p.setBrush(c);
        p.drawRect(QRectF(objPt.x() - 6, objPt.y() - 6, 12, 12));
    }

    // Target command crosshair
    if (hasTargetPreview_) {
        const QPointF tgtPt = toScreen(targetX_, targetY_);
        p.setPen(QPen(QColor(56, 189, 248), 1.5));
        p.drawLine(QPointF(tgtPt.x() - 6, tgtPt.y()), QPointF(tgtPt.x() + 6, tgtPt.y()));
        p.drawLine(QPointF(tgtPt.x(), tgtPt.y() - 6), QPointF(tgtPt.x(), tgtPt.y() + 6));
    }

    // Live arm projection from Base (0,0) to Act_X, Act_Y
    const QPointF tipPt = toScreen(snap_.telemetry.actX, snap_.telemetry.actY);
    p.setPen(QPen(QColor(244, 63, 94), 4.0, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(origin, tipPt);

    p.setPen(QPen(Qt::white, 1.5));
    p.setBrush(QColor(225, 29, 72));
    p.drawEllipse(origin, 6, 6);
    p.setBrush(snap_.telemetry.actGripper > 135.0f ? QColor(249, 115, 22) : QColor(34, 197, 94));
    p.drawEllipse(tipPt, 5, 5);

    p.restore();
}

void ArmPreviewWidget::drawSideProfile(QPainter& p, const QRectF& area) const {
    p.save();
    p.setPen(QColor(46, 56, 70));
    p.setBrush(QColor(24, 29, 38));
    p.drawRoundedRect(area, 6, 6);

    p.setPen(QColor(168, 184, 204));
    QFont titleFont = font();
    titleFont.setBold(true);
    titleFont.setPointSize(9);
    p.setFont(titleFont);
    p.drawText(area.adjusted(10, 6, -10, 0), Qt::AlignLeft | Qt::AlignTop,
               QStringLiteral("Side Profile (R-Z mm)"));

    // World bounds: R in [-40..250], Z in [0..220]
    const QRectF plot = area.adjusted(14, 26, -14, -14);
    const double scale = std::min(plot.width() / 290.0, plot.height() / 220.0);
    const QPointF origin(plot.left() + 40.0 * scale, plot.bottom() - 8.0);
    auto toScreen = [&](double rMm, double zMm) -> QPointF {
        return QPointF(origin.x() + rMm * scale, origin.y() - zMm * scale);
    };

    // Desk plane Z=0 and Pick plane Z=80 mm
    p.setPen(QPen(QColor(72, 85, 105), 2));
    p.drawLine(toScreen(-35, 0), toScreen(240, 0));
    p.setPen(QPen(QColor(250, 204, 21, 130), 1, Qt::DashLine));
    p.drawLine(toScreen(60, 80), toScreen(180, 80));

    // Compute planar links L0 -> L1 -> L2 -> L3
    const auto links = kin_.computePlanarLinks(
        snap_.telemetry.actShoulder, snap_.telemetry.actElbow);

    const QPointF jBase = toScreen(0.0, 0.0);
    const QPointF jShld = toScreen(links.r0, links.z0);
    const QPointF jElbw = toScreen(links.r1, links.z1);
    const QPointF jWrst = toScreen(links.r2, links.z2);
    const QPointF jTip = toScreen(links.rTip, links.zTip);

    // Base pedestal
    p.setPen(QPen(QColor(148, 163, 184), 5.0, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(jBase, jShld);
    // Upper arm L1
    p.setPen(QPen(QColor(239, 68, 68), 4.5, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(jShld, jElbw);
    // Forearm L2
    p.setPen(QPen(QColor(249, 115, 22), 4.0, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(jElbw, jWrst);
    // Wrist / Gripper L3
    p.setPen(QPen(QColor(56, 189, 248), 3.5, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(jWrst, jTip);

    // Joint pins
    p.setPen(QPen(Qt::white, 1.2));
    p.setBrush(QColor(30, 41, 59));
    for (const QPointF& j : {jShld, jElbw, jWrst}) {
        p.drawEllipse(j, 4.5, 4.5);
    }
    p.setBrush(snap_.telemetry.actGripper > 135.0f ? QColor(249, 115, 22) : QColor(34, 197, 94));
    p.drawEllipse(jTip, 5.0, 5.0);

    // Compact live angle summary in top-right
    QFont subFont = font();
    subFont.setPointSize(8);
    p.setFont(subFont);
    p.setPen(QColor(148, 163, 184));
    p.drawText(
        area.adjusted(10, 6, -10, 0),
        Qt::AlignRight | Qt::AlignTop,
        QStringLiteral("S:%1°  E:%2°  G:%3°")
            .arg(snap_.telemetry.actShoulder, 0, 'f', 0)
            .arg(snap_.telemetry.actElbow, 0, 'f', 0)
            .arg(snap_.telemetry.actGripper, 0, 'f', 0));

    p.restore();
}

}  // namespace mearm
