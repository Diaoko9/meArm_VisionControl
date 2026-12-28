#include "ui/video_canvas.h"

#include <algorithm>
#include <cmath>
#include <QMouseEvent>
#include <QPainter>

namespace mearm {

VideoCanvas::VideoCanvas(QWidget* parent)
    : QWidget(parent),
      placeholder_(QStringLiteral("Camera Stopped — Click 'Start Camera' or enable 'Synthetic Demo'")) {
    setMinimumSize(480, 360);
    setMouseTracking(true);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void VideoCanvas::setFrame(const QImage& image, double fps, bool calibrationActive) {
    frame_ = image;
    measuredFps_ = fps;
    calibrationMode_ = calibrationActive;
    setCursor(calibrationMode_ ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

void VideoCanvas::clearFrame(const QString& placeholderText) {
    frame_ = QImage();
    placeholder_ = placeholderText;
    measuredFps_ = 0.0;
    hasHover_ = false;
    update();
}

void VideoCanvas::setCalibrationMode(bool active) {
    calibrationMode_ = active;
    setCursor(calibrationMode_ ? Qt::CrossCursor : Qt::ArrowCursor);
    update();
}

QRectF VideoCanvas::computeImageDrawRect() const {
    if (frame_.isNull() || frame_.width() <= 0 || frame_.height() <= 0) {
        return {};
    }
    const double widgetW = static_cast<double>(width());
    const double widgetH = static_cast<double>(height());
    const double imgW = static_cast<double>(frame_.width());
    const double imgH = static_cast<double>(frame_.height());

    const double scale = std::min(widgetW / imgW, widgetH / imgH);
    const double drawW = imgW * scale;
    const double drawH = imgH * scale;
    const double x = (widgetW - drawW) * 0.5;
    const double y = (widgetH - drawH) * 0.5;
    return QRectF(x, y, drawW, drawH);
}

bool VideoCanvas::mapWidgetToImage(const QPointF& widgetPt, QPointF& imagePt) const {
    const QRectF drawRect = computeImageDrawRect();
    if (drawRect.isEmpty() || !drawRect.contains(widgetPt)) {
        return false;
    }
    const double u = ((widgetPt.x() - drawRect.left()) / drawRect.width()) * frame_.width();
    const double v = ((widgetPt.y() - drawRect.top()) / drawRect.height()) * frame_.height();
    imagePt = QPointF(
        std::clamp(u, 0.0, static_cast<double>(frame_.width() - 1)),
        std::clamp(v, 0.0, static_cast<double>(frame_.height() - 1)));
    return true;
}

void VideoCanvas::paintEvent(QPaintEvent* /*event*/) {
    QPainter p(this);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    p.fillRect(rect(), QColor(16, 19, 24));

    if (frame_.isNull()) {
        p.setPen(QColor(150, 162, 178));
        QFont f = font();
        f.setPointSize(11);
        p.setFont(f);
        p.drawText(rect().adjusted(20, 20, -20, -20), Qt::AlignCenter | Qt::TextWordWrap, placeholder_);

        p.setPen(QPen(QColor(46, 54, 66), 1, Qt::DashLine));
        p.drawRect(rect().adjusted(8, 8, -9, -9));
        return;
    }

    const QRectF drawRect = computeImageDrawRect();
    p.drawImage(drawRect, frame_);

    // Subtle FPS & pixel readout pill in bottom-right of video frame
    const QString badge = hasHover_ && calibrationMode_
        ? QStringLiteral("px (%1, %2) | %3 FPS")
              .arg(static_cast<int>(std::lround(hoverImagePt_.x())))
              .arg(static_cast<int>(std::lround(hoverImagePt_.y())))
              .arg(measuredFps_, 0, 'f', 1)
        : QStringLiteral("%1x%2 | %3 FPS")
              .arg(frame_.width())
              .arg(frame_.height())
              .arg(measuredFps_, 0, 'f', 1);

    QFont badgeFont = font();
    badgeFont.setPointSize(9);
    badgeFont.setBold(true);
    p.setFont(badgeFont);
    const QFontMetrics fm(badgeFont);
    const QSize textSize = fm.size(Qt::TextSingleLine, badge);
    const QRectF pillRect(
        drawRect.right() - textSize.width() - 18,
        drawRect.bottom() - textSize.height() - 12,
        textSize.width() + 12,
        textSize.height() + 6);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(14, 18, 24, 190));
    p.drawRoundedRect(pillRect, 4, 4);
    p.setPen(QColor(215, 228, 242));
    p.drawText(pillRect, Qt::AlignCenter, badge);

    if (calibrationMode_) {
        p.setPen(QPen(QColor(250, 204, 21), 2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(drawRect.adjusted(1, 1, -1, -1));
    }
}

void VideoCanvas::mousePressEvent(QMouseEvent* event) {
    if (!calibrationMode_ || frame_.isNull()) {
        QWidget::mousePressEvent(event);
        return;
    }
    if (event->button() == Qt::RightButton) {
        emit calibrationResetRequested();
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton) {
        QPointF imgPt;
        if (mapWidgetToImage(event->position(), imgPt)) {
            emit imageClicked(imgPt.x(), imgPt.y());
            event->accept();
            return;
        }
    }
    QWidget::mousePressEvent(event);
}

void VideoCanvas::mouseMoveEvent(QMouseEvent* event) {
    QPointF imgPt;
    if (mapWidgetToImage(event->position(), imgPt)) {
        hasHover_ = true;
        hoverImagePt_ = imgPt;
        emit hoverPixelChanged(
            true,
            static_cast<int>(std::lround(imgPt.x())),
            static_cast<int>(std::lround(imgPt.y())));
        if (calibrationMode_) {
            update();
        }
    } else if (hasHover_) {
        hasHover_ = false;
        emit hoverPixelChanged(false, 0, 0);
        if (calibrationMode_) {
            update();
        }
    }
    QWidget::mouseMoveEvent(event);
}

void VideoCanvas::leaveEvent(QEvent* event) {
    hasHover_ = false;
    emit hoverPixelChanged(false, 0, 0);
    QWidget::leaveEvent(event);
}

}  // namespace mearm
