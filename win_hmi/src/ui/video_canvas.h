#pragma once

#include <QImage>
#include <QPointF>
#include <QRectF>
#include <QWidget>

namespace mearm {

class VideoCanvas : public QWidget {
    Q_OBJECT

public:
    explicit VideoCanvas(QWidget* parent = nullptr);

    void setFrame(const QImage& image, double fps, bool calibrationActive);
    void clearFrame(const QString& placeholderText = QStringLiteral("Camera Stopped — Click Start Camera or Enable Demo Feed"));
    void setCalibrationMode(bool active);

signals:
    void imageClicked(double u, double v);
    void calibrationResetRequested();
    void hoverPixelChanged(bool valid, int u, int v);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void leaveEvent(QEvent* event) override;

private:
    QRectF computeImageDrawRect() const;
    bool mapWidgetToImage(const QPointF& widgetPt, QPointF& imagePt) const;

    QImage frame_;
    QString placeholder_;
    double measuredFps_ = 0.0;
    bool calibrationMode_ = false;
    bool hasHover_ = false;
    QPointF hoverImagePt_;
};

}  // namespace mearm
