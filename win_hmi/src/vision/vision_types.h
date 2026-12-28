#pragma once

#include <array>
#include <cstdint>
#include <QImage>
#include <QMetaType>
#include <QPoint>
#include <QPointF>
#include <QRect>
#include <QString>
#include <QVector>

namespace mearm {

struct CameraDeviceInfo {
    int index = 0;
    QString name;
    bool isLogitechC270 = false;
    bool isVirtual = false;
};

struct VisionDetection {
    bool detected = false;
    int16_t colorId = 0;  // 0=None, 1=Red, 2=Green, 3=Blue, 4=Yellow
    QString colorName = QStringLiteral("None");
    double xMm = 0.0;
    double yMm = 0.0;
    double zMm = 80.0;
    double areaPx = 0.0;
    QRect bboxPx;
    QPoint contactPx;
};

struct VisionFrameResult {
    QImage annotatedImage;
    VisionDetection detection;
    double measuredFps = 0.0;
    int frameWidth = 640;
    int frameHeight = 480;
    bool calibrationActive = false;
    int pendingClicks = 0;
    bool syntheticDemo = false;
};

}  // namespace mearm

Q_DECLARE_METATYPE(mearm::CameraDeviceInfo)
Q_DECLARE_METATYPE(mearm::VisionDetection)
Q_DECLARE_METATYPE(mearm::VisionFrameResult)
