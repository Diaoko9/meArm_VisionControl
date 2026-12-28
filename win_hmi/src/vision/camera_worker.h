#pragma once

#include "core/app_settings.h"
#include "vision/vision_processor.h"
#include "vision/vision_types.h"

#include <array>
#include <cstdint>
#include <QElapsedTimer>
#include <QObject>
#include <QPointF>
#include <QString>
#include <opencv2/videoio.hpp>

class QTimer;

namespace mearm {

class CameraWorker : public QObject {
    Q_OBJECT

public:
    explicit CameraWorker(QObject* parent = nullptr);
    ~CameraWorker() override;

public slots:
    void initialize(const mearm::VisionAppConfig& config);
    void startCamera(int deviceIndex, bool syntheticDemoMode);
    void stopCamera();
    void shutdown();

    void setColorFilter(int16_t colorFilterId);
    void setPickZMm(double zMm);
    void setCalibrationMode(bool active);
    void resetCalibrationClicks();
    void handleCalibrationClick(double u, double v);
    void setCalibrationPixels(const mearm::CalibQuad& pixels);
    void setDemoBlock(bool visible, int16_t colorId, double worldXMm, double worldYMm);

signals:
    void cameraStateChanged(bool running, bool demoMode, const QString& detail);
    void frameProcessed(const mearm::VisionFrameResult& result);
    void detectionUpdated(bool detected, float xMm, float yMm, float zMm, int16_t colorId);
    void calibrationUpdated(const mearm::CalibQuad& pixels);
    void logMessage(const QString& level, const QString& message);

private slots:
    void onGrabTick();

private:
    bool openCaptureDevice(int index, QString* backendUsed);

    VisionAppConfig config_;
    VisionProcessor processor_;
    cv::VideoCapture capture_;
    QTimer* grabTimer_ = nullptr;

    bool running_ = false;
    bool demoMode_ = false;
    int activeDeviceIndex_ = 0;

    bool demoShowBlock_ = true;
    int16_t demoColorId_ = 1;  // Red
    QPointF demoWorldMm_{0.0, 118.0};

    QElapsedTimer fpsTimer_;
    int fpsFrames_ = 0;
    double measuredFps_ = 0.0;
};

}  // namespace mearm
