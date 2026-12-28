#include "vision/camera_worker.h"

#include "vision/camera_enumerator.h"

#include <algorithm>
#include <QTimer>
#include <opencv2/imgproc.hpp>

namespace mearm {

CameraWorker::CameraWorker(QObject* parent) : QObject(parent) {}

CameraWorker::~CameraWorker() {
    shutdown();
}

void CameraWorker::initialize(const VisionAppConfig& config) {
    config_ = config;
    processor_.setConfig(config_);
    if (!grabTimer_) {
        grabTimer_ = new QTimer(this);
        grabTimer_->setTimerType(Qt::PreciseTimer);
        connect(grabTimer_, &QTimer::timeout, this, &CameraWorker::onGrabTick);
    }
}

void CameraWorker::startCamera(int deviceIndex, bool syntheticDemoMode) {
    if (!grabTimer_) {
        initialize(config_);
    }
    stopCamera();

    demoMode_ = syntheticDemoMode;
    const int intervalMs = std::max(25, static_cast<int>(1000.0 / std::max(1.0, config_.targetFps)));

    if (demoMode_) {
        running_ = true;
        fpsFrames_ = 0;
        measuredFps_ = 0.0;
        fpsTimer_.start();
        grabTimer_->start(intervalMs);
        emit cameraStateChanged(true, true, QStringLiteral("Synthetic C270 Demo Feed (640x480)"));
        emit logMessage(QStringLiteral("INFO"), QStringLiteral("Started Synthetic Logitech C270 Demo Feed."));
        onGrabTick();
        return;
    }

    int targetIdx = deviceIndex;
    if (targetIdx < 0) {
        const auto devices = CameraEnumerator::enumerateDevices();
        targetIdx = CameraEnumerator::selectPreferredIndex(devices);
    }

    QString backendName;
    if (!openCaptureDevice(targetIdx, &backendName)) {
        emit cameraStateChanged(false, false, QStringLiteral("Failed to open camera #%1").arg(targetIdx));
        emit logMessage(
            QStringLiteral("ERROR"),
            QStringLiteral("Could not open camera index %1. Check USB connection or enable Synthetic Demo mode.")
                .arg(targetIdx));
        return;
    }

    activeDeviceIndex_ = targetIdx;
    running_ = true;
    fpsFrames_ = 0;
    measuredFps_ = 0.0;
    fpsTimer_.start();
    grabTimer_->start(intervalMs);

    const int actualW = static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_WIDTH));
    const int actualH = static_cast<int>(capture_.get(cv::CAP_PROP_FRAME_HEIGHT));
    emit cameraStateChanged(
        true, false,
        QStringLiteral("Camera #%1 (%2x%3 via %4)").arg(targetIdx).arg(actualW).arg(actualH).arg(backendName));
    emit logMessage(
        QStringLiteral("INFO"),
        QStringLiteral("Opened camera #%1 (%2x%3 MJPG via %4 @ %5 Hz).")
            .arg(targetIdx)
            .arg(actualW)
            .arg(actualH)
            .arg(backendName)
            .arg(config_.targetFps, 0, 'f', 0));
}

void CameraWorker::stopCamera() {
    if (grabTimer_) {
        grabTimer_->stop();
    }
    if (capture_.isOpened()) {
        capture_.release();
    }
    if (running_) {
        running_ = false;
        emit detectionUpdated(false, 0.0f, 0.0f, 0.0f, 0);
        emit cameraStateChanged(false, demoMode_, QStringLiteral("Camera Stopped"));
        emit logMessage(QStringLiteral("INFO"), QStringLiteral("Camera capture stopped."));
    }
}

void CameraWorker::shutdown() {
    stopCamera();
}

void CameraWorker::setColorFilter(int16_t colorFilterId) {
    processor_.setColorFilter(colorFilterId);
}

void CameraWorker::setPickZMm(double zMm) {
    config_.pickZMm = zMm;
    processor_.setPickZMm(zMm);
}

void CameraWorker::setCalibrationMode(bool active) {
    processor_.setCalibrationMode(active);
    emit logMessage(
        QStringLiteral("INFO"),
        active ? QStringLiteral("4-point desk calibration ENABLED. Click P1..P4 on live video.")
               : QStringLiteral("4-point desk calibration disabled."));
}

void CameraWorker::resetCalibrationClicks() {
    processor_.resetClickedCorners();
    emit logMessage(QStringLiteral("INFO"), QStringLiteral("Reset pending calibration clicks."));
}

void CameraWorker::handleCalibrationClick(double u, double v) {
    QString feedback;
    const bool completed = processor_.addCalibrationClick(u, v, &feedback);
    if (!feedback.isEmpty()) {
        emit logMessage(completed ? QStringLiteral("INFO") : QStringLiteral("CMD"), feedback);
    }
    if (completed) {
        config_.calibPixels = processor_.calibrationPixels();
        emit calibrationUpdated(config_.calibPixels);
    }
}

void CameraWorker::setCalibrationPixels(const CalibQuad& pixels) {
    config_.calibPixels = pixels;
    processor_.setCalibrationPixels(pixels);
}

void CameraWorker::setDemoBlock(bool visible, int16_t colorId, double worldXMm, double worldYMm) {
    demoShowBlock_ = visible;
    demoColorId_ = colorId;
    demoWorldMm_ = QPointF(worldXMm, worldYMm);
}

bool CameraWorker::openCaptureDevice(int index, QString* backendUsed) {
    struct BackendAttempt {
        int api;
        const char* name;
    };

#ifdef _WIN32
    const BackendAttempt attempts[] = {
        {cv::CAP_DSHOW, "DirectShow"},
        {cv::CAP_MSMF, "MediaFoundation"},
        {cv::CAP_ANY, "Auto"}
    };
#else
    const BackendAttempt attempts[] = {
        {cv::CAP_V4L2, "V4L2"},
        {cv::CAP_ANY, "Auto"}
    };
#endif

    for (const auto& attempt : attempts) {
        if (!capture_.open(index, attempt.api)) {
            continue;
        }
        capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        capture_.set(cv::CAP_PROP_FRAME_WIDTH, config_.frameWidth);
        capture_.set(cv::CAP_PROP_FRAME_HEIGHT, config_.frameHeight);
        capture_.set(cv::CAP_PROP_FPS, config_.targetFps);
        capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);

        cv::Mat testFrame;
        if (capture_.read(testFrame) && !testFrame.empty()) {
            if (backendUsed) {
                *backendUsed = QString::fromLatin1(attempt.name);
            }
            return true;
        }
        capture_.release();
    }
    return false;
}

void CameraWorker::onGrabTick() {
    if (!running_) {
        return;
    }

    cv::Mat frame;
    if (demoMode_) {
        frame = processor_.renderSyntheticDemoFrame(demoColorId_, demoWorldMm_, demoShowBlock_);
    } else {
        if (!capture_.isOpened() || !capture_.read(frame) || frame.empty()) {
            return;
        }
        if (frame.cols != config_.frameWidth || frame.rows != config_.frameHeight) {
            cv::resize(frame, frame, cv::Size(config_.frameWidth, config_.frameHeight));
        }
    }

    cv::Mat annotated;
    const VisionDetection det = processor_.processFrame(frame, &annotated);

    ++fpsFrames_;
    if (fpsTimer_.elapsed() >= 500) {
        measuredFps_ = (static_cast<double>(fpsFrames_) * 1000.0) /
                       static_cast<double>(fpsTimer_.elapsed());
        fpsFrames_ = 0;
        fpsTimer_.restart();
    }

    VisionFrameResult res;
    res.annotatedImage = VisionProcessor::matBgrToQImage(annotated);
    res.detection = det;
    res.measuredFps = measuredFps_;
    res.frameWidth = frame.cols;
    res.frameHeight = frame.rows;
    res.calibrationActive = processor_.calibrationMode();
    res.pendingClicks = processor_.clickedCornerCount();
    res.syntheticDemo = demoMode_;

    emit detectionUpdated(
        det.detected,
        static_cast<float>(det.xMm),
        static_cast<float>(det.yMm),
        static_cast<float>(det.zMm),
        det.colorId);
    emit frameProcessed(res);
}

}  // namespace mearm
