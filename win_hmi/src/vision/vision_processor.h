#pragma once

#include "core/app_settings.h"
#include "vision/vision_types.h"

#include <array>
#include <cstdint>
#include <optional>
#include <QPointF>
#include <QVector>
#include <opencv2/core.hpp>

namespace mearm {

class VisionProcessor {
public:
    explicit VisionProcessor(VisionAppConfig config = {});

    void setConfig(const VisionAppConfig& config);
    const VisionAppConfig& config() const { return config_; }

    void setColorFilter(int16_t colorFilterId);  // 0=Any, 1=Red, 2=Green, 3=Blue, 4=Yellow
    int16_t colorFilter() const { return colorFilterId_; }

    void setPickZMm(double zMm);
    void setCalibrationPixels(const std::array<QPointF, 4>& pixels);
    void setCalibrationWorld(const std::array<QPointF, 4>& worldMm);
    const std::array<QPointF, 4>& calibrationPixels() const { return config_.calibPixels; }
    const std::array<QPointF, 4>& calibrationWorld() const { return config_.calibWorldMm; }

    bool hasValidHomography() const { return !homography_.empty(); }
    std::optional<QPointF> pixelToDeskXy(double u, double v) const;
    std::optional<QPointF> deskXyToPixel(double xMm, double yMm) const;

    // Interactive 4-point calibration helpers
    void setCalibrationMode(bool active);
    bool calibrationMode() const { return calibrationMode_; }
    void resetClickedCorners();
    int clickedCornerCount() const { return static_cast<int>(clickedCorners_.size()); }
    // Returns true when 4th valid corner completes and updates homography
    bool addCalibrationClick(double u, double v, QString* feedbackOut = nullptr);

    // Core detection + annotated debug frame rendering
    VisionDetection processFrame(const cv::Mat& bgrFrame, cv::Mat* annotatedOut = nullptr);

    // Offline synthetic test frame matching the current homography & desk zone
    cv::Mat renderSyntheticDemoFrame(
        int16_t blockColorId, QPointF blockWorldMm, bool showBlock = true) const;

    static QImage matBgrToQImage(const cv::Mat& bgr);

private:
    void recomputeHomography();
    cv::Mat buildRoiMask(const cv::Size& size) const;
    void drawAnnotations(
        cv::Mat& dbg, const VisionDetection& det, bool hasRawBbox) const;

    VisionAppConfig config_;
    int16_t colorFilterId_ = 0;
    bool calibrationMode_ = false;
    QVector<QPointF> clickedCorners_;

    cv::Mat homography_;
    cv::Mat invHomography_;
    cv::Mat morphKernel_;

    bool hasSmoothed_ = false;
    QPointF smoothedXy_;
    int16_t smoothedColorId_ = 0;
};

}  // namespace mearm
