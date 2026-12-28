#include "vision/vision_processor.h"

#include "core/db100_codec.h"

#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace mearm {
namespace {

struct HsvBand {
    cv::Scalar lower;
    cv::Scalar upper;
};

struct ColorPreset {
    int16_t id;
    const char* name;
    cv::Scalar drawBgr;
    std::vector<HsvBand> bands;
};

// Exact HSV ranges & draw colors from src/mearm_control/mearm_control/camera_driver_node.py
const std::vector<ColorPreset>& colorPresets() {
    static const std::vector<ColorPreset> kPresets = {
        {1, "Red", cv::Scalar(40, 40, 240), {
            {cv::Scalar(0, 130, 80), cv::Scalar(10, 255, 255)},
            {cv::Scalar(165, 130, 80), cv::Scalar(180, 255, 255)},
        }},
        {2, "Green", cv::Scalar(50, 220, 50), {
            {cv::Scalar(36, 90, 60), cv::Scalar(86, 255, 255)},
        }},
        {3, "Blue", cv::Scalar(240, 120, 40), {
            {cv::Scalar(95, 110, 60), cv::Scalar(132, 255, 255)},
        }},
        {4, "Yellow", cv::Scalar(30, 220, 245), {
            {cv::Scalar(18, 120, 80), cv::Scalar(34, 255, 255)},
        }},
    };
    return kPresets;
}

cv::Scalar colorDrawBgr(int16_t colorId) {
    for (const auto& p : colorPresets()) {
        if (p.id == colorId) {
            return p.drawBgr;
        }
    }
    return cv::Scalar(0, 255, 0);
}

}  // namespace

VisionProcessor::VisionProcessor(VisionAppConfig config)
    : config_(std::move(config)),
      morphKernel_(cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5))) {
    recomputeHomography();
}

void VisionProcessor::setConfig(const VisionAppConfig& config) {
    config_ = config;
    hasSmoothed_ = false;
    recomputeHomography();
}

void VisionProcessor::setColorFilter(int16_t colorFilterId) {
    colorFilterId_ = (colorFilterId >= 0 && colorFilterId <= 4) ? colorFilterId : 0;
    hasSmoothed_ = false;
}

void VisionProcessor::setPickZMm(double zMm) {
    config_.pickZMm = zMm;
}

void VisionProcessor::setCalibrationPixels(const std::array<QPointF, 4>& pixels) {
    config_.calibPixels = pixels;
    hasSmoothed_ = false;
    recomputeHomography();
}

void VisionProcessor::setCalibrationWorld(const std::array<QPointF, 4>& worldMm) {
    config_.calibWorldMm = worldMm;
    hasSmoothed_ = false;
    recomputeHomography();
}

void VisionProcessor::recomputeHomography() {
    std::vector<cv::Point2f> srcPts;
    std::vector<cv::Point2f> dstPts;
    srcPts.reserve(4);
    dstPts.reserve(4);
    for (int i = 0; i < 4; ++i) {
        srcPts.emplace_back(
            static_cast<float>(config_.calibPixels[i].x()),
            static_cast<float>(config_.calibPixels[i].y()));
        dstPts.emplace_back(
            static_cast<float>(config_.calibWorldMm[i].x()),
            static_cast<float>(config_.calibWorldMm[i].y()));
    }
    homography_ = cv::findHomography(srcPts, dstPts);
    if (!homography_.empty()) {
        invHomography_ = homography_.inv();
    } else {
        invHomography_.release();
    }
}

std::optional<QPointF> VisionProcessor::pixelToDeskXy(double u, double v) const {
    if (homography_.empty()) {
        return std::nullopt;
    }
    std::vector<cv::Point2f> in = {cv::Point2f(static_cast<float>(u), static_cast<float>(v))};
    std::vector<cv::Point2f> out;
    cv::perspectiveTransform(in, out, homography_);
    if (out.empty() || !std::isfinite(out[0].x) || !std::isfinite(out[0].y)) {
        return std::nullopt;
    }
    return QPointF(out[0].x, out[0].y);
}

std::optional<QPointF> VisionProcessor::deskXyToPixel(double xMm, double yMm) const {
    if (invHomography_.empty()) {
        return std::nullopt;
    }
    std::vector<cv::Point2f> in = {cv::Point2f(static_cast<float>(xMm), static_cast<float>(yMm))};
    std::vector<cv::Point2f> out;
    cv::perspectiveTransform(in, out, invHomography_);
    if (out.empty() || !std::isfinite(out[0].x) || !std::isfinite(out[0].y)) {
        return std::nullopt;
    }
    return QPointF(out[0].x, out[0].y);
}

void VisionProcessor::setCalibrationMode(bool active) {
    calibrationMode_ = active;
    if (!active) {
        clickedCorners_.clear();
    }
}

void VisionProcessor::resetClickedCorners() {
    clickedCorners_.clear();
}

bool VisionProcessor::addCalibrationClick(double u, double v, QString* feedbackOut) {
    if (!calibrationMode_) {
        return false;
    }
    // Guard against accidental rapid double-clicks on the same spot (< 12 px)
    if (!clickedCorners_.isEmpty()) {
        const QPointF& prev = clickedCorners_.last();
        const double dx = u - prev.x();
        const double dy = v - prev.y();
        if (dx * dx + dy * dy < 144.0) {
            if (feedbackOut) {
                *feedbackOut = QStringLiteral("Ignored duplicate click too close to previous point.");
            }
            return false;
        }
    }

    clickedCorners_.append(QPointF(u, v));
    const int count = static_cast<int>(clickedCorners_.size());
    const QPointF targetWorld = config_.calibWorldMm[count - 1];

    if (count < 4) {
        if (feedbackOut) {
            *feedbackOut = QStringLiteral("Corner P%1/4 clicked at (%2, %3) -> (%4, %5) mm")
                               .arg(count)
                               .arg(u, 0, 'f', 0)
                               .arg(v, 0, 'f', 0)
                               .arg(targetWorld.x(), 0, 'f', 0)
                               .arg(targetWorld.y(), 0, 'f', 0);
        }
        return false;
    }

    std::vector<cv::Point2f> poly;
    poly.reserve(4);
    for (int i = 0; i < 4; ++i) {
        poly.emplace_back(
            static_cast<float>(clickedCorners_[i].x()),
            static_cast<float>(clickedCorners_[i].y()));
    }
    const double quadArea = cv::contourArea(poly);
    if (quadArea < 400.0) {
        clickedCorners_.clear();
        if (feedbackOut) {
            *feedbackOut = QStringLiteral("Rejected degenerate calibration quad (area=%1 px^2). Click 4 distinct corners.")
                               .arg(quadArea, 0, 'f', 0);
        }
        return false;
    }

    std::array<QPointF, 4> nextPixels;
    for (int i = 0; i < 4; ++i) {
        nextPixels[i] = clickedCorners_[i];
    }
    clickedCorners_.clear();
    setCalibrationPixels(nextPixels);

    if (feedbackOut) {
        *feedbackOut = QStringLiteral("Homography updated! Area=%1 px^2. Click 'Save Calibration' to persist.")
                           .arg(quadArea, 0, 'f', 0);
    }
    return true;
}

cv::Mat VisionProcessor::buildRoiMask(const cv::Size& size) const {
    cv::Mat roi = cv::Mat::zeros(size, CV_8UC1);
    std::vector<cv::Point> quad;
    quad.reserve(4);
    for (int i = 0; i < 4; ++i) {
        quad.emplace_back(
            static_cast<int>(std::lround(config_.calibPixels[i].x())),
            static_cast<int>(std::lround(config_.calibPixels[i].y())));
    }
    cv::fillPoly(roi, std::vector<std::vector<cv::Point>>{quad}, cv::Scalar(255));
    // 8 px margin so objects touching the calibrated desk boundary stay cleanly segmented
    static const cv::Mat padKernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(17, 17));
    cv::Mat padded;
    cv::dilate(roi, padded, padKernel);
    return padded;
}

VisionDetection VisionProcessor::processFrame(const cv::Mat& bgrFrame, cv::Mat* annotatedOut) {
    VisionDetection best;
    if (bgrFrame.empty()) {
        return best;
    }

    cv::Mat blurred;
    cv::GaussianBlur(bgrFrame, blurred, cv::Size(5, 5), 0);
    cv::Mat hsv;
    cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);
    const cv::Mat roiMask = buildRoiMask(hsv.size());

    double bestArea = 0.0;
    for (const auto& preset : colorPresets()) {
        if (colorFilterId_ != 0 && preset.id != colorFilterId_) {
            continue;
        }
        cv::Mat mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
        for (const auto& band : preset.bands) {
            cv::Mat sub;
            cv::inRange(hsv, band.lower, band.upper, sub);
            cv::bitwise_or(mask, sub, mask);
        }

        cv::bitwise_and(mask, roiMask, mask);
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, morphKernel_);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, morphKernel_);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& cnt : contours) {
            const double area = cv::contourArea(cnt);
            if (area < config_.minContourAreaPx || area > config_.maxContourAreaPx) {
                continue;
            }
            const cv::Rect bbox = cv::boundingRect(cnt);
            const cv::Moments m = cv::moments(cnt);
            if (m.m00 <= 1e-5) {
                continue;
            }
            const double contactU = m.m10 / m.m00;
            const double contactV = static_cast<double>(bbox.y) +
                                    static_cast<double>(bbox.height) * config_.contactYRatio;

            const auto xyOpt = pixelToDeskXy(contactU, contactV);
            if (!xyOpt.has_value()) {
                continue;
            }
            const double wx = xyOpt->x();
            const double wy = xyOpt->y();
            if (wx < config_.workspaceMinXMm || wx > config_.workspaceMaxXMm) {
                continue;
            }
            if (wy < config_.workspaceMinYMm || wy > config_.workspaceMaxYMm) {
                continue;
            }

            if (area > bestArea) {
                bestArea = area;
                best.detected = true;
                best.colorId = preset.id;
                best.colorName = QString::fromLatin1(preset.name);
                best.xMm = wx;
                best.yMm = wy;
                best.zMm = config_.pickZMm;
                best.areaPx = area;
                best.bboxPx = QRect(bbox.x, bbox.y, bbox.width, bbox.height);
                best.contactPx = QPoint(
                    static_cast<int>(std::lround(contactU)),
                    static_cast<int>(std::lround(contactV)));
            }
        }
    }

    if (best.detected) {
        if (!hasSmoothed_ || smoothedColorId_ != best.colorId) {
            smoothedXy_ = QPointF(best.xMm, best.yMm);
            smoothedColorId_ = best.colorId;
            hasSmoothed_ = true;
        } else {
            const double a = std::clamp(config_.emaAlpha, 0.05, 1.0);
            smoothedXy_.setX(a * best.xMm + (1.0 - a) * smoothedXy_.x());
            smoothedXy_.setY(a * best.yMm + (1.0 - a) * smoothedXy_.y());
        }
        best.xMm = smoothedXy_.x();
        best.yMm = smoothedXy_.y();
    } else {
        hasSmoothed_ = false;
        smoothedColorId_ = 0;
    }

    if (annotatedOut) {
        *annotatedOut = bgrFrame.clone();
        drawAnnotations(*annotatedOut, best, best.detected);
    }

    return best;
}

void VisionProcessor::drawAnnotations(
    cv::Mat& dbg, const VisionDetection& det, bool hasRawBbox) const {
    // 1. Dim background outside calibrated desk quad (0.45x brightness)
    cv::Mat roiVis = cv::Mat::zeros(dbg.size(), CV_8UC1);
    std::vector<cv::Point> quad;
    quad.reserve(4);
    for (int i = 0; i < 4; ++i) {
        quad.emplace_back(
            static_cast<int>(std::lround(config_.calibPixels[i].x())),
            static_cast<int>(std::lround(config_.calibPixels[i].y())));
    }
    cv::fillPoly(roiVis, std::vector<std::vector<cv::Point>>{quad}, cv::Scalar(255));

    cv::Mat dimmed;
    dbg.convertTo(dimmed, -1, 0.45, 0.0);
    dbg.copyTo(dimmed, roiVis);
    dimmed.copyTo(dbg);

    // 2. Draw calibrated pickup zone quad and corner labels
    cv::polylines(dbg, quad, true, cv::Scalar(0, 230, 255), 2, cv::LINE_AA);
    for (int i = 0; i < 4; ++i) {
        const cv::Point& pt = quad[i];
        const QPointF& w = config_.calibWorldMm[i];
        cv::circle(dbg, pt, 5, cv::Scalar(0, 220, 255), -1, cv::LINE_AA);
        const std::string lbl = QStringLiteral("P%1(%2,%3)")
                                    .arg(i + 1)
                                    .arg(w.x(), 0, 'f', 0)
                                    .arg(w.y(), 0, 'f', 0)
                                    .toStdString();
        cv::putText(
            dbg, lbl, cv::Point(pt.x + 6, std::max(36, pt.y - 6)),
            cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(0, 220, 255), 1, cv::LINE_AA);
    }

    // 3. Draw pending calibration clicks
    for (int i = 0; i < clickedCorners_.size(); ++i) {
        const cv::Point cp(
            static_cast<int>(std::lround(clickedCorners_[i].x())),
            static_cast<int>(std::lround(clickedCorners_[i].y())));
        cv::circle(dbg, cp, 6, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
        cv::putText(
            dbg, std::to_string(i + 1), cv::Point(cp.x + 8, cp.y + 4),
            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 80, 255), 2, cv::LINE_AA);
    }

    // 4. Draw active detection bounding box, contact crosshair & coordinates
    if (det.detected && hasRawBbox) {
        const cv::Scalar col = colorDrawBgr(det.colorId);
        const cv::Rect r(det.bboxPx.x(), det.bboxPx.y(), det.bboxPx.width(), det.bboxPx.height());
        cv::rectangle(dbg, r, col, 2, cv::LINE_AA);
        cv::drawMarker(
            dbg, cv::Point(det.contactPx.x(), det.contactPx.y()),
            cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 14, 2, cv::LINE_AA);

        const std::string label = QStringLiteral("%1 (%2, %3, %4mm)")
                                      .arg(det.colorName.toUpper())
                                      .arg(det.xMm, 0, 'f', 0)
                                      .arg(det.yMm, 0, 'f', 0)
                                      .arg(det.zMm, 0, 'f', 0)
                                      .toStdString();
        cv::putText(
            dbg, label, cv::Point(r.x, std::max(44, r.y - 8)),
            cv::FONT_HERSHEY_SIMPLEX, 0.52, col, 2, cv::LINE_AA);
    }

    // 5. Top HUD bar
    std::string hud;
    if (calibrationMode_) {
        const int nextIdx = std::min(static_cast<int>(clickedCorners_.size()), 3);
        const QPointF& tw = config_.calibWorldMm[nextIdx];
        hud = QStringLiteral("CALIBRATE: Click P%1/4 -> (%2, %3 mm) | Right-Click: Reset")
                  .arg(nextIdx + 1)
                  .arg(tw.x(), 0, 'f', 0)
                  .arg(tw.y(), 0, 'f', 0)
                  .toStdString();
    } else {
        hud = QStringLiteral("ACTIVE PICK ZONE | Filter: %1 | Z=%2 mm")
                  .arg(colorIdToFilterName(colorFilterId_))
                  .arg(config_.pickZMm, 0, 'f', 0)
                  .toStdString();
    }
    cv::rectangle(dbg, cv::Point(0, 0), cv::Point(dbg.cols, 28), cv::Scalar(22, 26, 32), -1);
    cv::putText(
        dbg, hud, cv::Point(10, 19),
        cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(0, 235, 255), 1, cv::LINE_AA);
}

cv::Mat VisionProcessor::renderSyntheticDemoFrame(
    int16_t blockColorId, QPointF blockWorldMm, bool showBlock) const {
    cv::Mat frame(config_.frameHeight, config_.frameWidth, CV_8UC3, cv::Scalar(155, 152, 148));

    // Subtle desk mat texture & grid lines
    cv::rectangle(frame, cv::Point(20, 40), cv::Point(frame.cols - 20, frame.rows - 20),
                  cv::Scalar(135, 132, 128), -1);
    for (int x = 40; x < frame.cols - 20; x += 40) {
        cv::line(frame, cv::Point(x, 40), cv::Point(x, frame.rows - 20), cv::Scalar(126, 124, 120), 1);
    }
    for (int y = 60; y < frame.rows - 20; y += 40) {
        cv::line(frame, cv::Point(20, y), cv::Point(frame.cols - 20, y), cv::Scalar(126, 124, 120), 1);
    }

    if (showBlock && blockColorId >= 1 && blockColorId <= 4) {
        const auto pxOpt = deskXyToPixel(blockWorldMm.x(), blockWorldMm.y());
        if (pxOpt.has_value()) {
            cv::Scalar fillBgr(25, 25, 225);  // Red
            if (blockColorId == 2) fillBgr = cv::Scalar(35, 210, 40);    // Green
            else if (blockColorId == 3) fillBgr = cv::Scalar(225, 95, 25);  // Blue
            else if (blockColorId == 4) fillBgr = cv::Scalar(20, 225, 235); // Yellow

            const int cx = static_cast<int>(std::lround(pxOpt->x()));
            const int cy = static_cast<int>(std::lround(pxOpt->y()));
            // Place box so its contact_y_ratio (0.68) lands at cy
            const int bw = 24;
            const int bh = 26;
            const int bx = cx - bw / 2;
            const int by = static_cast<int>(std::lround(cy - bh * config_.contactYRatio));
            cv::rectangle(frame, cv::Rect(bx, by, bw, bh), fillBgr, -1);
            cv::rectangle(frame, cv::Rect(bx, by, bw, bh), cv::Scalar(20, 20, 20), 1);
        }
    }

    cv::putText(
        frame, "SYNTHETIC C270 DEMO FEED", cv::Point(14, frame.rows - 14),
        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
    return frame;
}

QImage VisionProcessor::matBgrToQImage(const cv::Mat& bgr) {
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        return {};
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    return QImage(
               rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step),
               QImage::Format_RGB888)
        .copy();
}

}  // namespace mearm
