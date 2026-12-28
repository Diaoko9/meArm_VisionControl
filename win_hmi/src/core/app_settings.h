#pragma once

#include <array>
#include <QMetaType>
#include <QPointF>
#include <QString>

namespace mearm {

// 4 desk calibration corners: P1=Far-Left, P2=Far-Right, P3=Near-Right, P4=Near-Left
using CalibQuad = std::array<QPointF, 4>;

struct PlcConnectionConfig {
    QString ipAddress = QStringLiteral("192.168.0.1");
    int rack = 0;
    int slot = 1;
    int dbNumber = 100;
    int pollRateHz = 10;
    int pulseWidthMs = 300;
    bool simMode = false;
    bool syncVisionToDb = true;
};

struct VisionAppConfig {
    int cameraIndex = -1;  // -1 = auto-detect Logitech C270
    int frameWidth = 640;
    int frameHeight = 480;
    double targetFps = 15.0;
    double pickZMm = 80.0;
    double minContourAreaPx = 150.0;
    double maxContourAreaPx = 80000.0;
    double contactYRatio = 0.68;
    double emaAlpha = 0.45;
    // Order: P1=Far-Left, P2=Far-Right, P3=Near-Right, P4=Near-Left
    std::array<QPointF, 4> calibPixels = {
        QPointF(410.0, 258.0),
        QPointF(424.0, 158.0),
        QPointF(474.0, 155.0),
        QPointF(462.0, 261.0)
    };
    std::array<QPointF, 4> calibWorldMm = {
        QPointF(-55.0, 140.0),
        QPointF(55.0, 140.0),
        QPointF(55.0, 95.0),
        QPointF(-55.0, 95.0)
    };
    double workspaceMinXMm = -60.0;
    double workspaceMaxXMm = 60.0;
    double workspaceMinYMm = 90.0;
    double workspaceMaxYMm = 145.0;
};

struct PickPlaceConfig {
    double approachOffsetZMm = 35.0;
    double openGripperDeg = 90.0;
    double closeGripperDeg = 180.0;
    std::array<double, 3> placeRightXyzMm = {85.0, 100.0, 80.0};
    std::array<double, 3> placeLeftXyzMm = {-85.0, 100.0, 80.0};
    int stabilitySamples = 3;
    double stabilityTolMm = 8.0;
    bool sortByColor = false;
};

struct AppConfig {
    PlcConnectionConfig plc;
    VisionAppConfig vision;
    PickPlaceConfig pickPlace;
};

class AppSettings {
public:
    static QString settingsFilePath();
    static AppConfig load();
    static void save(const AppConfig& cfg);

    // Export updated calib_pixel_points back to src/mearm_control/config/mearm_params.yaml if found
    static bool exportCalibrationToRosYaml(
        const std::array<QPointF, 4>& calibPixels,
        QString* outPathOrError = nullptr);
};

}  // namespace mearm

Q_DECLARE_METATYPE(mearm::CalibQuad)
Q_DECLARE_METATYPE(mearm::PlcConnectionConfig)
Q_DECLARE_METATYPE(mearm::VisionAppConfig)
