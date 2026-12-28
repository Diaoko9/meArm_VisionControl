#include "core/app_settings.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QSettings>
#include <QStandardPaths>
#include <QTextStream>

namespace mearm {

QString AppSettings::settingsFilePath() {
    const QString cfgDir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation);
    QDir().mkpath(cfgDir);
    return QDir(cfgDir).filePath(QStringLiteral("mearm_hmi.ini"));
}

AppConfig AppSettings::load() {
    AppConfig cfg;
    QSettings s(settingsFilePath(), QSettings::IniFormat);

    s.beginGroup(QStringLiteral("PLC"));
    cfg.plc.ipAddress = s.value(QStringLiteral("ip"), cfg.plc.ipAddress).toString();
    cfg.plc.rack = s.value(QStringLiteral("rack"), cfg.plc.rack).toInt();
    cfg.plc.slot = s.value(QStringLiteral("slot"), cfg.plc.slot).toInt();
    cfg.plc.dbNumber = s.value(QStringLiteral("db_number"), cfg.plc.dbNumber).toInt();
    cfg.plc.pollRateHz = s.value(QStringLiteral("poll_rate_hz"), cfg.plc.pollRateHz).toInt();
    cfg.plc.pulseWidthMs = s.value(QStringLiteral("pulse_width_ms"), cfg.plc.pulseWidthMs).toInt();
    cfg.plc.simMode = s.value(QStringLiteral("sim_mode"), cfg.plc.simMode).toBool();
    cfg.plc.syncVisionToDb = s.value(QStringLiteral("sync_vision_to_db"), cfg.plc.syncVisionToDb).toBool();
    s.endGroup();

    s.beginGroup(QStringLiteral("Vision"));
    cfg.vision.cameraIndex = s.value(QStringLiteral("camera_index"), cfg.vision.cameraIndex).toInt();
    cfg.vision.frameWidth = s.value(QStringLiteral("frame_width"), cfg.vision.frameWidth).toInt();
    cfg.vision.frameHeight = s.value(QStringLiteral("frame_height"), cfg.vision.frameHeight).toInt();
    cfg.vision.targetFps = s.value(QStringLiteral("fps"), cfg.vision.targetFps).toDouble();
    cfg.vision.pickZMm = s.value(QStringLiteral("pick_z_mm"), cfg.vision.pickZMm).toDouble();
    cfg.vision.minContourAreaPx = s.value(QStringLiteral("min_area"), cfg.vision.minContourAreaPx).toDouble();
    cfg.vision.maxContourAreaPx = s.value(QStringLiteral("max_area"), cfg.vision.maxContourAreaPx).toDouble();
    cfg.vision.contactYRatio = s.value(QStringLiteral("contact_y_ratio"), cfg.vision.contactYRatio).toDouble();
    cfg.vision.emaAlpha = s.value(QStringLiteral("ema_alpha"), cfg.vision.emaAlpha).toDouble();
    for (int i = 0; i < 4; ++i) {
        const double px = s.value(QStringLiteral("calib_px_%1_x").arg(i), cfg.vision.calibPixels[i].x()).toDouble();
        const double py = s.value(QStringLiteral("calib_px_%1_y").arg(i), cfg.vision.calibPixels[i].y()).toDouble();
        cfg.vision.calibPixels[i] = QPointF(px, py);

        const double wx = s.value(QStringLiteral("calib_world_%1_x").arg(i), cfg.vision.calibWorldMm[i].x()).toDouble();
        const double wy = s.value(QStringLiteral("calib_world_%1_y").arg(i), cfg.vision.calibWorldMm[i].y()).toDouble();
        cfg.vision.calibWorldMm[i] = QPointF(wx, wy);
    }
    s.endGroup();

    s.beginGroup(QStringLiteral("PickPlace"));
    cfg.pickPlace.approachOffsetZMm =
        s.value(QStringLiteral("approach_dz_mm"), cfg.pickPlace.approachOffsetZMm).toDouble();
    cfg.pickPlace.openGripperDeg =
        s.value(QStringLiteral("open_gripper_deg"), cfg.pickPlace.openGripperDeg).toDouble();
    cfg.pickPlace.closeGripperDeg =
        s.value(QStringLiteral("close_gripper_deg"), cfg.pickPlace.closeGripperDeg).toDouble();
    cfg.pickPlace.placeRightXyzMm[0] =
        s.value(QStringLiteral("place_right_x"), cfg.pickPlace.placeRightXyzMm[0]).toDouble();
    cfg.pickPlace.placeRightXyzMm[1] =
        s.value(QStringLiteral("place_right_y"), cfg.pickPlace.placeRightXyzMm[1]).toDouble();
    cfg.pickPlace.placeRightXyzMm[2] =
        s.value(QStringLiteral("place_right_z"), cfg.pickPlace.placeRightXyzMm[2]).toDouble();
    cfg.pickPlace.placeLeftXyzMm[0] =
        s.value(QStringLiteral("place_left_x"), cfg.pickPlace.placeLeftXyzMm[0]).toDouble();
    cfg.pickPlace.placeLeftXyzMm[1] =
        s.value(QStringLiteral("place_left_y"), cfg.pickPlace.placeLeftXyzMm[1]).toDouble();
    cfg.pickPlace.placeLeftXyzMm[2] =
        s.value(QStringLiteral("place_left_z"), cfg.pickPlace.placeLeftXyzMm[2]).toDouble();
    cfg.pickPlace.sortByColor =
        s.value(QStringLiteral("sort_by_color"), cfg.pickPlace.sortByColor).toBool();
    s.endGroup();

    return cfg;
}

void AppSettings::save(const AppConfig& cfg) {
    QSettings s(settingsFilePath(), QSettings::IniFormat);

    s.beginGroup(QStringLiteral("PLC"));
    s.setValue(QStringLiteral("ip"), cfg.plc.ipAddress);
    s.setValue(QStringLiteral("rack"), cfg.plc.rack);
    s.setValue(QStringLiteral("slot"), cfg.plc.slot);
    s.setValue(QStringLiteral("db_number"), cfg.plc.dbNumber);
    s.setValue(QStringLiteral("poll_rate_hz"), cfg.plc.pollRateHz);
    s.setValue(QStringLiteral("pulse_width_ms"), cfg.plc.pulseWidthMs);
    s.setValue(QStringLiteral("sim_mode"), cfg.plc.simMode);
    s.setValue(QStringLiteral("sync_vision_to_db"), cfg.plc.syncVisionToDb);
    s.endGroup();

    s.beginGroup(QStringLiteral("Vision"));
    s.setValue(QStringLiteral("camera_index"), cfg.vision.cameraIndex);
    s.setValue(QStringLiteral("frame_width"), cfg.vision.frameWidth);
    s.setValue(QStringLiteral("frame_height"), cfg.vision.frameHeight);
    s.setValue(QStringLiteral("fps"), cfg.vision.targetFps);
    s.setValue(QStringLiteral("pick_z_mm"), cfg.vision.pickZMm);
    s.setValue(QStringLiteral("min_area"), cfg.vision.minContourAreaPx);
    s.setValue(QStringLiteral("max_area"), cfg.vision.maxContourAreaPx);
    s.setValue(QStringLiteral("contact_y_ratio"), cfg.vision.contactYRatio);
    s.setValue(QStringLiteral("ema_alpha"), cfg.vision.emaAlpha);
    for (int i = 0; i < 4; ++i) {
        s.setValue(QStringLiteral("calib_px_%1_x").arg(i), cfg.vision.calibPixels[i].x());
        s.setValue(QStringLiteral("calib_px_%1_y").arg(i), cfg.vision.calibPixels[i].y());
        s.setValue(QStringLiteral("calib_world_%1_x").arg(i), cfg.vision.calibWorldMm[i].x());
        s.setValue(QStringLiteral("calib_world_%1_y").arg(i), cfg.vision.calibWorldMm[i].y());
    }
    s.endGroup();

    s.beginGroup(QStringLiteral("PickPlace"));
    s.setValue(QStringLiteral("approach_dz_mm"), cfg.pickPlace.approachOffsetZMm);
    s.setValue(QStringLiteral("open_gripper_deg"), cfg.pickPlace.openGripperDeg);
    s.setValue(QStringLiteral("close_gripper_deg"), cfg.pickPlace.closeGripperDeg);
    s.setValue(QStringLiteral("place_right_x"), cfg.pickPlace.placeRightXyzMm[0]);
    s.setValue(QStringLiteral("place_right_y"), cfg.pickPlace.placeRightXyzMm[1]);
    s.setValue(QStringLiteral("place_right_z"), cfg.pickPlace.placeRightXyzMm[2]);
    s.setValue(QStringLiteral("place_left_x"), cfg.pickPlace.placeLeftXyzMm[0]);
    s.setValue(QStringLiteral("place_left_y"), cfg.pickPlace.placeLeftXyzMm[1]);
    s.setValue(QStringLiteral("place_left_z"), cfg.pickPlace.placeLeftXyzMm[2]);
    s.setValue(QStringLiteral("sort_by_color"), cfg.pickPlace.sortByColor);
    s.endGroup();

    s.sync();
}

bool AppSettings::exportCalibrationToRosYaml(
    const std::array<QPointF, 4>& calibPixels,
    QString* outPathOrError) {
    // Search upward from executable dir and current working dir for src/mearm_control/config/mearm_params.yaml
    QStringList searchRoots = {
        QDir::currentPath(),
        QCoreApplication::applicationDirPath()
    };

    QString yamlPath;
    for (const QString& root : searchRoots) {
        QDir dir(root);
        for (int depth = 0; depth < 6; ++depth) {
            const QString candidate = dir.filePath(
                QStringLiteral("src/mearm_control/config/mearm_params.yaml"));
            if (QFileInfo::exists(candidate)) {
                yamlPath = QFileInfo(candidate).canonicalFilePath();
                break;
            }
            if (!dir.cdUp()) {
                break;
            }
        }
        if (!yamlPath.isEmpty()) {
            break;
        }
    }

    if (yamlPath.isEmpty()) {
        if (outPathOrError) {
            *outPathOrError = QStringLiteral("mearm_params.yaml not found in parent directories.");
        }
        return false;
    }

    QFile file(yamlPath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (outPathOrError) {
            *outPathOrError = QStringLiteral("Failed to open %1 for reading.").arg(yamlPath);
        }
        return false;
    }
    QString content = QString::fromUtf8(file.readAll());
    file.close();

    const QString replacement = QStringLiteral("    calib_pixel_points: [%1, %2, %3, %4, %5, %6, %7, %8]")
        .arg(calibPixels[0].x(), 0, 'f', 1).arg(calibPixels[0].y(), 0, 'f', 1)
        .arg(calibPixels[1].x(), 0, 'f', 1).arg(calibPixels[1].y(), 0, 'f', 1)
        .arg(calibPixels[2].x(), 0, 'f', 1).arg(calibPixels[2].y(), 0, 'f', 1)
        .arg(calibPixels[3].x(), 0, 'f', 1).arg(calibPixels[3].y(), 0, 'f', 1);

    const QRegularExpression re(
        QStringLiteral("^\\s*calib_pixel_points:\\s*\\[.*?\\]"),
        QRegularExpression::MultilineOption);
    if (!re.match(content).hasMatch()) {
        if (outPathOrError) {
            *outPathOrError = QStringLiteral("calib_pixel_points key not found in %1.").arg(yamlPath);
        }
        return false;
    }

    content.replace(re, replacement);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (outPathOrError) {
            *outPathOrError = QStringLiteral("Failed to open %1 for writing.").arg(yamlPath);
        }
        return false;
    }
    file.write(content.toUtf8());
    file.close();

    if (outPathOrError) {
        *outPathOrError = yamlPath;
    }
    return true;
}

}  // namespace mearm
