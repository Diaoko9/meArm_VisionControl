#pragma once

#include "vision/vision_types.h"

#include <QVector>

namespace mearm {

class CameraEnumerator {
public:
    // Enumerates available video input devices (Windows DirectShow COM friendly names on Win32).
    // Prioritizes Logitech C270 when choosing a default camera index.
    static QVector<CameraDeviceInfo> enumerateDevices();

    // Picks best camera index: Logitech C270 first, then first non-virtual camera, else 0.
    static int selectPreferredIndex(const QVector<CameraDeviceInfo>& devices);
};

}  // namespace mearm
