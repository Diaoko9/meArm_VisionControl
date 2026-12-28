#include "vision/camera_enumerator.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <objbase.h>
#include <oleauto.h>
#include <dshow.h>
#else
#include <opencv2/videoio.hpp>
#endif

namespace mearm {

QVector<CameraDeviceInfo> CameraEnumerator::enumerateDevices() {
    QVector<CameraDeviceInfo> result;

#ifdef _WIN32
    const HRESULT hrInit = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool didInit = SUCCEEDED(hrInit);

    ICreateDevEnum* devEnum = nullptr;
    HRESULT hr = CoCreateInstance(
        CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER,
        IID_ICreateDevEnum, reinterpret_cast<void**>(&devEnum));

    if (SUCCEEDED(hr) && devEnum) {
        IEnumMoniker* classEnum = nullptr;
        hr = devEnum->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &classEnum, 0);
        if (hr == S_OK && classEnum) {
            IMoniker* moniker = nullptr;
            int idx = 0;
            while (classEnum->Next(1, &moniker, nullptr) == S_OK) {
                IPropertyBag* propBag = nullptr;
                QString friendlyName = QStringLiteral("Camera %1").arg(idx);
                if (SUCCEEDED(moniker->BindToStorage(
                        nullptr, nullptr, IID_IPropertyBag,
                        reinterpret_cast<void**>(&propBag))) && propBag) {
                    VARIANT varName;
                    VariantInit(&varName);
                    if (SUCCEEDED(propBag->Read(L"FriendlyName", &varName, nullptr)) &&
                        varName.vt == VT_BSTR && varName.bstrVal) {
                        friendlyName = QString::fromWCharArray(varName.bstrVal);
                    }
                    VariantClear(&varName);
                    propBag->Release();
                }

                CameraDeviceInfo info;
                info.index = idx;
                info.name = friendlyName;
                const QString low = friendlyName.toLower();
                info.isLogitechC270 = low.contains(QStringLiteral("c270")) ||
                                      low.contains(QStringLiteral("logitech"));
                info.isVirtual = low.contains(QStringLiteral("virtual")) ||
                                 low.contains(QStringLiteral("obs"));
                result.append(info);

                moniker->Release();
                ++idx;
            }
            classEnum->Release();
        }
        devEnum->Release();
    }

    if (didInit) {
        CoUninitialize();
    }
#else
    for (int idx = 0; idx < 4; ++idx) {
        cv::VideoCapture cap(idx);
        if (cap.isOpened()) {
            CameraDeviceInfo info;
            info.index = idx;
            info.name = QStringLiteral("Video Device %1").arg(idx);
            result.append(info);
            cap.release();
        }
    }
#endif

    return result;
}

int CameraEnumerator::selectPreferredIndex(const QVector<CameraDeviceInfo>& devices) {
    for (const auto& d : devices) {
        if (d.isLogitechC270 && !d.isVirtual) {
            return d.index;
        }
    }
    for (const auto& d : devices) {
        if (!d.isVirtual) {
            return d.index;
        }
    }
    return devices.isEmpty() ? 0 : devices.first().index;
}

}  // namespace mearm
