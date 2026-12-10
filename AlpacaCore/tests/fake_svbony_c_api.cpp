// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// The fake SVBONY C API of fake_svbony_c_api.h (issue #2900). This is the only file in alpacacore_svbony_c_api_tests
// that may define these C symbols; it is never linked into alpacacore_tests, which links the vendor library.

#include "fake_svbony_c_api.h"

#include <algorithm>
#include <optional>
#include <stdexcept>

namespace alpacacore::test::fake_svbony_c {

SvbState& svb() {
    static SvbState state;
    return state;
}

void reset() {
    const auto& cameras = svb().cameras;
    if (std::any_of(cameras.begin(), cameras.end(), [](const SvbCamera& camera) { return camera.open; })) {
        throw std::logic_error("fake_svbony_c::reset(): a camera is still open (a case did not close it)");
    }
    svb() = SvbState{};
}

namespace {

// Records the call and pops the next scripted code for it, if any.
std::optional<int> enter(const char* fn, int id) {
    auto& state = svb();
    state.calls.push_back({fn, id});
    const auto it = state.scripted.find(fn);
    if (it == state.scripted.end() || it->second.empty()) {
        return std::nullopt;
    }
    const int code = it->second.front();
    it->second.pop_front();
    if (code == kPass) return std::nullopt;
    return code;
}

// The listed cameras in slot order: what SVBGetNumOfConnectedCameras counts and SVBGetCameraInfo walks.
std::vector<SvbCamera*> listed_cameras() {
    std::vector<SvbCamera*> out;
    for (auto& camera : svb().cameras) {
        if (camera.listed) out.push_back(&camera);
    }
    return out;
}

SvbCamera* find_camera(int id) {
    for (auto& camera : svb().cameras) {
        if (camera.info.CameraID == id) return &camera;
    }
    return nullptr;
}

// Runs @p body on an open, listed camera, or answers the scripted code or the refusal.
template <class Body>
SVB_ERROR_CODE camera_call(const char* fn, int id, Body&& body) {
    if (const auto code = enter(fn, id)) return static_cast<SVB_ERROR_CODE>(*code);
    auto* camera = find_camera(id);
    if (camera == nullptr) return SVB_ERROR_INVALID_ID;
    if (!camera->listed) return SVB_ERROR_GENERAL_ERROR;
    if (!camera->open) return SVB_ERROR_CAMERA_CLOSED;
    return body(*camera);
}

// A call the header allows before the camera is opened (SVBGetCameraProperty): unknown id, or pulled, refuse it.
template <class Body>
SVB_ERROR_CODE listed_call(const char* fn, int id, Body&& body) {
    if (const auto code = enter(fn, id)) return static_cast<SVB_ERROR_CODE>(*code);
    auto* camera = find_camera(id);
    if (camera == nullptr) return SVB_ERROR_INVALID_ID;
    if (!camera->listed) return SVB_ERROR_CAMERA_REMOVED;
    return body(*camera);
}

const SVB_CONTROL_CAPS* find_control(const SvbCamera& camera, int type) {
    for (const auto& caps : camera.controls) {
        int raw = 0;
        std::memcpy(&raw, &caps.ControlType, sizeof(int));
        if (raw == type) return &caps;
    }
    return nullptr;
}

bool supports_format(const SVB_CAMERA_PROPERTY& property, int type) {
    for (const auto format : property.SupportedVideoFormat) {
        int raw = 0;
        std::memcpy(&raw, &format, sizeof(int));
        if (raw == SVB_IMG_END) return false;
        if (raw == type) return true;
    }
    return false;
}

bool supports_bin(const SVB_CAMERA_PROPERTY& property, int bin) {
    for (const int supported : property.SupportedBins) {
        if (supported <= 0) return false;
        if (supported == bin) return true;
    }
    return false;
}

}  // namespace

}  // namespace alpacacore::test::fake_svbony_c

using namespace alpacacore::test::fake_svbony_c;  // NOLINT(google-build-using-namespace): the C entry points below

int SVBGetNumOfConnectedCameras() {
    if (const auto code = enter("SVBGetNumOfConnectedCameras", -1)) return *code;
    return static_cast<int>(listed_cameras().size());
}

SVB_ERROR_CODE SVBGetCameraInfo(SVB_CAMERA_INFO* pSVBCameraInfo, int iCameraIndex) {
    if (const auto code = enter("SVBGetCameraInfo", iCameraIndex)) return static_cast<SVB_ERROR_CODE>(*code);
    const auto listed = listed_cameras();
    if (iCameraIndex < 0 || iCameraIndex >= static_cast<int>(listed.size())) return SVB_ERROR_INVALID_INDEX;
    *pSVBCameraInfo = listed[static_cast<std::size_t>(iCameraIndex)]->info;
    return SVB_SUCCESS;
}

SVB_ERROR_CODE SVBGetCameraProperty(int iCameraID, SVB_CAMERA_PROPERTY* pCameraProperty) {
    return listed_call("SVBGetCameraProperty", iCameraID, [&](SvbCamera& camera) {
        *pCameraProperty = camera.property;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetCameraPropertyEx(int iCameraID, SVB_CAMERA_PROPERTY_EX* pCameraPorpertyEx) {
    return camera_call("SVBGetCameraPropertyEx", iCameraID, [&](SvbCamera& camera) {
        *pCameraPorpertyEx = camera.property_ex;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBOpenCamera(int iCameraID) {
    if (const auto code = enter("SVBOpenCamera", iCameraID)) return static_cast<SVB_ERROR_CODE>(*code);
    auto* camera = find_camera(iCameraID);
    if (camera == nullptr) return SVB_ERROR_INVALID_ID;
    if (!camera->listed) return SVB_ERROR_CAMERA_REMOVED;
    camera->open = true;
    return SVB_SUCCESS;
}

SVB_ERROR_CODE SVBCloseCamera(int iCameraID) {
    if (const auto code = enter("SVBCloseCamera", iCameraID)) return static_cast<SVB_ERROR_CODE>(*code);
    auto* camera = find_camera(iCameraID);
    if (camera == nullptr) return SVB_ERROR_INVALID_ID;
    camera->open = false;  // the header: success even when it is already closed
    camera->capturing = false;
    return SVB_SUCCESS;
}

SVB_ERROR_CODE SVBGetNumOfControls(int iCameraID, int* piNumberOfControls) {
    return camera_call("SVBGetNumOfControls", iCameraID, [&](SvbCamera& camera) {
        *piNumberOfControls = static_cast<int>(camera.controls.size());
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetControlCaps(int iCameraID, int iControlIndex, SVB_CONTROL_CAPS* pControlCaps) {
    return camera_call("SVBGetControlCaps", iCameraID, [&](SvbCamera& camera) {
        if (iControlIndex < 0 || iControlIndex >= static_cast<int>(camera.controls.size())) {
            return SVB_ERROR_INVALID_CONTROL_TYPE;
        }
        *pControlCaps = camera.controls[static_cast<std::size_t>(iControlIndex)];
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetControlValue(int iCameraID, SVB_CONTROL_TYPE ControlType, long* plValue, SVB_BOOL* pbAuto) {
    return camera_call("SVBGetControlValue", iCameraID, [&](SvbCamera& camera) {
        const auto* caps = find_control(camera, ControlType);
        if (caps == nullptr) return SVB_ERROR_INVALID_CONTROL_TYPE;
        const auto value = camera.values.find(ControlType);
        *plValue = value == camera.values.end() ? caps->DefaultValue : value->second;
        *pbAuto = camera.autos[ControlType] ? SVB_TRUE : SVB_FALSE;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBSetControlValue(int iCameraID, SVB_CONTROL_TYPE ControlType, long lValue, SVB_BOOL bAuto) {
    return camera_call("SVBSetControlValue", iCameraID, [&](SvbCamera& camera) {
        const auto* caps = find_control(camera, ControlType);
        if (caps == nullptr) return SVB_ERROR_INVALID_CONTROL_TYPE;
        if (caps->IsWritable != SVB_TRUE || lValue < caps->MinValue || lValue > caps->MaxValue) {
            return SVB_ERROR_GENERAL_ERROR;
        }
        camera.values[ControlType] = lValue;
        camera.autos[ControlType] = bAuto == SVB_TRUE;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetOutputImageType(int iCameraID, SVB_IMG_TYPE* pImageType) {
    return camera_call("SVBGetOutputImageType", iCameraID, [&](SvbCamera& camera) {
        put_raw(*pImageType, camera.image_type);
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBSetOutputImageType(int iCameraID, SVB_IMG_TYPE ImageType) {
    return camera_call("SVBSetOutputImageType", iCameraID, [&](SvbCamera& camera) {
        if (!supports_format(camera.property, ImageType)) return SVB_ERROR_INVALID_IMGTYPE;
        camera.image_type = ImageType;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBSetROIFormat(int iCameraID, int iStartX, int iStartY, int iWidth, int iHeight, int iBin) {
    return camera_call("SVBSetROIFormat", iCameraID, [&](SvbCamera& camera) {
        // The header: "you must stop capture before call it"; the size is after binning, iWidth%8, iHeight%2.
        if (camera.capturing) return SVB_ERROR_INVALID_SEQUENCE;
        const auto& property = camera.property;
        if (!supports_bin(property, iBin) || iWidth <= 0 || iHeight <= 0 || iWidth % 8 != 0 || iHeight % 2 != 0) {
            return SVB_ERROR_INVALID_SIZE;
        }
        if (iStartX < 0 || iStartY < 0 || static_cast<long>(iStartX + iWidth) * iBin > property.MaxWidth ||
            static_cast<long>(iStartY + iHeight) * iBin > property.MaxHeight) {
            return SVB_ERROR_OUTOF_BOUNDARY;
        }
        camera.start_x = iStartX;
        camera.start_y = iStartY;
        camera.width = iWidth;
        camera.height = iHeight;
        camera.bin = iBin;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetROIFormat(int iCameraID, int* piStartX, int* piStartY, int* piWidth, int* piHeight, int* piBin) {
    return camera_call("SVBGetROIFormat", iCameraID, [&](SvbCamera& camera) {
        *piStartX = camera.start_x;
        *piStartY = camera.start_y;
        *piWidth = camera.width;
        *piHeight = camera.height;
        *piBin = camera.bin;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBStartVideoCapture(int iCameraID) {
    return camera_call("SVBStartVideoCapture", iCameraID, [&](SvbCamera& camera) {
        camera.capturing = true;  // the header: success if already started
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBStopVideoCapture(int iCameraID) {
    return camera_call("SVBStopVideoCapture", iCameraID, [&](SvbCamera& camera) {
        camera.capturing = false;  // the header: success if already stopped
        camera.frames.clear();
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetVideoData(int iCameraID, unsigned char* pBuffer, long lBuffSize, int iWaitms) {
    return camera_call("SVBGetVideoData", iCameraID, [&](SvbCamera& camera) {
        camera.waits.push_back(iWaitms);
        if (!camera.capturing || camera.frames.empty()) return SVB_ERROR_TIMEOUT;  // no frame within iWaitms
        const auto& frame = camera.frames.front();
        // The header says a short buffer crashes the SDK; the fake refuses it instead.
        if (lBuffSize < static_cast<long>(frame.size())) return SVB_ERROR_BUFFER_TOO_SMALL;
        std::copy(frame.begin(), frame.end(), pBuffer);
        camera.frames.pop_front();
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetCameraFirmwareVersion(int iCameraID, char* pCameraFirmwareVersion) {
    return camera_call("SVBGetCameraFirmwareVersion", iCameraID, [&](SvbCamera& camera) {
        // The header: the buffer "needs to be at least 64 bytes"; a 64-character version fills it with no NUL.
        constexpr std::size_t kBuffer = 64;
        std::memset(pCameraFirmwareVersion, 0, kBuffer);
        std::memcpy(pCameraFirmwareVersion, camera.firmware.data(), std::min(camera.firmware.size(), kBuffer));
        return SVB_SUCCESS;
    });
}

const char* SVBGetSDKVersion() {
    enter("SVBGetSDKVersion", -1);
    return svb().sdk_version;
}

SVB_ERROR_CODE SVBSetCameraMode(int iCameraID, SVB_CAMERA_MODE mode) {
    return camera_call("SVBSetCameraMode", iCameraID, [&](SvbCamera& camera) {
        if (camera.capturing) return SVB_ERROR_INVALID_SEQUENCE;
        if (mode < SVB_MODE_NORMAL || mode > SVB_MODE_TRIG_LOW_LEVEL) return SVB_ERROR_INVALID_MODE;
        camera.mode = mode;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetSerialNumber(int iCameraID, SVB_SN* pSN) {
    return camera_call("SVBGetSerialNumber", iCameraID, [&](SvbCamera& camera) {
        if (!camera.has_serial) return SVB_ERROR_GENERAL_ERROR;
        *pSN = camera.serial;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBPulseGuide(int iCameraID, SVB_GUIDE_DIRECTION direction, int duration) {
    return camera_call("SVBPulseGuide", iCameraID, [&](SvbCamera& camera) {
        if (camera.property_ex.bSupportPulseGuide != SVB_TRUE) return SVB_ERROR_GENERAL_ERROR;
        if (direction < SVB_GUIDE_NORTH || direction > SVB_GUIDE_WEST) return SVB_ERROR_INVALID_DIRECTION;
        camera.guide_pulses.emplace_back(direction, duration);
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBGetSensorPixelSize(int iCameraID, float* fPixelSize) {
    return camera_call("SVBGetSensorPixelSize", iCameraID, [&](SvbCamera& camera) {
        *fPixelSize = camera.pixel_size;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBSetAutoSaveParam(int iCameraID, SVB_BOOL enable) {
    return camera_call("SVBSetAutoSaveParam", iCameraID, [&](SvbCamera& camera) {
        camera.auto_save = enable == SVB_TRUE;
        return SVB_SUCCESS;
    });
}

SVB_ERROR_CODE SVBRestoreDefaultParam(int iCameraID) {
    return camera_call("SVBRestoreDefaultParam", iCameraID, [&](SvbCamera& camera) {
        camera.values.clear();
        camera.autos.clear();
        return SVB_SUCCESS;
    });
}
