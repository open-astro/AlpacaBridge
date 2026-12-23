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

// KNOWN PARITY GAPS
// - Exposures finish when a case supplies a frame. Downloads return at once.
//   A stop discards the frame, matching the Player One SDK (#1023).
// - A bin change leaves the simulated ROI alone until the next ROI write.
// - Only wrapper-called APIs are supplied. The fixture uses one test thread.
// - A pulled camera (#3639): POAGetConfig answers POA_OK (temperature -300) and POAGetCameraCount forgets it, so
//   every later call answers POA_ERROR_INVALID_ID, as the rig showed (Uranus-C PRO, SDK 3.11.0, 2026-12-13). Its
//   other calls before that re-enumeration answer POA_ERROR_DEVICE_NOT_FOUND, which no rig has shown, and the close
//   of a forgotten camera clears the open while it answers POA_ERROR_INVALID_ID (the SDK holds nothing for it).

#include "fake_playerone_camera_c_api.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <ranges>
#include <stdexcept>
#include <utility>

namespace alpacacore::test::fake_playerone_camera_c {

void Camera::finish_exposure(std::vector<std::uint8_t> pixels) {
    if (!exposing) throw std::logic_error("The fake camera has no active exposure");
    std::size_t frame_size = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if (format == POA_RAW16) frame_size *= 2;
    if (format == POA_RGB24) frame_size *= 3;
    if (pixels.empty() || pixels.size() != frame_size) {
        throw std::invalid_argument("The fake camera frame does not match the configured image size and format");
    }
    exposing = false;
    frame = std::move(pixels);
}

void State::fail_next(std::string_view function, POAErrors error) {
    if (error == POA_OK) throw std::invalid_argument("A scripted failure needs a camera error");
    failures[function].push_back(error);
}

std::size_t State::count(std::string_view function) const {
    return static_cast<std::size_t>(std::ranges::count(calls, function, &Call::function));
}

State& state() {
    static State fake;
    return fake;
}

void reset() {
    if (std::ranges::any_of(state().cameras, &Camera::open)) {
        throw std::logic_error("A Player One C API case left a camera open");
    }
    state() = {};
}

}  // namespace alpacacore::test::fake_playerone_camera_c

namespace {

using alpacacore::test::fake_playerone_camera_c::Camera;
using alpacacore::test::fake_playerone_camera_c::Control;
using alpacacore::test::fake_playerone_camera_c::state;

enum class Access { Listed, Opened, Initialized };

std::optional<POAErrors> scripted_failure(std::string_view function, int argument) {
    auto& fake = state();
    fake.calls.push_back({function, argument});
    const auto failures = fake.failures.find(function);
    if (failures == fake.failures.end() || failures->second.empty()) return std::nullopt;
    const POAErrors failure = failures->second.front();
    failures->second.pop_front();
    return failure;
}

template <typename Operation>
POAErrors with_camera(std::string_view function, int camera_id, Access access, Operation operation) {
    if (const auto failure = scripted_failure(function, camera_id)) return *failure;
    auto& cameras = state().cameras;
    auto camera = std::ranges::find_if(
        cameras, [camera_id](const Camera& candidate) { return candidate.properties.cameraID == camera_id; });
    if (camera == cameras.end() || camera->forgotten) return POA_ERROR_INVALID_ID;
    if (!camera->listed && function != "POAGetConfig") return POA_ERROR_DEVICE_NOT_FOUND;
    if (access != Access::Listed && !camera->open) return POA_ERROR_NOT_OPENED;
    if (access == Access::Initialized && !camera->initialized) return POA_ERROR_OPERATION_FAILED;
    return operation(*camera);
}

std::vector<Control>::iterator find_control(Camera& camera, POAConfig id) {
    return std::ranges::find_if(camera.controls,
                                [id](const Control& control) { return control.attributes.configID == id; });
}

bool in_range(const POAConfigAttributes& attributes, POAConfigValue value) {
    switch (attributes.valueType) {
        case VAL_INT:
            return value.intValue >= attributes.minValue.intValue && value.intValue <= attributes.maxValue.intValue;
        case VAL_FLOAT:
            return std::isfinite(value.floatValue) && value.floatValue >= attributes.minValue.floatValue &&
                   value.floatValue <= attributes.maxValue.floatValue;
        case VAL_BOOL:
            return true;
    }
    return false;
}

}  // namespace

int POAGetCameraCount() {
    auto& fake = state();
    fake.calls.push_back({__func__, -1});
    // A re-enumeration drops every pulled camera's id (issue #3639).
    for (auto& camera : fake.cameras) {
        if (!camera.listed) camera.forgotten = true;
    }
    return static_cast<int>(std::ranges::count(fake.cameras, true, &Camera::listed));
}

POAErrors POAGetCameraProperties(int index, POACameraProperties* properties) {
    if (const auto failure = scripted_failure(__func__, index)) return *failure;
    if (!properties) return POA_ERROR_POINTER;
    if (index < 0) return POA_ERROR_INVALID_INDEX;
    for (const Camera& camera : state().cameras) {
        if (!camera.listed) continue;
        if (index-- != 0) continue;
        *properties = camera.properties;
        return POA_OK;
    }
    return POA_ERROR_INVALID_INDEX;
}

POAErrors POAGetCameraPropertiesByID(int camera_id, POACameraProperties* properties) {
    return with_camera(__func__, camera_id, Access::Listed, [properties](const Camera& camera) {
        if (!properties) return POA_ERROR_POINTER;
        *properties = camera.properties;
        return POA_OK;
    });
}

POAErrors POAOpenCamera(int camera_id) {
    return with_camera(__func__, camera_id, Access::Listed, [](Camera& camera) {
        if (camera.open) return POA_ERROR_OPERATION_FAILED;
        camera.open = true;
        return POA_OK;
    });
}

POAErrors POAInitCamera(int camera_id) {
    return with_camera(__func__, camera_id, Access::Opened, [](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        for (Control& control : camera.controls) {
            control.value = control.attributes.defaultValue;
            control.automatic = POA_FALSE;
        }
        camera.initialized = true;
        camera.start_x = 0;
        camera.start_y = 0;
        camera.width = camera.properties.maxWidth;
        camera.height = camera.properties.maxHeight;
        camera.bin = 1;
        camera.format = POA_RAW8;
        camera.frame.clear();
        return POA_OK;
    });
}

POAErrors POACloseCamera(int camera_id) {
    // A forgotten camera (issue #3639): the SDK answers its id as invalid and holds nothing open for it any more.
    for (auto& camera : state().cameras) {
        if (camera.properties.cameraID == camera_id && camera.forgotten) {
            state().calls.push_back({__func__, camera_id});
            camera.open = false;
            camera.initialized = false;
            camera.exposing = false;
            camera.frame.clear();
            return POA_ERROR_INVALID_ID;
        }
    }
    return with_camera(__func__, camera_id, Access::Listed, [](Camera& camera) {
        camera.open = false;
        camera.stale_open = false;
        camera.initialized = false;
        camera.exposing = false;
        camera.frame.clear();
        return POA_OK;
    });
}

POAErrors POAGetConfigsCount(int camera_id, int* count) {
    return with_camera(__func__, camera_id, Access::Initialized, [count](const Camera& camera) {
        if (!count) return POA_ERROR_POINTER;
        *count = static_cast<int>(camera.controls.size());
        return POA_OK;
    });
}

POAErrors POAGetConfigAttributes(int camera_id, int index, POAConfigAttributes* attributes) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](const Camera& camera) {
        if (!attributes) return POA_ERROR_POINTER;
        if (index < 0 || static_cast<std::size_t>(index) >= camera.controls.size()) return POA_ERROR_INVALID_INDEX;
        *attributes = camera.controls[static_cast<std::size_t>(index)].attributes;
        return POA_OK;
    });
}

POAErrors POAGetConfig(int camera_id, POAConfig id, POAConfigValue* value, POABool* automatic) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](Camera& camera) {
        if (!value || !automatic) return POA_ERROR_POINTER;
        const auto control = find_control(camera, id);
        if (control == camera.controls.end()) return POA_ERROR_INVALID_CONFIG;
        if (control->attributes.isReadable != POA_TRUE) return POA_ERROR_CONF_CANNOT_READ;
        if ((!camera.listed || camera.stale_open) && id == POA_TEMPERATURE) {
            value->floatValue = -300.0;  // a pulled camera's temperature, with POA_OK (rig, #2717)
            *automatic = POA_FALSE;
            return POA_OK;
        }
        *value = control->value;
        *automatic = control->automatic;
        return POA_OK;
    });
}

POAErrors POASetConfig(int camera_id, POAConfig id, POAConfigValue value, POABool automatic) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](Camera& camera) {
        const auto control = find_control(camera, id);
        if (control == camera.controls.end()) return POA_ERROR_INVALID_CONFIG;
        if (control->attributes.isWritable != POA_TRUE) return POA_ERROR_CONF_CANNOT_WRITE;
        if (automatic == POA_TRUE && control->attributes.isSupportAuto != POA_TRUE) return POA_ERROR_INVALID_ARGU;
        if (!in_range(control->attributes, value)) return POA_ERROR_OUT_OF_LIMIT;
        control->value = value;
        control->automatic = automatic;
        return POA_OK;
    });
}

POAErrors POAGetImageStartPos(int camera_id, int* x, int* y) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](const Camera& camera) {
        if (!x || !y) return POA_ERROR_POINTER;
        *x = camera.start_x;
        *y = camera.start_y;
        return POA_OK;
    });
}

POAErrors POASetImageStartPos(int camera_id, int x, int y) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        if (x < 0 || y < 0 || x > camera.properties.maxWidth / camera.bin - camera.width ||
            y > camera.properties.maxHeight / camera.bin - camera.height) {
            return POA_ERROR_OUT_OF_LIMIT;
        }
        camera.start_x = x;
        camera.start_y = y;
        return POA_OK;
    });
}

POAErrors POAGetImageSize(int camera_id, int* width, int* height) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](const Camera& camera) {
        if (!width || !height) return POA_ERROR_POINTER;
        *width = camera.width;
        *height = camera.height;
        return POA_OK;
    });
}

POAErrors POASetImageSize(int camera_id, int width, int height) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        if (width <= 0 || height <= 0 || width % 4 != 0 || height % 2 != 0 ||
            width > camera.properties.maxWidth / camera.bin - camera.start_x ||
            height > camera.properties.maxHeight / camera.bin - camera.start_y) {
            return POA_ERROR_OUT_OF_LIMIT;
        }
        camera.width = width;
        camera.height = height;
        return POA_OK;
    });
}

POAErrors POAGetImageBin(int camera_id, int* bin) {
    return with_camera(__func__, camera_id, Access::Initialized, [bin](const Camera& camera) {
        if (!bin) return POA_ERROR_POINTER;
        *bin = camera.bin;
        return POA_OK;
    });
}

POAErrors POASetImageBin(int camera_id, int bin) {
    return with_camera(__func__, camera_id, Access::Initialized, [bin](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        if (bin <= 0 || std::ranges::find(camera.properties.bins, bin) == std::end(camera.properties.bins)) {
            return POA_ERROR_INVALID_ARGU;
        }
        camera.bin = bin;
        return POA_OK;
    });
}

POAErrors POAGetImageFormat(int camera_id, POAImgFormat* format) {
    return with_camera(__func__, camera_id, Access::Initialized, [format](const Camera& camera) {
        if (!format) return POA_ERROR_POINTER;
        *format = camera.format;
        return POA_OK;
    });
}

POAErrors POASetImageFormat(int camera_id, POAImgFormat format) {
    return with_camera(__func__, camera_id, Access::Initialized, [format](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        const auto end = std::ranges::find(camera.properties.imgFormats, POA_END);
        if (std::find(std::begin(camera.properties.imgFormats), end, format) == end) return POA_ERROR_INVALID_ARGU;
        camera.format = format;
        return POA_OK;
    });
}

POAErrors POAStartExposure(int camera_id, POABool single_frame) {
    return with_camera(__func__, camera_id, Access::Initialized, [single_frame](Camera& camera) {
        if (camera.exposing) return POA_ERROR_EXPOSING;
        camera.single_frame = single_frame;
        camera.exposing = true;
        camera.frame.clear();
        return POA_OK;
    });
}

POAErrors POAStopExposure(int camera_id) {
    return with_camera(__func__, camera_id, Access::Initialized, [](Camera& camera) {
        camera.exposing = false;
        camera.frame.clear();
        return POA_OK;
    });
}

POAErrors POAGetCameraState(int camera_id, POACameraState* status) {
    return with_camera(__func__, camera_id, Access::Listed, [status](const Camera& camera) {
        if (!status) return POA_ERROR_POINTER;
        *status = STATE_CLOSED;
        if (camera.open) *status = camera.exposing ? STATE_EXPOSING : STATE_OPENED;
        return POA_OK;
    });
}

POAErrors POAImageReady(int camera_id, POABool* ready) {
    return with_camera(__func__, camera_id, Access::Initialized, [ready](const Camera& camera) {
        if (!ready) return POA_ERROR_POINTER;
        *ready = camera.frame.empty() ? POA_FALSE : POA_TRUE;
        return POA_OK;
    });
}

POAErrors POAGetImageData(int camera_id, unsigned char* buffer, long size, int) {
    return with_camera(__func__, camera_id, Access::Initialized, [=](Camera& camera) {
        if (!buffer) return POA_ERROR_POINTER;
        if (camera.exposing) return POA_ERROR_TIMEOUT;
        if (camera.frame.empty()) return POA_ERROR_OPERATION_FAILED;
        if (size < 0 || static_cast<std::size_t>(size) < camera.frame.size()) return POA_ERROR_SIZE_LESS;
        std::ranges::copy(camera.frame, buffer);
        camera.frame.clear();
        return POA_OK;
    });
}

POAErrors POAGetSensorModeCount(int camera_id, int* count) {
    return with_camera(__func__, camera_id, Access::Initialized, [count](const Camera& camera) {
        if (!count) return POA_ERROR_POINTER;
        *count = camera.sensor_modes;
        return POA_OK;
    });
}

const char* POAGetErrorString(POAErrors error) {
    switch (error) {
        case POA_OK:
            return "POA_OK";
        case POA_ERROR_INVALID_INDEX:
            return "POA_ERROR_INVALID_INDEX";
        case POA_ERROR_INVALID_ID:
            return "POA_ERROR_INVALID_ID";
        case POA_ERROR_INVALID_CONFIG:
            return "POA_ERROR_INVALID_CONFIG";
        case POA_ERROR_INVALID_ARGU:
            return "POA_ERROR_INVALID_ARGU";
        case POA_ERROR_NOT_OPENED:
            return "POA_ERROR_NOT_OPENED";
        case POA_ERROR_DEVICE_NOT_FOUND:
            return "POA_ERROR_DEVICE_NOT_FOUND";
        case POA_ERROR_OUT_OF_LIMIT:
            return "POA_ERROR_OUT_OF_LIMIT";
        case POA_ERROR_EXPOSURE_FAILED:
            return "POA_ERROR_EXPOSURE_FAILED";
        case POA_ERROR_TIMEOUT:
            return "POA_ERROR_TIMEOUT";
        case POA_ERROR_SIZE_LESS:
            return "POA_ERROR_SIZE_LESS";
        case POA_ERROR_EXPOSING:
            return "POA_ERROR_EXPOSING";
        case POA_ERROR_POINTER:
            return "POA_ERROR_POINTER";
        case POA_ERROR_CONF_CANNOT_WRITE:
            return "POA_ERROR_CONF_CANNOT_WRITE";
        case POA_ERROR_CONF_CANNOT_READ:
            return "POA_ERROR_CONF_CANNOT_READ";
        case POA_ERROR_ACCESS_DENIED:
            return "POA_ERROR_ACCESS_DENIED";
        case POA_ERROR_OPERATION_FAILED:
            return "POA_ERROR_OPERATION_FAILED";
        case POA_ERROR_MEMORY_FAILED:
            return "POA_ERROR_MEMORY_FAILED";
    }
    return nullptr;
}

int POAGetAPIVersion() { return state().api_version; }

const char* POAGetSDKVersion() { return state().sdk_version; }
