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

// The fake QHY C API of fake_qhy_c_api.h (issue #2899). This is the only file in alpacacore_qhy_c_api_tests that may
// define these C symbols; it is never linked into alpacacore_tests, which links libqhyccd.

#include "fake_qhy_c_api.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string_view>

extern "C" {
extern libusb_context* libqhyccd_hotplug_context;
libusb_context* libqhyccd_hotplug_context = reinterpret_cast<libusb_context*>(&libqhyccd_hotplug_context);
}

namespace alpacacore::test::fake_qhy_c {

// Never destroyed: the wrapper singleton's exit-time teardown (CloseQHYCCD, ReleaseQHYCCDResource) still calls in.
State& qhy() {
    static auto* state = new State;
    return *state;
}
Resource& resource() {
    static auto* res = new Resource;
    return *res;
}

Hotplug& hotplug() {
    static auto* side = new Hotplug;
    return *side;
}

Progress& progress() {
    static auto* counts = new Progress;
    return *counts;
}

namespace {

std::atomic<int> calls_in_progress{0};

int fake_register(libusb_context* ctx, int events, int /*flags*/, int vendor_id, int /*product_id*/, int /*dev_class*/,
                  libusb_hotplug_callback_fn cb_fn, void* /*user_data*/,
                  libusb_hotplug_callback_handle* callback_handle) {
    if (hotplug().refuse_registration || ctx != libqhyccd_hotplug_context || events != LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT)
        return LIBUSB_ERROR_OTHER;
    *callback_handle = ++hotplug().last_id;
    hotplug().callbacks.insert(hotplug().callbacks.begin(), {*callback_handle, cb_fn, vendor_id});
    return LIBUSB_SUCCESS;
}

void fake_deregister(libusb_context* ctx, libusb_hotplug_callback_handle callback_handle) {
    std::erase_if(hotplug().callbacks, [&](const auto& callback) {
        return ctx == libqhyccd_hotplug_context && callback.id == callback_handle;
    });
}

// A handle and its device are both the camera's entry.
libusb_device* fake_get_device(libusb_device_handle* handle) { return reinterpret_cast<libusb_device*>(handle); }
std::uint8_t fake_get_bus_number(libusb_device* /*device*/) { return 1; }
std::uint8_t fake_get_device_address(libusb_device* device) {
    const auto& cameras = qhy().cameras;
    const auto it = std::find_if(cameras.begin(), cameras.end(), [&](const Camera& camera) {
        return static_cast<const void*>(&camera) == static_cast<const void*>(device);
    });
    return static_cast<std::uint8_t>(it - cameras.begin() + 1);
}

}  // namespace

vendor::qhy::detail::LibusbCalls fake_libusb() {
    return {fake_register, fake_deregister, fake_get_device, fake_get_bus_number, fake_get_device_address};
}

void unplug(std::size_t index) {
    Camera& camera = qhy().cameras.at(index);
    auto* device = reinterpret_cast<libusb_device*>(&camera);
    const auto callbacks = hotplug().callbacks;
    ++progress().unplugs;
    for (const auto& callback : callbacks) {
        callback.fn(libqhyccd_hotplug_context, device, LIBUSB_HOTPLUG_EVENT_DEVICE_LEFT, nullptr);
    }
    hotplug().torn_down_during_a_call = calls_in_progress.load() != 0;
    camera.listed = false;
    camera.open = false;
    if (hotplug().before_out) hotplug().before_out();
    if (hotplug().out_event != nullptr && hotplug().reports_out) {
        std::string id = camera.id;
        hotplug().out_event(id.data());
    }
}

void reset() {
    const auto& cameras = qhy().cameras;
    if (std::any_of(cameras.begin(), cameras.end(), [](const Camera& camera) { return camera.open; })) {
        throw std::logic_error("fake_qhy_c::reset(): a camera is still open (a case did not close its link)");
    }
    qhy() = State{};
    hotplug() = Hotplug{};
}

namespace {

constexpr std::uint32_t kOk = QHYCCD_SUCCESS;
constexpr std::uint32_t kError = QHYCCD_ERROR;

// Records the call and pops the next scripted code for it, if any.
std::optional<std::uint32_t> enter(const char* fn, const std::string& id) {
    qhy().calls.push_back({fn, id});
    const auto it = qhy().scripted.find(fn);
    if (it == qhy().scripted.end() || it->second.empty()) {
        return std::nullopt;
    }
    const std::uint32_t code = it->second.front();
    it->second.pop_front();
    if (code == kPass) return std::nullopt;
    return code;
}

Camera* find_by_handle(const qhyccd_handle* handle) {
    for (auto& camera : qhy().cameras) {
        if (&camera == handle) return &camera;
    }
    return nullptr;
}

Camera* find_listed(const char* id) {
    for (auto& camera : qhy().cameras) {
        if (camera.listed && camera.id == id) return &camera;
    }
    return nullptr;
}

std::vector<Camera*> listed_cameras() {
    std::vector<Camera*> out;
    for (auto& camera : qhy().cameras) {
        if (camera.listed) out.push_back(&camera);
    }
    return out;
}

std::string id_of(const qhyccd_handle* handle) {
    const Camera* camera = find_by_handle(handle);
    return camera == nullptr ? std::string() : camera->id;
}

// A call on the camera table or on a camera, in progress: what the SDK's teardown must not overlap. The cancel is left
// out, because the unplug itself makes it.
class InCall {
public:
    explicit InCall(const char* fn) : counted_(std::string_view(fn) != "CancelQHYCCDExposingAndReadout") {
        if (!counted_) return;
        ++calls_in_progress;
        if (qhy().during) qhy().during(fn);
    }
    ~InCall() {
        if (counted_) --calls_in_progress;
    }
    InCall(const InCall&) = delete;
    InCall& operator=(const InCall&) = delete;

private:
    bool counted_;
};

enum class Needs : std::uint8_t { Open, Init };

// Runs @p body on a camera that is listed, open and (for Needs::Init) initialised, or answers the scripted code or
// QHYCCD_ERROR.
template <class Body>
std::uint32_t camera_call(const char* fn, qhyccd_handle* handle, Needs needs, Body&& body) {
    if (const auto code = enter(fn, id_of(handle))) return *code;
    Camera* camera = find_by_handle(handle);
    if (!resource().up || camera == nullptr || !camera->listed || !camera->open) return kError;
    if (needs == Needs::Init && !camera->initialised) return kError;
    const InCall in_call(fn);
    return body(*camera);
}

void write_text(char* out, const std::string& text) { std::memcpy(out, text.c_str(), text.size() + 1); }

}  // namespace

}  // namespace alpacacore::test::fake_qhy_c

using namespace alpacacore::test::fake_qhy_c;  // NOLINT(google-build-using-namespace): the C entry points below

// ---- Hotplug ---------------------------------------------------------------------------------------------------

void RegisterPnpEventOut(void (*in_pnp_event_out_func)(char* id)) { hotplug().out_event = in_pnp_event_out_func; }

// ---- Resource ------------------------------------------------------------------------------------------------

void EnableQHYCCDMessage(bool enable) {
    resource().calls.push_back(std::string("EnableQHYCCDMessage(") + (enable ? "true" : "false") + ")");
}

void EnableQHYCCDLogFile(bool enable) {
    resource().calls.push_back(std::string("EnableQHYCCDLogFile(") + (enable ? "true" : "false") + ")");
}

uint32_t InitQHYCCDResource(void) {
    resource().calls.emplace_back("InitQHYCCDResource");
    if (const auto code = enter("InitQHYCCDResource", "")) return *code;
    resource().up = true;
    return kOk;
}

uint32_t ReleaseQHYCCDResource(void) {
    resource().calls.emplace_back("ReleaseQHYCCDResource");
    for (const auto& camera : qhy().cameras) {
        if (camera.open) resource().released_with_open_camera = true;
    }
    resource().up = false;
    return kOk;
}

uint32_t GetQHYCCDSDKVersion(uint32_t* year, uint32_t* month, uint32_t* day, uint32_t* subday) {
    resource().calls.emplace_back("GetQHYCCDSDKVersion");
    if (!resource().up) return kError;
    *year = resource().version[0];
    *month = resource().version[1];
    *day = resource().version[2];
    *subday = resource().version[3];
    return kOk;
}

// ---- Enumeration -----------------------------------------------------------------------------------------------

uint32_t ScanQHYCCD(void) {
    if (const auto code = enter("ScanQHYCCD", "")) return *code;
    const InCall in_call("ScanQHYCCD");
    if (!resource().up) return kError;
    return static_cast<uint32_t>(listed_cameras().size());
}

uint32_t GetQHYCCDId(uint32_t index, char* id) {
    const auto listed = listed_cameras();
    const std::string named = index < listed.size() ? listed[index]->id : std::string();
    if (const auto code = enter("GetQHYCCDId", named)) return *code;
    if (!resource().up || index >= listed.size()) return kError;
    write_text(id, named);
    return kOk;
}

uint32_t GetQHYCCDModel(char* id, char* model) {
    if (const auto code = enter("GetQHYCCDModel", id)) return *code;
    const InCall in_call("GetQHYCCDModel");
    const Camera* camera = find_listed(id);
    if (!resource().up || camera == nullptr || !camera->has_model) return kError;
    write_text(model, camera->model);
    return kOk;
}

// ---- Lifecycle -------------------------------------------------------------------------------------------------

qhyccd_handle* OpenQHYCCD(char* id) {
    if (enter("OpenQHYCCD", id)) return nullptr;
    const InCall in_call("OpenQHYCCD");
    Camera* camera = find_listed(id);
    if (!resource().up || camera == nullptr || camera->open) return nullptr;
    camera->open = true;
    camera->initialised = false;
    return camera;
}

uint32_t CloseQHYCCD(qhyccd_handle* handle) {
    if (const auto code = enter("CloseQHYCCD", id_of(handle))) return *code;
    const InCall in_call("CloseQHYCCD");
    Camera* camera = find_by_handle(handle);
    if (camera == nullptr || !camera->open) return kError;
    camera->open = false;
    camera->initialised = false;
    camera->exposing = false;
    if (qhy().close_throws) {
        throw std::runtime_error("CloseQHYCCD threw");
    }
    return kOk;
}

uint32_t GetQHYCCDType(qhyccd_handle* h) {
    const Camera* camera = find_by_handle(h);
    return camera == nullptr ? 0 : camera->type;
}

uint32_t SetQHYCCDStreamMode(qhyccd_handle* handle, uint8_t mode) {
    return camera_call("SetQHYCCDStreamMode", handle, Needs::Open, [&](Camera& camera) {
        camera.stream_mode = mode;
        return kOk;
    });
}

uint32_t InitQHYCCD(qhyccd_handle* handle) {
    return camera_call("InitQHYCCD", handle, Needs::Open, [&](Camera& camera) {
        camera.initialised = true;
        return kOk;
    });
}

// ---- Chip info and controls ------------------------------------------------------------------------------------

uint32_t GetQHYCCDChipInfo(qhyccd_handle* h, double* chipw, double* chiph, uint32_t* imagew, uint32_t* imageh,
                           double* pixelw, double* pixelh, uint32_t* bpp) {
    return camera_call("GetQHYCCDChipInfo", h, Needs::Init, [&](Camera& camera) {
        *chipw = camera.chip_w;
        *chiph = camera.chip_h;
        *imagew = camera.image_w;
        *imageh = camera.image_h;
        *pixelw = camera.pixel_w;
        *pixelh = camera.pixel_h;
        *bpp = camera.bpp;
        return kOk;
    });
}

uint32_t IsQHYCCDControlAvailable(qhyccd_handle* handle, CONTROL_ID controlId) {
    return camera_call("IsQHYCCDControlAvailable", handle, Needs::Open, [&](Camera& camera) {
        const auto it = camera.available.find(static_cast<int>(controlId));
        return it == camera.available.end() ? kError : it->second;
    });
}

double GetQHYCCDParam(qhyccd_handle* handle, CONTROL_ID controlId) {
    double value = 0.0;
    const uint32_t code = camera_call("GetQHYCCDParam", handle, Needs::Open, [&](Camera& camera) {
        const auto it = camera.params.find(static_cast<int>(controlId));
        if (it == camera.params.end()) return kError;
        value = it->second;
        return kOk;
    });
    return code == kOk ? value : static_cast<double>(code);
}

uint32_t GetQHYCCDParamMinMaxStep(qhyccd_handle* handle, CONTROL_ID controlId, double* min, double* max, double* step) {
    return camera_call("GetQHYCCDParamMinMaxStep", handle, Needs::Open, [&](Camera& camera) {
        const auto it = camera.ranges.find(static_cast<int>(controlId));
        if (it == camera.ranges.end()) return kError;
        *min = it->second.min;
        *max = it->second.max;
        *step = it->second.step;
        return kOk;
    });
}

uint32_t SetQHYCCDParam(qhyccd_handle* handle, CONTROL_ID controlId, double value) {
    return camera_call("SetQHYCCDParam", handle, Needs::Open, [&](Camera& camera) {
        camera.param_writes.emplace_back(static_cast<int>(controlId), value);
        camera.params[static_cast<int>(controlId)] = value;
        return kOk;
    });
}

// ---- Image configuration and exposure --------------------------------------------------------------------------

uint32_t SetQHYCCDResolution(qhyccd_handle* handle, uint32_t x, uint32_t y, uint32_t xsize, uint32_t ysize) {
    return camera_call("SetQHYCCDResolution", handle, Needs::Init, [&](Camera& camera) {
        camera.roi[0] = x;
        camera.roi[1] = y;
        camera.roi[2] = xsize;
        camera.roi[3] = ysize;
        return kOk;
    });
}

uint32_t SetQHYCCDBinMode(qhyccd_handle* handle, uint32_t wbin, uint32_t hbin) {
    return camera_call("SetQHYCCDBinMode", handle, Needs::Init, [&](Camera& camera) {
        camera.bin_x = wbin;
        camera.bin_y = hbin;
        return kOk;
    });
}

uint32_t SetQHYCCDBitsMode(qhyccd_handle* handle, uint32_t bits) {
    return camera_call("SetQHYCCDBitsMode", handle, Needs::Init, [&](Camera& camera) {
        camera.bits = bits;
        return kOk;
    });
}

uint32_t GetQHYCCDMemLength(qhyccd_handle* handle) {
    uint32_t length = 0;
    const uint32_t code = camera_call("GetQHYCCDMemLength", handle, Needs::Init, [&](Camera& camera) {
        length = camera.mem_length;
        return kOk;
    });
    return code == kOk ? length : code;
}

uint32_t ExpQHYCCDSingleFrame(qhyccd_handle* handle) {
    return camera_call("ExpQHYCCDSingleFrame", handle, Needs::Init, [&](Camera& camera) {
        camera.exposing = true;
        return kOk;
    });
}

uint32_t GetQHYCCDExposureRemaining(qhyccd_handle* h) {
    uint32_t remaining = 0;
    const uint32_t code = camera_call("GetQHYCCDExposureRemaining", h, Needs::Init, [&](Camera& camera) {
        remaining = camera.remaining;
        return kOk;
    });
    return code == kOk ? remaining : code;
}

uint32_t GetQHYCCDSingleFrame(qhyccd_handle* handle, uint32_t* w, uint32_t* h, uint32_t* bpp, uint32_t* channels,
                              uint8_t* imgdata) {
    return camera_call("GetQHYCCDSingleFrame", handle, Needs::Init, [&](Camera& camera) {
        if (!camera.exposing) return kError;  // no download without an armed exposure
        if (camera.frame.size() > camera.mem_length) {
            throw std::logic_error("fake_qhy_c: the frame is larger than GetQHYCCDMemLength (the pair must agree)");
        }
        std::copy(camera.frame.begin(), camera.frame.end(), imgdata);
        *w = camera.frame_w;
        *h = camera.frame_h;
        *bpp = camera.frame_bpp;
        *channels = camera.frame_channels;
        camera.exposing = false;
        return kOk;
    });
}

uint32_t SetQHYCCDSingleFrameTimeOut(qhyccd_handle* handle, uint32_t time) {
    return camera_call("SetQHYCCDSingleFrameTimeOut", handle, Needs::Open, [&](Camera& camera) {
        camera.single_frame_timeout_ms = time;
        return kOk;
    });
}

uint32_t CancelQHYCCDExposingAndReadout(qhyccd_handle* handle) {
    const uint32_t code = camera_call("CancelQHYCCDExposingAndReadout", handle, Needs::Open, [&](Camera& camera) {
        camera.exposing = false;
        ++camera.cancels;
        return kOk;
    });
    ++progress().cancels;
    return code;
}

// ---- Guide, temperature, filter wheel --------------------------------------------------------------------------

uint32_t ControlQHYCCDGuide(qhyccd_handle* handle, uint32_t direction, uint16_t duration) {
    return camera_call("ControlQHYCCDGuide", handle, Needs::Open, [&](Camera& camera) {
        camera.guides.emplace_back(direction, duration);
        return kOk;
    });
}

uint32_t ControlQHYCCDTemp(qhyccd_handle* handle, double targettemp) {
    return camera_call("ControlQHYCCDTemp", handle, Needs::Open, [&](Camera& camera) {
        camera.temp_targets.push_back(targettemp);
        return kOk;
    });
}

uint32_t SendOrder2QHYCCDCFW(qhyccd_handle* handle, char* order, uint32_t length) {
    return camera_call("SendOrder2QHYCCDCFW", handle, Needs::Open, [&](Camera& camera) {
        camera.cfw_orders.emplace_back(order, length);
        return kOk;
    });
}

uint32_t GetQHYCCDCFWStatus(qhyccd_handle* handle, char* status) {
    return camera_call("GetQHYCCDCFWStatus", handle, Needs::Open, [&](Camera& camera) {
        write_text(status, camera.cfw_status);
        return kOk;
    });
}

// ---- Readout modes ---------------------------------------------------------------------------------------------

uint32_t GetQHYCCDNumberOfReadModes(qhyccd_handle* h, uint32_t* numModes) {
    return camera_call("GetQHYCCDNumberOfReadModes", h, Needs::Open, [&](Camera& camera) {
        *numModes = static_cast<uint32_t>(camera.read_modes.size());
        return kOk;
    });
}

uint32_t GetQHYCCDReadModeName(qhyccd_handle* h, uint32_t modeNumber, char* name) {
    return camera_call("GetQHYCCDReadModeName", h, Needs::Open, [&](Camera& camera) {
        if (modeNumber >= camera.read_modes.size()) return kError;
        write_text(name, camera.read_modes[modeNumber]);
        return kOk;
    });
}

uint32_t SetQHYCCDReadMode(qhyccd_handle* h, uint32_t modeNumber) {
    return camera_call("SetQHYCCDReadMode", h, Needs::Open, [&](Camera& camera) {
        if (modeNumber >= camera.read_modes.size()) return kError;
        camera.read_mode = modeNumber;
        camera.initialised = false;  // the mode change wants a fresh InitQHYCCD, which the wrapper makes
        return kOk;
    });
}
