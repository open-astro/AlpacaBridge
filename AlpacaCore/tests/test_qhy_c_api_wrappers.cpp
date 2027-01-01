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

// The QHY SDK wrapper over the fake C API of fake_qhy_c_api.h (issue #2899). The driver cases replace the wrapper
// whole with FakeQHYSDK, so these are the only cases that run its own code: the one-shot SDK resource, the shared
// handle table, the SDK result mapping and the value conversion. Built into alpacacore_qhy_c_api_tests, which links
// no vendor library.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/qhy/detail/qhy_unplug_gate.h>
#include <alpacacore/vendor/qhy/qhy_sdk_wrapper.h>
#include <dlfcn.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_qhy_c_api.h"

extern char** environ;  // NOLINT(readability-redundant-declaration): POSIX declares it nowhere in a header

namespace {

using alpacacore::test::CaseLogSink;
using alpacacore::test::error_code_of;
using alpacacore::test::wait_until;
using alpacacore::vendor::qhy::CoolerOffAction;
using alpacacore::vendor::qhy::QHYCameraInfo;
using alpacacore::vendor::qhy::QHYSDKWrapper;
using alpacacore::vendor::qhy::QHYUnplugLimits;
namespace AlpacaError = alpacacore::AlpacaError;
namespace fq = alpacacore::test::fake_qhy_c;
namespace guide = alpacacore::vendor::qhy::guide_direction;

constexpr std::uint32_t kError = QHYCCD_ERROR;
constexpr std::uint32_t kDeviceLost = static_cast<std::uint32_t>(QHYCCD_ERROR_DEVICELOSE);

QHYSDKWrapper& sdk() { return QHYSDKWrapper::instance(); }

fq::Camera& add_camera(const std::string& id, const std::string& model) {
    auto& camera = fq::qhy().cameras.emplace_back();
    camera.id = id;
    camera.model = model;
    return camera;
}

// One owner's open of a camera, closed on every exit (the wrapper is a singleton: a leaked open outlives the case).
struct Open {
    std::string id;
    explicit Open(std::string camera_id) : id(std::move(camera_id)) { sdk().open_camera(id); }
    ~Open() { sdk().close_camera(id); }
    Open(const Open&) = delete;
    Open& operator=(const Open&) = delete;
};

// The Alpaca code @p fn throws (0 when it returns) and its message.
std::pair<int, std::string> failure_of(const std::function<void()>& fn) {
    std::string message;
    const int code = error_code_of(fn, &message);
    return {code, message};
}

// The wrapper brings the SDK resource up once per process. A case that needs it to fail runs alone, in a fresh copy of
// this executable started with this variable set, so it never shares a process with a case that needs it up.
constexpr const char* kFreshProcess = "ALPACACORE_QHY_C_API_FRESH_PROCESS";

bool in_fresh_process() { return std::getenv(kFreshProcess) != nullptr; }

// Runs the case named @p name alone in a fresh copy of this executable and returns its exit status (-1: no status).
int run_alone(const std::string& name) {
    std::string self = std::filesystem::read_symlink("/proc/self/exe").string();
    std::string case_name = name;
    std::string marker = std::string(kFreshProcess) + "=1";
    std::vector<char*> env;
    for (char** e = environ; *e != nullptr; ++e) env.push_back(*e);
    env.push_back(marker.data());
    env.push_back(nullptr);
    std::vector<char*> argv = {self.data(), case_name.data(), nullptr};
    pid_t pid = 0;
    if (posix_spawn(&pid, self.c_str(), nullptr, nullptr, argv.data(), env.data()) != 0) return -1;
    int status = 0;
    if (waitpid(pid, &status, 0) != pid || !WIFEXITED(status)) return -1;
    return WEXITSTATUS(status);
}

}  // namespace

// ---- The fake at its own seam ----------------------------------------------------------------------------------

TEST_CASE("FakeQhyCApi - a per-device call needs an open and initialised camera, and a scripted code wins",
          "[qhy][fake-qhy-c]") {
    fq::reset();
    (void)sdk().enumerate_cameras();  // the resource comes up through the wrapper, as it does once per process
    auto& camera = add_camera("QHY268M-1", "QHY268M");
    double w = 0.0;
    double h = 0.0;
    double pw = 0.0;
    double ph = 0.0;
    std::uint32_t iw = 0;
    std::uint32_t ih = 0;
    std::uint32_t bpp = 0;
    int unknown = 0;
    CHECK(InitQHYCCD(&unknown) == kError);
    CHECK(InitQHYCCD(&camera) == kError);  // not open
    char id[] = "QHY268M-1";
    qhyccd_handle* handle = OpenQHYCCD(id);
    REQUIRE(handle == &camera);
    CHECK(OpenQHYCCD(id) == nullptr);  // a second open of an open camera fails
    CHECK(GetQHYCCDChipInfo(handle, &w, &h, &iw, &ih, &pw, &ph, &bpp) == kError);  // opened, not initialised
    REQUIRE(InitQHYCCD(handle) == QHYCCD_SUCCESS);
    fq::qhy().script("GetQHYCCDChipInfo", {kDeviceLost, fq::kPass});
    CHECK(GetQHYCCDChipInfo(handle, &w, &h, &iw, &ih, &pw, &ph, &bpp) == kDeviceLost);
    CHECK(GetQHYCCDChipInfo(handle, &w, &h, &iw, &ih, &pw, &ph, &bpp) == QHYCCD_SUCCESS);
    CHECK(iw == 64);
    CHECK(GetQHYCCDParam(handle, CONTROL_GAIN) == static_cast<double>(kError));  // no value answers the sentinel
    camera.listed = false;
    CHECK(ScanQHYCCD() == 0);
    CHECK(InitQHYCCD(handle) == kError);  // a bare pull: no removal code (#1985)
    camera.listed = true;
    camera.frame.assign(camera.mem_length + 1, 0);
    std::uint32_t channels = 0;
    std::vector<std::uint8_t> buffer(camera.mem_length + 1);
    REQUIRE(ExpQHYCCDSingleFrame(handle) == QHYCCD_SUCCESS);
    CHECK_THROWS_AS(GetQHYCCDSingleFrame(handle, &iw, &ih, &bpp, &channels, buffer.data()), std::logic_error);
    CHECK(fq::qhy().count("GetQHYCCDChipInfo") == 3);
    CHECK(fq::qhy().calls_of("QHY268M-1").front() == "InitQHYCCD");
    CHECK(CloseQHYCCD(handle) == QHYCCD_SUCCESS);
    CHECK(CloseQHYCCD(handle) == kError);
    fq::reset();
}

TEST_CASE("FakeQhyCApi - reset refuses a camera a case left open", "[qhy][fake-qhy-c]") {
    fq::reset();
    (void)sdk().enumerate_cameras();
    add_camera("QHY5III462C-1", "QHY5III462C");
    char id[] = "QHY5III462C-1";
    qhyccd_handle* handle = OpenQHYCCD(id);
    REQUIRE(handle != nullptr);
    CHECK_THROWS_AS(fq::reset(), std::logic_error);
    CHECK(CloseQHYCCD(handle) == QHYCCD_SUCCESS);
    CHECK_NOTHROW(fq::reset());
}

// ---- The SDK resource ------------------------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - the SDK resource comes up once, with the SDK's debug output off first",
          "[qhy][qhy-c-api]") {
    fq::reset();
    (void)sdk().enumerate_cameras();
    add_camera("QHY600M-1", "QHY600M");
    (void)sdk().enumerate_cameras();
    sdk().open_camera("QHY600M-1");
    sdk().close_camera("QHY600M-1");
    const auto& calls = fq::resource().calls;
    REQUIRE(calls.size() >= 4);
    CHECK(std::vector<std::string>(calls.begin(), calls.begin() + 4) ==
          std::vector<std::string>{"EnableQHYCCDMessage(false)", "EnableQHYCCDLogFile(false)", "InitQHYCCDResource",
                                   "GetQHYCCDSDKVersion"});
    CHECK(std::count(calls.begin(), calls.end(), "InitQHYCCDResource") == 1);
    CHECK(sdk().get_sdk_version() == "26.07.28.10");
    fq::reset();
}

TEST_CASE("QHY C API wrapper - a failed InitQHYCCDResource refuses every camera call for the life of the process",
          "[qhy][qhy-c-api]") {
    if (!in_fresh_process()) {
        // The wrapper never retries the resource, so this runs alone in a fresh process.
        REQUIRE(run_alone(Catch::getResultCapture().getCurrentTestName()) == 0);
        return;
    }
    fq::reset();
    add_camera("QHY294M-1", "QHY294M");
    fq::qhy().script("InitQHYCCDResource", {kError});
    std::vector<std::string> warnings;
    {
        CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                         [&](alpacacore::logging::LogLevel level, std::string_view message) {
                             if (level == alpacacore::logging::LogLevel::Warn) warnings.emplace_back(message);
                         });
        const auto [code, message] = failure_of([] { (void)sdk().enumerate_cameras(); });
        CHECK(code == AlpacaError::DriverException);
        CHECK(message == "QHY SDK resource not initialized");
    }
    CHECK(warnings == std::vector<std::string>{"InitQHYCCDResource failed: 4294967295 (0xffffffff)"});
    std::string model;
    CHECK(error_code_of([&] { (void)sdk().get_camera_model("QHY294M-1", model); }) == AlpacaError::DriverException);
    CHECK(error_code_of([] { sdk().open_camera("QHY294M-1"); }) == AlpacaError::DriverException);
    CHECK(fq::resource().calls ==
          std::vector<std::string>{"EnableQHYCCDMessage(false)", "EnableQHYCCDLogFile(false)", "InitQHYCCDResource"});
    CHECK(fq::qhy().count("OpenQHYCCD") == 0);
    CHECK(sdk().get_sdk_version().empty());
    fq::reset();
}

TEST_CASE("QHY C API wrapper - process exit closes cameras before releasing the SDK", "[qhy][qhy-c-api]") {
    if (!in_fresh_process()) {
        REQUIRE(run_alone(Catch::getResultCapture().getCurrentTestName()) == 0);
        return;
    }
    fq::reset();
    auto& camera = add_camera("QHY600M-exit", "QHY600M");
    // Register before first use of the singleton so the check runs after its destructor.
    REQUIRE(std::atexit([] {
                if (fq::resource().up || fq::resource().released_with_open_camera ||
                    fq::qhy().count("CloseQHYCCD") != 1) {
                    std::_Exit(EXIT_FAILURE);
                }
            }) == 0);
    sdk().open_camera(camera.id);
    CHECK(camera.open);
}

// ---- Enumeration and lifecycle ---------------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - enumeration lists each scanned camera with its model, and a model lookup by id",
          "[qhy][qhy-c-api]") {
    fq::reset();
    add_camera("QHY268M-a1", "QHY268M");
    auto& no_model = add_camera("QHY183C-b2", "");
    no_model.has_model = false;
    add_camera("QHY600M-c3", "QHY600M").listed = false;  // pulled: the scan no longer sees it
    const Open open("QHY268M-a1");
    bool reports_one_handle = false;
    CaseLogSink sink(
        alpacacore::logging::LogLevel::Debug, [&](alpacacore::logging::LogLevel level, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Debug && message.ends_with(" ms; logical handle entries=1")) {
                reports_one_handle = true;
            }
        });
    const auto cameras = sdk().enumerate_cameras();
    CHECK(reports_one_handle);
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].camera_id == "QHY268M-a1");
    CHECK(cameras[0].model == "QHY268M");
    CHECK(cameras[1].camera_id == "QHY183C-b2");
    CHECK(cameras[1].model == "QHY183C-b2");  // no model: the id stands in
    std::string model;
    CHECK(sdk().get_camera_model("QHY268M-a1", model));
    CHECK(model == "QHY268M");
    model = "unchanged";
    CHECK_FALSE(sdk().get_camera_model("QHY183C-b2", model));
    CHECK_FALSE(sdk().get_camera_model("QHY600M-c3", model));
    CHECK(model == "unchanged");
}

TEST_CASE("QHY C API wrapper - an open is shared by count, and only the last close closes the camera",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY5III715C-1", "QHY5III715C");
    {
        Open first("QHY5III715C-1");
        CHECK(camera.open);
        CHECK(camera.stream_mode == 0);  // single frame mode
        {
            Open second("QHY5III715C-1");
            CHECK(fq::qhy().count("OpenQHYCCD") == 1);
        }
        CHECK(camera.open);  // the first owner still holds it
        CHECK(fq::qhy().count("CloseQHYCCD") == 0);
        sdk().init_camera("QHY5III715C-1");
        CHECK(camera.initialised);
    }
    CHECK_FALSE(camera.open);
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    sdk().close_camera("QHY5III715C-1");  // not open: idempotent, no SDK call
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    fq::reset();
}

TEST_CASE("QHY C API wrapper - a failed open, stream mode or init reaches the client and leaves no camera open",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY163M-1", "QHY163M");
    fq::qhy().script("OpenQHYCCD", {kError});
    auto [code, message] = failure_of([] { sdk().open_camera("QHY163M-1"); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "Failed to open QHY camera: QHY163M-1");

    fq::qhy().script("SetQHYCCDStreamMode", {kError});
    std::tie(code, message) = failure_of([] { sdk().open_camera("QHY163M-1"); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "Failed to set QHY stream mode for: QHY163M-1");
    CHECK_FALSE(camera.open);  // the stream-mode failure closed the handle it opened
    CHECK(error_code_of([] { sdk().init_camera("QHY163M-1"); }) == AlpacaError::NotConnected);

    Open open("QHY163M-1");
    fq::qhy().script("InitQHYCCD", {kDeviceLost});
    std::tie(code, message) = failure_of([] { sdk().init_camera("QHY163M-1"); });
    CHECK(code == AlpacaError::NotConnected);  // the removal code is NotConnected on every call (#3254)
    CHECK(message == "InitQHYCCD failed (code=0xfffffffd)");
    CHECK(fq::qhy().calls_of("QHY163M-1") == std::vector<std::string>{"OpenQHYCCD", "OpenQHYCCD", "SetQHYCCDStreamMode",
                                                                      "CloseQHYCCD", "OpenQHYCCD",
                                                                      "SetQHYCCDStreamMode", "InitQHYCCD"});
}

TEST_CASE("QHY C API wrapper - an open waits out a cooler OFF and an exposure download still in flight",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY533M-1", "QHY533M");
    auto exposing = std::make_shared<std::atomic<bool>>(true);
    sdk().register_exposure_worker("QHY533M-1", exposing);
    auto [code, message] = failure_of([] { sdk().open_camera("QHY533M-1"); });
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(message == "Camera cannot reopen while a previous exposure download is still finishing; try again shortly");
    CHECK(fq::qhy().count("OpenQHYCCD") == 0);
    exposing->store(false);
    {
        Open open("QHY533M-1");
        exposing->store(true);
        {
            Open shared("QHY533M-1");  // a live handle is shared, whatever the flag says
        }
        exposing->store(false);

        sdk().init_camera("QHY533M-1");
        auto cooling = std::make_shared<std::atomic<bool>>(true);
        const CoolerOffAction off = sdk().prepare_cooler_off("QHY533M-1", cooling);
        std::tie(code, message) = failure_of([] { sdk().open_camera("QHY533M-1"); });
        CHECK(code == AlpacaError::InvalidOperation);  // even onto the live handle
        CHECK(message == "Camera cooler OFF is still finishing; try again shortly");
        cooling->store(false);
        sdk().open_camera("QHY533M-1");  // the OFF has finished: a shared open goes through
        sdk().close_camera("QHY533M-1");
    }
    CHECK_FALSE(camera.open);
    CHECK(fq::qhy().count("OpenQHYCCD") == 1);
    sdk().register_exposure_worker("QHY533M-1", nullptr);
    {
        Open open("QHY533M-1");
        CHECK(camera.open);
    }
    fq::reset();
}

TEST_CASE("QHY C API wrapper - a camera that is not open is NotConnected on every handle call, and a cancel is a no-op",
          "[qhy][qhy-c-api]") {
    fq::reset();
    add_camera("QHY178M-1", "QHY178M");
    const std::string id = "QHY178M-1";
    QHYCameraInfo info;
    std::vector<std::uint8_t> buffer(16);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    std::uint32_t bpp = 0;
    std::uint32_t channels = 0;
    const std::vector<std::pair<const char*, std::function<void()>>> calls = {
        {"init_camera", [&] { sdk().init_camera(id); }},
        {"prepare_cooler_off", [&] { (void)sdk().prepare_cooler_off(id, std::make_shared<std::atomic<bool>>(true)); }},
        {"get_chip_info", [&] { (void)sdk().get_chip_info(id, info); }},
        {"is_control_available", [&] { (void)sdk().is_control_available(id, CONTROL_GAIN); }},
        {"get_param", [&] { (void)sdk().get_param(id, CONTROL_GAIN); }},
        {"get_param_range", [&] { (void)sdk().get_param_range(id, CONTROL_GAIN); }},
        {"set_param", [&] { sdk().set_param(id, CONTROL_GAIN, 10.0); }},
        {"set_resolution", [&] { sdk().set_resolution(id, 0, 0, 8, 8); }},
        {"set_bin_mode", [&] { sdk().set_bin_mode(id, 1, 1); }},
        {"set_bits_mode", [&] { sdk().set_bits_mode(id, 16); }},
        {"get_mem_length", [&] { (void)sdk().get_mem_length(id); }},
        {"start_single_frame", [&] { (void)sdk().start_single_frame(id); }},
        {"get_exposure_remaining", [&] { (void)sdk().get_exposure_remaining(id); }},
        {"get_single_frame", [&] { (void)sdk().get_single_frame(id, buffer.data(), w, h, bpp, channels); }},
        {"guide", [&] { sdk().guide(id, guide::NORTH, 100); }},
        {"control_temp", [&] { sdk().control_temp(id, -10.0); }},
        {"move_cfw", [&] { sdk().move_cfw(id, 2); }},
        {"get_cfw_position", [&] { (void)sdk().get_cfw_position(id); }},
        {"get_num_readout_modes", [&] { (void)sdk().get_num_readout_modes(id); }},
        {"get_readout_mode_name", [&] { (void)sdk().get_readout_mode_name(id, 0); }},
        {"set_readout_mode", [&] { sdk().set_readout_mode(id, 0); }},
    };
    for (const auto& [name, call] : calls) {
        INFO(name);
        const auto [code, message] = failure_of(call);
        CHECK(code == AlpacaError::NotConnected);
        CHECK(message == "QHY camera not open: QHY178M-1");
    }
    CHECK_NOTHROW(sdk().cancel_exposure(id));
    CHECK(fq::qhy().calls.empty());  // nothing reached the SDK
    fq::reset();
}

TEST_CASE("QHY C API wrapper - a close that throws inside the SDK is swallowed by the last owner", "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY294C-1", "QHY294C");
    sdk().open_camera("QHY294C-1");
    fq::qhy().close_throws = true;
    CHECK_NOTHROW(sdk().close_camera("QHY294C-1"));
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    CHECK_FALSE(camera.open);
    CHECK(error_code_of([] { sdk().init_camera("QHY294C-1"); }) == AlpacaError::NotConnected);  // the entry is gone
    fq::reset();
}

// ---- Chip info and controls ------------------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - chip info converts every field and reads the colour, cooler, ST4 and shutter flags",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& colour = add_camera("QHY268C-1", "QHY268C");
    colour.image_w = 6280;
    colour.image_h = 4210;
    colour.pixel_w = 3.76;
    colour.pixel_h = 3.77;
    colour.bpp = 16;
    colour.available[CAM_IS_COLOR] = BAYER_RG;
    colour.available[CONTROL_COOLER] = QHYCCD_SUCCESS;
    colour.available[CONTROL_ST4PORT] = QHYCCD_SUCCESS;
    auto& mono = add_camera("QHY4040-1", "QHY4040");
    mono.bpp = 12;
    mono.available[CAM_MECHANICALSHUTTER] = QHYCCD_SUCCESS;
    mono.available[CONTROL_COOLER] = 7;  // any answer but success is not the capability
    {
        Open open("QHY268C-1");
        sdk().init_camera("QHY268C-1");
        QHYCameraInfo info;
        REQUIRE(sdk().get_chip_info("QHY268C-1", info));
        CHECK(info.camera_id == "QHY268C-1");
        CHECK(info.max_width == 6280);
        CHECK(info.max_height == 4210);
        CHECK(info.pixel_size_x_um == 3.76);
        CHECK(info.pixel_size_y_um == 3.77);
        CHECK(info.bpp == 16);
        CHECK(info.is_color);
        CHECK(info.bayer_pattern == static_cast<std::uint32_t>(BAYER_RG));
        CHECK(info.has_cooler);
        CHECK(info.has_st4_port);
        CHECK_FALSE(info.has_shutter);
        fq::qhy().script("GetQHYCCDChipInfo", {kError});
        QHYCameraInfo untouched;
        CHECK_FALSE(sdk().get_chip_info("QHY268C-1", untouched));
        CHECK(untouched.camera_id.empty());
    }
    {
        Open open("QHY4040-1");
        sdk().init_camera("QHY4040-1");
        QHYCameraInfo info;
        REQUIRE(sdk().get_chip_info("QHY4040-1", info));
        CHECK(info.bpp == 12);
        CHECK_FALSE(info.is_color);
        CHECK(info.bayer_pattern == 0);
        CHECK_FALSE(info.has_cooler);
        CHECK_FALSE(info.has_st4_port);
        CHECK(info.has_shutter);
    }
    fq::reset();
}

TEST_CASE("QHY C API wrapper - controls read, range and write through, and a failed write names its code",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY600M-2", "QHY600M");
    camera.available[CONTROL_GAIN] = QHYCCD_SUCCESS;
    camera.params[CONTROL_GAIN] = 26.0;
    camera.ranges[CONTROL_GAIN] = {0.0, 100.0, 1.0};
    Open open("QHY600M-2");
    CHECK(sdk().is_control_available("QHY600M-2", CONTROL_GAIN));
    CHECK_FALSE(sdk().is_control_available("QHY600M-2", CONTROL_OFFSET));
    CHECK(sdk().get_param("QHY600M-2", CONTROL_GAIN) == 26.0);
    CHECK(sdk().get_param("QHY600M-2", CONTROL_OFFSET) == alpacacore::vendor::qhy::kParamReadError);
    const auto gain = sdk().get_param_range("QHY600M-2", CONTROL_GAIN);
    CHECK(gain.available);
    CHECK(gain.min == 0.0);
    CHECK(gain.max == 100.0);
    CHECK(gain.step == 1.0);
    CHECK_FALSE(sdk().get_param_range("QHY600M-2", CONTROL_OFFSET).available);
    sdk().set_param("QHY600M-2", CONTROL_OFFSET, 40.0);
    CHECK(camera.param_writes == std::vector<std::pair<int, double>>{{CONTROL_OFFSET, 40.0}});
    fq::qhy().script("SetQHYCCDParam", {kError});
    const auto [code, message] = failure_of([] { sdk().set_param("QHY600M-2", CONTROL_GAIN, 30.0); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "SetQHYCCDParam failed (code=0xffffffff)");
}

TEST_CASE("QHY C API wrapper - a cooler OFF action keeps the handle past the close and writes MANULPWM 0",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY268M-2", "QHY268M");
    sdk().open_camera("QHY268M-2");
    auto running = std::make_shared<std::atomic<bool>>(false);
    CoolerOffAction off = sdk().prepare_cooler_off("QHY268M-2", running);
    sdk().close_camera("QHY268M-2");
    CHECK(camera.open);  // the action's reference defers the physical close
    off();
    CHECK(camera.param_writes == std::vector<std::pair<int, double>>{{CONTROL_MANULPWM, 0.0}});
    fq::qhy().script("SetQHYCCDParam", {kDeviceLost});
    const auto [code, message] = failure_of(off);
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "SetQHYCCDParam(MANULPWM,0) failed (code=0xfffffffd)");
    off = nullptr;
    CHECK_FALSE(camera.open);
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    fq::reset();
}

// ---- Image configuration and exposure --------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - ROI, bin and bit depth pass every value through, and each failure names its call",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY174M-1", "QHY174M");
    camera.mem_length = 1920 * 1200 * 2;
    Open open("QHY174M-1");
    sdk().init_camera("QHY174M-1");
    sdk().set_resolution("QHY174M-1", 2, 4, 32, 16);
    CHECK(camera.roi[0] == 2);
    CHECK(camera.roi[1] == 4);
    CHECK(camera.roi[2] == 32);
    CHECK(camera.roi[3] == 16);
    sdk().set_bin_mode("QHY174M-1", 2, 3);
    CHECK(camera.bin_x == 2);
    CHECK(camera.bin_y == 3);
    sdk().set_bits_mode("QHY174M-1", 8);
    CHECK(camera.bits == 8);
    CHECK(sdk().get_mem_length("QHY174M-1") == 1920U * 1200U * 2U);

    const std::vector<std::pair<std::string, std::function<void()>>> writes = {
        {"SetQHYCCDResolution", [] { sdk().set_resolution("QHY174M-1", 0, 0, 8, 8); }},
        {"SetQHYCCDBinMode", [] { sdk().set_bin_mode("QHY174M-1", 1, 1); }},
        {"SetQHYCCDBitsMode", [] { sdk().set_bits_mode("QHY174M-1", 16); }},
        {"ControlQHYCCDGuide", [] { sdk().guide("QHY174M-1", guide::EAST, 10); }},
    };
    for (const auto& [fn, write] : writes) {
        INFO(fn);
        fq::qhy().script(fn, {0x2000});
        const auto [code, message] = failure_of(write);
        CHECK(code == AlpacaError::DriverException);
        CHECK(message == fn + " failed (code=0x2000)");
    }
}

TEST_CASE("QHY C API wrapper - an exposure arms, reports what is left, downloads its frame and cancels",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY5III678M-1", "QHY5III678M");
    camera.mem_length = 8;
    camera.frame = {1, 2, 3, 4, 5, 6};
    camera.frame_w = 3;
    camera.frame_h = 1;
    camera.frame_bpp = 16;
    camera.frame_channels = 1;
    camera.remaining = 1500;
    Open open("QHY5III678M-1");
    sdk().init_camera("QHY5III678M-1");
    std::vector<std::uint8_t> buffer(sdk().get_mem_length("QHY5III678M-1"), 0);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    std::uint32_t bpp = 0;
    std::uint32_t channels = 0;
    CHECK_FALSE(sdk().get_single_frame("QHY5III678M-1", buffer.data(), w, h, bpp, channels));  // nothing armed

    CHECK_FALSE(sdk().start_single_frame("QHY5III678M-1"));
    CHECK(camera.exposing);
    CHECK(sdk().get_exposure_remaining("QHY5III678M-1") == 1500);
    REQUIRE(sdk().get_single_frame("QHY5III678M-1", buffer.data(), w, h, bpp, channels));
    CHECK(buffer == std::vector<std::uint8_t>{1, 2, 3, 4, 5, 6, 0, 0});
    CHECK(w == 3);
    CHECK(h == 1);
    CHECK(bpp == 16);
    CHECK(channels == 1);

    fq::qhy().script("ExpQHYCCDSingleFrame", {QHYCCD_READ_DIRECTLY});
    CHECK(sdk().start_single_frame("QHY5III678M-1"));  // an old camera: read at once
    fq::qhy().script("ExpQHYCCDSingleFrame", {0x2000});
    const auto [code, message] = failure_of([] { (void)sdk().start_single_frame("QHY5III678M-1"); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "ExpQHYCCDSingleFrame failed (code=0x2000)");

    REQUIRE(sdk().start_single_frame("QHY5III678M-1") == false);
    sdk().cancel_exposure("QHY5III678M-1");
    CHECK(camera.cancels == 1);
    CHECK_FALSE(camera.exposing);
    CHECK_FALSE(sdk().get_single_frame("QHY5III678M-1", buffer.data(), w, h, bpp, channels));  // cancelled
}

// Issue #3910: a call nobody wants any more once it owns the camera is not made.
TEST_CASE("QHY C API wrapper - a frame read or a guide pulse no longer wanted is never started",
          "[qhy][qhy-c-api][issue3910]") {
    fq::reset();
    auto& camera = add_camera("QHY5III678M-6", "QHY5III678M");
    camera.frame = {1, 2};
    camera.frame_w = 1;
    camera.frame_h = 1;
    camera.frame_bpp = 16;
    camera.frame_channels = 1;
    Open open("QHY5III678M-6");
    sdk().init_camera("QHY5III678M-6");
    std::vector<std::uint8_t> buffer(sdk().get_mem_length("QHY5III678M-6"), 0);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    std::uint32_t bpp = 0;
    std::uint32_t channels = 0;
    REQUIRE_FALSE(sdk().start_single_frame("QHY5III678M-6"));
    CHECK_FALSE(sdk().get_single_frame("QHY5III678M-6", buffer.data(), w, h, bpp, channels, [] { return false; }));
    CHECK(camera.exposing);  // still armed: no read took the frame
    CHECK(sdk().get_single_frame("QHY5III678M-6", buffer.data(), w, h, bpp, channels, [] { return true; }));

    CHECK_FALSE(sdk().guide("QHY5III678M-6", guide::NORTH, 100, [] { return false; }));
    CHECK(camera.guides.empty());
    CHECK(sdk().guide("QHY5III678M-6", guide::NORTH, 100, [] { return true; }));
    CHECK(camera.guides.size() == 1);
}

TEST_CASE("QHY C API wrapper - the frame timeout reaches the SDK, and a refused one is no error",
          "[qhy][qhy-c-api][issue3910]") {
    fq::reset();
    auto& camera = add_camera("QHY5III678M-7", "QHY5III678M");
    Open open("QHY5III678M-7");
    sdk().set_single_frame_timeout("QHY5III678M-7", 90'000);
    CHECK(camera.single_frame_timeout_ms == 90'000);
    fq::qhy().script("SetQHYCCDSingleFrameTimeOut", {kError});
    CHECK_NOTHROW(sdk().set_single_frame_timeout("QHY5III678M-7", 100'000));
    CHECK(camera.single_frame_timeout_ms == 90'000);
    fq::qhy().script("SetQHYCCDSingleFrameTimeOut", {kDeviceLost});
    CHECK(error_code_of([] { sdk().set_single_frame_timeout("QHY5III678M-7", 100'000); }) == AlpacaError::NotConnected);
}

// Issue #3254: the removal code reaches the camera driver as NotConnected from the exposure calls too; a plain failure
// of the frame read stays the bool the driver turns into its own failure.
TEST_CASE("QHY C API wrapper - the removal code on an exposure call is NotConnected", "[qhy][qhy-c-api][issue3254]") {
    fq::reset();
    auto& camera = add_camera("QHY5III678M-3", "QHY5III678M");
    camera.frame = {1, 2, 3, 4};
    camera.frame_w = 2;
    camera.frame_h = 1;
    camera.frame_bpp = 16;
    camera.frame_channels = 1;
    Open open("QHY5III678M-3");
    sdk().init_camera("QHY5III678M-3");
    std::vector<std::uint8_t> buffer(sdk().get_mem_length("QHY5III678M-3"), 0);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    std::uint32_t bpp = 0;
    std::uint32_t channels = 0;

    fq::qhy().script("ExpQHYCCDSingleFrame", {kDeviceLost});
    auto [code, message] = failure_of([] { (void)sdk().start_single_frame("QHY5III678M-3"); });
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "ExpQHYCCDSingleFrame failed (code=0xfffffffd)");

    REQUIRE_FALSE(sdk().start_single_frame("QHY5III678M-3"));
    fq::qhy().script("GetQHYCCDSingleFrame", {kDeviceLost});
    std::tie(code, message) =
        failure_of([&] { (void)sdk().get_single_frame("QHY5III678M-3", buffer.data(), w, h, bpp, channels); });
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "GetQHYCCDSingleFrame failed (code=0xfffffffd)");

    fq::qhy().script("GetQHYCCDSingleFrame", {kError});
    CHECK_FALSE(sdk().get_single_frame("QHY5III678M-3", buffer.data(), w, h, bpp, channels));
}

// Issue #3254: the camera list answers whether a camera is still on the bus; a failed scan is a throw.
TEST_CASE("QHY C API wrapper - is_camera_listed answers from the scan, and a failed scan throws",
          "[qhy][qhy-c-api][issue3254]") {
    fq::reset();
    (void)sdk().enumerate_cameras();  // the resource comes up through the wrapper
    add_camera("QHY294M-1", "QHY294M");
    CHECK(sdk().is_camera_listed("QHY294M-1"));
    CHECK_FALSE(sdk().is_camera_listed("QHY294M-9"));

    fq::qhy().script("ScanQHYCCD", {kError});
    CHECK(error_code_of([] { (void)sdk().is_camera_listed("QHY294M-1"); }) == AlpacaError::DriverException);
    CHECK(sdk().is_camera_listed("QHY294M-1"));  // the next scan answers again
    fq::reset();
}

TEST_CASE("QHY C API wrapper - a guide pulse and a cooler step pass their values through", "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY5III462C-2", "QHY5III462C");
    Open open("QHY5III462C-2");
    sdk().guide("QHY5III462C-2", guide::WEST, 250);
    sdk().guide("QHY5III462C-2", guide::NORTH, 0);
    CHECK(camera.guides == std::vector<std::pair<std::uint32_t, std::uint16_t>>{{3, 250}, {1, 0}});
    sdk().control_temp("QHY5III462C-2", -12.5);
    fq::qhy().script("ControlQHYCCDTemp", {kError});
    CHECK_NOTHROW(sdk().control_temp("QHY5III462C-2", -15.0));  // the PID step's result is not read
    CHECK(camera.temp_targets == std::vector<double>{-12.5});
}

// Issue #3910: a pulse can wait for the call mutex behind a readout, so the wrapper asks whether it is still wanted
// only once it owns that mutex: another call on the camera waits until the answer is given.
//
// Falsified by: qhy_sdk_wrapper.cpp guide() sending the pulse whatever still_wanted answers, or asking it before it
// takes the call mutex.
TEST_CASE("QHY C API wrapper - a guide pulse no longer wanted once it owns the camera is never sent",
          "[qhy][qhy-c-api][issue3910]") {
    fq::reset();
    auto& camera = add_camera("QHY5III462C-3", "QHY5III462C");
    Open open("QHY5III462C-3");
    std::atomic<bool> other_done{false};
    std::thread other;
    bool overtaken = true;
    CHECK_FALSE(sdk().guide("QHY5III462C-3", guide::NORTH, 100, [&] {
        other = std::thread([&] {
            (void)sdk().get_exposure_remaining("QHY5III462C-3");
            other_done = true;
        });
        overtaken = wait_until([&] { return other_done.load(); }, std::chrono::milliseconds(200));
        return false;
    }));
    other.join();
    CHECK_FALSE(overtaken);
    CHECK(camera.guides.empty());
    CHECK(sdk().guide("QHY5III462C-3", guide::NORTH, 100, [] { return true; }));
    CHECK(camera.guides.size() == 1);
}

// Issue #3527: the removal code from a cooler step reaches the camera driver as NotConnected; a plain failure of the
// PID step is still not read.
TEST_CASE("QHY C API wrapper - the removal code on a cooler step is NotConnected", "[qhy][qhy-c-api][issue3527]") {
    fq::reset();
    add_camera("QHY5III462C-3", "QHY5III462C");
    Open open("QHY5III462C-3");
    fq::qhy().script("ControlQHYCCDTemp", {kDeviceLost, kError});
    auto [code, message] = failure_of([] { sdk().control_temp("QHY5III462C-3", -10.0); });
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "ControlQHYCCDTemp failed (code=0xfffffffd)");
    CHECK_NOTHROW(sdk().control_temp("QHY5III462C-3", -10.0));
}

// ---- Integrated filter wheel -----------------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - a wheel order is one ASCII digit and its status reads back as a slot",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHYminiCam8M-1", "QHYminiCam8M");
    Open open("QHYminiCam8M-1");
    sdk().move_cfw("QHYminiCam8M-1", 0);
    sdk().move_cfw("QHYminiCam8M-1", 9);
    CHECK(camera.cfw_orders == std::vector<std::string>{"0", "9"});
    auto [code, message] = failure_of([] { sdk().move_cfw("QHYminiCam8M-1", 10); });
    CHECK(code == AlpacaError::InvalidValue);
    CHECK(message == "Filter position out of range for QHY CFW protocol (max 9)");
    CHECK(camera.cfw_orders.size() == 2);

    fq::qhy().script("SendOrder2QHYCCDCFW", {kDeviceLost, kError});
    std::tie(code, message) = failure_of([] { sdk().move_cfw("QHYminiCam8M-1", 1); });
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "SendOrder2QHYCCDCFW failed (code=0xfffffffd)");
    std::tie(code, message) = failure_of([] { sdk().move_cfw("QHYminiCam8M-1", 1); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "SendOrder2QHYCCDCFW failed (code=0xffffffff)");

    camera.cfw_status = "7";
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == 7);
    camera.cfw_status = "0";
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == 0);
    camera.cfw_status = "N";  // still turning
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == -1);
    camera.cfw_status = "9";
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == 9);
    camera.cfw_status = ":";  // the character after '9'
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == -1);
    camera.cfw_status = "5";
    fq::qhy().script("GetQHYCCDCFWStatus", {kError, kDeviceLost});
    CHECK(sdk().get_cfw_position("QHYminiCam8M-1") == -1);  // any failure but removal reads as moving
    std::tie(code, message) = failure_of([] { (void)sdk().get_cfw_position("QHYminiCam8M-1"); });
    CHECK(code == AlpacaError::NotConnected);
    CHECK(message == "GetQHYCCDCFWStatus failed (code=0xfffffffd)");
}

TEST_CASE("QHY C API wrapper - a negative wheel slot is InvalidValue and sends no order", "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHYminiCam8M-2", "QHYminiCam8M");
    Open open("QHYminiCam8M-2");
    const auto [code, message] = failure_of([] { sdk().move_cfw("QHYminiCam8M-2", -1); });
    CHECK(code == AlpacaError::InvalidValue);
    CHECK(message == "Filter position out of range for QHY CFW protocol (max 9)");
    CHECK(camera.cfw_orders.empty());
}

// ---- Readout modes ---------------------------------------------------------------------------------------------

TEST_CASE("QHY C API wrapper - readout modes fall back to one numbered mode, and a mode change re-initialises",
          "[qhy][qhy-c-api]") {
    fq::reset();
    auto& camera = add_camera("QHY600M-3", "QHY600M");
    camera.read_modes = {"Photographic", "High Gain", "Extend Fullwell"};
    Open open("QHY600M-3");
    sdk().init_camera("QHY600M-3");
    CHECK(sdk().get_num_readout_modes("QHY600M-3") == 3);
    CHECK(sdk().get_readout_mode_name("QHY600M-3", 1) == "High Gain");
    CHECK(sdk().get_readout_mode_name("QHY600M-3", 7) == "Mode 7");
    fq::qhy().script("GetQHYCCDNumberOfReadModes", {kError});
    CHECK(sdk().get_num_readout_modes("QHY600M-3") == 1);

    fq::qhy().calls.clear();
    sdk().set_readout_mode("QHY600M-3", 2);
    CHECK(camera.read_mode == 2);
    CHECK(camera.initialised);
    CHECK(fq::qhy().calls_of("QHY600M-3") == std::vector<std::string>{"SetQHYCCDReadMode", "InitQHYCCD"});

    fq::qhy().script("SetQHYCCDReadMode", {kError});
    auto [code, message] = failure_of([] { sdk().set_readout_mode("QHY600M-3", 0); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "SetQHYCCDReadMode failed (code=0xffffffff)");
    fq::qhy().script("InitQHYCCD", {kError});
    std::tie(code, message) = failure_of([] { sdk().set_readout_mode("QHY600M-3", 0); });
    CHECK(code == AlpacaError::DriverException);
    CHECK(message == "InitQHYCCD (post-ReadMode) failed (code=0xffffffff)");

    camera.read_modes.clear();
    CHECK(sdk().get_num_readout_modes("QHY600M-3") == 1);  // a camera that lists none still has one
}

// Issue #3688: the replug check answers only for a camera this process holds open. Its snapshot of /sys at the open
// still matches /sys here, since nothing replugs during the case, so it reads no replug.
// Falsified by: qhy_sdk_wrapper.cpp camera_replugged() answering true for a camera with no open handle.
TEST_CASE("QHY C API wrapper - the replug check reads no replug unless an open camera's USB device changed (#3688)",
          "[qhy][qhy-c-api][issue3688]") {
    fq::reset();
    add_camera("QHY600M-1", "QHY600M");
    CHECK_FALSE(sdk().camera_replugged("QHY600M-1"));  // not open
    {
        Open open("QHY600M-1");
        CHECK_FALSE(sdk().camera_replugged("QHY600M-1"));  // open, and /sys is as it was at the open
    }
    CHECK_FALSE(sdk().camera_replugged("QHY600M-1"));  // closed again
    fq::reset();
}

// Issue #3878: libqhyccd crashed the server when a pull landed in GetQHYCCDCFWStatus (rig, miniCam8M). The wheel calls
// ask the open's sysfs snapshot first: a QHY device gone from the bus, or back under a new device number, is
// NotConnected with no SDK call. The snapshot is the open's own, so a second shared open does not refresh it.
// Falsified by: qhy_sdk_wrapper.cpp get_cfw_position() or move_cfw() reaching the SDK without refuse_if_left_usb().
TEST_CASE("QHY C API wrapper - a wheel call on a camera that left USB is refused before the SDK (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("ab-qhy-sysfs-" + std::to_string(::getpid()));
    const fs::path device = root / "bus" / "usb" / "devices" / "8-1";
    const auto plug = [&](const char* devnum) {
        fs::create_directories(device);
        std::ofstream(device / "idVendor") << "1618\n";
        std::ofstream(device / "devnum") << devnum << '\n';
    };
    plug("2");
    fq::reset();
    sdk().set_sysfs_root_for_testing(root);
    // The sysfs root is process-wide: put it back on every exit, a failed REQUIRE included.
    struct RestoreSysfs {
        fs::path root;
        ~RestoreSysfs() {
            sdk().set_sysfs_root_for_testing("/sys");
            std::error_code ec;
            fs::remove_all(root, ec);
        }
    } restore{root};
    auto& camera = add_camera("QHYminiCam8M-3", "QHYminiCam8M");
    {
        Open open("QHYminiCam8M-3");
        camera.cfw_status = "4";
        CHECK(sdk().get_cfw_position("QHYminiCam8M-3") == 4);
        CHECK_FALSE(sdk().camera_replugged("QHYminiCam8M-3"));

        fs::remove_all(device);  // pulled
        const auto status_reads = fq::qhy().count("GetQHYCCDCFWStatus");
        auto [code, message] = failure_of([] { (void)sdk().get_cfw_position("QHYminiCam8M-3"); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(message == "QHY camera QHYminiCam8M-3 left USB since it was connected");
        CHECK(fq::qhy().count("GetQHYCCDCFWStatus") == status_reads);
        std::tie(code, message) = failure_of([] { sdk().move_cfw("QHYminiCam8M-3", 1); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(fq::qhy().count("SendOrder2QHYCCDCFW") == 0);
        CHECK(sdk().camera_replugged("QHYminiCam8M-3"));
        CHECK(sdk().camera_left_usb("QHYminiCam8M-3"));

        plug("3");  // back, renumbered: the open handle is still the old plug's
        std::tie(code, message) = failure_of([] { (void)sdk().get_cfw_position("QHYminiCam8M-3"); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(fq::qhy().count("GetQHYCCDCFWStatus") == status_reads);
    }
    {
        Open fresh("QHYminiCam8M-3");  // a fresh open snapshots the new plug
        CHECK(sdk().get_cfw_position("QHYminiCam8M-3") == 4);
        CHECK_FALSE(sdk().camera_replugged("QHYminiCam8M-3"));
        CHECK_FALSE(sdk().camera_left_usb("QHYminiCam8M-3"));
    }
    // A second QHY camera on the bus (#3526): its replug refuses nothing here, also not on a shared reopen, which keeps
    // the first open's snapshot. With both gone the wheel's camera has certainly left.
    const fs::path guider = root / "bus" / "usb" / "devices" / "1-2";
    fs::create_directories(guider);
    std::ofstream(guider / "idVendor") << "1618\n";
    std::ofstream(guider / "devnum") << "5\n";
    {
        Open first("QHYminiCam8M-3");
        fs::remove_all(guider);
        CHECK(sdk().camera_replugged("QHYminiCam8M-3"));
        CHECK_FALSE(sdk().camera_left_usb("QHYminiCam8M-3"));
        Open shared("QHYminiCam8M-3");
        CHECK(sdk().get_cfw_position("QHYminiCam8M-3") == 4);
        fs::remove_all(device);
        CHECK(sdk().camera_left_usb("QHYminiCam8M-3"));
        CHECK(failure_of([] { (void)sdk().get_cfw_position("QHYminiCam8M-3"); }).first == AlpacaError::NotConnected);
    }
    fq::reset();
}

// ---- Calls on two cameras at once (issue #3922) ----------------------------------------------------------------

// Connecting one camera held the wrapper's handle-map lock across OpenQHYCCD and SetQHYCCDStreamMode, so AbortExposure
// and every SDK call on another camera waited for it; the scans, the model lookup and the last close did the same.
// Falsified by: qhy_sdk_wrapper.cpp: any one of the five holding `mutex` across its SDK call.
TEST_CASE("QHY C API wrapper - an open, a scan or a close of one camera does not delay another camera (#3922)",
          "[qhy][qhy-c-api][issue3922]") {
    const std::string id = "QHY600M-12";
    const std::string other = "QHY268M-12";
    std::string model;
    const std::vector<std::pair<std::string, std::function<void()>>> calls = {
        {"ScanQHYCCD", [&] { (void)sdk().enumerate_cameras(); }},
        {"ScanQHYCCD", [&] { (void)sdk().is_camera_listed(id); }},
        {"GetQHYCCDModel", [&] { (void)sdk().get_camera_model(id, model); }},
        {"OpenQHYCCD", [&] { sdk().open_camera(id); }},
        {"CloseQHYCCD", [&] { sdk().close_camera(id); }},
        {"SetQHYCCDStreamMode", [&] { sdk().open_camera(id); }},
        {"CloseQHYCCD", [&] { sdk().close_camera(id); }},
    };
    fq::reset();
    add_camera(id, "QHY600M");
    auto& second = add_camera(other, "QHY268M");
    second.params[CONTROL_GAIN] = 30.0;
    const Open open(other);
    int cancels = 0;
    for (std::size_t i = 0; i < calls.size(); ++i) {
        INFO("call " << i << ", " << calls[i].first);
        std::future<double> work;
        bool prompt = false;
        // The SDK call waits here until the other camera's calls have returned, so the two are ordered.
        fq::qhy().during = [&](const std::string& fn) {
            if (fn != calls[i].first || work.valid()) return;
            work = std::async(std::launch::async, [&] {
                sdk().cancel_exposure(other);
                return sdk().get_param(other, CONTROL_GAIN);
            });
            prompt = work.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
        };
        calls[i].second();
        REQUIRE(work.valid());
        CHECK(work.get() == 30.0);
        fq::qhy().during = nullptr;
        CHECK(prompt);
        CHECK(second.cancels == ++cancels);
    }
}

// The other half: the SDK's camera table is still used by one of them at a time, as before. Not for a close that a
// running call on the same handle defers: it runs without the lock, also as before.
// Falsified by: qhy_sdk_wrapper.cpp: any one of the five not taking `table_mutex`.
TEST_CASE("QHY C API wrapper - an open, a scan, a model lookup and a close never overlap in the SDK (#3922)",
          "[qhy][qhy-c-api][issue3922]") {
    const std::string id = "QHY600M-13";     // closed when a row starts
    const std::string other = "QHY268M-13";  // open when a row starts
    std::string model;
    const std::function<void()> scan = [] { (void)sdk().enumerate_cameras(); };
    const std::function<void()> listed = [&] { (void)sdk().is_camera_listed(id); };
    const std::function<void()> lookup = [&] { (void)sdk().get_camera_model(id, model); };
    const std::function<void()> open = [&] { sdk().open_camera(id); };
    const std::function<void()> close = [&] { sdk().close_camera(other); };
    const std::function<void()> reopen = [&] { sdk().open_camera(other); };
    struct Row {
        std::string first_fn;
        std::function<void()> first;
        std::function<void()> second;
        std::size_t opens;  // OpenQHYCCD calls of the row
    };
    const std::vector<Row> rows = {
        {"OpenQHYCCD", open, scan, 1},   {"OpenQHYCCD", open, listed, 1},   {"OpenQHYCCD", open, lookup, 1},
        {"OpenQHYCCD", open, close, 1},  {"OpenQHYCCD", open, open, 1},  // the second open shares the handle
        {"ScanQHYCCD", scan, open, 1},   {"ScanQHYCCD", listed, open, 1},   {"GetQHYCCDModel", lookup, open, 1},
        {"CloseQHYCCD", close, scan, 0}, {"CloseQHYCCD", close, reopen, 1},  // on a new handle, after the close
    };
    for (std::size_t i = 0; i < rows.size(); ++i) {
        INFO("row " << i);
        fq::reset();
        add_camera(id, "QHY600M");
        add_camera(other, "QHY268M");
        sdk().open_camera(other);
        fq::qhy().calls.clear();
        std::future<void> second;
        std::atomic<bool> first_inside{false};
        std::atomic<bool> overlapped{false};
        fq::qhy().during = [&](const std::string& fn) {
            if (first_inside) overlapped = true;
            if (fn != rows[i].first_fn || second.valid()) return;
            first_inside = true;
            second = std::async(std::launch::async, rows[i].second);
            (void)second.wait_for(std::chrono::milliseconds(50));  // time for a call that does not wait to show
            first_inside = false;
        };
        rows[i].first();
        REQUIRE(second.valid());
        CHECK_NOTHROW(second.get());
        fq::qhy().during = nullptr;
        CHECK_FALSE(overlapped);
        CHECK(fq::qhy().count("OpenQHYCCD") == rows[i].opens);
        for (const auto& camera : {id, id, other}) sdk().close_camera(camera);
    }
    fq::reset();
}

// ---- Unplug during a call (issue #3878) ------------------------------------------------------------------------

namespace {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

// The wrapper on the fake libusb, put back on every exit. Limits a passing case never reaches, unless it names them.
struct FakeLibusb {
    explicit FakeLibusb(const QHYUnplugLimits& limits = {std::chrono::seconds(30), std::chrono::seconds(30)}) {
        fq::reset();
        sdk().set_libusb_for_testing(fq::fake_libusb(), limits);
    }
    ~FakeLibusb() { sdk().set_libusb_for_testing({}); }
    FakeLibusb(const FakeLibusb&) = delete;
    FakeLibusb& operator=(const FakeLibusb&) = delete;
};

// Unplugs the first camera from another thread while the next @p fn is in progress, waits until @p seen (our callback
// has begun), and checks that the SDK's teardown has not run by the time the call goes on.
struct UnplugDuring {
    std::future<void> unplug;
    bool waited = false;
    explicit UnplugDuring(const std::string& fn, std::function<bool()> seen = {}) {
        fq::qhy().during = [this, fn, seen = std::move(seen)](const std::string& called) {
            if (called != fn || unplug.valid()) return;
            const int before = fq::progress().unplugs;
            unplug = std::async(std::launch::async, [] { fq::unplug(0); });
            const bool begun = wait_until([&] { return fq::progress().unplugs > before && (!seen || seen()); });
            waited = begun && unplug.wait_for(100ms) == std::future_status::timeout;
        };
    }
    ~UnplugDuring() { fq::qhy().during = nullptr; }
    UnplugDuring(const UnplugDuring&) = delete;
    UnplugDuring& operator=(const UnplugDuring&) = delete;
};

}  // namespace

// Falsified by: qhy_sdk_wrapper.cpp HandleCall not entering the unplug gate, so the SDK deletes the camera under the
// status read (the SIGSEGV of #3878).
TEST_CASE("QHY C API wrapper - an unplug during a wheel status read waits for it, and the next is refused (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHYminiCam8M-4", "QHYminiCam8M").cfw_status = "4";
    {
        Open open("QHYminiCam8M-4");
        UnplugDuring pull("GetQHYCCDCFWStatus", [] { return sdk().camera_left_usb("QHYminiCam8M-4"); });
        CHECK(sdk().get_cfw_position("QHYminiCam8M-4") == 4);
        REQUIRE(pull.unplug.valid());
        pull.unplug.get();
        CHECK(pull.waited);
        CHECK_FALSE(fq::hotplug().torn_down_during_a_call);

        CHECK(sdk().camera_left_usb("QHYminiCam8M-4"));
        CHECK(sdk().camera_replugged("QHYminiCam8M-4"));
        const auto [code, message] = failure_of([] { (void)sdk().get_cfw_position("QHYminiCam8M-4"); });
        CHECK(code == AlpacaError::NotConnected);
        CHECK(message == "QHY camera QHYminiCam8M-4 left USB since it was connected");
        CHECK(fq::qhy().count("GetQHYCCDCFWStatus") == 1);
    }
    CHECK(fq::qhy().count("CloseQHYCCD") == 0);  // the SDK closed it itself
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp get_single_frame() not entering the gate as a frame, or on_usb_left() not
// cancelling the download.
TEST_CASE("QHY C API wrapper - an unplug during a frame download cancels it and waits for it (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    auto& camera = add_camera("QHY600M-4", "QHY600M");
    {
        Open open("QHY600M-4");
        sdk().init_camera("QHY600M-4");
        (void)sdk().start_single_frame("QHY600M-4");
        std::vector<std::uint8_t> buffer(camera.mem_length);
        std::uint32_t w = 0;
        std::uint32_t h = 0;
        std::uint32_t bpp = 0;
        std::uint32_t channels = 0;
        const auto download = [&] { return sdk().get_single_frame("QHY600M-4", buffer.data(), w, h, bpp, channels); };
        {
            const int cancels = fq::progress().cancels;
            UnplugDuring pull("GetQHYCCDSingleFrame", [&] { return fq::progress().cancels > cancels; });
            CHECK_FALSE(download());  // cancelled: no frame
            REQUIRE(pull.unplug.valid());
            pull.unplug.get();
            CHECK(pull.waited);
        }
        CHECK(camera.cancels == 1);
        CHECK_FALSE(fq::hotplug().torn_down_during_a_call);
        CHECK(error_code_of([&] { (void)download(); }) == AlpacaError::NotConnected);
        sdk().cancel_exposure("QHY600M-4");
        CHECK(fq::qhy().count("CancelQHYCCDExposingAndReadout") == 1);  // no call on a camera that left
    }
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp move_cfw() taking the call lock without the gate: its own left-USB check comes
// before the order and does not hold the unplug off during it.
TEST_CASE("QHY C API wrapper - an unplug during a wheel order waits for it (#3878)", "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHYminiCam8M-8", "QHYminiCam8M");
    {
        Open open("QHYminiCam8M-8");
        UnplugDuring pull("SendOrder2QHYCCDCFW", [] { return sdk().camera_left_usb("QHYminiCam8M-8"); });
        sdk().move_cfw("QHYminiCam8M-8", 2);
        REQUIRE(pull.unplug.valid());
        pull.unplug.get();
        CHECK(pull.waited);
        CHECK_FALSE(fq::hotplug().torn_down_during_a_call);
    }
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp: any one of the four not taking enter_table(), or enter_table() not registering the
// callback when no open has.
TEST_CASE("QHY C API wrapper - an unplug during a scan or an open waits for it (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    const std::string id = "QHY600M-9";
    std::string model;
    const std::vector<std::pair<std::string, std::function<void()>>> calls = {
        {"ScanQHYCCD", [&] { (void)sdk().enumerate_cameras(); }},
        {"ScanQHYCCD", [&] { (void)sdk().is_camera_listed(id); }},
        {"GetQHYCCDModel", [&] { (void)sdk().get_camera_model(id, model); }},
        {"OpenQHYCCD", [&] { sdk().open_camera(id); }},
    };
    for (std::size_t i = 0; i < calls.size(); ++i) {
        INFO("call " << i << ", " << calls[i].first);
        FakeLibusb libusb;
        add_camera(id, "QHY600M");
        {
            UnplugDuring pull(calls[i].first);
            calls[i].second();
            REQUIRE(pull.unplug.valid());
            pull.unplug.get();
            CHECK(pull.waited);
            CHECK_FALSE(fq::hotplug().torn_down_during_a_call);
        }
        if (calls[i].first == "OpenQHYCCD") {
            // Opened, and unplugged meanwhile: refused from the first call on.
            CHECK(sdk().camera_left_usb(id));
            CHECK(error_code_of([&] { sdk().init_camera(id); }) == AlpacaError::NotConnected);
            CHECK(fq::qhy().count("InitQHYCCD") == 0);
            sdk().close_camera(id);
            CHECK(fq::qhy().count("CloseQHYCCD") == 0);
        }
    }
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp's handle deleter not holding the gate across CloseQHYCCD.
TEST_CASE("QHY C API wrapper - an unplug during our own close waits for it (#3878)", "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHY600M-10", "QHY600M");
    sdk().open_camera("QHY600M-10");
    {
        UnplugDuring pull("CloseQHYCCD");
        sdk().close_camera("QHY600M-10");
        REQUIRE(pull.unplug.valid());
        pull.unplug.get();
        CHECK(pull.waited);
        CHECK_FALSE(fq::hotplug().torn_down_during_a_call);
    }
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp's handle deleter asking for the SDK's teardown without waiting for it.
TEST_CASE("QHY C API wrapper - a close while the SDK tears the camera down waits and makes no close call (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHY600M-11", "QHY600M");
    sdk().open_camera("QHY600M-11");
    std::future<void> close;
    bool waited = false;
    fq::hotplug().before_out = [&] {
        close = std::async(std::launch::async, [] { sdk().close_camera("QHY600M-11"); });
        waited = close.wait_for(100ms) == std::future_status::timeout;
    };
    fq::unplug(0);
    REQUIRE(close.valid());
    close.get();
    CHECK(waited);
    CHECK(fq::qhy().count("CloseQHYCCD") == 0);
    fq::reset();
}

// The SDK's simulated camera and its array cameras answer a handle that is not libusb's.
// Falsified by: qhy_sdk_wrapper.cpp has_usb_handle() losing either check (libusb would read an address from it).
TEST_CASE("QHY C API wrapper - libusb is not asked about a handle that is not its own (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    for (const bool demo : {true, false}) {
        INFO((demo ? "simulated camera" : "array camera"));
        FakeLibusb libusb;
        const std::string id = demo ? "QHY-DEMO-1" : "QHY4A_411-00000000000000000";
        auto& camera = add_camera(id, "QHY411");
        if (demo) camera.type = DEVICETYPE_QHY_DEMO;
        {
            Open open(id);
            fq::unplug(0);  // matched to no open, because this one's address was never read
            CHECK_FALSE(sdk().camera_left_usb(id));
        }
        fq::reset();
    }
}

// Falsified by: qhy_sdk_wrapper.cpp: any one of the listed methods taking the call lock without the gate (HandleCall).
TEST_CASE("QHY C API wrapper - every call on a camera that left USB is refused before the SDK (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    const std::string id = "QHY600M-5";
    add_camera(id, "QHY600M");
    {
        Open open(id);
        CoolerOffAction cooler_off = sdk().prepare_cooler_off(id, std::make_shared<std::atomic<bool>>(false));
        fq::unplug(0);
        fq::qhy().calls.clear();
        QHYCameraInfo info;
        const std::vector<std::pair<std::string, std::function<void()>>> methods = {
            {"init_camera", [&] { sdk().init_camera(id); }},
            {"cooler off", [&] { cooler_off(); }},
            {"get_chip_info", [&] { (void)sdk().get_chip_info(id, info); }},
            {"is_control_available", [&] { (void)sdk().is_control_available(id, 0); }},
            {"get_param", [&] { (void)sdk().get_param(id, 0); }},
            {"get_param_range", [&] { (void)sdk().get_param_range(id, 0); }},
            {"set_param", [&] { sdk().set_param(id, 0, 1.0); }},
            {"set_resolution", [&] { sdk().set_resolution(id, 0, 0, 8, 8); }},
            {"set_bin_mode", [&] { sdk().set_bin_mode(id, 1, 1); }},
            {"set_bits_mode", [&] { sdk().set_bits_mode(id, 16); }},
            {"get_mem_length", [&] { (void)sdk().get_mem_length(id); }},
            {"start_single_frame", [&] { (void)sdk().start_single_frame(id); }},
            {"get_exposure_remaining", [&] { (void)sdk().get_exposure_remaining(id); }},
            {"guide", [&] { sdk().guide(id, 0, 10); }},
            {"control_temp", [&] { sdk().control_temp(id, -10.0); }},
            {"move_cfw", [&] { sdk().move_cfw(id, 1); }},
            {"get_cfw_position", [&] { (void)sdk().get_cfw_position(id); }},
            {"get_num_readout_modes", [&] { (void)sdk().get_num_readout_modes(id); }},
            {"get_readout_mode_name", [&] { (void)sdk().get_readout_mode_name(id, 0); }},
            {"set_readout_mode", [&] { sdk().set_readout_mode(id, 0); }},
        };
        for (const auto& [name, call] : methods) {
            INFO(name);
            CHECK(error_code_of(call) == AlpacaError::NotConnected);
        }
        CHECK(fq::qhy().calls.empty());
    }
    fq::reset();
}

// The sysfs check cannot tell two QHY cameras apart (#3526); the unplug callback names the device.
// Falsified by: qhy_sdk_wrapper.cpp open_camera() not recording the handle's USB address.
TEST_CASE("QHY C API wrapper - an unplug is matched to its own camera of two (#3878)", "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHY5III-guide", "QHY5III");
    add_camera("QHYminiCam8M-5", "QHYminiCam8M").cfw_status = "2";
    {
        Open guide("QHY5III-guide");
        Open main("QHYminiCam8M-5");
        fq::unplug(0);
        CHECK(sdk().camera_left_usb("QHY5III-guide"));
        CHECK_FALSE(sdk().camera_left_usb("QHYminiCam8M-5"));
        CHECK(sdk().get_cfw_position("QHYminiCam8M-5") == 2);
    }
    CHECK(fq::qhy().calls_of("QHYminiCam8M-5").back() == "CloseQHYCCD");
    fq::reset();
}

// libusb runs the newest callback first, and the SDK's listener thread registers its own at an unknown moment after
// InitQHYCCDResource.
// Falsified by: qhy_sdk_wrapper.cpp watch_unplug() registering only once, or not removing the callback it replaces.
TEST_CASE("QHY C API wrapper - each physical open makes the one unplug callback the newest (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb;
    add_camera("QHY600M-6", "QHY600M");
    {
        Open first("QHY600M-6");
        Open shared("QHY600M-6");  // the wheel's open of the same handle
        REQUIRE(fq::hotplug().callbacks.size() == 1);
        CHECK(fq::hotplug().callbacks.front().id == 1);
        CHECK(fq::hotplug().callbacks.front().vendor == LIBUSB_HOTPLUG_MATCH_ANY);  // the SDK opens others than 1618
    }
    {
        Open again("QHY600M-6");
        REQUIRE(fq::hotplug().callbacks.size() == 1);
        CHECK(fq::hotplug().callbacks.front().id == 2);
    }
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp's handle deleter returning without CloseQHYCCD when the SDK never reported its own
// teardown.
TEST_CASE("QHY C API wrapper - a camera that left is closed by us when the SDK did not tear it down (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb({30s, 20ms});
    add_camera("QHY600M-7", "QHY600M");
    fq::hotplug().reports_out = false;
    {
        Open open("QHY600M-7");
        fq::unplug(0);
    }
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp on_usb_left() waiting without a limit, or saying nothing when it gives up.
TEST_CASE("QHY C API wrapper - an SDK call that does not return holds an unplug only until the limit (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    FakeLibusb libusb({20ms, 30s});
    add_camera("QHYminiCam8M-6", "QHYminiCam8M");
    std::vector<std::string> warnings;
    CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                     [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
    {
        Open open("QHYminiCam8M-6");
        fq::qhy().during = [](const std::string&) {
            fq::qhy().during = nullptr;
            fq::unplug(0);  // on this thread: the call cannot return before the limit
        };
        (void)sdk().get_cfw_position("QHYminiCam8M-6");
    }
    CHECK(warnings == std::vector<std::string>{
                          "A USB device was unplugged and a QHY SDK call does not return; the SDK now goes on, and "
                          "releases the camera under the call if it was a QHY camera"});
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp watch_unplug() throwing, or staying silent, without a working hotplug callback.
TEST_CASE("QHY C API wrapper - a camera opens without the unplug callback, with a warning (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    std::vector<std::string> warnings;
    CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                     [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
    FakeLibusb libusb;
    add_camera("QHYminiCam8M-7", "QHYminiCam8M").cfw_status = "3";
    fq::hotplug().refuse_registration = true;
    {
        Open open("QHYminiCam8M-7");
        CHECK(sdk().get_cfw_position("QHYminiCam8M-7") == 3);
        CHECK_FALSE(sdk().camera_left_usb("QHYminiCam8M-7"));
        (void)sdk().enumerate_cameras();  // tries again, and does not warn again
    }
    CHECK(fq::qhy().count("CloseQHYCCD") == 1);
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0] == "libusb refused the unplug callback (-99); unplugging a camera during a call can crash");
    fq::reset();
}

// Falsified by: qhy_sdk_wrapper.cpp loaded_libusb() naming a function the system libusb does not have, or loading a
// library the process does not have.
TEST_CASE("QHY C API wrapper - the libusb calls come from the library already loaded (#3878)",
          "[qhy][qhy-c-api][issue3878]") {
    if (!in_fresh_process()) {
        REQUIRE(run_alone(Catch::getResultCapture().getCurrentTestName()) == 0);
        return;
    }
    using alpacacore::vendor::qhy::detail::loaded_libusb;
    std::vector<std::string> warnings;
    CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                     [&](alpacacore::logging::LogLevel, std::string_view message) { warnings.emplace_back(message); });
    CHECK_FALSE(loaded_libusb().complete());  // this executable links none
    add_camera("QHY600M-8", "QHY600M");
    { Open open("QHY600M-8"); }
    CHECK(warnings ==
          std::vector<std::string>{"libusb hotplug is not available; unplugging a camera during a call can crash"});
    void* library = dlopen("libusb-1.0.so.0", RTLD_LAZY);
    REQUIRE(library != nullptr);
    CHECK(loaded_libusb().complete());
}
