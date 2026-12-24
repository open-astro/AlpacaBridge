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

// iOptron iGuider guide camera: the required driver cases (disconnected, on the
// production seam, which opens nothing until connect) and the connected cases
// over FakeIGuiderV4L2.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/ioptron/ioptron_iguider_camera_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "camera_disconnected_reads.h"
#include "camera_percent_cooler_checks.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_iguider_v4l2.h"
#include "fake_task_clock.h"
#include "locked_iguider_v4l2.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::CameraState;
using alpacacore::test::FakeIGuiderV4L2;
using Control = alpacacore::vendor::ioptron::IGuiderControl;

using alpacacore::test::require_alpaca_error;

using alpacacore::test::wait_until;

thread_local alpacacore::test::Latch* pending_image_allocation = nullptr;

// The fake behind the locked decorator, and a driver over them. The camera is
// declared last, so it is destroyed (and its stream worker joined) first.
struct Rig {
    // A stream worker that never ends or never hands its frame over blocks the case's getter or the camera's join,
    // where no wait in the case can bound it (#3149). First, so it outlives the camera's teardown.
    alpacacore::test::CaseWatchdog watchdog{std::chrono::seconds(60)};
    FakeIGuiderV4L2 fake;
    alpacacore::test::LockedIGuiderV4L2 v4l2{fake};
    std::unique_ptr<alpacacore::CameraDriver> camera;

    explicit Rig(const std::string& path = "") {
        camera = alpacacore::vendor::ioptron::create_iguider_camera(0, path, v4l2);
    }
    Rig(const std::string& path, alpacacore::util::TaskClock& clock) {
        camera = alpacacore::vendor::ioptron::create_iguider_camera(0, path, v4l2, clock);
    }

    // Stops the frames and returns once the stream worker's read has met the stall. A frame read before the stall is
    // then done with: it cannot serve an exposure started next, nor restart the 10 s stall period after an advance().
    // Not for a case that holds the worker in the fake.
    void stall() {
        fake.stalled = true;
        const int reads = fake.stalled_reads.load();
        REQUIRE(alpacacore::test::wait_until([&] { return fake.stalled_reads.load() > reads; }));
    }
};

std::unique_ptr<alpacacore::CameraDriver> disconnected_camera(int device_number = 0) {
    // The production seam: construction opens nothing, so this is hardware-free.
    return alpacacore::vendor::ioptron::create_iguider_camera(device_number);
}

alpacacore::ImageArray expose(alpacacore::CameraDriver& camera, double seconds) {
    camera.start_exposure(seconds, true);
    REQUIRE(wait_until([&] { return camera.get_image_ready(); }));
    return camera.get_image_array();
}

}  // namespace

extern "C" void* __real__Znwm(std::size_t size);
// This wrapper covers the whole test binary. Only the armed iGuider test thread pauses.
extern "C" void* __wrap__Znwm(std::size_t size) {
    constexpr std::size_t frame_bytes = FakeIGuiderV4L2::kWidth * FakeIGuiderV4L2::kHeight * sizeof(std::int32_t);
    if (size == frame_bytes && pending_image_allocation != nullptr) {
        std::exchange(pending_image_allocation, nullptr)->block();
    }
    return __real__Znwm(size);
}

// ---- Required cases ----------------------------------------------------------

TEST_CASE("iOptron iGuider Camera Driver - Defaults", "[ioptron][iguider][camera][unit]") {
    auto driver = disconnected_camera(0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "iOptron iGuider");
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_pulse_guide() == false);
    CHECK(driver->get_can_set_ccd_temperature() == false);
    CHECK(driver->get_can_get_cooler_power() == false);
    CHECK(driver->get_can_fast_readout() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE("iOptron iGuider Camera Driver - Device metadata", "[ioptron][iguider][camera][unit]") {
    auto driver = disconnected_camera(3);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "iOptron iGuider guide camera");
    CHECK(driver->get_driver_info() == "AlpacaCore iOptron iGuider Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    CHECK(driver->get_unique_id() == "IOPTRON_IGUIDER_3");
    CHECK_FALSE(driver->get_device_firmware().has_value());
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

TEST_CASE("iOptron iGuider Camera Driver - Not connected throws", "[ioptron][iguider][camera][unit]") {
    auto driver = disconnected_camera();
    auto& c = *driver;
    const int nc = AlpacaError::NotConnected;

    require_alpaca_error([&] { (void)c.get_gain(); }, nc);
    require_alpaca_error([&] { (void)c.get_gain_min(); }, nc);
    require_alpaca_error([&] { c.set_gain(1); }, nc);
    require_alpaca_error([&] { (void)c.get_readout_mode(); }, nc);
    require_alpaca_error([&] { c.set_readout_mode(0); }, nc);
    require_alpaca_error([&] { c.start_exposure(1.0, true); }, nc);
    require_alpaca_error([&] { (void)c.get_image_array(); }, nc);
    require_alpaca_error([&] { (void)c.get_image_array_variant(); }, nc);
    require_alpaca_error([&] { (void)c.get_image_ready(); }, nc);
    require_alpaca_error([&] { (void)c.get_camera_state(); }, nc);
    require_alpaca_error([&] { (void)c.get_percent_completed(); }, nc);
    require_alpaca_error([&] { (void)c.get_percent_completed_checked(); }, nc);
    require_alpaca_error([&] { c.abort_exposure(); }, nc);
    require_alpaca_error([&] { (void)c.get_num_x(); }, nc);
    require_alpaca_error([&] { (void)c.get_camera_x_size(); }, nc);
    require_alpaca_error([&] { (void)c.get_exposure_max(); }, nc);
    require_alpaca_error([&] { (void)c.get_last_exposure_duration(); }, nc);
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, nc);
    require_alpaca_error([&] { (void)c.get_is_pulse_guiding(); }, nc);
    // Unsupported members answer NotConnected first, as the contract sweep expects.
    require_alpaca_error([&] { (void)c.get_ccd_temperature(); }, nc);
    require_alpaca_error([&] { c.set_cooler_on(true); }, nc);
    CHECK(c.get_device_state().empty());
}

TEST_CASE("iOptron iGuider Camera Driver - Unsupported actions", "[ioptron][iguider][camera][unit]") {
    auto driver = disconnected_camera();

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
}

TEST_CASE("iOptron iGuider Camera Driver - Exposure steps", "[ioptron][iguider][camera][unit]") {
    using alpacacore::vendor::ioptron::iguider_exposure_step;
    using alpacacore::vendor::ioptron::kIGuiderDurations;
    using alpacacore::vendor::ioptron::kIGuiderTicks;

    // The USB-sniffed pairs (INDI PR #2012): the last tick is a 3.5 s exposure.
    CHECK(kIGuiderTicks[iguider_exposure_step(3.5)] == 2500);
    CHECK(kIGuiderTicks[iguider_exposure_step(1.0)] == 78);
    CHECK(kIGuiderTicks[iguider_exposure_step(0.01)] == 1);
    // Nearest step, as the vendor driver rounds.
    CHECK(kIGuiderDurations[iguider_exposure_step(0.0)] == 0.01);
    CHECK(kIGuiderDurations[iguider_exposure_step(1.2)] == 1.0);
    CHECK(kIGuiderDurations[iguider_exposure_step(1.3)] == 1.5);
    CHECK(kIGuiderDurations[iguider_exposure_step(0.3)] == 0.2);
    CHECK(kIGuiderDurations[iguider_exposure_step(3.4)] == 3.5);
}

TEST_CASE("iOptron iGuider Camera Driver - a tick code that is no exposure step maps to the first step",
          "[ioptron][iguider][camera][unit]") {
    using alpacacore::vendor::ioptron::iguider_tick_step;
    CHECK(iguider_tick_step(2500) == 11);
    CHECK(iguider_tick_step(78) == 6);
    // A control the camera reports outside the table (a firmware default, say) is read as the shortest step.
    CHECK(iguider_tick_step(3) == 0);
    CHECK(iguider_tick_step(-1) == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - Value range validation", "[ioptron][iguider][camera][unit]") {
    auto driver = disconnected_camera();
    auto& c = *driver;
    const int iv = AlpacaError::InvalidValue;

    // InvalidValue precedes the connection check.
    require_alpaca_error([&] { c.start_exposure(-0.1, true); }, iv);
    require_alpaca_error([&] { c.start_exposure(std::numeric_limits<double>::quiet_NaN(), true); }, iv);
    require_alpaca_error([&] { c.start_exposure(3.51, true); }, iv);
    require_alpaca_error([&] { c.set_gain(-1); }, iv);
    require_alpaca_error([&] { c.set_gain(14); }, iv);
    require_alpaca_error([&] { c.set_bin_x(2); }, iv);
    require_alpaca_error([&] { c.set_bin_y(0); }, iv);
    require_alpaca_error([&] { c.set_readout_mode(1); }, iv);
    require_alpaca_error([&] { c.set_num_x(0); }, iv);
    require_alpaca_error([&] { c.set_start_y(-1); }, iv);

    // Connected: a window that leaves the sensor is refused at StartExposure.
    Rig rig;
    rig.camera->set_connected(true);
    rig.camera->set_start_x(1000);
    rig.camera->set_num_x(281);
    require_alpaca_error([&] { rig.camera->start_exposure(0.01, true); }, iv);
    rig.camera->set_num_x(280);
    rig.camera->set_start_y(900);
    rig.camera->set_num_y(61);
    require_alpaca_error([&] { rig.camera->start_exposure(0.01, true); }, iv);
    // StartX + NumX must not overflow past the check: INT_MAX + 1 wrapped
    // negative and passed, and the crop then read 2 GB past the frame.
    constexpr int kIntMax = std::numeric_limits<int>::max();
    rig.camera->set_start_y(0);
    rig.camera->set_num_y(960);
    rig.camera->set_start_x(kIntMax);
    rig.camera->set_num_x(1);
    require_alpaca_error([&] { rig.camera->start_exposure(0.01, true); }, iv);
    rig.camera->set_start_x(0);
    rig.camera->set_num_x(kIntMax);
    require_alpaca_error([&] { rig.camera->start_exposure(0.01, true); }, iv);
    rig.camera->set_num_x(1280);
    rig.camera->set_start_y(kIntMax);
    rig.camera->set_num_y(kIntMax);
    require_alpaca_error([&] { rig.camera->start_exposure(0.01, true); }, iv);
    CHECK(rig.camera->get_camera_state() == CameraState::Idle);
}

TEST_CASE("iOptron iGuider Camera Driver - IsPulseGuiding without a guide port is not implemented",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    alpacacore::test::check_is_pulse_guiding_without_port(*rig.camera);
}

TEST_CASE("iOptron iGuider Camera Driver - State machine", "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);

    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK(c.get_image_ready() == false);
    alpacacore::test::require_percent_completed_unavailable(c);  // Idle: InvalidOperation, not 0 (#1477)
    require_alpaca_error([&] { (void)c.get_last_exposure_duration(); }, AlpacaError::InvalidOperation);
    try {
        (void)c.get_image_array();
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidOperation);
        CHECK(e.is_asked_too_early());
    }

    // No frames: the exposure stays Exposing until it is aborted.
    rig.stall();
    c.start_exposure(0.01, true);
    CHECK(c.get_camera_state() == CameraState::Exposing);
    CHECK(c.get_image_ready() == false);
    c.abort_exposure();
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK(c.get_image_ready() == false);

    rig.fake.stalled = false;
    expose(c, 0.01);
    CHECK(c.get_camera_state() == CameraState::Idle);
    alpacacore::test::require_percent_completed_unavailable(c);  // Idle after a frame: not 100 (#1477)
    CHECK(c.get_last_exposure_duration() == 0.01);
}

// Issue #1477: ICameraV4 PercentCompleted raises InvalidOperation outside Exposing. The iGuider fake can hold an
// exposure open (stalled), so this is the one camera test that reads a real in-progress value.
TEST_CASE("iOptron iGuider Camera Driver - PercentCompleted only while Exposing", "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);

    SECTION("idle before the first exposure") { alpacacore::test::require_percent_completed_unavailable(c); }
    SECTION("idle after a completed exposure") {
        expose(c, 0.01);
        alpacacore::test::require_percent_completed_unavailable(c);
    }
    SECTION("idle after an aborted exposure") {
        rig.stall();
        c.start_exposure(0.01, true);
        c.abort_exposure();
        alpacacore::test::require_percent_completed_unavailable(c);
    }
    SECTION("while exposing") {
        rig.stall();
        c.start_exposure(0.01, true);
        alpacacore::test::require_percent_completed_available(c);
        c.abort_exposure();
    }
}

TEST_CASE("iOptron iGuider Camera Driver - exposure progress includes the readout margin",
          "[ioptron][iguider][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& camera = *rig.camera;
    camera.set_connected(true);
    rig.stall();

    camera.start_exposure(0.01, true);
    CHECK(camera.get_percent_completed() == 0.0);
    // The 10 ms exposure plus the 120 ms readout margin is 130 ms.
    clock.advance(65ms);
    ALPACA_REQUIRE_APPROX(camera.get_percent_completed(), 50.0);
    clock.advance(65ms);
    CHECK(camera.get_percent_completed() == 99.0);
    CHECK_FALSE(camera.get_image_ready());
}

TEST_CASE("iOptron iGuider Camera Driver - a latched link fault surfaces before the PercentCompleted rule",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));

    rig.stall();
    c.start_exposure(0.01, true);
    clock.advance(std::chrono::seconds(11));
    REQUIRE(wait_until([&] { return !c.get_link_fault().empty(); }));
    CHECK(c.get_camera_state() == CameraState::Error);
    // Error is not Exposing, but the fault is the answer: DriverException, not InvalidOperation.
    require_alpaca_error([&] { (void)c.get_percent_completed_checked(); }, AlpacaError::DriverException);
    CHECK_FALSE(alpacacore::test::device_state_percent_completed(c).has_value());
}

TEST_CASE("iOptron iGuider Camera Driver - Unsupported methods", "[ioptron][iguider][camera][unit]") {
    auto disconnected = disconnected_camera();
    // Disconnected, the connection check comes first (#1919); connected, the capability answer follows.
    require_alpaca_error([&] { disconnected->pulse_guide(0, 100); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { disconnected->stop_exposure(); }, AlpacaError::NotConnected);

    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    require_alpaca_error([&] { c.pulse_guide(0, 100); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { c.stop_exposure(); }, AlpacaError::MethodNotImplemented);
    const int pni = AlpacaError::PropertyNotImplemented;
    require_alpaca_error([&] { (void)c.get_ccd_temperature(); }, pni);
    require_alpaca_error([&] { (void)c.get_heat_sink_temperature(); }, pni);
    require_alpaca_error([&] { (void)c.get_cooler_on(); }, pni);
    require_alpaca_error([&] { c.set_cooler_on(true); }, pni);
    require_alpaca_error([&] { (void)c.get_cooler_power(); }, pni);
    require_alpaca_error([&] { c.set_set_ccd_temperature(-10.0); }, pni);
    require_alpaca_error([&] { (void)c.get_offset(); }, pni);
    require_alpaca_error([&] { (void)c.get_gains(); }, pni);
    require_alpaca_error([&] { (void)c.get_fast_readout(); }, pni);
    require_alpaca_error([&] { (void)c.get_sub_exposure_duration(); }, pni);
    require_alpaca_error([&] { c.set_sub_exposure_duration(1.0); }, pni);
    require_alpaca_error([&] { (void)c.get_bayer_offset_x(); }, pni);
    require_alpaca_error([&] { c.pulse_guide(1, 100); }, AlpacaError::MethodNotImplemented);
}

// ---- Connected behaviour over the fake ---------------------------------------

TEST_CASE("iOptron iGuider Camera Driver - Connect streams 1280x960 at the shortest exposure",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    const int handle = GENERATE(0, 7);
    CAPTURE(handle);
    rig.fake.device_handle = handle;
    auto& c = *rig.camera;
    c.set_connected(true);

    REQUIRE(c.get_connected());
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));
    CHECK(rig.fake.control_writes == 3);  // the worker keeps the gain and exposure already set by Connect
    CHECK(rig.fake.opens == 1);
    CHECK(rig.fake.streaming());
    CHECK(rig.fake.control(Control::AutoExposure) == 1);  // manual
    CHECK(rig.fake.control(Control::ExposureAbsolute) == 1);
    CHECK(rig.fake.control(Control::Gain) == 64);
    CHECK(c.get_camera_x_size() == 1280);
    CHECK(c.get_camera_y_size() == 960);
    CHECK(c.get_pixel_size_x() == 3.75);
    CHECK(c.get_max_adu() == 255);
    CHECK(c.get_sensor_type() == alpacacore::SensorType::Monochrome);
    CHECK(c.get_exposure_min() == 0.01);
    CHECK(c.get_exposure_max() == 3.5);
    CHECK(c.get_gain_min() == 0);
    CHECK(c.get_gain_max() == 13);

    // Exposures between connect and disconnect never stop the stream.
    expose(c, 0.01);
    expose(c, 0.05);
    CHECK(rig.fake.stream_starts == 1);
    CHECK(rig.fake.stream_stops == 0);

    c.set_connected(false);
    CHECK_FALSE(c.get_connected());
    CHECK(rig.fake.open_handles() == 0);
    CHECK_FALSE(rig.fake.streaming());
}

TEST_CASE("iOptron iGuider Camera Driver - Exposure rounds to a step and writes its tick",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);

    const auto image = expose(c, 1.2);
    CHECK(c.get_last_exposure_duration() == 1.0);
    CHECK(rig.fake.control(Control::ExposureAbsolute) == 78);
    CHECK(image.width == 1280);
    CHECK(image.height == 960);
    CHECK(image.rank == 2);
    REQUIRE(image.data.size() == 1280u * 960u);
    // The frame was taken at the new exposure, not one of the frames still in
    // flight at the old value when the write landed.
    CHECK(image.data[0] == FakeIGuiderV4L2::exposure_marker(78));
    CHECK(image.data[1] == FakeIGuiderV4L2::pixel_value(1, 0));
    CHECK(image.data[1280 * 2 + 5] == FakeIGuiderV4L2::pixel_value(5, 2));

    CHECK(expose(c, 3.5).data[0] == FakeIGuiderV4L2::exposure_marker(2500));
    CHECK(rig.fake.control(Control::ExposureAbsolute) == 2500);
    CHECK(c.get_last_exposure_duration() == 3.5);
    // And back down: the frames still at 3.5 s are not taken for the short one.
    CHECK(expose(c, 0.01).data[0] == FakeIGuiderV4L2::exposure_marker(1));
}

TEST_CASE("iOptron iGuider Camera Driver - Subframe crops the luma", "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    c.set_start_x(100);
    c.set_start_y(50);
    c.set_num_x(64);
    c.set_num_y(32);

    const auto image = expose(c, 0.01);
    CHECK(image.width == 64);
    CHECK(image.height == 32);
    REQUIRE(image.data.size() == 64u * 32u);
    CHECK(image.data.front() == FakeIGuiderV4L2::pixel_value(100, 50));
    CHECK(image.data.back() == FakeIGuiderV4L2::pixel_value(163, 81));

    // A one-pixel crop at both sensor limits contains the last physical pixel.
    c.set_num_x(1);
    c.set_num_y(1);
    c.set_start_x(1279);
    c.set_start_y(959);
    const auto corner = expose(c, 0.01);
    REQUIRE(corner.data.size() == 1);
    CHECK(corner.data.front() == FakeIGuiderV4L2::pixel_value(1279, 959));
}

TEST_CASE("iOptron iGuider Camera Driver - Gain maps onto the UVC gain", "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);

    c.set_gain(13);
    CHECK(c.get_gain() == 13);
    CHECK(wait_until([&] { return rig.fake.control(Control::Gain) == 480; }));
    c.set_gain(3);
    CHECK(wait_until([&] { return rig.fake.control(Control::Gain) == 160; }));
    c.set_gain(0);
    CHECK(c.get_gain() == 0);
    CHECK(wait_until([&] { return rig.fake.control(Control::Gain) == 64; }));
    c.set_gain(3);
    CHECK(wait_until([&] { return rig.fake.control(Control::Gain) == 160; }));
    // A reconnect starts again at gain 0 (no persisted setting).
    c.set_connected(false);
    c.set_connected(true);
    CHECK(c.get_gain() == 0);
    CHECK(rig.fake.control(Control::Gain) == 64);
}

// Issue #2259: a second StartExposure while one is in flight is InvalidOperation, as on every other camera (it used
// to supersede the first); the exposure in flight keeps running and serves its own frame. A geometry write is refused
// the same way. Falsified by: ioptron_iguider_camera_driver.cpp start_exposure without session_.reserve(), or the
// geometry setters without session_.ensure_settings_unlocked().
TEST_CASE("iOptron iGuider Camera Driver - A new exposure or a geometry write is refused while one is in flight",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);

    rig.stall();
    c.start_exposure(0.01, true);
    require_alpaca_error([&] { c.start_exposure(2.0, true); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { c.set_num_x(640); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { c.set_bin_x(1); }, AlpacaError::InvalidOperation);
    rig.fake.stalled = false;
    REQUIRE(wait_until([&] { return c.get_image_ready(); }));
    CHECK(c.get_last_exposure_duration() == 0.01);
    CHECK(rig.fake.control(Control::ExposureAbsolute) == 1);
    c.set_num_x(640);  // settings are writable again once the frame is in
}

TEST_CASE("iOptron iGuider Camera Driver - failed frame reads retry the stream and a good frame clears the fault",
          "[ioptron][iguider][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> refuse_frame{false};
    std::atomic<int> fault_reports{0};
    std::atomic<int> restart_reports{0};
    std::atomic<int> recovery_reports{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("iGuider stream fault:")) ++fault_reports;
                                           if (message == "Restarting the iGuider stream") ++restart_reports;
                                           if (message == "iGuider stream recovered") ++recovery_reports;
                                       });
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        if (refuse_frame.load()) {
            throw alpacacore::AlpacaException("iGuider frame read failed", AlpacaError::DriverException);
        }
    };
    auto& camera = *rig.camera;
    camera.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));

    const auto waits = clock.wait_count();
    refuse_frame.store(true);
    REQUIRE(clock.wait_for_wait_count(waits + 1, std::chrono::seconds(2)));
    CHECK(camera.get_link_fault() == "iGuider frame read failed");
    CHECK(camera.get_connected());
    CHECK(rig.fake.stream_starts == 1);

    clock.advance(std::chrono::seconds(1));
    REQUIRE(clock.wait_for_wait_count(waits + 2, std::chrono::seconds(2)));
    CHECK(rig.fake.stream_starts == 2);
    CHECK(camera.get_camera_state() == CameraState::Error);

    refuse_frame.store(false);
    clock.advance(std::chrono::seconds(1));
    REQUIRE(wait_until([&] { return camera.get_link_fault().empty(); }));
    CHECK(rig.fake.stream_starts == 3);
    CHECK(rig.fake.opens == 1);
    CHECK(camera.get_camera_state() == CameraState::Idle);
    CHECK(fault_reports == 1);
    CHECK(restart_reports == 1);
    CHECK(recovery_reports == 1);
}

TEST_CASE("iOptron iGuider Camera Driver - A stalled stream latches a link fault and recovers",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));
    c.set_gain(3);
    REQUIRE(wait_until([&] { return rig.fake.control_writes >= 4; }));
    CHECK(rig.fake.control(Control::Gain) == 160);
    const int writes_before_stall = rig.fake.control_writes.load();

    rig.stall();
    c.start_exposure(0.01, true);
    clock.advance(std::chrono::seconds(11));
    REQUIRE(wait_until([&] { return !c.get_link_fault().empty(); }));
    CHECK(c.get_link_fault() == "no frame for 10 s");
    CHECK(c.get_connected());  // a fault is not a disconnect (CONTEXT.md)
    CHECK(c.get_camera_state() == CameraState::Error);
    // The exposure has passed its deadline too: it fails instead of hanging.
    require_alpaca_error([&] { (void)c.get_image_ready(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.start_exposure(0.01, true); }, AlpacaError::DriverException);
    // The settings refuse while faulted too (decision 0009, rule 1).
    require_alpaca_error([&] { (void)c.get_gain(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.set_gain(1); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)c.get_num_x(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.set_start_x(0); }, AlpacaError::DriverException);
    // Static metadata keeps answering.
    CHECK(c.get_camera_x_size() == 1280);
    REQUIRE(wait_until([&] { return rig.fake.stream_starts >= 2; }));
    const int restarted_reads = rig.fake.stalled_reads.load();
    REQUIRE(wait_until([&] { return rig.fake.stalled_reads.load() > restarted_reads; }));
    CHECK(rig.fake.control_writes == writes_before_stall + 1);  // only the restart's default exposure write

    rig.fake.stalled = false;
    REQUIRE(wait_until([&] { return c.get_link_fault().empty(); }));
    CHECK(c.get_camera_state() == CameraState::Idle);
    expose(c, 0.01);
    CHECK(rig.fake.control_writes == writes_before_stall + 2);  // the first good frame permits restoring gain
    CHECK(rig.fake.control(Control::Gain) == 160);

    // A recovered stream must stop counting time from the old fault.
    clock.advance(alpacacore::util::kLinkStalenessBound + std::chrono::seconds(1));
    const int frames_after_advance = rig.fake.frames.load();
    REQUIRE(wait_until([&] { return rig.fake.frames >= frames_after_advance + 2 || !c.get_connected(); }));
    CHECK(c.get_connected());
    CHECK(c.get_link_fault().empty());
}

TEST_CASE("iOptron iGuider Camera Driver - a new connection clears an expired exposure",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch first_stream_frame;
    int reads = 0;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        if (++reads == 2) first_stream_frame.block();
    };
    auto& camera = *rig.camera;
    camera.set_connected(true);
    REQUIRE(first_stream_frame.wait_entered());
    camera.start_exposure(0.01, true);
    clock.advance(std::chrono::seconds(16));
    REQUIRE(camera.get_link_fault().empty());
    require_alpaca_error([&] { (void)camera.get_image_ready(); }, AlpacaError::DriverException);
    first_stream_frame.release();

    camera.set_connected(false);
    camera.set_connected(true);
    CHECK(camera.get_camera_state() == CameraState::Idle);
    CHECK_FALSE(camera.get_image_ready());
}

// ICameraV4: LastExposure* raise InvalidOperation until an image has been successfully acquired, and a failed
// exposure never publishes them or erases an earlier success (issue #1477).
TEST_CASE("iOptron iGuider Camera Driver - LastExposure values follow successful images only",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));
    const auto fail_exposure = [&](double seconds) {
        rig.stall();
        c.start_exposure(seconds, true);
        clock.advance(std::chrono::seconds(11));
        REQUIRE(wait_until([&] { return !c.get_link_fault().empty(); }));
        require_alpaca_error([&] { (void)c.get_image_ready(); }, AlpacaError::DriverException);
    };

    SECTION("a failed first exposure publishes nothing") {
        fail_exposure(0.01);
        alpacacore::test::require_last_exposure_unset(c);
    }
    SECTION("a later failure keeps the earlier success") {
        expose(c, 0.01);
        require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
        CHECK(c.get_last_exposure_duration() == 0.01);
        fail_exposure(0.02);
        CHECK(c.get_last_exposure_duration() == 0.01);
        require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
        rig.fake.stalled = false;
        REQUIRE(wait_until([&] { return c.get_link_fault().empty(); }));
        CHECK(c.get_last_exposure_duration() == 0.01);
        expose(c, 0.05);
        CHECK(c.get_last_exposure_duration() == 0.05);
        require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
    }
}

TEST_CASE("iOptron iGuider Camera Driver - LastExposure duration survives pending abort and resets by session",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& c = *rig.camera;
    c.set_connected(true);
    alpacacore::test::require_last_exposure_unset(c);
    rig.stall();
    c.start_exposure(1.2, true);
    alpacacore::test::require_last_exposure_unset(c);
    c.abort_exposure();
    alpacacore::test::require_last_exposure_unset(c);
    CHECK_FALSE(c.get_image_ready());

    rig.fake.stalled = false;
    const auto image_a = expose(c, 1.2);
    CHECK(image_a.data[0] == FakeIGuiderV4L2::exposure_marker(78));
    CHECK(c.get_last_exposure_duration() == 1.0);
    rig.stall();
    c.start_exposure(2.2, true);
    CHECK(c.get_last_exposure_duration() == 1.0);
    CHECK_FALSE(c.get_image_ready());
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { c.start_exposure(-1.0, true); }, AlpacaError::InvalidValue);
    CHECK(c.get_camera_state() == CameraState::Exposing);
    CHECK(c.get_last_exposure_duration() == 1.0);
    c.abort_exposure();
    CHECK(c.get_last_exposure_duration() == 1.0);
    CHECK_FALSE(c.get_image_ready());
    c.set_connected(true);  // not a new session
    CHECK(c.get_last_exposure_duration() == 1.0);

    // An aborted request must never publish its duration or its old-control frames; a second StartExposure while one
    // is in flight is refused, not a supersede (#2259).
    c.start_exposure(3.5, true);
    require_alpaca_error([&] { c.start_exposure(0.3, true); }, AlpacaError::InvalidOperation);
    c.abort_exposure();
    c.start_exposure(0.3, true);
    CHECK(c.get_last_exposure_duration() == 1.0);
    rig.fake.stalled = false;
    REQUIRE(wait_until([&] { return c.get_image_ready(); }));
    CHECK(c.get_image_array().data[0] == FakeIGuiderV4L2::exposure_marker(20));
    CHECK(c.get_last_exposure_duration() == 0.2);
    CHECK(rig.fake.stream_starts == 1);
    CHECK(rig.fake.stream_stops == 0);

    c.set_connected(false);
    require_alpaca_error([&] { (void)c.get_last_exposure_duration(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::NotConnected);
    c.set_connected(true);
    alpacacore::test::require_last_exposure_unset(c);
}

TEST_CASE("iOptron iGuider Camera Driver - LastExposure start refuses an unverified streaming timestamp",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    alpacacore::test::require_last_exposure_unset(c);
    expose(c, 0.01);
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
    rig.stall();
    c.start_exposure(0.02, true);
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
    c.abort_exposure();
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
    c.set_connected(false);
    require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::NotConnected);
}

TEST_CASE("iOptron iGuider Camera Driver - A late selected frame cannot publish without watchdog polling",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    std::mutex mutex;
    std::condition_variable cv;
    bool held = false;
    bool released = false;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t ticks) {
        if (ticks != 78) return;  // first frame at the new duration: after the three old-control frames
        std::unique_lock<std::mutex> lock(mutex);
        held = true;
        cv.notify_all();
        // Bounded even if a test assertion fails before releasing the frame.
        cv.wait_for(lock, std::chrono::seconds(3), [&] { return released; });
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    bool prior_success = false;
    bool write_setting = false;
    bool check_deadline = false;
    SECTION("a first exposure cannot become successful after its deadline") {}
    SECTION("a late second exposure preserves the earlier successful duration") {
        expose(c, 0.01);
        prior_success = true;
    }
    SECTION("a setting write after the deadline does not wait for the pending frame") { write_setting = true; }
    SECTION("the deadline includes settle frames, the exposure, and their readout margins") { check_deadline = true; }

    c.start_exposure(1.2, true);
    {
        std::unique_lock<std::mutex> lock(mutex);
        REQUIRE(cv.wait_for(lock, std::chrono::seconds(2), [&] { return held; }));
    }
    rig.fake.stalled = true;  // the next read proves on_frame() has finished
    const int reads = rig.fake.stalled_reads.load();
    if (check_deadline) {
        // The 1 s exposure and 120 ms readout take 1.12 s per frame.
        // Four settle frames, the requested frame, and the 10 s grace give 15.6 s.
        clock.advance(std::chrono::milliseconds(15599));
        CHECK_FALSE(c.get_image_ready());
        CHECK(c.get_camera_state() == CameraState::Exposing);
        clock.advance(std::chrono::milliseconds(2));
    } else {
        clock.advance(std::chrono::seconds(60));
    }
    if (write_setting) {
        CHECK_NOTHROW(c.set_bin_x(1));
    }
    // No driver getter between expiry and releasing the selected frame.
    {
        std::lock_guard<std::mutex> lock(mutex);
        released = true;
    }
    cv.notify_all();
    REQUIRE(wait_until([&] { return rig.fake.stalled_reads.load() > reads; }));
    if (prior_success) {
        CHECK(c.get_last_exposure_duration() == 0.01);
        require_alpaca_error([&] { (void)c.get_last_exposure_start_time(); }, AlpacaError::PropertyNotImplemented);
    } else {
        alpacacore::test::require_last_exposure_unset(c);
    }
    require_alpaca_error([&] { (void)c.get_image_ready(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::DriverException);
}

TEST_CASE("iOptron iGuider Camera Driver - the fourth frame after a control change is usable",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch next_frame;
    int frames_at_requested_ticks = 0;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t ticks) {
        if (ticks == 78 && ++frames_at_requested_ticks == 2) next_frame.block();
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    c.start_exposure(1.2, true);

    // Three frames still carry the old ticks. Hold the second frame with
    // the new ticks so only the fourth frame after the write can publish.
    REQUIRE(next_frame.wait_entered());
    CHECK(c.get_image_ready());
    next_frame.release();
}

TEST_CASE("iOptron iGuider Camera Driver - unchanged controls still require the full frame time",
          "[ioptron][iguider][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch first_sample;
    alpacacore::test::Latch second_sample;
    alpacacore::test::Latch after_second_sample;
    int reads = 0;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        ++reads;
        if (reads == 5) first_sample.block();
        if (reads == 6) second_sample.block();
        if (reads == 7) after_second_sample.block();
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(first_sample.wait_entered());
    clock.advance(1ms);  // the current controls were settled before the request
    c.start_exposure(0.01, true);

    clock.advance(129ms);
    first_sample.release();
    REQUIRE(second_sample.wait_entered());
    CHECK_FALSE(c.get_image_ready());

    clock.advance(2ms);  // 10 ms exposure plus 120 ms readout has passed
    second_sample.release();
    REQUIRE(after_second_sample.wait_entered());
    CHECK(c.get_image_ready());
    after_second_sample.release();
}

TEST_CASE("iOptron iGuider Camera Driver - the connect frame counts toward initial settling",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch first_stream_frame;
    alpacacore::test::Latch fifth_frame;
    int reads = 0;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        ++reads;
        if (reads == 2) first_stream_frame.block();  // Connect has already read one frame
        if (reads == 5) fifth_frame.block();
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(first_stream_frame.wait_entered());
    c.start_exposure(0.01, true);
    first_stream_frame.release();

    REQUIRE(fifth_frame.wait_entered());
    CHECK(c.get_image_ready());
    fifth_frame.release();
}

TEST_CASE("iOptron iGuider Camera Driver - applying gain restarts frame settling", "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch first_stream_frame;
    alpacacore::test::Latch fourth_frame_at_new_gain;
    int reads = 0;
    int frames_at_new_gain = 0;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        if (++reads == 2) first_stream_frame.block();
        if (rig.fake.control(Control::Gain) == 160 && ++frames_at_new_gain == 4) fourth_frame_at_new_gain.block();
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(first_stream_frame.wait_entered());
    c.set_gain(3);
    c.start_exposure(0.01, true);
    first_stream_frame.release();

    REQUIRE(fourth_frame_at_new_gain.wait_entered());
    CHECK_FALSE(c.get_image_ready());
    fourth_frame_at_new_gain.release();
    REQUIRE(wait_until([&] { return c.get_image_ready(); }));
}

TEST_CASE("iOptron iGuider Camera Driver - a replaced exposure rejects an in-flight image conversion",
          "[ioptron][iguider][camera][unit]") {
    const bool expired = GENERATE(false, true);
    CAPTURE(expired);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch converting_old_image;
    alpacacore::test::Latch next_frame;
    bool arm_allocation = true;
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t ticks) {
        if (!arm_allocation) {
            next_frame.block();
        } else if (ticks == 78) {
            // The frame conversion allocates its output between on_frame's two frame_serves_request_locked() checks.
            arm_allocation = false;
            pending_image_allocation = &converting_old_image;
        }
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    c.start_exposure(1.2, true);
    REQUIRE(converting_old_image.wait_entered());

    if (expired) {
        clock.advance(std::chrono::seconds(16));
        REQUIRE(c.get_camera_state() == CameraState::Idle);
    } else {
        c.abort_exposure();
    }
    c.start_exposure(2.2, true);
    converting_old_image.release();

    REQUIRE(next_frame.wait_entered());
    CHECK_FALSE(c.get_image_ready());
    CHECK(c.get_camera_state() == CameraState::Exposing);
    next_frame.release();
}

TEST_CASE("iOptron iGuider Camera Driver - An unplugged camera is a lost link", "[ioptron][iguider][camera][unit]") {
    Rig rig;
    rig.fake.close_delay = std::chrono::milliseconds(200);  // hold the publish-then-close window open (#1487)
    auto& c = *rig.camera;
    c.set_connected(true);

    rig.fake.unplugged = true;
    // ENODEV on the fd is a loss at once, not a fault (decision 0009, point 2a).
    REQUIRE(wait_until([&] { return !c.get_connected(); }));
    CHECK(c.get_link_fault().find("No such device") != std::string::npos);  // kept until Connect or Disconnect
    // The loss is published before the worker closes the fd (state before close), so wait for it (#1487).
    CHECK(wait_until([&] { return rig.fake.open_handles() == 0; }));  // the transport is closed
    CHECK(c.get_device_state().empty());
    require_alpaca_error([&] { (void)c.get_camera_state(); }, AlpacaError::NotConnected);
    alpacacore::test::check_camera_static_reads_not_connected(c);
    require_alpaca_error([&] { c.start_exposure(0.01, true); }, AlpacaError::NotConnected);

    SECTION("a Connect after the replug relinks") {
        rig.fake.unplugged = false;
        c.set_connected(true);
        CHECK(c.get_connected());
        CHECK(c.get_link_fault().empty());
        CHECK(rig.fake.opens == 2);
        expose(c, 0.01);
    }
    SECTION("a Connect while still unplugged fails and stays down") {
        require_alpaca_error([&] { c.set_connected(true); }, AlpacaError::DriverException);
        CHECK_FALSE(c.get_connected());
        CHECK(rig.fake.open_handles() == 0);
    }
    SECTION("a Disconnect clears the fault text") {
        c.set_connected(false);
        CHECK_FALSE(c.get_connected());
        CHECK(c.get_link_fault().empty());
    }
}

TEST_CASE("iOptron iGuider Camera Driver - A fault standing past the staleness bound is a lost link",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    rig.fake.close_delay = std::chrono::milliseconds(200);  // hold the publish-then-close window open (#1487)
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));

    rig.stall();
    clock.advance(std::chrono::seconds(11));
    REQUIRE(wait_until([&] { return !c.get_link_fault().empty(); }));
    CHECK(c.get_connected());  // younger than the bound: a fault, not a loss

    clock.advance(alpacacore::util::kLinkStalenessBound);
    REQUIRE(wait_until([&] { return !c.get_connected(); }));
    CHECK(c.get_link_fault().find("no frame") != std::string::npos);
    CHECK(wait_until([&] { return rig.fake.open_handles() == 0; }));  // closed after the loss is published (#1487)
    CHECK(c.get_device_state().empty());
}

TEST_CASE("iOptron iGuider Camera Driver - Disconnect clears a read fault reported during teardown",
          "[ioptron][iguider][camera][unit]") {
    const bool already_faulted = GENERATE(false, true);
    CAPTURE(already_faulted);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::Latch held_read;
    std::atomic<bool> fail_next_frame{false};
    Rig rig("", clock);
    rig.fake.before_frame_return = [&](std::int32_t) {
        if (fail_next_frame.exchange(false)) {
            held_read.block();
            throw std::runtime_error("frame failed during teardown");
        }
    };
    auto& c = *rig.camera;
    c.set_connected(true);
    if (already_faulted) {
        REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));
        rig.stall();
        clock.advance(std::chrono::seconds(11));
        REQUIRE(wait_until([&] { return !c.get_link_fault().empty(); }));
        REQUIRE(c.get_connected());
    }
    fail_next_frame = true;
    rig.fake.stalled = false;
    REQUIRE(held_read.wait_entered());

    int disconnect_error = 0;
    std::jthread disconnect(
        [&] { disconnect_error = alpacacore::test::worker_code_of([&] { c.set_connected(false); }); });
    REQUIRE(wait_until([&] { return !c.get_connected(); }));
    CHECK(c.get_link_fault().empty());
    held_read.release();
    disconnect.join();

    CHECK(disconnect_error == 0);
    CHECK(c.get_link_fault().empty());
    CHECK(rig.fake.open_handles() == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - a held Connect honors either Disconnect entry point",
          "[ioptron][iguider][camera][unit]") {
    const bool synchronous_disconnect = GENERATE(false, true);
    const bool started_connected = GENERATE(false, true);
    CAPTURE(synchronous_disconnect, started_connected);
    alpacacore::test::Latch held_connect;
    std::atomic<int> disconnects_recorded_while_offline{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") {
                                               held_connect.block();
                                           }
                                           if (message ==
                                               "record_disconnect_if_connect_in_flight: recording, "
                                               "connected_now=false") {
                                               ++disconnects_recorded_while_offline;
                                           }
                                       });
    Rig rig;
    auto& c = *rig.camera;
    if (started_connected) c.set_connected(true);
    REQUIRE(c.get_connected() == started_connected);

    c.connect();
    REQUIRE(held_connect.wait_entered());
    if (synchronous_disconnect) {
        c.set_connected(false);
        CHECK_FALSE(c.get_connected());
    } else {
        c.disconnect();
    }
    held_connect.release();

    REQUIRE(wait_until([&] { return !c.get_connecting(); }));
    CHECK_FALSE(c.get_connected());
    CHECK(rig.fake.opens == (started_connected ? 1 : 0));
    CHECK(rig.fake.open_handles() == 0);
    CHECK(disconnects_recorded_while_offline == (synchronous_disconnect && !started_connected ? 1 : 0));
}

TEST_CASE("iOptron iGuider Camera Driver - A failed connect closes the camera", "[ioptron][iguider][camera][unit]") {
    SECTION("no iGuider attached") {
        Rig rig;
        rig.fake.devices.clear();
        try {
            rig.camera->set_connected(true);
            FAIL("Expected AlpacaException");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == AlpacaError::DriverException);
            CHECK(std::string(e.what()).find("0130:1466") != std::string::npos);
        }
        CHECK(rig.fake.opens == 0);
    }
    SECTION("the stream does not start") {
        Rig rig;
        rig.fake.throw_from.insert("start_stream");
        require_alpaca_error([&] { rig.camera->set_connected(true); }, AlpacaError::DriverException);
        CHECK(rig.fake.opens == 1);
        CHECK(rig.fake.open_handles() == 0);
        CHECK_FALSE(rig.camera->get_connected());
        // A later connect is not left holding a stale open.
        rig.fake.throw_from.clear();
        rig.camera->set_connected(true);
        CHECK(rig.camera->get_connected());
    }
    SECTION("no first frame") {
        alpacacore::test::FakeTaskClock clock;  // frozen: the read count ends the wait at once
        Rig rig("", clock);
        rig.fake.drop_frames = 16;  // a good frame would arrive after the three-second read budget
        require_alpaca_error([&] { rig.camera->set_connected(true); }, AlpacaError::DriverException);
        CHECK(rig.fake.drop_frames == 1);  // fifteen 200 ms read slices cover the deadline
        CHECK(rig.fake.open_handles() == 0);
        CHECK_FALSE(rig.camera->get_connected());
    }
    SECTION("an explicit path that is not there") {
        Rig rig("/dev/video9");
        require_alpaca_error([&] { rig.camera->set_connected(true); }, AlpacaError::DriverException);
        CHECK(rig.fake.open_handles() == 0);
    }
    SECTION("an explicit path that another UVC camera now holds") {
        // A replug can move another camera onto a pinned node (decision 0009
        // point 6): the card name is checked at open, not at the first frame.
        Rig rig("/dev/video0");
        rig.fake.devices[0].card = "Integrated Webcam: Integrated W";
        try {
            rig.camera->set_connected(true);
            FAIL("Expected AlpacaException");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == AlpacaError::DriverException);
            CHECK(std::string(e.what()).find("not an iOptron iGuider") != std::string::npos);
        }
        CHECK(rig.fake.open_handles() == 0);
        CHECK(rig.fake.stream_starts == 0);
    }
}

TEST_CASE("iOptron iGuider Camera Driver - Dropped frames do not cut the first-frame wait short",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    // More drops than the 3 s budget holds 200 ms reads: the wait is bounded
    // by the clock, not by a count of reads, so the frame after them still
    // connects. Each drop takes one 5 ms frame interval of real time (#2431).
    rig.fake.drop_frames = 40;
    rig.camera->set_connected(true);
    CHECK(rig.camera->get_connected());
    CHECK(rig.fake.drop_frames == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - An explicit path skips the scan", "[ioptron][iguider][camera][unit]") {
    Rig rig("/dev/video0");
    rig.fake.throw_from.insert("enumerate");  // a scan would fail the connect
    rig.camera->set_connected(true);
    CHECK(rig.camera->get_connected());
}

TEST_CASE("iOptron iGuider Camera Driver - two cameras found connect to the first and a non-Alpaca failure closes it",
          "[ioptron][iguider][camera][unit]") {
    SECTION("discovery reports a choice only when it finds more than one camera") {
        Rig rig;
        const bool found_two = GENERATE(false, true);
        if (found_two) {
            rig.fake.devices.push_back({"/dev/video2", "iOptron iGuider External: iOptr", "usb-0000:01:02.0-2"});
        }
        std::vector<std::string> reports;
        {
            // Discovery logs the choice on the Connect thread before the stream worker starts.
            alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                               [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                   if (message.find("iGuiders found;") != std::string_view::npos) {
                                                       reports.emplace_back(message);
                                                   }
                                               });
            rig.camera->set_connected(true);
        }
        if (found_two) {
            REQUIRE(reports.size() == 1);
            CHECK(reports.front() == "2 iGuiders found; using /dev/video0. Set a device path to choose another.");
        } else {
            CHECK(reports.empty());
        }
        CHECK(rig.camera->get_connected());
        CHECK(rig.camera->get_image_array_variant() == "Int32");
        rig.camera->set_connected(false);
    }
    SECTION("a non-Alpaca throw during the first frame is a DriverException and the handle is closed") {
        Rig rig;
        rig.fake.before_frame_return = [](std::int32_t) { throw std::runtime_error("decoder fell over"); };
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { rig.camera->set_connected(true); }, &message) ==
              static_cast<int>(AlpacaError::DriverException));
        CHECK(message == "iGuider connect failed: decoder fell over");
        CHECK_FALSE(rig.camera->get_connected());
        CHECK(rig.fake.open_handles() == 0);
    }
    SECTION("a close that fails after a failed connect is logged, not thrown") {
        Rig rig;
        rig.fake.throw_from = {"close"};
        const int handle = rig.fake.open(rig.fake.devices.front().path);
        CHECK_THROWS_WITH(rig.fake.close(handle), Catch::Matchers::ContainsSubstring("close failed (scripted)"));
        CHECK(rig.fake.open_handles() == 0);
        CHECK_NOTHROW(rig.fake.close(handle));  // an unknown handle is still ignored

        rig.fake.throw_from.insert("start_stream");
        std::string warning;
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.starts_with("Closing the iGuider failed:"))
                                                   warning = message;
                                           });
        CHECK(alpacacore::test::alpaca_error_message([&] { rig.camera->set_connected(true); },
                                                     AlpacaError::DriverException) ==
              "iGuider start_stream failed (scripted)");
        CHECK(warning == "Closing the iGuider failed: iGuider close failed (scripted)");
        CHECK_FALSE(rig.camera->get_connected());
        CHECK(rig.fake.open_handles() == 0);
    }
}

TEST_CASE("iOptron iGuider closes the streaming handle when its worker cannot start and accepts a retry",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    bool refuse = true;
    alpacacore::vendor::ioptron::seams_for_testing(*rig.camera).stream_spawn.set([&](std::function<void()> body) {
        if (std::exchange(refuse, false))
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        return std::thread(std::move(body));
    });
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { rig.camera->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message.find("iGuider stream: could not start a background thread") != std::string::npos);
    CHECK_FALSE(rig.camera->get_connected());
    CHECK(rig.fake.open_handles() == 0);

    rig.camera->set_connected(true);
    CHECK(rig.camera->get_connected());
    CHECK(rig.fake.open_handles() == 1);
    rig.camera->set_connected(false);
    CHECK(rig.fake.open_handles() == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - connected sensor readout and subframe members",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    CHECK(c.get_last_connect_error().empty());
    CHECK(c.get_pixel_size_y() == 3.75);
    // One fixed number is wrong at every other gain (#3911).
    require_alpaca_error([&] { (void)c.get_electrons_per_adu(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)c.get_full_well_capacity(); }, AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(c.get_has_shutter());
    CHECK(c.get_sensor_name().empty());  // unknown part: ASCOM asks for an empty string
    require_alpaca_error([&] { (void)c.get_bayer_offset_y(); }, AlpacaError::NotImplemented);
    CHECK(c.get_bin_x() == 1);
    CHECK(c.get_bin_y() == 1);
    CHECK(c.get_max_bin_x() == 1);
    CHECK(c.get_max_bin_y() == 1);
    CHECK(c.get_num_x() == 1280);
    CHECK(c.get_num_y() == 960);
    CHECK(c.get_start_x() == 0);
    CHECK(c.get_start_y() == 0);
    CHECK(c.get_readout_mode() == 0);
    REQUIRE_NOTHROW(c.set_readout_mode(0));
    CHECK(c.get_readout_modes() == std::vector<std::string>{"Normal"});
    require_alpaca_error([&] { c.set_fast_readout(true); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { c.set_offset(1); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.get_offset_max(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.get_offset_min(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.get_offsets(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.get_set_ccd_temperature(); }, AlpacaError::NotImplemented);
    CHECK(c.get_exposure_resolution() == 0.01);
    c.set_connected(false);
}

TEST_CASE("iOptron iGuider Camera Driver - an exposure whose body cannot start leaves the camera idle and usable",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    bool refuse = true;
    alpacacore::vendor::ioptron::seams_for_testing(c).exposure_spawn.set([&](std::function<void()> body) {
        if (std::exchange(refuse, false))
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        return std::thread(std::move(body));
    });
    // session_.start() throws out of start_exposure with no race: the refusal drops the frame handoff and rethrows.
    CHECK(alpacacore::test::error_code_of([&] { c.start_exposure(0.01, true); }) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK_FALSE(c.get_image_ready());

    expose(c, 0.01);  // the retry spawns normally
}

// Decision 0020 rule 9: an AbortExposure that comes while a StartExposure still waits for the previous exposure's body
// ends that start too: no frame follows. The first body is held, so the second start waits with its reservation taken.
// Falsified by: ioptron_iguider_camera_driver.cpp abort_exposure delete the record_abort() line (the abort returns and
// the second exposure runs on: CameraState reads Exposing).
TEST_CASE("iOptron iGuider Camera Driver - an AbortExposure during a waiting StartExposure ends that exposure",
          "[ioptron][iguider][camera][unit]") {
    alpacacore::test::Latch first_body;
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    const alpacacore::test::ReleaseLatchOnExit release{first_body};
    auto& c = *rig.camera;
    c.set_connected(true);
    alpacacore::vendor::ioptron::seams_for_testing(c).exposure_spawn.set(
        [&, held = false](std::function<void()> body) mutable {
            if (std::exchange(held, true)) return std::thread(std::move(body));
            return alpacacore::test::spawn_held_by(first_body)(std::move(body));
        });
    c.start_exposure(0.01, true);
    REQUIRE(first_body.wait_entered());
    auto first_abort = std::async(std::launch::async, [&] { c.abort_exposure(); });  // it joins the held body
    REQUIRE(wait_until([&] { return c.get_camera_state() == CameraState::Idle; }));
    const auto waits = clock.wait_count();
    auto second = std::async(std::launch::async, [&] { c.start_exposure(0.01, true); });
    REQUIRE(clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));  // it waits for the first body to return
    c.abort_exposure();
    first_body.release();
    REQUIRE_NOTHROW(first_abort.get());
    REQUIRE_NOTHROW(second.get());
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK_FALSE(c.get_image_ready());
}

TEST_CASE("iOptron iGuider Camera Driver - a throw from the destructor's disconnect is logged and the camera closed",
          "[ioptron][iguider][camera][unit]") {
    FakeIGuiderV4L2 fake;
    alpacacore::test::LockedIGuiderV4L2 v4l2{fake};
    auto camera = alpacacore::vendor::ioptron::create_iguider_camera(0, "", v4l2);
    camera->set_connected(true);
    std::vector<std::string> warnings;
    bool thrown = false;
    {
        // stop_and_close() has closed the camera when it logs; a throw there leaves the destructor's catch.
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                           [&](alpacacore::logging::LogLevel level, std::string_view message) {
                                               if (message == "Disconnected" && !thrown) {
                                                   thrown = true;
                                                   throw std::runtime_error("boom");
                                               }
                                               if (level == alpacacore::logging::LogLevel::Warn) {
                                                   warnings.emplace_back(message);
                                               }
                                           });
        CHECK_NOTHROW(camera.reset());
    }
    CHECK(thrown);
    CHECK(std::find(warnings.begin(), warnings.end(), "Error during destruction: boom") != warnings.end());
    CHECK(fake.open_handles() == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - destroying an unused camera reports no disconnect",
          "[ioptron][iguider][camera][unit]") {
    int disconnects = 0;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "Disconnected") ++disconnects;
                                       });
    disconnected_camera().reset();
    CHECK(disconnects == 0);
}

TEST_CASE("iOptron iGuider Camera Driver - an unplug during an exposure ends it with the lost link",
          "[ioptron][iguider][camera][unit]") {
    Rig rig;
    auto& c = *rig.camera;
    c.set_connected(true);
    c.start_exposure(3.5, true);  // waits out its settle frames: still pending when the camera goes
    rig.fake.unplugged = true;
    REQUIRE(wait_until([&] { return !c.get_connected(); }));
    require_alpaca_error([&] { (void)c.get_image_ready(); }, AlpacaError::NotConnected);
    CHECK(c.get_link_fault().find("No such device") != std::string::npos);
}

// Decision 0009 rule 3 (#3251): the stamp is set at the loss, a second failure while lost does not move it, and
// the next Connect clears it.
// Falsified by: ioptron_iguider_camera_driver.cpp lose_link() delete the link_lost_at_.note(clock_.now()) call (no
// stamp at the loss); the (void)link_lost_at_.consume() call in set_connected() (the stamp survives the Connect).
TEST_CASE(
    "iOptron iGuider Camera Driver - a lost link is stamped once on the task clock and the next Connect clears it",
    "[ioptron][iguider][camera][unit][link-lost]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    const auto one = std::chrono::seconds(1);
    alpacacore::test::FakeTaskClock clock;
    Rig rig("", clock);
    auto& c = *rig.camera;
    c.set_connected(true);
    REQUIRE(rig.fake.wait_for_frames(3, std::chrono::seconds(2)));
    CHECK_FALSE(ioptron::consume_iguider_link_lost_at_for_testing(c).has_value());  // a live link has no stamp

    clock.advance(one);
    const auto lost_at = clock.now();
    rig.fake.unplugged = true;
    REQUIRE(wait_until([&] { return !c.get_connected(); }));  // the stamp is set before Connected reads false
    clock.advance(10 * one);
    require_alpaca_error([&] { c.start_exposure(0.01, true); }, AlpacaError::NotConnected);  // fails again, lost
    CHECK(ioptron::consume_iguider_link_lost_at_for_testing(c) == lost_at);

    rig.fake.unplugged = false;
    c.set_connected(true);
    REQUIRE(c.get_connected());
    clock.advance(one);
    rig.fake.unplugged = true;
    REQUIRE(wait_until([&] { return !c.get_connected(); }));
    rig.fake.unplugged = false;
    c.set_connected(true);  // the stamp of the second loss is still held: this Connect consumes it
    REQUIRE(c.get_connected());
    CHECK_FALSE(ioptron::consume_iguider_link_lost_at_for_testing(c).has_value());
}

#ifdef ALPACACORE_ENABLE_ZWO
TEST_CASE("iOptron iGuider Camera Driver - the test seams refuse another vendor's driver",
          "[ioptron][camera][unit][test-seams]") {
    auto other = alpacacore::vendor::zwo::create_zwo_camera_by_index(0, 0);
    CHECK_THROWS_AS(alpacacore::vendor::ioptron::seams_for_testing(*other), std::bad_cast);
}
#endif
