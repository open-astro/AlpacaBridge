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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/camera_frame_request.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "../src/catalog/builtin_descriptors.h"
#include "camera_disconnected_reads.h"
#include "camera_percent_cooler_checks.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_svbony_sdk.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"
#include "locked_svbony_sdk.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("SVBONY Camera Driver - Defaults", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // Name is "SVBONY Camera" when no camera is plugged in, or the SDK FriendlyName when detected
    CHECK(driver->get_name().find("SVBONY") != std::string::npos);
}

TEST_CASE("SVBONY Camera Driver - Device metadata", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(3, 1);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "SVBONY Camera Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore SVBONY Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    CHECK(driver->get_unique_id() == "SVBONY_3");
}

TEST_CASE("SVBONY Camera Driver - Not connected throws", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    require_alpaca_error([&]() { driver->stop_exposure(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SVBONY Camera Driver - Disconnected state", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE("SVBONY Camera Driver - Unsupported actions", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { (void)driver->action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)driver->command_blind("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("SVBONY Camera Driver - Sub-exposure not supported", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SVBONY Camera Driver - ASCOM Error Codes", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    require_alpaca_error([&]() { driver->start_exposure(-1.0, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->start_exposure(std::numeric_limits<double>::quiet_NaN(), true); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->start_exposure(std::numeric_limits<double>::infinity(), true); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->start_exposure(1e30, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_gain(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_gain(100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->stop_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->abort_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_array(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("SVBONY Camera Driver - State Machine Contracts", "[svbony][camera][unit]") {
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == false);
}

// --- SDK seam: driver over FakeSVBSDK / LockedSVBSDK --------------------------

TEST_CASE("SVBONY Camera Driver - connects over an injected SDK", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);

    // The version comes from the injected SDK, not the singleton.
    REQUIRE(driver->get_device_sdk_version().value_or("") == "fake-svbony-sdk");
    CHECK_FALSE(driver->get_device_firmware().has_value());

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.open_count() == 1);
    // Connected, StopExposure answers MethodNotImplemented (disconnected: NotConnected).
    require_alpaca_error([&] { driver->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(driver->get_device_firmware().value_or("") == "fake-firmware");
    CHECK(driver->get_camera_x_size() == 16);
    CHECK(driver->get_camera_y_size() == 8);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.open_count() == 0);
    CHECK(fake.call_count("close_camera") == 1);
}

TEST_CASE("SVBONY Camera Driver - failed connect closes the opened camera", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    fake.fail_next("get_serial_number");
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_camera") == 1);
    CHECK(fake.call_count("close_camera") == 1);
    CHECK(fake.open_count() == 0);
}

// Decision 0016 rule 3: identity and capabilities are published at the end of connect, so a connect that fails
// after the open publishes none of what it read. The fake's FrameSpeedMode control is what CanFastReadout reports.
// Falsified by: svbony_camera_driver.cpp set_connected(true) loading control_caps_ before the post-open
// get_serial_number (CanFastReadout then reads true after the failed connect).
TEST_CASE("SVBONY Camera Driver - a failed connect publishes no capabilities and allows a reconnect",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);
    const bool fast_readout_before = driver->get_can_fast_readout();
    const std::string name_before = driver->get_name();

    fake.fail_next("get_serial_number");
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_can_fast_readout() == fast_readout_before);
    CHECK(driver->get_name() == name_before);
    CHECK(fake.open_count() == 0);

    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_can_fast_readout());
    CHECK(fake.open_count() == 1);
    driver->set_connected(false);
    CHECK(fake.open_count() == 0);
}

// Decision 0016 rules 1 and 4: Name and the other identity getters need no device access, so a connect that holds
// the SDK open must not park them, and the disconnected name refresh must not reach the SDK behind the open (the
// real wrapper serialises enumerate_cameras and open_camera on one mutex). The open is held on a latch; the getters
// run on the test thread and must all return while the fake still holds the open (no wall-clock budget, #3056).
// Falsified by: svbony_camera_driver.cpp set_connected(true) holding mutex_ across open_camera() (get_name() then
// waits until hold_until gives up after 5 s, so the open has returned and the held-open check fails), or
// refresh_cached_camera_info_if_needed() without its transition-in-flight early return (enumerate_cameras then runs
// behind the held open).
TEST_CASE("SVBONY Camera Driver - Name and identity getters answer while a connect holds the SDK open",
          "[svbony][camera][unit][getter-stall]") {
    using namespace alpacacore::test;
    FakeSVBSDK sdk;
    std::atomic<bool> open_entered{false};
    std::atomic<bool> release_open{false};
    std::atomic<bool> open_returned{false};
    std::atomic<int> enumerations_during_open{0};
    sdk.before_call = [&](const std::string& call) {
        if (call == "enumerate_cameras" && open_entered.load() && !release_open.load()) {
            ++enumerations_during_open;
        }
        if (call != "open_camera") return;
        open_entered = true;
        hold_until(release_open);
        open_returned = true;
    };
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);

    std::thread connector([&] { camera->set_connected(true); });
    ReleaseAndJoin release{release_open, connector};
    REQUIRE(wait_for_flag(open_entered));

    (void)camera->get_name();
    alpacacore::test::check_camera_static_reads_not_connected(*camera);
    (void)camera->get_can_pulse_guide();
    (void)camera->get_can_get_cooler_power();
    CHECK_FALSE(camera->get_connected());
    CHECK(enumerations_during_open.load() == 0);
    CHECK_FALSE(open_returned.load());  // every getter above returned while the fake still held the open

    release_open = true;
    connector.join();
    CHECK(camera->get_connected());
    CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
    camera->set_connected(false);
}

// Decision 0016 rule 6: a name refresh that read the SDK while a connect ran must not overwrite what the connect
// published. The refresh is held inside enumerate_cameras on a latch, a connect completes, the SDK then reports
// another name, and the refresh is released.
// Falsified by: svbony_camera_driver.cpp refresh_cached_camera_info_if_needed() writing camera_info_ without the
// connected_/transition_in_flight_ re-check under mutex_ (get_name() then returns the stale refresh name).
TEST_CASE("SVBONY Camera Driver - A name refresh that overlapped a connect does not overwrite the connect's info",
          "[svbony][camera][unit][getter-stall]") {
    using namespace alpacacore::test;
    FakeSVBSDK sdk;
    static thread_local bool is_refresher = false;
    std::atomic<bool> refresh_entered{false};
    std::atomic<bool> release_refresh{false};
    sdk.before_call = [&](const std::string& call) {
        if (call != "enumerate_cameras" || !is_refresher) return;
        refresh_entered = true;
        hold_until(release_refresh);
    };
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);

    std::thread refresher([&] {
        is_refresher = true;
        (void)camera->get_name();
    });
    ReleaseAndJoin release{release_refresh, refresher};
    REQUIRE(wait_for_flag(refresh_entered));

    camera->set_connected(true);
    sdk.set_camera_name("Stale Refresh Name");
    release_refresh = true;
    refresher.join();

    CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
    CHECK(camera->get_sensor_name().empty());  // the SDK names the camera model, never the sensor part (#3911)
    camera->set_connected(false);
}

// Driver lifecycle (camera exception) and decision 0016 item 4: a camera's disconnect clears state under mutex_ and
// runs the SDK close with it released, so identity getters answer while the close is held and operational members
// fail NotConnected at once instead of waiting behind it.
// The getters must all return while the fake still holds the close (no wall-clock budget, #3056).
// Falsified by: svbony_camera_driver.cpp set_connected(false) holding mutex_ across close_camera() (get_name() then
// waits until hold_until gives up after 5 s, so the close has returned and the held-close check fails).
TEST_CASE("SVBONY Camera Driver - Name and identity getters answer while a disconnect holds the SDK close",
          "[svbony][camera][unit][getter-stall]") {
    using namespace alpacacore::test;
    FakeSVBSDK sdk;
    std::atomic<bool> close_entered{false};
    std::atomic<bool> release_close{false};
    std::atomic<bool> close_returned{false};
    std::atomic<int> enumerations_during_close{0};
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    camera->set_connected(true);
    sdk.before_call = [&](const std::string& call) {
        if (call == "enumerate_cameras" && close_entered.load() && !release_close.load()) {
            ++enumerations_during_close;
        }
        if (call != "close_camera") return;
        close_entered = true;
        hold_until(release_close);
        close_returned = true;
    };

    std::thread disconnector([&] { camera->set_connected(false); });
    ReleaseAndJoin release{release_close, disconnector};
    REQUIRE(wait_for_flag(close_entered));

    (void)camera->get_name();
    alpacacore::test::check_camera_static_reads_not_connected(*camera);
    CHECK_FALSE(camera->get_connected());
    require_alpaca_error([&] { (void)camera->get_gain(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(enumerations_during_close.load() == 0);
    CHECK_FALSE(close_returned.load());  // every getter above returned while the fake still held the close

    release_close = true;
    disconnector.join();
    CHECK(sdk.open_count() == 0);
    CHECK(sdk.call_count("close_camera") == 1);
}

TEST_CASE("SVBONY Camera Driver - no camera detected refuses the connect", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    fake.set_camera_present(false);
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.call_count("open_camera") == 0);
}

TEST_CASE("SVBONY Camera Driver - camera index out of range is InvalidValue", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 5, fake);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(fake.call_count("open_camera") == 0);
}

TEST_CASE("SVBONY Camera Driver - exposure delivers the fake frame", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    alpacacore::test::LockedSVBSDK sdk(fake);
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->start_exposure(0.05, true);
    for (int i = 0; i < 200 && !driver->get_image_ready(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(driver->get_image_ready());
    CHECK(fake.call_count("start_video_capture") >= 1);
    CHECK(fake.call_count("get_video_data") >= 1);
    driver->set_connected(false);
}

namespace {
// Polls until ImageReady is true or raises; returns true when it raised (the exposure failed).
bool image_ready_raises_eventually(alpacacore::CameraDriver& driver) {
    for (int i = 0; i < 400; ++i) {
        try {
            if (driver.get_image_ready()) return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}
}  // namespace

// ICameraV4: LastExposure* raise InvalidOperation until an image has been successfully acquired (issue #1477).
TEST_CASE("SVBONY Camera Driver - LastExposure values follow successful images only",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    alpacacore::test::LockedSVBSDK sdk(fake);
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    driver->set_connected(true);

    SECTION("before any exposure") { alpacacore::test::require_last_exposure_unset(*driver); }
    SECTION("a failed first exposure publishes nothing") {
        fake.fail_next("get_video_data");
        driver->start_exposure(0.05, true);
        REQUIRE(image_ready_raises_eventually(*driver));
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    SECTION("a later failure keeps the earlier success") {
        driver->start_exposure(0.05, true);
        for (int i = 0; i < 400 && !driver->get_image_ready(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        REQUIRE(driver->get_image_ready());
        const auto start = driver->get_last_exposure_start_time();
        CHECK(driver->get_last_exposure_duration() == 0.05);
        fake.fail_next("get_video_data");
        driver->start_exposure(0.07, true);
        REQUIRE(image_ready_raises_eventually(*driver));
        CHECK(driver->get_last_exposure_duration() == 0.05);
        CHECK(driver->get_last_exposure_start_time() == start);
    }
    driver->set_connected(false);
}

// ICameraV4: the start time is when the camera started to collect photons. The deferred FrameSpeedMode write runs
// in the worker before capture starts, so it must precede the stamp (issue #1477).
TEST_CASE("SVBONY Camera Driver - LastExposureStartTime is stamped after the deferred FrameSpeedMode write",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    alpacacore::test::LockedSVBSDK sdk(fake);
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_can_fast_readout());
    driver->set_fast_readout(true);
    fake.set_frame_speed_write_delay(std::chrono::milliseconds(150));
    const auto writes_before = fake.call_count("set_control_value.FrameSpeedMode");

    driver->start_exposure(0.01, true);
    for (int i = 0; i < 400 && !driver->get_image_ready(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(driver->get_image_ready());
    REQUIRE(fake.call_count("set_control_value.FrameSpeedMode") == writes_before + 1);
    CHECK(driver->get_last_exposure_start_time() >= fake.frame_speed_written_at());
    driver->set_connected(false);
}

TEST_CASE("FakeSVBSDK behind LockedSVBSDK - forwards every entry point", "[svbony][unit][fake-sdk]") {
    using namespace alpacacore::vendor::svbony;
    alpacacore::test::FakeSVBSDK fake;
    alpacacore::test::LockedSVBSDK sdk(fake);
    long value = 0;
    bool is_auto = true;
    std::vector<std::uint8_t> buf(16 * 8, 0);

    CHECK(sdk.enumerate_cameras().size() == 1);
    sdk.open_camera(17);
    CHECK(sdk.get_control_caps(17).size() == 5);
    sdk.set_control_value(17, SVBControlType::Gain, 42, false);
    CHECK(sdk.get_control_value(17, SVBControlType::Gain, value, is_auto));
    CHECK(value == 42);
    sdk.set_roi_format(17, 0, 0, 16, 8, 1);
    CHECK(sdk.get_roi_format(17).width == 16);
    sdk.set_output_image_type(17, SVBImageType::Raw8);
    CHECK(sdk.get_output_image_type(17) == SVBImageType::Raw8);
    sdk.start_video_capture(17);
    CHECK(sdk.get_video_data(17, buf.data(), static_cast<long>(buf.size()), 10) == SVBVideoDataResult::Frame);
    sdk.stop_video_capture(17);
    sdk.pulse_guide(17, SVBGuideDirection::North, 10);
    CHECK(sdk.get_sensor_pixel_size(17) > 3.0F);
    CHECK(sdk.get_serial_number(17) == "fake-17");
    CHECK(sdk.get_sdk_version() == "fake-svbony-sdk");
    CHECK(sdk.get_firmware_version(17) == "fake-firmware");
    sdk.set_camera_mode_normal(17);
    sdk.set_auto_save_param(17, false);
    sdk.restore_default_param(17);
    sdk.close_camera(17);

    for (const char* name :
         {"enumerate_cameras",     "open_camera",           "close_camera",           "get_control_caps",
          "get_control_value",     "set_control_value",     "get_roi_format",         "set_roi_format",
          "get_output_image_type", "set_output_image_type", "start_video_capture",    "stop_video_capture",
          "get_video_data",        "pulse_guide",           "get_sensor_pixel_size",  "get_serial_number",
          "get_sdk_version",       "get_firmware_version",  "set_camera_mode_normal", "set_auto_save_param",
          "restore_default_param"}) {
        INFO(name);
        CHECK(fake.call_count(name) >= 1);
    }
}

TEST_CASE("SVBONY Camera Driver - default factory still works without an SDK argument",
          "[svbony][camera][unit][fake-sdk]") {
    // The two-argument factory binds the real wrapper singleton; the driver reaches the SDK only on connect.
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(2, 0);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_number() == 2);
    CHECK_FALSE(driver->get_connected());
}

// Issue #1477: ICameraV4 PercentCompleted raises InvalidOperation outside Exposing; the cooler members raise
// PropertyNotImplemented on a camera without a cooler (the cooler controls the SDK reports are the capability).
namespace {

std::unique_ptr<alpacacore::CameraDriver> svbony_connected_camera(alpacacore::test::FakeSVBSDK& sdk) {
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    return camera;
}

}  // namespace

TEST_CASE("SVBONY Camera - PercentCompleted only while Exposing", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    // Declared after the camera so it runs first: a failed REQUIRE must not leave the SDK read held or a
    // scripted stop failure set while the driver joins its worker.
    struct ResetSdkOnExit {
        alpacacore::test::FakeSVBSDK& sdk;
        ~ResetSdkOnExit() {
            sdk.set_persistent_failure("stop_video_capture", false);
            sdk.release_video_data();
        }
    } reset_sdk{sdk};

    SECTION("idle before the first exposure") { alpacacore::test::require_percent_completed_unavailable(*camera); }
    SECTION("idle after a completed exposure") {
        camera->start_exposure(0.001, true);
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (!camera->get_image_ready() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(1ms);
        }
        REQUIRE(camera->get_image_ready());
        alpacacore::test::require_percent_completed_unavailable(*camera);
    }
    SECTION("while exposing") {
        sdk.block_video_data();
        camera->start_exposure(0.001, true);
        REQUIRE(sdk.wait_for_video_data(2s));
        alpacacore::test::require_percent_completed_available(*camera);
    }
    // Decision 0020 rule 3: the failed exposure reads Idle; ImageReady raises the stop's message.
    SECTION("idle after an unconfirmed capture stop") {
        sdk.block_video_data();
        camera->start_exposure(0.001, true);
        REQUIRE(sdk.wait_for_video_data(2s));
        sdk.set_persistent_failure("stop_video_capture");
        require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);
        const int reads = sdk.completed_video_data_reads();
        sdk.release_video_data();
        REQUIRE(sdk.wait_for_completed_video_data(reads + 1, 2s));
        REQUIRE(camera->get_camera_state() == alpacacore::CameraState::Idle);
        alpacacore::test::require_percent_completed_unavailable(*camera);
    }
}

TEST_CASE("SVBONY Camera - cooler members need the cooler capability", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    CHECK_FALSE(camera->get_can_get_cooler_power());
    alpacacore::test::require_no_cooler_members(*camera);
}

TEST_CASE("SVBONY Camera - cooler members work with the cooler capability", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = svbony_connected_camera(sdk);
    REQUIRE(camera->get_can_get_cooler_power());
    camera->set_cooler_on(true);
    CHECK(camera->get_cooler_on());
    CHECK(camera->get_cooler_power() == 0.0);
}

// Issue #1277: the SVBONY SDK has no e-/ADU or full-well figure, so both raise PropertyNotImplemented instead of a
// made-up 1.0 or the ADU saturation; an unknown SensorName is "", not a placeholder.
TEST_CASE(
    "SVBONY Camera Driver - ElectronsPerADU and FullWellCapacity are not implemented, SensorName has no placeholder",
    "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);

    require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_full_well_capacity(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_full_well_capacity(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("SVBONY Camera Driver - an unknown SensorName is empty", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK fake;
    auto driver = alpacacore::vendor::svbony::create_svbony_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

// ICameraV4 HeatSinkTemperature is "the current heat sink (aka ambient) temperature" and raises
// PropertyNotImplemented when it is not available. SVBCameraSDK.h has no heat-sink or ambient control
// (SVB_CURRENT_TEMPERATURE is the sensor), so the sensor reading is not a substitute (the rule QHY follows since #773).
// Falsified by: svbony_camera_driver.cpp get_heat_sink_temperature() returning get_ccd_temperature().
TEST_CASE("SVBONY Camera Driver - HeatSinkTemperature is not the sensor temperature",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = svbony_connected_camera(sdk);
    // The sensor reads 25.0 C (the SDK reports 0.1 C units).
    sdk.set_control_value(17, alpacacore::vendor::svbony::SVBControlType::CurrentTemperature, 250, false);
    REQUIRE(camera->get_can_set_ccd_temperature());
    CHECK(camera->get_ccd_temperature() == Catch::Approx(25.0));
    require_alpaca_error([&] { (void)camera->get_heat_sink_temperature(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
}

// --- Decision 0020: the exposure runs in a util::CaptureSession (issue #1980) ---------------------------------

namespace {

using namespace std::chrono_literals;
using alpacacore::test::wait_until;

void wait_ready(alpacacore::CameraDriver& camera) {
    REQUIRE(wait_until([&] { return camera.get_image_ready(); }));
}

// Polls ImageReady until it raises and returns the exception's code and text; {0, ""} when it never does.
std::pair<int, std::string> wait_for_raise(const alpacacore::CameraDriver& camera) {
    std::pair<int, std::string> raised{0, ""};
    static_cast<void>(wait_until([&] {
        try {
            static_cast<void>(camera.get_image_ready());
            return false;
        } catch (const alpacacore::AlpacaException& ex) {
            raised = {ex.error_code(), ex.what()};
            return true;
        }
    }));
    return raised;
}

std::pair<int, std::string> error_of(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& ex) {
        return {ex.error_code(), ex.what()};
    }
    return {0, ""};
}

std::unique_ptr<alpacacore::CameraDriver> svbony_camera_on_clock(alpacacore::test::FakeSVBSDK& sdk,
                                                                 alpacacore::test::FakeTaskClock& clock) {
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk, clock);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    return camera;
}

// Declared after the camera, so it runs first: a held read is released before the driver joins its body.
struct ReleaseReadOnExit {
    alpacacore::test::FakeSVBSDK& sdk;
    ~ReleaseReadOnExit() {
        sdk.set_persistent_failure("stop_video_capture", false);
        sdk.release_video_data();
    }
};

}  // namespace

// Decision 0020 rule 3: the SDK text is kept on ImageReady and ImageArray, CameraState reads Idle, an idle
// AbortExposure clears nothing, and the next StartExposure clears it.
TEST_CASE("SVBONY Camera Driver - a failed frame read keeps its message until the next StartExposure",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_next("get_video_data");
    camera->start_exposure(0.001, true);

    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text.find("scripted one-shot SVBONY failure: get_video_data") != std::string::npos);
    const auto array_error = error_of([&] { static_cast<void>(camera->get_image_array()); });
    CHECK(array_error.first == alpacacore::AlpacaError::DriverException);
    CHECK(array_error.second == text);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);

    camera->abort_exposure();  // nothing is exposing: a no-op
    CHECK(error_of([&] { static_cast<void>(camera->get_image_ready()); }).second == text);

    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

// Decision 0020 rules 3 and 8: a reconnect clears the kept failure and LastExposure*.
TEST_CASE("SVBONY Camera Driver - reconnect clears a kept exposure failure and the last exposure",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    REQUIRE(camera->get_last_exposure_duration() == 0.001);
    sdk.fail_next("get_video_data");
    camera->start_exposure(0.001, true);
    REQUIRE(wait_for_raise(*camera).first == alpacacore::AlpacaError::DriverException);

    camera->set_connected(false);
    camera->set_connected(true);
    alpacacore::test::require_last_exposure_unset(*camera);
    CHECK_FALSE(camera->get_image_ready());
}

// Decision 0020 rule 2: one body per camera; the running exposure is not replaced.
TEST_CASE("SVBONY Camera Driver - StartExposure during an exposure is refused and the exposure finishes",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    require_alpaca_error([&] { camera->start_exposure(0.002, true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("start_video_capture") == 1);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
    sdk.release_video_data();
    wait_ready(*camera);
    CHECK(camera->get_last_exposure_duration() == 0.001);
    CHECK(sdk.call_count("start_video_capture") == 1);
}

// Decision 0020 rules 3 and 5: an SDK stop that fails keeps its text for ImageReady while CameraState reads Idle;
// StartExposure and the settings writers refuse until a later stop works.
TEST_CASE("SVBONY Camera Driver - an unconfirmed capture stop keeps the stop message and reads Idle",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    const auto abort_error = error_of([&] { camera->abort_exposure(); });
    CHECK(abort_error.first == alpacacore::AlpacaError::DriverException);
    CHECK(abort_error.second.find("AbortExposure could not stop SVBONY video capture") != std::string::npos);
    const int reads = sdk.completed_video_data_reads();
    sdk.release_video_data();
    REQUIRE(sdk.wait_for_completed_video_data(reads + 1, 2s));

    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text.find("capture stop was not confirmed") != std::string::npos);
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { camera->set_gain(30); }, alpacacore::AlpacaError::DriverException);

    sdk.set_persistent_failure("stop_video_capture", false);
    camera->abort_exposure();  // retries the stop the camera could not confirm
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

// Decision 0020 rules 3, 5 and 8: a Disconnect whose capture stop fails keeps that failure for ImageReady while it
// joins the body, then goes on and closes the camera; the next Connect starts clean (#2942).
TEST_CASE("SVBONY Camera Driver - a Disconnect whose capture stop fails keeps it while joining and still closes",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);  // real-time bound for the held read, released below
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    std::atomic<bool> stop_warned{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("stop_video_capture before the exposure join failed") != std::string_view::npos) {
                stop_warned = true;
            }
        });

    std::atomic<int> disconnect_code{-1};
    std::thread disconnector(
        [&] { disconnect_code = alpacacore::test::worker_code_of([&] { camera->set_connected(false); }); });
    struct JoinDisconnector {
        alpacacore::test::FakeSVBSDK& sdk;
        std::thread& thread;
        ~JoinDisconnector() {
            sdk.release_video_data();
            if (thread.joinable()) thread.join();
        }
    } join_disconnector{sdk, disconnector};
    REQUIRE(wait_until([&] { return stop_warned.load(); }));
    // The Disconnect is joining the body, still in its held read: Connected and the kept stop failure both stand.
    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text.find("capture stop was not confirmed") != std::string::npos);
    CHECK(disconnect_code.load() == -1);

    sdk.release_video_data();
    disconnector.join();
    CHECK(disconnect_code.load() == 0);
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.open_count() == 0);

    sdk.set_persistent_failure("stop_video_capture", false);
    camera->set_connected(true);
    CHECK_FALSE(camera->get_image_ready());
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

// Decision 0020 rule 4 and issue #1477: PercentCompleted runs on the task clock from the capture start.
TEST_CASE("SVBONY Camera Driver - PercentCompleted follows the task clock while exposing",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);  // real-time bound for the held read, released below
    sdk.block_video_data();
    camera->start_exposure(10.0, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    CHECK(camera->get_percent_completed_checked() == 0.0);
    clock.advance(5s);
    CHECK(camera->get_percent_completed_checked() == Catch::Approx(50.0).margin(0.01));
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
    camera->abort_exposure();
}

// svbony.instructions.md (issue #1477): the duration is the rounded and clamped exposure register.
TEST_CASE("SVBONY Camera Driver - LastExposureDuration is the clamped exposure register",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->start_exposure(0.0, true);  // below the SDK minimum of 1 us
    wait_ready(*camera);
    CHECK(camera->get_last_exposure_duration() == 0.000001);
    camera->start_exposure(0.0010004, true);  // rounds to 1000 us
    wait_ready(*camera);
    CHECK(camera->get_last_exposure_duration() == 0.001);
}

// Decision 0020 rule 8: the connect reopens the session the disconnect closed.
TEST_CASE("SVBONY Camera Driver - a StartExposure after a reconnect runs",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_connected(false);
    camera->set_connected(true);
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

// Decision 0020 rule 8: a StartExposure that passed its checks and waits in the session for an earlier body (one the
// watchdog failed, still in the SDK) is refused with NotConnected by a Disconnect and runs no body. The earlier
// body's own capture stop is held until the refused start has returned, so it cannot leave the session idle before
// the Disconnect closes it.
TEST_CASE("SVBONY Camera Driver - a StartExposure that raced a disconnect raises NotConnected and runs no body",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    clock.advance(16s);  // past exposure + 15 s: the watchdog fails the exposure; its body is still in the read
    REQUIRE(camera->get_camera_state() == alpacacore::CameraState::Idle);

    const auto test_thread = std::this_thread::get_id();
    std::atomic<bool> start_returned{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "stop_video_capture" && std::this_thread::get_id() != test_thread) {
            alpacacore::test::hold_until(start_returned);  // the body's own stop
        }
    };
    std::atomic<int> start_code{-1};
    std::thread starter([&] {
        start_code = error_of([&] { camera->start_exposure(0.001, true); }).first;
        start_returned = true;
    });
    struct JoinStarter {
        std::thread& thread;
        std::atomic<bool>& returned;
        ~JoinStarter() {
            returned = true;
            if (thread.joinable()) thread.join();
        }
    } join_starter{starter, start_returned};
    REQUIRE(clock.wait_for_waiters(1, 2s));  // the start waits in the session for the earlier body

    camera->set_connected(false);
    starter.join();
    CHECK(start_code.load() == alpacacore::AlpacaError::NotConnected);
    CHECK(sdk.call_count("start_video_capture") == 1);
    CHECK(sdk.open_count() == 0);
    sdk.before_call = nullptr;
}

// svbony.instructions.md: an unconfirmed capture stop refuses StartExposure until a later stop works. A StartExposure
// made during an AbortExposure's join waits for the aborted body, whose own stop then fails, so the new body refuses
// its capture start. That body started no capture, so its refusal must not clear the stop the aborted body could not
// confirm.
TEST_CASE("SVBONY Camera Driver - a body refused at its capture start keeps the aborted body's unconfirmed stop",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    // The AbortExposure's stop works; every stop after it (the aborted body's own) waits for the next StartExposure
    // to wait in the session, then fails. Set before the body exists and switched by `armed`: the body polls the
    // SDK every 250 ms, so a later assignment would race its hook read.
    std::atomic<int> stops{0};
    std::atomic<bool> start_waiting{false};
    std::atomic<bool> fail_stops{true};
    std::atomic<bool> armed{false};
    sdk.before_call = [&](const std::string& call) {
        if (!armed || call != "stop_video_capture" || ++stops == 1 || !fail_stops.load()) return;
        alpacacore::test::hold_until(start_waiting);
        throw alpacacore::AlpacaException("scripted SVBONY stop failure", alpacacore::AlpacaError::DriverException);
    };
    auto camera = svbony_camera_on_clock(sdk, clock);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    armed = true;
    std::thread aborter([&] { camera->abort_exposure(); });
    std::atomic<int> start_code{-1};
    std::thread starter;
    // Destroyed before the atomics the hook reads: releases and joins, then drops the hook.
    struct JoinOnExit {
        alpacacore::test::FakeSVBSDK& sdk;
        std::atomic<bool>& release;
        std::thread& aborter;
        std::thread& starter;
        ~JoinOnExit() {
            release = true;
            if (aborter.joinable()) aborter.join();
            if (starter.joinable()) starter.join();
            sdk.before_call = nullptr;
        }
    } join_on_exit{sdk, start_waiting, aborter, starter};
    REQUIRE(wait_until([&] { return camera->get_camera_state() == alpacacore::CameraState::Idle; }));
    starter = std::thread([&] { start_code = error_of([&] { camera->start_exposure(0.001, true); }).first; });
    REQUIRE(clock.wait_for_waiters(1, 2s));  // the start waits in the session for the aborted body
    start_waiting = true;
    aborter.join();
    starter.join();
    REQUIRE(start_code.load() == 0);

    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text == "SVBONY capture stop was not confirmed; retry AbortExposure or disconnect and reconnect");
    CHECK(sdk.call_count("start_video_capture") == 1);  // the second body started no capture
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::DriverException);

    fail_stops = false;
    camera->abort_exposure();  // retries the stop the camera could not confirm
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
}

// --- Decision 0009: a removal code from the SDK is a lost link (issue #1986) ---------------------------------

// Rule 1 and rule 2: a removal from a control read drops Connected, members answer NotConnected with the SDK
// text, DeviceState is empty and the dead handle is closed. Rule 3: the loss is stamped on the task clock, and a
// Disconnect keeps the stamp for the Connect (Alternative E).
// Falsified by: svbony_camera_driver.cpp note_loss() passing steady_clock::now() instead of clock_.now() to
// mark_lost() (the stamp is not the task-clock time of the loss).
TEST_CASE("SVBONY Camera Driver - a removal error on a control read drops Connected",
          "[svbony][camera][unit][fake-sdk][link]") {
    using alpacacore::vendor::svbony::consume_link_lost_at_for_testing;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);
    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    sdk.fail_with_removal("get_control_value");

    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_gain()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text.find("SVB_ERROR_CAMERA_REMOVED") != std::string::npos);
    CHECK_FALSE(camera->get_connected());
    CHECK(camera->get_device_state().empty());
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.open_count() == 0);
    CHECK(camera->get_link_fault() == text);
    for (const auto& member : std::vector<std::function<void()>>{
             [&] { static_cast<void>(camera->get_gain()); },
             [&] { camera->start_exposure(0.001, true); },
             [&] { static_cast<void>(camera->get_image_ready()); },
             [&] { static_cast<void>(camera->get_camera_state()); },
             [&] { camera->abort_exposure(); },
         }) {
        const auto error = error_of(member);
        CHECK(error.first == alpacacore::AlpacaError::NotConnected);
        CHECK(error.second == text);
    }
    const int reads = sdk.call_count("get_control_value");
    clock.advance(std::chrono::seconds(5));
    static_cast<void>(error_of([&] { static_cast<void>(camera->get_gain()); }));
    CHECK(sdk.call_count("get_control_value") == reads);  // nothing reaches the SDK while lost
    camera->set_connected(false);
    CHECK(camera->get_link_fault().empty());
    CHECK(consume_link_lost_at_for_testing(*camera) == lost_at);  // kept across the Disconnect, not moved
}

// Rule 1: the control-write call-site group.
TEST_CASE("SVBONY Camera Driver - a removal error on a control write drops Connected",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("set_control_value");

    require_alpaca_error([&] { camera->set_gain(20); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.open_count() == 0);
    CHECK(camera->get_link_fault().find("set_control_value: SVB_ERROR_CAMERA_REMOVED") != std::string::npos);
}

// Rule 1: the pulse-guide call-site group (a call made without the driver mutex).
// Issue #2292: a PulseGuide Duration had no upper bound; above kDefaultMaxPulseGuideMs it is InvalidValue, before any
// pulse starts.
TEST_CASE("SVBONY Camera Driver - a PulseGuide longer than the bound is InvalidValue and starts no pulse (#2292)",
          "[svbony][camera][unit][fake-sdk][issue2292]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    int code = 0;
    try {
        camera->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(camera->get_is_pulse_guiding());
    camera->set_connected(false);
}

// #2735: the pulse runs in its body, so PulseGuide returns and the removal drops Connected there; IsPulseGuiding
// raises the loss until a Connect clears it.
TEST_CASE("SVBONY Camera Driver - a removal error from a pulse guide drops Connected",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("pulse_guide");

    camera->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return !camera->get_connected(); }));
    REQUIRE(wait_until([&] { return sdk.open_count() == 0; }));
    // The drain keeps the failure after the loss closed the handle: wait for it to land.
    REQUIRE(
        wait_until([&] { return error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); }).first != 0; }));
    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "pulse_guide: SVB_ERROR_CAMERA_REMOVED");
    require_alpaca_error([&] { camera->pulse_guide(0, 10); }, alpacacore::AlpacaError::NotConnected);

    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    CHECK_FALSE(camera->get_is_pulse_guiding());
}

// #2792, and the merge-queue flake of the case above: the drain notes the loss inside on_link() (Connected false, the
// handle closed) and writes the pulse failure only after that, so a read in between found the drain still running
// and answered true. The fake holds the drain at the loss's close_camera, inside that gap; IsPulseGuiding already
// raises the loss there.
TEST_CASE("SVBONY Camera Driver - IsPulseGuiding raises the loss before the drain writes the pulse failure (#2792)",
          "[svbony][camera][unit][fake-sdk][link][issue2792]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    alpacacore::test::Latch at_close;
    std::atomic<bool> held{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "close_camera" && !held.exchange(true)) at_close.block();
    };
    sdk.fail_with_removal("pulse_guide");

    camera->pulse_guide(0, 10);
    REQUIRE(at_close.wait_entered());  // the drain is inside note_loss(): lost, no failure written yet
    CHECK_FALSE(camera->get_connected());
    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
    at_close.release();
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "pulse_guide: SVB_ERROR_CAMERA_REMOVED");

    camera->set_connected(false);  // joins the drain before the hook is dropped
    sdk.before_call = nullptr;
}

// --- #2735: PulseGuide returns at once and the SDK pulse runs in a util::AsyncOperation slot ------------------

namespace {

// Ends what a pulse case leaves behind, the clock-blocked SDK pulse included: steps the clock until every thread
// the case started has returned, then joins them. Declared after the camera, so it runs before the driver dies.
struct PulseCaseCleanup {
    alpacacore::test::FakeTaskClock& clock;
    std::vector<std::thread> threads;
    std::vector<std::atomic<bool>*> done;
    ~PulseCaseCleanup() {
        static_cast<void>(clock.drain_until(
            [&] { return std::all_of(done.begin(), done.end(), [](const std::atomic<bool>* d) { return d->load(); }); },
            100ms, 5000ms));
        for (auto& t : threads) {
            if (t.joinable()) t.join();
        }
    }
};

std::unique_ptr<alpacacore::CameraDriver> svbony_camera_with_timed_pulses(alpacacore::test::FakeSVBSDK& sdk,
                                                                          alpacacore::test::FakeTaskClock& clock) {
    sdk.set_timing_clock(&clock);  // SVBPulseGuide blocks for its pulse on the case's clock
    return svbony_camera_on_clock(sdk, clock);
}

}  // namespace

// The red case of #2735: SVBPulseGuide blocks for the pulse, and PulseGuide ran it on the request thread, so every
// 2 s ConformU pulse took 2 s against the 1 s target. PulseGuide now returns while the fake SDK's pulse is still
// blocked on the task clock, and IsPulseGuiding reads true until the SDK call returns.
TEST_CASE("SVBONY Camera Driver - PulseGuide returns before the pulse ends and IsPulseGuiding holds until it does",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> returned{false};
    PulseCaseCleanup cleanup{clock, {}, {&returned}};
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->pulse_guide(0, 2000); }));
        returned = true;
    });

    CHECK(wait_until([&] { return returned.load(); }));  // no clock advance: the pulse has not ended
    REQUIRE(clock.wait_for_waiters(1, 2000ms));          // the pulse body is inside SVBPulseGuide
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(1999ms);
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(1ms);
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    CHECK(sdk.call_count("pulse_guide") == 1);
}

// Decision 0006 and #2735: a Disconnect cancels and joins the pulse slot, so it waits for the body inside
// SVBPulseGuide (which takes no cancel) and the camera closes only after the SDK call returned.
TEST_CASE("SVBONY Camera Driver - a Disconnect during a pulse joins the pulse body before the camera closes",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> pulse_returned{false};
    std::atomic<bool> disconnected{false};
    std::atomic<std::size_t> waiters_at_close{1};
    sdk.before_call = [&](const std::string& call) {
        if (call == "close_camera") waiters_at_close = clock.waiter_count();  // 0: the pulse left SVBPulseGuide
    };
    PulseCaseCleanup cleanup{clock, {}, {&pulse_returned, &disconnected}};
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->pulse_guide(1, 2000); }));
        pulse_returned = true;
    });
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(false); }));
        disconnected = true;
    });

    CHECK_FALSE(wait_until([&] { return disconnected.load(); }, 300ms));  // waits for the pulse in the SDK
    CHECK(sdk.call_count("close_camera") == 0);
    clock.advance(2000ms);
    REQUIRE(wait_until([&] { return disconnected.load(); }));
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(waiters_at_close.load() == 0);
    require_alpaca_error([&] { (void)camera->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { camera->pulse_guide(0, 10); }, alpacacore::AlpacaError::NotConnected);
    sdk.before_call = nullptr;
}

// #2735: a PulseGuide while one runs returns at once; its pulse goes on the driver's queue and the drain sends it once
// the SDK call in flight returns. IsPulseGuiding stays true across the hand-over: the older pulse ending does not
// clear it.
TEST_CASE("SVBONY Camera Driver - a second PulseGuide during a pulse queues behind it and IsPulseGuiding holds",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> returned{false};
    PulseCaseCleanup cleanup{clock, {}, {&returned}};
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] {
            camera->pulse_guide(0, 1000);
            static_cast<void>(clock.wait_for_waiters(1, 2000ms));  // the first pulse is inside SVBPulseGuide
            camera->pulse_guide(2, 500);
        }));
        returned = true;
    });

    CHECK(wait_until([&] { return returned.load(); }));
    CHECK(sdk.call_count("pulse_guide") == 1);  // the second waits for the SDK call in flight
    const auto waits = clock.wait_count();
    clock.advance(1000ms);  // the first pulse ends; the second enters the SDK
    REQUIRE(clock.wait_for_wait_count(waits + 1, 2000ms));
    CHECK(sdk.call_count("pulse_guide") == 2);
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(499ms);
    CHECK(camera->get_is_pulse_guiding());
    clock.advance(1ms);
    CHECK(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
}

// #2735: a Disconnect closes the pulse slot, so a pulse queued behind the SDK call in flight sends nothing once that
// call returns; the Disconnect waits only for the call in flight.
TEST_CASE("SVBONY Camera Driver - a pulse queued when a Disconnect closes the slot never reaches the SDK",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> disconnected{false};
    PulseCaseCleanup cleanup{clock, {}, {&disconnected}};
    camera->pulse_guide(0, 1000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));  // pulse A is inside SVBPulseGuide
    camera->pulse_guide(2, 500);                 // pulse B queues behind it
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(false); }));
        disconnected = true;
    });
    CHECK_FALSE(wait_until([&] { return disconnected.load(); }, 300ms));  // the Disconnect waits for pulse A
    clock.advance(1000ms);
    CHECK(wait_until([&] { return disconnected.load(); }));
    CHECK(sdk.call_count("pulse_guide") == 1);
    require_alpaca_error([&] { (void)camera->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
}

// Decision 0006 rule 6 on SVBONY (#2735): the queued pulses go out in request order, each exactly once, and all from
// the one drain body that sent the first. No newer PulseGuide supersedes a body that still has pulses to send, so no
// superseded body sends a pulse (a body per pulse, each superseded by the next, sent them from four threads).
TEST_CASE("SVBONY Camera Driver - queued pulses go out once each in request order from one drain body",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    using Direction = alpacacore::vendor::svbony::SVBGuideDirection;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> settled{false};
    PulseCaseCleanup cleanup{clock, {}, {&settled}};
    camera->pulse_guide(0, 1000);  // North: in the SDK
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    camera->pulse_guide(1, 300);  // South, East and West queue behind it
    camera->pulse_guide(2, 200);
    camera->pulse_guide(3, 100);
    CHECK(sdk.call_count("pulse_guide") == 1);
    REQUIRE(clock.drain_until([&] { return !camera->get_is_pulse_guiding(); }, 100ms, 5000ms));
    settled = true;

    const auto pulses = sdk.pulses();
    REQUIRE(pulses.size() == 4);
    CHECK(sdk.call_count("pulse_guide") == 4);
    const std::vector<Direction> want_direction{Direction::North, Direction::South, Direction::East, Direction::West};
    const std::vector<int> want_duration{1000, 300, 200, 100};
    for (std::size_t i = 0; i < pulses.size(); ++i) {
        CHECK(pulses[i].direction == want_direction[i]);
        CHECK(pulses[i].duration_ms == want_duration[i]);
        CHECK(pulses[i].thread == pulses[0].thread);
    }
}

// #2735: with pulse A in the SDK and three newer pulses queued behind it (kMaxQueuedPulses), a fifth PulseGuide is
// refused at once with InvalidOperation and changes nothing: IsPulseGuiding still reads true for the four, which all
// go out, and false once they have returned.
TEST_CASE("SVBONY Camera Driver - a PulseGuide refused behind four pending pulses changes nothing",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> refused{false};
    std::atomic<int> code{-1};
    PulseCaseCleanup cleanup{clock, {}, {&refused}};
    camera->pulse_guide(0, 5000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    for (int i = 0; i < 3; ++i) {
        camera->pulse_guide(1, 5000);
    }
    cleanup.threads.emplace_back([&] {
        code = alpacacore::test::worker_code_of([&] { camera->pulse_guide(2, 5000); });
        refused = true;
    });
    REQUIRE(wait_until([&] { return refused.load(); }));  // no clock advance: the refusal does not wait
    CHECK(code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(camera->get_is_pulse_guiding());
    CHECK(sdk.call_count("pulse_guide") == 1);
    CHECK(clock.drain_until([&] { return !camera->get_is_pulse_guiding(); }, 1000ms, 10000ms));
    CHECK(sdk.call_count("pulse_guide") == 4);
}

// #2735: the kept failure is the newest sent pulse's. A pulse that fails with one queued behind it is followed by
// that pulse, which succeeds, so IsPulseGuiding ends with no failure to raise.
TEST_CASE("SVBONY Camera Driver - a queued pulse that succeeds after a failed one leaves no failure",
          "[svbony][camera][unit][fake-sdk][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    std::atomic<bool> queued{false};  // before the camera, so the hook outlives its last use; never reset the hook
    auto camera = svbony_connected_camera(sdk);
    sdk.before_call = [&](const std::string& call) {
        if (call != "pulse_guide" || queued.exchange(true)) return;
        camera->pulse_guide(1, 10);    // queues behind this call
        sdk.fail_next("pulse_guide");  // and this call fails
    };
    camera->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return sdk.call_count("pulse_guide") == 2; }));
    std::pair<int, std::string> raised{-1, ""};
    CHECK(wait_until([&] {
        raised = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
        return raised.first != 0 || !camera->get_is_pulse_guiding();
    }));
    CHECK(raised.first == 0);
    CHECK(camera->get_connected());
}

// #2735 with decision 0009: a pulse queued behind a pulse that lost the link sends nothing; the drain fails it with
// the loss reason, and IsPulseGuiding raises that text.
TEST_CASE("SVBONY Camera Driver - a pulse queued behind a link loss raises the loss text",
          "[svbony][camera][unit][fake-sdk][link][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    std::atomic<bool> queued{false};  // before the camera, so the hook outlives its last use; never reset the hook
    auto camera = svbony_connected_camera(sdk);
    sdk.before_call = [&](const std::string& call) {
        if (call != "pulse_guide" || queued.exchange(true)) return;
        camera->pulse_guide(1, 10);            // queues behind this call (the drain thread holds no driver lock)
        sdk.fail_with_removal("pulse_guide");  // and this call reports the camera removed
    };
    camera->pulse_guide(0, 10);
    std::pair<int, std::string> raised{0, ""};
    REQUIRE(wait_until([&] {
        raised = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
        return raised.first != 0;
    }));
    CHECK(raised.first == alpacacore::AlpacaError::NotConnected);
    CHECK(raised.second == "pulse_guide: SVB_ERROR_CAMERA_REMOVED");
    CHECK(sdk.call_count("pulse_guide") == 1);
    CHECK_FALSE(camera->get_connected());
}

// #2748 with decision 0009 point 3: a loss that a getter finds while SVBPulseGuide runs leaves the camera open, so the
// SDK pulse never runs on a closed id. The drain closes it once, after the pulse returns, or a Disconnect that joins
// the drain does; either way the camera is closed exactly once. With nothing in flight a loss still closes at once:
// "a removal error on a control read drops Connected".
TEST_CASE("SVBONY Camera Driver - a loss a getter finds during a pulse closes the camera only after the pulse returns",
          "[svbony][camera][unit][fake-sdk][taskclock][link][issue2748]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> disconnected{true};
    PulseCaseCleanup cleanup{clock, {}, {&disconnected}};
    camera->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));  // the drain is inside SVBPulseGuide
    sdk.fail_with_removal("get_control_value");

    require_alpaca_error([&] { static_cast<void>(camera->get_gain()); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.call_count("close_camera") == 0);  // the pulse still runs on the id
    CHECK(sdk.open_count() == 1);
    // Lost, IsPulseGuiding raises the loss first (#2792), while the drain still runs.
    require_alpaca_error([&] { static_cast<void>(camera->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::NotConnected);

    SECTION("the drain closes it once the pulse returns") {
        clock.advance(2000ms);
        REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }, 20s));
        CHECK(sdk.open_count() == 0);
        camera->set_connected(false);  // the Disconnect of the lost camera closes nothing more
    }
    SECTION("a Disconnect joins the pulse, then closes it once") {
        disconnected = false;
        cleanup.threads.emplace_back([&] {
            static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(false); }));
            disconnected = true;
        });
        CHECK_FALSE(wait_until([&] { return disconnected.load(); }, 300ms));  // waits for the pulse in the SDK
        CHECK(sdk.call_count("close_camera") == 0);
        clock.advance(2000ms);
        REQUIRE(wait_until([&] { return disconnected.load(); }, 20s));
        CHECK(sdk.open_count() == 0);
    }
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.closes_during_pulse() == 0);
}

// #2748: a loss the pulse itself finds behaves the same. The drain closes the camera once on its way out, and the
// Disconnect that follows closes nothing more.
TEST_CASE("SVBONY Camera Driver - a loss the pulse finds closes the camera once on the drain's way out",
          "[svbony][camera][unit][fake-sdk][link][issue2748]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("pulse_guide");

    camera->pulse_guide(0, 10);
    REQUIRE(wait_until([&] { return !camera->get_connected(); }, 20s));
    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }, 20s));
    CHECK(sdk.open_count() == 0);
    camera->set_connected(false);
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.closes_during_pulse() == 0);
}

// #2748, the sibling site: an exposure body that meets the loss while a pulse runs leaves the close to the drain,
// which closes the camera once after the pulse returns.
TEST_CASE("SVBONY Camera Driver - an exposure body that meets a loss during a pulse leaves the close to the drain",
          "[svbony][camera][unit][fake-sdk][taskclock][link][issue2748]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    ReleaseReadOnExit release{sdk};
    std::atomic<bool> settled{false};
    PulseCaseCleanup cleanup{clock, {}, {&settled}};
    camera->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));  // the drain is inside SVBPulseGuide
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.remove_during_held_read();
    sdk.release_video_data();

    REQUIRE(wait_until([&] { return !camera->get_connected(); }, 20s));
    CHECK_FALSE(wait_until([&] { return sdk.call_count("close_camera") > 0; }, 300ms));  // the body has returned
    CHECK(sdk.open_count() == 1);
    clock.advance(2000ms);
    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }, 20s));
    settled = true;
    CHECK(sdk.open_count() == 0);
    CHECK(sdk.closes_during_pulse() == 0);
}

// The ASCOM async FAQ (ascom-contract "A failed async operation body keeps its error"): a pulse whose SDK call fails
// is raised by IsPulseGuiding until the next PulseGuide or a Disconnect clears it (the Connect clear is in the removal
// case above).
TEST_CASE("SVBONY Camera Driver - a failed pulse is raised by IsPulseGuiding until the next PulseGuide or a Disconnect",
          "[svbony][camera][unit][fake-sdk][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_next("pulse_guide");
    camera->pulse_guide(0, 10);
    std::pair<int, std::string> raised{0, ""};
    REQUIRE(wait_until([&] {
        raised = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
        return raised.first != 0;
    }));
    CHECK(raised.first == alpacacore::AlpacaError::DriverException);
    CHECK(raised.second == "scripted one-shot SVBONY failure: pulse_guide");
    CHECK(camera->get_connected());

    SECTION("the next PulseGuide clears it") {
        camera->pulse_guide(0, 10);
        CHECK(wait_until([&] {
            return error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); }).first == 0 &&
                   !camera->get_is_pulse_guiding();
        }));
        CHECK(sdk.call_count("pulse_guide") == 2);
    }
    SECTION("a Disconnect ends it: NotConnected while disconnected (#2792), false after the next Connect") {
        camera->set_connected(false);
        const auto [code, text] = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
        CHECK(code == alpacacore::AlpacaError::NotConnected);
        CHECK(text == "Camera not connected");
        camera->set_connected(true);
        CHECK_FALSE(camera->get_is_pulse_guiding());
    }
}

// #2792 (decision 0009 rule 3, AGENTS.md): IsPulseGuiding is an operational member, so it answers NotConnected
// while disconnected, never connected or after a Disconnect, and reads false while connected and idle.
TEST_CASE("SVBONY Camera Driver - IsPulseGuiding is NotConnected while disconnected and false while idle (#2792)",
          "[svbony][camera][unit][fake-sdk][issue2792]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    CHECK(error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); }).first ==
          alpacacore::AlpacaError::NotConnected);

    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    CHECK_FALSE(camera->get_is_pulse_guiding());

    camera->set_connected(false);
    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "Camera not connected");
    CHECK(sdk.call_count("pulse_guide") == 0);
}

// #2792 with decision 0009 rule 3: on a lost link IsPulseGuiding is NotConnected with the loss reason, with no
// pulse failure kept and over a kept failure from before the loss. A pulse that itself lost the link kept that same
// text, so it still reads as it did ("a removal error from a pulse guide drops Connected").
TEST_CASE("SVBONY Camera Driver - IsPulseGuiding on a lost link is NotConnected with the loss reason (#2792)",
          "[svbony][camera][unit][fake-sdk][link][issue2792]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    SECTION("with no pulse failure kept") {}
    SECTION("over a pulse failure kept from before the loss") {
        sdk.fail_next("pulse_guide");
        camera->pulse_guide(0, 10);
        REQUIRE(wait_until([&] {
            return error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); }).first ==
                   alpacacore::AlpacaError::DriverException;
        }));
    }
    sdk.fail_with_removal("get_control_value");
    const auto lost = error_of([&] { static_cast<void>(camera->get_gain()); });
    REQUIRE(lost.first == alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(camera->get_connected());

    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "get_control_value: SVB_ERROR_CAMERA_REMOVED");
}

// Rule 2 with decision 0020 rule 3: the body ends at the removal with no further read, Connected reads false, the
// session getters answer NotConnected with the SDK text, and the body closes the dead handle on its way out.
TEST_CASE("SVBONY Camera Driver - an exposure in flight when the camera goes fails and ends the body",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.remove_during_held_read();
    sdk.release_video_data();

    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }));  // the body's way out
    const int reads = sdk.call_count("get_video_data");
    CHECK_FALSE(camera->get_connected());
    CHECK(camera->get_link_fault() == "SVBGetVideoData: SVB_ERROR_CAMERA_REMOVED");
    for (const auto& member : std::vector<std::function<void()>>{
             [&] { static_cast<void>(camera->get_image_ready()); },
             [&] { static_cast<void>(camera->get_image_array()); },
             [&] { static_cast<void>(camera->get_camera_state()); },
         }) {
        const auto error = error_of(member);
        CHECK(error.first == alpacacore::AlpacaError::NotConnected);
        CHECK(error.second == "SVBGetVideoData: SVB_ERROR_CAMERA_REMOVED");
    }
    CHECK(sdk.call_count("get_video_data") == reads);  // no retry after the loss
    CHECK(reads == 1);
    CHECK(sdk.open_count() == 0);
}

// Rule 1 negatives: only NotConnected from a device call (the wrapper's CAMERA_REMOVED or CAMERA_CLOSED) is a loss.
// SVB_ERROR_INVALID_ID (InvalidValue), a generic error, a run of them past the staleness bound and a read timeout
// keep the link.
TEST_CASE("SVBONY Camera Driver - only a removal code is a lost link", "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);

    SECTION("an invalid-id error is not a loss") {
        sdk.fail_next_with("get_control_value", alpacacore::AlpacaError::InvalidValue,
                           "SVBGetControlValue: SVB_ERROR_INVALID_ID");
        require_alpaca_error([&] { static_cast<void>(camera->get_gain()); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("a generic SDK error is not a loss") {
        sdk.fail_next("get_control_value");
        require_alpaca_error([&] { static_cast<void>(camera->get_gain()); }, alpacacore::AlpacaError::DriverException);
    }
    SECTION("repeated failures past the staleness bound are not a loss") {
        for (int i = 0; i < 10; ++i) {
            sdk.fail_next("get_control_value");
            require_alpaca_error([&] { static_cast<void>(camera->get_gain()); },
                                 alpacacore::AlpacaError::DriverException);
        }
        clock.advance(alpacacore::util::kLinkStalenessBound + 1s);
    }
    SECTION("a frame-read timeout is not a loss") {
        sdk.timeout_next_video_data(3);
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
    }
    CHECK(camera->get_connected());
    CHECK(camera->get_link_fault().empty());
    CHECK(sdk.call_count("close_camera") == 0);
    CHECK(camera->get_gain() == 10);
}

// Rule 1: the driver's own NotConnected (a member called while disconnected) is not evidence and sets no fault.
TEST_CASE("SVBONY Camera Driver - the driver's own NotConnected is not a loss",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    require_alpaca_error([&] { static_cast<void>(camera->get_gain()); }, alpacacore::AlpacaError::NotConnected);
    CHECK(camera->get_link_fault().empty());
    camera->set_connected(true);
    camera->set_connected(false);
    const auto error = error_of([&] { static_cast<void>(camera->get_gain()); });
    CHECK(error.first == alpacacore::AlpacaError::NotConnected);
    CHECK(error.second == "Camera not connected");
    CHECK(camera->get_link_fault().empty());
    camera->set_connected(true);
    CHECK(camera->get_connected());
}

// Rule 4: only the client relinks; a Connect after a loss opens the camera afresh, the kept loss failure and the
// last exposure are gone, and an exposure runs.
TEST_CASE("SVBONY Camera Driver - a Connect after a loss reconnects and exposes",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.remove_during_held_read();
    sdk.release_video_data();
    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }));
    REQUIRE_FALSE(camera->get_connected());
    CHECK(sdk.call_count("open_camera") == 1);  // no autonomous reopen

    camera->set_connected(true);
    CHECK(camera->get_connected());
    CHECK(sdk.call_count("open_camera") == 2);
    CHECK(sdk.open_count() == 1);
    CHECK(camera->get_link_fault().empty());
    CHECK_FALSE(camera->get_image_ready());
    alpacacore::test::require_last_exposure_unset(*camera);
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

// Rule 4: the close of the dead handle (at the loss, with no exposure body running) that meets a removal error is
// logged and swallowed, the Disconnect of the lost camera completes and clears what the connect published, and the
// next Connect opens the camera.
TEST_CASE("SVBONY Camera Driver - a Disconnect of a lost camera completes when the close meets a removal error",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("close_camera");
    sdk.fail_with_removal("get_control_value");
    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_gain()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "get_control_value: SVB_ERROR_CAMERA_REMOVED");  // the loss, not the close
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(camera->get_device_firmware().has_value());  // what the connect read stays until the Disconnect

    camera->set_connected(false);
    CHECK_FALSE(camera->get_connected());
    CHECK(camera->get_link_fault().empty());
    CHECK_FALSE(camera->get_device_firmware().has_value());
    camera->set_connected(true);
    CHECK(camera->get_connected());
    CHECK(camera->get_gain() == 10);
}

// Rule 4: a camera pulled at idle answers no call until the client's Disconnect, whose own SDK stop and close then
// meet the removal codes. The Disconnect completes (the close's removal is logged and swallowed), and the next
// Connect opens the camera.
TEST_CASE("SVBONY Camera Driver - a Disconnect completes when its own close reports the camera removed",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("stop_video_capture");
    sdk.fail_with_removal("close_camera");

    const auto error = error_of([&] { camera->set_connected(false); });
    CHECK(error.first == 0);
    CHECK(error.second.empty());
    CHECK_FALSE(camera->get_connected());
    CHECK(camera->get_link_fault().empty());
    CHECK(sdk.call_count("close_camera") == 1);
    camera->set_connected(true);
    CHECK(camera->get_connected());
    CHECK(camera->get_gain() == 10);
}

// Rule 4 (#1289): with the link lost, a Disconnect queued against the client's Connect in flight still reaches the
// driver, so the reopened camera is closed again.
TEST_CASE("SVBONY Camera Driver - a Disconnect queued against a Connect in flight reaches the driver",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_with_removal("get_control_value");
    require_alpaca_error([&] { static_cast<void>(camera->get_gain()); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(camera->get_connected());

    std::atomic<bool> open_entered{false};
    std::atomic<bool> release_open{false};
    sdk.before_call = [&](const std::string& call) {
        if (call != "open_camera") return;
        open_entered = true;
        alpacacore::test::hold_until(release_open);
    };
    struct ReleaseOpenOnExit {
        std::atomic<bool>& release;
        ~ReleaseOpenOnExit() { release = true; }
    } release_on_exit{release_open};
    camera->connect();
    REQUIRE(alpacacore::test::wait_for_flag(open_entered));  // the relink is inside the SDK open
    camera->disconnect();
    release_open = true;
    REQUIRE(wait_until([&] { return !camera->get_connecting(); }, 5000ms));
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.call_count("open_camera") == 2);
    CHECK(sdk.open_count() == 0);
    CHECK(sdk.call_count("close_camera") == 2);  // the loss, then the queued Disconnect
    sdk.before_call = nullptr;
}

// Issue #2259: the supported bins are the connected camera's, so a disconnected bin write answers NotConnected, not
// "Bin value not supported" (the bin check ran before the connection check); a bin of 0 or less is InvalidValue before
// it. Both the never-connected driver and one after a Disconnect (which clears the camera info).
TEST_CASE("SVBONY Camera Driver - a disconnected bin write answers NotConnected", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    std::unique_ptr<alpacacore::CameraDriver> camera;
    SECTION("never connected") { camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk); }
    SECTION("after a Disconnect") {
        camera = svbony_connected_camera(sdk);
        camera->set_connected(false);
    }
    REQUIRE_FALSE(camera->get_connected());
    require_alpaca_error([&] { camera->set_bin_x(2); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { camera->set_bin_y(1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { camera->set_bin_x(0); }, alpacacore::AlpacaError::InvalidValue);
}

// Issue #2260 (decision 0020 rule 9): an AbortExposure that arrives while a StartExposure is reserved, waiting in the
// session behind a body the watchdog left in its read, is recorded and ends that start as it publishes: no second
// capture starts and no frame is served. SVBONY dropped it: abort_exposure returned when nothing was exposing, and the
// new exposure ran to its end.
TEST_CASE("SVBONY Camera Driver - an AbortExposure during a StartExposure still in flight is not dropped",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    clock.advance(16s);  // past exposure + 15 s: the watchdog fails the exposure; its body is still in the read
    REQUIRE(camera->get_camera_state() == alpacacore::CameraState::Idle);

    std::atomic<int> start_code{-1};
    std::thread starter([&] { start_code = error_of([&] { camera->start_exposure(0.001, true); }).first; });
    struct JoinStarter {
        std::thread& thread;
        alpacacore::test::FakeSVBSDK& sdk;
        ~JoinStarter() {
            sdk.release_video_data();
            if (thread.joinable()) thread.join();
        }
    } join_starter{starter, sdk};
    const bool start_waiting = clock.wait_for_waiter_thread(starter.get_id(), 2s);
    int abort_code = -1;
    if (start_waiting) {
        abort_code = error_of([&] { camera->abort_exposure(); }).first;  // the start window: nothing is Exposing
    }
    sdk.release_video_data();  // the earlier body returns; the waiting start goes on
    starter.join();
    REQUIRE(start_waiting);
    CHECK(abort_code == 0);
    CHECK(start_code.load() == 0);
    // The recorded abort ended the start as it published: Idle at once, no frame, no second capture.
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_of([&] { CHECK_FALSE(camera->get_image_ready()); }).first == 0);
    CHECK(sdk.call_count("start_video_capture") == 1);
}

// --- #2890: the members, refusals and failure paths no other case reaches, over the fake SDK ---------------------

namespace {

// A camera whose fake was edited before the connect (the driver reads the camera and its caps then).
std::unique_ptr<alpacacore::CameraDriver> svbony_camera_after(alpacacore::test::FakeSVBSDK& sdk,
                                                              const std::function<void()>& edit) {
    edit();
    return svbony_connected_camera(sdk);
}

}  // namespace

TEST_CASE("SVBONY Camera Driver - a camera that lists no bins answers MaxBinX and MaxBinY 1",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] { sdk.edit_camera([](auto& info) { info.supported_bins.clear(); }); });
    CHECK(camera->get_max_bin_x() == 1);
    CHECK(camera->get_max_bin_y() == 1);
    CHECK(camera->get_exposure_resolution() == 0.000001);
    CHECK(camera->get_image_array_variant() == "Int32");
    CHECK_FALSE(camera->get_has_shutter());
}

TEST_CASE("SVBONY Camera Driver - UniqueID is the serial once connected and an empty SDK version is absent",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    CHECK(camera->get_unique_id() == "SVBONY_SN_fake-17");
    CHECK(camera->get_pixel_size_y() == Catch::Approx(3.76));
    sdk.set_sdk_version("");
    CHECK_FALSE(camera->get_device_sdk_version().has_value());
}

TEST_CASE("SVBONY Camera Driver - an enumerate that fails at construction or on a Name refresh is tolerated",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.fail_next("enumerate_cameras");
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    CHECK_FALSE(camera->get_can_pulse_guide());  // the preload failed
    sdk.fail_next("enumerate_cameras");
    CHECK(camera->get_name() == "SVBONY Camera");  // the refresh failed too
    CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
    CHECK(camera->get_can_pulse_guide());
}

TEST_CASE("SVBONY Camera Driver - a connect tolerates failed default restore, warm-up, pixel-size and firmware calls",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.fail_next("restore_default_param");
    sdk.fail_next("set_control_value");  // the first warm-up write
    sdk.fail_next("get_sensor_pixel_size");
    sdk.fail_next("get_firmware_version");
    auto camera = svbony_connected_camera(sdk);
    CHECK_FALSE(camera->get_device_firmware().has_value());
    CHECK(camera->get_pixel_size_x() == Catch::Approx(3.76));  // the enumeration's
    CHECK(sdk.call_count("set_control_value") == 4);           // every writable control was still warmed up
    CHECK(camera->get_gain() == 10);
}

TEST_CASE("SVBONY Camera Driver - a connect that meets a non-Alpaca error is a DriverException and closes the camera",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    sdk.throw_next("get_serial_number", [] { throw std::runtime_error("serial read broke"); });
    sdk.fail_next("close_camera");  // the close after it fails too, and does not mask the reason
    const auto [code, text] = error_of([&] { camera->set_connected(true); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text == "Failed to configure SVBONY camera: serial read broke");
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.call_count("close_camera") == 1);
    camera->set_connected(true);
    CHECK(camera->get_connected());
}

TEST_CASE("SVBONY Camera Driver - a Disconnect whose close fails raises it and leaves the camera disconnected",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_next("close_camera");
    const auto [code, text] = error_of([&] { camera->set_connected(false); });
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text == "scripted one-shot SVBONY failure: close_camera");
    CHECK_FALSE(camera->get_connected());
    camera->set_connected(true);
    CHECK(camera->get_connected());
}

TEST_CASE("SVBONY Camera Driver - the destructor of a connected camera swallows a failed close",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_next("close_camera");
    camera.reset();  // must not throw out of the destructor
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.open_count() == 1);  // the fake kept the handle its failed close did not release
}

TEST_CASE("SVBONY Camera Driver - BayerOffset follows the sensor pattern and a mono or patternless sensor has none",
          "[svbony][camera][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBBayerPattern;
    using Info = alpacacore::test::FakeSVBSDK::CameraInfo;
    alpacacore::test::FakeSVBSDK sdk;
    const auto with_pattern = [&](SVBBayerPattern pattern) {
        return svbony_camera_after(sdk, [&] { sdk.edit_camera([&](Info& info) { info.bayer_pattern = pattern; }); });
    };
    SECTION("RG") {
        auto camera = with_pattern(SVBBayerPattern::RG);
        CHECK(std::pair{camera->get_bayer_offset_x(), camera->get_bayer_offset_y()} == std::pair{0, 0});
    }
    SECTION("BG") {
        auto camera = with_pattern(SVBBayerPattern::BG);
        CHECK(std::pair{camera->get_bayer_offset_x(), camera->get_bayer_offset_y()} == std::pair{1, 1});
    }
    SECTION("GR") {
        auto camera = with_pattern(SVBBayerPattern::GR);
        CHECK(std::pair{camera->get_bayer_offset_x(), camera->get_bayer_offset_y()} == std::pair{1, 0});
    }
    SECTION("GB") {
        auto camera = with_pattern(SVBBayerPattern::GB);
        CHECK(std::pair{camera->get_bayer_offset_x(), camera->get_bayer_offset_y()} == std::pair{0, 1});
    }
    SECTION("a mono sensor") {
        auto camera = svbony_camera_after(sdk, [&] { sdk.set_color_sensor(false); });
        require_alpaca_error([&] { (void)camera->get_bayer_offset_x(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        require_alpaca_error([&] { (void)camera->get_bayer_offset_y(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        CHECK(camera->get_sensor_type() == alpacacore::SensorType::Monochrome);
    }
    SECTION("a color sensor with no pattern") {
        auto camera = with_pattern(SVBBayerPattern::None);
        require_alpaca_error([&] { (void)camera->get_bayer_offset_x(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        require_alpaca_error([&] { (void)camera->get_sensor_type(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    }
}

TEST_CASE("SVBONY Camera Driver - Gain, Offset and Exposure ranges come from the caps; the lists are not implemented",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    CHECK(camera->get_gain_max() == 100);
    CHECK(camera->get_gain_min() == 0);
    CHECK(camera->get_offset_max() == 255);
    CHECK(camera->get_offset_min() == 0);
    CHECK(camera->get_exposure_max() == 10.0);
    CHECK(camera->get_exposure_min() == 0.000001);
    require_alpaca_error([&] { (void)camera->get_gains(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)camera->get_offsets(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(camera->get_offset() == 10);
    camera->set_offset(20);
    CHECK(camera->get_offset() == 20);
}

TEST_CASE("SVBONY Camera Driver - a Gain or Offset write out of range or to a read-only control is refused",
          "[svbony][camera][unit][fake-sdk]") {
    using Caps = alpacacore::test::FakeSVBSDK::ControlCaps;
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    SECTION("out of range") {
        auto camera = svbony_connected_camera(sdk);
        const int writes = sdk.call_count("set_control_value");
        require_alpaca_error([&] { camera->set_gain(101); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&] { camera->set_offset(256); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(sdk.call_count("set_control_value") == writes);
    }
    SECTION("read-only") {
        auto camera = svbony_camera_after(sdk, [&] {
            sdk.edit_controls([](std::vector<Caps>& caps) {
                for (auto& c : caps) {
                    if (c.type == SVBControlType::Gain || c.type == SVBControlType::Offset) c.is_writable = false;
                }
            });
        });
        const int writes = sdk.call_count("set_control_value");
        require_alpaca_error([&] { camera->set_gain(20); }, alpacacore::AlpacaError::InvalidOperation);
        require_alpaca_error([&] { camera->set_offset(20); }, alpacacore::AlpacaError::InvalidOperation);
        CHECK(sdk.call_count("set_control_value") == writes);
    }
}

TEST_CASE(
    "SVBONY Camera Driver - a control the camera lacks is not implemented and a refused read is a DriverException",
    "[svbony][camera][unit][fake-sdk]") {
    using Caps = alpacacore::test::FakeSVBSDK::ControlCaps;
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] {
        sdk.edit_controls([](std::vector<Caps>& caps) {
            std::erase_if(caps, [](const Caps& c) { return c.type == SVBControlType::Gain; });
        });
    });
    const auto missing = error_of([&] { (void)camera->get_gain(); });
    CHECK(missing.first == alpacacore::AlpacaError::NotImplemented);
    CHECK(missing.second == "Control not supported");

    sdk.refuse_next_value_read();
    const auto refused = error_of([&] { (void)camera->get_offset(); });
    CHECK(refused.first == alpacacore::AlpacaError::DriverException);
    CHECK(refused.second == "Failed to get control value");
    CHECK(camera->get_connected());
    CHECK(camera->get_offset() == 10);
}

TEST_CASE("SVBONY Camera Driver - FastReadout and ReadoutMode follow the FrameSpeedMode control",
          "[svbony][camera][unit][fake-sdk]") {
    using Caps = alpacacore::test::FakeSVBSDK::ControlCaps;
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    SECTION("with the control") {
        auto camera = svbony_connected_camera(sdk);
        CHECK_FALSE(camera->get_fast_readout());  // the SDK's 0
        CHECK(camera->get_readout_mode() == 0);
        CHECK(camera->get_readout_modes() == std::vector<std::string>{"Normal", "High Speed"});
        camera->set_readout_mode(1);
        CHECK(camera->get_fast_readout());  // the deferred write, before any exposure applies it
        CHECK(camera->get_readout_mode() == 1);
        require_alpaca_error([&] { camera->set_readout_mode(2); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("with a control that has no high speed") {
        auto camera = svbony_camera_after(sdk, [&] {
            sdk.edit_controls([](std::vector<Caps>& caps) {
                for (auto& c : caps) {
                    if (c.type == SVBControlType::FrameSpeedMode) c.max_value = 1;
                }
            });
        });
        require_alpaca_error([&] { camera->set_fast_readout(true); }, alpacacore::AlpacaError::InvalidValue);
        CHECK_FALSE(camera->get_fast_readout());
    }
    SECTION("without the control") {
        auto camera = svbony_camera_after(sdk, [&] {
            sdk.edit_controls([](std::vector<Caps>& caps) {
                std::erase_if(caps, [](const Caps& c) { return c.type == SVBControlType::FrameSpeedMode; });
            });
        });
        CHECK(camera->get_readout_mode() == 0);
        CHECK(camera->get_readout_modes() == std::vector<std::string>{"Normal"});
        camera->set_readout_mode(0);
        require_alpaca_error([&] { camera->set_readout_mode(1); }, alpacacore::AlpacaError::NotImplemented);
    }
}

TEST_CASE("SVBONY Camera Driver - BinY bins both axes and an unchanged bin or start changes no geometry",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_bin_y(2);
    CHECK(camera->get_bin_x() == 2);
    CHECK(camera->get_num_x() == 8);
    CHECK(camera->get_num_y() == 4);
    camera->set_num_x(4);
    camera->set_bin_x(2);  // unchanged: NumX keeps the 4 a new bin would reset to 8
    CHECK(camera->get_num_x() == 4);

    camera->set_start_x(2);
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    const int roi_writes = sdk.call_count("set_roi_format");
    camera->set_start_x(2);  // unchanged: the next exposure has no ROI to apply
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
    CHECK(sdk.call_count("set_roi_format") == roi_writes);
}

TEST_CASE("SVBONY Camera Driver - a sensor too small for the ROI divisors refuses StartExposure with InvalidValue",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    SECTION("narrower than 8 pixels at connect") {
        auto camera = svbony_camera_after(sdk, [&] { sdk.set_sensor_size(4, 8); });
        require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("narrower than 8 pixels after a NumY write") {
        auto camera = svbony_camera_after(sdk, [&] { sdk.set_sensor_size(4, 8); });
        camera->set_num_y(4);
        require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("no pixel left after a bin") {
        auto camera = svbony_camera_after(sdk, [&] { sdk.set_sensor_size(1, 8); });
        camera->set_bin_x(2);
        CHECK(camera->get_num_x() == 0);
        require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(sdk.call_count("start_video_capture") == 0);
}

TEST_CASE("SVBONY Camera Driver - a frame larger than the SDK buffer-size range fails before any buffer is sized",
          "[svbony][camera][unit][fake-sdk]") {
    using Info = alpacacore::test::FakeSVBSDK::CameraInfo;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] {
        sdk.edit_camera([](Info& info) {
            info.max_width = 2147483640;  // 2^31 - 8 square, 3 bytes a pixel: more bytes than a long holds
            info.max_height = 2147483640;
            info.supported_formats = {alpacacore::vendor::svbony::SVBImageType::Rgb24};
        });
    });
    camera->start_exposure(0.001, true);
    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text == "Camera returned invalid image data: SVBONY frame storage exceeds SDK buffer-size range");
    CHECK(sdk.call_count("start_video_capture") == 0);
}

TEST_CASE("SVBONY Camera Driver - PulseGuide refuses a bad direction or duration and maps each direction",
          "[svbony][camera][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBGuideDirection;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    require_alpaca_error([&] { camera->pulse_guide(4, 10); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { camera->pulse_guide(-1, 10); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { camera->pulse_guide(0, 0); }, alpacacore::AlpacaError::InvalidValue);
    for (int direction = 0; direction < 4; ++direction) {
        camera->pulse_guide(direction, 10);
        REQUIRE(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    }
    const auto pulses = sdk.pulses();
    REQUIRE(pulses.size() == 4);
    CHECK(pulses[0].direction == SVBGuideDirection::North);
    CHECK(pulses[1].direction == SVBGuideDirection::South);
    CHECK(pulses[2].direction == SVBGuideDirection::East);
    CHECK(pulses[3].direction == SVBGuideDirection::West);
}

// A camera whose SVBGetCameraPropertyEx reports no pulse guide (bSupportPulseGuide false, as on the SC571CC):
// CanPulseGuide reads false, a valid pulse is NotImplemented and nothing reaches the SDK
// (#2942).
TEST_CASE("SVBONY Camera Driver - PulseGuide on a camera without guiding support is NotImplemented",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.edit_camera([](auto& info) { info.supports_pulse_guide = false; });
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    alpacacore::test::check_portless_camera_pulse_guide(*camera);
    CHECK_FALSE(camera->get_can_pulse_guide());
    const auto [code, text] = error_of([&] { camera->pulse_guide(0, 100); });
    CHECK(code == alpacacore::AlpacaError::NotImplemented);
    CHECK(text == "Pulse guide not supported");
    require_alpaca_error([&] { camera->pulse_guide(4, 0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("pulse_guide") == 0);
}

TEST_CASE("SVBONY Camera Driver - IsPulseGuiding without a guide port is not implemented",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.edit_camera([](auto& info) { info.supports_pulse_guide = false; });
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

TEST_CASE("SVBONY Camera Driver - a pulse failure that is no AlpacaException is raised as a DriverException",
          "[svbony][camera][unit][fake-sdk][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    const auto raised_after = [&](std::function<void()> thrower) {
        sdk.throw_next("pulse_guide", std::move(thrower));
        camera->pulse_guide(0, 10);
        std::pair<int, std::string> raised{0, ""};
        REQUIRE(wait_until([&] {
            raised = error_of([&] { static_cast<void>(camera->get_is_pulse_guiding()); });
            return raised.first != 0;
        }));
        return raised;
    };
    CHECK(raised_after([] { throw std::runtime_error("guide port broke"); }) ==
          std::pair<int, std::string>{alpacacore::AlpacaError::DriverException, "guide port broke"});
    CHECK(raised_after([] { throw 7; }) == std::pair<int, std::string>{alpacacore::AlpacaError::DriverException,
                                                                       "SVBONY pulse guide failed: non-std exception"});
    CHECK(camera->get_connected());
}

TEST_CASE("SVBONY Camera Driver - a PulseGuide whose drain cannot start changes nothing",
          "[svbony][camera][unit][fake-sdk][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    alpacacore::vendor::svbony::seams_for_testing(*camera).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK(error_of([&] { camera->pulse_guide(0, 10); }).first == alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(camera->get_is_pulse_guiding());

    alpacacore::vendor::svbony::seams_for_testing(*camera).pulse_spawn.set(
        [](std::function<void()> fn) { return std::thread(std::move(fn)); });
    camera->pulse_guide(1, 10);
    REQUIRE(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    const auto pulses = sdk.pulses();
    REQUIRE(pulses.size() == 1);  // the refused pulse was dropped, not queued
    CHECK(pulses[0].direction == alpacacore::vendor::svbony::SVBGuideDirection::South);
}

// Decision 0009 rule 3: a loss is applied once. The exposure body's removal, on the link a getter already lost,
// keeps the getter's reason, and the body closes the dead handle on its way out.
TEST_CASE("SVBONY Camera Driver - a second removal on a lost link keeps the first reason",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.fail_with_removal("get_control_value");
    CHECK(error_of([&] { (void)camera->get_gain(); }).first == alpacacore::AlpacaError::NotConnected);
    CHECK(sdk.call_count("close_camera") == 0);  // the body is still in its read

    sdk.remove_during_held_read();
    sdk.release_video_data();
    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }));
    CHECK(camera->get_link_fault() == "get_control_value: SVB_ERROR_CAMERA_REMOVED");
    CHECK(sdk.open_count() == 0);
}

// The close a lost-link exposure body makes on its way out runs in a destructor, which must not throw: a close that
// throws what is no std::exception is swallowed there, and the Disconnect of the lost camera completes.
TEST_CASE("SVBONY Camera Driver - an exposure body's close that throws a non-std exception is swallowed",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.throw_next("close_camera", [] { throw 7; });
    sdk.remove_during_held_read();
    sdk.release_video_data();
    REQUIRE(wait_until([&] { return sdk.call_count("close_camera") == 1; }));
    CHECK_FALSE(camera->get_connected());
    camera->set_connected(false);
    CHECK(camera->get_link_fault().empty());
    CHECK(sdk.call_count("close_camera") == 1);  // the body exchanged the handle out; nothing is left to close
}

TEST_CASE("SVBONY Camera Driver - SetCCDTemperature writes tenths and refuses a setpoint no long holds",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    // InvalidValue before the connection check: 1e300 C passes the static bounds (none) but not the long register.
    require_alpaca_error([&] { camera->set_set_ccd_temperature(1e300); }, alpacacore::AlpacaError::InvalidValue);
    camera->set_connected(true);
    camera->set_set_ccd_temperature(-10.0);
    CHECK(camera->get_set_ccd_temperature() == -10.0);
    require_alpaca_error([&] { camera->set_set_ccd_temperature(-1e300); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("SVBONY Camera Driver - SubExposureDuration is not implemented once connected",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    require_alpaca_error([&] { (void)camera->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { camera->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotImplemented);
}

// --- #2959: the mutants a Mull run on the SVBONY driver left alive ---------------------------------------------

namespace {

// Loses the link of a connected camera at idle: the getter's removal closes the handle at once.
void lose_link(alpacacore::CameraDriver& camera, alpacacore::test::FakeSVBSDK& sdk) {
    sdk.fail_with_removal("get_control_value");
    require_alpaca_error([&] { static_cast<void>(camera.get_gain()); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(camera.get_connected());
}

// Holds the first call of each named fake method on its own flag until released; later calls pass.
struct HoldFirstCall {
    struct Hold {
        std::atomic<bool> entered{false};
        std::atomic<bool> release{false};
        std::atomic<bool> used{false};
    };
    std::map<std::string, Hold> holds;
    explicit HoldFirstCall(const std::vector<std::string>& methods) {
        for (const auto& m : methods) holds[m];
    }
    void operator()(const std::string& call) {
        auto it = holds.find(call);
        if (it == holds.end() || it->second.used.exchange(true)) return;
        it->second.entered = true;
        alpacacore::test::hold_until(it->second.release);
    }
    void release_all() {
        for (auto& [name, hold] : holds) hold.release = true;
    }
};

}  // namespace

// Falsified by: svbony_camera_driver.cpp:69 the std::replace_if call in printable() is removed (the raw newline and
// ESC reach LinkFault and the NotConnected text).
TEST_CASE("SVBONY Camera Driver - a loss reason with control characters reaches LinkFault printable",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.fail_next_with("get_control_value", alpacacore::AlpacaError::NotConnected, "gone\n\x1b[31m");
    const auto [code, text] = error_of([&] { static_cast<void>(camera->get_gain()); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(text == "gone??[31m");
    CHECK(camera->get_link_fault() == "gone??[31m");
    alpacacore::test::check_camera_static_reads_not_connected(*camera);
}

// Falsified by: svbony_camera_driver.cpp:121 `opened_.load()` in the destructor reads false (the lost camera whose
// cancelled drain left the handle is never closed).
TEST_CASE("SVBONY Camera Driver - destroying a camera lost during a pulse closes the handle the pulse kept",
          "[svbony][camera][unit][fake-sdk][taskclock][link][issue2748]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> destroyed{false};
    PulseCaseCleanup cleanup{clock, {}, {&destroyed}};
    camera->pulse_guide(0, 2000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));  // the drain is inside SVBPulseGuide
    lose_link(*camera, sdk);
    REQUIRE(sdk.call_count("close_camera") == 0);  // the pulse still runs on the id

    cleanup.threads.emplace_back([&] {
        camera.reset();
        destroyed = true;
    });
    CHECK_FALSE(wait_until([&] { return destroyed.load(); }, 300ms));  // the destructor waits for the pulse
    clock.advance(2000ms);
    REQUIRE(wait_until([&] { return destroyed.load(); }));
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.open_count() == 0);
}

// Falsified by: svbony_camera_driver.cpp:139 `camera_info_.name.empty()` reads false (an empty SDK name gives
// "SVBONY " instead of the fallback).
TEST_CASE("SVBONY Camera Driver - an empty SDK camera name falls back to SVBONY Camera",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.set_camera_name("");
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    CHECK(camera->get_name() == "SVBONY Camera");
}

// Falsified by: svbony_camera_driver.cpp:230 `opened_.load()` in `held` reads true (a redundant Disconnect runs the
// full teardown and wipes the camera info the constructor read).
TEST_CASE("SVBONY Camera Driver - a redundant Disconnect keeps the camera info read at construction",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    REQUIRE(camera->get_can_pulse_guide());
    camera->set_connected(false);
    CHECK(camera->get_can_pulse_guide());
    CHECK(sdk.call_count("stop_video_capture") == 0);
}

// Falsified by: svbony_camera_driver.cpp:264 ClearInFlight's `flag.store(false)` is removed (also :445 the
// Disconnect's `opened_.store(false)` removed): the name refresh never runs again after a Disconnect.
TEST_CASE("SVBONY Camera Driver - a Name read after a Disconnect refreshes from the SDK",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_connected(false);
    sdk.set_camera_name("Other");
    CHECK(camera->get_name() == "SVBONY Other");
}

// Falsified by: svbony_camera_driver.cpp:280 the reconnect's `opened_.store(false)` is removed (a failed reopen after
// a loss leaves opened_ true and the name refresh stays off).
TEST_CASE("SVBONY Camera Driver - a reconnect after a loss whose open fails lets the Name refresh again",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    lose_link(*camera, sdk);
    sdk.fail_next("open_camera");
    require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(camera->get_connected());
    sdk.set_camera_name("Other");
    CHECK(camera->get_name() == "SVBONY Other");
}

// Falsified by: svbony_camera_driver.cpp:332 `%` aligns the height up instead of down (`-` replaced with `+`: an odd
// height asks the SDK for one row past the sensor and the connect fails).
TEST_CASE("SVBONY Camera Driver - an odd sensor size connects with the ROI aligned down",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] { sdk.set_sensor_size(17, 9); });
    CHECK(camera->get_camera_x_size() == 17);
    CHECK(camera->get_camera_y_size() == 9);
    CHECK(sdk.call_count("set_roi_format") == 1);
}

// Falsified by: svbony_camera_driver.cpp:333 `roi_height > 0` becomes `>=` (the connect sends a 0-row ROI and fails);
// also :1608 `roi_height_effective_ <= 0` becomes `<` (StartExposure accepts the 0-row ROI).
TEST_CASE("SVBONY Camera Driver - a one-row sensor connects without an ROI and refuses StartExposure",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] { sdk.set_sensor_size(16, 1); });
    CHECK(sdk.call_count("set_roi_format") == 0);
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("start_video_capture") == 0);
}

// Falsified by: svbony_camera_driver.cpp:416 the Connect's `record_capture_stop_locked(false)` is removed (an
// unconfirmed stop from before the loss still refuses the settings after the reconnect).
TEST_CASE("SVBONY Camera Driver - a reconnect after a loss clears an unconfirmed capture stop",
          "[svbony][camera][unit][fake-sdk][link][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);
    sdk.release_video_data();
    // The abort's stop, then the body's own stop and its retry on the way out: all three fail.
    REQUIRE(wait_until([&] { return sdk.call_count("stop_video_capture") >= 3; }));
    sdk.set_persistent_failure("stop_video_capture", false);
    REQUIRE(error_of([&] { camera->set_gain(20); }).second.find("not confirmed") != std::string::npos);

    lose_link(*camera, sdk);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    CHECK(error_of([&] { camera->set_gain(20); }).second.empty());
    CHECK(camera->get_gain() == 20);
}

// Falsified by: svbony_camera_driver.cpp:438 the Disconnect's `control_caps_.clear()` is removed (also :439
// `serial_number_.clear()` removed: UniqueID keeps the serial form).
TEST_CASE("SVBONY Camera Driver - a Disconnect clears the capabilities and the serial UniqueID",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = svbony_connected_camera(sdk);
    REQUIRE(camera->get_can_get_cooler_power());
    REQUIRE(camera->get_can_fast_readout());
    REQUIRE(camera->get_can_set_ccd_temperature());
    REQUIRE(camera->get_unique_id() == "SVBONY_SN_fake-17");
    camera->set_connected(false);
    CHECK_FALSE(camera->get_can_get_cooler_power());
    CHECK_FALSE(camera->get_can_fast_readout());
    CHECK_FALSE(camera->get_can_set_ccd_temperature());
    CHECK(camera->get_unique_id() == "SVBONY_0");
}

// Falsified by: svbony_camera_driver.cpp:457 `open_id_.load()` replaced with 42 (also with 0): the Disconnect of a
// lost camera whose handle is already closed sends a capture stop.
TEST_CASE("SVBONY Camera Driver - the Disconnect of a lost camera already closed sends no capture stop",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    lose_link(*camera, sdk);
    REQUIRE(sdk.call_count("close_camera") == 1);
    const int stops = sdk.call_count("stop_video_capture");
    camera->set_connected(false);
    CHECK(sdk.call_count("stop_video_capture") == stops);
    CHECK(sdk.call_count("close_camera") == 1);
}

// Falsified by: svbony_camera_driver.cpp:458 `close_id < 0` becomes `<=` (also :1484 `id < 0` in release_open() becomes
// `<=`): a camera with SDK id 0 is never closed.
TEST_CASE("SVBONY Camera Driver - a camera with SDK id 0 is closed by the Disconnect",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] { sdk.edit_camera([](auto& info) { info.camera_id = 0; }); });
    camera->set_connected(false);
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.open_count() == 0);
}

// Falsified by: svbony_camera_driver.cpp:545 `can_get_control(FrameSpeedMode)` replaced with true (also :558
// `can_get_control(TargetTemperature)` replaced with true, or with false for the cooled camera).
TEST_CASE("SVBONY Camera Driver - CanFastReadout and CanSetCCDTemperature follow the caps",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    SECTION("disconnected") {
        auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
        CHECK_FALSE(camera->get_can_fast_readout());
        CHECK_FALSE(camera->get_can_set_ccd_temperature());
    }
    SECTION("connected without a cooler") {
        auto camera = svbony_connected_camera(sdk);
        CHECK_FALSE(camera->get_can_set_ccd_temperature());
    }
    SECTION("connected with a cooler") {
        sdk.add_cooler_controls();
        auto camera = svbony_connected_camera(sdk);
        CHECK(camera->get_can_set_ccd_temperature());
    }
}

// Falsified by: svbony_camera_driver.cpp:565 the CurrentTemperature read replaced with 42 (also with 0, the value
// initialised to 42, and :567 `/ 10.0` replaced with `* 10.0`).
TEST_CASE("SVBONY Camera Driver - CCDTemperature is the SDK value in tenths of a degree",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    CHECK(camera->get_ccd_temperature() == Catch::Approx(25.0));
}

// Falsified by: svbony_camera_driver.cpp:572 `can_get_control(CoolerEnable)` replaced with true (also :583 the same in
// set_cooler_on, and :593 `can_get_control(CoolerPower)` replaced with true): the generic caps text replaces the
// driver's own.
TEST_CASE("SVBONY Camera Driver - the cooler members of an uncooled camera say why",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    const auto on = error_of([&] { static_cast<void>(camera->get_cooler_on()); });
    CHECK(on.first == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(on.second == "This SVBONY camera has no cooler");
    const auto set_on = error_of([&] { camera->set_cooler_on(true); });
    CHECK(set_on.first == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(set_on.second == "This SVBONY camera has no cooler");
    const auto power = error_of([&] { static_cast<void>(camera->get_cooler_power()); });
    CHECK(power.first == alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(power.second == "This SVBONY camera cannot report cooler power");
}

// Falsified by: svbony_camera_driver.cpp:577 the CoolerEnable read replaced with 42 (also its value initialised to 42;
// :598 the CoolerPower read replaced with 0; :1807 `value < caps.min_value` becomes `<=`, refusing CoolerOn=false).
TEST_CASE("SVBONY Camera Driver - CoolerOn and CoolerPower read the SDK values", "[svbony][camera][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = svbony_connected_camera(sdk);
    CHECK_FALSE(camera->get_cooler_on());
    camera->set_cooler_on(true);
    CHECK(camera->get_cooler_on());
    camera->set_cooler_on(false);
    CHECK_FALSE(camera->get_cooler_on());
    sdk.set_control_value(17, SVBControlType::CoolerPower, 37, false);
    CHECK(camera->get_cooler_power() == 37.0);
}

// Falsified by: svbony_camera_driver.cpp:636 the FrameSpeedMode read replaced with 42 (also with 0, or its value
// initialised to 42): an SDK value of 2 with nothing pending reads as not fast.
TEST_CASE("SVBONY Camera Driver - FastReadout reads a high speed the SDK already holds",
          "[svbony][camera][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    sdk.set_control_value(17, SVBControlType::FrameSpeedMode, 2, false);
    CHECK(camera->get_fast_readout());
    CHECK(camera->get_readout_mode() == 1);
}

// Falsified by: svbony_camera_driver.cpp:648 `desired < caps.min_value` becomes `<=` (ReadoutMode 0, the cap's
// minimum, is refused).
TEST_CASE("SVBONY Camera Driver - ReadoutMode goes back to normal after high speed",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_readout_mode(1);
    camera->set_readout_mode(0);
    CHECK(camera->get_readout_mode() == 0);
    camera->set_fast_readout(false);
    CHECK_FALSE(camera->get_fast_readout());
}

// Falsified by: svbony_camera_driver.cpp:756 `bit_depth <= 0` becomes `<` (a camera that reports no bit depth reads
// MaxADU 255 for an 8-bit format).
TEST_CASE("SVBONY Camera Driver - MaxADU is 0 for a camera that reports no bit depth",
          "[svbony][camera][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBImageType;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_after(sdk, [&] {
        sdk.edit_camera([](auto& info) {
            info.bit_depth = 0;
            info.supported_formats = {SVBImageType::Raw8};
        });
    });
    CHECK(camera->get_max_adu() == 0);
}

// Falsified by: svbony_camera_driver.cpp:895 the `util::check_ccd_setpoint()` call is removed (a NaN setpoint gets the
// driver's range text, not the shared one); also :898 `<` becomes `<=` and :899 `>=` becomes `>` at the long
// register's edges, and :899 the long maximum replaced with 42 (20 C is refused).
TEST_CASE("SVBONY Camera Driver - SetCCDTemperature checks the setpoint and the long register edges",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.add_cooler_controls();
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    const auto nan = error_of([&] { camera->set_set_ccd_temperature(std::numeric_limits<double>::quiet_NaN()); });
    CHECK(nan.first == alpacacore::AlpacaError::InvalidValue);
    CHECK(nan.second == alpacacore::util::CameraRequestTexts{}.setpoint_not_finite);

    // tenths of exactly -2^63 fit a long; tenths of exactly 2^63 do not.
    const double edge = 922337203685477632.0;
    REQUIRE(edge * 10.0 == std::ldexp(1.0, 63));
    require_alpaca_error([&] { camera->set_set_ccd_temperature(-edge); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { camera->set_set_ccd_temperature(edge); }, alpacacore::AlpacaError::InvalidValue);

    camera->set_connected(true);
    camera->set_set_ccd_temperature(20.0);
    CHECK(camera->get_set_ccd_temperature() == 20.0);
}

// Falsified by: svbony_camera_driver.cpp:947 `exposing` assigned true (also `state == CameraState::Download` becomes
// `!=`): an idle AbortExposure sends an SDK capture stop.
TEST_CASE("SVBONY Camera Driver - an idle AbortExposure sends no capture stop",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    const int stops = sdk.call_count("stop_video_capture");
    camera->abort_exposure();
    CHECK(sdk.call_count("stop_video_capture") == stops);
}

// Falsified by: svbony_camera_driver.cpp:959 AbortExposure's `record_capture_stop_locked(true)` is removed (until the
// body returns, a settings write meets the busy session instead of the unconfirmed stop).
TEST_CASE("SVBONY Camera Driver - a settings write right after a failed AbortExposure names the unconfirmed stop",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);
    const auto refused = error_of([&] { camera->set_gain(30); });  // the body is still in its held read
    CHECK(refused.first == alpacacore::AlpacaError::DriverException);
    CHECK(refused.second ==
          "SVBONY capture stop was not confirmed; retry AbortExposure or disconnect and reconnect before changing "
          "settings");
}

// Issue #3371. The body's own capture stop works, but its result lands after an AbortExposure could not confirm its
// later stop: the newer result stands.
// Falsified by: svbony_camera_driver.cpp record_body_capture_stop_locked() without its `capture_stop_epoch_ == seen`
// test (the body's older result clears the unconfirmed stop and the next StartExposure is accepted)
TEST_CASE("SVBONY Camera Driver - a body's capture stop does not clear a later AbortExposure's unconfirmed stop",
          "[svbony][camera][unit][fake-sdk][capture-session][issue3371]") {
    alpacacore::test::FakeSVBSDK sdk;
    alpacacore::test::Latch body_stop;
    std::atomic<bool> fail_abort{true};
    std::atomic<bool> body_ended{false};
    const auto test_thread = std::this_thread::get_id();
    sdk.before_call = [&](const std::string& call) {
        if (call != "stop_video_capture") return;
        if (std::this_thread::get_id() == test_thread) {
            if (!fail_abort) return;
            throw alpacacore::AlpacaException("scripted SVBONY stop failure", alpacacore::AlpacaError::DriverException);
        }
        // Thread exit, not the stop's return, proves the body recorded its result.
        struct ExitSignal {
            std::atomic<bool>& flag;
            ~ExitSignal() { flag = true; }
        };
        thread_local ExitSignal signal{body_ended};
        body_stop.block();
    };
    auto camera = svbony_connected_camera(sdk);
    alpacacore::test::ReleaseLatchOnExit release{body_stop};
    camera->start_exposure(0.001, true);
    REQUIRE(body_stop.wait_entered());

    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);
    body_stop.release();
    REQUIRE(wait_until([&] { return body_ended.load(); }));
    const auto refused = error_of([&] { camera->start_exposure(0.001, true); });
    CHECK(refused.first == alpacacore::AlpacaError::DriverException);
    CHECK(refused.second.find("capture stop was not confirmed") != std::string::npos);

    fail_abort = false;
    camera->abort_exposure();  // retries the stop the camera could not confirm
    camera->start_exposure(0.001, true);
    wait_ready(*camera);
}

// Falsified by: svbony_camera_driver.cpp:984 `duration > kDefaultMaxPulseGuideMs` becomes `>=` (a pulse of exactly the
// bound is refused).
TEST_CASE("SVBONY Camera Driver - a PulseGuide of exactly the bound is sent",
          "[svbony][camera][unit][fake-sdk][issue2735]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs);
    REQUIRE(wait_until([&] { return !camera->get_is_pulse_guiding(); }));
    const auto pulses = sdk.pulses();
    REQUIRE(pulses.size() == 1);
    CHECK(pulses[0].duration_ms == alpacacore::kDefaultMaxPulseGuideMs);
}

// Falsified by: svbony_camera_driver.cpp:1072 the body's `on_link()` call replaced with true for the bool
// FrameSpeedMode read (the speed reads 0 and the write back to normal is skipped); also replaced with false (every
// exposure writes FrameSpeedMode even when the SDK already holds the value).
TEST_CASE("SVBONY Camera Driver - an exposure writes FrameSpeedMode only when the SDK holds another value",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    SECTION("high speed, then back to normal") {
        camera->set_readout_mode(1);
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        REQUIRE(camera->get_fast_readout());
        camera->set_readout_mode(0);
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK_FALSE(camera->get_fast_readout());  // the SDK value
    }
    SECTION("a pending value the SDK already holds") {
        camera->set_readout_mode(1);
        camera->set_readout_mode(0);
        const int writes = sdk.call_count("set_control_value.FrameSpeedMode");
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK(sdk.call_count("set_control_value.FrameSpeedMode") == writes);
    }
}

// Falsified by: svbony_camera_driver.cpp:1104 `need_speed_update` assigned true (also :1132 `frame_speed_dirty_`
// assigned true, so it never clears): an exposure with no speed change reads FrameSpeedMode.
TEST_CASE("SVBONY Camera Driver - an exposure with no pending speed reads no FrameSpeedMode",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    SECTION("never changed") {
        const int reads = sdk.call_count("get_control_value");
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK(sdk.call_count("get_control_value") == reads);
    }
    SECTION("applied by the exposure before") {
        camera->set_readout_mode(1);
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        const int reads = sdk.call_count("get_control_value");
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK(sdk.call_count("get_control_value") == reads);
    }
}

// Falsified by: svbony_camera_driver.cpp:1116 `roi_applied` assigned false (also :1130 `speed_applied` assigned false):
// a body that applied its deferred write and then failed marks it dirty again.
TEST_CASE("SVBONY Camera Driver - a failed exposure does not re-apply the deferred writes it applied",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    SECTION("the ROI") {
        camera->set_num_x(8);
        sdk.fail_next("get_video_data");
        camera->start_exposure(0.001, true);
        REQUIRE(wait_for_raise(*camera).first == alpacacore::AlpacaError::DriverException);
        const int writes = sdk.call_count("set_roi_format");
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK(sdk.call_count("set_roi_format") == writes);
    }
    SECTION("the frame speed") {
        camera->set_readout_mode(1);
        sdk.fail_next("get_video_data");
        camera->start_exposure(0.001, true);
        REQUIRE(wait_for_raise(*camera).first == alpacacore::AlpacaError::DriverException);
        const int reads = sdk.call_count("get_control_value");
        camera->start_exposure(0.001, true);
        wait_ready(*camera);
        CHECK(sdk.call_count("get_control_value") == reads);
    }
}

// Falsified by: svbony_camera_driver.cpp:1182 `INT_MAX - 10000L` becomes `+` (the frame deadline of a 24.8-day
// exposure wraps to 10 s); also :1183 the saturated `std::numeric_limits<int>::max()` replaced with 42 or 0.
TEST_CASE("SVBONY Camera Driver - the frame deadline of a very long exposure saturates",
          "[svbony][camera][unit][fake-sdk][taskclock][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    sdk.set_exposure_max(std::chrono::microseconds(2'200'000'000'000));
    auto camera = svbony_camera_on_clock(sdk, clock);
    ReleaseReadOnExit release{sdk};
    sdk.timeout_video_data();
    camera->start_exposure((std::numeric_limits<int>::max() - 5000) / 1000.0, true);
    REQUIRE(sdk.wait_for_completed_video_data(1, 5s));
    clock.advance(11s);
    const int reads = sdk.completed_video_data_reads();
    REQUIRE(sdk.wait_for_completed_video_data(reads + 2, 5s));  // the body went round its loop after the advance
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(error_of([&] { static_cast<void>(camera->get_image_ready()); }).first == 0);
    camera->abort_exposure();
}

// Falsified by: svbony_camera_driver.cpp:1203 `capture_stopped` assigned false (a no-frame failure after a confirmed
// stop sends a second stop).
TEST_CASE("SVBONY Camera Driver - an exposure with no frame stops the capture once",
          "[svbony][camera][unit][fake-sdk][taskclock][capture-session]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_on_clock(sdk, clock);
    sdk.timeout_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_completed_video_data(1, 5s));
    clock.advance(11s);  // past the 10 s frame deadline, short of the watchdog
    const auto [code, text] = wait_for_raise(*camera);
    CHECK(code == alpacacore::AlpacaError::DriverException);
    CHECK(text == "SVBONY camera did not deliver a frame before the timeout");
    CHECK(sdk.call_count("stop_video_capture") == 1);
}

// Falsified by: svbony_camera_driver.cpp:1443 note_loss()'s `session_.fail(reason)` is removed (the body keeps polling
// to its own deadline before it closes the lost handle).
TEST_CASE("SVBONY Camera Driver - a loss a getter finds during an exposure ends the body at once",
          "[svbony][camera][unit][fake-sdk][link][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.timeout_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.call_count("get_video_data") >= 1; }));
    lose_link(*camera, sdk);
    CHECK(wait_until([&] { return sdk.call_count("close_camera") == 1; }, 3s));
}

// Falsified by: svbony_camera_driver.cpp:1505 `open_id_.load()` replaced with 42 (also with 0, and :1506 `id >= 0`
// becomes `>` for a camera with SDK id 0): the pre-join stop misses the held read and the Disconnect waits it out.
TEST_CASE("SVBONY Camera Driver - a Disconnect during a frame read stops the capture before it joins",
          "[svbony][camera][unit][fake-sdk][capture-session]") {
    alpacacore::test::FakeSVBSDK sdk;
    SECTION("SDK id 17") {}
    SECTION("SDK id 0") {
        sdk.edit_camera([](auto& info) { info.camera_id = 0; });
    }
    auto camera = svbony_connected_camera(sdk);
    ReleaseReadOnExit release{sdk};
    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    std::atomic<bool> disconnected{false};
    std::thread disconnector([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(false); }));
        disconnected = true;
    });
    const bool quick = wait_until([&] { return disconnected.load(); }, 2s);
    sdk.release_video_data();
    disconnector.join();
    CHECK(quick);
    CHECK(sdk.open_count() == 0);
}

// Falsified by: svbony_camera_driver.cpp:1581 close_pulses()'s `pulses_open_` assigned true (a PulseGuide while a
// Disconnect waits for the pulse in the SDK is queued and returns success).
TEST_CASE("SVBONY Camera Driver - a PulseGuide while a Disconnect waits for the pulse is NotConnected",
          "[svbony][camera][unit][fake-sdk][taskclock][issue2735]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_camera_with_timed_pulses(sdk, clock);
    std::atomic<bool> disconnected{false};
    PulseCaseCleanup cleanup{clock, {}, {&disconnected}};
    camera->pulse_guide(1, 2000);
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    cleanup.threads.emplace_back([&] {
        static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(false); }));
        disconnected = true;
    });
    REQUIRE_FALSE(wait_until([&] { return disconnected.load(); }, 300ms));  // waits for the pulse in the SDK
    require_alpaca_error([&] { camera->pulse_guide(2, 10); }, alpacacore::AlpacaError::NotConnected);
    clock.advance(2000ms);
    REQUIRE(wait_until([&] { return disconnected.load(); }));
    CHECK(sdk.call_count("pulse_guide") == 1);
}

// Falsified by: svbony_camera_driver.cpp:1613 `max_width / bin_x_` becomes `*` (also `max_height / bin_y_`): at bin 2 a
// frame past the binned sensor edge is accepted.
TEST_CASE("SVBONY Camera Driver - at bin 2 a frame past the binned sensor edge is refused",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_bin_x(2);
    REQUIRE(camera->get_num_x() == 8);
    REQUIRE(camera->get_num_y() == 4);
    SECTION("width") {
        camera->set_num_x(4);
        camera->set_start_x(6);
    }
    SECTION("height") { camera->set_start_y(1); }
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("start_video_capture") == 0);
}

// Falsified by: svbony_camera_driver.cpp:1667 `camera_index_ >= cameras.size()` becomes `>` (the index one past the
// last camera reads beyond the list).
TEST_CASE("SVBONY Camera Driver - a camera index equal to the camera count is InvalidValue",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 1, sdk);
    require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("open_camera") == 0);
}

// The catalog factory hands the entry's cameraIndex to the driver. The fake lists one camera, so index 0 connects (a
// constant 42 in place of the index would be refused as out of range) and index 1 is refused as out of range (a
// constant 0 in place of the index would connect).
//
// Falsified by: svbony_catalog.cpp:28 `config.get(kSvbonyCameraIndex)` replaced with a constant 42 or 0 (Mull
// cxx_replace_scalar_call_nz and _zr).
TEST_CASE("SVBONY Camera Driver - the catalog factory passes the configured cameraIndex",
          "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_svbony_schema(catalog);
    alpacacore::catalog::register_svbony_camera_factory(catalog, sdk);
    const alpacacore::catalog::DeviceKey key{"svbony", alpacacore::DeviceType::Camera};

    alpacacore::catalog::DeviceConfig first;
    first.set("cameraIndex", std::int64_t{0});
    auto camera = catalog.bind(key, first, 0, {alpacacore::catalog::Source::Api, {}}).driver;
    camera->set_connected(true);
    CHECK(camera->get_connected());
    camera->set_connected(false);

    alpacacore::catalog::DeviceConfig past_the_end;
    past_the_end.set("cameraIndex", std::int64_t{1});
    auto refused = catalog.bind(key, past_the_end, 0, {alpacacore::catalog::Source::Api, {}}).driver;
    require_alpaca_error([&] { refused->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("open_camera") == 1);
}

// Falsified by: svbony_camera_driver.cpp:1698 `opened_.load()` in the first refresh guard replaced with false (a Name
// read on a lost link enumerates the SDK).
TEST_CASE("SVBONY Camera Driver - a Name read on a lost link does not enumerate",
          "[svbony][camera][unit][fake-sdk][link]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    lose_link(*camera, sdk);
    const int enumerations = sdk.call_count("enumerate_cameras");
    CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
    CHECK(sdk.call_count("enumerate_cameras") == enumerations);
}

// Falsified by: svbony_camera_driver.cpp:1709 the re-check's `opened_.load()` replaced with false (a refresh that
// overlapped a connect writes its stale read over a lost link); also :1709 `transition_in_flight_.load()` replaced
// with false (the same while a connect is still inside the SDK open).
TEST_CASE("SVBONY Camera Driver - a Name refresh that overlapped a connect keeps its stale read out",
          "[svbony][camera][unit][fake-sdk][getter-stall]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    HoldFirstCall hold({"enumerate_cameras", "open_camera"});
    sdk.before_call = [&](const std::string& call) { hold(call); };
    std::thread refresher;
    std::thread connector;
    struct Cleanup {
        HoldFirstCall& hold;
        alpacacore::test::FakeSVBSDK& sdk;
        std::thread& a;
        std::thread& b;
        ~Cleanup() {
            hold.release_all();
            if (a.joinable()) a.join();
            if (b.joinable()) b.join();
            sdk.before_call = nullptr;
        }
    } cleanup{hold, sdk, refresher, connector};
    refresher = std::thread([&] { static_cast<void>(camera->get_name()); });
    REQUIRE(alpacacore::test::wait_for_flag(hold.holds.at("enumerate_cameras").entered));

    SECTION("the link was lost after the connect") {
        hold.holds.at("open_camera").used = true;  // this connect's open is not held
        camera->set_connected(true);
        lose_link(*camera, sdk);
        sdk.set_camera_name("Stale");
        hold.holds.at("enumerate_cameras").release = true;
        refresher.join();
        CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
    }
    SECTION("a connect is still inside the SDK open") {
        connector = std::thread(
            [&] { static_cast<void>(alpacacore::test::worker_code_of([&] { camera->set_connected(true); })); });
        REQUIRE(alpacacore::test::wait_for_flag(hold.holds.at("open_camera").entered));
        sdk.set_camera_name("Stale");
        hold.holds.at("enumerate_cameras").release = true;
        refresher.join();
        CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
        hold.holds.at("open_camera").release = true;
        connector.join();
        CHECK(camera->get_connected());
    }
}

// Falsified by: svbony_camera_driver.cpp:1784 `value < caps.min_value` becomes `<=` (also `value > caps.max_value`
// becomes `>=`, and :1807 `<` becomes `<=` for Offset): a Gain or Offset at the edge of its range is refused.
TEST_CASE("SVBONY Camera Driver - Gain and Offset take the ends of their ranges", "[svbony][camera][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = svbony_connected_camera(sdk);
    camera->set_gain(0);
    CHECK(camera->get_gain() == 0);
    camera->set_gain(100);
    CHECK(camera->get_gain() == 100);
    camera->set_offset(0);
    CHECK(camera->get_offset() == 0);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("SVBONY Camera Driver - the test seams refuse another vendor's driver",
          "[svbony][camera][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::svbony::seams_for_testing(*other), std::bad_cast);
}
#endif

TEST_CASE("SVBONY camera entries follow the listing serial across reorders and removal",
          "[svbony][camera][unit][fake-sdk][4330]") {
    using namespace alpacacore::catalog;
    alpacacore::test::FakeSVBSDK sdk;
    auto other = sdk.enumerate_cameras().front();
    other.camera_id = 42;
    other.serial_number = "B-42";
    other.name = "Second";
    other.max_width = 32;
    sdk.set_second_camera(other, false);
    DeviceCatalog catalog;
    register_svbony_schema(catalog);
    register_svbony_camera_factory(catalog, sdk);
    const DeviceKey key{"svbony", alpacacore::DeviceType::Camera};
    DeviceConfig saved;
    int writes = 0;
    const BindContext context{Source::Api, {}, [&](const DeviceConfig& learned) {
                                  ++writes;
                                  saved = learned;
                              }};
    DeviceConfig entry;
    entry.set("cameraIndex", std::int64_t{0});
    entry.set("serialNumber", std::string("listed-17"));
    entry.set("cameraName", std::string("First"));

    SECTION("a malformed SDK serial disables only that row and does not shift later cameras") {
        other.serial_number = "bad\xff";
        sdk.set_second_camera(other, true);
        auto damaged = catalog.bind(key, {}, 8, context).driver;
        require_alpaca_error([&] { damaged->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("open_camera") == 0);
        auto healthy = catalog.bind(key, entry, 7, context).driver;
        healthy->set_connected(true);
        CHECK(healthy->get_connected());
        healthy->set_connected(false);
    }
    SECTION("a damaged saved serial leaves the entry editable without selecting by index") {
        entry.set("serialNumber", std::int64_t{42});
        const auto stored = catalog.normalize(key, entry, Source::Persisted);
        REQUIRE_FALSE(stored.warnings.empty());
        REQUIRE_FALSE(stored.config.has("serialNumber"));
        auto camera = catalog.bind(key, stored.config, 7, {Source::Persisted, {}}).driver;
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(sdk.call_count("open_camera") == 0);
    }
    SECTION("a rejected stored index cannot learn camera zero") {
        DeviceConfig bad;
        bad.set("cameraIndex", std::int64_t{-2});
        const auto stored = catalog.normalize(key, bad, Source::Persisted);
        REQUIRE_FALSE(stored.warnings.empty());
        auto camera = catalog.bind(key, stored.config, 7, {Source::Persisted, {}}).driver;
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(sdk.call_count("open_camera") == 0);
    }
    SECTION("a missing camera is named even if its old index is occupied") {
        sdk.set_camera_present(false);
        auto camera = catalog.bind(key, entry, 7, context).driver;
        CHECK(camera->get_name() == "SVBONY First");
        CHECK(sdk.call_count("enumerate_cameras") == 1);  // only the setup read above
        const auto [code, text] = error_of([&] { camera->set_connected(true); });
        CHECK(code == alpacacore::AlpacaError::NotConnected);
        CHECK(text.find("listed-17") != std::string::npos);
        CHECK(text.find("First") != std::string::npos);
        CHECK(sdk.call_count("open_camera") == 0);
    }
    SECTION("a good connect learns both fields and reconnect keeps the binding before and after restart") {
        auto camera = catalog.bind(key, {}, 7, context).driver;
        sdk.fail_next("get_serial_number");
        REQUIRE_THROWS(camera->set_connected(true));
        CHECK(saved.entries().empty());
        camera->set_connected(true);
        camera->set_connected(false);
        sdk.set_second_camera(other, true);
        for (int pass = 0; pass < 2; ++pass) {
            if (pass == 1) {
                REQUIRE(saved.has("serialNumber"));
                CHECK(std::get<std::string>(*saved.find_value("serialNumber")) == "listed-17");
                REQUIRE(saved.has("cameraName"));
                CHECK(std::get<std::string>(*saved.find_value("cameraName")) == "Fake SVBONY Camera");
                camera.reset();
                camera = catalog.bind(key, saved, 7, context).driver;
            }
            CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
            camera->set_connected(true);
            CHECK(camera->get_unique_id() == "SVBONY_SN_fake-17");
            CHECK(camera->get_name() == "SVBONY Fake SVBONY Camera");
            CHECK(dynamic_cast<alpacacore::CameraDriver&>(*camera).get_camera_x_size() == 16);
            camera->set_connected(false);
        }
        CHECK(writes == 1);
    }
    SECTION("a missing serial keeps the index") {
        other.serial_number.clear();
        sdk.set_second_camera(other, true);
        auto camera = catalog.bind(key, {}, 7, context).driver;
        camera->set_connected(true);
        CHECK(camera->get_name() == "SVBONY Second");
        CHECK_FALSE(saved.has("serialNumber"));
        camera->set_connected(false);
        CHECK(camera->get_name() == "SVBONY Second");
        sdk.set_second_camera(other, false);
        camera->set_connected(true);
        CHECK(camera->get_unique_id() == "SVBONY_SN_fake-17");
        CHECK(saved.has("serialNumber"));
    }
    SECTION("an edit can keep its own serial but a peer cannot take it") {
        const std::vector<PeerEntry> peers{{7, entry}};
        const BindContext edit{Source::Api, peers};
        auto owner = catalog.bind(key, entry, 7, edit);
        REQUIRE(owner.driver);
        CHECK(catalog.bind(key, entry, 8, edit).rejection.has_value());
        auto by_index = catalog.bind(key, {}, 8, edit).driver;
        require_alpaca_error([&] { by_index->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("open_camera") == 0);
        owner.driver.reset();
        by_index->set_connected(true);
        CHECK(by_index->get_connected());
    }
    SECTION("a duplicate loaded from disk keeps its place after the original is removed") {
        auto first = catalog.bind(key, entry, 7, context).driver;
        auto next = catalog.bind(key, entry, 8, {Source::Persisted, {}}).driver;
        auto unbound = catalog.bind(key, {}, 9, context).driver;
        first.reset();
        require_alpaca_error([&] { unbound->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("open_camera") == 0);
        next->set_connected(true);
        CHECK(next->get_unique_id() == "SVBONY_SN_fake-17");
    }
    SECTION("a stored duplicate stays editable and an edit retries after the previous driver goes away") {
        const std::vector<PeerEntry> peers{{7, entry}, {8, entry}};
        auto owner = catalog.bind(key, entry, 7, context).driver;
        auto duplicate = catalog.bind(key, entry, 8, {Source::Persisted, peers});
        REQUIRE(duplicate.driver);
        REQUIRE_FALSE(duplicate.warnings.empty());
        require_alpaca_error([&] { duplicate.driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        duplicate.driver.reset();
        CHECK(catalog.bind(key, entry, 8, context).rejection.has_value());  // stale peer snapshot
        owner->set_connected(true);
        auto replacement = context;
        replacement.replaces_device_number = 7;
        auto edit = catalog.bind(key, entry, 9, replacement).driver;
        REQUIRE(edit);
        require_alpaca_error([&] { edit->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("open_camera") == 1);
        owner.reset();
        edit->set_connected(true);
        CHECK(edit->get_unique_id() == "SVBONY_SN_fake-17");
    }
    SECTION("a changed listing during open closes the handle before any writes") {
        auto camera = catalog.bind(key, entry, 7, context).driver;
        bool remove_first = false;
        SECTION("the first camera disappears") { remove_first = true; }
        SECTION("both rows now report the same serial") { other.serial_number = "listed-17"; }
        SECTION("the same serial now has a different SDK ID") {
            remove_first = true;
            other.serial_number = "listed-17";
        }
        sdk.before_call = [&](const std::string& call) {
            if (call == "enumerate_cameras" && sdk.open_count() != 0) {
                sdk.set_camera_present(!remove_first);
                sdk.set_second_camera(other, true);
            }
        };
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("restore_default_param") == 0);
        CHECK(sdk.open_count() == 0);
    }
    SECTION("an unreadable sensor after open never publishes zero dimensions") {
        auto camera = catalog.bind(key, entry, 7, context).driver;
        sdk.before_call = [&](const std::string& call) {
            if (call == "enumerate_cameras" && sdk.open_count() != 0) sdk.set_sensor_size(0, 0);
        };
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(camera->get_connected());
        CHECK(sdk.call_count("restore_default_param") == 0);
        CHECK(sdk.open_count() == 0);
    }
    SECTION("failed persistence does not lose the live binding") {
        int attempts = 0;
        auto retry = context;
        retry.learned_at_connect = [&](const DeviceConfig& learned) {
            if (++attempts == 1) throw std::runtime_error("save failed");
            saved = learned;
        };
        auto camera = catalog.bind(key, {}, 7, retry).driver;
        camera->set_connected(true);
        CHECK(camera->get_connected());
        camera->set_connected(false);
        sdk.set_second_camera(other, true);
        camera->set_connected(true);
        REQUIRE(saved.has("serialNumber"));
        CHECK(std::get<std::string>(*saved.find_value("serialNumber")) == "listed-17");
        camera->set_connected(false);
        sdk.set_camera_present(false);
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    }
    SECTION("two identical serials do not identify one camera") {
        other.serial_number = "listed-17";
        sdk.set_second_camera(other, true);
        auto camera = catalog.bind(key, entry, 7, context).driver;
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
        CHECK(sdk.call_count("open_camera") == 0);
    }
}

TEST_CASE("SVBONY camera entries - what a connect learns, and cameras that report no serial or no name",
          "[svbony][camera][unit][fake-sdk][4330]") {
    using namespace alpacacore::catalog;
    alpacacore::test::FakeSVBSDK sdk;
    auto other = sdk.enumerate_cameras().front();
    other.camera_id = 42;
    other.serial_number = "B-42";
    other.name = "Second";
    DeviceCatalog catalog;
    register_svbony_schema(catalog);
    register_svbony_camera_factory(catalog, sdk);
    const DeviceKey key{"svbony", alpacacore::DeviceType::Camera};
    DeviceConfig saved;
    const BindContext context{Source::Api, {}, [&](const DeviceConfig& learned) { saved = learned; }};
    DeviceConfig entry;
    entry.set("cameraIndex", std::int64_t{0});
    entry.set("serialNumber", std::string("listed-17"));
    entry.set("cameraName", std::string("First"));

    SECTION("the name the camera reports replaces the stored one") {
        auto camera = catalog.bind(key, entry, 7, context).driver;
        camera->set_connected(true);
        REQUIRE(saved.has("cameraName"));
        CHECK(std::get<std::string>(*saved.find_value("cameraName")) == "Fake SVBONY Camera");
        camera->set_connected(false);
    }
    SECTION("a camera with no name keeps the stored one") {
        sdk.set_camera_name("");
        auto camera = catalog.bind(key, entry, 7, context).driver;
        camera->set_connected(true);
        CHECK(camera->get_name() == "SVBONY First");
        CHECK(saved.entries().empty());  // nothing new to save
        camera->set_connected(false);
    }
    SECTION("a slot with no serial does not give its name to the next camera in it") {
        other.serial_number.clear();
        sdk.set_second_camera(other, true);
        auto camera = catalog.bind(key, {}, 7, context).driver;
        camera->set_connected(true);
        CHECK(camera->get_name() == "SVBONY Second");
        camera->set_connected(false);
        sdk.set_camera_name("");
        sdk.set_second_camera(other, false);
        camera->set_connected(true);
        CHECK(camera->get_name() == "SVBONY Camera");
        camera->set_connected(false);
    }
    SECTION("two cameras with no serial are two cameras") {
        other.serial_number.clear();
        sdk.set_second_camera(other, false);
        sdk.edit_camera([](auto& info) { info.serial_number.clear(); });
        auto first = catalog.bind(key, {}, 7, context).driver;
        DeviceConfig slot;
        slot.set("cameraIndex", std::int64_t{1});
        auto second = catalog.bind(key, slot, 8, context).driver;
        first->set_connected(true);
        CHECK_NOTHROW(second->set_connected(true));
        CHECK(second->get_name() == "SVBONY Second");
        CHECK(saved.entries().empty());
        second->set_connected(false);
        first->set_connected(false);
    }
    SECTION("an entry that has nowhere to save its identity logs no failed save") {
        std::atomic<int> failed{0};
        alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                           [&](alpacacore::logging::LogLevel, std::string_view message) {
                                               if (message.find("Cannot save") != std::string_view::npos) ++failed;
                                           });
        auto camera = catalog.bind(key, {}, 7, {Source::Api, {}}).driver;
        camera->set_connected(true);
        CHECK(failed == 0);
        camera->set_connected(false);
    }
    SECTION("a sensor with one side unreadable after open is refused") {
        const bool width = GENERATE(true, false);
        CAPTURE(width);
        auto camera = catalog.bind(key, entry, 7, context).driver;
        sdk.before_call = [&](const std::string& call) {
            if (call == "enumerate_cameras" && sdk.open_count() != 0)
                sdk.set_sensor_size(width ? 0 : 16, width ? 8 : 0);
        };
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::DriverException);
        CHECK(sdk.call_count("restore_default_param") == 0);
        CHECK(sdk.open_count() == 0);
    }
}

TEST_CASE("SVBONY camera entries - what a save and a stored entry may hold", "[svbony][camera][unit][fake-sdk][4330]") {
    using namespace alpacacore::catalog;
    alpacacore::test::FakeSVBSDK sdk;
    DeviceCatalog catalog;
    register_svbony_schema(catalog);
    register_svbony_camera_factory(catalog, sdk);
    const DeviceKey key{"svbony", alpacacore::DeviceType::Camera};
    const auto text = [](const DeviceConfig& config, const char* field) {
        return config.has(field) ? std::get<std::string>(*config.find_value(field)) : std::string("(none)");
    };
    DeviceConfig entry;
    entry.set("cameraIndex", std::int64_t{0});
    entry.set("serialNumber", std::string("listed-17"));

    SECTION("only a peer with the same serial is a duplicate, also one with no driver") {
        DeviceConfig peer;
        peer.set("serialNumber", std::string("B-42"));
        const std::vector<PeerEntry> others{{8, peer}};
        CHECK(catalog.bind(key, entry, 7, {Source::Api, others}).driver != nullptr);
        const std::vector<PeerEntry> same{{8, entry}};
        CHECK(catalog.bind(key, entry, 7, {Source::Api, same}).rejection.has_value());
    }
    SECTION("a serial may hold each printable character, up to 32 of them") {
        entry.set("serialNumber", std::string("a ~") + std::string(29, 'x'));
        CHECK_FALSE(catalog.normalize(key, entry, Source::Api).rejection.has_value());
        const std::string bad = GENERATE(std::string("a\x1f"), std::string("a\x7f"), std::string(33, 'x'));
        entry.set("serialNumber", bad);
        CHECK(catalog.normalize(key, entry, Source::Api).rejection.has_value());
    }
    SECTION("a damaged stored name goes, and the serial stays") {
        entry.set("cameraName", std::int64_t{5});
        const auto stored = catalog.normalize(key, entry, Source::Persisted);
        CHECK_FALSE(stored.warnings.empty());
        CHECK_FALSE(stored.config.has("cameraName"));
        CHECK(text(stored.config, "serialNumber") == "listed-17");
    }
    SECTION("a damaged stored index of an entry with a serial goes back to the default, and a good one stays") {
        const std::int64_t index = GENERATE(-5, 3);
        CAPTURE(index);
        entry.set("cameraIndex", index);
        const auto stored = catalog.normalize(key, entry, Source::Persisted);
        CHECK(std::get<std::int64_t>(*stored.config.find_value("cameraIndex")) == (index < 0 ? 0 : 3));
        CHECK(text(stored.config, "serialNumber") == "listed-17");
    }
}
