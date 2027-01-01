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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_sdk.h"
#include "locked_zwo_sdk.h"
#include "zwo_exposure_wait.h"

namespace {

using alpacacore::AlpacaException;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeZWOSDK;
using alpacacore::test::worker_code_of;
using alpacacore::vendor::zwo::create_zwo_camera;
namespace AlpacaError = alpacacore::AlpacaError;

void connect_camera(alpacacore::CameraDriver& camera) {
    camera.set_connected(true);
    REQUIRE(camera.get_connected());
}

std::vector<std::uint8_t> make_raw16_frame(int width, int height) {
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 2);
    for (int i = 0; i < width * height; ++i) {
        const auto value = static_cast<std::uint16_t>(i + 1);
        bytes[static_cast<std::size_t>(i) * 2] = static_cast<std::uint8_t>(value & 0xff);
        bytes[static_cast<std::size_t>(i) * 2 + 1] = static_cast<std::uint8_t>(value >> 8);
    }
    return bytes;
}

}  // namespace

TEST_CASE("ZWO camera - a rejected bin change leaves the reported bin and frame consistent with the SDK",
          "[zwo][camera][unit][roi]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    const int width = camera->get_num_x();
    const int height = camera->get_num_y();
    SECTION("the advertised bin leaves less than one aligned width") {
        alpacacore::test::require_alpaca_error([&] { camera->set_bin_x(4); }, alpacacore::AlpacaError::InvalidValue);
    }
    SECTION("the exposure-register write fails before the format write") {
        sdk.fail_exposure_register_write = true;
        alpacacore::test::require_alpaca_error([&] { camera->set_bin_y(2); }, alpacacore::AlpacaError::DriverException);
    }
    SECTION("the SDK refuses the format write") {
        sdk.before_call = [](const std::string& call) {
            if (call == "set_roi_format")
                throw alpacacore::AlpacaException("format refused", alpacacore::AlpacaError::DriverException);
        };
        alpacacore::test::require_alpaca_error([&] { camera->set_bin_x(2); }, alpacacore::AlpacaError::DriverException);
        sdk.before_call = {};
    }
    CHECK(camera->get_bin_x() == sdk.raw_get_roi_format(sdk.camera.camera_id).bin);
    CHECK(camera->get_bin_y() == 1);
    CHECK(camera->get_num_x() == width);
    CHECK(camera->get_num_y() == height);
}

TEST_CASE("ZWO camera - the first short exposure after a partial frame change uses the last accepted SDK window",
          "[zwo][camera][unit][roi]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->set_num_x(8);
    camera->set_num_y(4);
    camera->set_start_x(8);
    camera->set_start_y(4);
    sdk.before_call = [](const std::string& call) {
        if (call == "set_start_pos")
            throw alpacacore::AlpacaException("position refused", AlpacaError::DriverException);
    };
    SECTION("the new bin format was already written") {
        alpacacore::test::require_alpaca_error([&] { camera->set_bin_y(2); }, AlpacaError::DriverException);
        REQUIRE(sdk.raw_get_roi_format(sdk.camera.camera_id).bin == 2);
    }
    SECTION("the new frame height was already written") {
        alpacacore::test::require_alpaca_error([&] { camera->set_num_y(2); }, AlpacaError::DriverException);
        REQUIRE(sdk.raw_get_roi_format(sdk.camera.camera_id).height == 2);
    }
    SECTION("the position change alone was refused") {
        alpacacore::test::require_alpaca_error([&] { camera->set_start_x(0); }, AlpacaError::DriverException);
    }
    sdk.before_call = {};
    CHECK(camera->get_bin_y() == 1);
    CHECK(camera->get_num_y() == 4);
    CHECK(camera->get_start_x() == 8);
    camera->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    const auto format = sdk.raw_get_roi_format(sdk.camera.camera_id);
    CHECK(format.bin == 1);
    CHECK(format.width == 8);
    CHECK(format.height == 4);
    const auto start = sdk.raw_get_start_pos(sdk.camera.camera_id);
    CHECK(start.start_x == 8);
    CHECK(start.start_y == 4);
}

TEST_CASE("ZWO USB Limit defaults clamp and only real connects write", "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    long expected = 40;
    SECTION("ordinary range") {}
    SECTION("range above default") { sdk.bandwidth_caps->min_value = expected = 60; }
    SECTION("range below default") {
        sdk.bandwidth_caps->min_value = 5;
        sdk.bandwidth_caps->max_value = expected = 30;
    }
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    long value = 0;
    bool is_auto = true;
    REQUIRE(
        sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::BandwidthOverload, value, is_auto));
    CHECK(value == expected);
    CHECK_FALSE(is_auto);
    CHECK(sdk.call_count("set_bandwidth") == 1);
    camera->set_connected(true);
    sdk.script_exposure_status({FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Success});
    camera->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(sdk.call_count("start_exposure") == 2);  // a retry trigger, then the completed acquisition
    REQUIRE(camera->get_image_ready());
    CHECK_FALSE(camera->get_image_array().data.empty());
    CHECK(sdk.call_count("set_bandwidth") == 1);
    camera->set_connected(false);
    connect_camera(*camera);
    CHECK(sdk.call_count("set_bandwidth") == 2);
}

// ASI SDK 1.41 on the rig (ASI120MM Mini, SDK debug log): an exposure register above 100 ms drops the sensor clock
// to its slowest (Fclk 24), and a frame-format or USB Limit write at that clock paces RAW16 at 23.95 MB/s instead of
// the 17.20 MB/s USB Limit 40 allows; written under 100 ms the clock recovers (Fclk 41) and the pacing stays safe
// when the exposure later goes long. The SDK reloads the last exposure from ASIconfig.xml at every open, and a
// Bin or ROI change follows a long exposure, so the connect's and the setters' format writes must see a short
// register. The exposure body's format rewrite follows its own exposure instead (#2850).
TEST_CASE("ZWO connect and setter frame-format writes and the USB Limit write run with a sub-100 ms exposure register",
          "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    constexpr long kSavedExposureUs = 1'000'000;  // what ASIconfig.xml held after a guiding session
    constexpr long kSlowClockAboveUs = 100'000;
    std::vector<long> register_at_format_write;
    sdk.before_call = [&](const std::string& name) {
        if (name == "get_control_caps") {  // the camera is open: the SDK has loaded the saved exposure
            sdk.raw_set_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, kSavedExposureUs, false);
        } else if (name == "set_roi_format") {
            long value = -1;  // stays -1 (a failure below) when the read is refused
            bool is_auto = false;
            sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, value, is_auto);
            register_at_format_write.push_back(value);
        }
    };
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    SECTION("connect") {}
    SECTION("bin change after a long exposure") {
        sdk.raw_set_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, kSavedExposureUs, false);
        camera->set_bin_x(2);
    }
    SECTION("ROI change after a long exposure") {
        sdk.raw_set_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, kSavedExposureUs, false);
        camera->set_num_x(8);
    }
    REQUIRE_FALSE(register_at_format_write.empty());
    for (const long us : register_at_format_write) {
        CHECK(us >= 0);
        CHECK(us < kSlowClockAboveUs);
    }
    // The connect's USB Limit write is paced from the clock too, so it also sees the short register.
    const auto at_bandwidth = sdk.exposure_at_bandwidth_writes();
    REQUIRE_FALSE(at_bandwidth.empty());
    for (const long us : at_bandwidth) {
        CHECK(us < kSlowClockAboveUs);
    }
}

TEST_CASE("ZWO ASI camera - a saved ID preloads the camera capabilities before it connects", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    // This fake can answer GetCameraPropertyByID only on an already open device.
    const int id = sdk.camera.camera_id;
    const auto held = sdk.open_camera_link(id);
    auto camera = create_zwo_camera(7, id, sdk);
    CHECK_FALSE(camera->get_connected());
    CHECK(camera->get_can_pulse_guide());  // false without the camera's properties
    CHECK(error_code_of([&] { (void)camera->get_camera_x_size(); }) == AlpacaError::NotConnected);
    CHECK(sdk.call_count("open_camera") == 1);
    sdk.close_camera_link(id, held.link);
}

TEST_CASE("ZWO ASI camera - removal first reported by SDK close allows Disconnect and reopens on retry",
          "[zwo][camera][unit][link-loss]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(7, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    const int closes = sdk.call_count("close_camera");
    sdk.before_call = [&](const std::string& name) {
        if (name == "close_camera") sdk.removed = true;
    };
    REQUIRE_NOTHROW(camera->set_connected(false));
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.call_count("close_camera") == closes + 1);
    sdk.before_call = {};
    sdk.removed = false;
    connect_camera(*camera);
    CHECK(camera->get_camera_x_size() == sdk.camera.max_width);
}

// Issue #2850 (ASI120MM Mini, SDK 1.41 debug log, Raspberry Pi 4): a format written at the fast clock (the short
// register of #2417) followed by a 2 s exposure, which drops the clock to 24 before the snap, never delivers the
// frame (EXP_FAILED, then every frame fails until a power cycle): at bin 2, and at bin 1 after a frame and a frame
// size change. 5.0.2 wrote the format at the long exposure's own clock and worked.
TEST_CASE("ZWO frame format is written in the clock regime of the exposure it serves",
          "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    sdk.exposure_clock = &clock;
    constexpr long kSlowClockAboveUs = 100'000;
    std::mutex hook_mutex;
    long register_at_format = -1;
    std::vector<std::pair<long, long>> format_and_trigger;  // register at the last format write, at the trigger
    const auto exposure_register = [&] {
        long value = -1;
        bool is_auto = false;
        sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, value, is_auto);
        return value;
    };
    sdk.before_call = [&](const std::string& name) {
        std::lock_guard lock(hook_mutex);
        if (name == "set_roi_format") register_at_format = exposure_register();
        if (name == "start_exposure") format_and_trigger.emplace_back(register_at_format, exposure_register());
    };
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    const auto expose = [&](double seconds) {
        camera->start_exposure(seconds, true);
        REQUIRE(alpacacore::test::step_until_exposure_end(*camera, clock).has_value());
        REQUIRE(camera->get_image_ready());
    };
    SECTION("bin 2: long, short, long") {
        camera->set_bin_x(2);
        expose(2.0);
        expose(0.05);
        expose(2.0);
        std::lock_guard lock(hook_mutex);
        REQUIRE(format_and_trigger.size() == 3);
        for (const auto& [at_format, at_trigger] : format_and_trigger) {
            CHECK(at_format >= 0);
            CHECK((at_format > kSlowClockAboveUs) == (at_trigger > kSlowClockAboveUs));
        }
    }
    SECTION("bin 2: a format write between two long exposures") {
        camera->set_bin_x(2);
        expose(2.0);
        camera->set_num_x(8);  // the full binned width; the setter writes the format at the fast clock again
        expose(2.0);
        std::lock_guard lock(hook_mutex);
        REQUIRE(format_and_trigger.size() == 2);
        for (const auto& [at_format, at_trigger] : format_and_trigger) {
            CHECK(at_format > kSlowClockAboveUs);
            CHECK(at_trigger > kSlowClockAboveUs);
        }
    }
    SECTION("bin 1: the rewrite keeps an offset sub-frame's geometry") {
        camera->set_num_x(8);
        camera->set_num_y(4);
        camera->set_start_x(8);  // the SDK would centre this sub-frame at (4, 2)
        camera->set_start_y(4);
        const auto set_format = sdk.raw_get_roi_format(sdk.camera.camera_id);
        std::optional<FakeZWOSDK::ROIDescription> format_at_trigger;
        std::optional<alpacacore::vendor::zwo::ZWOStartPos> start_at_trigger;
        sdk.before_call = [&, previous = sdk.before_call](const std::string& name) {
            previous(name);
            if (name != "start_exposure") return;
            std::lock_guard lock(hook_mutex);
            format_at_trigger = sdk.raw_get_roi_format(sdk.camera.camera_id);
            start_at_trigger = sdk.raw_get_start_pos(sdk.camera.camera_id);
        };
        expose(2.0);
        std::lock_guard lock(hook_mutex);
        REQUIRE(format_and_trigger.size() == 1);
        CHECK(format_and_trigger[0].first > kSlowClockAboveUs);  // the body rewrote the format
        REQUIRE(format_at_trigger.has_value());
        REQUIRE(start_at_trigger.has_value());
        CHECK(format_at_trigger->width == 8);
        CHECK(format_at_trigger->height == 4);
        CHECK(format_at_trigger->bin == 1);
        CHECK(format_at_trigger->image_type == set_format.image_type);
        CHECK(start_at_trigger->start_x == 8);
        CHECK(start_at_trigger->start_y == 4);
    }
    SECTION("bin 1: a frame, a size change, then long and short exposures") {
        expose(2.0);
        camera->set_num_x(8);  // the setter writes the format at the fast clock again
        expose(2.0);
        expose(0.05);
        std::lock_guard lock(hook_mutex);
        REQUIRE(format_and_trigger.size() == 3);
        for (const auto& [at_format, at_trigger] : format_and_trigger) {
            CHECK(at_format >= 0);
            CHECK((at_format > kSlowClockAboveUs) == (at_trigger > kSlowClockAboveUs));
        }
    }
}

TEST_CASE("ZWO USB Limit applies explicit values and rejects unsupported settings",
          "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    alpacacore::vendor::zwo::ZwoCameraBinding binding;
    binding.identity.camera_id = sdk.camera.camera_id;
    bool accepted = true;
    SECTION("lower endpoint") { binding.usb_bandwidth = 40; }
    SECTION("upper endpoint") { binding.usb_bandwidth = 100; }
    SECTION("custom") { binding.usb_bandwidth = 55; }
    SECTION("zero when supported") {
        sdk.bandwidth_caps->min_value = 0;
        binding.usb_bandwidth = 0;
    }
    SECTION("below camera range") {
        binding.usb_bandwidth = 39;
        accepted = false;
    }
    SECTION("above camera range") {
        sdk.bandwidth_caps->max_value = 90;
        binding.usb_bandwidth = 100;
        accepted = false;
    }
    SECTION("outside setup range") {
        binding.usb_bandwidth = std::numeric_limits<std::int64_t>::max();
        accepted = false;
    }
    SECTION("no control default") { sdk.bandwidth_caps.reset(); }
    SECTION("read only default") { sdk.bandwidth_caps->is_writable = false; }
    SECTION("no control explicit") {
        sdk.bandwidth_caps.reset();
        binding.usb_bandwidth = 40;
        accepted = false;
    }
    SECTION("read only explicit") {
        sdk.bandwidth_caps->is_writable = false;
        binding.usb_bandwidth = 40;
        accepted = false;
    }
    auto camera = alpacacore::vendor::zwo::create_zwo_camera_bound(0, binding, sdk);
    if (accepted) {
        connect_camera(*camera);
        if (binding.usb_bandwidth) {
            long value = 0;
            bool is_auto = true;
            REQUIRE(sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::BandwidthOverload, value,
                                              is_auto));
            CHECK(value == *binding.usb_bandwidth);
            CHECK_FALSE(is_auto);
        } else {
            CHECK(sdk.call_count("set_bandwidth") == 0);
        }
    } else {
        CHECK(error_code_of([&] { camera->set_connected(true); }) == AlpacaError::DriverException);
        CHECK_FALSE(camera->get_connected());
        CHECK(sdk.open_count() == 0);
        CHECK(sdk.call_count("set_bandwidth") == 0);
    }
}

TEST_CASE("ZWO USB Limit initialization failures close and allow reconnect", "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    SECTION("malformed range") { sdk.bandwidth_caps->min_value = 101; }
    SECTION("write failure") { sdk.fail_bandwidth_write = true; }
    SECTION("read failure") { sdk.fail_bandwidth_read = true; }
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    try {
        camera->set_connected(true);
        FAIL("USB Limit initialization should fail");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("USB Limit") != std::string::npos);
    }
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.open_count() == 0);
    CHECK(sdk.call_count("open_camera") == sdk.call_count("close_camera"));
    sdk.bandwidth_caps->min_value = 40;
    sdk.fail_bandwidth_write = sdk.fail_bandwidth_read = sdk.bandwidth_auto_readback = false;
    sdk.bandwidth_readback.reset();
    connect_camera(*camera);
    CHECK(sdk.open_count() == 1);
}

TEST_CASE("ZWO USB Limit readback mismatches warn only for the implicit default",
          "[zwo][camera][unit][usb-bandwidth]") {
    FakeZWOSDK sdk;
    SECTION("value mismatch") { sdk.bandwidth_readback = 80; }
    SECTION("auto mismatch") { sdk.bandwidth_auto_readback = true; }
    SECTION("value and auto mismatch") {
        sdk.bandwidth_readback = 80;
        sdk.bandwidth_auto_readback = true;
    }
    for (const bool explicit_setting : {false, true}) {
        std::vector<std::string> warnings;
        bool claimed_applied = false;
        struct SinkGuard {
            alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            ~SinkGuard() {
                alpacacore::logging::set_log_sink(previous);
                alpacacore::logging::set_log_level(level);
            }
        } sink_guard;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Info);
        alpacacore::logging::set_log_sink([&](auto level, auto component, auto message) {
            if (component != "ZWO" || message.find("USB Limit") == std::string_view::npos) return;
            if (level == alpacacore::logging::LogLevel::Warn) warnings.emplace_back(message);
            if (level == alpacacore::logging::LogLevel::Info && message.find(" applied ") != std::string_view::npos)
                claimed_applied = true;
        });
        alpacacore::vendor::zwo::ZwoCameraBinding binding;
        binding.identity.camera_id = sdk.camera.camera_id;
        if (explicit_setting) binding.usb_bandwidth = 40;
        auto camera = alpacacore::vendor::zwo::create_zwo_camera_bound(0, binding, sdk);
        if (explicit_setting) {
            CHECK(error_code_of([&] { camera->set_connected(true); }) == AlpacaError::DriverException);
            CHECK_FALSE(camera->get_connected());
            CHECK(sdk.open_count() == 0);
            CHECK(sdk.call_count("open_camera") == sdk.call_count("close_camera"));
        } else {
            connect_camera(*camera);
            CHECK(sdk.open_count() == 1);
            REQUIRE(warnings.size() == 1);
            CHECK(warnings.front().find("requested 40") != std::string::npos);
            CHECK(warnings.front().find("read back " + std::to_string(sdk.bandwidth_readback.value_or(40))) !=
                  std::string::npos);
            CHECK(warnings.front().find(sdk.bandwidth_auto_readback ? "auto" : "manual") != std::string::npos);
            camera->set_connected(false);
        }
        CHECK_FALSE(claimed_applied);
    }
}

TEST_CASE("ZWO fake SDK - LastExposure publishes only acquisition success", "[zwo][camera][unit][last-exposure]") {
    FakeZWOSDK sdk;
    sdk.auto_complete_exposure = false;
    // The driver runs on the real clock here: a completed exposure takes its length on it, as on a camera (#2414).
    sdk.exposure_clock = &alpacacore::util::default_task_clock();
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    const auto expect_unset = [&](int code) {
        CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); }) == code);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_start_time()); }) == code);
    };
    expect_unset(AlpacaError::NotConnected);
    connect_camera(*camera);
    expect_unset(AlpacaError::InvalidOperation);
    camera->start_exposure(0.01, true);
    CHECK_FALSE(camera->get_image_ready());
    expect_unset(AlpacaError::InvalidOperation);
    camera->abort_exposure();
    expect_unset(AlpacaError::InvalidOperation);
    // Scripted after the start: the aborted body ends on its own thread and may poll once more (#2721); start() has
    // waited for it, so only the new body reads the error.
    camera->start_exposure(0.01, true);
    sdk.set_exposure_status_error("first acquisition failed");
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    expect_unset(AlpacaError::InvalidOperation);

    sdk.auto_complete_exposure = true;
    camera->start_exposure(0.0100006, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(sdk.call_count("get_data_after_exposure") == 1);  // the frame is in before ImageReady
    const auto start_a = camera->get_last_exposure_start_time();
    const auto duration_a = camera->get_last_exposure_duration();
    CHECK(duration_a == 0.010001);
    const auto expect_a = [&] {
        CHECK(camera->get_last_exposure_duration() == duration_a);
        CHECK(camera->get_last_exposure_start_time() == start_a);
    };
    camera->set_connected(true);  // redundant connection is not a new session
    expect_a();
    CHECK(error_code_of([&] { camera->start_exposure(-1.0, true); }) == AlpacaError::InvalidValue);
    expect_a();
    sdk.auto_complete_exposure = false;
    camera->start_exposure(0.02, true);
    CHECK_FALSE(camera->get_image_ready());
    expect_a();
    camera->abort_exposure();
    expect_a();
    CHECK_FALSE(camera->get_image_ready());
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::InvalidOperation);
    camera->start_exposure(0.03, true);  // after the start, as above
    sdk.set_exposure_status_error("later acquisition failed");
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    expect_a();
    sdk.auto_complete_exposure = true;
    camera->start_exposure(0.04, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.04);
    CHECK(camera->get_last_exposure_start_time() > start_a);

    // LastExposure* commit with the downloaded frame (issue #1981): a failed transfer keeps the earlier values.
    const auto start_b = camera->get_last_exposure_start_time();
    sdk.download_error = "late transfer failure";
    camera->start_exposure(0.05, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(camera->get_last_exposure_duration() == 0.04);
    CHECK(camera->get_last_exposure_start_time() == start_b);
    camera->set_connected(false);
    expect_unset(AlpacaError::NotConnected);
    camera->set_connected(true);
    expect_unset(AlpacaError::InvalidOperation);
}

TEST_CASE("ZWO fake SDK - LastExposure timing follows each SDK trigger", "[zwo][camera][unit][last-exposure]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    std::mutex stamps_mutex;
    std::chrono::system_clock::time_point setup_finished, trigger_entered;
    sdk.before_call = [&](const std::string& call) {
        std::lock_guard lock(stamps_mutex);
        if (call == "set_control_value") setup_finished = std::chrono::system_clock::now();
        if (call == "start_exposure") trigger_entered = std::chrono::system_clock::now();
    };
    const auto stamps = [&] {
        std::lock_guard lock(stamps_mutex);
        return std::make_pair(setup_finished, trigger_entered);
    };
    camera->start_exposure(0.0200006, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_last_exposure_start_time() >= stamps().first);
    CHECK(camera->get_last_exposure_start_time() <= stamps().second);
    CHECK(camera->get_last_exposure_duration() == 0.020001);
    const auto start_a = camera->get_last_exposure_start_time();

    sdk.auto_complete_exposure = false;
    camera->start_exposure(2.0000006, true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the status poll
    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Failed);
    clock.advance(std::chrono::seconds(3));
    REQUIRE(sdk.wait_for_call_count("start_exposure", 3, std::chrono::seconds(5)));  // the retry
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::InvalidOperation);
    CHECK(camera->get_last_exposure_start_time() == start_a);
    clock.advance(std::chrono::milliseconds(500));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    CHECK(camera->get_percent_completed() == Catch::Approx(50.0 / 2.000001));  // from the retry's trigger
    // The retry's frame is ready once its 2 s have passed: one ready earlier began before the retry (#2414).
    clock.advance(std::chrono::milliseconds(1500));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_last_exposure_start_time() >= stamps().first);
    CHECK(camera->get_last_exposure_start_time() <= stamps().second);
    CHECK(camera->get_last_exposure_duration() == 2.000001);
    CHECK(sdk.call_count("start_exposure") == 3);
    CHECK(sdk.call_count("get_data_after_exposure") == 2);
}

namespace {

// Issue #2187: the SDK reports the running exposure Failed `latency` after the body's last trigger. The body polls
// the status every 50 ms on the fake clock; one advance covers the whole latency, and the next 50 ms step is the
// poll that reads Failed.
void fail_exposure_after(FakeZWOSDK& sdk, alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds latency) {
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the status poll
    clock.advance(latency - std::chrono::milliseconds(50));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Failed);
    clock.advance(std::chrono::milliseconds(50));
    REQUIRE(clock.wait_for_woken_settled(std::chrono::seconds(5)));
}

std::string kept_failure(const alpacacore::CameraDriver& camera) {
    try {
        static_cast<void>(camera.get_image_ready());
    } catch (const alpacacore::AlpacaException& e) {
        return e.what();
    }
    return {};
}

}  // namespace

// Issue #2187: a retry is one more full exposure, and PHD2 drops a camera whose frame is not ready 15 s past the
// exposure (24 drops of an ASI120MM Mini in one night). A retry starts only when it is expected to end within 10 s
// of the exposure's own end, the expectation being the longer of the attempt that just failed and one full
// exposure. A 4 s exposure whose
// failures come 6 s after each trigger: the first retry would end at ~12.3 s, inside 4 + 10 s, and runs; the second
// would end at ~18.6 s and is not started, so the client hears of the failure at ~12.4 s instead of ~18.7 s.
TEST_CASE("ZWO fake SDK - a retry that would run past the client's exposure wait is not started",
          "[zwo][camera][unit][capture-session][retry-budget]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.auto_complete_exposure = false;

    camera->start_exposure(4.0, true);
    REQUIRE(sdk.wait_for_call_count("start_exposure", 1, std::chrono::seconds(2)));
    fail_exposure_after(sdk, clock, std::chrono::seconds(6));
    REQUIRE(sdk.wait_for_call_count("start_exposure", 2, std::chrono::seconds(5)));  // the first retry runs
    fail_exposure_after(sdk, clock, std::chrono::seconds(6));
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    CHECK(sdk.call_count("start_exposure") == 2);  // no second retry
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    const std::string message = kept_failure(*camera);
    CHECK(message.find("a retry would run past the client's exposure wait") != std::string::npos);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);

    // The next StartExposure clears the kept failure and starts a fresh budget.
    sdk.auto_complete_exposure = true;
    camera->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    CHECK(camera->get_image_ready());
}

// Issue #2187: the budget leaves a short guide exposure both retries. A 1 s exposure whose failures come 2.2 s after
// each trigger (the ASI120MM Mini's measured latency) runs the first attempt and two retries, ending at ~6.6 s,
// inside 1 + 10 s, and only then keeps the exhausted-retries failure.
TEST_CASE("ZWO fake SDK - a short exposure whose retries fit the client's wait keeps both of them",
          "[zwo][camera][unit][capture-session][retry-budget]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.auto_complete_exposure = false;

    camera->start_exposure(1.0, true);
    REQUIRE(sdk.wait_for_call_count("start_exposure", 1, std::chrono::seconds(2)));
    fail_exposure_after(sdk, clock, std::chrono::milliseconds(2200));
    REQUIRE(sdk.wait_for_call_count("start_exposure", 2, std::chrono::seconds(5)));  // retry 1
    fail_exposure_after(sdk, clock, std::chrono::milliseconds(2200));
    REQUIRE(sdk.wait_for_call_count("start_exposure", 3, std::chrono::seconds(5)));  // retry 2
    fail_exposure_after(sdk, clock, std::chrono::milliseconds(2200));
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    CHECK(sdk.call_count("start_exposure") == 3);
    const std::string message = kept_failure(*camera);
    CHECK(message.find("camera exposure failed after SDK retries") != std::string::npos);
    CHECK(message.find("client's exposure wait") == std::string::npos);
}

// Issue #2187: a retry is at least one full exposure, however early the failure came. A 30 s exposure whose failure
// arrives 15 s after the trigger: a retry would end at ~45.3 s, past 30 + 10 s, so none starts, where the failed
// attempt's own length (15 s) alone would have allowed one ending ~20 s past the client's wait. A failure 5 s after
// the trigger still earns a retry (~35.3 s).
TEST_CASE("ZWO fake SDK - a retry of a long exposure counts a full exposure however early the failure came",
          "[zwo][camera][unit][capture-session][retry-budget]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.auto_complete_exposure = false;

    SECTION("a failure 15 s into a 30 s exposure is kept at once") {
        camera->start_exposure(30.0, true);
        REQUIRE(sdk.wait_for_call_count("start_exposure", 1, std::chrono::seconds(2)));
        fail_exposure_after(sdk, clock, std::chrono::seconds(15));
        REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
        CHECK(sdk.call_count("start_exposure") == 1);  // no retry
        CHECK(kept_failure(*camera).find("a retry would run past the client's exposure wait") != std::string::npos);
    }

    SECTION("a failure 5 s into a 30 s exposure still earns one retry") {
        camera->start_exposure(30.0, true);
        REQUIRE(sdk.wait_for_call_count("start_exposure", 1, std::chrono::seconds(2)));
        fail_exposure_after(sdk, clock, std::chrono::seconds(5));
        REQUIRE(sdk.wait_for_call_count("start_exposure", 2, std::chrono::seconds(5)));  // the retry runs
        CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
        camera->abort_exposure();
    }
}

namespace {

// Issue #2414: a camera whose exposures take their length on the case's clock, connected at virtual time 1 s.
struct TimedExposureRig {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    std::unique_ptr<alpacacore::CameraDriver> camera;

    TimedExposureRig() {
        sdk.exposure_clock = &clock;
        clock.advance(std::chrono::seconds(1));
        camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
        connect_camera(*camera);
    }
};

// Steps the clock by `step` (the 50 ms status poll by default) each time the exposure body waits on it. Returns the
// clock time at which ImageReady first read true, or nothing when the exposure ended without a frame (a kept failure)
// or did not end within 20 s of real time.
std::optional<alpacacore::util::TaskClock::clock::time_point> step_until_image_ready(
    TimedExposureRig& rig, std::chrono::milliseconds step = std::chrono::milliseconds(50)) {
    const auto ended_at =
        alpacacore::test::step_until_exposure_end(*rig.camera, rig.clock, step, std::chrono::seconds(20));
    if (!ended_at.has_value()) return std::nullopt;
    try {
        if (rig.camera->get_image_ready()) return ended_at;
    } catch (const alpacacore::AlpacaException&) {
    }
    return std::nullopt;
}

}  // namespace

// Issue #2414: an ASI120MM Mini started soon after the previous download delivers a frame the camera began itself, so
// ImageReady went true 0.92-0.95 s after a 1 s StartExposure. A frame the SDK reports ready 800 ms into a 1 s
// exposure is never downloaded or served: the body stops it and triggers again at once, and ImageReady first reads
// true a full exposure after that new trigger. Light and dark frames take the same path.
TEST_CASE("ZWO fake SDK - a frame ready before its exposure could end is discarded and the exposure retaken",
          "[zwo][camera][unit][capture-session][stale-frame]") {
    TimedExposureRig rig;
    bool light = true;
    SECTION("light frame") {}
    SECTION("dark frame") { light = false; }
    rig.sdk.script_frame_ready_after({std::chrono::milliseconds(800)});
    const auto start = rig.clock.now();
    rig.camera->start_exposure(1.0, light);

    const auto ready_at = step_until_image_ready(rig);
    REQUIRE(ready_at.has_value());
    CHECK(*ready_at - start >= std::chrono::milliseconds(1800));  // the retake: triggered at 800 ms, plus 1 s
    CHECK(*ready_at - start <= std::chrono::milliseconds(1850));  // with no pacing wait before the first retake
    CHECK(rig.sdk.call_count("start_exposure") == 2);
    CHECK(rig.sdk.call_count("stop_exposure") == 1);            // the stale frame is dropped in the SDK
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 1);  // only the retake's frame is read
    CHECK(rig.camera->get_last_exposure_duration() == 1.0);
    CHECK_FALSE(rig.camera->get_image_array().data.empty());
}

// Issue #2414: the guard refuses only frames that cannot be fresh. A frame ready at its exposure's end, one 10 ms
// early in a 1.01 s exposure (inside the 20 ms fixed term) and one 100 ms early in a 100 s exposure (inside the 0.1 %
// term) are each served from the first trigger, with no stop and no second exposure.
TEST_CASE("ZWO fake SDK - a frame ready at its exposure's end is served with no extra exposure",
          "[zwo][camera][unit][capture-session][stale-frame]") {
    TimedExposureRig rig;
    double duration = 1.0;
    std::chrono::milliseconds expected_ready{1000};
    std::chrono::milliseconds step{50};
    SECTION("ready at the end") {}
    SECTION("ready 10 ms early in a 1.01 s exposure") {
        duration = 1.01;
        expected_ready = std::chrono::milliseconds(1000);
        rig.sdk.script_frame_ready_after({expected_ready});
    }
    SECTION("ready 100 ms early in a 100 s exposure") {
        duration = 100.0;
        expected_ready = std::chrono::milliseconds(99'900);
        step = std::chrono::milliseconds(100);  // fewer steps; the body still polls at 99.9 s
        rig.sdk.script_frame_ready_after({expected_ready});
    }
    const auto start = rig.clock.now();
    rig.camera->start_exposure(duration, true);

    const auto ready_at = step_until_image_ready(rig, step);
    REQUIRE(ready_at.has_value());
    CHECK(*ready_at - start >= expected_ready);
    CHECK(*ready_at - start < expected_ready + step);  // the poll that found it
    CHECK(rig.sdk.call_count("start_exposure") == 1);
    CHECK(rig.sdk.call_count("stop_exposure") == 0);
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 1);
    CHECK(rig.camera->get_last_exposure_duration() == Catch::Approx(duration));
}

// Issue #2414: the retakes share the retry count and budget of a failed exposure, so a camera that keeps delivering
// early frames cannot loop. Three frames each ready 800 ms into a 1 s exposure: two retakes, then the failure is kept
// (decision 0020 rule 3) and raised by ImageReady and ImageArray; no stale frame is ever read or served.
TEST_CASE("ZWO fake SDK - a camera that keeps delivering early frames fails the exposure after the retries",
          "[zwo][camera][unit][capture-session][stale-frame]") {
    TimedExposureRig rig;
    rig.sdk.script_frame_ready_after(
        {std::chrono::milliseconds(800), std::chrono::milliseconds(800), std::chrono::milliseconds(800)});
    rig.camera->start_exposure(1.0, true);

    CHECK_FALSE(step_until_image_ready(rig).has_value());
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    CHECK(rig.sdk.call_count("start_exposure") == 3);
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 0);
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    const std::string message = kept_failure(*rig.camera);
    CHECK(message.find("began before the exposure started after SDK retries") != std::string::npos);
    CHECK(error_code_of([&] { static_cast<void>(rig.camera->get_image_array()); }) == AlpacaError::DriverException);

    // The next StartExposure clears the kept failure, and an on-time frame is served.
    rig.camera->start_exposure(0.5, true);
    REQUIRE(step_until_image_ready(rig).has_value());
    CHECK(rig.sdk.call_count("start_exposure") == 4);
}

// Issue #2912 (ASI120MM Mini, SDK 1.41, Pi 5): once a long exposure is stopped, a long start that only rewrote the
// format at its own slow clock (#2850) hands back a frame begun before it, ready ~390 ms early, start after start,
// so the exposure after an AbortExposure failed every time with "began before the exposure started after SDK
// retries" (5 s aborted at 1 s, and 4 s aborted at 0.3 s, 10 of 10 on the rig). Every long trigger now writes the
// format at the fast clock first, which the rig answered with a fresh frame; the last write before the trigger still
// runs at the exposure's own clock.
TEST_CASE("ZWO fake SDK - a long exposure after a stopped long exposure delivers a fresh frame",
          "[zwo][camera][unit][capture-session][stale-frame]") {
    TimedExposureRig rig;
    rig.sdk.stale_after_long_stop = true;
    std::mutex hook_mutex;
    std::vector<long> register_at_format;  // since the last trigger
    std::vector<std::vector<long>> formats_before_trigger;
    rig.sdk.before_call = [&](const std::string& name) {
        if (name != "set_roi_format" && name != "start_exposure") return;
        long value = -1;
        bool is_auto = false;
        rig.sdk.raw_get_control_value(rig.sdk.camera.camera_id, FakeZWOSDK::ControlType::Exposure, value, is_auto);
        std::lock_guard lock(hook_mutex);
        if (name == "set_roi_format") {
            register_at_format.push_back(value);
        } else {
            formats_before_trigger.push_back(std::exchange(register_at_format, {}));
        }
    };
    constexpr double duration = 5.0;
    rig.camera->start_exposure(duration, true);
    REQUIRE(rig.sdk.wait_for_call_count("start_exposure", 1, std::chrono::seconds(2)));
    REQUIRE(rig.clock.wait_for_waiters(1, std::chrono::seconds(2)));
    rig.clock.advance(std::chrono::seconds(1));
    rig.camera->abort_exposure();
    REQUIRE(rig.sdk.wait_for_call_count("stop_exposure", 1, std::chrono::seconds(2)));  // the body's stop
    const int starts_before = rig.sdk.call_count("start_exposure");
    const auto start = rig.clock.now();
    rig.camera->start_exposure(duration, true);

    const auto ready_at = step_until_image_ready(rig);
    REQUIRE(ready_at.has_value());
    CHECK(*ready_at - start >= std::chrono::milliseconds(static_cast<long>(duration * 1000)));
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 1);
    std::lock_guard lock(hook_mutex);
    REQUIRE(static_cast<int>(formats_before_trigger.size()) > starts_before);
    for (const auto& writes : formats_before_trigger) {
        REQUIRE(writes.size() >= 2);
        CHECK(writes.front() <= 100'000);                                 // the fast-clock write
        CHECK(writes.back() == static_cast<long>(duration * 1'000'000));  // #2850: the snap's own clock last
    }
}

// Issue #2414 with #2187: a retake is a retry, so it starts only when it can end within 10 s of the exposure's own
// end. A frame ready 15 s into a 20 s exposure is refused, and its retake would end at ~35 s, past 20 + 10 s: the
// failure is kept at once, and the stale frame is neither retaken nor read.
TEST_CASE("ZWO fake SDK - an early frame with no time left for a retake fails the exposure at once",
          "[zwo][camera][unit][capture-session][stale-frame][retry-budget]") {
    TimedExposureRig rig;
    rig.sdk.script_frame_ready_after({std::chrono::seconds(15)});
    rig.camera->start_exposure(20.0, true);

    CHECK_FALSE(step_until_image_ready(rig, std::chrono::milliseconds(500)).has_value());
    REQUIRE(alpacacore::test::wait_exposure_end(*rig.camera, rig.clock));
    CHECK(rig.sdk.call_count("start_exposure") == 1);
    CHECK(rig.sdk.call_count("get_data_after_exposure") == 0);
    CHECK(rig.camera->get_camera_state() == alpacacore::CameraState::Idle);
    const std::string message = kept_failure(*rig.camera);
    CHECK(message.find("began before the exposure started; a retry would run past the client's exposure wait") !=
          std::string::npos);
    CHECK(error_code_of([&] { static_cast<void>(rig.camera->get_image_array()); }) == AlpacaError::DriverException);
}

namespace {

constexpr std::string_view kReplugAdvice = "Unplug its USB cable, plug it in again, then connect again";

// Issue #4393: a connected camera on a fake clock, and how often the log gave the replug advice.
struct StuckCameraRig {
    TimedExposureRig timed;
    FakeZWOSDK& sdk = timed.sdk;
    alpacacore::CameraDriver& camera = *timed.camera;
    std::atomic<int> advice_logged{0};
    alpacacore::test::CaseLogSink log{alpacacore::logging::LogLevel::Warn, [this](auto, std::string_view message) {
                                          if (message.find(kReplugAdvice) != std::string_view::npos) ++advice_logged;
                                      }};

    // One exposure the SDK fails on every attempt; the failure ImageReady raises.
    std::string failed_exposure() {
        constexpr auto failed = FakeZWOSDK::ExposureStatus::Failed;
        sdk.script_exposure_status({failed, failed, failed});
        camera.start_exposure(0.01, true);
        REQUIRE(alpacacore::test::wait_exposure_end(camera, timed.clock));
        CHECK(error_code_of([&] { static_cast<void>(camera.get_image_array()); }) == AlpacaError::DriverException);
        const std::string message = kept_failure(camera);
        CHECK(message.find("ZWO image acquisition failed: camera exposure failed after SDK retries") == 0);
        return message;
    }
    bool failure_advises() { return failed_exposure().find(kReplugAdvice) != std::string::npos; }
};

}  // namespace

// Issue #4393: an ASI120MM Mini that came back from a USB reset at full speed opened and answered reads, but failed
// every exposure until its cable was unplugged; reconnects and restarts did not help, and the error did not say so.
TEST_CASE("ZWO fake SDK - a camera that fails every exposure since the connect advises to replug it",
          "[zwo][camera][unit][capture-session][replug-advice]") {
    StuckCameraRig rig;
    CHECK_FALSE(rig.failure_advises());
    CHECK(rig.advice_logged == 0);
    CHECK(rig.failure_advises());
    CHECK(rig.failure_advises());
    CHECK(rig.advice_logged == 1);  // once per connect

    rig.camera.set_connected(false);
    rig.camera.set_connected(true);
    CHECK_FALSE(rig.failure_advises());  // the count starts again
    CHECK(rig.failure_advises());
    CHECK(rig.advice_logged == 2);
}

TEST_CASE("ZWO fake SDK - a camera that delivered a frame on this connection never advises to replug it",
          "[zwo][camera][unit][capture-session][replug-advice]") {
    StuckCameraRig rig;
    CHECK_FALSE(rig.failure_advises());
    rig.camera.start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(rig.camera, rig.timed.clock));
    REQUIRE(rig.camera.get_image_ready());
    for (int i = 0; i < 3; ++i) CHECK_FALSE(rig.failure_advises());
    CHECK(rig.advice_logged == 0);

    // The frame belongs to its connection: after a reconnect the camera can be stuck again.
    rig.camera.set_connected(false);
    rig.camera.set_connected(true);
    CHECK_FALSE(rig.failure_advises());
    CHECK(rig.failure_advises());
}

// Issue #4393: only an exposure the SDK failed counts. Each of these ends after one counted failure, so a second
// counted one would bring the advice.
TEST_CASE("ZWO fake SDK - an aborted, stopped, stale or lost exposure does not count towards the replug advice",
          "[zwo][camera][unit][capture-session][replug-advice]") {
    StuckCameraRig rig;
    auto& sdk = rig.sdk;
    auto& clock = rig.timed.clock;
    CHECK_FALSE(rig.failure_advises());

    SECTION("aborted") {
        rig.camera.start_exposure(5.0, true);
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        rig.camera.abort_exposure();
        REQUIRE(alpacacore::test::wait_exposure_end(rig.camera, clock));
        CHECK(kept_failure(rig.camera).empty());
        CHECK(rig.advice_logged == 0);
        CHECK(rig.failure_advises());
    }
    SECTION("aborted while the SDK reports the failure") {
        // The abort lands inside the status read that returns Failed, the last one the retries allow.
        std::atomic<int> reads{0};
        sdk.before_call = [&](const std::string& name) {
            if (name == "get_exposure_status" && ++reads == 3) rig.camera.abort_exposure();
        };
        constexpr auto failed = FakeZWOSDK::ExposureStatus::Failed;
        sdk.script_exposure_status({failed, failed, failed});
        rig.camera.start_exposure(0.01, true);
        REQUIRE(alpacacore::test::wait_exposure_end(rig.camera, clock));
        REQUIRE(reads == 3);
        CHECK(kept_failure(rig.camera).empty());
        CHECK(rig.advice_logged == 0);
    }
    SECTION("stopped") {
        // A StopExposure this early is not sent to the camera yet, and the exposure fails first.
        std::atomic<bool> stopped{false};
        sdk.before_call = [&](const std::string& name) {
            if (name == "get_exposure_status" && !stopped.exchange(true)) rig.camera.stop_exposure();
        };
        CHECK_FALSE(rig.failure_advises());
        REQUIRE(stopped);
        CHECK(rig.advice_logged == 0);
        CHECK(rig.failure_advises());
    }
    SECTION("stale frames") {
        constexpr std::chrono::milliseconds early{800};
        sdk.script_frame_ready_after({early, early, early});
        rig.camera.start_exposure(1.0, true);
        CHECK_FALSE(step_until_image_ready(rig.timed).has_value());
        const std::string message = kept_failure(rig.camera);
        CHECK(message.find("began before the exposure started after SDK retries") != std::string::npos);
        CHECK(message.find(kReplugAdvice) == std::string::npos);
        CHECK(rig.advice_logged == 0);
        CHECK(rig.failure_advises());
    }
    SECTION("a stale frame with no time left for a retake") {
        sdk.script_frame_ready_after({std::chrono::seconds(15)});
        rig.camera.start_exposure(20.0, true);
        CHECK_FALSE(step_until_image_ready(rig.timed, std::chrono::milliseconds(500)).has_value());
        const std::string message = kept_failure(rig.camera);
        CHECK(message.find("; a retry would run past the client's exposure wait") != std::string::npos);
        CHECK(message.find(kReplugAdvice) == std::string::npos);
        CHECK(rig.advice_logged == 0);
        CHECK(rig.failure_advises());
    }
    SECTION("lost camera") {
        rig.camera.start_exposure(5.0, true);
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        sdk.removed = true;
        clock.advance(std::chrono::milliseconds(50));
        REQUIRE(alpacacore::test::wait_until([&] { return !rig.camera.get_connected(); }));
        std::string message;
        CHECK(error_code_of([&] { static_cast<void>(rig.camera.get_image_ready()); }, &message) ==
              AlpacaError::NotConnected);
        CHECK(message.find(kReplugAdvice) == std::string::npos);
        rig.camera.set_connected(false);
        CHECK(rig.advice_logged == 0);
    }
}

// Issue #4393: the failure kept because a retry would outlast the client's wait is the one both reports show.
TEST_CASE("ZWO fake SDK - a failure with no time left for a retry counts towards the replug advice",
          "[zwo][camera][unit][capture-session][replug-advice][retry-budget]") {
    StuckCameraRig rig;
    rig.sdk.exposure_clock = nullptr;
    rig.sdk.auto_complete_exposure = false;
    for (const bool advises : {false, true}) {
        rig.camera.start_exposure(30.0, true);
        fail_exposure_after(rig.sdk, rig.timed.clock, std::chrono::seconds(15));
        REQUIRE(alpacacore::test::wait_exposure_end(rig.camera, rig.timed.clock));
        const std::string message = kept_failure(rig.camera);
        CHECK(message.find("camera exposure failed; a retry would run past the client's exposure wait") !=
              std::string::npos);
        CHECK((message.find(kReplugAdvice) != std::string::npos) == advises);
    }
}

TEST_CASE("ZWO fake SDK - exhausted retries never publish candidate metadata", "[zwo][camera][unit][last-exposure]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    for (const bool prior_success : {false, true}) {
        if (prior_success) {
            camera->start_exposure(0.01, true);
            REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
            REQUIRE(camera->get_image_ready());
        }
        std::chrono::system_clock::time_point prior_start{};
        if (prior_success) prior_start = camera->get_last_exposure_start_time();
        sdk.script_exposure_status({FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Failed,
                                    FakeZWOSDK::ExposureStatus::Failed});
        camera->start_exposure(0.02, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
        if (prior_success) {
            CHECK(camera->get_last_exposure_duration() == 0.01);
            CHECK(camera->get_last_exposure_start_time() == prior_start);
        } else {
            CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); }) ==
                  AlpacaError::InvalidOperation);
            CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_start_time()); }) ==
                  AlpacaError::InvalidOperation);
        }
    }
}

// Rule 9 (issue #1981): LastExposure* are committed by the frame after the download, not at the SDK's Success status,
// and a download failure keeps the values of the last good frame.
TEST_CASE("ZWO fake SDK - LastExposure is committed with the frame after the download",
          "[zwo][camera][unit][capture-session][last-exposure]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.01, true);
    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const int held_duration = error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); });
    const int held_start = error_code_of([&] { static_cast<void>(camera->get_last_exposure_start_time()); });
    sdk.release_download();
    REQUIRE(download_started);
    CHECK(held_duration == AlpacaError::InvalidOperation);
    CHECK(held_start == AlpacaError::InvalidOperation);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.01);
    const auto good_start = camera->get_last_exposure_start_time();

    sdk.download_error = "transfer failed after acquisition";
    camera->start_exposure(0.02, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(camera->get_last_exposure_duration() == 0.01);
    CHECK(camera->get_last_exposure_start_time() == good_start);
}

TEST_CASE("ZWO fake SDK - retry trigger failure stays failed without publishing",
          "[zwo][camera][unit][last-exposure]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.auto_complete_exposure = false;
    camera->start_exposure(0.01, true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the body polls between waits
    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Failed);
    sdk.fail_exposure_start = true;  // the retry's trigger fails
    clock.advance(std::chrono::milliseconds(50));
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    const int starts = sdk.call_count("start_exposure");
    CHECK(starts == 2);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("get_data_after_exposure") == 0);
    clock.advance(std::chrono::seconds(1));
    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Failed);
    static_cast<void>(camera->get_camera_state());
    CHECK(sdk.call_count("start_exposure") == starts);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); }) ==
          AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_start_time()); }) ==
          AlpacaError::InvalidOperation);
    sdk.auto_complete_exposure = true;
    camera->start_exposure(0.02, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.02);
}

// Rules 4 and 5 (issue #1981): an AbortExposure during the retry pacing cancels the body, and the clock that would have
// released the next retry re-triggers nothing.
TEST_CASE("ZWO fake SDK - a cancelled body never re-triggers the exposure",
          "[zwo][camera][unit][capture-session][last-exposure]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.auto_complete_exposure = false;
    sdk.fail_every_exposure = true;  // every start reports Failed: the first retry runs at once, the second is paced
    camera->start_exposure(0.01, true);
    REQUIRE(sdk.wait_for_call_count("start_exposure", 2, std::chrono::seconds(2)));
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(2)));  // the 250 ms pacing wait before retry 2
    // Counted before the abort: AbortExposure joins the body, so a re-trigger that slips past the cancel lands inside.
    const int starts = sdk.call_count("start_exposure");
    camera->abort_exposure();
    clock.advance(std::chrono::seconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(sdk.call_count("start_exposure") == starts);
    CHECK(clock.waiter_count() == 0);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(camera->get_image_ready());  // an abort keeps no failure
    CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); }) ==
          AlpacaError::InvalidOperation);
}

TEST_CASE("ZWO fake SDK - lazy download preserves padded ROI pixels", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);

    camera->set_num_x(7);
    camera->set_num_y(3);
    camera->set_start_x(9);  // the padded eight-pixel ROI shifts left and crops one column
    camera->set_start_y(5);  // the effective ROI shifts upward and crops one source row
    sdk.frame_bytes = make_raw16_frame(8, 4);
    CHECK(error_code_of([&] { camera->start_exposure(std::numeric_limits<double>::quiet_NaN(), true); }) ==
          AlpacaError::InvalidValue);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));

    CHECK(camera->get_image_ready());
    const int roi_reads = sdk.call_count("get_roi_format");
    const int start_reads = sdk.call_count("get_start_pos");
    CHECK(camera->get_image_ready());
    static_cast<void>(camera->get_camera_state());
    CHECK(sdk.call_count("get_roi_format") == roi_reads);  // the getters make no SDK call
    CHECK(sdk.call_count("get_start_pos") == start_reads);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);  // the body downloaded the frame before ImageReady

    const auto image = camera->get_image_array();
    REQUIRE(image.rank == 2);
    REQUIRE(image.width == 7);
    REQUIRE(image.height == 3);
    CHECK(image.data[0] == 10);
    CHECK(image.data[6] == 16);
    CHECK(image.data[14] == 26);
    CHECK(camera->get_image_ready());
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
    camera->set_num_x(8);  // the next exposure's width: the image keeps its own (issue #3839)
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().width == 7);
}

TEST_CASE("ZWO fake SDK - full-frame binned dimensions survive ROI alignment", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.max_width = 6248;
    sdk.camera.max_height = 4178;
    sdk.camera.supported_bins = {1, 2, 3, 4};
    sdk.frame_bytes.assign(static_cast<std::size_t>(6248 / 2) * (4178 / 2) * 2, 0xff);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);

    for (const int bin : {2, 3, 4}) {
        camera->set_bin_x(bin);
        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        const auto image = camera->get_image_array();
        const int requested_width = 6248 / bin;
        const int requested_height = 4178 / bin;
        REQUIRE(image.rank == 2);
        CHECK(image.width == requested_width);
        CHECK(image.height == requested_height);
        CHECK(image.data.size() == static_cast<std::size_t>(requested_width) * requested_height);
        CHECK(image.data.front() == 65535);
        CHECK(image.data[static_cast<std::size_t>(requested_width - 1)] == 0);
        if (bin == 2) {
            const auto penultimate_row = static_cast<std::size_t>(requested_height - 2) * requested_width;
            const auto last_row = static_cast<std::size_t>(requested_height - 1) * requested_width;
            CHECK(image.data[penultimate_row] == 65535);
            CHECK(image.data[last_row] == 0);
        }
    }
}

TEST_CASE("FakeZWOSDK - the ConformU camera takes every bin up to MaxBin and a full frame at each",
          "[zwo][camera][unit]") {
    // Falsified by: conformu_camera() with the default 16-pixel sensor (a full frame at bin 4 is 4 wide, which the
    // width alignment refuses) or without bin 3 listed under MaxBin 4.
    FakeZWOSDK sdk;
    sdk.camera = FakeZWOSDK::conformu_camera();
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);

    REQUIRE(camera->get_max_bin_x() == 4);
    for (int bin = 1; bin <= camera->get_max_bin_x(); ++bin) {
        INFO("bin " << bin);
        camera->set_bin_x(bin);
        camera->set_bin_y(bin);
        camera->set_num_x(camera->get_camera_x_size() / bin);
        camera->set_num_y(camera->get_camera_y_size() / bin);
        CHECK(error_code_of([&] { camera->start_exposure(0.001, true); }) == 0);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        const auto image = camera->get_image_array();
        CHECK(image.width == camera->get_camera_x_size() / bin);
        CHECK(image.height == camera->get_camera_y_size() / bin);
    }
}

// The wrapper reports each camera's SDK slot (zwo_sdk_wrapper.cpp enumerate_cameras, get_camera_info_by_id,
// get_camera_info_by_index), and the dew heater's index binding matches on it (#2697). Falsified by: any of the three
// FakeZWOSDK lookups leaving slot_index at its -1 default.
TEST_CASE("FakeZWOSDK - enumeration and the index lookup report each camera's SDK slot", "[zwo][camera][unit]") {
    alpacacore::test::FakeZWOSDK sdk;
    sdk.set_units({{3, "serial-a"}, {7, "serial-b"}});
    const auto cameras = sdk.enumerate_cameras();
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].camera_id == 3);
    CHECK(cameras[0].slot_index == 0);
    CHECK(cameras[1].camera_id == 7);
    CHECK(cameras[1].slot_index == 1);
    alpacacore::vendor::zwo::ZWOCameraInfo info;
    REQUIRE(sdk.get_camera_info_by_index(1, info));
    CHECK(info.camera_id == 7);
    CHECK(info.slot_index == 1);
    // The fake's by-id lookup answers only an open camera (a known parity gap, fake_zwo_sdk.h).
    const auto opened = sdk.open_camera_link(7);
    info = {};
    CHECK((sdk.get_camera_info_by_id(7, info) && info.slot_index == 1));
    sdk.close_camera_link(7, opened.link);
}

TEST_CASE("FakeZWOSDK - a target temperature outside the SDK's range is refused as InvalidValue",
          "[zwo][camera][unit]") {
    // Falsified by: the TargetTemperature caps spanning -500 to 300 and the fake storing any value (-273.25 C and
    // 100 C accepted), or a range that refuses the ends it lists (-40 C and +30 C).
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);

    camera->set_set_ccd_temperature(-10.0);
    for (const double setpoint : {-273.25, -40.5, 30.5, 100.0}) {
        INFO("set point " << setpoint);
        CHECK(error_code_of([&] { camera->set_set_ccd_temperature(setpoint); }) == AlpacaError::InvalidValue);
        CHECK(camera->get_set_ccd_temperature() == -10.0);
    }
    for (const double setpoint : {-40.0, 30.0}) {
        INFO("set point " << setpoint);
        camera->set_set_ccd_temperature(setpoint);
        CHECK(camera->get_set_ccd_temperature() == setpoint);
    }
    // The fake refuses an out-of-range write where the SDK clamps it (ASICamera2.h:443, decision 0015 rule 4): the
    // driver's own caps check is what stops a set point on a real camera, never the SDK.
    CHECK(error_code_of([&] {
              sdk.raw_set_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::TargetTemperature, 100, false);
          }) == AlpacaError::InvalidValue);
}

// Rule 10 (issue #1981): an SDK error while setting the exposure register or triggering the exposure no longer raises
// from StartExposure; it ends the exposure and ImageReady raises it. The new start discarded the earlier image; the
// earlier LastExposure* stay.
TEST_CASE("ZWO fake SDK - an SDK error at the exposure start surfaces through ImageReady",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    const auto start = camera->get_last_exposure_start_time();

    for (const bool register_write : {true, false}) {
        if (register_write) {
            sdk.fail_exposure_register_write = true;
        } else {
            sdk.fail_exposure_start = true;
        }
        CHECK(error_code_of([&] { camera->start_exposure(0.002, true); }) == 0);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
        CHECK(camera->get_last_exposure_duration() == 0.001);
        CHECK(camera->get_last_exposure_start_time() == start);
    }
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
}

TEST_CASE("ZWO fake SDK - post-open connect failure closes the handle and can reconnect", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.supported_formats.clear();
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);

    CHECK(error_code_of([&] { camera->set_connected(true); }) == AlpacaError::DriverException);
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.open_count() == 0);
    CHECK(sdk.call_count("close_camera") == 1);

    sdk.camera.supported_formats = {FakeZWOSDK::ImageType::Raw16};
    camera->set_connected(true);
    CHECK(camera->get_connected());
    CHECK(sdk.open_count() == 1);
    camera->set_connected(false);
    CHECK(sdk.open_count() == 0);
}

TEST_CASE("ZWO fake SDK - geometry changes preserve last-exposure metadata", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    const auto last_image = camera->get_image_array();
    const auto last_start = camera->get_last_exposure_start_time();
    const double last_duration = camera->get_last_exposure_duration();
    const auto check_history = [&] {
        CHECK(camera->get_last_exposure_start_time() == last_start);
        CHECK(camera->get_last_exposure_duration() == last_duration);
    };

    const int stop_calls = sdk.call_count("stop_exposure");
    camera->abort_exposure();  // an idle abort leaves the downloaded image and metadata available
    check_history();
    CHECK(camera->get_image_array().data == last_image.data);
    CHECK(sdk.call_count("stop_exposure") == stop_calls);
    camera->stop_exposure();  // an idle stop is also a no-op
    check_history();
    CHECK(camera->get_image_array().data == last_image.data);
    CHECK(sdk.call_count("stop_exposure") == stop_calls);
    camera->set_bin_x(2);
    check_history();
    camera->set_bin_y(2);
    check_history();
    camera->set_num_x(7);
    check_history();
    camera->set_num_y(3);
    check_history();
    camera->set_start_x(1);
    check_history();
    camera->set_start_x(1);
    check_history();
    camera->set_start_y(1);
    check_history();
    camera->abort_exposure();
    check_history();
    camera->stop_exposure();
    check_history();
    CHECK(camera->get_image_ready());  // #3839
    CHECK(camera->get_image_array().data == last_image.data);
}

TEST_CASE("ZWO fake SDK - ImageArray while exposing is asked too early", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.auto_complete_exposure = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_call_count("get_exposure_status", 1, std::chrono::seconds(2)));  // triggered, now polling
    REQUIRE_FALSE(camera->get_image_ready());

    // Issue #1167: the "still exposing" answer is the ICameraV4 InvalidOperation, logged at DEBUG.
    bool thrown = false;
    try {
        static_cast<void>(camera->get_image_array());
    } catch (const AlpacaException& ex) {
        thrown = true;
        CHECK(ex.error_code() == AlpacaError::InvalidOperation);
        CHECK(ex.is_asked_too_early());
    }
    CHECK(thrown);

    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK_FALSE(camera->get_image_array().data.empty());
}

TEST_CASE("ZWO fake SDK - overlapping start is rejected without replacing the active exposure", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.auto_complete_exposure = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_call_count("get_exposure_status", 1, std::chrono::seconds(2)));

    CHECK_FALSE(camera->get_image_ready());
    const int starts = sdk.call_count("start_exposure");
    CHECK(error_code_of([&] { camera->start_exposure(0.002, true); }) == AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("start_exposure") == starts);
    CHECK_FALSE(camera->get_image_ready());

    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.001);

    // A start during the download is refused as well, and the frame being downloaded is the one published.
    sdk.auto_complete_exposure = true;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    sdk.hold_download();
    camera->start_exposure(0.003, true);
    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const int code_in_download = error_code_of([&] { camera->start_exposure(0.004, true); });
    sdk.release_download();
    REQUIRE(download_started);
    CHECK(code_in_download == AlpacaError::InvalidOperation);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.003);
    CHECK(camera->get_image_array().data.front() == 1);
    CHECK(sdk.call_count("start_exposure") == starts + 1);
}

// Rules 3 and 10 (issue #1981): StartExposure returns at once and the new start discards the previous frame, so
// ImageReady reads false, and ImageArray is asked too early, while the body is still in the SDK trigger.
TEST_CASE("ZWO fake SDK - ImageReady is false from StartExposure until the new frame is in",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());

    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool start_entered = false;
    bool release_start = false;
    sdk.before_call = [&](const std::string& name) {
        if (name != "start_exposure") return;
        std::unique_lock lock(gate_mutex);
        start_entered = true;
        gate_cv.notify_all();
        gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return release_start; });  // bounded: no hang if red
    };
    const int start_code = error_code_of([&] { camera->start_exposure(0.002, true); });
    bool trigger_held = false;
    {
        std::unique_lock lock(gate_mutex);
        trigger_held = gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return start_entered; });
    }
    const bool returned_before_trigger = !release_start;
    const int ready_code = error_code_of([&] { CHECK_FALSE(camera->get_image_ready()); });
    const int array_code = error_code_of([&] { static_cast<void>(camera->get_image_array()); });
    {
        std::lock_guard lock(gate_mutex);
        release_start = true;
    }
    gate_cv.notify_all();

    CHECK(start_code == 0);
    CHECK(trigger_held);
    CHECK(returned_before_trigger);
    CHECK(ready_code == 0);
    CHECK(array_code == AlpacaError::InvalidOperation);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_last_exposure_duration() == 0.002);
}

TEST_CASE("ZWO ASI camera - padding a full-width SDK dimension fits the last aligned pixel", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.max_width = std::numeric_limits<int>::max();
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    REQUIRE_NOTHROW(camera->set_bin_x(1));
    const auto roi = sdk.raw_get_roi_format(sdk.camera.camera_id);
    CHECK(roi.width == sdk.camera.max_width - sdk.camera.max_width % 8);
    CHECK(camera->get_num_x() == sdk.camera.max_width);
}

TEST_CASE("ZWO ASI camera - an RGB frame exceeding the SDK buffer length fails before download",
          "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.max_width = std::numeric_limits<int>::max() - 7;
    sdk.camera.max_height = std::numeric_limits<int>::max() - 1;
    sdk.camera.is_color = true;
    sdk.camera.supported_formats = {FakeZWOSDK::ImageType::Rgb24};
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    std::string message;
    int code = 0;
    REQUIRE(alpacacore::test::zwo_eventually([&] {
        code = error_code_of([&] { (void)camera->get_image_ready(); }, &message);
        return code != 0;
    }));
    CHECK(code == AlpacaError::DriverException);
    CHECK(message.find("frame size exceeds the SDK buffer limit") != std::string::npos);
    CHECK(sdk.call_count("get_data_after_exposure") == 0);
}

TEST_CASE("ZWO fake SDK - RGB24 download converts BGR bytes to RGB channels", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.is_color = true;
    sdk.camera.supported_formats = {FakeZWOSDK::ImageType::Rgb24};
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->set_num_x(7);
    camera->set_num_y(3);
    camera->set_start_x(9);
    sdk.frame_bytes.resize(8 * 4 * 3);
    for (std::size_t pixel = 0; pixel < 8 * 4; ++pixel) {
        const auto offset = pixel * 3;
        sdk.frame_bytes[offset] = static_cast<std::uint8_t>(pixel * 3 + 3);      // B
        sdk.frame_bytes[offset + 1] = static_cast<std::uint8_t>(pixel * 3 + 2);  // G
        sdk.frame_bytes[offset + 2] = static_cast<std::uint8_t>(pixel * 3 + 1);  // R
    }
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));

    const auto image = camera->get_image_array();
    REQUIRE(image.rank == 3);
    REQUIRE(image.width == 7);
    REQUIRE(image.height == 3);
    CHECK(image.data[0] == 4);
    CHECK(image.data[1] == 5);
    CHECK(image.data[2] == 6);
    CHECK(image.data[3] == 7);
    CHECK(image.data[4] == 8);
    CHECK(image.data[5] == 9);
}

TEST_CASE("ZWO fake SDK - lazy download failure stays visible and later exposure recovers", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.download_error = "scripted bulk-transfer failure";
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));

    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);

    camera->abort_exposure();  // idle: the kept failure stays until the next start (issue #1981)
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);

    sdk.download_error.clear();
    sdk.frame_bytes = make_raw16_frame(16, 8);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    const auto image = camera->get_image_array();
    CHECK(image.width == 16);
    CHECK(image.height == 8);
    CHECK(image.data.front() == 1);
    CHECK(camera->get_image_ready());
    CHECK(sdk.call_count("get_data_after_exposure") == 2);
}

TEST_CASE("ZWO fake SDK - status read failure and exhausted retries stay visible and recover", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);

    sdk.set_exposure_status_error("scripted status-read failure");
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);

    sdk.set_exposure_status_error("");
    sdk.script_exposure_status(
        {FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Failed});
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));  // the second retry waits 250 ms of real time
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("start_exposure") == 4);

    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
}

TEST_CASE("ZWO fake SDK - reconnect clears status, ROI and transfer failures", "[zwo][camera][unit]") {
    enum class Failure { Status, Roi, Download };
    for (const Failure failure : {Failure::Status, Failure::Roi, Failure::Download}) {
        FakeZWOSDK sdk;
        sdk.frame_bytes = make_raw16_frame(16, 8);
        auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
        connect_camera(*camera);
        if (failure == Failure::Status) {
            sdk.set_exposure_status_error("scripted status-read failure");
        } else if (failure == Failure::Roi) {
            sdk.roi_readback_override = FakeZWOSDK::ROIDescription{0, 8, 1, FakeZWOSDK::ImageType::Raw16};
        } else {
            sdk.download_error = "scripted bulk-transfer failure";
        }
        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);

        camera->set_connected(false);
        sdk.set_exposure_status_error("");
        sdk.roi_readback_override.reset();
        sdk.download_error.clear();
        camera->set_connected(true);
        CHECK_FALSE(camera->get_image_ready());
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::InvalidOperation);

        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        REQUIRE(camera->get_image_ready());
        CHECK(camera->get_image_array().data.front() == 1);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }
}

TEST_CASE("ZWO fake SDK - successful raw16 conversion preserves values above one byte", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.max_width = 32;
    sdk.camera.max_height = 16;
    sdk.frame_bytes = make_raw16_frame(32, 16);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));

    const auto image = camera->get_image_array();
    REQUIRE(image.rank == 2);
    CHECK(image.data[255] == 256);
}

TEST_CASE("ZWO fake SDK - Raw8 and Y8 formats publish rank-two images", "[zwo][camera][unit]") {
    for (const auto format : {FakeZWOSDK::ImageType::Raw8, FakeZWOSDK::ImageType::Y8}) {
        FakeZWOSDK sdk;
        sdk.camera.supported_formats = {format};
        sdk.frame_bytes.resize(16 * 8, 0x5a);
        auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
        connect_camera(*camera);
        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));

        const auto image = camera->get_image_array();
        CHECK(image.rank == 2);
        CHECK(image.data.front() == 0x5a);
    }
}

// Rules 4 and 10 (issue #1981): ImageReady is true only after the download, so a download that fails is never seen
// as ready: every read until the next StartExposure raises the kept failure.
TEST_CASE("ZWO fake SDK - a download failure is kept: ImageReady raises and is never true",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.download_error = "scripted bulk-transfer failure";
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);

    bool ever_ready = false;
    int code = 0;
    const bool raised = alpacacore::test::zwo_eventually([&] {
        code = error_code_of([&] { ever_ready = camera->get_image_ready() || ever_ready; });
        return code != 0;
    });
    CHECK(raised);
    CHECK_FALSE(ever_ready);
    CHECK(code == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
}

// Rule 6 (issue #1981): the body downloads the frame once, before ImageReady is true; ImageArray reads copy it and
// make no SDK call, so concurrent reads return the one downloaded frame.
TEST_CASE("ZWO fake SDK - concurrent ImageArray reads return the one downloaded frame",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(sdk.call_count("get_data_after_exposure") == 1);  // downloaded before any ImageArray read
    const int roi_reads = sdk.call_count("get_roi_format");

    alpacacore::ImageArray first;
    alpacacore::ImageArray second;
    std::atomic<int> first_code{-1};
    std::atomic<int> second_code{-1};
    std::thread first_reader([&] { first_code.store(worker_code_of([&] { first = camera->get_image_array(); })); });
    std::thread second_reader([&] { second_code.store(worker_code_of([&] { second = camera->get_image_array(); })); });
    first_reader.join();
    second_reader.join();

    CHECK(first_code.load() == 0);
    CHECK(second_code.load() == 0);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
    CHECK(sdk.call_count("get_roi_format") == roi_reads);
    CHECK(first.data == second.data);
    CHECK(first.data.front() == 1);
}

TEST_CASE("ZWO fake SDK - mismatched ROI metadata cannot publish ready", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    for (const auto& roi : {FakeZWOSDK::ROIDescription{0, 8, 1, FakeZWOSDK::ImageType::Raw16},
                            FakeZWOSDK::ROIDescription{8, 8, 1, FakeZWOSDK::ImageType::Raw16},
                            FakeZWOSDK::ROIDescription{16, 6, 1, FakeZWOSDK::ImageType::Raw16},
                            FakeZWOSDK::ROIDescription{16, 8, 2, FakeZWOSDK::ImageType::Raw16},
                            FakeZWOSDK::ROIDescription{16, 8, 1, FakeZWOSDK::ImageType::Raw8}}) {
        sdk.roi_readback_override = roi;
        camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::wait_exposure_end(*camera));
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
        CHECK(sdk.call_count("get_data_after_exposure") == 0);
    }

    sdk.roi_readback_override.reset();
    sdk.start_readback_override = FakeZWOSDK::StartPosition{1, 0};
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_ready()); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
    CHECK(sdk.call_count("get_data_after_exposure") == 0);

    sdk.start_readback_override.reset();
    sdk.frame_bytes = make_raw16_frame(16, 8);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
}

TEST_CASE("ZWO fake SDK - abort rejects an in-flight lazy download", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.001, true);

    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const int abort_code = error_code_of([&] { camera->abort_exposure(); });
    const int stop_calls = sdk.call_count("stop_exposure");
    sdk.release_download();

    CHECK(download_started);
    CHECK(abort_code == AlpacaError::InvalidOperation);
    CHECK(stop_calls == 0);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);

    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
}

TEST_CASE("ZWO fake SDK - stop leaves an in-flight lazy download alone", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.001, true);

    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const int stop_code = error_code_of([&] { camera->stop_exposure(); });
    const int stop_calls = sdk.call_count("stop_exposure");
    sdk.release_download();

    CHECK(download_started);
    CHECK(stop_code == 0);
    CHECK(stop_calls == 0);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
}

TEST_CASE("ZWO fake SDK - disconnect waits for the lazy download before close", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    sdk.stop_releases_download = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.001, true);

    std::atomic<bool> disconnected{false};
    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    std::thread disconnect([&] {
        camera->set_connected(false);
        disconnected.store(true);
    });
    const auto stop_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (sdk.call_count("stop_exposure") == 0 && std::chrono::steady_clock::now() < stop_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool stop_seen = sdk.call_count("stop_exposure") > 0;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));  // the Disconnect now waits for the body's transfer
    const bool close_waited = !disconnected.load() && sdk.open_count() == 1 && sdk.call_count("close_camera") == 0;
    std::atomic<int> bin_error{0};
    std::atomic<bool> cached_getter_done{false};
    std::thread cached_getter([&] {
        bin_error.store(worker_code_of([&] { (void)camera->get_bin_x(); }));
        cached_getter_done.store(true);
    });
    const auto getter_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    while (!cached_getter_done.load() && std::chrono::steady_clock::now() < getter_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool cached_getter_unblocked = cached_getter_done.load();
    sdk.release_download();
    disconnect.join();
    cached_getter.join();

    CHECK(download_started);
    CHECK(stop_seen);
    CHECK(close_waited);
    CHECK(cached_getter_unblocked);
    CHECK(bin_error.load() == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::NotConnected);
    CHECK_FALSE(sdk.closed_during_download());
    CHECK(sdk.open_count() == 0);
}

TEST_CASE("ZWO fake SDK - first CCDTemperature read after connect skips the SDK's placeholder 0",
          "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.zero_temperature_reads_after_open = 2;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    // The control cache is only reachable through the SDK: seed the real reading.
    camera->set_connected(true);
    sdk.raw_set_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Temperature, 215, false);
    const int connect_reads = sdk.call_count("get_control_value");

    CHECK(camera->get_ccd_temperature() == Catch::Approx(21.5));
    CHECK(sdk.call_count("get_control_value") >= connect_reads + 2);

    // Later reads: one SDK call each, no added delay.
    const int before = sdk.call_count("get_control_value");
    const auto start = std::chrono::steady_clock::now();
    CHECK(camera->get_ccd_temperature() == Catch::Approx(21.5));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(40));
    CHECK(sdk.call_count("get_control_value") == before + 1);

    // Reconnect re-arms the first-read handling.
    camera->set_connected(false);
    camera->set_connected(true);
    CHECK(camera->get_ccd_temperature() == Catch::Approx(21.5));
}

TEST_CASE("ZWO fake SDK - a first CCDTemperature read that stays 0 returns 0.0 within the bound",
          "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.zero_temperature_reads_after_open = 1000;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    camera->set_connected(true);
    const int connect_reads = sdk.call_count("get_control_value");

    const auto start = std::chrono::steady_clock::now();
    CHECK(camera->get_ccd_temperature() == Catch::Approx(0.0));
    CHECK(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(600));
    CHECK(sdk.call_count("get_control_value") == connect_reads + 6);

    // The retry is spent: the next read is a single SDK call.
    CHECK(camera->get_ccd_temperature() == Catch::Approx(0.0));
    CHECK(sdk.call_count("get_control_value") == connect_reads + 7);
}

TEST_CASE("FakeZWOSDK behind LockedZWOSDK - forwards every entry point", "[zwo][camera][unit][fake-sdk]") {
    using namespace alpacacore::vendor::zwo;
    FakeZWOSDK fake;
    alpacacore::test::LockedZWOSDK sdk(fake);
    ZWOCameraInfo info;
    long value = 0;
    bool is_auto = true;
    std::vector<std::uint8_t> buf(16 * 8 * 2, 0);
    fake.frame_bytes.assign(buf.size(), 0x5a);
    const int id = fake.camera.camera_id;

    CHECK(sdk.enumerate_cameras().size() == 1);
    CHECK(sdk.enumerate_identified_cameras().size() == 1);
    const auto opened = sdk.open_camera_link(id);
    CHECK(opened.serial == "FAKE-ZWO-17");
    CHECK(sdk.get_camera_info_by_id(id, info));
    CHECK(sdk.get_camera_info_by_index(0, info));
    CHECK_FALSE(sdk.get_camera_info_by_index(3, info));
    // Every per-device call runs under the open's link (issue #1667); the decorator forwards with_link too.
    sdk.with_link(id, opened.link, [&] {
        CHECK(sdk.get_control_caps(id).size() == 10);
        sdk.set_control_value(id, ZWOControlType::Gain, 42, false);
        CHECK(sdk.get_control_value(id, ZWOControlType::Gain, value, is_auto));
        CHECK(value == 42);
        sdk.set_roi_format(id, 16, 8, 1, ZWOImageType::Raw16);
        CHECK(sdk.get_roi_format(id).width == 16);
        sdk.set_start_pos(id, 2, 4);
        CHECK(sdk.get_start_pos(id).start_x == 2);
        sdk.start_exposure(id, false);
        CHECK(sdk.get_exposure_status(id) == ZWOExposureStatus::Success);
        sdk.get_data_after_exposure(id, buf.data(), static_cast<long>(buf.size()));
        CHECK(buf[0] == 0x5a);
        sdk.stop_exposure(id);
        sdk.pulse_guide_on(id, ZWOGuideDirection::North);
        sdk.pulse_guide_off(id, ZWOGuideDirection::North);
        CHECK(sdk.get_serial_number(id) == "FAKE-ZWO-17");
    });
    CHECK(sdk.get_sdk_version() == "fake-zwo-sdk-1.0");
    sdk.close_camera_link(id, opened.link);

    for (const char* name : {"enumerate_cameras",     "enumerate_identified_cameras",
                             "get_camera_info_by_id", "get_camera_info_by_index",
                             "open_camera",           "init_camera",
                             "close_camera",          "get_control_caps",
                             "get_control_value",     "set_control_value",
                             "get_roi_format",        "set_roi_format",
                             "get_start_pos",         "set_start_pos",
                             "start_exposure",        "stop_exposure",
                             "get_exposure_status",   "get_data_after_exposure",
                             "pulse_guide_on",        "pulse_guide_off",
                             "get_serial_number",     "get_sdk_version"}) {
        INFO(name);
        CHECK(fake.call_count(name) >= 1);
    }
}

// ---- The camera opens through the shared open table (issue #1667) ----

// Falsified by: SharedOpenTable::close() acting on a link that is not the open's current one (a close from a holder
// of an earlier open closes the handle a later Connect opened).
TEST_CASE("ZWO fake SDK - a stale close does not close another holder's open", "[zwo][camera][unit][link]") {
    FakeZWOSDK sdk;
    const int id = sdk.camera.camera_id;
    const auto first = sdk.open_camera_link(id);
    sdk.close_camera_link(id, first.link);
    CHECK(sdk.open_count() == 0);

    const auto second = sdk.open_camera_link(id);
    REQUIRE(second.link != first.link);
    sdk.close_camera_link(id, first.link);  // the earlier holder closes again
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.call_count("close_camera") == 1);
    sdk.close_camera_link(id, second.link);
    CHECK(sdk.open_count() == 0);
}

// Falsified by: SharedOpenTable::open() sharing a held id without reading its serial (the dead handle of a replugged
// unit, or another camera behind the same id, is handed to the new holder).
TEST_CASE("ZWO fake SDK - an open of a held id whose serial changed closes it and reopens",
          "[zwo][camera][unit][link]") {
    FakeZWOSDK sdk;
    const int id = sdk.camera.camera_id;
    const auto first = sdk.open_camera_link(id);
    CHECK(first.serial == "FAKE-ZWO-17");
    sdk.serial = "FAKE-ZWO-99";

    const auto second = sdk.open_camera_link(id);

    CHECK(second.serial == "FAKE-ZWO-99");
    CHECK(second.link != first.link);
    CHECK(sdk.call_count("close_camera") == 1);
    CHECK(sdk.call_count("init_camera") == 2);
    CHECK(sdk.open_count() == 1);
    // The first holder's link is retired: its call is refused.
    CHECK(error_code_of([&] { sdk.with_link(id, first.link, [&] { (void)sdk.get_roi_format(id); }); }) ==
          AlpacaError::NotConnected);
}

// Finding on the old wrapper: close_camera() threw before it erased its bookkeeping, so after a failed close the next
// open skipped ASIInitCamera. Falsified by: SharedOpenTable::close() erasing the entry only after real_close()
// succeeded (the reopen shares the dead entry and the real open, which includes the init, never runs).
TEST_CASE("ZWO fake SDK - a close that throws still lets the next open initialise the camera",
          "[zwo][camera][unit][link]") {
    FakeZWOSDK sdk;
    const int id = sdk.camera.camera_id;
    const auto first = sdk.open_camera_link(id);
    sdk.fail_close = true;
    CHECK(error_code_of([&] { sdk.close_camera_link(id, first.link); }) == AlpacaError::DriverException);
    sdk.fail_close = false;

    const auto again = sdk.open_camera_link(id);

    CHECK(again.link != first.link);
    CHECK(sdk.call_count("init_camera") == 2);
    CHECK(sdk.holders(id) == 1);
    sdk.close_camera_link(id, again.link);
}

// Falsified by: fake_zwo_sdk.h get_control_value() checking the enumeration after every not-readable answer (the
// unreadable bandwidth control asks it too), where the wrapper checks only after a generic code (issue #1667).
TEST_CASE("FakeZWOSDK - only a generic not-readable control answer asks the enumeration",
          "[zwo][camera][unit][fake-sdk]") {
    FakeZWOSDK sdk;
    const int id = sdk.camera.camera_id;
    const auto opened = sdk.open_camera_link(id);
    long value = 0;
    bool is_auto = false;

    sdk.fail_bandwidth_read = true;  // a control the camera cannot read: no evidence of a pull
    sdk.with_link(id, opened.link, [&] {
        CHECK_FALSE(sdk.get_control_value(id, FakeZWOSDK::ControlType::BandwidthOverload, value, is_auto));
    });
    CHECK(sdk.call_count("listed") == 0);

    sdk.fail_heater_read = true;  // a generic code: the camera list is asked, and still lists it
    sdk.with_link(id, opened.link, [&] {
        CHECK_FALSE(sdk.get_control_value(id, FakeZWOSDK::ControlType::AntiDewHeater, value, is_auto));
    });
    CHECK(sdk.call_count("listed") == 1);
    sdk.close_camera_link(id, opened.link);
}

// User report (5.0.2, issue #1958): the SDK gives the bound camera's id to another body while the bound one is away,
// and the disconnected name was read by that id. Falsified by: zwo_camera_driver.cpp
// refresh_cached_camera_info_if_needed() adopting the by-id read without comparing its model to
// expected_model().
TEST_CASE("ZWO fake SDK - the disconnected name follows the bound camera, not another one at its id",
          "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.name = "ZWO ASI432MM";
    sdk.serial = "aaaa";
    alpacacore::vendor::zwo::ZwoCameraBinding binding;
    binding.identity.serial = "aaaa";
    binding.identity.camera_name = "ZWO ASI432MM";
    binding.identity.camera_id = sdk.camera.camera_id;
    binding.unique_id = "ZWO_UID_0123456789abcdef";
    auto camera = alpacacore::vendor::zwo::create_zwo_camera_bound(1, binding, sdk);
    // The real by-id read needs no open (issue #738); the fake answers only for an open id.
    const auto held = sdk.open_camera_link(sdk.camera.camera_id);
    CHECK(camera->get_name() == "ZWO ASI432MM");

    sdk.camera.name = "ZWO ASI533MC Pro";
    sdk.serial = "bbbb";
    CHECK(camera->get_name() == "ZWO ASI432MM");
    sdk.close_camera_link(sdk.camera.camera_id, held.link);
}

// With nothing read from the SDK yet, the card shows the stored model rather than the generic name (issue #1958).
// Falsified by: zwo_camera_driver.cpp get_name() returning "ZWO Camera" without consulting expected_model().
TEST_CASE("ZWO fake SDK - a camera that never answered by id is named by its stored model", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;  // no open link: the fake's by-id read answers nothing
    alpacacore::vendor::zwo::ZwoCameraBinding binding;
    binding.identity.serial = "aaaa";
    binding.identity.camera_name = "ZWO ASI432MM ";  // padded, as the SDK pads model names
    binding.unique_id = "ZWO_UID_0123456789abcded";
    auto camera = alpacacore::vendor::zwo::create_zwo_camera_bound(3, binding, sdk);
    CHECK(camera->get_name() == "ZWO ASI432MM");

    alpacacore::vendor::zwo::ZwoCameraBinding unnamed;
    unnamed.identity.camera_index = 4;
    unnamed.unique_id = "ZWO_UID_0123456789abcdec";
    auto generic = alpacacore::vendor::zwo::create_zwo_camera_bound(4, unnamed, sdk);
    CHECK(generic->get_name() == "ZWO Camera");
}

// The preload at construction applies the same rule as the refresh (issue #1958). Falsified by:
// zwo_camera_driver.cpp preload_camera_info_locked() adopting the by-id read without comparing its model.
TEST_CASE("ZWO fake SDK - the construction preload ignores another camera at the bound id", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.name = "ZWO ASI533MC Pro";  // the camera that now holds the id
    alpacacore::vendor::zwo::ZwoCameraBinding binding;
    binding.identity.serial = "aaaa";
    binding.identity.camera_name = "ZWO ASI432MM";
    binding.identity.camera_id = sdk.camera.camera_id;
    binding.unique_id = "ZWO_UID_0123456789abcdeb";
    auto held = sdk.open_camera_link(sdk.camera.camera_id);
    auto camera = alpacacore::vendor::zwo::create_zwo_camera_bound(5, binding, sdk);
    // Close before the first Name read, so only the preload could have cached a model.
    sdk.close_camera_link(sdk.camera.camera_id, held.link);
    CHECK(camera->get_name() == "ZWO ASI432MM");
}

// ---- The exposure runs in a util::CaptureSession body (decision 0020, issue #1981) ----

// Rules 4 and 5: the retries run in the body; with none left the body fails the exposure, and ImageReady, ImageArray
// and an idle AbortExposure or StopExposure leave that failure until the next StartExposure clears it.
TEST_CASE("ZWO fake SDK - a failed exposure keeps its message until the next StartExposure",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk, clock);
    connect_camera(*camera);
    sdk.script_exposure_status(
        {FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Failed, FakeZWOSDK::ExposureStatus::Failed});
    camera->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    CHECK(sdk.call_count("start_exposure") == 3);  // the first attempt and two retries

    const auto expect_failure = [&] {
        std::string message;
        try {
            static_cast<void>(camera->get_image_ready());
        } catch (const AlpacaException& ex) {
            CHECK(ex.error_code() == AlpacaError::DriverException);
            message = ex.what();
        }
        CHECK(message.find("camera exposure failed after SDK retries") != std::string::npos);
        CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::DriverException);
        CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    };
    expect_failure();
    const int stops = sdk.call_count("stop_exposure");
    camera->abort_exposure();
    expect_failure();
    camera->stop_exposure();
    expect_failure();
    CHECK(sdk.call_count("stop_exposure") == stops);  // idle: no SDK call

    camera->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera, clock));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
}

// Rule 5: AbortExposure is refused in Download and sends no SDK stop; the download completes and its frame is
// published.
TEST_CASE("ZWO fake SDK - AbortExposure during the download is refused and the frame arrives",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.001, true);
    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const auto state = camera->get_camera_state();
    const int abort_code = error_code_of([&] { camera->abort_exposure(); });
    const int stop_calls = sdk.call_count("stop_exposure");
    sdk.release_download();

    REQUIRE(download_started);
    CHECK(state == alpacacore::CameraState::Download);
    CHECK(abort_code == AlpacaError::InvalidOperation);
    CHECK(stop_calls == 0);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
    CHECK(sdk.call_count("get_data_after_exposure") == 1);
}

// Rule 5: StopExposure in Download returns without effect: no SDK stop, and the downloaded frame is published.
TEST_CASE("ZWO fake SDK - StopExposure during the download is ignored", "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    sdk.hold_download();
    camera->start_exposure(0.001, true);
    const bool download_started = sdk.wait_for_download(std::chrono::seconds(2));
    const int stop_code = error_code_of([&] { camera->stop_exposure(); });
    const int stop_calls = sdk.call_count("stop_exposure");
    sdk.release_download();

    REQUIRE(download_started);
    CHECK(stop_code == 0);
    CHECK(stop_calls == 0);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().data.front() == 1);
}

// Rule 7.3: the body that met the link loss failed the exposure; the next Connect joins it and clears the kept failure
// and the last exposure.
TEST_CASE("ZWO fake SDK - a reconnect after a link loss clears the kept failure and the last exposure",
          "[zwo][camera][unit][capture-session][link]") {
    FakeZWOSDK sdk;
    sdk.frame_bytes = make_raw16_frame(16, 8);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    REQUIRE(camera->get_last_exposure_duration() == 0.001);

    sdk.auto_complete_exposure = false;
    camera->start_exposure(30.0, true);
    sdk.removed = true;  // the body's next status poll meets the removal
    CHECK(alpacacore::test::zwo_eventually([&] { return !camera->get_connected(); }));

    camera->set_connected(false);
    sdk.replug({{sdk.camera.camera_id, sdk.serial}});
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(camera->get_image_ready());  // no kept failure
    CHECK(error_code_of([&] { static_cast<void>(camera->get_image_array()); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { static_cast<void>(camera->get_last_exposure_duration()); }) ==
          AlpacaError::InvalidOperation);
    camera->set_connected(false);
}

// Rule 8: a geometry write is refused while the exposure runs; with a Ready frame it keeps the frame and
// LastExposure* (#3839).
TEST_CASE("ZWO fake SDK - a geometry write is refused while exposing and keeps a Ready frame",
          "[zwo][camera][unit][capture-session]") {
    FakeZWOSDK sdk;
    sdk.auto_complete_exposure = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_call_count("get_exposure_status", 1, std::chrono::seconds(2)));  // triggered, now polling
    CHECK(error_code_of([&] { camera->set_bin_x(2); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_num_x(7); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_start_x(1); }) == AlpacaError::InvalidOperation);
    CHECK(camera->get_bin_x() == 1);

    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    const auto start = camera->get_last_exposure_start_time();
    const auto image = camera->get_image_array();
    CHECK(error_code_of([&] { camera->set_num_x(7); }) == 0);
    CHECK(camera->get_num_x() == 7);
    CHECK(camera->get_image_ready());
    CHECK(camera->get_image_array().width == image.width);
    CHECK(camera->get_image_array().data == image.data);
    CHECK(camera->get_last_exposure_duration() == 0.001);
    CHECK(camera->get_last_exposure_start_time() == start);
}

// Issue #3840: a sensor setting written while a frame integrates would change that frame half-way. Out of range is
// still InvalidValue, and the cooler stays writable.
TEST_CASE("ZWO fake SDK - Gain, Offset and FastReadout are refused while exposing, the cooler is not",
          "[zwo][camera][unit][capture-session][issue3840]") {
    FakeZWOSDK sdk;
    sdk.auto_complete_exposure = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->set_gain(50);
    camera->set_offset(20);
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_call_count("get_exposure_status", 1, std::chrono::seconds(2)));  // triggered, now polling

    const int writes = sdk.call_count("set_control_value");
    CHECK(error_code_of([&] { camera->set_gain(60); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_offset(30); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_fast_readout(true); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_readout_mode(1); }) == AlpacaError::InvalidOperation);
    CHECK(error_code_of([&] { camera->set_gain(camera->get_gain_max() + 1); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { camera->set_offset(camera->get_offset_max() + 1); }) == AlpacaError::InvalidValue);
    CHECK(error_code_of([&] { camera->set_readout_mode(2); }) == AlpacaError::InvalidValue);
    CHECK(sdk.call_count("set_control_value") == writes);  // nothing reached the SDK
    CHECK(camera->get_gain() == 50);
    CHECK(camera->get_offset() == 20);
    CHECK_FALSE(camera->get_fast_readout());

    CHECK(error_code_of([&] { camera->set_set_ccd_temperature(-10.0); }) == 0);
    CHECK(error_code_of([&] { camera->set_cooler_on(true); }) == 0);
    CHECK(camera->get_set_ccd_temperature() == -10.0);
    CHECK(camera->get_cooler_on());

    sdk.set_exposure_status(FakeZWOSDK::ExposureStatus::Success);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    CHECK(error_code_of([&] { camera->set_gain(60); }) == 0);  // writable again with the frame ready
    CHECK(error_code_of([&] { camera->set_offset(30); }) == 0);
    CHECK(error_code_of([&] { camera->set_fast_readout(true); }) == 0);
    CHECK(camera->get_gain() == 60);
    CHECK(camera->get_offset() == 30);
    CHECK(camera->get_fast_readout());
    CHECK(camera->get_image_ready());  // a Gain, Offset or FastReadout write keeps the frame
}

// Issue #2259: a duration of 0 (a bias frame) and one below the camera's shortest exposure are accepted and run at
// ExposureMin, as on the other cameras; ZWO refused both with InvalidValue. The exposure register the body writes is
// the minimum.
TEST_CASE("ZWO Camera Driver - StartExposure below ExposureMin runs at the minimum", "[zwo][camera][unit][fakesdk]") {
    FakeZWOSDK sdk;
    double duration = 0.0;
    SECTION("duration 0 at the SDK's 1 us minimum") {}
    SECTION("duration 0 on a camera whose minimum is 32 us") { sdk.exposure_min_us = 32; }
    SECTION("a duration below a 32 us minimum") {
        sdk.exposure_min_us = 32;
        duration = 0.00001;
    }
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    CHECK(camera->get_exposure_min() == static_cast<double>(sdk.exposure_min_us) / 1'000'000.0);
    CHECK(error_code_of([&] { camera->start_exposure(duration, true); }) == 0);
    REQUIRE(alpacacore::test::wait_exposure_end(*camera));
    REQUIRE(camera->get_image_ready());
    CHECK(sdk.control_value(FakeZWOSDK::ControlType::Exposure) == sdk.exposure_min_us);
    camera->set_connected(false);
}

namespace {

// Starts an exposure of @p us on the raw fake (an open link) and returns the virtual time until it read Success.
std::chrono::milliseconds fake_ready_time(FakeZWOSDK& sdk, alpacacore::test::FakeTaskClock& clock, long us) {
    const int id = sdk.camera.camera_id;
    sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, us, false);
    sdk.raw_start_exposure(id, false);
    for (int ms = 0; ms < 20'000; ms += 1) {
        if (sdk.raw_get_exposure_status(id) == FakeZWOSDK::ExposureStatus::Success) {
            return std::chrono::milliseconds(ms);
        }
        clock.advance(std::chrono::milliseconds(1));
    }
    return std::chrono::milliseconds(-1);
}

}  // namespace

// The rig's ASI533MC Pro and ASI120MM Mini as probed directly on 2026-11-26 and 2026-11-29 (FakeZWOSDK::CameraModel):
// their own control ranges, readout overhead, the ASI120's early frame after a long-register format write, the
// blocking ASIStopExposure that leaves the frame there, and the ASI533's cooler.
TEST_CASE("FakeZWOSDK - the camera models answer as the rig's ASI533MC Pro and ASI120MM Mini",
          "[zwo][camera][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    clock.advance(std::chrono::seconds(1));
    FakeZWOSDK sdk;
    sdk.exposure_clock = &clock;
    const int id = sdk.camera.camera_id;
    using std::chrono::milliseconds;
    const auto find_cap = [&](FakeZWOSDK::ControlType type) -> std::optional<FakeZWOSDK::ControlCaps> {
        for (const auto& c : sdk.raw_get_control_caps(id)) {
            if (c.type == type) return c;
        }
        return std::nullopt;
    };

    SECTION("ASI533MC Pro") {
        const auto opened = sdk.open_camera_link(id);
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Temperature, 260, false);  // 26.0 C ambient
        sdk.apply_model(FakeZWOSDK::asi533mc_pro(), clock);
        REQUIRE(find_cap(FakeZWOSDK::ControlType::Gain).has_value());
        CHECK(find_cap(FakeZWOSDK::ControlType::Gain)->max_value == 600);
        CHECK(find_cap(FakeZWOSDK::ControlType::Offset)->default_value == 1);
        CHECK(find_cap(FakeZWOSDK::ControlType::BandwidthOverload)->default_value == 50);
        CHECK_FALSE(find_cap(FakeZWOSDK::ControlType::HighSpeedMode).has_value());
        CHECK(fake_ready_time(sdk, clock, 10'000) == milliseconds(435));      // rig: 432 ms
        CHECK(fake_ready_time(sdk, clock, 2'000'000) == milliseconds(2700));  // rig: 2693-2701 ms

        // A 3 s exposure stopped 1 s in: the stop blocks 395 ms, then the frame reads Success.
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, 3'000'000, false);
        sdk.raw_start_exposure(id, false);
        clock.advance(milliseconds(1000));
        auto stop = std::async(std::launch::async, [&] { sdk.raw_stop_exposure(id); });
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        clock.advance(milliseconds(394));
        CHECK(stop.wait_for(milliseconds(50)) == std::future_status::timeout);
        clock.advance(milliseconds(1));
        stop.get();
        CHECK(sdk.raw_get_exposure_status(id) == FakeZWOSDK::ExposureStatus::Success);

        // A 500 ms exposure stopped 50 ms in: the rig answered ASI_EXP_FAILED, no frame.
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, 500'000, false);
        sdk.raw_start_exposure(id, false);
        clock.advance(milliseconds(50));
        auto early_stop = std::async(std::launch::async, [&] { sdk.raw_stop_exposure(id); });
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        clock.advance(milliseconds(200));
        early_stop.get();
        CHECK(sdk.raw_get_exposure_status(id) == FakeZWOSDK::ExposureStatus::Failed);

        // Cooler, 26.0 C to a 21 C target: -3.0 C and 12 % after 60 s (rig: 23.0 C, 12 %), +0.8 C in 30 s off.
        const auto read = [&](FakeZWOSDK::ControlType type) {
            long value = 0;
            bool is_auto = false;
            sdk.raw_get_control_value(id, type, value, is_auto);
            return value;
        };
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::TargetTemperature, 21, false);
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::CoolerOn, 1, false);
        clock.advance(std::chrono::seconds(60));
        CHECK(read(FakeZWOSDK::ControlType::Temperature) == 230);
        CHECK(read(FakeZWOSDK::ControlType::CoolerPower) == 12);
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::CoolerOn, 0, false);
        clock.advance(std::chrono::seconds(30));
        CHECK(read(FakeZWOSDK::ControlType::Temperature) == 238);  // rig: 23.8 C
        CHECK(read(FakeZWOSDK::ControlType::CoolerPower) == 0);

        // Polled once a second, as a driver waiting for its set point does, it still cools at 0.05 C/s.
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::CoolerOn, 1, false);
        for (int s = 0; s < 20; ++s) {
            clock.advance(std::chrono::seconds(1));
            static_cast<void>(read(FakeZWOSDK::ControlType::Temperature));
        }
        CHECK(read(FakeZWOSDK::ControlType::Temperature) == Catch::Approx(228).margin(1));  // 23.81 - 1.0 C
        sdk.close_camera_link(id, opened.link);
    }
    SECTION("ASI120MM Mini") {
        sdk.apply_model(FakeZWOSDK::asi120mm_mini(), clock);
        const auto opened = sdk.open_camera_link(id);
        CHECK(find_cap(FakeZWOSDK::ControlType::Gain)->max_value == 100);
        CHECK(find_cap(FakeZWOSDK::ControlType::Offset)->max_value == 20);
        CHECK_FALSE(find_cap(FakeZWOSDK::ControlType::CoolerOn).has_value());
        CHECK(fake_ready_time(sdk, clock, 10'000) == milliseconds(380));      // rig: 384 ms
        CHECK(fake_ready_time(sdk, clock, 1'000'000) == milliseconds(1511));  // rig: 1511-1512 ms

        // The register is already 2 s when the format is written: the next start delivers a frame early.
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, 2'000'000, false);
        sdk.raw_set_roi_format(id, 16, 8, 1, FakeZWOSDK::ImageType::Raw16);
        CHECK(fake_ready_time(sdk, clock, 2'000'000) == milliseconds(780));   // rig: 434-2340 ms
        CHECK(fake_ready_time(sdk, clock, 2'000'000) == milliseconds(2511));  // the next one runs its length

        // A 3 s exposure stopped 1.5 s in waits out the exposure plus 470 ms (rig: 1971 ms).
        sdk.raw_set_control_value(id, FakeZWOSDK::ControlType::Exposure, 3'000'000, false);
        sdk.raw_start_exposure(id, false);
        clock.advance(milliseconds(1500));
        auto stop = std::async(std::launch::async, [&] { sdk.raw_stop_exposure(id); });
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
        clock.advance(milliseconds(1969));
        CHECK(stop.wait_for(milliseconds(50)) == std::future_status::timeout);
        clock.advance(milliseconds(1));
        stop.get();
        CHECK(sdk.raw_get_exposure_status(id) == FakeZWOSDK::ExposureStatus::Success);
        sdk.close_camera_link(id, opened.link);
    }
}

TEST_CASE("ZWO ASI camera - Bayer offsets identify the red pixel for each SDK pattern", "[zwo][camera][unit]") {
    using alpacacore::vendor::zwo::ZWOBayerPattern;
    struct Pattern {
        ZWOBayerPattern sdk_pattern;
        int x;
        int y;
    };
    for (const Pattern pattern :
         {Pattern{ZWOBayerPattern::RG, 0, 0}, Pattern{ZWOBayerPattern::BG, 1, 1}, Pattern{ZWOBayerPattern::GR, 1, 0},
          Pattern{ZWOBayerPattern::GB, 0, 1}, Pattern{ZWOBayerPattern::None, 0, 0}}) {
        CAPTURE(static_cast<int>(pattern.sdk_pattern));
        FakeZWOSDK sdk;
        sdk.camera.is_color = true;
        sdk.camera.bayer_pattern = pattern.sdk_pattern;
        auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
        connect_camera(*camera);
        CHECK(camera->get_bayer_offset_x() == pattern.x);
        CHECK(camera->get_bayer_offset_y() == pattern.y);
    }
}

TEST_CASE("ZWO ASI camera - readout mode and FastReadout share the high-speed register", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    REQUIRE(camera->get_can_fast_readout());
    const std::vector<std::string> modes{"Normal", "High Speed"};
    CHECK(camera->get_readout_modes() == modes);

    camera->set_readout_mode(1);
    CHECK(camera->get_fast_readout());
    long value = 0;
    bool automatic = true;
    REQUIRE(sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::HighSpeedMode, value, automatic));
    CHECK(value == 1);
    CHECK_FALSE(automatic);
    CHECK(error_code_of([&] { camera->set_readout_mode(2); }) == AlpacaError::InvalidValue);
    CHECK(camera->get_readout_mode() == 1);
    camera->set_fast_readout(false);
    CHECK(camera->get_readout_mode() == 0);
}

TEST_CASE("ZWO ASI camera - a camera without high-speed control exposes only normal readout", "[zwo][camera][unit]") {
    alpacacore::test::FakeTaskClock clock;
    FakeZWOSDK sdk;
    sdk.apply_model(FakeZWOSDK::asi120mm_mini(), clock);
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    CHECK_FALSE(camera->get_can_fast_readout());
    CHECK(camera->get_readout_modes() == std::vector<std::string>{"Normal"});
    CHECK(camera->get_readout_mode() == 0);
    CHECK_NOTHROW(camera->set_readout_mode(0));
    CHECK(error_code_of([&] { camera->set_readout_mode(1); }) == AlpacaError::NotImplemented);
    CHECK(error_code_of([&] { (void)camera->get_fast_readout(); }) == AlpacaError::NotImplemented);
    CHECK(error_code_of([&] { camera->set_fast_readout(true); }) == AlpacaError::NotImplemented);
}

TEST_CASE("ZWO ASI camera - sensor properties follow the connected camera information", "[zwo][camera][unit]") {
    for (const bool color : {false, true}) {
        CAPTURE(color);
        FakeZWOSDK sdk;
        sdk.camera.is_color = color;
        sdk.camera.has_shutter = !color;
        sdk.camera.pixel_size_um = color ? 2.4 : 5.2;
        sdk.camera.bit_depth = color ? 12 : 16;
        auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
        connect_camera(*camera);

        CHECK(camera->get_sensor_type() == (color ? alpacacore::SensorType::RGGB : alpacacore::SensorType::Monochrome));
        CHECK(camera->get_has_shutter() == !color);
        CHECK(camera->get_pixel_size_x() == sdk.camera.pixel_size_um);
        CHECK(camera->get_pixel_size_y() == sdk.camera.pixel_size_um);
        CHECK(camera->get_max_adu() == (color ? 4095 : 65535));
    }
}

TEST_CASE("ZWO ASI camera - gain and offset use independent camera registers", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    connect_camera(*camera);
    camera->set_gain(275);
    camera->set_offset(18);
    CHECK(camera->get_gain() == 275);
    CHECK(camera->get_offset() == 18);
    CHECK(error_code_of([&] { camera->set_offset(camera->get_offset_max() + 1); }) == AlpacaError::InvalidValue);
    CHECK(camera->get_offset() == 18);
    long value = 0;
    bool automatic = true;
    REQUIRE(sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Gain, value, automatic));
    CHECK(value == 275);
    REQUIRE(sdk.raw_get_control_value(sdk.camera.camera_id, FakeZWOSDK::ControlType::Offset, value, automatic));
    CHECK(value == 18);
}

TEST_CASE("ZWO ASI camera - IsPulseGuiding without a guide port is not implemented", "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.has_st4_port = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

TEST_CASE("ZWO ASI camera - invalid guide pulses are refused before checking the camera link or ST4 port",
          "[zwo][camera][unit]") {
    FakeZWOSDK sdk;
    sdk.camera.has_st4_port = false;
    auto camera = create_zwo_camera(0, sdk.camera.camera_id, sdk);
    for (const bool connected : {false, true}) {
        CAPTURE(connected);
        if (connected) connect_camera(*camera);
        CHECK(error_code_of([&] { camera->pulse_guide(-1, 10); }) == AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { camera->pulse_guide(4, 10); }) == AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { camera->pulse_guide(0, 0); }) == AlpacaError::InvalidValue);
        CHECK(error_code_of([&] { camera->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1); }) ==
              AlpacaError::InvalidValue);
        const int expected = connected ? AlpacaError::MethodNotImplemented : AlpacaError::NotConnected;
        CHECK(error_code_of([&] { camera->pulse_guide(0, 10); }) == expected);
        CHECK(sdk.call_count("pulse_guide_on") == 0);
    }
}
