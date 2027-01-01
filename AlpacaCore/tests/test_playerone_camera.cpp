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
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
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
#include "fake_playerone_sdk.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"
#include "locked_playerone_sdk.h"

namespace {

using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;

// Records which interface method it received and the camera id, so the forward
// sweep below proves every LockedPlayerOneSDK override lands on its own
// counterpart (not merely that the decorator compiles).
class RecordingPlayerOneSDK final : public alpacacore::vendor::playerone::PlayerOneSDK {
public:
    using PlayerOneCameraInfo = alpacacore::vendor::playerone::PlayerOneCameraInfo;
    using PlayerOneConfigCaps = alpacacore::vendor::playerone::PlayerOneConfigCaps;
    using PlayerOneImageFormat = alpacacore::vendor::playerone::PlayerOneImageFormat;
    using PlayerOneCameraState = alpacacore::vendor::playerone::PlayerOneCameraState;
    using PlayerOneGuideDirection = alpacacore::vendor::playerone::PlayerOneGuideDirection;

    std::string get_sdk_version() override {
        record("get_sdk_version", -1);
        return "recorded-sdk";
    }
    std::vector<PlayerOneCameraInfo> enumerate_cameras() override {
        record("enumerate_cameras", -1);
        return {};
    }
    void open_camera(int camera_id) override { record("open_camera", camera_id); }
    void close_stale_open(int camera_id) override { record("close_stale_open", camera_id); }
    void init_camera(int camera_id) override { record("init_camera", camera_id); }
    void close_camera(int camera_id) override { record("close_camera", camera_id); }
    bool camera_replugged(int camera_id) override {
        record("camera_replugged", camera_id);
        return false;
    }
    bool camera_left_usb(int camera_id) override {
        record("camera_left_usb", camera_id);
        return false;
    }
    PlayerOneCameraInfo get_camera_properties_by_id(int camera_id) override {
        record("get_camera_properties_by_id", camera_id);
        return {};
    }
    PlayerOneConfigCaps probe_config_caps(int camera_id) override {
        record("probe_config_caps", camera_id);
        return {};
    }
    long get_config_int(int camera_id, int /*config_id*/, bool* is_auto) override {
        record("get_config_int", camera_id);
        saw_is_auto_ptr = is_auto != nullptr;
        return 0;
    }
    void set_config_int(int camera_id, int /*config_id*/, long /*value*/, bool /*is_auto*/) override {
        record("set_config_int", camera_id);
    }
    double get_config_float(int camera_id, int /*config_id*/, bool* /*is_auto*/) override {
        record("get_config_float", camera_id);
        return 0.0;
    }
    bool get_config_bool(int camera_id, int /*config_id*/, bool* /*is_auto*/) override {
        record("get_config_bool", camera_id);
        return false;
    }
    void set_config_float(int camera_id, int /*config_id*/, double /*value*/, bool /*is_auto*/) override {
        record("set_config_float", camera_id);
    }
    void set_config_bool(int camera_id, int /*config_id*/, bool /*value*/, bool /*is_auto*/) override {
        record("set_config_bool", camera_id);
    }
    PlayerOneImageFormat get_image_format(int camera_id) override {
        record("get_image_format", camera_id);
        return {};
    }
    void set_image_format(int camera_id, PlayerOneImageFormat /*format*/) override {
        record("set_image_format", camera_id);
    }
    void get_image_size(int camera_id, int& /*width*/, int& /*height*/) override {
        record("get_image_size", camera_id);
    }
    void set_image_size(int camera_id, int /*width*/, int /*height*/) override { record("set_image_size", camera_id); }
    void get_image_start_pos(int camera_id, int& /*start_x*/, int& /*start_y*/) override {
        record("get_image_start_pos", camera_id);
    }
    void set_image_start_pos(int camera_id, int /*start_x*/, int /*start_y*/) override {
        record("set_image_start_pos", camera_id);
    }
    int get_image_bin(int camera_id) override {
        record("get_image_bin", camera_id);
        return 0;
    }
    void set_image_bin(int camera_id, int /*bin*/) override { record("set_image_bin", camera_id); }
    void start_exposure(int camera_id, bool /*single_frame*/) override { record("start_exposure", camera_id); }
    void stop_exposure(int camera_id) override { record("stop_exposure", camera_id); }
    PlayerOneCameraState get_camera_state(int camera_id) override {
        record("get_camera_state", camera_id);
        return {};
    }
    bool image_ready(int camera_id) override {
        record("image_ready", camera_id);
        return false;
    }
    bool get_image_data(int camera_id, std::uint8_t* /*buffer*/, std::size_t /*buffer_size*/,
                        int /*timeout_ms*/) override {
        record("get_image_data", camera_id);
        return false;
    }
    void pulse_guide_on(int camera_id, PlayerOneGuideDirection /*direction*/) override {
        record("pulse_guide_on", camera_id);
    }
    void pulse_guide_off(int camera_id, PlayerOneGuideDirection /*direction*/) override {
        record("pulse_guide_off", camera_id);
    }
    double get_temperature_c(int camera_id) override {
        record("get_temperature_c", camera_id);
        return 0.0;
    }
    bool get_cooler_on(int camera_id) override {
        record("get_cooler_on", camera_id);
        return false;
    }
    void set_cooler_on(int camera_id, bool /*on*/) override { record("set_cooler_on", camera_id); }
    int get_target_temp_c(int camera_id) override {
        record("get_target_temp_c", camera_id);
        return 0;
    }
    void set_target_temp_c(int camera_id, int /*target_c*/) override { record("set_target_temp_c", camera_id); }
    int get_cooler_power_percent(int camera_id) override {
        record("get_cooler_power_percent", camera_id);
        return 0;
    }
    double get_egain(int camera_id) override {
        record("get_egain", camera_id);
        return 0.0;
    }
    int get_heater_power_percent(int camera_id) override {
        record("get_heater_power_percent", camera_id);
        return 0;
    }
    void set_heater_power_percent(int camera_id, int /*percent*/) override {
        record("set_heater_power_percent", camera_id);
    }
    int get_fan_power_percent(int camera_id) override {
        record("get_fan_power_percent", camera_id);
        return 0;
    }
    void set_fan_power_percent(int camera_id, int /*percent*/) override { record("set_fan_power_percent", camera_id); }

    std::vector<std::pair<std::string, int>> seen;
    bool saw_is_auto_ptr{true};

private:
    void record(const char* name, int camera_id) { seen.emplace_back(name, camera_id); }
};

}  // namespace

TEST_CASE("Player One Camera Driver - Defaults", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // Name is "Player One Camera" when no camera is plugged in, or the SDK model
    // name (which may not contain "Player One") when one is detected. Either
    // way it's non-empty.
    CHECK_FALSE(driver->get_name().empty());
}

TEST_CASE("Player One Camera Driver - Device metadata", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(3, 1);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Player One Camera Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Player One Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    // Without a connected camera the serial number is unknown, so the unique id falls
    // back to the device number.
    CHECK(driver->get_unique_id() == "PLAYERONE_3");
}

TEST_CASE("Player One Camera Driver - Disconnected state", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE("Player One Camera Driver - Actions", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

    // Dew heater / fan power actions are a static driver capability.
    const auto actions = driver->get_supported_actions();
    REQUIRE(actions.size() == 4);
    CHECK(actions[0] == "GetHeaterPower");
    CHECK(actions[1] == "SetHeaterPower");
    CHECK(actions[2] == "GetFanPower");
    CHECK(actions[3] == "SetFanPower");

    // ASCOM action names are case-insensitive.
    CHECK(driver->can_action("GetHeaterPower"));
    CHECK(driver->can_action("setheaterpower"));
    CHECK(driver->can_action("GETFANPOWER"));
    CHECK(driver->can_action("SetFanPower"));
    CHECK(driver->can_action("anything") == false);

    // Unknown action -> ActionNotImplemented; known actions need a connection.
    require_alpaca_error([&]() { driver->action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->action("GetHeaterPower", ""); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("SetHeaterPower", "50"); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("GetFanPower", ""); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->action("SetFanPower", "50"); }, alpacacore::AlpacaError::NotConnected);

    require_alpaca_error([&] { (void)driver->command_blind("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Player One Camera Driver - Sub-exposure not supported", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Player One Camera Driver - ASCOM Error Codes", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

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

TEST_CASE("Player One Camera Driver - an out-of-range readout mode is InvalidValue connected or not",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    require_alpaca_error([&] { driver->set_readout_mode(1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_readout_mode(-1); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(true);
    REQUIRE(driver->get_readout_modes() == std::vector<std::string>{"Normal"});
    require_alpaca_error([&] { driver->set_readout_mode(1); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_readout_mode(0);
    CHECK(driver->get_readout_mode() == 0);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Rejects non-finite inputs and overflowing ROI starts",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    for (const double duration : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        require_alpaca_error([&] { driver->start_exposure(duration, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    for (const double temperature :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 1.0e300}) {
        require_alpaca_error([&] { driver->set_set_ccd_temperature(temperature); },
                             alpacacore::AlpacaError::InvalidValue);
    }

    driver->set_start_x(std::numeric_limits<int>::max());
    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - State Machine Contracts", "[playerone][camera][unit]") {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == false);
}

TEST_CASE("Player One Camera Driver - StopExposure is not implemented and leaves the exposure running",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    std::vector<std::uint8_t> frame(16 * 8 * 2, 0);
    frame[0] = 0x78;
    frame[1] = 0x56;
    sdk.set_frame_data(std::move(frame));
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_can_stop_exposure() == false);

    // POAStopExposure discards the frame on hardware (issue #1023), so the
    // driver must refuse StopExposure without touching the SDK and without
    // ending the exposure the client is still waiting on.
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    const int stops_before = sdk.stop_count();
    require_alpaca_error([&] { driver->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(sdk.stop_count() == stops_before);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);

    // The exposure still completes and publishes its frame.
    sdk.set_image_ready(true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    CHECK(driver->get_image_array().data.front() == 0x5678);

    // Idle: StopExposure is still MethodNotImplemented, never a silent no-op.
    require_alpaca_error([&] { driver->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - AbortExposure discards the frame and keeps a finished one",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    std::vector<std::uint8_t> frame(16 * 8 * 2, 0);
    frame[0] = 0x78;
    frame[1] = 0x56;
    sdk.set_frame_data(std::move(frame));
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    sdk.set_image_ready(false);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    driver->abort_exposure();
    require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); },
                         alpacacore::AlpacaError::InvalidOperation);

    sdk.set_image_ready(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    const int stops_after_frame = sdk.stop_count();
    const auto completed_start = driver->get_last_exposure_start_time();
    driver->abort_exposure();  // AbortExposure while idle must preserve the completed frame.
    CHECK(sdk.stop_count() == stops_after_frame);
    CHECK(driver->get_image_ready());
    CHECK(driver->get_image_array().data.front() == 0x5678);

    sdk.set_image_ready(false);
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 3; }));
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    const int stops_before_abort = sdk.stop_count();
    driver->abort_exposure();
    CHECK(sdk.stop_count() > stops_before_abort);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == false);
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.001));
    CHECK(driver->get_last_exposure_start_time() == completed_start);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::InvalidOperation);
    const int abort_stop_count = sdk.stop_count();
    driver->abort_exposure();  // Idle AbortExposure is a no-op.
    CHECK(sdk.stop_count() == abort_stop_count);

    // The camera is ready for the next exposure after an abort.
    sdk.set_image_ready(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    CHECK(driver->get_image_array().data.front() == 0x5678);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Rejects malformed frames and recovers", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    sdk.set_frame_data(std::vector<std::uint8_t>(20 * 10 * 2, 0));
    require_alpaca_error([&] { static_cast<void>(driver->get_last_exposure_duration()); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); },
                         alpacacore::AlpacaError::InvalidOperation);

    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    for (const auto& [width, height] : {std::pair{0, 8}, std::pair{16, 0}, std::pair{-1, 8}, std::pair{16, -1},
                                        std::pair{12, 8}, std::pair{16, 6}, std::pair{20, 8}, std::pair{16, 10}}) {
        sdk.set_returned_size(width, height);
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until(failed));
        require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                             alpacacore::AlpacaError::DriverException);
    }
    require_alpaca_error([&] { static_cast<void>(driver->get_last_exposure_duration()); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); },
                         alpacacore::AlpacaError::InvalidOperation);

    sdk.set_returned_size(16, 8);
    sdk.set_frame_data({0x34, 0x12});
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until(failed));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);

    std::vector<std::uint8_t> frame(16 * 8 * 2, 0);
    frame[0] = 0x34;
    frame[1] = 0x12;
    sdk.set_frame_data(std::move(frame));
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    const auto image = driver->get_image_array();
    CHECK(image.width == 16);
    CHECK(image.height == 8);
    CHECK(image.rank == 2);
    CHECK(image.data.size() == 16 * 8);
    CHECK(image.data.front() == 0x1234);
    ALPACA_REQUIRE_APPROX(driver->get_last_exposure_duration(), 0.001);
    const auto successful_start = driver->get_last_exposure_start_time();

    sdk.set_returned_size(0, 8);
    driver->start_exposure(0.002, true);
    REQUIRE(wait_until(failed));
    ALPACA_REQUIRE_APPROX(driver->get_last_exposure_duration(), 0.001);
    CHECK(driver->get_last_exposure_start_time() == successful_start);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Rejects exposure format readback mismatch", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    sdk.set_returned_format(alpacacore::vendor::playerone::PlayerOneImageFormat::Raw8);

    driver->start_exposure(0.001, true);
    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Readiness failure is raised by image readers", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_readiness_error(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);

    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Failed SDK stop keeps settings locked", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    sdk.set_readiness_error(true);
    sdk.set_stop_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);

    REQUIRE(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    require_alpaca_error([&] { driver->set_num_x(6); }, alpacacore::AlpacaError::InvalidOperation);

    sdk.set_stop_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Readiness timeout is raised by image readers", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::milliseconds(80));
    driver->set_connected(true);
    driver->start_exposure(0.001, true);

    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Late frame stays failed after watchdog", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::milliseconds(80));
    driver->set_connected(true);
    driver->start_exposure(0.001, true);

    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; },
                       std::chrono::seconds(2)));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_ready()); },
                         alpacacore::AlpacaError::DriverException);
    sdk.set_hold_image_data(false);
    REQUIRE(wait_until([&] { return sdk.image_data_finished(); }));
    const int unchanged_width = driver->get_num_x();
    REQUIRE(wait_until([&] {
        try {
            driver->set_num_x(unchanged_width);
            return true;
        } catch (const alpacacore::AlpacaException& e) {
            if (e.error_code() == alpacacore::AlpacaError::InvalidOperation) return false;
            throw;
        }
    }));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Rejects unsupported SDK formats", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_supported_formats({alpacacore::vendor::playerone::PlayerOneImageFormat::Unknown});
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Abort stop race reports readout as invalid operation",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    sdk.set_stop_failure(true);
    sdk.set_ready_on_stop_failure(true);

    require_alpaca_error([&] { driver->abort_exposure(); }, alpacacore::AlpacaError::InvalidOperation);
    sdk.set_stop_failure(false);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    CHECK(driver->get_image_array().data.size() == 16 * 8);
    driver->set_connected(false);
}

// A stop that throws something other than a std::exception keeps the readiness mapping the std path has: a frame
// that became ready is InvalidOperation, otherwise the failure passes through and the exposure runs on.
// Falsified by: playerone_camera_driver.cpp abort_exposure()'s `catch (...)` rethrowing without its `if (ready())`
// InvalidOperation mapping (the ready case throws the int), or mapping every non-std failure to InvalidOperation
// (the not-ready case throws InvalidOperation).
TEST_CASE("Player One Camera Driver - a non-std AbortExposure stop failure keeps the readout mapping",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    enum Stop : int { Normal, Throw, ThrowWhenReady };
    std::atomic<int> stop{Normal};
    sdk.before_call = [&](const std::string& call) {  // set before the body thread exists: no race on the function
        if (call != "stop_exposure") return;
        const int mode = stop.exchange(Normal);
        if (mode == ThrowWhenReady) sdk.set_image_ready(true);
        if (mode != Normal) throw 7;
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    stop = Throw;
    CHECK_THROWS_AS(driver->abort_exposure(), int);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    driver->abort_exposure();
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 2; }));
    stop = ThrowWhenReady;
    require_alpaca_error([&] { driver->abort_exposure(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    driver->set_connected(false);
}

// Issue #3571: an exposure that starts after a Disconnect began but before its SDK stop has its download broken by
// that stop. The failure is the driver's own doing: it is dropped, never raised by ImageReady.
TEST_CASE("Player One Camera Driver - A disconnect drops the download its stop breaks for a just-started exposure",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(true);
    sdk.set_hold_image_data(true, /*ignore_timeout=*/true);  // released only by the stop
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    std::atomic<bool> dropped{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("stale exposure failed") != std::string_view::npos &&
                                               message.find("after POAStopExposure") != std::string_view::npos) {
                                               dropped = true;
                                           }
                                       });
    bool download_started = false;
    std::string kept_failure;
    auto& seams = alpacacore::vendor::playerone::seams_for_testing(*driver);
    seams.before_disconnect_stop.set([&] {
        driver->start_exposure(0.001, true);
        download_started = wait_until([&] { return sdk.image_data_started(); });
    });
    seams.after_disconnect_stop.set([&] {
        static_cast<void>(wait_until([&] {
            if (dropped) return true;
            try {
                static_cast<void>(driver->get_image_ready());
                return false;
            } catch (const std::exception& e) {
                kept_failure = e.what();
                return true;
            }
        }));
    });

    driver->set_connected(false);
    INFO("kept failure: " << kept_failure);
    CHECK(download_started);
    CHECK(kept_failure.empty());
    CHECK(dropped);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One Camera Driver - Aligns, pads, crops and bins requested ROI", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    driver->set_num_x(7);
    driver->set_num_y(5);
    std::vector<std::uint8_t> aligned_frame(4 * 4 * 2, 0);
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            const auto value = static_cast<std::uint16_t>(100 + y * 10 + x);
            const auto index = static_cast<std::size_t>((y * 4 + x) * 2);
            aligned_frame[index] = static_cast<std::uint8_t>(value & 0xff);
            aligned_frame[index + 1] = static_cast<std::uint8_t>(value >> 8);
        }
    }
    sdk.set_frame_data(std::move(aligned_frame));
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    const auto padded = driver->get_image_array();
    CHECK(padded.width == 7);
    CHECK(padded.height == 5);
    CHECK(padded.data[0] == 100);
    CHECK(padded.data[3] == 103);
    CHECK(padded.data[4] == 0);
    CHECK(padded.data[3 * 7 + 3] == 133);
    CHECK(padded.data[3 * 7 + 4] == 0);
    CHECK(padded.data[4 * 7] == 0);

    driver->set_bin_x(2);
    driver->set_num_x(5);
    driver->set_num_y(3);
    driver->set_start_x(1);
    driver->set_start_y(1);
    sdk.set_returned_size(6, 3);
    std::vector<std::uint8_t> larger_frame(6 * 3 * 2, 0);
    for (int y = 0; y < 3; ++y) {
        for (int x = 0; x < 6; ++x) {
            const auto value = static_cast<std::uint16_t>(200 + y * 10 + x);
            const auto index = static_cast<std::size_t>((y * 6 + x) * 2);
            larger_frame[index] = static_cast<std::uint8_t>(value & 0xff);
            larger_frame[index + 1] = static_cast<std::uint8_t>(value >> 8);
        }
    }
    sdk.set_frame_data(std::move(larger_frame));
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    const auto cropped = driver->get_image_array();
    CHECK(cropped.width == 5);
    CHECK(cropped.height == 3);
    CHECK(cropped.data[0] == 200);
    CHECK(cropped.data[4] == 204);
    CHECK(cropped.data[5] == 210);  // source stride is 6, output stride is 5
    CHECK(cropped.data[2 * 5 + 4] == 224);
    CHECK(driver->get_bin_x() == 2);
    CHECK(driver->get_start_x() == 1);
    CHECK(driver->get_start_y() == 1);
    CHECK(sdk.get_image_bin(17) == 2);
    int sdk_start_x = 0;
    int sdk_start_y = 0;
    sdk.get_image_start_pos(17, sdk_start_x, sdk_start_y);
    CHECK(sdk_start_x == 1);
    CHECK(sdk_start_y == 1);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Rejects dirty ROI readback below requested aligned size",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_x(12);
    sdk.set_returned_size(8, 8);
    sdk.set_frame_data(std::vector<std::uint8_t>(20 * 10 * 2, 0));

    driver->start_exposure(0.001, true);
    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    CHECK(sdk.exposure_start_count() == 0);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Decodes RAW8 and Mono8 frame data", "[playerone][camera][unit]") {
    using ImageFormat = alpacacore::vendor::playerone::PlayerOneImageFormat;
    for (const auto format : {ImageFormat::Raw8, ImageFormat::Mono8}) {
        alpacacore::test::FakePlayerOneSDK sdk;
        sdk.set_supported_formats({format});
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);

        std::vector<std::uint8_t> frame(16 * 8, 0);
        frame[0] = 0x80;
        frame[16 * 3 + 7] = 0xf1;
        sdk.set_frame_data(std::move(frame));
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&] {
            try {
                return driver->get_image_ready();
            } catch (...) {
                return false;
            }
        }));
        const auto image = driver->get_image_array();
        CHECK(image.rank == 2);
        CHECK(image.data.size() == 16 * 8);
        CHECK(image.data[0] == 0x80);
        CHECK(image.data[3 * 16 + 7] == 0xf1);
        driver->set_connected(false);
    }
}

TEST_CASE("Player One Camera Driver - Init failure balances open and allows reconnect", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_init_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);

    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());

    sdk.set_init_failure(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Disconnect interrupts held download before close", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));

    std::exception_ptr disconnect_error;
    std::thread disconnecter([&] {
        try {
            driver->set_connected(false);
        } catch (...) {
            disconnect_error = std::current_exception();
        }
    });
    const bool stop_woke_download = wait_until([&] { return sdk.stop_count() > 0; });
    sdk.set_hold_image_data(false);
    disconnecter.join();
    REQUIRE(disconnect_error == nullptr);
    CHECK(stop_woke_download);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(sdk.close_during_download());
    CHECK_FALSE(sdk.operation_after_close());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Failed disconnect stop is bounded and retryable", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::milliseconds(250));
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    sdk.set_stop_failure(true);

    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(2));
    CHECK(driver->get_connected());
    CHECK(sdk.open_count() > sdk.close_count());
    require_alpaca_error([&] { static_cast<void>(driver->get_image_ready()); },
                         alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { driver->set_num_x(6); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(sdk.close_during_download());

    sdk.set_stop_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Destructor closes camera after persistent stop failure",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    sdk.set_stop_failure(true);
    {
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::milliseconds(80));
        driver->set_connected(true);
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    }
    CHECK_FALSE(sdk.close_during_download());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Invalid replacement exposure preserves current image",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    const int stops_before = sdk.stop_count();

    require_alpaca_error([&] { driver->start_exposure(20.0, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(sdk.stop_count() == stops_before);
    CHECK(sdk.exposure_start_count() == 1);

    driver->abort_exposure();
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - StartExposure during an exposure is refused", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    const int stops_before = sdk.stop_count();
    require_alpaca_error([&] { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.stop_count() == stops_before);
    CHECK(sdk.exposure_start_count() == 1);
    driver->abort_exposure();
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - StartExposure after abort or a finished frame succeeds",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    driver->abort_exposure();

    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 2; }));
    sdk.set_image_ready(true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));

    sdk.set_image_ready(false);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 3; }));
    driver->abort_exposure();
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - StartExposure after a failed exposure succeeds", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    sdk.set_readiness_error(true);
    sdk.set_stop_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    sdk.set_stop_failure(false);
    sdk.set_readiness_error(false);
    CHECK_NOTHROW(driver->start_exposure(1.0, true));
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 2; }));
    driver->abort_exposure();
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Download SDK exceptions are reported and recover", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    sdk.set_download_failure(true);
    driver->start_exposure(0.001, true);
    const auto failed = [&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::DriverException);

    sdk.set_download_failure(false);
    sdk.set_frame_data(std::vector<std::uint8_t>(16 * 8 * 2, 0));
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    CHECK(driver->get_image_array().data.size() == 16 * 8);
    driver->set_connected(false);
}

// The reconnect clear site on its own (ascom-contract: "test each clear site
// on its own"); StartExposure's clear is the case "StartExposure after a
// failed exposure succeeds".
TEST_CASE("Player One Camera Driver - Reconnect clears a kept exposure failure and the last exposure",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_frame_data(std::vector<std::uint8_t>(16 * 8 * 2, 0));
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));

    sdk.set_download_failure(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.001));  // the failure keeps the earlier success
    sdk.set_download_failure(false);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_NOTHROW(static_cast<void>(driver->get_image_ready()));
    CHECK_FALSE(driver->get_image_ready());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_array()); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(driver->get_last_exposure_duration()); },
                         alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { static_cast<void>(driver->get_last_exposure_start_time()); },
                         alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Validates RGB24 frames", "[playerone][camera][unit]") {
    using ImageFormat = alpacacore::vendor::playerone::PlayerOneImageFormat;
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_supported_formats({ImageFormat::Rgb24});
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    std::vector<std::uint8_t> frame(16 * 8 * 3, 0);
    for (int y = 0; y < 8; ++y) {
        for (int x = 0; x < 16; ++x) {
            const auto index = static_cast<std::size_t>((y * 16 + x) * 3);
            frame[index] = static_cast<std::uint8_t>(y * 16 + x);   // SDK B
            frame[index + 1] = static_cast<std::uint8_t>(100 + x);  // SDK G
            frame[index + 2] = static_cast<std::uint8_t>(200 + y);  // SDK R
        }
    }
    sdk.set_frame_data(std::move(frame));
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));

    const auto image = driver->get_image_array();
    CHECK(image.width == 16);
    CHECK(image.height == 8);
    CHECK(image.rank == 3);
    CHECK(image.data.size() == 16 * 8 * 3);
    CHECK(image.data[0] == 200);
    CHECK(image.data[1] == 100);
    CHECK(image.data[2] == 0);
    CHECK(image.data[(3 * 16 + 7) * 3] == 203);
    CHECK(image.data[(3 * 16 + 7) * 3 + 1] == 107);
    CHECK(image.data[(3 * 16 + 7) * 3 + 2] == 55);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Joins pulse-off before destruction", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    {
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        driver->pulse_guide(0, 60'000);
    }
    CHECK(sdk.pulse_off_count() == 1);
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - Pulse-off failure remains observable", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    sdk.set_pulse_off_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->pulse_guide(0, 1);

    REQUIRE(wait_until([&] {
        try {
            static_cast<void>(driver->get_is_pulse_guiding());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    CHECK(sdk.pulse_off_count() == 1);
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    require_alpaca_error([&] { static_cast<void>(driver->get_is_pulse_guiding()); },
                         alpacacore::AlpacaError::DriverException);
    sdk.set_pulse_off_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

// --- Waits on the task clock (issue #1279) ------------------------------------

namespace {

using namespace std::chrono_literals;

std::unique_ptr<alpacacore::CameraDriver> make_clocked_driver(alpacacore::test::FakePlayerOneSDK& sdk,
                                                              alpacacore::test::FakeTaskClock& clock,
                                                              std::chrono::steady_clock::duration grace = 15s) {
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, grace, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    return driver;
}

}  // namespace

// Issue #2292: a PulseGuide Duration had no upper bound; above kDefaultMaxPulseGuideMs it is InvalidValue, before any
// pulse starts.
TEST_CASE("Player One Camera Driver - a PulseGuide longer than the bound is InvalidValue and starts no pulse (#2292)",
          "[playerone][camera][unit][issue2292]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    int code = 0;
    try {
        driver->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    CHECK(sdk.pulse_off_count() == 0);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - pulse guide timer waits on the task clock",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the pulse timer's wait
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(499ms);
    CHECK(driver->get_is_pulse_guiding());
    CHECK(sdk.pulse_off_count() == 0);
    clock.advance(1ms);
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    CHECK(sdk.pulse_off_count() == 1);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - disconnect and destruction cancel the pulse clock wait",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->pulse_guide(0, 10000);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    // No advance: disconnecting and destroying the driver must wake the wait.
    // A lost cancel or notify would park the fake-clock wait for ever, so both
    // run in one bounded async and the case fails instead of hanging.
    auto work = std::async(std::launch::async, [&] {
        driver->set_connected(false);
        driver.reset();
    });
    if (work.wait_for(5s) != std::future_status::ready) {
        clock.advance(10s);  // unblock the join so the case can report
        work.wait();
        FAIL("disconnect or destruction did not wake the pulse timer wait");
    }
    work.get();
    CHECK(sdk.pulse_off_count() == 1);
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - exposure deadline reads the task clock", "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->start_exposure(1.0, true);  // deadline: 1 s exposure + 15 s grace
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Download);
    clock.advance(15999ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Download);
    clock.advance(1ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_alpaca_error([&] { static_cast<void>(driver->get_image_ready()); },
                         alpacacore::AlpacaError::DriverException);
    sdk.set_hold_image_data(false);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - readiness poll sleeps on the task clock",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    const auto before_start = std::chrono::system_clock::now();
    driver->start_exposure(1.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poll's 50 ms sleep
    const auto after_start = std::chrono::system_clock::now();
    CHECK(driver->get_percent_completed() == Catch::Approx(0.0));
    clock.advance(250ms);
    REQUIRE(clock.wait_for_wait_count(2, 5s));
    CHECK(driver->get_percent_completed() == Catch::Approx(25.0));
    sdk.set_image_ready(true);
    // Real time passes, virtual time does not: the poll must not look again.
    std::this_thread::sleep_for(200ms);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(driver->get_percent_completed() == Catch::Approx(25.0));
    clock.advance(50ms);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(1.0));
    CHECK(driver->get_last_exposure_start_time() >= before_start);
    CHECK(driver->get_last_exposure_start_time() <= after_start);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - readiness poll gives up at the deadline on the task clock",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);

    driver->start_exposure(0.020, true);  // deadline: 20 ms + 80 ms = 100 ms
    std::uint64_t waits = 1;
    REQUIRE(clock.wait_for_wait_count(waits, 5s));
    clock.advance(50ms);  // 50 ms: before the deadline, the poll sleeps again
    REQUIRE(clock.wait_for_wait_count(++waits, 5s));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    clock.advance(49ms);  // 99 ms: the body wakes at 100 ms, not yet
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    clock.advance(1ms);  // 100 ms: the session watchdog fails the exposure
    CHECK(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    driver->set_connected(false);
}

namespace {

// Runs `fn` while the readiness poll waits on the fake clock, and reports
// whether it returned within 5 s of real time with no advance. If it did not,
// advances the clock until it does, so the case fails instead of hanging.
bool returns_without_advance(alpacacore::test::FakeTaskClock& clock, const std::function<void()>& fn) {
    auto work = std::async(std::launch::async, fn);
    if (work.wait_for(5s) == std::future_status::ready) {
        work.get();
        return true;
    }
    while (work.wait_for(1ms) != std::future_status::ready) {
        clock.advance(50ms);
    }
    work.get();
    return false;
}

}  // namespace

TEST_CASE("Player One Camera Driver - AbortExposure wakes the readiness poll without a clock advance",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->start_exposure(10.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the readiness poll's wait
    const int stops_before = sdk.stop_count();
    CHECK(returns_without_advance(clock, [&] { driver->abort_exposure(); }));
    CHECK(sdk.stop_count() > stops_before);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - disconnect wakes the readiness poll without a clock advance",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->start_exposure(10.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    CHECK(returns_without_advance(clock, [&] { driver->set_connected(false); }));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(sdk.operation_after_close());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - destruction wakes the readiness poll without a clock advance",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->start_exposure(10.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    CHECK(returns_without_advance(clock, [&] { driver.reset(); }));
    CHECK_FALSE(sdk.operation_after_close());
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - PercentCompleted follows the task clock",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->start_exposure(10.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    CHECK(driver->get_percent_completed() == Catch::Approx(0.0).margin(1.0));
    clock.advance(5s);  // half the exposure, well inside the 15 s grace
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(driver->get_percent_completed() == Catch::Approx(50.0).margin(1.0));
    // Bounded: the abort case above pins that abort needs no advance.
    static_cast<void>(returns_without_advance(clock, [&] { driver->abort_exposure(); }));
    driver->set_connected(false);
}

// The capture session casts the duration to the clock's tick type, which is undefined for a NaN, an infinity or a
// huge value: the driver must refuse each one before it starts a session.
TEST_CASE("Player One Camera Driver - StartExposure rejects NaN, infinity and a huge Duration before the session",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    for (const double duration :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 1.0e300, 9.0e12}) {
        require_alpaca_error([&] { driver->start_exposure(duration, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(sdk.exposure_start_count() == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());  // no failure was kept either

    driver->start_exposure(0.001, true);  // the refusals left the session usable
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    driver->set_connected(false);
}

// A body that ends early must stop the SDK exposure it started: the watchdog cancels it here with no driver-side
// stop before it, the same state a StartExposure that raced a disconnect's stop leaves.
TEST_CASE("Player One Camera Driver - a cancelled exposure body stops the SDK exposure",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);

    driver->start_exposure(0.020, true);  // deadline: 20 ms + 80 ms = 100 ms
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    REQUIRE(sdk.exposure_start_count() == 1);
    require_alpaca_error([&] { driver->set_start_x(0); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.stop_count() == 0);

    clock.advance(100ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);  // the watchdog cancels the body
    CHECK(wait_until([&] { return sdk.stop_count() == 1; }, std::chrono::seconds(1)));
    CHECK(wait_until([&] {
        try {
            driver->set_start_x(0);  // the exposure is no longer running: the settings unlock
            return true;
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    driver->set_connected(false);
    CHECK(sdk.stop_count() == 1);  // nothing left for the disconnect to stop
    CHECK(sdk.open_count() == sdk.close_count());
}

// A disconnect runs the pulse stop that can still refuse it before it closes the session: the camera stays connected
// with the session open, or every StartExposure would raise NotConnected on a connected camera.
TEST_CASE("Player One Camera Driver - a disconnect that leaves the camera connected leaves the session open",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    sdk.set_pulse_off_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->pulse_guide(0, 1);
    REQUIRE(wait_until([&] { return sdk.pulse_off_count() == 1; }));

    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(driver->get_connected());

    driver->start_exposure(0.001, true);
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    sdk.set_pulse_off_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One Camera Driver - a refused disconnect keeps the Ready frame and LastExposure",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const double duration = driver->get_last_exposure_duration();

    sdk.set_pulse_off_failure(true);
    driver->pulse_guide(0, 1);
    REQUIRE(wait_until([&] { return sdk.pulse_off_count() == 1; }));
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_image_ready());
    CHECK_NOTHROW(driver->get_image_array());
    CHECK(driver->get_last_exposure_duration() == duration);

    sdk.set_pulse_off_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Player One Camera Driver - a refused disconnect after a stopped exposure leaves the camera idle",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    sdk.set_pulse_off_failure(true);
    driver->pulse_guide(0, 1);
    REQUIRE(wait_until([&] { return sdk.pulse_off_count() == 1; }));
    sdk.set_image_ready(false);
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(driver->get_connected());

    // The SDK stop discarded the frame: the body must not keep polling for it.
    CHECK(driver->get_camera_state() != alpacacore::CameraState::Exposing);
    CHECK_NOTHROW(driver->start_exposure(1.0, true));

    sdk.set_pulse_off_failure(false);
    driver->abort_exposure();
    driver->set_connected(false);
}

// --- SDK seam: LockedPlayerOneSDK (issue #1256) -------------------------------

TEST_CASE("FakePlayerOneSDK-style recording SDK behind LockedPlayerOneSDK - forwards every entry point",
          "[playerone][camera][unit][fake-sdk]") {
    using namespace alpacacore::vendor::playerone;
    RecordingPlayerOneSDK recorder;
    alpacacore::test::LockedPlayerOneSDK sdk(recorder);
    std::vector<std::uint8_t> buf(16, 0);
    bool flag = false;
    int ia = 0;
    static_cast<void>(ia);
    static_cast<void>(flag);

    sdk.get_sdk_version();
    sdk.enumerate_cameras();
    sdk.open_camera(23);
    sdk.close_stale_open(23);
    sdk.init_camera(23);
    sdk.close_camera(23);
    sdk.camera_replugged(23);
    sdk.camera_left_usb(23);
    sdk.get_camera_properties_by_id(23);
    sdk.probe_config_caps(23);
    sdk.get_config_int(23, 1);
    sdk.set_config_int(23, 23, 5L, true);
    sdk.get_config_float(23, 23, &flag);
    sdk.get_config_bool(23, 23, &flag);
    sdk.set_config_float(23, 23, 1.5, true);
    sdk.set_config_bool(23, 23, true, true);
    sdk.get_image_format(23);
    sdk.set_image_format(23, PlayerOneImageFormat::Raw8);
    sdk.get_image_size(23, ia, ia);
    sdk.set_image_size(23, 23, 23);
    sdk.get_image_start_pos(23, ia, ia);
    sdk.set_image_start_pos(23, 23, 23);
    sdk.get_image_bin(23);
    sdk.set_image_bin(23, 23);
    sdk.start_exposure(23, true);
    sdk.stop_exposure(23);
    sdk.get_camera_state(23);
    sdk.image_ready(23);
    sdk.get_image_data(23, buf.data(), buf.size(), 23);
    sdk.pulse_guide_on(23, PlayerOneGuideDirection::North);
    sdk.pulse_guide_off(23, PlayerOneGuideDirection::North);
    sdk.get_temperature_c(23);
    sdk.get_cooler_on(23);
    sdk.set_cooler_on(23, true);
    sdk.get_target_temp_c(23);
    sdk.set_target_temp_c(23, 23);
    sdk.get_cooler_power_percent(23);
    sdk.get_egain(23);
    sdk.get_heater_power_percent(23);
    sdk.set_heater_power_percent(23, 23);
    sdk.get_fan_power_percent(23);
    sdk.set_fan_power_percent(23, 23);

    const std::vector<std::string> expected = {"get_sdk_version",
                                               "enumerate_cameras",
                                               "open_camera",
                                               "close_stale_open",
                                               "init_camera",
                                               "close_camera",
                                               "camera_replugged",
                                               "camera_left_usb",
                                               "get_camera_properties_by_id",
                                               "probe_config_caps",
                                               "get_config_int",
                                               "set_config_int",
                                               "get_config_float",
                                               "get_config_bool",
                                               "set_config_float",
                                               "set_config_bool",
                                               "get_image_format",
                                               "set_image_format",
                                               "get_image_size",
                                               "set_image_size",
                                               "get_image_start_pos",
                                               "set_image_start_pos",
                                               "get_image_bin",
                                               "set_image_bin",
                                               "start_exposure",
                                               "stop_exposure",
                                               "get_camera_state",
                                               "image_ready",
                                               "get_image_data",
                                               "pulse_guide_on",
                                               "pulse_guide_off",
                                               "get_temperature_c",
                                               "get_cooler_on",
                                               "set_cooler_on",
                                               "get_target_temp_c",
                                               "set_target_temp_c",
                                               "get_cooler_power_percent",
                                               "get_egain",
                                               "get_heater_power_percent",
                                               "set_heater_power_percent",
                                               "get_fan_power_percent",
                                               "set_fan_power_percent"};
    REQUIRE(recorder.seen.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        INFO(expected[i]);
        CHECK(recorder.seen[i].first == expected[i]);
        // Calls that carry a camera id forward it unchanged (get_sdk_version and
        // enumerate_cameras have none and record -1).
        CHECK((recorder.seen[i].second == 23 || recorder.seen[i].second == -1));
    }
    // The decorator repeats the interface's defaulted is_auto argument.
    CHECK_FALSE(recorder.saw_is_auto_ptr);
}

TEST_CASE("FakePlayerOneSDK behind LockedPlayerOneSDK - forwards values and out-parameters",
          "[playerone][camera][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOneSDK fake;
    alpacacore::test::LockedPlayerOneSDK sdk(fake);

    REQUIRE(sdk.get_sdk_version() == "fake-playerone-sdk");
    REQUIRE(sdk.enumerate_cameras().size() == 1);
    sdk.open_camera(17);
    CHECK(fake.open_count() == 1);
    sdk.set_config_int(17, 1, 42);
    bool is_auto = true;
    CHECK(sdk.get_config_int(17, 1, &is_auto) == 42);
    CHECK_FALSE(is_auto);
    sdk.set_image_size(17, 8, 4);
    int width = 0;
    int height = 0;
    sdk.get_image_size(17, width, height);
    CHECK(width == 8);
    CHECK(height == 4);
    sdk.close_camera(17);
    CHECK(fake.close_count() == 1);
}

TEST_CASE("FakePlayerOneSDK - on a timing clock an image is ready only after the exposure",
          "[playerone][camera][unit][fake-sdk]") {
    // #2693: the ConformU host's model. POAImageReady turns true only once POA_EXPOSURE has passed since the start.
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakePlayerOneSDK fake;
    fake.set_timing_clock(&clock);
    fake.open_camera(17);
    fake.set_config_int(17, /*config_id=*/0, 2'000'000, false);  // POA_EXPOSURE, microseconds
    fake.start_exposure(17, /*single_frame=*/true);
    CHECK_FALSE(fake.image_ready(17));
    clock.advance(std::chrono::milliseconds(1999));
    CHECK_FALSE(fake.image_ready(17));
    clock.advance(std::chrono::milliseconds(1));
    CHECK(fake.image_ready(17));
    fake.close_camera(17);
}

TEST_CASE("FakePlayerOneSDK - the camera reports a pixel size", "[playerone][camera][unit][fake-sdk]") {
    // #2693: POACameraProperties::pixelSize is never 0 on a camera; ConformU refuses a PixelSizeX of 0.
    alpacacore::test::FakePlayerOneSDK fake;
    const auto cameras = fake.enumerate_cameras();
    REQUIRE_FALSE(cameras.empty());
    CHECK(cameras.front().pixel_size_um > 0.0);
    fake.open_camera(17);
    CHECK(fake.get_camera_properties_by_id(17).pixel_size_um == cameras.front().pixel_size_um);
    fake.close_camera(17);
}

TEST_CASE("Player One Camera Driver - FakePlayerOneSDK exposure behind LockedPlayerOneSDK",
          "[playerone][camera][unit][fake-sdk]") {
    alpacacore::test::FakePlayerOneSDK fake;
    alpacacore::test::LockedPlayerOneSDK sdk(fake);
    fake.set_supported_formats({alpacacore::vendor::playerone::PlayerOneImageFormat::Raw8});
    fake.set_frame_data(std::vector<std::uint8_t>(16 * 8, 0));
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (...) {
            return false;
        }
    }));
    CHECK(driver->get_image_array().data.size() == 16 * 8);
    CHECK(fake.exposure_start_count() == 1);
    driver->set_connected(false);
    CHECK(fake.close_count() == 1);
}

TEST_CASE("Player One Camera Driver - LastExposure describes only successful frames in this session",
          "[playerone][camera][unit][metadata]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    const auto require_unset = [&](int code) {
        require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); }, code);
        require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); }, code);
    };
    require_unset(alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    require_unset(alpacacore::AlpacaError::InvalidOperation);

    sdk.set_hold_image_data(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    require_unset(alpacacore::AlpacaError::InvalidOperation);
    CHECK_FALSE(driver->get_image_ready());
    sdk.set_download_failure(true);
    sdk.set_hold_image_data(false);
    const auto failed = [&] {
        try {
            (void)driver->get_image_ready();
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    };
    REQUIRE(wait_until(failed));
    require_unset(alpacacore::AlpacaError::InvalidOperation);

    sdk.set_download_failure(false);
    driver->start_exposure(0.002, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    const auto start_a = driver->get_last_exposure_start_time();
    const auto require_a = [&] {
        CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.002));
        CHECK(driver->get_last_exposure_start_time() == start_a);
    };
    require_a();
    driver->set_connected(true);  // No new session: keep the last success.
    require_a();
    require_alpaca_error([&] { driver->start_exposure(20.0, true); }, alpacacore::AlpacaError::InvalidValue);
    require_a();
    CHECK(driver->get_image_ready());

    sdk.set_hold_image_data(true);
    driver->start_exposure(0.003, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 3 && sdk.image_data_started(); }));
    require_a();
    CHECK_FALSE(driver->get_image_ready());
    sdk.set_download_failure(true);
    sdk.set_hold_image_data(false);
    REQUIRE(wait_until(failed));
    require_a();
    require_alpaca_error([&] { (void)driver->get_image_array(); }, alpacacore::AlpacaError::DriverException);

    sdk.set_download_failure(false);
    const auto before_b = std::chrono::system_clock::now();
    driver->start_exposure(0.004, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.004));
    CHECK(driver->get_last_exposure_start_time() >= before_b);
    driver->set_connected(false);
    require_unset(alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    require_unset(alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - LastExposure uses SDK microseconds and post-setup start",
          "[playerone][camera][unit][metadata]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_x(12);
    sdk.set_hold_start_readback(true);
    driver->start_exposure(0.0010006, true);
    const bool reached_setup = wait_until([&] { return sdk.start_readback_started(); });
    const auto after_setup_wait = std::chrono::system_clock::now();
    // Always release before asserting so a failure cannot strand the worker in destruction.
    sdk.set_hold_start_readback(false);
    REQUIRE(reached_setup);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(sdk.get_config_int(17, 0) == 1001);
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.001001));
    CHECK(driver->get_last_exposure_start_time() >= after_setup_wait);
    CHECK(driver->get_last_exposure_start_time() <= std::chrono::system_clock::now());

    driver->start_exposure(0.0, false);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(sdk.get_config_int(17, 0) == 1);
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.000001));
    driver->set_connected(false);
}

// Issue #1477: ICameraV4 PercentCompleted raises InvalidOperation outside Exposing; the cooler members raise
// PropertyNotImplemented on a camera without a cooler; an SDK failure reading CoolerPower is never reported as 0.
TEST_CASE("Player One Camera Driver - PercentCompleted only while Exposing", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);

    SECTION("idle before the first exposure") { alpacacore::test::require_percent_completed_unavailable(*driver); }
    SECTION("idle after a completed exposure") {
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&] {
            try {
                return driver->get_image_ready();
            } catch (...) {
                return false;
            }
        }));
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("idle after a failed download") {
        sdk.set_download_failure(true);
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
        REQUIRE(wait_until([&] {
            try {
                (void)driver->get_image_ready();
                return false;
            } catch (const alpacacore::AlpacaException&) {
                return true;
            }
        }));
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("while exposing") {
        sdk.set_image_ready(false);
        driver->start_exposure(10.0, true);
        REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
        alpacacore::test::require_percent_completed_available(*driver);
        driver->abort_exposure();
    }
}

TEST_CASE("Player One Camera Driver - cooler members need the cooler capability", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_can_get_cooler_power());
    alpacacore::test::require_no_cooler_members(*driver);
}

TEST_CASE("Player One Camera Driver - an SDK failure reading CoolerPower is not reported as 0",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_can_get_cooler_power());
    CHECK(driver->get_cooler_power() == 0.0);

    sdk.set_cooler_power_failure(true);
    require_alpaca_error([&] { (void)driver->get_cooler_power(); }, alpacacore::AlpacaError::DriverException);
    for (const auto& entry : driver->get_device_state()) {
        CHECK(entry.name != "CoolerPower");
    }
}

// Issue #1277: Player One reports a real per-gain e-/ADU (POA_EGAIN) when the camera has it; without it, or when the
// read fails, ElectronsPerADU raises PropertyNotImplemented instead of answering 1.0. The SDK has no full-well figure.
TEST_CASE("Player One Camera Driver - ElectronsPerADU is the POA_EGAIN read or PropertyNotImplemented",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    SECTION("camera with POA_EGAIN") {
        sdk.set_egain(0.37);
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); }, alpacacore::AlpacaError::NotConnected);
        driver->set_connected(true);
        CHECK(driver->get_electrons_per_adu() == Catch::Approx(0.37));
        driver->set_connected(false);
    }
    SECTION("camera without POA_EGAIN") {
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        driver->set_connected(false);
    }
    SECTION("the SDK read fails") {
        sdk.set_egain(0.37);
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        sdk.set_egain_failure(true);
        require_alpaca_error([&] { (void)driver->get_electrons_per_adu(); },
                             alpacacore::AlpacaError::PropertyNotImplemented);
        driver->set_connected(false);
    }
}

TEST_CASE("Player One Camera Driver - FullWellCapacity is not implemented, SensorName has no placeholder",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    require_alpaca_error([&] { (void)driver->get_full_well_capacity(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    require_alpaca_error([&] { (void)driver->get_full_well_capacity(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - an unknown SensorName is empty", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_sensor_model("");
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

// A cancelled or failed body can still be configuring the camera, so the exposure settings stay locked until it
// returns and a client's write in that window is not lost.
TEST_CASE("Player One Camera Driver - settings stay locked while a cancelled body is still in setup",
          "[playerone][camera][unit][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);
    driver->set_num_x(12);  // makes the ROI dirty so the body reads the start position back
    const int client_start_x = driver->get_start_x();
    sdk.set_hold_start_readback(true);

    std::thread canceller;
    SECTION("watchdog timeout") {
        driver->start_exposure(0.020, true);
        REQUIRE(wait_until([&] { return sdk.start_readback_started(); }));
        clock.advance(500ms);  // past the 20 ms + 80 ms deadline
        CHECK(wait_until([&] {
            try {
                static_cast<void>(driver->get_image_ready());
            } catch (const alpacacore::AlpacaException&) {
                return true;
            }
            return false;
        }));
    }
    SECTION("AbortExposure") {
        driver->start_exposure(10.0, true);
        REQUIRE(wait_until([&] { return sdk.start_readback_started(); }));
        canceller = std::thread([&] { driver->abort_exposure(); });
        REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    }
    // Release the held readback before asserting so a failure cannot strand the body in destruction.
    const auto refused = [&](const std::function<void()>& fn) {
        try {
            fn();
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::InvalidOperation;
        }
        return false;
    };
    const bool start_refused = refused([&] { driver->set_start_x(client_start_x + 1); });
    const bool bin_refused = refused([&] { driver->set_bin_x(2); });
    const bool num_refused = refused([&] { driver->set_num_x(8); });
    sdk.set_hold_start_readback(false);
    CHECK(start_refused);
    CHECK(bin_refused);
    CHECK(num_refused);
    if (canceller.joinable()) canceller.join();
    CHECK(wait_until([&] {
        try {
            driver->set_start_x(client_start_x + 1);
            return true;
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    }));
    CHECK(driver->get_start_x() == client_start_x + 1);
    driver->set_connected(false);
}

// Issue #2260 (decision 0020 rule 9): an AbortExposure that arrives while a StartExposure is reserved, waiting in
// session_.start() behind a body the watchdog left in setup, is recorded and stops that exposure once Exposing is
// published. The driver dropped it: abort_exposure() returned when the state was not Exposing, and the new exposure
// ran to its end and served a frame.
TEST_CASE("Player One Camera Driver - an AbortExposure during a StartExposure still in flight is not dropped",
          "[playerone][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);
    driver->set_num_x(12);  // makes the ROI dirty so the body reads the start position back
    sdk.set_hold_start_readback(true);
    driver->start_exposure(0.020, true);
    REQUIRE(wait_until([&] { return sdk.start_readback_started(); }));
    clock.advance(500ms);  // past the 20 ms + 80 ms deadline: the watchdog fails it, its body stays in setup
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));

    // The second StartExposure reserves its start and waits in session_.start() for the held body.
    std::atomic<int> start_error{-1};
    std::thread starter([&] {
        try {
            driver->start_exposure(0.020, true);
            start_error = 0;
        } catch (const alpacacore::AlpacaException& e) {
            start_error = e.error_code();
        }
    });
    const bool start_waiting = clock.wait_for_waiter_thread(starter.get_id(), 5s);
    std::atomic<bool> abort_returned{false};
    if (start_waiting) {
        driver->abort_exposure();  // the start window: nothing is Exposing yet
        abort_returned = true;
    }
    sdk.set_hold_start_readback(false);  // the first body returns; the waiting start goes on
    starter.join();
    REQUIRE(start_waiting);
    CHECK(abort_returned);
    CHECK(start_error.load() == 0);
    // The session applied the recorded abort as the start published the exposure, so its body never ran: the camera is
    // Idle with no frame at once, with no clock step and no real-time wait (#2337 flaked on a 5 ms sleep loop here).
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    bool frame = false;
    try {
        frame = driver->get_image_ready();
    } catch (const alpacacore::AlpacaException&) {
        frame = false;
    }
    CHECK_FALSE(frame);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - ImageArray before any exposure is asked too early", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    try {
        static_cast<void>(driver->get_image_array());
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.is_asked_too_early());
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
    }
    driver->set_connected(false);
}

// #1745: set_stopping must not change what the body sees. A failing AbortExposure stop that outlasts a poll
// step leaves the exposure running, not failed with "ended without an image".
TEST_CASE("Player One Camera Driver - A slow failing AbortExposure stop leaves the exposure running",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    sdk.set_stop_failure(true);
    sdk.set_stop_failure_polls(2);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::seconds(30));
    driver->set_connected(true);
    driver->start_exposure(5.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));

    CHECK_THROWS(driver->abort_exposure());
    REQUIRE(sdk.stop_count() == 1);
    sdk.set_stop_failure(false);
    const int polls = sdk.image_ready_polls();
    // A body that still owns the session keeps polling; one that gave up does not.
    CHECK(wait_until([&] { return sdk.image_ready_polls() >= polls + 2; }));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_FALSE(driver->get_image_ready());
    driver->abort_exposure();
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    driver->set_connected(false);
}

// #1745: after a failed AbortExposure stop the exposure runs on, so a real download failure is kept again.
TEST_CASE("Player One Camera Driver - A download failure after a failed AbortExposure stop is kept",
          "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    sdk.set_stop_failure(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::seconds(30));
    driver->set_connected(true);
    driver->start_exposure(5.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));

    CHECK_THROWS(driver->abort_exposure());
    sdk.set_stop_failure(false);
    sdk.set_download_failure(true);
    sdk.set_image_ready(true);
    CHECK(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
        return false;
    }));
    driver->set_connected(false);
}

// Decision 0016 rules 1 and 4: Name and the other identity getters need no device access, so a connect that
// holds the SDK open must not park them. The open is held on a latch; the getters run on the test thread.
// Falsified by: playerone_camera_driver.cpp set_connected(true) holding mutex_ across open_camera() (get_name()
// then waits until the latch is released and the timed call below fails its budget).
TEST_CASE("Player One Camera Driver - Name and identity getters answer while a connect holds the SDK open",
          "[playerone][camera][unit][getter-stall]") {
    using namespace alpacacore::test;
    FakePlayerOneSDK sdk;
    FakeTaskClock clock;
    std::atomic<bool> open_entered{false};
    std::atomic<bool> release_open{false};
    std::atomic<bool> info_read_during_open{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "enumerate_cameras" && open_entered.load() && !release_open.load()) {
            info_read_during_open = true;
        }
        if (call != "open_camera") return;
        open_entered = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!release_open.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    auto camera = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::seconds(30), clock);

    std::thread connector([&] { camera->set_connected(true); });
    const bool entered = wait_for_flag(open_entered);
    if (entered) {
        CHECK(answers_while_held([&] { (void)camera->get_name(); }));
        CHECK(answers_while_held([&] { (void)camera->get_unique_id(); }));
        CHECK(answers_while_held([&] { alpacacore::test::check_camera_static_reads_not_connected(*camera); }));
        CHECK(answers_while_held([&] { CHECK_FALSE(camera->get_connected()); }));
        CHECK_FALSE(info_read_during_open.load());  // the name getter does not reach the SDK behind the open
        CHECK_FALSE(release_open.load());           // the open is still held, so the timings above are not vacuous
    }

    // Release and join before any REQUIRE: a joinable thread at scope exit would terminate the test run.
    release_open = true;
    connector.join();
    REQUIRE(entered);
    CHECK(camera->get_connected());
    CHECK(camera->get_name() == "Player One " + sdk.camera_name());  // the fake's name has no brand
    camera->set_connected(false);
}

// Decision 0016 rule 1: Name on a disconnected camera makes no SDK call, so an enumerate held by another SDK user
// (the thermal switch opening a camera) cannot park it.
// Falsified by: playerone_camera_driver.cpp get_name() enumerating while disconnected (1 enumerate call, and the
// getter returns only after the latch is released).
TEST_CASE("Player One Camera Driver - Name on a disconnected camera never enumerates",
          "[playerone][camera][unit][getter-stall]") {
    using namespace alpacacore::test;
    FakePlayerOneSDK sdk;
    FakeTaskClock clock;
    auto camera = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::seconds(30), clock);
    const std::string expected = "Player One " + sdk.camera_name();  // the fake's name has no brand

    std::atomic<int> enumerate_calls{0};
    std::atomic<bool> release{false};
    sdk.before_call = [&](const std::string& call) {
        if (call != "enumerate_cameras") return;
        ++enumerate_calls;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!release.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    std::string name;
    const bool in_budget = answers_while_held([&] { name = camera->get_name(); });
    release = true;
    CHECK(in_budget);
    CHECK(name == expected);
    CHECK(enumerate_calls.load() == 0);
}

// Falsified by: playerone_camera_driver.cpp clearing cached_name_ on disconnect (Name falls back to the default).
TEST_CASE("Player One Camera Driver - Name survives connect and disconnect", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    auto camera = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    const std::string expected = "Player One " + sdk.camera_name();  // the fake's name has no brand
    CHECK(camera->get_name() == expected);
    camera->set_connected(true);
    CHECK(camera->get_name() == expected);
    camera->set_connected(false);
    CHECK(camera->get_name() == expected);
}

// Issue #1998: on the Uranus-C PRO a Disconnect closes the camera and the next open's POAInitCamera restores the
// camera's defaults, so a client that reconnected mid-session came back with the cooler off and the setpoint at 0.
// The driver writes back what a client set in this session; nothing is persisted, and a driver that was never told
// writes nothing. Falsified by: playerone_camera_driver.cpp set_connected() not calling restore_session_cooler().
TEST_CASE("Player One Camera Driver - a reconnect keeps the cooler state a client set", "[playerone][camera][unit]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    {
        auto untouched = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        untouched->set_connected(true);
        untouched->set_connected(false);
        untouched->set_connected(true);
        CHECK(sdk.cooler_writes() == 0);  // no client set anything: the camera keeps its own defaults
        CHECK(sdk.target_writes() == 0);
        CHECK_FALSE(untouched->get_cooler_on());
        untouched->set_connected(false);
    }

    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_set_ccd_temperature(-10.0);
    driver->set_cooler_on(true);
    REQUIRE(driver->get_cooler_on());

    driver->set_connected(false);
    driver->set_connected(true);  // the open runs POAInitCamera, which turned the cooler off
    CHECK(driver->get_cooler_on());
    CHECK(driver->get_set_ccd_temperature() == Catch::Approx(-10.0));

    // A client that turned the cooler off keeps it off across a reconnect too.
    driver->set_cooler_on(false);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_cooler_on());
    CHECK(driver->get_set_ccd_temperature() == Catch::Approx(-10.0));
    driver->set_connected(false);
}

// --- Line coverage (#2886) ------------------------------------------------------

namespace {

using alpacacore::test::FakePlayerOneSDK;
using alpacacore::vendor::playerone::PlayerOneBayerPattern;
using alpacacore::vendor::playerone::PlayerOneGuideDirection;
using alpacacore::vendor::playerone::PlayerOneImageFormat;

// Waits for the exposure to end and returns the failure ImageReady raises, "" when it ended with a frame.
std::string exposure_outcome(const alpacacore::CameraDriver& driver) {
    std::string failure;
    const bool ended = wait_until([&] {
        try {
            return driver.get_image_ready();
        } catch (const alpacacore::AlpacaException& e) {
            failure = e.what();
            return true;
        }
    });
    REQUIRE(ended);
    return failure;
}

std::string message_of(const std::function<void()>& fn) {
    std::string message;
    static_cast<void>(alpacacore::test::error_code_of(fn, &message));
    return message;
}

}  // namespace

// The hook runs first in every call, with the call's own name: here it throws, so even a call on a closed camera
// reports the hook's exception, not the fake's own refusal. pulse_guide_on() records its direction.
TEST_CASE("FakePlayerOneSDK - before_call runs first in every SDK call with its name",
          "[playerone][camera][unit][fake-sdk]") {
    FakePlayerOneSDK sdk;
    sdk.before_call = [](const std::string& call) { throw std::runtime_error(call); };
    int w = 0;
    int h = 0;
    std::uint8_t byte = 0;
    const std::vector<std::pair<std::string, std::function<void()>>> calls = {
        {"get_sdk_version", [&] { (void)sdk.get_sdk_version(); }},
        {"enumerate_cameras", [&] { (void)sdk.enumerate_cameras(); }},
        {"open_camera", [&] { sdk.open_camera(17); }},
        {"init_camera", [&] { sdk.init_camera(17); }},
        {"close_camera", [&] { sdk.close_camera(17); }},
        {"get_camera_properties_by_id", [&] { (void)sdk.get_camera_properties_by_id(17); }},
        {"probe_config_caps", [&] { (void)sdk.probe_config_caps(17); }},
        {"get_config_int", [&] { (void)sdk.get_config_int(17, 1); }},
        {"set_config_int", [&] { sdk.set_config_int(17, 1, 0, false); }},
        {"get_config_float", [&] { (void)sdk.get_config_float(17, 1); }},
        {"get_config_bool", [&] { (void)sdk.get_config_bool(17, 1); }},
        {"set_config_float", [&] { sdk.set_config_float(17, 1, 0.0, false); }},
        {"set_config_bool", [&] { sdk.set_config_bool(17, 1, false, false); }},
        {"get_image_format", [&] { (void)sdk.get_image_format(17); }},
        {"set_image_format", [&] { sdk.set_image_format(17, PlayerOneImageFormat::Raw8); }},
        {"get_image_size", [&] { sdk.get_image_size(17, w, h); }},
        {"set_image_size", [&] { sdk.set_image_size(17, 8, 4); }},
        {"get_image_start_pos", [&] { sdk.get_image_start_pos(17, w, h); }},
        {"set_image_start_pos", [&] { sdk.set_image_start_pos(17, 0, 0); }},
        {"get_image_bin", [&] { (void)sdk.get_image_bin(17); }},
        {"set_image_bin", [&] { sdk.set_image_bin(17, 1); }},
        {"start_exposure", [&] { sdk.start_exposure(17, true); }},
        {"stop_exposure", [&] { sdk.stop_exposure(17); }},
        {"get_camera_state", [&] { (void)sdk.get_camera_state(17); }},
        {"image_ready", [&] { (void)sdk.image_ready(17); }},
        {"get_image_data", [&] { (void)sdk.get_image_data(17, &byte, 1, 1); }},
        {"pulse_guide_on", [&] { sdk.pulse_guide_on(17, PlayerOneGuideDirection::North); }},
        {"pulse_guide_off", [&] { sdk.pulse_guide_off(17, PlayerOneGuideDirection::North); }},
        {"get_temperature_c", [&] { (void)sdk.get_temperature_c(17); }},
        {"get_cooler_on", [&] { (void)sdk.get_cooler_on(17); }},
        {"set_cooler_on", [&] { sdk.set_cooler_on(17, true); }},
        {"get_target_temp_c", [&] { (void)sdk.get_target_temp_c(17); }},
        {"set_target_temp_c", [&] { sdk.set_target_temp_c(17, 0); }},
        {"get_cooler_power_percent", [&] { (void)sdk.get_cooler_power_percent(17); }},
        {"get_egain", [&] { (void)sdk.get_egain(17); }},
        {"get_heater_power_percent", [&] { (void)sdk.get_heater_power_percent(17); }},
        {"set_heater_power_percent", [&] { sdk.set_heater_power_percent(17, 0); }},
        {"get_fan_power_percent", [&] { (void)sdk.get_fan_power_percent(17); }},
        {"set_fan_power_percent", [&] { sdk.set_fan_power_percent(17, 0); }},
    };
    for (const auto& [name, call] : calls) {
        std::string thrown;
        try {
            call();
        } catch (const std::runtime_error& e) {
            thrown = e.what();
        }
        CHECK(thrown == name);
    }

    sdk.before_call = nullptr;
    sdk.open_camera(17);
    CHECK_FALSE(sdk.last_pulse_direction().has_value());
    sdk.pulse_guide_on(17, PlayerOneGuideDirection::West);
    CHECK(sdk.last_pulse_direction() == PlayerOneGuideDirection::West);
    sdk.close_camera(17);
}

// A capability probe that fails leaves a camera with no optional controls: the connect goes on, and every member
// that needs a probed control refuses.
TEST_CASE("Player One Camera Driver - a failed capability probe connects a camera with no optional controls",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    sdk.before_call = [](const std::string& call) {
        if (call == "probe_config_caps") throw std::runtime_error("scripted probe failure");
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&] { (void)driver->get_exposure_max(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_exposure_min(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_gain(1); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_gain_max(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_gain_min(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_offset(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_offset(1); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_offset_max(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_offset_min(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_set_ccd_temperature(-10.0); }, alpacacore::AlpacaError::NotImplemented);
    CHECK(message_of([&] { driver->start_exposure(0.001, true); }) == "Exposure not supported");
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

// With no serial the identity refresh and the format, bin and ROI writes are best effort: a std::exception from any of
// them is logged and the connect reads back the full frame. The three readbacks also survive a non-standard
// exception.
TEST_CASE("Player One Camera Driver - connect survives failed optional SDK writes and readbacks",
          "[playerone][camera][unit]") {
    for (const bool non_standard : {false, true}) {
        CAPTURE(non_standard);
        FakePlayerOneSDK sdk;
        sdk.set_serial("");
        std::atomic<bool> connecting{true};
        sdk.before_call = [&, non_standard](const std::string& call) {
            if (!connecting.load()) return;
            const bool readback = call == "get_image_size" || call == "get_image_start_pos" || call == "get_image_bin";
            const bool best_effort = call == "get_camera_properties_by_id" || call == "set_image_format" ||
                                     call == "set_image_bin" || call == "set_image_start_pos";
            if (readback && non_standard) throw 42;
            if (readback || (best_effort && !non_standard)) throw std::runtime_error("scripted " + call + " failure");
        };
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        connecting = false;
        REQUIRE(driver->get_connected());
        CHECK(driver->get_num_x() == 16);
        CHECK(driver->get_num_y() == 8);
        CHECK(driver->get_start_x() == 0);
        CHECK(driver->get_start_y() == 0);
        CHECK(driver->get_bin_x() == 1);
        driver->set_connected(false);
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

TEST_CASE("Player One Camera Driver - connect refuses an ROI larger than the sensor and closes the camera",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_returned_size(32, 8);  // twice the 16 px sensor width
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Player One SDK returned invalid sensor or ROI geometry");
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.close_count() == 1);
}

// A close that throws while a failed connect unwinds is logged; the caller still gets the connect's own error.
TEST_CASE("Player One Camera Driver - a close that throws after a failed connect keeps the connect error",
          "[playerone][camera][unit]") {
    for (const bool non_standard : {false, true}) {
        CAPTURE(non_standard);
        FakePlayerOneSDK sdk;
        sdk.set_init_failure(true);
        sdk.before_call = [non_standard](const std::string& call) {
            if (call != "close_camera") return;
            if (non_standard) throw 42;
            throw std::runtime_error("scripted close failure");
        };
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message.find("POAInitCamera failed") == 0);
        CHECK_FALSE(driver->get_connected());
    }
}

TEST_CASE("Player One Camera Driver - connect refuses a camera index past the attached cameras",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 1, sdk);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == 0);
}

// A camera that lists no pixel format is driven in RAW16, the format the camera answers.
TEST_CASE("Player One Camera Driver - a camera with no listed format connects in RAW16", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_supported_formats({});
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).empty());
    CHECK(driver->get_image_array().width == 16);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - a failed enumeration at construction leaves the default name",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    std::atomic<int> enumerations{0};
    sdk.before_call = [&](const std::string& call) {
        if (call == "enumerate_cameras" && enumerations.fetch_add(1) == 0) {
            throw std::runtime_error("scripted enumerate failure");
        }
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    CHECK(driver->get_name() == "Player One Camera");
    driver->set_connected(true);
    CHECK(driver->get_name() == "Player One " + sdk.camera_name());
    driver->set_connected(false);
}

// BayerOffsetX/Y follow the SDK pattern, and SensorType is RGGB for a color pattern. A color camera that reports no
// pattern reads offsets 0, 0 and Monochrome; a mono camera has no Bayer offsets.
TEST_CASE("Player One Camera Driver - Bayer offsets and SensorType follow the SDK pattern",
          "[playerone][camera][unit]") {
    struct Expected {
        PlayerOneBayerPattern pattern;
        int x;
        int y;
        alpacacore::SensorType type;
    };
    constexpr auto kRggb = alpacacore::SensorType::RGGB;
    for (const auto& expected :
         {Expected{PlayerOneBayerPattern::RG, 0, 0, kRggb}, Expected{PlayerOneBayerPattern::BG, 1, 1, kRggb},
          Expected{PlayerOneBayerPattern::GR, 1, 0, kRggb}, Expected{PlayerOneBayerPattern::GB, 0, 1, kRggb},
          Expected{PlayerOneBayerPattern::None, 0, 0, alpacacore::SensorType::Monochrome}}) {
        CAPTURE(static_cast<int>(expected.pattern));
        FakePlayerOneSDK sdk;
        sdk.set_color(true, expected.pattern);
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        CHECK(driver->get_bayer_offset_x() == expected.x);
        CHECK(driver->get_bayer_offset_y() == expected.y);
        CHECK(driver->get_sensor_type() == expected.type);
        driver->set_connected(false);
    }

    FakePlayerOneSDK mono;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, mono);
    driver->set_connected(true);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_y(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - the sensor getters answer from the connected camera",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_max_adu() == 65535);  // 16-bit
    CHECK(driver->get_camera_x_size() == 16);
    CHECK(driver->get_camera_y_size() == 8);
    CHECK(driver->get_pixel_size_x() == Catch::Approx(2.9));
    CHECK(driver->get_pixel_size_y() == Catch::Approx(2.9));
    CHECK(driver->get_exposure_resolution() == Catch::Approx(0.000001));
    CHECK(driver->get_image_array_variant() == "Int32");
    CHECK_FALSE(driver->get_has_shutter());
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - MaxADU is 0 for a camera that reports no bit depth",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_bit_depth(0);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_max_adu() == 0);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - the SDK version is the library's, none when it reports none",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("fake-playerone-sdk"));
    sdk.set_sdk_version("");
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

// Connected, the members Player One cameras do not have still refuse (the disconnected codes are the sweep's).
TEST_CASE("Player One Camera Driver - members the camera lacks refuse while connected", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    require_alpaca_error([&] { (void)driver->get_fast_readout(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_fast_readout(true); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_gains(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_offsets(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_heat_sink_temperature(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotImplemented);
    driver->set_connected(false);
}

// A Gain write reaches the camera inside [GainMin, GainMax]; outside it is InvalidValue, and a read-only gain refuses.
TEST_CASE("Player One Camera Driver - Gain writes check the range and writability", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_gain_min() == 0);
    CHECK(driver->get_gain_max() == 100);
    driver->set_gain(55);
    CHECK(driver->get_gain() == 55);
    require_alpaca_error([&] { driver->set_gain(101); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_gain(-1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_gain() == 55);
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.gain_writable = false; });
    driver->set_connected(true);
    CHECK(message_of([&] { driver->set_gain(10); }) == "Gain is read-only");
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - Offset writes check the range and writability", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_offset() == 0);
    CHECK(driver->get_offset_min() == 0);
    CHECK(driver->get_offset_max() == 255);
    CHECK_NOTHROW(driver->set_offset(255));
    require_alpaca_error([&] { driver->set_offset(256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_offset(-1); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.offset_writable = false; });
    driver->set_connected(true);
    CHECK(message_of([&] { driver->set_offset(10); }) == "Offset is read-only");
    driver->set_connected(false);
}

// The heater and fan actions take a whitespace-padded integer percent and reach the camera.
TEST_CASE("Player One Camera Driver - heater and fan actions write and read the camera", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->action("GetHeaterPower", "") == "0");
    CHECK(driver->action("SetHeaterPower", " 40\t") == "");
    CHECK(driver->action("GetHeaterPower", "") == "40");
    CHECK(driver->action("setfanpower", "70") == "");
    CHECK(driver->action("GetFanPower", "") == "70");
    driver->set_connected(false);
}

// A missing control is NotImplemented, a read-only one InvalidOperation, a malformed parameter or a percent outside
// the control's range InvalidValue; none reaches the camera.
TEST_CASE("Player One Camera Driver - heater and fan actions refuse bad parameters and missing controls",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(message_of([&] { driver->action("SetHeaterPower", " "); }) ==
          "SetHeaterPower requires an integer percent parameter");
    CHECK(message_of([&] { driver->action("SetFanPower", "4x"); }) ==
          "SetFanPower parameter must be an integer percent: '4x'");
    CHECK(message_of([&] { driver->action("SetHeaterPower", "101"); }) == "Heater power out of range [0, 100]");
    CHECK(message_of([&] { driver->action("SetFanPower", "-1"); }) == "Fan power out of range [0, 100]");
    CHECK(driver->action("GetHeaterPower", "") == "0");
    CHECK(driver->action("GetFanPower", "") == "0");
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) {
        caps.heater_power_writable = false;
        caps.fan_power_writable = false;
    });
    driver->set_connected(true);
    require_alpaca_error([&] { driver->action("SetHeaterPower", "10"); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->action("SetFanPower", "10"); }, alpacacore::AlpacaError::InvalidOperation);
    driver->set_connected(false);

    sdk.set_thermal_controls(false, false);
    driver->set_connected(true);
    CHECK(message_of([&] { driver->action("GetHeaterPower", ""); }) == "Dew heater not supported by this camera");
    CHECK(message_of([&] { driver->action("GetFanPower", ""); }) == "Radiator fan not supported by this camera");
    driver->set_connected(false);
}

// Issue #1998's restore: a setpoint outside the reconnected camera's range is not written, and an SDK write that
// fails is logged; either way the connect goes on.
TEST_CASE("Player One Camera Driver - a reconnect skips a setpoint out of range and survives failed restores",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    std::atomic<bool> fail_restore{false};
    sdk.before_call = [&](const std::string& call) {
        if (fail_restore.load() && (call == "set_target_temp_c" || call == "set_cooler_on")) {
            throw std::runtime_error("scripted restore failure");
        }
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_set_ccd_temperature(-30.0);
    driver->set_cooler_on(true);
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_min = -20; });
    const int target_writes = sdk.target_writes();
    driver->set_connected(true);
    CHECK(sdk.target_writes() == target_writes);
    CHECK(driver->get_set_ccd_temperature() == 0.0);  // POAInitCamera's default, not -30
    CHECK(driver->get_cooler_on());
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_min = -50; });
    fail_restore = true;
    driver->set_connected(true);
    fail_restore = false;
    REQUIRE(driver->get_connected());
    CHECK(driver->get_set_ccd_temperature() == 0.0);
    CHECK_FALSE(driver->get_cooler_on());
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - PulseGuide refuses a camera without ST4, a bad direction or duration",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    alpacacore::test::check_portless_camera_pulse_guide(*driver);
    CHECK_FALSE(sdk.last_pulse_direction().has_value());
    CHECK(message_of([&] { driver->pulse_guide(0, 100); }) == "Pulse guide not supported");
    driver->set_connected(false);

    sdk.set_has_st4_port(true);
    driver->set_connected(true);
    require_alpaca_error([&] { driver->pulse_guide(4, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(-1, 100); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, 0); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(sdk.last_pulse_direction().has_value());
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - IsPulseGuiding without a guide port is not implemented",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;  // no ST4 port unless a case adds one
    auto camera = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

// Each ASCOM direction drives its own ST4 line, and a PulseGuide while one runs is refused.
TEST_CASE("Player One Camera Driver - PulseGuide drives each direction and refuses a second pulse",
          "[playerone][camera][unit][taskclock]") {
    FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    const PlayerOneGuideDirection expected[] = {PlayerOneGuideDirection::North, PlayerOneGuideDirection::South,
                                                PlayerOneGuideDirection::East, PlayerOneGuideDirection::West};
    for (int direction = 0; direction < 4; ++direction) {
        CAPTURE(direction);
        driver->pulse_guide(direction, 100);
        CHECK(sdk.last_pulse_direction() == expected[direction]);
        CHECK(driver->get_is_pulse_guiding());
        require_alpaca_error([&] { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::InvalidOperation);
        REQUIRE(clock.wait_for_wait_count(static_cast<std::uint64_t>(direction) + 1, 5s));
        clock.advance(100ms);
        REQUIRE(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    }
    CHECK(sdk.pulse_off_count() == 4);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - PulseGuide needs a camera id", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    sdk.set_camera_id(-1);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(message_of([&] { driver->pulse_guide(0, 100); }) == "Camera ID not available");
    CHECK_FALSE(sdk.last_pulse_direction().has_value());
    driver->set_connected(false);
}

// A pulse-off that throws a non-standard exception is kept like a std one: IsPulseGuiding raises it, and a
// Disconnect that cannot stop the pulse either leaves the camera connected.
TEST_CASE("Player One Camera Driver - a non-standard pulse-off failure is kept and refuses the disconnect",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    std::atomic<bool> fail_off{true};
    sdk.before_call = [&](const std::string& call) {
        if (call == "pulse_guide_off" && fail_off.load()) throw 42;
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->pulse_guide(0, 1);
    REQUIRE(wait_until([&] {
        return alpacacore::test::error_code_of([&] { (void)driver->get_is_pulse_guiding(); }) ==
               alpacacore::AlpacaError::DriverException;
    }));
    CHECK(message_of([&] { (void)driver->get_is_pulse_guiding(); }) == "Player One pulse guide could not be stopped");

    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    fail_off = false;
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

// A pulse timer that cannot start turns the guide output off again and reports the start failure; when that off
// fails too (std or not), the failure is kept and the camera stays connected until a Disconnect stops the output.
TEST_CASE("Player One Camera Driver - a pulse timer that cannot start turns the output off or keeps the failure",
          "[playerone][camera][unit]") {
    for (const int off : {0, 1, 2}) {  // the off works, throws a std::exception, throws a non-standard exception
        CAPTURE(off);
        FakePlayerOneSDK sdk;
        sdk.set_has_st4_port(true);
        std::atomic<bool> fail_off{off != 0};
        sdk.before_call = [&, off](const std::string& call) {
            if (call != "pulse_guide_off" || !fail_off.load()) return;
            if (off == 2) throw 42;
            throw std::runtime_error("scripted pulse-off failure");
        };
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        alpacacore::vendor::playerone::seams_for_testing(*driver).pulse_spawn.set(
            [](std::function<void()>) -> std::thread {
                throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
            });

        const std::string message = message_of([&] { driver->pulse_guide(1, 100); });
        if (off == 0) {
            CHECK(message.find("Could not start Player One pulse timer") == 0);
            CHECK_FALSE(driver->get_is_pulse_guiding());
            CHECK(sdk.pulse_off_count() == 1);
        } else {
            CHECK(message.find("guide output could not be stopped") != std::string::npos);
            require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); },
                                 alpacacore::AlpacaError::DriverException);
            require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
            CHECK(driver->get_connected());
            fail_off = false;
        }
        driver->set_connected(false);
        CHECK_FALSE(driver->get_connected());
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

TEST_CASE("Player One Camera Driver - AbortExposure during the download is InvalidOperation",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    CHECK(message_of([&] { driver->abort_exposure(); }) ==
          "AbortExposure is not possible while the image is being downloaded");
    CHECK(sdk.stop_count() == 0);
    sdk.set_hold_image_data(false);
    CHECK(exposure_outcome(*driver).empty());
    driver->set_connected(false);
}

// After a bin change the body stops the camera and writes the format again; a stop or a format write that fails is
// logged and the exposure goes on when the camera reads back the format.
TEST_CASE("Player One Camera Driver - a failed pre-exposure stop or format write still exposes",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_frame_data(std::vector<std::uint8_t>(8 * 4 * 2, 0));
    std::atomic<bool> fail_setup{false};
    sdk.before_call = [&](const std::string& call) {
        if (fail_setup.load() && (call == "stop_exposure" || call == "set_image_format")) {
            throw std::runtime_error("scripted " + call + " failure");
        }
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    fail_setup = true;
    driver->start_exposure(0.001, true);
    const std::string outcome = exposure_outcome(*driver);
    fail_setup = false;
    CHECK(outcome.empty());
    CHECK(driver->get_image_array().width == 8);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - a format the camera does not apply after a bin change fails the exposure",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    sdk.set_returned_format(PlayerOneImageFormat::Raw8);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver) ==
          "Camera returned invalid image data: camera did not apply the requested pixel format");
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

// The ROI readbacks after an ROI change are best effort: a failure (std or not) keeps the requested ROI.
TEST_CASE("Player One Camera Driver - failed ROI readbacks keep the requested ROI", "[playerone][camera][unit]") {
    for (const bool non_standard : {false, true}) {
        CAPTURE(non_standard);
        FakePlayerOneSDK sdk;
        sdk.set_frame_data(std::vector<std::uint8_t>(8 * 4 * 2, 0));
        std::atomic<bool> fail_size{false};
        std::atomic<bool> fail_start{false};
        sdk.before_call = [&, non_standard](const std::string& call) {
            std::atomic<bool>* armed = call == "get_image_size"        ? &fail_size
                                       : call == "get_image_start_pos" ? &fail_start
                                                                       : nullptr;
            if (armed == nullptr || !armed->exchange(false)) return;
            if (non_standard) throw 42;
            throw std::runtime_error("scripted " + call + " failure");
        };
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        driver->set_num_x(8);
        driver->set_num_y(4);
        driver->set_start_x(4);
        fail_size = true;
        fail_start = true;
        driver->start_exposure(0.001, true);
        CHECK(exposure_outcome(*driver).empty());
        CHECK_FALSE(fail_size.load());
        CHECK_FALSE(fail_start.load());
        CHECK(driver->get_start_x() == 4);
        CHECK(driver->get_image_array().width == 8);
        driver->set_connected(false);
    }
}

TEST_CASE("Player One Camera Driver - an ROI start the camera moved off the sensor fails the exposure",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_x(8);
    driver->set_start_x(4);
    sdk.set_returned_start(12, 0);  // 12 + 8 is past the 16 px sensor
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver) ==
          "Camera returned invalid image data: camera applied an ROI start outside the binned sensor bounds");
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

TEST_CASE("Player One Camera Driver - a non-standard SDK exception fails the exposure", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    std::atomic<bool> fail_size{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "get_image_size" && fail_size.exchange(false)) throw 42;
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    fail_size = true;
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver) == "Player One exposure failed with a non-standard SDK error");
    CHECK(sdk.stop_count() == 1);  // the body stopped the SDK exposure it started
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).empty());
    driver->set_connected(false);
}

// A body that fails with the SDK exposure still running tries to stop it; when that stop throws (here a non-standard
// exception) the exposure stays marked running, and the next StartExposure retries the stop first and refuses while
// it fails.
TEST_CASE("Player One Camera Driver - StartExposure retries the stop a failed exposure left running",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    std::atomic<bool> fail_stop{true};
    sdk.before_call = [&](const std::string& call) {
        if (call == "stop_exposure" && fail_stop.load()) throw 42;
    };
    sdk.set_readiness_error(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).find("Player One readiness check failed") == 0);

    CHECK(message_of([&] { driver->start_exposure(0.001, true); }) == "Player One could not stop the camera exposure");
    CHECK(sdk.exposure_start_count() == 1);
    fail_stop = false;
    sdk.set_readiness_error(false);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).empty());
    CHECK(sdk.exposure_start_count() == 2);
    driver->set_connected(false);
}

// A destructor whose disconnect fails (the SDK stop keeps failing) forces the camera closed; a close that throws
// there, std or not, is logged and the destruction ends.
TEST_CASE("Player One Camera Driver - destruction survives a forced close that throws",
          "[playerone][camera][unit][taskclock]") {
    for (const bool non_standard : {false, true}) {
        CAPTURE(non_standard);
        FakePlayerOneSDK sdk;
        sdk.set_image_ready(false);
        sdk.set_stop_failure(true);
        std::atomic<int> closes{0};
        sdk.before_call = [&, non_standard](const std::string& call) {
            if (call != "close_camera") return;
            ++closes;
            if (non_standard) throw 42;
            throw std::runtime_error("scripted close failure");
        };
        alpacacore::test::FakeTaskClock clock;
        auto driver = make_clocked_driver(sdk, clock);
        driver->start_exposure(1.0, true);
        REQUIRE(clock.wait_for_wait_count(1, 5s));  // the readiness poll
        REQUIRE_NOTHROW(driver.reset());
        CHECK(closes.load() == 1);
        CHECK(sdk.close_count() == 0);  // the close threw before the fake counted it
    }
}

// ---- #2959: the mutants a Mull run left alive ----

namespace {

// Holds the connection task at its entry log line, before it calls set_connected(true).
struct HeldConnectEntry {
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink{alpacacore::logging::LogLevel::Trace,
                                       [this](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       }};
};

}  // namespace

// Falsified by: playerone_camera_driver.cpp:125 `bit_depth > 8` becomes `>=` (an 8-bit sensor connects in RAW16);
// also :128 the RAW8 support check reads false (a camera without RAW16 takes its first format, RGB24).
TEST_CASE("Player One Camera Driver - an 8-bit sensor and a camera without RAW16 connect in RAW8",
          "[playerone][camera][unit]") {
    using alpacacore::vendor::playerone::PlayerOneImageFormat;
    FakePlayerOneSDK sdk;
    sdk.set_bit_depth(8);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(sdk.get_image_format(17) == PlayerOneImageFormat::Raw8);
    driver->set_connected(false);

    sdk.set_bit_depth(16);
    sdk.set_supported_formats({PlayerOneImageFormat::Rgb24, PlayerOneImageFormat::Raw8});
    driver->set_connected(true);
    CHECK(sdk.get_image_format(17) == PlayerOneImageFormat::Raw8);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:172 the destructor's `stop_error.empty()` reads true (a failed stop is
// not logged); also reads false (every destruction logs the stop error).
TEST_CASE("Player One Camera Driver - destruction logs a failed exposure stop and only that",
          "[playerone][camera][unit]") {
    std::mutex mutex;
    int stop_warnings = 0;
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.find("Error stopping the exposure during destruction") == std::string_view::npos) {
                return;
            }
            std::lock_guard<std::mutex> lock(mutex);
            ++stop_warnings;
        });
    const auto warnings = [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return stop_warnings;
    };
    {
        FakePlayerOneSDK sdk;
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
    }
    CHECK(warnings() == 0);
    {
        FakePlayerOneSDK sdk;
        sdk.set_hold_image_data(true);
        sdk.set_stop_failure(true);
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk, std::chrono::milliseconds(80));
        driver->set_connected(true);
        driver->start_exposure(0.001, true);
        REQUIRE(wait_until([&] { return sdk.image_data_started(); }));
    }
    CHECK(warnings() == 1);
}

// Falsified by: playerone_camera_driver.cpp:204 `serial_number.empty()` reads true (UniqueID never takes the serial
// form); also reads false (a camera with no serial reads "PLAYERONE_SN_").
TEST_CASE("Player One Camera Driver - UniqueID is the serial form and the device number without a serial",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    alpacacore::vendor::playerone::PlayerOneCameraInfo info;
    info.camera_id = 23;
    info.name = "Listed Camera";
    sdk.add_listed_camera(info, {});
    CHECK(alpacacore::vendor::playerone::create_playerone_camera(4, 0, sdk)->get_unique_id() == "PLAYERONE_SN_fake-17");
    CHECK(alpacacore::vendor::playerone::create_playerone_camera(4, 1, sdk)->get_unique_id() == "PLAYERONE_4");
    // A Disconnect of a camera that never connected is a no-op: the identity read at construction stays.
    // Falsified by: playerone_camera_driver.cpp:303 the idempotency check reads `link_.reason().empty()` as false.
    auto never_connected = alpacacore::vendor::playerone::create_playerone_camera(4, 0, sdk);
    never_connected->set_connected(false);
    CHECK(never_connected->get_unique_id() == "PLAYERONE_SN_fake-17");
}

// Falsified by: playerone_camera_driver.cpp:248 the Disconnect's `session_.fail(exposure_stop_error)` is removed
// (after a refused Disconnect, ImageReady reads false instead of raising the stop failure).
TEST_CASE("Player One Camera Driver - ImageReady raises the stop failure of a refused Disconnect at once",
          "[playerone][camera][unit][taskclock]") {
    FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(1.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the readiness poll
    sdk.set_stop_failure(true);
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { static_cast<void>(driver->get_image_ready()); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find("could not stop the camera exposure") != std::string::npos);
    sdk.set_stop_failure(false);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:272 record_disconnect_if_connect_in_flight() is passed false (a sync
// Disconnect of a connected camera is only recorded, and the camera stays connected until the connect task ends).
TEST_CASE("Player One Camera Driver - a sync Disconnect while a connect task is held tears down at once",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    HeldConnectEntry entry;
    driver->connect();
    REQUIRE(entry.held.wait_entered());
    driver->set_connected(false);
    const bool connected_on_return = driver->get_connected();
    const int closes_on_return = sdk.close_count();
    entry.held.release();
    CHECK(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(connected_on_return);
    CHECK(closes_on_return == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == 1);
}

// Falsified by: playerone_camera_driver.cpp:275 consume_pending_disconnect() is passed true (a held connect of a
// disconnected camera opens it before the recorded Disconnect runs).
TEST_CASE("Player One Camera Driver - a Disconnect recorded against a held connect wins", "[playerone][camera][unit]") {
    for (const bool connected_before : {false, true}) {
        CAPTURE(connected_before);
        FakePlayerOneSDK sdk;
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        if (connected_before) driver->set_connected(true);
        {
            HeldConnectEntry entry;
            driver->connect();
            REQUIRE(entry.held.wait_entered());
            driver->disconnect();
            entry.held.release();
            CHECK(wait_until([&] { return !driver->get_connecting(); }));
        }
        CHECK_FALSE(driver->get_connected());
        CHECK(sdk.open_count() == (connected_before ? 1 : 0));
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

// Falsified by: playerone_camera_driver.cpp:305 `cameras.empty()` reads false (a connect with no cameras throws
// InvalidValue "Camera index out of range").
TEST_CASE("Player One Camera Driver - a connect with no cameras is NotConnected", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_no_cameras(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::NotConnected);
    CHECK(message == "No Player One cameras detected");
}

// Falsified by: playerone_camera_driver.cpp:360 `format_verified` assigned true (a connect whose format readback
// differs connects).
TEST_CASE("Player One Camera Driver - a connect whose format readback differs fails and closes",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_returned_format(alpacacore::vendor::playerone::PlayerOneImageFormat::Raw8);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Unable to configure a supported Player One image format");
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.open_count() == sdk.close_count());
}

// Falsified by: playerone_camera_driver.cpp:414 `max_width / bin` becomes `*` (also :415 `max_height / bin`); :416
// `w <= 0` becomes `<` (also `h <= 0`); :417 `binned_width - w` becomes `+` (also :418 `binned_height - h`): a
// connect accepts that geometry readback.
TEST_CASE("Player One Camera Driver - a connect refuses each invalid geometry readback", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    std::atomic<bool> refuse_bin{false};
    sdk.before_call = [&](const std::string& call) {
        if (call == "set_image_bin" && refuse_bin.load()) throw std::runtime_error("scripted bin failure");
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    const auto refused = [&](int w, int h, int sx, int sy) {
        CAPTURE(w, h, sx, sy);
        sdk.set_returned_size(w, h);
        sdk.set_returned_start(sx, sy);
        require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(driver->get_connected());
    };
    refused(0, 8, 0, 0);
    refused(16, 0, 0, 0);
    refused(16, 8, 12, 0);
    refused(16, 8, 0, 1);
    // The camera keeps bin 2 from before; the connect's bin 1 write fails. 16x8 binned by 2 is 8x4.
    sdk.open_camera(17);
    sdk.set_image_bin(17, 2);
    sdk.close_camera(17);
    refuse_bin.store(true);
    refused(16, 4, 0, 0);
    refused(8, 8, 0, 0);
    CHECK(sdk.open_count() == sdk.close_count());
}

// Falsified by: playerone_camera_driver.cpp:428 `info.name.empty()` reads false (an empty name at connect replaces
// the cached one and Name reads "Player One Camera").
TEST_CASE("Player One Camera Driver - an empty camera name at connect keeps the cached Name",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_name("Ceres-M");
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    REQUIRE(driver->get_name() == "Player One Ceres-M");
    sdk.set_camera_name("");
    driver->set_connected(true);
    CHECK(driver->get_name() == "Player One Ceres-M");
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:461 `camera_id >= 0` becomes `>` (also :467 `close_id >= 0`): a camera
// whose SDK id is 0 stays open after Disconnect.
TEST_CASE("Player One Camera Driver - a camera with SDK id 0 is closed on Disconnect", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_connected(false);
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.close_count() == 1);
    CHECK(sdk.open_refs(0) == 0);
}

// Falsified by: playerone_camera_driver.cpp:576 get_ccd_temperature()'s ensure_connected() is removed (also :665 in
// get_gain()): a disconnected read says "Camera ID not available".
TEST_CASE("Player One Camera Driver - a disconnected CCDTemperature or Gain read says Camera not connected",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    CHECK(message_of([&] { (void)driver->get_ccd_temperature(); }) == "Camera not connected");
    CHECK(message_of([&] { (void)driver->get_gain(); }) == "Camera not connected");
}

// Falsified by: playerone_camera_driver.cpp:577 the SDK temperature read is replaced by 42 (also by 0); :635
// `exposure_max_us / 1'000'000.0` becomes `*` (also :644 for exposure_min_us); :852 `sensor_model.empty()` reads
// true (SensorName reads "").
TEST_CASE("Player One Camera Driver - a connected camera reads CCDTemperature and SensorName and the exposure range",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_ccd_temperature() == -5.0);
    CHECK(driver->get_sensor_name() == "FakeSensor");
    CHECK(driver->get_exposure_max() == Catch::Approx(10.0));
    CHECK(driver->get_exposure_min() == Catch::Approx(1e-6));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:606 `pct < 0` becomes `>=` (50 % reads 0); :606 the low clamp assigns 1
// (-3 % reads 1); :607 the high clamp assigns 101 (150 % reads 101).
TEST_CASE("Player One Camera Driver - CoolerPower is the SDK percent clamped to 0..100", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    sdk.set_cooler_power(50);
    CHECK(driver->get_cooler_power() == 50.0);
    sdk.set_cooler_power(-3);
    CHECK(driver->get_cooler_power() == 0.0);
    sdk.set_cooler_power(150);
    CHECK(driver->get_cooler_power() == 100.0);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:680 `gain < gain_min` becomes `<=` (Gain 0 is refused); :680 `gain >
// gain_max` becomes `>=` (Gain 100 is refused); :798 `offset < offset_min` becomes `<=` (Offset 0 is refused).
TEST_CASE("Player One Camera Driver - Gain and Offset accept the ends of their range", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_gain(0);
    CHECK(driver->get_gain() == 0);
    driver->set_gain(100);
    CHECK(driver->get_gain() == 100);
    CHECK_NOTHROW(driver->set_offset(0));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:879 `temperature < target_temp_min` becomes `<=` (-50 is refused); :880
// `temperature > target_temp_max` becomes `>=` (20 is refused); :881 `temperature < INT_MIN` becomes `<=` (with caps
// past the int range, INT_MIN is refused).
TEST_CASE("Player One Camera Driver - SetCCDTemperature accepts the ends of the camera's range",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);  // -50..20
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_set_ccd_temperature(-50.0);
    CHECK(driver->get_set_ccd_temperature() == -50.0);
    driver->set_set_ccd_temperature(20.0);
    CHECK(driver->get_set_ccd_temperature() == 20.0);
    driver->set_connected(false);

    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_min = -3'000'000'000L; });
    driver->set_connected(true);
    const auto int_min = std::numeric_limits<int>::min();
    driver->set_set_ccd_temperature(static_cast<double>(int_min));
    CHECK(driver->get_set_ccd_temperature() == static_cast<double>(int_min));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:882 `temperature > INT_MAX` becomes `>=` (with caps past the int range,
// INT_MAX is refused); :882 the INT_MAX read is replaced by 42 (also by 0): a setpoint above that is refused.
TEST_CASE("Player One Camera Driver - SetCCDTemperature accepts INT_MAX when the camera's range goes past it",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_max = 3'000'000'000L; });
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    const auto int_max = std::numeric_limits<int>::max();
    driver->set_set_ccd_temperature(static_cast<double>(int_max));
    CHECK(driver->get_set_ccd_temperature() == static_cast<double>(int_max));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:946 AbortExposure's `sdk_exposure_started_ = false` assigns true (the
// cancelled exposure body stops the SDK exposure a second time).
TEST_CASE("Player One Camera Driver - AbortExposure stops the SDK exposure once", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    const int stops_before = sdk.stop_count();
    driver->abort_exposure();
    CHECK(sdk.stop_count() == stops_before + 1);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:995 `camera_id < 0` becomes `<=` (PulseGuide on SDK id 0 says "Camera ID
// not available"); :1089 the exposure's `id = camera_info_.camera_id` assigns 42 (the exposure runs on id 42).
TEST_CASE("Player One Camera Driver - a camera with SDK id 0 pulse guides and exposes on that id",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    sdk.set_camera_id(0);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK_NOTHROW(driver->pulse_guide(1, 1));
    CHECK(wait_until([&] { return sdk.pulse_off_count() == 1; }));
    CHECK(sdk.last_pulse_direction() == PlayerOneGuideDirection::South);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).empty());
    CHECK(sdk.exposure_camera_id() == 0);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1144 `format_dirty_ = false` assigns true (every later exposure writes the
// bin again); :1198 `roi_dirty_ = false` assigns true (every later exposure writes the ROI size again).
TEST_CASE("Player One Camera Driver - a second exposure with the same settings writes no bin or ROI",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    std::atomic<int> bin_writes{0};
    sdk.before_call = [&](const std::string& call) {
        if (call == "set_image_bin") ++bin_writes;
    };
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->start_exposure(0.001, true);
    REQUIRE(exposure_outcome(*driver).empty());
    const int bins = bin_writes.load();
    const int sizes = sdk.image_size_set_count();
    driver->start_exposure(0.001, true);
    REQUIRE(exposure_outcome(*driver).empty());
    CHECK(bin_writes.load() == bins);
    CHECK(sdk.image_size_set_count() == sizes);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1152 `sdk_w <= 0` becomes `<` (NumX 3 pushes width 0; also :1153 `sdk_h
// <= 0` for NumY 1 and height 0); :1152 the fallback width assigns 5 (also :1153 the fallback height assigns 3).
TEST_CASE("Player One Camera Driver - a frame below the SDK alignment pushes the 4 x 2 minimum",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_x(3);
    driver->set_num_y(1);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).empty());
    CHECK(sdk.last_set_image_size() == std::pair{4, 2});
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1186 `sensor_width / active_bin` becomes `*` (at bin 2 a start readback
// past the binned width passes; also :1187 for the height); :1187 `- sdk_h` becomes `+` (a start readback past the
// sensor height passes): the exposure then fails on the frame size instead.
TEST_CASE("Player One Camera Driver - a start readback outside the binned sensor fails the exposure",
          "[playerone][camera][unit]") {
    struct Scenario {
        int bin;
        int start_x;
        int start_y;
    };
    for (const auto& [bin, start_x, start_y] : {Scenario{1, 0, 5}, Scenario{2, 4, 0}, Scenario{2, 0, 2}}) {
        CAPTURE(bin, start_x, start_y);
        FakePlayerOneSDK sdk;
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        if (bin == 1) {
            driver->set_num_x(12);  // makes the ROI dirty, so the exposure reads the start back
        } else {
            driver->set_bin_x(bin);
        }
        sdk.set_returned_start(start_x, start_y);
        driver->start_exposure(0.001, true);
        CHECK(exposure_outcome(*driver) ==
              "Camera returned invalid image data: camera applied an ROI start outside the binned sensor bounds");
        driver->set_connected(false);
    }
}

// Falsified by: playerone_camera_driver.cpp:1226 `sensor_width / active_bin` becomes `*` (at bin 2 a 12-wide frame
// passes; also :1227 for a 6-high frame); :1226 `- sdk_start_x` becomes `+` (a frame past the sensor width from start
// 4 passes).
TEST_CASE("Player One Camera Driver - a frame size readback past the binned sensor fails the exposure",
          "[playerone][camera][unit]") {
    const std::string exceeds = "Camera returned invalid image data: frame dimensions exceed the binned sensor bounds";
    {
        FakePlayerOneSDK sdk;
        auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
        driver->set_connected(true);
        driver->set_bin_x(2);  // 8 x 4
        driver->start_exposure(0.001, true);
        REQUIRE(exposure_outcome(*driver).empty());
        for (const auto& [width, height] : {std::pair{12, 4}, std::pair{8, 6}}) {
            CAPTURE(width, height);
            sdk.set_returned_size(width, height);
            driver->start_exposure(0.001, true);
            CHECK(exposure_outcome(*driver) == exceeds);
        }
        driver->set_connected(false);
    }
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_x(8);
    driver->set_start_x(4);
    driver->start_exposure(0.001, true);
    REQUIRE(exposure_outcome(*driver).empty());
    sdk.set_returned_size(14, 8);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver) == exceeds);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1227 `- sdk_start_y` becomes `+` (a frame past the sensor height from
// start 2 passes).
TEST_CASE("Player One Camera Driver - a frame height readback past the sensor from StartY fails the exposure",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_num_y(4);
    driver->set_start_y(2);
    driver->start_exposure(0.001, true);
    REQUIRE(exposure_outcome(*driver).empty());
    sdk.set_returned_size(16, 7);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver) ==
          "Camera returned invalid image data: frame dimensions exceed the binned sensor bounds");
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1401 `max_width / bin` becomes `*` (at bin 2 StartExposure accepts NumX 12
// on an 8-wide binned sensor).
TEST_CASE("Player One Camera Driver - StartExposure refuses a NumX past the binned sensor width",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(12);
    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1401 `max_height / bin` becomes `*` (at bin 2 StartExposure accepts NumY 6
// on a 4-high binned sensor).
TEST_CASE("Player One Camera Driver - StartExposure refuses a NumY past the binned sensor height",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_y(6);
    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.exposure_start_count() == 0);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1413 `camera_id < 0` becomes `<=` (CCDTemperature on SDK id 0 says
// "Camera ID not available").
TEST_CASE("Player One Camera Driver - a camera with SDK id 0 reads CCDTemperature", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    CHECK(driver->get_ccd_temperature() == -5.0);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1430 `*target_c < caps.target_temp_min` becomes `<=` (a setpoint equal to
// the camera's minimum is not restored on reconnect).
TEST_CASE("Player One Camera Driver - a reconnect restores a setpoint at the camera's minimum",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_set_ccd_temperature(-30.0);
    driver->set_connected(false);
    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_min = -30; });
    const int target_writes = sdk.target_writes();
    driver->set_connected(true);
    CHECK(sdk.target_writes() == target_writes + 1);
    CHECK(driver->get_set_ccd_temperature() == Catch::Approx(-30.0));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1430 `*target_c > caps.target_temp_max` becomes `>=` (a setpoint equal to
// the camera's maximum is not restored on reconnect).
TEST_CASE("Player One Camera Driver - a reconnect restores a setpoint at the camera's maximum",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_temperature_control_available(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_set_ccd_temperature(10.0);
    driver->set_connected(false);
    sdk.update_caps([](FakePlayerOneSDK::ConfigCaps& caps) { caps.target_temp_max = 10; });
    const int target_writes = sdk.target_writes();
    driver->set_connected(true);
    CHECK(sdk.target_writes() == target_writes + 1);
    CHECK(driver->get_set_ccd_temperature() == Catch::Approx(10.0));
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1483 `percent < heater_power_min` becomes `<=` (SetHeaterPower 0 is
// InvalidValue; also :1496 for SetFanPower 0); :1483 `percent > heater_power_max` becomes `>=` (SetHeaterPower 100 is
// InvalidValue; also :1496 for SetFanPower 100).
TEST_CASE("Player One Camera Driver - heater and fan actions accept 0 and 100", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    for (const std::string percent : {"100", "0"}) {
        CAPTURE(percent);
        CHECK(driver->action("SetHeaterPower", percent) == "");
        CHECK(driver->action("GetHeaterPower", "") == percent);
        CHECK(driver->action("SetFanPower", percent) == "");
        CHECK(driver->action("GetFanPower", "") == percent);
    }
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1520 `camera_id < 0` becomes `<=` (on SDK id 0 StartExposure skips the
// retry of the stop a failed exposure left running and starts a second exposure).
TEST_CASE("Player One Camera Driver - a camera with SDK id 0 retries the stop a failed exposure left running",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    sdk.set_stop_failure(true);
    sdk.set_readiness_error(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    CHECK(exposure_outcome(*driver).find("Player One readiness check failed") == 0);

    require_alpaca_error([&] { driver->start_exposure(0.001, true); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.exposure_start_count() == 1);
    sdk.set_stop_failure(false);
    sdk.set_readiness_error(false);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1526 the Disconnect's `sdk_exposure_started_ = false` after a stop assigns
// true (the cancelled exposure body stops the SDK exposure a second time).
TEST_CASE("Player One Camera Driver - Disconnect stops a running SDK exposure once", "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));
    const int stops_before = sdk.stop_count();
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(sdk.stop_count() == stops_before + 1);
}

// Falsified by: playerone_camera_driver.cpp:1544 the retried pulse-off's `camera_id = camera_info_.camera_id` assigns
// 42 (the off goes to camera 42); :1566 `pulse_guiding_.store(false)` is removed (IsPulseGuiding stays true) and :1567
// `pulse_guide_failure_.clear()` is removed (IsPulseGuiding keeps raising the old failure), seen when the Disconnect
// is still refused because the exposure stop failed.
TEST_CASE("Player One Camera Driver - a Disconnect refused by the exposure stop still clears a retried pulse-off",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    sdk.set_pulse_off_failure(true);
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->pulse_guide(0, 1);
    REQUIRE(wait_until([&] {
        return alpacacore::test::error_code_of([&] { (void)driver->get_is_pulse_guiding(); }) ==
               alpacacore::AlpacaError::DriverException;
    }));
    driver->start_exposure(10.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() == 1; }));

    sdk.set_stop_failure(true);
    sdk.set_pulse_off_failure(false);
    require_alpaca_error([&] { driver->set_connected(false); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected());
    CHECK(sdk.pulse_off_camera_id() == 17);
    bool guiding = true;
    CHECK_NOTHROW(guiding = driver->get_is_pulse_guiding());
    CHECK_FALSE(guiding);

    sdk.set_stop_failure(false);
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: playerone_camera_driver.cpp:1583 `camera_id >= 0` becomes `>` (a destruction whose Disconnect fails
// leaves a camera with SDK id 0 open).
TEST_CASE("Player One Camera Driver - destruction force-closes a camera with SDK id 0",
          "[playerone][camera][unit][taskclock]") {
    FakePlayerOneSDK sdk;
    sdk.set_camera_id(0);
    sdk.set_image_ready(false);
    sdk.set_stop_failure(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(1.0, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the readiness poll
    REQUIRE_NOTHROW(driver.reset());
    CHECK(sdk.close_count() == 1);
    CHECK(sdk.open_refs(0) == 0);
}

// Falsified by: playerone_camera_driver.cpp:1629 `w - (w % 4)` becomes `+` (an 18-wide sensor at bin 2 reads NumX 10,
// not 8); :1630 `h - (h % 2)` becomes `+` (NumY 6, not 4) and its `%` becomes `/` (NumY 3).
TEST_CASE("Player One Camera Driver - a bin change aligns NumX to 4 and NumY to 2 on the binned sensor",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    sdk.set_sensor_size(18, 10);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->set_bin_x(2);
    CHECK(driver->get_num_x() == 8);
    CHECK(driver->get_num_y() == 4);
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp:1634 the bin change's `roi_dirty_ = true` assigns false (the next exposure
// pushes no frame size to the camera).
TEST_CASE("Player One Camera Driver - the exposure after a bin change pushes the binned frame size",
          "[playerone][camera][unit]") {
    FakePlayerOneSDK sdk;
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    const int sizes = sdk.image_size_set_count();
    driver->set_bin_x(2);
    driver->start_exposure(0.001, true);
    REQUIRE(exposure_outcome(*driver).empty());
    CHECK(sdk.image_size_set_count() == sizes + 1);
    CHECK(sdk.last_set_image_size() == std::pair{8, 4});
    driver->set_connected(false);
}

// --- Decision 0009: a pulled camera is a lost link (issue #3254) ----------------------------------------------------

namespace {

std::string not_connected_text(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        return e.what();
    }
    FAIL("expected NotConnected");
    return {};
}

}  // namespace

// Rig evidence (#2717, 2026-11-28): after a bare USB pull the SDK answers POA_TEMPERATURE with -300 and POA_OK.
TEST_CASE("Player One Camera Driver - a -300 CCDTemperature is a lost link, never a reading (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    using alpacacore::vendor::playerone::consume_link_lost_at_for_testing;
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());
    sdk.set_temperature(-273.15);  // absolute zero itself is still a reading
    CHECK(driver->get_ccd_temperature() == -273.15);

    clock.advance(1s);
    const auto lost_at = clock.now();
    sdk.set_temperature(-300.0);
    const std::string reason = not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    CHECK(reason.find("-300") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault() == reason);
    CHECK(not_connected_text([&] { (void)driver->get_camera_state(); }) == reason);
    CHECK(sdk.close_count() == 1);  // the dead handle is closed at the loss
    alpacacore::test::check_camera_static_reads_not_connected(*driver);

    clock.advance(5s);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);  // stamped once
    CHECK(sdk.close_count() == 1);

    sdk.set_temperature(-5.0);
    driver->set_connected(true);  // the relink reopens the camera and clears the reason
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_ccd_temperature() == -5.0);
    CHECK(sdk.open_count() == 2);
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

TEST_CASE("Player One Camera Driver - a removal code on a device call is a lost link; the next Connect clears it",
          "[playerone][camera][unit][link][issue3254]") {
    using alpacacore::vendor::playerone::consume_link_lost_at_for_testing;
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    sdk.set_device_gone(true);
    const std::string reason = not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    CHECK(reason.find("device not found") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(sdk.close_count() == 1);

    sdk.set_device_gone(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // the Connect consumed the stamp
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

// A pulse whose turn-off meets the pulled camera keeps a failure that refuses a Disconnect of a connected camera; a
// Disconnect of the lost camera must still complete (decision 0009 rule 4).
TEST_CASE("Player One Camera Driver - a Disconnect of a camera lost during a pulse completes (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    sdk.set_temperature(-300.0);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });

    // The Disconnect cancels the pulse wait; its turn-off meets the closed camera and fails.
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.open_count() == sdk.close_count());
}

// A loss while an exposure body is inside the SDK fails the exposure with the loss reason and keeps the open until the
// body is out; the next Connect joins the failed body, closes the old open and reopens (decision 0009 rule 3).
// Falsified by: playerone_camera_driver.cpp:1466 `if (!session_.busy())` becomes `if (true)` (the open closes under the
// body); :278 the relink `session_.disconnect_and_join();` is deleted (the loss failure survives the relink).
TEST_CASE("Player One Camera Driver - a loss during an exposure fails it and the relink joins the body (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_hold_image_data(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));

    sdk.set_temperature(-300.0);
    const std::string reason = not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    CHECK(reason.find("-300") != std::string::npos);
    try {
        (void)driver->get_image_ready();
        FAIL("ImageReady must raise the loss reason");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find(reason) != std::string::npos);
    }
    CHECK(sdk.close_count() == 0);  // the body is still inside the SDK: its open stays

    sdk.set_hold_image_data(false);
    REQUIRE(wait_until([&] { return sdk.image_data_finished(); }));
    sdk.set_temperature(-5.0);
    driver->set_connected(true);  // joins the failed body, closes the old open, reopens
    REQUIRE(driver->get_connected());
    CHECK(sdk.close_count() == 1);
    CHECK(sdk.open_count() == 2);
    CHECK_FALSE(driver->get_image_ready());  // the loss failure went with the joined body
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

// The loss fails the exposure in flight: a body still polling for the frame is cancelled and stops the SDK exposure,
// while its open stays until the next Connect.
// Falsified by: playerone_camera_driver.cpp:1465 the line `session_.fail(reason);` is deleted (the body is never
// cancelled, so no SDK stop follows the loss).
TEST_CASE("Player One Camera Driver - a loss during an exposure cancels a body polling for the frame (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() > 0; }));

    sdk.set_temperature(-300.0);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    // the cancelled body stopped the SDK exposure
    CHECK(wait_until([&] { return sdk.stop_count() == 1; }, std::chrono::seconds(1)));
    CHECK(sdk.close_count() == 0);

    sdk.set_temperature(-5.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(sdk.close_count() == 1);
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

// The lost camera's exposure stop can fail, and the SDK exposure then stays marked as running. The Disconnect must not
// retry that stop on a closed link: its failure would refuse the Disconnect.
// Falsified by: playerone_camera_driver.cpp:1677 stop_sdk_exposure_locked() losing its `!link_.is_open()` check.
TEST_CASE("Player One Camera Driver - a Disconnect of a camera lost during an exposure sends no SDK stop (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() > 0; }));

    sdk.set_stop_failure(true);
    sdk.set_temperature(-300.0);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    REQUIRE(wait_until([&] { return sdk.stop_count() == 1; }));  // the cancelled body's own stop, which fails

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.stop_count() == 1);
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.open_count() == sdk.close_count());
}

// A loss while the exposure body runs leaves the camera open for that body; the destructor closes it.
// Falsified by: playerone_camera_driver.cpp:178 the destructor losing its `|| !link_.reason().empty()` check.
TEST_CASE("Player One Camera Driver - destruction closes a camera lost during an exposure (#3254)",
          "[playerone][camera][unit][link][issue3254]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.exposure_start_count() > 0; }));

    sdk.set_temperature(-300.0);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });
    REQUIRE(sdk.close_count() == 0);
    driver.reset();
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.close_count() == 1);
}

// --- Decision 0009: a forgotten camera id is a lost link (issue #3639) ---------------------------------------------

// Rig evidence (#3639, Uranus-C PRO and Ceres 462M, SDK 3.11.0, 2026-12-13): once anything re-enumerates after a pull
// (the attachedcameras lister, another device's Connect), every call on the old id answers POA_ERROR_INVALID_ID, which
// the wrapper reports as NotConnected. A call outside with_camera() must lose the link as one inside it does.
// Falsified by: playerone_camera_driver.cpp set_gain(), get_offset(), set_offset(), get_electrons_per_adu() or
// pulse_guide() calling sdk_ directly again instead of through on_camera_locked() (that row stays Connected), or
// get_electrons_per_adu() dropping its `if (util::is_link_loss(e)) throw;` (PropertyNotImplemented).
TEST_CASE("Player One Camera Driver - a call outside with_camera on a forgotten camera id is a lost link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    struct Row {
        const char* name;
        std::function<void(alpacacore::CameraDriver&)> call;
    };
    const std::vector<Row> rows = {
        {"Gain write", [](alpacacore::CameraDriver& d) { d.set_gain(10); }},
        {"Offset read", [](alpacacore::CameraDriver& d) { (void)d.get_offset(); }},
        {"Offset write", [](alpacacore::CameraDriver& d) { d.set_offset(2); }},
        {"ElectronsPerADU", [](alpacacore::CameraDriver& d) { (void)d.get_electrons_per_adu(); }},
        {"PulseGuide", [](alpacacore::CameraDriver& d) { d.pulse_guide(0, 100); }},
    };
    for (const auto& row : rows) {
        INFO(row.name);
        alpacacore::test::FakePlayerOneSDK sdk;
        sdk.set_has_st4_port(true);
        sdk.set_egain(1.5);
        alpacacore::test::FakeTaskClock clock;
        auto driver = make_clocked_driver(sdk, clock);

        sdk.set_id_forgotten(true);
        const std::string reason = not_connected_text([&] { row.call(*driver); });
        CHECK(reason.find("invalid camera id") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_device_state().empty());
        CHECK(driver->get_link_fault() == reason);
        CHECK(sdk.close_count() == 1);  // the dead open is closed at the loss

        sdk.set_id_forgotten(false);
        driver->set_connected(true);  // the relink reopens the camera and clears the reason
        REQUIRE(driver->get_connected());
        CHECK(driver->get_link_fault().empty());
        driver->set_connected(false);
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

// Issue #3688 (rig, Ceres 462M, 2026-12-20): a camera pulled and plugged back in while idle is known to the SDK
// again, so a call on the old open answers a generic error, not a NotConnected. The wrapper's sysfs check finds the
// USB device renumbered, and the failure is the lost link.
// Falsified by: playerone_camera_driver.cpp on_camera_locked() losing its replug_reason() step (the call throws
// DriverException and Connected stays true).
TEST_CASE("Player One Camera Driver - a failing call after a pull and replug no call saw is a lost link (#3688)",
          "[playerone][camera][unit][link][issue3688]") {
    struct Row {
        const char* name;
        std::function<void(alpacacore::CameraDriver&)> call;
    };
    const std::vector<Row> rows = {
        {"Gain write", [](alpacacore::CameraDriver& d) { d.set_gain(10); }},
        {"Offset read", [](alpacacore::CameraDriver& d) { (void)d.get_offset(); }},
        {"Offset write", [](alpacacore::CameraDriver& d) { d.set_offset(2); }},
        {"ElectronsPerADU", [](alpacacore::CameraDriver& d) { (void)d.get_electrons_per_adu(); }},
        {"PulseGuide", [](alpacacore::CameraDriver& d) { d.pulse_guide(0, 100); }},
    };
    for (const auto& row : rows) {
        INFO(row.name);
        alpacacore::test::FakePlayerOneSDK sdk;
        sdk.set_has_st4_port(true);
        sdk.set_egain(1.5);
        alpacacore::test::FakeTaskClock clock;
        auto driver = make_clocked_driver(sdk, clock);

        sdk.set_replugged(true);
        const std::string reason = not_connected_text([&] { row.call(*driver); });
        CHECK(reason.find("unplugged and plugged back in") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_device_state().empty());
        CHECK(driver->get_link_fault() == reason);
        CHECK(sdk.close_count() == 1);  // the dead open is closed at the loss

        sdk.set_replugged(false);
        driver->set_connected(true);  // only the client's Connect relinks
        REQUIRE(driver->get_connected());
        CHECK(driver->get_link_fault().empty());
        driver->set_connected(false);
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

// The exposure body's readiness poll meets the replugged camera's generic error: the link is lost, not kept as a
// readiness failure on a camera that still reads Connected.
// Falsified by: playerone_camera_driver.cpp the exposure body's outer catch losing its replug_reason() step (the
// exposure fails with DriverException and Connected stays true).
TEST_CASE("Player One Camera Driver - the exposure body after a pull and replug loses the link (#3688)",
          "[playerone][camera][unit][link][issue3688]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.image_ready_polls() > 0; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    sdk.set_replugged(true);
    clock.advance(50ms);  // the next readiness poll
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("unplugged and plugged back in") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == reason);
    CHECK(driver->get_device_state().empty());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_replugged(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
}

// The rig's shape (Ceres 462M, 2026-12-20): after the replug the old open answers Gain and StartExposure with
// success and readiness never turns true, so no SDK call fails and the exposure ends at its deadline. That frame
// that never came is where the replug is asked.
// Falsified by: playerone_camera_driver.cpp the exposure body's not-ready branch losing its replug_reason() step
// (the exposure fails at the deadline and Connected stays true).
TEST_CASE("Player One Camera Driver - an exposure that never readies after a silent replug loses the link (#3688)",
          "[playerone][camera][unit][link][issue3688]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);
    sdk.set_replugged_silently(true);

    CHECK_NOTHROW(driver->set_gain(10));  // no call fails: Connected stays true until the frame is due
    driver->start_exposure(0.020, true);  // deadline: 20 ms + 80 ms = 100 ms
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    CHECK(driver->get_connected());
    clock.advance(100ms);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("unplugged and plugged back in") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == reason);

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_replugged_silently(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
}

// Issue #3897: the rig's silent replug with no exposure to find it. Gain and Offset reads on the old open answer
// success, so the camera read Connected with stale values for ever. Each device call now asks first whether the camera
// left USB.
// Falsified by: playerone_camera_driver.cpp on_camera_locked() losing its left_usb_reason() step.
TEST_CASE("Player One Camera Driver - a call the old open would answer finds a silent replug (#3897)",
          "[playerone][camera][unit][link][issue3897]") {
    struct Row {
        const char* name;
        const char* sdk_call;
        std::function<void(alpacacore::CameraDriver&)> call;
    };
    const std::vector<Row> rows = {
        {"Gain read", "get_config_int", [](alpacacore::CameraDriver& d) { (void)d.get_gain(); }},
        {"Offset read", "get_config_int", [](alpacacore::CameraDriver& d) { (void)d.get_offset(); }},
        {"Gain write", "set_config_int", [](alpacacore::CameraDriver& d) { d.set_gain(10); }},
        {"Offset write", "set_config_int", [](alpacacore::CameraDriver& d) { d.set_offset(2); }},
    };
    for (const auto& row : rows) {
        INFO(row.name);
        alpacacore::test::FakePlayerOneSDK sdk;
        alpacacore::test::FakeTaskClock clock;
        auto driver = make_clocked_driver(sdk, clock);
        CHECK_NOTHROW(row.call(*driver));

        sdk.set_left_usb(true);
        int reached = 0;
        sdk.before_call = [&](const std::string& fn) { reached += fn == row.sdk_call ? 1 : 0; };
        const std::string reason = not_connected_text([&] { row.call(*driver); });
        sdk.before_call = nullptr;
        CHECK(reason.find("left USB since it was connected") != std::string::npos);
        CHECK(reached == 0);  // refused before the SDK
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_link_fault() == reason);
        CHECK(driver->get_device_state().empty());
        CHECK(sdk.close_count() == 1);  // the dead open is closed at the loss

        sdk.set_left_usb(false);
        driver->set_connected(true);  // only the client's Connect relinks
        REQUIRE(driver->get_connected());
        CHECK_NOTHROW(row.call(*driver));
        driver->set_connected(false);
        CHECK(sdk.open_count() == sdk.close_count());
    }
}

// Another Player One device's replug (a guide camera, a Phoenix wheel) and a check that fails are no evidence against
// a camera whose calls still answer.
// Falsified by: left_usb_reason() asking camera_replugged() instead of camera_left_usb(), or reading a throwing check
// as a pull.
TEST_CASE("Player One Camera Driver - a working camera keeps the link without certain evidence (#3897)",
          "[playerone][camera][unit][link][issue3897]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    SECTION("another device was replugged") { sdk.set_replugged_silently(true); }
    SECTION("the check fails") {
        sdk.before_call = [](const std::string& fn) {
            if (fn == "camera_left_usb") throw std::runtime_error("scripted USB check failure");
        };
    }
    CHECK_NOTHROW((void)driver->get_gain());
    CHECK_NOTHROW((void)driver->get_offset());
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    sdk.before_call = nullptr;
    driver->set_connected(false);
}

// An AbortExposure of a healthy exposure is no failure, so it asks no replug check: the check reads any Player One
// device's replug (a Phoenix wheel on the same hub) as this camera's, and the camera must stay Connected.
// Falsified by: playerone_camera_driver.cpp the exposure body's not-ready branch asking replug_reason() when cancelled.
TEST_CASE("Player One Camera Driver - an aborted exposure asks no replug check and keeps the link (#3688)",
          "[playerone][camera][unit][link][issue3688]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock, 80ms);

    driver->start_exposure(0.020, true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    sdk.set_replugged_silently(true);  // another device of the vendor renumbered: the check would answer yes
    driver->abort_exposure();          // cancels and joins the body
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// A replug check that fails is no evidence: the generic failure keeps the link (decision 0009).
// Falsified by: replug_reason() reading a throwing camera_replugged() as a replug.
TEST_CASE("Player One Camera Driver - a failed replug check is no evidence of a pull (#3688)",
          "[playerone][camera][unit][link][issue3688]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    sdk.set_readiness_error(true);  // a generic failure with no replug: image_ready throws
    sdk.before_call = [](const std::string& fn) {
        if (fn == "camera_replugged") throw std::runtime_error("scripted replug check failure");
    };
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] {
        try {
            static_cast<void>(driver->get_image_ready());
        } catch (const alpacacore::AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    sdk.before_call = nullptr;
    driver->set_connected(false);
}

// Falsified by: playerone_camera_driver.cpp abort_exposure() reading image_ready through sdk_ directly again (the
// abort throws NotConnected while Connected still reads true).
TEST_CASE("Player One Camera Driver - an AbortExposure that meets a forgotten camera id loses the link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.image_ready_polls() > 0; }));  // the body waits on the task clock now

    sdk.set_id_forgotten(true);
    const std::string reason = not_connected_text([&] { driver->abort_exposure(); });
    CHECK(reason.find("image_ready: invalid camera id") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);

    CHECK_NOTHROW(driver->set_connected(false));  // joins the failed body and closes the open
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

// The Disconnect's SDK stop meets the forgotten id: there is no exposure left to stop, so the Disconnect completes
// (decision 0009 rule 4) where it used to refuse with "keep the camera connected and retry disconnect".
// Falsified by: playerone_camera_driver.cpp stop_sdk_exposure_locked() losing its `if (util::is_link_loss(e))` branch
// (the Disconnect throws DriverException and the camera stays Connected).
TEST_CASE("Player One Camera Driver - a Disconnect during an exposure on a forgotten camera id completes (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.image_ready_polls() > 0; }));

    sdk.set_id_forgotten(true);
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // the Disconnect drops the reason (rule 5)
    CHECK(sdk.open_count() == sdk.close_count());

    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    sdk.set_image_ready(true);            // ready at the first poll: no clock wait to race
    driver->start_exposure(0.001, true);  // the next exposure is not refused by a stop left over
    CHECK(wait_until([&] { return driver->get_image_ready(); }));
    driver->set_connected(false);
}

// The exposure body's readiness poll meets the forgotten id: the link is lost at once, not kept as a readiness
// failure on a camera that still reads Connected.
// Falsified by: playerone_camera_driver.cpp the exposure body's readiness catch losing its
// `if (util::is_link_loss(e)) throw;` (the body fails with DriverException, Connected stays true), or the body's outer
// catch losing its link_.mark_lost() step.
TEST_CASE(
    "Player One Camera Driver - the exposure body's readiness poll on a forgotten camera id loses the link (#3639)",
    "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.image_ready_polls() > 0; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    sdk.set_id_forgotten(true);
    clock.advance(50ms);  // the next readiness poll
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("image_ready: invalid camera id") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == reason);
    CHECK(driver->get_device_state().empty());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

// The pulse timer's turn-off meets the forgotten id: the link is lost and the pulse ends, with no failure kept that
// would refuse the Disconnect.
// Falsified by: playerone_camera_driver.cpp end_pulse_on_loss_locked() returning false for every failure (the
// turn-off failure is kept and Connected stays true).
TEST_CASE("Player One Camera Driver - a pulse turn-off on a forgotten camera id loses the link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    sdk.set_id_forgotten(true);
    clock.advance(500ms);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    CHECK(driver->get_link_fault().find("pulse_guide_off: invalid camera id") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_is_pulse_guiding(); }) == driver->get_link_fault());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A turn-off failure the timer kept (not a loss) refuses a Disconnect of a connected camera; when the Disconnect's
// retry of that turn-off meets the forgotten id, the camera is gone and the Disconnect completes (rule 4).
// Falsified by: playerone_camera_driver.cpp stop_pulse_guide_thread_locked() losing its
// `if (end_pulse_on_loss_locked(e, pulse_link_))` branch (the Disconnect throws DriverException).
TEST_CASE("Player One Camera Driver - a Disconnect whose retried pulse turn-off meets a forgotten id completes (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    sdk.set_pulse_off_failure(true);
    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    clock.advance(500ms);
    REQUIRE(wait_until([&] {
        try {
            (void)driver->get_is_pulse_guiding();
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;  // the turn-off failure is kept
        }
    }));

    sdk.set_pulse_off_failure(false);
    sdk.set_id_forgotten(true);
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A failed earlier exposure left the SDK exposure running (its stop failed); the next StartExposure retries the stop,
// which meets the forgotten id: the camera is lost and the start is refused with NotConnected, not run on it.
// Falsified by: playerone_camera_driver.cpp start_exposure() losing its `if (!link_.is_open())` check after the stop
// retry (the start runs a body on the gone camera and returns), or stop_sdk_exposure_locked() losing its
// `if (util::is_link_loss(e))` branch (DriverException, Connected stays true).
TEST_CASE("Player One Camera Driver - a StartExposure whose stop retry meets a forgotten id loses the link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    sdk.set_readiness_error(true);
    sdk.set_stop_failure(true);
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] {
        try {
            (void)driver->get_image_ready();
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;  // the readiness failure is kept; the stop failed with it
        }
    }));
    CHECK(sdk.stop_count() >= 1);

    sdk.set_readiness_error(false);
    sdk.set_stop_failure(false);
    sdk.set_id_forgotten(true);
    const std::string reason = not_connected_text([&] { driver->start_exposure(1.0, true); });
    CHECK(reason.find("stop_exposure: invalid camera id") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == reason);

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
}

// AbortExposure's SDK stop meets the gone camera (its readiness read still answered): the link is lost at once.
// Falsified by: playerone_camera_driver.cpp abort_exposure() calling sdk_.stop_exposure() directly again instead of
// through on_camera_locked() (NotConnected while Connected still reads true), or its stop catch losing the
// `!util::is_link_loss(e) &&` guard (a readiness read on the gone camera after the stop).
TEST_CASE("Player One Camera Driver - an AbortExposure whose stop meets a gone camera loses the link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_image_ready(false);
    const auto caller = std::this_thread::get_id();
    std::atomic<bool> gone{false};
    std::atomic<bool> stopped{false};
    std::atomic<int> reads_after_stop{0};
    sdk.before_call = [&](const std::string& call) {  // set before the exposure body polls: no race on the function
        if (!gone) return;
        if (call == "stop_exposure") {
            stopped = true;
            throw alpacacore::AlpacaException("POAStopExposure: invalid camera id",
                                              alpacacore::AlpacaError::NotConnected);
        }
        if (call == "image_ready" && stopped && std::this_thread::get_id() == caller) ++reads_after_stop;
    };
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    driver->start_exposure(8.0, true);
    REQUIRE(wait_until([&] { return sdk.image_ready_polls() > 0; }));

    gone = true;
    const std::string reason = not_connected_text([&] { driver->abort_exposure(); });
    CHECK(reads_after_stop.load() == 0);  // a stop that found the camera gone needs no readiness read
    CHECK(driver->get_link_fault().find("POAStopExposure: invalid camera id") != std::string::npos);
    CHECK(reason == driver->get_link_fault());
    CHECK_FALSE(driver->get_connected());

    gone = false;
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
}

// The pulse timer cannot start and the fallback turn-off meets the forgotten id: the camera is gone, so PulseGuide
// reports the lost link, not a stop failure that asks the client to keep the camera connected.
// Falsified by: playerone_camera_driver.cpp pulse_guide()'s fallback losing its
// `if (end_pulse_on_loss_locked(off_error, pulse_word))` step (DriverException, Connected stays true).
TEST_CASE("Player One Camera Driver - a pulse whose timer cannot start on a forgotten id loses the link (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    alpacacore::vendor::playerone::seams_for_testing(*driver).pulse_spawn.set(
        [&](std::function<void()>) -> std::thread {
            sdk.set_id_forgotten(true);  // the camera was re-enumerated away after the pulse started
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });

    const std::string reason = not_connected_text([&] { driver->pulse_guide(1, 100); });
    CHECK(driver->get_link_fault().find("pulse_guide_off: invalid camera id") != std::string::npos);
    CHECK(reason == driver->get_link_fault());
    CHECK_FALSE(driver->get_connected());
    CHECK(not_connected_text([&] { (void)driver->get_is_pulse_guiding(); }) == driver->get_link_fault());

    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(sdk.open_count() == sdk.close_count());
}

// A loss that lands between PulseGuide's connection check and its locked section: the pulse never starts on the lost
// session's camera id, and no pulse state is left behind (the relink branch no longer holds the lifecycle lock across
// its handshake, so this check is what keeps a waiting pulse off the old id).
// Falsified by: playerone_camera_driver.cpp pulse_guide() losing its `if (!util::LostLinkLatch::is_open(pulse_word))`
// check (pulse_guide_on runs on the lost camera's id).
TEST_CASE("Player One Camera Driver - a pulse whose link is lost after its connection check never starts (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    alpacacore::vendor::playerone::seams_for_testing(*driver).pulse_gap.set([&] {
        sdk.set_temperature(-300.0);
        (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });  // the camera is lost here
    });
    std::atomic<int> turn_ons{0};
    sdk.before_call = [&turn_ons](const std::string& call) {
        if (call == "pulse_guide_on") ++turn_ons;
    };

    const std::string reason = not_connected_text([&] { driver->pulse_guide(0, 100); });
    CHECK(reason == driver->get_link_fault());
    CHECK(turn_ons.load() == 0);
    CHECK(not_connected_text([&] { (void)driver->get_is_pulse_guiding(); }) == reason);
    sdk.before_call = nullptr;

    alpacacore::vendor::playerone::seams_for_testing(*driver).pulse_gap.set(nullptr);
    sdk.set_temperature(-5.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->pulse_guide(1, 100);
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A relink joins the lost session's pulse timer before it opens the camera again, so the old timer's turn-off (on an
// id the SDK may have given away) never runs inside the new session.
// Falsified by: playerone_camera_driver.cpp apply_connected()'s relink branch losing
// `pulse_slot_.cancel_all_and_join();` (the old timer still waits when the Connect returns).
TEST_CASE("Player One Camera Driver - a relink ends the lost session's pulse timer first (#3639)",
          "[playerone][camera][unit][link][issue3639]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_has_st4_port(true);
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    sdk.set_temperature(-300.0);
    (void)not_connected_text([&] { (void)driver->get_ccd_temperature(); });

    std::atomic<int> turn_offs{0};
    sdk.before_call = [&turn_offs](const std::string& call) {
        if (call == "pulse_guide_off") ++turn_offs;
    };
    sdk.set_temperature(-5.0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(turn_offs.load() == 1);  // the old timer turned off before the Connect returned
    sdk.before_call = nullptr;

    driver->pulse_guide(1, 500);  // the new session's pulse is not touched by the old one
    CHECK(driver->get_is_pulse_guiding());
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Player One Camera Driver - the test seams refuse another vendor's driver",
          "[playerone][camera][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::playerone::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922: the thermal switch still holds the open from before the replug when the camera reconnects.
// Falsified by: playerone_camera_driver.cpp apply_connected() without its close_stale_open() call.
TEST_CASE("Player One Camera Driver - a Connect after a replug does not share the thermal switch's dead open (#3922)",
          "[playerone][camera][unit][link][issue3922]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    sdk.set_thermal_controls(true, true);
    alpacacore::test::FakeTaskClock clock;
    auto thermal = alpacacore::vendor::playerone::create_playerone_switch(1, 0, "", sdk);
    thermal->set_connected(true);
    auto driver = make_clocked_driver(sdk, clock);
    REQUIRE(sdk.open_refs(17) == 2);

    sdk.set_replugged(true);
    (void)not_connected_text([&] { driver->set_gain(10); });
    REQUIRE(sdk.open_refs(17) == 1);  // the switch's
    CHECK_NOTHROW(driver->set_connected(true));
    REQUIRE(driver->get_connected());
    CHECK_NOTHROW(driver->set_gain(10));
    driver->set_connected(false);
    thermal->set_connected(false);
    CHECK(sdk.open_refs(17) == 0);
}

// Issue #3922: the loss lands while a Connect already waits for mutex_, behind the read that finds it. The Connect
// joins the failed body before it closes the open the body still uses.
// Falsified by: playerone_camera_driver.cpp apply_connected() reading the loss reason before it takes mutex_.
TEST_CASE("Player One Camera Driver - a relink joins the body of a loss found after the Connect began (#3922)",
          "[playerone][camera][unit][link][issue3922]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::Latch read;
    std::atomic<bool> armed{false};
    sdk.before_call = [&](const std::string& fn) {
        if (fn != "get_temperature_c" || !armed.exchange(false)) return;
        read.block();
        throw alpacacore::AlpacaException("POAGetConfig: device not found", alpacacore::AlpacaError::NotConnected);
    };
    sdk.set_hold_image_data(true, /*ignore_timeout=*/true);
    auto driver = alpacacore::vendor::playerone::create_playerone_camera(0, 0, sdk);
    driver->set_connected(true);
    driver->start_exposure(0.001, true);
    REQUIRE(wait_until([&] { return sdk.image_data_started(); }));

    armed = true;
    auto reader = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { (void)driver->get_ccd_temperature(); });
    });
    REQUIRE(read.wait_entered());  // the read holds mutex_
    std::atomic<bool> connecting{false};
    std::atomic<bool> connected{false};
    auto connector = std::async(std::launch::async, [&] {
        connecting = true;
        driver->set_connected(true);
        connected = true;
    });
    REQUIRE(wait_until([&] { return connecting.load(); }));
    std::this_thread::sleep_for(100ms);  // any order passes; this one lets the Connect reach mutex_ first
    read.release();
    CHECK(reader.get() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wait_until([&] { return connected.load(); }, 200ms));  // it waits for the held download
    sdk.set_hold_image_data(false);
    connector.get();
    CHECK_FALSE(sdk.close_during_download());
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(sdk.open_count() == sdk.close_count());
}

// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("Player One Camera Driver - a Disconnect that overtakes a lost camera's Connect clears the loss (#3922)",
          "[playerone][camera][unit][link][issue3922]") {
    alpacacore::test::FakePlayerOneSDK sdk;
    alpacacore::test::FakeTaskClock clock;
    auto driver = make_clocked_driver(sdk, clock);
    sdk.set_id_forgotten(true);
    (void)not_connected_text([&] { driver->set_gain(10); });
    REQUIRE_FALSE(driver->get_link_fault().empty());

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(sdk.open_count() == 1);
    CHECK(sdk.close_count() == 1);
    sdk.set_id_forgotten(false);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}
