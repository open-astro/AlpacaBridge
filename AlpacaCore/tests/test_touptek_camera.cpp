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
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <vector>

#include "camera_disconnected_reads.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"
#include "toupcam_thermal_checks.h"

namespace {

using alpacacore::test::error_code_of;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::worker_code_of;

}  // namespace

TEST_CASE("ToupTek Camera Driver - Defaults", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // Name is "ToupTek Camera" when no camera is plugged in, or the SDK displayname
    // (model code, may not contain "ToupTek") when one is detected. Either way it's non-empty.
    CHECK_FALSE(driver->get_name().empty());
}

TEST_CASE("ToupTek Camera Driver - Device metadata", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(3, 1);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ToupTek Camera Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ToupTek Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    // Without a connected camera the serial number is unknown, so the unique id falls
    // back to the device number.
    CHECK(driver->get_unique_id() == "TOUPTEK_3");
}

TEST_CASE("ToupTek Camera Driver - Not connected throws", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_gain(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_gain(100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_offset(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Camera Driver - Disconnected state", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE("ToupTek Camera Driver - Unsupported actions", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { (void)driver->action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)driver->command_blind("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ToupTek Camera Driver - Sub-exposure not supported", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Camera Driver - ASCOM Error Codes", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    // TODO: ToupTek throws NotImplemented (0x400) for several properties when no
    // camera handle exists instead of NotConnected (0x407). Fix the driver so all
    // disconnected operations return NotConnected for ConformU compliance.
    auto check_throws_not_connected_or_not_implemented = [&](const std::function<void()>& fn) {
        try {
            fn();
            FAIL("Expected AlpacaException");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK((ex.error_code() == alpacacore::AlpacaError::NotConnected ||
                   ex.error_code() == alpacacore::AlpacaError::NotImplemented));
        }
    };

    check_throws_not_connected_or_not_implemented([&]() { driver->get_ccd_temperature(); });
    check_throws_not_connected_or_not_implemented([&]() { driver->get_gain(); });
    check_throws_not_connected_or_not_implemented([&]() { driver->set_gain(100); });
    check_throws_not_connected_or_not_implemented([&]() { driver->get_offset(); });
    require_alpaca_error([&]() { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->stop_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->abort_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_array(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Camera Driver - State Machine Contracts", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == false);
}

TEST_CASE("ToupTek Camera Driver - Readout modes (conversion gain + High Full Well)", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    // ReadoutModes fold the camera's conversion-gain (HCG/LCG/HDR) and High Full
    // Well capabilities into one flat list. Disconnected, the list and the
    // current index throw NotConnected (#4019); `set_readout_mode` validates the
    // range BEFORE the connection check, so an out-of-range index is InvalidValue
    // even disconnected. The connected half below runs over FakeToupTekSDK and
    // asserts the exact list and the mode toggles.
    require_alpaca_error([&]() { (void)driver->get_readout_modes(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_readout_mode(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_readout_mode(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_readout_mode(999999); }, alpacacore::AlpacaError::InvalidValue);

    // Connected over the fake: the exact list and the register each mode writes.
    alpacacore::test::FakeToupTekSDK fake;
    auto info = alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One");
    info.supports_cg = true;
    info.supports_high_fullwell = true;
    fake.cameras.push_back(info);
    auto connected = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    connected->set_connected(true);
    CHECK(connected->get_readout_modes() == std::vector<std::string>{"HCG", "LCG", "High Full Well"});
    connected->set_readout_mode(2);
    CHECK(fake.call_count("put_high_fullwell") == 1);
    CHECK(connected->get_readout_mode() == 2);
    connected->set_readout_mode(0);
    CHECK(connected->get_readout_mode() == 0);
    connected->set_connected(false);

    // A camera with HDR conversion gain adds it after High Full Well.
    fake.cameras[0].supports_cghdr = true;
    auto hdr = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    hdr->set_connected(true);
    CHECK(hdr->get_readout_modes() == std::vector<std::string>{"HCG", "LCG", "High Full Well", "HDR"});
    hdr->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Offset (black level)", "[touptek][camera][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0);

    // Offset maps to the black level on cameras reporting TOUPCAM_FLAG_BLACKLEVEL.
    // Operational reads require a connection first, so disconnected they report
    // NotConnected (not a generic DriverException); the connected value range is
    // checked below over FakeToupTekSDK. Named offset descriptions are never implemented
    // (integer OffsetMin/OffsetMax mode), regardless of hardware; disconnected, NotConnected comes first (#1919).
    require_alpaca_error([&]() { driver->get_offset(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_offset(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset_min(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset_max(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offsets(); }, alpacacore::AlpacaError::NotConnected);

    // Connected over the fake: the value round-trips through the black-level
    // register and out-of-range values are rejected.
    alpacacore::test::FakeToupTekSDK fake;
    auto info = alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One");
    info.supports_blacklevel = true;
    fake.cameras.push_back(info);
    auto connected = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    connected->set_connected(true);
    connected->set_offset(7);
    CHECK(fake.call_count("put_blacklevel") == 1);
    CHECK(connected->get_offset() == 7);
    CHECK(connected->get_offset_min() == 0);
    require_alpaca_error([&]() { connected->set_offset(connected->get_offset_max() + 1); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { connected->set_offset(-1); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(connected->get_offset() == 7);
    connected->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - AbortExposure during the stream restart is not undone",
          "[touptek][camera][unit][cc16]") {
    using Clock = std::chrono::steady_clock;
    std::atomic<bool> armed{false};
    std::atomic<bool> in_restart{false};
    std::atomic<bool> abort_stop{false};
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    fake.before_call = [&](const std::string& fn) {
        if (!armed.load()) return;
        if (fn == "stop" && in_restart.load()) abort_stop = true;  // the abort's stop
        if (fn == "put_binning") {
            in_restart = true;
            while (!abort_stop.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (fn == "start_pull_mode") fake.hold_wait_image(true);  // a restarted stream waits for its frame
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_bin_x(2);  // a real format change makes the next exposure restart the stream

    armed = true;
    driver->start_exposure(3.0, true);
    for (int i = 0; i < 5000 && !in_restart.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(in_restart.load());
    const auto t0 = Clock::now();
    driver->abort_exposure();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    armed = false;
    fake.release_wait_image();
    CHECK(ms < 1000);
    CHECK(fake.call_count("trigger") == 0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Disconnect during the stream restart is not undone",
          "[touptek][camera][unit][cc16]") {
    using Clock = std::chrono::steady_clock;
    std::atomic<bool> armed{false};
    std::atomic<bool> in_restart{false};
    std::atomic<bool> abort_stop{false};
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    fake.before_call = [&](const std::string& fn) {
        if (!armed.load()) return;
        if (fn == "stop" && in_restart.load()) abort_stop = true;  // the abort's stop
        if (fn == "put_binning") {
            in_restart = true;
            while (!abort_stop.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (fn == "start_pull_mode") fake.hold_wait_image(true);  // a restarted stream waits for its frame
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_bin_x(2);  // a real format change makes the next exposure restart the stream

    armed = true;
    driver->start_exposure(3.0, true);
    for (int i = 0; i < 5000 && !in_restart.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(in_restart.load());
    const auto t0 = Clock::now();
    driver->set_connected(false);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    armed = false;
    fake.release_wait_image();
    CHECK(ms < 1000);
    CHECK(fake.call_count("trigger") == 0);
}

// Decision 0020 rule 3. Falsified by: an idle AbortExposure, or a StopExposure on its way to its refusal (#4188), that
// dismisses the kept failure, so ImageReady reads false instead of raising it.
TEST_CASE("ToupTek Camera Driver - a failed exposure survives AbortExposure and StopExposure",
          "[touptek][camera][unit][capture-session]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);  // the fake delivers no frame: the exposure fails

    const auto image_ready_error = [&] { return error_code_of([&] { (void)driver->get_image_ready(); }); };
    const auto failure_kept = [&] {
        for (int i = 0; i < 400 && image_ready_error() == 0; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        return image_ready_error() == static_cast<int>(alpacacore::AlpacaError::DriverException);
    };
    REQUIRE(failure_kept());

    driver->abort_exposure();
    CHECK(image_ready_error() == static_cast<int>(alpacacore::AlpacaError::DriverException));
    require_alpaca_error([&] { (void)driver->get_image_array(); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    // StopExposure is refused (CanStopExposure is false, #4188), and the refusal leaves the failure in place.
    require_alpaca_error([&] { driver->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(image_ready_error() == static_cast<int>(alpacacore::AlpacaError::DriverException));

    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);  // the next StartExposure clears it
    CHECK(image_ready_error() != static_cast<int>(alpacacore::AlpacaError::DriverException));
    driver->set_connected(false);
}

namespace {

using namespace std::chrono_literals;

using alpacacore::test::wait_until;

alpacacore::test::FakeToupTekSDK make_fake_camera(bool pulse_guide = false) {
    alpacacore::test::FakeToupTekSDK fake;
    auto info = alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One");
    info.supports_pulse_guide = pulse_guide;
    fake.cameras.push_back(info);
    return fake;
}

}  // namespace

TEST_CASE("ToupTek Camera Driver - thermal poll waits on the task clock", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // The first tick primes the cache at once, then the poller waits out the
    // interval on the clock.
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    const int primed = fake.call_count("get_temperature_deciC");

    clock.advance(999ms);
    CHECK(fake.call_count("get_temperature_deciC") == primed);
    clock.advance(1ms);
    CHECK(wait_until([&] { return fake.call_count("get_temperature_deciC") > primed; }));
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - thermal cache ages on the task clock", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = false;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    // The poller skips its reads while a frame integrates, so the cache ages.
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    for (int i = 0; i < 4; ++i) {
        clock.advance(1000ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    const int before = fake.call_count("get_temperature_deciC");
    // Served as is during the exposure, however old.
    (void)driver->get_ccd_temperature();
    CHECK(fake.call_count("get_temperature_deciC") == before);

    driver->abort_exposure();
    fake.release_wait_image();
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    // 4 s of clock time old: past the 3 s bound, so one live read ...
    (void)driver->get_ccd_temperature();
    CHECK(fake.call_count("get_temperature_deciC") == before + 1);
    // ... which stamps the cache fresh again.
    (void)driver->get_ccd_temperature();
    CHECK(fake.call_count("get_temperature_deciC") == before + 1);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - TEC cache ages on the task clock", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);  // CoolerPower is zero while the cooler is off
    fake.deliver_frame = false;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_can_get_cooler_power());
    REQUIRE(wait_until([&] { return fake.call_count("get_tec_voltage_deciV") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    // The poller skips its reads while a frame integrates, so the cache ages.
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    for (int i = 0; i < 4; ++i) {
        clock.advance(1000ms);
        REQUIRE(clock.wait_for_woken_settled(5s));
    }
    const int before = fake.call_count("get_tec_voltage_deciV");
    (void)driver->get_cooler_power();
    CHECK(fake.call_count("get_tec_voltage_deciV") == before);

    driver->abort_exposure();
    fake.release_wait_image();
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    // 4 s of clock time old: past the 3 s bound, so one live read ...
    (void)driver->get_cooler_power();
    CHECK(fake.call_count("get_tec_voltage_deciV") == before + 1);
    // ... which stamps the TEC cache fresh again.
    (void)driver->get_cooler_power();
    CHECK(fake.call_count("get_tec_voltage_deciV") == before + 1);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a thermal reading over 10 s old is refused through an exposure (#3924)",
          "[touptek][camera][unit][taskclock][issue3924]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    alpacacore::test::check_thermal_readings_through_an_exposure(*driver, fake, clock);
}

TEST_CASE("ToupTek Camera Driver - a thermal value never read is refused during an exposure, not read (#3924)",
          "[touptek][camera][unit][taskclock][issue3924]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);            // CoolerPower is zero while the cooler is off
    fake.fail_from("get_temperature_deciC");  // the poller's tick ends there, so neither value is ever read
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_wait_image(true);
    driver->start_exposure(600.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    fake.clear_fail("get_temperature_deciC");
    const int calls = alpacacore::test::thermal_calls(fake);

    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_cooler_power(); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(alpacacore::test::thermal_calls(fake) == calls);
    driver->abort_exposure();
    fake.release_wait_image();
    driver->set_connected(false);
}

// The seam runs once the Disconnect has begun and before it joins the exposure. The reading is too old to serve then,
// and the camera is not read.
TEST_CASE("ToupTek Camera Driver - a thermal read during a Disconnect answers NotConnected (#3924)",
          "[touptek][camera][unit][taskclock][issue3924]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_wait_image(true);
    driver->start_exposure(600.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") >= 1; }));
    clock.advance(11s);
    REQUIRE(clock.wait_for_woken_settled(5s));  // a poller tick still running would read the camera after the exposure
    const int calls = alpacacore::test::thermal_calls(fake);
    int temperature = 0;
    int power = 0;
    bool link_kept = false;
    auto& gap = alpacacore::vendor::touptek::seams_for_testing(*driver).disconnect_gap;
    gap.set([&] {
        temperature = alpacacore::test::error_code_of([&] { (void)driver->get_ccd_temperature(); });
        power = alpacacore::test::error_code_of([&] { (void)driver->get_cooler_power(); });
        link_kept = driver->get_connected();  // neither refusal reads as a lost camera
        fake.release_wait_image();
    });
    driver->set_connected(false);
    gap.set({});
    CHECK(temperature == alpacacore::AlpacaError::NotConnected);
    CHECK(power == alpacacore::AlpacaError::NotConnected);
    CHECK(link_kept);
    CHECK(alpacacore::test::thermal_calls(fake) == calls);
}

// ascom-contract.instructions.md: "An SDK failure reading `CoolerPower` is the driver's normal error, never `0.0`."
// Falsified by: get_cooler_power catching the TEC read's exception and answering 0.0 (issue #3377).
TEST_CASE("ToupTek Camera Driver - CoolerPower raises the SDK error when the TEC voltage read throws",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);  // CoolerPower is zero while the cooler is off
    fake.throw_from.insert("get_tec_voltage_deciV");
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    // The poller's first tick reads the temperature, then fails the voltage read and keeps going.
    REQUIRE(wait_until([&] { return fake.call_count("get_tec_voltage_deciV") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    REQUIRE(driver->get_can_get_cooler_power());
    require_alpaca_error([&] { (void)driver->get_cooler_power(); }, alpacacore::AlpacaError::DriverException);
    CHECK(fake.call_count("get_tec_voltage_deciV") == 2);  // the getter's own live read failed too
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - exposure deadline reads the task clock", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.hold_wait_image(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    driver->start_exposure(1.0, true);  // deadline: 1 s exposure + 15 s grace
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    clock.advance(15999ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    clock.advance(1ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    fake.release_wait_image();
    driver->set_connected(false);
}

// Issue #2292: a PulseGuide Duration had no upper bound; above kDefaultMaxPulseGuideMs it is InvalidValue, before any
// pulse starts.
TEST_CASE("ToupTek Camera Driver - a PulseGuide longer than the bound is InvalidValue and starts no pulse (#2292)",
          "[touptek][camera][unit][issue2292]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_can_pulse_guide());
    int code = 0;
    try {
        driver->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs + 1);
    } catch (const alpacacore::AlpacaException& ex) {
        code = ex.error_code();
    }
    CHECK(code == alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - pulse guide timer waits on the task clock", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_can_pulse_guide());
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the thermal poller's wait

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(2, 5s));  // the pulse timer's wait
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(499ms);
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(1ms);
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a superseding pulse cancels the clock wait", "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    driver->pulse_guide(0, 10000);
    REQUIRE(clock.wait_for_wait_count(2, 5s));
    // No advance: replacing the pulse, disconnecting and destroying the driver
    // must all wake the wait. A regression in the cancel or its notify would
    // park the fake-clock wait for ever, in pulse_guide's join as much as in
    // disconnect or the destructor: run all three in one bounded async so the
    // case fails instead of hanging.
    struct Outcome {
        bool guiding;
        bool connected;
    };
    auto work = std::async(std::launch::async, [&]() -> Outcome {
        driver->pulse_guide(1, 10000);
        const bool guiding = driver->get_is_pulse_guiding();
        driver->set_connected(false);
        const bool connected = driver->get_connected();
        driver.reset();
        return {guiding, connected};
    });
    const bool ready = work.wait_for(5s) == std::future_status::ready;
    // Release every parked timer (the replaced pulse's and the new one's) so the
    // joins return and the future can be destroyed.
    for (int i = 0; !ready && i < 200 && work.wait_for(10ms) != std::future_status::ready; ++i) clock.advance(20s);
    REQUIRE(ready);
    const Outcome outcome = work.get();
    CHECK(outcome.guiding);
    CHECK_FALSE(outcome.connected);
}

TEST_CASE("ToupTek Camera Driver - a superseded pulse timer leaves the new pulse running",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the thermal poller's wait

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(2, 5s));
    driver->pulse_guide(1, 2000);
    REQUIRE(clock.wait_for_wait_count(3, 5s));

    // The first pulse's 500 ms is up, but it was replaced: no stale end.
    clock.advance(500ms);
    REQUIRE(clock.wait_for_woken_settled(5s));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(1499ms);
    REQUIRE(clock.wait_for_woken_settled(5s));
    CHECK(driver->get_is_pulse_guiding());
    clock.advance(1ms);
    CHECK(wait_until([&] { return !driver->get_is_pulse_guiding(); }));
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - disconnect mid-pulse answers NotConnected and the destructor ends the parked timer",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    driver->pulse_guide(0, 10000);
    REQUIRE(clock.wait_for_wait_count(2, 5s));

    auto work = std::async(std::launch::async, [&] {
        driver->set_connected(false);
        const int code = error_code_of([&] { (void)driver->get_is_pulse_guiding(); });
        driver.reset();  // the destructor cancels and joins the parked pulse timer
        return code;
    });
    const bool ready = work.wait_for(5s) == std::future_status::ready;
    for (int i = 0; !ready && i < 200 && work.wait_for(10ms) != std::future_status::ready; ++i) clock.advance(20s);
    REQUIRE(ready);
    CHECK(work.get() == alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Camera Driver - the thermal poll stops on disconnect and restarts on reconnect",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    driver->set_connected(false);
    const int after_disconnect = fake.call_count("get_temperature_deciC");
    REQUIRE(clock.waiter_count() == 0);  // the poller was joined: nothing is parked on the clock
    clock.advance(10s);
    CHECK(fake.call_count("get_temperature_deciC") == after_disconnect);

    driver->set_connected(true);
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") > after_disconnect; }));
    const int primed = fake.call_count("get_temperature_deciC");
    REQUIRE(clock.wait_for_wait_count(2, 5s));  // the restarted poller waits out its interval
    clock.advance(1000ms);
    CHECK(wait_until([&] { return fake.call_count("get_temperature_deciC") > primed; }));
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - thermal reads racing a disconnect only fail NotConnected",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));

    std::atomic<bool> stop{false};
    std::atomic<int> other_failures{0};
    std::thread reader([&] {
        while (!stop.load()) {
            try {
                (void)driver->get_ccd_temperature();
            } catch (const alpacacore::AlpacaException& e) {
                if (e.error_code() != alpacacore::AlpacaError::NotConnected) ++other_failures;
            } catch (...) {
                ++other_failures;
            }
            clock.advance(1000ms);  // ages the cache, so every read can reach the SDK
        }
    });
    for (int i = 0; i < 20; ++i) {
        driver->set_connected(false);
        driver->set_connected(true);
    }
    driver->set_connected(false);
    stop.store(true);
    reader.join();
    CHECK(other_failures.load() == 0);
}

// Issue #1277: the ToupTek SDK has no e-/ADU or full-well figure, so both raise PropertyNotImplemented (ICameraV4
// "if not available") instead of a made-up 1.0 or the ADU saturation; an unknown SensorName is "", not a placeholder.
TEST_CASE(
    "ToupTek Camera Driver - ElectronsPerADU and FullWellCapacity are not implemented, SensorName has no placeholder",
    "[touptek][camera][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);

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

TEST_CASE("ToupTek Camera Driver - an unknown SensorName is empty", "[touptek][camera][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

// ── Connected members over the SDK fake ─────────────────────────────────────

namespace {

using alpacacore::test::FakeToupTekSDK;

bool near(double actual, double expected) { return std::fabs(actual - expected) < 1e-6; }

FakeToupTekSDK fake_with_one_camera() {
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    return fake;
}

}  // namespace

TEST_CASE("ToupTek Camera Driver - Connected geometry and capability members report the fake's camera",
          "[touptek][camera][unit]") {
    // Falsified by: get_camera_y_size returning max_width, get_max_bin_x returning the smallest bin, get_max_adu
    // ignoring bit_depth_max, either pixel size returning the other axis, get_image_array_variant returning
    // "Int16", get_exposure_resolution returning 0.001, or get_sensor_type returning RGGB for a mono sensor.
    auto fake = fake_with_one_camera();
    fake.cameras[0].max_height = 1080;
    fake.pixel_size_um = {3.75F, 4.5F};
    fake.raw_format = {0x59595959, 12};  // mono 'YYYY', 12 bits
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    CHECK(driver->get_camera_y_size() == 1080);
    CHECK(driver->get_max_bin_x() == 4);
    CHECK(driver->get_max_bin_y() == 4);
    CHECK(driver->get_max_adu() == 4095);
    CHECK(near(driver->get_pixel_size_x(), 3.75));
    CHECK(near(driver->get_pixel_size_y(), 4.5));
    CHECK(driver->get_image_array_variant() == "Int32");
    CHECK(driver->get_exposure_resolution() == 0.000001);
    CHECK_FALSE(driver->get_has_shutter());
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
    CHECK_FALSE(driver->get_can_fast_readout());
    CHECK(driver->get_can_set_ccd_temperature());

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Connected exposure and gain ranges come from the SDK in the ASCOM unit",
          "[touptek][camera][unit]") {
    // Falsified by: get_exposure_max or get_exposure_min skipping the microsecond-to-second division, swapping
    // min and max, or get_gain_min/get_gain_max reading the other bound.
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    // The fake's range is 100 us .. 3600000000 us, gain 100 .. 300.
    CHECK(near(driver->get_exposure_min(), 0.0001));
    CHECK(near(driver->get_exposure_max(), 3600.0));
    CHECK(driver->get_gain_min() == 100);
    CHECK(driver->get_gain_max() == 300);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Connected members the driver does not implement answer 0x400",
          "[touptek][camera][unit]") {
    // Falsified by: any of these returning a value, or throwing another code; a mono sensor has no Bayer
    // offsets either.
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    const int not_implemented = alpacacore::AlpacaError::PropertyNotImplemented;
    require_alpaca_error([&] { (void)driver->get_fast_readout(); }, not_implemented);
    require_alpaca_error([&] { driver->set_fast_readout(true); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_gains(); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_y(); }, not_implemented);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - A colour camera reports RGGB with the offsets its Bayer pattern implies",
          "[touptek][camera][unit]") {
    // Falsified by: swapping a row of the offset table (GR and GB then trade places), or get_sensor_type
    // returning Monochrome for a colour camera.
    struct Row {
        unsigned four_cc;
        int offset_x;
        int offset_y;
    };
    // The raw-format four-CC the SDK reports: RGGB, BGGR, GRBG, GBRG.
    const Row row =
        GENERATE(Row{0x42474752, 0, 0}, Row{0x52474742, 1, 1}, Row{0x47425247, 1, 0}, Row{0x47524247, 0, 1});
    CAPTURE(row.four_cc);

    auto fake = fake_with_one_camera();
    fake.raw_format = {row.four_cc, 16};
    fake.cameras[0].is_color = true;  // ADR 0015 rule 4: the enumerated colour flag agrees with the raw format
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    CHECK(driver->get_sensor_type() == alpacacore::SensorType::RGGB);
    CHECK(driver->get_bayer_offset_x() == row.offset_x);
    CHECK(driver->get_bayer_offset_y() == row.offset_y);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Connected binning and start position keep their InvalidValue boundaries",
          "[touptek][camera][unit]") {
    // Falsified by: set_bin_x accepting a bin outside supported_bins (3, 0), get_bin_y not following the bin,
    // set_start_x/set_start_y accepting a negative value, or a rejected write changing the stored start.
    auto fake = fake_with_one_camera();
    fake.cameras[0].supported_bins = {1, 2, 4};  // a camera that skips bin 3 (the default camera lists it)
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    CHECK(driver->get_bin_x() == 1);
    CHECK(driver->get_bin_y() == 1);
    driver->set_bin_x(2);
    CHECK(driver->get_bin_x() == 2);
    CHECK(driver->get_bin_y() == 2);
    driver->set_bin_y(4);
    CHECK(driver->get_bin_x() == 4);
    CHECK(driver->get_bin_y() == 4);
    const int invalid = alpacacore::AlpacaError::InvalidValue;
    require_alpaca_error([&] { driver->set_bin_x(3); }, invalid);
    require_alpaca_error([&] { driver->set_bin_y(0); }, invalid);
    CHECK(driver->get_bin_x() == 4);

    driver->set_start_x(10);
    driver->set_start_y(20);
    CHECK(driver->get_start_x() == 10);
    CHECK(driver->get_start_y() == 20);
    require_alpaca_error([&] { driver->set_start_x(-1); }, invalid);
    require_alpaca_error([&] { driver->set_start_y(-1); }, invalid);
    CHECK(driver->get_start_x() == 10);
    CHECK(driver->get_start_y() == 20);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Connected cooler members read and write the TEC registers",
          "[touptek][camera][unit]") {
    // Falsified by: set_cooler_on not reaching put_tec_enable, get_cooler_on not reading get_tec_enable,
    // set_set_ccd_temperature dropping the deci-degree scaling, or get_set_ccd_temperature reading the live
    // temperature. HeatSinkTemperature is not the sensor reading (#3375).
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    CHECK_FALSE(driver->get_cooler_on());
    driver->set_cooler_on(true);
    CHECK(fake.call_count("put_tec_enable") == 1);
    CHECK(driver->get_cooler_on());
    driver->set_cooler_on(false);
    CHECK_FALSE(driver->get_cooler_on());

    driver->set_set_ccd_temperature(-10.4);
    CHECK(fake.call_count("put_tec_target_deciC") == 1);
    CHECK(near(driver->get_set_ccd_temperature(), -10.4));

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - The default FakeToupTekSDK camera accepts every bin up to its MaxBin",
          "[touptek][camera][unit]") {
    // Falsified by: default_camera() listing bins 1, 2 and 4 under MaxBin 4, so bin 3 is refused (ConformU sets every
    // bin up to MaxBin).
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    REQUIRE(driver->get_max_bin_x() == 4);
    for (int bin = 1; bin <= driver->get_max_bin_x(); ++bin) {
        INFO("bin " << bin);
        driver->set_bin_x(bin);
        CHECK(driver->get_bin_x() == bin);
    }
    require_alpaca_error([&] { driver->set_bin_x(5); }, alpacacore::AlpacaError::InvalidValue);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - The FakeToupTekSDK TEC refuses a set point outside its range as InvalidValue",
          "[touptek][camera][unit]") {
    // Falsified by: put_tec_target_deciC storing any value, so -273.25 C and 100 C are accepted where the SDK
    // answers E_INVALIDARG, or a range that refuses the ends it lists (-50 C and +30 C).
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    driver->set_set_ccd_temperature(-10.0);
    for (const double setpoint : {-273.25, -50.1, 30.1, 100.0}) {
        INFO("set point " << setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(near(driver->get_set_ccd_temperature(), -10.0));  // a refused write leaves the target alone
    }
    for (const double setpoint : {-50.0, 30.0}) {
        INFO("set point " << setpoint);
        driver->set_set_ccd_temperature(setpoint);
        CHECK(near(driver->get_set_ccd_temperature(), setpoint));
    }

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - The FakeToupTekSDK frame follows the exposure time when real_time_exposure is set",
          "[touptek][camera][unit]") {
    // Falsified by: trigger() raising the frame event at once under real_time_exposure (the camera is Idle with
    // an image ready before the exposure time has passed), or stop() not ending a running timer, so the aborted
    // 1 s exposure's frame event lands in the 2 s exposure that follows and ends it after about 1 s.
    auto fake = fake_with_one_camera();
    fake.deliver_frame = true;
    fake.real_time_exposure = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    const auto started = std::chrono::steady_clock::now();
    driver->start_exposure(0.6, true);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_FALSE(driver->get_image_ready());
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(std::chrono::steady_clock::now() - started >= 550ms);

    // ConformU's abort-then-expose: the abort's stop() ends the 1 s timer, so the 2 s exposure is still running
    // at 1.5 s.
    const int triggers = fake.call_count("trigger");
    const auto aborted_start = std::chrono::steady_clock::now();
    driver->start_exposure(1.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == triggers + 1; }));
    driver->abort_exposure();
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    driver->start_exposure(2.0, true);
    std::this_thread::sleep_until(aborted_start + 1500ms);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_FALSE(driver->get_image_ready());
    driver->abort_exposure();
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - A set point beyond the int range is InvalidValue, not wrapped into range",
          "[touptek][camera][unit]") {
    // Falsified by: set_set_ccd_temperature narrowing lround(temperature * 10) to int with no range check, so
    // 429496730 C (4294967300 deci-C, which wraps to 4) and 1e300, NaN or infinity (lround out of range) reach the
    // TEC as some other set point and are accepted; or the check moving below ensure_connected(), so a disconnected
    // camera says NotConnected.
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    driver->set_set_ccd_temperature(-10.0);
    const double inf = std::numeric_limits<double>::infinity();
    for (const double setpoint :
         {1e300, -1e300, 429496730.0, -429496730.0, inf, -inf, std::numeric_limits<double>::quiet_NaN()}) {
        INFO("set point " << setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(near(driver->get_set_ccd_temperature(), -10.0));  // a refused write leaves the target alone
    }
    CHECK(fake.call_count("put_tec_target_deciC") == 1);

    // The refusal comes before the connection check, so a disconnected camera also says InvalidValue.
    driver->set_connected(false);
    for (const double setpoint : {1e300, std::numeric_limits<double>::quiet_NaN()}) {
        INFO("disconnected set point " << setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, alpacacore::AlpacaError::InvalidValue);
    }

    // A non-finite set point is refused by the check every camera shares, with its text.
    std::string message;
    CHECK(error_code_of([&] { driver->set_set_ccd_temperature(inf); }, &message) ==
          alpacacore::AlpacaError::InvalidValue);
    CHECK(message.find("must be finite") != std::string::npos);

    // The first tenth above the SDK's "model default" code and the last that fits an int reach the connection check.
    for (const int tenths : {-2729, std::numeric_limits<int>::max()}) {
        INFO("boundary tenths " << tenths);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(tenths / 10.0); },
                             alpacacore::AlpacaError::NotConnected);
    }
}

TEST_CASE("ToupTek Camera Driver - A camera without a TEC refuses cooler on", "[touptek][camera][unit]") {
    // Falsified by: set_cooler_on(true) silently succeeding, writing the TEC register of a camera without
    // one, or get_can_set_ccd_temperature returning true.
    auto fake = fake_with_one_camera();
    fake.cameras[0].supports_cooler = false;
    fake.cameras[0].supports_tec_onoff = false;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    CHECK_FALSE(driver->get_can_set_ccd_temperature());
    require_alpaca_error([&] { driver->set_cooler_on(true); }, alpacacore::AlpacaError::NotImplemented);
    CHECK(fake.call_count("put_tec_enable") == 0);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - A camera without a cooler raises NotImplemented for CoolerOn and CoolerPower",
          "[touptek][camera][unit]") {
    // Falsified by: get_cooler_on answering false, set_cooler_on(false) returning quietly, get_cooler_power
    // answering 0.0, or any of them reading or writing a TEC register of a camera without a cooler.
    auto fake = fake_with_one_camera();
    fake.cameras[0].supports_cooler = false;
    fake.cameras[0].supports_tec_onoff = false;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    const int not_implemented = alpacacore::AlpacaError::NotImplemented;
    CHECK_FALSE(driver->get_can_get_cooler_power());
    require_alpaca_error([&] { (void)driver->get_cooler_on(); }, not_implemented);
    require_alpaca_error([&] { driver->set_cooler_on(true); }, not_implemented);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, not_implemented);
    require_alpaca_error([&] { (void)driver->get_cooler_power(); }, not_implemented);
    CHECK(fake.call_count("get_tec_enable") == 0);
    CHECK(fake.call_count("put_tec_enable") == 0);

    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - Range and thermal members throw NotConnected while disconnected",
          "[touptek][camera][unit]") {
    // Falsified by: any of these answering a value, or another code, without a handle (ensure_connected()
    // alone is redundant with with_handle() for them: removing it does not change the answer).
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);

    const int not_connected = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { (void)driver->get_exposure_min(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_exposure_max(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_gain_min(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_gain_max(); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_cooler_on(); }, not_connected);
    require_alpaca_error([&] { driver->set_cooler_on(true); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, not_connected);
    require_alpaca_error([&] { driver->set_set_ccd_temperature(0.0); }, not_connected);
    require_alpaca_error([&] { (void)driver->get_heat_sink_temperature(); }, not_connected);
}

// --- Exposure session (decision 0020) -------------------------------------

namespace {

// ImageReady, false while it raises.
bool frame_ready(const alpacacore::CameraDriver& driver) {
    try {
        return driver.get_image_ready();
    } catch (const alpacacore::AlpacaException&) {
        return false;
    }
}

}  // namespace

// Decision 0020 rule 3. Falsified by: a driver that clears the failure on a read, reports Exposing after it, or
// keeps it across the next StartExposure.
TEST_CASE("ToupTek Camera Driver - a failed exposure is kept until the next StartExposure",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();  // deliver_frame is false: the exposure fails
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    const int driver_error = alpacacore::AlpacaError::DriverException;
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) == driver_error; }));

    for (int poll = 0; poll < 3; ++poll) {
        CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == driver_error);
        CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == driver_error);
        CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    }

    fake.hold_next_wait_image();
    driver->start_exposure(0.01, true);
    REQUIRE(fake.wait_for_held_image(5s));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    driver->abort_exposure();
    driver->set_connected(false);
}

// Decision 0020 rule 5. Falsified by: an abort that joins without the SDK stop (the held wait never returns), or
// one that leaves the stopped stream for the next exposure to reuse.
TEST_CASE("ToupTek Camera Driver - AbortExposure during an exposure wakes the SDK wait and leaves the camera idle",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.hold_next_wait_image();
    driver->start_exposure(5.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    const int stops = fake.call_count("stop");
    const int starts = fake.call_count("start_pull_mode");

    const auto t0 = std::chrono::steady_clock::now();
    driver->abort_exposure();
    CHECK(std::chrono::steady_clock::now() - t0 < 1s);
    CHECK(fake.call_count("stop") == stops + 1);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == alpacacore::AlpacaError::InvalidOperation);

    // The body is gone, so the fake may change; the next exposure restarts the stopped stream.
    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);
    CHECK(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("start_pull_mode") == starts + 1);
    driver->set_connected(false);
}

// Decision 0020 rule 4, issue #1973. Falsified by: touptek_camera_driver.cpp on_event_static() without its
// session_.signal() (the body never wakes and the watchdog fails the exposure), or a body that pulls before the
// frame event.
TEST_CASE("ToupTek Camera Driver - the exposure body waits on the task clock for the frame event, then pulls once",
          "[touptek][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 5s));  // the thermal poll
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));   // triggered; the frame event is held back
    REQUIRE(clock.wait_for_waiters(2, 5s));  // and the body is parked in the session's wait
    CHECK(fake.call_count("pull_image") == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);

    fake.release_wait_image();  // the camera raises the frame event
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("pull_image") == 1);
    driver->set_connected(false);
}

// Decision 0020 rules 4 and 5, issue #1973. The SDK stop raises no frame event, so only the session wakes the body.
// Falsified by: capture_session.h abort() without its cv_.notify_all() before the join (the abort waits for the
// watchdog deadline).
TEST_CASE("ToupTek Camera Driver - AbortExposure during the frame wait returns the body promptly with no pull",
          "[touptek][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    fake.frame_events = false;  // the trigger is lost: no frame event comes
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 5s));  // the thermal poll
    driver->start_exposure(5.0, true);
    REQUIRE(clock.wait_for_waiters(2, 5s));  // the body is parked in the session's wait
    REQUIRE(fake.call_count("trigger") == 1);

    auto abort = std::async(std::launch::async, [&] { driver->abort_exposure(); });
    const bool prompt = abort.wait_for(2s) == std::future_status::ready;
    if (!prompt) clock.advance(21s);  // past 5 s + the 15 s margin, so a regression fails instead of hanging
    abort.get();
    CHECK(prompt);
    CHECK(fake.call_count("pull_image") == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == 0);
    driver->set_connected(false);
}

// Decision 0020 rules 5 and 8. Falsified by: a disconnect that closes the camera before the SDK stop and the join
// (the close lands while the wait is held), or one that keeps the last exposure across the reconnect.
TEST_CASE("ToupTek Camera Driver - a disconnect during an exposure stops the SDK wait before the close",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    std::atomic<bool> closed_while_held{false};
    fake.before_call = [&](const std::string& fn) {
        if (fn == "close_camera" && fake.wait_for_held_image(0ms)) closed_while_held = true;
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.hold_next_wait_image();
    driver->start_exposure(5.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    const int stops = fake.call_count("stop");

    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < 1s);
    CHECK_FALSE(closed_while_held.load());
    CHECK(fake.call_count("stop") >= stops + 1);
    CHECK_FALSE(driver->get_connected());

    driver->set_connected(true);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(error_code_of([&] { (void)driver->get_last_exposure_duration(); }) ==
          alpacacore::AlpacaError::InvalidOperation);
    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);
    CHECK(wait_until([&] { return frame_ready(*driver); }));
    driver->set_connected(false);
}

// Decision 0020 rule 2. Falsified by: a second StartExposure that supersedes the first (stops it and starts
// another trigger) instead of being refused.
TEST_CASE("ToupTek Camera Driver - a StartExposure during an exposure is refused and the first frame still arrives",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_blacklevel = true;
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.hold_next_wait_image();
    driver->start_exposure(5.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    const int stops = fake.call_count("stop");

    CHECK(error_code_of([&] { driver->start_exposure(1.0, true); }) == alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK(fake.call_count("stop") == stops);
    CHECK(fake.call_count("trigger") == 1);
    // Sensor register writes are refused too and reach no register: they would change the frame being integrated.
    const int invalid_operation = alpacacore::AlpacaError::InvalidOperation;
    require_alpaca_error([&] { driver->set_gain(driver->get_gain_min()); }, invalid_operation);
    require_alpaca_error([&] { driver->set_offset(0); }, invalid_operation);
    require_alpaca_error([&] { driver->set_readout_mode(0); }, invalid_operation);
    CHECK(fake.call_count("put_gain") == 0);
    CHECK(fake.call_count("put_blacklevel") == 0);

    fake.release_wait_image();
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(driver->get_last_exposure_duration() == 5.0);
    driver->set_connected(false);
}

// Decision 0020 rule 5. Falsified by: a body that fails and leaves the triggered stream running for the next
// StartExposure or AbortExposure to stop.
TEST_CASE("ToupTek Camera Driver - an exposure body that fails stops the stream it started",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    std::atomic<bool> fail_wait{true};
    fake.before_call = [&](const std::string& fn) {
        if (fn == "pull_image" && fail_wait.load()) {
            throw alpacacore::AlpacaException("injected image wait failure", alpacacore::AlpacaError::DriverException);
        }
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    const int stops = fake.call_count("stop");
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] {
        return error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
    }));
    CHECK(fake.call_count("stop") == stops + 2);  // the first exposure's binning write, then the failed body
    const int starts = fake.call_count("start_pull_mode");

    fail_wait = false;
    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);
    CHECK(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("start_pull_mode") == starts + 1);  // the stopped stream was restarted
    driver->set_connected(false);
}

// Decision 0020 rules 2 and 5. Falsified by: a StartExposure that waits out the session's start timeout behind a
// body the watchdog left in the SDK wait, instead of stopping the stream to wake it.
TEST_CASE("ToupTek Camera Driver - a StartExposure wakes a body the watchdog left in the SDK wait",
          "[touptek][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    clock.advance(16s);  // past 1 s + the 15 s margin
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    REQUIRE(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);

    const auto t0 = std::chrono::steady_clock::now();
    CHECK(error_code_of([&] { driver->start_exposure(0.01, true); }) == 0);
    CHECK(std::chrono::steady_clock::now() - t0 < 1s);
    CHECK(wait_until([&] { return frame_ready(*driver); }));
    CHECK(driver->get_last_exposure_duration() == 0.01);
    driver->set_connected(false);
}

// ICameraV4 HeatSinkTemperature is "the current heat sink (aka ambient) temperature" and raises
// PropertyNotImplemented when it is not available. Toupcam_get_Temperature is "the temperature of the sensor"
// (toupcam.h), so it is not a substitute (the rule QHY follows since #773); the fake offers no ambient reading.
// Falsified by: touptek_camera_driver.cpp get_heat_sink_temperature() returning get_ccd_temperature().
TEST_CASE("ToupTek Camera Driver - HeatSinkTemperature is not the sensor temperature", "[touptek][camera][unit]") {
    auto fake = fake_with_one_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_can_set_ccd_temperature());
    CHECK(near(driver->get_ccd_temperature(), 21.0));
    require_alpaca_error([&] { (void)driver->get_heat_sink_temperature(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

// Decision 0020 rule 5, issue #1995. The disconnect stops the stream and sets closing_ under mutex_, releases it,
// then closes the session in disconnect_and_join(). A StartExposure in that gap passes its connection check (Connected
// is still true) and the session is still open, so only closing_ refuses it; without it the start runs a body that
// parks in the SDK frame wait and holds the disconnect's join. The gap hook runs in that window. Falsified by:
// touptek_camera_driver.cpp start_exposure() without its closing_ check.
TEST_CASE("ToupTek Camera Driver - a StartExposure during a disconnect is refused and the disconnect returns promptly",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int triggers = fake.call_count("trigger");
    std::atomic<int> gap_calls{0};
    std::atomic<int> start_error{-1};
    alpacacore::vendor::touptek::seams_for_testing(*driver).disconnect_gap.set([&] {
        if (gap_calls.fetch_add(1) != 0) return;
        start_error = error_code_of([&] { driver->start_exposure(0.1, true); });
    });
    fake.hold_next_wait_image();  // a body that got through would park in the frame wait

    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    const auto elapsed = std::chrono::steady_clock::now() - t0;
    fake.release_wait_image();
    CHECK(gap_calls.load() == 1);
    CHECK(start_error.load() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(fake.call_count("trigger") == triggers);
    CHECK(elapsed < 1s);
    CHECK_FALSE(driver->get_connected());
}

// The destructor's copy of the same window (issue #1995): it stops the stream and sets closing_ itself before
// disconnect_and_join(), while Connected is still true. Falsified by: touptek_camera_driver.cpp ~ToupTekCameraDriver()
// without its closing_ = true (also :175 its gap_hook test replaced with false: only set_connected(false) runs the
// hook).
TEST_CASE("ToupTek Camera Driver - a StartExposure during the destructor's disconnect is refused",
          "[touptek][camera][unit][capture-session]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int triggers = fake.call_count("trigger");
    alpacacore::CameraDriver* raw = driver.get();
    std::atomic<int> gap_calls{0};
    std::atomic<int> start_error{-1};
    // The destructor runs the hook, then its set_connected(false) runs it again; only the first one starts.
    alpacacore::vendor::touptek::seams_for_testing(*driver).disconnect_gap.set([&] {
        if (gap_calls.fetch_add(1) != 0) return;
        start_error = error_code_of([&] { raw->start_exposure(0.1, true); });
    });
    fake.hold_next_wait_image();

    const auto t0 = std::chrono::steady_clock::now();
    driver.reset();
    const auto elapsed = std::chrono::steady_clock::now() - t0;
    fake.release_wait_image();
    CHECK(gap_calls.load() == 2);
    CHECK(start_error.load() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK(fake.call_count("trigger") == triggers);
    CHECK(elapsed < 1s);
}

// Issue #1996. An AbortExposure that arrives while a StartExposure waits in session_.start() (behind a body the
// watchdog left running) was a no-op that reported success, and the new exposure then ran to its end. Falsified by:
// touptek_camera_driver.cpp abort_exposure() returning without its session_.record_abort() call.
TEST_CASE("ToupTek Camera Driver - an AbortExposure during a StartExposure still in flight is not dropped",
          "[touptek][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool hold_body = false;
    bool body_held = false;
    std::atomic<bool> watch_stop{false};
    std::atomic<bool> start_in_window{false};
    // The first exposure's body stops in put_exposure_us until released, so the session stays busy after the
    // watchdog fails that exposure.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "stop" && watch_stop.load()) start_in_window = true;  // the second start's stop, under mutex_
        if (fn != "put_exposure_us") return;
        std::unique_lock<std::mutex> lock(gate_mutex);
        if (!hold_body) return;
        body_held = true;
        gate_cv.notify_all();
        gate_cv.wait(lock, [&] { return !hold_body; });
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        hold_body = true;
    }
    driver->start_exposure(1.0, true);
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        REQUIRE(gate_cv.wait_for(lock, 5s, [&] { return body_held; }));
    }
    clock.advance(16s);  // past 1 s + the 15 s margin: the watchdog fails it, the body is still running
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);

    // The second StartExposure snapshots its settings, stops the stream and waits in session_.start().
    watch_stop = true;
    std::atomic<int> start_error{-1};
    std::thread starter([&] { start_error = worker_code_of([&] { driver->start_exposure(0.5, true); }); });
    REQUIRE(wait_until([&] { return start_in_window.load(); }));
    // Runs while the start holds its session reservation, before session_.start() publishes Exposing.
    CHECK(error_code_of([&] { driver->abort_exposure(); }) == 0);

    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        hold_body = false;  // the first body finishes; the waiting start proceeds
    }
    gate_cv.notify_all();
    starter.join();
    CHECK(start_error.load() == 0);
    // The recorded abort was applied as the start published (decision 0020 rule 9): no body ran, no frame.
    CHECK(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    std::this_thread::sleep_for(200ms);  // room for an exposure the abort missed to publish its frame
    CHECK_FALSE(frame_ready(*driver));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    // The start that never ran left the stream stopped and unclean, so a later AbortExposure stops it again (#2959,
    // Falsified by: touptek_camera_driver.cpp:1288 the saved stream_clean_ assigned true, or :1471 its restore assigned
    // true).
    const int stops = fake.call_count("stop");
    CHECK(error_code_of([&] { driver->abort_exposure(); }) == 0);
    CHECK(fake.call_count("stop") == stops + 1);
    driver->set_connected(false);
}

// --- Firmware and SDK version for the web UI (issue #1997) -----------------

// Falsified by: touptek_camera_driver.cpp get_device_firmware() returning std::nullopt (the AlpacaDriver default).
TEST_CASE("ToupTek Camera Driver - firmware and SDK version are served from the connect-time cache",
          "[touptek][camera][unit][firmware]") {
    auto fake = make_fake_camera();
    fake.sdk_version = "60.31488.20260519";
    fake.firmware_version = "4.1.2.20221031";
    fake.hw_version = "4.0";
    fake.fpga_version = "4.34";
    fake.production_date = "20260310";
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);

    // The library version is known before any connect; the camera's firmware is not.
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31488.20260519"));

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() ==
          std::optional<std::string>("4.1.2.20221031 (hardware 4.0, FPGA 4.34, production date 2026-03-10)"));
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31488.20260519"));
    // Neither goes in DriverInfo.
    CHECK(driver->get_driver_info() == "AlpacaCore ToupTek Camera Driver");

    // Cached: the getters reach no SDK call (decision 0016).
    const char* reads[] = {"get_sdk_version", "get_firmware_version", "get_hw_version", "get_fpga_version",
                           "get_production_date"};
    std::vector<int> before;
    for (const char* fn : reads) before.push_back(fake.call_count(fn));
    for (int i = 0; i < 3; ++i) {
        (void)driver->get_device_firmware();
        (void)driver->get_device_sdk_version();
    }
    for (std::size_t i = 0; i < before.size(); ++i) {
        INFO(reads[i]);
        CHECK(fake.call_count(reads[i]) == before[i]);
    }

    driver->set_connected(false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31488.20260519"));
}

// A model that refuses a read (the wrapper answers an empty string) has that value left out. Falsified by:
// touptek_camera_driver.cpp compose_firmware() adding a part without its empty-value check.
TEST_CASE("ToupTek Camera Driver - a version the camera does not report is left out of the firmware string",
          "[touptek][camera][unit][firmware]") {
    auto fake = make_fake_camera();
    fake.firmware_version = "4.1.2.20221031";
    fake.hw_version = "4.0";
    fake.fpga_version = "";  // no FPGA on this model
    fake.production_date = "20260310";
    fake.sdk_version = "unknown";  // what the wrapper answers when Toupcam_Version() has no string
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    CHECK(driver->get_device_sdk_version() == std::nullopt);

    driver->set_connected(true);
    CHECK(driver->get_device_firmware() ==
          std::optional<std::string>("4.1.2.20221031 (hardware 4.0, production date 2026-03-10)"));
    driver->set_connected(false);

    // Only the firmware version: no parentheses.
    fake.hw_version = "";
    fake.production_date = "";
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("4.1.2.20221031"));
    driver->set_connected(false);

    // A read that throws (a fault, not a refusal) is left out too, and does not fail the connect.
    fake.hw_version = "4.0";
    fake.throw_from.insert("get_hw_version");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("4.1.2.20221031"));
    driver->set_connected(false);
    fake.throw_from.clear();

    // No firmware version, but a hardware and FPGA version: the details alone, with no parentheses.
    fake.firmware_version = "";
    fake.fpga_version = "4.34";
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("hardware 4.0, FPGA 4.34"));
    driver->set_connected(false);
    fake.fpga_version = "";

    // Nothing reported: no Firmware row at all.
    fake.firmware_version = "";
    fake.hw_version = "";
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::nullopt);
    driver->set_connected(false);
}

// --- Line coverage (#2892): each case reaches its lines through FakeToupTekSDK ---

namespace {

namespace AlpacaError = alpacacore::AlpacaError;

// Every message the block logs at `level` from `component`; restores the sink and the level after.
struct LogCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous_sink = alpacacore::logging::get_log_sink();
    alpacacore::logging::LogLevel previous_level = alpacacore::logging::get_log_level();
    std::mutex mutex;
    LogCapture(alpacacore::logging::LogLevel level, std::string component) {
        alpacacore::logging::set_log_level(level);
        alpacacore::logging::set_log_sink(
            [this, level, component = std::move(component)](alpacacore::logging::LogLevel at, std::string_view from,
                                                            std::string_view message) {
                if (at != level || from != component) return;
                std::lock_guard<std::mutex> lock(mutex);
                messages.emplace_back(message);
            });
    }
    ~LogCapture() {
        alpacacore::logging::set_log_sink(previous_sink);
        alpacacore::logging::set_log_level(previous_level);
    }
    LogCapture(const LogCapture&) = delete;
    LogCapture& operator=(const LogCapture&) = delete;
    bool has(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& m : messages) {
            if (m.find(text) != std::string::npos) return true;
        }
        return false;
    }
};

}  // namespace

TEST_CASE("ToupTek Camera Driver - an unknown colour FourCC has no Bayer pattern and offsets 0, 0",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.cameras[0].is_color = true;
    fake.raw_format = {0x11111111, 16};  // not one of the four Bayer FourCCs, not 'YYYY'
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::RGGB);
    CHECK(driver->get_bayer_offset_x() == 0);
    CHECK(driver->get_bayer_offset_y() == 0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a production date that is not YYYYMMDD is shown as the SDK wrote it",
          "[touptek][camera][unit][firmware][coverage]") {
    auto fake = make_fake_camera();
    fake.firmware_version = "4.1.2";
    fake.production_date = "2026-3";
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("4.1.2 (production date 2026-3)"));
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - an SDK version read that throws leaves the version unknown",
          "[touptek][camera][unit][firmware][coverage]") {
    auto fake = make_fake_camera();
    fake.throw_from.insert("get_sdk_version");
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    CHECK(driver->get_device_sdk_version() == std::nullopt);
}

TEST_CASE("ToupTek Camera Driver - best-effort setup calls that throw keep the enumerated values and connect",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.cameras[0].max_width = 1280;
    fake.cameras[0].max_height = 960;
    fake.pixel_size_um = {5.0F, 5.0F};   // what get_pixel_size would answer
    fake.raw_format = {0x42474752, 12};  // what get_raw_format would answer (RGGB, 12 bits)
    for (const char* fn :
         {"put_auto_exposure", "put_raw", "put_bitdepth", "get_size", "get_raw_format", "get_pixel_size"}) {
        fake.throw_from.insert(fn);
    }
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_camera_x_size() == 1280);
    CHECK(driver->get_camera_y_size() == 960);
    CHECK(near(driver->get_pixel_size_x(), 3.76));
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
    CHECK(driver->get_max_adu() == 65535);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a non-Alpaca setup failure closes the camera and fails as DriverException",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.before_call = [](const std::string& fn) {
        if (fn == "put_trigger_mode") throw std::runtime_error("trigger refused");
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::DriverException);
    CHECK(message == "Failed to configure ToupTek camera: trigger refused");
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-cam-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

TEST_CASE("ToupTek Camera Driver - a disconnect whose stream stop throws still closes the camera",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.fail_from("stop");
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("stop") == 1);
    CHECK(fake.ref_count("fake-cam-0") == 0);
}

TEST_CASE("ToupTek Camera Driver - an AbortExposure whose stream stop throws still leaves the camera idle",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.hold_wait_image(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    fake.fail_from("stop");
    driver->abort_exposure();
    CHECK(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK_FALSE(frame_ready(*driver));
    fake.clear_fail("stop");
    fake.release_wait_image();
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a stream stop that throws before a binning change does not fail the exposure",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    fake.fail_from("stop");
    driver->start_exposure(0.01, true);
    CHECK(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("stop") >= 1);
    CHECK(fake.call_count("put_binning") == 1);
    fake.clear_fail("stop");
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - the destructor of a connected camera whose close throws does not throw",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.fail_from("close_camera");
    driver.reset();  // a throw out of the destructor would terminate the run
    CHECK(fake.call_count("close_camera") == 1);
}

// Issue #3835: a failed guide state read raises the SDK's error, never "finished"; the pulse is still running after it.
TEST_CASE("ToupTek Camera Driver - a failed IsPulseGuiding read raises the SDK error, not false",
          "[touptek][camera][unit][taskclock][issue3835]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    driver->pulse_guide(0, 500);
    REQUIRE(driver->get_is_pulse_guiding());
    fake.fail_from("is_guiding");
    std::string text;
    CHECK(error_code_of([&] { (void)driver->get_is_pulse_guiding(); }, &text) == AlpacaError::DriverException);
    CHECK(text.find("injected failure in is_guiding") != std::string::npos);
    CHECK(driver->get_connected());  // a generic SDK error is not a lost link
    fake.clear_fail("is_guiding");
    CHECK(driver->get_is_pulse_guiding());  // the failed read did not end the pulse
    fake.guiding = false;
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - IsPulseGuiding without a guide port is not implemented", "[touptek][camera][unit]") {
    auto fake = make_fake_camera(false);
    auto camera = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

TEST_CASE("ToupTek Camera Driver - PulseGuide refusals and the East and West directions",
          "[touptek][camera][unit][taskclock][coverage]") {
    using alpacacore::vendor::touptek::ToupGuideDirection;
    alpacacore::test::FakeTaskClock clock;
    {
        auto fake = make_fake_camera(false);  // no ST4 port
        auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
        alpacacore::test::check_portless_camera_pulse_guide(*driver);
        CHECK(fake.call_count("pulse_guide") == 0);
        require_alpaca_error([&] { driver->pulse_guide(0, 100); }, AlpacaError::NotImplemented);
        driver->set_connected(false);
    }
    auto fake = make_fake_camera(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    require_alpaca_error([&] { driver->pulse_guide(-1, 100); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(4, 100); }, AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->pulse_guide(0, 0); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("pulse_guide") == 0);
    driver->pulse_guide(2, 100);
    CHECK(fake.last_guide_direction == ToupGuideDirection::East);
    driver->pulse_guide(3, 100);
    CHECK(fake.last_guide_direction == ToupGuideDirection::West);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a refused pulse timer thread fails PulseGuide and leaves no pulse running",
          "[touptek][camera][unit][taskclock][coverage]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;  // the SDK would report the pulse as running
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    alpacacore::vendor::touptek::seams_for_testing(*driver).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    driver->set_connected(true);
    require_alpaca_error([&] { driver->pulse_guide(0, 100); }, AlpacaError::DriverException);
    CHECK_FALSE(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a CG register no listed mode matches reads as mode 0",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_cg = true;
    fake.cameras[0].supports_cghdr = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_readout_modes() == std::vector<std::string>{"HCG", "LCG", "HDR"});
    driver->set_readout_mode(2);  // HDR: the CG register reads 2
    CHECK(driver->get_readout_mode() == 2);
    driver->set_connected(false);

    // The same camera enumerated without HDR: the register still reads 2, which no mode lists.
    fake.cameras[0].supports_cghdr = false;
    driver->set_connected(true);
    REQUIRE(driver->get_readout_modes() == std::vector<std::string>{"HCG", "LCG"});
    CHECK(driver->get_readout_mode() == 0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a High Full Well only camera lists Normal and High Full Well",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_high_fullwell = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_readout_modes() == std::vector<std::string>{"Normal", "High Full Well"});
    driver->set_readout_mode(1);
    CHECK(fake.call_count("put_high_fullwell") == 1);
    CHECK(driver->get_readout_mode() == 1);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a disconnected in-range ReadoutMode or Offset write is NotConnected",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { driver->set_readout_mode(1); }, AlpacaError::InvalidValue);  // "Normal" only
    require_alpaca_error([&] { driver->set_readout_mode(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_offset(0); }, AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Camera Driver - Offset is not implemented on a camera without a black level",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();  // supports_blacklevel is false
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    require_alpaca_error([&] { (void)driver->get_offset(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_offset(0); }, AlpacaError::PropertyNotImplemented);
    // #2959, Falsified by: touptek_camera_driver.cpp:1774 the black-level check in offset_max_value() removed.
    require_alpaca_error([&] { (void)driver->get_offset_max(); }, AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - a start-up enumeration that throws leaves the identity to the connect",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.throw_from.insert("enumerate_cameras");
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    CHECK(driver->get_name() == "ToupTek Camera");
    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_name() != "ToupTek Camera");
    driver->set_connected(false);
}

TEST_CASE("ToupTek Camera Driver - at Debug level the exposure logs the frame size it got",
          "[touptek][camera][unit][coverage]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    LogCapture capture(alpacacore::logging::LogLevel::Debug, "ToupTek");
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(capture.has("Frame 1920x1080 for ROI 1920x1080 at bin 1"));
    driver->set_connected(false);
}

// --- #2959: the mutants a Mull run on the ToupTek camera driver left alive ---

// Falsified by: touptek_camera_driver.cpp:88 the std::all_of digit check replaced with true ("2026031x" reads
// "2026-03-1x"); also :88 `c <= '9'` becomes `c < '9'` (a date with a 9 is shown raw).
TEST_CASE("ToupTek Camera Driver - only an all-digit eight-character production date is shown as YYYY-MM-DD",
          "[touptek][camera][unit][firmware]") {
    auto fake = make_fake_camera();
    fake.firmware_version = "4.1.2";
    fake.production_date = "20190929";
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("4.1.2 (production date 2019-09-29)"));
    driver->set_connected(false);

    fake.production_date = "2026031x";
    driver->set_connected(true);
    CHECK(driver->get_device_firmware() == std::optional<std::string>("4.1.2 (production date 2026031x)"));
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:122 `version.empty()` replaced with false (an empty SDK version reads as
// an empty version, not as none).
TEST_CASE("ToupTek Camera Driver - an empty SDK version is no version", "[touptek][camera][unit][firmware]") {
    auto fake = make_fake_camera();
    fake.sdk_version = "";
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    CHECK(driver->get_device_sdk_version() == std::nullopt);
}

// Falsified by: touptek_camera_driver.cpp:241 the disconnect gate's `connected_.load()` replaced with false (a sync
// Disconnect of a connected camera while a no-op connect task is in flight returns at once and leaves it connected).
TEST_CASE("ToupTek Camera Driver - a sync Disconnect during an in-flight no-op connect disconnects at once",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Park the async connect's thread in its first log line, before it reaches set_connected(true).
    alpacacore::test::Latch parked;
    const auto previous_sink = alpacacore::logging::get_log_sink();
    const auto previous_level = alpacacore::logging::get_log_level();
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
    alpacacore::logging::set_log_sink(
        [&parked](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") parked.block();
        });
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);
    const bool connected_after = driver->get_connected();
    parked.release();
    alpacacore::logging::set_log_sink(previous_sink);
    alpacacore::logging::set_log_level(previous_level);
    REQUIRE(entered);
    CHECK_FALSE(connected_after);

    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());  // the recorded Disconnect also stops the connect task
}

// Falsified by: touptek_camera_driver.cpp:281 the connect gate's `connected_.load()` replaced with true (a connect
// that a newer Disconnect superseded still opens the camera).
TEST_CASE("ToupTek Camera Driver - a sync Disconnect before an async connect runs keeps the camera closed",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);

    alpacacore::test::Latch parked;
    const auto previous_sink = alpacacore::logging::get_log_sink();
    const auto previous_level = alpacacore::logging::get_log_level();
    alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
    alpacacore::logging::set_log_sink(
        [&parked](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
            if (message == "run_connection_task: entry connect=true") parked.block();
        });
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);  // recorded against the in-flight connect, returns at once
    parked.release();
    alpacacore::logging::set_log_sink(previous_sink);
    alpacacore::logging::set_log_level(previous_level);
    REQUIRE(entered);

    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_camera_by_id") == 0);
}

// Falsified by: touptek_camera_driver.cpp:340 `bit_depth_max > 8` becomes `>=` (an 8-bit camera gets BITDEPTH=1),
// or becomes `<=` (a 16-bit camera does not).
TEST_CASE("ToupTek Camera Driver - only a camera deeper than 8 bits gets the 16-bit BITDEPTH option",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(fake.call_count("put_bitdepth") == 1);
    driver->set_connected(false);

    auto fake8 = make_fake_camera();
    fake8.cameras[0].bit_depth_max = 8;
    fake8.raw_format = {0x59595959, 8};
    auto driver8 = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake8);
    driver8->set_connected(true);
    CHECK(fake8.call_count("put_bitdepth") == 0);
    driver8->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:371 `width > 0` becomes `>=` (a 0 width replaces the sensor size) or `<=`
// (a real open-camera size is ignored); also `height > 0` becomes `>=` or `<=` the same way.
TEST_CASE("ToupTek Camera Driver - the open camera's size replaces the enumerated one only when both are positive",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    fake.size = std::pair<int, int>{1280, 960};
    driver->set_connected(true);
    CHECK(driver->get_camera_x_size() == 1280);
    CHECK(driver->get_camera_y_size() == 960);
    driver->set_connected(false);

    fake.size = std::pair<int, int>{0, 1080};
    driver->set_connected(true);
    CHECK(driver->get_camera_x_size() == 1920);
    CHECK(driver->get_camera_y_size() == 1080);
    driver->set_connected(false);

    fake.size = std::pair<int, int>{1280, 0};
    driver->set_connected(true);
    CHECK(driver->get_camera_x_size() == 1920);
    CHECK(driver->get_camera_y_size() == 1080);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:387 `bpp > 0` becomes `>=` (MaxADU 0); also :399 `px > 0.0f` and :400
// `py > 0.0f` become `>=` (a 0 pixel size replaces the enumerated one).
TEST_CASE("ToupTek Camera Driver - zero answers from the format and pixel size reads keep the enumerated values",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.raw_format = {0x59595959, 0};
    fake.pixel_size_um = {0.0F, 4.5F};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_max_adu() == 65535);
    CHECK(near(driver->get_pixel_size_x(), 3.76));
    CHECK(near(driver->get_pixel_size_y(), 4.5));
    driver->set_connected(false);

    fake.pixel_size_um = {4.5F, 0.0F};
    driver->set_connected(true);
    CHECK(near(driver->get_pixel_size_x(), 4.5));
    CHECK(near(driver->get_pixel_size_y(), 3.76));
    driver->set_connected(false);
}

// Issue #3911: what the camera kept from an earlier session is not known, so the first exposure writes both, once.
TEST_CASE("ToupTek Camera Driver - only the first exposure after a connect sends the binning and the full-frame ROI",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_binning") == 1);
    CHECK(fake.call_count("put_roi") == 1);
    CHECK(fake.last_roi().width == static_cast<unsigned>(driver->get_camera_x_size()));
    CHECK(fake.last_roi().height == static_cast<unsigned>(driver->get_camera_y_size()));

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_binning") == 1);
    CHECK(fake.call_count("put_roi") == 1);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:494 the Disconnect's `serial_number_.clear()` is removed (UniqueID keeps
// the serial form after a Disconnect).
TEST_CASE("ToupTek Camera Driver - a Disconnect drops the serial UniqueID", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_unique_id() == "TOUPTEK_SN_FAKESN0001");
    driver->set_connected(false);
    CHECK(driver->get_unique_id() == "TOUPTEK_0");
}

// Falsified by: touptek_camera_driver.cpp:611 or :612 the TEC voltage or its maximum assigned 42; :614 `vmax <= 0`
// becomes `>` (every reading is 0) or `<` (a zero maximum divides); :615 the percentage initialised to 42, its `/`
// becomes `*` or its `* 100.0` becomes `/`; :616 `pct < 0.0` becomes `>=` or its clamp assigns 1; :617
// `pct > 100.0` becomes `<=` or its clamp assigns -100.
TEST_CASE("ToupTek Camera Driver - CoolerPower is the TEC voltage as a percentage of its maximum within 0 to 100",
          "[touptek][camera][unit][cooler]") {
    const auto cooler_power = [](int deci_v, int max_deci_v) {
        auto fake = make_fake_camera();
        fake.set_tec_state(true, -50);  // CoolerPower is zero while the cooler is off
        fake.tec_voltage_deciV = deci_v;
        fake.tec_voltage_max_deciV = max_deci_v;
        auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
        driver->set_connected(true);
        const double power = driver->get_cooler_power();
        driver->set_connected(false);
        return power;
    };
    CHECK(cooler_power(21, 42) == 50.0);
    CHECK(cooler_power(21, 84) == 25.0);
    CHECK(cooler_power(21, 0) == 0.0);
    CHECK(cooler_power(-5, 42) == 0.0);
    CHECK(cooler_power(50, 42) == 100.0);
}

// Falsified by: touptek_camera_driver.cpp:665 the Gain read replaced with 0 or 42; :683 `gain > range.max` becomes
// `>=` (the top of the range is InvalidValue).
TEST_CASE("ToupTek Camera Driver - a connected camera reads back each Gain it was set to up to the top of the range",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_gain_max() == 300);
    driver->set_gain(150);
    CHECK(driver->get_gain() == 150);
    driver->set_gain(300);
    CHECK(driver->get_gain() == 300);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:730 the SDK's is_guiding answer replaced with true (a pulse the SDK ended
// still reads as running); :731 the `pulse_guiding_.store(false)` removed (a later SDK true revives the ended pulse).
TEST_CASE("ToupTek Camera Driver - a pulse the SDK reports ended stays ended before its timer runs out",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the thermal poller's wait

    driver->pulse_guide(0, 500);
    REQUIRE(clock.wait_for_wait_count(2, 5s));  // the pulse timer's wait, held: only the SDK can end the pulse
    REQUIRE(driver->get_is_pulse_guiding());
    fake.guiding = false;
    CHECK_FALSE(driver->get_is_pulse_guiding());
    fake.guiding = true;
    CHECK_FALSE(driver->get_is_pulse_guiding());
    clock.advance(500ms);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:759 the empty-list check replaced with false (MaxBinX dereferences the end
// of an empty bin list).
TEST_CASE("ToupTek Camera Driver - a camera that lists no bins has MaxBinX 1", "[touptek][camera][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto info = alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One");
    info.supported_bins = {};
    fake.cameras.push_back(info);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_max_bin_x() == 1);
    CHECK(driver->get_max_bin_y() == 1);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:805 `offset < 0` becomes `<=` (Offset 0 is InvalidValue) or `offset > max`
// becomes `>=` (OffsetMax is InvalidValue).
TEST_CASE("ToupTek Camera Driver - Offset accepts both ends of its range", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_blacklevel = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_offset(0);
    CHECK(driver->get_offset() == 0);
    const int max = driver->get_offset_max();
    driver->set_offset(max);
    CHECK(driver->get_offset() == max);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:877 the HFW register read replaced with true (Normal reads back as High
// Full Well); :882 the mode search starts at 1 (mode 0 is reported through the unmatched-register warning).
TEST_CASE("ToupTek Camera Driver - a High Full Well only camera reads Normal back after leaving High Full Well",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_high_fullwell = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    LogCapture capture(alpacacore::logging::LogLevel::Warn, "ToupTek");
    driver->set_readout_mode(1);
    CHECK(driver->get_readout_mode() == 1);
    driver->set_readout_mode(0);
    CHECK(driver->get_readout_mode() == 0);
    CHECK_FALSE(capture.has("match no enumerated mode"));
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1019 `duration > kDefaultMaxPulseGuideMs` becomes `>=` (the maximum is
// InvalidValue); :1025 direction 0 sends South; :1026 direction 1 sends North.
TEST_CASE("ToupTek Camera Driver - PulseGuide sends North and South and accepts the maximum duration",
          "[touptek][camera][unit][taskclock]") {
    using alpacacore::vendor::touptek::ToupGuideDirection;
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    driver->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs);
    CHECK(fake.last_guide_direction == ToupGuideDirection::North);
    driver->pulse_guide(1, 100);
    CHECK(fake.last_guide_direction == ToupGuideDirection::South);
    CHECK(fake.call_count("pulse_guide") == 2);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1093 `tec_voltage_max_valid_ = true` assigned 0 (every thermal poll re-reads
// the TEC voltage maximum).
TEST_CASE("ToupTek Camera Driver - the TEC voltage maximum is read once per connection",
          "[touptek][camera][unit][taskclock][cooler]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return fake.call_count("get_tec_voltage_deciV") >= 1; }));
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    const int primed = fake.call_count("get_tec_voltage_deciV");
    clock.advance(1000ms);
    REQUIRE(clock.wait_for_woken_settled(5s));
    REQUIRE(fake.call_count("get_tec_voltage_deciV") == primed + 1);
    CHECK(fake.call_count("get_tec_voltage_max_deciV") == 1);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1188 the busy-body stop's `roi_dirty_ = true` assigned 0 (the restarted
// stream gets no ROI write).
TEST_CASE("ToupTek Camera Driver - the StartExposure that stops a body the watchdog left sends the ROI again",
          "[touptek][camera][unit][capture-session][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    clock.advance(16s);  // past 1 s + the 15 s margin
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    REQUIRE(fake.call_count("put_roi") == 1);

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_roi") == 2);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1195 the 16-bit pull assigned true or `bit_depth_max > 8` becomes `>=` (an
// 8-bit camera's frame is read as 16-bit pixel pairs).
TEST_CASE("ToupTek Camera Driver - an 8-bit camera's frame is read one byte per pixel", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.cameras[0].bit_depth_max = 8;
    fake.raw_format = {0x59595959, 8};
    fake.deliver_frame = true;
    fake.frame_bytes = {1, 2, 3, 4};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(driver->get_image_array().data == std::vector<std::int32_t>{1, 2, 3, 4});
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1197 or :1198 the StartX or StartY snapshot assigned 42, or :1232 the ROI x
// origin initialised to 42 (the ROI write misses the sub-frame origin); :1202 the ROI dirty snapshot assigned true
// (an unchanged sub-frame is written again); :1233 the ROI y origin initialised to 42, :1273 or :1274 the edge check
// `>` becomes `<=` (the ROI is pushed to the far edge), :1275 or :1276 `< 0` becomes `>= 0` (the origin is zeroed),
// :1277 or :1278 the ROI origin assigned 42; :1283 `roi_dirty_ = false` assigned 1 (every exposure writes the ROI).
TEST_CASE("ToupTek Camera Driver - a sub-frame ROI is written once at its StartX and StartY",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(100);
    driver->set_num_y(100);
    driver->set_start_x(10);
    driver->set_start_y(20);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    const auto roi = fake.last_roi();
    CHECK(roi.start_x == 10U);
    CHECK(roi.start_y == 20U);
    CHECK(roi.width == 100U);
    CHECK(roi.height == 100U);
    CHECK(fake.call_count("put_roi") == 1);

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_roi") == 1);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1232 or :1233 `start * bin` becomes `start / bin` (the binned origin lands at
// StartX / 2); :1248 `num_x & 1` becomes `num_x | 1` (an even NumX grows too); :1252 `bin >= 2` becomes `>` or `<`, or
// :1254 the grown span assigned 42 (an odd NumY at bin 2 is not grown to the next even output size).
TEST_CASE("ToupTek Camera Driver - a binned sub-frame ROI starts at StartX and StartY times the bin",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(4);
    driver->set_num_y(3);
    driver->set_start_x(10);
    driver->set_start_y(15);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    const auto roi = fake.last_roi();
    CHECK(roi.start_x == 20U);
    CHECK(roi.start_y == 30U);
    CHECK(roi.width == 8U);
    CHECK(roi.height == 8U);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1250 or :1254 `roi + grown <= even_max` becomes `<` (a grown span that ends
// exactly at the sensor edge is not used).
TEST_CASE("ToupTek Camera Driver - an odd binned NumX and NumY grow the span up to the sensor edge",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(959);
    driver->set_num_y(539);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    const auto roi = fake.last_roi();
    CHECK(roi.start_x == 0U);
    CHECK(roi.start_y == 0U);
    CHECK(roi.width == 1920U);
    CHECK(roi.height == 1080U);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1307 the failed body's `roi_dirty_ = true` after its stream stop assigned 0
// (the restarted stream gets no ROI write).
TEST_CASE("ToupTek Camera Driver - the exposure after a failed one sends the ROI again", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.01, true);  // deliver_frame is false: the body fails and stops its stream
    REQUIRE(wait_until([&] { return error_code_of([&] { (void)driver->get_image_ready(); }) != 0; }));
    REQUIRE(fake.call_count("put_roi") == 1);

    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_roi") == 2);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1504 the exposing flag assigned true, or `state == CameraState::Download`
// becomes `!=` (an idle camera takes the stop branch and keeps the frame).
TEST_CASE("ToupTek Camera Driver - an AbortExposure after a completed exposure drops its frame",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    driver->abort_exposure();
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1521 the AbortExposure's `roi_dirty_ = true` after its stream stop assigned
// 0 (the restarted stream gets no ROI write).
TEST_CASE("ToupTek Camera Driver - the exposure after an AbortExposure sends the ROI again",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    fake.hold_next_wait_image();
    driver->start_exposure(100.0, true);
    REQUIRE(fake.wait_for_held_image(5s));  // the ROI is written and the frame is integrating
    driver->abort_exposure();
    fake.release_wait_image();
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    REQUIRE(fake.call_count("put_roi") == 1);

    fake.deliver_frame = true;
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("put_roi") == 2);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1691 either `even_max / bin_` becomes `even_max * bin_` (a binned frame
// that runs one pixel past the sensor edge is accepted).
TEST_CASE("ToupTek Camera Driver - a binned frame one pixel past the sensor edge is refused",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(960);
    driver->set_num_y(540);
    driver->set_start_x(1);
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, AlpacaError::InvalidValue);
    driver->set_start_x(0);
    driver->set_start_y(1);
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, AlpacaError::InvalidValue);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1782 the reconnect's `temperature_cache_valid_ = false` assigned 1 (the
// previous connection's temperature is served).
TEST_CASE("ToupTek Camera Driver - a reconnect does not serve the previous connection's temperature",
          "[touptek][camera][unit][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") >= 1; }));
    (void)driver->get_ccd_temperature();
    driver->set_connected(false);

    fake.throw_from.insert("get_temperature_deciC");
    driver->set_connected(true);
    CHECK(error_code_of([&] { (void)driver->get_ccd_temperature(); }) == AlpacaError::DriverException);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1826 the connection check in set_bin_locked() removed (the enumerated
// camera's bins accept the write).
TEST_CASE("ToupTek Camera Driver - a disconnected in-range BinX write is NotConnected", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { driver->set_bin_x(2); }, AlpacaError::NotConnected);
}

// Falsified by: touptek_camera_driver.cpp:1896 the StartX setter's `roi_dirty_ = true` assigned 0 (the next exposure
// keeps the old ROI origin).
TEST_CASE("ToupTek Camera Driver - a StartX change between exposures moves the ROI", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(100);
    driver->set_num_y(100);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    REQUIRE(fake.last_roi().start_x == 0U);

    driver->set_start_x(10);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.last_roi().start_x == 10U);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1407 `got_h > INT_MAX` becomes `>=` (a height of exactly INT_MAX fails);
// :1918 `stride * 2` becomes `stride / 2` or :1922 `buffer.size() / row_bytes` becomes `*` (the layout claims more
// rows than the buffer holds and the frame fails).
TEST_CASE("ToupTek Camera Driver - a frame taller than the ROI is cut to the rows the buffer holds",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    for (const unsigned height : {100U, static_cast<unsigned>(std::numeric_limits<int>::max())}) {
        fake.delivered_dimensions = std::pair<unsigned, unsigned>{2U, height};
        driver->start_exposure(0.01, true);
        REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
        REQUIRE(driver->get_image_ready());
        const auto image = driver->get_image_array();
        CHECK(image.width == 2);
        CHECK(image.height == 2);
        CHECK(image.data == std::vector<std::int32_t>{1, 2, 3, 4});
    }
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:309 `cameras.empty()` replaced with false (the connect falls through to the
// index check and answers InvalidValue).
TEST_CASE("ToupTek Camera Driver - a connect with no camera attached is NotConnected", "[touptek][camera][unit]") {
    alpacacore::test::FakeToupTekSDK fake;  // no camera attached
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: touptek_camera_driver.cpp:312 `camera_index_ >= cameras.size()` becomes `>`, or `cameras.size()`
// replaced with 42 (the index one past the last camera is read out of bounds and opened).
TEST_CASE("ToupTek Camera Driver - a cameraIndex past the last camera is refused without opening one",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();  // one camera: index 0
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 1, fake);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
}

// Issue #3911: the SDK names the camera model, never the sensor part.
TEST_CASE("ToupTek Camera Driver - SensorName is empty, not the camera's model name", "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { (void)driver->get_sensor_name(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    REQUIRE(fake.cameras[0].model_name == "FakeCam Pro");
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp:1455 the body's `if (!failure) return;` test replaced with true (a body that
// ends with no failure and no frame falls through to the failure branch: "Exposure body ended after a stop: " with no
// failure text here, and std::rethrow_exception on a null exception_ptr when no stop is seen).
TEST_CASE("ToupTek Camera Driver - an AbortExposure during the frame read drops the frame with no failure logged",
          "[touptek][camera][unit]") {
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    std::mutex m;
    std::condition_variable cv;
    bool in_pull = false;
    bool stopped = false;
    fake.before_call = [&](const std::string& fn) {
        std::unique_lock<std::mutex> lock(m);
        if (fn == "pull_image") {
            in_pull = true;
            cv.notify_all();
            cv.wait_for(lock, 5s, [&] { return stopped; });  // the abort's SDK stop lands during the read
        } else if (fn == "stop" && in_pull) {
            stopped = true;
            cv.notify_all();
        }
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    LogCapture capture(alpacacore::logging::LogLevel::Debug, "ToupTek");
    driver->start_exposure(0.01, true);
    {
        std::unique_lock<std::mutex> lock(m);
        REQUIRE(cv.wait_for(lock, 5s, [&] { return in_pull; }));
    }
    driver->abort_exposure();  // joins the body
    {
        std::lock_guard<std::mutex> lock(m);
        CHECK(stopped);
    }
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK_FALSE(capture.has("Exposure body ended after a stop"));
    driver->set_connected(false);
}

// Issue #3371. ImageReady is true a moment before the body returns, so a client's next StartExposure can meet a body
// that is only returning. Its stream is clean: the start keeps it, and an AbortExposure recorded while that start waits
// leaves nothing to set up again.
// Falsified by: touptek_camera_driver.cpp start_exposure() `session_.busy() && stop_unclean_stream_locked()` becomes
// `session_.busy()`, or restore_unstarted() setting format_dirty_ or roi_dirty_ true whatever the start had (the next
// exposure restarts the stream, or writes the ROI, for nothing)
TEST_CASE("ToupTek Camera Driver - a StartExposure while the last frame's body is returning keeps the stream",
          "[touptek][camera][unit][capture-session][taskclock][issue3371]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    alpacacore::test::Latch published;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    alpacacore::vendor::touptek::seams_for_testing(*driver).frame_published.set([&] { published.block(); });
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    alpacacore::test::ReleaseLatchOnExit release{published};
    REQUIRE(published.wait_entered());
    REQUIRE(driver->get_image_ready());
    const int stops = fake.call_count("stop");
    const int restarts = fake.call_count("start_pull_mode");
    const int rois = fake.call_count("put_roi");
    const int triggers = fake.call_count("trigger");

    // Waits in the session for the returning body, its settings snapshot taken.
    auto start = alpacacore::test::async_on_clock(
        clock, [&] { return worker_code_of([&] { driver->start_exposure(0.01, true); }); });
    driver->abort_exposure();
    published.release();
    CHECK(start.get() == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(fake.call_count("trigger") == triggers);  // the aborted start ran no body

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    CHECK(fake.call_count("stop") == stops);
    CHECK(fake.call_count("start_pull_mode") == restarts);
    CHECK(fake.call_count("put_roi") == rois);
    driver->set_connected(false);
}

// Issue #3371. Falsified by: touptek_camera_driver.cpp stop_exposure() `exposing` without its
// `|| state == CameraState::Download` (AbortExposure returns with CameraState still Download, and the stopped exposure
// is then kept as a failure that ImageReady raises)
TEST_CASE("ToupTek Camera Driver - an AbortExposure during the download drops the frame without a failure",
          "[touptek][camera][unit][capture-session][issue3371]") {
    alpacacore::test::Latch downloading;
    // The body logs the frame it read in CameraState Download, before it publishes it.
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Debug, [&](auto, std::string_view message) {
        if (message.starts_with("Frame ")) downloading.block();
    });
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    // The abort's SDK stop runs under the driver lock the body needs to publish, so the stop always comes first.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "stop") downloading.release();
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    alpacacore::test::ReleaseLatchOnExit release{downloading};
    REQUIRE(downloading.wait_entered());
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Download);

    driver->abort_exposure();
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(error_code_of([&] { CHECK_FALSE(driver->get_image_ready()); }) == 0);
    driver->set_connected(false);
}

namespace {

// The text of the NotConnected a call raises; fails the case when it raises anything else.
template <typename Fn>
std::string not_connected_text(Fn&& fn) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        REQUIRE(e.error_code() == alpacacore::AlpacaError::NotConnected);
        return e.what();
    }
    FAIL("expected NotConnected");
    return {};
}

}  // namespace

// The SDK's own TOUPCAM_EVENT_DISCONNECTED on an idle camera: the loss is found with no call, the poller closes the
// dead handle, and the next Connect relinks (decision 0009).
TEST_CASE("ToupTek Camera Driver - an SDK disconnected event is a lost link; the next Connect clears it (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    using alpacacore::vendor::touptek::consume_link_lost_at_for_testing;
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller is waiting out its first interval
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());

    clock.advance(1s);
    const auto lost_at = clock.now();
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("disconnected") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_camera_state(); }) == reason);
    alpacacore::test::check_camera_static_reads_not_connected(*driver);

    clock.advance(5s);
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);  // a second event is not a second loss
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);            // stamped once

    // The poller's next tick closes the dead handle.
    clock.advance(1s);
    CHECK(wait_until([&] { return fake.call_count("close_camera") == 1; }));

    driver->set_connected(true);  // the relink reopens the camera and clears the reason
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());  // the Connect consumed it
    CHECK(fake.call_count("open_camera_by_id") == 2);
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

TEST_CASE(
    "ToupTek Camera Driver - a removal code on a device call is a lost link; a Disconnect of it completes (#3254)",
    "[touptek][camera][unit][link][issue3254]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    fake.set_device_gone(true);
    const std::string reason = not_connected_text([&] { (void)driver->get_cooler_on(); });
    CHECK(reason.find("device not found") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault() == reason);

    CHECK_NOTHROW(driver->set_connected(false));  // drops the reason and closes the handle
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_camera") == 1);
    fake.set_device_gone(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

TEST_CASE("ToupTek Camera Driver - a loss during an exposure fails it; the relink joins the body (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    auto fake = make_fake_camera();
    fake.hold_wait_image(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(100.0, true);
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    // The body stops and restarts the stream before its trigger, and a stopped stream raises no event.
    REQUIRE(wait_until([&] { return fake.call_count("trigger") > 0; }, 5s));

    const int stops_before = fake.call_count("stop");
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().find("disconnected") != std::string::npos);
    // The loss fails the exposure, which cancels the body: it stops its stream without waiting for the relink.
    CHECK(wait_until([&] { return fake.call_count("stop") > stops_before; }, 5s));

    driver->set_connected(true);  // joins the failed body, closes the dead handle, reopens
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());  // the loss failure went with the joined body
    CHECK(fake.call_count("open_camera_by_id") == 2);
    CHECK(fake.call_count("close_camera") == 1);
    fake.hold_wait_image(false);
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

// Issue #3835: a camera pulled during a pulse. The poll that finds the loss and every later one raise the loss reason;
// `false` would tell the guiding client that the pulse ended.
TEST_CASE("ToupTek Camera Driver - IsPulseGuiding on a lost link raises the loss reason, not false",
          "[touptek][camera][unit][link][issue3835]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    fake.guiding = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the thermal poller is parked, so the poll below finds the loss
    driver->pulse_guide(0, 500);
    REQUIRE(driver->get_is_pulse_guiding());

    fake.set_device_gone(true);
    const std::string found = not_connected_text([&] { (void)driver->get_is_pulse_guiding(); });
    CHECK(found.find("device not found") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(found == driver->get_link_fault());
    CHECK(not_connected_text([&] { (void)driver->get_is_pulse_guiding(); }) == found);  // the next poll too

    fake.set_device_gone(false);
    driver->set_connected(false);
}

// The thermal poller's own read meets the pulled camera: an idle camera is found without any client call.
TEST_CASE("ToupTek Camera Driver - a removal code on the thermal poller's read is a lost link (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller is waiting out its first interval

    fake.set_device_gone(true);
    clock.advance(1s);
    REQUIRE(wait_until([&] { return !driver->get_connected(); }));
    CHECK(driver->get_link_fault().find("device not found") != std::string::npos);
    CHECK(driver->get_device_state().empty());

    fake.set_device_gone(false);
    driver->set_connected(true);  // the relink closes the handle the poller left and reopens
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

// The destructor of a lost camera closes the handle the loss left open (the poller had not ticked yet).
TEST_CASE("ToupTek Camera Driver - destroying a lost camera closes its handle (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    {
        auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
        driver->set_connected(true);
        REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller's first tick is over and it waits for the next
        fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
        REQUIRE_FALSE(driver->get_connected());
        CHECK(fake.call_count("close_camera") == 0);  // no later poller tick has run
    }
    CHECK(fake.call_count("open_camera_by_id") == 1);
    CHECK(fake.call_count("close_camera") == 1);
}

// The loss lands after StartExposure's connection check, inside its first SDK call: the exposure must not start.
TEST_CASE("ToupTek Camera Driver - a StartExposure that meets a loss after its connection check is refused (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    auto fake = make_fake_camera();
    std::atomic<bool> armed{false};
    // Set before the driver is made and switched by `armed`: the thermal poller reads the hook on its own thread.
    fake.before_call = [&](const std::string& fn) {
        if (armed && fn == "get_exposure_range") fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    armed = true;

    CHECK(not_connected_text([&] { driver->start_exposure(0.01, true); }).find("disconnected") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("trigger") == 0);
}

// The loss lands while a Disconnect tears down (the SDK event during the body's join): the Disconnect still closes
// the handle and drops the reason (decision 0009 rule 5), it is not taken for a redundant one.
TEST_CASE("ToupTek Camera Driver - a loss during a Disconnect's teardown still closes the handle (#3254)",
          "[touptek][camera][unit][link][issue3254]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    alpacacore::vendor::touptek::seams_for_testing(*driver).disconnect_gap.set(
        [&] { fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected); });

    driver->set_connected(false);
    alpacacore::vendor::touptek::seams_for_testing(*driver).disconnect_gap.set(nullptr);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_camera") == 1);
}

// The setters hold readout_mutex_ across their SDK calls; a removal code from one of them is loss evidence like any
// other device call's, and so is one on the ReadoutMode read and on an abort's stream stop. The clock is never
// advanced, so the thermal poller cannot find the pull first.
TEST_CASE("ToupTek Camera Driver - a removal code on a register write, ReadoutMode or a stop is a lost link (#3689)",
          "[touptek][camera][unit][link][issue3689]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.cameras[0].supports_cg = true;
    fake.cameras[0].supports_high_fullwell = true;
    fake.cameras[0].supports_blacklevel = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller's first tick is over
    const int gain = driver->get_gain_min();

    const auto check_lost = [&](auto&& call) {
        fake.set_device_gone(true);
        const std::string reason = not_connected_text(call);
        CHECK(reason.find("device not found") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_link_fault() == reason);
    };
    SECTION("Gain") {
        check_lost([&] { driver->set_gain(gain); });
    }
    SECTION("Offset") {
        check_lost([&] { driver->set_offset(0); });
    }
    SECTION("ReadoutMode write") {
        check_lost([&] { driver->set_readout_mode(0); });
    }
    SECTION("ReadoutMode read") {
        check_lost([&] { (void)driver->get_readout_mode(); });
    }
    SECTION("AbortExposure") {
        fake.hold_wait_image(true);
        driver->start_exposure(100.0, true);
        REQUIRE(wait_until([&] { return fake.call_count("trigger") == 1; }, 5s));
        fake.set_device_gone(true);
        CHECK_NOTHROW(driver->abort_exposure());  // the exposure is over either way
        CHECK_FALSE(driver->get_connected());
        CHECK(driver->get_link_fault().find("device not found") != std::string::npos);
    }

    fake.set_device_gone(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

// A write that reaches the lock after the link was lost, with the dead handle still open, must not reach the SDK.
TEST_CASE("ToupTek Camera Driver - ReadoutMode on a lost camera is refused before the SDK (#3689)",
          "[touptek][camera][unit][link][issue3689]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: the poller does not close the dead handle
    auto fake = make_fake_camera();
    fake.cameras[0].supports_cg = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    const int writes = fake.call_count("put_cg");

    CHECK(not_connected_text([&] { driver->set_readout_mode(0); }) == driver->get_link_fault());
    CHECK(fake.call_count("put_cg") == writes);
}

TEST_CASE("ToupTek Camera Driver - a removal code in the exposure body is a lost link (#3689)",
          "[touptek][camera][unit][link][issue3689]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: only the body can find the pull
    auto fake = make_fake_camera();
    // The last call before the trigger: the link is open when the exposure starts and the body meets the pull. The
    // stream stop after it answers with success, so the body's own error is the only evidence.
    fake.before_call = [&](const std::string& fn) {
        if (fn == "put_exposure_us") fake.set_device_gone(true);
        if (fn == "stop") fake.set_device_gone(false);
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller's first tick is over
    driver->start_exposure(0.01, true);

    REQUIRE(wait_until([&] { return !driver->get_connected(); }, 5s));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("device not found") != std::string::npos);
    CHECK(not_connected_text([&] { (void)driver->get_image_ready(); }) == reason);

    driver->set_connected(false);  // joins the body
    fake.before_call = nullptr;
    fake.set_device_gone(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

TEST_CASE("ToupTek Camera Driver - an SDK disconnected event during Connect is a lost link (#3689)",
          "[touptek][camera][unit][link][issue3689]") {
    auto fake = make_fake_camera();
    fake.after_start_pull_mode = [&] { fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected); };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault() == "ToupTek camera disconnected (SDK event)");
    CHECK(wait_until([&] { return fake.call_count("close_camera") == 1; }, 5s));  // the poller closes the handle

    fake.after_start_pull_mode = nullptr;
    driver->set_connected(true);  // the earlier event does not count against a new open
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

// --- Issue #3922 ------------------------------------------------------------

// Falsified by: touptek_camera_driver.cpp cooler_write() sending while an exposure runs.
TEST_CASE("ToupTek Camera Driver - the cooler members send nothing during an exposure and the writes follow it (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    alpacacore::test::check_cooler_through_an_exposure(*driver, fake, clock);
}

// Back-to-back exposures leave the poller no idle tick, so the next StartExposure sends the write before its trigger.
// Falsified by: touptek_camera_driver.cpp start_exposure() without send_held_cooler_writes_locked().
TEST_CASE("ToupTek Camera Driver - a held cooler write is sent before the next exposure's trigger (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.deliver_frame = true;
    std::mutex order_mutex;
    std::vector<std::string> order;
    fake.before_call = [&](const std::string& fn) {
        if (fn != "trigger" && fn != "put_tec_enable") return;
        std::lock_guard<std::mutex> lock(order_mutex);
        order.push_back(fn);
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    driver->set_cooler_on(true);
    CHECK(fake.call_count("put_tec_enable") == 0);
    fake.release_wait_image();
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));

    driver->start_exposure(1.0, true);  // the clock never moved: the poller has not ticked
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == 2; }));
    {
        std::lock_guard<std::mutex> lock(order_mutex);
        CHECK(order == std::vector<std::string>{"trigger", "put_tec_enable", "trigger"});
    }
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp set_connected() without send_held_cooler_writes_locked() before the close.
TEST_CASE("ToupTek Camera Driver - a Disconnect during an exposure sends the held cooler write first (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);
    int writes_at_close = -1;
    fake.before_call = [&](const std::string& fn) {
        if (fn == "close_camera") writes_at_close = fake.call_count("put_tec_enable");
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == 1; }));
    driver->set_cooler_on(false);
    CHECK(fake.call_count("put_tec_enable") == 0);

    driver->set_connected(false);
    CHECK(writes_at_close == 1);
}

// Falsified by: touptek_camera_driver.cpp send_held() dropping the error it caught.
TEST_CASE("ToupTek Camera Driver - a held cooler write that fails is raised until the next write (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == 1; }));
    driver->set_cooler_on(false);
    driver->set_set_ccd_temperature(40.0);  // outside the camera's range, which only the write itself finds
    fake.fail_from("put_tec_enable");
    LogCapture warnings(alpacacore::logging::LogLevel::Warn, "ToupTek");
    driver->abort_exposure();
    fake.release_wait_image();
    REQUIRE(wait_until([&] {
        clock.advance(1s);
        return fake.call_count("put_tec_target_deciC") == 1;
    }));

    std::string text;
    CHECK(error_code_of([&] { (void)driver->get_cooler_on(); }, &text) == AlpacaError::DriverException);
    CHECK_FALSE(warnings.has("held during the exposure"));  // a client's value caused it (decision 0007 rule 9)
    CHECK(text.find("injected failure in put_tec_enable") != std::string::npos);
    require_alpaca_error([&] { (void)driver->get_cooler_on(); }, AlpacaError::DriverException);  // kept
    require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());

    fake.clear_fail("put_tec_enable");
    driver->set_cooler_on(true);
    CHECK(driver->get_cooler_on());
    driver->set_set_ccd_temperature(-20.0);
    CHECK(near(driver->get_set_ccd_temperature(), -20.0));
    driver->set_connected(false);
}

// Issue #4020: the getter raises a failed held write until the next write, and that write can fail too.
// Falsified by: touptek_camera_driver.cpp cooler_write() without `setting.failure.clear();` before the write.
TEST_CASE("ToupTek Camera Driver - a refused cooler write ends the failure of the held write before it",
          "[touptek][camera][unit][taskclock][cooler]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == 1; }));
    driver->set_cooler_on(false);
    driver->set_set_ccd_temperature(40.0);  // outside the camera's range
    fake.fail_from("put_tec_enable");
    driver->abort_exposure();
    fake.release_wait_image();
    REQUIRE(wait_until([&] {
        clock.advance(1s);
        return fake.call_count("put_tec_target_deciC") == 1;
    }));
    require_alpaca_error([&] { (void)driver->get_cooler_on(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, AlpacaError::DriverException);

    CHECK_THROWS_AS(driver->set_cooler_on(false), alpacacore::AlpacaException);
    CHECK_THROWS_AS(driver->set_set_ccd_temperature(50.0), alpacacore::AlpacaException);
    CHECK(driver->get_cooler_on());  // the camera's own state
    CHECK(near(driver->get_set_ccd_temperature(), -5.0));
    driver->set_connected(false);
}

// Issue #4020: the frame is ready, and the poll has not sent the held write yet. A later write that the camera refuses
// does not take the place of the held one.
// Falsified by: touptek_camera_driver.cpp cooler_write() with `setting = {};` for its `setting.failure.clear();`.
TEST_CASE("ToupTek Camera Driver - a refused cooler write leaves an accepted one that still waits to be sent",
          "[touptek][camera][unit][taskclock][cooler]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    driver->set_set_ccd_temperature(-10.0);
    driver->set_cooler_on(false);
    fake.release_wait_image();
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));

    CHECK_THROWS_AS(driver->set_set_ccd_temperature(50.0), alpacacore::AlpacaException);  // outside the range
    fake.fail_from("put_tec_enable");
    CHECK_THROWS_AS(driver->set_cooler_on(true), alpacacore::AlpacaException);
    fake.clear_fail("put_tec_enable");
    CHECK(near(driver->get_set_ccd_temperature(), -10.0));
    CHECK_FALSE(driver->get_cooler_on());

    REQUIRE(wait_until([&] {
        clock.advance(1s);
        return fake.call_count("put_tec_enable") == 2;  // the refused one, then the held one
    }));
    CHECK(fake.call_count("put_tec_target_deciC") == 2);
    CHECK(near(driver->get_set_ccd_temperature(), -10.0));  // the camera's own state
    CHECK_FALSE(driver->get_cooler_on());
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp send_held() keeping a removal code as a failed write, not a lost link.
TEST_CASE("ToupTek Camera Driver - a held cooler write that meets a pulled camera is a lost link (#3922)",
          "[touptek][camera][unit][taskclock][cooler][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    fake.deliver_frame = true;
    fake.hold_next_wait_image();
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(5s));
    driver->set_cooler_on(true);
    fake.release_wait_image();
    REQUIRE(wait_until([&] { return frame_ready(*driver); }));
    const int temperature_reads = fake.call_count("get_temperature_deciC");
    LogCapture warnings(alpacacore::logging::LogLevel::Warn, "ToupTek");
    fake.set_device_gone(true);
    REQUIRE(wait_until([&] {
        clock.advance(1s);
        return !driver->get_connected();
    }));
    CHECK(warnings.has("Camera lost"));
    CHECK(fake.call_count("put_tec_enable") == 1);
    CHECK(fake.call_count("get_temperature_deciC") == temperature_reads);  // the write itself found the loss
    CHECK(driver->get_link_fault().find("device not found") != std::string::npos);
    fake.set_device_gone(false);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp cooler_read() reading the camera during an exposure when no value is known.
TEST_CASE("ToupTek Camera Driver - a cooler state never read is refused during an exposure, not read (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.fail_from("get_tec_enable");
    fake.fail_from("get_tec_target_deciC");
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));  // the Connect does not fail over it
    fake.hold_wait_image(true);
    driver->start_exposure(100.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") == 1; }));
    fake.clear_fail("get_tec_enable");
    fake.clear_fail("get_tec_target_deciC");
    const int calls = alpacacore::test::cooler_calls(fake);
    require_alpaca_error([&] { (void)driver->get_cooler_on(); }, AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, AlpacaError::InvalidOperation);
    CHECK(alpacacore::test::cooler_calls(fake) == calls);
    driver->set_connected(false);
}

// ICameraV4: CoolerPower "must return zero if CoolerOn is False". The TEC voltage read is up to 3 s old.
// Falsified by: touptek_camera_driver.cpp get_cooler_power() without its cooler-off check.
TEST_CASE("ToupTek Camera Driver - CoolerPower is zero at once after CoolerOn=false (#3922)",
          "[touptek][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    fake.set_tec_state(true, -50);
    fake.tec_voltage_deciV = 21;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, 5s));
    CHECK(driver->get_cooler_power() == 50.0);
    driver->set_cooler_on(false);
    CHECK(driver->get_cooler_power() == 0.0);
    driver->set_connected(false);
}

// toupcam.h, TOUPCAM_OPTION_TECTARGET: "-2730" or below selects the model's default target.
// Falsified by: touptek_camera_driver.cpp set_set_ccd_temperature() with its lower bound at the int minimum.
TEST_CASE("ToupTek Camera Driver - a set point that means the model's default target is InvalidValue (#3922)",
          "[touptek][camera][unit][cooler][issue3922]") {
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { driver->set_set_ccd_temperature(-273.0); }, AlpacaError::InvalidValue);
    driver->set_connected(true);
    for (const double setpoint : {-272.95, -273.0, -273.15}) {
        INFO("set point " << setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, AlpacaError::InvalidValue);
    }
    CHECK(fake.call_count("put_tec_target_deciC") == 0);
    // The last tenth above it is the camera's to judge.
    require_alpaca_error([&] { driver->set_set_ccd_temperature(-272.9); }, AlpacaError::InvalidValue);
    CHECK(fake.call_count("put_tec_target_deciC") == 1);
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp set_set_ccd_temperature() without require_ccd_setpoint() (the write is held
// and answers success).
TEST_CASE("ToupTek Camera Driver - SetCCDTemperature without a TEC is not implemented, also during an exposure (#3922)",
          "[touptek][camera][unit][cooler][issue3922]") {
    auto fake = make_fake_camera();
    fake.cameras[0].supports_cooler = false;
    fake.cameras[0].supports_tec_onoff = false;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    fake.hold_wait_image(true);
    for (const bool exposing : {false, true}) {
        INFO("exposing " << exposing);
        if (exposing) driver->start_exposure(100.0, true);
        require_alpaca_error([&] { (void)driver->get_set_ccd_temperature(); }, AlpacaError::PropertyNotImplemented);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(-10.0); }, AlpacaError::PropertyNotImplemented);
    }
    driver->set_connected(false);
}

// Falsified by: touptek_camera_driver.cpp get_is_pulse_guiding() clearing pulse_guiding_ after seams_.guiding_read().
TEST_CASE("ToupTek Camera Driver - an IsPulseGuiding read does not end a pulse that starts during it (#3922)",
          "[touptek][camera][unit][taskclock][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the thermal poller's wait
    driver->pulse_guide(0, 500);
    auto& seam = alpacacore::vendor::touptek::seams_for_testing(*driver).guiding_read;
    seam.set([&] {
        seam.set(nullptr);
        fake.guiding = true;  // the camera answered "ended" for the first pulse; the next one starts here
        driver->pulse_guide(1, 500);
    });
    (void)driver->get_is_pulse_guiding();
    CHECK(driver->get_is_pulse_guiding());
    driver->set_connected(false);
}

// A Connect to a lost camera, then a Disconnect before the Connect ran: the Disconnect wins and does what a
// Disconnect of a lost link does (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("ToupTek Camera Driver - a Disconnect that overtakes a lost camera's Connect clears the loss (#3922)",
          "[touptek][camera][unit][taskclock][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_wait_count(1, 5s));  // the poller does not tick again: the clock stands still
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("open_camera_by_id") == 1);
    CHECK(fake.call_count("close_camera") == 1);  // the dead handle is not kept

    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("ToupTek Camera Driver - the test seams refuse another vendor's driver",
          "[touptek][camera][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::touptek::seams_for_testing(*other), std::bad_cast);
}
#endif
