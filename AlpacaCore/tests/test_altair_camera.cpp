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

// Altair camera driver: the ToupTek camera driver with Altair identity over
// the Altair SDK. Every case runs over FakeToupTekSDK through the same seam
// AltairSDKWrapper implements, so none of them touches libaltaircam or USB,
// and the connected cases are deterministic. The fake camera mirrors the
// ALTAIR178M3 the driver was validated on: mono, uncooled, ST4.

#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/altair/altair_camera_driver.h>
#include <alpacacore/version.h>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "../src/catalog/builtin_descriptors.h"
#include "camera_pulse_guide_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"
#include "toupcam_thermal_checks.h"

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeToupTekSDK;

namespace {

using alpacacore::test::require_alpaca_error;

// An IMX178 mono camera with no cooler, as libaltaircam 60.31589 enumerates
// the ALTAIR178M3 (USB 16d0:0d82, 3040x2048, 2.40 um, flags CMOS | MONO |
// USB30 | ST4 | GETTEMPERATURE | RAW14 | BLACKLEVEL | TRIGGER_SOFTWARE).
FakeToupTekSDK::ToupCameraInfo altair_178m(const std::string& id) {
    auto info = FakeToupTekSDK::default_camera(id, "ALTAIR178M3");
    info.model_name = "ALTAIR178M3";
    info.max_width = 3040;
    info.max_height = 2048;
    info.pixel_size_um_x = 2.4F;
    info.pixel_size_um_y = 2.4F;
    info.is_color = false;
    info.supported_bins = {1, 2, 3, 4};
    info.supports_pulse_guide = true;
    info.supports_blacklevel = true;
    info.supports_cooler = false;
    info.supports_tec_onoff = false;
    info.supports_heat = false;
    info.supports_fan = false;
    info.max_fan_speed = 0;
    info.bit_depth_max = 14;
    return info;
}

FakeToupTekSDK make_fake_with_178m() {
    FakeToupTekSDK fake;
    fake.cameras.push_back(altair_178m("altair-178m-0"));
    return fake;
}

}  // namespace

TEST_CASE("Altair Camera Driver - Defaults", "[altair][camera][unit]") {
    FakeToupTekSDK fake;  // no camera attached
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Altair Camera");
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == false);
    CHECK(driver->get_can_asymmetric_bin() == false);
}

TEST_CASE(
    "Altair Camera Driver - The default FakeToupTekSDK camera takes every bin and refuses a TEC set point out of range",
    "[altair][camera][unit]") {
    // Falsified by: default_camera() listing bins 1, 2 and 4 under MaxBin 4 (bin 3 refused), or the fake TEC storing
    // any set point (-273.25 C and 100 C accepted where the SDK answers E_INVALIDARG): the Altair row shares both.
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("altair-0", "Altair One"));
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    driver->set_connected(true);

    REQUIRE(driver->get_max_bin_x() == 4);
    for (int bin = 1; bin <= driver->get_max_bin_x(); ++bin) {
        INFO("bin " << bin);
        driver->set_bin_x(bin);
        CHECK(driver->get_bin_x() == bin);
    }
    for (const double setpoint : {-273.25, 100.0}) {
        INFO("set point " << setpoint);
        require_alpaca_error([&] { driver->set_set_ccd_temperature(setpoint); }, alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_set_ccd_temperature(-10.0);
    CHECK(driver->get_set_ccd_temperature() == Catch::Approx(-10.0));

    driver->set_connected(false);
}

TEST_CASE("Altair Camera Driver - Device metadata", "[altair][camera][unit]") {
    FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::altair::create_altair_camera(3, 1, fake);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Altair Camera Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Altair Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    // No serial number until connected: the unique id falls back to the device
    // number, under the Altair prefix so it can never collide with a ToupTek
    // camera's id on the same server.
    CHECK(driver->get_unique_id() == "ALTAIR_3");
}

TEST_CASE("Altair Camera Driver - Connected identity comes from the Altair SDK", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.last_opened_id == "altair-178m-0");
    CHECK(fake.ref_count("altair-178m-0") == 1);
    CHECK(driver->get_name() == "ALTAIR178M3");
    CHECK(driver->get_sensor_name().empty());  // the SDK names the camera model, never the sensor part (#3911)
    CHECK(driver->get_unique_id() == "ALTAIR_SN_FAKESN0001");
    CHECK(driver->get_camera_x_size() == 3040);
    CHECK(driver->get_camera_y_size() == 2048);
    // Connect reads the pixel size from the SDK's get_PixelSize, which wins over
    // the enumerated model value; the fake answers 3.76 there.
    CHECK(driver->get_pixel_size_x() == Catch::Approx(3.76));
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
    CHECK(driver->get_can_pulse_guide() == true);
    CHECK(driver->get_can_set_ccd_temperature() == false);
    CHECK(driver->get_can_get_cooler_power() == false);

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("altair-178m-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

// Issue #1997: Altair rides the ToupTek driver, so the web UI rows come from the same connect-time cache. Falsified
// by: touptek_camera_driver.cpp get_device_sdk_version() reading sdk_.get_sdk_version() on every call.
TEST_CASE("Altair Camera Driver - firmware and SDK version come from the Altair SDK at connect",
          "[altair][camera][unit][firmware]") {
    auto fake = make_fake_with_178m();
    fake.sdk_version = "60.31589.20260531";
    fake.firmware_version = "3.2.1.20140922";
    fake.hw_version = "3.12";
    fake.fpga_version = "1.13";
    fake.production_date = "20150327";
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    const int sdk_reads = fake.call_count("get_sdk_version");

    CHECK(driver->get_device_firmware() == std::nullopt);
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31589.20260531"));
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int firmware_reads = fake.call_count("get_firmware_version");
    CHECK(driver->get_device_firmware() ==
          std::optional<std::string>("3.2.1.20140922 (hardware 3.12, FPGA 1.13, production date 2015-03-27)"));
    CHECK(driver->get_device_sdk_version() == std::optional<std::string>("60.31589.20260531"));
    CHECK(driver->get_driver_info() == "AlpacaCore Altair Camera Driver");
    // The getters made no SDK call: the version was read once, at construction, the firmware once, at connect.
    CHECK(fake.call_count("get_firmware_version") == firmware_reads);
    CHECK(fake.call_count("get_sdk_version") == sdk_reads);

    driver->set_connected(false);
    CHECK(driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("Altair Camera Driver - Not connected throws", "[altair][camera][unit]") {
    FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    require_alpaca_error([&]() { driver->start_exposure(1.0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->stop_exposure(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->abort_exposure(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_array(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_readout_mode(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_offset(0); }, AlpacaError::NotConnected);
}

TEST_CASE("Altair Camera Driver - Connect refuses a missing camera", "[altair][camera][unit]") {
    // Nothing enumerated: the connect refusal names the brand the operator
    // configured, not ToupTek.
    FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    try {
        driver->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == AlpacaError::NotConnected);
        CHECK(std::string(ex.what()).find("Altair") != std::string::npos);
    }
    CHECK_FALSE(driver->get_connected());

    // An index past the enumerated cameras is InvalidValue, and opens nothing.
    auto fake_one = make_fake_with_178m();
    auto second = alpacacore::vendor::altair::create_altair_camera(0, 1, fake_one);
    require_alpaca_error([&]() { second->set_connected(true); }, AlpacaError::InvalidValue);
    CHECK(fake_one.physical_opens == 0);
}

// The catalog factory hands the entry's cameraIndex to the driver: index 1 of two cameras opens the second one, where
// a fixed 0 would open the first and any index past the two would refuse the connect.
TEST_CASE("Altair Camera Driver - the catalog factory opens the configured cameraIndex", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    fake.cameras.push_back(altair_178m("altair-178m-1"));
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_altair_schema(catalog);
    alpacacore::catalog::register_altair_camera_factory(catalog, fake);
    alpacacore::catalog::DeviceConfig config;
    config.set("cameraIndex", std::int64_t{1});

    const alpacacore::catalog::DeviceKey key{"altair", alpacacore::DeviceType::Camera};
    auto driver = catalog.bind(key, config, 0, {alpacacore::catalog::Source::Persisted, {}}).driver;
    driver->set_connected(true);
    CHECK(fake.last_opened_id == "altair-178m-1");
    driver->set_connected(false);
}

// Issue #4124: the entry's serial number picks the camera, in either listing order.
TEST_CASE("Altair Camera Driver - a stored serial number opens its camera in either order", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    fake.cameras.push_back(altair_178m("altair-178m-1"));
    fake.serials = {{"altair-178m-0", "AL0001"}, {"altair-178m-1", "AL0002"}};
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_altair_schema(catalog);
    alpacacore::catalog::register_altair_camera_factory(catalog, fake);
    alpacacore::catalog::DeviceConfig config;
    config.set("cameraIndex", std::int64_t{0});
    config.set("serialNumber", std::string("AL0002"));
    const alpacacore::catalog::DeviceKey key{"altair", alpacacore::DeviceType::Camera};
    auto driver = catalog.bind(key, config, 0, {alpacacore::catalog::Source::Persisted, {}}).driver;
    for (int round = 0; round < 2; ++round) {
        driver->set_connected(true);
        CHECK(fake.ref_count("altair-178m-1") == 1);
        CHECK(fake.ref_count("altair-178m-0") == 0);
        driver->set_connected(false);
        std::swap(fake.cameras[0], fake.cameras[1]);
    }
}

TEST_CASE("Altair Camera Driver - Unsupported actions", "[altair][camera][unit]") {
    FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);
}

TEST_CASE("Altair Camera Driver - Value range validation", "[altair][camera][unit]") {
    FakeToupTekSDK fake;
    auto disconnected = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    // The readout-mode index is range-checked before the connection check.
    require_alpaca_error([&]() { disconnected->set_readout_mode(-1); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { disconnected->set_readout_mode(999999); }, AlpacaError::InvalidValue);

    auto fake_cam = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake_cam);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    require_alpaca_error([&]() { driver->start_exposure(-0.1, true); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_bin_x(0); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_bin_x(5); }, AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_gain(99); }, AlpacaError::InvalidValue);  // fake range [100, 300]
    require_alpaca_error([&]() { driver->set_gain(301); }, AlpacaError::InvalidValue);

    driver->set_connected(false);
    CHECK(fake_cam.physical_opens == fake_cam.physical_closes);
}

TEST_CASE("Altair Camera Driver - IsPulseGuiding without a guide port is not implemented", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    fake.cameras.front().supports_pulse_guide = false;
    auto camera = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

TEST_CASE("Altair Camera Driver - State machine", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    // Disconnected: CameraState and IsPulseGuiding throw NotConnected.
    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, AlpacaError::NotConnected);

    // Connected, before any exposure: still Idle with no image.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == false);
    CHECK(driver->get_is_pulse_guiding() == false);
    driver->set_connected(false);
    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, AlpacaError::NotConnected);
}

TEST_CASE("Altair Camera Driver - Unsupported members", "[altair][camera][unit]") {
    auto fake = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);

    // Disconnected, the connection check comes first (#1919).
    require_alpaca_error([&]() { driver->get_sub_exposure_duration(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_sub_exposure_duration(1.0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offsets(); }, AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // Never implemented, whatever the hardware.
    require_alpaca_error([&]() { driver->get_sub_exposure_duration(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->set_sub_exposure_duration(1.0); }, AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->get_offsets(); }, AlpacaError::PropertyNotImplemented);
    // Mono sensor: no Bayer offsets.
    require_alpaca_error([&]() { driver->get_bayer_offset_x(); }, AlpacaError::PropertyNotImplemented);
    // Uncooled: every CoolerOn and CoolerPower access is not implemented.
    require_alpaca_error([&]() { driver->set_cooler_on(true); }, AlpacaError::NotImplemented);
    require_alpaca_error([&]() { driver->set_cooler_on(false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&]() { static_cast<void>(driver->get_cooler_on()); }, AlpacaError::NotImplemented);
    require_alpaca_error([&]() { static_cast<void>(driver->get_cooler_power()); }, AlpacaError::NotImplemented);
    driver->set_connected(false);
}

TEST_CASE("Altair Camera Driver - LastExposure follows successful frames across abort and reconnect",
          "[altair][camera][unit][last-exposure]") {
    auto fake = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    const auto check_error = [&](int code) {
        require_alpaca_error([&] { driver->get_last_exposure_duration(); }, code);
        require_alpaca_error([&] { driver->get_last_exposure_start_time(); }, code);
    };
    const auto wait_for = [](auto&& predicate) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!predicate() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        return predicate();
    };
    check_error(AlpacaError::NotConnected);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    check_error(AlpacaError::InvalidOperation);
    fake.deliver_frame = true;
    fake.hold_next_wait_image();
    driver->start_exposure(0.0123456, true);
    REQUIRE(fake.wait_for_held_image(std::chrono::seconds(2)));
    check_error(AlpacaError::InvalidOperation);
    fake.release_wait_image();
    REQUIRE(wait_for([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 0.012346);
    const auto start = driver->get_last_exposure_start_time();
    driver->set_connected(true);
    CHECK(driver->get_last_exposure_start_time() == start);
    driver->abort_exposure();  // reap before installing the next held wait

    fake.hold_next_wait_image();
    CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(std::chrono::seconds(2)));
    CHECK(driver->get_last_exposure_duration() == 0.012346);
    CHECK(driver->get_last_exposure_start_time() == start);
    driver->abort_exposure();
    CHECK_FALSE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == 0.012346);
    CHECK(driver->get_last_exposure_start_time() == start);

    fake.hold_next_wait_image();
    CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
    driver->start_exposure(1.0, true);
    REQUIRE(fake.wait_for_held_image(std::chrono::seconds(2)));
    // Disconnect releases a valid fake frame too; it must never publish into
    // the next session while the disconnect joins the old worker.
    driver->set_connected(false);
    check_error(AlpacaError::NotConnected);
    driver->set_connected(true);
    check_error(AlpacaError::InvalidOperation);
}

// The Altair camera is the ToupTek driver, so one case proves the path under the Altair label (#3254).
TEST_CASE("Altair Camera Driver - an SDK disconnected event is a lost link; the next Connect clears it (#3254)",
          "[altair][camera][unit][link][issue3254]") {
    auto fake = make_fake_with_178m();
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault() == "Altair camera disconnected (SDK event)");
    require_alpaca_error([&] { (void)driver->get_camera_state(); }, AlpacaError::NotConnected);

    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(fake.call_count("open_camera_by_id") == fake.call_count("close_camera"));
}

// The Altair camera is the ToupTek driver, so one case proves the guide state read under the Altair label (#3835).
TEST_CASE("Altair Camera Driver - a failed IsPulseGuiding read raises the SDK error or the loss, not false",
          "[altair][camera][unit][link][issue3835]") {
    auto fake = make_fake_with_178m();
    fake.cameras.front().supports_pulse_guide = true;
    fake.guiding = true;
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake);
    driver->set_connected(true);
    driver->pulse_guide(0, 60000);
    REQUIRE(driver->get_is_pulse_guiding());

    fake.fail_from("is_guiding");
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, AlpacaError::DriverException);
    fake.clear_fail("is_guiding");
    fake.raise_event(alpacacore::vendor::touptek::kToupEventDisconnected);
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, AlpacaError::NotConnected);
    driver->set_connected(false);
}

TEST_CASE("Altair Camera Driver - a thermal reading over 10 s old is refused through an exposure (#3924)",
          "[altair][camera][unit][taskclock][issue3924]") {
    alpacacore::test::FakeTaskClock clock;
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("altair-0", "Altair One"));  // cooled
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake, clock);
    alpacacore::test::check_thermal_readings_through_an_exposure(*driver, fake, clock);
}

// Falsified by: touptek_camera_driver.cpp cooler_write() sending while an exposure runs.
TEST_CASE("Altair Camera Driver - the cooler members send nothing during an exposure and the writes follow it (#3922)",
          "[altair][camera][unit][taskclock][cooler][issue3922]") {
    alpacacore::test::FakeTaskClock clock;
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("altair-0", "Altair One"));  // cooled
    auto driver = alpacacore::vendor::altair::create_altair_camera(0, 0, fake, clock);
    alpacacore::test::check_cooler_through_an_exposure(*driver, fake, clock);
}
