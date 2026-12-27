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

// Mull survivors of #3274 in the ZWO camera driver (zwo_camera_driver.cpp), over FakeZWOSDK and a FakeTaskClock
// (decision 0005: the exposure body's waits are stepped, never slept).

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_sdk.h"
#include "zwo_exposure_wait.h"
#include "zwo_mutation_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::FakeZWOSDK;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::zwo::Messages;
namespace zwo = alpacacore::vendor::zwo;
using ControlType = FakeZWOSDK::ControlType;

constexpr int kId = 17;  // FakeZWOSDK's default camera

// A connected camera over the fake, its exposures timed on the fake clock.
struct Rig {
    FakeTaskClock clock;  // first: it and the SDK outlive the camera
    FakeZWOSDK sdk;
    std::unique_ptr<alpacacore::CameraDriver> camera;

    explicit Rig(bool connect = true) {
        sdk.exposure_clock = &clock;
        clock.advance(std::chrono::seconds(1));
        camera = zwo::create_zwo_camera(0, kId, sdk, clock);
        if (connect) camera->set_connected(true);
    }

    // One exposure to its end; the number of set_roi_format calls it made.
    int format_writes_of_exposure(double seconds) {
        const int before = sdk.call_count("set_roi_format");
        camera->start_exposure(seconds, true);
        REQUIRE(alpacacore::test::step_until_exposure_end(*camera, clock).has_value());
        return sdk.call_count("set_roi_format") - before;
    }

    // One exposure to its end; the number of stop_exposure calls it made.
    int stops_of_exposure(double seconds) {
        const int before = sdk.call_count("stop_exposure");
        camera->start_exposure(seconds, true);
        REQUIRE(alpacacore::test::step_until_exposure_end(*camera, clock).has_value());
        return sdk.call_count("stop_exposure") - before;
    }

    std::string image_ready_error() {
        std::string message;
        CHECK(error_code_of([&] { (void)camera->get_image_ready(); }, &message) == AlpacaError::DriverException);
        return message;
    }
};

}  // namespace

TEST_CASE("ZWO Camera Driver - a camera ID alone does not allow frame changes before the first connect",
          "[zwo][mutation][camera][unit]") {
    Rig rig(false);
    require_alpaca_error([&] { rig.camera->set_start_x(8); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.camera->set_start_y(2); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.camera->set_num_x(16); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { rig.camera->set_num_y(8); }, AlpacaError::NotConnected);
}

TEST_CASE("ZWO Camera Driver - a camera without cooler, target or fast readout controls refuses those members",
          "[zwo][mutation][camera][unit]") {
    {
        Rig rig(false);
        FakeZWOSDK::CameraModel model;
        model.caps = {{ControlType::Exposure, "Exposure", "Exposure time", 1, 3'600'000'000L, 100'000, false, true},
                      {ControlType::Gain, "Gain", "Gain", 0, 500, 100, false, true}};
        rig.sdk.apply_model(model, rig.clock);
        rig.camera->set_connected(true);
        CHECK_FALSE(rig.camera->get_can_set_ccd_temperature());
        const auto message_of = [](const std::function<void()>& fn) {
            std::string message;
            CHECK(error_code_of(fn, &message) == AlpacaError::NotImplemented);
            return message;
        };
        CHECK(message_of([&] { (void)rig.camera->get_cooler_on(); }) == "This ZWO camera has no cooler");
        CHECK(message_of([&] { rig.camera->set_cooler_on(true); }) == "This ZWO camera has no cooler");
        CHECK(message_of([&] { (void)rig.camera->get_cooler_power(); }) ==
              "This ZWO camera cannot report cooler power");
        CHECK(message_of([&] { (void)rig.camera->get_fast_readout(); }) == "Fast readout not supported");
        CHECK(message_of([&] { rig.camera->set_fast_readout(true); }) == "Fast readout not supported");
    }
    Rig plain;
    CHECK(plain.camera->get_can_set_ccd_temperature());
}

TEST_CASE("ZWO Camera Driver - CoolerOn and CoolerPower read the camera's values", "[zwo][mutation][camera][unit]") {
    Rig rig;
    CHECK_FALSE(rig.camera->get_cooler_on());
    rig.camera->set_cooler_on(true);
    CHECK(rig.camera->get_cooler_on());
    rig.sdk.raw_set_control_value(kId, ControlType::CoolerPower, 30, false);
    CHECK(rig.camera->get_cooler_power() == 30.0);
}

TEST_CASE("ZWO Camera Driver - a property read failure leaves sensor geometry unknown until the next connect",
          "[zwo][mutation][camera][unit]") {
    Rig rig(false);
    rig.sdk.fail_camera_info_by_id = true;
    rig.camera->set_connected(true);
    REQUIRE(rig.camera->get_connected());
    CHECK(rig.camera->get_camera_x_size() == 0);
    CHECK(rig.camera->get_max_adu() == 0);
    CHECK(rig.sdk.call_count("set_roi_format") == 0);
    rig.camera->set_connected(false);
    rig.sdk.fail_camera_info_by_id = false;
    rig.camera->set_connected(true);
    CHECK(rig.camera->get_camera_x_size() == rig.sdk.camera.max_width);
    CHECK(rig.camera->get_max_adu() > 0);
}

TEST_CASE("ZWO Camera Driver - a camera that reports no name is ZWO Camera, and the SDK version shows when known",
          "[zwo][mutation][camera][unit]") {
    Rig rig(false);
    rig.sdk.camera.name = "";
    rig.camera->set_connected(true);
    CHECK(rig.camera->get_name() == "ZWO Camera");
    CHECK(rig.camera->get_device_sdk_version().has_value());
    rig.sdk.sdk_version = "";
    CHECK_FALSE(rig.camera->get_device_sdk_version().has_value());
}

TEST_CASE("ZWO Camera Driver - a camera with no serial warns and is named by its id when it is lost",
          "[zwo][mutation][camera][unit][link]") {
    Messages log;
    Rig rig(false);
    rig.sdk.set_units({{kId, ""}});
    rig.camera->set_connected(true);
    CHECK(log.any_contains("Camera serial number unavailable"));
    rig.sdk.pulled = true;
    require_alpaca_error([&] { (void)rig.camera->get_gain(); }, AlpacaError::NotConnected);
    CHECK(rig.camera->get_link_fault().rfind("ZWO camera id 17 was removed from USB", 0) == 0);
}

TEST_CASE("ZWO Camera Driver - a serial with control characters reaches the loss reason printable",
          "[zwo][mutation][camera][unit][link]") {
    Rig rig(false);
    rig.sdk.set_units({{kId, std::string("AB\x01")}});
    rig.camera->set_connected(true);
    rig.sdk.pulled = true;
    require_alpaca_error([&] { (void)rig.camera->get_gain(); }, AlpacaError::NotConnected);
    CHECK(rig.camera->get_link_fault().rfind("ZWO camera AB? was removed from USB", 0) == 0);
}

TEST_CASE("ZWO Camera Driver - the connect aligns the full-frame ROI down, and writes none for a sensor too narrow",
          "[zwo][mutation][camera][unit]") {
    {
        Rig rig(false);
        rig.sdk.camera.max_width = 20;
        rig.sdk.camera.max_height = 9;
        rig.camera->set_connected(true);
        const auto roi = rig.sdk.raw_get_roi_format(kId);
        CHECK(roi.width == 16);
        CHECK(roi.height == 8);
    }
    {
        Rig rig(false);
        rig.sdk.camera.max_width = 4;
        rig.camera->set_connected(true);
        CHECK(rig.camera->get_connected());
        CHECK(rig.sdk.call_count("set_roi_format") == 0);
    }
    {
        Rig rig(false);
        rig.sdk.camera.max_height = 1;
        rig.camera->set_connected(true);
        CHECK(rig.camera->get_connected());
        CHECK(rig.sdk.call_count("set_roi_format") == 0);
    }
}

TEST_CASE("ZWO Camera Driver - the connect sets the short exposure register", "[zwo][mutation][camera][unit]") {
    Rig rig;
    long value = 0;
    bool is_auto = true;
    REQUIRE(rig.sdk.raw_get_control_value(kId, ControlType::Exposure, value, is_auto));
    CHECK(value == 10'000);
}

TEST_CASE("ZWO Camera Driver - a PulseGuide of exactly the bound is accepted", "[zwo][mutation][camera][unit]") {
    Rig rig;
    CHECK_NOTHROW(rig.camera->pulse_guide(0, alpacacore::kDefaultMaxPulseGuideMs));
    CHECK(rig.camera->get_is_pulse_guiding());
}

TEST_CASE("ZWO Camera Driver - every frame in a sequence triggers the SDK", "[zwo][mutation][camera][unit]") {
    Rig rig;
    // The stop token must match a real stop. Mull substitutes 42 for its atomic load.
    for (int frame = 1; frame <= 42; ++frame) {
        CAPTURE(frame);
        rig.camera->start_exposure(0.001, true);
        REQUIRE(alpacacore::test::step_until_exposure_end(*rig.camera, rig.clock).has_value());
        REQUIRE(rig.camera->get_image_ready());
        REQUIRE(rig.sdk.call_count("start_exposure") == frame);
    }
}

TEST_CASE("ZWO Camera Driver - a light frame starts as a light frame", "[zwo][mutation][camera][unit]") {
    Rig rig;
    rig.sdk.last_start_dark = true;
    rig.camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::step_until_exposure_end(*rig.camera, rig.clock).has_value());
    CHECK_FALSE(rig.sdk.last_start_dark.load());
}

TEST_CASE("ZWO Camera Driver - an exposure up to 100 ms on a format the setters left whole writes no format",
          "[zwo][mutation][camera][unit]") {
    Rig rig;
    CHECK(rig.format_writes_of_exposure(0.001) == 0);
    CHECK(rig.format_writes_of_exposure(0.1) == 0);

    rig.camera->set_bin_x(2);
    CHECK(rig.format_writes_of_exposure(0.001) == 0);
    rig.camera->set_num_x(4);
    CHECK(rig.format_writes_of_exposure(0.001) == 0);

    // A start-position change alone writes no size.
    const int before = rig.sdk.call_count("set_roi_format");
    rig.camera->set_start_x(2);
    rig.camera->set_start_y(1);
    CHECK(rig.sdk.call_count("set_roi_format") == before);
}

TEST_CASE("ZWO Camera Driver - a format write that failed is restored by the next exposure only",
          "[zwo][mutation][camera][unit]") {
    int failing = 1;
    Rig rig;
    rig.sdk.before_call = [&](const std::string& call) {
        if (call == "set_roi_format" && failing-- > 0) {
            throw alpacacore::AlpacaException("scripted format failure", AlpacaError::DriverException);
        }
    };
    CHECK(error_code_of([&] { rig.camera->set_bin_x(2); }) != 0);
    CHECK(rig.format_writes_of_exposure(0.001) == 1);
    CHECK(rig.format_writes_of_exposure(0.001) == 0);

    failing = 1;
    CHECK(error_code_of([&] { rig.camera->set_bin_x(2); }) != 0);
    const int before = rig.sdk.call_count("set_roi_format");
    rig.camera->set_start_x(0);  // a start write after the failure writes the size again
    CHECK(rig.sdk.call_count("set_roi_format") == before + 1);

    failing = 1;
    CHECK(error_code_of([&] { rig.camera->set_bin_x(2); }) != 0);
    rig.camera->set_connected(false);
    rig.camera->set_connected(true);  // a connect writes the format whole
    CHECK(rig.format_writes_of_exposure(0.001) == 0);
}

TEST_CASE(
    "ZWO Camera Driver - after a long exposure a setter's short register returns short exposures to no format "
    "write",
    "[zwo][mutation][camera][unit]") {
    Rig rig;
    CHECK(rig.format_writes_of_exposure(0.2) == 2);  // the short-register write, then the exposure's own
    rig.camera->set_connected(false);
    rig.camera->set_connected(true);
    CHECK(rig.format_writes_of_exposure(0.001) == 0);
}

TEST_CASE("ZWO Camera Driver - a USB Limit range of one value connects, and a request outside the range refuses",
          "[zwo][mutation][camera][unit]") {
    {
        Rig rig(false);
        rig.sdk.bandwidth_caps =
            FakeZWOSDK::ControlCaps{ControlType::BandwidthOverload, "BandWidth", "USB traffic", 60, 60, 60, true, true};
        rig.camera->set_connected(true);
        CHECK(rig.camera->get_connected());
    }
    {
        FakeTaskClock clock;
        FakeZWOSDK sdk;
        zwo::ZwoCameraBinding binding;
        binding.identity.camera_id = kId;
        binding.usb_bandwidth = 30;  // the fake's range is 40..100
        auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
        std::string message;
        CHECK(error_code_of([&] { camera->set_connected(true); }, &message) == AlpacaError::DriverException);
        CHECK(message.find("must be within the camera range 40..100") != std::string::npos);
        CHECK_FALSE(camera->get_connected());
    }
}

TEST_CASE("ZWO Camera Driver - a binned frame larger than the binned sensor is refused at StartExposure",
          "[zwo][mutation][camera][unit]") {
    Rig rig;  // 16 x 8
    rig.camera->set_bin_x(2);
    rig.camera->set_num_x(16);
    require_alpaca_error([&] { rig.camera->start_exposure(0.001, true); }, AlpacaError::InvalidValue);
    rig.camera->set_num_x(8);
    rig.camera->set_num_y(8);
    require_alpaca_error([&] { rig.camera->start_exposure(0.001, true); }, AlpacaError::InvalidValue);
}

TEST_CASE("ZWO Camera Driver - a bin that leaves no aligned width or height is InvalidValue",
          "[zwo][mutation][camera][unit]") {
    {
        Rig rig;  // 16 wide: bin 4 leaves 4, below the 8-pixel alignment
        require_alpaca_error([&] { rig.camera->set_bin_x(4); }, AlpacaError::InvalidValue);
    }
    Rig rig(false);
    rig.sdk.camera.max_width = 32;
    rig.sdk.camera.max_height = 4;
    rig.camera->set_connected(true);  // bin 4 leaves 8 x 1, below the 2-row alignment
    require_alpaca_error([&] { rig.camera->set_bin_x(4); }, AlpacaError::InvalidValue);
}

TEST_CASE("ZWO Camera Driver - a padded edge sub-frame keeps the binned window on the sensor",
          "[zwo][mutation][camera][unit]") {
    Rig rig;  // 16 x 8, bin 2: 8 x 4
    rig.camera->set_bin_x(2);
    rig.camera->set_num_x(6);
    rig.camera->set_start_x(2);  // padded to 8 wide: the window starts at 0
    CHECK(rig.sdk.raw_get_start_pos(kId).start_x == 0);
    rig.camera->set_num_y(1);
    rig.camera->set_start_y(3);  // padded to 2 high: the window starts at 2
    CHECK(rig.sdk.raw_get_start_pos(kId).start_y == 2);
}

TEST_CASE("ZWO Camera Driver - a failed status read is kept with its own text", "[zwo][mutation][camera][unit]") {
    Rig rig;
    rig.sdk.set_exposure_status_error("scripted status failure");
    rig.camera->start_exposure(0.001, true);
    REQUIRE(alpacacore::test::step_until_exposure_end(*rig.camera, rig.clock).has_value());
    CHECK(rig.image_ready_error().find("exposure status read failed") != std::string::npos);
}

TEST_CASE("ZWO Camera Driver - a retry whose trigger fails is kept with its own text and stops the camera once",
          "[zwo][mutation][camera][unit]") {
    int starts = 0;
    Rig rig;
    rig.sdk.script_exposure_status({zwo::ZWOExposureStatus::Failed});
    rig.sdk.before_call = [&](const std::string& call) {
        if (call == "start_exposure" && ++starts == 2) {
            throw alpacacore::AlpacaException("scripted retry failure", AlpacaError::DriverException);
        }
    };
    CHECK(rig.stops_of_exposure(0.001) == 1);  // the retry's stop of the failed attempt
    CHECK(rig.image_ready_error().find("exposure retry re-trigger failed") != std::string::npos);
}

TEST_CASE("ZWO Camera Driver - a trigger that fails after a finished exposure sends no stop",
          "[zwo][mutation][camera][unit]") {
    Rig rig;
    CHECK(rig.stops_of_exposure(0.001) == 0);
    rig.sdk.fail_exposure_start = true;
    CHECK(rig.stops_of_exposure(0.001) == 0);
}

TEST_CASE("ZWO Camera Driver - destroying an index-bound camera never connected logs no stop failure",
          "[zwo][mutation][camera][unit]") {
    Messages log;
    {
        FakeZWOSDK sdk;
        auto camera = zwo::create_zwo_camera_by_index(0, 0, sdk);  // no camera id until a connect resolves one
    }
    CHECK_FALSE(log.any_contains("stop_exposure during disconnect failed"));
}

TEST_CASE("ZWO Camera Driver - an early frame is logged with its time and the exposure length",
          "[zwo][mutation][camera][unit]") {
    Messages log;
    Rig rig;
    rig.sdk.script_frame_ready_after({std::chrono::milliseconds(100)});
    rig.camera->start_exposure(1.0, true);
    REQUIRE(alpacacore::test::step_until_exposure_end(*rig.camera, rig.clock).has_value());
    const std::regex early("frame ready ([0-9]+) ms after the trigger of a 1000 ms exposure");
    bool seen = false;
    for (const auto& line : log.all()) {
        std::smatch match;
        if (std::regex_search(line, match, early)) {
            const int ms = std::stoi(match[1].str());
            CHECK(ms >= 50);
            CHECK(ms <= 300);
            seen = true;
        }
    }
    CHECK(seen);
}

TEST_CASE("ZWO Camera Driver - a camera not connected refreshes its name by id, a connected one reads nothing",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    FakeZWOSDK sdk;
    auto holder = zwo::create_zwo_camera(0, kId, sdk, clock);  // holds the open the by-id read needs
    holder->set_connected(true);
    auto other = zwo::create_zwo_camera(1, kId, sdk, clock);
    sdk.camera.name = "Renamed Camera";
    CHECK(other->get_name() == "ZWO Renamed Camera");

    const int reads = sdk.call_count("get_camera_info_by_id");
    (void)holder->get_name();
    CHECK(sdk.call_count("get_camera_info_by_id") == reads);
}

TEST_CASE("ZWO Camera Driver - a name refresh that finishes during a connect keeps the cached name",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    alpacacore::test::Latch reading, opening;
    FakeZWOSDK sdk;
    auto holder = zwo::create_zwo_camera(0, kId, sdk, clock);  // the fake answers by id only while open
    holder->set_connected(true);
    auto camera = zwo::create_zwo_camera(1, kId, sdk, clock);
    const auto cached = camera->get_name();
    sdk.camera.name = "Stale Refresh Name";
    sdk.before_call = [&](const std::string& call) {
        if (call == "get_camera_info_by_id") reading.block();
        if (call == "enumerate_identified_cameras") opening.block();
    };

    auto name = std::async(std::launch::async, [&] { return camera->get_name(); });
    const bool started_read = reading.wait_entered();
    camera->connect();
    const bool started_connect = opening.wait_entered();
    reading.release();
    const auto result = name.get();
    opening.release();
    REQUIRE(alpacacore::test::wait_until([&] { return !camera->get_connecting(); }));
    REQUIRE(started_read);
    REQUIRE(started_connect);
    REQUIRE(camera->get_connected());
    CHECK(result == cached);
}

TEST_CASE("ZWO Camera Driver - a failed connect leaves the by-id name refresh working, a Disconnect ends it",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    FakeZWOSDK sdk;
    auto holder = zwo::create_zwo_camera(0, kId, sdk, clock);  // holds the open the by-id read needs
    holder->set_connected(true);

    auto failed = zwo::create_zwo_camera(1, kId, sdk, clock);
    sdk.before_call = [](const std::string& call) {
        if (call == "get_control_caps") {
            throw alpacacore::AlpacaException("scripted caps failure", AlpacaError::DriverException);
        }
    };
    CHECK(error_code_of([&] { failed->set_connected(true); }) != 0);
    sdk.before_call = {};
    sdk.camera.name = "Renamed Camera";
    CHECK(failed->get_name() == "ZWO Renamed Camera");

    auto connected = zwo::create_zwo_camera(2, kId, sdk, clock);
    connected->set_connected(true);
    connected->set_connected(false);  // forgets the id: the name stays the one this connect read
    sdk.camera.name = "Another Name";
    CHECK(connected->get_name() == "ZWO Renamed Camera");
}

TEST_CASE("ZWO Camera Driver - the UniqueID falls back to the configured one after a Disconnect",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    FakeZWOSDK sdk;
    zwo::ZwoCameraBinding binding;
    binding.identity.camera_id = kId;
    binding.unique_id = "ZWO_UID_0011223344556677";
    auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
    CHECK(camera->get_unique_id() == "ZWO_UID_0011223344556677");
    camera->set_connected(true);
    CHECK(camera->get_unique_id() == "ZWO_SN_FAKE-ZWO-17");
    camera->set_connected(false);
    CHECK(camera->get_unique_id() == "ZWO_UID_0011223344556677");
}

TEST_CASE("ZWO Camera Driver - destroying a camera after an async Connect joins its connection thread",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    FakeZWOSDK sdk;
    auto camera = zwo::create_zwo_camera(0, kId, sdk, clock);
    camera->connect();
    REQUIRE(alpacacore::test::wait_until([&] { return !camera->get_connecting(); }));
    REQUIRE(camera->get_connected());
    camera.reset();
    CHECK(sdk.holders(kId) == 0);
}

TEST_CASE("ZWO Camera Driver - a connect stores only an identity it newly learned", "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    int stores = 0;
    {
        FakeZWOSDK sdk;
        sdk.set_units({{kId, ""}});
        zwo::ZwoCameraBinding binding;  // the model is stored, the camera reports no serial
        binding.identity.camera_name = "Fake ZWO Camera";
        binding.on_identity_learned = [&](const std::string&, const std::string&) { ++stores; };
        auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
        camera->set_connected(true);
        CHECK(stores == 0);
    }
    {
        FakeZWOSDK sdk;
        sdk.camera.name = "";
        zwo::ZwoCameraBinding binding;  // the serial is stored, the camera reports no name
        binding.identity.serial = "FAKE-ZWO-17";
        binding.on_identity_learned = [&](const std::string&, const std::string&) { ++stores; };
        auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
        camera->set_connected(true);
        CHECK(stores == 0);
    }
    {
        Messages log;
        FakeZWOSDK sdk;
        zwo::ZwoCameraBinding binding;  // nothing stored, and no store to call
        binding.identity.camera_id = kId;
        auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
        camera->set_connected(true);
        CHECK(camera->get_connected());
        CHECK_FALSE(log.any_contains("Could not store the learned camera identity"));
    }
}

TEST_CASE("ZWO Camera Driver - a serial binding that finds no camera says so, and names an unreadable slot",
          "[zwo][mutation][camera][unit]") {
    FakeTaskClock clock;
    FakeZWOSDK sdk;
    zwo::ZwoCameraBinding binding;
    binding.identity.serial = "ffff0000";
    auto camera = zwo::create_zwo_camera_bound(0, binding, sdk, clock);
    std::string message;
    CHECK(error_code_of([&] { camera->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "ZWO camera serial ffff0000 not found");

    zwo::ZwoCameraBinding by_name;  // its one camera is another entry's
    by_name.identity.camera_name = "Fake ZWO Camera";
    by_name.claimed_serials = {"FAKE-ZWO-17"};
    auto named = zwo::create_zwo_camera_bound(1, by_name, sdk, clock);
    CHECK(error_code_of([&] { named->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "ZWO camera Fake ZWO Camera not found");

    sdk.unreadable_slots = {{1, "ASI_ERROR_GENERAL_ERROR"}};
    CHECK(error_code_of([&] { camera->set_connected(true); }, &message) == AlpacaError::NotConnected);
    CHECK(message.find("ZWO camera serial ffff0000 not found. The SDK could not read ZWO camera slot 1") == 0);
}
