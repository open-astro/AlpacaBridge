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

// Hardware-free driver tests through the fault-injectable ToupTekSDK seam
// (issue #104). Each scenario reproduces a bug class that previously shipped
// to code review on PR #99 because nothing could exercise it without a camera
// attached.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/touptek/shared_open_refs.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_filterwheel_driver.h>
#include <alpacacore/vendor/touptek/touptek_focuser_driver.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"

using alpacacore::AlpacaException;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeToupTekSDK;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::worker_code_of;

namespace {

FakeToupTekSDK make_fake_with_camera() {
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    return fake;
}

using alpacacore::test::wait_until;

}  // namespace

TEST_CASE("FakeToupTekSDK - next image hold survives restart and resets its rendezvous",
          "[touptek][camera][unit][fakesdk][last-exposure]") {
    auto fake = make_fake_with_camera();
    const auto handle = fake.open_camera_by_id("fake-cam-0");
    static std::atomic<int> events{0};
    events = 0;
    const auto on_event = [](unsigned event, void*) {
        if (event == alpacacore::vendor::touptek::kToupEventImage) ++events;
    };
    for (int acquisition = 0; acquisition < 2; ++acquisition) {
        fake.start_pull_mode(handle, on_event, nullptr);
        fake.hold_next_wait_image();
        CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
        fake.stop(handle);  // the driver's format restart happens before the trigger
        fake.start_pull_mode(handle, on_event, nullptr);
        CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
        fake.trigger(handle, 1);
        CHECK(fake.wait_for_held_image(std::chrono::milliseconds(0)));
        CHECK(events.load() == acquisition);  // held: no frame event yet
        fake.stop(handle);                    // an abort's stop raises the held frame
        CHECK(events.load() == acquisition + 1);
        CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
    }
    fake.trigger(handle, 1);  // a stopped stream raises no event
    CHECK(events.load() == 2);
    fake.close_camera(handle);
}

TEST_CASE("ToupTek camera - LastExposure publishes only accepted frames and survives unsuccessful acquisitions",
          "[touptek][camera][unit][fakesdk][last-exposure]") {
    auto fake = make_fake_with_camera();
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> fail_wait{false};
    fake.before_call = [&](const std::string& call) {
        if (call == "pull_image" && fail_wait.load()) {
            throw AlpacaException("injected image wait failure", alpacacore::AlpacaError::DriverException);
        }
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    const auto check_error = [&](int code) {
        CHECK(error_code_of([&] { driver->get_last_exposure_duration(); }) == code);
        CHECK(error_code_of([&] { driver->get_last_exposure_start_time(); }) == code);
    };
    const auto wait_for = [](auto&& predicate) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!predicate() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        return predicate();
    };
    check_error(alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    check_error(alpacacore::AlpacaError::InvalidOperation);

    bool prior_success = false;
    std::chrono::system_clock::time_point prior_start;
    SECTION("first unsuccessful acquisition") {}
    SECTION("previous successful image remains the LastExposure") {
        fake.deliver_frame = true;
        driver->start_exposure(0.0100004, true);
        REQUIRE(wait_for([&] { return driver->get_image_ready(); }));
        CHECK(driver->get_last_exposure_duration() == 0.01);  // programmed integer microseconds
        prior_start = driver->get_last_exposure_start_time();
        prior_success = true;
        driver->set_connected(true);
        CHECK(driver->get_last_exposure_start_time() == prior_start);
        const int stops = fake.call_count("stop");
        driver->set_start_x(driver->get_camera_x_size() - 1);
        CHECK(error_code_of([&] { driver->start_exposure(0.02, true); }) == alpacacore::AlpacaError::InvalidValue);
        CHECK(fake.call_count("stop") == stops);
        CHECK(driver->get_last_exposure_duration() == 0.01);
        CHECK(driver->get_last_exposure_start_time() == prior_start);
        driver->set_start_x(0);
        driver->abort_exposure();  // reap before installing the next held wait
    }
    const auto check_metadata = [&] {
        if (prior_success) {
            CHECK(driver->get_last_exposure_duration() == 0.01);
            CHECK(driver->get_last_exposure_start_time() == prior_start);
        } else {
            check_error(alpacacore::AlpacaError::InvalidOperation);
        }
    };

    // Each exit starts with a pending frame; Stop releases the fake's wait but
    // delivers a valid frame, so abort must win even against a successful read.
    for (const std::string outcome : {"abort", "stop", "missing", "malformed", "deadline", "late frame"}) {
        CAPTURE(outcome);
        fake.deliver_frame = outcome != "missing";
        fake.delivered_dimensions.reset();
        if (outcome == "malformed") fake.delivered_dimensions = std::pair<unsigned, unsigned>{0, 2};
        fake.hold_next_wait_image();
        CHECK_FALSE(fake.wait_for_held_image(std::chrono::milliseconds(0)));
        driver->start_exposure(2.0, true);
        REQUIRE(fake.wait_for_held_image(std::chrono::seconds(2)));
        check_metadata();
        CHECK_FALSE(driver->get_image_ready());
        CHECK(error_code_of([&] { driver->get_image_array(); }) == alpacacore::AlpacaError::InvalidOperation);
        // Invalid input cannot cancel this pending acquisition or replace A.
        for (double invalid :
             {-1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN(), 1e100}) {
            CHECK(error_code_of([&] { driver->start_exposure(invalid, true); }) ==
                  alpacacore::AlpacaError::InvalidValue);
        }
        check_metadata();
        if (outcome == "abort" || outcome == "stop") {
            if (outcome == "stop") {
                // #4188: the camera cannot end a frame early and keep it, so the refusal leaves the exposure running.
                CHECK(error_code_of([&] { driver->stop_exposure(); }) == alpacacore::AlpacaError::MethodNotImplemented);
                CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
            }
            driver->abort_exposure();
            CHECK_FALSE(driver->get_image_ready());
        } else {
            if (outcome == "deadline" || outcome == "late frame") {
                clock.advance(std::chrono::seconds(18));
                if (outcome == "deadline") CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
            }
            fake.release_wait_image();
            REQUIRE(wait_for([&] {
                return error_code_of([&] { driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException;
            }));
            CHECK(error_code_of([&] { driver->get_image_array(); }) == alpacacore::AlpacaError::DriverException);
            driver->abort_exposure();
            // The watchdog failure shows before the late body returns; the settings unlock once it has, so the
            // fake's script may change.
            REQUIRE(wait_for([&] { return error_code_of([&] { driver->set_start_x(0); }) == 0; }));
        }
        check_metadata();
    }

    fail_wait.store(true);
    driver->start_exposure(2.0, true);
    REQUIRE(wait_for(
        [&] { return error_code_of([&] { driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException; }));
    check_metadata();
    driver->abort_exposure();
    fail_wait.store(false);
    fake.delivered_dimensions.reset();
    fake.deliver_frame = true;
    driver->start_exposure(0.0, false);
    REQUIRE(wait_for([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_duration() == 0.0001);  // hardware minimum, not requested zero
    CHECK(driver->get_last_exposure_start_time() >= prior_start);
    driver->set_connected(false);
    check_error(alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    check_error(alpacacore::AlpacaError::InvalidOperation);
}

TEST_CASE("ToupTek camera - LastExposure start follows deferred setup and progress uses the current trigger",
          "[touptek][camera][unit][fakesdk][last-exposure]") {
    auto fake = make_fake_with_camera();
    alpacacore::test::FakeTaskClock clock;
    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool setup_entered = false;
    bool release_setup = false;
    fake.before_call = [&](const std::string& call) {
        if (call != "put_roi") return;
        std::unique_lock<std::mutex> lock(gate_mutex);
        setup_entered = true;
        gate_cv.notify_all();
        gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return release_setup; });
    };
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    fake.deliver_frame = true;
    fake.hold_next_wait_image();
    driver->start_exposure(2.0, true);
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        REQUIRE(gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return setup_entered; }));
    }
    CHECK(fake.call_count("trigger") == 0);
    CHECK(driver->get_percent_completed() == 0.0);
    clock.advance(std::chrono::seconds(3));
    const auto earliest_start = std::chrono::system_clock::now();
    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        release_setup = true;
    }
    gate_cv.notify_all();
    const auto wait_for = [](auto&& predicate) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!predicate() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        return predicate();
    };
    REQUIRE(fake.wait_for_held_image(std::chrono::seconds(2)));
    const auto latest_start = std::chrono::system_clock::now();
    clock.advance(std::chrono::seconds(1));
    CHECK(driver->get_percent_completed() == 50.0);
    fake.release_wait_image();
    REQUIRE(wait_for([&] { return driver->get_image_ready(); }));
    CHECK(driver->get_last_exposure_start_time() >= earliest_start);
    CHECK(driver->get_last_exposure_start_time() <= latest_start);
    CHECK(driver->get_last_exposure_duration() == 2.0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - connect-path failure releases the shared open (r18 #1)",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    // Throw from a post-open connect call: the driver must close the
    // ref-counted open on the way out or the next connect gets a stale handle.
    fake.throw_from.insert("put_trigger_mode");

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
    // The open must be balanced — a leaked ref here means the NEXT connect
    // returns the same stale handle with open_count 2 and Close never fires.
    CHECK(fake.ref_count("fake-cam-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);

    // Recovery: clear the fault and the same driver connects cleanly.
    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    CHECK(fake.ref_count("fake-cam-0") == 1);
    driver->set_connected(false);
    CHECK(fake.ref_count("fake-cam-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

TEST_CASE("ToupTek camera - cameraIndex resolves into the camera-only enumeration",
          "[touptek][camera][unit][fakesdk]") {
    FakeToupTekSDK fake;
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-A", "FakeCam A"));
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-B", "FakeCam B"));

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 1, fake);
    driver->set_connected(true);
    // cameraIndex is a position in enumerate_cameras(), then opened BY ID —
    // index 1 must open the second camera, never an accessory or the first.
    CHECK(fake.last_opened_id == "fake-cam-B");
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera + thermal switch - one physical open, last holder closes (r19 #3)",
          "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_with_camera();

    auto camera = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(1, 0, fake);

    camera->set_connected(true);
    thermal->set_connected(true);
    // Shared ref-counted open: the second opener must NOT re-open physically.
    CHECK(fake.physical_opens == 1);
    CHECK(fake.ref_count("fake-cam-0") == 2);

    // Disconnecting the camera keeps the switch's handle alive (heater keeps
    // running); only the last holder physically closes.
    camera->set_connected(false);
    CHECK(fake.physical_closes == 0);
    CHECK(fake.ref_count("fake-cam-0") == 1);

    thermal->set_connected(false);
    CHECK(fake.physical_closes == 1);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("ToupTek AFW - connect waits out the wheel's own home and a deceleration bounce (r18 #4)",
          "[touptek][filterwheel][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    wheel.name = "FakeAFW";
    wheel.model_name = "AFW-M";
    fake.wheels.push_back(wheel);
    // Homing sequence with a deceleration bounce: a single non-negative read
    // (slot 2) mid-home must NOT count as settled; only the trailing stable
    // run of real-slot reads completes the home.
    fake.wheel_position_script = {-1, -1, 2, -1, 0, 0, 0, 0};

    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    CHECK(driver->get_position() == -1);           // homed, and still inside the open settle (#3913)
    CHECK(fake.calls["reset_filter_wheel"] == 0);  // no home at connect: it jingles in place on the AFW-M (#3420)

    driver->set_connected(false);
    CHECK(fake.ref_count("fake-afw-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("ToupTek thermal switch - failed connect releases the shared open", "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.throw_from.insert("get_heat_max");

    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    require_alpaca_error([&] { thermal->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(thermal->get_connected() == false);
    CHECK(fake.ref_count("fake-cam-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
    CHECK(fake.underflow_closes == 0);
}

namespace {

// An uncooled camera first, a cooled one second: the order that bound a
// switch saved at index 0 to the camera with no heater.
FakeToupTekSDK make_fake_uncooled_then_cooled() {
    FakeToupTekSDK fake;
    auto uncooled = FakeToupTekSDK::default_camera("fake-guide", "G3M678M");
    uncooled.supports_cooler = false;
    uncooled.supports_heat = false;
    uncooled.supports_fan = false;
    uncooled.max_fan_speed = 0;
    fake.cameras.push_back(uncooled);
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-main", "ATR585M"));
    fake.taillight_supported = false;
    return fake;
}

}  // namespace

TEST_CASE("ToupTek thermal switch - Auto binds the one camera with a heater or fan",
          "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_uncooled_then_cooled();
    auto thermal =
        alpacacore::vendor::touptek::create_touptek_thermal_switch(0, alpacacore::util::kAutoThermalCamera, fake);
    thermal->set_connected(true);
    CHECK(thermal->get_connected() == true);
    CHECK(fake.last_opened_id == "fake-main");
    CHECK(fake.ref_count("fake-guide") == 0);
    thermal->set_connected(false);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("ToupTek thermal switch - a pinned camera with no heater or fan names the one that has them",
          "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_uncooled_then_cooled();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    try {
        thermal->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotImplemented);
        const std::string message = e.what();
        CHECK(message.find("Camera index 0 is the G3M678M") != std::string::npos);
        CHECK(message.find("ATR585M (index 1)") != std::string::npos);
    }
    CHECK(thermal->get_connected() == false);
    CHECK(fake.ref_count("fake-guide") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

TEST_CASE("ToupTek thermal switch - Auto refuses two cooled cameras without opening either",
          "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_uncooled_then_cooled();
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-second", "ATR2600M"));
    auto thermal =
        alpacacore::vendor::touptek::create_touptek_thermal_switch(0, alpacacore::util::kAutoThermalCamera, fake);
    try {
        thermal->set_connected(true);
        FAIL("Expected AlpacaException");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidValue);
        const std::string message = e.what();
        CHECK(message.find("ATR585M (index 1), ATR2600M (index 2)") != std::string::npos);
    }
    CHECK(fake.physical_opens == 0);
}

TEST_CASE("ToupTek thermal camera listing - flags only, nothing opened", "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_uncooled_then_cooled();
    const auto cameras = alpacacore::vendor::touptek::list_touptek_thermal_cameras(fake);
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].index == 0);
    CHECK(cameras[0].name == "G3M678M");
    CHECK(cameras[0].has_thermal == false);
    CHECK(cameras[1].index == 1);
    CHECK(cameras[1].has_thermal == true);
    CHECK(fake.physical_opens == 0);
}

TEST_CASE("ToupTek focuser - connect-path failure releases the shared open", "[touptek][focuser][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    focuser.model_name = "AAF";
    fake.focusers.push_back(focuser);
    // Throw from the connect-time range discovery (MaxStep/backlash probing):
    // the open must be balanced on the way out, same as the camera path.
    fake.throw_from.insert("aaf_range");

    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
    CHECK(fake.ref_count("fake-aaf-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);

    // Recovery: clear the fault and the same driver connects cleanly.
    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    CHECK(fake.ref_count("fake-aaf-0") == 1);
    driver->set_connected(false);
    CHECK(fake.ref_count("fake-aaf-0") == 0);
    CHECK(fake.underflow_closes == 0);
}

TEST_CASE("ToupTek focuser - position round-trips through the AAF Set/Get pair", "[touptek][focuser][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    focuser.name = "FakeAAF";
    focuser.model_name = "AAF";
    fake.focusers.push_back(focuser);

    auto driver = alpacacore::vendor::touptek::create_touptek_focuser_by_id(0, "fake-aaf-0", fake);
    driver->set_connected(true);
    // SetPosition (0x01) and GetPosition (0x02) are distinct action codes for
    // one register — the write must be visible to the read.
    driver->move(1234);
    CHECK(driver->get_position() == 1234);
    driver->set_connected(false);
}

TEST_CASE("FakeToupTekSDK - AAF rejects a Set code on a read and a Get code on a write",
          "[touptek][focuser][unit][fakesdk]") {
    namespace ToupAAF = alpacacore::vendor::touptek::ToupAAF;
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    fake.focusers.push_back(focuser);
    const auto handle = fake.open_focuser_by_id("fake-aaf-0");

    fake.aaf_set(handle, ToupAAF::SetPosition, 42, "set");
    CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "get") == 42);
    require_alpaca_error([&] { (void)fake.aaf_get(handle, ToupAAF::SetPosition, "get"); },
                         alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { fake.aaf_set(handle, ToupAAF::GetPosition, 1, "set"); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "get") == 42);
    fake.close_focuser(handle);
}

TEST_CASE("FakeToupTekSDK - an AAF move reports ISMOVING for aaf_moving_reads reads, then lands",
          "[touptek][focuser][unit][fakesdk]") {
    namespace ToupAAF = alpacacore::vendor::touptek::ToupAAF;
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    fake.focusers.push_back(focuser);
    fake.aaf_moving_reads = 2;
    const auto handle = fake.open_focuser_by_id("fake-aaf-0");

    fake.aaf_set(handle, ToupAAF::SetPosition, 500, "set");
    for (int read = 0; read < 2; ++read) {
        INFO("read " << read);
        CHECK(fake.aaf_get(handle, ToupAAF::IsMoving, "moving") == 1);
        CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "position") == 0);  // still at the start
    }
    CHECK(fake.aaf_get(handle, ToupAAF::IsMoving, "moving") == 0);
    CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "position") == 500);

    // A HALT mid-move stops the focuser where it is: the move never lands.
    fake.aaf_set(handle, ToupAAF::SetPosition, 900, "set");
    CHECK(fake.aaf_get(handle, ToupAAF::IsMoving, "moving") == 1);
    fake.aaf_set(handle, ToupAAF::Halt, 0, "halt");
    CHECK(fake.aaf_get(handle, ToupAAF::IsMoving, "moving") == 0);
    CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "position") == 500);
    CHECK(fake.aaf_get(handle, ToupAAF::GetPosition, "position") == 500);
    fake.close_focuser(handle);
}

// #4138, decision 0015 rule 4: the wrapper keeps a serial only once a driver has read it on that open.
TEST_CASE("FakeToupTekSDK - the serial of an open camera is unknown until it is read on that open",
          "[touptek][camera][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupCameraInfo camera;
    camera.id = "fake-serial-0";
    fake.cameras.push_back(camera);
    fake.serials[camera.id] = "TP1";
    CHECK(fake.get_open_camera_serial(camera.id).empty());
    auto handle = fake.open_camera_by_id(camera.id);
    CHECK(fake.get_open_camera_serial(camera.id).empty());
    CHECK(fake.get_serial_number(handle) == "TP1");
    CHECK(fake.get_open_camera_serial(camera.id) == "TP1");
    fake.close_camera(handle);
    CHECK(fake.get_open_camera_serial(camera.id).empty());
    handle = fake.open_camera_by_id(camera.id);
    CHECK(fake.get_open_camera_serial(camera.id).empty());
    fake.close_camera(handle);
}

TEST_CASE("FakeToupTekSDK - an AFW move reads -1 for wheel_moving_reads reads, then the target",
          "[touptek][filterwheel][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    fake.wheels.push_back(wheel);
    fake.wheel_moving_reads = 3;
    const auto handle = fake.open_filter_wheel_by_id("fake-afw-0");

    CHECK(fake.get_filter_wheel_position(handle) == 0);
    fake.set_filter_wheel_position(handle, 3);
    for (int read = 0; read < 3; ++read) {
        INFO("read " << read);
        CHECK(fake.get_filter_wheel_position(handle) == -1);
    }
    CHECK(fake.get_filter_wheel_position(handle) == 3);
    CHECK(fake.get_filter_wheel_position(handle) == 3);
    fake.close_filter_wheel(handle);
}

TEST_CASE("FakeToupTekSDK - fail_from fails a named call until clear_fail", "[touptek][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    fake.wheels.push_back(wheel);
    const auto handle = fake.open_filter_wheel_by_id("fake-afw-0");

    fake.fail_from("get_filter_wheel_position");
    require_alpaca_error([&] { (void)fake.get_filter_wheel_position(handle); },
                         alpacacore::AlpacaError::DriverException);
    CHECK(fake.get_filter_wheel_slot_count(handle) == 5);  // only the named call fails
    fake.clear_fail("get_filter_wheel_position");
    CHECK(fake.get_filter_wheel_position(handle) == 0);
    fake.close_filter_wheel(handle);
}

TEST_CASE("ToupTek SharedOpenRefs - first holder opens, last holder closes", "[touptek][unit]") {
    using Refs = alpacacore::vendor::touptek::SharedOpenRefs<int>;
    Refs refs;
    CHECK_FALSE(refs.acquire("a").has_value());
    refs.publish("a", 7);
    CHECK(refs.count("a") == 1);
    REQUIRE(refs.acquire("a").has_value());
    CHECK(*refs.acquire("a") == 7);
    CHECK(refs.count("a") == 3);

    CHECK(refs.release(7) == Refs::Release::StillHeld);
    CHECK(refs.release(7) == Refs::Release::StillHeld);
    CHECK(refs.count("a") == 1);
    CHECK(refs.release(7) == Refs::Release::Last);
    CHECK(refs.count("a") == 0);
    CHECK_FALSE(refs.acquire("a").has_value());
}

namespace {

// A handle whose ordering throws once armed, so SharedOpenRefs::publish fails after its first map insert.
struct ThrowingHandle {
    int value{};
    static inline bool throw_on_compare = false;
    friend bool operator<(const ThrowingHandle& a, const ThrowingHandle& b) {
        if (throw_on_compare) throw std::runtime_error("fake: handle compare");
        return a.value < b.value;
    }
};

}  // namespace

TEST_CASE("ToupTek SharedOpenRefs - a publish that throws leaves no half-recorded device", "[touptek][unit]") {
    using Refs = alpacacore::vendor::touptek::SharedOpenRefs<ThrowingHandle>;
    Refs refs;
    refs.publish("a", ThrowingHandle{1});
    ThrowingHandle::throw_on_compare = true;
    CHECK_THROWS_AS(refs.publish("b", ThrowingHandle{2}), std::runtime_error);
    ThrowingHandle::throw_on_compare = false;
    CHECK(refs.count("b") == 0);  // the id entry is rolled back with the handle entry
    CHECK_FALSE(refs.acquire("b").has_value());
    CHECK(refs.count("a") == 1);
}

TEST_CASE("ToupTek SharedOpenRefs - a double close and an unknown handle are untracked", "[touptek][unit]") {
    using Refs = alpacacore::vendor::touptek::SharedOpenRefs<int>;
    Refs refs;
    CHECK(refs.release(1) == Refs::Release::Untracked);
    refs.publish("a", 1);
    refs.publish("b", 2);
    CHECK(refs.release(1) == Refs::Release::Last);
    CHECK(refs.release(1) == Refs::Release::Untracked);  // never closes a recycled handle's other holder
    CHECK(refs.count("b") == 1);
    CHECK(refs.release(2) == Refs::Release::Last);
}

TEST_CASE("FakeToupTekSDK - aaf_get_fault fails one AAF read and pulse_guide records its direction",
          "[touptek][unit][fakesdk]") {
    namespace ToupAAF = alpacacore::vendor::touptek::ToupAAF;
    using alpacacore::vendor::touptek::ToupGuideDirection;
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFocuserInfo focuser;
    focuser.id = "fake-aaf-0";
    fake.focusers.push_back(focuser);
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    fake.aaf_get_fault[ToupAAF::GetTemp] = [] { throw std::runtime_error("fake: no sensor"); };

    const auto aaf = fake.open_focuser_by_id("fake-aaf-0");
    CHECK_THROWS_AS(fake.aaf_get(aaf, ToupAAF::GetTemp, "GETTEMP"), std::runtime_error);
    CHECK(fake.aaf_get(aaf, ToupAAF::GetPosition, "GETPOSITION") == 0);  // only the listed action fails
    fake.close_focuser(aaf);

    const auto camera = fake.open_camera_by_id("fake-cam-0");
    CHECK_FALSE(fake.last_guide_direction.has_value());
    fake.pulse_guide(camera, ToupGuideDirection::West, 10);
    CHECK(fake.last_guide_direction == ToupGuideDirection::West);
    fake.close_camera(camera);
}

TEST_CASE("ToupTek camera - thermal poller primes the cache at connect and is silent during an exposure",
          "[touptek][camera][unit][fakesdk]") {
    // Regression guard for the ATR585M E_UNEXPECTED frame drops: thermal USB
    // control transfers issued while Toupcam_WaitImageV4 is pending make the
    // SDK abandon the frame. The poller must (1) have read the temperature
    // before the client's first DeviceState poll, (2) issue NO thermal SDK
    // call while an exposure body runs, while the getters still answer from the
    // cache, and (3) resume once the exposure ends.
    alpacacore::test::FakeTaskClock clock;
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // (1) The first poller tick runs as soon as set_connected releases mutex_.
    // The task clock is not advanced yet, so a priming tick that waited a full
    // interval would never run and the wait below would time out.
    // Wait on the tick's LAST read: it reads the temperature first and the TEC
    // voltages after, so waiting on the temperature alone let the checks below
    // run mid-tick, which the slow -O0 coverage build did (0 >= 1).
    REQUIRE(
        wait_until([&] { return fake.call_count("get_tec_voltage_max_deciV") >= 1; }, std::chrono::milliseconds(5000)));
    CHECK(fake.call_count("get_temperature_deciC") >= 1);
    CHECK(fake.call_count("get_tec_voltage_deciV") >= 1);  // default fake camera supports the cooler
    CHECK(fake.call_count("get_tec_voltage_max_deciV") == 1);

    // (2) Hold the frame so the exposure stays in flight across two poll intervals.
    fake.hold_wait_image(true);
    driver->start_exposure(0.05, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") >= 1; }, std::chrono::milliseconds(2000)));
    const int temp_calls = fake.call_count("get_temperature_deciC");
    const int tec_calls = fake.call_count("get_tec_voltage_deciV");
    // Two poll intervals pass on the task clock; each tick is skipped.
    for (int i = 0; i < 2; ++i) {
        // The wait_for_wait_count below proves the poller finished the tick (skipped it)
        // and went back to waiting on the clock.
        const auto waits = clock.wait_count();
        clock.advance(std::chrono::milliseconds(1000));
        REQUIRE(clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5)));
    }
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    // Getters answer from the cache (no SDK traffic) while exposing.
    CHECK_NOTHROW(driver->get_ccd_temperature());
    CHECK_NOTHROW(driver->get_cooler_power());
    CHECK(fake.call_count("get_temperature_deciC") == temp_calls);
    CHECK(fake.call_count("get_tec_voltage_deciV") == tec_calls);
    CHECK(fake.call_count("get_tec_voltage_max_deciV") == 1);

    // (3) End the exposure; the poller resumes.
    fake.release_wait_image();
    REQUIRE(wait_until(
        [&] { return !driver->get_connected() || driver->get_camera_state() == alpacacore::CameraState::Idle; },
        std::chrono::milliseconds(3000)));
    clock.advance(std::chrono::milliseconds(1000));
    REQUIRE(wait_until([&] { return fake.call_count("get_temperature_deciC") > temp_calls; },
                       std::chrono::milliseconds(3000)));

    driver->set_connected(false);
    CHECK(fake.ref_count("fake-cam-0") == 0);
}

TEST_CASE("ToupTek camera - malformed frame fails ImageReady and a later valid frame recovers",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);

    fake.deliver_frame = true;
    fake.delivered_dimensions = std::pair<unsigned, unsigned>{0, 2};
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == alpacacore::AlpacaError::DriverException);

    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0};
    fake.delivered_dimensions = std::pair<unsigned, unsigned>{1, 2};
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);

    fake.delivered_dimensions.reset();
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] {
        try {
            return driver->get_image_ready();
        } catch (const AlpacaException&) {
            return false;
        }
    }));
    const auto image = driver->get_image_array();
    CHECK(image.width == 2);
    CHECK(image.height == 2);
    CHECK(image.rank == 2);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 3, 4});
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - completed exposures reuse the pull-mode stream", "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);

    REQUIRE(fake.call_count("start_pull_mode") == 1);
    REQUIRE(fake.call_count("stop") == 0);

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    // The first exposure after a connect restarts the stream to write the binning (issue #3911); no later one does.
    const int stops = fake.call_count("stop");
    const int starts = fake.call_count("start_pull_mode");
    CHECK(starts == 2);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));

    // PHD2 sends AbortExposure when Loop stops, after the last frame completed.
    // Reaping either completed worker must not stop or restart pull mode.
    driver->abort_exposure();
    CHECK(fake.call_count("stop") == stops);
    CHECK(fake.call_count("start_pull_mode") == starts);

    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - AbortExposure right after connect keeps the pull-mode stream",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(fake.call_count("start_pull_mode") == 1);

    // Idle AbortExposure straight after connect (PHD2 on Loop stop): no worker
    // ran, so connect itself must have marked the stream reusable.
    driver->abort_exposure();
    CHECK(fake.call_count("stop") == 0);

    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_image_ready(); }));
    CHECK(fake.call_count("stop") == 1);  // the first exposure's binning write, and no other restart
    CHECK(fake.call_count("start_pull_mode") == 2);

    driver->set_connected(false);
}

namespace {

// Little-endian 16-bit frame of `height` rows at `stride` pixels per row,
// every pixel of row r holding value r + 1 (so a replicated row is visible).
std::vector<std::uint8_t> frame_rows_numbered(int stride, int height) {
    std::vector<std::uint8_t> bytes;
    bytes.reserve(static_cast<std::size_t>(stride) * static_cast<std::size_t>(height) * 2);
    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < stride; ++col) {
            const auto value = static_cast<std::uint16_t>(row + 1);
            bytes.push_back(static_cast<std::uint8_t>(value & 0xFF));
            bytes.push_back(static_cast<std::uint8_t>(value >> 8));
        }
    }
    return bytes;
}

bool image_ready_eventually(alpacacore::CameraDriver& driver) {
    return wait_until([&] {
        try {
            return driver.get_image_ready();
        } catch (const AlpacaException&) {
            return false;
        }
    });
}

}  // namespace

// #977: the SDK rounds the binned OUTPUT down to even, so an odd NumX at bin 2
// used to come back one column short and (since #963) fail the exposure. The
// driver now asks for the next even output size and crops, so the client gets
// num real columns.
TEST_CASE("ToupTek camera - odd NumX at bin 2 reads real pixels from an even-grown ROI",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_bin_y(2);
    driver->set_num_x(3);
    driver->set_num_y(2);

    fake.deliver_frame = true;
    // The fake delivers floor_even(8 / 2) = 4 columns per row; the driver lays
    // them out at a 4-pixel stride (a shorter pitch is E_INVALIDARG) and reads
    // the first 3 of each row. 99 marks the cropped 4th column.
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 99, 0, 4, 0, 5, 0, 6, 0, 99, 0};
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));

    const auto roi = fake.last_roi();
    CHECK(roi.width == 8U);   // (3 + 1) * 2, not 6
    CHECK(roi.height == 4U);  // 2 * 2 is already even output
    const auto image = driver->get_image_array();
    CHECK(image.width == 3);
    CHECK(image.height == 2);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 3, 4, 5, 6});
    CHECK(driver->get_num_x() == 3);
    driver->set_connected(false);
}

// #977: a full frame whose binned height is odd (1066 / 3 = 355) cannot be
// grown, the 356th binned row is off the sensor, so the SDK delivers 354 rows
// and the driver fills the last requested row from its neighbour instead of
// failing every full-frame exposure at bin 3 (the SC571CC's 4168 / 3 = 1389).
TEST_CASE("ToupTek camera - odd full frame at bin 3 fills the missing sensor edge row from its neighbour",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.cameras[0].max_height = 1066;
    fake.cameras[0].supported_bins = {1, 2, 3, 4};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(3);
    driver->set_bin_y(3);
    REQUIRE(driver->get_num_x() == 640);
    REQUIRE(driver->get_num_y() == 355);

    fake.deliver_frame = true;
    fake.frame_bytes = frame_rows_numbered(640, 354);
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));

    const auto roi = fake.last_roi();
    CHECK(roi.height == 1066U);  // the whole even sensor; nothing more exists
    const auto image = driver->get_image_array();
    REQUIRE(image.width == 640);
    REQUIRE(image.height == 355);
    REQUIRE(image.data.size() == 640U * 355U);
    CHECK(image.data[0] == 1);
    CHECK(image.data[353U * 640U] == 354);  // last row the sensor delivered
    CHECK(image.data[354U * 640U] == 354);  // filled from its neighbour
    CHECK(image.data[354U * 640U + 639U] == 354);
    driver->set_connected(false);
}

// #977 second half: at bin 1 an odd NumX is even-padded to a one-wider ROI, and
// WaitImageV4 rejects a row pitch narrower than that frame (E_INVALIDARG), so
// this sub-frame failed on every release. The driver now lays the frame out at
// the delivered width and reads the first num_x columns.
TEST_CASE("ToupTek camera - odd NumX at bin 1 lays the even-padded frame out at its own stride",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(3);
    driver->set_num_y(2);

    fake.deliver_frame = true;
    // The fake delivers the 4-pixel even-padded span; 99 marks the cropped column.
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 99, 0, 4, 0, 5, 0, 6, 0, 99, 0};
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));

    CHECK(fake.last_roi().width == 4U);
    const auto image = driver->get_image_array();
    CHECK(image.width == 3);
    CHECK(image.height == 2);
    CHECK(image.data == std::vector<std::int32_t>{1, 2, 3, 4, 5, 6});
    driver->set_connected(false);
}

// #977: the column counterpart of the row fill. A full frame whose binned width
// is odd (1066 / 3 = 355) cannot be grown, so the SDK delivers 354 columns and
// the driver fills the last requested column from its neighbour.
TEST_CASE("ToupTek camera - odd full frame at bin 3 fills the missing sensor edge column from its neighbour",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.cameras[0].max_width = 1066;
    fake.cameras[0].supported_bins = {1, 2, 3, 4};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(3);
    driver->set_bin_y(3);
    REQUIRE(driver->get_num_x() == 355);
    REQUIRE(driver->get_num_y() == 360);

    fake.deliver_frame = true;
    // 360 rows at the driver's 355-pixel stride, every pixel of column c = c + 1
    // for the 354 delivered columns; column 354 is never written (stays 0).
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(355) * 360 * 2, 0);
    for (int row = 0; row < 360; ++row) {
        for (int col = 0; col < 354; ++col) {
            const auto value = static_cast<std::uint16_t>(col + 1);
            const std::size_t at = (static_cast<std::size_t>(row) * 355 + static_cast<std::size_t>(col)) * 2;
            bytes[at] = static_cast<std::uint8_t>(value & 0xFF);
            bytes[at + 1] = static_cast<std::uint8_t>(value >> 8);
        }
    }
    fake.frame_bytes = bytes;
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));

    CHECK(fake.last_roi().width == 1066U);
    const auto image = driver->get_image_array();
    REQUIRE(image.width == 355);
    REQUIRE(image.height == 360);
    CHECK(image.data[0] == 1);
    CHECK(image.data[353] == 354);                 // last column the sensor delivered
    CHECK(image.data[354] == 354);                 // filled from its neighbour
    CHECK(image.data[359U * 355U + 354U] == 354);  // same on the last row
    driver->set_connected(false);
}

// #3911: Toupcam_put_Roi takes even offsets only. The driver reads from the even column and row before an odd one and
// crops, so the image starts at the pixel the client asked for, on both axes and at odd bins too.
TEST_CASE("ToupTek camera - a sub-frame at an odd StartX or StartY starts at the requested pixel",
          "[touptek][camera][unit][fakesdk][issue3911]") {
    struct Frame {
        int bin, start_x, start_y, num_x, num_y;
    };
    const Frame f = GENERATE(Frame{1, 5, 7, 4, 4}, Frame{1, 5, 8, 3, 3}, Frame{1, 4, 7, 4, 3}, Frame{1, 11, 13, 5, 5},
                             Frame{2, 5, 7, 4, 3}, Frame{3, 5, 7, 4, 3}, Frame{3, 4, 9, 3, 4}, Frame{1, 159, 119, 1, 1},
                             Frame{1, 1, 1, 159, 119});
    CAPTURE(f.bin, f.start_x, f.start_y, f.num_x, f.num_y);
    const bool sixteen_bit = GENERATE(true, false);
    CAPTURE(sixteen_bit);
    // Neighbouring pixels always differ, in 8 bits too.
    const auto pixel = [sixteen_bit](unsigned x, unsigned y) {
        return static_cast<std::uint16_t>((x * 7U + y * 31U) % (sixteen_bit ? 65521U : 251U));
    };
    auto fake = make_fake_with_camera();
    fake.cameras[0].supported_bins = {1, 2, 3};
    fake.deliver_frame = true;
    fake.sensor_pixel = pixel;
    // A small sensor: the near-full frame of a 1920 x 1080 one takes the fake most of a minute in a sanitizer build.
    fake.cameras[0].max_width = 160;
    fake.cameras[0].max_height = 120;
    if (!sixteen_bit) {
        fake.cameras[0].bit_depth_max = 8;
        fake.raw_format = {0x59595959, 8};
    }
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    if (f.bin != 1) driver->set_bin_x(f.bin);
    driver->set_num_x(f.num_x);
    driver->set_num_y(f.num_y);
    driver->set_start_x(f.start_x);
    driver->set_start_y(f.start_y);
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));

    const auto roi = fake.last_roi();
    CHECK((roi.start_x | roi.start_y | roi.width | roi.height) % 2U == 0U);  // what Toupcam_put_Roi takes
    CHECK(roi.start_x + roi.width <= 160U);
    CHECK(roi.start_y + roi.height <= 120U);
    std::vector<std::int32_t> expected;
    for (int row = 0; row < f.num_y; ++row) {
        for (int col = 0; col < f.num_x; ++col) {
            expected.push_back(pixel(static_cast<unsigned>((f.start_x + col) * f.bin),
                                     static_cast<unsigned>((f.start_y + row) * f.bin)));
        }
    }
    const auto image = driver->get_image_array();
    CHECK(image.width == f.num_x);
    CHECK(image.height == f.num_y);
    CHECK((image.data == expected));  // not decomposed: a full frame would print some 19,000 values
    CHECK(driver->get_start_x() == f.start_x);
    CHECK(driver->get_start_y() == f.start_y);
    driver->set_connected(false);
}

// #3911: at an odd bin an odd start and an even size that ends at the sensor edge need one binned pixel past the
// sensor to keep the SDK's output even. The last column is then filled from its neighbour (#977); the start stays.
TEST_CASE("ToupTek camera - an odd start at bin 3 that ends at the sensor edge fills the last column",
          "[touptek][camera][unit][fakesdk][issue3911]") {
    auto fake = make_fake_with_camera();
    fake.cameras[0].supported_bins = {1, 2, 3};
    fake.deliver_frame = true;
    fake.sensor_pixel = [](unsigned x, unsigned) { return static_cast<std::uint16_t>(x); };
    fake.cameras[0].max_width = 1066;  // 355 pixels at bin 3
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(3);
    driver->set_num_x(4);
    driver->set_num_y(2);
    driver->set_start_x(351);
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));
    CHECK(driver->get_image_array().data == std::vector<std::int32_t>{1053, 1056, 1059, 1059, 1053, 1056, 1059, 1059});
    driver->set_connected(false);
}

// #3911: the thermal switch holds the shared handle, so the camera keeps the last session's binning and ROI over a
// Disconnect and a Connect, while the driver reports a full frame at bin 1.
TEST_CASE("ToupTek camera - the first exposure after a reconnect with the thermal switch connected is a full frame",
          "[touptek][camera][unit][fakesdk][issue3911]") {
    const bool switch_holds_handle = GENERATE(true, false);
    CAPTURE(switch_holds_handle);
    auto fake = make_fake_with_camera();
    fake.cameras[0].supports_heat = true;
    fake.deliver_frame = true;
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    if (switch_holds_handle) thermal->set_connected(true);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_num_x(4);
    driver->set_num_y(4);
    driver->set_start_x(10);
    driver->start_exposure(0.01, true);
    REQUIRE(image_ready_eventually(*driver));
    driver->set_connected(false);

    driver->set_connected(true);
    REQUIRE(driver->get_bin_x() == 1);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { CHECK(driver->get_image_ready()); }) == 0);
    const auto roi = fake.last_roi();
    CHECK(roi.start_x == 0U);
    CHECK(roi.start_y == 0U);
    CHECK(roi.width == 1920U);
    CHECK(roi.height == 1080U);
    CHECK(driver->get_image_array().width == 1920);
    CHECK(driver->get_image_array().height == 1080);
    driver->set_connected(false);
    thermal->set_connected(false);
}

// #913 still holds: a frame below what the ROI math predicts is malformed. Here
// the fake answers 3 columns for a grown 8-pixel span at bin 2 (4 expected);
// frame_image alone (build_frame_image with FrameEdgeRule::ReplicateOne) would
// accept a one-column deficit, so this pins the worker's check against the
// predicted size.
TEST_CASE("ToupTek camera - a frame shorter than the binned ROI contract still fails",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_bin_x(2);
    driver->set_bin_y(2);
    driver->set_num_x(3);
    driver->set_num_y(2);

    fake.deliver_frame = true;
    fake.frame_bytes = {1, 0, 2, 0, 3, 0, 4, 0, 5, 0, 6, 0};
    fake.delivered_dimensions = std::pair<unsigned, unsigned>{3, 2};
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }));
    CHECK(error_code_of([&] { (void)driver->get_image_ready(); }) == alpacacore::AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)driver->get_image_array(); }) == alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - no delivered frame fails ImageReady and ImageArray", "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.01, true);

    const auto image_ready_error = [&] { return error_code_of([&] { (void)driver->get_image_ready(); }); };
    REQUIRE(wait_until([&] { return image_ready_error() == alpacacore::AlpacaError::DriverException; }));

    const auto image_array_error = [&] { return error_code_of([&] { (void)driver->get_image_array(); }); };
    CHECK(image_array_error() == alpacacore::AlpacaError::DriverException);
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - dimensions above INT_MAX fail before conversion", "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.deliver_frame = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);

    const auto has_dimension_limit_error = [](auto&& read) {
        try {
            read();
        } catch (const AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException &&
                   std::string(e.what()).find("ToupTek frame dimensions exceed supported limits") != std::string::npos;
        }
        return false;
    };
    const auto over_limit = static_cast<unsigned>(std::numeric_limits<int>::max()) + 1U;
    for (const auto& dimensions : {std::pair<unsigned, unsigned>{over_limit, 2U}, {2U, over_limit}}) {
        fake.delivered_dimensions = dimensions;
        driver->start_exposure(0.01, true);
        REQUIRE(wait_until([&] { return has_dimension_limit_error([&] { (void)driver->get_image_ready(); }); }));
        CHECK(has_dimension_limit_error([&] { (void)driver->get_image_array(); }));
    }
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - a frame arriving after the watchdog fails both image readers",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.deliver_frame = true;
    fake.delivered_dimensions = std::pair<unsigned, unsigned>{2U, 2U};

    std::mutex gate_mutex;
    std::condition_variable gate_cv;
    bool wait_image_entered = false;
    bool release_wait_image = false;
    fake.before_call = [&](const std::string& method) {
        if (method != "pull_image") return;
        std::unique_lock<std::mutex> lock(gate_mutex);
        wait_image_entered = true;
        gate_cv.notify_all();
        gate_cv.wait(lock, [&] { return release_wait_image; });
    };

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.01, true);

    bool waiting = false;
    {
        std::unique_lock<std::mutex> lock(gate_mutex);
        waiting = gate_cv.wait_for(lock, std::chrono::seconds(2), [&] { return wait_image_entered; });
    }
    CHECK(waiting);
    if (!waiting) {
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            release_wait_image = true;
        }
        gate_cv.notify_all();
        driver->set_connected(false);
        return;
    }

    const bool watchdog_expired = wait_until(
        [&] { return driver->get_camera_state() == alpacacore::CameraState::Idle; }, std::chrono::seconds(17));
    CHECK(watchdog_expired);
    {
        std::lock_guard<std::mutex> lock(gate_mutex);
        release_wait_image = true;
    }
    gate_cv.notify_all();
    if (!watchdog_expired) {
        driver->set_connected(false);
        return;
    }

    const auto is_late_frame_failure = [](auto&& read) {
        try {
            read();
        } catch (const AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException &&
                   std::string(e.what()).find("did not complete before its deadline") != std::string::npos;
        }
        return false;
    };
    REQUIRE(wait_until([&] { return is_late_frame_failure([&] { (void)driver->get_image_ready(); }); }));
    CHECK(is_late_frame_failure([&] { (void)driver->get_image_array(); }));
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - aborting a held image wait leaves ImageReady false without an error",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.hold_wait_image(true);
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") > 0; }));

    driver->abort_exposure();
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - malformed exposure failure clears on reconnect", "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.deliver_frame = true;
    fake.delivered_dimensions = std::pair<unsigned, unsigned>{0, 2};
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    driver->set_num_x(2);
    driver->set_num_y(2);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until([&] {
        try {
            (void)driver->get_image_ready();
        } catch (const AlpacaException& e) {
            return e.error_code() == alpacacore::AlpacaError::DriverException;
        }
        return false;
    }));

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

// open-astro#294: a wheel's DeviceState is the single Position member, so it already costs one
// device read and the static members cost none; this pins that so a cache is not needed.
// Falsified by: touptek_filterwheel_driver.cpp get_names() calling
// sdk_.get_filter_wheel_position() (position reads 4 after the loop, not 1).
TEST_CASE("ToupTek AFW - DeviceState is one device read and static members cost none",
          "[touptek][filterwheel][unit][fakesdk]") {
    FakeToupTekSDK fake;
    FakeToupTekSDK::ToupFilterWheelInfo wheel;
    wheel.id = "fake-afw-0";
    wheel.name = "FakeAFW";
    wheel.model_name = "AFW-M";
    fake.wheels.push_back(wheel);
    fake.wheel_position_script = {0, 0, 0, 0, 0, 0, 0, 0};

    auto driver = alpacacore::vendor::touptek::create_touptek_filterwheel_by_id(0, "fake-afw-0", fake);
    driver->set_connected(true);
    const int base = fake.call_count("get_filter_wheel_position");

    CHECK(driver->get_device_state().size() == 2);  // Position, TimeStamp
    CHECK(fake.call_count("get_filter_wheel_position") - base == 1);
    for (int i = 0; i < 3; ++i) {
        (void)driver->get_names();
        (void)driver->get_focus_offsets();
    }
    CHECK(fake.call_count("get_filter_wheel_position") - base == 1);
    driver->set_connected(false);
}

namespace {

// Blocks the named SDK call for `delay` once armed; `entered` is set while it is in flight.
void delay_sdk_call(FakeToupTekSDK& fake, const std::string& name, std::chrono::milliseconds delay,
                    std::atomic<bool>& entered) {
    fake.before_call = [name, delay, &entered](const std::string& call) {
        if (call == name) {
            entered.store(true);
            std::this_thread::sleep_for(delay);
        }
    };
}

void wait_for_entered(const std::atomic<bool>& entered) {
    for (int i = 0; i < 400 && !entered.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    REQUIRE(entered.load());
}

// `timed` that swallows an AlpacaException: only the latency matters here.
template <typename Fn>
std::chrono::microseconds time_of(Fn&& fn) {
    return alpacacore::test::timed([&] {
        try {
            fn();
        } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): only the latency matters
        }
    });
}

constexpr std::chrono::milliseconds kSlowDevice{300};
constexpr std::chrono::milliseconds kNoIoBound{20};

}  // namespace

TEST_CASE("ToupTek thermal switch - no-I/O getters do not wait on a heater read",
          "[touptek][switch][unit][fakesdk][io-lock]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);
    std::atomic<bool> entered{false};
    delay_sdk_call(fake, "get_heat", kSlowDevice, entered);

    std::thread read([&] { (void)time_of([&] { (void)thermal->get_switch_value(0); }); });
    wait_for_entered(entered);

    CHECK(time_of([&] { (void)thermal->get_max_switch(); }) < kNoIoBound);
    CHECK(time_of([&] { (void)thermal->get_unique_id(); }) < kNoIoBound);
    CHECK(time_of([&] { (void)thermal->get_switch_name(0); }) < kNoIoBound);
    CHECK(time_of([&] { (void)thermal->get_connected(); }) < kNoIoBound);

    read.join();
    fake.before_call = nullptr;
    thermal->set_connected(false);
}

TEST_CASE("ToupTek thermal switch - no-I/O getters do not wait on a connect",
          "[touptek][switch][unit][fakesdk][io-lock]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    std::atomic<bool> entered{false};
    delay_sdk_call(fake, "get_heat_max", kSlowDevice, entered);

    std::thread connect([&] { (void)time_of([&] { thermal->set_connected(true); }); });
    wait_for_entered(entered);

    CHECK(time_of([&] { (void)thermal->get_max_switch(); }) < kNoIoBound);
    CHECK(time_of([&] { (void)thermal->get_unique_id(); }) < kNoIoBound);
    CHECK(time_of([&] { (void)thermal->get_connected(); }) < kNoIoBound);

    connect.join();
    fake.before_call = nullptr;
    thermal->set_connected(false);
}

TEST_CASE("ToupTek thermal switch - disconnect with a read in flight returns and closes after it",
          "[touptek][switch][unit][fakesdk][io-lock]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);
    std::atomic<bool> entered{false};
    delay_sdk_call(fake, "get_heat", kSlowDevice, entered);

    std::atomic<int> outcome{-1};
    std::thread read([&] { outcome = worker_code_of([&] { (void)thermal->get_switch_value(0); }); });
    wait_for_entered(entered);

    CHECK(time_of([&] { thermal->set_connected(false); }) < std::chrono::seconds(5));
    read.join();
    fake.before_call = nullptr;
    // A disconnect racing the read may refuse it with NotConnected, but never fails it on a closed handle
    // (the fake raises DriverException).
    CHECK((outcome == 0 || outcome == alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(thermal->get_connected());
    CHECK(fake.underflow_closes == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

TEST_CASE("ToupTek thermal switch - disconnect with a write in flight closes the handle after the write",
          "[touptek][switch][unit][fakesdk][io-lock]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);
    std::atomic<bool> entered{false};
    delay_sdk_call(fake, "put_heat", kSlowDevice, entered);

    std::atomic<int> outcome{-1};
    std::thread write([&] { outcome = worker_code_of([&] { thermal->set_switch_value(0, 1.0); }); });
    wait_for_entered(entered);

    CHECK(time_of([&] { thermal->set_connected(false); }) < std::chrono::seconds(5));
    write.join();
    fake.before_call = nullptr;
    // The close waits for the write: it never lands on a closed handle (the fake raises DriverException).
    CHECK((outcome == 0 || outcome == alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(thermal->get_connected());
    CHECK(fake.underflow_closes == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

// Falsified by: touptek_thermal_switch_driver.cpp read_value() reading the SDK directly instead of through
// status_cache_ (get_heat is called again on the second read inside the 100 ms TTL).
TEST_CASE("ToupTek thermal switch - reads inside the TTL share one cached frame", "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);

    (void)thermal->get_switch_value(0);
    const int base = fake.call_count("get_heat");
    (void)thermal->get_switch_value(0);
    (void)thermal->get_switch_value(0);
    CHECK(fake.call_count("get_heat") == base);

    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    (void)thermal->get_switch_value(0);
    CHECK(fake.call_count("get_heat") - base == 1);
    thermal->set_connected(false);
}

// Falsified by: touptek_thermal_switch_driver.cpp write_element_value() dropping its
// status_cache_.invalidate() (the read after a write serves the pre-write frame).
TEST_CASE("ToupTek thermal switch - a write drops the cached frame", "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);

    CHECK(thermal->get_switch_value(0) == 0.0);
    thermal->set_switch_value(0, 1.0);
    CHECK(thermal->get_switch_value(0) == 1.0);  // inside the TTL: only a refill can show the write
    thermal->set_connected(false);
}

// Falsified by: ttl_status_cache.h get() dropping its health_.faulted() throw, or read_value() bypassing the
// cache (the third failure reports the raw SDK error, not "communications compromised").
TEST_CASE("ToupTek thermal switch - a dead link refuses reads after three failed refills",
          "[touptek][switch][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    thermal->set_connected(true);
    (void)thermal->get_switch_value(0);

    fake.throw_from.insert("get_heat");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (int i = 0; i < 2; ++i) {
        CHECK_THROWS(thermal->get_switch_value(0));
    }
    try {
        (void)thermal->get_switch_value(0);
        FAIL("expected a throw");
    } catch (const AlpacaException& ex) {
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
    CHECK(thermal->get_connected());

    fake.throw_from.clear();
    CHECK(thermal->get_switch_value(0) == 0.0);
    thermal->set_connected(false);
}

namespace {

// Holds one SDK call (open_camera_by_id unless `call` is set) on the fake's
// before_call hook until released, so a test can probe the driver while its
// connect or disconnect sits inside that call.
struct OpenLatch {
    std::string call = "open_camera_by_id";
    std::mutex m;
    std::condition_variable cv;
    bool entered = false;
    bool released = false;

    void install(FakeToupTekSDK& fake) {
        fake.before_call = [this](const std::string& fn) {
            if (fn != call) return;
            std::unique_lock<std::mutex> lock(m);
            entered = true;
            cv.notify_all();
            cv.wait(lock, [&] { return released; });
        };
    }
    bool wait_entered() {
        std::unique_lock<std::mutex> lock(m);
        return cv.wait_for(lock, std::chrono::seconds(2), [&] { return entered; });
    }
    void release() {
        std::lock_guard<std::mutex> lock(m);
        released = true;
        cv.notify_all();
    }
};

}  // namespace

TEST_CASE("ToupTek camera - identity getters and Connected do not wait for a connect held in the SDK open (#1844)",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    OpenLatch latch;
    latch.install(fake);

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    std::thread connector([&] { driver->set_connected(true); });
    const bool entered = latch.wait_entered();

    std::promise<std::pair<std::string, bool>> result;
    auto future = result.get_future();
    std::thread reader([&] { result.set_value({driver->get_name(), driver->get_connected()}); });
    const bool returned = entered && future.wait_for(std::chrono::seconds(1)) == std::future_status::ready;

    latch.release();  // always release, so a failing run cannot hang the join
    connector.join();
    reader.join();

    REQUIRE(entered);
    CHECK(returned);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("ToupTek camera - a disconnect sent during a held SDK open leaves the camera disconnected (#1844)",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    OpenLatch latch;
    latch.install(fake);

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->connect();
    REQUIRE(latch.wait_entered());
    // The synchronous set_connected(false) reaches the record gate in the driver; the async
    // disconnect() records inside AsyncConnectable and would never reach it.
    std::promise<void> done;
    auto future = done.get_future();
    std::thread disconnector([&] {
        driver->set_connected(false);
        done.set_value();
    });
    const bool returned = future.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
    latch.release();  // always release, so a failing run cannot hang the join
    disconnector.join();

    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK(returned);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.ref_count("fake-cam-0") == 0);
    CHECK(fake.physical_opens == fake.physical_closes);
}

TEST_CASE("ToupTek camera - Name and Connected do not wait for a disconnect held in the SDK close (#1844)",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    OpenLatch latch;
    latch.call = "close_camera";
    latch.install(fake);

    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    driver->set_connected(true);
    std::thread disconnector([&] { driver->set_connected(false); });
    const bool entered = latch.wait_entered();

    std::promise<std::pair<std::string, bool>> result;
    auto future = result.get_future();
    std::thread reader([&] { result.set_value({driver->get_name(), driver->get_connected()}); });
    const bool returned = entered && future.wait_for(std::chrono::seconds(1)) == std::future_status::ready;

    latch.release();  // always release, so a failing run cannot hang the join
    disconnector.join();
    reader.join();

    REQUIRE(entered);
    CHECK(returned);
    const auto [name, connected] = future.get();
    CHECK(name == "ToupTek FakeCam One");
    CHECK_FALSE(connected);
    CHECK(fake.ref_count("fake-cam-0") == 0);
}

TEST_CASE("ToupTek camera - Name does not wait for a second ToupTek camera held in the SDK open (#1844)",
          "[touptek][camera][unit][fakesdk]") {
    // One fake for both drivers: on hardware every ToupTek driver shares one SDK
    // wrapper, whose mutex covers enumerate_cameras and every open.
    auto fake = make_fake_with_camera();
    fake.cameras.push_back(FakeToupTekSDK::default_camera("fake-cam-1", "FakeCam Two"));
    OpenLatch latch;
    latch.install(fake);

    auto idle = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    auto other = alpacacore::vendor::touptek::create_touptek_camera(1, 1, fake);
    std::thread connector([&] { other->set_connected(true); });
    const bool entered = latch.wait_entered();

    std::promise<std::string> result;
    auto future = result.get_future();
    std::thread reader([&] { result.set_value(idle->get_name()); });
    const bool returned = entered && future.wait_for(std::chrono::seconds(1)) == std::future_status::ready;

    latch.release();  // always release, so a failing run cannot hang the join
    connector.join();
    reader.join();

    REQUIRE(entered);
    CHECK(returned);
    CHECK(future.get() == "ToupTek FakeCam One");
    other->set_connected(false);
    // Name keeps the identity after a disconnect, without asking the SDK again.
    CHECK(other->get_name() == "ToupTek FakeCam Two");
}

TEST_CASE("ToupTek camera - identity getters keep the start-up values after a connect and disconnect (#1844)",
          "[touptek][camera][unit][fakesdk]") {
    auto fake = make_fake_with_camera();
    fake.cameras[0].supports_cg = true;  // two readout modes: HCG and LCG
    fake.cameras[0].supports_pulse_guide = true;
    auto driver = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    const std::string name = driver->get_name();
    REQUIRE(name == "ToupTek FakeCam One");
    REQUIRE(driver->get_can_pulse_guide());

    driver->set_connected(true);
    driver->set_connected(false);

    CHECK(driver->get_can_pulse_guide());
    CHECK(driver->get_name() == name);
    // The mode list is kept too: index 1 is not InvalidValue.
    require_alpaca_error([&] { driver->set_readout_mode(1); }, alpacacore::AlpacaError::NotConnected);
}
