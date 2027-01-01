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

// Hardware-free driver tests through the fault-injectable GPhotoSDK/RawDecoder
// seams (issue #489). Before this, the gphoto camera driver's connect,
// widget-fallback, ISO, and bulb-capture code paths were only exercisable
// against real DSLR hardware.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/gphoto/gphoto_camera_driver.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <memory>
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
#include "fake_gphoto_sdk.h"
#include "fake_raw_decoder.h"
#include "fake_task_clock.h"
#include "getter_stall_probe.h"
#include "locked_gphoto_sdk.h"

using alpacacore::AlpacaException;
using alpacacore::test::FakeGPhotoSDK;
using alpacacore::test::FakeRawDecoder;
using alpacacore::test::reset_gphoto_sensor_cache;
using alpacacore::test::unique_test_model;

namespace {

FakeGPhotoSDK::FakeCamera make_camera(const std::string& model = "Nikon DSC D5300",
                                      const std::string& port = "usb:001,004") {
    FakeGPhotoSDK::FakeCamera cam;
    cam.model = unique_test_model(model);
    cam.port = port;
    cam.choices["iso"] = {"100", "200", "400", "800"};
    cam.choice_value["iso"] = "200";
    cam.choices["shutterspeed2"] = {"1/4000", "1/200", "1", "30", "bulb"};
    cam.choice_value["shutterspeed2"] = "1/200";
    cam.toggle_value["bulb"] = false;
    cam.choices["imageformat"] = {"NEF (Raw)", "JPEG Fine"};
    cam.choice_value["imageformat"] = "JPEG Fine";
    return cam;
}

using alpacacore::test::require_alpaca_error;

// A camera that left the USB bus mid-exposure disconnects itself, and CameraState then throws NotConnected:
// no exposure is in progress either way.
void wait_for_exposure_to_finish(alpacacore::CameraDriver& driver) {
    for (int i = 0; i < 500; ++i) {
        try {
            if (driver.get_camera_state() != alpacacore::CameraState::Exposing) return;
        } catch (const AlpacaException& e) {
            if (e.error_code() == alpacacore::AlpacaError::NotConnected) return;
            throw;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void await_exposure_worker(alpacacore::CameraDriver& driver) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (driver.get_camera_state() == alpacacore::CameraState::Exposing &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::yield();
    }
    REQUIRE(driver.get_camera_state() != alpacacore::CameraState::Exposing);
}

// A camera whose longest native shutter choice is very short (1/50s), so a
// bulb test can request a still-fast exposure (well under a second of real
// sleeping in bulb_capture_with_abort's slice loop) that nonetheless exceeds
// every native choice and forces the driver into the bulb toggle sequence.
FakeGPhotoSDK::FakeCamera make_bulb_camera() {
    auto cam = make_camera("Nikon DSC D5300 (bulb)", "usb:001,005");
    cam.choices["shutterspeed2"] = {"1/4000", "1/200", "1/50", "bulb"};
    cam.choice_value["shutterspeed2"] = "1/200";
    return cam;
}

// Canon EOS body: no standalone "bulb" widget, bulb is the shutterspeed choice plus the eosremoterelease
// press/release pair (issue #640).
FakeGPhotoSDK::FakeCamera make_canon_camera() {
    auto cam = make_camera("Canon EOS 250D", "usb:001,006");
    cam.toggle_value.erase("bulb");
    cam.choices["shutterspeed2"] = {"1/4000", "1/200", "1/50", "bulb"};
    cam.choice_value["shutterspeed2"] = "1/200";
    cam.choices["eosremoterelease"] = {"None", "Press Half", "Press Full", "Release Half", "Release Full"};
    cam.choice_value["eosremoterelease"] = "None";
    return cam;
}

// Runs a bulb hold and its file wait on the fake clock (ADR 0005 rule 2): every drained hold slice and every file
// poll advances virtual time by its own budget, so the case spends no real time in either.
void run_bulb_on_fake_clock(FakeGPhotoSDK& fake, alpacacore::test::FakeTaskClock& clock) {
    fake.skip_sleeps = true;
    fake.before_call = [&clock](const std::string& name) {
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
        if (name == "poll_bulb_file_and_download") clock.advance(std::chrono::seconds(1));
    };
}

// A hold that only an abort ends (ADR 0005 rule 2): the clock stays still, so a hold loop that misses the abort
// would call drain_events without bound and grow the fake's call log. A correct hold also spins until the test thread
// requests the abort, and how many slices that takes depends on how long the OS leaves the test thread off the CPU,
// not on the driver. So the first kFree slices are free, each of the next kThrottled slices backs off 1 ms of real
// time (at least 2 s in all, the stop cases' 2 s budget), and only past both does the hook set `past_cap` and jump
// the clock 2 h so the hold ends on virtual time; the case then fails on CHECK_FALSE(hold.past_cap).
struct AbortOnlyHold {
    static constexpr int kFree = 1000;
    static constexpr int kThrottled = 2000;
    std::atomic<bool> holding{false};
    std::atomic<bool> past_cap{false};
    std::atomic<int> slices{0};

    void install(FakeGPhotoSDK& fake, alpacacore::test::FakeTaskClock& clock) {
        fake.skip_sleeps = true;
        fake.before_call = [this, &clock](const std::string& name) { on_call(name, clock); };
    }
    void on_call(const std::string& name, alpacacore::test::FakeTaskClock& clock) {
        if (name != "drain_events") return;
        holding.store(true);
        const int slice = ++slices;
        if (slice > kFree + kThrottled) {
            past_cap.store(true);
            clock.advance(std::chrono::hours(2));
        } else if (slice > kFree) {
            // A back-off on a fake hook, not a wait on a driver timer (ADR 0005 rule 2): it leaves real time for
            // the test thread's abort request while the clock stays still.
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

// Waits for a worker-thread flag; a thread rendezvous, not a driver timer.
void await_flag(const std::atomic<bool>& flag) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!flag.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    REQUIRE(flag.load());
}

// A failed exposure is reported by ImageReady and ImageArray, not by a sticky CameraState Error (issue #1204,
// the ZWO shape): both throw DriverException naming the SDK failure.
void require_exposure_failure_reported(const alpacacore::CameraDriver& driver, const std::string& sdk_text) {
    const std::function<void()> calls[] = {[&] { (void)driver.get_image_ready(); },
                                           [&] { (void)driver.get_image_array(); }};
    for (const auto& call : calls) {
        try {
            call();
            FAIL("ImageReady and ImageArray must throw after a failed exposure");
        } catch (const AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(e.what()).find("Exposure failed: ") != std::string::npos);
            CHECK(std::string(e.what()).find(sdk_text) != std::string::npos);
        }
    }
}

// A camera in a mode with no shutter speed to set and no bulb: the exposure members say what to do on the camera,
// and no invented limit is reported.
void require_no_exposure_control(alpacacore::CameraDriver& driver) {
    const std::function<void()> calls[] = {
        [&] { (void)driver.get_exposure_min(); }, [&] { (void)driver.get_exposure_max(); },
        [&] { driver.start_exposure(1.0, true); }, [&] { driver.start_exposure(60.0, true); }};
    for (const auto& call : calls) {
        try {
            call();
            FAIL("a camera with no exposure control must refuse");
        } catch (const AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
            CHECK(std::string(e.what()).find("mode dial to M") != std::string::npos);
        }
    }
    require_alpaca_error([&] { driver.start_exposure(-1.0, true); }, alpacacore::AlpacaError::InvalidValue);
}

// Starts an exposure once a body a stop or the watchdog ended has returned: StartExposure refuses with
// InvalidOperation until then, rather than read the camera beside it (libgphoto2 serves one caller per handle).
void start_once_body_returns(alpacacore::CameraDriver& driver, double duration) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    int code = alpacacore::AlpacaError::InvalidOperation;
    while (code == alpacacore::AlpacaError::InvalidOperation && std::chrono::steady_clock::now() < deadline) {
        code = alpacacore::test::error_code_of([&] { driver.start_exposure(duration, true); });
        if (code == alpacacore::AlpacaError::InvalidOperation) std::this_thread::yield();
    }
    REQUIRE(code == 0);
}

// AbortExposure returns before the body ends (decision 0020 rule 5, cancel()). A NumX write first waits for that body
// (wait_until_idle), so the checks after it see everything the body sent. NumX has no value before the sensor size is
// known (a mirror lock-up camera skips the priming capture), so that case writes 1.
void await_aborted_body(alpacacore::CameraDriver& driver) {
    int num_x = 1;
    if (alpacacore::test::error_code_of([&] { num_x = driver.get_num_x(); }) != 0) num_x = 1;
    driver.set_num_x(num_x);
}

// The driver's kBodyStopWait: how long StartExposure and a setting wait for a body that an abort left in the SDK.
constexpr auto kBodyStopWait = std::chrono::seconds(40);

}  // namespace

TEST_CASE("GPhoto camera fake - connect populates handle and balances open/close", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    CHECK(fake.open_count == 1);
    CHECK(fake.close_count == 0);
    // Connect must have taken the priming capture+decode, not the on-disk
    // sensor-cache shortcut -- otherwise reset_gphoto_sensor_cache() above
    // has silently stopped working and every test here loses that coverage.
    CHECK(decoder.decode_call_count.load() >= 1);
    // Priming must not look like a real exposure to an ASCOM client.
    CHECK(driver->get_image_ready() == false);
    alpacacore::test::require_last_exposure_unset(*driver);

    driver->set_connected(false);
    CHECK(driver->get_connected() == false);
    CHECK(fake.close_count == 1);
}

// open-astro#2148: the real GPhotoSDKWrapper::get_gphoto_version() takes no lock, so the SDK-version hook must not
// wait behind an open_camera() in flight. LockedGPhotoSDK used to forward it under the one mutex the held open sleeps
// under, so the contract sweep's "firmware and SDK hooks do not block" case failed whenever the hook landed inside
// the open (the #1646 shape, here only in the decorator).
// Falsified by: AlpacaCore/tests/locked_gphoto_sdk.h get_gphoto_version(): forwarding under the shared mutex_
// (locked([&] {...})), so the hook waits out the 300 ms open.
TEST_CASE("FakeGPhotoSDK via LockedGPhotoSDK - SDK version hook does not wait on an in-flight open",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<bool> in_open{false};
    fake.before_call = [&](const std::string& name) {
        if (name == "open_camera") {
            in_open.store(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(300));  // a slow USB open, held in real time
        }
    };
    alpacacore::test::LockedGPhotoSDK sdk(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, sdk, decoder);

    driver->connect();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!in_open.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    REQUIRE(in_open.load());
    CHECK(alpacacore::test::timed([&] { (void)driver->get_device_sdk_version(); }) < std::chrono::milliseconds(100));

    while (driver->get_connecting() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    driver->set_connected(false);
}

// Decision 0024: libgphoto2 names a Sony body in PC-remote mode "Sony Alpha-A7 III (Control)"; the qualifier is a
// connection mode, so it goes in the Description. Falsified by: gphoto_camera_driver.cpp get_name() returning
// camera_info_.model as read.
TEST_CASE("GPhoto camera fake - the Name drops a libgphoto2 qualifier and the Description keeps it",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera("Sony Alpha-A7 III (Control)"));
    const std::string model = fake.cameras[0].model;  // "Sony Alpha-A7 III (Control) [pid N]"
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_name().find('(') == std::string::npos);
    CHECK(driver->get_name().rfind("Sony Alpha-A7 III", 0) == 0);
    CHECK(driver->get_description() == "DSLR / Mirrorless Camera Driver, " + model);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - exposure validation distinguishes global and connected camera limits",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto camera = make_camera();
    camera.toggle_value.erase("bulb");
    camera.choices["shutterspeed2"] = {"1/200", "1", "30"};
    fake.cameras.push_back(std::move(camera));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    SECTION("before connecting") {}
    SECTION("after disconnecting") {
        driver->set_connected(true);
        driver->set_connected(false);
    }
    SECTION("connected native-only camera") {
        driver->set_connected(true);
        REQUIRE(driver->get_exposure_max() == 30.0);
    }

    for (const double invalid :
         {-1.0, 3601.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        require_alpaca_error([&] { driver->start_exposure(invalid, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    for (const double duration : {60.0, 100.0, 3600.0}) {
        require_alpaca_error(
            [&] { driver->start_exposure(duration, true); },
            driver->get_connected() ? alpacacore::AlpacaError::InvalidValue : alpacacore::AlpacaError::NotConnected);
    }
}

TEST_CASE("GPhoto camera fake - connected PulseGuide is NotImplemented and names no library",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    // The message reaches the ASCOM client, so it names the kind of camera,
    // not the library the driver happens to be built on.
    bool threw = false;
    try {
        driver->pulse_guide(0, 100);
    } catch (const AlpacaException& e) {
        threw = true;
        CHECK(e.error_code() == alpacacore::AlpacaError::NotImplemented);
        const std::string msg = e.what();
        std::string lowered = msg;
        std::transform(lowered.begin(), lowered.end(), lowered.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        CHECK(lowered.find("gphoto") == std::string::npos);
        CHECK(msg.find("DSLR / mirrorless camera") != std::string::npos);
    }
    CHECK(threw);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - IsPulseGuiding without a guide port is not implemented",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto camera = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    alpacacore::test::check_is_pulse_guiding_without_port(*camera);
}

TEST_CASE("GPhoto camera fake - connected cooler members raise PropertyNotImplemented",
          "[gphoto][camera][unit][fakesdk]") {
    // While disconnected these throw NotConnected first (driver-lifecycle.instructions.md "ASCOM contract precedence",
    // #658); once connected a camera without a cooler raises PropertyNotImplemented (ICameraV4 CoolerOn,
    // CoolerPower: "if not supported"), never a made-up false or 0.0 (issue #1477).
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    CHECK_FALSE(driver->get_can_get_cooler_power());
    alpacacore::test::require_no_cooler_members(*driver);
    for (auto fn : {std::function<void()>([&] { (void)driver->get_set_ccd_temperature(); }),
                    std::function<void()>([&] { driver->set_set_ccd_temperature(0.0); })}) {
        bool threw = false;
        try {
            fn();
        } catch (const AlpacaException& e) {
            threw = true;
            CHECK(e.error_code() == alpacacore::AlpacaError::NotImplemented);
        }
        CHECK(threw);
    }

    driver->set_connected(false);
}

// Issue #1477: ICameraV4 PercentCompleted raises InvalidOperation outside Exposing.
TEST_CASE("GPhoto camera fake - PercentCompleted only while Exposing", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    SECTION("idle before the first exposure") { alpacacore::test::require_percent_completed_unavailable(*driver); }
    SECTION("idle after a completed exposure") {
        driver->start_exposure(0.01, true);
        wait_for_exposure_to_finish(*driver);
        REQUIRE(driver->get_image_ready());
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("idle after a failed exposure") {
        fake.throw_from.insert("drain_events");
        driver->start_exposure(0.25, true);  // > 1/50 s native ceiling => bulb path
        wait_for_exposure_to_finish(*driver);
        require_exposure_failure_reported(*driver, "injected failure in drain_events");
        alpacacore::test::require_percent_completed_unavailable(*driver);
    }
    SECTION("while exposing") {
        driver->start_exposure(5.0, true);
        alpacacore::test::require_percent_completed_available(*driver);
        driver->stop_exposure();
        CHECK_FALSE(hold.past_cap);
    }
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - connect with no camera at the index names no library",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;  // no cameras attached
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    bool threw = false;
    try {
        driver->set_connected(true);
    } catch (const AlpacaException& e) {
        threw = true;
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        const std::string msg = e.what();
        std::string lowered = msg;
        std::transform(lowered.begin(), lowered.end(), lowered.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        CHECK(lowered.find("gphoto") == std::string::npos);
        CHECK(msg.find("plugged in") != std::string::npos);
    }
    CHECK(threw);
    CHECK(driver->get_connected() == false);
}

TEST_CASE("GPhoto camera fake - connect-path throw closes the handle and leaves disconnected",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    fake.throw_from.insert("get_choices");
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_connected() == false);
    // The connect-path open must be balanced by a close on the failure path.
    CHECK(fake.open_count == fake.close_count);

    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
}

TEST_CASE("GPhoto camera fake - shutter widget fallback to shutterspeed when shutterspeed2 absent",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices.erase("shutterspeed2");
    cam.choice_value.erase("shutterspeed2");
    // 1/2000 deliberately differs from min_native_shutter_seconds_'s 0.001
    // default: asserting on a value the default already satisfies would pass
    // even with the whole fallback loop removed. See the negative control below.
    cam.choices["shutterspeed"] = {"1/2000", "1", "bulb"};
    cam.choice_value["shutterspeed"] = "1/2000";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    // Only reachable if the probe fell through shutterspeed2 to shutterspeed
    // AND read its choices: the default would leave this at 0.001.
    CHECK(driver->get_exposure_min() < 0.0009);
    CHECK(driver->get_exposure_min() > 0.0001);
    // "bulb" among the fallback widget's choices must still be recognised.
    CHECK(driver->get_exposure_max() == 3600.0);
    driver->set_connected(false);
}

// Negative control for the case above: with no shutter widget under any of the
// three probed names, the driver keeps its defaults. This is what makes the
// 0.0005 assertion above meaningful rather than vacuous -- if the fallback loop
// stopped working, that test would land on exactly these values.
TEST_CASE("GPhoto camera fake - no shutter widget at all leaves the shutter defaults untouched",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    for (const char* name : {"shutterspeed2", "shutterspeed", "eos-shutterspeed"}) {
        cam.choices.erase(name);
        cam.choice_value.erase(name);
    }
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    CHECK(driver->get_exposure_min() == 0.001);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - ISO get/set round-trip via the iso widget", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    // Fake camera starts at iso choice_value "200", index 1 in {100,200,400,800}.
    CHECK(driver->get_gain() == 1);

    driver->set_gain(3);
    CHECK(driver->get_gain() == 3);
    CHECK(fake.cameras[0].choice_value.at("iso") == "800");

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - short native exposure decodes into image_ready with fake frame dims",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    CHECK(driver->get_image_ready() == false);

    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(driver->get_camera_x_size() == decoder.canned_frame.width);
    CHECK(driver->get_camera_y_size() == decoder.canned_frame.height);
    CHECK(driver->get_bayer_offset_x() == decoder.canned_frame.bayer_offset_x);
    CHECK(driver->get_bayer_offset_y() == decoder.canned_frame.bayer_offset_y);

    auto image = driver->get_image_array();
    CHECK(image.width == decoder.canned_frame.width);
    CHECK(image.height == decoder.canned_frame.height);

    driver->set_connected(false);
}

// ICameraV4: LastExposure* raise InvalidOperation until an image has been successfully acquired (issue #1477).
TEST_CASE("GPhoto camera fake - LastExposure values follow successful images only", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);

    SECTION("before any exposure") { alpacacore::test::require_last_exposure_unset(*driver); }
    SECTION("a failed first exposure publishes nothing") {
        fake.throw_from.insert("capture_and_download");
        driver->start_exposure(0.01, true);
        wait_for_exposure_to_finish(*driver);
        require_exposure_failure_reported(*driver, "injected failure in capture_and_download");
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    SECTION("a failed first decode publishes nothing") {
        decoder.should_throw = true;
        driver->start_exposure(0.01, true);
        await_exposure_worker(*driver);
        require_exposure_failure_reported(*driver, "injected decode failure");
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    SECTION("a later failure keeps the earlier success") {
        driver->start_exposure(0.01, true);
        wait_for_exposure_to_finish(*driver);
        REQUIRE(driver->get_image_ready());
        const auto start = driver->get_last_exposure_start_time();
        const double duration = driver->get_last_exposure_duration();
        fake.throw_from.insert("capture_and_download");
        driver->start_exposure(0.2, true);
        wait_for_exposure_to_finish(*driver);
        require_exposure_failure_reported(*driver, "injected failure in capture_and_download");
        CHECK(driver->get_last_exposure_duration() == duration);
        CHECK(driver->get_last_exposure_start_time() == start);
    }
    driver->set_connected(false);
}

// ICameraV4: LastExposureDuration is the actual duration. A native exposure runs at the shutter speed the driver
// wrote (the nearest choice), not at the requested duration (issue #1477).
TEST_CASE("GPhoto camera fake - LastExposureDuration is the shutter speed actually set",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    const std::pair<double, std::pair<const char*, double>> cases[] = {
        {0.0, {"1/4000", 0.00025}}, {0.1, {"1/200", 0.005}}, {0.6, {"1", 1.0}}};
    for (const auto& [requested, expected] : cases) {
        INFO("requested " << requested);
        driver->start_exposure(requested, true);
        await_exposure_worker(*driver);
        REQUIRE(driver->get_image_ready());
        CHECK(fake.cameras[0].choice_value.at("shutterspeed2") == expected.first);
        CHECK(driver->get_last_exposure_duration() == Catch::Approx(expected.second));
    }
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - native metadata starts after shutter setup and commits after decode",
          "[gphoto][camera][unit][fakesdk][metadata]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    std::chrono::system_clock::time_point setup_finished, triggered;
    double setup_progress = -1.0, triggered_progress = -1.0;
    fake.before_call = [&](const std::string& name) {
        if (name == "set_choice_value" && fake.current_widget == "shutterspeed2") {
            clock.advance(std::chrono::seconds(2));
            setup_progress = driver->get_percent_completed();
            setup_finished = std::chrono::system_clock::now();
        }
        if (name == "capture_and_download") {
            triggered = std::chrono::system_clock::now();
            clock.advance(std::chrono::milliseconds(50));
            triggered_progress = driver->get_percent_completed();
        }
    };
    bool unset_during_decode = false;
    bool duration_unset_during_decode = false;
    decoder.on_decode = [&] {
        try {
            (void)driver->get_last_exposure_start_time();
        } catch (const AlpacaException& e) {
            unset_during_decode = e.error_code() == alpacacore::AlpacaError::InvalidOperation;
        }
        try {
            (void)driver->get_last_exposure_duration();
        } catch (const AlpacaException& e) {
            duration_unset_during_decode = e.error_code() == alpacacore::AlpacaError::InvalidOperation;
        }
    };
    driver->start_exposure(0.1, true);
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(unset_during_decode);
    CHECK(duration_unset_during_decode);
    const auto start_a = driver->get_last_exposure_start_time();
    const auto duration_a = driver->get_last_exposure_duration();
    CHECK(start_a >= setup_finished);
    CHECK(start_a <= triggered);
    CHECK(duration_a == Catch::Approx(0.005));
    CHECK(setup_progress == 0.0);
    CHECK(triggered_progress == Catch::Approx(50.0));  // Requested 0.1 s, not the selected 0.005 s.

    bool prior_during_decode = false;
    bool invalid_refused = false;
    decoder.on_decode = [&] {
        prior_during_decode = driver->get_last_exposure_duration() == duration_a &&
                              driver->get_last_exposure_start_time() == start_a && !driver->get_image_ready();
        try {
            driver->start_exposure(3601.0, true);
        } catch (const AlpacaException& e) {
            invalid_refused = e.error_code() == alpacacore::AlpacaError::InvalidValue;
        }
    };
    decoder.should_throw = true;
    driver->start_exposure(0.6, true);
    await_exposure_worker(*driver);
    CHECK(prior_during_decode);
    CHECK(invalid_refused);
    require_exposure_failure_reported(*driver, "injected decode failure");
    CHECK(driver->get_last_exposure_duration() == duration_a);
    CHECK(driver->get_last_exposure_start_time() == start_a);

    driver->set_connected(true);  // Not a new session.
    CHECK(driver->get_last_exposure_start_time() == start_a);
    decoder.should_throw = false;
    driver->start_exposure(0.6, true);
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == 1.0);
    CHECK(driver->get_last_exposure_start_time() >= setup_finished);
    CHECK(driver->get_last_exposure_start_time() <= triggered);
    const auto start_b = driver->get_last_exposure_start_time();
    for (const double invalid :
         {-1.0, 3601.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        require_alpaca_error([&] { driver->start_exposure(invalid, true); }, alpacacore::AlpacaError::InvalidValue);
        CHECK(driver->get_image_ready());
        CHECK(driver->get_last_exposure_duration() == 1.0);
        CHECK(driver->get_last_exposure_start_time() == start_b);
    }
    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_last_exposure_duration(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_last_exposure_start_time(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    alpacacore::test::require_last_exposure_unset(*driver);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - late decoded frames retain a deadline failure without CameraState polling",
          "[gphoto][camera][unit][fakesdk][metadata][taskclock]") {
    const bool prior_image = GENERATE(false, true);
    const bool poll_watchdog = GENERATE(false, true);
    CAPTURE(prior_image, poll_watchdog);
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<bool> in_decode{false}, release{false}, decode_timed_out{false};
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    std::chrono::system_clock::time_point prior_start;
    if (prior_image) {
        driver->start_exposure(0.6, true);
        await_exposure_worker(*driver);
        REQUIRE(driver->get_image_ready());
        prior_start = driver->get_last_exposure_start_time();
    }

    decoder.on_decode = [&] {
        in_decode.store(true);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!release.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
        if (!release.load()) decode_timed_out.store(true);
    };
    driver->start_exposure(0.01, true);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!in_decode.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    const bool saw_decode = in_decode.load();
    clock.advance(std::chrono::seconds(61));  // Native deadline is request + 60 seconds.
    bool watchdog_idle = false;
    if (poll_watchdog) watchdog_idle = driver->get_camera_state() == alpacacore::CameraState::Idle;
    release.store(true);

    // Deliberately do not read CameraState: publication itself must reject an expired frame.
    bool completed = false;
    while (!completed && std::chrono::steady_clock::now() < deadline) {
        try {
            completed = driver->get_image_ready();
        } catch (const AlpacaException&) {
            completed = true;
        }
        std::this_thread::yield();
    }
    REQUIRE(saw_decode);
    REQUIRE(completed);
    if (poll_watchdog) CHECK(watchdog_idle);
    const std::function<void()> calls[] = {[&] { (void)driver->get_image_ready(); },
                                           [&] { (void)driver->get_image_array(); }};
    for (const auto& call : calls) {
        std::string message;
        CHECK(alpacacore::test::error_code_of(call, &message) == alpacacore::AlpacaError::DriverException);
        CHECK(message.find("did not complete before its deadline") != std::string::npos);
    }
    if (prior_image) {
        CHECK(driver->get_last_exposure_duration() == 1.0);
        CHECK(driver->get_last_exposure_start_time() == prior_start);
    } else {
        alpacacore::test::require_last_exposure_unset(*driver);
    }

    // The expired body may still be returning from its decode. The disconnect below joins it on every exit.
    start_once_body_returns(*driver, 0.1);
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK_FALSE(decode_timed_out.load());
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.005));
    driver->set_connected(false);
}

// A host-timed bulb hold can overrun its request; file wait and decode must not inflate it further.
TEST_CASE("GPhoto camera fake - LastExposureDuration of a bulb exposure is the held duration",
          "[gphoto][camera][unit][fakesdk]") {
    const int mechanism = GENERATE(0, 1, 2);  // Nikon toggle, Canon M, Canon B-only.
    CAPTURE(mechanism);
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    auto camera = mechanism == 0 ? make_bulb_camera() : make_canon_camera();
    if (mechanism == 2) camera.choices["shutterspeed2"] = {"bulb"};
    fake.cameras.push_back(camera);
    fake.skip_sleeps = true;
    // The hold runs on the driver's TaskClock: each drained slice advances virtual time, no real wait.
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
        if (name == "poll_bulb_file_and_download") clock.advance(std::chrono::seconds(7));
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    decoder.on_decode = [&] { clock.advance(std::chrono::seconds(3)); };

    driver->start_exposure(0.05, true);  // > 1/50 s native ceiling => bulb path
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.1));
    if (mechanism == 0) {
        CHECK(fake.bulb_toggle_history == std::vector<bool>{true, false});
    } else {
        CHECK(fake.remote_release_history == std::vector<std::string>{"Press Full", "Release Full"});
    }
    driver->set_connected(false);
}

// An abort while the frame decodes discards the image, so LastExposure* stay unset.
TEST_CASE("GPhoto camera fake - an abort during the decode publishes no LastExposure values",
          "[gphoto][camera][unit][fakesdk]") {
    const bool prior_image = GENERATE(false, true);
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<bool> in_decode{false};
    std::atomic<bool> release{false};
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    std::chrono::system_clock::time_point prior_start;
    if (prior_image) {
        driver->start_exposure(0.6, true);
        await_exposure_worker(*driver);
        REQUIRE(driver->get_image_ready());
        prior_start = driver->get_last_exposure_start_time();
    }
    // Armed after connect: the connect-time priming capture decodes too.
    decoder.on_decode = [&] {
        in_decode.store(true);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!release.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    };

    driver->start_exposure(0.01, true);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!in_decode.load() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    const bool saw_decode = in_decode.load();
    std::thread aborter([&] { driver->abort_exposure(); });
    // abort_exposure clears the active flag before it joins the worker; release the decode once it has.
    while (driver->get_camera_state() == alpacacore::CameraState::Exposing &&
           std::chrono::steady_clock::now() < deadline)
        std::this_thread::yield();
    release.store(true);
    aborter.join();

    REQUIRE(saw_decode);
    CHECK_FALSE(driver->get_image_ready());
    if (prior_image) {
        CHECK(driver->get_last_exposure_duration() == 1.0);
        CHECK(driver->get_last_exposure_start_time() == prior_start);
    } else {
        alpacacore::test::require_last_exposure_unset(*driver);
    }
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb capture drives toggle true then false then downloads",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    // Longer than the longest native shutter choice (1/50s, from
    // make_bulb_camera()'s shutterspeed2 choices) so the driver must fall
    // back to the bulb toggle sequence, while staying fast to run.
    driver->start_exposure(0.05, true);
    wait_for_exposure_to_finish(*driver);

    REQUIRE(fake.bulb_toggle_history.size() >= 2);
    CHECK(fake.bulb_toggle_history.front() == true);
    CHECK(fake.bulb_toggle_history.back() == false);
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - stop_exposure mid-bulb closes the shutter early", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    // Well past the bulb camera's 1/50s native ceiling, so the driver enters
    // the bulb toggle sequence; stop_exposure() ends it well before the
    // full requested duration elapses.
    driver->start_exposure(5.0, true);
    await_flag(hold.holding);
    // The toggle history alone cannot tell an early abort from the full 5 s bulb run: pin the "early" half by the
    // clock. The 2 s bound leaves headroom for a loaded runner while staying far from 5 s (review of #546).
    const auto stop_started = std::chrono::steady_clock::now();
    driver->stop_exposure();
    const auto stop_took = std::chrono::steady_clock::now() - stop_started;
    CHECK(stop_took < std::chrono::seconds(2));

    await_exposure_worker(*driver);  // the body closes the shutter after the stop returned, and keeps the frame
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
    CHECK_FALSE(hold.past_cap);
    REQUIRE(fake.bulb_toggle_history.size() >= 2);
    CHECK(fake.bulb_toggle_history.front() == true);
    CHECK(fake.bulb_toggle_history.back() == false);
}

TEST_CASE("GPhoto camera fake - bulb hold pumps camera events for the whole exposure instead of sleeping",
          "[gphoto][camera][unit][fakesdk]") {
    // Issue #569: a Nikon D3300 wedged its PTP stack when the shutter-close
    // toggle arrived after a hold spent in a plain sleep, while the gphoto2
    // CLI's --wait-event hold (polling events throughout) closed cleanly
    // every time. Pin that the hold is spent in drain_events() and that the
    // slices add up to the requested duration, so a future "simplification"
    // back to sleep_for shows up here rather than on the bench.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    constexpr double kDuration = 0.25;  // > 1/50 s native ceiling => bulb path
    driver->start_exposure(kDuration, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    // A regression back to sleep_for pumps zero slices, so one slice is the
    // discriminating bound. Each slice's budget is min(remaining, 100 ms),
    // so an oversleep on a loaded sanitizer runner shrinks the sum rather
    // than growing it; a tighter floor here was a flake, not a check.
    CHECK(fake.drain_events_calls >= 1);
    CHECK(fake.drained_budget >= std::chrono::milliseconds(100));
    CHECK(fake.drained_budget <= std::chrono::milliseconds(400));
    REQUIRE(fake.bulb_toggle_history.size() == 2);
    CHECK(fake.bulb_toggle_history.front() == true);
    CHECK(fake.bulb_toggle_history.back() == false);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb close is sent even when the hold loop throws", "[gphoto][camera][unit][fakesdk]") {
    // The hold between bulb=1 and bulb=0 now calls into the SDK (drain_events)
    // rather than sleeping, so it can throw. A throw that skips the close
    // leaves the shutter open, the exact wedge issue #569 is about, so the
    // close is guarded: it must still be sent, and the exposure then fails
    // normally (state back to Idle, ImageReady and ImageArray name the failure).
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    fake.throw_from.insert("drain_events");
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    driver->start_exposure(0.25, true);  // > 1/50 s native ceiling => bulb path
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "injected failure in drain_events");
    REQUIRE(fake.bulb_toggle_history.size() == 2);
    CHECK(fake.bulb_toggle_history.front() == true);
    CHECK(fake.bulb_toggle_history.back() == false);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb frame poll keeps polling until the camera delivers the file",
          "[gphoto][camera][unit][fakesdk]") {
    // Issue #569: the file-added event can lag the shutter close by up to a
    // second exposure-length (long-exposure noise reduction), so a fixed
    // 15 s wait lost long frames. The driver must poll in bounded slices
    // (so stop/abort stay responsive) and keep going past a few empty ones.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    fake.bulb_file_polls_before_ready = 3;
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    driver->start_exposure(0.05, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(fake.bulb_file_polls == 4);  // three "not yet" answers, then the frame
    REQUIRE(!fake.bulb_file_poll_timeouts.empty());
    for (const auto& timeout : fake.bulb_file_poll_timeouts) {
        CHECK(timeout > std::chrono::milliseconds(0));
        CHECK(timeout <= std::chrono::seconds(1));
    }

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - decoder failure leaves camera idle and ImageReady reports the failure",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    decoder.should_throw = true;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "injected decode failure");

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Canon bulb presses then releases eosremoterelease by name",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_canon_camera();
    // Reordered so an index-based pick would choose the wrong entries.
    cam.choices["eosremoterelease"] = {"Release Full", "Press Full", "None"};
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    CHECK(driver->get_exposure_max() == 3600.0);

    driver->start_exposure(0.05, true);  // > 1/50 s native ceiling
    wait_for_exposure_to_finish(*driver);

    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full");
    CHECK(fake.remote_release_history.back() == "Release Full");
    CHECK(fake.cameras[0].choice_value["shutterspeed2"] == "bulb");
    CHECK(fake.bulb_toggle_history.empty());
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

// libgphoto2 2.5.34 renamed the choices (NEWS: "canon eos: remoterelease config values changed").
// "Press Full MF" / "Release" send the same PTP calls as 2.5.31's "Press Full" / "Release Full"
// (remotereleaseon(3, 1) / remotereleaseoff(3)); 2.5.34's "Release Full" is remotereleaseoff(2),
// which leaves the half press held, so it must not be the close.
TEST_CASE("GPhoto camera fake - Canon bulb uses the libgphoto2 2.5.34 eosremoterelease names",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_canon_camera();
    cam.choices["eosremoterelease"] = {"None",          "Press Half AF", "Press Full AF", "Press Half MF",
                                       "Press Full MF", "Release Half",  "Release Full",  "Release"};
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    CHECK(driver->get_exposure_max() == 3600.0);

    driver->start_exposure(0.05, true);  // > 1/50 s native ceiling
    wait_for_exposure_to_finish(*driver);

    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full MF");
    CHECK(fake.remote_release_history.back() == "Release");
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Canon bulb stop_exposure releases early", "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_canon_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(5.0, true);
    await_flag(hold.holding);
    const auto stop_started = std::chrono::steady_clock::now();
    driver->stop_exposure();
    CHECK(std::chrono::steady_clock::now() - stop_started < std::chrono::seconds(2));

    await_exposure_worker(*driver);  // the body releases after the stop returned, and keeps the frame
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
    CHECK_FALSE(hold.past_cap);
    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full");
    CHECK(fake.remote_release_history.back() == "Release Full");
}

TEST_CASE("GPhoto camera fake - Canon release is sent even when the hold loop throws",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    fake.cameras.push_back(make_canon_camera());
    fake.throw_from.insert("drain_events");
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(0.25, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "injected failure in drain_events");
    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full");
    CHECK(fake.remote_release_history.back() == "Release Full");

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - ExposureMax stays native unless both eosremoterelease choices exist",
          "[gphoto][camera][unit][fakesdk][canon]") {
    for (const char* missing : {"Press Full", "Release Full"}) {
        reset_gphoto_sensor_cache();
        FakeGPhotoSDK fake;
        auto cam = make_canon_camera();
        auto& list = cam.choices["eosremoterelease"];
        list.erase(std::remove(list.begin(), list.end(), std::string(missing)), list.end());
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;

        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
        driver->set_connected(true);
        CHECK(driver->get_exposure_max() == 1.0 / 50.0);
        driver->set_connected(false);
    }
    // The 2.5.34 pair is matched as a pair too: its "Release Full" alone does not close the press.
    for (const char* missing : {"Press Full MF", "Release"}) {
        reset_gphoto_sensor_cache();
        FakeGPhotoSDK fake;
        auto cam = make_canon_camera();
        cam.choices["eosremoterelease"] = {"None", "Press Full AF", "Press Full MF", "Release Full", "Release"};
        auto& list = cam.choices["eosremoterelease"];
        list.erase(std::remove(list.begin(), list.end(), std::string(missing)), list.end());
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;

        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
        driver->set_connected(true);
        CHECK(driver->get_exposure_max() == 1.0 / 50.0);
        driver->set_connected(false);
    }
}

TEST_CASE("GPhoto camera fake - Canon B mode (only bulb in the shutter list) uses bulb for every duration",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    CHECK(driver->get_exposure_max() == 3600.0);

    driver->start_exposure(0.01, true);  // shorter than any "native" speed would be
    wait_for_exposure_to_finish(*driver);

    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full");
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Canon B mode does not write the shutter widget",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    fake.refuse_choice_writes = {"shutterspeed2"};
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    driver->start_exposure(5.0, true);
    wait_for_exposure_to_finish(*driver);

    REQUIRE(fake.remote_release_history.size() == 2);
    CHECK(fake.remote_release_history.front() == "Press Full");
    CHECK(fake.remote_release_history.back() == "Release Full");
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb widget camera ignores eosremoterelease", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_bulb_camera();
    cam.choices["eosremoterelease"] = {"Press Full", "Release Full"};
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(0.05, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(fake.remote_release_history.empty());
    REQUIRE(fake.bulb_toggle_history.size() == 2);
    CHECK(fake.bulb_toggle_history.front() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Canon bulb entry wins over other unparseable shutter entries",
          "[gphoto][camera][unit][fakesdk][canon]") {
    const std::vector<std::vector<std::string>> lists = {{"bulb", "1/50", "auto"}, {"auto", "1/50", "bulb"}};
    for (const auto& list : lists) {
        reset_gphoto_sensor_cache();
        alpacacore::test::FakeTaskClock clock;
        FakeGPhotoSDK fake;
        run_bulb_on_fake_clock(fake, clock);
        auto cam = make_canon_camera();
        cam.choices["shutterspeed2"] = list;
        cam.choice_value["shutterspeed2"] = "1/50";
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;

        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        driver->set_connected(true);
        CHECK(driver->get_exposure_max() == 3600.0);

        driver->start_exposure(0.05, true);
        wait_for_exposure_to_finish(*driver);

        CHECK(fake.cameras[0].choice_value["shutterspeed2"] == "bulb");
        CHECK(fake.remote_release_history.size() == 2);

        driver->set_connected(false);
    }
}

TEST_CASE("GPhoto camera fake - bulb widget camera keeps the first of several unparseable shutter entries",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_bulb_camera();
    cam.choices["shutterspeed2"] = {"1/200", "1/50", "auto", "Unknown value"};
    cam.choice_value["shutterspeed2"] = "1/200";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(0.5, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(fake.cameras[0].choice_value["shutterspeed2"] == "auto");
    CHECK(fake.bulb_toggle_history.size() == 2);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Canon shutter list with only auto does not enable bulb",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"auto"};
    cam.choice_value["shutterspeed2"] = "auto";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    require_no_exposure_control(*driver);
    CHECK(fake.remote_release_history.empty());

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - camera gone from the USB bus mid-exposure reports a disconnect",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};  // B mode, as on the rig: the press is the first call
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    std::atomic<bool> armed{true};
    fake.before_call = [&](const std::string& name) {
        if (armed.load() && name == "set_choice_value") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Failed to set eosremoterelease = Press Full",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    // The body left the bus: the client must see Connected false and reconnect.
    CHECK(driver->get_connected() == false);
    require_alpaca_error([&] { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(false);  // joins the worker
    CHECK(fake.close_count == fake.open_count);

    // Reconnect enumerates again and the next exposure works.
    armed.store(false);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

TEST_CASE("GPhoto camera fake - failed capture reports the SDK error through ImageReady and stays idle",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    fake.throw_from.insert("capture_and_download");
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_connected() == true);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "injected failure in capture_and_download");

    // The next StartExposure starts and clears the failure.
    fake.throw_from.clear();
    REQUIRE_NOTHROW(driver->start_exposure(0.01, true));
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - failed bulb press reports the SDK error through ImageReady and stays idle",
          "[gphoto][camera][unit][fakesdk][canon]") {
    // Issue #1204: a Canon in B mode whose eosremoterelease press fails. The failure was in the log only and
    // ImageReady stayed false; it must reach the client without leaving the camera in a sticky Error state.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.skip_sleeps = true;
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};  // B mode: the press is the first call of the exposure
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    std::atomic<bool> armed{true};
    fake.before_call = [&](const std::string& name) {
        if (armed.load() && name == "set_choice_value") {
            throw AlpacaException("Failed to set eosremoterelease = Press Full: Unspecified error",
                                  alpacacore::AlpacaError::DriverException);
        }
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
    };
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_connected() == true);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "Failed to set eosremoterelease = Press Full: Unspecified error");

    armed.store(false);
    REQUIRE_NOTHROW(driver->start_exposure(0.01, true));
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
}

// Decision 0020 rule 3 (#1982): a failed exposure is kept until the next StartExposure or a reconnect. An idle
// AbortExposure or StopExposure has nothing to stop, so it keeps it (it used to clear it, issue #979).
TEST_CASE(
    "GPhoto camera fake - a failed exposure is kept until the next StartExposure and an idle abort or stop keeps it",
    "[gphoto][camera][unit][fakesdk][capture-session]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    fake.throw_from.insert("capture_and_download");
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    require_exposure_failure_reported(*driver, "injected failure in capture_and_download");
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    driver->abort_exposure();
    require_exposure_failure_reported(*driver, "injected failure in capture_and_download");
    driver->stop_exposure();
    require_exposure_failure_reported(*driver, "injected failure in capture_and_download");
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    fake.throw_from.clear();
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready());

    driver->set_connected(false);
}

// Decision 0020 rule 6 (#1982): with nothing exposing, AbortExposure and StopExposure stop nothing, so a Ready frame
// and LastExposure* stay until the next StartExposure.
TEST_CASE("GPhoto camera fake - an idle AbortExposure and StopExposure keep a finished frame and LastExposure",
          "[gphoto][camera][unit][fakesdk][capture-session]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    driver->start_exposure(0.6, true);  // the "1" shutter choice
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    const auto start = driver->get_last_exposure_start_time();

    const std::function<void()> stops[] = {[&] { driver->abort_exposure(); }, [&] { driver->stop_exposure(); }};
    for (const auto& stop : stops) {
        stop();
        CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
        CHECK(driver->get_image_ready());
        CHECK(driver->get_image_array().width == decoder.canned_frame.width);
        CHECK(driver->get_last_exposure_duration() == 1.0);
        CHECK(driver->get_last_exposure_start_time() == start);
    }
    driver->set_connected(false);
}

// Decision 0020 rule 2 (#1982 rule 10): a StartExposure while one exposes is InvalidOperation; it no longer stops
// the running exposure and starts over. The first hold runs on until the abort, with one press and one release.
TEST_CASE("GPhoto camera fake - StartExposure during an exposure is refused and the first exposure runs on",
          "[gphoto][camera][unit][fakesdk][capture-session][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_canon_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    driver->start_exposure(5.0, true);
    await_flag(hold.holding);
    require_alpaca_error([&] { driver->start_exposure(5.0, true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);

    driver->abort_exposure();
    await_aborted_body(*driver);
    CHECK_FALSE(hold.past_cap);
    CHECK(fake.remote_release_history == std::vector<std::string>{"Press Full", "Release Full"});
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());

    driver->set_connected(false);
}

// Rule 8 of #1982: ISO is a camera setting, refused while an exposure runs. A body the watchdog failed is still inside
// libgphoto2 (one caller per handle), so a SetGain then waits for it (decision 0020 rule 5, #3331) and writes once the
// body has returned, never beside it.
TEST_CASE("GPhoto camera fake - SetGain is refused while exposing and waits for a body the watchdog left in the SDK",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<bool> armed{false};  // the connect's priming capture is not held
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    fake.before_call = [&](const std::string& name) {
        if (name != "capture_and_download" || !armed.load()) return;
        entered.store(true);
        for (int i = 0; i < 5000 && !release.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    armed.store(true);
    driver->start_exposure(1.0, true);  // a native shutter choice
    await_flag(entered);
    require_alpaca_error([&] { driver->set_gain(1); }, alpacacore::AlpacaError::InvalidOperation);

    clock.advance(std::chrono::seconds(62));  // past 1 s + 60 s: the watchdog fails it, the body stays in the SDK
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    auto gain =
        std::async(std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { driver->set_gain(2); }); });
    const bool waited = gain.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
    const std::string iso_beside_body = fake.cameras[0].choice_value.at("iso");
    armed.store(false);
    release.store(true);
    CHECK(waited);
    CHECK(iso_beside_body == "200");
    CHECK(gain.get() == 0);
    CHECK(driver->get_gain() == 2);
    CHECK(fake.cameras[0].choice_value.at("iso") == "400");

    start_once_body_returns(*driver, 0.01);
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    driver->set_gain(3);
    CHECK(fake.cameras[0].choice_value.at("iso") == "800");

    driver->set_connected(false);
}

// libgphoto2 serves one caller per handle, and StartExposure reads the mirror lock-up state from the camera. A body
// the watchdog failed is still inside gp_camera_capture (no cancel), so the start waits for it (decision 0020 rule 2,
// #3331) and reads nothing beside it, then runs once the body has returned.
TEST_CASE(
    "GPhoto camera fake - StartExposure beside a body the watchdog left in the SDK waits and reads nothing beside it",
    "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<bool> armed{false};  // the connect's priming capture is not held
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    fake.before_call = [&](const std::string& name) {
        if (name != "capture_and_download" || !armed.load()) return;
        entered.store(true);
        for (int i = 0; i < 5000 && !release.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    armed.store(true);
    driver->start_exposure(1.0, true);  // a native shutter choice
    await_flag(entered);
    clock.advance(std::chrono::seconds(62));  // past 1 s + 60 s: the watchdog fails it, the body stays in the SDK
    REQUIRE(driver->get_camera_state() == alpacacore::CameraState::Idle);
    const auto reads = std::count(fake.call_log.begin(), fake.call_log.end(), "has_widget");

    auto second = std::async(std::launch::async, [&] {
        return alpacacore::test::error_code_of([&] { driver->start_exposure(0.01, true); });
    });
    const bool waited = second.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
    const auto reads_beside_body = std::count(fake.call_log.begin(), fake.call_log.end(), "has_widget");
    armed.store(false);
    release.store(true);
    CHECK(waited);
    CHECK(reads_beside_body == reads);
    CHECK(second.get() == 0);

    await_exposure_worker(*driver);
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - camera gone while an abort closes the shutter keeps the camera connected",
          "[gphoto][camera][unit][fakesdk][canon]") {
    // A stop in progress is not a failure: a device-gone error raised after AbortExposure (here by the
    // release that closes the shutter) must not close the handle or report a disconnect.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};  // B mode: press, hold, release
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    std::atomic<int> choice_writes{0};
    fake.before_call = [&](const std::string& name) {
        hold.on_call(name, clock);
        if (name == "set_choice_value" && ++choice_writes == 2) {  // 1: press, 2: release
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Failed to set eosremoterelease = Release Full",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    driver->start_exposure(10.0, true);  // only the abort ends the hold
    await_flag(hold.holding);
    const int closes = fake.close_count;

    driver->abort_exposure();
    await_aborted_body(*driver);

    CHECK_FALSE(hold.past_cap);
    CHECK(choice_writes.load() == 2);
    CHECK(driver->get_connected() == true);
    CHECK(fake.close_count == closes);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == false);

    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

// CI run 48664545411 (#3524): CaptureSession::cancel() takes the exposure from the body under the session mutex and
// only then marks the slot cancelled. A bulb hold that ends in that gap sends the release, and a release that finds
// the camera gone must still read as a stop, not as a failure that drops the link. The seams hold cancel() in the gap
// until the body's thread has ended, so the body always runs its catch there.
TEST_CASE("GPhoto camera fake - a release that finds the camera gone inside the abort's cancel gap keeps it connected",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};  // B mode: press, hold, release
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    alpacacore::test::Latch body_ended;  // outlives the driver, whose body thread releases it
    std::atomic<bool> ended_in_gap{false};
    std::atomic<int> lost_lines{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("Camera lost") != std::string_view::npos) ++lost_lines;
                                       });

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);
    auto& seams = alpacacore::vendor::gphoto::seams_for_testing(*driver);
    seams.cancel_gap.set([&] {
        body_ended.block();
        std::lock_guard<std::mutex> lock(body_ended.mutex);
        ended_in_gap.store(body_ended.open);
    });
    seams.exposure_spawn.set([&](std::function<void()> run) {
        return std::thread([run = std::move(run), &body_ended] {
            run();
            body_ended.release();
        });
    });

    std::atomic<int> choice_writes{0};
    fake.before_call = [&](const std::string& name) {
        hold.on_call(name, clock);
        if (name == "set_choice_value" && ++choice_writes == 2) {  // 1: press, 2: release
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Failed to set eosremoterelease = Release Full",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    driver->start_exposure(10.0, true);  // only the abort ends the hold
    await_flag(hold.holding);
    const int closes = fake.close_count;

    driver->abort_exposure();  // returns once the body has ended inside the gap
    CHECK(ended_in_gap.load());
    CHECK(alpacacore::test::error_code_of([&] { await_aborted_body(*driver); }) == 0);

    CHECK_FALSE(hold.past_cap);
    CHECK(choice_writes.load() == 2);
    CHECK(driver->get_connected() == true);
    CHECK(fake.close_count == closes);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(lost_lines.load() == 0);
    CHECK_FALSE(alpacacore::vendor::gphoto::consume_link_lost_at_for_testing(*driver).has_value());

    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

// The TaskClock cases below pin each driver wait to the injected clock. Virtual time starts at the epoch while
// the real steady_clock reads machine uptime, so a deadline SET from the real clock never trips against fake
// time, and a CHECK against the real clock trips at once against a fake-time deadline: each case asserts the
// state just before the deadline and just after it, so either mutation turns it red.

TEST_CASE("GPhoto camera fake - exposure watchdog deadline reads the TaskClock",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    // Hold the capture so the exposure stays active; released before the driver goes away.
    std::atomic<bool> armed{false};  // connect makes its own priming capture; hold only the exposure's
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    fake.before_call = [&](const std::string& name) {
        if (name != "capture_and_download" || !armed.load()) return;
        entered.store(true);
        for (int i = 0; i < 5000 && !release.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    };

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    armed.store(true);
    driver->start_exposure(1.0, true);  // a native shutter choice, so no bulb loop
    for (int i = 0; i < 2000 && !entered.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(entered.load());

    // The deadline is the exposure plus a 60 s margin on the clock.
    clock.advance(std::chrono::seconds(60));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Exposing);
    clock.advance(std::chrono::seconds(2));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    release.store(true);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb hold deadline reads the TaskClock", "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;  // a loop that never sees the deadline ends through the cap, never spins
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;

    // Runs on the exposure worker. Every hold slice is 100 ms of virtual time; record whether the shutter was
    // still open (one toggle so far) at each slice.
    int slices = 0;
    bool closed_during_hold = false;
    fake.before_call = [&](const std::string& name) {
        if (name != "drain_events") return;
        if (++slices > kCap) {
            throw AlpacaException("hold loop ran past the cap", alpacacore::AlpacaError::DriverException);
        }
        if (fake.bulb_toggle_history.size() != 1) closed_during_hold = true;
        clock.advance(std::chrono::milliseconds(100));
    };

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);  // > 1/50 s native ceiling => bulb path
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(slices == 10);  // 1 s of hold in 100 ms slices
    CHECK(fake.drained_budget == std::chrono::milliseconds(1000));
    CHECK(closed_during_hold == false);
    REQUIRE(fake.bulb_toggle_history.size() == 2);
    CHECK(fake.bulb_toggle_history.back() == false);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - bulb file wait deadline reads the TaskClock",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;  // a loop that never sees the deadline ends through the cap, never spins
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    fake.skip_sleeps = true;
    fake.bulb_file_polls_before_ready = 1000;  // the camera never posts the file
    FakeRawDecoder decoder;

    int calls = 0;
    fake.before_call = [&](const std::string& name) {
        if (name != "drain_events" && name != "poll_bulb_file_and_download") return;
        if (++calls > kCap) {
            throw AlpacaException("bulb loops ran past the cap", alpacacore::AlpacaError::DriverException);
        }
        // Hold slices are 100 ms; the file poll slice is 1 s.
        clock.advance(name == "drain_events" ? std::chrono::milliseconds(100) : std::chrono::seconds(1));
    };

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);
    wait_for_exposure_to_finish(*driver);

    // The file wait is the exposure plus 30 s: 31 one-second polls, then the refusal that names the window.
    CHECK(fake.bulb_file_polls == 31);
    require_exposure_failure_reported(*driver, "no file-added event from camera within 31 s");

    driver->set_connected(false);
}

// StopExposure ends the exposure early and keeps its frame; AbortExposure discards it (#4175).
namespace {

// Each hold slice is 100 ms and each file poll 1 s of virtual time; `at` runs on the body's thread in its `slice`-th
// hold slice.
void run_with_action_at_slice(FakeGPhotoSDK& fake, alpacacore::test::FakeTaskClock& clock, int slice,
                              std::function<void()> at) {
    fake.skip_sleeps = true;
    fake.before_call = [&clock, slice, at = std::move(at), count = 0](const std::string& name) mutable {
        if (name == "poll_bulb_file_and_download") clock.advance(std::chrono::seconds(1));
        if (name != "drain_events") return;
        clock.advance(std::chrono::milliseconds(100));
        if (++count == slice) at();
    };
}

}  // namespace

TEST_CASE("GPhoto camera fake - StopExposure during a bulb publishes the frame with the time held",
          "[gphoto][camera][unit][fakesdk][stop]") {
    const bool canon = GENERATE(false, true);
    CAPTURE(canon);
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(canon ? make_canon_camera() : make_bulb_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    run_with_action_at_slice(fake, clock, 20, [&] { driver->stop_exposure(); });

    driver->start_exposure(600.0, true);
    await_exposure_worker(*driver);

    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_image_array().width == decoder.canned_frame.width);
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(2.0));
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);

    // The stop was for that exposure only: the next one runs its full time.
    driver->start_exposure(5.0, true);
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(5.0));
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - the frame wait after a StopExposure follows the time held, not the time asked for",
          "[gphoto][camera][unit][fakesdk][stop]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    const bool mlu = GENERATE(false, true);
    CAPTURE(mlu);
    auto camera = make_canon_camera();
    if (mlu) camera.text_value["mirrorlock"] = "1";
    fake.cameras.push_back(camera);
    fake.bulb_file_polls_before_ready = 1000;  // the camera never posts the file
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    // With mirror lock-up the default 2 s settle takes the first 20 slices.
    run_with_action_at_slice(fake, clock, mlu ? 30 : 10, [&] { driver->stop_exposure(); });

    driver->start_exposure(600.0, true);
    await_exposure_worker(*driver);

    CHECK(fake.bulb_file_polls == 31);  // 1 s held plus 30 s
    require_exposure_failure_reported(*driver, "no file-added event from camera within 31 s");
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - AbortExposure after a StopExposure discards the frame",
          "[gphoto][camera][unit][fakesdk][stop]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    run_with_action_at_slice(fake, clock, 10, [&] {
        driver->stop_exposure();
        driver->abort_exposure();
    });

    driver->start_exposure(600.0, true);
    await_exposure_worker(*driver);
    await_aborted_body(*driver);  // the state is Idle from the abort on; the body still closes the shutter

    CHECK_FALSE(driver->get_image_ready());
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(fake.bulb_toggle_history == std::vector<bool>{true, false});
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - StopExposure during a native capture lets it finish and publishes its frame",
          "[gphoto][camera][unit][fakesdk][stop]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    fake.before_call = [&](const std::string& name) {
        if (name == "capture_and_download") driver->stop_exposure();
    };

    driver->start_exposure(0.6, true);  // the "1" shutter choice
    await_exposure_worker(*driver);

    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == 1.0);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a StopExposure during the MLU settle keeps the settle and publishes the frame",
          "[gphoto][camera][unit][fakesdk][stop][mlu]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    auto camera = make_canon_camera();
    camera.text_value["mirrorlock"] = "1";
    fake.cameras.push_back(camera);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    run_with_action_at_slice(fake, clock, 5, [&] { driver->stop_exposure(); });

    driver->start_exposure(600.0, true);
    await_exposure_worker(*driver);

    CHECK(fake.drained_budget == std::chrono::seconds(2));  // the whole settle, and no hold after it
    CHECK(fake.remote_release_history ==
          std::vector<std::string>{"Press Full", "Release Full", "Press Full", "Release Full"});
    REQUIRE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a StopExposure while StartExposure is starting keeps the frame",
          "[gphoto][camera][unit][fakesdk][stop]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;
    // The stop comes from another thread while the start holds its reservation: mutex_ is held during the mirror
    // lock-up read, so the stop is sent before it, from the wait for the aborted body of the exposure before.
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    alpacacore::test::Latch held;
    std::atomic<bool> armed{true};
    fake.skip_sleeps = true;
    fake.before_call = [&](const std::string& name) {
        if (name == "poll_bulb_file_and_download" && armed.exchange(false)) held.block();
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
    };
    driver->start_exposure(1.0, true);
    REQUIRE(held.wait_entered());
    driver->abort_exposure();  // its body stays in the frame wait
    int start_code = -1;
    std::thread starter(
        [&] { start_code = alpacacore::test::worker_code_of([&] { driver->start_exposure(600.0, true); }); });
    const bool waiting = clock.wait_for_waiters(1, std::chrono::seconds(20));  // reserved, waiting for that body
    driver->stop_exposure();
    held.release();
    starter.join();
    REQUIRE(waiting);
    REQUIRE(start_code == 0);
    await_exposure_worker(*driver);

    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.0).margin(0.001));
    driver->set_connected(false);
}

// #4174: the event poll of a bulb hold finds the camera gone, so the loss is reported then, not at the end of the hold.
TEST_CASE("GPhoto camera fake - a camera gone during a bulb hold is a lost link at once",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_canon_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    const auto started = clock.now();
    run_with_action_at_slice(fake, clock, 10, [] {
        throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Event poll during the exposure failed",
                                                                    alpacacore::AlpacaError::DriverException);
    });

    driver->start_exposure(600.0, true);
    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connected(); }));

    CHECK(clock.now() - started == std::chrono::seconds(1));
    CHECK(fake.remote_release_history.back() == "Release Full");  // the close is still tried
    require_alpaca_error([&] { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(false);
}

// Mirror lock-up (MLU) and long-exposure noise reduction (LENR).
//
// With MLU on a Canon body times out in gp_camera_capture after 60 s, so the driver fires the shutter with two
// eosremoterelease press/release pairs instead: the first raises the mirror, the second takes the frame. The
// settle between them and every other wait read the TaskClock, so these cases spend no real time except the
// abort case, which needs the real clock to be interrupted.

namespace {

using alpacacore::vendor::gphoto::GPhotoOptions;

const std::vector<std::string> kPressReleasePressRelease{"Press Full", "Release Full", "Press Full", "Release Full"};

// A Canon body (mode dial M, eosremoterelease present) whose MLU menu item reads `value` through `widget`.
FakeGPhotoSDK::FakeCamera make_mlu_camera(const std::string& widget = "mirrorlock", const std::string& value = "1") {
    auto cam = make_canon_camera();
    cam.text_value[widget] = value;
    return cam;
}

int count_calls(const FakeGPhotoSDK& fake, const std::string& name) {
    return static_cast<int>(std::count(fake.call_log.begin(), fake.call_log.end(), name));
}

// Every WARN logged while it lives; restores the previous sink on any exit.
struct GPhotoWarnCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    GPhotoWarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) messages.emplace_back(message);
            });
    }
    ~GPhotoWarnCapture() { alpacacore::logging::set_log_sink(previous); }
    GPhotoWarnCapture(const GPhotoWarnCapture&) = delete;
    GPhotoWarnCapture& operator=(const GPhotoWarnCapture&) = delete;
    int count_containing(const std::string& text) const {
        return static_cast<int>(std::count_if(messages.begin(), messages.end(),
                                              [&](const std::string& m) { return m.find(text) != std::string::npos; }));
    }
};

}  // namespace

TEST_CASE("GPhoto camera fake - MLU off keeps the single capture path", "[gphoto][camera][unit][fakesdk][mlu]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", "0"));
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    const int captures_after_connect = count_calls(fake, "capture_and_download");
    const int reads_after_connect = count_calls(fake, "get_text_value");
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(count_calls(fake, "get_text_value") > reads_after_connect);  // StartExposure read MLU, and read it as off
    CHECK(count_calls(fake, "capture_and_download") == captures_after_connect + 1);
    CHECK(fake.remote_release_history.empty());
    CHECK(fake.bulb_file_polls == 0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - MLU on runs press release settle press release on the TaskClock",
          "[gphoto][camera][unit][fakesdk][taskclock][mlu]") {
    const auto [widget, value] = GENERATE(std::pair<std::string, std::string>{"mirrorlock", "1"},
                                          std::pair<std::string, std::string>{"mirrorlockstatus", "1"},
                                          std::pair<std::string, std::string>{"mirrorlockstatus", "2"},
                                          std::pair<std::string, std::string>{"mirrorlock", "On"});
    CAPTURE(widget, value);
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera(widget, value));
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;

    // Runs on the exposure worker: how many eosremoterelease writes had landed at each settle slice, and a
    // virtual-time slice per drain_events call.
    std::vector<std::size_t> writes_at_slice;
    std::chrono::system_clock::time_point settled, shutter_press;
    alpacacore::CameraDriver* progress_driver = nullptr;
    std::vector<double> settle_progress;
    double triggered_progress = -1.0, file_wait_progress = -1.0;
    fake.before_call = [&](const std::string& name) {
        if (name == "set_choice_value" && fake.current_widget == "eosremoterelease" &&
            fake.remote_release_history.size() == 2) {
            shutter_press = std::chrono::system_clock::now();
            clock.advance(std::chrono::milliseconds(5));
            triggered_progress = progress_driver->get_percent_completed();
        }
        if (name == "poll_bulb_file_and_download") {
            clock.advance(std::chrono::milliseconds(5));
            file_wait_progress = progress_driver->get_percent_completed();
        }
        if (name != "drain_events") return;
        if (writes_at_slice.size() >= kCap) {
            throw AlpacaException("settle loop ran past the cap", alpacacore::AlpacaError::DriverException);
        }
        writes_at_slice.push_back(fake.remote_release_history.size());
        clock.advance(std::chrono::milliseconds(100));
        settle_progress.push_back(progress_driver->get_percent_completed());
        settled = std::chrono::system_clock::now();
    };

    GPhotoOptions options;
    options.mirror_lockup_settle = std::chrono::milliseconds(2000);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock, options);
    driver->set_connected(true);
    progress_driver = driver.get();
    driver->start_exposure(0.01, true);
    await_exposure_worker(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(fake.remote_release_history == kPressReleasePressRelease);
    // 2 s of settle in 100 ms slices, every one between the first release and the second press.
    CHECK(writes_at_slice == std::vector<std::size_t>(20, 2));
    CHECK(fake.drained_budget == std::chrono::milliseconds(2000));
    CHECK(count_calls(fake, "capture_and_download") == 0);  // gp_camera_capture times out after 60 s with MLU on
    CHECK(fake.bulb_file_polls == 1);                       // the frame comes from the file-added event
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.005));
    CHECK(driver->get_last_exposure_start_time() >= settled);
    CHECK(driver->get_last_exposure_start_time() <= shutter_press);
    CHECK(settle_progress == std::vector<double>(20, 0.0));
    CHECK(triggered_progress == Catch::Approx(50.0));
    CHECK(file_wait_progress == 100.0);

    driver->set_connected(false);
}

// The shutter opens when the press command returns, so the press's own round trip (about 80 ms over USB on a
// Canon EOS 70D, issue #3201) is not exposure time: LastExposureDuration is the hold alone.
TEST_CASE("GPhoto camera fake - LastExposureDuration of a bulb exposure leaves out the shutter-open command time",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    const int mechanism = GENERATE(0, 1, 2, 3);  // Nikon toggle, Canon M, Canon B-only, Canon M with MLU on.
    CAPTURE(mechanism);
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    auto camera = mechanism == 0 ? make_bulb_camera() : mechanism == 3 ? make_mlu_camera() : make_canon_camera();
    if (mechanism == 2) camera.choices["shutterspeed2"] = {"bulb"};
    fake.cameras.push_back(camera);
    fake.skip_sleeps = true;
    const std::size_t shutter_press_index = mechanism == 3 ? 2 : 0;  // MLU: the first pair only raises the mirror
    fake.before_call = [&](const std::string& name) {
        const bool shutter_open = (name == "set_toggle_value" && fake.bulb_toggle_history.empty()) ||
                                  (name == "set_choice_value" && fake.current_widget == "eosremoterelease" &&
                                   fake.remote_release_history.size() == shutter_press_index);
        if (shutter_open) clock.advance(std::chrono::milliseconds(80));  // the command's USB round trip
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
        if (name == "poll_bulb_file_and_download") clock.advance(std::chrono::seconds(7));
    };
    FakeRawDecoder decoder;
    GPhotoOptions options;
    options.mirror_lockup_settle = std::chrono::milliseconds(500);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock, options);
    driver->set_connected(true);

    driver->start_exposure(0.05, true);  // > 1/50 s native ceiling => bulb path
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(0.1));  // one 100 ms hold slice, no press time
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - MLU on bulb holds the second press for the exposure",
          "[gphoto][camera][unit][fakesdk][taskclock][mlu]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 400;
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;

    std::vector<std::size_t> writes_at_slice;
    std::chrono::system_clock::time_point settled, shutter_press;
    alpacacore::CameraDriver* progress_driver = nullptr;
    std::vector<double> settle_progress, hold_progress;
    double file_wait_progress = -1.0;
    fake.before_call = [&](const std::string& name) {
        if (name == "set_choice_value" && fake.current_widget == "eosremoterelease" &&
            fake.remote_release_history.size() == 2) {
            shutter_press = std::chrono::system_clock::now();
        }
        if (name == "poll_bulb_file_and_download") {
            clock.advance(std::chrono::seconds(7));
            file_wait_progress = progress_driver->get_percent_completed();
        }
        if (name != "drain_events") return;
        if (writes_at_slice.size() >= kCap) {
            throw AlpacaException("hold loop ran past the cap", alpacacore::AlpacaError::DriverException);
        }
        writes_at_slice.push_back(fake.remote_release_history.size());
        clock.advance(std::chrono::milliseconds(100));
        if (fake.remote_release_history.size() == 2) {
            settled = std::chrono::system_clock::now();
            settle_progress.push_back(progress_driver->get_percent_completed());
        } else {
            hold_progress.push_back(progress_driver->get_percent_completed());
        }
    };

    GPhotoOptions options;
    options.mirror_lockup_settle = std::chrono::milliseconds(2000);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock, options);
    driver->set_connected(true);
    progress_driver = driver.get();
    driver->start_exposure(1.0, true);  // > 1/50 s native ceiling => bulb path
    await_exposure_worker(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(fake.remote_release_history == kPressReleasePressRelease);
    // 20 settle slices with two writes done, then 10 hold slices with the second press held.
    std::vector<std::size_t> expected(20, 2);
    expected.insert(expected.end(), 10, 3);
    CHECK(writes_at_slice == expected);
    CHECK(fake.drained_budget == std::chrono::milliseconds(3000));
    CHECK(count_calls(fake, "capture_and_download") == 0);
    CHECK(fake.bulb_file_polls == 1);
    CHECK(fake.choice_write_history["shutterspeed2"].back() == "bulb");
    CHECK(driver->get_last_exposure_duration() == Catch::Approx(1.0));
    CHECK(driver->get_last_exposure_start_time() >= settled);
    CHECK(driver->get_last_exposure_start_time() <= shutter_press);
    CHECK(settle_progress == std::vector<double>(20, 0.0));
    REQUIRE(hold_progress.size() == 10);
    CHECK(hold_progress[4] == Catch::Approx(50.0));
    CHECK(file_wait_progress == 100.0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - MLU on without a usable eosremoterelease refuses StartExposure",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    reset_gphoto_sensor_cache();
    auto cam = make_mlu_camera();
    SECTION("widget absent") { cam.choices.erase("eosremoterelease"); }
    SECTION("widget present, no press/release pair") { cam.choices["eosremoterelease"] = {"None", "Press Half"}; }
    FakeGPhotoSDK fake;
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    try {
        driver->start_exposure(0.01, true);
        FAIL("StartExposure must refuse while MLU is on and the camera cannot fire twice");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(std::string(e.what()).find("mirror lock-up") != std::string::npos);
        CHECK(std::string(e.what()).find("camera menu") != std::string::npos);
    }
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(count_calls(fake, "capture_and_download") == 0);
    CHECK(fake.choice_write_history.count("eosremoterelease") == 0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - MLU on skips the connect priming capture", "[gphoto][camera][unit][fakesdk][mlu]") {
    // The priming capture is a gp_camera_capture, which stalls 60 s with MLU on. Geometry is learned from the
    // first real exposure instead, as when priming fails.
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(driver->get_connected() == true);
    CHECK(count_calls(fake, "capture_and_download") == 0);
    CHECK(fake.remote_release_history.empty());
    // Connected with the geometry still unknown: InvalidOperation, not NotConnected (#1919).
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { (void)driver->get_bayer_offset_y(); }, alpacacore::AlpacaError::InvalidOperation);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an unreadable MLU state at connect skips the priming capture quietly",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    // Falsified by: initialise skip_priming to false in the connect path (an unreadable state then runs the
    // priming capture, which stalls 60 s with MLU on). Priming is best-effort, so the failed read neither
    // fails the connect nor logs a warning.
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    FakeRawDecoder decoder;
    fake.before_call = [&](const std::string& name) {
        if (name == "get_text_value") {
            throw alpacacore::AlpacaException("mirrorlock read failed", alpacacore::AlpacaError::DriverException);
        }
    };

    GPhotoWarnCapture warnings;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(driver->get_connected() == true);
    CHECK(count_calls(fake, "capture_and_download") == 0);
    CHECK(warnings.messages.empty());

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - the MLU exposure deadline includes the settle and the file wait",
          "[gphoto][camera][unit][fakesdk][taskclock][mlu]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;

    GPhotoOptions options;
    options.mirror_lockup_settle = std::chrono::milliseconds(10000);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock, options);
    driver->set_connected(true);

    // Deadline = 0.01 s + 60 s + 10 s settle + (0.01 s + 30 s) file wait = 100.02 s. Without the settle it is
    // 90.02 s and without the file wait 70.01 s; each would already have declared a valid MLU exposure Idle at
    // the first check below that it does not reach.
    fake.bulb_file_polls_before_ready = 1;
    // The hook runs on the exposure thread and this thread reads what it records, so every shared value is
    // atomic, and `recorded` is set only after the last reading is stored (issue #2005).
    std::atomic<alpacacore::CameraState> at_65s{alpacacore::CameraState::Idle};
    std::atomic<alpacacore::CameraState> at_95s{alpacacore::CameraState::Idle};
    std::atomic<alpacacore::CameraState> at_101s{alpacacore::CameraState::Exposing};
    std::atomic<bool> recorded{false};
    bool settled = false;  // the exposure thread's own
    int polls = 0;         // the exposure thread's own
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events" && !settled) {
            settled = true;
            clock.advance(std::chrono::seconds(65));
            at_65s = driver->get_camera_state();
        } else if (name == "poll_bulb_file_and_download") {
            if (++polls == 1) {
                clock.advance(std::chrono::seconds(30));
                at_95s = driver->get_camera_state();
            } else if (polls == 2) {
                clock.advance(std::chrono::seconds(6));
                at_101s = driver->get_camera_state();
                recorded = true;
            }
        }
    };
    driver->start_exposure(0.01, true);
    for (int i = 0; i < 500 && !recorded; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    REQUIRE(recorded);

    CHECK(at_65s.load() == alpacacore::CameraState::Exposing);
    CHECK(at_95s.load() == alpacacore::CameraState::Exposing);
    CHECK(at_101s.load() == alpacacore::CameraState::Idle);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an abort during the MLU settle still fires the second press and release",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    // The mirror is up after the first pair. Stopping there would leave the body to fire on the NEXT exposure's
    // first press, so the sequence is finished, the frame is discarded and the settle is cut short.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_mlu_camera());
    FakeRawDecoder decoder;

    GPhotoOptions options;
    options.mirror_lockup_settle = std::chrono::milliseconds(10000);  // the clock never moves: only the abort ends it
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock, options);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    await_flag(hold.holding);

    const auto started = std::chrono::steady_clock::now();
    driver->abort_exposure();
    CHECK(std::chrono::steady_clock::now() - started < std::chrono::seconds(5));
    await_aborted_body(*driver);
    CHECK_FALSE(hold.past_cap);

    CHECK(fake.remote_release_history == kPressReleasePressRelease);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK(driver->get_image_ready() == false);
    CHECK(driver->get_connected() == true);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a refused press in the MLU sequence is reported once and not retried",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;
    int press_attempts = 0;
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
        if (name == "set_choice_value") ++press_attempts;
    };

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    fake.refuse_choice_writes.push_back("eosremoterelease");
    press_attempts = 0;
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    require_exposure_failure_reported(*driver, "Failed to set eosremoterelease = Press Full");
    CHECK(press_attempts == 3);  // the shutter-speed write, the one refused press, the release after it
    CHECK(count_calls(fake, "capture_and_download") == 0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - MLU on beside a bulb toggle still fires the eosremoterelease pair",
          "[gphoto][camera][unit][fakesdk][taskclock][mlu]") {
    // A Canon body that lists a "bulb" widget as well as eosremoterelease: the pair is still found, so MLU is
    // not refused, and the shutter is fired with the pair, never the bulb toggle.
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    auto cam = make_mlu_camera();
    cam.toggle_value["bulb"] = false;
    fake.cameras.push_back(cam);
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
    };

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    driver->start_exposure(1.0, true);  // > 1/50 s native ceiling => bulb path
    wait_for_exposure_to_finish(*driver);

    CHECK(driver->get_image_ready() == true);
    CHECK(fake.remote_release_history == kPressReleasePressRelease);
    CHECK(fake.bulb_toggle_history.empty());
    CHECK(count_calls(fake, "capture_and_download") == 0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - longExposureNR writes longexpnr once at connect",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    reset_gphoto_sensor_cache();
    const auto [mode, expected] =
        GENERATE(std::pair<std::string, std::string>{"off", "Off"}, std::pair<std::string, std::string>{"on", "On"});
    CAPTURE(mode);
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"On", "Off"};
    cam.choice_value["longexpnr"] = "On";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    GPhotoOptions options;
    options.long_exposure_nr = mode;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    driver->set_connected(true);
    REQUIRE(fake.choice_write_history["longexpnr"].size() == 1);
    CHECK(fake.choice_write_history["longexpnr"].front() == expected);

    // Never again, and never during an exposure.
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(fake.choice_write_history["longexpnr"].size() == 1);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - longExposureNR matches the camera's choice text without regard to case",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"ON", "OFF"};
    cam.choice_value["longexpnr"] = "OFF";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    GPhotoOptions options;
    options.long_exposure_nr = "on";
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    driver->set_connected(true);
    REQUIRE(fake.choice_write_history["longexpnr"].size() == 1);
    CHECK(fake.choice_write_history["longexpnr"].front() == "ON");

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - longExposureNR camera writes nothing", "[gphoto][camera][unit][fakesdk][lenr]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"On", "Off"};
    cam.choice_value["longexpnr"] = "On";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    GPhotoWarnCapture warnings;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);  // default: "camera"
    driver->set_connected(true);

    CHECK(fake.choice_write_history.count("longexpnr") == 0);
    CHECK(fake.cameras[0].choice_value["longexpnr"] == "On");
    CHECK(warnings.count_containing("long-exposure NR") == 0);  // "camera" is not a request, so nothing to warn about

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - longExposureNR on a body without the widget warns once and connects",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_canon_camera());  // no longexpnr, as on every Canon tested
    FakeRawDecoder decoder;

    GPhotoWarnCapture warnings;
    GPhotoOptions options;
    options.long_exposure_nr = "off";
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    driver->set_connected(true);

    CHECK(driver->get_connected() == true);
    CHECK(fake.choice_write_history.count("longexpnr") == 0);
    CHECK(warnings.count_containing("long-exposure NR is not settable on this camera; set it in the camera menu") == 1);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a refused longexpnr write warns and does not fail connect",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"On", "Off"};
    cam.choice_value["longexpnr"] = "On";
    fake.cameras.push_back(cam);
    fake.refuse_choice_writes.push_back("longexpnr");
    FakeRawDecoder decoder;

    GPhotoWarnCapture warnings;
    GPhotoOptions options;
    options.long_exposure_nr = "off";
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    driver->set_connected(true);

    CHECK(driver->get_connected() == true);
    CHECK(fake.close_count == 0);
    CHECK(warnings.count_containing("long-exposure NR") == 1);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - longExposureNR with no matching choice warns and writes nothing",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    // Falsified by: delete the match == choices.end() guard in apply_long_exposure_nr (the write then
    // dereferences the end iterator).
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"Enable", "Disable"};
    cam.choice_value["longexpnr"] = "Enable";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    GPhotoWarnCapture warnings;
    GPhotoOptions options;
    options.long_exposure_nr = "off";
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    driver->set_connected(true);

    CHECK(driver->get_connected() == true);
    CHECK(fake.choice_write_history.count("longexpnr") == 0);
    CHECK(warnings.count_containing("long-exposure NR has no \"off\" choice on this camera") == 1);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a camera gone from the USB bus during the longexpnr write fails the connect",
          "[gphoto][camera][unit][fakesdk][lenr]") {
    // Falsified by: remove the GPhotoDeviceGoneException rethrow in apply_long_exposure_nr (the catch
    // of std::exception then logs a WARN and the connect succeeds on a dead handle).
    const std::string call = GENERATE(as<std::string>{}, "has_widget", "get_choices", "set_choice_value");
    CAPTURE(call);
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["longexpnr"] = {"On", "Off"};
    cam.choice_value["longexpnr"] = "On";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;

    // Keyed on the widget name, not on a call count: only the longexpnr step touches that widget, so the fault
    // lands in it however many other calls (a priming capture, a lost sensor-cache line) a connect makes.
    const int opened_before = fake.open_count;
    const int closed_before = fake.close_count;
    int hits = 0;
    fake.before_call = [&](const std::string& name) {
        if (name == call && fake.current_widget == "longexpnr") {
            ++hits;
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Could not find the requested device",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    GPhotoOptions options;
    options.long_exposure_nr = "off";
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder,
                                                                   alpacacore::util::default_task_clock(), options);
    CHECK_THROWS(driver->set_connected(true));

    CHECK(hits == 1);
    CHECK(driver->get_connected() == false);
    CHECK(fake.open_count - opened_before == 1);
    CHECK(fake.close_count - closed_before == 1);
}

TEST_CASE("GPhoto camera fake - MLU read finding the camera gone from the USB bus reports a disconnect",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", "0"));
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected() == true);

    std::atomic<bool> armed{true};
    fake.before_call = [&](const std::string& name) {
        if (armed.load() && name == "has_widget") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Could not find the requested device",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, alpacacore::AlpacaError::NotConnected);

    // The body left the bus: the client must see Connected false and reconnect.
    CHECK(driver->get_connected() == false);
    CHECK(fake.close_count == fake.open_count);

    // Reconnect enumerates again and the next exposure works.
    armed.store(false);
    driver->set_connected(true);
    CHECK(driver->get_connected() == true);
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready() == true);

    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

// #4247: a pull and auto power-off both remove the USB device. Neither needs a client call to find it.
TEST_CASE("GPhoto camera fake - an idle USB loss closes once and the next Connect watches the new port",
          "[gphoto][camera][unit][fakesdk][link][taskclock][issue4247]") {
    using namespace alpacacore::test;
    using namespace std::chrono_literals;
    using alpacacore::vendor::gphoto::consume_link_lost_at_for_testing;
    reset_gphoto_sensor_cache();
    FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    std::atomic<int> checks{0};
    fake.usb_loss_check = [&] {
        if (++checks == 1) throw std::runtime_error("sysfs unavailable");
        return checks.load() == 3;
    };
    FakeRawDecoder decoder;
    GPhotoWarnCapture warnings;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 5s));
    CHECK(fake.usb_port == fake.cameras.front().port);
    const auto calls = fake.call_log.size();
    const auto advance = [&](auto duration) {
        clock.advance(duration);
        REQUIRE(clock.wait_for_woken_settled(5s));
    };
    advance(999ms);
    CHECK(checks.load() == 0);
    advance(1ms);
    CHECK(checks.load() == 1);
    REQUIRE(driver->get_connected());
    advance(1s);
    CHECK(checks.load() == 2);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_log.size() == calls);  // no libgphoto2 calls while idle

    advance(1s);
    const auto lost_at = clock.now();
    REQUIRE_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    const auto reason = driver->get_link_fault();
    CHECK(reason.find("left USB") != std::string::npos);
    const auto [code, message] = thrown_by([&] { (void)driver->get_gain(); });
    CHECK(code == alpacacore::AlpacaError::NotConnected);
    CHECK(message.find(reason) != std::string::npos);
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, alpacacore::AlpacaError::NotConnected);
    advance(5s);
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);
    CHECK(driver->get_link_fault() == reason);
    CHECK(warnings.count_containing("Camera lost") == 1);
    CHECK(fake.open_count == 1);
    CHECK(fake.close_count == 1);

    fake.cameras.front().port = "usb:001,007";
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.usb_port == fake.cameras.front().port);
    REQUIRE(clock.wait_for_waiters(1, 5s));
    advance(1s);
    CHECK(checks.load() == 4);
    driver->set_connected(false);
    CHECK(fake.close_count == 2);
}

TEST_CASE("GPhoto camera fake - getters answer while an idle USB loss closes the camera",
          "[gphoto][camera][unit][fakesdk][link][getter-stall][issue4247]") {
    using namespace alpacacore::test;
    reset_gphoto_sensor_cache();
    FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    fake.usb_loss_check = [] { return true; };
    Latch close;
    fake.before_call = [&](const std::string& name) {
        if (name == "close_camera") close.block();
    };
    LockedGPhotoSDK sdk(fake);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, sdk, decoder, clock);
    ReleaseLatchOnExit release{close};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));
    clock.advance(std::chrono::seconds(1));
    REQUIRE(close.wait_entered());
    CHECK(answers_while_held([&] { CHECK_FALSE(driver->get_connected()); }));
    CHECK(answers_while_held([&] { (void)driver->get_description(); }));
    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held(
        [&] { require_alpaca_error([&] { (void)driver->get_gain(); }, alpacacore::AlpacaError::NotConnected); }));
    close.release();
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.close_count == 1);
}

TEST_CASE("GPhoto camera fake - only a usable USB record needs a worker at Connect",
          "[gphoto][camera][unit][fakesdk][link][issue4247]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    alpacacore::vendor::gphoto::seams_for_testing(*driver).usb_watch_spawn.set(
        [](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    SECTION("no usable sysfs record") {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
        driver->start_exposure(0.01, true);
        await_exposure_worker(*driver);
        CHECK(driver->get_image_ready());
        driver->set_connected(false);
    }
    SECTION("the worker cannot start") {
        fake.usb_loss_check = [] { return false; };
        require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(driver->get_connected());
    }
    CHECK(fake.open_count == 1);
    CHECK(fake.close_count == 1);
}

// Decision 0009 rule 3: a camera that left the USB bus is a lost link. Connected false, members NotConnected with the
// reason, DeviceState empty, the handle closed, the loss stamped once on the task clock; the next Connect relinks and
// consumes the stamp.
TEST_CASE("GPhoto camera fake - a camera gone from the bus is a lost link with a reason and one stamp (#3254)",
          "[gphoto][camera][unit][fakesdk][mlu][link][issue3254]") {
    using alpacacore::vendor::gphoto::consume_link_lost_at_for_testing;
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", "0"));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    std::atomic<bool> gone{true};
    fake.before_call = [&](const std::string& name) {
        if (gone.load() && name == "has_widget") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Could not find the requested device",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, alpacacore::AlpacaError::NotConnected);

    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(fake.close_count == fake.open_count);  // the dead handle is closed
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("Could not find the requested device") != std::string::npos);
    try {
        (void)driver->get_camera_state();
        FAIL("a lost link must refuse with NotConnected");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        CHECK(std::string(e.what()).find(reason) != std::string::npos);
    }
    alpacacore::test::check_camera_static_reads_not_connected(*driver);

    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, alpacacore::AlpacaError::NotConnected);
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);  // stamped once, at the first loss

    // A Disconnect of the lost camera completes, closes nothing again and clears the reason (decision 0009 rule 5).
    const auto closed_before = fake.close_count;
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.close_count == closed_before);

    gone.store(false);
    driver->set_connected(true);  // the relink reopens the camera and clears the reason
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

// The exposure body finds the camera gone: the same lost link, and the exposure's own failure is kept.
TEST_CASE("GPhoto camera fake - a camera gone during an exposure is a lost link and the next Connect relinks (#3254)",
          "[gphoto][camera][unit][fakesdk][link][issue3254]") {
    using alpacacore::vendor::gphoto::consume_link_lost_at_for_testing;
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    clock.advance(std::chrono::seconds(2));
    const auto lost_at = clock.now();

    std::atomic<bool> gone{true};
    fake.before_call = [&](const std::string& name) {
        if (gone.load() && name == "capture_and_download") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Could not find the requested device",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);

    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("Could not find the requested device") != std::string::npos);
    CHECK(consume_link_lost_at_for_testing(*driver) == lost_at);

    gone.store(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    CHECK(fake.close_count == fake.open_count);
}

// Connected, a camera without offset, fast readout, sub-exposure or a gain range answers NotImplemented (Gain Index
// mode: GainMin/GainMax PropertyNotImplemented, review PR #485); disconnected, NotConnected comes first.
TEST_CASE("GPhoto camera fake - connected unsupported members raise NotImplemented",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    namespace AlpacaError = alpacacore::AlpacaError;
    require_alpaca_error([&] { (void)driver->get_offset(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_offset(0); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_offset_max(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_offset_min(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_offsets(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_gain_max(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_gain_min(); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { (void)driver->get_fast_readout(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_fast_readout(true); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_sub_exposure_duration(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_sub_exposure_duration(0.0); }, AlpacaError::NotImplemented);
    driver->set_connected(false);
}

// Issue #1277: libgphoto2 reports neither e-/ADU nor a full well, so both raise PropertyNotImplemented once connected
// (NotConnected first while disconnected), never the old 1.0 / 0.0 sentinels.
TEST_CASE("GPhoto camera fake - ElectronsPerADU and FullWellCapacity raise PropertyNotImplemented",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;

    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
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

// Decision 0016 rules 1 and 4: Name and the other identity getters need no device access, so a connect that holds a
// libgphoto2 call must not park them, and the disconnected name refresh must not run gp_camera_autodetect beside
// the connect's open or priming capture. Each section holds one connect call on a latch; the getters run on the test
// thread, and any enumerate_cameras while the call is held comes from a getter (the connect thread is parked).
// Falsified by: gphoto_camera_driver.cpp set_connected(true) holding mutex_ across open_camera() or the widget reads
// (get_name() then waits for the latch and fails its budget), or refresh_cached_camera_info_if_needed() without its
// transition_in_flight_ early return (enumerate_cameras then runs while the open or the priming capture is held).
TEST_CASE("GPhoto camera fake - Name and identity getters answer while a connect holds the SDK",
          "[gphoto][camera][unit][fakesdk][getter-stall]") {
    using namespace alpacacore::test;
    std::string held_call;
    SECTION("the open") { held_call = "open_camera"; }
    SECTION("a connect-time widget read") { held_call = "get_choices"; }
    SECTION("the priming capture") { held_call = "capture_and_download"; }

    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    const std::string model = fake.cameras[0].model;
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    std::atomic<int> enumerations_while_held{0};
    fake.before_call = [&](const std::string& name) {
        if (name == "enumerate_cameras" && entered.load() && !release.load()) ++enumerations_while_held;
        if (name != held_call || entered.load()) return;
        entered = true;
        hold_until(release);
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    std::thread connector([&] { driver->set_connected(true); });
    ReleaseAndJoin cleanup{release, connector};
    REQUIRE(wait_for_flag(entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { alpacacore::test::check_camera_static_reads_not_connected(*driver); }));
    CHECK(answers_while_held([&] { CHECK_FALSE(driver->get_connected()); }));
    CHECK(enumerations_while_held.load() == 0);
    CHECK_FALSE(release.load());  // the call is still held, so the timings above are not vacuous

    release = true;
    connector.join();
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == model);
    driver->set_connected(false);
    CHECK(fake.open_count == fake.close_count);
}

// Decision 0016 rule 6: a name refresh that read the SDK while a connect ran must not overwrite what the connect
// published. The refresh is held inside enumerate_cameras on a latch, a connect completes, the camera then reports
// another model, and the refresh is released.
// Falsified by: gphoto_camera_driver.cpp refresh_cached_camera_info_if_needed() writing camera_info_ without the
// connected_/transition_in_flight_ re-check under mutex_ (get_name() then returns the stale refresh model).
TEST_CASE("GPhoto camera fake - a name refresh that overlapped a connect does not overwrite the connect's model",
          "[gphoto][camera][unit][fakesdk][getter-stall]") {
    using namespace alpacacore::test;
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    const std::string model = fake.cameras[0].model;
    static thread_local bool is_refresher = false;
    std::atomic<bool> refresh_entered{false};
    std::atomic<bool> release_refresh{false};
    fake.before_call = [&](const std::string& name) {
        if (name != "enumerate_cameras" || !is_refresher) return;
        refresh_entered = true;
        hold_until(release_refresh);
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    std::thread refresher([&] {
        is_refresher = true;
        (void)driver->get_name();
    });
    ReleaseAndJoin cleanup{release_refresh, refresher};
    REQUIRE(wait_for_flag(refresh_entered));

    driver->set_connected(true);
    fake.cameras[0].model = "Stale Refresh Model";  // the refresher reads it only after the release below
    release_refresh = true;
    refresher.join();

    CHECK(driver->get_name() == model);
    driver->set_connected(false);
}

// A sync transition that arrives while another sync connect is mid-handshake is applied, never dropped and never
// doubled: a disconnect during the priming capture ends disconnected with the open balanced, and a second connect
// during the open opens the camera once.
// Falsified by: gphoto_camera_driver.cpp set_connected() without its transition_mutex_ lock (the racing disconnect
// then sees nothing connected and returns, and the connect publishes Connected; the second connect opens again).
TEST_CASE("GPhoto camera fake - a sync transition during a sync connect is applied once",
          "[gphoto][camera][unit][fakesdk]") {
    using namespace alpacacore::test;
    std::string held_call;
    bool second_is_connect = false;
    SECTION("disconnect during the priming capture") { held_call = "capture_and_download"; }
    SECTION("connect during the open") {
        held_call = "open_camera";
        second_is_connect = true;
    }

    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    fake.before_call = [&](const std::string& name) {
        if (name != held_call || entered.load()) return;
        entered = true;
        hold_until(release);
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    std::thread connector([&] { driver->set_connected(true); });
    ReleaseAndJoin cleanup{release, connector};
    REQUIRE(wait_for_flag(entered));
    std::thread second([&] { driver->set_connected(second_is_connect); });
    // Real time for the second call to reach its gate while the first is still held; the fake answers at once.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    release = true;
    connector.join();
    second.join();

    if (second_is_connect) {
        CHECK(driver->get_connected());
        CHECK(fake.open_count == 1);
        driver->set_connected(false);
    } else {
        CHECK_FALSE(driver->get_connected());
    }
    CHECK(fake.open_count == fake.close_count);
}

// Driver lifecycle (camera exception) and decision 0016 item 4: a camera's disconnect clears state under mutex_ and
// runs the SDK close with it released, so identity getters answer while the close is held and operational members
// fail NotConnected at once instead of waiting behind it.
// Falsified by: gphoto_camera_driver.cpp set_connected(false) holding mutex_ across close_camera() (get_name() then
// waits for the latch and fails its budget).
TEST_CASE("GPhoto camera fake - Name and identity getters answer while a disconnect holds the SDK close",
          "[gphoto][camera][unit][fakesdk][getter-stall]") {
    using namespace alpacacore::test;
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    std::atomic<bool> armed{false};
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    std::atomic<int> enumerations_while_held{0};
    fake.before_call = [&](const std::string& name) {
        if (name == "enumerate_cameras" && entered.load() && !release.load()) ++enumerations_while_held;
        if (name != "close_camera" || !armed.load()) return;
        entered = true;
        hold_until(release);
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    armed = true;

    std::thread disconnector([&] { driver->set_connected(false); });
    ReleaseAndJoin cleanup{release, disconnector};
    REQUIRE(wait_for_flag(entered));

    CHECK(answers_while_held([&] { (void)driver->get_name(); }));
    CHECK(answers_while_held([&] { alpacacore::test::check_camera_static_reads_not_connected(*driver); }));
    CHECK(answers_while_held([&] { CHECK_FALSE(driver->get_connected()); }));
    CHECK(answers_while_held(
        [&] { require_alpaca_error([&] { (void)driver->get_gain(); }, alpacacore::AlpacaError::NotConnected); }));
    CHECK(enumerations_while_held.load() == 0);
    CHECK_FALSE(release.load());  // the close is still held, so the timings above are not vacuous

    release = true;
    disconnector.join();
    CHECK(fake.open_count == fake.close_count);
}

// A connect that arrives while a disconnect's close is held waits for the close, then opens: it never opens the
// camera while the old session is still closing, and it is never dropped.
// Falsified by: gphoto_camera_driver.cpp set_connected() without its transition_mutex_ lock (the connect then opens
// while the close is held, so open_count rises before the release).
TEST_CASE("GPhoto camera fake - a connect during a held close waits for the close and then connects",
          "[gphoto][camera][unit][fakesdk]") {
    using namespace alpacacore::test;
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    std::atomic<bool> armed{false};
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    fake.before_call = [&](const std::string& name) {
        if (name != "close_camera" || !armed.load() || entered.load()) return;
        entered = true;
        hold_until(release);
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    armed = true;

    std::thread disconnector([&] { driver->set_connected(false); });
    ReleaseAndJoin cleanup{release, disconnector};
    REQUIRE(wait_for_flag(entered));
    std::atomic<bool> connect_done{false};
    std::thread connector([&] {
        driver->set_connected(true);
        connect_done = true;
    });
    // Real time for a connect that ignores the held close to reach open_camera; the fake answers it at once.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_FALSE(connect_done.load());
    CHECK(fake.open_count == 1);

    release = true;
    disconnector.join();
    connector.join();
    CHECK(driver->get_connected());
    CHECK(fake.open_count == 2);
    driver->set_connected(false);
    CHECK(fake.open_count == fake.close_count);
}

// Line coverage of the driver (#2883): the cases below reach the paths no case above takes.

namespace {

// Runs a case in a fresh temporary working directory, so the driver's CWD-relative sensor cache starts empty and a
// line keyed by an exact model name never reaches the cache file the other cases share. Restores the previous
// directory and removes the temporary one on any exit.
struct ScopedWorkingDir {
    std::filesystem::path previous = std::filesystem::current_path();
    std::filesystem::path dir;
    ScopedWorkingDir() {
        std::string pattern = (std::filesystem::temp_directory_path() / "gphoto-cwd-XXXXXX").string();
        REQUIRE(::mkdtemp(pattern.data()) != nullptr);
        dir = pattern;
        std::filesystem::current_path(dir);
    }
    ~ScopedWorkingDir() {
        std::error_code ec;
        std::filesystem::current_path(previous, ec);
        std::filesystem::remove_all(dir, ec);
    }
    ScopedWorkingDir(const ScopedWorkingDir&) = delete;
    ScopedWorkingDir& operator=(const ScopedWorkingDir&) = delete;
};

constexpr const char* kSensorCachePath = "config/gphoto_sensor_cache.tsv";

}  // namespace

TEST_CASE("GPhoto camera fake - the RAW format pick takes RAW+JPEG only when no pure RAW choice is listed",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    std::string expected;
    SECTION("only a RAW+JPEG choice") {
        cam.choices["imageformat"] = {"JPEG Fine", "ARW+JPEG", "JPEG Basic"};
        expected = "ARW+JPEG";
    }
    SECTION("a pure RAW choice after a RAW+JPEG one") {
        cam.choices["imageformat"] = {"JPEG Fine", "CR2+JPEG", "RAW+JPEG", "CR2"};
        expected = "CR2";
    }
    SECTION("two RAW+JPEG choices") {
        cam.choices["imageformat"] = {"JPEG Fine", "CR2+JPEG", "RAW+JPEG"};
        expected = "CR2+JPEG";
    }
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(fake.choice_write_history["imageformat"] == std::vector<std::string>{expected});

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a second model's priming keeps the first model's sensor cache entry",
          "[gphoto][camera][unit][fakesdk]") {
    ScopedWorkingDir cwd;  // no cache file yet
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera("Nikon DSC D5300"));
    fake.cameras.push_back(make_camera("Canon EOS 250D", "usb:001,006"));
    FakeRawDecoder decoder;
    for (const int index : {0, 1}) {  // each model primes once: the second misses on the first's line
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(index, index, fake, decoder);
        driver->set_connected(true);
        driver->set_connected(false);
    }
    REQUIRE(decoder.decode_call_count.load() == 2);

    auto again = alpacacore::vendor::gphoto::create_gphoto_camera(2, 0, fake, decoder);
    again->set_connected(true);

    CHECK(decoder.decode_call_count.load() == 2);  // the first model's line survived: no priming capture
    CHECK(again->get_camera_x_size() == decoder.canned_frame.width);
    again->set_connected(false);
}

// Issue #3371. Falsified by: gphoto_camera_driver.cpp store_cached_sensor_geometry() without its
// `&& entry_model != model` (the unreadable line stays in the file beside the new one, for good)
TEST_CASE("GPhoto camera fake - priming replaces the model's unreadable sensor cache line and keeps the others",
          "[gphoto][camera][unit][fakesdk][issue3371]") {
    ScopedWorkingDir cwd;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    const std::string model = fake.cameras[0].model;
    const std::string other = "Canon EOS 250D\t6000\t4000\t0\t0\t16383";
    std::filesystem::create_directory("config");
    std::ofstream(kSensorCachePath) << '\n' << model << "\tnot a geometry\n" << other << '\n';
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(decoder.decode_call_count.load() == 1);  // the unreadable line is no geometry: a priming capture
    const auto& frame = decoder.canned_frame;
    CHECK(driver->get_camera_x_size() == frame.width);
    driver->set_connected(false);

    std::vector<std::string> lines;
    std::ifstream in(kSensorCachePath);
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    CHECK(lines == std::vector<std::string>{
                       other, model + '\t' + std::to_string(frame.width) + '\t' + std::to_string(frame.height) + '\t' +
                                  std::to_string(frame.bayer_offset_x) + '\t' + std::to_string(frame.bayer_offset_y) +
                                  '\t' + std::to_string(frame.max_adu)});
}

TEST_CASE("GPhoto camera fake - a model name holding a tab primes but is never written to the sensor cache",
          "[gphoto][camera][unit][fakesdk]") {
    ScopedWorkingDir cwd;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera("Nikon\tDSC D5300"));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(decoder.decode_call_count.load() == 1);
    CHECK(driver->get_camera_x_size() == decoder.canned_frame.width);
    CHECK_FALSE(std::filesystem::exists(kSensorCachePath));

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an unwritable sensor cache warns and the connect keeps the primed geometry",
          "[gphoto][camera][unit][fakesdk]") {
    ScopedWorkingDir cwd;
    std::ofstream("config") << "a file where the cache directory goes\n";
    GPhotoWarnCapture warns;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(driver->get_connected());
    CHECK(driver->get_camera_x_size() == decoder.canned_frame.width);
    CHECK(warns.count_containing("Unable to persist gphoto sensor geometry cache to config/gphoto_sensor_cache.tsv") ==
          1);

    driver->set_connected(false);
}

// The pixel-size table is keyed by the exact model, so these connects use real model names in their own directory.
TEST_CASE("GPhoto camera fake - a listed model reports its pixel size, also behind a connection-mode suffix",
          "[gphoto][camera][unit][fakesdk]") {
    ScopedWorkingDir cwd;
    const std::pair<const char*, double> models[] = {
        {"Canon Digital Rebel XT", 6.4},  // the table's first entry
        {"Nikon Zfc", 4.2},               // its last
        {"Nikon DSC D5300", 3.91},
        {"Nikon D100 (PTP mode)", 7.8},  // "(PTP mode)" stripped
        {"Nikon D50 (Sierra Mode)", 7.8},
        {"Unlisted Body (PTP mode)", 0.0},
        {"X1", 0.0},  // shorter than every suffix
    };
    for (const auto& [model, um] : models) {
        CAPTURE(model);
        FakeGPhotoSDK fake;
        auto cam = make_camera();
        cam.model = model;
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
        driver->set_connected(true);
        CHECK(driver->get_pixel_size_x() == um);
        CHECK(driver->get_pixel_size_y() == um);
        driver->set_connected(false);
    }
}

TEST_CASE("GPhoto camera fake - a non-Alpaca failure while reading the widgets fails the connect and closes the camera",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    fake.before_call = [](const std::string& name) {
        if (name == "get_choices") throw std::runtime_error("widget tree vanished");
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message == "Failed to configure DSLR / mirrorless camera: widget tree vanished");
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.open_count == 1);
    CHECK(fake.close_count == 1);
}

TEST_CASE("GPhoto camera fake - Gains lists the ISO choices and a Gain index outside them is InvalidValue",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(driver->get_gains() == std::vector<std::string>{"100", "200", "400", "800"});
    require_alpaca_error([&] { driver->set_gain(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&] { driver->set_gain(4); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_gain() == 1);
    CHECK(fake.choice_write_history.count("iso") == 0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a camera with no iso widget raises NotImplemented for Gain, Gains and a Gain write",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices.erase("iso");
    cam.choice_value.erase("iso");
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    require_alpaca_error([&] { (void)driver->get_gain(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)driver->get_gains(); }, alpacacore::AlpacaError::NotImplemented);
    require_alpaca_error([&] { driver->set_gain(0); }, alpacacore::AlpacaError::NotImplemented);

    driver->set_connected(false);
}

// The connect publishes the handle before its priming capture, with mutex_ released and Connected still false: a
// Gain write then must not reach the camera the capture is using (review PR #485).
TEST_CASE("GPhoto camera fake - a Gain write during the connect's priming capture is NotConnected and writes no ISO",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::unique_ptr<alpacacore::CameraDriver> driver;
    int code_during_priming = -1;
    fake.before_call = [&](const std::string& name) {
        if (name == "capture_and_download" && code_during_priming == -1) {
            code_during_priming = alpacacore::test::error_code_of([&] { driver->set_gain(0); });
        }
    };
    driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(code_during_priming == alpacacore::AlpacaError::NotConnected);
    CHECK(fake.choice_write_history.count("iso") == 0);
    CHECK(driver->get_connected());

    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an enumerate failure leaves the default Name at construction and on a refresh",
          "[gphoto][camera][unit][fakesdk]") {
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    fake.throw_from.insert("enumerate_cameras");
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);  // the preload fails

    CHECK(driver->get_name() == "GPhoto Camera");  // the refresh fails too
    CHECK(count_calls(fake, "enumerate_cameras") == 2);
}

TEST_CASE("GPhoto camera fake - a camera plugged in after construction names the disconnected driver",
          "[gphoto][camera][unit][fakesdk]") {
    FakeGPhotoSDK fake;  // nothing attached yet
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    REQUIRE(driver->get_name() == "GPhoto Camera");

    fake.cameras.push_back(make_camera());
    const std::string model = fake.cameras[0].model;

    CHECK(driver->get_name() == model);
}

TEST_CASE("FakeGPhotoSDK - close_throws makes the next close throw once and leaves that handle open",
          "[gphoto][camera][unit][fakesdk]") {
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    const int handle = fake.open_camera(fake.cameras[0].model, fake.cameras[0].port);
    fake.close_throws = true;

    CHECK_THROWS_AS(fake.close_camera(handle), std::system_error);
    CHECK(fake.close_count == 0);
    CHECK_FALSE(fake.close_throws.load());

    fake.close_camera(handle);
    CHECK(fake.close_count == 1);
}

TEST_CASE("GPhoto camera fake - destroying a connected driver whose close throws does not throw",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    GPhotoWarnCapture warns;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    fake.close_throws = true;

    driver.reset();  // the destructor's set_connected(false) close throws

    CHECK_FALSE(fake.close_throws.load());
    CHECK(warns.count_containing("Error during destruction: FakeGPhotoSDK: injected close failure") == 1);
}

TEST_CASE("GPhoto camera fake - a camera gone from the bus whose close also throws still refuses StartExposure",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", "0"));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    fake.before_call = [](const std::string& name) {
        if (name == "has_widget") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Could not find the requested device",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    fake.close_throws = true;

    require_alpaca_error([&] { driver->start_exposure(0.01, true); }, alpacacore::AlpacaError::NotConnected);

    CHECK_FALSE(fake.close_throws.load());  // the close ran, and threw
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("GPhoto camera fake - a failed bulb hold reports its own error when the close after it fails too",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    GPhotoWarnCapture warns;
    fake.throw_from.insert("drain_events");  // the first hold slice fails
    std::atomic<int> toggles{0};
    fake.before_call = [&](const std::string& name) {
        if (name == "set_toggle_value" && ++toggles == 2) {  // 1: open, 2: the close after the failed hold
            throw AlpacaException("FakeGPhotoSDK: close refused", alpacacore::AlpacaError::DriverException);
        }
    };

    driver->start_exposure(0.25, true);  // > 1/50 s native ceiling => bulb path
    wait_for_exposure_to_finish(*driver);

    CHECK(toggles.load() == 2);
    require_exposure_failure_reported(*driver, "injected failure in drain_events");
    CHECK(warns.count_containing("Shutter close after a failed hold also failed: FakeGPhotoSDK: close refused") == 1);

    driver->set_connected(false);
}

// The open command can fail after the camera acted on it (a lost reply), so the shutter may be open: the close goes
// out, and the exposure reports the open's error.
TEST_CASE("GPhoto camera fake - a shutter open that fails after the camera acted on it is followed by the close",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.skip_sleeps = true;
    FakeRawDecoder decoder;
    // The write that fails, counted over the bulb toggle and eosremoterelease writes; every later one succeeds
    // unless `close_fails`.
    int failing_write = 1;
    bool close_fails = false;
    int writes = 0;
    const auto arm = [&] {
        fake.before_call = [&](const std::string& name) {
            if (name == "drain_events") clock.advance(std::chrono::milliseconds(100));
            const bool toggle = name == "set_toggle_value";
            if (!toggle && !(name == "set_choice_value" && fake.current_widget == "eosremoterelease")) return;
            ++writes;
            if (writes == failing_write) {
                throw AlpacaException("open reply lost", alpacacore::AlpacaError::DriverException);
            }
            if (writes == failing_write + 1 && close_fails) {
                throw AlpacaException("close refused", alpacacore::AlpacaError::DriverException);
            }
        };
    };
    const auto expose = [&](alpacacore::CameraDriver& driver) {
        driver.set_connected(true);
        arm();
        driver.start_exposure(0.25, true);  // > 1/50 s native ceiling => bulb path
        wait_for_exposure_to_finish(driver);
        CHECK(driver.get_camera_state() == alpacacore::CameraState::Idle);
        require_exposure_failure_reported(driver, "open reply lost");
        CHECK(fake.bulb_file_polls == 0);
        driver.set_connected(false);
    };

    SECTION("bulb toggle") {
        fake.cameras.push_back(make_bulb_camera());
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        expose(*driver);
        CHECK(fake.bulb_toggle_history == std::vector<bool>{false});
    }
    SECTION("Canon press") {
        fake.cameras.push_back(make_canon_camera());
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        expose(*driver);
        CHECK(fake.remote_release_history == std::vector<std::string>{"Release Full"});
    }
    SECTION("mirror lock-up, first press") {
        fake.cameras.push_back(make_mlu_camera());
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        expose(*driver);
        CHECK(fake.remote_release_history == std::vector<std::string>{"Release Full"});
    }
    SECTION("mirror lock-up, second press") {
        failing_write = 3;
        fake.cameras.push_back(make_mlu_camera());
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        expose(*driver);
        CHECK(fake.remote_release_history == std::vector<std::string>{"Press Full", "Release Full", "Release Full"});
    }
    SECTION("the close fails too") {
        close_fails = true;
        fake.cameras.push_back(make_bulb_camera());
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
        GPhotoWarnCapture warns;
        expose(*driver);
        CHECK(writes == 2);
        CHECK(warns.count_containing("Shutter close after a failed open also failed: close refused") == 1);
    }
}

// A stop that lands while the body polls for the bulb file cuts the wait to the 15 s aborted window, so the file
// of an exposure no one wants is not waited for the whole exposure-plus-30-s. The stop is the watchdog, which a
// getter applies synchronously: the hold's one slice moves the clock to 80 s, so the file wait runs to 111 s while
// the watchdog deadline is 92 s (1 s + 60 s + 31 s). The first poll moves the clock to 93 s and reads CameraState
// from the body's thread; the wait then ends at 108 s, one poll per virtual second.
TEST_CASE("GPhoto camera fake - a stop during the bulb file wait ends it after the aborted window",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;  // a wait that never ends throws through the cap, never spins
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    fake.skip_sleeps = true;
    fake.bulb_file_polls_before_ready = 1000;  // the camera never posts the file
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    std::atomic<bool> stopped{false};
    std::atomic<alpacacore::CameraState> state_at_stop{alpacacore::CameraState::Exposing};
    int calls = 0;
    fake.before_call = [&](const std::string& name) {
        if (name != "drain_events" && name != "poll_bulb_file_and_download") return;
        if (++calls > kCap)
            throw AlpacaException("bulb loops ran past the cap", alpacacore::AlpacaError::DriverException);
        if (name == "drain_events") {
            clock.advance(std::chrono::seconds(80));
        } else if (!stopped.load()) {
            clock.advance(std::chrono::seconds(13));
            state_at_stop.store(driver->get_camera_state());  // applies the watchdog, which stops the body
            stopped.store(true);
        } else {
            clock.advance(std::chrono::seconds(1));
        }
    };
    driver->start_exposure(1.0, true);  // > 1/50 s native ceiling => bulb path
    REQUIRE(alpacacore::test::wait_until([&] { return stopped.load(); }));
    driver->set_connected(false);  // joins the body

    CHECK(state_at_stop.load() == alpacacore::CameraState::Idle);
    CHECK(fake.bulb_file_polls == 16);  // one at 80 s, then 93 s to 107 s
    CHECK(clock.now().time_since_epoch() == std::chrono::seconds(108));
}

// Decision 0020 rule 4 (#3331): every pass of the bulb hold and of the frame wait goes through
// CaptureControl::wait_for, so the watchdog deadline ends the exposure on the task clock with no getter. Here the
// first hold slice overruns to 80 s, so the frame wait would run to 111 s; the deadline is 92 s (1 s + 60 s + the
// 31 s file wait). At 92 s the body fails the exposure itself and polls only the 15 s aborted window for the frame.
TEST_CASE("GPhoto camera fake - a bulb frame wait past the watchdog deadline ends there with no getter",
          "[gphoto][camera][unit][fakesdk][taskclock][capture-session]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;  // a wait that never ends throws through the cap, never spins
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    fake.skip_sleeps = true;
    fake.bulb_file_polls_before_ready = 1000;  // the camera never posts the file
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    std::atomic<int> polls{0};
    bool first_slice = true;
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") {
            clock.advance(first_slice ? std::chrono::seconds(80) : std::chrono::milliseconds(100));
            first_slice = false;
        } else if (name == "poll_bulb_file_and_download") {
            if (++polls > kCap)
                throw AlpacaException("bulb loops ran past the cap", alpacacore::AlpacaError::DriverException);
            clock.advance(std::chrono::seconds(1));
        }
    };
    driver->start_exposure(1.0, true);  // > 1/50 s native ceiling => bulb path
    REQUIRE(alpacacore::test::wait_until([&] { return polls.load() >= 27; }));
    // No getter has run: a 28th poll means the frame wait went on past the deadline.
    CHECK_FALSE(alpacacore::test::wait_until([&] { return polls.load() > 27; }, std::chrono::milliseconds(300)));
    CHECK(polls.load() == 27);  // 80 s to 91 s, then the aborted window from 92 s to 106 s
    const std::string failure = alpacacore::test::alpaca_error_message([&] { (void)driver->get_image_ready(); },
                                                                       alpacacore::AlpacaError::DriverException);
    CHECK(failure.find("did not complete before its deadline") != std::string::npos);
    driver->set_connected(false);
    CHECK(fake.bulb_toggle_history == std::vector<bool>{true, false});
    CHECK(clock.now().time_since_epoch() == std::chrono::seconds(107));
}

// The mirror lock-up settle and frame wait under the same rule. The first settle slice overruns to 100 s, past the
// 92.02 s deadline (0.01 s + 60 s + the 30.01 s file wait + the 2 s settle). The second press and release still fire
// (the mirror is up), and the frame wait is only the aborted window.
TEST_CASE("GPhoto camera fake - a mirror lock-up exposure past the watchdog deadline ends there with no getter",
          "[gphoto][camera][unit][fakesdk][taskclock][capture-session][mlu]") {
    reset_gphoto_sensor_cache();
    constexpr int kCap = 200;
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera());
    fake.skip_sleeps = true;
    fake.bulb_file_polls_before_ready = 1000;
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    std::atomic<int> polls{0};
    bool first_slice = true;
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") {
            clock.advance(first_slice ? std::chrono::seconds(100) : std::chrono::milliseconds(100));
            first_slice = false;
        } else if (name == "poll_bulb_file_and_download") {
            if (++polls > kCap)
                throw AlpacaException("MLU loops ran past the cap", alpacacore::AlpacaError::DriverException);
            clock.advance(std::chrono::seconds(1));
        }
    };
    driver->start_exposure(0.01, true);
    REQUIRE(alpacacore::test::wait_until([&] { return polls.load() >= 15; }));
    CHECK_FALSE(alpacacore::test::wait_until([&] { return polls.load() > 15; }, std::chrono::milliseconds(300)));
    CHECK(polls.load() == 15);  // the aborted window, 100 s to 114 s
    const std::string failure = alpacacore::test::alpaca_error_message([&] { (void)driver->get_image_ready(); },
                                                                       alpacacore::AlpacaError::DriverException);
    CHECK(failure.find("did not complete before its deadline") != std::string::npos);
    driver->set_connected(false);
    CHECK(fake.remote_release_history == kPressReleasePressRelease);
}

// Decision 0020 rule 5 (#3331): AbortExposure cancels the body and returns; it does not join it. The body closes the
// shutter and waits briefly for the discarded frame on its own thread. Here that frame wait is held open.
TEST_CASE("GPhoto camera fake - AbortExposure during a bulb hold returns while the body waits for the discarded frame",
          "[gphoto][camera][unit][fakesdk][capture-session]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    AbortOnlyHold hold;
    hold.install(fake, clock);
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    alpacacore::test::Latch frame_wait;
    fake.before_call = [&](const std::string& name) {
        hold.on_call(name, clock);
        if (name == "poll_bulb_file_and_download") frame_wait.block();
    };

    driver->start_exposure(5.0, true);
    await_flag(hold.holding);
    auto abort = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { driver->abort_exposure(); }); });
    REQUIRE(frame_wait.wait_entered());
    const bool returned = abort.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
    const std::vector<bool> toggles = fake.bulb_toggle_history;  // the body is held in the frame wait
    if (!returned) frame_wait.release();
    REQUIRE(returned);
    CHECK(abort.get() == 0);
    CHECK(toggles == std::vector<bool>{true, false});  // closed before the frame wait
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());

    frame_wait.release();
    await_aborted_body(*driver);
    CHECK_FALSE(hold.past_cap);
    CHECK_FALSE(driver->get_image_ready());  // the frame that arrived was discarded
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    driver->set_connected(false);
}

namespace {

// Holds the exposure's native gp_camera_capture open until release(); the connect's priming capture runs free.
struct HeldNativeCapture {
    alpacacore::test::Latch latch;
    std::atomic<bool> armed{false};
    std::atomic<int> captures{0};
    void install(FakeGPhotoSDK& fake) {
        fake.before_call = [this](const std::string& name) {
            if (name != "capture_and_download") return;
            ++captures;
            if (armed.load()) latch.block();
        };
    }
};

}  // namespace

// A StartExposure can claim the handle while the worker is reading sysfs. Even an aborted capture owns it
// until gp_camera_capture returns.
TEST_CASE("GPhoto camera fake - a USB check overtaken by a capture leaves its handle open",
          "[gphoto][camera][unit][fakesdk][link][taskclock][issue4247]") {
    using namespace alpacacore::test;
    using namespace std::chrono_literals;
    reset_gphoto_sensor_cache();
    FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    HeldNativeCapture capture;
    capture.install(fake);
    Latch probe;
    fake.usb_loss_check = [&] {
        probe.block();
        return true;
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    ReleaseLatchOnExit release_probe{probe};
    ReleaseLatchOnExit release_capture{capture.latch};
    driver->set_connected(true);
    REQUIRE(clock.wait_for_waiters(1, 5s));
    clock.advance(1s);
    REQUIRE(probe.wait_entered());
    capture.armed = true;
    driver->start_exposure(1.0, true);
    REQUIRE(capture.latch.wait_entered());
    driver->abort_exposure();
    probe.release();
    REQUIRE(clock.wait_for_woken_settled(5s));
    REQUIRE(driver->get_connected());
    CHECK(fake.close_count == 0);

    capture.latch.release();
    await_aborted_body(*driver);
    clock.advance(1s);
    REQUIRE(clock.wait_for_woken_settled(5s));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.close_count == 1);
}

// Decision 0020 rule 5 (#3331): libgphoto2 cannot cut a native capture short. AbortExposure returns while the capture
// runs; a Disconnect waits for it and closes after it, and the camera works after a reconnect.
TEST_CASE("GPhoto camera fake - AbortExposure during a native capture returns, and Disconnect closes after the capture",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    held.armed.store(true);
    driver->start_exposure(1.0, true);  // a native shutter choice
    REQUIRE(held.latch.wait_entered());
    auto abort = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { driver->abort_exposure(); }); });
    const bool returned = abort.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
    if (!returned) held.latch.release();
    REQUIRE(returned);
    CHECK(abort.get() == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());

    const int closes = fake.close_count;
    auto disconnect = std::async(
        std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { driver->set_connected(false); }); });
    const bool waited = disconnect.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
    const int closes_beside_capture = fake.close_count;
    held.armed.store(false);
    held.latch.release();
    CHECK(waited);
    CHECK(closes_beside_capture == closes);
    CHECK(disconnect.get() == 0);
    CHECK(fake.close_count == closes + 1);
    CHECK_FALSE(driver->get_connected());

    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    await_exposure_worker(*driver);
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
}

// Decision 0020 rules 2 and 5 (#3331): a StartExposure right after an AbortExposure waits for the aborted body still
// in its native capture, up to kBodyStopWait on the task clock. It runs once the capture returns in time, and is
// refused with InvalidOperation when the capture outlasts the wait.
TEST_CASE("GPhoto camera fake - StartExposure after AbortExposure waits for the native capture up to the stop wait",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    held.armed.store(true);
    driver->start_exposure(1.0, true);
    REQUIRE(held.latch.wait_entered());
    auto abort = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { driver->abort_exposure(); }); });
    const bool returned = abort.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
    if (!returned) held.latch.release();
    REQUIRE(returned);

    const auto waits = clock.wait_count();
    auto second = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); });
    });
    const bool parked = clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5));
    if (!parked) held.latch.release();
    REQUIRE(parked);
    CHECK(second.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout);

    SECTION("the capture returns within the wait") {
        held.armed.store(false);
        held.latch.release();
        CHECK(second.get() == 0);
        await_exposure_worker(*driver);
        CHECK(driver->get_image_ready());
    }
    SECTION("the capture outlasts the wait") {
        clock.advance(kBodyStopWait);
        CHECK(second.get() == alpacacore::AlpacaError::InvalidOperation);
        held.armed.store(false);
        held.latch.release();
        start_once_body_returns(*driver, 0.01);
        await_exposure_worker(*driver);
        CHECK(driver->get_image_ready());
    }
    driver->set_connected(false);
}

// As above, with a body that the watchdog failed: the refusal names the exposure still finishing (InvalidOperation),
// not the failure the session keeps for ImageReady (DriverException).
// Falsified by: gphoto_camera_driver.cpp start_exposure() losing its `session_.failure() ||` check.
TEST_CASE("GPhoto camera fake - StartExposure beside a failed body that outlasts the stop wait is InvalidOperation",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    held.armed.store(true);
    driver->start_exposure(1.0, true);  // a native shutter choice
    REQUIRE(held.latch.wait_entered());
    clock.advance(std::chrono::seconds(62));  // past 1 s + 60 s: the watchdog fails it, the body stays in the SDK
    const auto waits = clock.wait_count();
    auto second = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); });
    });
    const bool parked = clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5));
    if (parked) clock.advance(kBodyStopWait);
    const bool refused = parked && second.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    held.armed.store(false);
    held.latch.release();
    REQUIRE(refused);
    CHECK(second.get() == alpacacore::AlpacaError::InvalidOperation);

    start_once_body_returns(*driver, 0.01);
    await_exposure_worker(*driver);
    CHECK(driver->get_image_ready());
    driver->set_connected(false);
}

// ImageReady is true a moment before the body returns, so a client's next StartExposure can meet a body that is only
// returning. That body makes no more SDK calls: the start waits for it and runs.
// Falsified by: gphoto_camera_driver.cpp start_exposure() refusing on `!idle` alone (InvalidOperation).
TEST_CASE("GPhoto camera fake - StartExposure while the last frame's body is returning waits for it and runs",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock][issue3371]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    std::atomic<int> captures{0};
    std::atomic<int> widget_reads{0};
    fake.before_call = [&](const std::string& name) {
        if (name == "capture_and_download") ++captures;
        if (name == "has_widget") ++widget_reads;
    };
    alpacacore::test::Latch published;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    alpacacore::vendor::gphoto::seams_for_testing(*driver).frame_published.set([&] { published.block(); });
    alpacacore::test::ReleaseLatchOnExit release{published};
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    REQUIRE(published.wait_entered());
    REQUIRE(driver->get_image_ready());
    const int first_captures = captures.load();
    const int first_reads = widget_reads.load();

    auto second = alpacacore::test::async_on_clock(
        clock, [&] { return alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); }); });
    CHECK(widget_reads.load() > first_reads);  // past the busy check, so it waits in the session's start
    CHECK(captures.load() == first_captures);  // no second capture beside the first body
    published.release();
    CHECK(second.get() == 0);
    await_exposure_worker(*driver);
    CHECK(driver->get_image_ready());
    CHECK(captures.load() == first_captures + 1);
    driver->set_connected(false);
}

// Decision 0020 rules 5 and 9 (#3331 review): a StartExposure waiting for the aborted native capture holds its
// reservation, so an AbortExposure sent while it waits is recorded and no second exposure fires once the capture
// returns.
TEST_CASE("GPhoto camera fake - AbortExposure while StartExposure waits for the native capture ends that start",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    held.armed.store(true);
    driver->start_exposure(1.0, true);
    REQUIRE(held.latch.wait_entered());
    driver->abort_exposure();
    const int captures = held.captures.load();

    const auto waits = clock.wait_count();
    auto second = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); });
    });
    const bool parked = clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5));
    if (!parked) held.latch.release();
    REQUIRE(parked);
    const int abort_code = alpacacore::test::worker_code_of([&] { driver->abort_exposure(); });
    held.armed.store(false);
    held.latch.release();
    CHECK(abort_code == 0);
    CHECK(second.get() == 0);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    CHECK(held.captures.load() == captures);
    driver->set_connected(false);
}

// Decision 0020 rule 8 (#3331 review): a StartExposure waiting for the aborted native capture when a Disconnect
// begins raises NotConnected, not InvalidOperation, while the Disconnect still waits for the capture.
TEST_CASE("GPhoto camera fake - StartExposure waiting for the native capture raises NotConnected on a Disconnect",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    held.armed.store(true);
    driver->start_exposure(1.0, true);
    REQUIRE(held.latch.wait_entered());
    driver->abort_exposure();

    const auto waits = clock.wait_count();
    auto second = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); });
    });
    const bool parked = clock.wait_for_wait_count(waits + 1, std::chrono::seconds(5));
    if (!parked) held.latch.release();
    REQUIRE(parked);
    auto disconnect = std::async(
        std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { driver->set_connected(false); }); });
    const bool second_returned = second.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    held.armed.store(false);
    held.latch.release();
    REQUIRE(second_returned);
    CHECK(second.get() == alpacacore::AlpacaError::NotConnected);
    CHECK(disconnect.get() == 0);
    CHECK_FALSE(driver->get_connected());
}

// Decision 0020 rule 5 (#3331): a setting refused while the body is busy waits for the aborted body first, so a
// client's Gain, NumX or BinX write right after AbortExposure is not refused. The ISO write never runs beside the
// capture. Falsified by: gphoto_camera_driver.cpp set_bin() losing its wait_until_idle() call.
TEST_CASE("GPhoto camera fake - Gain, NumX and BinX after AbortExposure wait for the native capture",
          "[gphoto][camera][unit][fakesdk][capture-session][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    HeldNativeCapture held;
    held.install(fake);
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    const int num_x = driver->get_num_x();

    held.armed.store(true);
    driver->start_exposure(1.0, true);
    REQUIRE(held.latch.wait_entered());
    auto abort = std::async(std::launch::async,
                            [&] { return alpacacore::test::worker_code_of([&] { driver->abort_exposure(); }); });
    const bool returned = abort.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
    if (!returned) held.latch.release();
    REQUIRE(returned);

    auto gain =
        std::async(std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { driver->set_gain(2); }); });
    auto roi = std::async(std::launch::async,
                          [&] { return alpacacore::test::worker_code_of([&] { driver->set_num_x(num_x - 2); }); });
    auto bin =
        std::async(std::launch::async, [&] { return alpacacore::test::worker_code_of([&] { driver->set_bin_x(1); }); });
    const bool gain_waited = gain.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout;
    const bool roi_waited = roi.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout;
    const bool bin_waited = bin.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout;
    const std::string iso_beside_capture = fake.cameras[0].choice_value.at("iso");
    held.armed.store(false);
    held.latch.release();
    CHECK(gain_waited);
    CHECK(roi_waited);
    CHECK(bin_waited);
    CHECK(iso_beside_capture == "200");
    CHECK(gain.get() == 0);
    CHECK(roi.get() == 0);
    CHECK(bin.get() == 0);
    CHECK(fake.cameras[0].choice_value.at("iso") == "400");
    CHECK(driver->get_num_x() == num_x - 2);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a software ROI crops the decoded frame to StartX, StartY, NumX and NumY",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;  // an 8x6 ramp: pixel (x, y) holds y * 8 + x
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    driver->set_start_x(2);
    driver->set_start_y(1);
    driver->set_num_x(3);
    driver->set_num_y(2);

    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE(driver->get_image_ready());
    const auto image = driver->get_image_array();

    CHECK(image.width == 3);
    CHECK(image.height == 2);
    CHECK(image.data == std::vector<std::int32_t>{10, 11, 12, 18, 19, 20});

    driver->set_connected(false);
}

// Mutation-testing gaps (#2959): each case below fails with one Mull survivor of the gphoto run applied.

namespace {

// A FakeRawDecoder frame of `width` x `height` whose pixel (x, y) holds y * width + x.
alpacacore::vendor::gphoto::DecodedFrame ramp_frame(int width, int height) {
    alpacacore::vendor::gphoto::DecodedFrame frame;
    frame.width = width;
    frame.height = height;
    for (int i = 0; i < width * height; ++i) frame.pixels.push_back(i);
    return frame;
}

// A body with only native shutter speeds: no bulb toggle, so ExposureMax is the longest speed.
FakeGPhotoSDK::FakeCamera make_native_only_camera(const std::vector<std::string>& speeds) {
    auto cam = make_camera();
    cam.toggle_value.erase("bulb");
    cam.choices["shutterspeed2"] = speeds;
    return cam;
}

constexpr const char* kConnectTaskEntry = "run_connection_task: entry connect=true";

}  // namespace

TEST_CASE("GPhoto camera fake - an empty libgphoto2 version reports no SDK version",
          "[gphoto][camera][unit][fakesdk]") {
    FakeGPhotoSDK fake;
    fake.gphoto_version.clear();
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    CHECK_FALSE(driver->get_device_sdk_version().has_value());
}

TEST_CASE("GPhoto camera fake - the camera model is preloaded at construction", "[gphoto][camera][unit][fakesdk]") {
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    fake.cameras[0].model += " (PTP mode)";  // Description carries a qualified model, and does not refresh it
    const std::string model = fake.cameras[0].model;
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    CHECK(driver->get_description() == "DSLR / Mirrorless Camera Driver, " + model);
    CHECK(count_calls(fake, "enumerate_cameras") == 1);
}

// Issue #3911: libgphoto2 names the camera model, never the sensor part.
TEST_CASE("GPhoto camera fake - SensorName is empty, not the camera's model", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    require_alpaca_error([&] { (void)driver->get_sensor_name(); }, alpacacore::AlpacaError::NotConnected);
    driver->set_connected(true);
    REQUIRE_FALSE(driver->get_name().empty());
    CHECK(driver->get_sensor_name().empty());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - the Name refreshes from the bus after a disconnect and not while connected",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    const int connected_enumerations = count_calls(fake, "enumerate_cameras");
    (void)driver->get_name();
    CHECK(count_calls(fake, "enumerate_cameras") == connected_enumerations);  // never beside the open camera

    driver->set_connected(false);
    fake.cameras[0].model = unique_test_model("Other Body");
    const int before = count_calls(fake, "enumerate_cameras");
    CHECK(driver->get_name() == fake.cameras[0].model);
    CHECK(count_calls(fake, "enumerate_cameras") == before + 1);
}

TEST_CASE("GPhoto camera fake - a name refresh released during the connect's priming keeps the connect's model",
          "[gphoto][camera][unit][fakesdk][getter-stall]") {
    using namespace alpacacore::test;
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    const std::string model = fake.cameras[0].model;
    static thread_local bool is_refresher = false;
    std::atomic<bool> refresh_entered{false};
    std::atomic<bool> release_refresh{false};
    std::atomic<bool> priming_entered{false};
    std::atomic<bool> release_priming{false};
    fake.before_call = [&](const std::string& name) {
        if (name == "enumerate_cameras" && is_refresher) {
            refresh_entered = true;
            hold_until(release_refresh);
        }
        if (name == "capture_and_download") {
            priming_entered = true;
            hold_until(release_priming);
        }
    };
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    std::thread refresher([&] {
        is_refresher = true;
        (void)driver->get_name();
    });
    ReleaseAndJoin cleanup{release_refresh, refresher};
    REQUIRE(wait_for_flag(refresh_entered));
    driver->connect();
    REQUIRE(wait_for_flag(priming_entered));
    fake.cameras[0].model = "Stale Refresh Model";  // the refresher reads it only after the release below
    release_refresh = true;
    refresher.join();
    release_priming = true;
    REQUIRE(wait_until_connected(*driver));

    CHECK(driver->get_name() == model);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - Gain index 0 is written", "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    driver->set_gain(0);
    CHECK(driver->get_gain() == 0);
    CHECK(fake.choice_write_history["iso"] == std::vector<std::string>{"100"});
    driver->set_connected(false);
}

TEST_CASE(
    "GPhoto camera fake - the native shutter pick takes the nearest speed, the shorter on a tie, up to ExposureMax",
    "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_native_only_camera({"1/200", "1", "3", "100", "300"}));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_exposure_max() == 300.0);

    const std::pair<double, const char*> requests[] = {
        {150.0, "100"},  // every speed is 50 s or more away
        {2.0, "1"},      // 1 s and 3 s are both 1 s away
        {300.0, "300"},  // exactly ExposureMax
    };
    for (const auto& [duration, speed] : requests) {
        CAPTURE(duration);
        REQUIRE_NOTHROW(driver->start_exposure(duration, true));
        wait_for_exposure_to_finish(*driver);
        REQUIRE(driver->get_image_ready());
        CHECK(fake.choice_write_history["shutterspeed2"].back() == speed);
    }
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an exposure of exactly the longest native speed takes no bulb",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());  // native speeds up to 30 s and a bulb toggle
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    run_bulb_on_fake_clock(fake, clock);  // a wrong bulb path ends on the fake clock too

    driver->start_exposure(30.0, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready());
    CHECK(fake.bulb_toggle_history.empty());
    CHECK(fake.choice_write_history["shutterspeed2"].back() == "30");
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a bulb toggle body whose shutter list is only auto refuses a short exposure",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_bulb_camera();
    cam.choices["shutterspeed2"] = {"auto"};
    cam.choice_value["shutterspeed2"] = "auto";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    require_alpaca_error([&] { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::InvalidOperation);
    wait_for_exposure_to_finish(*driver);
    CHECK(fake.bulb_toggle_history.empty());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a bulb toggle body whose shutter list is only bulb writes the bulb choice",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    run_bulb_on_fake_clock(fake, clock);
    auto cam = make_bulb_camera();
    cam.choices["shutterspeed2"] = {"bulb"};
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);

    driver->start_exposure(0.05, true);
    wait_for_exposure_to_finish(*driver);
    CHECK(driver->get_image_ready());
    CHECK(fake.choice_write_history["shutterspeed2"] == std::vector<std::string>{"bulb"});
    CHECK(fake.bulb_toggle_history == std::vector<bool>{true, false});
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - PercentCompleted runs from the bulb shutter open",
          "[gphoto][camera][unit][fakesdk][taskclock]") {
    reset_gphoto_sensor_cache();
    alpacacore::test::FakeTaskClock clock;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_bulb_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder, clock);
    driver->set_connected(true);
    std::vector<double> percent_in_hold;
    fake.skip_sleeps = true;
    fake.before_call = [&](const std::string& name) {
        if (name == "drain_events") {
            clock.advance(std::chrono::milliseconds(100));
            percent_in_hold.push_back(driver->get_percent_completed());
        }
        if (name == "poll_bulb_file_and_download") clock.advance(std::chrono::seconds(1));
    };

    driver->start_exposure(0.2, true);  // over the 1/50 s native ceiling: the bulb path
    await_exposure_worker(*driver);
    REQUIRE(driver->get_image_ready());
    REQUIRE_FALSE(percent_in_hold.empty());
    CHECK(percent_in_hold.front() == Catch::Approx(50.0));  // 100 ms of the requested 200 ms
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - an AbortExposure while StartExposure reads the mirror lock-up state runs no exposure",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    const int captures = count_calls(fake, "capture_and_download");
    alpacacore::test::Latch held;
    std::atomic<bool> armed{true};
    fake.before_call = [&](const std::string& name) {
        if (name == "has_widget" && fake.current_widget == "mirrorlock" && armed.exchange(false)) held.block();
    };

    int start_code = -1;
    std::thread starter(
        [&] { start_code = alpacacore::test::worker_code_of([&] { driver->start_exposure(0.01, true); }); });
    REQUIRE(held.wait_entered());
    driver->abort_exposure();  // between the start's reservation and Exposing
    held.release();
    starter.join();
    wait_for_exposure_to_finish(*driver);

    CHECK(start_code == 0);
    CHECK(count_calls(fake, "capture_and_download") == captures);
    CHECK(driver->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a direct reconnect after the camera left the bus clears the failed exposure",
          "[gphoto][camera][unit][fakesdk][canon]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_canon_camera();
    cam.choices["shutterspeed2"] = {"bulb"};  // B mode: the press is the first call of the exposure
    cam.choice_value["shutterspeed2"] = "bulb";
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    std::atomic<bool> armed{true};
    fake.before_call = [&](const std::string& name) {
        if (armed.load() && name == "set_choice_value") {
            throw alpacacore::vendor::gphoto::GPhotoDeviceGoneException("Failed to set eosremoterelease = Press Full",
                                                                        alpacacore::AlpacaError::DriverException);
        }
    };
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE_FALSE(driver->get_connected());

    armed.store(false);
    driver->set_connected(true);  // no Disconnect first
    REQUIRE(driver->get_connected());
    CHECK_NOTHROW((void)driver->get_image_ready());
    CHECK_FALSE(driver->get_image_ready());
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a sync Disconnect while a connect task is queued tears the camera down at once",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == kConnectTaskEntry) held.block();
                                       });
    driver->connect();  // a no-op connect task on a connected camera
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    const bool connected_on_return = driver->get_connected();
    const int closes_on_return = fake.close_count;
    held.release();
    CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));

    CHECK_FALSE(connected_on_return);
    CHECK(closes_on_return == 1);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.open_count == 1);
}

TEST_CASE("GPhoto camera fake - a Disconnect recorded against a connect task is applied",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == kConnectTaskEntry) held.block();
                                       });
    SECTION("a connect task from disconnected does not open the camera") {
        driver->connect();
        REQUIRE(held.wait_entered());
        driver->set_connected(false);  // recorded against the queued connect
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.open_count == 0);
    }
    SECTION("a no-op connect task on a connected camera leaves it to the task's tail") {
        driver->set_connected(true);
        driver->connect();
        REQUIRE(held.wait_entered());
        driver->disconnect();  // async: recorded against the queued connect
        held.release();
        CHECK(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
        CHECK_FALSE(driver->get_connected());
        CHECK(fake.close_count == 1);
    }
}

TEST_CASE("GPhoto camera fake - a cached connect reads no mirror lock-up state",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    // Its own cache file: a sibling process's rewrite of the shared one can drop the line this case wrote.
    ScopedWorkingDir cwd;
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", "0"));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);  // primes and caches the geometry
    driver->set_connected(false);
    const int reads = count_calls(fake, "get_text_value");

    driver->set_connected(true);
    CHECK(count_calls(fake, "get_text_value") == reads);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a mirror lock-up word reads as on only for on, true or yes",
          "[gphoto][camera][unit][fakesdk][mlu]") {
    const std::pair<const char*, bool> words[] = {{"Off", true}, {"True", false}, {"Yes", false}};
    const auto& [text, primes] = words[GENERATE(range(0, 3))];
    CAPTURE(text);
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_mlu_camera("mirrorlock", text));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    // Mirror lock-up on skips the connect's priming capture.
    CHECK(count_calls(fake, "capture_and_download") == (primes ? 1 : 0));
    driver->set_connected(false);
}

TEST_CASE(
    "GPhoto camera fake - the priming capture sets the fastest native speed, and no speed without a shutter widget",
    "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    SECTION("native speeds") {
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
        driver->set_connected(true);
        CHECK(fake.choice_write_history["shutterspeed2"] == std::vector<std::string>{"1/4000"});
        driver->set_connected(false);
    }
    SECTION("no shutter widget") {
        for (const char* name : {"shutterspeed2", "shutterspeed", "eos-shutterspeed"}) {
            cam.choices.erase(name);
            cam.choice_value.erase(name);
        }
        fake.cameras.push_back(cam);
        FakeRawDecoder decoder;
        auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
        driver->set_connected(true);
        CHECK(decoder.decode_call_count.load() == 1);  // the priming capture ran
        CHECK(fake.choice_write_history.count("") == 0);
        driver->set_connected(false);
    }
}

TEST_CASE("GPhoto camera fake - the RAW format pick tries the next widget and warns when no widget has RAW",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    auto cam = make_camera();
    cam.choices["imageformat"] = {"JPEG Fine"};
    int warnings = 0;
    SECTION("the second widget lists RAW") {
        cam.choices["imagequality"] = {"JPEG Normal", "RAW"};
        cam.choice_value["imagequality"] = "JPEG Normal";
        warnings = 0;
    }
    SECTION("no widget lists RAW") { warnings = 1; }
    fake.cameras.push_back(cam);
    FakeRawDecoder decoder;
    GPhotoWarnCapture warns;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(fake.choice_write_history.count("imageformat") == 0);
    CHECK(fake.choice_write_history["imagequality"] ==
          (warnings == 0 ? std::vector<std::string>{"RAW"} : std::vector<std::string>{}));
    CHECK(warns.count_containing("No RAW image-quality choice") == warnings);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - the geometry getters raise until the first frame sets it",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    fake.throw_from.insert("capture_and_download");  // the priming capture fails: the geometry stays unknown
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::vector<std::pair<const char*, std::function<void()>>> getters = {
        {"CameraXSize", [&] { (void)driver->get_camera_x_size(); }},
        {"CameraYSize", [&] { (void)driver->get_camera_y_size(); }},
        {"NumX", [&] { (void)driver->get_num_x(); }},
        {"NumY", [&] { (void)driver->get_num_y(); }},
        {"StartX", [&] { (void)driver->get_start_x(); }},
        {"StartY", [&] { (void)driver->get_start_y(); }},
        {"MaxADU", [&] { (void)driver->get_max_adu(); }},
        {"SensorType", [&] { (void)driver->get_sensor_type(); }},
        {"BayerOffsetX", [&] { (void)driver->get_bayer_offset_x(); }},
        {"BayerOffsetY", [&] { (void)driver->get_bayer_offset_y(); }},
    };
    for (const auto& [name, read] : getters) {
        INFO(name);
        CHECK(alpacacore::test::error_code_of(read) == alpacacore::AlpacaError::InvalidOperation);
    }

    fake.throw_from.clear();
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_camera_x_size() == 8);
    CHECK(driver->get_num_x() == 8);
    CHECK(driver->get_num_y() == 6);
    const auto image = driver->get_image_array();
    CHECK(image.width == 8);
    CHECK(image.height == 6);
    for (const auto& [name, read] : getters) {
        INFO(name);
        CHECK(alpacacore::test::error_code_of(read) == 0);
    }
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a subframe set before the geometry is known survives the first frame",
          "[gphoto][camera][unit][fakesdk][issue3911]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;  // an 8x6 frame
    const auto& frame = decoder.canned_frame;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    fake.throw_from.insert("capture_and_download");  // the priming capture fails: the geometry stays unknown
    driver->set_connected(true);
    fake.throw_from.clear();

    // NumX is left unset: it covers the rest of the sensor from StartX.
    driver->set_start_x(3);
    driver->set_start_y(1);
    driver->set_num_y(2);
    CHECK(driver->get_start_x() == 3);
    CHECK(driver->get_num_y() == 2);
    require_alpaca_error([&] { (void)driver->get_num_x(); }, alpacacore::AlpacaError::InvalidOperation);

    std::vector<std::int32_t> expected;
    for (int row = 1; row < 3; ++row) {
        const auto begin = frame.pixels.begin() + static_cast<std::ptrdiff_t>(row) * frame.width;
        expected.insert(expected.end(), begin + 3, begin + 8);
    }
    for (int exposure = 0; exposure < 2; ++exposure) {
        CAPTURE(exposure);
        driver->start_exposure(0.01, true);
        wait_for_exposure_to_finish(*driver);
        REQUIRE(driver->get_image_ready());
        const auto image = driver->get_image_array();
        CHECK(image.width == 5);
        CHECK(image.height == 2);
        CHECK((image.data == expected));
        CHECK(driver->get_start_x() == 3);
        CHECK(driver->get_start_y() == 1);
        CHECK(driver->get_num_x() == 5);
        CHECK(driver->get_num_y() == 2);
    }

    // A reconnect starts from the full sensor again.
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_start_x() == 0);
    CHECK(driver->get_num_x() == 8);
    CHECK(driver->get_num_y() == 6);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - NumY left unset covers the rest of the sensor from StartY",
          "[gphoto][camera][unit][fakesdk][issue3911]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;  // an 8x6 frame
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    fake.throw_from.insert("capture_and_download");  // the priming capture fails: the geometry stays unknown
    driver->set_connected(true);
    fake.throw_from.clear();

    driver->set_start_y(2);
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE(driver->get_image_ready());
    CHECK(driver->get_num_x() == 8);
    CHECK(driver->get_num_y() == 4);
    CHECK(driver->get_image_array().height == 4);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a reconnect forgets the last frame's sensor temperature",
          "[gphoto][camera][unit][fakesdk]") {
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;
    decoder.canned_frame.sensor_temperature = 31.5;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE(driver->get_ccd_temperature() == 31.5);

    driver->set_connected(false);
    driver->set_connected(true);  // the cached geometry: no frame decodes
    require_alpaca_error([&] { (void)driver->get_ccd_temperature(); }, alpacacore::AlpacaError::PropertyNotImplemented);
    driver->set_connected(false);
}

TEST_CASE("GPhoto camera fake - a software ROI clamps to a frame smaller than the sensor and crops one axis alone",
          "[gphoto][camera][unit][fakesdk]") {
    struct RoiCase {
        int start_x, num_x, start_y, num_y, frame_width, frame_height, width, height;
        std::vector<std::int32_t> data;
    };
    const RoiCase cases[] = {
        {2, 6, 0, 6, 4, 6, 2, 6, {2, 3, 6, 7, 10, 11, 14, 15, 18, 19, 22, 23}},  // NumX past a narrower frame
        {6, 1, 0, 6, 4, 6, 1, 6, {3, 7, 11, 15, 19, 23}},                        // StartX past a narrower frame
        {0, 8, 1, 5, 8, 3, 8, 2, {8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23}},  // NumY, shorter
        {0, 8, 5, 1, 8, 3, 8, 1, {16, 17, 18, 19, 20, 21, 22, 23}},                                // StartY, shorter
        {0, 4, 0, 6, 8, 6, 4, 6, {0,  1,  2,  3,  8,  9,  10, 11, 16, 17, 18, 19,
                                  24, 25, 26, 27, 32, 33, 34, 35, 40, 41, 42, 43}},
        {0, 8, 0, 3, 8, 6, 8, 3, {0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11,
                                  12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23}},
    };
    const int which = GENERATE(range(0, 6));
    CAPTURE(which);
    const auto& c = cases[which];
    reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_camera());
    FakeRawDecoder decoder;  // primes an 8x6 sensor
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    driver->set_start_x(c.start_x);
    driver->set_num_x(c.num_x);
    driver->set_start_y(c.start_y);
    driver->set_num_y(c.num_y);
    decoder.canned_frame = ramp_frame(c.frame_width, c.frame_height);  // a smaller frame, as an S-RAW mode gives

    driver->start_exposure(0.01, true);
    wait_for_exposure_to_finish(*driver);
    REQUIRE(driver->get_image_ready());
    const auto image = driver->get_image_array();
    CHECK(image.width == c.width);
    CHECK(image.height == c.height);
    CHECK(image.data == c.data);
    driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("GPhoto Camera Driver - the test seams refuse another vendor's driver",
          "[gphoto][camera][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_camera(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::gphoto::seams_for_testing(*other), std::bad_cast);
}
#endif
