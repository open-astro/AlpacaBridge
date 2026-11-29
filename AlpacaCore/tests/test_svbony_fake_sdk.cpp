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
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>
#include <alpacacore/vendor/svbony/svbony_frame_validation.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <iterator>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "camera_percent_cooler_checks.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_svbony_sdk.h"
#include "fake_task_clock.h"

namespace {

using namespace std::chrono_literals;

void wait_until_ready(alpacacore::CameraDriver& camera) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
        if (camera.get_image_ready()) return;
        std::this_thread::yield();
    }
    FAIL("SVBONY exposure did not become ready");
}

void wait_for_driver_exception(alpacacore::CameraDriver& camera, std::string_view expected_message) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
        try {
            static_cast<void>(camera.get_image_ready());
        } catch (const alpacacore::AlpacaException& ex) {
            REQUIRE(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find(expected_message) != std::string::npos);
            return;
        }
        std::this_thread::yield();
    }
    FAIL("SVBONY exposure failure was not published");
}

// The exposure body retries the capture stop only after its held read returns, and
// clears the unconfirmed-stop refusal after that; the fake's read counter moves
// before either, so a check right after it can still see the refusal. The kept
// message stays on ImageReady until the next StartExposure (decision 0020 rule 3),
// so this waits until a StartExposure is accepted, which it is once the body's own
// stop has cleared the refusal.
void wait_until_stop_confirmed(alpacacore::CameraDriver& camera) {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
        try {
            camera.start_exposure(0.001, true);
            return;
        } catch (const alpacacore::AlpacaException& ex) {
            if (std::string(ex.what()).find("capture stop was not confirmed") == std::string::npos) throw;
        }
        std::this_thread::sleep_for(1ms);  // real time: the body's stop runs on its own thread
    }
    FAIL("SVBONY capture stop was never confirmed");
}

void require_array_failure(alpacacore::CameraDriver& camera) {
    try {
        static_cast<void>(camera.get_image_array());
        FAIL("ImageArray should report the failed exposure");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
    }
}

using alpacacore::test::require_alpaca_error;

std::unique_ptr<alpacacore::CameraDriver> connected_camera(alpacacore::test::FakeSVBSDK& sdk) {
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    return camera;
}

std::unique_ptr<alpacacore::CameraDriver> connected_camera_on_clock(alpacacore::test::FakeSVBSDK& sdk,
                                                                    alpacacore::test::FakeTaskClock& clock) {
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk, clock);
    camera->set_connected(true);
    REQUIRE(camera->get_connected());
    return camera;
}

struct ReleaseVideoDataOnExit {
    alpacacore::test::FakeSVBSDK& sdk;
    ~ReleaseVideoDataOnExit() { sdk.release_video_data(); }
};

void require_metadata_unset(alpacacore::CameraDriver& camera, int error = alpacacore::AlpacaError::InvalidOperation) {
    require_alpaca_error([&] { static_cast<void>(camera.get_last_exposure_duration()); }, error);
    require_alpaca_error([&] { static_cast<void>(camera.get_last_exposure_start_time()); }, error);
}

// Release before the driver joins its worker, even if an assertion fails.
struct ReleaseSetupOnExit {
    std::promise<void>& release;
    bool released{false};
    void release_now() {
        release.set_value();
        released = true;
    }
    ~ReleaseSetupOnExit() {
        if (!released) release.set_value();
    }
};

}  // namespace

TEST_CASE("FakeSVBSDK - idle stop preserves next capture read hold", "[svbony][unit][fake-sdk]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.open_camera(17);
    std::vector<std::uint8_t> buffer(16 * 8 * 2);
    sdk.start_video_capture(17);
    REQUIRE(sdk.get_video_data(17, buffer.data(), static_cast<long>(buffer.size()), 500) ==
            alpacacore::vendor::svbony::SVBVideoDataResult::Frame);
    sdk.stop_video_capture(17);

    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    sdk.stop_video_capture(17);  // StartExposure reaps the previous, already stopped capture's worker.
    sdk.start_video_capture(17);
    auto read = std::async(std::launch::async, [&] {
        return sdk.get_video_data(17, buffer.data(), static_cast<long>(buffer.size()), 500);
    });
    ReleaseVideoDataOnExit release{sdk};
    REQUIRE(sdk.wait_for_video_data(2s));
    CHECK(read.wait_for(0s) == std::future_status::timeout);
    sdk.release_video_data();
    REQUIRE(read.wait_for(2s) == std::future_status::ready);
    CHECK(read.get() == alpacacore::vendor::svbony::SVBVideoDataResult::Frame);
    sdk.stop_video_capture(17);
    sdk.close_camera(17);
}

TEST_CASE("FakeSVBSDK - on a timing clock a frame comes only after the exposure and a pulse guide blocks",
          "[svbony][unit][fake-sdk]") {
    // #2693: the ConformU host's model. SVBGetVideoData reports Timeout until the Exposure value has passed since
    // the capture started, and SVBPulseGuide returns only after the pulse.
    using alpacacore::vendor::svbony::SVBVideoDataResult;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    sdk.set_timing_clock(&clock);
    sdk.open_camera(17);
    sdk.set_control_value(17, alpacacore::vendor::svbony::SVBControlType::Exposure, 2'000'000, false);  // us
    std::vector<std::uint8_t> buffer(16 * 8 * 2);
    sdk.start_video_capture(17);
    const auto read = [&] {
        return std::async(std::launch::async,
                          [&] { return sdk.get_video_data(17, buffer.data(), static_cast<long>(buffer.size()), 500); });
    };

    auto early = read();  // its 500 ms wait ends 1.5 s before the exposure does
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    clock.advance(500ms);
    CHECK(early.get() == SVBVideoDataResult::Timeout);

    clock.advance(1499ms);
    auto across = read();  // the exposure ends 1 ms into this read's wait
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    CHECK(across.wait_for(0s) == std::future_status::timeout);
    clock.advance(1ms);
    CHECK(across.get() == SVBVideoDataResult::Frame);
    sdk.stop_video_capture(17);

    auto guide = std::async(std::launch::async,
                            [&] { sdk.pulse_guide(17, alpacacore::vendor::svbony::SVBGuideDirection::North, 300); });
    REQUIRE(clock.wait_for_waiters(1, 2000ms));
    clock.advance(299ms);
    CHECK(guide.wait_for(0s) == std::future_status::timeout);
    clock.advance(1ms);
    REQUIRE(guide.wait_for(2s) == std::future_status::ready);
    guide.get();
    sdk.close_camera(17);
}

TEST_CASE("FakeSVBSDK - the sensor temperature its caps list reads", "[svbony][unit][fake-sdk]") {
    // #2693: SVBGetControlCaps lists CurrentTemperature, so SVBGetControlValue answers it (0.1 C units).
    alpacacore::test::FakeSVBSDK sdk;
    sdk.open_camera(17);
    long value = 0;
    bool is_auto = true;
    REQUIRE(sdk.get_control_value(17, alpacacore::vendor::svbony::SVBControlType::CurrentTemperature, value, is_auto));
    CHECK(value == 250);
    CHECK_FALSE(is_auto);
    sdk.close_camera(17);
}

// #2890: the knobs the driver coverage cases script, each at the fake's own seam.
TEST_CASE("FakeSVBSDK - edited camera and caps, a refused value read, raw throws and the SDK version",
          "[svbony][unit][fake-sdk]") {
    using alpacacore::vendor::svbony::SVBBayerPattern;
    using alpacacore::vendor::svbony::SVBControlType;
    alpacacore::test::FakeSVBSDK sdk;
    sdk.edit_camera([](auto& camera) { camera.bayer_pattern = SVBBayerPattern::GB; });
    sdk.edit_controls([](auto& caps) { caps.pop_back(); });  // drops CurrentTemperature
    REQUIRE(sdk.enumerate_cameras().front().bayer_pattern == SVBBayerPattern::GB);
    sdk.open_camera(17);
    CHECK(sdk.get_control_caps(17).size() == 4);

    long value = 0;
    bool is_auto = false;
    sdk.refuse_next_value_read();
    CHECK_FALSE(sdk.get_control_value(17, SVBControlType::Gain, value, is_auto));
    CHECK(sdk.get_control_value(17, SVBControlType::Gain, value, is_auto));  // one-shot
    CHECK(value == 10);

    sdk.throw_next("get_serial_number", [] { throw std::runtime_error("not an AlpacaException"); });
    sdk.throw_next("get_serial_number", [] { throw 7; });
    CHECK_THROWS_AS(sdk.get_serial_number(17), std::runtime_error);
    CHECK_THROWS_AS(sdk.get_serial_number(17), int);
    CHECK(sdk.get_serial_number(17) == "fake-17");  // both one-shot

    sdk.set_sdk_version("");
    CHECK(sdk.get_sdk_version().empty());
    sdk.close_camera(17);
}

TEST_CASE("SVBONY Camera - metadata stays unset until the first accepted frame", "[svbony][camera][unit][metadata]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk, clock);
    require_metadata_unset(*camera, alpacacore::AlpacaError::NotConnected);
    camera->set_connected(true);
    require_metadata_unset(*camera);

    SECTION("first frame pending then cancelled or timed out") {
        sdk.set_max_read_wait(5s);
        sdk.block_video_data();
        ReleaseVideoDataOnExit release{sdk};
        camera->start_exposure(0.01, true);
        REQUIRE(sdk.wait_for_video_data(2s));
        require_metadata_unset(*camera);
        CHECK_FALSE(camera->get_image_ready());
        SECTION("watchdog rejects the late frame") {
            clock.advance(16s);
            wait_for_driver_exception(*camera, "did not complete before its deadline");
            require_metadata_unset(*camera);
        }
        SECTION("abort while the read is held") {
            CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
        }
        camera->abort_exposure();
        require_metadata_unset(*camera);
    }
    SECTION("capture start failed") {
        sdk.fail_next_capture_start();
        camera->start_exposure(0.01, true);
        wait_for_driver_exception(*camera, "start_video_capture");
        require_metadata_unset(*camera);
    }
    SECTION("invalid frame metadata") {
        sdk.return_roi({0, 0, 0, 8, 1});
        camera->start_exposure(0.01, true);
        wait_for_driver_exception(*camera, "invalid ROI metadata");
        require_metadata_unset(*camera);
    }
    SECTION("successful bias uses the programmed minimum") {
        camera->start_exposure(0.0, false);
        wait_until_ready(*camera);
        CHECK(camera->get_last_exposure_duration() == 0.000001);
    }
}

TEST_CASE("SVBONY Camera - pending failed and cancelled frames preserve successful metadata",
          "[svbony][camera][unit][metadata]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera_on_clock(sdk, clock);
    camera->start_exposure(0.0010004, true);
    wait_until_ready(*camera);
    const auto start_a = camera->get_last_exposure_start_time();
    const auto require_a = [&] {
        CHECK(camera->get_last_exposure_duration() == 0.001);
        CHECK(camera->get_last_exposure_start_time() == start_a);
    };
    require_a();
    camera->set_connected(true);
    require_a();

    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    const auto before_b = std::chrono::system_clock::now();
    camera->start_exposure(0.02, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    require_a();
    CHECK_FALSE(camera->get_image_ready());
    require_alpaca_error([&] { camera->get_image_array(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->start_exposure(-1, true); }, alpacacore::AlpacaError::InvalidValue);
    require_a();

    SECTION("B succeeds and replaces both fields") {
        const auto before_release = std::chrono::system_clock::now();
        sdk.release_video_data();
        wait_until_ready(*camera);
        CHECK(camera->get_last_exposure_duration() == 0.02);
        CHECK(camera->get_last_exposure_start_time() >= before_b);
        CHECK(camera->get_last_exposure_start_time() <= before_release);
    }
    SECTION("B fails without returning A pixels") {
        sdk.fail_next_held_read();
        sdk.release_video_data();
        wait_for_driver_exception(*camera, "late SVBONY read failure");
        require_a();
        require_array_failure(*camera);
    }
    SECTION("B is aborted") {
        camera->abort_exposure();
        require_a();
        CHECK_FALSE(camera->get_image_ready());
        require_alpaca_error([&] { camera->get_image_array(); }, alpacacore::AlpacaError::InvalidOperation);
    }
    SECTION("late B cannot publish after the watchdog") {
        clock.advance(16s);
        wait_for_driver_exception(*camera, "did not complete before its deadline");
        // Nothing is exposing, so the abort is a no-op and the kept failure stays (decision 0020 rule 3).
        camera->abort_exposure();
        require_a();
        require_alpaca_error([&] { static_cast<void>(camera->get_image_ready()); },
                             alpacacore::AlpacaError::DriverException);
    }
    SECTION("disconnect joins B and clears the session") {
        camera->set_connected(false);
        require_metadata_unset(*camera, alpacacore::AlpacaError::NotConnected);
        camera->set_connected(true);
        require_metadata_unset(*camera);
        CHECK_FALSE(camera->get_image_ready());
    }
    // Decision 0020 rule 2: a StartExposure while B is exposing is refused, and B goes on to publish.
    SECTION("a StartExposure during B is refused and B publishes") {
        require_alpaca_error([&] { camera->start_exposure(0.03, true); }, alpacacore::AlpacaError::InvalidOperation);
        require_a();
        sdk.release_video_data();
        wait_until_ready(*camera);
        CHECK(camera->get_last_exposure_duration() == 0.02);
        CHECK(camera->get_last_exposure_start_time() >= before_b);
    }
}

TEST_CASE("SVBONY Camera - deferred setup is excluded from acquisition timing",
          "[svbony][camera][unit][metadata][taskclock]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    std::promise<void> setup_entered;
    std::promise<void> release_setup;
    auto entered = setup_entered.get_future();
    auto released = release_setup.get_future();
    auto camera = connected_camera_on_clock(sdk, clock);
    camera->set_fast_readout(true);
    camera->set_num_x(8);
    std::chrono::system_clock::time_point start_call;
    sdk.before_call = [&](const std::string& method) {
        if (method == "set_control_value.FrameSpeedMode") {
            setup_entered.set_value();
            if (released.wait_for(5s) != std::future_status::ready)
                throw alpacacore::AlpacaException("setup gate timed out", alpacacore::AlpacaError::DriverException);
        }
        if (method == "start_video_capture") start_call = std::chrono::system_clock::now();
    };
    ReleaseSetupOnExit release{release_setup};
    sdk.set_max_read_wait(5s);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release_read{sdk};
    camera->start_exposure(1.0000004, true);
    REQUIRE(entered.wait_for(2s) == std::future_status::ready);
    clock.advance(2s);
    CHECK(camera->get_percent_completed() == 0.0);
    require_metadata_unset(*camera);
    const auto setup_release_time = std::chrono::system_clock::now();
    release.release_now();
    REQUIRE(sdk.wait_for_video_data(2s));
    CHECK(camera->get_percent_completed() == 0.0);
    clock.advance(500ms);
    CHECK(camera->get_percent_completed() == 50.0);
    require_metadata_unset(*camera);
    sdk.release_video_data();
    wait_until_ready(*camera);
    CHECK(camera->get_last_exposure_duration() == 1.0);
    CHECK(camera->get_last_exposure_start_time() >= setup_release_time);
    CHECK(camera->get_last_exposure_start_time() <= start_call);
    CHECK(camera->get_image_array().width == 8);
}

TEST_CASE("SVBONY Camera - ImageArray while the frame is read is asked too early", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    // Issue #1167: an exposure was taken but its frame is not in yet. The ICameraV4 InvalidOperation
    // is logged at DEBUG.
    bool thrown = false;
    try {
        static_cast<void>(camera->get_image_array());
    } catch (const alpacacore::AlpacaException& ex) {
        thrown = true;
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
        CHECK(ex.is_asked_too_early());
    }
    CHECK(thrown);

    sdk.release_video_data();
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
    camera->set_connected(false);
}

TEST_CASE("SVBONY Camera - fake SDK publishes a complete frame", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto image = camera->get_image_array();

    CHECK(image.rank == 2);
    CHECK(image.width == 16);
    CHECK(image.height == 8);
    REQUIRE(image.data.size() == 128);
    CHECK(image.data[0] == 256);
    CHECK(image.data[1] == 770);
    CHECK(sdk.open_count() == 1);
    const auto events = sdk.events();
    const auto event_index = [&events](const std::string& event) {
        return static_cast<std::size_t>(std::distance(events.begin(), std::find(events.begin(), events.end(), event)));
    };
    CHECK(event_index("get_roi_format") < event_index("get_output_image_type"));
    CHECK(event_index("get_output_image_type") < event_index("start_video_capture"));
    CHECK(event_index("start_video_capture") < event_index("get_video_data"));
}

TEST_CASE("SVBONY Camera - transient frame-read failure is retried", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.timeout_next_video_data();
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(sdk.call_count("get_video_data") == 2);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - frame reads use a finite SDK wait", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(sdk.last_video_wait_ms() == 500);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - aligned ROI is cropped to the requested shape", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    camera->set_num_x(9);
    camera->set_num_y(5);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto image = camera->get_image_array();

    CHECK(image.rank == 2);
    CHECK(image.width == 9);
    CHECK(image.height == 5);
    REQUIRE(image.data.size() == 45);
    CHECK(image.data[8] == 0x1110);
    CHECK(image.data[9] == 0x2120);
}

TEST_CASE("SVBONY Camera - RGB24 channels are reordered for Alpaca", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.set_supported_formats({alpacacore::vendor::svbony::SVBImageType::Rgb24});
    std::vector<std::uint8_t> frame(16 * 8 * 3);
    for (std::size_t i = 0; i < frame.size(); ++i) frame[i] = static_cast<std::uint8_t>(i);
    sdk.set_frame_data(std::move(frame));
    auto camera = connected_camera(sdk);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto image = camera->get_image_array();

    CHECK(image.rank == 3);
    CHECK(image.width == 16);
    CHECK(image.height == 8);
    REQUIRE(image.data.size() == 16 * 8 * 3);
    CHECK(image.data[0] == 2);
    CHECK(image.data[1] == 1);
    CHECK(image.data[2] == 0);
}

TEST_CASE("SVBONY Camera - connect selects only supported default formats", "[svbony][camera][unit]") {
    using alpacacore::vendor::svbony::SVBImageType;

    SECTION("Y-only format list chooses Y16") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({SVBImageType::Y8, SVBImageType::Y16});
        auto camera = connected_camera(sdk);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Y16);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }

    SECTION("color RAW16 preserves the full Bayer frame when supported") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({SVBImageType::Raw16, SVBImageType::Rgb24});
        auto camera = connected_camera(sdk);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Raw16);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }

    SECTION("Y16 is preferred over RGB24 for a monochrome sensor") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_color_sensor(false);
        sdk.set_supported_formats({SVBImageType::Y16, SVBImageType::Rgb24});
        auto camera = connected_camera(sdk);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Y16);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }

    SECTION("color RAW8 is preferred over Y16") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({SVBImageType::Raw8, SVBImageType::Y16});
        auto camera = connected_camera(sdk);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Raw8);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }

    SECTION("color RGB24 is preferred over Y16 when RAW output is unavailable") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({SVBImageType::Rgb24, SVBImageType::Y16});
        auto camera = connected_camera(sdk);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Rgb24);
        camera->set_connected(false);
        CHECK(sdk.open_count() == 0);
    }

    SECTION("empty formats refuse connect and balance SDK open") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({});
        auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
        try {
            camera->set_connected(true);
            FAIL("Connect should reject an empty supported-format list");
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("verify this camera is supported") != std::string::npos);
        }
        CHECK_FALSE(camera->get_connected());
        CHECK(sdk.open_count() == 0);
    }

    SECTION("unsupported-only formats refuse connect and balance SDK open") {
        alpacacore::test::FakeSVBSDK sdk;
        sdk.set_supported_formats({SVBImageType::Rgb32});
        auto camera = alpacacore::vendor::svbony::create_svbony_camera(0, 0, sdk);
        require_alpaca_error([&] { camera->set_connected(true); }, alpacacore::AlpacaError::DriverException);
        CHECK_FALSE(camera->get_connected());
        CHECK(sdk.open_count() == 0);
    }
}

TEST_CASE("SVBONY Camera - exposure deadline watchdog reports blocked worker", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.set_max_read_wait(16s);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    const auto deadline = std::chrono::steady_clock::now() + 17s;
    bool watchdog_seen = false;
    while (std::chrono::steady_clock::now() < deadline && !watchdog_seen) {
        try {
            static_cast<void>(camera->get_image_ready());
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("did not complete before its deadline") != std::string::npos);
            watchdog_seen = true;
        }
        if (!watchdog_seen) std::this_thread::sleep_for(10ms);
    }
    REQUIRE(watchdog_seen);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    const int watchdog_writes = sdk.call_count("set_roi_format") + sdk.call_count("set_output_image_type") +
                                sdk.call_count("set_control_value");
    require_alpaca_error([&] { camera->set_num_x(15); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_num_y(7); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_bin_x(2); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_start_x(1); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_gain(30); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_offset(30); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_fast_readout(true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("set_roi_format") + sdk.call_count("set_output_image_type") +
              sdk.call_count("set_control_value") ==
          watchdog_writes);

    // Let the blocked SDK operation return late, but keep the stored failure
    // observable until the next StartExposure resets it.
    const int read_completions = sdk.completed_video_data_reads();
    const int writes_before_release = sdk.call_count("set_roi_format") + sdk.call_count("set_output_image_type") +
                                      sdk.call_count("set_control_value");
    sdk.release_video_data();
    REQUIRE(sdk.wait_for_completed_video_data(read_completions + 1, 2s));
    const auto worker_deadline = std::chrono::steady_clock::now() + 2s;
    bool worker_finished = false;
    while (std::chrono::steady_clock::now() < worker_deadline && !worker_finished) {
        try {
            camera->set_num_x(16);  // same value: probes worker completion without changing the configuration
            worker_finished = true;
        } catch (const alpacacore::AlpacaException& ex) {
            REQUIRE(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            std::this_thread::sleep_for(1ms);
        }
    }
    REQUIRE(worker_finished);
    CHECK(sdk.call_count("set_roi_format") + sdk.call_count("set_output_image_type") +
              sdk.call_count("set_control_value") ==
          writes_before_release);
    for (int attempt = 0; attempt < 3; ++attempt) {
        wait_for_driver_exception(*camera, "did not complete before its deadline");
        require_array_failure(*camera);
    }

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - late SDK failure cannot replace the watchdog result", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.set_max_read_wait(16s);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    const auto deadline = std::chrono::steady_clock::now() + 17s;
    bool watchdog_seen = false;
    while (std::chrono::steady_clock::now() < deadline && !watchdog_seen) {
        try {
            static_cast<void>(camera->get_image_ready());
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("did not complete before its deadline") != std::string::npos);
            watchdog_seen = true;
        }
        if (!watchdog_seen) std::this_thread::sleep_for(10ms);
    }
    REQUIRE(watchdog_seen);

    const int reads = sdk.completed_video_data_reads();
    sdk.fail_next_held_read();
    sdk.release_video_data();
    REQUIRE(sdk.wait_for_completed_video_data(reads + 1, 2s));
    const auto worker_deadline = std::chrono::steady_clock::now() + 2s;
    bool worker_finished = false;
    while (std::chrono::steady_clock::now() < worker_deadline && !worker_finished) {
        try {
            camera->set_num_x(16);
            worker_finished = true;
        } catch (const alpacacore::AlpacaException& ex) {
            REQUIRE(ex.error_code() == alpacacore::AlpacaError::InvalidOperation);
            std::this_thread::sleep_for(1ms);
        }
    }
    REQUIRE(worker_finished);
    wait_for_driver_exception(*camera, "did not complete before its deadline");
    require_array_failure(*camera);
}

TEST_CASE("SVBONY Camera - repeated frame timeouts fail through both readers and recover", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.timeout_video_data();
    camera->start_exposure(0.001, true);

    const auto deadline = std::chrono::steady_clock::now() + 12s;
    bool timeout_seen = false;
    while (std::chrono::steady_clock::now() < deadline && !timeout_seen) {
        try {
            static_cast<void>(camera->get_image_ready());
        } catch (const alpacacore::AlpacaException& ex) {
            CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
            CHECK(std::string(ex.what()).find("did not deliver a frame before the timeout") != std::string::npos);
            timeout_seen = true;
        }
        if (!timeout_seen) std::this_thread::sleep_for(10ms);
    }
    REQUIRE(timeout_seen);
    try {
        static_cast<void>(camera->get_image_array());
        FAIL("ImageArray should report the ordinary frame timeout");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("did not deliver a frame before the timeout") != std::string::npos);
    }
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);

    sdk.timeout_video_data(false);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - abort wakes a held read and the next frame recovers", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    camera->abort_exposure();

    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    CHECK_FALSE(camera->get_image_ready());
    const auto events = sdk.events();
    const auto stop = std::find(events.begin(), events.end(), "stop_video_capture");
    const auto read_complete = std::find(events.begin(), events.end(), "get_video_data_complete");
    REQUIRE(stop != events.end());
    REQUIRE(read_complete != events.end());
    CHECK(stop < read_complete);
    CHECK(sdk.open_count() == 1);

    sdk.release_video_data();
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - replacement exposure joins the old read before changing controls",
          "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    // Decision 0020 rule 2: a replacement while the old read is held is refused and changes no control.
    const int exposure_writes = sdk.call_count("set_control_value.Exposure");
    require_alpaca_error([&] { camera->start_exposure(0.002, true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("set_control_value.Exposure") == exposure_writes);
    sdk.release_video_data();
    wait_until_ready(*camera);
    camera->start_exposure(0.002, true);
    wait_until_ready(*camera);
    const auto events = sdk.events();
    const auto first_read_complete = std::find(events.begin(), events.end(), "get_video_data_complete");
    REQUIRE(first_read_complete != events.end());
    const auto second_exposure_write = std::find(first_read_complete + 1, events.end(), "set_control_value.Exposure");
    REQUIRE(second_exposure_write != events.end());
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - disconnect joins a held read before close and clears failure state",
          "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    camera->set_connected(false);
    CHECK(sdk.open_count() == 0);
    const auto events = sdk.events();
    const auto read_complete = std::find(events.begin(), events.end(), "get_video_data_complete");
    const auto close = std::find(events.begin(), events.end(), "close_camera");
    REQUIRE(read_complete != events.end());
    REQUIRE(close != events.end());
    CHECK(read_complete < close);

    sdk.release_video_data();
    camera->set_connected(true);
    CHECK_FALSE(camera->get_image_ready());
    require_alpaca_error([&] { static_cast<void>(camera->get_image_array()); },
                         alpacacore::AlpacaError::InvalidOperation);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
    camera->set_connected(false);
    CHECK(sdk.open_count() == 0);
}

TEST_CASE("SVBONY Camera - asynchronous disconnect joins a held read before close", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    camera->disconnect();
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline && (camera->get_connecting() || camera->get_connected())) {
        std::this_thread::sleep_for(1ms);
    }
    CHECK_FALSE(camera->get_connecting());
    CHECK_FALSE(camera->get_connected());
    CHECK(sdk.open_count() == 0);
    const auto events = sdk.events();
    const auto read_complete = std::find(events.begin(), events.end(), "get_video_data_complete");
    const auto close = std::find(events.begin(), events.end(), "close_camera");
    REQUIRE(read_complete != events.end());
    REQUIRE(close != events.end());
    CHECK(read_complete < close);

    sdk.release_video_data();
    camera->set_connected(true);
    CHECK_FALSE(camera->get_image_ready());
    require_alpaca_error([&] { static_cast<void>(camera->get_image_array()); },
                         alpacacore::AlpacaError::InvalidOperation);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
    camera->set_connected(false);
}

TEST_CASE("SVBONY Camera - abort reports stop failure and later recovers", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.fail_next("stop_video_capture");
    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);

    const int reads = sdk.completed_video_data_reads();
    sdk.release_video_data();
    REQUIRE(sdk.wait_for_completed_video_data(reads + 1, 2s));
    wait_until_stop_confirmed(*camera);  // starts the next exposure
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - persistent stop failure blocks reuse until a retry succeeds", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);

    const int reads = sdk.completed_video_data_reads();
    sdk.release_video_data();
    REQUIRE(sdk.wait_for_completed_video_data(reads + 1, 2s));
    wait_for_driver_exception(*camera, "capture stop was not confirmed");
    require_array_failure(*camera);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);  // decision 0020 rule 3
    alpacacore::test::require_percent_completed_unavailable(*camera);

    const int exposure_writes = sdk.call_count("set_control_value.Exposure");
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&] { camera->set_gain(30); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.call_count("set_control_value.Exposure") == exposure_writes);

    sdk.set_persistent_failure("stop_video_capture", false);
    camera->abort_exposure();
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - close and reopen clears an unconfirmed capture stop", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    sdk.set_persistent_failure("stop_video_capture");
    require_alpaca_error([&] { camera->abort_exposure(); }, alpacacore::AlpacaError::DriverException);
    sdk.release_video_data();
    wait_for_driver_exception(*camera, "capture stop was not confirmed");

    camera->set_connected(false);
    CHECK(sdk.open_count() == 0);
    sdk.set_persistent_failure("stop_video_capture", false);
    camera->set_connected(true);
    CHECK_FALSE(camera->get_image_ready());
    require_alpaca_error([&] { static_cast<void>(camera->get_last_exposure_duration()); },
                         alpacacore::AlpacaError::InvalidOperation);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - positive ROI readback mismatches fail before download and recover",
          "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    const auto valid_roi = sdk.get_roi_format(17);
    const int reads_before = sdk.call_count("get_video_data");

    const std::vector<alpacacore::test::FakeSVBSDK::ROI> bad_rois{
        {1, valid_roi.start_y, valid_roi.width, valid_roi.height, valid_roi.bin},
        {valid_roi.start_x, 1, valid_roi.width, valid_roi.height, valid_roi.bin},
        {valid_roi.start_x, valid_roi.start_y, valid_roi.width - 1, valid_roi.height, valid_roi.bin},
        {valid_roi.start_x, valid_roi.start_y, valid_roi.width, valid_roi.height - 1, valid_roi.bin},
        {valid_roi.start_x, valid_roi.start_y, valid_roi.width, valid_roi.height, 2},
    };
    for (const auto roi : bad_rois) {
        sdk.return_roi(roi);
        camera->start_exposure(0.001, true);
        wait_for_driver_exception(*camera, "ROI readback does not match");
        require_array_failure(*camera);
    }
    CHECK(sdk.call_count("get_video_data") == reads_before);

    // A different but otherwise supported output type is still not the type
    // requested for this exposure and must be rejected before buffer access.
    sdk.return_roi(valid_roi);
    sdk.return_image_type(alpacacore::vendor::svbony::SVBImageType::Raw8);
    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "unsupported image format");
    CHECK(sdk.call_count("get_video_data") == reads_before);

    sdk.return_image_type(alpacacore::vendor::svbony::SVBImageType::Raw16);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - invalid requested sensor bounds fail before SDK frame read", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    camera->set_start_x(16);
    const int reads_before = sdk.call_count("get_video_data");
    require_alpaca_error([&] { camera->start_exposure(0.001, true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.call_count("get_video_data") == reads_before);
}

TEST_CASE("SVBONY Camera - invalid ROI setter preserves the last image", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto previous = camera->get_image_array();

    try {
        camera->start_exposure(-1.0, true);
        FAIL("negative replacement exposure must be rejected");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(camera->get_image_array().data == previous.data);

    try {
        camera->set_num_x(0);
        FAIL("zero ROI width must be rejected");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::InvalidValue);
    }
    const auto after = camera->get_image_array();
    CHECK(after.width == previous.width);
    CHECK(after.height == previous.height);
    CHECK(after.rank == previous.rank);
    CHECK(after.data == previous.data);
}

TEST_CASE("SVBONY Camera - next exposure geometry preserves the completed image", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto previous = camera->get_image_array();

    camera->set_num_x(8);
    camera->set_num_y(4);
    camera->set_bin_x(2);
    CHECK(camera->get_image_ready());
    const auto still_previous = camera->get_image_array();
    CHECK(still_previous.width == previous.width);
    CHECK(still_previous.height == previous.height);
    CHECK(still_previous.data == previous.data);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    const auto next = camera->get_image_array();
    CHECK(next.width == 8);
    CHECK(next.height == 4);
    CHECK(next.data.size() == 32);
}

TEST_CASE("SVBONY Camera - active exposure rejects sensor writes including auto-gain disable",
          "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.set_auto(alpacacore::test::FakeSVBSDK::Control::Gain, true);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    const int writes_before = sdk.call_count("set_control_value");
    const int speed_writes_before = sdk.call_count("set_control_value.FrameSpeedMode");
    require_alpaca_error([&] { camera->set_gain(20); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_offset(20); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_num_x(8); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_num_y(4); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_start_x(1); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_start_y(1); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_bin_x(2); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_bin_y(2); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { camera->set_fast_readout(true); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(sdk.call_count("set_control_value") == writes_before);
    CHECK(sdk.call_count("set_control_value.FrameSpeedMode") == speed_writes_before);

    camera->abort_exposure();
    sdk.release_video_data();
    const int idle_writes_before = sdk.call_count("set_control_value");
    camera->set_gain(30);
    CHECK(sdk.call_count("set_control_value") == idle_writes_before + 2);
    long gain = 0;
    bool is_auto = true;
    REQUIRE(sdk.get_control_value(17, alpacacore::test::FakeSVBSDK::Control::Gain, gain, is_auto));
    CHECK(gain == 30);
    CHECK_FALSE(is_auto);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - unsupported StopExposure preserves active and completed images", "[svbony][camera][unit]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};
    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));
    const int reads_before = sdk.call_count("get_video_data");
    require_alpaca_error([&] { camera->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(sdk.call_count("get_video_data") == reads_before);
    sdk.release_video_data();
    wait_until_ready(*camera);
    const auto image = camera->get_image_array();
    require_alpaca_error([&] { camera->stop_exposure(); }, alpacacore::AlpacaError::MethodNotImplemented);
    CHECK(camera->get_image_array().data == image.data);
}

TEST_CASE("SVBONY Camera - image formats and binned sensor-edge padding", "[svbony][camera][unit]") {
    using alpacacore::test::FakeSVBSDK;
    using alpacacore::vendor::svbony::SVBImageType;

    for (const auto type :
         {SVBImageType::Raw8, SVBImageType::Raw16, SVBImageType::Y8, SVBImageType::Y16, SVBImageType::Rgb24}) {
        FakeSVBSDK sdk;
        sdk.set_supported_formats({type});
        auto camera = connected_camera(sdk);
        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        const auto image = camera->get_image_array();
        CHECK(image.width == 16);
        CHECK(image.height == 8);
        CHECK(image.rank == (type == SVBImageType::Rgb24 ? 3 : 2));
        const auto expected_sensor_type = type == SVBImageType::Rgb24 ? alpacacore::SensorType::Color
                                          : (type == SVBImageType::Raw8 || type == SVBImageType::Raw16)
                                              ? alpacacore::SensorType::RGGB
                                              : alpacacore::SensorType::Monochrome;
        CHECK(camera->get_sensor_type() == expected_sensor_type);
        const int expected_max_adu =
            type == SVBImageType::Raw8 || type == SVBImageType::Y8 || type == SVBImageType::Rgb24 ? 255 : 4095;
        CHECK(camera->get_max_adu() == expected_max_adu);
        if (type == SVBImageType::Raw8 || type == SVBImageType::Raw16) {
            CHECK(camera->get_bayer_offset_x() == 0);
            CHECK(camera->get_bayer_offset_y() == 0);
        }
        const std::size_t bpp =
            type == SVBImageType::Rgb24 ? 3 : (type == SVBImageType::Raw16 || type == SVBImageType::Y16 ? 2 : 1);
        CHECK(sdk.last_buffer_capacity() == 16U * 8U * bpp);
        CHECK(image.data.size() == 16U * 8U * (type == SVBImageType::Rgb24 ? 3U : 1U));
        CHECK(image.data[0] ==
              (type == SVBImageType::Rgb24 ? 2 : (type == SVBImageType::Raw16 || type == SVBImageType::Y16 ? 256 : 0)));
    }

    {
        FakeSVBSDK shifted_sdk;
        auto shifted = connected_camera(shifted_sdk);
        shifted->set_num_x(9);
        shifted->set_num_y(5);
        shifted->set_start_x(7);
        shifted->set_start_y(3);
        shifted->start_exposure(0.001, true);
        wait_until_ready(*shifted);
        const auto image = shifted->get_image_array();
        CHECK(image.width == 9);
        CHECK(image.height == 5);
        CHECK(image.data[0] == 0x2f2e);  // shifted SDK origin, crop starts at sensor (7,3)
        CHECK(image.data[44] == 0xbfbe);
    }

    SECTION("bin-2 full frame pads the unaligned sensor edges") {
        FakeSVBSDK sdk;
        sdk.set_sensor_size(18, 10);
        auto camera = connected_camera(sdk);
        camera->set_bin_x(2);
        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        const auto image = camera->get_image_array();
        CHECK(image.width == 9);
        CHECK(image.height == 5);
        REQUIRE(image.data.size() == 45);
        CHECK(image.data[0] == 0x0100);
        CHECK(image.data[8] == 0);
        CHECK(image.data[4 * 9] == 0);
        CHECK(sdk.last_buffer_capacity() == 8U * 4U * 2U);
        const auto roi = sdk.get_roi_format(17);
        CHECK(roi.start_x == 0);
        CHECK(roi.start_y == 0);
        CHECK(roi.width == 8);
        CHECK(roi.height == 4);
    }

    SECTION("shifted bin-2 crop stays inside the sensor") {
        FakeSVBSDK sdk;
        sdk.set_sensor_size(18, 10);
        auto camera = connected_camera(sdk);
        camera->set_bin_x(2);
        camera->set_num_x(7);
        camera->set_num_y(3);
        camera->set_start_x(2);
        camera->set_start_y(2);
        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        const auto image = camera->get_image_array();
        REQUIRE(image.data.size() == 21);
        CHECK(image.data[0] == 0x1312);
        CHECK(image.data[20] == 0x3f3e);
        const auto roi = sdk.get_roi_format(17);
        CHECK(roi.start_x == 1);
        CHECK(roi.start_y == 1);
        CHECK(roi.width == 8);
        CHECK(roi.height == 4);
    }
}

TEST_CASE("SVBONY Camera - fatal frame-read failure is not retried and recovers", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.fail_next("get_video_data");

    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "scripted one-shot SVBONY failure: get_video_data");
    require_array_failure(*camera);
    CHECK(sdk.call_count("get_video_data") == 1);

    camera->set_connected(false);
    camera->set_connected(true);
    CHECK_FALSE(camera->get_image_ready());
    require_alpaca_error([&] { static_cast<void>(camera->get_image_array()); },
                         alpacacore::AlpacaError::InvalidOperation);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - failed deferred configuration is retried", "[svbony][camera][unit]") {
    SECTION("ROI write") {
        alpacacore::test::FakeSVBSDK sdk;
        auto camera = connected_camera(sdk);
        camera->set_num_x(8);
        const auto initial_roi_writes = sdk.call_count("set_roi_format");
        const int writes_before = sdk.call_count("set_roi_format");
        sdk.fail_next("set_roi_format");

        camera->start_exposure(0.001, true);
        wait_for_driver_exception(*camera, "set_roi_format");
        CHECK(sdk.call_count("set_roi_format") == writes_before + 1);

        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        CHECK(sdk.call_count("set_roi_format") == writes_before + 2);
        CHECK(sdk.get_roi_format(17).width == 8);
        CHECK(initial_roi_writes == writes_before);
    }

    SECTION("output image type failure retries the incomplete ROI configuration") {
        using alpacacore::vendor::svbony::SVBImageType;
        alpacacore::test::FakeSVBSDK sdk;
        auto camera = connected_camera(sdk);
        camera->set_num_x(8);
        camera->set_fast_readout(true);
        const int output_type_writes_before = sdk.call_count("set_output_image_type");
        const int roi_writes_before = sdk.call_count("set_roi_format");
        sdk.fail_next("set_output_image_type");
        camera->start_exposure(0.001, true);
        wait_for_driver_exception(*camera, "set_output_image_type");
        CHECK(sdk.call_count("set_roi_format") == roi_writes_before + 1);
        CHECK(sdk.call_count("set_output_image_type") == output_type_writes_before + 1);

        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        CHECK(sdk.get_roi_format(17).width == 8);
        CHECK(sdk.call_count("set_roi_format") == roi_writes_before + 2);
        CHECK(sdk.call_count("set_output_image_type") == output_type_writes_before + 2);
        CHECK(sdk.get_output_image_type(17) == SVBImageType::Raw16);
    }

    SECTION("FrameSpeedMode write") {
        alpacacore::test::FakeSVBSDK sdk;
        auto camera = connected_camera(sdk);
        camera->set_fast_readout(true);
        const int roi_writes_before = sdk.call_count("set_roi_format");
        const int writes_before = sdk.call_count("set_control_value.FrameSpeedMode");
        sdk.fail_next("set_control_value.FrameSpeedMode");

        camera->start_exposure(0.001, true);
        wait_for_driver_exception(*camera, "FrameSpeedMode");
        CHECK(sdk.call_count("set_control_value.FrameSpeedMode") == writes_before + 1);

        camera->start_exposure(0.001, true);
        wait_until_ready(*camera);
        CHECK(sdk.call_count("set_control_value.FrameSpeedMode") == writes_before + 2);
        CHECK(sdk.call_count("set_roi_format") == roi_writes_before);
        long speed = -1;
        bool is_auto = true;
        REQUIRE(sdk.get_control_value(17, alpacacore::test::FakeSVBSDK::Control::FrameSpeedMode, speed, is_auto));
        CHECK(speed == 2);
        CHECK_FALSE(is_auto);
    }
}

TEST_CASE("SVBONY Camera - destruction stops and joins an active read", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    sdk.block_video_data();
    {
        auto camera = connected_camera(sdk);
        camera->start_exposure(0.001, true);
        REQUIRE(sdk.wait_for_video_data(2s));
    }
    CHECK(sdk.open_count() == 0);
    const auto events = sdk.events();
    const auto stop = std::find(events.begin(), events.end(), "stop_video_capture");
    const auto read_complete = std::find(events.begin(), events.end(), "get_video_data_complete");
    const auto close = std::find(events.begin(), events.end(), "close_camera");
    REQUIRE(stop != events.end());
    REQUIRE(read_complete != events.end());
    REQUIRE(close != events.end());
    CHECK(stop < read_complete);
    CHECK(stop < close);
}

TEST_CASE("SVBONY Camera - invalid SDK ROI fails and a later exposure recovers", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    REQUIRE(camera->get_image_array().data.size() == 128);

    const int reads_before = sdk.call_count("get_video_data");
    struct InvalidRoi {
        alpacacore::test::FakeSVBSDK::ROI roi;
        std::string_view error;
    };
    const std::vector<InvalidRoi> invalid_rois{
        {{0, 0, 0, 8, 1}, "invalid ROI metadata"},         {{0, 0, -1, 8, 1}, "invalid ROI metadata"},
        {{0, 0, 16, 0, 1}, "invalid ROI metadata"},        {{0, 0, 16, 8, 0}, "invalid ROI metadata"},
        {{-1, 0, 16, 8, 1}, "invalid ROI metadata"},       {{0, -1, 16, 8, 1}, "invalid ROI metadata"},
        {{0, 0, 17, 8, 1}, "ROI readback does not match"}, {{0, 0, 16, 9, 1}, "ROI readback does not match"},
    };
    for (const auto& invalid_roi : invalid_rois) {
        sdk.return_roi(invalid_roi.roi);
        camera->start_exposure(0.001, true);
        wait_for_driver_exception(*camera, invalid_roi.error);
        require_array_failure(*camera);
    }
    CHECK(sdk.call_count("get_video_data") == reads_before);

    sdk.return_roi({0, 0, 16, 8, 1});
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - pre-capture failure does not issue a stop", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    sdk.return_roi({0, 0, 0, 8, 1});

    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "invalid ROI metadata");
    CHECK(sdk.call_count("start_video_capture") == 0);
    CHECK(sdk.call_count("stop_video_capture") == 0);
}

TEST_CASE("SVBONY Camera - unsupported returned format is not published", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);
    const int reads_before = sdk.call_count("get_video_data");

    sdk.return_image_type(alpacacore::vendor::svbony::SVBImageType::Unknown);
    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "unsupported image format");
    require_array_failure(*camera);
    require_alpaca_error([&] { (void)camera->get_image_ready(); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.call_count("get_video_data") == reads_before);

    sdk.return_image_type(alpacacore::vendor::svbony::SVBImageType::Rgb32);
    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "unsupported image format");
    require_array_failure(*camera);
    CHECK(sdk.call_count("get_video_data") == reads_before);
}

TEST_CASE("SVBONY Camera - capture failure is reported and cleared on recovery", "[svbony][camera][unit]") {
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera(sdk);

    sdk.fail_next_capture_start();
    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "start_video_capture");
    require_array_failure(*camera);
    wait_for_driver_exception(*camera, "start_video_capture");

    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);

    sdk.set_persistent_failure("start_video_capture");
    camera->start_exposure(0.001, true);
    wait_for_driver_exception(*camera, "start_video_capture");
    require_array_failure(*camera);
    sdk.set_persistent_failure("start_video_capture", false);
    camera->start_exposure(0.001, true);
    wait_until_ready(*camera);
    CHECK(camera->get_image_array().data.size() == 128);
}

TEST_CASE("SVBONY Camera - frame storage validation rejects short spans", "[svbony][camera][unit]") {
    using alpacacore::vendor::svbony::required_frame_storage;
    using alpacacore::vendor::svbony::SVBImageType;
    using alpacacore::vendor::svbony::validate_frame_storage;

    CHECK(required_frame_storage(16, 8, SVBImageType::Raw16) == 256);
    std::vector<std::uint8_t> empty;
    std::vector<std::uint8_t> short_frame(255);
    require_alpaca_error(
        [&] { validate_frame_storage(std::span<const std::uint8_t>(empty), 16, 8, SVBImageType::Raw16); },
        alpacacore::AlpacaError::DriverException);
    require_alpaca_error(
        [&] { validate_frame_storage(std::span<const std::uint8_t>(short_frame), 16, 8, SVBImageType::Raw16); },
        alpacacore::AlpacaError::DriverException);
}

// The TaskClock cases below pin each driver wait to the injected clock. Virtual time starts at the epoch while
// the real steady_clock reads machine uptime, so a deadline SET from the real clock never trips against fake
// time, and a CHECK against the real clock trips at once against a fake-time deadline: each case asserts the
// state just before the deadline and just after it, so either mutation turns it red.

TEST_CASE("SVBONY Camera - exposure watchdog deadline reads the TaskClock", "[svbony][camera][unit][taskclock]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera_on_clock(sdk, clock);
    sdk.set_max_read_wait(5s);  // real-time bound for the held read, released below
    sdk.block_video_data();
    ReleaseVideoDataOnExit release{sdk};

    camera->start_exposure(0.001, true);
    REQUIRE(sdk.wait_for_video_data(2s));

    // The deadline is exposure + 15 s on the clock: 1 ms before it the held exposure is still running.
    clock.advance(15s);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Exposing);
    CHECK_NOTHROW(static_cast<void>(camera->get_image_ready()));

    clock.advance(2ms);
    CHECK(camera->get_camera_state() == alpacacore::CameraState::Idle);
    wait_for_driver_exception(*camera, "did not complete before its deadline");
}

TEST_CASE("SVBONY Camera - readout wait deadline reads the TaskClock", "[svbony][camera][unit][taskclock]") {
    using namespace std::chrono_literals;
    constexpr int kStepMs = 500;
    constexpr int kCap = 200;  // a loop that never sees the deadline ends through the cap, never spins
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera_on_clock(sdk, clock);
    sdk.timeout_next_video_data(kCap + 10);  // every read answers Timeout at once

    int reads = 0;
    sdk.before_call = [&](const std::string& name) {
        if (name != "get_video_data") return;
        if (++reads > kCap) {
            throw alpacacore::AlpacaException("readout loop ran past the cap",
                                              alpacacore::AlpacaError::DriverException);
        }
        clock.advance(std::chrono::milliseconds(kStepMs));
    };

    // A 1 s exposure waits exposure + 10 s = 11 s for a frame: 22 reads of 500 ms virtual time each.
    camera->start_exposure(1.0, true);
    wait_for_driver_exception(*camera, "did not deliver a frame before the timeout");
    CHECK(reads == 22);
    CHECK(sdk.call_count("get_video_data") == 22);
}

TEST_CASE("SVBONY Camera - the watchdog deadline ends the readout loop with no getter polling",
          "[svbony][camera][unit][taskclock]") {
    using namespace std::chrono_literals;
    constexpr int kCap = 200;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSVBSDK sdk;
    auto camera = connected_camera_on_clock(sdk, clock);
    sdk.timeout_next_video_data(kCap + 10);  // every read answers Timeout at once

    int reads = 0;
    sdk.before_call = [&](const std::string& name) {
        // A slow settings stage before the capture: 9 s of the 15.001 s watchdog budget (decision 0020 rule 4).
        if (name == "get_roi_format") clock.advance(9s);
        if (name != "get_video_data") return;
        if (++reads > kCap) {
            throw alpacacore::AlpacaException("readout loop ran past the cap",
                                              alpacacore::AlpacaError::DriverException);
        }
        clock.advance(500ms);
    };

    camera->start_exposure(0.001, true);
    // No getter runs until the body has stopped the capture, so only the body itself can see the watchdog.
    const auto bound = std::chrono::steady_clock::now() + 5s;
    while (sdk.call_count("stop_video_capture") == 0 && std::chrono::steady_clock::now() < bound) {
        std::this_thread::yield();
    }
    REQUIRE(sdk.call_count("stop_video_capture") == 1);
    // Reads start at 9 s; the pass at 15.5 s is past the 15.001 s deadline: 13 reads, not 21 to the 19.001 s
    // local frame timeout.
    CHECK(reads == 13);
    wait_for_driver_exception(*camera, "did not complete before its deadline");
}

// #2890: required_frame_storage() refuses what no SVBONY frame can be, before any buffer is sized.
TEST_CASE("SVBONY Camera - frame storage refuses non-positive sizes and unsupported formats",
          "[svbony][camera][unit]") {
    using alpacacore::vendor::svbony::required_frame_storage;
    using alpacacore::vendor::svbony::SVBImageType;

    CHECK(required_frame_storage(16, 8, SVBImageType::Rgb24) == 384);
    for (const auto& [width, height] : {std::pair{0, 8}, std::pair{16, 0}, std::pair{-8, 8}}) {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)required_frame_storage(width, height, SVBImageType::Raw8); },
                                              &message) == alpacacore::AlpacaError::DriverException);
        CHECK(message == "Camera returned invalid image data: SVBONY SDK frame has invalid dimensions");
    }
    for (const auto type : {SVBImageType::Rgb32, SVBImageType::Unknown}) {
        std::string message;
        CHECK(alpacacore::test::error_code_of([&] { (void)required_frame_storage(16, 8, type); }, &message) ==
              alpacacore::AlpacaError::DriverException);
        CHECK(message == "Camera returned invalid image data: SVBONY SDK returned an unsupported image format");
    }
}
