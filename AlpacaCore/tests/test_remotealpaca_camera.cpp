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

// The remotealpaca Camera proxied device (decision 0023, issue #1753 slice 5, #2703) over the scripted FakeHttpClient
// and a scripted upstream (alpaca_upstream_script.h), with the poll on the fake task clock (decision 0005). Fake
// evidence only: no socket, no network. Cases 3 and 4 (and part of 6) of the required set come from the driver's
// contract_sweep.h entry. The rules the Camera shares with the other proxied devices (the snapshot, the loss bound,
// the self-loop check) live in UpstreamProxy (upstream_proxy.h) and are covered at length by
// test_remotealpaca_observingconditions.cpp; the cases here pin what the Camera's own members do with each of them,
// and the client's ImageBytes download (remote_alpaca_client.h rule 6).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/vendor/remotealpaca/remote_alpaca_client.h>
#include <alpacacore/vendor/remotealpaca/remotealpaca_camera_driver.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>

#include "fake_zwo_sdk.h"
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <typeinfo>
#include <variant>
#include <vector>

#include "../src/vendors/remotealpaca/upstream_proxy.h"
#include "alpaca_upstream_script.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_task_clock.h"
#include "loopback_http_server.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace remote = alpacacore::vendor::remotealpaca;
using alpacacore::CameraDriver;
using alpacacore::CameraState;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::AlpacaUpstreamScript;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeHttpClient;
using alpacacore::test::require_alpaca_error;

constexpr std::chrono::milliseconds kRendezvous{5000};
constexpr int kUpstreamPort = 11111;
const std::string kPrefix = "127.0.0.1:11111: ";

// The fake clock, the scripted upstream behind the fake HTTP client, and the driver, destroyed in reverse.
struct Rig {
    alpacacore::test::FakeTaskClock clock;
    FakeHttpClient http;
    AlpacaUpstreamScript upstream{AlpacaUpstreamScript::Kind::Camera};
    std::unique_ptr<CameraDriver> driver;

    explicit Rig(remote::ServerAddressSource self = {}, int device_number = 0) {
        upstream.install(http);
        driver = remote::create_remotealpaca_camera(device_number, config(std::chrono::seconds(1)), http.client(),
                                                    std::move(self), clock);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    ~Rig() { driver.reset(); }

    static remote::RemoteDeviceConfig config(std::chrono::seconds poll) {
        remote::RemoteDeviceConfig config;
        config.host = "127.0.0.1";
        config.port = kUpstreamPort;
        config.upstream_device_number = 0;
        config.poll_period = poll;
        return config;
    }

    // Connect, then wait for the poll to park on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
        REQUIRE(driver->get_connected());
    }

    // One poll period on the clock; returns when the woken poll has parked again or ended.
    void poll(std::chrono::nanoseconds by = std::chrono::seconds(1)) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }

    // Three failed polls in a row latch the fault (decision 0009 rule 1); the upstream answers again after them.
    void fault() {
        http.fail_next(3);
        poll();
        poll();
        poll();
        REQUIRE(driver->get_connected());
        REQUIRE_FALSE(driver->get_link_fault().empty());
    }

    // The members the upstream was sent as PUTs, in order.
    std::vector<std::string> puts() const {
        std::vector<std::string> out;
        for (const auto& request : http.requests()) {
            if (request.method == "PUT") out.push_back(request.url.substr(request.url.rfind('/') + 1));
        }
        return out;
    }
};

// The image the scripted upstream reads out for a NumX x NumY frame, checked in this server's row-major layout.
void check_image(const alpacacore::ImageArray& image, int width, int height) {
    REQUIRE(image.width == width);
    REQUIRE(image.height == height);
    REQUIRE(image.rank == 2);
    REQUIRE(image.data.size() == static_cast<std::size_t>(width * height));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            INFO("x " << x << " y " << y);
            CHECK(image.data[static_cast<std::size_t>(y * width + x)] == AlpacaUpstreamScript::pixel(x, y));
        }
    }
}

// An ImageBytes reply built by hand: the metadata (version 1), then `data`.
std::string image_bytes(std::uint32_t error, std::uint32_t transmission, std::uint32_t rank, std::uint32_t dim1,
                        std::uint32_t dim2, std::uint32_t dim3, const std::string& data) {
    std::string body;
    const auto le32 = [&body](std::uint32_t value) {
        for (int shift = 0; shift < 32; shift += 8) body += static_cast<char>((value >> shift) & 0xFF);
    };
    for (const std::uint32_t field : {1u, error, 0u, 0u, 44u, 2u, transmission, rank, dim1, dim2, dim3}) le32(field);
    return body + data;
}

double nan() { return std::numeric_limits<double>::quiet_NaN(); }

}  // namespace

TEST_CASE("Remote Alpaca Camera Driver - synchronous Disconnect while Connect is queued",
          "[remotealpaca][camera][unit]") {
    alpacacore::test::Latch queued;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace, [&](auto, std::string_view message) {
        if (message == "run_connection_task: entry connect=true") queued.block();
    });
    Rig rig;
    rig.connect();
    auto& camera = *rig.driver;
    const bool lost = GENERATE(false, true);
    CAPTURE(lost);
    if (lost) {
        rig.http.refuse_next(1);
        rig.poll();
        REQUIRE_FALSE(camera.get_link_fault().empty());
    }
    const auto reason = camera.get_link_fault();
    camera.connect();
    const bool entered = queued.wait_entered();
    camera.set_connected(false);
    const bool connected = camera.get_connected();
    const auto fault = camera.get_link_fault();
    const int disconnects = rig.upstream.calls("disconnect");
    queued.release();
    REQUIRE(entered);
    CHECK_FALSE(connected);
    CHECK(fault == reason);
    CHECK(disconnects == (lost ? 0 : 1));
    REQUIRE(alpacacore::test::wait_until([&] { return !camera.get_connecting(); }, kRendezvous));
    CHECK_FALSE(camera.get_connected());
    CHECK(rig.upstream.calls("connect") == 1);
}

TEST_CASE("Remote Alpaca Camera Driver - commands queued before Disconnect cannot change the next Connect",
          "[remotealpaca][camera][unit]") {
    alpacacore::test::Latch first;
    alpacacore::test::Latch queued;
    bool finished = false;
    Rig rig;
    std::future<void> earlier;
    std::future<void> command;
    struct Release {
        alpacacore::test::Latch& gate;
        ~Release() { gate.release(); }
    } release_first{first}, release_queued{queued};
    rig.connect();
    auto& camera = *rig.driver;
    const auto during_reconnect = [&](std::function<void()> call) {
        // Hold the earlier command until the second caller has checked the connection and waits for the slot.
        remote::seams_for_testing(camera).command.set([&] { first.block(); });
        remote::seams_for_testing(camera).command_waiting.set([&] { queued.block(); });
        earlier = std::async(std::launch::async, [&] { camera.set_cooler_on(false); });
        REQUIRE(first.wait_entered());
        command = std::async(std::launch::async, std::move(call));
        const bool waiting = queued.wait_entered();
        first.release();
        earlier.get();
        REQUIRE(waiting);
        camera.set_connected(false);
        // The seed is published when the poll starts, but Connected is still false. Finish the old command here.
        remote::seams_for_testing(camera).poll_spawn.set([&](std::function<void()> poll) {
            queued.release();
            finished = command.wait_for(kRendezvous) == std::future_status::ready;
            return std::thread(std::move(poll));
        });
        rig.connect();
        command.get();
        REQUIRE(finished);
    };
    SECTION("download") {
        camera.start_exposure(1.0, true);
        rig.upstream.finish_exposure();
        rig.poll();
        REQUIRE(camera.get_image_ready());
        // A reader from before the Disconnect downloads nothing over the next link (issue #3924).
        int code = 0;
        during_reconnect([&] { code = alpacacore::test::worker_code_of([&] { (void)camera.get_image_array(); }); });
        CHECK(code == AlpacaError::NotConnected);
        REQUIRE(rig.upstream.calls("imagearray") == 0);
        (void)camera.get_image_array();
        CHECK(rig.upstream.calls("imagearray") == 1);
    }
    // A command from before the Disconnect is refused and never sent (issue #3918).
    const auto refused = [&](const char* member, const std::function<void()>& call) {
        int code = 0;
        during_reconnect([&] { code = alpacacore::test::worker_code_of(call); });
        CHECK(code == AlpacaError::NotConnected);
        const auto puts = rig.puts();
        CHECK(std::count(puts.begin(), puts.end(), member) == 0);
    };
    SECTION("start exposure") {
        refused("startexposure", [&] { camera.start_exposure(1.0, true); });
        CHECK(camera.get_camera_state() == CameraState::Idle);
    }
    SECTION("frame write") {
        refused("pulseguide", [&] { camera.pulse_guide(2, 500); });
        CHECK_FALSE(camera.get_is_pulse_guiding());
    }
    SECTION("setting write") {
        refused("gain", [&] { camera.set_gain(7); });
        CHECK(camera.get_gain() != 7);
    }
}

TEST_CASE("Remote Alpaca proxy - stopping or disconnecting joins the active command", "[remotealpaca][unit]") {
    alpacacore::test::FakeTaskClock clock;
    FakeHttpClient http;
    remote::detail::UpstreamProxy<int> proxy({"camera", "Camera", 4, [] { return 0; }},
                                             Rig::config(std::chrono::seconds(1)), http.client(), {}, clock);
    const bool disconnect = GENERATE(false, true);
    CAPTURE(disconnect);
    std::atomic<bool> cancelled{false};
    std::atomic<bool> done{false};
    int error = 0;
    std::thread caller([&] {
        error = alpacacore::test::worker_code_of([&] {
            proxy.run_command(
                [&](alpacacore::util::OperationContext& ctx) { cancelled = !ctx.wait_for(std::chrono::seconds(1)); });
        });
        done = true;
    });
    const bool parked = clock.wait_for_waiters(1, kRendezvous);
    if (disconnect) {
        proxy.disconnect();
    } else {
        proxy.stop();
    }
    const bool cancelled_on_return = cancelled.load();
    alpacacore::test::join_or_abort(caller, [&] { return done.load(); }, clock, std::chrono::seconds(1));
    REQUIRE(parked);
    REQUIRE(error == 0);
    CHECK(cancelled_on_return);
}

TEST_CASE("Remote Alpaca Camera Driver - Connect reports the first frame's upstream error",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (request.url.find("/camerastate?") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    const auto text = alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("HTTP status 500 for camerastate") != std::string::npos);
}

TEST_CASE("Remote Alpaca Camera Driver - Defaults", "[remotealpaca][camera][unit]") {
    Rig rig;
    REQUIRE(rig.driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(rig.driver->get_device_number() == 0);
    REQUIRE_FALSE(rig.driver->get_connected());
    CHECK_FALSE(rig.driver->get_connecting());
    CHECK(rig.driver->get_name() == "Remote Alpaca Camera");
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_device_state().empty());
    // The capabilities answer while disconnected: false before any Connect has read the upstream's.
    CHECK_FALSE(rig.driver->get_can_abort_exposure());
    CHECK_FALSE(rig.driver->get_can_stop_exposure());
    CHECK_FALSE(rig.driver->get_can_pulse_guide());
    CHECK_FALSE(rig.driver->get_can_asymmetric_bin());
    CHECK_FALSE(rig.driver->get_can_fast_readout());
    CHECK_FALSE(rig.driver->get_can_get_cooler_power());
    CHECK_FALSE(rig.driver->get_can_set_ccd_temperature());
    // The sensor is the upstream's, read at Connect, so it is NotConnected.
    require_alpaca_error([&] { (void)rig.driver->get_camera_x_size(); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);  // building the driver touches no network
}

TEST_CASE("Remote Alpaca Camera Driver - Device metadata", "[remotealpaca][camera][unit]") {
    Rig rig({}, 3);
    CHECK(rig.driver->get_device_number() == 3);
    CHECK(rig.driver->get_description() == "Remote Camera on 127.0.0.1:11111 device 0");
    CHECK(rig.driver->get_driver_info() == "AlpacaCore Remote Alpaca Camera Driver");
    CHECK(rig.driver->get_driver_version() == alpacacore::kVersion);
    CHECK(rig.driver->get_interface_version() == 4);
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_CAM_3");
    // Decision 0023 rule 5: the UniqueID is this server's own, never the upstream's, connected or not.
    rig.upstream.set("uniqueid", "\"upstream-unique-id-0000\"");
    rig.connect();
    CHECK(rig.driver->get_unique_id() == "REMOTEALPACA_CAM_3");
    CHECK(rig.upstream.calls("uniqueid") == 0);
    // Once a Connect read them: the brand and the upstream's Name (decision 0024), and the upstream's Description.
    CHECK(rig.driver->get_name() == "Remote Alpaca Alpaca Simulator Camera");
    CHECK(rig.driver->get_description() == "ASCOM Alpaca Simulator Camera");
    CHECK(rig.driver->get_sensor_name() == "IMX571");
    CHECK(rig.driver->get_sensor_type() == alpacacore::SensorType::Monochrome);
}

TEST_CASE("Remote Alpaca Camera Driver - the getters serve the snapshot and the Connect's reads, calling nothing",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    const int calls_after_connect = rig.http.calls();
    CHECK(c.get_camera_x_size() == 8);
    CHECK(c.get_camera_y_size() == 6);
    CHECK(c.get_max_bin_x() == 2);
    CHECK(c.get_pixel_size_x() == 3.76);
    CHECK(c.get_pixel_size_y() == 3.76);
    CHECK(c.get_exposure_min() == 0.001);
    CHECK(c.get_exposure_resolution() == 0.001);
    CHECK_FALSE(c.get_has_shutter());
    CHECK(c.get_exposure_max() == 3600.0);
    CHECK(c.get_gain_min() == 0);
    CHECK(c.get_gain_max() == 100);
    CHECK(c.get_readout_modes() == std::vector<std::string>{"Normal", "Fast"});
    CHECK(c.get_max_adu() == 65535);
    CHECK(c.get_can_abort_exposure());
    CHECK_FALSE(c.get_can_asymmetric_bin());
    CHECK(c.get_bin_x() == 1);
    CHECK(c.get_num_x() == 8);
    CHECK(c.get_num_y() == 6);
    CHECK(c.get_gain() == 10);
    CHECK(c.get_offset() == 5);
    CHECK_FALSE(c.get_cooler_on());
    CHECK(c.get_set_ccd_temperature() == -10.0);
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK_FALSE(c.get_image_ready());
    CHECK(c.get_ccd_temperature() == 20.0);
    CHECK(c.get_cooler_power() == 0.0);
    CHECK_FALSE(c.get_is_pulse_guiding());
    const auto state = c.get_device_state();
    // CameraState, CCDTemperature, CoolerPower, ImageReady, IsPulseGuiding and TimeStamp: no HeatSinkTemperature (the
    // upstream lacks it) and no PercentCompleted (not exposing).
    REQUIRE(state.size() == 6);
    CHECK(state[0].name == "CameraState");
    CHECK(std::get<std::int32_t>(state[0].value) == 0);
    CHECK(state[1].name == "CCDTemperature");
    CHECK(state.back().name == "TimeStamp");
    CHECK(rig.http.calls() == calls_after_connect);

    // The poll asks CameraState, ImageReady, CCDTemperature, CoolerPower and IsPulseGuiding: five calls, never the
    // sensor, the settings, HeatSinkTemperature (missing at Connect) or LastExposure* (no new image).
    rig.upstream.set("ccdtemperature", "-5");
    rig.upstream.set("cameraxsize", "16");
    rig.upstream.set("gain", "50");
    CHECK(c.get_ccd_temperature() == 20.0);  // until the next poll the frame holds
    rig.poll();
    CHECK(rig.http.calls() == calls_after_connect + 5);
    CHECK(c.get_ccd_temperature() == -5.0);
    CHECK(c.get_camera_x_size() == 8);
    CHECK(c.get_gain() == 10);
    CHECK(rig.upstream.calls("cameraxsize") == 1);
    CHECK(rig.upstream.calls("heatsinktemperature") == 1);
    CHECK(rig.upstream.calls("lastexposureduration") == 1);  // the Connect's first frame only
}

// DeviceState's TimeStamp is when the frame was measured (decision 0010), through the camera base's
// device_state_age(): a frame the poll stopped refreshing carries its age.
TEST_CASE("Remote Alpaca Camera Driver - DeviceState is stamped with the frame's age", "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    remote::set_poll_paused_for_testing(*rig.driver, true);
    rig.poll(std::chrono::seconds(20));
    const auto stamp = alpacacore::test::parse_timestamp(alpacacore::test::time_stamp_of(*rig.driver));
    const auto age = std::chrono::system_clock::now() - stamp;
    CHECK(age >= std::chrono::seconds(19));
    CHECK(age <= std::chrono::seconds(25));
    remote::set_poll_paused_for_testing(*rig.driver, false);
}

TEST_CASE("Remote Alpaca Camera Driver - StartExposure reads Exposing at once, and only the poll reads ImageReady true",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(2.5, false);
    CHECK(rig.upstream.last_start() == "2.5 false");
    // Written through: Exposing, not ready, 0 % before any poll.
    CHECK(c.get_camera_state() == CameraState::Exposing);
    CHECK_FALSE(c.get_image_ready());
    CHECK(c.get_percent_completed_checked() == 0.0);
    rig.upstream.set("percentcompleted", "40");
    rig.poll();
    CHECK(c.get_camera_state() == CameraState::Exposing);
    CHECK(c.get_percent_completed_checked() == 40.0);
    // The upstream finished: the frame says so only at the next poll.
    rig.upstream.finish_exposure();
    CHECK_FALSE(c.get_image_ready());
    rig.poll();
    CHECK(c.get_image_ready());
    CHECK(c.get_camera_state() == CameraState::Idle);
    require_alpaca_error([&] { (void)c.get_percent_completed_checked(); }, AlpacaError::InvalidOperation);
    // A duration below ExposureMin, 0 (a bias frame) included, runs at ExposureMin (camera argument order step 3).
    c.start_exposure(0.0, true);
    CHECK(rig.upstream.last_start() == "0.001 true");
    // The next StartExposure reads ImageReady false at once again: a ready frame a poll period old says nothing about
    // the new exposure.
    CHECK_FALSE(c.get_image_ready());
}

TEST_CASE("Remote Alpaca Camera Driver - ImageArray is fetched as ImageBytes, decoded row-major, then held",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.set_num_x(5);  // an asymmetric frame: 5 x 6 shows a transposed decode
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    check_image(c.get_image_array(), 5, 6);
    REQUIRE(rig.upstream.calls("imagearray") == 1);
    // The download asked for ImageBytes, with a body cap for the full 8 x 6 frame and a timeout past the 5 s per-call
    // one: the bounds image_fetch_bounds() gives the sensor the Connect read.
    const remote::ImageFetchBounds bounds = remote::image_fetch_bounds(8, 6, 1);
    bool asked = false;
    for (const auto& request : rig.http.requests()) {
        if (request.url.find("/imagearray") == std::string::npos) continue;
        asked = true;
        CHECK(request.accept == "application/imagebytes");
        CHECK(request.max_body_bytes == bounds.max_body_bytes);
        CHECK(request.timeout == bounds.timeout);
    }
    CHECK(asked);
    // Held: a second read calls nothing; a new exposure drops it.
    check_image(c.get_image_array(), 5, 6);
    CHECK(rig.upstream.calls("imagearray") == 1);
    c.start_exposure(1.0, true);
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::InvalidOperation);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - ImageArray and LastExposure before any image are asked too early",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    // The upstream's ImageBytes error reply: its number unchanged, its text with the host in front, flagged asked too
    // early so the router logs it at DEBUG (issue #1167).
    try {
        (void)c.get_image_array();
        FAIL("ImageArray before any image must throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidOperation);
        CHECK(e.is_asked_too_early());
        CHECK(std::string(e.what()) == kPrefix + "No image is ready");
    }
    for (const bool start_time : {false, true}) {
        try {
            if (start_time) {
                (void)c.get_last_exposure_start_time();
            } else {
                (void)c.get_last_exposure_duration();
            }
            FAIL("LastExposure* before any image must throw");
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == AlpacaError::InvalidOperation);
            CHECK(e.is_asked_too_early());
        }
    }
    CHECK(c.get_connected());
    CHECK(c.get_link_fault().empty());
}

TEST_CASE("Remote Alpaca Camera Driver - PercentCompleted on an idle camera is asked too early",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    // The ICameraV4 refusal outside Exposing is the contract's answer, so the router logs it at DEBUG (#3570).
    try {
        (void)c.get_percent_completed_checked();
        FAIL("PercentCompleted while idle must throw");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidOperation);
        CHECK(e.is_asked_too_early());
    }
    CHECK(c.get_connected());
}

TEST_CASE("Remote Alpaca Camera Driver - an upstream that answers ImageArray in JSON is refused, its error passes",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set_image_json(true);
    rig.connect();
    auto& c = *rig.driver;
    // A JSON error reply passes through unchanged.
    CHECK(alpaca_error_message([&] { (void)c.get_image_array(); }, AlpacaError::InvalidOperation) ==
          kPrefix + "No image is ready");
    // A JSON image is no usable reply: a full frame as JSON text is too large to parse here. The link stays up.
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    CHECK(alpaca_error_message([&] { (void)c.get_image_array(); }, AlpacaError::DriverException)
              .find("is a JSON image, not ImageBytes") != std::string::npos);
    CHECK(c.get_connected());
    CHECK(c.get_link_fault().empty());
}

// remote_alpaca_client.h rule 6: the download takes only its transaction ID under the client's call mutex, so the poll
// keeps refreshing the frame while a long image arrives, and the frame never ages to a lost link from a download.
TEST_CASE("Remote Alpaca Camera Driver - the poll runs while the image downloads", "[remotealpaca][camera][unit]") {
    Rig rig;
    alpacacore::test::Latch download;
    std::atomic<bool> downloading{false};
    std::atomic<bool> polled_during{false};
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        const bool image = request.url.find("/imagearray") != std::string::npos;
        if (image) {
            downloading.store(true);
            download.block();
        } else if (downloading.load() && request.url.find("/camerastate") != std::string::npos) {
            polled_during.store(true);
        }
        auto response = rig.upstream.answer(request);
        if (image) downloading.store(false);
        return response;
    });
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    int code = -2;
    std::thread reader([&] { code = alpacacore::test::worker_code_of([&] { (void)c.get_image_array(); }); });
    CHECK(download.wait_entered());  // CHECK, not REQUIRE: the thread is joined below either way
    rig.clock.advance(std::chrono::seconds(1));
    (void)rig.clock.wait_for_woken_settled(kRendezvous);
    CHECK(polled_during.load());
    download.release();
    reader.join();
    CHECK(code == 0);
}

namespace {

// How long a call that ends a stalled download may take here. The fake asks the abort every millisecond, so this only
// leaves room for a loaded host; it is well under the fake's own stall limit.
constexpr std::chrono::seconds kStallEnds{5};

// A client's ImageArray on its own thread, its download stalled in the upstream.
struct StalledReader {
    Rig& rig;
    std::atomic<int> code{-2};  // -2 while the call runs
    std::string text;           // read after join()
    std::thread thread;

    explicit StalledReader(Rig& r) : rig(r) {
        rig.http.stall("/imagearray");
        thread = std::thread([this] {
            int result = 0;
            try {
                (void)rig.driver->get_image_array();
            } catch (const alpacacore::AlpacaException& e) {
                text = e.what();
                result = e.error_code();
            }
            code.store(result);
        });
    }
    StalledReader(const StalledReader&) = delete;
    StalledReader& operator=(const StalledReader&) = delete;
    ~StalledReader() { join(); }

    bool stalled() const {
        return alpacacore::test::wait_until([this] { return rig.http.stalled() == 1; }, kRendezvous);
    }
    void join() {
        rig.http.release_stall();
        if (thread.joinable()) thread.join();
    }
};

// One exposure to its image in the upstream.
void expose_to_ready(Rig& rig) {
    rig.driver->start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(rig.driver->get_image_ready());
}

}  // namespace

// Issue #3924: the download holds the command slot that AbortExposure, StopExposure and Disconnect wait for.
TEST_CASE("Remote Alpaca Camera Driver - a stop or a Disconnect ends a stalled image download",
          "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    StalledReader reader(rig);
    REQUIRE(reader.stalled());
    const auto began = std::chrono::steady_clock::now();
    int expected = AlpacaError::InvalidOperation;
    SECTION("AbortExposure") {
        c.abort_exposure();
        CHECK(rig.upstream.calls("abortexposure") == 1);
    }
    SECTION("StopExposure") {
        c.stop_exposure();
        CHECK(rig.upstream.calls("stopexposure") == 1);
    }
    SECTION("Connected = false") {
        expected = AlpacaError::NotConnected;
        c.set_connected(false);
        CHECK_FALSE(c.get_connected());
    }
    SECTION("Disconnect") {
        expected = AlpacaError::NotConnected;
        c.disconnect();
        CHECK(alpacacore::test::wait_until([&] { return !c.get_connecting(); }, 3 * kStallEnds));
        CHECK_FALSE(c.get_connected());
    }
    CHECK(std::chrono::steady_clock::now() - began < kStallEnds);
    CHECK(alpacacore::test::wait_until([&] { return reader.code.load() != -2; }, kRendezvous));
    reader.join();
    CHECK(reader.code.load() == expected);
    CHECK(rig.upstream.calls("imagearray") == 0);  // the stalled request never answered
    // Not a link fault, and the next exposure works.
    CHECK(c.get_link_fault().empty());
    if (expected == AlpacaError::NotConnected) rig.connect();
    REQUIRE(c.get_connected());
    expose_to_ready(rig);
    check_image(c.get_image_array(), 8, 6);
}

// The upstream's refusal at the poll loses the link while its image download still stalls: the reader gets the loss,
// and Connect, which joins the command slot, relinks.
TEST_CASE("Remote Alpaca Camera Driver - a lost link ends a stalled image download and Connect relinks",
          "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    StalledReader reader(rig);
    REQUIRE(reader.stalled());
    rig.http.refuse_next(1);
    const auto began = std::chrono::steady_clock::now();
    rig.poll();
    CHECK_FALSE(c.get_connected());
    const std::string fault = c.get_link_fault();
    CHECK(fault.find("connection refused") != std::string::npos);
    CHECK(alpacacore::test::wait_until([&] { return reader.code.load() != -2; }, kStallEnds));  // before any Connect
    CHECK(reader.text.find("connection refused") != std::string::npos);
    c.set_connected(true);
    CHECK(std::chrono::steady_clock::now() - began < kStallEnds);
    reader.join();
    CHECK(reader.code.load() == AlpacaError::NotConnected);
    CHECK(c.get_link_fault().empty());
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    expose_to_ready(rig);
    check_image(c.get_image_array(), 8, 6);
}

// Device removal drops the registry's reference while a client's request holds the last one: the driver dies when that
// request returns.
TEST_CASE("Remote Alpaca Camera Driver - set_image_downloads_allowed(false) ends a stalled download",
          "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    StalledReader reader(rig);
    REQUIRE(reader.stalled());
    c.set_image_downloads_allowed(false);
    CHECK(alpacacore::test::wait_until([&] { return reader.code.load() != -2; }, kStallEnds));
    CHECK(reader.code.load() == AlpacaError::InvalidOperation);
    reader.join();
    const auto began = std::chrono::steady_clock::now();
    // Refused until allowed again, and then not as "asked too early": there is an image.
    int code = 0;
    bool too_early = true;
    try {
        (void)c.get_image_array();
    } catch (const alpacacore::AlpacaException& e) {
        code = e.error_code();
        too_early = e.is_asked_too_early();
    }
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK_FALSE(too_early);
    CHECK(rig.upstream.calls("imagearray") == 0);
    c.set_image_downloads_allowed(true);
    check_image(c.get_image_array(), 8, 6);
    rig.driver.reset();
    CHECK(std::chrono::steady_clock::now() - began < kStallEnds);
}

// A reader that enters while an AbortExposure waits for its turn must not hold it with a new stalled download; one that
// enters once the abort runs is a new request and downloads.
TEST_CASE("Remote Alpaca Camera Driver - a waiting AbortExposure ends the download that got in before it",
          "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    alpacacore::test::Latch first;
    alpacacore::test::Latch abort_waits;
    std::atomic<bool> held{false};
    remote::seams_for_testing(c).command.set([&] {
        if (!held.exchange(true)) first.block();
    });
    remote::seams_for_testing(c).command_waiting.set([&] { abort_waits.block(); });
    std::thread cooler([&] { c.set_cooler_on(false); });
    CHECK(first.wait_entered());
    std::thread aborter([&] { c.abort_exposure(); });
    CHECK(abort_waits.wait_entered());
    first.release();
    cooler.join();
    {
        // The slot is free and the abort has not taken it yet.
        rig.http.stall("/imagearray");
        const int code = error_code_of([&] { (void)c.get_image_array(); });
        CHECK(code == AlpacaError::InvalidOperation);
        rig.http.release_stall();
    }
    abort_waits.release();
    aborter.join();
    CHECK(rig.upstream.calls("abortexposure") == 1);
    CHECK(rig.upstream.calls("imagearray") == 0);
    expose_to_ready(rig);
    check_image(c.get_image_array(), 8, 6);
}

// A reader that passed its connection check, then waited for the command slot across a whole Disconnect and Connect.
TEST_CASE("Remote Alpaca Camera Driver - a reader from before a reconnect downloads nothing",
          "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    alpacacore::test::Latch first;
    alpacacore::test::Latch reader_waits;
    std::atomic<bool> held{false};
    remote::seams_for_testing(c).command.set([&] {
        if (!held.exchange(true)) first.block();
    });
    remote::seams_for_testing(c).command_waiting.set([&] { reader_waits.block(); });
    std::thread cooler([&] { c.set_cooler_on(false); });
    CHECK(first.wait_entered());
    int code = -2;
    std::thread reader([&] { code = alpacacore::test::worker_code_of([&] { (void)c.get_image_array(); }); });
    CHECK(reader_waits.wait_entered());
    first.release();
    cooler.join();
    c.set_connected(false);
    c.set_connected(true);
    CHECK(c.get_connected());
    reader_waits.release();
    reader.join();
    CHECK(code == AlpacaError::NotConnected);
    CHECK(rig.upstream.calls("imagearray") == 0);
    check_image(c.get_image_array(), 8, 6);
}

// A download that is only slow is not cut: not by its length, not by the polls, not by a getter or a queued setter.
TEST_CASE("Remote Alpaca Camera Driver - a slow image download is not cut", "[remotealpaca][camera][unit][issue3924]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    expose_to_ready(rig);
    StalledReader reader(rig);
    REQUIRE(reader.stalled());
    alpacacore::test::Latch setter_waits;
    remote::seams_for_testing(c).command_waiting.set([&] { setter_waits.block(); });
    std::thread setter([&] { c.set_cooler_on(false); });
    CHECK(setter_waits.wait_entered());
    setter_waits.release();
    for (int i = 0; i < 60; ++i) rig.poll();  // a minute on the driver's clock
    c.set_connected(true);                    // connected already: changes nothing
    CHECK(c.get_image_ready());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));  // the fake asks the abort every millisecond
    CHECK(reader.code.load() == -2);
    reader.join();
    setter.join();
    CHECK(reader.code.load() == 0);
    CHECK(rig.upstream.calls("imagearray") == 1);
    CHECK(c.get_link_fault().empty());
    check_image(c.get_image_array(), 8, 6);  // the held image
    CHECK(rig.upstream.calls("imagearray") == 1);
}

// Over real libcurl: the server sends half the body and then nothing. RemoteCallAborted is not a RemoteTransportError,
// which a driver may take for a lost link.
TEST_CASE("Remote Alpaca client - an abort ends a stalled get_image_array", "[remotealpaca][client][unit][issue3924]") {
    alpacacore::test::LoopbackHttpServer server;
    server.set_body(std::string(1000, 'x'));
    server.set_mode(alpacacore::test::LoopbackHttpServer::Mode::SlowBody);
    remote::RemoteAlpacaClient client(alpacacore::util::make_curl_http_client("AlpacaBridge-test/1.0"),
                                      {"127.0.0.1", server.port(), "camera", 0}, 7);
    alpacacore::util::HttpAbort abort;
    const auto get = [&] { (void)client.get_image_array(std::size_t{1} << 20, std::chrono::seconds(20), &abort); };
    std::thread aborter([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));  // into the body
        abort.abort();
    });
    const auto began = std::chrono::steady_clock::now();
    CHECK_THROWS_AS(get(), remote::RemoteCallAborted);
    aborter.join();
    CHECK(std::chrono::steady_clock::now() - began < std::chrono::seconds(5));
    CHECK_THROWS_AS(get(), remote::RemoteCallAborted);  // set before the start
}

// The upstream is a shared Alpaca server: another of its clients may expose too. A poll that reads ImageReady false
// drops the held image, so once the other client's exposure reads ready, the next read downloads its image, not the
// one held from before.
TEST_CASE("Remote Alpaca Camera Driver - an exposure another upstream client takes replaces the held image",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    check_image(c.get_image_array(), 8, 6);  // held
    REQUIRE(rig.upstream.calls("imagearray") == 1);
    // The other client: a 4-pixel-wide frame and an exposure, sent to the upstream, not through this server.
    const auto other_put = [&](const std::string& member, const std::string& body) {
        FakeHttpClient::Request request;
        request.method = "PUT";
        request.url = "http://127.0.0.1:11111/api/v1/camera/0/" + member;
        request.form_body = body + "&ClientID=99&ClientTransactionID=1";
        (void)rig.upstream.answer(request);
    };
    other_put("numx", "NumX=4");
    other_put("startexposure", "Duration=1&Light=True");
    rig.poll();
    CHECK_FALSE(c.get_image_ready());
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    check_image(c.get_image_array(), 4, 6);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

// Two readers of one exposure: the second queues behind the first's download (the command order) and takes the image
// the first held, so the frame is downloaded once.
TEST_CASE("Remote Alpaca Camera Driver - a second ImageArray reader takes the image the first downloaded",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    alpacacore::test::Latch download;
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (request.url.find("/imagearray") != std::string::npos) download.block();
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    alpacacore::ImageArray first;
    alpacacore::ImageArray second;
    int first_code = -2;
    int second_code = -2;
    std::thread reader([&] { first_code = alpacacore::test::worker_code_of([&] { first = c.get_image_array(); }); });
    CHECK(download.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    alpacacore::test::Latch second_waits;
    remote::seams_for_testing(c).command_waiting.set([&] { second_waits.block(); });
    std::thread other([&] { second_code = alpacacore::test::worker_code_of([&] { second = c.get_image_array(); }); });
    CHECK(second_waits.wait_entered());
    second_waits.release();
    download.release();
    reader.join();
    other.join();
    CHECK(first_code == 0);
    CHECK(second_code == 0);
    check_image(first, 8, 6);
    check_image(second, 8, 6);
    CHECK(rig.upstream.calls("imagearray") == 1);
}

TEST_CASE("Remote Alpaca Camera Driver - LastExposure is read once per image and a new exposure keeps the last one",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(2.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    CHECK(c.get_last_exposure_duration() == 2.0);
    const auto start = c.get_last_exposure_start_time();
    CHECK(alpacacore::test::parse_timestamp("2026-11-26T12:00:00.500Z") == start);
    const int reads = rig.upstream.calls("lastexposureduration");
    rig.poll();
    rig.poll();
    CHECK(rig.upstream.calls("lastexposureduration") == reads);  // ImageReady stayed true: nothing new to read
    // A new exposure, aborted: no image, so the last success still answers (a failed exposure never erases it).
    c.start_exposure(5.0, true);
    c.abort_exposure();
    rig.poll();
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK_FALSE(c.get_image_ready());
    CHECK(c.get_last_exposure_duration() == 2.0);
    // The next image is read again.
    c.start_exposure(3.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    CHECK(c.get_last_exposure_duration() == 3.0);
    CHECK(rig.upstream.calls("lastexposureduration") == reads + 1);
}

TEST_CASE("Remote Alpaca Camera Driver - AbortExposure and StopExposure are forwarded while faulted, others are not",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(30.0, true);
    rig.fault();
    // Faulted: the frame is refused with DriverException; the Connect's reads still answer.
    CHECK(alpaca_error_message([&] { (void)c.get_camera_state(); }, AlpacaError::DriverException)
              .find("communications compromised") != std::string::npos);
    require_alpaca_error([&] { (void)c.get_image_ready(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)c.get_ccd_temperature(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::DriverException);
    CHECK(c.get_camera_x_size() == 8);
    CHECK(c.get_gain() == 10);
    CHECK(c.get_can_abort_exposure());
    // The stops go out and read CameraState back; the commands that need the frame are refused and send nothing.
    const std::size_t puts_before = rig.puts().size();
    c.stop_exposure();
    c.abort_exposure();
    CHECK(rig.upstream.calls("stopexposure") == 1);
    CHECK(rig.upstream.calls("abortexposure") == 1);
    require_alpaca_error([&] { c.start_exposure(1.0, true); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.set_bin_x(2); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.set_gain(20); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.set_cooler_on(true); }, AlpacaError::DriverException);
    require_alpaca_error([&] { c.pulse_guide(0, 100); }, AlpacaError::DriverException);
    CHECK(rig.puts().size() == puts_before + 2);
    CHECK(rig.upstream.calls("imagearray") == 0);
    // The next good poll clears the fault: the stopped exposure read out its image.
    rig.poll();
    CHECK(c.get_link_fault().empty());
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK(c.get_image_ready());
}

// Commands reach the upstream in caller order (UpstreamProxy's command order mutex): an AbortExposure sent while a
// StartExposure's body is held before its PUT waits for that start, so the camera never exposes after the abort.
TEST_CASE("Remote Alpaca Camera Driver - an AbortExposure sent during a StartExposure reaches the upstream after it",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    alpacacore::test::Latch start_body;
    std::atomic<bool> held{false};  // only the first body (the start's) holds
    remote::seams_for_testing(*rig.driver).command.set([&] {
        if (!held.exchange(true)) start_body.block();
    });
    std::thread starter([&] { rig.driver->start_exposure(10.0, true); });
    REQUIRE(start_body.wait_entered());
    // The abort's caller finds the start's command running and waits for it: the hook marks the moment.
    alpacacore::test::Latch abort_waits;
    remote::seams_for_testing(*rig.driver).command_waiting.set([&] { abort_waits.block(); });
    std::thread aborter([&] { rig.driver->abort_exposure(); });
    CHECK(abort_waits.wait_entered());  // CHECK, not REQUIRE: the threads are joined below either way
    CHECK(rig.upstream.calls("abortexposure") == 0);
    abort_waits.release();
    start_body.release();
    starter.join();
    aborter.join();
    const auto puts = rig.puts();
    REQUIRE(puts.size() >= 2);
    CHECK(puts[puts.size() - 2] == "startexposure");
    CHECK(puts.back() == "abortexposure");
    CHECK(rig.driver->get_camera_state() == CameraState::Idle);  // read back after the abort
}

TEST_CASE("Remote Alpaca Camera Driver - the setters are forwarded, written through and read back",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    // No asymmetric binning: the upstream sets BinY with BinX, and the read-back after the PUT shows it.
    c.set_bin_x(2);
    CHECK(c.get_bin_x() == 2);
    CHECK(c.get_bin_y() == 2);
    // The gain: written through, and ElectronsPerADU, which follows it, read again.
    CHECK(c.get_electrons_per_adu() == 2.9);
    c.set_gain(50);
    CHECK(c.get_gain() == 50);
    CHECK(c.get_electrons_per_adu() == Catch::Approx(2.5));
    c.set_offset(7);
    CHECK(c.get_offset() == 7);
    c.set_readout_mode(1);
    CHECK(c.get_readout_mode() == 1);
    c.set_num_y(3);
    c.set_start_x(1);
    CHECK(c.get_num_y() == 3);
    CHECK(c.get_start_x() == 1);
    c.set_cooler_on(true);
    CHECK(c.get_cooler_on());
    c.set_set_ccd_temperature(-15.5);
    CHECK(c.get_set_ccd_temperature() == -15.5);
    // The upstream holds them: the poll does not ask, and a reconnect reads the same values.
    c.set_connected(false);
    rig.connect();
    CHECK(c.get_bin_y() == 2);
    CHECK(c.get_gain() == 50);
    CHECK(c.get_set_ccd_temperature() == -15.5);
    CHECK(c.get_cooler_on());
    // PulseGuide: forwarded, IsPulseGuiding written true at once, the end left to the poll.
    c.pulse_guide(2, 500);
    CHECK(c.get_is_pulse_guiding());
    rig.upstream.finish_pulse();
    rig.poll();
    CHECK_FALSE(c.get_is_pulse_guiding());
    // A write the upstream refuses while it exposes passes through and writes nothing. (Back to a frame that fits the
    // sensor at bin 1 first: StartExposure checks it.)
    c.set_bin_x(1);
    c.set_start_x(0);
    c.start_exposure(10.0, true);
    CHECK(alpaca_error_message([&] { c.set_gain(60); }, AlpacaError::InvalidOperation) ==
          kPrefix + "The camera is exposing");
    CHECK(c.get_gain() == 50);
}

TEST_CASE("Remote Alpaca Camera Driver - StartY, FastReadout and SubExposureDuration are forwarded and written through",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    // The scripted camera has neither FastReadout nor SubExposureDuration: this upstream takes both writes.
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (request.method == "PUT" && (request.url.find("/fastreadout") != std::string::npos ||
                                        request.url.find("/subexposureduration") != std::string::npos)) {
            return alpacacore::util::HttpResponse{
                200, R"({"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":0,"ErrorMessage":""})", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& c = *rig.driver;
    c.set_start_y(1);
    CHECK(c.get_start_y() == 1);
    c.set_fast_readout(true);
    CHECK(c.get_fast_readout());
    c.set_sub_exposure_duration(2.5);
    CHECK(c.get_sub_exposure_duration() == 2.5);
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "starty") == 1);
    CHECK(std::count(puts.begin(), puts.end(), "fastreadout") == 1);
    CHECK(std::count(puts.begin(), puts.end(), "subexposureduration") == 1);
}

// The upstream's limits for another mode or bin: each differs from the scripted camera's own.
struct NewLimits {
    const char* member;
    const char* value;
};
constexpr NewLimits kNewLimits[] = {{"cameraxsize", "12"},
                                    {"cameraysize", "10"},
                                    {"maxadu", "4095"},
                                    {"maxbinx", "3"},
                                    {"maxbiny", "5"},
                                    {"gainmin", "11"},
                                    {"gainmax", "77"},
                                    {"offsetmin", "3"},
                                    {"offsetmax", "33"},
                                    {"electronsperadu", "0.4"},
                                    {"fullwellcapacity", "1234.0"},
                                    {"exposuremin", "0.5"},
                                    {"exposuremax", "600.0"},
                                    {"exposureresolution", "0.25"},
                                    {"gains", R"(["Low","High"])"},
                                    {"offsets", R"(["Dark"])"},
                                    {"numx", "9"},
                                    {"numy", "7"},
                                    {"startx", "2"},
                                    {"starty", "1"},
                                    {"gain", "12"},
                                    {"offset", "4"}};

TEST_CASE("Remote Alpaca Camera Driver - a readout mode, fast readout or bin write reads the upstream's limits again",
          "[remotealpaca][camera][unit][issue3911]") {
    const std::string write = GENERATE("ReadoutMode", "FastReadout", "BinX", "BinY");
    CAPTURE(write);
    Rig rig;
    std::atomic<bool> changed{false};
    // The write itself changes the limits, so a read-back that ran before it would miss them.
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        const bool limits_write = request.method == "PUT" && (request.url.find("/readoutmode") != std::string::npos ||
                                                              request.url.find("/fastreadout") != std::string::npos ||
                                                              request.url.find("/bin") != std::string::npos);
        if (!limits_write) return rig.upstream.answer(request);
        for (const auto& limit : kNewLimits) rig.upstream.set(limit.member, limit.value);
        changed.store(true);
        return alpacacore::util::HttpResponse{
            200, R"({"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":0,"ErrorMessage":""})", {}};
    });
    rig.connect();
    auto& c = *rig.driver;
    REQUIRE(c.get_max_adu() == 65535);
    require_alpaca_error([&] { (void)c.get_gains(); }, AlpacaError::NotImplemented);
    if (write == "ReadoutMode") {
        c.set_readout_mode(1);
    } else if (write == "FastReadout") {
        c.set_fast_readout(true);
    } else if (write == "BinX") {
        c.set_bin_x(2);
    } else {
        c.set_bin_y(2);
    }
    REQUIRE(changed.load());
    CHECK(c.get_camera_x_size() == 12);
    CHECK(c.get_camera_y_size() == 10);
    CHECK(c.get_max_adu() == 4095);
    CHECK(c.get_max_bin_x() == 3);
    CHECK(c.get_max_bin_y() == 5);
    CHECK(c.get_gain_min() == 11);
    CHECK(c.get_gain_max() == 77);
    CHECK(c.get_offset_min() == 3);
    CHECK(c.get_offset_max() == 33);
    CHECK(c.get_electrons_per_adu() == 0.4);
    CHECK(c.get_full_well_capacity() == 1234.0);
    CHECK(c.get_exposure_min() == 0.5);
    CHECK(c.get_exposure_max() == 600.0);
    CHECK(c.get_exposure_resolution() == 0.25);
    CHECK(c.get_gains() == std::vector<std::string>{"Low", "High"});
    CHECK(c.get_offsets() == std::vector<std::string>{"Dark"});
    CHECK(c.get_num_x() == 9);
    CHECK(c.get_num_y() == 7);
    CHECK(c.get_start_x() == 2);
    CHECK(c.get_start_y() == 1);
    CHECK(c.get_gain() == 12);
    CHECK(c.get_offset() == 4);
}

TEST_CASE("Remote Alpaca Camera Driver - a bin write on an ICameraV1 upstream asks for no later member",
          "[remotealpaca][camera][unit][issue3911]") {
    Rig rig;
    rig.upstream.set("interfaceversion", "1");
    rig.connect();
    rig.upstream.set("maxadu", "4095");
    rig.driver->set_bin_x(2);
    CHECK(rig.driver->get_max_adu() == 4095);
    for (const char* member :
         {"gain", "gainmax", "gainmin", "gains", "exposuremax", "offset", "offsetmax", "offsets"}) {
        INFO(member);
        CHECK(rig.upstream.calls(member) == 0);
    }
}

TEST_CASE("Remote Alpaca Camera Driver - the image cap follows a sensor size a readout mode changed",
          "[remotealpaca][camera][unit][issue3911]") {
    Rig rig;
    rig.upstream.set("sensortype", "0");
    rig.connect();
    rig.upstream.set("cameraxsize", "6248");
    rig.upstream.set("cameraysize", "4176");
    rig.driver->set_readout_mode(1);
    rig.driver->start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    (void)rig.driver->get_image_array();
    std::size_t cap = 0;
    for (const auto& request : rig.http.requests()) {
        if (request.url.find("/imagearray") != std::string::npos) cap = request.max_body_bytes;
    }
    CHECK(cap == remote::image_fetch_bounds(6248, 4176, 1).max_body_bytes);
}

// A read-back after a command the upstream took gets no usable reply: the command does not fail, the value held stays
// until the next poll (CameraState) or the next Connect (the settings and the gain figures read there).
TEST_CASE(
    "Remote Alpaca Camera Driver - an AbortExposure whose CameraState read-back gets no reply leaves it to the poll",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    std::atomic<bool> silent{false};
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (silent.load() && request.method == "GET" && request.url.find("/camerastate") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(30.0, true);
    silent.store(true);
    CHECK(error_code_of([&] { c.abort_exposure(); }) == 0);
    CHECK(rig.upstream.calls("abortexposure") == 1);
    CHECK(c.get_camera_state() == CameraState::Exposing);  // the start's write-through: the read-back got nothing
    CHECK(c.get_link_fault().empty());
    silent.store(false);
    rig.poll();
    CHECK(c.get_camera_state() == CameraState::Idle);
}

TEST_CASE("Remote Alpaca Camera Driver - a bin write whose geometry read-back gets no reply keeps the values held",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    std::atomic<bool> silent{false};
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (silent.load() && request.method == "GET" && request.url.find("/biny") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& c = *rig.driver;
    silent.store(true);
    CHECK(error_code_of([&] { c.set_bin_x(2); }) == 0);
    CHECK(c.get_bin_x() == 2);
    CHECK(c.get_bin_y() == 1);  // the upstream set it to 2 with BinX; the read-back got nothing
    CHECK(c.get_link_fault().empty());
    silent.store(false);
    c.set_connected(false);
    rig.connect();
    CHECK(c.get_bin_y() == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - a gain write whose ElectronsPerADU read-back gets no reply keeps the figure",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    std::atomic<bool> silent{false};
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (silent.load() && request.method == "GET" && request.url.find("/electronsperadu") != std::string::npos) {
            return alpacacore::util::HttpResponse{500, "", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    auto& c = *rig.driver;
    silent.store(true);
    CHECK(error_code_of([&] { c.set_gain(50); }) == 0);
    CHECK(c.get_gain() == 50);
    CHECK(c.get_electrons_per_adu() == 2.9);  // the upstream's figure for gain 50 is 2.5; the read-back got nothing
    CHECK(c.get_link_fault().empty());
}

TEST_CASE(
    "Remote Alpaca Camera Driver - a SensorType or CameraState outside the ASCOM enumeration is a DriverException",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("sensortype", "9");
    rig.upstream.set("camerastate", "9");
    rig.connect();
    auto& c = *rig.driver;
    CHECK(alpaca_error_message([&] { (void)c.get_sensor_type(); }, AlpacaError::DriverException) ==
          "Upstream SensorType 9 is not an ASCOM SensorType");
    CHECK(alpaca_error_message([&] { (void)c.get_camera_state(); }, AlpacaError::DriverException) ==
          "Upstream CameraState 9 is not an ASCOM CameraState");
}

// A poll that reads ImageReady false while an image downloads (another client of the shared upstream started an
// exposure) starts a new exposure here: the download still answers its reader, but is not held, so the next read
// downloads the new exposure's image.
TEST_CASE("Remote Alpaca Camera Driver - an image downloaded across another client's exposure is answered, not held",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    alpacacore::test::Latch download;
    std::atomic<bool> hold{true};  // only the first download holds, after the upstream read the image out
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        auto response = rig.upstream.answer(request);
        if (request.url.find("/imagearray") != std::string::npos && hold.exchange(false)) download.block();
        return response;
    });
    const auto other_put = [&](const std::string& member, const std::string& body) {
        FakeHttpClient::Request request;
        request.method = "PUT";
        request.url = "http://127.0.0.1:11111/api/v1/camera/0/" + member;
        request.form_body = body + "&ClientID=99&ClientTransactionID=1";
        (void)rig.upstream.answer(request);
    };
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    alpacacore::ImageArray first;
    int code = -2;
    std::thread reader([&] { code = alpacacore::test::worker_code_of([&] { first = c.get_image_array(); }); });
    CHECK(download.wait_entered());  // CHECK, not REQUIRE: the thread is joined below either way
    other_put("numx", "NumX=4");
    other_put("startexposure", "Duration=1&Light=True");
    rig.clock.advance(std::chrono::seconds(1));
    (void)rig.clock.wait_for_woken_settled(kRendezvous);
    download.release();
    reader.join();
    CHECK(code == 0);
    check_image(first, 8, 6);  // the image its reader asked for
    CHECK_FALSE(c.get_image_ready());
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    check_image(c.get_image_array(), 4, 6);  // the new exposure's, not the one downloaded across it
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - Value range validation", "[remotealpaca][camera][unit]") {
    SECTION("an argument invalid whatever the camera is: InvalidValue before NotConnected, and sends nothing") {
        Rig rig;
        auto& c = *rig.driver;
        require_alpaca_error([&] { c.start_exposure(nan(), true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.start_exposure(-1.0, true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_bin_x(0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_num_y(-1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_start_x(-1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_set_ccd_temperature(nan()); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_readout_mode(-1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_sub_exposure_duration(-1.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.pulse_guide(4, 100); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.pulse_guide(0, -1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.pulse_guide(0, 60001); }, AlpacaError::InvalidValue);  // kDefaultMaxPulseGuideMs
        CHECK(rig.http.calls() == 0);
    }
    SECTION("a bound the Connect read: InvalidValue once connected, before any call") {
        Rig rig;
        rig.connect();
        auto& c = *rig.driver;
        const int puts = static_cast<int>(rig.puts().size());
        require_alpaca_error([&] { c.set_bin_x(3); }, AlpacaError::InvalidValue);                  // above MaxBinX 2
        require_alpaca_error([&] { c.set_readout_mode(2); }, AlpacaError::InvalidValue);           // two ReadoutModes
        require_alpaca_error([&] { c.start_exposure(7200.0, true); }, AlpacaError::InvalidValue);  // above 3600 s
        CHECK(static_cast<int>(rig.puts().size()) == puts);
    }
    SECTION("the frame and the gain are the upstream's to judge: its InvalidValue passes through unchanged") {
        Rig rig;
        rig.connect();
        auto& c = *rig.driver;
        c.set_num_x(9);  // the setter takes it; StartExposure refuses it (ConformU's Reject Bad XSize)
        CHECK(alpaca_error_message([&] { c.start_exposure(1.0, true); }, AlpacaError::InvalidValue) ==
              kPrefix + "The frame is off the sensor");
        CHECK(c.get_camera_state() == CameraState::Idle);  // a refused start writes nothing through
        rig.upstream.set_put_error("gain", 0x401, "Gain 500 is outside 0 to 100");
        CHECK(alpaca_error_message([&] { c.set_gain(500); }, AlpacaError::InvalidValue) ==
              kPrefix + "Gain 500 is outside 0 to 100");
        CHECK(c.get_gain() == 10);
    }
    SECTION("the factory refuses each config field out of range before any network call") {
        alpacacore::test::FakeTaskClock clock;
        FakeHttpClient http;
        for (const auto bad : {std::chrono::seconds(0), std::chrono::seconds(61)}) {
            require_alpaca_error(
                [&] { (void)remote::create_remotealpaca_camera(0, Rig::config(bad), http.client(), {}, clock); },
                AlpacaError::InvalidValue);
        }
        remote::RemoteDeviceConfig config = Rig::config(std::chrono::seconds(2));
        config.port = 0;
        require_alpaca_error([&] { (void)remote::create_remotealpaca_camera(0, config, http.client(), {}, clock); },
                             AlpacaError::InvalidValue);
        CHECK(http.calls() == 0);
    }
}

TEST_CASE("Remote Alpaca Camera Driver - Connect and Disconnect are forwarded to the upstream",
          "[remotealpaca][camera][unit]") {
    SECTION("Platform 7 upstream (ICameraV4): Connect and Disconnect") {
        Rig rig;
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 1);
        CHECK(rig.upstream.upstream_connected());
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 1);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
    SECTION("an ICameraV3 upstream has no Connect: Connected, and it keeps Offset") {
        Rig rig;
        rig.upstream.set("interfaceversion", "3");
        rig.connect();
        CHECK(rig.upstream.calls("connect") == 0);
        CHECK(rig.upstream.upstream_connected());
        CHECK(rig.driver->get_offset() == 5);
        rig.driver->set_connected(false);
        CHECK(rig.upstream.calls("disconnect") == 0);
        CHECK_FALSE(rig.upstream.upstream_connected());
    }
}

TEST_CASE("Remote Alpaca Camera Driver - State machine contracts", "[remotealpaca][camera][unit]") {
    Rig rig;
    auto& c = *rig.driver;
    CHECK_FALSE(c.get_connected());
    CHECK(c.get_device_state().empty());
    require_alpaca_error([&] { (void)c.get_camera_state(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { c.start_exposure(1.0, true); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { c.abort_exposure(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { c.set_gain(1); }, AlpacaError::NotConnected);
    CHECK(rig.http.calls() == 0);

    rig.connect();
    CHECK(c.get_camera_state() == CameraState::Idle);  // idle after Connect
    CHECK_FALSE(c.get_image_ready());
    rig.driver->set_connected(true);  // idempotent: no second forward
    CHECK(rig.upstream.calls("connect") == 1);

    // A refused StartExposure is a lost link at once (decision 0009 point 2(a)): NotConnected, and AbortExposure too.
    rig.http.refuse_next(1);
    require_alpaca_error([&] { c.start_exposure(1.0, true); }, AlpacaError::NotConnected);
    CHECK_FALSE(c.get_connected());
    CHECK(c.get_device_state().empty());
    require_alpaca_error([&] { c.abort_exposure(); }, AlpacaError::NotConnected);
    CHECK(c.get_link_fault().find("connection refused") != std::string::npos);
    // Nothing relinks by itself (decision 0009 rule 4): the poll ended.
    const int calls = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(60));
    CHECK(rig.http.calls() == calls);
    // Only the client's Connect relinks.
    rig.connect();
    CHECK(c.get_link_fault().empty());
    CHECK(c.get_camera_state() == CameraState::Idle);

    // A refused image download loses the link too.
    rig.http.refuse_next(1);
    require_alpaca_error([&] { (void)c.get_image_array(); }, AlpacaError::NotConnected);
    CHECK_FALSE(c.get_connected());
    rig.connect();

    // Disconnected by the client: NotConnected again, and the poll ended.
    c.set_connected(false);
    require_alpaca_error([&] { (void)c.get_ccd_temperature(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_camera_x_size(); }, AlpacaError::NotConnected);
    CHECK(c.get_can_abort_exposure());  // the last Connect's value
    const int after = rig.http.calls();
    rig.clock.advance(std::chrono::seconds(10));
    CHECK(rig.http.calls() == after);
}

TEST_CASE("Remote Alpaca Camera Driver - members an older upstream lacks are not implemented and never called",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    // An ICameraV1 upstream has none of the ICameraV2 and V3 members.
    rig.upstream.set("interfaceversion", "1");
    rig.connect();  // the missing members are never asked: the Connect stands
    auto& c = *rig.driver;
    const std::string lacks = "Upstream 127.0.0.1:11111 device 0 is an ICameraV1 and has no ";
    CHECK(alpaca_error_message([&] { (void)c.get_gain(); }, AlpacaError::NotImplemented) == lacks + "Gain");
    CHECK(alpaca_error_message([&] { (void)c.get_exposure_max(); }, AlpacaError::NotImplemented) ==
          lacks + "ExposureMax");
    CHECK(alpaca_error_message([&] { (void)c.get_offset(); }, AlpacaError::NotImplemented) == lacks + "Offset");
    CHECK(alpaca_error_message([&] { (void)c.get_sensor_name(); }, AlpacaError::NotImplemented) ==
          lacks + "SensorName");
    CHECK(alpaca_error_message([&] { c.set_gain(5); }, AlpacaError::NotImplemented) == lacks + "Gain");
    CHECK(alpaca_error_message([&] { c.set_offset(5); }, AlpacaError::NotImplemented) == lacks + "Offset");
    CHECK(alpaca_error_message([&] { c.set_readout_mode(0); }, AlpacaError::NotImplemented) == lacks + "ReadoutMode");
    CHECK(alpaca_error_message([&] { c.set_fast_readout(true); }, AlpacaError::NotImplemented) ==
          lacks + "FastReadout");
    CHECK_FALSE(c.get_can_fast_readout());
    // With no ExposureMin, StartExposure goes to the upstream as asked.
    c.start_exposure(0.0, true);
    CHECK(rig.upstream.last_start() == "0 true");
    rig.poll();
    CHECK(alpaca_error_message([&] { (void)c.get_percent_completed(); }, AlpacaError::NotImplemented) ==
          lacks + "PercentCompleted");
    for (const char* member : {"gain", "gainmax", "offset", "exposuremax", "sensorname", "readoutmodes",
                               "percentcompleted", "subexposureduration", "fastreadout"}) {
        INFO(member);
        CHECK(rig.upstream.calls(member) == 0);
    }
    CHECK(c.get_link_fault().empty());
    // A member the upstream itself lacks answers its own NotImplemented, unchanged (decision 0023 rule 5).
    CHECK(alpaca_error_message([&] { (void)c.get_heat_sink_temperature(); }, AlpacaError::NotImplemented) ==
          kPrefix + "HeatSinkTemperature is not implemented");
    // ImageArrayVariant is COM only; actions and Command* are not forwarded.
    require_alpaca_error([&] { (void)c.get_image_array_variant(); }, AlpacaError::NotImplemented);
    CHECK(c.get_supported_actions().empty());
    CHECK_FALSE(c.can_action("anything"));
    require_alpaca_error([&] { (void)c.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)c.command_blind("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.command_bool("x", false); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.command_string("x", false); }, AlpacaError::NotImplemented);
    CHECK(rig.upstream.calls("action") == 0);
}

TEST_CASE("Remote Alpaca Camera Driver - an upstream error passes through unchanged with its host",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    rig.upstream.set_put_error("startexposure", 0x40B, "the shutter is jammed");
    CHECK(alpaca_error_message([&] { c.start_exposure(1.0, true); }, AlpacaError::InvalidOperation) ==
          kPrefix + "the shutter is jammed");
    // A refused start wrote nothing through, and an answered error is not a transport failure: the link stays up.
    CHECK(c.get_camera_state() == CameraState::Idle);
    CHECK(c.get_connected());
    CHECK(c.get_link_fault().empty());
    // An upstream error on a polled member is kept in the frame and answered by its getter.
    rig.upstream.set_error("ccdtemperature", 0x500, "the sensor thermistor is open");
    rig.poll();
    CHECK(alpaca_error_message([&] { (void)c.get_ccd_temperature(); }, 0x500) ==
          kPrefix + "the sensor thermistor is open");
    CHECK(c.get_link_fault().empty());
}

TEST_CASE("Remote Alpaca Camera Driver - Connect refuses an upstream that is this server",
          "[remotealpaca][camera][unit]") {
    // This server listens on every address (a wildcard bind) on the upstream's port: 127.0.0.1 is one of its own.
    Rig rig([] { return std::vector<remote::ServerAddress>{{"0.0.0.0", kUpstreamPort}}; });
    const std::string text =
        alpaca_error_message([&] { rig.driver->set_connected(true); }, AlpacaError::DriverException);
    CHECK(text.find("is this server") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.http.calls() == 0);
}

TEST_CASE("Remote Alpaca Camera Driver - the image download's cap and timeout follow the sensor",
          "[remotealpaca][camera][unit]") {
    // A 6248 x 4176 monochrome sensor (an IMX455): four bytes an element and 64 KiB over, and at 1 MiB/s that body
    // takes about 100 s, so the timeout is 5 s plus that.
    const auto mono = remote::image_fetch_bounds(6248, 4176, 1);
    CHECK(mono.max_body_bytes == std::size_t{6248} * 4176 * 4 + 65536);
    CHECK(mono.timeout == std::chrono::milliseconds(5000) +
                              std::chrono::milliseconds(mono.max_body_bytes * 1000 / remote::kImageTransferFloor));
    // A Color sensor's three planes: three times the elements.
    CHECK(remote::image_fetch_bounds(6248, 4176, 3).max_body_bytes == std::size_t{6248} * 4176 * 12 + 65536);
    // A small sensor still takes a JSON error reply (1 MiB), and its timeout is past the 5 s per-call one.
    const auto small = remote::image_fetch_bounds(8, 6, 1);
    CHECK(small.max_body_bytes == alpacacore::util::kHttpMaxResponseBytes);
    CHECK(small.timeout > std::chrono::milliseconds(5000));
    // A sensor size the upstream did not answer, or one larger than any real sensor, takes the ceilings.
    for (const auto& bounds : {remote::image_fetch_bounds(0, 0, 1), remote::image_fetch_bounds(1 << 20, 1 << 20, 3)}) {
        CHECK(bounds.max_body_bytes == remote::kImageBodyCeiling);
        CHECK(bounds.timeout == remote::kImageFetchTimeoutCeiling);
    }
}

// The client's ImageBytes decode (remote_alpaca_client.h): rank 3 in the wire's x-major order, every integer type it
// reads, and each malformed reply a transport error, never an image.
TEST_CASE("Remote Alpaca client - get_image_array decodes ImageBytes and refuses a malformed reply",
          "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    std::string body;
    std::string content_type = "application/imagebytes";
    http.set_responder(
        [&](const FakeHttpClient::Request&) { return alpacacore::util::HttpResponse{200, body, content_type}; });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    const auto get = [&] { return client.get_image_array(std::size_t{1} << 20, std::chrono::seconds(10)); };

    // Rank 3, 2 x 1 pixels, Int32: the wire is x, then y, then the plane.
    std::string data;
    for (const std::int32_t value : {1, 2, 3, -4, 5, 6}) {
        for (int shift = 0; shift < 32; shift += 8)
            data += static_cast<char>((static_cast<std::uint32_t>(value) >> shift) & 0xFF);
    }
    body = image_bytes(0, 2, 3, 2, 1, 3, data);
    const auto color = get();
    CHECK(color.rank == 3);
    CHECK(color.width == 2);
    CHECK(color.height == 1);
    CHECK(color.data == std::vector<std::int32_t>{1, 2, 3, -4, 5, 6});
    // Int16 keeps its sign, Byte and UInt16 are unsigned.
    body = image_bytes(0, 1, 2, 1, 1, 0, std::string("\xFE\xFF", 2));
    CHECK(get().data == std::vector<std::int32_t>{-2});
    body = image_bytes(0, 8, 2, 1, 1, 0, std::string("\xFE\xFF", 2));
    CHECK(get().data == std::vector<std::int32_t>{65534});
    body = image_bytes(0, 6, 2, 1, 1, 0, std::string("\xC8", 1));
    CHECK(get().data == std::vector<std::int32_t>{200});
    body = image_bytes(0, 9, 2, 1, 1, 0, std::string("\xFF\xFF\xFF\x7F", 4));  // UInt32 at INT32_MAX
    CHECK(get().data == std::vector<std::int32_t>{2147483647});

    const auto refused = [&](const char* why) {
        INFO(why);
        return alpaca_error_message([&] { (void)get(); }, AlpacaError::DriverException);
    };
    body = image_bytes(0, 8, 2, 2, 2, 0, std::string(7, '\0'));  // 4 UInt16 need 8 bytes
    CHECK(refused("short data").find("is shorter than its shape") != std::string::npos);
    body = image_bytes(0, 3, 2, 1, 1, 0, std::string(8, '\0'));  // Double
    CHECK(refused("double").find("TransmissionElementType 3") != std::string::npos);
    body = image_bytes(0, 9, 2, 1, 1, 0, std::string("\xFF\xFF\xFF\xFF", 4));  // UInt32 above INT32_MAX
    CHECK(refused("uint32").find("above the Int32 range") != std::string::npos);
    body = image_bytes(0, 2, 3, 1, 1, 4, std::string(16, '\0'));  // four planes
    CHECK(refused("planes").find("shape") != std::string::npos);
    body = image_bytes(0, 2, 2, 0xFFFFFFFFu, 0xFFFFFFFFu, 0, std::string(4, '\0'));  // a shape that would overflow
    CHECK(refused("overflow").find("shape") != std::string::npos);
    body = std::string(10, '\0');
    CHECK(refused("metadata").find("44-byte metadata") != std::string::npos);
    // An ImageBytes error: the number unchanged, the text from DataStart with the host in front.
    body = image_bytes(0x40B, 0, 0, 0, 0, 0, "not ready");
    CHECK(alpaca_error_message([&] { (void)get(); }, AlpacaError::InvalidOperation) == kPrefix + "not ready");
    // The request asked for ImageBytes, with the cap and the timeout given.
    const auto requests = http.requests();
    REQUIRE_FALSE(requests.empty());
    CHECK(requests.back().accept == "application/imagebytes");
    CHECK(requests.back().max_body_bytes == std::size_t{1} << 20);
    CHECK(requests.back().timeout == std::chrono::seconds(10));
}

TEST_CASE("Remote Alpaca client - get_image_array refuses a reply it cannot read before decoding it",
          "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    alpacacore::util::HttpResponse reply{200, {}, "application/imagebytes"};
    http.set_responder([&](const FakeHttpClient::Request&) { return reply; });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    const auto refused = [&](const char* why) {
        INFO(why);
        return alpaca_error_message(
            [&] { (void)client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10)); },
            AlpacaError::DriverException);
    };
    const auto with_field = [](std::string body, std::size_t at, std::uint32_t value) {
        for (std::size_t i = 0; i < 4; ++i) body[at + i] = static_cast<char>((value >> (8 * i)) & 0xFF);
        return body;
    };
    const std::string good = image_bytes(0, 6, 2, 1, 1, 0, std::string("\x01", 1));

    http.fail_next(1);  // a timeout or a dropped connection
    CHECK(refused("no reply").rfind(kPrefix + "no reply to imagearray: ", 0) == 0);
    reply = {500, good, "application/imagebytes"};
    CHECK(refused("status") == kPrefix + "HTTP status 500 for imagearray");
    // A body too large to be an Alpaca error, named by its Content-Type.
    reply = {200, std::string(alpacacore::util::kHttpMaxResponseBytes + 1, ' '), "text/html"};
    CHECK(refused("large") == kPrefix + "the reply to imagearray is " +
                                  std::to_string(alpacacore::util::kHttpMaxResponseBytes + 1) +
                                  " bytes of text/html, not ImageBytes; this server reads only ImageBytes images");
    // Exactly the cap is still read as an Alpaca reply, which this body is not.
    reply = {200, std::string(alpacacore::util::kHttpMaxResponseBytes, ' '), "text/html"};
    CHECK(refused("at the cap").find("is not an Alpaca JSON object") != std::string::npos);
    reply.body = std::string(alpacacore::util::kHttpMaxResponseBytes + 1, ' ');
    reply.content_type.clear();
    CHECK(refused("large, untyped").find("bytes of no Content-Type, not ImageBytes") != std::string::npos);
    reply = {200, with_field(good, 0, 2), "application/imagebytes"};
    CHECK(refused("version").find("has metadata version 2, not 1") != std::string::npos);
    reply.body = with_field(good, 16, 43);
    CHECK(refused("DataStart inside the metadata").find("has a DataStart outside the reply") != std::string::npos);
    reply.body = with_field(good, 16, static_cast<std::uint32_t>(good.size() + 1));
    CHECK(refused("DataStart past the end").find("has a DataStart outside the reply") != std::string::npos);
    reply.body = with_field(good, 16, static_cast<std::uint32_t>(good.size()));  // DataStart at the end: no data
    CHECK(refused("DataStart at the end").find("is shorter than its shape") != std::string::npos);
    reply.body = with_field(good, 4, 0x80000000u);
    CHECK(refused("ErrorNumber").find("has an ErrorNumber outside int") != std::string::npos);
    reply.body = image_bytes(0x7FFFFFFF, 0, 0, 0, 0, 0, "x");  // the largest int is an error number, not a refusal
    CHECK(alpaca_error_message([&] { (void)client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10)); },
                               0x7FFFFFFF) == kPrefix + "x");
    reply.body = image_bytes(0x40B, 0, 0, 0, 0, 0, "");  // an error with an empty message: 44 bytes, DataStart 44
    CHECK(alpaca_error_message([&] { (void)client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10)); },
                               AlpacaError::InvalidOperation) == kPrefix);
    for (const std::uint32_t big : {0x7FFFFFFFu}) {  // INT_MAX is a shape that fits int but not the data
        reply.body = image_bytes(0, 6, 2, big, 1, 0, std::string("\x01", 1));
        CHECK(refused("width INT_MAX").find("is shorter than its shape") != std::string::npos);
        reply.body = image_bytes(0, 6, 2, 1, big, 0, std::string("\x01", 1));
        CHECK(refused("height INT_MAX").find("is shorter than its shape") != std::string::npos);
    }
    reply.body = image_bytes(0, 1, 3, 1, 1, 3, std::string(3, '\0'));  // rank 3 Int16 needs 6 bytes
    CHECK(refused("short rank 3").find("is shorter than its shape") != std::string::npos);
    // An image wider or taller than 42 pixels.
    reply.body = image_bytes(0, 6, 2, 43, 1, 0, std::string(43, '\x01'));
    auto wide = client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10));
    CHECK(wide.width == 43);
    CHECK(wide.data.size() == 43);
    reply.body = image_bytes(0, 6, 2, 1, 43, 0, std::string(43, '\x01'));
    auto tall = client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10));
    CHECK(tall.height == 43);
    CHECK(tall.data.size() == 43);
    reply.body = good;
    CHECK(client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10)).data == std::vector<std::int32_t>{1});
}

TEST_CASE("Remote Alpaca client - get_image_array takes only the ImageBytes Content-Type",
          "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    const std::string good = image_bytes(0, 6, 2, 1, 1, 0, std::string("\x01", 1));
    std::string type;
    http.set_responder([&](const FakeHttpClient::Request&) { return alpacacore::util::HttpResponse{200, good, type}; });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    const auto accepted = [&](const char* content_type) {
        type = content_type;
        INFO(content_type);
        try {
            return client.get_image_array(std::size_t{4} << 20, std::chrono::seconds(10)).data ==
                   std::vector<std::int32_t>{1};
        } catch (const alpacacore::AlpacaException&) {
            return false;
        }
    };
    // Accepted: the exact type in any case, or followed by a parameter after ';', ' ' or a tab.
    for (const char* ok :
         {"application/imagebytes", "Application/ImageBytes", "application/imagebytes;q=1",
          "application/imagebytes; charset=binary", "application/imagebytes x", "application/imagebytes\tx"})
        CHECK(accepted(ok));
    // Refused: one character off at the end or at the start, or a longer type that continues the name.
    for (const char* bad : {"application/imagebytez", "xpplication/imagebytes", "application/imagebytesX",
                            "application/imagebyte", "application/imagebytes,x"})
        CHECK_FALSE(accepted(bad));
    // A long parameter list: only the character right after the name decides, not one further along.
    for (const char* ok : {"application/imagebytes;charset=binary;profile=alpaca",
                           "application/imagebytes ;charset=binary;profile=alpaca",
                           "application/imagebytes\t;charset=binary;profile=alpaca"})
        CHECK(accepted(ok));
    CHECK_FALSE(accepted("application/imagebytesX;charset=binary;profile=alpaca"));
}

TEST_CASE("Remote Alpaca client - get_utc_time reads the ASCOM UTC form and refuses any other",
          "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    std::string value;
    http.set_responder([&](const FakeHttpClient::Request&) {
        return alpacacore::util::HttpResponse{
            200,
            "{\"Value\":\"" + value + "\",\"ClientTransactionID\":1,\"ServerTransactionID\":1,\"ErrorNumber\":0}",
            {}};
    });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    value = "2026-11-26T12:00:00";
    const auto noon = client.get_utc_time("lastexposurestarttime");
    CHECK(noon == alpacacore::test::parse_timestamp("2026-11-26T12:00:00.000Z"));
    value = "2026-11-26T12:00:00.25Z";
    CHECK(client.get_utc_time("lastexposurestarttime") - noon == std::chrono::milliseconds(250));
    value = "2026-11-26T12:00:00.2500000000000000000000000Z";  // 25 digits: the ones past the ninth add nothing
    CHECK(client.get_utc_time("lastexposurestarttime") - noon == std::chrono::milliseconds(250));
    value = "2026-11-26T12:00:00." + std::string(22, '0') + "Z";  // the Z at index 42
    CHECK(client.get_utc_time("lastexposurestarttime") == noon);
    for (const char* bad : {"2026-11-26 12:00:00", "2026-11-26T1a:00:00", "2026-13-26T12:00:00", "2026-02-30T12:00:00",
                            "2026-11-26T12:00:00.", "2026-11-26T12:00:00+01:00", "yesterday",
                            // a non-digit first or second in a pair that still lands in range
                            "20:6-11-26T12:00:00", "2026-11-26T1/:00:00"}) {
        INFO(bad);
        value = bad;
        require_alpaca_error([&] { (void)client.get_utc_time("lastexposurestarttime"); }, AlpacaError::DriverException);
    }
}

TEST_CASE("Remote Alpaca client - get_utc_time takes every field at its edges", "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    std::string value;
    http.set_responder([&](const FakeHttpClient::Request&) {
        return alpacacore::util::HttpResponse{
            200,
            "{\"Value\":\"" + value + "\",\"ClientTransactionID\":1,\"ServerTransactionID\":1,\"ErrorNumber\":0}",
            {}};
    });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    const auto read = [&](const char* text) {
        value = text;
        INFO(text);
        return client.get_utc_time("lastexposurestarttime");
    };
    const auto noon = read("2026-11-26T12:00:00");
    CHECK(read("2026-11-26T12:34:00") - noon == std::chrono::minutes(34));
    CHECK(read("2026-11-26T12:00:07") - noon == std::chrono::seconds(7));
    CHECK(read("2026-11-26T12:59:00") - noon == std::chrono::minutes(59));
    CHECK(read("2026-11-26T12:00:60") - noon == std::chrono::seconds(60));  // a leap second
    CHECK(read("2026-11-26T23:00:00") - noon == std::chrono::hours(11));
    CHECK(noon - read("2026-11-26T00:00:00") == std::chrono::hours(12));
    CHECK(noon - read("2026-11-01T12:00:00") == std::chrono::hours(600));
    for (const char* edge : {"2026-01-15", "2026-12-01", "2000-06-15"})
        CHECK(read((std::string(edge) + "T12:00:00").c_str()) ==
              alpacacore::test::parse_timestamp(std::string(edge) + "T12:00:00.000Z"));
}

// Falsified by: remote_alpaca_client.cpp:464 `year < 1678 || year > 2261` removed: 1600 reads back as 2184 and 2300
// as 1715 (int64 nanoseconds overflow, #3215), and a non-digit century parses to a year before 0.
TEST_CASE("Remote Alpaca client - get_utc_time refuses a year the system clock cannot hold",
          "[remotealpaca][client][unit]") {
    FakeHttpClient http;
    std::string value;
    http.set_responder([&](const FakeHttpClient::Request&) {
        return alpacacore::util::HttpResponse{
            200,
            "{\"Value\":\"" + value + "\",\"ClientTransactionID\":1,\"ServerTransactionID\":1,\"ErrorNumber\":0}",
            {}};
    });
    remote::RemoteAlpacaClient client(http.client(), {"127.0.0.1", kUpstreamPort, "camera", 0}, 7);
    const auto read = [&](const char* text) {
        value = text;
        INFO(text);
        return client.get_utc_time("lastexposurestarttime");
    };
    using namespace std::chrono;
    // The first and last accepted years, each at its very edge.
    CHECK(read("1678-01-01T00:00:00") == time_point_cast<system_clock::duration>(sys_days{year{1678} / 1 / 1}));
    CHECK(read("2261-12-31T23:59:59") == time_point_cast<system_clock::duration>(
                                             sys_days{year{2261} / 12 / 31} + hours{23} + minutes{59} + seconds{59}));
    for (const char* bad :
         {"1677-12-31T23:59:59", "2262-01-01T00:00:00", "1600-01-01T00:00:00", "2300-01-01T00:00:00",
          "0050-01-01T00:00:00", "0000-01-01T00:00:00", "9999-12-31T23:59:59", "x026-11-26T12:00:00"}) {
        INFO(bad);
        value = bad;
        require_alpaca_error([&] { (void)client.get_utc_time("lastexposurestarttime"); }, AlpacaError::DriverException);
    }
}

TEST_CASE(
    "Remote Alpaca Camera Driver - the capabilities follow an upstream that answers true and keep the last "
    "Connect's value",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("canasymmetricbin", "true");
    rig.upstream.set("canfastreadout", "true");
    rig.connect();
    auto& c = *rig.driver;
    // The default script answers true for these four and false for the two above, so each getter has both answers.
    CHECK(c.get_can_asymmetric_bin());
    CHECK(c.get_can_fast_readout());
    CHECK(c.get_can_get_cooler_power());
    CHECK(c.get_can_pulse_guide());
    CHECK(c.get_can_set_ccd_temperature());
    CHECK(c.get_can_stop_exposure());
    c.set_connected(false);
    CHECK(c.get_can_asymmetric_bin());
    CHECK(c.get_can_fast_readout());
    CHECK(c.get_can_get_cooler_power());
    CHECK(c.get_can_pulse_guide());
    CHECK(c.get_can_set_ccd_temperature());
    CHECK(c.get_can_stop_exposure());
}

TEST_CASE(
    "Remote Alpaca Camera Driver - BayerOffset and FullWellCapacity and GainMin are the upstream's once connected",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    auto& c = *rig.driver;
    require_alpaca_error([&] { (void)c.get_bayer_offset_x(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_bayer_offset_y(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_full_well_capacity(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_gain_min(); }, AlpacaError::NotConnected);
    rig.connect();
    // The monochrome sensor of the default script has no Bayer offsets.
    CHECK(alpaca_error_message([&] { (void)c.get_bayer_offset_x(); }, AlpacaError::NotImplemented) ==
          kPrefix + "BayerOffsetX is not implemented: a monochrome sensor");
    CHECK(alpaca_error_message([&] { (void)c.get_bayer_offset_y(); }, AlpacaError::NotImplemented) ==
          kPrefix + "BayerOffsetY is not implemented: a monochrome sensor");
    CHECK(c.get_full_well_capacity() == 50000.0);
    CHECK(c.get_gain_min() == 0);
    c.set_connected(false);
    require_alpaca_error([&] { (void)c.get_bayer_offset_x(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_full_well_capacity(); }, AlpacaError::NotConnected);

    Rig colour;
    colour.upstream.set("bayeroffsetx", "1");
    colour.upstream.set("bayeroffsety", "1");
    colour.upstream.set("gainmin", "3");
    colour.connect();
    CHECK(colour.driver->get_bayer_offset_x() == 1);
    CHECK(colour.driver->get_bayer_offset_y() == 1);
    CHECK(colour.driver->get_gain_min() == 3);
}

// Falsified by: remotealpaca_camera_driver.cpp get_connected() returning connected_flag() alone.
TEST_CASE(
    "Remote Alpaca Camera Driver - a loss a getter latched reads Connected false at once and the next Connect "
    "relinks",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    remote::set_poll_paused_for_testing(*rig.driver, true);
    rig.poll(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)rig.driver->get_ccd_temperature(); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
    remote::set_poll_paused_for_testing(*rig.driver, false);
    rig.connect();
    CHECK(rig.upstream.calls("connect") == 2);
}

// Falsified by: remotealpaca_camera_driver.cpp:220 `consume_pending_disconnect(...)` given true as its connected-now
// argument (the queued Connect forwards a Connect upstream, and the deferred Disconnect then forwards a second one).
TEST_CASE("Remote Alpaca Camera Driver - a Connect cancelled while it waits for a Disconnect sends nothing upstream",
          "[remotealpaca][camera][unit]") {
    alpacacore::test::Latch disconnect_put;
    std::atomic<bool> hold{true};
    Rig rig;
    rig.connect();
    rig.http.set_responder([&](const alpacacore::test::FakeHttpClient::Request& request) {
        if (request.method == "PUT" && request.url.find("/disconnect") != std::string::npos && hold.exchange(false)) {
            disconnect_put.block();
        }
        return rig.upstream.answer(request);
    });
    const int connects = rig.upstream.calls("connect");
    const int disconnects = rig.upstream.calls("disconnect");
    // The sync Disconnect holds the transition lock while its PUT waits; the Connect task queues behind it, and a
    // Disconnect is recorded against that Connect.
    std::thread sync_disconnect([&] { rig.driver->set_connected(false); });
    const bool entered = disconnect_put.wait_entered();
    if (entered) {
        rig.driver->connect();
        rig.driver->disconnect();
    }
    disconnect_put.release();
    sync_disconnect.join();
    REQUIRE(entered);
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }, kRendezvous));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.upstream.calls("connect") == connects);
    CHECK(rig.upstream.calls("disconnect") == disconnects + 1);
}

TEST_CASE("Remote Alpaca Camera Driver - HasShutter and MaxBinY and OffsetMin and OffsetMax are the upstream's",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("hasshutter", "true");
    rig.upstream.set("offsetmin", "2");
    rig.connect();
    auto& c = *rig.driver;
    CHECK(c.get_has_shutter());
    CHECK(c.get_max_bin_y() == 2);
    CHECK(c.get_offset_min() == 2);
    CHECK(c.get_offset_max() == 50);
}

TEST_CASE("Remote Alpaca Camera Driver - the last SensorType and the last CameraState are served",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("sensortype", "5");
    rig.upstream.set("camerastate", "5");
    rig.connect();
    CHECK(rig.driver->get_sensor_type() == alpacacore::SensorType::LRGB);
    CHECK(rig.driver->get_camera_state() == CameraState::Error);
}

TEST_CASE("Remote Alpaca Camera Driver - FastReadout and ImageArrayVariant refuse in their own order",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    auto& c = *rig.driver;
    require_alpaca_error([&] { (void)c.get_fast_readout(); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)c.get_image_array_variant(); }, AlpacaError::NotConnected);
    rig.connect();
    // The default upstream has no FastReadout: it answers its own NotImplemented, not a value.
    require_alpaca_error([&] { (void)c.get_fast_readout(); }, AlpacaError::NotImplemented);
    require_alpaca_error([&] { (void)c.get_image_array_variant(); }, AlpacaError::NotImplemented);
}

TEST_CASE("Remote Alpaca Camera Driver - a held image is read without waiting for a command in flight",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    check_image(c.get_image_array(), 8, 6);
    REQUIRE(rig.upstream.calls("imagearray") == 1);
    alpacacore::test::Latch body;
    remote::seams_for_testing(c).command.set([&] { body.block(); });
    std::atomic<bool> queued{false};
    remote::seams_for_testing(c).command_waiting.set([&] { queued = true; });
    std::thread writer([&] { c.set_gain(5); });
    const bool entered = body.wait_entered();
    std::atomic<bool> read{false};
    std::thread reader([&] {
        (void)c.get_image_array();
        read = true;
    });
    // CHECKs, not REQUIREs: the threads are joined below either way.
    const bool answered = alpacacore::test::wait_until([&] { return read.load(); }, kRendezvous);
    CHECK(entered);
    CHECK(answered);
    CHECK_FALSE(queued.load());
    body.release();
    writer.join();
    reader.join();
}

TEST_CASE(
    "Remote Alpaca Camera Driver - an image downloaded while ImageReady reads false is not taken for the next read",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();  // no poll: the served frame still reads ImageReady false
    REQUIRE_FALSE(c.get_image_ready());
    check_image(c.get_image_array(), 8, 6);
    check_image(c.get_image_array(), 8, 6);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - an upstream that refuses one of ExposureMin and ExposureMax judges alone",
          "[remotealpaca][camera][unit]") {
    SECTION("no ExposureMin: a duration past ExposureMax goes to the upstream") {
        Rig rig;
        rig.upstream.set_error("exposuremin", 0x400, "ExposureMin is not implemented");
        rig.connect();
        require_alpaca_error([&] { rig.driver->start_exposure(7200.0, true); }, AlpacaError::InvalidValue);
        const auto puts = rig.puts();
        CHECK(std::count(puts.begin(), puts.end(), "startexposure") == 1);
    }
    SECTION("no ExposureMax: a duration below ExposureMin goes as asked") {
        Rig rig;
        rig.upstream.set_error("exposuremax", 0x400, "ExposureMax is not implemented");
        rig.connect();
        rig.driver->start_exposure(0.0, true);
        CHECK(rig.upstream.last_start() == "0 true");
    }
}

TEST_CASE(
    "Remote Alpaca Camera Driver - a StartExposure queued behind a reader keeps the reader's image out of the hold",
    "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    REQUIRE(c.get_image_ready());
    alpacacore::test::Latch start_body;
    alpacacore::test::Latch reader_body;
    std::atomic<int> bodies{0};
    remote::seams_for_testing(c).command.set([&] {
        const int n = ++bodies;
        if (n == 1) start_body.block();
        if (n == 2) reader_body.block();
    });
    std::thread starter([&] { c.start_exposure(1.0, true); });
    const bool start_entered = start_body.wait_entered();
    alpacacore::test::Latch reader_waits;
    remote::seams_for_testing(c).command_waiting.set([&] { reader_waits.block(); });
    // The reader captures the exposure count while the served frame is ready and no image is held, then queues.
    std::thread reader([&] { (void)alpacacore::test::worker_code_of([&] { (void)c.get_image_array(); }); });
    const bool queued = reader_waits.wait_entered();
    reader_waits.release();
    start_body.release();
    const bool reader_entered = reader_body.wait_entered();
    // A poll while the new exposure runs reads ImageReady false, then the exposure finishes.
    rig.poll();
    rig.upstream.finish_exposure();
    rig.poll();
    reader_body.release();
    starter.join();
    reader.join();
    REQUIRE(start_entered);
    REQUIRE(queued);
    REQUIRE(reader_entered);
    REQUIRE(c.get_image_ready());
    // The reader's download crossed a StartExposure and a not-ready poll: it was answered, not held.
    check_image(c.get_image_array(), 8, 6);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - a second exposure does not answer the first one's held image",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    check_image(c.get_image_array(), 8, 6);
    c.set_num_x(4);
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();  // the first poll after the start already reads ready
    check_image(c.get_image_array(), 4, 6);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - PulseGuide takes West and the 0 and the maximum duration",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.pulse_guide(3, 100);
    CHECK(rig.upstream.calls("pulseguide") == 1);
    CHECK(c.get_is_pulse_guiding());
    CHECK(error_code_of([&] { c.pulse_guide(0, 0); }) == 0);
    CHECK(rig.upstream.calls("pulseguide") == 2);
    CHECK(error_code_of([&] { c.pulse_guide(0, 60000); }) == 0);  // kDefaultMaxPulseGuideMs
    CHECK(rig.upstream.calls("pulseguide") == 3);
}

TEST_CASE("Remote Alpaca Camera Driver - ReadoutMode is checked against a list the upstream may not answer",
          "[remotealpaca][camera][unit]") {
    SECTION("an upstream whose ReadoutModes read failed takes any index") {
        Rig rig;
        rig.upstream.set_error("readoutmodes", 0x400, "not implemented");
        rig.connect();
        rig.driver->set_readout_mode(std::numeric_limits<int>::max());  // past any list a mutant could read
        CHECK(rig.driver->get_readout_mode() == std::numeric_limits<int>::max());
        const auto puts = rig.puts();
        CHECK(std::count(puts.begin(), puts.end(), "readoutmode") == 1);
    }
    SECTION("an index past the list names the length of the list") {
        Rig rig;
        rig.connect();
        CHECK(alpaca_error_message([&] { rig.driver->set_readout_mode(2); }, AlpacaError::InvalidValue) ==
              "ReadoutMode 2 is not one of the 2 ReadoutModes");
    }
}

TEST_CASE("Remote Alpaca Camera Driver - FastReadout is refused while the link is faulted",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.http.set_responder([&](const FakeHttpClient::Request& request) {
        if (request.method == "PUT" && request.url.find("/fastreadout") != std::string::npos) {
            return alpacacore::util::HttpResponse{
                200, R"({"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":0,"ErrorMessage":""})", {}};
        }
        return rig.upstream.answer(request);
    });
    rig.connect();
    rig.fault();
    require_alpaca_error([&] { rig.driver->set_fast_readout(true); }, AlpacaError::DriverException);
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "fastreadout") == 0);
}

TEST_CASE("Remote Alpaca Camera Driver - SubExposureDuration refuses what is not finite and takes 0",
          "[remotealpaca][camera][unit]") {
    SECTION("disconnected: NaN and infinity are InvalidValue before the connection check") {
        Rig rig;
        auto& c = *rig.driver;
        require_alpaca_error([&] { c.set_sub_exposure_duration(std::numeric_limits<double>::quiet_NaN()); },
                             AlpacaError::InvalidValue);
        require_alpaca_error([&] { c.set_sub_exposure_duration(std::numeric_limits<double>::infinity()); },
                             AlpacaError::InvalidValue);
    }
    SECTION("connected: 0 is a valid duration") {
        Rig rig;
        rig.http.set_responder([&](const FakeHttpClient::Request& request) {
            if (request.method == "PUT" && request.url.find("/subexposureduration") != std::string::npos) {
                return alpacacore::util::HttpResponse{
                    200, R"({"ClientTransactionID":0,"ServerTransactionID":1,"ErrorNumber":0,"ErrorMessage":""})", {}};
            }
            return rig.upstream.answer(request);
        });
        rig.connect();
        rig.driver->set_sub_exposure_duration(0.0);
        CHECK(rig.driver->get_sub_exposure_duration() == 0.0);
    }
}

TEST_CASE("Remote Alpaca Camera Driver - a Can member the upstream refused answers its error once connected",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set_error("canabortexposure", 0x400, "not here");
    rig.connect();
    CHECK(alpaca_error_message([&] { (void)rig.driver->get_can_abort_exposure(); }, AlpacaError::NotImplemented) ==
          kPrefix + "not here");
}

TEST_CASE("Remote Alpaca Camera Driver - a setter whose first version is the upstream's own is forwarded",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("interfaceversion", "3");
    rig.connect();
    rig.driver->set_offset(7);
    CHECK(rig.driver->get_offset() == 7);
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "offset") == 1);
}

TEST_CASE("Remote Alpaca Camera Driver - a bin is forwarded when the upstream's MaxBin read failed",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set_error("maxbinx", 0x400, "not here");
    rig.connect();
    rig.driver->set_bin_x(2);
    CHECK(rig.driver->get_bin_x() == 2);
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "binx") == 1);
}

// A MaxBin the Connect could not read sets no local bound: any bin goes to the upstream, and its own refusal comes
// back. The largest int stands for what the check would read from the empty limit if it ignored that the read failed.
// Falsified by: remotealpaca_camera_driver.cpp:616 `if (limit.value && bin > *limit.value)` with the `limit.value &&`
// test dropped (the empty limit is dereferenced, and the bin is refused here with the local text, never sent).
TEST_CASE("Remote Alpaca Camera Driver - the upstream judges the largest bin when its MaxBin read failed",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set_error("maxbinx", 0x400, "not here");
    rig.connect();
    CHECK(alpaca_error_message([&] { rig.driver->set_bin_x(std::numeric_limits<int>::max()); },
                               AlpacaError::InvalidValue) == "127.0.0.1:11111: Bin 2147483647 is above MaxBin");
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "binx") == 1);
}

TEST_CASE("Remote Alpaca Camera Driver - SubExposureDuration on an ICameraV2 upstream is not implemented and not sent",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("interfaceversion", "2");
    rig.connect();
    CHECK(alpaca_error_message([&] { rig.driver->set_sub_exposure_duration(1.0); }, AlpacaError::NotImplemented) ==
          "Upstream 127.0.0.1:11111 device 0 is an ICameraV2 and has no SubExposureDuration");
    const auto puts = rig.puts();
    CHECK(std::count(puts.begin(), puts.end(), "subexposureduration") == 0);
}

TEST_CASE("Remote Alpaca Camera Driver - SetCCDTemperature and SubExposureDuration are refused while faulted",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    rig.fault();
    const std::size_t before = rig.puts().size();
    require_alpaca_error([&] { rig.driver->set_set_ccd_temperature(-5.0); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->set_sub_exposure_duration(1.0); }, AlpacaError::DriverException);
    CHECK(rig.puts().size() == before);
}

TEST_CASE("Remote Alpaca Camera Driver - an ICameraV2 upstream is asked for its V2 members and PercentCompleted",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("interfaceversion", "2");
    rig.connect();
    auto& c = *rig.driver;
    CHECK(c.get_gain() == 10);
    CHECK(c.get_sensor_name() == "IMX571");
    CHECK(rig.upstream.calls("gain") >= 1);
    c.start_exposure(10.0, true);
    rig.upstream.set("percentcompleted", "40");
    rig.poll();
    CHECK(c.get_camera_state() == CameraState::Exposing);
    CHECK(c.get_percent_completed_checked() == 40.0);
    CHECK(rig.upstream.calls("percentcompleted") >= 1);
}

TEST_CASE("Remote Alpaca Camera Driver - a telemetry member the Connect read as not implemented is never polled",
          "[remotealpaca][camera][unit]") {
    for (const char* member : {"ccdtemperature", "coolerpower", "ispulseguiding"}) {
        INFO(member);
        Rig rig;
        rig.upstream.set_error(member, 0x400, "not implemented");
        rig.connect();
        rig.poll();
        rig.poll();
        CHECK(rig.upstream.calls(member) == 1);  // the Connect's read only
    }
}

// #3922: an upstream whose CanPulseGuide is false may still answer IsPulseGuiding with a value. ICameraV4 wants
// PropertyNotImplemented there, so this server gives it, asks the upstream nothing and leaves DeviceState without it.
TEST_CASE("Remote Alpaca Camera Driver - IsPulseGuiding is not implemented where the upstream cannot pulse guide",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.upstream.set("canpulseguide", "false");
    auto& c = *rig.driver;
    const auto code = [&c] { return error_code_of([&] { (void)c.get_is_pulse_guiding(); }); };
    const auto in_device_state = [&c] {
        const auto state = c.get_device_state();
        REQUIRE_FALSE(state.empty());
        return std::any_of(state.begin(), state.end(), [](const auto& s) { return s.name == "IsPulseGuiding"; });
    };
    CHECK(code() == AlpacaError::NotConnected);
    rig.connect();
    CHECK(code() == AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(in_device_state());
    rig.poll();
    CHECK(code() == AlpacaError::PropertyNotImplemented);
    CHECK_FALSE(in_device_state());
    CHECK(rig.upstream.calls("ispulseguiding") == 0);
    c.set_connected(false);
    CHECK(code() == AlpacaError::NotConnected);
}

// #4022: the upstream takes a PulseGuide against its own CanPulseGuide, so this server refuses it. A CanPulseGuide that
// did not read says nothing about the camera, so the upstream judges the call.
TEST_CASE("Remote Alpaca Camera Driver - PulseGuide is not implemented where the upstream's CanPulseGuide is false",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    auto& c = *rig.driver;
    const auto pulse = [&c] { return error_code_of([&] { c.pulse_guide(0, 100); }); };
    SECTION("false: refused after the connection check, nothing sent") {
        rig.upstream.set("canpulseguide", "false");
        CHECK(pulse() == AlpacaError::NotConnected);
        rig.connect();
        CHECK(pulse() == AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { c.pulse_guide(4, 100); }, AlpacaError::InvalidValue);  // the argument first
        rig.fault();
        CHECK(pulse() == AlpacaError::MethodNotImplemented);
        CHECK(rig.upstream.calls("pulseguide") == 0);
        c.set_connected(false);
        CHECK(pulse() == AlpacaError::NotConnected);
    }
    SECTION("not read: forwarded") {
        rig.upstream.set_error("canpulseguide", 0x500, "busy");
        rig.connect();
        CHECK(pulse() == 0);
        CHECK(rig.upstream.calls("pulseguide") == 1);
    }
}

// #3922: an upstream that answers PropertyNotImplemented for IsPulseGuiding has answered. Its error passes through and
// the poll is a good one, also when that answer comes only after the Connect: no fault latches and the rest is fresh.
TEST_CASE("Remote Alpaca Camera Driver - an upstream without IsPulseGuiding fails no poll",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    const bool at_connect = GENERATE(true, false);
    CAPTURE(at_connect);
    if (at_connect) rig.upstream.set_error("ispulseguiding", 0x400, "IsPulseGuiding is not implemented");
    rig.connect();
    auto& c = *rig.driver;
    if (!at_connect) rig.upstream.set_error("ispulseguiding", 0x400, "IsPulseGuiding is not implemented");
    for (int i = 0; i < 4; ++i) rig.poll();  // three failed polls in a row would latch the fault
    CHECK(c.get_link_fault().empty());
    rig.upstream.set("ccdtemperature", "-5");
    rig.poll();
    CHECK(c.get_ccd_temperature() == -5.0);
    const auto text = [&c] {
        return alpaca_error_message([&] { (void)c.get_is_pulse_guiding(); }, AlpacaError::PropertyNotImplemented);
    };
    CHECK(text() == kPrefix + "IsPulseGuiding is not implemented");
    if (at_connect) {
        c.pulse_guide(0, 100);  // written through only where the poll can write it back
        CHECK(text() == kPrefix + "IsPulseGuiding is not implemented");
    }
}

TEST_CASE("Remote Alpaca Camera Driver - the image cap follows the sensor type and the sensor size",
          "[remotealpaca][camera][unit]") {
    // A sensor past the 1 MiB floor, so the plane count shows in the request's body cap.
    const auto cap_of_download = [](const char* version, const char* sensor_type) {
        Rig rig;
        rig.upstream.set("interfaceversion", version);
        rig.upstream.set("cameraxsize", "6248");
        rig.upstream.set("cameraysize", "4176");
        if (sensor_type != nullptr) rig.upstream.set("sensortype", sensor_type);
        rig.connect();
        rig.driver->start_exposure(1.0, true);
        rig.upstream.finish_exposure();
        rig.poll();
        (void)rig.driver->get_image_array();
        std::size_t cap = 0;
        for (const auto& request : rig.http.requests()) {
            if (request.url.find("/imagearray") != std::string::npos) cap = request.max_body_bytes;
        }
        return cap;
    };
    CHECK(cap_of_download("4", "0") == remote::image_fetch_bounds(6248, 4176, 1).max_body_bytes);
    CHECK(cap_of_download("4", "1") == remote::image_fetch_bounds(6248, 4176, 3).max_body_bytes);
    // An ICameraV1 upstream does not say, so it may send three planes.
    CHECK(cap_of_download("1", nullptr) == remote::image_fetch_bounds(6248, 4176, 3).max_body_bytes);
}

TEST_CASE("Remote Alpaca Camera Driver - a Connect that relinks a lost link drops the image held before the loss",
          "[remotealpaca][camera][unit]") {
    Rig rig;
    rig.connect();
    auto& c = *rig.driver;
    c.start_exposure(1.0, true);
    rig.upstream.finish_exposure();
    rig.poll();
    check_image(c.get_image_array(), 8, 6);
    REQUIRE(rig.upstream.calls("imagearray") == 1);
    rig.http.refuse_next(1);
    require_alpaca_error([&] { c.set_gain(5); }, AlpacaError::NotConnected);
    REQUIRE_FALSE(c.get_connected());
    rig.connect();  // no Disconnect between: only the Connect's store can drop it
    REQUIRE(c.get_image_ready());
    check_image(c.get_image_array(), 8, 6);
    CHECK(rig.upstream.calls("imagearray") == 2);
}

TEST_CASE("Remote Alpaca Camera Driver - image_fetch_bounds takes the ceilings for a size it cannot cap and the edges",
          "[remotealpaca][camera][unit]") {
    // No width, no height or no planes: the ceilings (and no divide by zero).
    for (const auto& bounds : {remote::image_fetch_bounds(0, 6, 1), remote::image_fetch_bounds(8, 0, 1),
                               remote::image_fetch_bounds(8, 6, 0)}) {
        CHECK(bounds.max_body_bytes == remote::kImageBodyCeiling);
        CHECK(bounds.timeout == remote::kImageFetchTimeoutCeiling);
    }
    // room = (ceiling - 64 KiB) / 4 = 134201344 elements. A sensor of exactly floor(room / h) wide, or of
    // floor(room / p) elements, is still capped by its size, which is 4 bytes below the ceiling.
    CHECK(remote::image_fetch_bounds(44733781, 3, 1).max_body_bytes == std::size_t{44733781} * 3 * 4 + 65536);
    CHECK(remote::image_fetch_bounds(44733781, 1, 3).max_body_bytes == std::size_t{44733781} * 12 + 65536);
    // 8192 x 8192 passes the width check but its three planes do not fit.
    const auto too_big = remote::image_fetch_bounds(8192, 8192, 3);
    CHECK(too_big.max_body_bytes == remote::kImageBodyCeiling);
    CHECK(too_big.timeout == remote::kImageFetchTimeoutCeiling);
}

namespace {

struct Command {
    const char* name;
    std::function<void(CameraDriver&)> run;
};

// One command per write-through in the driver but FastReadout, which the scripted camera lacks.
const std::vector<Command>& commands() {
    static const std::vector<Command> all = {
        {"StartExposure", [](CameraDriver& d) { d.start_exposure(1.0, true); }},
        {"AbortExposure", [](CameraDriver& d) { d.abort_exposure(); }},
        {"PulseGuide", [](CameraDriver& d) { d.pulse_guide(0, 100); }},
        {"BinX", [](CameraDriver& d) { d.set_bin_x(2); }},
        {"Gain", [](CameraDriver& d) { d.set_gain(20); }},
        {"CoolerOn", [](CameraDriver& d) { d.set_cooler_on(true); }},
        {"SetCCDTemperature", [](CameraDriver& d) { d.set_set_ccd_temperature(-5.0); }},
    };
    return all;
}

}  // namespace

// The frame passes the loss bound while the upstream holds a command's PUT, and a getter finds the loss: the command
// the upstream took still succeeds, and the link stays lost. The poll is paused, so only the getter's latch says so.
// Falsified by: remotealpaca_camera_driver.cpp:205 get_connected()'s `&& !proxy_.link_lost()` removed (the client still
// reads Connected true on the lost link).
TEST_CASE("Remote Alpaca Camera Driver - a link lost during a command's PUT stays lost after it",
          "[remotealpaca][camera][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        remote::set_poll_paused_for_testing(*rig.driver, true);
        std::atomic<bool> armed{true};
        rig.upstream.set_call_hook([&] {
            if (!armed.exchange(false)) return;
            rig.clock.advance(alpacacore::util::kLinkStalenessBound);
            CHECK(alpacacore::test::error_code_of([&] { (void)rig.driver->get_camera_state(); }) ==
                  AlpacaError::NotConnected);
        });
        CHECK(alpacacore::test::error_code_of([&] { command.run(*rig.driver); }) == 0);
        CHECK_FALSE(armed.load());
        CHECK_FALSE(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault() == "no answer for 30 s");
        require_alpaca_error([&] { (void)rig.driver->get_camera_state(); }, AlpacaError::NotConnected);
    }
}

// Falsified by: remotealpaca_camera_driver.cpp:658 the Gain written through before the PUT (the client reads a Gain the
// camera never took).
TEST_CASE("Remote Alpaca Camera Driver - a command with no reply is a DriverException and writes nothing through",
          "[remotealpaca][camera][unit]") {
    for (const Command& command : commands()) {
        INFO(command.name);
        Rig rig;
        rig.connect();
        const auto state = [&rig] {
            const auto& d = *rig.driver;
            return std::make_tuple(d.get_camera_state(), d.get_is_pulse_guiding(), d.get_bin_x(), d.get_gain(),
                                   d.get_electrons_per_adu(), d.get_cooler_on(), d.get_set_ccd_temperature());
        };
        const auto before = state();
        rig.http.fail_next(1);
        require_alpaca_error([&] { command.run(*rig.driver); }, AlpacaError::DriverException);
        CHECK(rig.driver->get_connected());
        CHECK(rig.driver->get_link_fault().empty());
        CHECK(state() == before);
    }
}

#ifdef ALPACACORE_ENABLE_ZWO
TEST_CASE("Remote Alpaca Camera Driver - the test seams refuse another vendor's driver",
          "[remotealpaca][camera][unit][test-seams]") {
    alpacacore::test::FakeZWOSDK sdk;
    auto other = alpacacore::vendor::zwo::create_zwo_camera_by_index(0, 0, sdk);
    CHECK_THROWS_AS(alpacacore::vendor::remotealpaca::seams_for_testing(*other), std::bad_cast);
}
#endif
