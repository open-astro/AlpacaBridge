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

// Allsky camera cloud cover (issue #3761). The camera's server is a FakeHttpClient responder and the time is a
// FakeTaskClock, with a wall clock that runs with it, so the cases run with no network and decide night or day
// themselves. Synthetic star fields are encoded to JPEG here with the vendored stb_image_write, as the camera would
// serve them. One case runs the real libcurl client against the loopback server, for the abort on Disconnect.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/allsky/allsky_image_analysis.h>
#include <alpacacore/vendor/allsky/allsky_observingconditions_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_CONDITIONS
#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_observingconditions_driver.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <typeinfo>
#include <vector>

#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include "stb_image_write.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#include "allsky_tiny_jpeg.h"
#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_http_client.h"
#include "fake_observingconditions_source.h"
#include "fake_task_clock.h"
#include "loopback_http_server.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
namespace as = alpacacore::vendor::allsky;
using alpacacore::test::allsky_tiny_jpeg_numbered;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeHttpClient;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using Catch::Approx;
using SysClock = std::chrono::system_clock;

// A bound, not a wait: a passing case never reaches it. A big frame takes seconds without optimization, and far longer
// in the arm64 ASan + UBSan nightly under the full parallel run: there the other allsky cases ran about 20 times
// slower than on an x86 desktop, and a 1600 x 1600 Connect missed 30 s (nightly 51030945354, #3942).
constexpr std::chrono::milliseconds kRendezvous{300000};

// 2026-11-24 22:00 UTC: night at the Isartalsternwarte (47.83 N, 11.46 E), the sun far below -6 degrees.
const SysClock::time_point kNight = SysClock::time_point(std::chrono::seconds(1795557600));
// 2026-06-21 11:00 UTC: the sun about 65 degrees up.
const SysClock::time_point kNoon = SysClock::time_point(std::chrono::seconds(1782039600));
// 2026-11-24 16:05 UTC: civil twilight, the sun at -3.3 degrees; it passes -6 degrees about 19 minutes later.
const SysClock::time_point kDusk = SysClock::time_point(std::chrono::seconds(1795535100));

// A 640x480 sky (two decoder-reduced to 320x240): background, noise and @p stars point sources, the stars moved
// @p drift px to the right (the sky's rotation between frames), and @p fixed points that never move (overlay text,
// a logo, hot pixels).
std::string star_field_jpeg(int stars, int background = 30, unsigned seed = 7, bool moon = false, int drift = 0,
                            int fixed = 0) {
    const int w = 640;
    const int h = 480;
    std::vector<float> img(static_cast<std::size_t>(w) * h);
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, 2.0f);
    for (auto& p : img) p = static_cast<float>(background) + noise(rng);
    std::uniform_real_distribution<double> ang(0.0, 6.2831853), rad(0.0, 1.0);
    for (int s = 0; s < stars; ++s) {
        const double r = 0.33 * h * std::sqrt(rad(rng));
        const double a = ang(rng);
        const int sx = static_cast<int>(0.47 * w + r * std::cos(a)) + drift;
        const int sy = static_cast<int>(0.50 * h + r * std::sin(a));
        for (int dy = -4; dy <= 4; ++dy) {
            for (int dx = -4; dx <= 4; ++dx) {
                const int x = sx + dx, y = sy + dy;
                if (x < 0 || y < 0 || x >= w || y >= h) continue;
                img[static_cast<std::size_t>(y) * w + x] +=
                    90.0f * std::exp(-(dx * dx + dy * dy) / (2.0f * 1.4f * 1.4f));
            }
        }
    }
    std::mt19937 fixed_rng(99);  // the same places in every frame
    std::uniform_int_distribution<int> fx(static_cast<int>(0.25 * w), static_cast<int>(0.69 * w));
    std::uniform_int_distribution<int> fy(static_cast<int>(0.25 * h), static_cast<int>(0.75 * h));
    for (int f = 0; f < fixed; ++f) {
        const int px = fx(fixed_rng);
        const int py = fy(fixed_rng);
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) img[static_cast<std::size_t>(py + dy) * w + px + dx] = 230.0f;
    }
    if (moon) {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                if ((x - 380) * (x - 380) + (y - 260) * (y - 260) < 40 * 40)
                    img[static_cast<std::size_t>(y) * w + x] = 255;
    }
    std::vector<unsigned char> gray(img.size());
    for (std::size_t i = 0; i < img.size(); ++i) gray[i] = static_cast<unsigned char>(std::clamp(img[i], 0.0f, 255.0f));
    std::string bytes;
    stbi_write_jpg_to_func(
        [](void* ctx, void* data, int size) { static_cast<std::string*>(ctx)->append(static_cast<char*>(data), size); },
        &bytes, w, h, 1, gray.data(), 95);
    return bytes;
}

// A plain grey picture, with a bright vertical line every @p line_every px (0: none).
std::string grey_jpeg(int w, int h, int line_every = 0) {
    std::vector<unsigned char> gray(static_cast<std::size_t>(w) * h, 30);
    for (std::size_t i = 0; line_every > 0 && i < gray.size(); ++i) {
        if (static_cast<int>(i % static_cast<std::size_t>(w)) % line_every < 2) gray[i] = 200;
    }
    std::string bytes;
    stbi_write_jpg_to_func(
        [](void* ctx, void* data, int size) { static_cast<std::string*>(ctx)->append(static_cast<char*>(data), size); },
        &bytes, w, h, 1, gray.data(), 95);
    return bytes;
}

// The camera's server. HEAD answers the next of `head_script`, then `head_status`, with no body. With validators on it
// sends an ETag and a Last-Modified for the frame and, like Apache, answers a GET holding that ETag with 304 and no
// body; with them off every GET downloads.
struct Camera {
    std::mutex m;
    std::string jpeg = star_field_jpeg(150);
    bool validators = true;
    std::deque<long> head_script;
    long head_status = 200;
    long get_status = 200;
    int frame = 1;  // bumped by set(): the frame's ETag
    std::size_t bytes_sent = 0;

    FakeHttpClient::Responder responder() {
        return [this](const FakeHttpClient::Request& r) {
            std::lock_guard<std::mutex> lock(m);
            alpacacore::util::HttpResponse reply{200, {}, "image/jpeg"};
            if (validators) {
                reply.etag = "\"" + std::to_string(frame) + "\"";
                reply.last_modified = "Tue, 24 Nov 2026 21:" + std::to_string(10 + frame) + ":00 GMT";
            }
            if (r.method == "HEAD") {
                reply.status = head_status;
                if (!head_script.empty()) {
                    reply.status = head_script.front();
                    head_script.pop_front();
                }
                return reply;
            }
            if (validators && r.if_none_match == reply.etag) {
                reply.status = 304;
                return reply;
            }
            reply.status = get_status;
            reply.body = jpeg;
            bytes_sent += jpeg.size();
            return reply;
        };
    }
    void set(const std::string& j) {
        std::lock_guard<std::mutex> lock(m);
        jpeg = j;
        ++frame;
    }
    std::size_t bytes() {
        std::lock_guard<std::mutex> lock(m);
        return bytes_sent;
    }
};

// A 5-minute poll, so each poll can bring the frame the 5-minute compare needs.
as::AllskyCameraConfig camera_config(std::chrono::seconds poll = std::chrono::minutes(5)) {
    as::AllskyCameraConfig c;
    c.image_url = "https://allsky.invalid/image.jpg";
    c.latitude = 47.83;
    c.longitude = 11.46;
    c.clear_sky_stars = 120;  // what the counter finds in a 150-star synthetic field
    c.poll_interval = poll;
    return c;
}

// The camera behind `fake`. Its wall clock starts at `wall` and runs with the task clock, as a host's does, and
// `wall_step` steps it, as NTP does.
struct Rig {
    FakeTaskClock clock;  // first: it and the fake outlive the driver
    FakeHttpClient fake;
    Camera camera;
    std::atomic<SysClock::duration> wall_step{SysClock::duration::zero()};
    std::unique_ptr<alpacacore::ObservingConditionsDriver> driver;

    explicit Rig(SysClock::time_point wall = kNight, as::AllskyCameraConfig config = camera_config()) {
        fake.set_responder(camera.responder());
        const auto start = clock.now();
        driver = as::create_allsky_observingconditions(0, config, fake.client(), clock, [this, wall, start] {
            return wall + std::chrono::duration_cast<SysClock::duration>(clock.now() - start) + wall_step.load();
        });
    }
    ~Rig() { driver.reset(); }

    // Connect, and wait for the poll's first fetch to park it on the clock.
    void connect() {
        REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
        REQUIRE(driver->get_connected());
    }
    // One poll interval on the fake clock; the woken poll fetches and parks again (or, after a loss, ends).
    void poll(std::chrono::nanoseconds by = std::chrono::minutes(5)) {
        clock.advance(by);
        REQUIRE(clock.wait_for_woken_settled(kRendezvous));
    }
    // A Refresh, and the fetch it wakes the parked poll for.
    void refresh() {
        const auto waits = clock.wait_count();
        driver->refresh();
        REQUIRE(clock.wait_for_wait_count(waits + 1, kRendezvous));
    }
    int code(const std::function<void()>& fn, std::string* message = nullptr) { return error_code_of(fn, message); }
    std::vector<FakeHttpClient::Request> gets() const {
        std::vector<FakeHttpClient::Request> out;
        for (const auto& r : fake.requests()) {
            if (r.method == "GET") out.push_back(r);
        }
        return out;
    }
};

// Steps for the Connect's retry wait: it checks for a Disconnect every 50 ms.
alpacacore::test::StepOptions retry_steps(std::chrono::nanoseconds limit = std::chrono::seconds(10)) {
    alpacacore::test::StepOptions options;
    options.step = std::chrono::milliseconds(50);
    options.limit = limit;
    return options;
}

// A JPEG whose header claims `width` x `height`: the frame header (SOF0) of a real small JPEG rewritten. The scan
// data no longer fits, so only a decoder that reads the size first refuses it for the size.
std::string jpeg_claiming(int width, int height) {
    std::string j = star_field_jpeg(5);
    for (std::size_t i = 2; i + 9 < j.size(); ++i) {
        if (static_cast<unsigned char>(j[i]) == 0xFF && static_cast<unsigned char>(j[i + 1]) == 0xC0) {
            j[i + 5] = static_cast<char>((height >> 8) & 0xFF);
            j[i + 6] = static_cast<char>(height & 0xFF);
            j[i + 7] = static_cast<char>((width >> 8) & 0xFF);
            j[i + 8] = static_cast<char>(width & 0xFF);
            return j;
        }
    }
    FAIL("no SOF0 marker in the encoded JPEG");
    return j;
}

}  // namespace

TEST_CASE("Allsky image analysis - star counts on synthetic fields", "[allsky][observingconditions][unit]") {
    const auto clear = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(120)));
    CHECK(clear.stars >= 100);
    CHECK(clear.stars <= 125);
    CHECK(static_cast<int>(clear.positions.size()) == clear.stars);
    CHECK(clear.width == 320);  // halved by the decode
    CHECK(clear.height == 240);
    const auto overcast = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(0, 80)));
    CHECK(overcast.stars <= 3);  // noise alone is not stars
    CHECK(overcast.sky_median == Approx(80.0).margin(3.0));
    const auto moonlit = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(60, 30, 7, true)));
    CHECK(moonlit.saturated > 0.0);
    CHECK(moonlit.stars <= 62);  // the moon and its glare are no stars
    CHECK(as::allsky_cloud_cover(0, 150) == 100.0);
    CHECK(as::allsky_cloud_cover(75, 150) == 50.0);
    CHECK(as::allsky_cloud_cover(400, 150) == 0.0);
    CHECK(as::sun_altitude_deg(kNoon, 47.83, 11.46) == Approx(65.5).margin(1.0));
    CHECK(as::sun_altitude_deg(kNight, 47.83, 11.46) < -40.0);
    CHECK(as::sun_altitude_deg(kDusk, 47.83, 11.46) == Approx(-3.3).margin(0.2));
}

TEST_CASE("Allsky image analysis - only stars that moved count", "[allsky][observingconditions][unit]") {
    const std::vector<as::AllskyPoint> before{{10, 10}, {50, 50}, {100, 20}};
    CHECK(as::allsky_moving_stars({{10, 10}, {51, 49}, {104, 20}}, before) == 1);  // within 1 px stands still
    CHECK(as::allsky_moving_stars({{10, 10}, {50, 50}, {100, 20}}, before) == 0);
    CHECK(as::allsky_moving_stars({{13, 10}, {50, 53}}, before) == 2);
    CHECK(as::allsky_moving_stars({{13, 10}}, {}) == 1);
    CHECK(as::allsky_moving_stars({}, before) == 0);
}

// A frame caught while the camera writes it has no end marker; a frame whose header is over the pixel cap is refused
// from the header alone, before the decoder allocates for it.
TEST_CASE("Allsky image analysis - a truncated frame and one over the pixel cap are refused before decoding",
          "[allsky][observingconditions][unit]") {
    std::string message;
    CHECK(error_code_of([] { (void)as::decode_allsky_jpeg("<html>404</html>"); }) == AlpacaError::DriverException);
    const auto whole = star_field_jpeg(50);
    CHECK(error_code_of([&] { (void)as::decode_allsky_jpeg(whole.substr(0, whole.size() / 2)); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("incomplete") != std::string::npos);
    CHECK(error_code_of([] { (void)as::decode_allsky_jpeg(jpeg_claiming(6000, 5000)); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "Allsky image is 6000x5000, over the 25 MP the driver decodes");
    // Bytes a web server adds after the EOI marker (a newline) are no truncation.
    CHECK(as::decode_allsky_jpeg(whole + "\r\n").width == 320);
    // SOI and EOI round no header: the header read refuses it.
    CHECK(error_code_of([] { (void)as::decode_allsky_jpeg(std::string("\xFF\xD8garbage\xFF\xD9", 11)); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message.find("Allsky image is not a readable JPEG: ") == 0);
    // Every header and no scan, then EOI: the header read passes, the decode refuses it.
    const std::string headers = whole.substr(0, whole.find(std::string("\xFF\xDA", 2))) + "\xFF\xD9";
    CHECK(error_code_of([&] { (void)as::decode_allsky_jpeg(headers); }, &message) == AlpacaError::DriverException);
    CHECK(message.find("Allsky image is not a readable JPEG: ") == 0);
}

// A pattern gives hundreds of thousands of point sources. They are counted, but no position is kept.
TEST_CASE("Allsky image analysis - a frame with more point sources than a sky keeps no positions",
          "[allsky][observingconditions][unit]") {
    const auto crowded = as::analyse_allsky_image(as::decode_allsky_jpeg(grey_jpeg(2000, 2000, 24)));
    CHECK(crowded.stars > as::kAllskyMaxStars);
    CHECK(crowded.crowded());
    CHECK(crowded.positions.empty());
}

// Each scan makes the decoder walk the whole picture, so a small file with many of them would hold a core for minutes
// and Disconnect with it. A frame at the limits still decodes.
TEST_CASE("Allsky image analysis - a frame with too many scans is refused before decoding",
          "[allsky][observingconditions][unit]") {
    const auto with_scans = [](const std::string& jpeg, int scans) {
        const std::size_t scan = jpeg.find("\xFF\xDA");
        REQUIRE(scan != std::string::npos);
        const std::string one = jpeg.substr(scan, jpeg.size() - 2 - scan);
        std::string out = jpeg.substr(0, scan);
        for (int i = 0; i < scans; ++i) out += one;
        return out + "\xFF\xD9";
    };
    const std::string tiny = alpacacore::test::allsky_tiny_jpeg();
    CHECK(as::decode_allsky_jpeg(with_scans(tiny, 64)).width == 32);
    std::string message;
    CHECK(error_code_of([&] { (void)as::decode_allsky_jpeg(with_scans(tiny, 65)); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "Allsky image has 65 scans for 64x64 pixels, more than the driver decodes");
    // The largest frame may have 16 scans: these headers claim 25 MP over the data of a small picture.
    CHECK(error_code_of([&] { (void)as::decode_allsky_jpeg(with_scans(jpeg_claiming(5000, 5000), 17)); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "Allsky image has 17 scans for 5000x5000 pixels, more than the driver decodes");
}

TEST_CASE("Allsky ObservingConditions Driver - metadata, and a driver needs a URL and a client",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    CHECK_FALSE(d.get_connected());
    CHECK(d.get_name() == "Allsky Camera");
    CHECK(d.get_driver_info() == "AlpacaCore Allsky ObservingConditions Driver");
    CHECK(d.get_driver_version() == alpacacore::kVersion);
    CHECK(d.get_interface_version() == 2);
    CHECK(d.get_unique_id() == "ALLSKY_OC_0");
    CHECK(d.get_device_number() == 0);
    CHECK(d.get_description() == "Cloud cover from the star count of an allsky camera image");
    auto no_url = camera_config();
    no_url.image_url.clear();
    require_alpaca_error([&] { (void)as::create_allsky_observingconditions(0, no_url, rig.fake.client(), rig.clock); },
                         AlpacaError::InvalidValue);
    require_alpaca_error([&] { (void)as::create_allsky_observingconditions(0, camera_config(), nullptr, rig.clock); },
                         AlpacaError::InvalidValue);
    // Decision 0007 rule 5: only http and https (any case), and no URL over the cap.
    auto with_url = [&](std::string url) {
        auto cfg = camera_config();
        cfg.image_url = std::move(url);
        std::string message;
        const int code = error_code_of(
            [&] { (void)as::create_allsky_observingconditions(0, cfg, rig.fake.client(), rig.clock); }, &message);
        return std::make_pair(code, message);
    };
    for (const char* url : {"file:///etc/passwd", "ftp://example.org/image.jpg", "example.org/image.jpg", "http://"}) {
        CAPTURE(url);
        CHECK(with_url(url) == std::make_pair(static_cast<int>(AlpacaError::InvalidValue),
                                              std::string("Allsky imageUrl must start with http:// or https://")));
    }
    CHECK(with_url("HTTPS://example.org/image.jpg").first == 0);
    CHECK(with_url("http://example.org/image.jpg").first == 0);
    const std::string base = "https://example.org/";
    CHECK(with_url(base + std::string(as::kAllskyMaxUrlBytes - base.size(), 'a')).first == 0);
    CHECK(
        with_url(base + std::string(as::kAllskyMaxUrlBytes - base.size() + 1, 'a')) ==
        std::make_pair(static_cast<int>(AlpacaError::InvalidValue), std::string("Allsky imageUrl is over 2048 bytes")));
}

// Connect asks HEAD and downloads no frame: a wrong URL fails it, whatever a frame would cost over the link. A 404 is
// asked once more after kAllskyProbeRetryDelay (#3819), so a URL that answers 404 every time fails at the second, with
// the same message. A server that does not answer HEAD (405) still serves the image.
TEST_CASE("Allsky ObservingConditions Driver - Connect probes with HEAD; a bad URL fails it without a download",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.camera.head_status = 404;
    std::string message;
    auto call = alpacacore::test::async_on_clock(
        rig.clock, [&] { return rig.code([&] { rig.driver->set_connected(true); }, &message); });
    const auto returned = [&] { return call.wait_for(std::chrono::seconds(0)) == std::future_status::ready; };
    // Not asked again before the delay.
    CHECK_FALSE(
        step_until(rig.clock, returned, retry_steps(as::kAllskyProbeRetryDelay - std::chrono::milliseconds(100))));
    CHECK(rig.fake.requests().size() == 1);
    REQUIRE(step_until(rig.clock, returned, retry_steps()));
    CHECK(call.get() == AlpacaError::DriverException);
    CHECK(message == "Allsky image URL answered HTTP 404");
    CHECK_FALSE(rig.driver->get_connected());
    REQUIRE(rig.fake.requests().size() == 2);
    for (const auto& r : rig.fake.requests()) {
        CHECK(r.method == "HEAD");
        CHECK(r.url == "https://allsky.invalid/image.jpg");
        CHECK(r.timeout == std::chrono::seconds(60));  // the default request timeout
    }
    CHECK(rig.camera.bytes() == 0);
    CHECK(rig.clock.waiter_count() == 0);

    rig.camera.head_status = 405;
    rig.connect();
    CHECK(rig.gets().size() == 1);  // the first frame came on the poll, right after the Connect
    CHECK(rig.gets()[0].max_body_bytes == as::kAllskyMaxImageBytes);
    rig.driver->set_connected(false);
}

// #3819: one 404 between two good frames fails no Connect. Asked again after the delay, the image is there.
TEST_CASE("Allsky ObservingConditions Driver - one 404 at Connect is asked again and the Connect succeeds",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.camera.head_script = {404};
    const auto t0 = rig.clock.now();
    auto call =
        alpacacore::test::async_on_clock(rig.clock, [&] { return rig.code([&] { rig.driver->set_connected(true); }); });
    REQUIRE(step_until(
        rig.clock, [&] { return call.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }, retry_steps()));
    CHECK(call.get() == 0);
    CHECK(rig.driver->get_connected());
    REQUIRE(rig.fake.requests().size() >= 2);
    CHECK(rig.fake.requests()[0].method == "HEAD");
    CHECK(rig.fake.requests()[1].method == "HEAD");
    CHECK(rig.clock.now() - t0 >= as::kAllskyProbeRetryDelay);
    rig.driver->set_connected(false);
}

// #3819: a Disconnect during the wait before the second HEAD ends the Connect within one 50 ms check, not at the
// end of the wait, and no second HEAD goes out.
TEST_CASE("Allsky ObservingConditions Driver - a Disconnect during the Connect's retry wait ends it",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.camera.head_status = 404;
    rig.driver->connect();
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));  // the wait before the second HEAD
    rig.driver->disconnect();
    rig.clock.advance(std::chrono::milliseconds(50));
    REQUIRE(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK(rig.driver->get_last_connect_error() == "Allsky camera connection cancelled by Disconnect");
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.fake.requests().size() == 1);
    CHECK(rig.clock.waiter_count() == 0);
}

TEST_CASE("Allsky ObservingConditions Driver - no CloudCover before the first frame or a frame 5 minutes older",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNight, camera_config(std::chrono::seconds(60)));
    // The first frame is on its way (a slow link): Connect has returned, the poll is still downloading.
    std::mutex gate_m;
    std::condition_variable gate;
    bool open = false;
    rig.fake.set_responder([&, inner = rig.camera.responder()](const FakeHttpClient::Request& r) {
        if (r.method == "GET") {
            std::unique_lock<std::mutex> lock(gate_m);
            gate.wait_for(lock, std::chrono::seconds(10), [&] { return open; });
        }
        return inner(r);
    });
    rig.driver->set_connected(true);
    CHECK(rig.driver->get_connected());
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message == "No allsky frame measured yet");
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == -1.0);
    {
        std::lock_guard<std::mutex> lock(gate_m);
        open = true;
    }
    gate.notify_all();
    REQUIRE(rig.clock.wait_for_waiters(1, kRendezvous));
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);

    // A new frame each minute, the stars drifting 2 px (half size) a minute: none is 5 minutes older until the fifth.
    for (int minute = 1; minute <= 4; ++minute) {
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 4 * minute));
        rig.poll(std::chrono::seconds(60));
        CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }) == AlpacaError::ValueNotSet);
    }
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 20));
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    rig.camera.set(star_field_jpeg(0, 70));
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_cloud_cover() == 100.0);
    CHECK(rig.driver->get_sensor_description("CloudCover").find("120 stars") != std::string::npos);
    rig.driver->set_connected(false);
}

// #3865: a client that disconnects and connects again keeps the star positions, so the frame 5 minutes after the
// first compares with it although a reconnect came between. Frames keep their task-clock times: right after the
// reconnect, 4 minutes in, there is still none 5 minutes older. Frames past kStarHistory and a lost camera start over.
TEST_CASE("Allsky ObservingConditions Driver - a reconnect keeps the star positions and a lost camera starts over",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNight, camera_config(std::chrono::seconds(60)));
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 0));
    rig.connect();
    for (int minute = 1; minute <= 3; ++minute) {
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 4 * minute));
        rig.poll(std::chrono::seconds(60));
    }
    rig.driver->set_connected(false);
    rig.clock.advance(std::chrono::seconds(60));
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 16));
    rig.connect();
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 20));
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    // Frames from before a gap longer than kStarHistory (2 h) are no reference: after a sidereal day the stars stand
    // where they stood.
    rig.driver->set_connected(false);
    rig.clock.advance(std::chrono::hours(3));
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 0));
    rig.connect();
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);

    rig.fake.fail_next(1000);
    for (int i = 0; i < 3; ++i) {
        rig.poll(std::chrono::seconds(60));
    }
    rig.poll(std::chrono::milliseconds(119999));
    rig.poll(std::chrono::seconds(60));
    REQUIRE_FALSE(rig.driver->get_connected());
    (void)as::consume_link_lost_at_for_testing(*rig.driver);
    rig.fake.fail_next(0);
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 24));
    rig.connect();
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);
    rig.driver->set_connected(false);
}

// The sun is computed from the wall clock last read plus the task clock's time since: in daylight and in twilight
// there is no value, and the same connection gets one once the time has carried the sun below -6.
TEST_CASE("Allsky ObservingConditions Driver - no CloudCover in daylight or twilight; the sun moves on the task clock",
          "[allsky][observingconditions][unit]") {
    SECTION("daylight") {
        Rig rig(kNoon);
        rig.connect();
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
        rig.poll();
        std::string message;
        CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
        CHECK(message == "Cloud cover is only measured at night (sun below -6 degrees)");
        CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(0.0));
        rig.driver->set_connected(false);
    }
    SECTION("twilight, then night 20 minutes on") {
        Rig rig(kDusk);
        rig.connect();
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
        rig.poll();  // the sun at -4.0
        CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }) == AlpacaError::ValueNotSet);
        for (int shift = 12; shift <= 24; shift += 6) {
            rig.camera.set(star_field_jpeg(150, 30, 7, false, shift));
            rig.poll();
        }
        // 20 minutes after Connect: the sun at -6.3.
        CHECK(rig.driver->get_cloud_cover() <= 10.0);
        rig.driver->set_connected(false);
    }
}

// A host clock stepped while connected (#3970): a board with no battery-backed clock boots hours behind, a client
// connects, and NTP steps the clock. The next poll reads the wall clock again, so the sun is computed from the new
// time; nothing reconnects a device a Conditions Safety monitor holds.
TEST_CASE("Allsky ObservingConditions Driver - a host clock step while connected counts from the next poll",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNoon);  // the boot time: midday
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 0));
    rig.connect();
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
    rig.poll();
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message == "Cloud cover is only measured at night (sun below -6 degrees)");
    rig.wall_step = kNight - kNoon;  // NTP steps the clock to the real time, in the night
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 12));
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    // And back into daylight, with the camera serving the same frame (daytime capture off): the poll reads the
    // clock even when the frame is no new reading, and the held night value is not served by day.
    rig.wall_step = SysClock::duration::zero();
    rig.poll();
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message == "Cloud cover is only measured at night (sun below -6 degrees)");
    rig.driver->set_connected(false);
}

// Overlay text, a logo or hot pixels inside the sky circle stay on their pixels; the counter alone takes them for
// stars. Counted, 60 of them would read 50 % cloud on a sky that is 100 % cloudy.
TEST_CASE("Allsky ObservingConditions Driver - overlay text and hot pixels that stand still are no stars",
          "[allsky][observingconditions][unit]") {
    const auto still = as::analyse_allsky_image(as::decode_allsky_jpeg(star_field_jpeg(0, 70, 7, false, 0, 60)));
    REQUIRE(still.stars >= 50);
    Rig rig;
    rig.camera.set(star_field_jpeg(0, 70, 7, false, 0, 60));
    rig.connect();
    rig.camera.set(star_field_jpeg(0, 70, 8, false, 0, 60));  // new noise, the same overlay
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() >= 95.0);
    // A clear sky behind the same overlay: the stars that drifted count, the overlay still does not.
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 0, 60));
    rig.poll();
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 6, 60));
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() <= 20.0);  // a few real stars fall next to an overlay point
    // Over two hours of frames: the oldest positions are dropped, and the 5-minute compare still finds its frame.
    for (int i = 0; i < 26; ++i) {
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 6 + 6 * (i % 2), 60));  // stars to and fro
        rig.poll();
    }
    CHECK(rig.driver->get_cloud_cover() <= 30.0);  // a value still: the compare frame was kept
    rig.driver->set_connected(false);
}

// The positions of at most 32 frames are held, 20 s apart or more: many Refreshes in a row take no memory and never
// push out the frame 5 minutes older.
TEST_CASE("Allsky ObservingConditions Driver - at most 32 frames are held, and Refreshes do not push them out",
          "[allsky][observingconditions][unit]") {
    auto config = camera_config(std::chrono::seconds(60));
    config.clear_sky_stars = 1;
    Rig rig(kNight, config);
    rig.camera.set(allsky_tiny_jpeg_numbered(0));
    rig.connect();
    rig.clock.advance(std::chrono::seconds(10));
    for (int i = 1; i <= 40; ++i) {
        rig.camera.set(allsky_tiny_jpeg_numbered(i));
        rig.refresh();
    }
    rig.camera.set(allsky_tiny_jpeg_numbered(41));
    rig.poll(std::chrono::seconds(290));
    CHECK(rig.driver->get_cloud_cover() == 100.0);  // compared with the frame of the Connect, just 5 minutes old

    // 32 frames of another size take the places of the first ones: the old size has nothing to compare with.
    for (int i = 0; i < 32; ++i) {
        rig.camera.set(star_field_jpeg(0, 30 + i));
        rig.poll(std::chrono::seconds(60));
    }
    CHECK(rig.driver->get_cloud_cover() == 100.0);
    rig.camera.set(allsky_tiny_jpeg_numbered(42));
    rig.poll(std::chrono::seconds(60));
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);
    rig.driver->set_connected(false);
}

// A pattern is no sky: no cloud cover comes from it, and no later frame is compared with it.
TEST_CASE("Allsky ObservingConditions Driver - a frame with more point sources than a sky gives no CloudCover",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.camera.set(grey_jpeg(1600, 1600));
    rig.connect();
    rig.camera.set(grey_jpeg(1600, 1600, 24));
    rig.poll();
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("more than a sky has") != std::string::npos);
    // Two hours and one poll later the plain frame before it is gone, and the crowded one is no reference.
    rig.driver->set_connected(false);
    rig.clock.advance(std::chrono::minutes(117));
    rig.camera.set(grey_jpeg(1600, 1600));
    rig.connect();
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message.find("5 minutes older") != std::string::npos);
    rig.driver->set_connected(false);
}

// A truncated frame (caught mid-write) would read as a starless, cloudy sky if decoded with grey filling: it is a
// failed poll, and the held reading stays.
TEST_CASE("Allsky ObservingConditions Driver - a truncated frame is refused and the held reading stays",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
    rig.poll();
    const double before = rig.driver->get_cloud_cover();
    const auto cut = star_field_jpeg(0, 70);
    rig.camera.set(cut.substr(0, cut.size() / 2));
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() == before);
    CHECK(rig.driver->get_time_since_last_update("") == Approx(300.0));
    CHECK(rig.driver->get_link_fault().empty());  // one failed poll latches nothing
    rig.driver->set_connected(false);
}

// A 304 downloads nothing and decodes nothing: an empty body decoded would fail and count towards the fault latch.
// The validators of the frame held go out with every poll; the frame keeps its age; a reconnect starts over with an
// unconditional GET; and a 304 to a GET that held nothing is the server's error.
TEST_CASE("Allsky ObservingConditions Driver - a 304 downloads and decodes nothing, and the frame keeps its age",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNight, camera_config(std::chrono::seconds(60)));
    rig.connect();
    const std::size_t frame_bytes = rig.camera.bytes();
    CHECK(frame_bytes > 0);
    for (int i = 0; i < 5; ++i) {
        rig.poll(std::chrono::seconds(60));
    }
    CHECK(rig.camera.bytes() == frame_bytes);
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(300.0));
    const auto gets = rig.gets();
    REQUIRE(gets.size() == 6);
    CHECK(gets[0].if_none_match.empty());
    CHECK(gets[5].if_none_match == "\"1\"");
    CHECK(gets[5].if_modified_since == "Tue, 24 Nov 2026 21:11:00 GMT");

    rig.driver->set_connected(false);
    rig.connect();
    CHECK(rig.gets().back().if_none_match.empty());  // the reconnect dropped the frame and its validators

    rig.camera.validators = false;
    rig.fake.set_responder([inner = rig.camera.responder()](const FakeHttpClient::Request& r) {
        auto reply = inner(r);
        if (r.method == "GET") {
            reply.status = 304;
            reply.body.clear();
        }
        return reply;
    });
    rig.driver->set_connected(false);
    rig.connect();
    rig.poll(std::chrono::seconds(60));
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_link_fault() ==
          "Allsky image request answered 304 to an unconditional request (3 consecutive failures)");
    rig.driver->set_connected(false);
}

// A camera whose software stopped still serves its last frame, from a server without validators: the same bytes again
// are no new reading, so the reading ages, and past the stale bound CloudCover has no value.
TEST_CASE("Allsky ObservingConditions Driver - a stalled camera ages out", "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.camera.validators = false;
    rig.connect();
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    rig.poll();
    rig.poll();
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(600.0));
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    rig.poll(std::chrono::seconds(299));  // 14 min 59 s
    CHECK(rig.driver->get_cloud_cover() <= 10.0);
    rig.poll(std::chrono::seconds(1));
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::ValueNotSet);
    CHECK(message == "The allsky camera has published no new frame for 900 s");
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 12));
    rig.poll();
    CHECK(rig.driver->get_cloud_cover() <= 10.0);  // a new frame: a fresh reading
    rig.driver->set_connected(false);
}

// The real libcurl client against a server that sends half the frame and then holds the connection: Disconnect
// aborts the download and returns long before the 60 s request timeout.
TEST_CASE("Allsky ObservingConditions Driver - Disconnect aborts a download in flight",
          "[allsky][observingconditions][unit]") {
    FakeTaskClock clock;
    alpacacore::test::LoopbackHttpServer server;
    server.set_body(star_field_jpeg(50));
    server.set_content_type("image/jpeg");
    auto config = camera_config();
    config.image_url = server.url("/image.jpg");
    auto driver = as::create_allsky_observingconditions(
        0, config, alpacacore::util::make_curl_http_client("AlpacaBridge-Test/1.0"), clock, [] { return kNight; });
    REQUIRE(alpacacore::test::connect_and_park(*driver, clock, kRendezvous));
    const int served = server.requests();  // the HEAD and the first frame
    server.set_mode(alpacacore::test::LoopbackHttpServer::Mode::SlowBody);
    clock.advance(std::chrono::minutes(5));
    REQUIRE(alpacacore::test::wait_until([&] { return server.requests() > served; }));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // into the held body
    const auto t0 = std::chrono::steady_clock::now();
    driver->set_connected(false);
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5));
    CHECK_FALSE(driver->get_connected());
    CHECK(clock.waiter_count() == 0);
}

// Decision 0009 rules 1 to 5, the WeeWX policy: three failed polls latch a fault that refuses reads while Connected
// holds; a good poll clears it. A fault standing past two poll intervals (never under 30 s) loses the camera:
// Connected false, NotConnected with the kept fault, the loss stamped once; only Connect relinks.
TEST_CASE("Allsky ObservingConditions Driver - three failed polls latch a fault; a standing one loses the camera",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNight, camera_config(std::chrono::seconds(60)));
    rig.connect();
    rig.fake.fail_next(1000);
    rig.poll(std::chrono::seconds(60));
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_link_fault().empty());
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_link_fault() == "scripted HTTP request failure (3 consecutive failures)");
    std::string message;
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::DriverException);
    CHECK(message ==
          "Allsky camera communications compromised: scripted HTTP request failure (3 consecutive failures)");
    CHECK(rig.code([&] { (void)rig.driver->get_time_since_last_update(""); }) == AlpacaError::DriverException);
    rig.fake.fail_next(0);
    {
        std::lock_guard<std::mutex> lock(rig.camera.m);
        rig.camera.validators = false;
        rig.camera.get_status = 500;
    }
    // Rule 1: a failed Refresh changes nothing; a good one clears the standing fault, as a good poll does.
    rig.refresh();
    CHECK(rig.driver->get_link_fault() == "scripted HTTP request failure (3 consecutive failures)");
    {
        std::lock_guard<std::mutex> lock(rig.camera.m);
        rig.camera.get_status = 200;
    }
    rig.refresh();
    CHECK(rig.driver->get_link_fault().empty());
    // Whatever a fetch throws counts as a failed poll, an exception outside std::exception too.
    rig.fake.set_responder([](const FakeHttpClient::Request&) -> alpacacore::util::HttpResponse { throw 42; });
    for (int i = 0; i < 3; ++i) {
        rig.poll(std::chrono::seconds(60));
    }
    CHECK(rig.driver->get_link_fault() == "Allsky image request failed (3 consecutive failures)");
    rig.fake.set_responder(rig.camera.responder());
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_link_fault().empty());

    rig.fake.fail_next(1000);
    for (int i = 0; i < 3; ++i) {
        rig.poll(std::chrono::seconds(60));
    }
    rig.poll(std::chrono::milliseconds(119999));  // the bound is two poll intervals after the latch
    CHECK(rig.driver->get_connected());
    rig.poll(std::chrono::seconds(60));
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.clock.waiter_count() == 0);  // the poll ended
    CHECK(as::consume_link_lost_at_for_testing(*rig.driver).has_value());
    CHECK(rig.code([&] { (void)rig.driver->get_cloud_cover(); }, &message) == AlpacaError::NotConnected);
    CHECK(message.find("Allsky camera lost (") == 0);
    CHECK_FALSE(rig.driver->get_link_fault().empty());  // rule 5: kept until the next Connect
    rig.fake.fail_next(0);
    rig.connect();
    CHECK(rig.driver->get_link_fault().empty());
    rig.driver->set_connected(false);
}

TEST_CASE("Allsky ObservingConditions Driver - unsupported sensors, AveragePeriod and the state machine",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    auto& d = *rig.driver;
    CHECK(rig.code([&] { (void)d.get_cloud_cover(); }) == AlpacaError::NotConnected);
    CHECK(rig.code([&] { (void)d.get_temperature(); }) == AlpacaError::NotConnected);
    CHECK(d.get_device_state().empty());
    // InvalidValue precedes the connection check.
    CHECK(rig.code([&] { d.set_average_period(2.0); }) == AlpacaError::InvalidValue);
    CHECK(rig.code([&] { (void)d.get_time_since_last_update("Bogus"); }) == AlpacaError::InvalidValue);
    CHECK(rig.code([&] { (void)d.get_sensor_description("Bogus"); }) == AlpacaError::InvalidValue);
    rig.connect();
    CHECK(d.get_average_period() == 0.0);
    d.set_average_period(0.0);
    CHECK(rig.code([&] { (void)d.get_temperature(); }) == AlpacaError::PropertyNotImplemented);
    CHECK(rig.code([&] { (void)d.get_sky_quality(); }) == AlpacaError::PropertyNotImplemented);
    CHECK(rig.code([&] { (void)d.get_time_since_last_update("Humidity"); }) == AlpacaError::PropertyNotImplemented);
    CHECK(rig.code([&] { (void)d.get_sensor_description("Humidity"); }) == AlpacaError::PropertyNotImplemented);
    CHECK(d.get_time_since_last_update("") == Approx(0.0));
    d.set_connected(true);  // a Connect while connected changes nothing
    CHECK(rig.fake.requests().size() == 2);
    rig.refresh();  // 304, nothing new
    CHECK(rig.gets().size() == 2);
    d.set_connected(false);
    CHECK(rig.code([&] { (void)d.get_cloud_cover(); }) == AlpacaError::NotConnected);
    CHECK(rig.code([&] { d.refresh(); }) == AlpacaError::NotConnected);
}

// Falsified by: alpacadriver.h command_string() returning an empty string instead of throwing.
TEST_CASE("Allsky ObservingConditions Driver - Commands and Actions are refused and ask the camera nothing",
          "[allsky][observingconditions][unit]") {
    const bool connected = GENERATE(false, true);
    CAPTURE(connected);
    Rig rig;
    auto& d = *rig.driver;
    if (connected) rig.connect();
    const auto asked = rig.fake.requests().size();
    CHECK(d.get_supported_actions().empty());
    CHECK_FALSE(d.can_action("anything"));
    require_alpaca_error([&] { (void)d.action("anything", ""); }, AlpacaError::ActionNotImplemented);
    for (const bool raw : {false, true}) {
        require_alpaca_error([&] { (void)d.command_blind("x", raw); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_bool("x", raw); }, AlpacaError::MethodNotImplemented);
        require_alpaca_error([&] { (void)d.command_string("x", raw); }, AlpacaError::MethodNotImplemented);
    }
    CHECK(rig.fake.requests().size() == asked);
}

// Falsified by: allsky_observingconditions_driver.cpp get_wind_gust() returning 0.0 (a sensor the camera does not have
// reads as a value).
TEST_CASE("Allsky ObservingConditions Driver - every sensor but CloudCover is NotConnected, then not implemented",
          "[allsky][observingconditions][unit]") {
    using Driver = alpacacore::ObservingConditionsDriver;
    struct Sensor {
        const char* name;
        double (Driver::*read)() const;
    };
    const Sensor sensors[] = {
        {"DewPoint", &Driver::get_dew_point},
        {"Humidity", &Driver::get_humidity},
        {"Pressure", &Driver::get_pressure},
        {"RainRate", &Driver::get_rain_rate},
        {"SkyBrightness", &Driver::get_sky_brightness},
        {"SkyQuality", &Driver::get_sky_quality},
        {"SkyTemperature", &Driver::get_sky_temperature},
        {"StarFWHM", &Driver::get_star_fwhm},
        {"Temperature", &Driver::get_temperature},
        {"WindDirection", &Driver::get_wind_direction},
        {"WindGust", &Driver::get_wind_gust},
        {"WindSpeed", &Driver::get_wind_speed},
    };
    Rig rig;
    const Driver& d = *rig.driver;
    const auto refuse_all = [&](int code) {
        for (const auto& sensor : sensors) {
            CAPTURE(sensor.name);
            CHECK(rig.code([&] { (void)(d.*sensor.read)(); }) == code);
            CHECK(rig.code([&] { (void)d.get_time_since_last_update(sensor.name); }) == code);
            // The description needs no connection: the camera never has this sensor.
            CHECK(rig.code([&] { (void)d.get_sensor_description(sensor.name); }) ==
                  AlpacaError::PropertyNotImplemented);
        }
    };
    refuse_all(AlpacaError::NotConnected);
    rig.connect();
    refuse_all(AlpacaError::PropertyNotImplemented);
    CHECK_NOTHROW(d.get_sensor_description("CloudCover"));
    CHECK_NOTHROW(d.get_time_since_last_update("CloudCover"));
}

// #3922: ASCOM wants SensorDescription answered while disconnected, and the camera has one sensor whatever it answers.
TEST_CASE("Allsky ObservingConditions Driver - SensorDescription answers while disconnected",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    const auto& d = *rig.driver;
    const auto check_answers = [&] {
        CHECK(d.get_sensor_description("CloudCover").find("Cloud cover from the allsky image") == 0);
        CHECK(rig.code([&] { (void)d.get_sensor_description("Humidity"); }) == AlpacaError::PropertyNotImplemented);
        CHECK(rig.code([&] { (void)d.get_sensor_description("Bogus"); }) == AlpacaError::InvalidValue);
    };
    check_answers();
    CHECK(rig.fake.requests().empty());
    rig.connect();
    check_answers();
    rig.driver->set_connected(false);
    check_answers();
    CHECK(rig.code([&] { (void)d.get_cloud_cover(); }) == AlpacaError::NotConnected);
}

// Decision 0009 rule 1: only a scheduled poll counts towards the latch, and a Refresh does not move the next one. A
// failed Refresh shows in the age, which goes on growing.
TEST_CASE("Allsky ObservingConditions Driver - a failed Refresh counts no failed poll and delays none",
          "[allsky][observingconditions][unit]") {
    Rig rig(kNight, camera_config(std::chrono::seconds(60)));
    rig.connect();
    rig.fake.fail_next(1000);
    rig.clock.advance(std::chrono::seconds(30));
    for (int i = 0; i < 5; ++i) rig.refresh();
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(30.0));
    const auto before = rig.gets().size();
    CHECK(before == 6);
    rig.poll(std::chrono::seconds(30));  // 60 s after the Connect: the first scheduled poll
    CHECK(rig.gets().size() == before + 1);
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_link_fault().empty());
    rig.poll(std::chrono::seconds(60));
    CHECK(rig.driver->get_link_fault() == "scripted HTTP request failure (3 consecutive failures)");
    rig.driver->set_connected(false);
}

// A download that a Disconnect ends is no failure of the camera. A Connect that is held keeps the Disconnect recorded
// against it waiting, so the poll meets the abort before it is stopped.
TEST_CASE("Allsky ObservingConditions Driver - a poll that a Disconnect aborts is no failed poll",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    alpacacore::test::Latch entry;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true")
                                                     entry.block();
                                             });
    rig.driver->connect();
    REQUIRE(entry.wait_entered());
    rig.driver->disconnect();
    for (int i = 0; i < 3; ++i) rig.poll();
    CHECK(rig.gets().size() == 4);  // the Connect's, and three that were aborted
    CHECK(rig.driver->get_link_fault().empty());
    CHECK(rig.driver->get_connected());
    entry.release();
    CHECK(alpacacore::test::wait_until([&] { return !rig.driver->get_connecting(); }));
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("Allsky ObservingConditions Driver - a refused poll thread fails the Connect",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    as::seams_for_testing(*rig.driver).poll_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS(rig.driver->set_connected(true));
    CHECK_FALSE(rig.driver->get_connected());
}

// #3917: the real libcurl client against a server that takes the connection and never answers the HEAD. A Disconnect
// ends the Connect within about a second (libcurl looks at the abort once a second), not at the 60 s request timeout,
// whichever way the Connect came: a client's own, or the synchronous one of the conditions safety monitor.
TEST_CASE("Allsky ObservingConditions Driver - a Disconnect ends a Connect whose HEAD hangs",
          "[allsky][observingconditions][unit]") {
    alpacacore::test::LoopbackHttpServer server;
    server.set_mode(alpacacore::test::LoopbackHttpServer::Mode::Stall);
    auto config = camera_config();
    config.image_url = server.url("/image.jpg");
    config.timeout = std::chrono::seconds(15);
    FakeTaskClock clock;
    auto driver = as::create_allsky_observingconditions(
        0, config, alpacacore::util::make_curl_http_client("AlpacaBridge-Test/1.0"), clock, [] { return kNight; });
    const auto settles = [&] {
        const auto t0 = std::chrono::steady_clock::now();
        driver->disconnect();
        const bool settled =
            alpacacore::test::wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(30));
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(4));
        return settled;
    };
    SECTION("the client's Connect") {
        driver->connect();
        REQUIRE(alpacacore::test::wait_until([&] { return server.requests() == 1; }));
        CHECK(settles());
        CHECK(driver->get_last_connect_error() == "Allsky camera connection cancelled by Disconnect");
    }
    SECTION("a synchronous Connect of another caller") {
        std::string message;
        auto call = std::async(std::launch::async,
                               [&] { return error_code_of([&] { driver->set_connected(true); }, &message); });
        REQUIRE(alpacacore::test::wait_until([&] { return server.requests() == 1; }));
        CHECK(settles());
        CHECK(call.get() == AlpacaError::NotConnected);
        CHECK(message == "Allsky camera connection cancelled by Disconnect");
    }
    CHECK_FALSE(driver->get_connected());
    // The Disconnect is over: the next Connect is not cancelled by it.
    server.set_mode(alpacacore::test::LoopbackHttpServer::Mode::Answer);
    server.set_body(star_field_jpeg(50));
    CHECK(error_code_of([&] { driver->set_connected(true); }) == 0);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// #3917: the destructor aborts, then waits for the connection task. A Connect that begins only after that abort must
// still see it: here the task is held at its first log line until the destructor waits for it.
TEST_CASE("Allsky ObservingConditions Driver - a Connect that starts late does not outlive the destructor's abort",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    std::atomic<int> answered{0};
    rig.fake.set_delay(std::chrono::milliseconds(300));  // the abort is looked at before and after it
    rig.fake.set_responder([&, inner = rig.camera.responder()](const FakeHttpClient::Request& r) {
        answered.fetch_add(1);
        return inner(r);
    });
    alpacacore::test::Latch entry;
    const alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                             [&](alpacacore::logging::LogLevel, std::string_view message) {
                                                 if (message == "run_connection_task: entry connect=true")
                                                     entry.block();
                                             });
    rig.driver->connect();
    REQUIRE(entry.wait_entered());
    std::thread destroyer([&] { rig.driver.reset(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));  // into the destructor's join, which nothing shows
    entry.release();
    destroyer.join();
    CHECK(answered.load() == 0);  // no HEAD was answered: the abort was still set
}

// #3917: Refresh wakes the poll and returns, however long the download takes. One that lands during a download is
// fetched after it, so the answer is never older than the Refresh. Until then the held reading keeps its own age.
TEST_CASE("Allsky ObservingConditions Driver - Refresh returns at once and the poll fetches after it",
          "[allsky][observingconditions][unit]") {
    Rig rig;
    rig.connect();
    rig.clock.advance(std::chrono::seconds(60));
    alpacacore::test::Latch download;
    std::atomic<bool> hold{true};
    rig.fake.set_responder([&, inner = rig.camera.responder()](const FakeHttpClient::Request& r) {
        auto reply = inner(r);  // the frame as it is when the download starts
        if (r.method == "GET" && hold.exchange(false)) download.block();
        return reply;
    });
    rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
    const auto next = star_field_jpeg(150, 30, 7, false, 12);  // drawn before t0: it takes seconds under a sanitizer
    const auto waits = rig.clock.wait_count();
    const auto t0 = std::chrono::steady_clock::now();
    rig.driver->refresh();
    REQUIRE(download.wait_entered());
    rig.camera.set(next);
    rig.driver->refresh();
    rig.driver->refresh();
    CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5));
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(60.0));  // not the refreshed one yet
    download.release();
    REQUIRE(rig.clock.wait_for_wait_count(waits + 1, kRendezvous));
    CHECK(rig.driver->get_time_since_last_update("CloudCover") == Approx(0.0));
    const auto gets = rig.gets();
    REQUIRE(gets.size() == 3);  // the Connect's, the held one and one for the two Refreshes during it
    CHECK(gets[2].if_none_match == "\"2\"");
    CHECK(rig.fake.max_in_flight() == 1);
    rig.driver->set_connected(false);
}

#ifdef ALPACACORE_ENABLE_CONDITIONS
// #3917: the conditions safety monitor over this driver and a weather station with no CloudCover (WeeWX). A camera
// that freezes at night is unsafe at the configured age and stays unsafe; one with no frame yet is unsafe too; in
// daylight the camera measures nothing and that alone is no reason.
TEST_CASE("Allsky ObservingConditions Driver - the conditions monitor is unsafe when the camera freezes at night",
          "[allsky][conditions][observingconditions][unit]") {
    namespace cs = alpacacore::vendor::conditions;
    const auto monitor = [](Rig& rig, std::chrono::seconds max_cloud_age) {
        auto weather = std::make_shared<alpacacore::test::FakeObservingConditionsSource>(0);
        weather->set("rainrate", 0.0);
        std::shared_ptr<alpacacore::ObservingConditionsDriver> camera(std::shared_ptr<void>{}, rig.driver.get());
        cs::ConditionsSafetyConfig config;
        config.cloud_device = 1;
        config.hold_off = std::chrono::seconds(0);
        config.max_cloud_age = max_cloud_age;
        config.poll_interval = std::chrono::hours(24);
        return cs::create_conditions_safetymonitor(
            0, config,
            [weather, camera](int n) -> std::shared_ptr<alpacacore::ObservingConditionsDriver> {
                if (n == 0) return weather;
                return camera;
            },
            rig.clock);
    };
    SECTION("night") {
        // Within the camera's own 15 minute bound, and past it.
        const auto max_age = GENERATE(std::chrono::minutes(10), std::chrono::minutes(15), std::chrono::minutes(60));
        CAPTURE(max_age.count());
        Rig rig;
        rig.connect();
        auto safety = monitor(rig, max_age);
        safety->set_connected(true);
        CHECK_FALSE(safety->get_is_safe());  // one frame: no cloud cover yet
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 6));
        rig.poll();
        CHECK(safety->get_is_safe());
        rig.poll();  // frozen from here on: 304s
        CHECK(safety->get_is_safe());
        for (int minutes = 10; minutes <= 90; minutes += 5) {
            rig.poll();
            CAPTURE(minutes);
            if (minutes > 10) CHECK_FALSE(safety->get_is_safe());
        }
        rig.camera.set(star_field_jpeg(150, 30, 7, false, 12));
        rig.poll();
        CHECK(safety->get_is_safe());
        safety->set_connected(false);
    }
    SECTION("daylight") {
        Rig rig(kNoon);
        rig.connect();
        auto safety = monitor(rig, std::chrono::minutes(15));
        safety->set_connected(true);
        CHECK(safety->get_is_safe());
        for (int i = 0; i < 6; ++i) rig.poll();  // half an hour of the same frame: daytime capture is off
        CHECK(safety->get_is_safe());
        safety->set_connected(false);
    }
}
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Allsky ObservingConditions Driver - the test seams refuse another vendor's driver",
          "[allsky][observingconditions][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_observingconditions(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::allsky::seams_for_testing(*other), std::bad_cast);
}
#endif
