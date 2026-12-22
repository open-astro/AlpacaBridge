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
#include <alpacacore/vendor/gphoto/gphoto_camera_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_gphoto_sdk.h"
#include "fake_raw_decoder.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("GPhoto Camera Driver - Defaults", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Camera);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // No physical DSLR is ever attached to a CI runner, so libgphoto2's USB
    // autodetect always comes back empty and the driver serves this literal
    // fallback name (see get_name()/preload_camera_info_locked).
    CHECK(driver->get_name() == "GPhoto Camera");
    CHECK(driver->get_sensor_name().empty());  // unknown: "" (ICameraV4), never a placeholder
    CHECK(driver->get_has_shutter() == true);  // DSLRs have a real mechanical shutter
    CHECK(driver->get_can_abort_exposure() == true);
    CHECK(driver->get_can_stop_exposure() == true);
    CHECK(driver->get_can_asymmetric_bin() == false);
    CHECK(driver->get_can_pulse_guide() == false);
    CHECK(driver->get_can_set_ccd_temperature() == false);
}

TEST_CASE("GPhoto Camera Driver - Device metadata", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(3, 1);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "DSLR / Mirrorless Camera Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore GPhoto Camera Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);  // ICameraV4 (Platform 7)
    CHECK(driver->get_unique_id() == "GPHOTO_3");
    REQUIRE(driver->get_device_sdk_version().has_value());
    CHECK(driver->get_device_sdk_version()->find("libgphoto2") != std::string::npos);
}

TEST_CASE("GPhoto Camera Driver - Not connected throws", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    require_alpaca_error([&] { driver->set_gain(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_gains(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->abort_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_exposure_max(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_exposure_min(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("GPhoto Camera Driver - Disconnected state", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_camera_x_size(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_camera_y_size(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_num_x(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_num_y(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_start_x(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_start_y(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_max_adu(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_sensor_type(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_bin_x() == 1);
    CHECK(driver->get_bin_y() == 1);
    CHECK(driver->get_max_bin_x() == 1);
    CHECK(driver->get_max_bin_y() == 1);
    require_alpaca_error([&]() { driver->get_cooler_on(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_cooler_power(); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver->get_readout_modes() == std::vector<std::string>{"Normal"});
}

TEST_CASE("GPhoto Camera Driver - Unsupported actions", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&] { (void)driver->action("anything", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&] { (void)driver->command_blind("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_bool("", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&] { (void)driver->command_string("", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("GPhoto Camera Driver - Sub-exposure and binning not supported", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    require_alpaca_error([&] { driver->set_sub_exposure_duration(1.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("GPhoto Camera Driver - Value range validation and ASCOM error codes", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    require_alpaca_error([&]() { driver->get_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_gain(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->start_exposure(1.0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->stop_exposure(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->pulse_guide(0, 100); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_array(); }, alpacacore::AlpacaError::NotConnected);
    // Invalid arguments take precedence over disconnection; valid requests above still require a connection.
    for (const double duration : {-1.0, 3601.0, std::numeric_limits<double>::infinity(),
                                  -std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        require_alpaca_error([&]() { driver->start_exposure(duration, true); }, alpacacore::AlpacaError::InvalidValue);
    }
    for (const int bin : {0, 2}) {
        require_alpaca_error([&]() { driver->set_bin_x(bin); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_bin_y(bin); }, alpacacore::AlpacaError::InvalidValue);
    }
    for (const int mode : {-1, 1}) {
        require_alpaca_error([&]() { driver->set_readout_mode(mode); }, alpacacore::AlpacaError::InvalidValue);
    }
}

TEST_CASE("GPhoto Camera Driver - Unsupported method error codes", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    // Properties this vendor never supports (no offset register, no fast readout, no sub-exposure, no gain range)
    // throw NotConnected while disconnected: the connection check comes before the capability answer (AGENTS.md
    // "ASCOM contract precedence"). The connected NotImplemented is pinned in test_gphoto_fake_sdk.cpp.
    namespace AlpacaError = alpacacore::AlpacaError;
    require_alpaca_error([&]() { driver->get_offset(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_offset(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset_max(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offset_min(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_offsets(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_gain_max(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_gain_min(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_sub_exposure_duration(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_sub_exposure_duration(0.0); }, AlpacaError::NotConnected);

    require_alpaca_error([&]() { driver->get_set_ccd_temperature(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_set_ccd_temperature(0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_fast_readout(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_fast_readout(true); }, alpacacore::AlpacaError::NotConnected);

    // NotConnected before the unknown-geometry InvalidOperation (#1919); the connected answer is pinned in
    // test_gphoto_fake_sdk.cpp "MLU on skips the connect priming capture".
    require_alpaca_error([&]() { driver->get_bayer_offset_x(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_bayer_offset_y(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("GPhoto Camera Driver - State machine contracts", "[gphoto][camera][unit]") {
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0);

    require_alpaca_error([&]() { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_image_ready(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == true);
    require_alpaca_error([&]() { (void)driver->get_percent_completed(); }, alpacacore::AlpacaError::NotConnected);
}

// ── Connected members over the SDK fake ─────────────────────────────────────

namespace {

using alpacacore::test::FakeGPhotoSDK;
using alpacacore::test::FakeRawDecoder;

// A camera that connects and primes: an ISO widget and a shutter-speed list. Pass a unique_test_model() name:
// a plain model name would leave a line in the shared sensor cache.
FakeGPhotoSDK::FakeCamera make_connectable_camera(const std::string& model) {
    FakeGPhotoSDK::FakeCamera cam;
    cam.model = model;
    cam.port = "usb:001,004";
    cam.choices["iso"] = {"100", "200", "400", "800"};
    cam.choice_value["iso"] = "200";
    cam.choices["shutterspeed2"] = {"1/4000", "1/200", "1", "30", "bulb"};
    cam.choice_value["shutterspeed2"] = "1/200";
    cam.toggle_value["bulb"] = false;
    return cam;
}

// Polls ImageReady for up to 5 s; a fake exposure of 0.01 s finishes in a few polls.
bool wait_until_image_ready(const alpacacore::CameraDriver& driver) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
        if (driver.get_image_ready()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

}  // namespace

TEST_CASE("GPhoto Camera Driver - Connected capability members report the decoded frame", "[gphoto][camera][unit]") {
    // Falsified by: get_max_adu returning 65535 instead of the decoded frame's maximum, get_sensor_type
    // returning Monochrome, get_heat_sink_temperature not following the decoded sensor temperature,
    // get_can_fast_readout returning true, get_exposure_resolution returning 1e-6, get_image_array_variant
    // returning "Int16", or either pixel size returning a made-up non-zero value for an unlisted model.
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    FakeRawDecoder decoder;
    decoder.canned_frame.max_adu = 16383;
    decoder.canned_frame.sensor_temperature = 31.5;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    driver->start_exposure(0.01, true);
    REQUIRE(wait_until_image_ready(*driver));

    CHECK(driver->get_max_adu() == 16383);
    CHECK(driver->get_sensor_type() == alpacacore::SensorType::RGGB);
    CHECK(driver->get_ccd_temperature() == 31.5);
    CHECK(driver->get_heat_sink_temperature() == 31.5);
    CHECK_FALSE(driver->get_can_fast_readout());
    CHECK(driver->get_exposure_resolution() == 0.001);
    CHECK(driver->get_image_array_variant() == "Int32");
    CHECK(driver->get_readout_mode() == 0);
    // The fake's model is not in the pixel-size table (unique_test_model() suffixes it, and a listed model
    // would write a shared sensor-cache line), so both axes report ASCOM's "unknown".
    CHECK(driver->get_pixel_size_x() == 0.0);
    CHECK(driver->get_pixel_size_y() == 0.0);

    driver->set_connected(false);
}

TEST_CASE("GPhoto Camera Driver - Heat sink temperature is PropertyNotImplemented without a sensor reading",
          "[gphoto][camera][unit]") {
    // Falsified by: get_heat_sink_temperature returning 0.0 when the frame carries no sensor temperature.
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    FakeRawDecoder decoder;  // canned frame has no sensor temperature
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    require_alpaca_error([&] { (void)driver->get_heat_sink_temperature(); },
                         alpacacore::AlpacaError::PropertyNotImplemented);

    driver->set_connected(false);
}

TEST_CASE("GPhoto Camera Driver - Connected ROI round-trips and rejects negative values", "[gphoto][camera][unit]") {
    // Falsified by: any of the four setters dropping the value, accepting a negative one, or a rejected write
    // changing the stored value; the 8x6 frame sets the default NumX/NumY.
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    CHECK(driver->get_num_x() == 8);
    CHECK(driver->get_num_y() == 6);
    CHECK(driver->get_start_x() == 0);
    CHECK(driver->get_start_y() == 0);

    driver->set_num_x(4);
    driver->set_num_y(3);
    driver->set_start_x(2);
    driver->set_start_y(1);
    CHECK(driver->get_num_x() == 4);
    CHECK(driver->get_num_y() == 3);
    CHECK(driver->get_start_x() == 2);
    CHECK(driver->get_start_y() == 1);

    const int invalid = alpacacore::AlpacaError::InvalidValue;
    require_alpaca_error([&] { driver->set_num_x(-1); }, invalid);
    require_alpaca_error([&] { driver->set_num_y(-1); }, invalid);
    require_alpaca_error([&] { driver->set_start_x(-1); }, invalid);
    require_alpaca_error([&] { driver->set_start_y(-1); }, invalid);
    CHECK(driver->get_num_x() == 4);
    CHECK(driver->get_num_y() == 3);
    CHECK(driver->get_start_x() == 2);
    CHECK(driver->get_start_y() == 1);

    driver->set_connected(false);
}

// #2261: StartExposure checks the frame against the sensor through util::camera_frame_request.h, NumX/NumY above the
// sensor before StartX/StartY off it, as on every camera. A frame bad both ways therefore answers the above-the-sensor
// check, which GPhoto words as "ROI extends beyond sensor bounds" (it checked the start first before #2261); each
// one-way misfit keeps its own text.
TEST_CASE("GPhoto Camera Driver - StartExposure names the first way a frame misses the sensor",
          "[gphoto][camera][unit]") {
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);
    REQUIRE(driver->get_camera_x_size() == 8);  // the canned 8x6 priming frame

    const auto refusal = [&] {
        try {
            driver->start_exposure(0.01, true);
        } catch (const alpacacore::AlpacaException& e) {
            CHECK(e.error_code() == alpacacore::AlpacaError::InvalidValue);
            return std::string(e.what());
        }
        return std::string("accepted");
    };
    driver->set_num_x(9);    // above the 8-pixel sensor
    driver->set_start_x(8);  // and starting off it
    CHECK(refusal() == "ROI extends beyond sensor bounds");
    driver->set_num_x(4);  // only the start is off the sensor
    CHECK(refusal() == "Start position outside sensor bounds");
    driver->set_start_x(5);  // on the sensor, but 5 + 4 runs past its edge
    CHECK(refusal() == "ROI extends beyond sensor bounds");

    driver->set_connected(false);
}

TEST_CASE("GPhoto Camera Driver - ROI and cooler setters throw NotConnected while disconnected",
          "[gphoto][camera][unit]") {
    // Falsified by: dropping ensure_connected() from set_roi_dimension_locked or set_cooler_on.
    FakeGPhotoSDK fake;
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);

    const int not_connected = alpacacore::AlpacaError::NotConnected;
    require_alpaca_error([&] { driver->set_num_x(1); }, not_connected);
    require_alpaca_error([&] { driver->set_start_y(1); }, not_connected);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, not_connected);
}

TEST_CASE("GPhoto Camera Driver - Connected set_cooler_on answers PropertyNotImplemented both ways",
          "[gphoto][camera][unit]") {
    // Falsified by: set_cooler_on(false) returning quietly, or either call throwing another code.
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    FakeRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);

    require_alpaca_error([&] { driver->set_cooler_on(true); }, alpacacore::AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&] { driver->set_cooler_on(false); }, alpacacore::AlpacaError::PropertyNotImplemented);

    driver->set_connected(false);
}

// LibRawDecoder over DNG files the test builds in memory (no RAW fixture is committed): a little-endian TIFF with
// one IFD and one uncompressed 16-bit strip, the smallest file libraw accepts as raw (both sides at least 22 px).
namespace {

struct TestDng {
    int width = 32;
    int height = 24;
    bool linear_raw = false;             // PhotometricInterpretation LinearRaw: 3 samples, no CFA
    std::uint8_t cfa[4] = {1, 0, 2, 1};  // GRBG: the red cell is (x 1, y 0)
    std::uint32_t white_level = 4095;
    bool truncated = false;                    // half the strip the header promises
    std::optional<std::uint16_t> temperature;  // a Kodak IFD (tag 33424) whose tag 0x0413 libraw reads as
                                               // the sensor temperature
    std::optional<std::vector<std::uint16_t>> active_area;  // ActiveArea (tag 50829): top, left, bottom, right
};

std::uint16_t test_dng_pixel(std::size_t i) { return static_cast<std::uint16_t>(i % 4096); }

std::vector<std::uint8_t> build_test_dng(const TestDng& o) {
    struct Entry {
        std::uint16_t type;
        std::uint32_t count;
        std::vector<std::uint8_t> bytes;
    };
    const auto put16 = [](std::vector<std::uint8_t>& v, std::uint32_t x) {
        v.push_back(static_cast<std::uint8_t>(x & 0xff));
        v.push_back(static_cast<std::uint8_t>((x >> 8) & 0xff));
    };
    const auto put32 = [&](std::vector<std::uint8_t>& v, std::uint32_t x) {
        put16(v, x & 0xffff);
        put16(v, x >> 16);
    };
    std::map<std::uint16_t, Entry> ifd;  // TIFF wants the tags in ascending order
    const auto shorts = [&](std::uint16_t tag, const std::vector<std::uint16_t>& values) {
        Entry e{3, static_cast<std::uint32_t>(values.size()), {}};
        for (const auto value : values) put16(e.bytes, value);
        ifd[tag] = e;
    };
    const auto long1 = [&](std::uint16_t tag, std::uint32_t value) {
        Entry e{4, 1, {}};
        put32(e.bytes, value);
        ifd[tag] = e;
    };
    const auto bytes = [&](std::uint16_t tag, std::vector<std::uint8_t> values) {
        ifd[tag] = Entry{1, static_cast<std::uint32_t>(values.size()), std::move(values)};
    };
    const auto ascii = [&](std::uint16_t tag, const std::string& text) {
        Entry e{2, static_cast<std::uint32_t>(text.size() + 1), {text.begin(), text.end()}};
        e.bytes.push_back(0);
        ifd[tag] = e;
    };

    const int samples_per_pixel = o.linear_raw ? 3 : 1;
    const std::size_t samples = static_cast<std::size_t>(o.width) * o.height * samples_per_pixel;
    long1(254, 0);  // NewSubFileType: the main image
    long1(256, static_cast<std::uint32_t>(o.width));
    long1(257, static_cast<std::uint32_t>(o.height));
    shorts(258, std::vector<std::uint16_t>(samples_per_pixel, 16));           // BitsPerSample
    shorts(259, {1});                                                         // Compression: none
    shorts(262, {static_cast<std::uint16_t>(o.linear_raw ? 34892 : 32803)});  // LinearRaw or CFA
    ascii(271, "AlpacaCore");
    ascii(272, "Test DNG");
    long1(273, 0);  // StripOffsets, set below
    shorts(277, {static_cast<std::uint16_t>(samples_per_pixel)});
    long1(278, static_cast<std::uint32_t>(o.height));  // RowsPerStrip: one strip
    long1(279, static_cast<std::uint32_t>(samples * 2));
    shorts(284, {1});  // PlanarConfiguration: chunky
    if (!o.linear_raw) {
        shorts(33421, {2, 2});  // CFARepeatPatternDim
        bytes(33422, {o.cfa[0], o.cfa[1], o.cfa[2], o.cfa[3]});
    }
    if (o.temperature) long1(33424, 0);  // KodakIFD offset, set below
    bytes(50706, {1, 4, 0, 0});          // DNGVersion 1.4
    ascii(50708, "AlpacaCore Test DNG");
    long1(50717, o.white_level);
    if (o.active_area) shorts(50829, *o.active_area);

    // Header, IFD, the values too long for an entry, the Kodak IFD, then the pixels.
    const std::uint32_t ifd_offset = 8;
    const std::uint32_t values_offset = ifd_offset + 2 + 12 * static_cast<std::uint32_t>(ifd.size()) + 4;
    std::vector<std::uint8_t> table;
    std::vector<std::uint8_t> values;
    std::size_t strip_offset_at = 0;
    std::size_t kodak_offset_at = 0;
    put16(table, static_cast<std::uint32_t>(ifd.size()));
    for (const auto& [tag, e] : ifd) {
        put16(table, tag);
        put16(table, e.type);
        put32(table, e.count);
        if (tag == 273) strip_offset_at = table.size();
        if (tag == 33424) kodak_offset_at = table.size();
        if (e.bytes.size() <= 4) {
            auto inline_value = e.bytes;
            inline_value.resize(4, 0);
            table.insert(table.end(), inline_value.begin(), inline_value.end());
        } else {
            put32(table, values_offset + static_cast<std::uint32_t>(values.size()));
            values.insert(values.end(), e.bytes.begin(), e.bytes.end());
            if (values.size() % 2 != 0) values.push_back(0);
        }
    }
    put32(table, 0);  // no next IFD
    const std::uint32_t kodak_offset = values_offset + static_cast<std::uint32_t>(values.size());
    if (o.temperature) {
        put16(values, 1);       // one entry
        put16(values, 0x0413);  // sensor temperature
        put16(values, 3);       // SHORT
        put32(values, 1);
        put32(values, *o.temperature);
        put32(values, 0);
    }
    const std::uint32_t data_offset = values_offset + static_cast<std::uint32_t>(values.size());
    const auto patch32 = [&](std::size_t at, std::uint32_t x) {
        for (int i = 0; i < 4; ++i) table[at + i] = static_cast<std::uint8_t>((x >> (8 * i)) & 0xff);
    };
    patch32(strip_offset_at, data_offset);
    if (o.temperature) patch32(kodak_offset_at, kodak_offset);

    std::vector<std::uint8_t> file{'I', 'I', 42, 0};
    put32(file, ifd_offset);
    file.insert(file.end(), table.begin(), table.end());
    file.insert(file.end(), values.begin(), values.end());
    const std::size_t written = o.truncated ? samples / 2 : samples;
    for (std::size_t i = 0; i < written; ++i) put16(file, test_dng_pixel(i));
    return file;
}

alpacacore::vendor::gphoto::DecodedFrame decode_test_dng(const TestDng& dng) {
    alpacacore::vendor::gphoto::LibRawDecoder decoder;
    return decoder.decode(build_test_dng(dng));
}

void require_decode_failure(const std::vector<std::uint8_t>& bytes, const std::string& text) {
    alpacacore::vendor::gphoto::LibRawDecoder decoder;
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)decoder.decode(bytes); }, &message) ==
          alpacacore::AlpacaError::DriverException);
    CHECK(message.find(text) != std::string::npos);
}

}  // namespace

TEST_CASE("GPhoto LibRawDecoder - a CFA DNG decodes to its pixels, Bayer phase and white level",
          "[gphoto][camera][unit]") {
    const TestDng dng;
    const auto frame = decode_test_dng(dng);

    CHECK(frame.width == dng.width);
    CHECK(frame.height == dng.height);
    CHECK(frame.bayer_offset_x == 1);  // GRBG
    CHECK(frame.bayer_offset_y == 0);
    CHECK(frame.sensor_type == alpacacore::SensorType::RGGB);
    CHECK(frame.max_adu == 4095);
    CHECK_FALSE(frame.sensor_temperature.has_value());
    REQUIRE(frame.pixels.size() == static_cast<std::size_t>(dng.width) * dng.height);
    for (const std::size_t i : {std::size_t{0}, std::size_t{1}, std::size_t{33}, frame.pixels.size() - 1}) {
        CAPTURE(i);
        CHECK(frame.pixels[i] == test_dng_pixel(i));
    }
}

TEST_CASE("GPhoto LibRawDecoder - a sensor temperature in the file is reported", "[gphoto][camera][unit]") {
    TestDng dng;
    dng.temperature = 31;
    dng.cfa[0] = 0;  // RGGB: the red cell is (0, 0)
    dng.cfa[1] = 1;
    dng.cfa[2] = 1;
    dng.cfa[3] = 2;

    const auto frame = decode_test_dng(dng);

    REQUIRE(frame.sensor_temperature.has_value());
    CHECK(*frame.sensor_temperature == 31.0);
    CHECK(frame.bayer_offset_x == 0);
    CHECK(frame.bayer_offset_y == 0);
}

TEST_CASE("GPhoto LibRawDecoder - bytes libraw cannot open are refused", "[gphoto][camera][unit]") {
    require_decode_failure(std::vector<std::uint8_t>(64, 0x5a), "libraw failed to open captured frame: ");
}

TEST_CASE("GPhoto LibRawDecoder - a frame cut short is refused at unpack", "[gphoto][camera][unit]") {
    TestDng dng;
    dng.truncated = true;
    require_decode_failure(build_test_dng(dng), "libraw failed to unpack captured frame: ");
}

TEST_CASE("GPhoto LibRawDecoder - a LinearRaw DNG with no Bayer data is refused", "[gphoto][camera][unit]") {
    TestDng dng;
    dng.linear_raw = true;
    require_decode_failure(build_test_dng(dng), "libraw produced no Bayer data for this frame");
}

// A camera left on JPEG, or a corrupt file, hands the real decoder bytes libraw refuses. The refusal must fail the
// priming capture and the exposure with their messages, never end the process (#2883: with LibRaw on the stack, a
// build with Ubuntu 24.04's gcc 13 ended in std::terminate at the first refusal).
TEST_CASE("GPhoto Camera Driver - a frame libraw refuses fails the exposure and the server runs on",
          "[gphoto][camera][unit]") {
    alpacacore::test::reset_gphoto_sensor_cache();
    FakeGPhotoSDK fake;
    fake.cameras.push_back(make_connectable_camera(alpacacore::test::unique_test_model("Nikon DSC D5300")));
    fake.capture_result.data = std::vector<std::uint8_t>(64, 0x5a);  // not a RAW file
    alpacacore::vendor::gphoto::LibRawDecoder decoder;
    auto driver = alpacacore::vendor::gphoto::create_gphoto_camera(0, 0, fake, decoder);
    driver->set_connected(true);  // the priming decode is refused: geometry stays unknown
    REQUIRE(driver->get_connected());
    require_alpaca_error([&] { (void)driver->get_bayer_offset_x(); }, alpacacore::AlpacaError::InvalidOperation);

    driver->start_exposure(0.01, true);
    std::string message;
    CHECK(alpacacore::test::wait_until([&] {
        return alpacacore::test::error_code_of([&] { (void)driver->get_image_ready(); }, &message) ==
               alpacacore::AlpacaError::DriverException;
    }));
    CHECK(message.find("libraw failed to open captured frame: ") != std::string::npos);

    driver->set_connected(false);
}

// Mutation-testing gaps (#2959).
TEST_CASE("GPhoto LibRawDecoder - a DNG with an ActiveArea decodes that area, every pixel in place",
          "[gphoto][camera][unit]") {
    TestDng dng;
    dng.active_area = std::vector<std::uint16_t>{2, 4, 24, 32};
    const auto frame = decode_test_dng(dng);

    REQUIRE(frame.width == 28);
    REQUIRE(frame.height == 22);
    REQUIRE(frame.pixels.size() == static_cast<std::size_t>(frame.width) * frame.height);
    std::vector<std::int32_t> expected;
    for (int row = 0; row < frame.height; ++row) {
        for (int col = 0; col < frame.width; ++col) {
            expected.push_back(test_dng_pixel(static_cast<std::size_t>(row + 2) * dng.width + col + 4));
        }
    }
    CHECK(frame.pixels == expected);
}

TEST_CASE("GPhoto LibRawDecoder - the Bayer phase is the red cell, and 0, 0 when no cell is red",
          "[gphoto][camera][unit]") {
    struct PhaseCase {
        std::uint8_t cfa[4];
        int x, y;
    };
    const PhaseCase cases[] = {
        {{1, 2, 0, 1}, 0, 1},  // GBRG
        {{2, 1, 1, 0}, 1, 1},  // BGGR
        {{1, 1, 1, 1}, 0, 0},  // no red cell
    };
    for (const auto& c : cases) {
        CAPTURE(c.x, c.y, int{c.cfa[0]}, int{c.cfa[1]}, int{c.cfa[2]}, int{c.cfa[3]});
        TestDng dng;
        std::copy(std::begin(c.cfa), std::end(c.cfa), std::begin(dng.cfa));
        const auto frame = decode_test_dng(dng);
        CHECK(frame.bayer_offset_x == c.x);
        CHECK(frame.bayer_offset_y == c.y);
    }
}
