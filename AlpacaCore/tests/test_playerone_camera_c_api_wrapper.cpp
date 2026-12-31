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

#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <utility>

#include "../src/catalog/builtin_descriptors.h"
#include "catch2_compat.h"
#include "fake_playerone_camera_c_api.h"

namespace {

namespace fake = alpacacore::test::fake_playerone_camera_c;
using alpacacore::AlpacaException;
using namespace alpacacore::vendor::playerone;
constexpr int kCameraId = 23;

fake::Control int_control(POAConfig id, long minimum, long maximum, long initial) {
    fake::Control result;
    result.attributes.isWritable = POA_TRUE;
    result.attributes.isReadable = POA_TRUE;
    result.attributes.configID = id;
    result.attributes.valueType = VAL_INT;
    result.attributes.minValue.intValue = minimum;
    result.attributes.maxValue.intValue = maximum;
    result.attributes.defaultValue.intValue = initial;
    return result;
}

fake::Camera& add_camera() {
    fake::Camera camera;
    auto& properties = camera.properties;
    properties.cameraID = kCameraId;
    std::strcpy(properties.cameraModelName, "Uranus-C PRO");
    std::strcpy(properties.userCustomID, "Juno");
    std::strcpy(properties.sensorModelName, "IMX585");
    std::strcpy(properties.SN, "POA001");
    properties.maxWidth = 16;
    properties.maxHeight = 12;
    properties.bitDepth = 12;
    properties.pixelSize = 2.9;
    properties.isColorCamera = POA_TRUE;
    properties.isUSB3Speed = POA_TRUE;
    properties.isHasCooler = POA_TRUE;
    properties.isHasST4Port = POA_TRUE;
    properties.bayerPattern = POA_BAYER_RG;
    properties.bins[0] = 1;
    properties.bins[1] = 2;
    properties.imgFormats[0] = POA_RAW8;
    properties.imgFormats[1] = POA_RAW16;
    properties.imgFormats[2] = POA_RGB24;
    properties.imgFormats[3] = POA_MONO8;
    properties.imgFormats[4] = POA_END;
    camera.sensor_modes = 3;

    auto gain = int_control(POA_GAIN, 0, 250, 5);
    gain.attributes.isSupportAuto = POA_TRUE;

    fake::Control cooler;
    cooler.attributes.isWritable = POA_TRUE;
    cooler.attributes.isReadable = POA_TRUE;
    cooler.attributes.configID = POA_COOLER;
    cooler.attributes.valueType = VAL_BOOL;
    cooler.attributes.defaultValue.boolValue = POA_FALSE;

    fake::Control temperature;
    temperature.attributes.isReadable = POA_TRUE;
    temperature.attributes.configID = POA_TEMPERATURE;
    temperature.attributes.valueType = VAL_FLOAT;
    temperature.attributes.defaultValue.floatValue = -12.5;
    camera.controls = {gain, cooler, temperature};
    return fake::state().cameras.emplace_back(std::move(camera));
}

class OpenCamera {
public:
    explicit OpenCamera(PlayerOneSDKWrapper& wrapper) : wrapper_(wrapper) { wrapper_.open_camera(kCameraId); }
    OpenCamera(const OpenCamera&) = delete;
    OpenCamera& operator=(const OpenCamera&) = delete;
    ~OpenCamera() { close(); }

    void close() {
        if (std::exchange(open_, false)) wrapper_.close_camera(kCameraId);
    }

private:
    PlayerOneSDKWrapper& wrapper_;
    bool open_ = true;
};

}  // namespace

TEST_CASE("FakePlayerOneCameraCApi needs initialization and discards a stopped frame", "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    CHECK(POAInitCamera(kCameraId) == POA_ERROR_NOT_OPENED);
    CHECK(POAOpenCamera(-1) == POA_ERROR_INVALID_ID);
    CHECK(POAOpenCamera(kCameraId) == POA_OK);
    CHECK(POAStartExposure(kCameraId, POA_TRUE) == POA_ERROR_OPERATION_FAILED);
    fake::state().fail_next("POAInitCamera", POA_ERROR_OPERATION_FAILED);
    CHECK(POAInitCamera(kCameraId) == POA_ERROR_OPERATION_FAILED);
    CHECK_FALSE(camera.initialized);
    CHECK(POAInitCamera(kCameraId) == POA_OK);
    CHECK(POASetImageSize(kCameraId, 7, 5) == POA_ERROR_OUT_OF_LIMIT);
    CHECK(POASetImageSize(kCameraId, 4, 2) == POA_OK);
    CHECK(POAStartExposure(kCameraId, POA_TRUE) == POA_OK);
    camera.finish_exposure({1, 2, 3, 4, 5, 6, 7, 8});
    POABool ready = POA_FALSE;
    CHECK(POAImageReady(kCameraId, &ready) == POA_OK);
    CHECK(ready == POA_TRUE);
    CHECK(POAStopExposure(kCameraId) == POA_OK);
    CHECK(POAImageReady(kCameraId, &ready) == POA_OK);
    CHECK(ready == POA_FALSE);
    std::array<unsigned char, 8> pixels{};
    CHECK(POAGetImageData(kCameraId, pixels.data(), pixels.size(), 1) == POA_ERROR_OPERATION_FAILED);
    CHECK(POACloseCamera(kCameraId) == POA_OK);
}

TEST_CASE("Player One camera wrapper shares one physical open and initialization", "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    CHECK(wrapper.get_camera_state(kCameraId) == PlayerOneCameraState::Closed);
    wrapper.close_camera(kCameraId);
    CHECK(fake::state().count("POACloseCamera") == 0);
    fake::state().fail_next("POAOpenCamera", POA_ERROR_ACCESS_DENIED);
    CHECK_THROWS_AS(wrapper.open_camera(kCameraId), AlpacaException);
    CHECK_FALSE(camera.open);
    OpenCamera first(wrapper);
    fake::state().fail_next("POAInitCamera", POA_ERROR_OPERATION_FAILED);
    CHECK_THROWS_AS(wrapper.init_camera(kCameraId), AlpacaException);
    CHECK_FALSE(camera.initialized);
    wrapper.init_camera(kCameraId);
    OpenCamera second(wrapper);
    wrapper.init_camera(kCameraId);
    CHECK(fake::state().count("POAOpenCamera") == 2);
    CHECK(fake::state().count("POAInitCamera") == 2);
    first.close();
    CHECK(wrapper.get_camera_state(kCameraId) == PlayerOneCameraState::Opened);
    CHECK(fake::state().count("POACloseCamera") == 0);
    second.close();
    CHECK(wrapper.get_camera_state(kCameraId) == PlayerOneCameraState::Closed);
    CHECK(fake::state().count("POACloseCamera") == 1);
}

TEST_CASE("Player One camera wrapper translates identity and reports a failed enumeration slot",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    CHECK(wrapper.enumerate_cameras().empty());
    auto& camera = add_camera();
    const auto devices = wrapper.enumerate_cameras();
    REQUIRE(devices.size() == 1);
    const auto& info = devices.front();
    CHECK(info.index == 0);
    CHECK(info.camera_id == kCameraId);
    CHECK(info.name == "Uranus-C PRO [Juno]");
    CHECK(info.sensor_model == "IMX585");
    CHECK(info.serial_number == "POA001");
    CHECK(info.max_width == 16);
    CHECK(info.max_height == 12);
    CHECK(info.bit_depth == 12);
    CHECK(info.pixel_size_um == 2.9);
    CHECK(info.is_color);
    CHECK(info.is_usb3);
    CHECK(info.has_cooler);
    CHECK(info.has_st4_port);
    CHECK(info.bayer == PlayerOneBayerPattern::RG);
    CHECK(info.supported_bins == std::vector<int>{1, 2});
    CHECK(info.supported_formats == std::vector{PlayerOneImageFormat::Raw8, PlayerOneImageFormat::Raw16,
                                                PlayerOneImageFormat::Rgb24, PlayerOneImageFormat::Mono8});
    CHECK(wrapper.get_camera_properties_by_id(kCameraId).index == -1);
    CHECK_THROWS_AS(wrapper.get_camera_properties_by_id(-1), AlpacaException);
    fake::state().fail_next("POAGetCameraProperties", POA_ERROR_OPERATION_FAILED);
    CHECK_THROWS_AS(wrapper.enumerate_cameras(), AlpacaException);
    camera.properties.userCustomID[0] = '\0';
    CHECK(wrapper.get_camera_properties_by_id(kCameraId).name == "Uranus-C PRO");
    CHECK(wrapper.get_sdk_version() == "3.10.0");
    CHECK(wrapper.get_api_version() == 20200202);
    fake::state().sdk_version = nullptr;
    CHECK(wrapper.get_sdk_version() == "unknown");
}

TEST_CASE("Player One camera wrapper translates controls and downloads a complete frame", "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);

    const auto caps = wrapper.probe_config_caps(kCameraId);
    CHECK(caps.has_gain);
    CHECK(caps.gain_writable);
    CHECK(caps.gain_supports_auto);
    CHECK(caps.gain_default == 5);
    CHECK(caps.has_cooler);
    CHECK(caps.has_temperature);
    bool automatic = false;
    wrapper.set_config_int(kCameraId, POA_GAIN, 60, true);
    CHECK(wrapper.get_config_int(kCameraId, POA_GAIN, &automatic) == 60);
    CHECK(automatic);
    CHECK(wrapper.get_temperature_c(kCameraId) == -12.5);
    CHECK_FALSE(wrapper.get_cooler_on(kCameraId));
    wrapper.set_cooler_on(kCameraId, true);
    CHECK(wrapper.get_cooler_on(kCameraId));
    CHECK_THROWS_AS(wrapper.set_config_float(kCameraId, POA_TEMPERATURE, 8.0), AlpacaException);
    CHECK(wrapper.get_sensor_mode_count(kCameraId) == 3);
    fake::state().fail_next("POAGetSensorModeCount", POA_ERROR_OPERATION_FAILED);
    CHECK(wrapper.get_sensor_mode_count(kCameraId) == 0);

    wrapper.set_image_bin(kCameraId, 2);
    CHECK(wrapper.get_image_bin(kCameraId) == 2);
    wrapper.set_image_size(kCameraId, 4, 2);
    wrapper.set_image_start_pos(kCameraId, 2, 1);
    int x = 0;
    int y = 0;
    wrapper.get_image_start_pos(kCameraId, x, y);
    CHECK(x == 2);
    CHECK(y == 1);
    wrapper.get_image_size(kCameraId, x, y);
    CHECK(x == 4);
    CHECK(y == 2);
    CHECK_THROWS_AS(wrapper.set_image_format(kCameraId, PlayerOneImageFormat::Unknown), AlpacaException);
    wrapper.set_image_format(kCameraId, PlayerOneImageFormat::Raw16);
    CHECK(wrapper.get_image_format(kCameraId) == PlayerOneImageFormat::Raw16);
    wrapper.set_image_format(kCameraId, PlayerOneImageFormat::Raw8);

    std::array<std::uint8_t, 8> pixels{};
    wrapper.start_exposure(kCameraId, true);
    CHECK(camera.single_frame == POA_TRUE);
    CHECK(wrapper.get_camera_state(kCameraId) == PlayerOneCameraState::Exposing);
    CHECK_FALSE(wrapper.image_ready(kCameraId));
    CHECK_FALSE(wrapper.get_image_data(kCameraId, pixels.data(), pixels.size(), 1));
    camera.finish_exposure({1, 2, 3, 4, 5, 6, 7, 8});
    CHECK(wrapper.image_ready(kCameraId));
    CHECK(wrapper.get_image_data(kCameraId, pixels.data(), pixels.size(), 1));
    CHECK(pixels == std::array<std::uint8_t, 8>{1, 2, 3, 4, 5, 6, 7, 8});

    wrapper.start_exposure(kCameraId, false);
    CHECK(camera.single_frame == POA_FALSE);
    wrapper.stop_exposure(kCameraId);
    CHECK_FALSE(wrapper.image_ready(kCameraId));
    CHECK_THROWS_AS(wrapper.get_image_data(kCameraId, pixels.data(), pixels.size(), 1), AlpacaException);
}

TEST_CASE("Player One camera wrapper keeps full-width identity fields bounded", "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& properties = camera.properties;
    std::fill_n(properties.cameraModelName, sizeof(properties.cameraModelName), 'N');
    std::fill_n(properties.userCustomID, sizeof(properties.userCustomID), 'U');
    std::fill_n(properties.SN, sizeof(properties.SN), 'S');
    std::fill_n(properties.sensorModelName, sizeof(properties.sensorModelName), 'M');
    properties.localPath[0] = 'P';

    const auto info = PlayerOneSDKWrapper::instance().get_camera_properties_by_id(kCameraId);
    CHECK(info.name == std::string(sizeof(properties.cameraModelName), 'N') + " [" +
                           std::string(sizeof(properties.userCustomID), 'U') + "]");
    CHECK(info.serial_number == std::string(sizeof(properties.SN), 'S'));
    CHECK(info.sensor_model == std::string(sizeof(properties.sensorModelName), 'M'));
}

TEST_CASE("Player One camera wrapper exposes the thermal controls and all ST4 directions",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    camera.controls.push_back(int_control(POA_EXPOSURE, 50, 5'000'000, 1'000'000));
    camera.controls.push_back(int_control(POA_OFFSET, 0, 100, 10));
    camera.controls.push_back(int_control(POA_TARGET_TEMP, -40, 20, -5));
    auto cooler_power = int_control(POA_COOLER_POWER, 0, 100, 35);
    cooler_power.attributes.isWritable = POA_FALSE;
    camera.controls.push_back(cooler_power);
    camera.controls.push_back(int_control(POA_USB_BANDWIDTH_LIMIT, 30, 90, 75));
    camera.controls.push_back(int_control(POA_FAN_POWER, 0, 100, 30));
    camera.controls.push_back(int_control(POA_HEATER_POWER, 0, 100, 20));
    fake::Control egain;
    egain.attributes.isReadable = POA_TRUE;
    egain.attributes.configID = POA_EGAIN;
    egain.attributes.valueType = VAL_FLOAT;
    egain.attributes.defaultValue.floatValue = 0.75;
    camera.controls.push_back(egain);

    const std::array guide{
        std::pair{PlayerOneGuideDirection::North, POA_GUIDE_NORTH},
        std::pair{PlayerOneGuideDirection::South, POA_GUIDE_SOUTH},
        std::pair{PlayerOneGuideDirection::East, POA_GUIDE_EAST},
        std::pair{PlayerOneGuideDirection::West, POA_GUIDE_WEST},
    };
    for (const auto& mapping : guide) {
        fake::Control pulse;
        pulse.attributes.isWritable = POA_TRUE;
        pulse.attributes.isReadable = POA_TRUE;
        pulse.attributes.configID = mapping.second;
        pulse.attributes.valueType = VAL_BOOL;
        pulse.attributes.defaultValue.boolValue = POA_FALSE;
        camera.controls.push_back(pulse);
    }
    fake::Control flip;
    flip.attributes.configID = POA_FLIP_NONE;
    flip.attributes.valueType = VAL_BOOL;
    flip.attributes.defaultValue.boolValue = POA_FALSE;
    camera.controls.push_back(flip);

    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);
    fake::state().fail_next("POAGetConfigAttributes", POA_ERROR_OPERATION_FAILED);
    const auto caps = wrapper.probe_config_caps(kCameraId);
    CHECK_FALSE(caps.has_gain);
    CHECK(caps.has_exposure);
    CHECK(caps.exposure_min_us == 50);
    CHECK(caps.exposure_max_us == 5'000'000);
    CHECK(caps.exposure_default_us == 1'000'000);
    CHECK(caps.has_offset);
    CHECK(caps.offset_default == 10);
    CHECK(caps.has_target_temp);
    CHECK(caps.target_temp_min == -40);
    CHECK(caps.target_temp_max == 20);
    CHECK(caps.has_usb_bandwidth);
    CHECK(caps.usb_bandwidth_min == 30);
    CHECK(caps.usb_bandwidth_max == 90);
    CHECK(caps.has_fan_power);
    CHECK(caps.fan_power_default == 30);
    CHECK(caps.has_heater_power);
    CHECK(caps.heater_power_max == 100);
    CHECK(caps.heater_power_default == 20);
    CHECK(caps.has_guide_st4);

    CHECK(wrapper.get_target_temp_c(kCameraId) == -5);
    wrapper.set_target_temp_c(kCameraId, -20);
    CHECK(wrapper.get_target_temp_c(kCameraId) == -20);
    CHECK(wrapper.get_cooler_power_percent(kCameraId) == 35);
    CHECK(wrapper.get_egain(kCameraId) == 0.75);
    CHECK(wrapper.get_heater_power_percent(kCameraId) == 20);
    wrapper.set_heater_power_percent(kCameraId, 60);
    CHECK(wrapper.get_heater_power_percent(kCameraId) == 60);
    CHECK(wrapper.get_fan_power_percent(kCameraId) == 30);
    wrapper.set_fan_power_percent(kCameraId, 50);
    CHECK(wrapper.get_fan_power_percent(kCameraId) == 50);
    for (const auto& [direction, id] : guide) {
        wrapper.pulse_guide_on(kCameraId, direction);
        CHECK(wrapper.get_config_bool(kCameraId, id));
        wrapper.pulse_guide_off(kCameraId, direction);
        CHECK_FALSE(wrapper.get_config_bool(kCameraId, id));
    }
}

TEST_CASE("Player One camera wrapper translates every Bayer pattern and image format", "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    const std::array patterns{
        std::pair{POA_BAYER_RG, PlayerOneBayerPattern::RG},     std::pair{POA_BAYER_BG, PlayerOneBayerPattern::BG},
        std::pair{POA_BAYER_GR, PlayerOneBayerPattern::GR},     std::pair{POA_BAYER_GB, PlayerOneBayerPattern::GB},
        std::pair{POA_BAYER_MONO, PlayerOneBayerPattern::None},
    };
    for (const auto& [incoming, expected] : patterns) {
        camera.properties.bayerPattern = incoming;
        CHECK(wrapper.get_camera_properties_by_id(kCameraId).bayer == expected);
    }
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);
    const std::array formats{
        std::pair{PlayerOneImageFormat::Raw8, POA_RAW8},
        std::pair{PlayerOneImageFormat::Raw16, POA_RAW16},
        std::pair{PlayerOneImageFormat::Rgb24, POA_RGB24},
        std::pair{PlayerOneImageFormat::Mono8, POA_MONO8},
    };
    for (const auto& [format, expected] : formats) {
        wrapper.set_image_format(kCameraId, format);
        CHECK(camera.format == expected);
        CHECK(wrapper.get_image_format(kCameraId) == format);
    }
    camera.format = POA_END;
    CHECK(wrapper.get_image_format(kCameraId) == PlayerOneImageFormat::Unknown);
}

TEST_CASE("Player One camera wrapper translates SDK error categories and keeps their messages",
          "[playerone][camera-c-api]") {
    namespace Error = alpacacore::AlpacaError;
    fake::reset();
    add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    const std::array errors{
        std::pair{POA_ERROR_INVALID_INDEX, Error::InvalidValue},
        std::pair{POA_ERROR_INVALID_ID, Error::NotConnected},  // a per-device call: the camera is gone (#3639)
        std::pair{POA_ERROR_INVALID_CONFIG, Error::InvalidValue},
        std::pair{POA_ERROR_INVALID_ARGU, Error::InvalidValue},
        std::pair{POA_ERROR_OUT_OF_LIMIT, Error::InvalidValue},
        std::pair{POA_ERROR_POINTER, Error::InvalidValue},
        std::pair{POA_ERROR_NOT_OPENED, Error::NotConnected},
        std::pair{POA_ERROR_DEVICE_NOT_FOUND, Error::NotConnected},
        std::pair{POA_ERROR_ACCESS_DENIED, Error::NotConnected},
        std::pair{POA_ERROR_CONF_CANNOT_WRITE, Error::NotImplemented},
        std::pair{POA_ERROR_CONF_CANNOT_READ, Error::NotImplemented},
        std::pair{POA_ERROR_EXPOSING, Error::InvalidOperation},
        std::pair{POA_ERROR_TIMEOUT, Error::InvalidOperation},
        std::pair{POA_ERROR_SIZE_LESS, Error::InvalidOperation},
        std::pair{POA_ERROR_EXPOSURE_FAILED, Error::DriverException},
        std::pair{POA_ERROR_OPERATION_FAILED, Error::DriverException},
        std::pair{POA_ERROR_MEMORY_FAILED, Error::DriverException},
    };
    for (const auto& [incoming, expected] : errors) {
        CAPTURE(incoming);
        fake::state().fail_next("POAGetCameraPropertiesByID", incoming);
        try {
            static_cast<void>(wrapper.get_camera_properties_by_id(kCameraId));
            FAIL("The SDK refused the property read");
        } catch (const AlpacaException& error) {
            CHECK(error.error_code() == expected);
            CHECK(std::string(error.what()) ==
                  std::string("POAGetCameraPropertiesByID: ") + POAGetErrorString(incoming));
        }
    }
}

// attachedcameras?vendor=playerone (#2313): the lister reads POAGetCameraProperties, which needs no open, so it lists
// a camera another holder has open and exposing without a POAOpenCamera and without disturbing it. Index is the
// position the camera form's cameraIndex selects (the driver's cameras[cameraIndex]), so a slot the SDK cannot read
// stops the listing before another camera can take its place.
TEST_CASE("Player One camera wrapper - the camera lister reports name and SN and opens none",
          "[playerone][camera-c-api]") {
    fake::reset();
    add_camera();
    add_camera();
    auto& second = fake::state().cameras[1].properties;
    second.cameraID = kCameraId + 1;
    std::strcpy(second.cameraModelName, "Mars-M");
    second.userCustomID[0] = '\0';
    std::strcpy(second.SN, "POA002");
    auto& wrapper = PlayerOneSDKWrapper::instance();
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_playerone_camera_lister(catalog, wrapper);

    OpenCamera held(wrapper);  // a connected camera, exposing
    wrapper.init_camera(kCameraId);
    wrapper.start_exposure(kCameraId, true);
    REQUIRE(fake::state().cameras[0].exposing);
    const std::size_t opens = fake::state().count("POAOpenCamera");

    auto cameras = catalog.list_cameras("playerone");
    REQUIRE(cameras.has_value());
    REQUIRE(cameras->size() == 2);
    CHECK((*cameras)[0].index == 0);
    CHECK((*cameras)[0].name == "Uranus-C PRO [Juno]");
    CHECK((*cameras)[0].serial == "POA001");
    CHECK((*cameras)[1].index == 1);
    CHECK((*cameras)[1].name == "Mars-M");
    CHECK((*cameras)[1].serial == "POA002");
    CHECK(fake::state().count("POAOpenCamera") == opens);
    CHECK(fake::state().cameras[0].open);
    CHECK(fake::state().cameras[0].exposing);

    // Even a pinned entry cannot trust a serial that looked unique only because a read failed.
    std::strcpy(second.SN, "POA001");
    fake::state().fail_next("POAGetCameraProperties", POA_ERROR_OPERATION_FAILED);
    CHECK_THROWS_AS(wrapper.enumerate_cameras(), AlpacaException);
    std::strcpy(second.SN, "POA002");
    fake::state().fail_next("POAGetCameraProperties", POA_ERROR_OPERATION_FAILED);  // slot 0 unreadable
    try {
        (void)catalog.list_cameras("playerone");
        FAIL("An unreadable SDK slot must fail the listing");
    } catch (const AlpacaException& error) {
        CHECK(error.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(error.what()).find("slot 0") != std::string::npos);
    }
    cameras = catalog.list_cameras("playerone");
    REQUIRE(cameras.has_value());
    REQUIRE(cameras->size() == 2);
    CHECK((*cameras)[0].serial == "POA001");
    CHECK(fake::state().count("POAOpenCamera") == opens);
    wrapper.stop_exposure(kCameraId);
}

// ---- #2959: the mutants a Mull run left alive ----

// Falsified by: playerone_sdk_wrapper.cpp:123, :124, :127, :128 the colour / USB3 / ST4 / cooler flags assign true (a
// camera without them reports them); :129 `i < 8` becomes `<=` for the bins (a ninth bin read past bins[8]); :132 the
// same for the formats (a ninth format); :172 the camera count becomes 42 (no POAGetCameraCount, 42 property reads);
// :175 `i < count` becomes `<=` (a second property read).
TEST_CASE("Player One camera wrapper enumerates with one count read and keeps all eight bins and formats",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& properties = add_camera().properties;
    properties.isColorCamera = POA_FALSE;
    properties.isUSB3Speed = POA_FALSE;
    properties.isHasST4Port = POA_FALSE;
    properties.isHasCooler = POA_FALSE;
    const std::array formats{POA_RAW16, POA_RAW8, POA_RGB24, POA_MONO8, POA_RAW16, POA_RAW8, POA_RGB24, POA_MONO8};
    for (int i = 0; i < 8; ++i) {
        properties.bins[i] = i + 1;
        properties.imgFormats[i] = formats[static_cast<std::size_t>(i)];
    }
    properties.isSupportHardBin = POA_FALSE;  // the word after imgFormats[7], a Raw8 format if read as one

    const auto devices = PlayerOneSDKWrapper::instance().enumerate_cameras();
    CHECK(fake::state().count("POAGetCameraCount") == 1);
    CHECK(fake::state().count("POAGetCameraProperties") == 1);
    REQUIRE(devices.size() == 1);
    const auto& info = devices.front();
    CHECK_FALSE(info.is_color);
    CHECK_FALSE(info.is_usb3);
    CHECK_FALSE(info.has_st4_port);
    CHECK_FALSE(info.has_cooler);
    CHECK(info.supported_bins == std::vector<int>{1, 2, 3, 4, 5, 6, 7, 8});
    using Format = PlayerOneImageFormat;
    CHECK(info.supported_formats == std::vector{Format::Raw16, Format::Raw8, Format::Rgb24, Format::Mono8,
                                                Format::Raw16, Format::Raw8, Format::Rgb24, Format::Mono8});
}

// Falsified by: playerone_sdk_wrapper.cpp:207 `open_count <= 0` becomes `<` (the close after a failed open takes the
// count to -1 and the next open skips POAOpenCamera).
TEST_CASE("Player One camera wrapper opens a camera again after a failed open and a close",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    fake::state().fail_next("POAOpenCamera", POA_ERROR_ACCESS_DENIED);
    CHECK_THROWS_AS(wrapper.open_camera(kCameraId), AlpacaException);
    wrapper.close_camera(kCameraId);
    CHECK(fake::state().count("POACloseCamera") == 0);
    OpenCamera opened(wrapper);
    CHECK(camera.open);
    CHECK(fake::state().count("POAOpenCamera") == 2);
}

// Falsified by: playerone_sdk_wrapper.cpp:230 `i < count` becomes `<=` (one more attribute read than controls);
// :243 and :251 the gain and offset writable flags assign true (read-only controls read writable); :244, :245, :252,
// :253 the gain and offset limits assign 42; :247 the gain auto flag assigns true; :251 `== POA_TRUE` becomes `!=`
// (a writable offset reads read-only); :268 has_cooler_power assigns false.
TEST_CASE("Player One camera wrapper reports the gain and offset limits and flags as the camera sets them",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    auto& gain = camera.controls.front().attributes;
    REQUIRE(gain.configID == POA_GAIN);
    gain.isWritable = POA_FALSE;
    gain.isSupportAuto = POA_FALSE;
    camera.controls.push_back(int_control(POA_OFFSET, 0, 100, 10));
    camera.controls.back().attributes.isWritable = POA_FALSE;
    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);

    auto caps = wrapper.probe_config_caps(kCameraId);
    CHECK(fake::state().count("POAGetConfigAttributes") == camera.controls.size());
    CHECK(caps.has_gain);
    CHECK_FALSE(caps.gain_writable);
    CHECK(caps.gain_min == 0);
    CHECK(caps.gain_max == 250);
    CHECK_FALSE(caps.gain_supports_auto);
    CHECK(caps.has_offset);
    CHECK_FALSE(caps.offset_writable);
    CHECK(caps.offset_min == 0);
    CHECK(caps.offset_max == 100);
    CHECK_FALSE(caps.has_cooler_power);

    camera.controls.back().attributes.isWritable = POA_TRUE;
    camera.controls.push_back(int_control(POA_COOLER_POWER, 0, 100, 35));
    caps = wrapper.probe_config_caps(kCameraId);
    CHECK(caps.offset_writable);
    CHECK(caps.has_cooler_power);
}

// Falsified by: playerone_sdk_wrapper.cpp:271 has_egain assigns false; :280 and :287 the fan and heater writable flags
// assign true (read-only controls read writable); :280 and :287 `== POA_TRUE` becomes `!=` (writable controls read
// read-only); :281, :282, :288 the fan limits and the heater minimum assign 42.
TEST_CASE("Player One camera wrapper reports the fan and heater limits and flags as the camera sets them",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    camera.controls.push_back(int_control(POA_FAN_POWER, 10, 80, 30));
    camera.controls.back().attributes.isWritable = POA_FALSE;
    const auto fan = camera.controls.size() - 1;
    camera.controls.push_back(int_control(POA_HEATER_POWER, 5, 90, 20));
    camera.controls.back().attributes.isWritable = POA_FALSE;
    const auto heater = camera.controls.size() - 1;
    fake::Control egain;
    egain.attributes.isReadable = POA_TRUE;
    egain.attributes.configID = POA_EGAIN;
    egain.attributes.valueType = VAL_FLOAT;
    camera.controls.push_back(egain);
    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);

    auto caps = wrapper.probe_config_caps(kCameraId);
    CHECK(caps.has_egain);
    CHECK_FALSE(caps.fan_power_writable);
    CHECK(caps.fan_power_min == 10);
    CHECK(caps.fan_power_max == 80);
    CHECK_FALSE(caps.heater_power_writable);
    CHECK(caps.heater_power_min == 5);

    camera.controls[fan].attributes.isWritable = POA_TRUE;
    camera.controls[heater].attributes.isWritable = POA_TRUE;
    caps = wrapper.probe_config_caps(kCameraId);
    CHECK(caps.fan_power_writable);
    CHECK(caps.heater_power_writable);
}

// Falsified by: playerone_sdk_wrapper.cpp:311, :321, :331 the int, float and bool reads assign true to the auto flag
// (a manual control reads automatic); :321 and :331 `== POA_TRUE` becomes `!=` (the same); :347 the float write sends
// 42 (out of the 0..10 range, so the write fails).
TEST_CASE("Player One camera wrapper reads back the value and the manual flag a write set",
          "[playerone][camera-c-api]") {
    fake::reset();
    auto& camera = add_camera();
    fake::Control egain;
    egain.attributes.isWritable = POA_TRUE;
    egain.attributes.isReadable = POA_TRUE;
    egain.attributes.isSupportAuto = POA_TRUE;
    egain.attributes.configID = POA_EGAIN;
    egain.attributes.valueType = VAL_FLOAT;
    egain.attributes.minValue.floatValue = 0.0;
    egain.attributes.maxValue.floatValue = 10.0;
    camera.controls.push_back(egain);
    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);

    wrapper.set_config_int(kCameraId, POA_GAIN, 60, false);
    bool automatic = true;
    CHECK(wrapper.get_config_int(kCameraId, POA_GAIN, &automatic) == 60);
    CHECK_FALSE(automatic);

    wrapper.set_config_float(kCameraId, POA_EGAIN, 1.5, false);
    automatic = true;
    CHECK(wrapper.get_config_float(kCameraId, POA_EGAIN, &automatic) == 1.5);
    CHECK_FALSE(automatic);

    wrapper.set_config_bool(kCameraId, POA_COOLER, true, false);
    automatic = true;
    CHECK(wrapper.get_config_bool(kCameraId, POA_COOLER, &automatic));
    CHECK_FALSE(automatic);
}

// Falsified by: playerone_sdk_wrapper.cpp:380, :381, :392, :393 the width, height, start x and start y a failed
// readback leaves assign 1 instead of 0.
TEST_CASE("Player One camera wrapper leaves a zero frame size and start after a failed readback",
          "[playerone][camera-c-api]") {
    fake::reset();
    add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);

    fake::state().fail_next("POAGetImageSize", POA_ERROR_OPERATION_FAILED);
    int width = 99;
    int height = 99;
    CHECK_THROWS_AS(wrapper.get_image_size(kCameraId, width, height), AlpacaException);
    CHECK(width == 0);
    CHECK(height == 0);

    fake::state().fail_next("POAGetImageStartPos", POA_ERROR_OPERATION_FAILED);
    int start_x = 99;
    int start_y = 99;
    CHECK_THROWS_AS(wrapper.get_image_start_pos(kCameraId, start_x, start_y), AlpacaException);
    CHECK(start_x == 0);
    CHECK(start_y == 0);
}

// Issue #3639, the rig sequence (Uranus-C PRO, SDK 3.11.0): a pulled camera keeps answering its configs with POA_OK,
// the temperature with -300, until something re-enumerates; then its id is POA_ERROR_INVALID_ID, which a per-device
// call reports as NotConnected (the camera is gone) and POAOpenCamera as InvalidValue (an id it does not know).
// Falsified by: playerone_sdk_wrapper.cpp throw_on_error() mapping POA_ERROR_INVALID_ID through map_poa_error() for
// every call (the refused open and the read after the re-enumeration are both DriverException), or open_camera()
// calling throw_on_error() without AlpacaError::InvalidValue (the refused open is NotConnected);
// fake_playerone_camera_c_api.cpp POACloseCamera() leaving a forgotten camera open (the reset throws).
TEST_CASE("Player One camera C API - a pulled camera reads -300 until a re-enumeration and then its id is NotConnected",
          "[playerone][camera-c-api]") {
    namespace Error = alpacacore::AlpacaError;
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    fake::state().fail_next("POAOpenCamera", POA_ERROR_INVALID_ID);
    try {
        wrapper.open_camera(kCameraId);
        FAIL("The SDK refused the open");
    } catch (const AlpacaException& error) {
        CHECK(error.error_code() == Error::InvalidValue);
    }

    OpenCamera opened(wrapper);
    wrapper.init_camera(kCameraId);
    CHECK(wrapper.get_temperature_c(kCameraId) == -12.5);

    camera.listed = false;  // the cable is out
    CHECK(wrapper.get_temperature_c(kCameraId) == -300.0);
    CHECK_FALSE(wrapper.get_cooler_on(kCameraId));  // the last value, with success

    CHECK_THROWS_AS(wrapper.enumerate_cameras(), AlpacaException);  // anything that lists cameras re-enumerates
    try {
        static_cast<void>(wrapper.get_temperature_c(kCameraId));
        FAIL("The SDK no longer knows the id");
    } catch (const AlpacaException& error) {
        CHECK(error.error_code() == Error::NotConnected);
        CHECK(std::string(error.what()) ==
              std::string("POAGetConfig(float): ") + POAGetErrorString(POA_ERROR_INVALID_ID));
    }
    opened.close();  // the close of a forgotten id leaves nothing open
    CHECK_NOTHROW(fake::reset());
}

// Issue #3688: the replug check answers only for a camera this process holds open. Its snapshot of /sys at the open
// still matches /sys here, since nothing replugs during the case, so it reads no replug.
// Falsified by: playerone_sdk_wrapper.cpp camera_replugged() answering true for a camera with no open (no usage entry,
// or an entry whose open count went back to 0).
TEST_CASE("Player One camera wrapper - no replug unless an open camera's USB device changed (#3688)",
          "[playerone][camera-c-api][issue3688]") {
    fake::reset();
    add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    CHECK_FALSE(wrapper.camera_replugged(kCameraId));  // never opened
    {
        OpenCamera open(wrapper);
        CHECK_FALSE(wrapper.camera_replugged(kCameraId));  // open, and /sys is as it was at the open
    }
    CHECK_FALSE(wrapper.camera_replugged(kCameraId));  // closed again
}

// Issue #3922: a camera's Connect must not share the open the thermal switch holds from before a pull and a replug.
// Falsified by: playerone_sdk_wrapper.cpp close_stale_open() returning without the close for a reading below absolute
// zero or for a code that means the camera is gone, or closing an open that answers.
TEST_CASE(
    "Player One camera wrapper - an open from before a replug is closed and opened again, a live one kept (#3922)",
    "[playerone][camera-c-api][issue3922]") {
    fake::reset();
    auto& camera = add_camera();
    auto& wrapper = PlayerOneSDKWrapper::instance();
    wrapper.close_stale_open(kCameraId);  // nobody holds it: nothing to ask or close
    CHECK(fake::state().count("POAGetConfig") == 0);

    OpenCamera thermal_switch(wrapper);
    wrapper.init_camera(kCameraId);
    wrapper.close_stale_open(kCameraId);  // it answers
    CHECK(fake::state().count("POACloseCamera") == 0);
    // An answer that is no removal evidence keeps it too.
    fake::state().fail_next("POAGetConfig", POA_ERROR_OPERATION_FAILED);
    wrapper.close_stale_open(kCameraId);
    CHECK(fake::state().count("POACloseCamera") == 0);

    std::size_t closes = 0;
    for (const bool answers_minus_300 : {true, false}) {
        INFO("answers -300: " << answers_minus_300);
        if (answers_minus_300) {
            camera.stale_open = true;
        } else {
            fake::state().fail_next("POAGetConfig", POA_ERROR_NOT_OPENED);
        }
        wrapper.close_stale_open(kCameraId);
        CHECK(fake::state().count("POACloseCamera") == ++closes);
        CHECK_FALSE(wrapper.camera_replugged(kCameraId));
        // Refused: the switch's count stays, and the next open tries again.
        fake::state().fail_next("POAOpenCamera", POA_ERROR_OPERATION_FAILED);
        CHECK_THROWS_AS(wrapper.open_camera(kCameraId), AlpacaException);
        OpenCamera connect(wrapper);
        CHECK(camera.open);
        CHECK_FALSE(camera.initialized);
        wrapper.init_camera(kCameraId);
        CHECK(camera.initialized);  // the new open is initialised again
        CHECK(wrapper.get_temperature_c(kCameraId) == -12.5);
        connect.close();
        CHECK(camera.open);  // the switch still holds it
    }

    camera.stale_open = true;
    wrapper.close_stale_open(kCameraId);
    CHECK_FALSE(camera.open);
    thermal_switch.close();  // the last holder of an open that is already closed
    CHECK(fake::state().count("POACloseCamera") == closes + 1);
    CHECK_NOTHROW(fake::reset());
}

// Issue #3897: camera_left_usb() has no failed call behind it, so it answers true only when every Player One device
// recorded at the open has gone or been renumbered.
// Falsified by: playerone_sdk_wrapper.cpp camera_left_usb() asking changed() instead of all_changed(), or answering for
// a camera with no open.
TEST_CASE("Player One camera wrapper - a camera left USB only when every recorded device did (#3897)",
          "[playerone][camera-c-api][issue3897]") {
    namespace fs = std::filesystem;
    std::string pattern = (fs::temp_directory_path() / "alpacacore-poa-usb-XXXXXX").string();
    REQUIRE(mkdtemp(pattern.data()) != nullptr);
    const fs::path root = pattern;
    auto& wrapper = PlayerOneSDKWrapper::instance();
    wrapper.set_sysfs_root_for_testing(root);
    // The sysfs root is process-wide: put it back on every exit, a failed REQUIRE included.
    struct RestoreSysfs {
        fs::path root;
        ~RestoreSysfs() {
            PlayerOneSDKWrapper::instance().set_sysfs_root_for_testing("/sys");
            std::error_code ec;
            fs::remove_all(root, ec);
        }
    } restore{root};
    const auto plug = [&](const char* port, const char* devnum) {
        const fs::path device = root / "bus" / "usb" / "devices" / port;
        fs::create_directories(device);
        std::ofstream(device / "idVendor") << "a0a0\n";
        std::ofstream(device / "devnum") << devnum << '\n';
    };
    const auto unplug = [&](const char* port) { fs::remove_all(root / "bus" / "usb" / "devices" / port); };
    fake::reset();
    add_camera();

    plug("8-1", "4");
    CHECK_FALSE(wrapper.camera_left_usb(kCameraId));  // never opened
    {
        OpenCamera open(wrapper);
        CHECK_FALSE(wrapper.camera_left_usb(kCameraId));
        unplug("8-1");
        CHECK(wrapper.camera_left_usb(kCameraId));
        plug("8-1", "5");  // back, renumbered: the open is still the old plug's
        CHECK(wrapper.camera_left_usb(kCameraId));
    }
    CHECK_FALSE(wrapper.camera_left_usb(kCameraId));  // closed again

    plug("1-2", "7");  // a Phoenix wheel or a guide camera beside it
    {
        OpenCamera open(wrapper);  // a fresh open records the new plug
        CHECK_FALSE(wrapper.camera_left_usb(kCameraId));
        plug("1-2", "8");
        CHECK(wrapper.camera_replugged(kCameraId));
        CHECK_FALSE(wrapper.camera_left_usb(kCameraId));
        unplug("8-1");
        CHECK(wrapper.camera_left_usb(kCameraId));
    }
}
