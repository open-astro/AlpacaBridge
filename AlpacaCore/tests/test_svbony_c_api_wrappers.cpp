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

// The SVBONY SDK wrapper over the fake C API of fake_svbony_c_api.h (issue #2900). The driver cases replace the
// wrapper whole with FakeSVBSDK, so these are the only cases that run its own code: the SDK error-code mapping, the
// struct and enum conversion, the open count and the control-write retry. Built into alpacacore_svbony_c_api_tests,
// which links no vendor library.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/svbony/svbony_sdk_wrapper.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_svbony_c_api.h"

namespace {

using alpacacore::test::error_code_of;
using alpacacore::vendor::svbony::SVBBayerPattern;
using alpacacore::vendor::svbony::SVBCameraInfo;
using alpacacore::vendor::svbony::SVBControlType;
using alpacacore::vendor::svbony::SVBGuideDirection;
using alpacacore::vendor::svbony::SVBImageType;
using alpacacore::vendor::svbony::SVBSDKWrapper;
using alpacacore::vendor::svbony::SVBVideoDataResult;
using Catch::Approx;
namespace AlpacaError = alpacacore::AlpacaError;
namespace fs = alpacacore::test::fake_svbony_c;

SVBSDKWrapper& sdk() { return SVBSDKWrapper::instance(); }

// One holder's open of a camera, closed on every exit (the wrapper is a singleton: a leaked open outlives the case).
struct Open {
    int id;
    explicit Open(int camera) : id(camera) { sdk().open_camera(camera); }
    ~Open() {
        try {
            sdk().close_camera(id);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a case that tests the close catches it
        }
    }
    Open(const Open&) = delete;
    Open& operator=(const Open&) = delete;
};

// A colour camera with pulse guide and a cooler, bins 1 and 2, RAW8 and RAW16. Call reserve() on the cameras first
// when a case adds more than one: the vector moves.
fs::SvbCamera& add_camera(int id, const std::string& name, const std::string& sn) {
    auto& camera = fs::svb().cameras.emplace_back();
    camera.info.CameraID = id;
    fs::put_text(camera.info.FriendlyName, name);
    fs::put_text(camera.info.CameraSN, sn);
    fs::put_text(camera.info.PortType, "USB3.0");
    camera.property.MaxWidth = 64;
    camera.property.MaxHeight = 32;
    camera.property.IsColorCam = SVB_TRUE;
    camera.property.BayerPattern = SVB_BAYER_GB;
    camera.property.SupportedBins[0] = 1;
    camera.property.SupportedBins[1] = 2;
    camera.property.SupportedVideoFormat[0] = SVB_IMG_RAW8;
    camera.property.SupportedVideoFormat[1] = SVB_IMG_RAW16;
    camera.property.SupportedVideoFormat[2] = SVB_IMG_END;
    camera.property.MaxBitDepth = 12;
    camera.property_ex.bSupportPulseGuide = SVB_TRUE;
    camera.property_ex.bSupportControlTemp = SVB_TRUE;
    for (unsigned char i = 0; i < 8; ++i) camera.serial.id[i] = static_cast<unsigned char>(0x10 + i);
    return camera;
}

SVB_CONTROL_CAPS make_caps(int type, const std::string& name, long min_value, long max_value, long default_value) {
    SVB_CONTROL_CAPS caps{};
    fs::put_text(caps.Name, name);
    fs::put_text(caps.Description, name + " control");
    caps.MinValue = min_value;
    caps.MaxValue = max_value;
    caps.DefaultValue = default_value;
    caps.IsAutoSupported = SVB_TRUE;
    caps.IsWritable = SVB_TRUE;
    fs::put_raw(caps.ControlType, type);
    return caps;
}

}  // namespace

TEST_CASE("FakeSvbonyCApi - a per-device call needs an open listed camera, and a scripted code wins",
          "[svbony][fake-svbony-c]") {
    fs::reset();
    add_camera(4, "SVBONY SV605CC", "SN4");
    int count = 0;
    CHECK(SVBGetNumOfControls(99, &count) == SVB_ERROR_INVALID_ID);
    CHECK(SVBGetNumOfControls(4, &count) == SVB_ERROR_CAMERA_CLOSED);
    REQUIRE(SVBOpenCamera(4) == SVB_SUCCESS);
    CHECK(SVBGetNumOfControls(4, &count) == SVB_SUCCESS);
    fs::svb().script("SVBGetNumOfControls", {fs::kPass, SVB_ERROR_TIMEOUT});
    CHECK(SVBGetNumOfControls(4, &count) == SVB_SUCCESS);
    CHECK(SVBGetNumOfControls(4, &count) == SVB_ERROR_TIMEOUT);
    fs::svb().cameras[0].listed = false;
    CHECK(SVBGetNumOfConnectedCameras() == 0);
    CHECK(SVBGetNumOfControls(4, &count) == SVB_ERROR_GENERAL_ERROR);
    SVB_CAMERA_PROPERTY property{};
    CHECK(SVBGetCameraProperty(4, &property) == SVB_ERROR_CAMERA_REMOVED);
    CHECK(SVBOpenCamera(4) == SVB_ERROR_CAMERA_REMOVED);
    CHECK(SVBCloseCamera(4) == SVB_SUCCESS);
    CHECK(fs::svb().calls_of(4).size() == 9);
}

TEST_CASE("FakeSvbonyCApi - reset refuses a camera a case left open", "[svbony][fake-svbony-c]") {
    fs::reset();
    add_camera(4, "SVBONY SV605CC", "SN4");
    REQUIRE(SVBOpenCamera(4) == SVB_SUCCESS);
    CHECK_THROWS_AS(fs::reset(), std::logic_error);
    REQUIRE(SVBCloseCamera(4) == SVB_SUCCESS);
    CHECK_NOTHROW(fs::reset());
}

TEST_CASE("SVBONY C API - every SVB error code reaches the client with its name and Alpaca code",
          "[svbony][svbony-c-api]") {
    fs::reset();
    add_camera(2, "SVBONY SV405CC", "SN2");
    const std::vector<std::pair<int, std::pair<const char*, int>>> codes = {
        {SVB_ERROR_INVALID_INDEX, {"SVB_ERROR_INVALID_INDEX", AlpacaError::InvalidValue}},
        {SVB_ERROR_INVALID_ID, {"SVB_ERROR_INVALID_ID", AlpacaError::InvalidValue}},
        {SVB_ERROR_INVALID_CONTROL_TYPE, {"SVB_ERROR_INVALID_CONTROL_TYPE", AlpacaError::InvalidValue}},
        {SVB_ERROR_CAMERA_CLOSED, {"SVB_ERROR_CAMERA_CLOSED", AlpacaError::NotConnected}},
        {SVB_ERROR_CAMERA_REMOVED, {"SVB_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected}},
        {SVB_ERROR_INVALID_PATH, {"SVB_ERROR_INVALID_PATH", AlpacaError::DriverException}},
        {SVB_ERROR_INVALID_FILEFORMAT, {"SVB_ERROR_INVALID_FILEFORMAT", AlpacaError::DriverException}},
        {SVB_ERROR_INVALID_SIZE, {"SVB_ERROR_INVALID_SIZE", AlpacaError::InvalidValue}},
        {SVB_ERROR_INVALID_IMGTYPE, {"SVB_ERROR_INVALID_IMGTYPE", AlpacaError::InvalidValue}},
        {SVB_ERROR_OUTOF_BOUNDARY, {"SVB_ERROR_OUTOF_BOUNDARY", AlpacaError::InvalidValue}},
        {SVB_ERROR_TIMEOUT, {"SVB_ERROR_TIMEOUT", AlpacaError::DriverException}},
        {SVB_ERROR_INVALID_SEQUENCE, {"SVB_ERROR_INVALID_SEQUENCE", AlpacaError::DriverException}},
        {SVB_ERROR_BUFFER_TOO_SMALL, {"SVB_ERROR_BUFFER_TOO_SMALL", AlpacaError::DriverException}},
        {SVB_ERROR_VIDEO_MODE_ACTIVE, {"SVB_ERROR_VIDEO_MODE_ACTIVE", AlpacaError::InvalidOperation}},
        {SVB_ERROR_EXPOSURE_IN_PROGRESS, {"SVB_ERROR_EXPOSURE_IN_PROGRESS", AlpacaError::InvalidOperation}},
        {SVB_ERROR_GENERAL_ERROR, {"SVB_ERROR_GENERAL_ERROR", AlpacaError::DriverException}},
        {SVB_ERROR_INVALID_MODE, {"SVB_ERROR_INVALID_MODE", AlpacaError::InvalidValue}},
        {SVB_ERROR_INVALID_DIRECTION, {"SVB_ERROR_INVALID_DIRECTION", AlpacaError::InvalidValue}},
        {SVB_ERROR_UNKNOW_SENSOR_TYPE, {"SVB_ERROR_UNKNOW_SENSOR_TYPE", AlpacaError::DriverException}},
        {SVB_ERROR_END, {"SVB_ERROR_UNKNOWN", AlpacaError::DriverException}},
    };
    Open open(2);
    for (const auto& [code, expected] : codes) {
        INFO("SDK code " << code << " (" << expected.first << ")");
        fs::svb().script("SVBRestoreDefaultParam", {code});
        std::string message;
        CHECK(error_code_of([] { sdk().restore_default_param(2); }, &message) == expected.second);
        CHECK(message == std::string("SVBRestoreDefaultParam: ") + expected.first);
    }
}

TEST_CASE("SVBONY C API - enumeration converts every field of each readable slot", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& cameras = fs::svb().cameras;
    cameras.reserve(4);
    auto& full = add_camera(5, "SVBONY SV405CC", "SN-FULL");
    full.property.BayerPattern = SVB_BAYER_RG;
    full.pixel_size = 2.9F;
    for (int i = 0; i < 16; ++i) full.property.SupportedBins[i] = i + 1;  // no 0 end marker: all 16 are read
    const SVB_IMG_TYPE formats[8] = {SVB_IMG_RAW8, SVB_IMG_RAW10, SVB_IMG_RAW16, SVB_IMG_Y8,
                                     SVB_IMG_Y16,  SVB_IMG_RGB24, SVB_IMG_RGB32, SVB_IMG_Y10};
    for (int i = 0; i < 8; ++i) full.property.SupportedVideoFormat[i] = formats[i];  // no SVB_IMG_END
    auto& mono = add_camera(7, "SVBONY SV305M", "SN-MONO");
    mono.property.IsColorCam = SVB_FALSE;
    mono.property.BayerPattern = SVB_BAYER_BG;
    mono.property.SupportedBins[1] = 0;
    mono.property.SupportedVideoFormat[0] = SVB_IMG_RAW16;
    mono.property.SupportedVideoFormat[1] = SVB_IMG_END;
    add_camera(9, "SVBONY SV705C", "SN-NOPROP");
    SECTION("an unreadable slot must not shift later cameras into its index") {
        fs::svb().script("SVBGetCameraInfo", {SVB_ERROR_INVALID_INDEX});
        CHECK(error_code_of([] { (void)sdk().enumerate_cameras(); }) == AlpacaError::NotConnected);
        CHECK(fs::svb().count("SVBGetCameraInfo") == 1);
        return;
    }
    // An unreadable property still leaves the identity intact.

    fs::svb().script("SVBGetCameraProperty", {fs::kPass, fs::kPass, SVB_ERROR_GENERAL_ERROR});

    std::vector<SVBCameraInfo> found;
    {
        Open open(5);  // PropertyEx and the pixel size need an open camera; the others are closed
        found = sdk().enumerate_cameras();
    }
    REQUIRE(found.size() == 3);

    CHECK(found[0].camera_id == 5);
    CHECK(found[0].name == "SVBONY SV405CC");
    CHECK(found[0].serial_number == "SN-FULL");
    CHECK(found[0].max_width == 64);
    CHECK(found[0].max_height == 32);
    CHECK(found[0].is_color);
    CHECK(found[0].bayer_pattern == SVBBayerPattern::RG);
    CHECK(found[0].supported_bins == std::vector<int>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16});
    CHECK(found[0].supported_formats == std::vector<SVBImageType>{SVBImageType::Raw8, SVBImageType::Unknown,
                                                                  SVBImageType::Raw16, SVBImageType::Y8,
                                                                  SVBImageType::Y16, SVBImageType::Rgb24,
                                                                  SVBImageType::Rgb32, SVBImageType::Unknown});
    CHECK(found[0].pixel_size_um == Approx(2.9));
    CHECK(found[0].supports_pulse_guide);
    CHECK(found[0].supports_cooler);
    CHECK(found[0].bit_depth == 12);

    CHECK(found[1].camera_id == 7);
    CHECK_FALSE(found[1].is_color);
    CHECK(found[1].bayer_pattern == SVBBayerPattern::BG);
    CHECK(found[1].supported_bins == std::vector<int>{1});
    CHECK(found[1].supported_formats == std::vector<SVBImageType>{SVBImageType::Raw16});
    CHECK(found[1].pixel_size_um == 0.0);        // closed: the pixel size read failed
    CHECK_FALSE(found[1].supports_pulse_guide);  // closed: PropertyEx failed and defaulted
    CHECK_FALSE(found[1].supports_cooler);

    CHECK(found[2].camera_id == 9);
    CHECK(found[2].name == "SVBONY SV705C");
    CHECK(found[2].max_width == 0);  // the property read failed: what SVBGetCameraInfo gave, and zeros
    CHECK(found[2].supported_bins.empty());
    CHECK(found[2].supported_formats == std::vector<SVBImageType>(8, SVBImageType::Raw8));  // zeroed: eight RAW8
    CHECK(fs::svb().count("SVBGetCameraProperty") == 3);

    SECTION("no camera connected") {
        fs::svb().script("SVBGetNumOfConnectedCameras", {0, -1});
        CHECK(sdk().enumerate_cameras().empty());
        CHECK(sdk().enumerate_cameras().empty());
        CHECK(fs::svb().count("SVBGetCameraInfo") == 3);  // only the three of the first enumeration
    }
}

TEST_CASE("SVBONY C API - a lookup by slot reads the camera, and fails on an unreadable slot or property",
          "[svbony][svbony-c-api]") {
    fs::reset();
    add_camera(3, "SVBONY SV605MC", "SN3").pixel_size = 3.2F;
    SVBCameraInfo info;
    {
        Open open(3);
        REQUIRE(sdk().get_camera_info_by_index(0, info));
    }
    CHECK(info.camera_id == 3);
    CHECK(info.name == "SVBONY SV605MC");
    CHECK(info.supports_pulse_guide);
    CHECK(info.pixel_size_um == Approx(3.2));

    REQUIRE(sdk().get_camera_info_by_index(0, info));  // closed: PropertyEx and the pixel size are tolerated
    CHECK(info.camera_id == 3);
    CHECK_FALSE(info.supports_pulse_guide);
    CHECK(info.pixel_size_um == 0.0);

    CHECK_FALSE(sdk().get_camera_info_by_index(1, info));
    fs::svb().script("SVBGetCameraProperty", {SVB_ERROR_INVALID_ID});
    CHECK_FALSE(sdk().get_camera_info_by_index(0, info));
}

TEST_CASE("SVBONY C API - one SDK open serves every holder, and the last close closes it", "[svbony][svbony-c-api]") {
    fs::reset();
    add_camera(6, "SVBONY SV405CC", "SN6");
    sdk().open_camera(6);
    sdk().open_camera(6);
    CHECK(fs::svb().count("SVBOpenCamera") == 1);
    sdk().close_camera(6);
    CHECK(fs::svb().count("SVBCloseCamera") == 0);
    CHECK(fs::svb().cameras[0].open);
    sdk().close_camera(6);
    CHECK(fs::svb().count("SVBCloseCamera") == 1);
    CHECK_FALSE(fs::svb().cameras[0].open);
    sdk().close_camera(6);  // nothing open: no SDK call
    sdk().close_camera(77);
    CHECK(fs::svb().count("SVBCloseCamera") == 1);

    fs::svb().script("SVBOpenCamera", {SVB_ERROR_CAMERA_REMOVED});
    std::string message;
    CHECK(error_code_of([] { sdk().open_camera(6); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "SVBOpenCamera: SVB_ERROR_CAMERA_REMOVED");
    sdk().open_camera(6);  // the failed open left no holder: this one opens the SDK again
    CHECK(fs::svb().count("SVBOpenCamera") == 3);

    fs::svb().script("SVBCloseCamera", {SVB_ERROR_INVALID_ID});
    CHECK(error_code_of([] { sdk().close_camera(6); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "SVBCloseCamera: SVB_ERROR_INVALID_ID");
    sdk().close_camera(6);  // the failed close still dropped the last holder
    CHECK(fs::svb().count("SVBCloseCamera") == 2);
    REQUIRE(SVBCloseCamera(6) == SVB_SUCCESS);  // the scripted close did not close the fake camera
}

TEST_CASE("SVBONY C API - control caps map every SDK control type, and values pass through", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(1, "SVBONY SV405CC", "SN1");
    for (int type = SVB_GAIN; type <= SVB_BAD_PIXEL_CORRECTION_THRESHOLD; ++type) {
        auto caps = make_caps(type, "control " + std::to_string(type), -10 - type, 1000 + type, type);
        caps.IsAutoSupported = type % 2 == 0 ? SVB_TRUE : SVB_FALSE;
        caps.IsWritable = type % 3 == 0 ? SVB_TRUE : SVB_FALSE;
        camera.controls.push_back(caps);
        camera.values[type] = 500 + type;
        camera.autos[type] = type % 2 == 1;
    }
    Open open(1);
    const auto caps = sdk().get_control_caps(1);
    // SVB_GAMMA_CONTRAST and the three white balance controls have no SVBControlType and are skipped.
    const std::vector<std::pair<int, SVBControlType>> mapped = {
        {SVB_GAIN, SVBControlType::Gain},
        {SVB_EXPOSURE, SVBControlType::Exposure},
        {SVB_GAMMA, SVBControlType::Gamma},
        {SVB_FLIP, SVBControlType::Flip},
        {SVB_FRAME_SPEED_MODE, SVBControlType::FrameSpeedMode},
        {SVB_CONTRAST, SVBControlType::Contrast},
        {SVB_SHARPNESS, SVBControlType::Sharpness},
        {SVB_SATURATION, SVBControlType::Saturation},
        {SVB_AUTO_TARGET_BRIGHTNESS, SVBControlType::AutoTargetBrightness},
        {SVB_BLACK_LEVEL, SVBControlType::Offset},
        {SVB_COOLER_ENABLE, SVBControlType::CoolerEnable},
        {SVB_TARGET_TEMPERATURE, SVBControlType::TargetTemperature},
        {SVB_CURRENT_TEMPERATURE, SVBControlType::CurrentTemperature},
        {SVB_COOLER_POWER, SVBControlType::CoolerPower},
        {SVB_BAD_PIXEL_CORRECTION_ENABLE, SVBControlType::BadPixelCorrectionEnable},
        {SVB_BAD_PIXEL_CORRECTION_THRESHOLD, SVBControlType::BadPixelCorrectionThreshold},
    };
    REQUIRE(caps.size() == mapped.size());
    for (std::size_t i = 0; i < mapped.size(); ++i) {
        const int type = mapped[i].first;
        INFO("SDK control type " << type);
        CHECK(caps[i].type == mapped[i].second);
        CHECK(caps[i].name == "control " + std::to_string(type));
        CHECK(caps[i].description == "control " + std::to_string(type) + " control");
        CHECK(caps[i].min_value == -10 - type);
        CHECK(caps[i].max_value == 1000 + type);
        CHECK(caps[i].default_value == type);
        CHECK(caps[i].is_auto_supported == (type % 2 == 0));
        CHECK(caps[i].is_writable == (type % 3 == 0));

        long value = 0;
        bool is_auto = false;
        REQUIRE(sdk().get_control_value(1, mapped[i].second, value, is_auto));
        CHECK(value == 500 + type);
        CHECK(is_auto == (type % 2 == 1));
    }
    long value = 0;
    bool is_auto = true;
    REQUIRE(sdk().get_control_value(1, SVBControlType::BlackLevel, value, is_auto));  // the same SDK control as Offset
    CHECK(value == 500 + SVB_BLACK_LEVEL);
    REQUIRE(sdk().get_control_value(1, static_cast<SVBControlType>(99), value, is_auto));  // reaches the SDK as Gain
    CHECK(value == 500 + SVB_GAIN);

    fs::svb().script("SVBGetControlValue", {SVB_ERROR_INVALID_CONTROL_TYPE});
    value = -1;
    is_auto = true;
    CHECK_FALSE(sdk().get_control_value(1, SVBControlType::Gain, value, is_auto));
    CHECK(is_auto);  // untouched on a failed read

    SECTION("no controls") {
        camera.controls.clear();
        CHECK(sdk().get_control_caps(1).empty());
        CHECK(fs::svb().count("SVBGetControlCaps") == 20);  // only the first listing's
    }
    SECTION("a failed count or caps read raises its code") {
        fs::svb().script("SVBGetNumOfControls", {SVB_ERROR_CAMERA_CLOSED});
        CHECK(error_code_of([] { sdk().get_control_caps(1); }) == AlpacaError::NotConnected);
        fs::svb().script("SVBGetControlCaps", {fs::kPass, SVB_ERROR_INVALID_CONTROL_TYPE});
        std::string message;
        CHECK(error_code_of([] { sdk().get_control_caps(1); }, &message) == AlpacaError::InvalidValue);
        CHECK(message == "SVBGetControlCaps: SVB_ERROR_INVALID_CONTROL_TYPE");
    }
}

// Issue #3910: a camera that is gone is NotConnected from the reads that answer "no value" to any other failure.
TEST_CASE("SVBONY C API - a control or serial read on a closed or removed camera is NotConnected",
          "[svbony][svbony-c-api][issue3910]") {
    fs::reset();
    add_camera(1, "SVBONY SV905C2", "SN1");
    Open open(1);
    const auto gone = GENERATE(SVB_ERROR_CAMERA_CLOSED, SVB_ERROR_CAMERA_REMOVED);
    long value = -1;
    bool is_auto = true;
    std::string message;
    fs::svb().script("SVBGetControlValue", {gone});
    CHECK(error_code_of([&] { (void)sdk().get_control_value(1, SVBControlType::Gain, value, is_auto); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message.rfind("SVBGetControlValue: ", 0) == 0);
    CHECK(value == -1);

    fs::svb().script("SVBGetSerialNumber", {gone, SVB_ERROR_GENERAL_ERROR});
    CHECK(error_code_of([] { (void)sdk().get_serial_number(1); }) == AlpacaError::NotConnected);
    CHECK(sdk().get_serial_number(1).empty());  // any other failure is still "no serial"
}

TEST_CASE("SVBONY C API - a control write retries a generic error twice more, then raises it",
          "[svbony][svbony-c-api]") {
    // The wrapper backs off 50 ms of real time per generic error (svbony instructions); this case takes 200 ms.
    fs::reset();
    auto& camera = add_camera(1, "SVBONY SV905C2", "SN1");
    camera.controls.push_back(make_caps(SVB_GAIN, "Gain", 0, 300, 10));
    camera.controls.push_back(make_caps(SVB_EXPOSURE, "Exposure", 1, 1000000, 1000));
    Open open(1);

    sdk().set_control_value(1, SVBControlType::Gain, 120, true);
    CHECK(camera.values[SVB_GAIN] == 120);
    CHECK(camera.autos[SVB_GAIN]);
    sdk().set_control_value(1, SVBControlType::Exposure, 5000, false);
    CHECK(camera.values[SVB_EXPOSURE] == 5000);
    CHECK_FALSE(camera.autos[SVB_EXPOSURE]);
    CHECK(fs::svb().count("SVBSetControlValue") == 2);

    fs::svb().script("SVBSetControlValue", {SVB_ERROR_GENERAL_ERROR});
    sdk().set_control_value(1, SVBControlType::Gain, 150, false);  // the retry lands
    CHECK(camera.values[SVB_GAIN] == 150);
    CHECK(fs::svb().count("SVBSetControlValue") == 4);

    std::string message;
    CHECK(error_code_of([] { sdk().set_control_value(1, SVBControlType::Gain, 301, false); }, &message) ==
          AlpacaError::DriverException);  // out of range: every attempt answers the generic error
    CHECK(message == "SVBSetControlValue: SVB_ERROR_GENERAL_ERROR");
    CHECK(fs::svb().count("SVBSetControlValue") == 7);

    CHECK(error_code_of([] { sdk().set_control_value(1, SVBControlType::Gamma, 1, false); }) ==
          AlpacaError::InvalidValue);  // no such control: any other code is not retried
    CHECK(fs::svb().count("SVBSetControlValue") == 8);
}

TEST_CASE("SVBONY C API - ROI, image type, capture and video data pass every value through", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(3, "SVBONY SV405CC", "SN3");
    const SVB_IMG_TYPE formats[7] = {SVB_IMG_RAW8,  SVB_IMG_RAW16, SVB_IMG_Y8, SVB_IMG_Y16,
                                     SVB_IMG_RGB24, SVB_IMG_RGB32, SVB_IMG_END};
    for (int i = 0; i < 7; ++i) camera.property.SupportedVideoFormat[i] = formats[i];
    Open open(3);
    auto& wrapper = sdk();

    wrapper.set_roi_format(3, 8, 4, 24, 12, 2);
    const auto roi = wrapper.get_roi_format(3);
    CHECK(roi.start_x == 8);
    CHECK(roi.start_y == 4);
    CHECK(roi.width == 24);
    CHECK(roi.height == 12);
    CHECK(roi.bin == 2);
    std::string message;
    CHECK(error_code_of([&] { wrapper.set_roi_format(3, 0, 0, 30, 12, 1); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "SVBSetROIFormat: SVB_ERROR_INVALID_SIZE");
    fs::svb().script("SVBGetROIFormat", {SVB_ERROR_CAMERA_REMOVED});
    CHECK(error_code_of([&] { wrapper.get_roi_format(3); }) == AlpacaError::NotConnected);

    const std::vector<std::pair<SVBImageType, int>> types = {
        {SVBImageType::Raw8, SVB_IMG_RAW8}, {SVBImageType::Raw16, SVB_IMG_RAW16}, {SVBImageType::Y8, SVB_IMG_Y8},
        {SVBImageType::Y16, SVB_IMG_Y16},   {SVBImageType::Rgb24, SVB_IMG_RGB24}, {SVBImageType::Rgb32, SVB_IMG_RGB32},
    };
    for (const auto& [type, sdk_type] : types) {
        INFO("SDK image type " << sdk_type);
        wrapper.set_output_image_type(3, type);
        CHECK(camera.image_type == sdk_type);
        CHECK(wrapper.get_output_image_type(3) == type);
    }
    CHECK(error_code_of([&] { wrapper.set_output_image_type(3, SVBImageType::Unknown); }, &message) ==
          AlpacaError::InvalidValue);  // reaches the SDK as SVB_IMG_END
    CHECK(message == "SVBSetOutputImageType: SVB_ERROR_INVALID_IMGTYPE");
    wrapper.set_output_image_type(3, static_cast<SVBImageType>(42));  // reaches the SDK as RAW8
    CHECK(camera.image_type == SVB_IMG_RAW8);
    for (const int unmapped : {SVB_IMG_RAW10, SVB_IMG_RAW12, SVB_IMG_RAW14, SVB_IMG_Y10, SVB_IMG_Y12, SVB_IMG_Y14}) {
        camera.image_type = unmapped;
        CHECK(wrapper.get_output_image_type(3) == SVBImageType::Unknown);
    }
    fs::svb().script("SVBGetOutputImageType", {SVB_ERROR_CAMERA_CLOSED});
    CHECK(error_code_of([&] { wrapper.get_output_image_type(3); }) == AlpacaError::NotConnected);

    wrapper.start_video_capture(3);
    CHECK(camera.capturing);
    camera.frames.push_back({1, 2, 3, 4});
    camera.frames.push_back({5, 6, 7, 8, 9});
    std::vector<std::uint8_t> buffer(4, 0);
    CHECK(wrapper.get_video_data(3, buffer.data(), 4, 500) == SVBVideoDataResult::Frame);
    CHECK(buffer == std::vector<std::uint8_t>{1, 2, 3, 4});
    CHECK(error_code_of([&] { wrapper.get_video_data(3, buffer.data(), 4, 250); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "SVBGetVideoData: SVB_ERROR_BUFFER_TOO_SMALL");
    camera.frames.clear();
    CHECK(wrapper.get_video_data(3, buffer.data(), 4, 100) == SVBVideoDataResult::Timeout);
    CHECK(camera.waits == std::vector<int>{500, 250, 100});
    wrapper.stop_video_capture(3);
    CHECK_FALSE(camera.capturing);
}

TEST_CASE("SVBONY C API - pulse guide sends every direction and its duration", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(2, "SVBONY SV305", "SN2");
    Open open(2);
    sdk().pulse_guide(2, SVBGuideDirection::North, 10);
    sdk().pulse_guide(2, SVBGuideDirection::South, 20);
    sdk().pulse_guide(2, SVBGuideDirection::East, 30);
    sdk().pulse_guide(2, SVBGuideDirection::West, 40);
    sdk().pulse_guide(2, static_cast<SVBGuideDirection>(9), 50);  // reaches the SDK as North
    CHECK(camera.guide_pulses == std::vector<std::pair<int, int>>{
                                     {SVB_GUIDE_NORTH, 10},
                                     {SVB_GUIDE_SOUTH, 20},
                                     {SVB_GUIDE_EAST, 30},
                                     {SVB_GUIDE_WEST, 40},
                                     {SVB_GUIDE_NORTH, 50},
                                 });
    camera.property_ex.bSupportPulseGuide = SVB_FALSE;
    std::string message;
    CHECK(error_code_of([] { sdk().pulse_guide(2, SVBGuideDirection::East, 10); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "SVBPulseGuide: SVB_ERROR_GENERAL_ERROR");
}

TEST_CASE("SVBONY C API - pixel size, serial number, SDK and firmware versions", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(4, "SVBONY SV405CC", "SN4");
    camera.pixel_size = 3.76F;
    camera.serial = {};
    camera.serial.id[0] = 0x0a;
    camera.serial.id[1] = 0xbc;
    camera.serial.id[2] = 0x01;
    camera.serial.id[4] = 0xff;  // after the zero: not read
    camera.firmware = "2.4.1";
    Open open(4);

    CHECK(sdk().get_sensor_pixel_size(4) == Approx(3.76F));
    fs::svb().script("SVBGetSensorPixelSize", {SVB_ERROR_UNKNOW_SENSOR_TYPE});
    CHECK(error_code_of([] { sdk().get_sensor_pixel_size(4); }) == AlpacaError::DriverException);

    CHECK(sdk().get_serial_number(4) == "0abc01");
    for (auto& byte : camera.serial.id) byte = 0xa5;  // no zero: all 64 bytes
    std::string all_bytes;
    for (int i = 0; i < 64; ++i) all_bytes += "a5";
    CHECK(sdk().get_serial_number(4) == all_bytes);
    camera.has_serial = false;
    CHECK(sdk().get_serial_number(4).empty());

    CHECK(sdk().get_sdk_version() == "1, 13, 0503");
    fs::svb().sdk_version = nullptr;
    CHECK(sdk().get_sdk_version() == "unknown");

    CHECK(sdk().get_firmware_version(4) == "2.4.1");
    fs::svb().script("SVBGetCameraFirmwareVersion", {SVB_ERROR_CAMERA_CLOSED});
    CHECK(sdk().get_firmware_version(4).empty());
}

TEST_CASE("SVBONY C API - camera mode, auto save and default restore reach the SDK", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(5, "SVBONY SV405CC", "SN5");
    camera.controls.push_back(make_caps(SVB_GAIN, "Gain", 0, 300, 10));
    camera.mode = SVB_MODE_TRIG_SOFT;
    Open open(5);
    sdk().set_camera_mode_normal(5);
    CHECK(camera.mode == SVB_MODE_NORMAL);
    sdk().set_auto_save_param(5, false);
    CHECK_FALSE(camera.auto_save);
    sdk().set_auto_save_param(5, true);
    CHECK(camera.auto_save);
    camera.values[SVB_GAIN] = 200;
    sdk().restore_default_param(5);
    CHECK(camera.values.empty());
    CHECK(fs::svb().calls_of(5) == std::vector<std::string>{"SVBOpenCamera", "SVBSetCameraMode", "SVBSetAutoSaveParam",
                                                            "SVBSetAutoSaveParam", "SVBRestoreDefaultParam"});
    camera.capturing = true;
    std::string message;
    CHECK(error_code_of([] { sdk().set_camera_mode_normal(5); }, &message) == AlpacaError::DriverException);
    CHECK(message == "SVBSetCameraMode: SVB_ERROR_INVALID_SEQUENCE");
}

TEST_CASE("SVBONY C API - unterminated SDK names and the firmware version are read to their array size",
          "[svbony][svbony-c-api]") {
    fs::reset();
    const std::string name(32, 'N');
    const std::string sn(32, 'S');
    auto& camera = add_camera(6, name, sn);
    fs::put_text(camera.info.PortType, std::string(32, 'P'));
    camera.controls.push_back(make_caps(SVB_GAIN, std::string(64, 'G'), 0, 300, 10));
    fs::put_text(camera.controls[0].Description, std::string(128, 'D'));
    camera.firmware = std::string(64, 'F');
    Open open(6);

    const auto found = sdk().enumerate_cameras();
    REQUIRE(found.size() == 1);
    CHECK(found[0].name == name);
    CHECK(found[0].serial_number == sn);
    fs::put_text(camera.info.FriendlyName, "bad\xff");
    CHECK(sdk().enumerate_cameras().front().name.empty());
    fs::put_text(camera.info.CameraSN, "bad\xff");
    CHECK(error_code_of([] { (void)sdk().enumerate_cameras(); }) == AlpacaError::NotConnected);
    const auto caps = sdk().get_control_caps(6);
    REQUIRE(caps.size() == 1);
    CHECK(caps[0].name == std::string(64, 'G'));
    CHECK(caps[0].description == std::string(128, 'D'));
    CHECK(sdk().get_firmware_version(6) == std::string(64, 'F'));
}

TEST_CASE("SVBONY C API - each named bayer pattern maps, and one the SDK header does not name reads as none",
          "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(8, "SVBONY SV405CC", "SN8");
    const std::vector<std::pair<int, SVBBayerPattern>> patterns = {
        {SVB_BAYER_RG, SVBBayerPattern::RG}, {SVB_BAYER_BG, SVBBayerPattern::BG}, {SVB_BAYER_GR, SVBBayerPattern::GR},
        {SVB_BAYER_GB, SVBBayerPattern::GB}, {9, SVBBayerPattern::None},  // a pattern a newer SDK may report
    };
    for (const auto& [raw, expected] : patterns) {
        INFO("SDK bayer pattern " << raw);
        fs::put_raw(camera.property.BayerPattern, raw);
        SVBCameraInfo info;
        REQUIRE(sdk().get_camera_info_by_index(0, info));
        CHECK(info.bayer_pattern == expected);
    }
}

// --- #2959: the mutants a Mull run on the SVBONY wrapper left alive ---------------------------------------------

// Falsified by: svbony_sdk_wrapper.cpp:269 `i < 16` becomes `i <= 16` (a 17th bin is read from the format list that
// follows SupportedBins in the SDK struct).
TEST_CASE("SVBONY C API - sixteen bins with no end marker stop at the array end", "[svbony][svbony-c-api]") {
    fs::reset();
    auto& camera = add_camera(4, "SVBONY SV405CC", "SN4");
    for (int i = 0; i < 16; ++i) camera.property.SupportedBins[i] = i + 1;
    camera.property.SupportedVideoFormat[0] = SVB_IMG_RAW16;  // not 0, the value an over-read would stop at
    camera.property.SupportedVideoFormat[1] = SVB_IMG_END;
    SVBCameraInfo info;
    REQUIRE(sdk().get_camera_info_by_index(0, info));
    CHECK(info.supported_bins == std::vector<int>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16});
}

// Falsified by: svbony_sdk_wrapper.cpp:390 `open_count <= 0` becomes `< 0` (a close after a failed open drives the
// count to -1, and the next open never reaches SVBOpenCamera).
TEST_CASE("SVBONY C API - a close after a failed open leaves the next open to reach the SDK",
          "[svbony][svbony-c-api]") {
    fs::reset();
    add_camera(61, "SVBONY SV405CC", "SN61");
    fs::svb().script("SVBOpenCamera", {SVB_ERROR_CAMERA_REMOVED});
    CHECK(error_code_of([] { sdk().open_camera(61); }) == AlpacaError::NotConnected);
    sdk().close_camera(61);  // nothing open: no SDK call
    CHECK(fs::svb().count("SVBCloseCamera") == 0);
    {
        Open open(61);
        CHECK(fs::svb().count("SVBOpenCamera") == 2);
        CHECK(fs::svb().cameras[0].open);
    }
    CHECK_FALSE(fs::svb().cameras[0].open);
}

// Falsified by: svbony_sdk_wrapper.cpp:492 the throw_on_error() call around SVBStartVideoCapture is removed, keeping
// the SDK call (also :497 the same for SVBStopVideoCapture and :577 for SVBSetAutoSaveParam): the SDK's error is
// dropped.
TEST_CASE("SVBONY C API - a failed capture start or stop or auto save raises the SDK error", "[svbony][svbony-c-api]") {
    fs::reset();
    add_camera(3, "SVBONY SV405CC", "SN3");
    Open open(3);
    std::string message;
    fs::svb().script("SVBStartVideoCapture", {SVB_ERROR_CAMERA_REMOVED});
    CHECK(error_code_of([] { sdk().start_video_capture(3); }, &message) == AlpacaError::NotConnected);
    CHECK(message == "SVBStartVideoCapture: SVB_ERROR_CAMERA_REMOVED");
    fs::svb().script("SVBStopVideoCapture", {SVB_ERROR_GENERAL_ERROR});
    CHECK(error_code_of([] { sdk().stop_video_capture(3); }, &message) == AlpacaError::DriverException);
    CHECK(message == "SVBStopVideoCapture: SVB_ERROR_GENERAL_ERROR");
    fs::svb().script("SVBSetAutoSaveParam", {SVB_ERROR_INVALID_ID});
    CHECK(error_code_of([] { sdk().set_auto_save_param(3, false); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "SVBSetAutoSaveParam: SVB_ERROR_INVALID_ID");
}
