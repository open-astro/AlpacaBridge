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

// The four ZWO SDK wrappers (camera, EAF, EFW, CAA) over the fake C API of fake_zwo_c_api.h (issue #2878). The driver
// cases replace each wrapper whole with its seam fake, so these are the only cases that run the wrappers' own code:
// the SDK error-code mapping, the struct conversion, the slot lookups and the open table's real open, close, serial
// read and enumeration check. Built into alpacacore_zwo_c_api_tests, which links no vendor library.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/zwo/zwo_caa_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_camera_driver.h>
#include <alpacacore/vendor/zwo/zwo_eaf_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_efw_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_sdk_wrapper.h>
#include <alpacacore/vendor/zwo/zwo_switch_driver.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_zwo_c_api.h"

namespace {

using alpacacore::test::error_code_of;
using alpacacore::vendor::zwo::SharedOpenTable;
using alpacacore::vendor::zwo::ZWOBayerPattern;
using alpacacore::vendor::zwo::ZWOCAASDKWrapper;
using alpacacore::vendor::zwo::ZWOControlType;
using alpacacore::vendor::zwo::ZWOEAFSDKWrapper;
using alpacacore::vendor::zwo::ZWOEFWSDKWrapper;
using alpacacore::vendor::zwo::ZWOExposureStatus;
using alpacacore::vendor::zwo::ZWOGuideDirection;
using alpacacore::vendor::zwo::ZWOImageType;
using alpacacore::vendor::zwo::ZWOSDKWrapper;
using alpacacore::vendor::zwo::ZwoUnreadableSlot;
namespace AlpacaError = alpacacore::AlpacaError;
namespace fz = alpacacore::test::fake_zwo_c;

ZWOSDKWrapper& camera_sdk() { return ZWOSDKWrapper::instance(); }
ZWOEAFSDKWrapper& eaf_sdk() { return ZWOEAFSDKWrapper::instance(); }
ZWOEFWSDKWrapper& efw_sdk() { return ZWOEFWSDKWrapper::instance(); }
ZWOCAASDKWrapper& caa_sdk() { return ZWOCAASDKWrapper::instance(); }

// One holder's open of a unit, closed on every exit (the wrappers are singletons: a leaked open outlives the case).
template <class Sdk, SharedOpenTable::Opened (Sdk::*Open)(int), void (Sdk::*Close)(int, std::uint64_t)>
struct Link {
    Sdk& sdk;
    int id;
    SharedOpenTable::Opened opened;

    Link(Sdk& s, int unit) : sdk(s), id(unit), opened((s.*Open)(unit)) {}
    ~Link() {
        try {
            (sdk.*Close)(id, opened.link);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): a case that tests the close catches it
        }
    }
    Link(const Link&) = delete;
    Link& operator=(const Link&) = delete;

    void in(const std::function<void()>& fn) { sdk.with_link(id, opened.link, fn); }
    // The Alpaca code @p fn throws under this link (0 when it returns), and its message.
    int code(const std::function<void()>& fn, std::string* message = nullptr) {
        return error_code_of([&] { in(fn); }, message);
    }
};

using CameraLink = Link<ZWOSDKWrapper, &ZWOSDKWrapper::open_camera_link, &ZWOSDKWrapper::close_camera_link>;
using EafLink = Link<ZWOEAFSDKWrapper, &ZWOEAFSDKWrapper::open_focuser_link, &ZWOEAFSDKWrapper::close_focuser_link>;
using EfwLink = Link<ZWOEFWSDKWrapper, &ZWOEFWSDKWrapper::open_wheel_link, &ZWOEFWSDKWrapper::close_wheel_link>;
using CaaLink = Link<ZWOCAASDKWrapper, &ZWOCAASDKWrapper::open_rotator_link, &ZWOCAASDKWrapper::close_rotator_link>;

// A colour USB 3 camera with an ST4 port and a cooler, bins 1 and 2, RAW8 and RAW16. Call reserve() on the cameras
// first when a case adds more than one: the vector moves.
fz::AsiCamera& add_camera(int id, const std::string& name, unsigned char serial_base) {
    auto& camera = fz::asi().cameras.emplace_back();
    camera.info.CameraID = id;
    fz::put_text(camera.info.Name, name);
    camera.info.MaxWidth = 64;
    camera.info.MaxHeight = 32;
    camera.info.IsColorCam = ASI_TRUE;
    camera.info.BayerPattern = ASI_BAYER_GB;
    camera.info.SupportedBins[0] = 1;
    camera.info.SupportedBins[1] = 2;
    camera.info.SupportedVideoFormat[0] = ASI_IMG_RAW8;
    camera.info.SupportedVideoFormat[1] = ASI_IMG_RAW16;
    camera.info.SupportedVideoFormat[2] = ASI_IMG_END;
    camera.info.PixelSize = 3.76;
    camera.info.ST4Port = ASI_TRUE;
    camera.info.IsCoolerCam = ASI_TRUE;
    camera.info.IsUSB3Camera = ASI_TRUE;
    camera.info.BitDepth = 16;
    for (unsigned char i = 0; i < 8; ++i) camera.serial.id[i] = static_cast<unsigned char>(serial_base + i);
    return camera;
}

ASI_CONTROL_CAPS make_caps(int type, const std::string& name, long min_value, long max_value, long default_value) {
    ASI_CONTROL_CAPS caps{};
    fz::put_text(caps.Name, name);
    fz::put_text(caps.Description, name + " control");
    caps.MinValue = min_value;
    caps.MaxValue = max_value;
    caps.DefaultValue = default_value;
    caps.IsAutoSupported = ASI_TRUE;
    caps.IsWritable = ASI_TRUE;
    fz::put_raw(caps.ControlType, type);
    return caps;
}

template <class Unit>
Unit& add_unit(std::vector<Unit>& units, int id, const std::string& name, int count, unsigned char serial_base) {
    auto& unit = units.emplace_back();
    unit.info.ID = id;
    fz::put_text(unit.info.Name, name);
    if constexpr (std::is_same_v<Unit, fz::EfwUnit>) {
        unit.info.slotNum = count;
    } else {
        unit.info.MaxStep = count;
    }
    for (unsigned char i = 0; i < 8; ++i) unit.serial.id[i] = static_cast<unsigned char>(serial_base + i);
    return unit;
}

// One SDK code, the name the wrapper puts in its message, and the Alpaca code it maps to on a per-device call.
struct CodeCase {
    int code;
    const char* name;
    int alpaca;
};

// The camera table: every ASI_ERROR_CODE, and ASI_ERROR_END for a code the header does not name.
const std::vector<CodeCase>& asi_codes() {
    static const std::vector<CodeCase> codes = {
        {ASI_ERROR_INVALID_INDEX, "ASI_ERROR_INVALID_INDEX", AlpacaError::InvalidValue},
        {ASI_ERROR_INVALID_ID, "ASI_ERROR_INVALID_ID", AlpacaError::NotConnected},
        {ASI_ERROR_INVALID_CONTROL_TYPE, "ASI_ERROR_INVALID_CONTROL_TYPE", AlpacaError::InvalidValue},
        {ASI_ERROR_CAMERA_CLOSED, "ASI_ERROR_CAMERA_CLOSED", AlpacaError::NotConnected},
        {ASI_ERROR_CAMERA_REMOVED, "ASI_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected},
        {ASI_ERROR_INVALID_PATH, "ASI_ERROR_INVALID_PATH", AlpacaError::DriverException},
        {ASI_ERROR_INVALID_FILEFORMAT, "ASI_ERROR_INVALID_FILEFORMAT", AlpacaError::DriverException},
        {ASI_ERROR_INVALID_SIZE, "ASI_ERROR_INVALID_SIZE", AlpacaError::InvalidValue},
        {ASI_ERROR_INVALID_IMGTYPE, "ASI_ERROR_INVALID_IMGTYPE", AlpacaError::InvalidValue},
        {ASI_ERROR_OUTOF_BOUNDARY, "ASI_ERROR_OUTOF_BOUNDARY", AlpacaError::InvalidValue},
        {ASI_ERROR_TIMEOUT, "ASI_ERROR_TIMEOUT", AlpacaError::DriverException},
        {ASI_ERROR_INVALID_SEQUENCE, "ASI_ERROR_INVALID_SEQUENCE", AlpacaError::DriverException},
        {ASI_ERROR_BUFFER_TOO_SMALL, "ASI_ERROR_BUFFER_TOO_SMALL", AlpacaError::DriverException},
        {ASI_ERROR_VIDEO_MODE_ACTIVE, "ASI_ERROR_VIDEO_MODE_ACTIVE", AlpacaError::InvalidOperation},
        {ASI_ERROR_EXPOSURE_IN_PROGRESS, "ASI_ERROR_EXPOSURE_IN_PROGRESS", AlpacaError::InvalidOperation},
        {ASI_ERROR_GENERAL_ERROR, "ASI_ERROR_GENERAL_ERROR", AlpacaError::DriverException},
        {ASI_ERROR_INVALID_MODE, "ASI_ERROR_INVALID_MODE", AlpacaError::InvalidValue},
        {ASI_ERROR_GPS_NOT_SUPPORTED, "ASI_ERROR_GPS_NOT_SUPPORTED", AlpacaError::DriverException},
        {ASI_ERROR_GPS_VER_ERR, "ASI_ERROR_GPS_VER_ERR", AlpacaError::DriverException},
        {ASI_ERROR_GPS_FPGA_ERR, "ASI_ERROR_GPS_FPGA_ERR", AlpacaError::DriverException},
        {ASI_ERROR_GPS_PARAM_OUT_OF_RANGE, "ASI_ERROR_GPS_PARAM_OUT_OF_RANGE", AlpacaError::DriverException},
        {ASI_ERROR_GPS_DATA_INVALID, "ASI_ERROR_GPS_DATA_INVALID", AlpacaError::DriverException},
        {ASI_ERROR_END, "ASI_ERROR_UNKNOWN", AlpacaError::DriverException},
    };
    return codes;
}

// Runs @p call under a fresh link for each code in @p codes, scripted on @p fn, and checks the code and the message.
template <class LinkT, class Sdk, class State, class CallFn>
void check_codes(Sdk& sdk, State& state, int id, const std::string& fn, const std::vector<CodeCase>& codes,
                 const CallFn& call) {
    for (const auto& c : codes) {
        INFO("SDK code " << c.code << " (" << c.name << ")");
        LinkT link(sdk, id);
        state.script(fn, {c.code});
        std::string message;
        CHECK(link.code([&] { call(sdk); }, &message) == c.alpaca);
        CHECK(message == fn + ": " + c.name);
    }
}

// The accessory tables, with every name.
std::vector<CodeCase> eaf_codes() {
    return {
        {EAF_ERROR_INVALID_INDEX, "EAF_ERROR_INVALID_INDEX", AlpacaError::InvalidValue},
        {EAF_ERROR_INVALID_ID, "EAF_ERROR_INVALID_ID", AlpacaError::NotConnected},
        {EAF_ERROR_INVALID_VALUE, "EAF_ERROR_INVALID_VALUE", AlpacaError::InvalidValue},
        {EAF_ERROR_REMOVED, "EAF_ERROR_REMOVED", AlpacaError::NotConnected},
        {EAF_ERROR_MOVING, "EAF_ERROR_MOVING", AlpacaError::InvalidOperation},
        {EAF_ERROR_ERROR_STATE, "EAF_ERROR_ERROR_STATE", AlpacaError::DriverException},
        {EAF_ERROR_GENERAL_ERROR, "EAF_ERROR_GENERAL_ERROR", AlpacaError::DriverException},
        {EAF_ERROR_NOT_SUPPORTED, "EAF_ERROR_NOT_SUPPORTED", AlpacaError::NotImplemented},
        {EAF_ERROR_CLOSED, "EAF_ERROR_CLOSED", AlpacaError::NotConnected},
        {EAF_ERROR_BATTER_INFO, "EAF_ERROR_BATTER_INFO", AlpacaError::DriverException},
        {EAF_ERROR_INVALID_LENGTH, "EAF_ERROR_INVALID_LENGTH", AlpacaError::InvalidValue},
        {EAF_BLE_READ_DATA_FAILED, "EAF_BLE_READ_DATA_FAILED", AlpacaError::DriverException},
        {EAF_BLE_SEND_DATA_FAILED, "EAF_BLE_SEND_DATA_FAILED", AlpacaError::DriverException},
        {EAF_BLE_CONNECT_FAILED, "EAF_BLE_CONNECT_FAILED", AlpacaError::DriverException},
        {EAF_BLE_DISCONNECT, "EAF_BLE_DISCONNECT", AlpacaError::NotConnected},
        {EAF_BLE_PAIR_FAILED, "EAF_BLE_PAIR_FAILED", AlpacaError::DriverException},
        {EAF_BLE_CLEAR_PAIR_FAILED, "EAF_BLE_CLEAR_PAIR_FAILED", AlpacaError::DriverException},
        {EAF_BLE_PAIRING_TIMEOUT, "EAF_BLE_PAIRING_TIMEOUT", AlpacaError::DriverException},
        {EAF_BLE_RECEIVE_TIMEOUT, "EAF_BLE_RECEIVE_TIMEOUT", AlpacaError::DriverException},
        {EAF_BLE_DEVICE_NOT_EXISTS, "EAF_BLE_DEVICE_NOT_EXISTS", AlpacaError::DriverException},
        {EAF_BLE_INVALID_CALLBACK, "EAF_BLE_INVALID_CALLBACK", AlpacaError::DriverException},
        {EAF_BLE_NEW_PAIR_REQUEST, "EAF_BLE_NEW_PAIR_REQUEST", AlpacaError::DriverException},
        {EAF_BLE_DATA_BUSY, "EAF_BLE_DATA_BUSY", AlpacaError::DriverException},
        {EAF_BLE_CHECK_SIZE_FAILED, "EAF_BLE_CHECK_SIZE_FAILED", AlpacaError::DriverException},
        {40, "EAF_ERROR_UNKNOWN", AlpacaError::DriverException},  // inside the enum's range, named by no enumerator
    };
}

std::vector<CodeCase> efw_codes() {
    return {
        {EFW_ERROR_INVALID_INDEX, "EFW_ERROR_INVALID_INDEX", AlpacaError::InvalidValue},
        {EFW_ERROR_INVALID_ID, "EFW_ERROR_INVALID_ID", AlpacaError::NotConnected},
        {EFW_ERROR_INVALID_VALUE, "EFW_ERROR_INVALID_VALUE", AlpacaError::InvalidValue},
        {EFW_ERROR_REMOVED, "EFW_ERROR_REMOVED", AlpacaError::NotConnected},
        {EFW_ERROR_MOVING, "EFW_ERROR_MOVING", AlpacaError::InvalidOperation},
        {EFW_ERROR_ERROR_STATE, "EFW_ERROR_ERROR_STATE", AlpacaError::DriverException},
        {EFW_ERROR_GENERAL_ERROR, "EFW_ERROR_GENERAL_ERROR", AlpacaError::DriverException},
        {EFW_ERROR_NOT_SUPPORTED, "EFW_ERROR_NOT_SUPPORTED", AlpacaError::NotImplemented},
        {EFW_ERROR_INVALID_LENGTH, "EFW_ERROR_INVALID_LENGTH", AlpacaError::InvalidValue},
        {EFW_ERROR_CLOSED, "EFW_ERROR_CLOSED", AlpacaError::NotConnected},
        {11, "EFW_ERROR_UNKNOWN", AlpacaError::DriverException},
    };
}

std::vector<CodeCase> caa_codes() {
    return {
        {CAA_ERROR_INVALID_INDEX, "CAA_ERROR_INVALID_INDEX", AlpacaError::InvalidValue},
        {CAA_ERROR_INVALID_ID, "CAA_ERROR_INVALID_ID", AlpacaError::NotConnected},
        {CAA_ERROR_INVALID_VALUE, "CAA_ERROR_INVALID_VALUE", AlpacaError::InvalidValue},
        {CAA_ERROR_REMOVED, "CAA_ERROR_REMOVED", AlpacaError::NotConnected},
        {CAA_ERROR_MOVING, "CAA_ERROR_MOVING", AlpacaError::InvalidOperation},
        {CAA_ERROR_ERROR_STATE, "CAA_ERROR_ERROR_STATE", AlpacaError::DriverException},
        {CAA_ERROR_GENERAL_ERROR, "CAA_ERROR_GENERAL_ERROR", AlpacaError::DriverException},
        {CAA_ERROR_NOT_SUPPORTED, "CAA_ERROR_NOT_SUPPORTED", AlpacaError::NotImplemented},
        {CAA_ERROR_CLOSED, "CAA_ERROR_CLOSED", AlpacaError::NotConnected},
        {CAA_ERROR_OUT_RANGE, "CAA_ERROR_OUT_RANGE", AlpacaError::InvalidValue},
        {CAA_ERROR_OVER_LIMIT, "CAA_ERROR_OVER_LIMIT", AlpacaError::InvalidValue},
        {CAA_ERROR_STALL, "CAA_ERROR_STALL", AlpacaError::DriverException},
        {CAA_ERROR_TIMEOUT, "CAA_ERROR_TIMEOUT", AlpacaError::DriverException},
        {CAA_ERROR_INVALID_LENGTH, "CAA_ERROR_INVALID_LENGTH", AlpacaError::InvalidValue},
        {15, "CAA_ERROR_UNKNOWN", AlpacaError::DriverException},
    };
}

}  // namespace

// ---- The fake at its own seam ----------------------------------------------------------------------------------

TEST_CASE("FakeZwoCApi - a per-device call needs an open unit, and a scripted code wins", "[zwo][fake-zwo-c]") {
    fz::reset();
    add_camera(3, "ZWO ASI2600MM Pro", 0x10);
    int x = -1;
    int y = -1;
    CHECK(ASIGetStartPos(9, &x, &y) == ASI_ERROR_INVALID_ID);
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_ERROR_CAMERA_CLOSED);
    CHECK(ASIInitCamera(3) == ASI_ERROR_CAMERA_CLOSED);
    REQUIRE(ASIOpenCamera(3) == ASI_SUCCESS);
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_ERROR_CAMERA_CLOSED);  // opened, not initialised
    REQUIRE(ASIInitCamera(3) == ASI_SUCCESS);
    fz::asi().script("ASIGetStartPos", {ASI_ERROR_TIMEOUT, ASI_ERROR_INVALID_MODE});
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_ERROR_TIMEOUT);
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_ERROR_INVALID_MODE);
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_SUCCESS);
    CHECK(x == 0);
    fz::asi().cameras[0].listed = false;
    CHECK(ASIGetNumOfConnectedCameras() == 0);
    CHECK(ASIGetStartPos(3, &x, &y) == ASI_ERROR_GENERAL_ERROR);  // a bare pull: no removal code (#1667)
    ASI_EXPOSURE_STATUS status = ASI_EXP_IDLE;
    CHECK(ASIGetExpStatus(3, &status) == ASI_SUCCESS);
    CHECK(status == ASI_EXP_FAILED);
    CHECK(fz::asi().count("ASIGetStartPos") == 7);
    CHECK(fz::asi().calls_of(3).front() == "ASIGetStartPos");
    CHECK(ASICloseCamera(3) == ASI_SUCCESS);

    auto& focuser = add_unit(fz::eaf().units, 1, "EAF", 5000, 0x20);
    int position = -1;
    CHECK(EAFGetPosition(1, &position) == EAF_ERROR_CLOSED);
    REQUIRE(EAFOpen(1) == EAF_SUCCESS);
    CHECK(EAFGetPosition(1, &position) == EAF_SUCCESS);
    focuser.listed = false;
    CHECK(EAFGetNum() == 0);
    CHECK(EAFGetPosition(1, &position) == EAF_ERROR_REMOVED);
    CHECK(EAFClose(1) == EAF_SUCCESS);

    add_unit(fz::efw().units, 2, "EFW", 7, 0x30);
    EFW_INFO info{};
    CHECK(EFWGetProperty(2, &info) == EFW_SUCCESS);
    CHECK(info.slotNum == 0);  // "SlotNum is 0 if not opened"
    REQUIRE(EFWOpen(2) == EFW_SUCCESS);
    CHECK(EFWGetProperty(2, &info) == EFW_SUCCESS);
    CHECK(info.slotNum == 7);
    CHECK(EFWClose(2) == EFW_SUCCESS);
    fz::reset();
}

TEST_CASE("FakeZwoCApi - reset refuses a unit a case left open", "[zwo][fake-zwo-c]") {
    fz::reset();
    add_unit(fz::caa().units, 4, "CAA", 360, 0x40);
    REQUIRE(CAAOpen(4) == CAA_SUCCESS);
    CHECK_THROWS_AS(fz::reset(), std::logic_error);
    CHECK(CAAClose(4) == CAA_SUCCESS);
    CHECK_NOTHROW(fz::reset());
}

// ---- Camera: ZWOSDKWrapper --------------------------------------------------------------------------------------

TEST_CASE("ZWO C API camera - every ASI error code reaches the client with its name and Alpaca code",
          "[zwo][zwo-c-api]") {
    fz::reset();
    add_camera(2, "ZWO ASI120MM Mini", 0x01);
    check_codes<CameraLink>(camera_sdk(), fz::asi(), 2, "ASISetStartPos", asi_codes(),
                            [](ZWOSDKWrapper& sdk) { sdk.set_start_pos(2, 0, 0); });
    // A removal code retired the link it came on, and the table closed the camera.
    CHECK(fz::asi().count("ASICloseCamera") >= 3);
    CHECK_FALSE(fz::asi().cameras[0].open);
    fz::reset();
}

TEST_CASE("ZWO C API camera - a link opens and initialises, and a failed init closes the camera", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& camera = add_camera(5, "ZWO ASI294MC Pro", 0xA0);

    std::string message;
    CHECK(error_code_of([] { camera_sdk().open_camera_link(6); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "ASIOpenCamera: ASI_ERROR_INVALID_ID");  // an id the SDK does not know, not a lost link
    fz::asi().script("ASIOpenCamera", {ASI_ERROR_CAMERA_REMOVED});
    CHECK(error_code_of([] { camera_sdk().open_camera_link(5); }) == AlpacaError::NotConnected);

    fz::asi().calls.clear();
    fz::asi().script("ASIInitCamera", {ASI_ERROR_GENERAL_ERROR});
    CHECK(error_code_of([] { camera_sdk().open_camera_link(5); }, &message) == AlpacaError::DriverException);
    CHECK(message == "ASIInitCamera: ASI_ERROR_GENERAL_ERROR");
    CHECK(fz::asi().calls_of(5) == std::vector<std::string>{"ASIOpenCamera", "ASIInitCamera", "ASICloseCamera"});
    CHECK_FALSE(camera.open);

    {
        CameraLink link(camera_sdk(), 5);
        CHECK(link.opened.serial == "a0a1a2a3a4a5a6a7");
        CHECK(camera.initialised);
        std::string serial;
        link.in([&] { serial = camera_sdk().get_serial_number(5); });
        CHECK(serial == "a0a1a2a3a4a5a6a7");
    }
    CHECK_FALSE(camera.open);
    fz::asi().script("ASICloseCamera", {ASI_ERROR_GENERAL_ERROR});
    {
        auto opened = camera_sdk().open_camera_link(5);
        CHECK(error_code_of([&] { camera_sdk().close_camera_link(5, opened.link); }, &message) ==
              AlpacaError::DriverException);
        CHECK(message == "ASICloseCamera: ASI_ERROR_GENERAL_ERROR");
    }
    CHECK(ASICloseCamera(5) == ASI_SUCCESS);  // the refused close left the camera open in the fake

    camera.has_serial = false;
    {
        CameraLink link(camera_sdk(), 5);
        CHECK(link.opened.serial.empty());  // a camera that reports no serial still opens
    }
    fz::reset();
}

TEST_CASE("ZWO C API camera - enumeration converts every field of each readable slot", "[zwo][zwo-c-api]") {
    fz::reset();
    CHECK(camera_sdk().enumerate_cameras().empty());
    fz::asi().script("ASIGetNumOfConnectedCameras", {-1});
    CHECK(camera_sdk().enumerate_cameras().empty());

    fz::asi().cameras.reserve(4);
    auto& mono = add_camera(7, "ZWO ASI174MM", 0x01);
    mono.info.IsColorCam = ASI_FALSE;
    mono.info.MechanicalShutter = ASI_TRUE;
    mono.info.ST4Port = ASI_FALSE;
    mono.info.IsCoolerCam = ASI_FALSE;
    mono.info.IsUSB3Camera = ASI_FALSE;
    mono.info.BayerPattern = ASI_BAYER_RG;
    for (int i = 0; i < 16; ++i) mono.info.SupportedBins[i] = i + 1;             // all 16: no terminator
    for (int i = 0; i < 8; ++i) mono.info.SupportedVideoFormat[i] = ASI_IMG_Y8;  // all 8: no terminator
    auto& colour = add_camera(8, "ZWO ASI585MC", 0x02);
    colour.info.BayerPattern = ASI_BAYER_BG;
    colour.info.SupportedVideoFormat[0] = ASI_IMG_RAW8;
    colour.info.SupportedVideoFormat[1] = ASI_IMG_RGB24;
    colour.info.SupportedVideoFormat[2] = ASI_IMG_RAW16;
    colour.info.SupportedVideoFormat[3] = static_cast<ASI_IMG_TYPE>(-2);  // in range, named by no enumerator
    colour.info.SupportedVideoFormat[4] = ASI_IMG_END;
    auto& gr = add_camera(9, "ZWO ASI678MC", 0x03);
    gr.info.BayerPattern = ASI_BAYER_GR;
    auto& unnamed = add_camera(10, "ZWO ASI715MC", 0x04);
    fz::put_raw(unnamed.info.BayerPattern, 9);  // a pattern a newer SDK may report

    fz::asi().script("ASIGetCameraProperty", {fz::kPass, fz::kPass, ASI_ERROR_TIMEOUT});
    std::vector<ZwoUnreadableSlot> unreadable;
    auto cameras = camera_sdk().enumerate_cameras(&unreadable);
    REQUIRE(unreadable.size() == 1);
    CHECK(unreadable[0].slot == 2);
    CHECK(unreadable[0].error == "ASI_ERROR_TIMEOUT");
    REQUIRE(cameras.size() == 3);

    CHECK(cameras[0].slot_index == 0);
    CHECK(cameras[0].camera_id == 7);
    CHECK(cameras[0].name == "ZWO ASI174MM");
    CHECK(cameras[0].max_width == 64);
    CHECK(cameras[0].max_height == 32);
    CHECK_FALSE(cameras[0].is_color);
    CHECK(cameras[0].bayer_pattern == ZWOBayerPattern::RG);
    CHECK(cameras[0].supported_bins.size() == 16);
    CHECK(cameras[0].supported_formats == std::vector<ZWOImageType>(8, ZWOImageType::Y8));
    CHECK(cameras[0].pixel_size_um == 3.76);
    CHECK(cameras[0].has_shutter);
    CHECK_FALSE(cameras[0].has_st4_port);
    CHECK_FALSE(cameras[0].has_cooler);
    CHECK(cameras[0].bit_depth == 16);
    CHECK_FALSE(cameras[0].is_usb3);

    CHECK(cameras[1].bayer_pattern == ZWOBayerPattern::BG);
    CHECK(cameras[1].is_color);
    CHECK(cameras[1].has_st4_port);
    CHECK(cameras[1].has_cooler);
    CHECK(cameras[1].is_usb3);
    CHECK_FALSE(cameras[1].has_shutter);
    CHECK(cameras[1].supported_bins == std::vector<int>{1, 2});
    CHECK(cameras[1].supported_formats == std::vector<ZWOImageType>{ZWOImageType::Raw8, ZWOImageType::Rgb24,
                                                                    ZWOImageType::Raw16, ZWOImageType::Unknown});
    CHECK(cameras[2].slot_index == 3);  // the unreadable slot 2 is skipped, never renumbered
    CHECK(cameras[2].bayer_pattern == ZWOBayerPattern::None);

    cameras = camera_sdk().enumerate_cameras();
    REQUIRE(cameras.size() == 4);
    CHECK(cameras[2].bayer_pattern == ZWOBayerPattern::GR);
    CHECK(cameras[0].supported_formats.size() == 8);
    fz::reset();
}

TEST_CASE("ZWO C API camera - identified enumeration opens only the named model and reads its serial",
          "[zwo][zwo-c-api]") {
    fz::reset();
    fz::asi().cameras.reserve(3);
    add_camera(1, "ZWO ASI2600MM Pro", 0x11);
    add_camera(2, "ZWO ASI120MM Mini", 0x22);
    add_camera(3, "ZWO ASI2600MM Pro", 0x33);

    auto all = camera_sdk().enumerate_identified_cameras();
    REQUIRE(all.size() == 3);
    CHECK(all[0].index == 0);
    CHECK(all[0].camera_id == 1);
    CHECK(all[0].name == "ZWO ASI2600MM Pro");
    CHECK(all[0].serial == "1112131415161718");
    CHECK(all[1].serial == "2223242526272829");
    for (const auto& camera : fz::asi().cameras) CHECK_FALSE(camera.open);

    fz::asi().calls.clear();
    auto only = camera_sdk().enumerate_identified_cameras("ZWO ASI2600MM Pro");
    REQUIRE(only.size() == 3);
    CHECK(only[1].serial.empty());                 // another model: listed, never opened
    CHECK(fz::asi().count("ASIOpenCamera") == 2);  // cameras 1 and 3 only
    CHECK(only[2].serial == "333435363738393a");

    // A camera that will not open has no serial; a close that fails after the serial was read keeps it.
    fz::asi().script("ASIOpenCamera", {ASI_ERROR_GENERAL_ERROR});
    fz::asi().script("ASICloseCamera", {ASI_ERROR_GENERAL_ERROR});
    only = camera_sdk().enumerate_identified_cameras("ZWO ASI2600MM Pro");
    CHECK(only[0].serial.empty());
    CHECK(only[2].serial == "333435363738393a");
    CHECK(ASICloseCamera(3) == ASI_SUCCESS);
    fz::reset();
}

TEST_CASE("ZWO C API camera - lookups by id and by slot", "[zwo][zwo-c-api]") {
    fz::reset();
    fz::asi().cameras.reserve(2);
    add_camera(4, "ZWO ASI183MM", 0x01);
    add_camera(6, "ZWO ASI533MC", 0x02);

    alpacacore::vendor::zwo::ZWOCameraInfo info;
    REQUIRE(camera_sdk().get_camera_info_by_id(6, info));
    CHECK(info.camera_id == 6);
    CHECK(info.slot_index == 1);
    CHECK(info.name == "ZWO ASI533MC");
    CHECK_FALSE(camera_sdk().get_camera_info_by_id(5, info));
    fz::asi().script("ASIGetCameraProperty", {fz::kPass, ASI_ERROR_TIMEOUT});
    CHECK_FALSE(camera_sdk().get_camera_info_by_id(6, info));  // an unreadable slot is not the camera

    REQUIRE(camera_sdk().get_camera_info_by_index(0, info));
    CHECK(info.camera_id == 4);
    CHECK(info.slot_index == 0);
    CHECK_FALSE(camera_sdk().get_camera_info_by_index(2, info));
    fz::reset();
}

TEST_CASE("ZWO C API camera - control caps and values map every control type", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& camera = add_camera(1, "ZWO ASI2600MC Pro", 0x01);
    const std::vector<std::pair<int, ZWOControlType>> mapped = {
        {ASI_GAIN, ZWOControlType::Gain},
        {ASI_EXPOSURE, ZWOControlType::Exposure},
        {ASI_OFFSET, ZWOControlType::Offset},
        {ASI_TEMPERATURE, ZWOControlType::Temperature},
        {ASI_COOLER_ON, ZWOControlType::CoolerOn},
        {ASI_COOLER_POWER_PERC, ZWOControlType::CoolerPower},
        {ASI_TARGET_TEMP, ZWOControlType::TargetTemperature},
        {ASI_HIGH_SPEED_MODE, ZWOControlType::HighSpeedMode},
        {ASI_ANTI_DEW_HEATER, ZWOControlType::AntiDewHeater},
        {ASI_BANDWIDTHOVERLOAD, ZWOControlType::BandwidthOverload},
    };
    camera.controls.push_back(make_caps(ASI_GAMMA, "Gamma", 1, 100, 50));  // a control the driver does not use
    for (const auto& [type, ours] : mapped) {
        camera.controls.push_back(make_caps(type, "C" + std::to_string(type), -100, 1000, type));
    }
    camera.controls.back().IsAutoSupported = ASI_FALSE;
    camera.controls.back().IsWritable = ASI_FALSE;

    CameraLink link(camera_sdk(), 1);
    std::vector<alpacacore::vendor::zwo::ZWOControlCaps> caps;
    link.in([&] { caps = camera_sdk().get_control_caps(1); });
    REQUIRE(caps.size() == mapped.size());
    for (std::size_t i = 0; i < mapped.size(); ++i) {
        CHECK(caps[i].type == mapped[i].second);
        CHECK(caps[i].name == "C" + std::to_string(mapped[i].first));
        CHECK(caps[i].description == caps[i].name + " control");
        CHECK(caps[i].min_value == -100);
        CHECK(caps[i].max_value == 1000);
        CHECK(caps[i].default_value == mapped[i].first);
    }
    CHECK(caps.front().is_auto_supported);
    CHECK(caps.front().is_writable);
    CHECK_FALSE(caps.back().is_auto_supported);
    CHECK_FALSE(caps.back().is_writable);

    for (const auto& [type, ours] : mapped) {
        if (type == ASI_BANDWIDTHOVERLOAD) continue;  // read-only above
        link.in([&] { camera_sdk().set_control_value(1, ours, 7 + type, type == ASI_GAIN); });
        CHECK(camera.values[type] == 7 + type);
        long value = 0;
        bool is_auto = true;
        bool readable = false;
        link.in([&] { readable = camera_sdk().get_control_value(1, ours, value, is_auto); });
        CHECK(readable);
        CHECK(value == 7 + type);
        CHECK(is_auto == (type == ASI_GAIN));
    }
    // A ZWOControlType past the enumerators reaches the SDK as ASI_GAIN.
    long gain = 0;
    bool gain_auto = false;
    link.in([&] { camera_sdk().get_control_value(1, static_cast<ZWOControlType>(99), gain, gain_auto); });
    CHECK(gain == 7 + ASI_GAIN);

    std::string message;
    CHECK(link.code([] { camera_sdk().set_control_value(1, ZWOControlType::BandwidthOverload, 5, false); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "ASISetControlValue: ASI_ERROR_GENERAL_ERROR");

    // Not readable: a refusal that is not a removal answers false, the value untouched.
    fz::asi().script("ASIGetControlValue", {ASI_ERROR_INVALID_CONTROL_TYPE, ASI_ERROR_GENERAL_ERROR});
    long value = 123;
    bool is_auto = false;
    bool readable = true;
    link.in([&] { readable = camera_sdk().get_control_value(1, ZWOControlType::Gain, value, is_auto); });
    CHECK_FALSE(readable);
    link.in([&] { readable = camera_sdk().get_control_value(1, ZWOControlType::Gain, value, is_auto); });
    CHECK_FALSE(readable);

    fz::asi().script("ASIGetNumOfControls", {ASI_ERROR_TIMEOUT});
    CHECK(link.code([] { camera_sdk().get_control_caps(1); }, &message) == AlpacaError::DriverException);
    CHECK(message == "ASIGetNumOfControls: ASI_ERROR_TIMEOUT");
    fz::asi().script("ASIGetControlCaps", {fz::kPass, ASI_ERROR_INVALID_CONTROL_TYPE});
    CHECK(link.code([] { camera_sdk().get_control_caps(1); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "ASIGetControlCaps: ASI_ERROR_INVALID_CONTROL_TYPE");

    // A removal code from the value read is a lost link, never "not readable".
    fz::asi().script("ASIGetControlValue", {ASI_ERROR_CAMERA_REMOVED});
    CHECK(link.code([&] { camera_sdk().get_control_value(1, ZWOControlType::Temperature, value, is_auto); }) ==
          AlpacaError::NotConnected);
    CHECK_FALSE(camera.open);

    camera.controls.clear();
    CameraLink empty(camera_sdk(), 1);
    empty.in([&] { caps = camera_sdk().get_control_caps(1); });
    CHECK(caps.empty());
}

TEST_CASE("ZWO C API camera - a generic failure on a camera the SDK no longer lists is a lost link",
          "[zwo][zwo-c-api]") {
    fz::reset();
    fz::asi().cameras.reserve(2);
    add_camera(1, "ZWO ASI2600MM Pro", 0x01);
    add_camera(2, "ZWO ASI120MM Mini", 0x02);
    auto& pulled = fz::asi().cameras[0];
    pulled.controls.push_back(make_caps(ASI_TEMPERATURE, "Temperature", -500, 1000, 200));

    {
        CameraLink link(camera_sdk(), 1);
        fz::asi().script("ASIGetROIFormat", {ASI_ERROR_GENERAL_ERROR});
        CHECK(link.code([] { camera_sdk().get_roi_format(1); }) == AlpacaError::DriverException);  // still listed
        fz::asi().script("ASIGetCameraProperty", {ASI_ERROR_TIMEOUT});
        fz::asi().script("ASIGetROIFormat", {ASI_ERROR_GENERAL_ERROR});
        CHECK(link.code([] { camera_sdk().get_roi_format(1); }) == AlpacaError::DriverException);  // unreadable slot
        pulled.listed = false;
        std::string message;
        CHECK(link.code([] { camera_sdk().get_roi_format(1); }, &message) == AlpacaError::NotConnected);
        CHECK(message == "ASIGetROIFormat: ASI_ERROR_GENERAL_ERROR; id 1 is no longer enumerated");
        CHECK(fz::asi().calls_of(1).back() == "ASICloseCamera");
        CHECK(link.code([] { camera_sdk().get_roi_format(1); }) == AlpacaError::NotConnected);  // retired
    }
    pulled.listed = true;
    {
        CameraLink link(camera_sdk(), 1);
        pulled.listed = false;
        long value = 0;
        bool is_auto = false;
        CHECK(link.code([&] { camera_sdk().get_control_value(1, ZWOControlType::Temperature, value, is_auto); }) ==
              AlpacaError::NotConnected);
    }
    pulled.listed = true;
    {
        CameraLink link(camera_sdk(), 1);
        pulled.listed = false;
        CHECK(link.code([] { camera_sdk().get_exposure_status(1); }) == AlpacaError::NotConnected);
    }
    pulled.listed = true;
    {
        CameraLink link(camera_sdk(), 1);
        pulled.listed = false;
        std::vector<std::uint8_t> buffer(16);
        CHECK(link.code([&] { camera_sdk().get_data_after_exposure(1, buffer.data(), 16); }) ==
              AlpacaError::NotConnected);
    }
    CHECK_FALSE(pulled.open);
    fz::reset();
}

TEST_CASE("ZWO C API camera - ROI, start position, exposure, download and guide pass every value through",
          "[zwo][zwo-c-api]") {
    fz::reset();
    auto& camera = add_camera(3, "ZWO ASI533MC Pro", 0x01);
    for (int i = 0; i < 4; ++i) camera.info.SupportedVideoFormat[i] = static_cast<ASI_IMG_TYPE>(i);
    camera.info.SupportedVideoFormat[4] = ASI_IMG_END;
    CameraLink link(camera_sdk(), 3);
    auto& sdk = camera_sdk();

    const std::vector<std::pair<ZWOImageType, int>> types = {{ZWOImageType::Raw8, ASI_IMG_RAW8},
                                                             {ZWOImageType::Rgb24, ASI_IMG_RGB24},
                                                             {ZWOImageType::Raw16, ASI_IMG_RAW16},
                                                             {ZWOImageType::Y8, ASI_IMG_Y8}};
    for (const auto& [ours, theirs] : types) {
        link.in([&, ours = ours] { sdk.set_roi_format(3, 32, 16, 2, ours); });
        CHECK(camera.image_type == theirs);
        alpacacore::vendor::zwo::ZWOROIFormat roi;
        link.in([&] { roi = sdk.get_roi_format(3); });
        CHECK(roi.width == 32);
        CHECK(roi.height == 16);
        CHECK(roi.bin == 2);
        CHECK(roi.image_type == ours);
    }
    camera.image_type = -2;  // a format the header does not name
    alpacacore::vendor::zwo::ZWOROIFormat roi;
    link.in([&] { roi = sdk.get_roi_format(3); });
    CHECK(roi.image_type == ZWOImageType::Unknown);
    std::string message;
    CHECK(link.code([&] { sdk.set_roi_format(3, 32, 16, 1, ZWOImageType::Unknown); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "Unsupported ZWO image format");
    CHECK(link.code([&] { sdk.set_roi_format(3, 32, 16, 1, static_cast<ZWOImageType>(42)); }) ==
          AlpacaError::DriverException);
    CHECK(link.code([&] { sdk.set_roi_format(3, 30, 16, 1, ZWOImageType::Raw8); }, &message) ==
          AlpacaError::InvalidValue);
    CHECK(message == "ASISetROIFormat: ASI_ERROR_INVALID_SIZE");

    link.in([&] { sdk.set_roi_format(3, 16, 8, 1, ZWOImageType::Raw16); });
    link.in([&] { sdk.set_start_pos(3, 8, 4); });
    alpacacore::vendor::zwo::ZWOStartPos start;
    link.in([&] { start = sdk.get_start_pos(3); });
    CHECK(start.start_x == 8);
    CHECK(start.start_y == 4);
    CHECK(link.code([&] { sdk.set_start_pos(3, 60, 0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "ASISetStartPos: ASI_ERROR_OUTOF_BOUNDARY");

    link.in([&] { sdk.start_exposure(3, true); });
    CHECK(camera.last_dark);
    CHECK(link.code([&] { sdk.start_exposure(3, false); }) == AlpacaError::InvalidOperation);
    ZWOExposureStatus status{};
    link.in([&] { status = sdk.get_exposure_status(3); });
    CHECK(status == ZWOExposureStatus::Working);
    link.in([&] { sdk.stop_exposure(3); });
    link.in([&] { status = sdk.get_exposure_status(3); });
    CHECK(status == ZWOExposureStatus::Failed);  // listed: a retryable failure, not a loss
    camera.exposure_status = ASI_EXP_IDLE;
    link.in([&] { status = sdk.get_exposure_status(3); });
    CHECK(status == ZWOExposureStatus::Idle);
    link.in([&] { sdk.start_exposure(3, false); });
    CHECK_FALSE(camera.last_dark);
    camera.exposure_status = 7;  // a status a newer SDK may report
    link.in([&] { status = sdk.get_exposure_status(3); });
    CHECK(status == ZWOExposureStatus::Failed);
    camera.exposure_status = ASI_EXP_SUCCESS;
    link.in([&] { status = sdk.get_exposure_status(3); });
    CHECK(status == ZWOExposureStatus::Success);

    camera.frame = {1, 2, 3, 4};
    std::vector<std::uint8_t> small(3);
    CHECK(link.code([&] { sdk.get_data_after_exposure(3, small.data(), 3); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "ASIGetDataAfterExp: ASI_ERROR_BUFFER_TOO_SMALL");
    std::vector<std::uint8_t> buffer(8);
    link.in([&] { sdk.get_data_after_exposure(3, buffer.data(), 8); });
    CHECK(std::vector<std::uint8_t>(buffer.begin(), buffer.begin() + 4) == camera.frame);
    fz::asi().script("ASIGetDataAfterExp", {ASI_ERROR_CAMERA_REMOVED});

    const std::vector<std::pair<ZWOGuideDirection, int>> directions = {{ZWOGuideDirection::North, ASI_GUIDE_NORTH},
                                                                       {ZWOGuideDirection::South, ASI_GUIDE_SOUTH},
                                                                       {ZWOGuideDirection::East, ASI_GUIDE_EAST},
                                                                       {ZWOGuideDirection::West, ASI_GUIDE_WEST}};
    for (const auto& [ours, theirs] : directions) {
        link.in([&, ours = ours] { sdk.pulse_guide_on(3, ours); });
        link.in([&, ours = ours] { sdk.pulse_guide_off(3, ours); });
    }
    link.in([&] { sdk.pulse_guide_on(3, static_cast<ZWOGuideDirection>(9)); });  // reaches the SDK as North
    REQUIRE(camera.guide_pulses.size() == 9);
    for (std::size_t i = 0; i < directions.size(); ++i) {
        CHECK(camera.guide_pulses[2 * i] == std::pair<int, bool>{directions[i].second, true});
        CHECK(camera.guide_pulses[2 * i + 1] == std::pair<int, bool>{directions[i].second, false});
    }
    CHECK(camera.guide_pulses[8] == std::pair<int, bool>{ASI_GUIDE_NORTH, true});

    auto driver = alpacacore::vendor::zwo::create_zwo_camera_by_index(0, 0);
    CHECK(driver->get_device_sdk_version() == "1.0.0");
    CHECK(sdk.get_sdk_version() == "1, 0, 0");
    fz::asi().sdk_version = nullptr;
    CHECK(sdk.get_sdk_version() == "unknown");
    CHECK_FALSE(driver->get_device_sdk_version().has_value());

    // The removal code scripted on the download above is still queued: it retires the link at the end.
    CHECK(link.code([&] { sdk.get_data_after_exposure(3, buffer.data(), 8); }) == AlpacaError::NotConnected);
    CHECK_FALSE(camera.open);
}

// Issue #3910: ASIStopExposure can block for seconds, and another camera's guide output must still turn off on time.
// The fake library stays single-threaded: the stop waits while the other thread makes its call.
TEST_CASE("ZWO C API camera - a turn-off on another camera goes out while a stop runs", "[zwo][zwo-c-api][issue3910]") {
    fz::reset();
    add_camera(3, "ZWO ASI2600MM Pro", 0x10);
    auto& guider = add_camera(4, "ZWO ASI120MM Mini", 0x20);
    guider.info.ST4Port = ASI_TRUE;
    auto& sdk = camera_sdk();
    CameraLink imager(sdk, 3);
    CameraLink guide(sdk, 4);
    std::atomic<bool> off{false};
    bool off_during_stop = false;
    std::thread other;
    fz::asi().inside_stop = [&] {
        other = std::thread([&] {
            guide.in([&] { sdk.pulse_guide_off(4, ZWOGuideDirection::North); });
            off = true;
        });
        off_during_stop = alpacacore::test::wait_until([&] { return off.load(); }, std::chrono::seconds(5));
    };
    imager.in([&] { sdk.stop_exposure(3); });
    REQUIRE(other.joinable());
    other.join();
    CHECK(off_during_stop);
}

TEST_CASE("ZWO C API camera - unterminated SDK names are read to their array size", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& camera = add_camera(1, std::string(64, 'N'), 0x01);  // fills Name[64]: no terminator
    camera.controls.push_back(make_caps(ASI_GAIN, std::string(64, 'G'), 0, 100, 0));
    fz::put_text(camera.controls[0].Description, std::string(128, 'D'));

    const auto cameras = camera_sdk().enumerate_cameras();
    REQUIRE(cameras.size() == 1);
    CHECK(cameras[0].name == std::string(64, 'N'));
    alpacacore::vendor::zwo::ZWOCameraInfo info;
    REQUIRE(camera_sdk().get_camera_info_by_index(0, info));
    CHECK(info.name == std::string(64, 'N'));

    CameraLink link(camera_sdk(), 1);
    std::vector<alpacacore::vendor::zwo::ZWOControlCaps> caps;
    link.in([&] { caps = camera_sdk().get_control_caps(1); });
    REQUIRE(caps.size() == 1);
    CHECK(caps[0].name == std::string(64, 'G'));
    CHECK(caps[0].description == std::string(128, 'D'));
}

// ---- EAF: ZWOEAFSDKWrapper --------------------------------------------------------------------------------------

TEST_CASE("ZWO C API EAF - every EAF error code reaches the client with its name and Alpaca code", "[zwo][zwo-c-api]") {
    fz::reset();
    add_unit(fz::eaf().units, 1, "EAF", 10000, 0x01);
    check_codes<EafLink>(eaf_sdk(), fz::eaf(), 1, "EAFStop", eaf_codes(), [](ZWOEAFSDKWrapper& sdk) { sdk.stop(1); });
    CHECK_FALSE(fz::eaf().units[0].open);

    std::string message;
    CHECK(error_code_of([] { eaf_sdk().open_focuser_link(2); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "EAFOpen: EAF_ERROR_INVALID_ID");
    fz::eaf().script("EAFClose", {EAF_ERROR_GENERAL_ERROR});
    auto opened = eaf_sdk().open_focuser_link(1);
    CHECK(error_code_of([&] { eaf_sdk().close_focuser_link(1, opened.link); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "EAFClose: EAF_ERROR_GENERAL_ERROR");
    CHECK(EAFClose(1) == EAF_SUCCESS);
    fz::reset();
}

TEST_CASE("ZWO C API EAF - enumeration and lookups by id and by slot", "[zwo][zwo-c-api]") {
    fz::reset();
    fz::eaf().units.reserve(3);
    add_unit(fz::eaf().units, 4, "EAF", 5000, 0x01);
    add_unit(fz::eaf().units, 6, "EAF N", 6000, 0x02);
    add_unit(fz::eaf().units, 8, "EAF 5V", 7000, 0x03);
    fz::eaf().script("EAFGetID", {fz::kPass, EAF_ERROR_INVALID_INDEX});
    auto focusers = eaf_sdk().enumerate_focusers();
    REQUIRE(focusers.size() == 2);
    CHECK(focusers[0].focuser_id == 4);
    CHECK(focusers[0].name == "EAF");
    CHECK(focusers[0].max_step == 5000);
    CHECK(focusers[0].slot_index == 0);
    CHECK(focusers[1].focuser_id == 8);
    CHECK(focusers[1].slot_index == 2);

    alpacacore::vendor::zwo::ZWOEAFFocuserInfo info;
    REQUIRE(eaf_sdk().get_focuser_info_by_id(6, info));
    CHECK(info.name == "EAF N");
    CHECK(info.max_step == 6000);
    CHECK_FALSE(eaf_sdk().get_focuser_info_by_id(5, info));
    REQUIRE(eaf_sdk().get_focuser_info_by_index(2, info));
    CHECK(info.focuser_id == 8);
    CHECK(info.slot_index == 2);
    CHECK_FALSE(eaf_sdk().get_focuser_info_by_index(3, info));
    fz::eaf().script("EAFGetProperty", {EAF_ERROR_GENERAL_ERROR});
    REQUIRE(eaf_sdk().get_focuser_info_by_index(1, info));  // the id alone when the property cannot be read
    CHECK(info.focuser_id == 6);
    CHECK(info.name.empty());
    CHECK(info.max_step == 0);
    CHECK(info.slot_index == 1);
    fz::reset();
}

TEST_CASE("ZWO C API EAF - every focuser call passes its values through", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& unit = add_unit(fz::eaf().units, 2, "EAF", 10000, 0xC0);
    fz::put_text(unit.type.type, "EAF-S");
    unit.position = 1234;
    unit.firmware[0] = 3;
    unit.firmware[1] = 14;
    unit.firmware[2] = 159;
    auto& sdk = eaf_sdk();
    const auto candidate = sdk.open_focuser_candidate(2);
    REQUIRE(candidate.has_value());
    CHECK(candidate->serial == "c0c1c2c3c4c5c6c7");
    EafLink link(sdk, 2);
    CHECK(link.opened.link == candidate->link);  // the same unit: one open, shared
    sdk.close_focuser_link(2, candidate->link);

    link.in([&] {
        CHECK(sdk.get_position(2) == 1234);
        CHECK_FALSE(sdk.is_moving(2));
        sdk.move(2, 2000);
        CHECK(sdk.is_moving(2));
        sdk.stop(2);
        CHECK_FALSE(sdk.is_moving(2));
        sdk.reset_position(2, 42);
        CHECK(sdk.get_position(2) == 42);
        CHECK(sdk.get_max_step(2) == 10000);
        sdk.set_max_step(2, 20000);
        CHECK(sdk.get_max_step(2) == 20000);
        CHECK(sdk.get_step_range(2) == 60000);
        CHECK(sdk.get_temperature(2) == 21.5);
        CHECK(sdk.get_serial_number(2) == "c0c1c2c3c4c5c6c7");
        CHECK(sdk.get_firmware_version(2) == "3.14.159");
        CHECK(sdk.get_type(2) == "EAF-S");
    });
    fz::put_text(unit.type.type, std::string(16, 'T'));  // fills type[16]: no terminator
    link.in([&] { CHECK(sdk.get_type(2) == std::string(16, 'T')); });
    std::string message;
    CHECK(link.code([&] { sdk.move(2, 30000); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "EAFMove: EAF_ERROR_INVALID_VALUE");

    CHECK(sdk.get_sdk_version() == "1, 0, 0");
    fz::eaf().sdk_version = nullptr;
    CHECK(sdk.get_sdk_version() == "unknown");
}

// ---- EFW: ZWOEFWSDKWrapper --------------------------------------------------------------------------------------

TEST_CASE("ZWO C API EFW - every EFW error code reaches the client with its name and Alpaca code", "[zwo][zwo-c-api]") {
    fz::reset();
    add_unit(fz::efw().units, 1, "EFW", 7, 0x01);
    check_codes<EfwLink>(efw_sdk(), fz::efw(), 1, "EFWCalibrate", efw_codes(),
                         [](ZWOEFWSDKWrapper& sdk) { sdk.calibrate(1); });
    CHECK_FALSE(fz::efw().units[0].open);

    std::string message;
    CHECK(error_code_of([] { efw_sdk().open_wheel_link(2); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "EFWOpen: EFW_ERROR_INVALID_ID");
    fz::efw().script("EFWClose", {EFW_ERROR_GENERAL_ERROR});
    auto opened = efw_sdk().open_wheel_link(1);
    CHECK(error_code_of([&] { efw_sdk().close_wheel_link(1, opened.link); }, &message) == AlpacaError::DriverException);
    CHECK(message == "EFWClose: EFW_ERROR_GENERAL_ERROR");
    CHECK(EFWClose(1) == EFW_SUCCESS);
    fz::reset();
}

TEST_CASE("ZWO C API EFW - enumeration and lookups by id and by slot", "[zwo][zwo-c-api]") {
    fz::reset();
    fz::efw().units.reserve(4);
    add_unit(fz::efw().units, 3, "EFW", 5, 0x01);
    add_unit(fz::efw().units, 5, "EFW 7", 7, 0x02);
    add_unit(fz::efw().units, 7, "EFW 8", 8, 0x03);
    add_unit(fz::efw().units, 9, "EFW mini", 5, 0x04);
    // Slot 1 refuses its property before the open: listed by id. Slot 2 is gone (REMOVED): skipped. Slot 3's id is
    // unreadable: skipped.
    fz::efw().script("EFWGetID", {fz::kPass, fz::kPass, fz::kPass, EFW_ERROR_INVALID_INDEX});
    fz::efw().script("EFWGetProperty", {fz::kPass, EFW_ERROR_GENERAL_ERROR, EFW_ERROR_REMOVED});
    auto wheels = efw_sdk().enumerate_wheels();
    REQUIRE(wheels.size() == 2);
    CHECK(wheels[0].wheel_id == 3);
    CHECK(wheels[0].name == "EFW");
    CHECK(wheels[0].slot_count == 0);  // not open: "SlotNum is 0 if not opened"
    CHECK(wheels[0].slot_index == 0);
    CHECK(wheels[1].wheel_id == 5);
    CHECK(wheels[1].name.empty());
    CHECK(wheels[1].slot_index == 1);

    alpacacore::vendor::zwo::ZWOEFWInfo info;
    {
        EfwLink link(efw_sdk(), 7);
        REQUIRE(efw_sdk().get_wheel_info_by_id(7, info));
        CHECK(info.name == "EFW 8");
        CHECK(info.slot_count == 8);
    }
    CHECK_FALSE(efw_sdk().get_wheel_info_by_id(4, info));
    REQUIRE(efw_sdk().get_wheel_info_by_index(3, info));
    CHECK(info.wheel_id == 9);
    CHECK(info.slot_index == 3);
    CHECK_FALSE(efw_sdk().get_wheel_info_by_index(4, info));
    fz::efw().script("EFWGetProperty", {EFW_ERROR_GENERAL_ERROR});
    REQUIRE(efw_sdk().get_wheel_info_by_index(0, info));
    CHECK(info.wheel_id == 3);
    CHECK(info.name.empty());
    CHECK(info.slot_count == 0);
    CHECK(info.slot_index == 0);
    fz::reset();
}

TEST_CASE("ZWO C API EFW - every wheel call passes its values through", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& unit = add_unit(fz::efw().units, 2, "EFW", 7, 0xD0);
    unit.hardware_error = 5;
    unit.firmware[0] = 2;
    unit.firmware[1] = 0;
    unit.firmware[2] = 7;
    auto& sdk = efw_sdk();
    const auto candidate = sdk.open_wheel_candidate(2);
    REQUIRE(candidate.has_value());
    CHECK(candidate->serial == "d0d1d2d3d4d5d6d7");
    EfwLink link(sdk, 2);
    sdk.close_wheel_link(2, candidate->link);

    link.in([&] {
        CHECK(sdk.get_position(2) == 0);
        sdk.set_position(2, 4);
        CHECK(sdk.get_position(2) == -1);  // moving
        unit.moving = false;
        CHECK(sdk.get_position(2) == 4);
        CHECK_FALSE(sdk.get_unidirectional(2));
        sdk.set_unidirectional(2, true);
        CHECK(sdk.get_unidirectional(2));
        sdk.calibrate(2);
        CHECK(unit.moving);
        unit.moving = false;
        CHECK(sdk.get_hardware_error_code(2) == 5);
        CHECK(sdk.get_serial_number(2) == "d0d1d2d3d4d5d6d7");
        CHECK(sdk.get_firmware_version(2) == "2.0.7");
    });
    std::string message;
    CHECK(link.code([&] { sdk.set_position(2, 7); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "EFWSetPosition: EFW_ERROR_INVALID_VALUE");

    CHECK(sdk.get_sdk_version() == "1, 0, 0");
    fz::efw().sdk_version = nullptr;
    CHECK(sdk.get_sdk_version() == "unknown");
}

// ---- CAA: ZWOCAASDKWrapper --------------------------------------------------------------------------------------

TEST_CASE("ZWO C API CAA - every CAA error code reaches the client with its name and Alpaca code", "[zwo][zwo-c-api]") {
    fz::reset();
    add_unit(fz::caa().units, 1, "CAA", 360, 0x01);
    check_codes<CaaLink>(caa_sdk(), fz::caa(), 1, "CAAStop", caa_codes(), [](ZWOCAASDKWrapper& sdk) { sdk.stop(1); });
    CHECK_FALSE(fz::caa().units[0].open);

    std::string message;
    CHECK(error_code_of([] { caa_sdk().open_rotator_link(2); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "CAAOpen: CAA_ERROR_INVALID_ID");
    fz::caa().script("CAAClose", {CAA_ERROR_GENERAL_ERROR});
    auto opened = caa_sdk().open_rotator_link(1);
    CHECK(error_code_of([&] { caa_sdk().close_rotator_link(1, opened.link); }, &message) ==
          AlpacaError::DriverException);
    CHECK(message == "CAAClose: CAA_ERROR_GENERAL_ERROR");
    CHECK(CAAClose(1) == CAA_SUCCESS);
    fz::reset();
}

TEST_CASE("ZWO C API CAA - enumeration and lookups by id and by slot", "[zwo][zwo-c-api]") {
    fz::reset();
    fz::caa().units.reserve(3);
    add_unit(fz::caa().units, 4, "CAA", 360, 0x01);
    add_unit(fz::caa().units, 6, "CAA M54", 270, 0x02);
    add_unit(fz::caa().units, 8, "CAA M68", 180, 0x03);
    fz::caa().script("CAAGetProperty", {fz::kPass, CAA_ERROR_GENERAL_ERROR});
    auto rotators = caa_sdk().enumerate_rotators();
    REQUIRE(rotators.size() == 2);
    CHECK(rotators[0].rotator_id == 4);
    CHECK(rotators[0].name == "CAA");
    CHECK(rotators[0].max_degree == 360.0);
    CHECK(rotators[0].slot_index == 0);
    CHECK(rotators[1].rotator_id == 8);
    CHECK(rotators[1].slot_index == 2);

    alpacacore::vendor::zwo::ZWOCAARotatorInfo info;
    REQUIRE(caa_sdk().get_rotator_info_by_id(6, info));
    CHECK(info.name == "CAA M54");
    CHECK(info.max_degree == 270.0);
    CHECK_FALSE(caa_sdk().get_rotator_info_by_id(5, info));
    REQUIRE(caa_sdk().get_rotator_info_by_index(2, info));
    CHECK(info.rotator_id == 8);
    CHECK(info.slot_index == 2);
    CHECK_FALSE(caa_sdk().get_rotator_info_by_index(3, info));
    fz::caa().script("CAAGetProperty", {CAA_ERROR_GENERAL_ERROR});
    REQUIRE(caa_sdk().get_rotator_info_by_index(1, info));
    CHECK(info.rotator_id == 6);
    CHECK(info.name.empty());
    CHECK(info.max_degree == 0.0);
    CHECK(info.slot_index == 1);
    fz::reset();
}

TEST_CASE("ZWO C API CAA - every rotator call passes its values through", "[zwo][zwo-c-api]") {
    fz::reset();
    auto& unit = add_unit(fz::caa().units, 2, "CAA", 360, 0xE0);
    fz::put_text(unit.type.type, "CAA-M54");
    unit.degree = 12.5F;
    unit.max_degree = 350.0F;
    unit.firmware[0] = 1;
    unit.firmware[1] = 5;
    unit.firmware[2] = 9;
    auto& sdk = caa_sdk();
    const auto candidate = sdk.open_rotator_candidate(2);
    REQUIRE(candidate.has_value());
    CHECK(candidate->serial == "e0e1e2e3e4e5e6e7");
    CaaLink link(sdk, 2);
    sdk.close_rotator_link(2, candidate->link);

    link.in([&] {
        CHECK(sdk.get_degree(2) == 12.5);
        CHECK_FALSE(sdk.get_motion_status(2).is_moving);
        sdk.move_relative(2, 10.0);
        CHECK(sdk.get_motion_status(2).is_moving);
        sdk.stop(2);
        sdk.move_absolute(2, 90.0);
        sdk.stop(2);
        sdk.move_mechanical(2, 180.0);
        sdk.stop(2);
        sdk.sync_degree(2, 45.0);
        CHECK(sdk.get_degree(2) == 45.0);
        CHECK(sdk.get_max_degree(2) == 350.0);
        CHECK(sdk.get_temperature(2) == 18.0);
        CHECK_FALSE(sdk.get_reverse(2));
        sdk.set_reverse(2, true);
        CHECK(sdk.get_reverse(2));
        CHECK(sdk.get_serial_number(2) == "e0e1e2e3e4e5e6e7");
        CHECK(sdk.get_firmware_version(2) == "1.5.9");
        CHECK(sdk.get_rotator_type(2) == "CAA-M54");
    });
    unit.hand_control = true;
    link.in([&] { CHECK(sdk.get_motion_status(2).hand_control); });
    std::string message;
    CHECK(link.code([&] { sdk.get_temperature(2); }, &message) == AlpacaError::DriverException);
    CHECK(message == "CAAGetTemp: CAA_ERROR_GENERAL_ERROR");
    CHECK(link.code([&] { sdk.move_absolute(2, 400.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "CAAMoveTo: CAA_ERROR_OUT_RANGE");

    CHECK(sdk.get_sdk_version() == "1, 0, 0");
    fz::caa().sdk_version = nullptr;
    CHECK(sdk.get_sdk_version() == "unknown");
}

TEST_CASE("ZWO C API accessories - unterminated EAF, EFW and CAA names and the CAA type are read to their array size",
          "[zwo][zwo-c-api]") {
    fz::reset();
    add_unit(fz::eaf().units, 1, std::string(64, 'F'), 5000, 0x01);
    add_unit(fz::efw().units, 1, std::string(64, 'W'), 7, 0x01);
    auto& rotator = add_unit(fz::caa().units, 1, std::string(64, 'R'), 360, 0x01);
    fz::put_text(rotator.type.type, std::string(16, 'T'));

    const auto focusers = eaf_sdk().enumerate_focusers();
    REQUIRE(focusers.size() == 1);
    CHECK(focusers[0].name == std::string(64, 'F'));
    {
        EfwLink wheel(efw_sdk(), 1);  // open, so slotNum (the field after Name) is not 0
        alpacacore::vendor::zwo::ZWOEFWInfo info;
        REQUIRE(efw_sdk().get_wheel_info_by_id(1, info));
        CHECK(info.name == std::string(64, 'W'));
    }
    const auto rotators = caa_sdk().enumerate_rotators();
    REQUIRE(rotators.size() == 1);
    CHECK(rotators[0].name == std::string(64, 'R'));

    CaaLink link(caa_sdk(), 1);
    std::string type;
    link.in([&] { type = caa_sdk().get_rotator_type(1); });
    CHECK(type == std::string(16, 'T'));
}

TEST_CASE("ZWO C API - the setup list reports each camera slot and marks only cameras with a dew heater",
          "[zwo][switch][c-api]") {
    fz::reset();
    add_camera(17, "ASI120MM Mini", 0x10);
    auto& cooled = add_camera(42, "ASI2600MM Pro", 0x20);
    cooled.controls.push_back(make_caps(ASI_ANTI_DEW_HEATER, "Anti-dew heater", 0, 100, 0));
    auto cameras = alpacacore::vendor::zwo::list_zwo_dew_heater_cameras();
    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].index == 0);
    CHECK(cameras[0].name == "ASI120MM Mini");
    CHECK_FALSE(cameras[0].has_thermal);
    CHECK(cameras[1].index == 1);
    CHECK(cameras[1].name == "ASI2600MM Pro");
    CHECK(cameras[1].serial == "2021222324252627");
    CHECK(cameras[1].has_thermal);
    CHECK(fz::asi().count("ASICloseCamera") == 2);
    CHECK_NOTHROW(fz::reset());
}

TEST_CASE("ZWO C API - an id-bound dew heater sends its selected camera the requested heater value",
          "[zwo][switch][c-api]") {
    fz::reset();
    auto& camera = add_camera(42, "ASI2600MM Pro", 0x20);
    camera.controls.push_back(make_caps(ASI_ANTI_DEW_HEATER, "Anti-dew heater", 0, 100, 0));
    auto heater = alpacacore::vendor::zwo::create_zwo_dew_heater_switch(6, 42);
    REQUIRE(heater->get_device_number() == 6);
    heater->set_connected(true);
    heater->set_switch_value(0, 63);
    CHECK(camera.values.at(ASI_ANTI_DEW_HEATER) == 63);
    CHECK(heater->get_switch_value(0) == 63);
    heater->set_connected(false);
    CHECK_NOTHROW(fz::reset());
}

TEST_CASE("ZWO C API - camera setup trims its model filter and preserves the matching SDK slot",
          "[zwo][camera][c-api]") {
    fz::reset();
    add_camera(17, "ASI120MM Mini", 0x10);
    add_camera(42, "ASI2600MM Pro", 0x20);
    // The SDK right-pads its model names. A leading space is significant and must not open either camera.
    const auto different = alpacacore::vendor::zwo::enumerate_zwo_cameras(" ASI2600MM Pro");
    REQUIRE(different.size() == 2);
    CHECK(different[0].serial.empty());
    CHECK(different[1].serial.empty());
    CHECK(fz::asi().count("ASIOpenCamera") == 0);
    const auto found = alpacacore::vendor::zwo::enumerate_zwo_cameras("ASI2600MM Pro  ");
    REQUIRE(found.size() == 2);
    CHECK(found[0].index == 0);
    CHECK(found[0].camera_id == 17);
    CHECK(found[0].serial.empty());
    CHECK(found[1].index == 1);
    CHECK(found[1].camera_id == 42);
    CHECK(found[1].serial == "2021222324252627");
    CHECK(fz::asi().count("ASICloseCamera") == 1);
    CHECK_NOTHROW(fz::reset());
}

TEST_CASE("ZWO C API - the camera index factory binds the requested SDK slot independently of the device number",
          "[zwo][camera][c-api]") {
    fz::reset();
    add_camera(17, "ASI120MM Mini", 0x10);
    auto& selected = add_camera(42, "ASI2600MM Pro", 0x20);
    selected.controls.push_back(make_caps(ASI_EXPOSURE, "Exposure", 1, 1000000, 10000));
    selected.controls.push_back(make_caps(ASI_GAIN, "Gain", 0, 100, 0));
    auto driver = alpacacore::vendor::zwo::create_zwo_camera_by_index(6, 1, camera_sdk());
    driver->set_connected(true);
    CHECK(driver->get_device_number() == 6);
    CHECK(driver->get_name() == "ZWO ASI2600MM Pro");
    fz::asi().script("ASIGetControlValue", {ASI_ERROR_TIMEOUT});
    std::string reason;
    CHECK(error_code_of([&] { (void)driver->get_gain(); }, &reason) == AlpacaError::DriverException);
    CHECK(reason == "Failed to get control value");
    driver->set_connected(false);
    fz::asi().script("ASIGetCameraProperty", {fz::kPass, ASI_ERROR_TIMEOUT});
    CHECK(error_code_of([&] { driver->set_connected(true); }, &reason) == AlpacaError::NotConnected);
    CHECK(reason.find("slot 1 (ASI_ERROR_TIMEOUT)") != std::string::npos);
    CHECK_NOTHROW(fz::reset());
}

TEST_CASE("ZWO C API - an ASI property timeout after discovery leaves the camera connected without sensor geometry",
          "[zwo][camera][c-api]") {
    fz::reset();
    auto& camera = add_camera(42, "ASI2600MM Pro", 0x20);
    camera.controls.push_back(make_caps(ASI_EXPOSURE, "Exposure", 1, 1000000, 10000));
    auto driver = alpacacore::vendor::zwo::create_zwo_camera_by_index(6, 0);
    // Discovery sees the camera. The by-id refresh after its open cannot read that same SDK slot.
    fz::asi().script("ASIGetCameraProperty", {fz::kPass, ASI_ERROR_TIMEOUT});
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_camera_x_size() == 0);
    CHECK(driver->get_camera_y_size() == 0);
    CHECK(driver->get_sensor_name().empty());
    CHECK(driver->get_max_adu() == 0);
    CHECK(fz::asi().count("ASISetROIFormat") == 0);
    CHECK(error_code_of([&] { driver->start_exposure(0.01, true); }) == AlpacaError::InvalidValue);
    CHECK(fz::asi().count("ASIStartExposure") == 0);
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_camera_x_size() == 64);
    CHECK(driver->get_camera_y_size() == 32);
    CHECK(fz::asi().count("ASISetROIFormat") == 1);
    driver->set_connected(false);
    CHECK_NOTHROW(fz::reset());
}

namespace {

// One wrapper call and the C function it must report the failure of.
template <class Sdk>
struct Failing {
    const char* fn;
    std::function<void(Sdk&)> call;
};

// Scripts @p code on each call's C function in turn and checks that the call throws @p alpaca with the function's
// name and @p code_name in its message.
template <class LinkT, class Sdk, class State>
void check_each_call_fails(LinkT& link, Sdk& sdk, State& state, int code, const std::string& code_name, int alpaca,
                           const std::vector<Failing<Sdk>>& calls) {
    for (const auto& c : calls) {
        INFO(c.fn);
        state.script(c.fn, {code});
        std::string message;
        CHECK(link.code([&] { c.call(sdk); }, &message) == alpaca);
        CHECK(message == std::string(c.fn) + ": " + code_name);
        CHECK(state.scripted[c.fn].empty());  // the call reached the SDK
    }
}

}  // namespace

TEST_CASE("ZWO C API camera - every per-device call reports its own SDK failure", "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    auto& camera = add_camera(3, "ZWO ASI533MC Pro", 0x01);
    camera.controls.push_back(ASI_CONTROL_CAPS{});
    CameraLink link(camera_sdk(), 3);
    std::vector<std::uint8_t> buffer(8);
    long value = 0;
    bool is_auto = false;
    using Sdk = ZWOSDKWrapper;
    check_each_call_fails<CameraLink, Sdk>(
        link, camera_sdk(), fz::asi(), ASI_ERROR_TIMEOUT, "ASI_ERROR_TIMEOUT", AlpacaError::DriverException,
        {
            {"ASIGetSerialNumber", [](Sdk& sdk) { sdk.get_serial_number(3); }},
            {"ASIGetNumOfControls", [](Sdk& sdk) { sdk.get_control_caps(3); }},
            {"ASIGetControlCaps", [](Sdk& sdk) { sdk.get_control_caps(3); }},
            {"ASISetControlValue", [](Sdk& sdk) { sdk.set_control_value(3, ZWOControlType::Gain, 1, false); }},
            {"ASIGetROIFormat", [](Sdk& sdk) { sdk.get_roi_format(3); }},
            {"ASISetROIFormat", [](Sdk& sdk) { sdk.set_roi_format(3, 64, 32, 1, ZWOImageType::Raw8); }},
            {"ASIGetStartPos", [](Sdk& sdk) { sdk.get_start_pos(3); }},
            {"ASISetStartPos", [](Sdk& sdk) { sdk.set_start_pos(3, 0, 0); }},
            {"ASIStartExposure", [](Sdk& sdk) { sdk.start_exposure(3, false); }},
            {"ASIStopExposure", [](Sdk& sdk) { sdk.stop_exposure(3); }},
            {"ASIGetExpStatus", [](Sdk& sdk) { sdk.get_exposure_status(3); }},
            {"ASIGetDataAfterExp", [&](Sdk& sdk) { sdk.get_data_after_exposure(3, buffer.data(), 8); }},
            {"ASIPulseGuideOn", [](Sdk& sdk) { sdk.pulse_guide_on(3, ZWOGuideDirection::East); }},
            {"ASIPulseGuideOff", [](Sdk& sdk) { sdk.pulse_guide_off(3, ZWOGuideDirection::East); }},
        });
    // A removal code from the value read throws; any other refusal is "not readable".
    fz::asi().script("ASIGetControlValue", {ASI_ERROR_CAMERA_CLOSED});
    std::string message;
    CHECK(link.code([&] { camera_sdk().get_control_value(3, ZWOControlType::Gain, value, is_auto); }, &message) ==
          AlpacaError::NotConnected);
    CHECK(message == "ASIGetControlValue: ASI_ERROR_CAMERA_CLOSED");
    CHECK_FALSE(camera.open);
}

TEST_CASE("ZWO C API camera - a refused control read on an unlisted camera stays not readable without a rescan",
          "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    auto& camera = add_camera(4, "ZWO ASI2600MM Pro", 0x01);
    camera.controls.push_back(ASI_CONTROL_CAPS{});  // ASI_GAIN
    CameraLink link(camera_sdk(), 4);
    long value = 0;
    bool is_auto = false;
    bool readable = false;
    fz::asi().calls.clear();
    link.in([&] { readable = camera_sdk().get_control_value(4, ZWOControlType::Gain, value, is_auto); });
    CHECK(readable);
    CHECK(fz::asi().count("ASIGetNumOfConnectedCameras") == 0);  // a read that succeeded is never checked

    // Only a generic code asks the enumeration: a named refusal is "not readable" even on a camera no longer listed.
    camera.listed = false;
    fz::asi().script("ASIGetControlValue", {ASI_ERROR_INVALID_CONTROL_TYPE});
    readable = true;
    CHECK(link.code([&] { readable = camera_sdk().get_control_value(4, ZWOControlType::Gain, value, is_auto); }) == 0);
    CHECK_FALSE(readable);
    CHECK(camera.open);
    CHECK(fz::asi().count("ASIGetNumOfConnectedCameras") == 0);
    camera.listed = true;
}

TEST_CASE("ZWO C API camera - a lookup by id reads only the slots the SDK counts", "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    fz::asi().cameras.reserve(2);
    add_camera(4, "ZWO ASI183MM", 0x01);
    add_camera(6, "ZWO ASI533MC", 0x02);
    alpacacore::vendor::zwo::ZWOCameraInfo info;

    fz::asi().script("ASIGetNumOfConnectedCameras", {1});
    CHECK_FALSE(camera_sdk().get_camera_info_by_id(6, info));  // slot 1 is past the count
    fz::asi().script("ASIGetNumOfConnectedCameras", {0});
    CHECK_FALSE(camera_sdk().get_camera_info_by_id(4, info));
    fz::asi().calls.clear();
    REQUIRE(camera_sdk().get_camera_info_by_id(6, info));
    CHECK(info.slot_index == 1);
    CHECK(fz::asi().count("ASIGetCameraProperty") == 2);
}

TEST_CASE("ZWO C API accessories - every per-device call reports its own SDK failure", "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    add_unit(fz::eaf().units, 1, "EAF", 10000, 0x01);
    add_unit(fz::efw().units, 1, "EFW", 7, 0x01);
    add_unit(fz::caa().units, 1, "CAA", 360, 0x01);
    {
        EafLink link(eaf_sdk(), 1);
        using Sdk = ZWOEAFSDKWrapper;
        check_each_call_fails<EafLink, Sdk>(
            link, eaf_sdk(), fz::eaf(), EAF_ERROR_GENERAL_ERROR, "EAF_ERROR_GENERAL_ERROR",
            AlpacaError::DriverException,
            {
                {"EAFGetSerialNumber", [](Sdk& sdk) { sdk.get_serial_number(1); }},
                {"EAFIsMoving", [](Sdk& sdk) { sdk.is_moving(1); }},
                {"EAFGetPosition", [](Sdk& sdk) { sdk.get_position(1); }},
                {"EAFMove", [](Sdk& sdk) { sdk.move(1, 100); }},
                {"EAFStop", [](Sdk& sdk) { sdk.stop(1); }},
                {"EAFResetPostion", [](Sdk& sdk) { sdk.reset_position(1, 5); }},
                {"EAFGetMaxStep", [](Sdk& sdk) { sdk.get_max_step(1); }},
                {"EAFSetMaxStep", [](Sdk& sdk) { sdk.set_max_step(1, 9000); }},
                {"EAFStepRange", [](Sdk& sdk) { sdk.get_step_range(1); }},
                {"EAFGetTemp", [](Sdk& sdk) { sdk.get_temperature(1); }},
                {"EAFGetFirmwareVersion", [](Sdk& sdk) { sdk.get_firmware_version(1); }},
                {"EAFGetType", [](Sdk& sdk) { sdk.get_type(1); }},
            });
    }
    {
        EfwLink link(efw_sdk(), 1);
        using Sdk = ZWOEFWSDKWrapper;
        check_each_call_fails<EfwLink, Sdk>(
            link, efw_sdk(), fz::efw(), EFW_ERROR_GENERAL_ERROR, "EFW_ERROR_GENERAL_ERROR",
            AlpacaError::DriverException,
            {
                {"EFWGetSerialNumber", [](Sdk& sdk) { sdk.get_serial_number(1); }},
                {"EFWGetPosition", [](Sdk& sdk) { sdk.get_position(1); }},
                {"EFWSetPosition", [](Sdk& sdk) { sdk.set_position(1, 2); }},
                {"EFWSetDirection", [](Sdk& sdk) { sdk.set_unidirectional(1, true); }},
                {"EFWGetDirection", [](Sdk& sdk) { sdk.get_unidirectional(1); }},
                {"EFWCalibrate", [](Sdk& sdk) { sdk.calibrate(1); }},
                {"EFWGetHWErrorCode", [](Sdk& sdk) { sdk.get_hardware_error_code(1); }},
                {"EFWGetFirmwareVersion", [](Sdk& sdk) { sdk.get_firmware_version(1); }},
            });
    }
    {
        CaaLink link(caa_sdk(), 1);
        using Sdk = ZWOCAASDKWrapper;
        check_each_call_fails<CaaLink, Sdk>(
            link, caa_sdk(), fz::caa(), CAA_ERROR_GENERAL_ERROR, "CAA_ERROR_GENERAL_ERROR",
            AlpacaError::DriverException,
            {
                {"CAAGetSerialNumber", [](Sdk& sdk) { sdk.get_serial_number(1); }},
                {"CAAIsMoving", [](Sdk& sdk) { sdk.get_motion_status(1); }},
                {"CAAGetDegree", [](Sdk& sdk) { sdk.get_degree(1); }},
                {"CAAMove", [](Sdk& sdk) { sdk.move_relative(1, 5.0); }},
                {"CAAMoveTo", [](Sdk& sdk) { sdk.move_absolute(1, 5.0); }},
                {"CAAMoveToMechanical", [](Sdk& sdk) { sdk.move_mechanical(1, 5.0); }},
                {"CAAStop", [](Sdk& sdk) { sdk.stop(1); }},
                {"CAACurDegree", [](Sdk& sdk) { sdk.sync_degree(1, 5.0); }},
                {"CAAGetMaxDegree", [](Sdk& sdk) { sdk.get_max_degree(1); }},
                {"CAAGetTemp", [](Sdk& sdk) { sdk.get_temperature(1); }},
                {"CAAGetReverse", [](Sdk& sdk) { sdk.get_reverse(1); }},
                {"CAASetReverse", [](Sdk& sdk) { sdk.set_reverse(1, true); }},
                {"CAAGetFirmwareVersion", [](Sdk& sdk) { sdk.get_firmware_version(1); }},
                {"CAAGetType", [](Sdk& sdk) { sdk.get_rotator_type(1); }},
            });
    }
    CHECK_FALSE(fz::eaf().units[0].open);
    CHECK_FALSE(fz::efw().units[0].open);
    CHECK_FALSE(fz::caa().units[0].open);
}

TEST_CASE("ZWO C API accessories - a unit that reports no serial opens with none, and its serial read fails",
          "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    add_unit(fz::eaf().units, 1, "EAF", 10000, 0x01).has_serial = false;
    add_unit(fz::efw().units, 1, "EFW", 7, 0x01).has_serial = false;
    add_unit(fz::caa().units, 1, "CAA", 360, 0x01).has_serial = false;
    std::string message;
    {
        EafLink link(eaf_sdk(), 1);
        CHECK(link.opened.serial.empty());
        CHECK(link.code([] { eaf_sdk().get_serial_number(1); }, &message) == AlpacaError::NotImplemented);
        CHECK(message == "EAFGetSerialNumber: EAF_ERROR_NOT_SUPPORTED");
    }
    {
        EfwLink link(efw_sdk(), 1);
        CHECK(link.opened.serial.empty());
        CHECK(link.code([] { efw_sdk().get_serial_number(1); }, &message) == AlpacaError::NotImplemented);
        CHECK(message == "EFWGetSerialNumber: EFW_ERROR_NOT_SUPPORTED");
    }
    {
        CaaLink link(caa_sdk(), 1);
        CHECK(link.opened.serial.empty());
        CHECK(link.code([] { caa_sdk().get_serial_number(1); }, &message) == AlpacaError::NotImplemented);
        CHECK(message == "CAAGetSerialNumber: CAA_ERROR_NOT_SUPPORTED");
    }
}

TEST_CASE("ZWO C API accessories - a lookup by slot keeps the unit's name and size", "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    fz::eaf().units.reserve(2);
    fz::caa().units.reserve(2);
    fz::efw().units.reserve(2);
    add_unit(fz::eaf().units, 4, "EAF", 5000, 0x01);
    add_unit(fz::eaf().units, 6, "EAF N", 6000, 0x02);
    add_unit(fz::caa().units, 4, "CAA", 360, 0x01);
    add_unit(fz::caa().units, 6, "CAA M54", 270, 0x02);
    add_unit(fz::efw().units, 4, "EFW", 5, 0x01);
    add_unit(fz::efw().units, 6, "EFW 7", 7, 0x02);

    alpacacore::vendor::zwo::ZWOEAFFocuserInfo focuser;
    REQUIRE(eaf_sdk().get_focuser_info_by_index(1, focuser));
    CHECK(focuser.focuser_id == 6);
    CHECK(focuser.name == "EAF N");
    CHECK(focuser.max_step == 6000);
    CHECK(focuser.slot_index == 1);

    alpacacore::vendor::zwo::ZWOCAARotatorInfo rotator;
    REQUIRE(caa_sdk().get_rotator_info_by_index(1, rotator));
    CHECK(rotator.rotator_id == 6);
    CHECK(rotator.name == "CAA M54");
    CHECK(rotator.max_degree == 270.0);
    CHECK(rotator.slot_index == 1);

    EfwLink link(efw_sdk(), 6);  // open, so slotNum is not 0
    alpacacore::vendor::zwo::ZWOEFWInfo wheel;
    REQUIRE(efw_sdk().get_wheel_info_by_index(1, wheel));
    CHECK(wheel.wheel_id == 6);
    CHECK(wheel.name == "EFW 7");
    CHECK(wheel.slot_count == 7);
    CHECK(wheel.slot_index == 1);
}

TEST_CASE("ZWO C API CAA - a mechanical move reaches the SDK with its angle", "[zwo][zwo-c-api][mutation]") {
    fz::reset();
    auto& unit = add_unit(fz::caa().units, 2, "CAA", 360, 0x01);
    CaaLink link(caa_sdk(), 2);
    fz::caa().calls.clear();
    link.in([] { caa_sdk().move_mechanical(2, 180.0); });
    CHECK(fz::caa().count("CAAMoveToMechanical") == 1);
    CHECK(unit.moving);
    link.in([] { caa_sdk().stop(2); });
    std::string message;
    CHECK(link.code([] { caa_sdk().move_mechanical(2, 400.0); }, &message) == AlpacaError::InvalidValue);
    CHECK(message == "CAAMoveToMechanical: CAA_ERROR_OUT_RANGE");
}
