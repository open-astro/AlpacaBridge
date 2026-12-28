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

// The ToupTek SDK wrapper (ToupcamFamilySDK over the Toupcam_* traits of touptek_sdk_wrapper.cpp) over the fake C API
// of fake_toupcam_c_api.h (issue #2903), and the fake's own cases. The driver cases replace the wrapper whole with
// FakeToupTekSDK, so these and test_altair_c_api_wrappers.cpp are the only cases that run the binding through a
// brand's production traits. Built into alpacacore_touptek_c_api_tests, which links no vendor library.

#include <alpacacore/catalog/device_catalog.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>
#include <toupcam.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "../src/catalog/builtin_descriptors.h"
#include "../src/vendors/touptek/toupcam_family_sdk.h"
#include "catch2_compat.h"
#include "fake_toupcam_c_api.h"
#include "toupcam_family_c_api_cases.h"

namespace {

namespace cases = alpacacore::test::toupcam_family_cases;
namespace fake = alpacacore::test::fake_toupcam_c;
using alpacacore::vendor::touptek::ToupTekSDK;
using alpacacore::vendor::touptek::ToupTekSDKWrapper;

struct ToupcamBrand {
    static constexpr const char* kPrefix = "Toupcam";
    static ToupTekSDK& sdk() { return ToupTekSDKWrapper::instance(); }
#define TOUPCAM_BRAND_CONSTANT(name) static constexpr auto name = TOUPCAM_##name;
    ALPACACORE_TOUPCAM_FAMILY_CONSTANTS(TOUPCAM_BRAND_CONSTANT)
#undef TOUPCAM_BRAND_CONSTANT
};

HToupcam raw(int slot) { return static_cast<HToupcam>(fake::handle(slot)); }

}  // namespace

TEST_CASE("FakeToupcamCApi - a per-device call needs an open listed unit, and a scripted code wins",
          "[touptek][fake-toupcam-c]") {
    fake::reset();
    auto& unit = cases::add_unit("Cam", "id-a", TOUPCAM_FLAG_MONO);
    int value = 0;
    CHECK(Toupcam_get_Option(raw(5), TOUPCAM_OPTION_FAN, &value) == fake::kE_INVALIDARG);  // never handed out
    CHECK(Toupcam_get_Option(raw(0), TOUPCAM_OPTION_FAN, &value) == fake::kE_INVALIDARG);  // not open
    const HToupcam h = Toupcam_Open("id-a");
    REQUIRE(h == raw(0));
    CHECK(Toupcam_Open("id-a") == nullptr);  // one handle per device
    CHECK(Toupcam_Open("id-none") == nullptr);
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kE_NOTIMPL);  // the unit has no fan
    unit.options[TOUPCAM_OPTION_FAN] = 2;
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kS_OK);
    CHECK(value == 2);
    CHECK(fake::lib().last("get_Option").a == TOUPCAM_OPTION_FAN);

    fake::lib().script("get_Option", {fake::kPass, fake::kE_UNEXPECTED});
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kS_OK);
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kE_UNEXPECTED);
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kS_OK);

    unit.listed = false;  // pulled
    CHECK(Toupcam_get_Option(h, TOUPCAM_OPTION_FAN, &value) == fake::kE_GEN_FAILURE);
    CHECK(Toupcam_EnumV2(nullptr) == 0);
    Toupcam_Close(h);
    CHECK(fake::lib().stray_closes == 0);
    Toupcam_Close(h);
    CHECK(fake::lib().stray_closes == 1);
}

TEST_CASE("FakeToupcamCApi - reset refuses a unit a case left open", "[touptek][fake-toupcam-c]") {
    fake::reset();
    cases::add_unit("Cam", "id-a", TOUPCAM_FLAG_MONO);
    const HToupcam h = Toupcam_Open("id-a");
    REQUIRE(h != nullptr);
    CHECK_THROWS_AS(fake::reset(), std::logic_error);
    Toupcam_Close(h);
    CHECK_NOTHROW(fake::reset());
}

TEST_CASE("Toupcam C API - every SDK error code reaches the client with its name and Alpaca code",
          "[touptek][touptek-c-api]") {
    cases::every_error_code_reaches_the_client<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - enumeration converts every field and keeps cameras, focusers and wheels apart",
          "[touptek][touptek-c-api]") {
    cases::enumeration_converts_every_field<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - unterminated names, ids and serial numbers are read to their array size",
          "[touptek][touptek-c-api]") {
    cases::unterminated_texts_are_read_to_their_array_size<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - one SDK open serves every holder on an id, and the last close closes it",
          "[touptek][touptek-c-api]") {
    cases::one_open_serves_every_holder<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - an allocation failure after the SDK open closes the handle it opened",
          "[touptek][touptek-c-api]") {
    cases::an_allocation_failure_after_open_closes_the_handle<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - pull mode, trigger, stop and pull_image pass every value through",
          "[touptek][touptek-c-api]") {
    cases::streaming_passes_every_value_through<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - exposure, gain, ROI, frame size and raw format pass every value through",
          "[touptek][touptek-c-api]") {
    cases::exposure_gain_roi_and_format_pass_through<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - each option accessor uses its own SDK option, and the black level maximum its bit depth",
          "[touptek][touptek-c-api]") {
    cases::each_option_accessor_uses_its_own_option<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - temperature, serial, version texts, pixel size and SDK version, and their refusals",
          "[touptek][touptek-c-api]") {
    cases::metadata_reads_and_their_refusals<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - the serial number is read once per open", "[touptek][touptek-c-api]") {
    cases::serial_is_read_once_per_open<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - ST4 pulse guide sends its direction, and the guide state reads S_OK as guiding",
          "[touptek][touptek-c-api]") {
    cases::st4_guide_and_its_state<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - AAF writes, reads and range queries pass their action and value",
          "[touptek][touptek-c-api]") {
    cases::aaf_calls_pass_action_and_value<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - a pulled AAF reads 0 with success and only the device check fails",
          "[touptek][touptek-c-api]") {
    cases::device_check_fails_on_a_pulled_unit<ToupcamBrand>();
}

TEST_CASE("Toupcam C API - filter wheel slot count, home and position use the wheel options",
          "[touptek][touptek-c-api]") {
    cases::filter_wheel_slot_home_and_position<ToupcamBrand>();
}

// SDK 62 gave ToupTek's CAA its own flag (#4119). A CAA that EnumV2 lists first must not take camera index 0.
TEST_CASE("Toupcam C API - a CAA is not listed as a camera, a focuser or a wheel", "[touptek][touptek-c-api]") {
    fake::reset();
    cases::add_unit("ToupTek CAA", "id-caa", TOUPCAM_FLAG_CAA);
    cases::add_unit("ToupTek ATR2600M", "id-cam", TOUPCAM_FLAG_MONO);
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();

    const auto cameras = sdk.enumerate_cameras();
    REQUIRE(cameras.size() == 1);
    CHECK(cameras[0].index == 0);
    CHECK(cameras[0].id == "id-cam");
    CHECK(sdk.enumerate_focusers().empty());
    CHECK(sdk.enumerate_filter_wheels().empty());
}

// attachedcameras?vendor=touptek (#2313): the lister reads Toupcam_EnumV2 only, so it lists a camera another holder
// has open and exposing without a Toupcam_Open and without disturbing it. Name is the displayname; the serial needs
// an open handle, so it stays empty. A unit with no model block is skipped and does not hide the camera after it.
TEST_CASE("Toupcam C API - the camera lister lists every camera by displayname and opens none",
          "[touptek][touptek-c-api]") {
    fake::reset();
    auto& held = cases::add_unit("ToupTek G3M715C", "id-a", TOUPCAM_FLAG_MONO);
    cases::add_unit("ToupTek AAF", "id-f", TOUPCAM_FLAG_AUTOFOCUSER);  // not a camera
    cases::add_unit("Unreadable", "id-x", TOUPCAM_FLAG_MONO).has_model = false;
    cases::add_unit("ToupTek ATR3CMOS26000KMA", "id-b", TOUPCAM_FLAG_MONO);
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_touptek_camera_lister(catalog, sdk);

    cases::Held cam(sdk, "id-a");  // a connected camera, exposing
    int ctx = 0;
    sdk.start_pull_mode(cam.h, &cases::count_event, &ctx);
    sdk.trigger(cam.h, 1);
    const std::size_t opens = fake::lib().count("Open");
    const std::size_t calls = fake::lib().calls.size();

    const auto cameras = catalog.list_cameras("touptek");
    REQUIRE(cameras.has_value());
    REQUIRE(cameras->size() == 2);
    CHECK((*cameras)[0].index == 0);
    CHECK((*cameras)[0].name == "ToupTek G3M715C");
    CHECK((*cameras)[0].serial.empty());
    CHECK((*cameras)[1].index == 1);
    CHECK((*cameras)[1].name == "ToupTek ATR3CMOS26000KMA");
    CHECK((*cameras)[1].serial.empty());

    CHECK(fake::lib().count("Open") == opens);
    REQUIRE(fake::lib().calls.size() == calls + 1);  // the listing made one SDK call
    CHECK(fake::lib().calls.back().fn == "EnumV2");
    CHECK(held.open);
    CHECK(held.streaming);
    sdk.stop(cam.h);
}

// #4138: the serial of a camera a driver has open comes from the value the wrapper kept, so the listing still opens
// nothing and makes one SDK call. A closed camera, and a serial that names no camera, are listed without one.
TEST_CASE("Toupcam C API - the camera lister gives the serial of an open camera without an SDK read",
          "[touptek][touptek-c-api]") {
    fake::reset();
    cases::add_unit("ATR2600M", "id-a", TOUPCAM_FLAG_MONO).serial = "TP2026";
    cases::add_unit("ATR2600M", "id-b", TOUPCAM_FLAG_MONO).serial = "TP2027";
    cases::add_unit("G3M662C", "id-c", TOUPCAM_FLAG_MONO).serial = "0000";
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();
    alpacacore::catalog::DeviceCatalog catalog;
    alpacacore::catalog::register_touptek_camera_lister(catalog, sdk);
    const auto serials = [&catalog] {
        std::vector<std::string> found;
        const auto cameras = catalog.list_cameras("touptek");
        REQUIRE(cameras.has_value());
        for (const auto& camera : *cameras) {
            CHECK(camera.serial_needs_open);
            found.push_back(camera.serial);
        }
        return found;
    };
    {
        cases::Held open_a(sdk, "id-a");
        cases::Held open_c(sdk, "id-c");
        CHECK(serials() == std::vector<std::string>{"", "", ""});  // open, but no driver has read it yet
        CHECK(sdk.get_serial_number(open_a.h) == "TP2026");
        CHECK(sdk.get_serial_number(open_c.h) == "0000");
        const std::size_t calls = fake::lib().calls.size();
        CHECK(serials() == std::vector<std::string>{"TP2026", "", ""});
        CHECK(fake::lib().calls.size() == calls + 1);
        CHECK(fake::lib().calls.back().fn == "EnumV2");
    }
    CHECK(serials() == std::vector<std::string>{"", "", ""});  // closed again
}

// --- Mutation survivors (#2959) ---

// Falsified by: toupcam_family_sdk.h:451/:452 get_size(), :458/:459 get_final_size() or :467/:468 get_raw_format()
// pre-setting an out-parameter to 1 instead of 0 (a refused read leaves 1 where the caller expects 0).
TEST_CASE("Toupcam C API - a refused frame size or raw format read leaves its outputs at 0",
          "[touptek][touptek-c-api]") {
    fake::reset();
    cases::add_unit("Cam", "id-cam", TOUPCAM_FLAG_MONO);
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();
    cases::Held cam(sdk, "id-cam");
    fake::lib().script("get_Size", {fake::kE_NOTIMPL});
    fake::lib().script("get_FinalSize", {fake::kE_NOTIMPL});
    fake::lib().script("get_RawFormat", {fake::kE_NOTIMPL});

    int w = 99;
    int h = 99;
    CHECK_THROWS_AS(sdk.get_size(cam.h, w, h), alpacacore::AlpacaException);
    CHECK(w == 0);
    CHECK(h == 0);
    w = 99;
    h = 99;
    CHECK_THROWS_AS(sdk.get_final_size(cam.h, w, h), alpacacore::AlpacaException);
    CHECK(w == 0);
    CHECK(h == 0);
    unsigned four_cc = 99;
    unsigned bits = 99;
    CHECK_THROWS_AS(sdk.get_raw_format(cam.h, four_cc, bits), alpacacore::AlpacaException);
    CHECK(four_cc == 0);
    CHECK(bits == 0);
}

// Falsified by: toupcam_family_sdk.h:725 or :782 starting the enumeration loop at 1 (a focuser or wheel at the first
// SDK slot is not listed), or :732 / :789 `index++` becomes `index--` (the second focuser or wheel gets index -1).
TEST_CASE("Toupcam C API - focusers and wheels are numbered from 0 in listing order from the first SDK slot",
          "[touptek][touptek-c-api]") {
    fake::reset();
    cases::add_unit("Focuser A", "id-aaf-a", TOUPCAM_FLAG_AUTOFOCUSER);
    cases::add_unit("Focuser B", "id-aaf-b", TOUPCAM_FLAG_AUTOFOCUSER);
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();
    const auto focusers = sdk.enumerate_focusers();
    REQUIRE(focusers.size() == 2);
    CHECK(focusers[0].id == "id-aaf-a");
    CHECK(focusers[0].index == 0);
    CHECK(focusers[1].id == "id-aaf-b");
    CHECK(focusers[1].index == 1);

    fake::reset();
    cases::add_unit("Wheel A", "id-afw-a", TOUPCAM_FLAG_FILTERWHEEL);
    cases::add_unit("Wheel B", "id-afw-b", TOUPCAM_FLAG_FILTERWHEEL);
    const auto wheels = sdk.enumerate_filter_wheels();
    REQUIRE(wheels.size() == 2);
    CHECK(wheels[0].id == "id-afw-a");
    CHECK(wheels[0].index == 0);
    CHECK(wheels[1].id == "id-afw-b");
    CHECK(wheels[1].index == 1);
}

// Falsified by: toupcam_family_sdk.h:842 `value < 0` becomes `<=` (a wheel at slot 0 reads -1, moving).
TEST_CASE("Toupcam C API - a filter wheel at slot 0 reads position 0", "[touptek][touptek-c-api]") {
    fake::reset();
    auto& unit = cases::add_unit("Wheel", "id-afw", TOUPCAM_FLAG_FILTERWHEEL);
    unit.options[TOUPCAM_OPTION_FILTERWHEEL_POSITION] = 0;
    ToupTekSDK& sdk = ToupTekSDKWrapper::instance();
    const HToupcam h = sdk.open_filter_wheel_by_id("id-afw");
    CHECK(sdk.get_filter_wheel_position(h) == 0);
    sdk.close_filter_wheel(h);
}
