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

// The case bodies for the ToupTek family SDK binding (ToupcamFamilySDK, toupcam_family_sdk.h) over the fake C API of
// fake_toupcam_c_api.h (issue #2903). Each OEM build of the binding runs them through its production wrapper:
// test_touptek_c_api_wrappers.cpp (Toupcam_*, ToupTekSDKWrapper) and test_altair_c_api_wrappers.cpp (Altaircam_*,
// AltairSDKWrapper), each in its own executable over its own brand of the fake. A body takes the brand as B:
//   - B::kPrefix, the brand's function prefix ("Toupcam", "Altaircam");
//   - B::sdk(), the brand's production wrapper;
//   - one constant per ALPACACORE_TOUPCAM_FAMILY_CONSTANTS entry, taken from the brand's SDK header.

#pragma once

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "fake_toupcam_c_api.h"

namespace alpacacore::test::toupcam_family_cases {

namespace fake = alpacacore::test::fake_toupcam_c;
namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::vendor::touptek::ToupGuideDirection;
using alpacacore::vendor::touptek::ToupTekSDK;
namespace ToupAAF = alpacacore::vendor::touptek::ToupAAF;

inline HToupcam handle(int slot) { return static_cast<HToupcam>(fake::handle(slot)); }

/// The message and Alpaca code @p fn throws; fails the case when it returns.
template <class Fn>
std::pair<std::string, int> failure_of(Fn&& fn) {
    try {
        fn();
    } catch (const AlpacaException& e) {
        return {e.what(), e.error_code()};
    }
    FAIL("the call did not throw");
    return {};
}

// One holder's open of a unit, closed on every exit (the binding is a singleton: a leaked open outlives the case).
struct Held {
    ToupTekSDK& sdk;
    HToupcam h;
    Held(ToupTekSDK& s, const std::string& id) : sdk(s), h(s.open_camera_by_id(id)) {}
    ~Held() { sdk.close_camera(h); }
    Held(const Held&) = delete;
    Held& operator=(const Held&) = delete;
};

/// A listed camera unit with @p flag; the library starts empty after reset().
inline fake::Unit& add_unit(const std::string& name, const std::string& id, unsigned long long flag) {
    auto& unit = fake::lib().units.emplace_back();
    unit.displayname = name;
    unit.id = id;
    unit.flag = flag;
    return unit;
}

// Every HRESULT the binding names maps to its text and Alpaca code; one it does not name is shown in hex.
template <class B>
void every_error_code_reaches_the_client() {
    fake::reset();
    add_unit("Cam", "id-cam", B::FLAG_MONO);
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");
    const std::string context = std::string(B::kPrefix) + "_put_ExpoTime: ";
    const struct {
        unsigned hr;
        const char* name;
        int code;
    } table[] = {
        {0x8000ffffU, "E_UNEXPECTED", AlpacaError::InvalidOperation},
        {0x80004001U, "E_NOTIMPL", AlpacaError::NotImplemented},
        {0x80004002U, "E_NOINTERFACE", AlpacaError::DriverException},
        {0x80070005U, "E_ACCESSDENIED", AlpacaError::NotConnected},
        {0x8007000eU, "E_OUTOFMEMORY", AlpacaError::DriverException},
        {0x80070057U, "E_INVALIDARG", AlpacaError::InvalidValue},
        {0x80004003U, "E_POINTER", AlpacaError::InvalidValue},
        {0x80004005U, "E_FAIL", AlpacaError::DriverException},
        {0x8001010eU, "E_WRONG_THREAD", AlpacaError::InvalidOperation},
        {0x8007001fU, "E_GEN_FAILURE", AlpacaError::DriverException},
        {0x800700aaU, "E_BUSY", AlpacaError::InvalidOperation},
        {0x8000000aU, "E_PENDING", AlpacaError::DriverException},
        {0x8001011fU, "E_TIMEOUT", AlpacaError::DriverException},
        {0x80072743U, "E_UNREACH", AlpacaError::DriverException},
        {0x800704c7U, "E_CANCELLED", AlpacaError::DriverException},
        {0x80001234U, "HRESULT 0x80001234", AlpacaError::DriverException},
    };
    for (const auto& row : table) {
        INFO(row.name);
        fake::lib().script("put_ExpoTime", {static_cast<int>(row.hr)});
        const auto [message, code] = failure_of([&] { sdk.put_exposure_us(cam.h, 2000); });
        CHECK(message == context + row.name);
        CHECK(code == row.code);
    }
    // S_FALSE is a success: nothing is raised and nothing is written.
    fake::lib().script("put_ExpoTime", {fake::kS_FALSE});
    sdk.put_exposure_us(cam.h, 2000);
    CHECK(sdk.get_exposure_us(cam.h) == 10000);
}

// EnumV2 lists every unit once; the binding keeps cameras, focusers and filter wheels apart, skips a unit with no
// model block, and converts every field of the model block.
template <class B>
void enumeration_converts_every_field() {
    fake::reset();
    auto& full = add_unit("Full Cam", "id-full",
                          B::FLAG_RAW16 | B::FLAG_ST4 | B::FLAG_TEC | B::FLAG_TEC_ONOFF | B::FLAG_TRIGGER_SOFTWARE |
                              B::FLAG_HIGH_FULLWELL | B::FLAG_CGHDR | B::FLAG_BLACKLEVEL | B::FLAG_HEAT | B::FLAG_FAN);
    full.model_name = "ATR2600C";
    full.maxfanspeed = 3;
    full.preview = 2;
    full.xpixsz = 3.76F;
    full.ypixsz = 3.8F;
    full.width = 6248;
    full.height = 4176;
    add_unit("Cam 14", "id-14", B::FLAG_MONO | B::FLAG_RAW14 | B::FLAG_CG);
    add_unit("Focuser", "id-aaf", B::FLAG_AUTOFOCUSER).model_name = "AAF";
    add_unit("Cam 12", "id-12", B::FLAG_RAW12);
    add_unit("Ghost", "id-ghost", 0).has_model = false;
    add_unit("Wheel", "id-afw", B::FLAG_FILTERWHEEL).model_name = std::nullopt;
    add_unit("Cam 11", "id-11", B::FLAG_RAW11);
    add_unit("Pulled", "id-pulled", B::FLAG_RAW16).listed = false;
    add_unit("Cam 10", "id-10", B::FLAG_RAW10);
    auto& plain = add_unit("Cam 8", "id-8", 0);
    plain.preview = 0;
    plain.model_name = std::nullopt;
    ToupTekSDK& sdk = B::sdk();

    const auto cameras = sdk.enumerate_cameras();
    REQUIRE(cameras.size() == 6);
    const auto& c = cameras[0];
    CHECK(c.index == 0);
    CHECK(c.id == "id-full");
    CHECK(c.name == "Full Cam");
    CHECK(c.model_name == "ATR2600C");
    CHECK(c.flags == full.flag);
    CHECK(c.pixel_size_um_x == 3.76F);
    CHECK(c.pixel_size_um_y == 3.8F);
    CHECK(c.max_fan_speed == 3);
    CHECK(c.max_width == 6248);
    CHECK(c.max_height == 4176);
    CHECK(c.is_color);
    CHECK(c.supports_pulse_guide);
    CHECK(c.supports_cooler);
    CHECK(c.supports_tec_onoff);
    CHECK(c.supports_trigger_software);
    CHECK(c.supports_high_fullwell);
    CHECK(c.supports_cghdr);
    CHECK(c.supports_cg);  // implied by CGHDR
    CHECK(c.supports_blacklevel);
    CHECK(c.supports_heat);
    CHECK(c.supports_fan);
    CHECK(c.supported_bins == std::vector<int>{1, 2, 3, 4});
    CHECK(c.bit_depth_max == 16);

    const auto& mono = cameras[1];
    CHECK(mono.index == 1);
    CHECK(mono.id == "id-14");
    CHECK_FALSE(mono.is_color);
    CHECK(mono.supports_cg);
    CHECK_FALSE(mono.supports_cghdr);
    CHECK_FALSE(mono.supports_pulse_guide);
    CHECK_FALSE(mono.supports_cooler);
    CHECK_FALSE(mono.supports_tec_onoff);
    CHECK_FALSE(mono.supports_trigger_software);
    CHECK_FALSE(mono.supports_high_fullwell);
    CHECK_FALSE(mono.supports_blacklevel);
    CHECK_FALSE(mono.supports_heat);
    CHECK_FALSE(mono.supports_fan);
    CHECK(mono.bit_depth_max == 14);
    CHECK(cameras[2].bit_depth_max == 12);
    CHECK_FALSE(cameras[2].supports_cg);
    CHECK(cameras[3].bit_depth_max == 11);
    CHECK(cameras[4].bit_depth_max == 10);
    CHECK(cameras[5].index == 5);
    CHECK(cameras[5].bit_depth_max == 8);
    CHECK(cameras[5].model_name.empty());
    CHECK(cameras[5].max_width == 0);  // no preview resolution
    CHECK(cameras[5].max_height == 0);

    const auto focusers = sdk.enumerate_focusers();
    REQUIRE(focusers.size() == 1);
    CHECK(focusers[0].index == 0);
    CHECK(focusers[0].id == "id-aaf");
    CHECK(focusers[0].name == "Focuser");
    CHECK(focusers[0].model_name == "AAF");
    CHECK(focusers[0].flags == B::FLAG_AUTOFOCUSER);

    const auto wheels = sdk.enumerate_filter_wheels();
    REQUIRE(wheels.size() == 1);
    CHECK(wheels[0].index == 0);
    CHECK(wheels[0].id == "id-afw");
    CHECK(wheels[0].name == "Wheel");
    CHECK(wheels[0].model_name.empty());
    CHECK(wheels[0].flags == B::FLAG_FILTERWHEEL);
    CHECK(fake::lib().count("EnumV2") == 3);
}

// The SDK writes displayname[64], id[64] and sn[32] whole when the text fills them, with no terminator.
template <class B>
void unterminated_texts_are_read_to_their_array_size() {
    fake::reset();
    const std::string name(64, 'N');
    const std::string id(64, 'I');
    add_unit(name, id, B::FLAG_MONO).serial = std::string(32, 'S');
    add_unit(std::string(64, 'F'), std::string(64, 'J'), B::FLAG_AUTOFOCUSER);
    add_unit(std::string(64, 'W'), std::string(64, 'K'), B::FLAG_FILTERWHEEL);
    ToupTekSDK& sdk = B::sdk();

    const auto cameras = sdk.enumerate_cameras();
    REQUIRE(cameras.size() == 1);
    CHECK(cameras[0].name == name);
    CHECK(cameras[0].id == id);
    const auto focusers = sdk.enumerate_focusers();
    REQUIRE(focusers.size() == 1);
    CHECK(focusers[0].name == std::string(64, 'F'));
    CHECK(focusers[0].id == std::string(64, 'J'));
    const auto wheels = sdk.enumerate_filter_wheels();
    REQUIRE(wheels.size() == 1);
    CHECK(wheels[0].name == std::string(64, 'W'));
    CHECK(wheels[0].id == std::string(64, 'K'));

    Held cam(sdk, id);
    CHECK(sdk.get_serial_number(cam.h) == std::string(32, 'S'));
}

// Camera, focuser and filter wheel on one id share one SDK open; only the last close closes it, a double close
// closes nothing, and an Open that answers null publishes nothing.
template <class B>
void one_open_serves_every_holder() {
    fake::reset();
    add_unit("Cam", "id-cam", B::FLAG_MONO);
    add_unit("Pulled", "id-pulled", B::FLAG_MONO).listed = false;
    ToupTekSDK& sdk = B::sdk();
    const std::string prefix = B::kPrefix;

    auto missing = failure_of([&] { (void)sdk.open_camera_by_id("id-none"); });
    CHECK(missing.first == prefix + "_Open returned null (camera not available)");
    CHECK(missing.second == AlpacaError::NotConnected);
    CHECK(failure_of([&] { (void)sdk.open_focuser_by_id("id-pulled"); }).first ==
          prefix + "_Open returned null (focuser not available)");
    fake::lib().script("Open", {fake::kE_UNEXPECTED});
    CHECK(failure_of([&] { (void)sdk.open_filter_wheel_by_id("id-cam"); }).first ==
          prefix + "_Open returned null (filter wheel not available)");
    CHECK(fake::lib().count("Open") == 3);

    const HToupcam h = sdk.open_camera_by_id("id-cam");
    CHECK(h == handle(0));
    CHECK(sdk.open_focuser_by_id("id-cam") == h);
    CHECK(sdk.open_filter_wheel_by_id("id-cam") == h);
    CHECK(fake::lib().count("Open") == 4);
    sdk.close_camera(h);
    sdk.close_focuser(h);
    CHECK(fake::lib().count("Close") == 0);
    sdk.close_filter_wheel(h);
    CHECK(fake::lib().count("Close") == 1);
    CHECK_FALSE(fake::lib().units[0].open);
    sdk.close_camera(h);  // a double close
    CHECK(fake::lib().count("Close") == 1);
    CHECK(fake::lib().stray_closes == 0);

    // An empty id opens the first enumerated unit (the SDK's null camId).
    const HToupcam first = sdk.open_camera_by_id("");
    CHECK(first == handle(0));
    CHECK(fake::lib().last("Open").slot == 0);
    sdk.close_camera(first);
    CHECK(fake::lib().count("Close") == 2);
}

// An allocation failure after the SDK opened the unit (the ledger's insert) closes that handle before it rethrows,
// and the next open opens afresh.
template <class B>
void an_allocation_failure_after_open_closes_the_handle() {
    fake::reset();
    add_unit("Cam", "id-cam", B::FLAG_MONO);
    ToupTekSDK& sdk = B::sdk();

    fake::lib().fail_allocation_after_open = true;
    CHECK_THROWS_AS(sdk.open_camera_by_id("id-cam"), std::bad_alloc);
    CHECK(fake::lib().count("Open") == 1);
    CHECK(fake::lib().count("Close") == 1);
    CHECK(fake::lib().last("Close").slot == 0);
    CHECK_FALSE(fake::lib().units[0].open);

    Held cam(sdk, "id-cam");
    CHECK(fake::lib().count("Open") == 2);
}

inline int callback_events = 0;
inline void* callback_seen_ctx = nullptr;
inline void count_event(unsigned event, void* ctx) {
    callback_events += static_cast<int>(event);
    callback_seen_ctx = ctx;
}

// Pull mode keeps the callback and its context, the trigger mode and trigger reach the SDK, and pull_image answers
// the frame size, false on E_PENDING, and raises any other code.
template <class B>
void streaming_passes_every_value_through() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO);
    unit.options[B::OPTION_TRIGGER] = 0;
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");
    int ctx = 0;
    callback_events = 0;
    callback_seen_ctx = nullptr;

    sdk.start_pull_mode(cam.h, &count_event, &ctx);
    REQUIRE(unit.callback != nullptr);
    unit.callback(alpacacore::vendor::touptek::kToupEventImage, unit.callback_ctx);
    CHECK(callback_events == static_cast<int>(alpacacore::vendor::touptek::kToupEventImage));
    CHECK(callback_seen_ctx == &ctx);

    sdk.put_trigger_mode(cam.h, 1);
    CHECK(unit.options[B::OPTION_TRIGGER] == 1);
    sdk.trigger(cam.h, 3);
    CHECK(unit.triggers == std::vector<unsigned>{3});

    unsigned width = 0;
    unsigned height = 0;
    CHECK_FALSE(sdk.pull_image(cam.h, nullptr, 16, 128, width, height));
    unit.frames.push_back({64, 48});
    CHECK(sdk.pull_image(cam.h, nullptr, 16, 128, width, height));
    CHECK(width == 64);
    CHECK(height == 48);
    CHECK(fake::lib().last("PullImageV4").a == 16);
    CHECK(fake::lib().last("PullImageV4").b == 128);

    sdk.stop(cam.h);
    CHECK_FALSE(unit.streaming);
    const auto stopped = failure_of([&] { (void)sdk.pull_image(cam.h, nullptr, 16, 128, width, height); });
    CHECK(stopped.first == std::string(B::kPrefix) + "_PullImageV4: E_UNEXPECTED");
    CHECK(failure_of([&] { sdk.trigger(cam.h, 1); }).first == std::string(B::kPrefix) + "_Trigger: E_UNEXPECTED");
    sdk.start_pull_mode(cam.h, &count_event, &ctx);
    CHECK(failure_of([&] { sdk.start_pull_mode(cam.h, &count_event, &ctx); }).first ==
          std::string(B::kPrefix) + "_StartPullModeWithCallback: E_UNEXPECTED");
    fake::lib().script("Stop", {fake::kE_GEN_FAILURE});
    CHECK(failure_of([&] { sdk.stop(cam.h); }).first == std::string(B::kPrefix) + "_Stop: E_GEN_FAILURE");
}

// Exposure, gain, ROI, frame size and raw format read and write exactly what the SDK holds.
template <class B>
void exposure_gain_roi_and_format_pass_through() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO);
    unit.expo_min = 50;
    unit.expo_max = 60000000;
    unit.expo_def = 20000;
    unit.gain_min = 100;
    unit.gain_max = 3200;
    unit.gain_def = 150;
    unit.size_w = 6248;
    unit.size_h = 4176;
    unit.final_w = 3124;
    unit.final_h = 2088;
    unit.four_cc = 0x42474752U;  // 'RGGB'
    unit.raw_bits = 16;
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");

    const auto range = sdk.get_exposure_range(cam.h);
    CHECK(range.min_us == 50);
    CHECK(range.max_us == 60000000);
    CHECK(range.def_us == 20000);
    sdk.put_exposure_us(cam.h, 1234);
    CHECK(sdk.get_exposure_us(cam.h) == 1234);
    sdk.put_auto_exposure(cam.h, true);
    CHECK(unit.auto_expo == 1);
    sdk.put_auto_exposure(cam.h, false);
    CHECK(unit.auto_expo == 0);

    const auto gain = sdk.get_gain_range(cam.h);
    CHECK(gain.min == 100);
    CHECK(gain.max == 3200);
    CHECK(gain.def == 150);
    sdk.put_gain(cam.h, 2400);
    CHECK(sdk.get_gain(cam.h) == 2400);
    CHECK(failure_of([&] { sdk.put_gain(cam.h, 4000); }).second == AlpacaError::InvalidValue);

    sdk.put_roi(cam.h, 2, 4, 640, 480);
    const auto roi = sdk.get_roi(cam.h);
    CHECK(roi.start_x == 2);
    CHECK(roi.start_y == 4);
    CHECK(roi.width == 640);
    CHECK(roi.height == 480);
    CHECK(failure_of([&] { sdk.put_roi(cam.h, 1, 4, 640, 480); }).first ==
          std::string(B::kPrefix) + "_put_Roi: E_INVALIDARG");

    int w = 0;
    int h = 0;
    sdk.get_size(cam.h, w, h);
    CHECK(w == 6248);
    CHECK(h == 4176);
    sdk.get_final_size(cam.h, w, h);
    CHECK(w == 3124);
    CHECK(h == 2088);
    unsigned four_cc = 0;
    unsigned bits = 0;
    sdk.get_raw_format(cam.h, four_cc, bits);
    CHECK(four_cc == 0x42474752U);
    CHECK(bits == 16);
}

// Each named option accessor reads and writes its own SDK option, and the black level maximum follows the bit depth
// option: 8-bit output gives BLACKLEVEL8_MAX, deep output scales it by the deep bit count (never below 8 bits).
template <class B>
void each_option_accessor_uses_its_own_option() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO);
    const unsigned options[] = {
        B::OPTION_BINNING,
        B::OPTION_BITDEPTH,
        B::OPTION_RAW,
        B::OPTION_TEC,
        B::OPTION_TECTARGET,
        B::OPTION_TEC_VOLTAGE,
        B::OPTION_TEC_VOLTAGE_MAX,
        B::OPTION_HIGH_FULLWELL,
        B::OPTION_CG,
        B::OPTION_BLACKLEVEL,
        B::OPTION_HEAT_MAX,
        B::OPTION_HEAT,
        B::OPTION_FAN,
        B::OPTION_TAILLIGHT,
    };
    int value = 2;
    for (const unsigned option : options) unit.options[option] = value++;
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");
    const HToupcam h = cam.h;

    CHECK(sdk.get_binning(h) == 2);
    CHECK(sdk.get_bitdepth(h) == 3);
    CHECK(sdk.get_tec_enable(h));  // 5
    CHECK(sdk.get_tec_target_deciC(h) == 6);
    CHECK(sdk.get_tec_voltage_deciV(h) == 7);
    CHECK(sdk.get_tec_voltage_max_deciV(h) == 8);
    CHECK(sdk.get_high_fullwell(h) == 9);
    CHECK(sdk.get_cg(h) == 10);
    CHECK(sdk.get_blacklevel(h) == 11);
    CHECK(sdk.get_heat_max(h) == 12);
    CHECK(sdk.get_heat(h) == 13);
    CHECK(sdk.get_fan(h) == 14);
    CHECK(sdk.get_taillight(h) == 15);
    CHECK(sdk.get_option(h, B::OPTION_RAW) == 4);

    sdk.put_binning(h, 3);
    CHECK(unit.options[B::OPTION_BINNING] == 3);
    sdk.put_bitdepth(h, 1);
    CHECK(unit.options[B::OPTION_BITDEPTH] == 1);
    sdk.put_raw(h, 1);
    CHECK(unit.options[B::OPTION_RAW] == 1);
    sdk.put_tec_enable(h, false);
    CHECK(unit.options[B::OPTION_TEC] == 0);
    CHECK_FALSE(sdk.get_tec_enable(h));
    sdk.put_tec_enable(h, true);
    CHECK(unit.options[B::OPTION_TEC] == 1);
    sdk.put_tec_target_deciC(h, -150);
    CHECK(unit.options[B::OPTION_TECTARGET] == -150);
    sdk.put_high_fullwell(h, true);
    CHECK(unit.options[B::OPTION_HIGH_FULLWELL] == 1);
    sdk.put_high_fullwell(h, false);
    CHECK(unit.options[B::OPTION_HIGH_FULLWELL] == 0);
    sdk.put_cg(h, 2);
    CHECK(unit.options[B::OPTION_CG] == 2);
    sdk.put_blacklevel(h, 40);
    CHECK(unit.options[B::OPTION_BLACKLEVEL] == 40);
    sdk.put_heat(h, 1);
    CHECK(unit.options[B::OPTION_HEAT] == 1);
    sdk.put_fan(h, 0);
    CHECK(unit.options[B::OPTION_FAN] == 0);
    sdk.put_taillight(h, false);
    CHECK(unit.options[B::OPTION_TAILLIGHT] == 0);
    sdk.put_taillight(h, true);
    CHECK(unit.options[B::OPTION_TAILLIGHT] == 1);
    sdk.put_option(h, B::OPTION_HEAT_MAX, 4);
    CHECK(unit.options[B::OPTION_HEAT_MAX] == 4);

    unit.options[B::OPTION_BITDEPTH] = 0;
    CHECK(sdk.get_blacklevel_max(h, 12) == B::BLACKLEVEL8_MAX);
    unit.options[B::OPTION_BITDEPTH] = 1;
    CHECK(sdk.get_blacklevel_max(h, 12) == B::BLACKLEVEL8_MAX << 4);
    CHECK(sdk.get_blacklevel_max(h, 6) == B::BLACKLEVEL8_MAX);
    unit.options.erase(B::OPTION_BITDEPTH);
    const auto refused = failure_of([&] { (void)sdk.get_blacklevel_max(h, 12); });
    CHECK(refused.first == std::string(B::kPrefix) + "_get_Option(BITDEPTH): E_NOTIMPL");
    CHECK(refused.second == AlpacaError::NotImplemented);
}

// The serial number is read from the SDK once per open (issue #4124): a second holder asks for it while the camera may
// be exposing. A new open reads it again, since the handle can be another camera's.
template <class B>
void serial_is_read_once_per_open() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO);
    unit.serial = "TP2026";
    ToupTekSDK& sdk = B::sdk();
    {
        Held camera(sdk, "id-cam");
        CHECK(sdk.get_serial_number(camera.h) == "TP2026");
        Held second_holder(sdk, "id-cam");
        CHECK(sdk.get_serial_number(second_holder.h) == "TP2026");
        CHECK(fake::lib().count("get_SerialNumber") == 1);
    }
    unit.serial = "TP2027";
    Held reopened(sdk, "id-cam");
    CHECK(sdk.get_serial_number(reopened.h) == "TP2027");
}

// Temperature, serial number, the four version texts (full width included) and the pixel size; a refused metadata
// read is an empty string or zero, never the buffer; the SDK version, or "unknown" when the SDK gives none.
template <class B>
void metadata_reads_and_their_refusals() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO);
    unit.temperature = -123;
    unit.serial = "TP2026";
    unit.fw_version = "1234567890123456";  // fills fwver[16]
    unit.hw_version = "4.0";
    unit.fpga_version = "abcdefghijklmnop";
    unit.production_date = "2026031012";  // fills pdate[10]
    unit.preview = 1;
    unit.xpixsz = 3.76F;
    unit.ypixsz = 3.8F;
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");
    const HToupcam h = cam.h;

    CHECK(sdk.get_temperature_deciC(h) == -123);
    fake::lib().script("get_SerialNumber", {fake::kE_NOTIMPL});
    CHECK(sdk.get_serial_number(h).empty());  // a refusal is not kept: the next read asks again
    CHECK(sdk.get_serial_number(h) == "TP2026");
    CHECK(sdk.get_firmware_version(h) == "1234567890123456");
    CHECK(sdk.get_hw_version(h) == "4.0");
    CHECK(sdk.get_fpga_version(h) == "abcdefghijklmnop");
    CHECK(sdk.get_production_date(h) == "2026031012");
    float x = -1.0F;
    float y = -1.0F;
    sdk.get_pixel_size(h, 0, x, y);
    CHECK(x == 3.76F);
    CHECK(y == 3.8F);
    sdk.get_pixel_size(h, 1, x, y);  // E_INVALIDARG: no such resolution
    CHECK(x == 0.0F);
    CHECK(y == 0.0F);

    unit.temperature.reset();
    CHECK(failure_of([&] { (void)sdk.get_temperature_deciC(h); }).first ==
          std::string(B::kPrefix) + "_get_Temperature: E_NOTIMPL");
    unit.fw_version.reset();
    unit.hw_version.reset();
    unit.fpga_version.reset();
    unit.production_date.reset();
    CHECK(sdk.get_firmware_version(h).empty());
    CHECK(sdk.get_hw_version(h).empty());
    CHECK(sdk.get_fpga_version(h).empty());
    CHECK(sdk.get_production_date(h).empty());

    CHECK(sdk.get_sdk_version() == "60.31488.20260519");
    fake::lib().sdk_version = nullptr;
    CHECK(sdk.get_sdk_version() == "unknown");
}

// pulse_guide sends the direction and duration; the guide state reads S_OK as guiding and S_FALSE as not, and an
// error is raised rather than read as "not guiding".
template <class B>
void st4_guide_and_its_state() {
    fake::reset();
    auto& unit = add_unit("Cam", "id-cam", B::FLAG_MONO | B::FLAG_ST4);
    ToupTekSDK& sdk = B::sdk();
    Held cam(sdk, "id-cam");

    CHECK_FALSE(sdk.is_guiding(cam.h));
    sdk.pulse_guide(cam.h, ToupGuideDirection::North, 100);
    sdk.pulse_guide(cam.h, ToupGuideDirection::West, 250);
    CHECK(unit.pulses == std::vector<std::pair<unsigned, unsigned>>{{0, 100}, {3, 250}});
    CHECK(sdk.is_guiding(cam.h));
    unit.guiding = false;
    CHECK_FALSE(sdk.is_guiding(cam.h));

    fake::lib().script("ST4PlusGuideState", {fake::kE_UNEXPECTED});
    const auto state = failure_of([&] { (void)sdk.is_guiding(cam.h); });
    CHECK(state.first == std::string(B::kPrefix) + "_ST4PlusGuideState: E_UNEXPECTED");
    CHECK(state.second == AlpacaError::InvalidOperation);
    fake::lib().script("ST4PlusGuide", {fake::kE_NOTIMPL});
    CHECK(failure_of([&] { sdk.pulse_guide(cam.h, ToupGuideDirection::South, 50); }).second ==
          AlpacaError::NotImplemented);
}

// AAF writes pass (action, value, null), reads (action, 0, &out), range queries (range action, target action, &out);
// a failure is named by the caller's context.
template <class B>
void aaf_calls_pass_action_and_value() {
    fake::reset();
    auto& unit = add_unit("Focuser", "id-aaf", B::FLAG_AUTOFOCUSER);
    unit.aaf_reads[{ToupAAF::GetPosition, 0}] = 4321;
    unit.aaf_reads[{ToupAAF::RangeMax, ToupAAF::GetMaxStep}] = 60000;
    ToupTekSDK& sdk = B::sdk();
    const HToupcam h = sdk.open_focuser_by_id("id-aaf");

    sdk.aaf_set(h, ToupAAF::SetPosition, 1234, "AAF set position");
    CHECK(unit.aaf_writes == std::vector<std::pair<int, int>>{{ToupAAF::SetPosition, 1234}});
    CHECK(sdk.aaf_get(h, ToupAAF::GetPosition, "AAF get position") == 4321);
    CHECK(sdk.aaf_range(h, ToupAAF::RangeMax, ToupAAF::GetMaxStep, "AAF max step range") == 60000);

    const auto missing = failure_of([&] { (void)sdk.aaf_get(h, ToupAAF::GetTemp, "AAF get temperature"); });
    CHECK(missing.first == "AAF get temperature: E_NOTIMPL");
    CHECK(missing.second == AlpacaError::NotImplemented);
    fake::lib().script("AAF", {fake::kE_UNEXPECTED});
    CHECK(failure_of([&] { sdk.aaf_set(h, ToupAAF::Halt, 0, "AAF halt"); }).first == "AAF halt: E_UNEXPECTED");
    CHECK(failure_of([&] {
              (void)sdk.aaf_range(h, ToupAAF::RangeMin, ToupAAF::GetBacklash, "AAF backlash range");
          }).first == "AAF backlash range: E_NOTIMPL");
    sdk.close_focuser(h);
    CHECK(fake::lib().count("Close") == 1);
}

// Issue #3635: a pulled AAF answers its reads with S_OK and 0, so check_device_answers() (the firmware read) is the
// call that fails while it is out; a model that refuses the firmware read fails it too, with E_NOTIMPL.
template <class B>
void device_check_fails_on_a_pulled_unit() {
    fake::reset();
    auto& unit = add_unit("Focuser", "id-aaf", B::FLAG_AUTOFOCUSER);
    unit.aaf_reads[{ToupAAF::GetPosition, 0}] = 4321;
    ToupTekSDK& sdk = B::sdk();
    const HToupcam h = sdk.open_focuser_by_id("id-aaf");

    sdk.check_device_answers(h);
    CHECK(fake::lib().count("get_FwVersion") == 1);

    unit.listed = false;
    CHECK(sdk.aaf_get(h, ToupAAF::GetPosition, "AAF get position") == 0);  // the dead handle's answer
    const auto pulled = failure_of([&] { sdk.check_device_answers(h); });
    CHECK(pulled.first == std::string(B::kPrefix) + "_get_FwVersion: E_GEN_FAILURE");
    CHECK(pulled.second == AlpacaError::DriverException);
    CHECK(failure_of([&] { sdk.aaf_set(h, ToupAAF::SetPosition, 10, "AAF set position"); }).first ==
          "AAF set position: E_GEN_FAILURE");

    unit.listed = true;
    unit.fw_version.reset();
    CHECK(failure_of([&] { sdk.check_device_answers(h); }).second == AlpacaError::NotImplemented);
    sdk.close_focuser(h);
}

// The filter wheel slot count reads and writes OPTION_FILTERWHEEL_SLOT, the home writes -1 to the position option,
// the position reads -1 while moving and otherwise its low byte, and a move writes the slot in the low byte only.
template <class B>
void filter_wheel_slot_home_and_position() {
    fake::reset();
    auto& unit = add_unit("Wheel", "id-afw", B::FLAG_FILTERWHEEL);
    unit.options[B::OPTION_FILTERWHEEL_SLOT] = 7;
    unit.options[B::OPTION_FILTERWHEEL_POSITION] = 0;
    ToupTekSDK& sdk = B::sdk();
    const HToupcam h = sdk.open_filter_wheel_by_id("id-afw");

    CHECK(sdk.get_filter_wheel_slot_count(h) == 7);
    sdk.set_filter_wheel_slot_count(h, 5);
    CHECK(unit.options[B::OPTION_FILTERWHEEL_SLOT] == 5);
    sdk.reset_filter_wheel(h);
    CHECK(unit.options[B::OPTION_FILTERWHEEL_POSITION] == -1);
    CHECK(sdk.get_filter_wheel_position(h) == -1);
    unit.options[B::OPTION_FILTERWHEEL_POSITION] = -5;
    CHECK(sdk.get_filter_wheel_position(h) == -1);
    unit.options[B::OPTION_FILTERWHEEL_POSITION] = 0x0103;
    CHECK(sdk.get_filter_wheel_position(h) == 3);
    sdk.set_filter_wheel_position(h, 0x1104);
    CHECK(unit.options[B::OPTION_FILTERWHEEL_POSITION] == 0x04);
    CHECK(failure_of([&] { (void)sdk.get_option(h, B::OPTION_FAN); }).first ==
          std::string(B::kPrefix) + "_get_Option: E_NOTIMPL");
    sdk.close_filter_wheel(h);
}

}  // namespace alpacacore::test::toupcam_family_cases
