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

// The Altair SDK wrapper (ToupcamFamilySDK over the Altaircam_* traits of altair_sdk_wrapper.cpp, which convert the
// handle between HToupcam and HAltaircam) over the fake C API of fake_toupcam_c_api.h (issue #2903): the same case
// bodies as test_touptek_c_api_wrappers.cpp, through the Altair build of the binding. The fake's own cases run once,
// there. Built into alpacacore_altair_c_api_tests, which links no vendor library.

#include <alpacacore/vendor/altair/altair_sdk_wrapper.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>
#include <altaircam.h>

#include "../src/vendors/touptek/toupcam_family_sdk.h"
#include "catch2_compat.h"
#include "toupcam_family_c_api_cases.h"

namespace {

namespace cases = alpacacore::test::toupcam_family_cases;
namespace fake = alpacacore::test::fake_toupcam_c;
using alpacacore::vendor::altair::AltairSDKWrapper;
using alpacacore::vendor::touptek::ToupTekSDK;

struct AltaircamBrand {
    static constexpr const char* kPrefix = "Altaircam";
    static ToupTekSDK& sdk() { return AltairSDKWrapper::instance(); }
#define ALTAIRCAM_BRAND_CONSTANT(name) static constexpr auto name = ALTAIRCAM_##name;
    ALPACACORE_TOUPCAM_FAMILY_CONSTANTS(ALTAIRCAM_BRAND_CONSTANT)
#undef ALTAIRCAM_BRAND_CONSTANT
};

}  // namespace

TEST_CASE("Altaircam C API - every SDK error code reaches the client with its name and Alpaca code",
          "[altair][altair-c-api]") {
    cases::every_error_code_reaches_the_client<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - enumeration converts every field and keeps cameras, focusers and wheels apart",
          "[altair][altair-c-api]") {
    cases::enumeration_converts_every_field<AltaircamBrand>();
}

// ToupTek's CAA bit is the 40 GigE interface bit in altaircam.h, so such a unit is still a camera here (#4119).
TEST_CASE("Altaircam C API - a 40 GigE unit is listed as a camera", "[altair][altair-c-api]") {
    fake::reset();
    cases::add_unit("Altair 40GigE", "id-40g", ALTAIRCAM_FLAG_40GIGE);

    const auto cameras = AltaircamBrand::sdk().enumerate_cameras();
    REQUIRE(cameras.size() == 1);
    CHECK(cameras[0].id == "id-40g");
}

TEST_CASE("Altaircam C API - unterminated names, ids and serial numbers are read to their array size",
          "[altair][altair-c-api]") {
    cases::unterminated_texts_are_read_to_their_array_size<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - one SDK open serves every holder on an id, and the last close closes it",
          "[altair][altair-c-api]") {
    cases::one_open_serves_every_holder<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - an allocation failure after the SDK open closes the handle it opened",
          "[altair][altair-c-api]") {
    cases::an_allocation_failure_after_open_closes_the_handle<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - pull mode, trigger, stop and pull_image pass every value through",
          "[altair][altair-c-api]") {
    cases::streaming_passes_every_value_through<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - exposure, gain, ROI, frame size and raw format pass every value through",
          "[altair][altair-c-api]") {
    cases::exposure_gain_roi_and_format_pass_through<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - each option accessor uses its own SDK option, and the black level maximum its bit depth",
          "[altair][altair-c-api]") {
    cases::each_option_accessor_uses_its_own_option<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - temperature, serial, version texts, pixel size and SDK version, and their refusals",
          "[altair][altair-c-api]") {
    cases::metadata_reads_and_their_refusals<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - the serial number is read once per open", "[altair][altair-c-api]") {
    cases::serial_is_read_once_per_open<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - ST4 pulse guide sends its direction, and the guide state reads S_OK as guiding",
          "[altair][altair-c-api]") {
    cases::st4_guide_and_its_state<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - AAF writes, reads and range queries pass their action and value",
          "[altair][altair-c-api]") {
    cases::aaf_calls_pass_action_and_value<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - a pulled AAF reads 0 with success and only the device check fails",
          "[altair][altair-c-api]") {
    cases::device_check_fails_on_a_pulled_unit<AltaircamBrand>();
}

TEST_CASE("Altaircam C API - filter wheel slot count, home and position use the wheel options",
          "[altair][altair-c-api]") {
    cases::filter_wheel_slot_home_and_position<AltaircamBrand>();
}
