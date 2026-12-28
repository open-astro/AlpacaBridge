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

// The shared ToupTek-family wrapper (ToupcamFamilySDK<Api>) driven through the
// ToupTekSDK interface over a fake Api traits struct (issue #2088). Every other
// ToupTek and Altair test runs over FakeToupTekSDK, above this wrapper. No
// vendor SDK header or library is involved: FakeApi models only the types and
// calls the template uses, once per brand prefix.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <cstring>
#include <string>

#include "../src/vendors/touptek/toupcam_family_sdk.h"
#include "catch2_compat.h"

using alpacacore::AlpacaException;
using alpacacore::vendor::touptek::ToupcamFamilySDK;
using alpacacore::vendor::touptek::ToupTekSDK;
namespace AlpacaError = alpacacore::AlpacaError;

namespace {

struct ToupcamBrand {
    static constexpr const char* kPrefix = "Toupcam";
};
struct AltairBrand {
    static constexpr const char* kPrefix = "Altaircam";
};

// Distinct ids so each brand's constant list ends up as distinct bit values.
enum FakeConstantIndex {
#define FAKE_CONSTANT_INDEX(name) kIndex_##name,
    ALPACACORE_TOUPCAM_FAMILY_CONSTANTS(FAKE_CONSTANT_INDEX)
#undef FAKE_CONSTANT_INDEX
};

constexpr int kE_INVALIDARG = static_cast<int>(0x80070057u);
constexpr int kE_PENDING = static_cast<int>(0x8000000au);
constexpr int kE_NOTIMPL = static_cast<int>(0x80004001u);

template <class Brand>
struct FakeApi {
    static constexpr const char* kPrefix = Brand::kPrefix;

    struct Resolution {
        unsigned width;
        unsigned height;
    };
    struct Model {
        const char* name;
        unsigned long long flag;
        unsigned maxfanspeed;
        unsigned preview;
        float xpixsz;
        float ypixsz;
        Resolution res[1];
    };
    // The SDK's own shape: fixed arrays the SDK need not terminate.
    struct DeviceV2 {
        char displayname[64];
        char id[64];
        const Model* model;
    };
    struct FrameInfoV4 {
        struct {
            unsigned width;
            unsigned height;
        } v3;
    };

    // Generated from the same list as the real traits, so no constant is missed;
    // +3 makes MAX 8, enough room for the canned enumeration.
#define FAKE_CONSTANT(name) static constexpr unsigned long long name = 1ULL << (kIndex_##name + 3);
    ALPACACORE_TOUPCAM_FAMILY_CONSTANTS(FAKE_CONSTANT)
#undef FAKE_CONSTANT

    // As in the real traits, each brand names its own accessories.
    static constexpr auto kAccessoryFlags = FLAG_FILTERWHEEL | FLAG_AUTOFOCUSER;

    // These calls return S_OK without writing any outputs.
#define FAKE_NOOP(name)        \
    template <class... Args>   \
    static int name(Args...) { \
        return 0;              \
    }
    FAKE_NOOP(StartPullModeWithCallback)
    FAKE_NOOP(Stop)
    FAKE_NOOP(Trigger)
    FAKE_NOOP(get_ExpTimeRange)
    FAKE_NOOP(put_AutoExpoEnable)
    FAKE_NOOP(get_ExpoAGainRange)
    FAKE_NOOP(get_ExpoAGain)
    FAKE_NOOP(put_ExpoAGain)
    FAKE_NOOP(get_Roi)
    FAKE_NOOP(put_Roi)
    FAKE_NOOP(get_Size)
    FAKE_NOOP(get_FinalSize)
    FAKE_NOOP(get_RawFormat)
    FAKE_NOOP(get_Temperature)
    FAKE_NOOP(get_SerialNumber)
    FAKE_NOOP(ST4PlusGuide)
    FAKE_NOOP(AAF)
#undef FAKE_NOOP

    // --- scripted state, reset by every case ---------------------------------
    static inline Model camera_model{"cam", FLAG_MONO | FLAG_ST4, 0, 1, 2.4f, 2.4f, {{3000, 2000}}};
    static inline Model wheel_model{"afw", FLAG_FILTERWHEEL, 0, 0, 0.0f, 0.0f, {{0, 0}}};
    static inline Model focuser_model{"aaf", FLAG_AUTOFOCUSER, 0, 0, 0.0f, 0.0f, {{0, 0}}};
    static inline int handle_storage[4]{};
    static inline bool open_returns_null = false;
    static inline int open_calls = 0;
    static inline int close_calls = 0;
    static inline int put_expo_time_hr = 0;
    static inline int put_option_hr = 0;
    // What the four version reads answer. A refusal still scribbles on the buffer,
    // which the real SDK does not promise to leave alone: the wrapper must not
    // read it back.
    static inline int version_hr = 0;

    // What PullImageV4 answers.
    static inline int pull_hr = 0;

    static void reset() {
        open_returns_null = false;
        open_calls = 0;
        close_calls = 0;
        put_expo_time_hr = 0;
        put_option_hr = 0;
        last_put_option = 0;
        last_put_option_value = -1;
        guide_state_hr = 0;
        camera_model.flag = FLAG_MONO | FLAG_ST4;
        version_hr = 0;
        pull_hr = 0;
    }

    static HToupcam handle(int n) { return reinterpret_cast<HToupcam>(&handle_storage[n]); }

    static const char* Version() { return "fake"; }

    // A camera, an AFW wheel, an AAF focuser, a device with no model block,
    // then a second camera.
    static unsigned EnumV2(DeviceV2* arr) {
        arr[0] = {"Cam A", "id-cam-a", &camera_model};
        arr[1] = {"Wheel", "id-wheel", &wheel_model};
        arr[2] = {"Focuser", "id-focuser", &focuser_model};
        arr[3] = {"Ghost", "id-ghost", nullptr};
        arr[4] = {"Cam B", "id-cam-b", &camera_model};
        return 5;
    }

    static HToupcam Open(const char*) {
        ++open_calls;
        return open_returns_null ? nullptr : handle(0);
    }

    static int Close(HToupcam) {
        ++close_calls;
        return 0;
    }

    static int write_version(char* out, const char* text) {
        std::strcpy(out, version_hr < 0 ? "refused" : text);
        return version_hr;
    }
    static int get_FwVersion(HToupcam, char* out) { return write_version(out, "4.1.2.20221031"); }
    static int get_HwVersion(HToupcam, char* out) { return write_version(out, "4.0"); }
    static int get_FpgaVersion(HToupcam, char* out) { return write_version(out, "4.34"); }
    static int get_ProductionDate(HToupcam, char* out) { return write_version(out, "20260310"); }

    static int put_ExpoTime(HToupcam, unsigned) { return put_expo_time_hr; }
    // What put_Option was last asked to write, and what the option reads answer: heat 13, fan 14, others 0.
    static inline unsigned long long last_put_option = 0;
    static inline int last_put_option_value = -1;
    static int put_Option(HToupcam, unsigned long long option, int value) {
        last_put_option = option;
        last_put_option_value = value;
        return put_option_hr;
    }
    static int get_Option(HToupcam, unsigned long long option, int* value) {
        *value = option == OPTION_HEAT ? 13 : option == OPTION_FAN ? 14 : 0;
        return 0;
    }

    // get_PixelSize answers 3.76 x 3.8 um at resolution 0 and refuses any other; ST4PlusGuideState answers
    // guide_state_hr.
    static int get_PixelSize(HToupcam, unsigned resolution, float* x, float* y) {
        if (resolution != 0) return kE_INVALIDARG;
        *x = 3.76f;
        *y = 3.8f;
        return 0;
    }
    static inline int guide_state_hr = 0;
    static int ST4PlusGuideState(HToupcam) { return guide_state_hr; }

    static int get_ExpoTime(HToupcam, unsigned* value) {
        *value = 1000;
        return 0;
    }

    static int PullImageV4(HToupcam, void*, int, int, int, FrameInfoV4* info) {
        if (pull_hr == 0) {
            info->v3.width = 640;
            info->v3.height = 480;
        }
        return pull_hr;
    }
};

template <class Brand>
void check_enumerate_cameras_skips_accessories() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;

    const auto cameras = sdk.enumerate_cameras();

    REQUIRE(cameras.size() == 2);
    CHECK(cameras[0].index == 0);
    CHECK(cameras[0].id == "id-cam-a");
    CHECK(cameras[0].name == "Cam A");
    CHECK(cameras[0].max_width == 3000);
    CHECK_FALSE(cameras[0].is_color);
    CHECK(cameras[0].supports_pulse_guide);
    CHECK(cameras[1].index == 1);
    CHECK(cameras[1].id == "id-cam-b");
    CHECK(sdk.enumerate_filter_wheels().size() == 1);
    CHECK(sdk.enumerate_focusers().size() == 1);

    // Put each accessory type first so skipping SDK entry zero loses a device.
    Api::camera_model.flag = Api::FLAG_FILTERWHEEL;
    const auto wheels = sdk.enumerate_filter_wheels();
    Api::camera_model.flag = Api::FLAG_AUTOFOCUSER;
    const auto focusers = sdk.enumerate_focusers();
    Api::reset();

    REQUIRE(wheels.size() == 3);
    CHECK(wheels[0].index == 0);
    CHECK(wheels[1].index == 1);
    REQUIRE(focusers.size() == 3);
    CHECK(focusers[0].index == 0);
    CHECK(focusers[1].index == 1);
}

template <class Brand>
void check_shared_open_ledger() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;

    // A failed open publishes nothing: the next open calls Open again.
    Api::open_returns_null = true;
    try {
        sdk.open_camera_by_id("id-cam-a");
        FAIL("open over a null Open did not throw");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::NotConnected);
        CHECK(std::string(e.what()) == std::string(Brand::kPrefix) + "_Open returned null (camera not available)");
    }
    CHECK(Api::open_calls == 1);
    Api::open_returns_null = false;

    // Camera, focuser and filter wheel on one id share one Open.
    const HToupcam h = sdk.open_camera_by_id("id-cam-a");
    CHECK(h == Api::handle(0));
    CHECK(Api::open_calls == 2);
    CHECK(sdk.open_focuser_by_id("id-cam-a") == h);
    CHECK(sdk.open_filter_wheel_by_id("id-cam-a") == h);
    CHECK(Api::open_calls == 2);

    // Close fires only for the last holder, and never for a double close.
    sdk.close_camera(h);
    sdk.close_focuser(h);
    CHECK(Api::close_calls == 0);
    sdk.close_filter_wheel(h);
    CHECK(Api::close_calls == 1);
    sdk.close_camera(h);
    CHECK(Api::close_calls == 1);

    // Released means released: the next open is a fresh Open.
    CHECK(sdk.open_camera_by_id("id-cam-a") == h);
    CHECK(Api::open_calls == 3);
    sdk.close_camera(h);
    CHECK(Api::close_calls == 2);
}

template <class Brand>
void check_error_text_names_the_brand_function() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const std::string prefix = Brand::kPrefix;

    Api::put_expo_time_hr = kE_INVALIDARG;
    try {
        sdk.put_exposure_us(Api::handle(0), 1000);
        FAIL("put_exposure_us over E_INVALIDARG did not throw");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()) == prefix + "_put_ExpoTime: E_INVALIDARG");
        CHECK(e.error_code() == AlpacaError::InvalidValue);
    }

    Api::put_option_hr = kE_INVALIDARG;
    try {
        sdk.put_binning(Api::handle(0), 2);
        FAIL("put_binning over E_INVALIDARG did not throw");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()) == prefix + "_put_Option(BINNING): E_INVALIDARG");
    }
}

template <class Brand>
void check_pull_image() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const HToupcam h = Api::handle(0);
    unsigned width = 0;
    unsigned height = 0;

    CHECK(sdk.pull_image(h, nullptr, 16, 0, width, height));
    CHECK(width == 640);
    CHECK(height == 480);

    // No frame waiting (an event that was not a frame, or one already pulled): false, not a throw.
    Api::pull_hr = kE_PENDING;
    CHECK_FALSE(sdk.pull_image(h, nullptr, 16, 0, width, height));

    Api::pull_hr = kE_INVALIDARG;
    try {
        (void)sdk.pull_image(h, nullptr, 16, 0, width, height);
        FAIL("pull_image over E_INVALIDARG did not throw");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()) == std::string(Brand::kPrefix) + "_PullImageV4: E_INVALIDARG");
    }
}

template <class Brand>
void check_version_reads() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const HToupcam h = Api::handle(0);

    CHECK(sdk.get_firmware_version(h) == "4.1.2.20221031");
    CHECK(sdk.get_hw_version(h) == "4.0");
    CHECK(sdk.get_fpga_version(h) == "4.34");
    CHECK(sdk.get_production_date(h) == "20260310");

    // A model without the value refuses the read (E_NOTIMPL): an empty string, not a throw and not the buffer.
    Api::version_hr = kE_NOTIMPL;
    CHECK(sdk.get_firmware_version(h).empty());
    CHECK(sdk.get_hw_version(h).empty());
    CHECK(sdk.get_fpga_version(h).empty());
    CHECK(sdk.get_production_date(h).empty());
}

template <class Brand>
void check_bit_depth_ladder() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    // The widest raw flag the model carries sets the depth; a model with none is 8-bit.
    const std::pair<unsigned long long, int> ladder[] = {{Api::FLAG_RAW16, 16}, {Api::FLAG_RAW14, 14},
                                                         {Api::FLAG_RAW12, 12}, {Api::FLAG_RAW11, 11},
                                                         {Api::FLAG_RAW10, 10}, {0, 8}};
    for (const auto& [flag, depth] : ladder) {
        Api::camera_model.flag = Api::FLAG_MONO | flag;
        const auto cameras = sdk.enumerate_cameras();
        REQUIRE(cameras.size() == 2);
        CHECK(cameras[0].bit_depth_max == depth);
    }
    Api::reset();
}

template <class Brand>
void check_option_accessors_use_their_own_option() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const HToupcam h = Api::handle(0);

    CHECK(sdk.get_heat(h) == 13);
    CHECK(sdk.get_fan(h) == 14);

    CHECK(sdk.get_filter_wheel_position(h) == 0);  // slot zero is stationary
    sdk.set_filter_wheel_position(h, 0x1104);
    CHECK(Api::last_put_option == Api::OPTION_FILTERWHEEL_POSITION);
    CHECK(Api::last_put_option_value == 0x04);  // the low byte only: the direction bit stays 0
}

template <class Brand>
void check_frame_output_defaults() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const HToupcam h = Api::handle(0);

    int width = 640;
    int height = 480;
    sdk.get_size(h, width, height);
    CHECK(width == 0);
    CHECK(height == 0);

    width = 320;
    height = 240;
    sdk.get_final_size(h, width, height);
    CHECK(width == 0);
    CHECK(height == 0);

    unsigned four_cc = 1;
    unsigned bits = 16;
    sdk.get_raw_format(h, four_cc, bits);
    CHECK(four_cc == 0);
    CHECK(bits == 0);
}

template <class Brand>
void check_pixel_size_and_guiding() {
    using Api = FakeApi<Brand>;
    Api::reset();
    ToupcamFamilySDK<Api> wrapper;
    ToupTekSDK& sdk = wrapper;
    const HToupcam h = Api::handle(0);

    float x = -1.0f;
    float y = -1.0f;
    sdk.get_pixel_size(h, 0, x, y);
    CHECK(x == 3.76f);
    CHECK(y == 3.8f);
    sdk.get_pixel_size(h, 1, x, y);  // a refused read reports 0 x 0, not a throw
    CHECK(x == 0.0f);
    CHECK(y == 0.0f);

    // S_OK is guiding, S_FALSE (1) is a different success meaning not guiding, a failure throws.
    Api::guide_state_hr = 0;
    CHECK(sdk.is_guiding(h));
    Api::guide_state_hr = 1;
    CHECK_FALSE(sdk.is_guiding(h));
    Api::guide_state_hr = kE_INVALIDARG;
    CHECK_THROWS_AS(sdk.is_guiding(h), AlpacaException);
}

}  // namespace

// Falsified by: toupcam_family_sdk.h:284 the FLAG_RAW11 bit depth assigned a constant other than 11.
TEST_CASE("ToupcamFamilySDK - the maximum raw bit depth follows the widest raw flag",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_bit_depth_ladder<ToupcamBrand>(); }
    SECTION("Altaircam") { check_bit_depth_ladder<AltairBrand>(); }
}

// Falsified by: toupcam_family_sdk.h:595 (get_heat), :608 (get_fan) and :855 (the filter wheel position write)
// replacing the SDK call with a constant, or :855 OR-ing the position with 0xff instead of masking it.
TEST_CASE("ToupcamFamilySDK - heat, fan and filter wheel position reads and writes use their own option",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_option_accessors_use_their_own_option<ToupcamBrand>(); }
    SECTION("Altaircam") { check_option_accessors_use_their_own_option<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - size and raw format outputs default to zero when the SDK leaves them untouched",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_frame_output_defaults<ToupcamBrand>(); }
    SECTION("Altaircam") { check_frame_output_defaults<AltairBrand>(); }
}

// Falsified by: toupcam_family_sdk.h:689 treating S_OK from get_PixelSize as a refusal (`< 0` to `<= 0`), and :714
// answering is_guiding for every code but S_OK (`==` to `!=`).
TEST_CASE("ToupcamFamilySDK - pixel size reads and the guiding state tell success from refusal",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_pixel_size_and_guiding<ToupcamBrand>(); }
    SECTION("Altaircam") { check_pixel_size_and_guiding<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - enumerate_cameras skips filter wheels, focusers and model-less entries",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_enumerate_cameras_skips_accessories<ToupcamBrand>(); }
    SECTION("Altaircam") { check_enumerate_cameras_skips_accessories<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - shared open ledger rolls back a failed open and ignores a double close",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_shared_open_ledger<ToupcamBrand>(); }
    SECTION("Altaircam") { check_shared_open_ledger<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - SDK errors are named <prefix>_<function>", "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_error_text_names_the_brand_function<ToupcamBrand>(); }
    SECTION("Altaircam") { check_error_text_names_the_brand_function<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - pull_image answers false on E_PENDING and throws on an SDK error",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_pull_image<ToupcamBrand>(); }
    SECTION("Altaircam") { check_pull_image<AltairBrand>(); }
}

TEST_CASE("ToupcamFamilySDK - version reads return the SDK text and an empty string on a refusal",
          "[touptek][altair][toupcam_family][unit]") {
    SECTION("Toupcam") { check_version_reads<ToupcamBrand>(); }
    SECTION("Altaircam") { check_version_reads<AltairBrand>(); }
}
