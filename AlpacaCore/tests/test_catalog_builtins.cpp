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

// The built-in descriptors (open-astro#664, Part D): what
// register_builtin_schemas() and register_builtin_factories() put into a
// catalog. The schema half compiles in every build, so the first two cases
// run vendors-off too; the factory-selection cases need the Astroasis driver.
// Fake-only: Astroasis has no fake, so factory selection is observed through
// the connect refusal each factory produces without hardware (the fixed-path
// factory names the node it failed to open; the by-index factory reports the
// USB scan). Neither opens a real focuser: the path does not exist and the
// index is far beyond any bus.

#include <alpacacore/catalog/builtin_catalog.h>
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/focuser_driver.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/power_port_state_store.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "loopback_http_server.h"
#include "power_port_test_dir.h"

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>

#include "../src/catalog/builtin_descriptors.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>

#include "../src/catalog/builtin_descriptors.h"
#include "fake_serial_streamer.h"
#include "fake_usb_serial_tree.h"
#include "fake_wandererastro_rotator.h"
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <termios.h>

#include "device_location_test_dir.h"
#include "fake_ioptron_ieaf.h"
#include "fake_ioptron_mount.h"
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
#include <alpacacore/vendor/gemini/gemini_flatpanel_protocol_wrapper.h>
#include <alpacacore/vendor/gemini/gemini_pdh_protocol_wrapper.h>
#include <alpacacore/vendor/gemini/gemini_protocol_wrapper.h>

#include "device_location_test_dir.h"
#include "fake_gemini_flatpanel_lite.h"
#include "fake_gemini_focuser.h"
#include "fake_gemini_pdh.h"
#include "fake_usb_serial_tree.h"
#endif

using namespace alpacacore;
using namespace alpacacore::catalog;
using alpacacore::test::require_alpaca_error;

namespace {

const DeviceKey kAstroasisKey{"astroasis", DeviceType::Focuser};

const DescriptorView* find_view(const std::vector<DescriptorView>& views, const DeviceKey& key) {
    for (const DescriptorView& v : views) {
        if (v.key == key) return &v;
    }
    return nullptr;
}

const FieldRef* find_field(std::span<const FieldRef> fields, std::string_view key) {
    for (const FieldRef& f : fields) {
        if (key == f.key) return &f;
    }
    return nullptr;
}

DeviceCatalog builtin_catalog() {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
    return catalog;
}

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Astroasis focuser in every build",
          "[catalog][astroasis][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kAstroasisKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Astroasis Oasis Focuser");
    CHECK(v->build_option == "ALPACACORE_ENABLE_ASTROASIS");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    REQUIRE(v->fields.size() == 2);
    CHECK(std::string_view(v->fields[0].key) == "hidPath");
    CHECK(std::string_view(v->fields[1].key) == "focuserIndex");

    const FieldRef* hid = find_field(v->fields, "hidPath");
    REQUIRE(hid != nullptr);
    CHECK(hid->kind == FieldRef::Kind::String);
    CHECK(hid->role == Role::PortPath);
    CHECK_FALSE(hid->required);
    CHECK_FALSE(hid->applies_when.has_value());
    CHECK(hid->allowed_values.empty());
    CHECK_FALSE(hid->min.has_value());
    CHECK_FALSE(hid->max.has_value());
    REQUIRE(std::holds_alternative<std::string>(hid->default_value));
    CHECK(std::get<std::string>(hid->default_value).empty());

    const FieldRef* index = find_field(v->fields, "focuserIndex");
    REQUIRE(index != nullptr);
    CHECK(index->kind == FieldRef::Kind::Int);
    CHECK(index->role == Role::EnumerationIndex);
    CHECK_FALSE(index->required);
    CHECK_FALSE(index->applies_when.has_value());
    CHECK(index->allowed_values.empty());
    CHECK_FALSE(index->min.has_value());  // ALP-271: no range declared, see astroasis_fields.h
    CHECK_FALSE(index->max.has_value());  // F2 pins no range for focuserIndex either
    REQUIRE(std::holds_alternative<std::int64_t>(index->default_value));
    CHECK(std::get<std::int64_t>(index->default_value) == 0);

    // No rule on focuserIndex: a negative index passes through unchanged from
    // both sources -- the arm it replaces never validated the index either.
    DeviceConfig negative;
    negative.set("focuserIndex", std::int64_t{-1});
    const auto negative_api = catalog.normalize(kAstroasisKey, negative, Source::Api);
    CHECK_FALSE(negative_api.rejection.has_value());
    const auto negative_persisted = catalog.normalize(kAstroasisKey, negative, Source::Persisted);
    CHECK(negative_persisted.warnings.empty());
    REQUIRE(negative_persisted.config.has("focuserIndex"));
    const ConfigValue* negative_value = negative_persisted.config.find_value("focuserIndex");
    REQUIRE(negative_value != nullptr);
    REQUIRE(std::holds_alternative<std::int64_t>(*negative_value));
    CHECK(std::get<std::int64_t>(*negative_value) == -1);

    // Both keys accepted together, and an empty config normalizes to itself.
    DeviceConfig both;
    both.set("hidPath", std::string{"/dev/hidraw3"});
    both.set("focuserIndex", std::int64_t{2});
    CHECK_FALSE(catalog.normalize(kAstroasisKey, both, Source::Api).rejection.has_value());
    CHECK_FALSE(catalog.normalize(kAstroasisKey, DeviceConfig{}, Source::Api).rejection.has_value());

    // Sanitize keeps both (neither is a secret) and drops an undeclared key.
    both.set("junk", true);
    const DeviceConfig sanitized = catalog.sanitize(kAstroasisKey, both);
    CHECK(sanitized.has("hidPath"));
    CHECK(sanitized.has("focuserIndex"));
    CHECK_FALSE(sanitized.has("junk"));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the Astroasis focuser available only when built",
          "[catalog][astroasis][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kAstroasisKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ASTROASIS
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    // The catalog's own refusal names the build option; the router turns it
    // into the "<Vendor> support not enabled" text F2 pins (open-astro#664 Part C).
    CHECK_THROWS_AS(catalog.create(kAstroasisKey, DeviceConfig{}, 0), std::runtime_error);
    try {
        (void)catalog.create(kAstroasisKey, DeviceConfig{}, 0);
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_ASTROASIS") != std::string::npos);
    }
#endif
}

#ifdef ALPACACORE_ENABLE_ASTROASIS

namespace {

// The connect refusal a driver built from `config` produces with no hardware.
std::string connect_refusal(const DeviceCatalog& catalog, const DeviceConfig& config, int device_number) {
    auto driver = catalog.create(kAstroasisKey, config, device_number);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Focuser);
    CHECK(driver->get_device_number() == device_number);
    CHECK_FALSE(driver->get_connected());
    try {
        driver->set_connected(true);
    } catch (const AlpacaException& e) {
        CHECK_FALSE(driver->get_connected());
        return e.what();
    }
    FAIL("set_connected(true) must throw with no focuser attached");
    return "";
}

}  // namespace

TEST_CASE("Builtin catalog - the Astroasis factory picks the hidPath factory when hidPath is set",
          "[catalog][astroasis][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const std::string path = "/dev/hidraw-alp255-none";
    DeviceConfig config;
    config.set("hidPath", path);
    config.set("focuserIndex", std::int64_t{1000000});  // ignored: hidPath wins, as the arm did it
    const std::string refusal = connect_refusal(catalog, config, 7);
    INFO(refusal);
    CHECK(refusal.find(path) != std::string::npos);
    CHECK(refusal.find("detected on the USB bus") == std::string::npos);
    CHECK(refusal.find("out of range") == std::string::npos);
}

TEST_CASE("Builtin catalog - the Astroasis factory scans by index when hidPath is empty or absent",
          "[catalog][astroasis][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    for (const bool with_empty_path : {true, false}) {
        DeviceConfig config;
        if (with_empty_path) config.set("hidPath", std::string{});
        config.set("focuserIndex", std::int64_t{1000000});
        const std::string refusal = connect_refusal(catalog, config, 8);
        INFO(refusal);
        // No hardware: the scan finds nothing. A bus with a real focuser on it
        // answers the out-of-range index instead; both come from the scan and
        // neither opens a device.
        CHECK((refusal.find("No Astroasis Oasis Focuser detected on the USB bus") != std::string::npos ||
               refusal.find("Focuser index 1000000 out of range") != std::string::npos));
        CHECK(refusal.find("hidraw") == std::string::npos);
    }
}

#endif  // ALPACACORE_ENABLE_ASTROASIS

// ---------------------------------------------------------------------------
// WeeWX (open-astro#731): the second built-in descriptor, same split as
// Astroasis. The schema declares no required/min/max rule: the three refusals
// of the router arm it replaces ("... requires weewxUrl", "... must be greater
// than 0") come from the factory, so a persisted entry that breaks one is still
// not registered, as before the move. The factory also refuses an interval above
// the int range the arm read it in ("... must be at most 2147483647") and a
// timeout above 60000 ms (issue #1718).

namespace {

const DeviceKey kWeeWxKey{"weewx", DeviceType::ObservingConditions};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the WeeWX observing conditions in every build",
          "[catalog][weewx][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kWeeWxKey);
    REQUIRE(v != nullptr);
    // The router's not-enabled and registered texts use the first word.
    CHECK(v->display_name.substr(0, 6) == "WeeWX ");
    CHECK(v->build_option == "ALPACACORE_ENABLE_WEEWX");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    REQUIRE(v->fields.size() == 3);
    CHECK(std::string_view(v->fields[0].key) == "weewxUrl");
    CHECK(std::string_view(v->fields[1].key) == "pollIntervalSeconds");
    CHECK(std::string_view(v->fields[2].key) == "timeoutMs");

    for (const FieldRef& f : v->fields) {
        INFO(f.key);
        // Url: the API refuses another scheme and a URL without end.
        CHECK(f.role == (std::string_view(f.key) == "weewxUrl" ? Role::Url : Role::Plain));
        CHECK_FALSE(f.required);
        CHECK_FALSE(f.applies_when.has_value());
        CHECK(f.allowed_values.empty());
        CHECK_FALSE(f.min.has_value());
        CHECK_FALSE(f.max.has_value());
    }
    const FieldRef* url = find_field(v->fields, "weewxUrl");
    REQUIRE(url != nullptr);
    CHECK(url->kind == FieldRef::Kind::String);
    REQUIRE(std::holds_alternative<std::string>(url->default_value));
    CHECK(std::get<std::string>(url->default_value).empty());
    const FieldRef* poll = find_field(v->fields, "pollIntervalSeconds");
    REQUIRE(poll != nullptr);
    CHECK(poll->kind == FieldRef::Kind::Int);
    REQUIRE(std::holds_alternative<std::int64_t>(poll->default_value));
    CHECK(std::get<std::int64_t>(poll->default_value) == 900);
    const FieldRef* timeout = find_field(v->fields, "timeoutMs");
    REQUIRE(timeout != nullptr);
    CHECK(timeout->kind == FieldRef::Kind::Int);
    REQUIRE(std::holds_alternative<std::int64_t>(timeout->default_value));
    CHECK(std::get<std::int64_t>(timeout->default_value) == 5000);

    // No rule in the schema: a missing URL and zero values pass normalize
    // unchanged from both sources (the factory refuses them instead).
    DeviceConfig zeros;
    zeros.set("pollIntervalSeconds", std::int64_t{0});
    zeros.set("timeoutMs", std::int64_t{0});
    CHECK_FALSE(catalog.normalize(kWeeWxKey, zeros, Source::Api).rejection.has_value());
    const auto zeros_persisted = catalog.normalize(kWeeWxKey, zeros, Source::Persisted);
    CHECK(zeros_persisted.warnings.empty());
    CHECK(zeros_persisted.config.has("pollIntervalSeconds"));
    CHECK(zeros_persisted.config.has("timeoutMs"));

    // Sanitize keeps all three (none is a secret) and drops an undeclared key.
    DeviceConfig all;
    all.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    all.set("pollIntervalSeconds", std::int64_t{300});
    all.set("timeoutMs", std::int64_t{2500});
    all.set("cameraIndex", std::int64_t{1});
    const DeviceConfig sanitized = catalog.sanitize(kWeeWxKey, all);
    CHECK(sanitized.has("weewxUrl"));
    CHECK(sanitized.has("pollIntervalSeconds"));
    CHECK(sanitized.has("timeoutMs"));
    CHECK_FALSE(sanitized.has("cameraIndex"));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the WeeWX observing conditions available only when built",
          "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kWeeWxKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_WEEWX
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kWeeWxKey, DeviceConfig{}, 0), std::runtime_error);
    try {
        (void)catalog.create(kWeeWxKey, DeviceConfig{}, 0);
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_WEEWX") != std::string::npos);
    }
#endif
}

// ---------------------------------------------------------------------------
// OpenWeather (issue #3195): the ranges live in the schema, so normalize refuses an API config out of range and turns
// a persisted one into the default; the factory refuses only an empty key.

namespace {

const DeviceKey kOpenMeteoKey{"openmeteo", DeviceType::ObservingConditions};
const DeviceKey kOpenWeatherKey{"openweather", DeviceType::ObservingConditions};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the OpenWeather observing conditions in every build",
          "[catalog][openweather][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOpenWeatherKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "OpenWeather Observing Conditions");
    CHECK(v->build_option == "ALPACACORE_ENABLE_OPENWEATHER");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 5);
    CHECK(std::string_view(v->fields[0].key) == "apiKey");
    CHECK(std::string_view(v->fields[1].key) == "latitude");
    CHECK(std::string_view(v->fields[2].key) == "longitude");
    CHECK(std::string_view(v->fields[3].key) == "pollIntervalSeconds");
    CHECK(std::string_view(v->fields[4].key) == "timeoutMs");
    for (const FieldRef& f : v->fields) {
        INFO(f.key);
        const bool key = std::string_view(f.key) == "apiKey";
        CHECK(f.role == (key ? Role::Secret : Role::Plain));  // issue #3195: the key is kept apart, never returned
        CHECK(f.required == key);
    }

    DeviceConfig good;
    good.set("apiKey", std::string{"0123456789abcdef"});
    good.set("latitude", 52.52);
    good.set("longitude", 13.405);
    CHECK_FALSE(catalog.normalize(kOpenWeatherKey, good, Source::Api).rejection.has_value());

    DeviceConfig no_key;
    no_key.set("latitude", 52.52);
    CHECK(catalog.normalize(kOpenWeatherKey, no_key, Source::Api).rejection.has_value());

    for (const auto& [key, value] :
         std::vector<std::pair<const char*, ConfigValue>>{{"latitude", 90.5},
                                                          {"longitude", -180.5},
                                                          {"pollIntervalSeconds", std::int64_t{60}},
                                                          {"pollIntervalSeconds", std::int64_t{3601}},
                                                          {"timeoutMs", std::int64_t{0}},
                                                          {"timeoutMs", std::int64_t{60001}}}) {
        INFO(key);
        DeviceConfig bad = good;
        bad.set(key, value);
        CHECK(catalog.normalize(kOpenWeatherKey, bad, Source::Api).rejection.has_value());
        CHECK_FALSE(catalog.normalize(kOpenWeatherKey, bad, Source::Persisted).warnings.empty());
    }

    good.set("cameraIndex", std::int64_t{1});
    const DeviceConfig sanitized = catalog.sanitize(kOpenWeatherKey, good);
    CHECK_FALSE(sanitized.has("apiKey"));  // decision 0004 rule 5: sanitize drops a Secret field
    CHECK(sanitized.has("latitude"));
    CHECK_FALSE(sanitized.has("cameraIndex"));
}

TEST_CASE(
    "Builtin catalog - register_builtin_factories makes the OpenWeather observing conditions available only "
    "when built",
    "[catalog][openweather][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOpenWeatherKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_OPENWEATHER
    CHECK(v->available);
    DeviceConfig config;
    config.set("apiKey", std::string{"0123456789abcdef"});
    config.set("latitude", 52.52);
    config.set("longitude", 13.405);
    const auto driver =
        catalog.create(kOpenWeatherKey, catalog.normalize(kOpenWeatherKey, config, Source::Api).config, 4);
    REQUIRE(driver);
    CHECK(driver->get_device_number() == 4);
    CHECK(driver->get_description() == "OpenWeather current weather at 52.5200, 13.4050");

    config.set("apiKey", std::string{});
    try {
        (void)catalog.create(kOpenWeatherKey, config, 0);
        FAIL("an empty apiKey was accepted");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidValue);
        CHECK(std::string(e.what()) == "OpenWeather observing conditions requires apiKey");
    }
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kOpenWeatherKey, DeviceConfig{}, 0), std::runtime_error);
#endif
}

// ---------------------------------------------------------------------------
// Allsky camera (issue #3761): the ranges live in the schema, so normalize refuses an API config out of range; the
// factory refuses an empty imageUrl, and the driver a URL that is not http or https.

namespace {

const DeviceKey kAllskyKey{"allsky", DeviceType::ObservingConditions};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the allsky observing conditions in every build",
          "[catalog][allsky][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kAllskyKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Allsky camera (cloud cover)");
    CHECK(v->build_option == "ALPACACORE_ENABLE_ALLSKY");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 9);
    CHECK(std::string_view(v->fields[0].key) == "imageUrl");
    CHECK(v->fields[0].required);

    DeviceConfig good;
    good.set("imageUrl", std::string{"https://example.org/allsky/image.jpg"});
    CHECK_FALSE(catalog.normalize(kAllskyKey, good, Source::Api).rejection.has_value());
    CHECK(catalog.normalize(kAllskyKey, DeviceConfig{}, Source::Api).rejection.has_value());
    for (const auto& [key, value] :
         std::vector<std::pair<const char*, ConfigValue>>{{"latitude", 90.5},
                                                          {"longitude", -180.5},
                                                          {"clearSkyStars", std::int64_t{9}},
                                                          {"roiRadius", 0.01},
                                                          {"pollIntervalSeconds", std::int64_t{29}},
                                                          {"timeoutSeconds", std::int64_t{601}}}) {
        INFO(key);
        DeviceConfig bad = good;
        bad.set(key, value);
        CHECK(catalog.normalize(kAllskyKey, bad, Source::Api).rejection.has_value());
    }
}

TEST_CASE(
    "Builtin catalog - register_builtin_factories makes the allsky observing conditions available only when built",
    "[catalog][allsky][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kAllskyKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ALLSKY
    CHECK(v->available);
    DeviceConfig config;
    config.set("imageUrl", std::string{"https://example.org/allsky/image.jpg"});
    config.set("clearSkyStars", std::int64_t{220});
    const auto driver = catalog.create(kAllskyKey, catalog.normalize(kAllskyKey, config, Source::Api).config, 4);
    REQUIRE(driver);
    CHECK(driver->get_device_number() == 4);
    CHECK(driver->get_connected() == false);
    CHECK(driver->get_name() == "Allsky Camera");

    config.set("imageUrl", std::string{});
    try {
        (void)catalog.create(kAllskyKey, config, 0);
        FAIL("an empty imageUrl was accepted");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::InvalidValue);
        CHECK(std::string(e.what()) == "Allsky observing conditions requires imageUrl");
    }
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kAllskyKey, DeviceConfig{}, 0), std::runtime_error);
#endif
}

// ---------------------------------------------------------------------------
// SVBONY camera: schema in every build, factory only when built.

namespace {

const DeviceKey kSvbonyKey{"svbony", DeviceType::Camera};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the SVBONY camera in every build",
          "[catalog][svbony][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSvbonyKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name.substr(0, 7) == "SVBONY ");
    CHECK(v->build_option == "ALPACACORE_ENABLE_SVBONY");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 3);
    CHECK(find_field(v->fields, "serialNumber") != nullptr);
    CHECK(find_field(v->fields, "cameraName") != nullptr);
    const FieldRef& index = v->fields[0];
    CHECK(std::string_view(index.key) == "cameraIndex");
    CHECK(index.kind == FieldRef::Kind::Int);
    CHECK(index.role == Role::EnumerationIndex);
    CHECK_FALSE(index.required);
    REQUIRE(index.min.has_value());
    CHECK(*index.min == 0.0);
    REQUIRE(index.max.has_value());
    CHECK(*index.max == static_cast<double>(std::numeric_limits<int>::max()));
    REQUIRE(std::holds_alternative<std::int64_t>(index.default_value));
    CHECK(std::get<std::int64_t>(index.default_value) == 0);

    // A negative or above-INT_MAX index is refused at save time, before the
    // factory's static_cast<int> could wrap it.
    for (const std::int64_t bad : {std::int64_t{-1}, std::int64_t{std::numeric_limits<int>::max()} + 1}) {
        DeviceConfig config;
        config.set("cameraIndex", bad);
        const auto api = catalog.normalize(kSvbonyKey, config, Source::Api);
        CHECK(api.rejection.has_value());
    }
    DeviceConfig edge;
    edge.set("cameraIndex", std::int64_t{std::numeric_limits<int>::max()});
    CHECK_FALSE(catalog.normalize(kSvbonyKey, edge, Source::Api).rejection.has_value());

    for (const auto* field : {"serialNumber", "cameraName"}) {
        DeviceConfig invalid;
        invalid.set(field, std::string(32, 'A'));
        CHECK_FALSE(catalog.normalize(kSvbonyKey, invalid, Source::Api).rejection);
        for (const auto& value : {std::string(33, 'A'), std::string("control\n")}) {
            invalid.set(field, value);
            CHECK(catalog.normalize(kSvbonyKey, invalid, Source::Api).rejection);
            const auto stored = catalog.normalize(kSvbonyKey, invalid, Source::Persisted);
            CHECK_FALSE(stored.warnings.empty());
            CHECK(stored.config.has(field) == (std::string_view(field) == "serialNumber"));
        }
    }

    // Sanitize keeps cameraIndex and drops undeclared keys (cameraId).
    DeviceConfig all;
    all.set("cameraIndex", std::int64_t{2});
    all.set("cameraId", std::string{"x"});
    const DeviceConfig sanitized = catalog.sanitize(kSvbonyKey, all);
    CHECK(sanitized.has("cameraIndex"));
    CHECK_FALSE(sanitized.has("cameraId"));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the SVBONY camera available only when built",
          "[catalog][svbony][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSvbonyKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_SVBONY
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kSvbonyKey, DeviceConfig{}, 0), std::runtime_error);
    try {
        (void)catalog.create(kSvbonyKey, DeviceConfig{}, 0);
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_SVBONY") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - the Altair camera factory is available only when built", "[catalog][altair][unit]") {
    const DeviceKey key{"altair", DeviceType::Camera};
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* view = find_view(views, key);
    REQUIRE(view != nullptr);
#ifdef ALPACACORE_ENABLE_ALTAIR
    CHECK(view->available);
#else
    CHECK_FALSE(view->available);
#endif
}

// ---------------------------------------------------------------------------
// gphoto camera: schema in every build, factory only when built.

namespace {

const DeviceKey kGphotoKey{"gphoto", DeviceType::Camera};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the gphoto camera in every build",
          "[catalog][gphoto][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kGphotoKey);
    REQUIRE(v != nullptr);
    // The vendor-off refusal text takes the label from the first word.
    CHECK(v->display_name.substr(0, 7) == "gphoto ");
    CHECK(v->build_option == "ALPACACORE_ENABLE_GPHOTO");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 3);
    CHECK(std::string_view(v->fields[0].key) == "cameraIndex");
    CHECK(std::string_view(v->fields[1].key) == "mirrorLockupSettleMs");
    CHECK(std::string_view(v->fields[2].key) == "longExposureNR");
    const FieldRef& index = v->fields[0];
    CHECK(index.kind == FieldRef::Kind::Int);
    CHECK(index.role == Role::EnumerationIndex);
    CHECK_FALSE(index.required);
    CHECK_FALSE(index.min.has_value());
    CHECK_FALSE(index.max.has_value());
    REQUIRE(std::holds_alternative<std::int64_t>(index.default_value));
    CHECK(std::get<std::int64_t>(index.default_value) == 0);

    // Mirror lock-up settle: 500 to 10000 ms, default 2000 (#1062).
    const FieldRef& settle = v->fields[1];
    CHECK(settle.kind == FieldRef::Kind::Int);
    CHECK(settle.role == Role::Plain);
    CHECK_FALSE(settle.required);
    CHECK(settle.min == std::optional<double>{500});
    CHECK(settle.max == std::optional<double>{10000});
    REQUIRE(std::holds_alternative<std::int64_t>(settle.default_value));
    CHECK(std::get<std::int64_t>(settle.default_value) == 2000);

    // Long-exposure NR: camera (default, write nothing) | off | on.
    const FieldRef& lenr = v->fields[2];
    CHECK(lenr.kind == FieldRef::Kind::String);
    CHECK(lenr.role == Role::Plain);
    CHECK_FALSE(lenr.required);
    REQUIRE(lenr.allowed_values.size() == 3);
    CHECK(std::string_view(lenr.allowed_values[0]) == "camera");
    CHECK(std::string_view(lenr.allowed_values[1]) == "off");
    CHECK(std::string_view(lenr.allowed_values[2]) == "on");
    REQUIRE(std::holds_alternative<std::string>(lenr.default_value));
    CHECK(std::get<std::string>(lenr.default_value) == "camera");

    DeviceConfig all;
    all.set("cameraIndex", std::int64_t{2});
    all.set("cameraId", std::string{"x"});
    all.set("mirrorLockupSettleMs", std::int64_t{3500});
    all.set("longExposureNR", std::string{"on"});
    const DeviceConfig sanitized = catalog.sanitize(kGphotoKey, all);
    CHECK(sanitized.has("cameraIndex"));
    CHECK_FALSE(sanitized.has("cameraId"));
    const ConfigValue* kept_settle = sanitized.find_value("mirrorLockupSettleMs");
    REQUIRE(kept_settle != nullptr);
    CHECK(std::get<std::int64_t>(*kept_settle) == 3500);
    const ConfigValue* kept_lenr = sanitized.find_value("longExposureNR");
    REQUIRE(kept_lenr != nullptr);
    CHECK(std::get<std::string>(*kept_lenr) == "on");
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the gphoto camera available only when built",
          "[catalog][gphoto][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kGphotoKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_GPHOTO
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kGphotoKey, DeviceConfig{}, 0), std::runtime_error);
    try {
        (void)catalog.create(kGphotoKey, DeviceConfig{}, 0);
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_GPHOTO") != std::string::npos);
    }
#endif
}

// ---------------------------------------------------------------------------
// Player One camera, Phoenix filter wheel and thermal switch: schemas in every
// build, factories only when built.

namespace {

const DeviceKey kPlayerOneCameraKey{"playerone", DeviceType::Camera};
const DeviceKey kPlayerOneWheelKey{"playerone", DeviceType::FilterWheel};
const DeviceKey kPlayerOneSwitchKey{"playerone", DeviceType::Switch};

void check_index_field(const FieldRef& f, std::string_view key, double min = 0.0) {
    CHECK(std::string_view(f.key) == key);
    CHECK(f.kind == FieldRef::Kind::Int);
    CHECK(f.role == Role::EnumerationIndex);
    CHECK_FALSE(f.required);
    REQUIRE(f.min.has_value());
    CHECK(*f.min == min);
    REQUIRE(f.max.has_value());
    CHECK(*f.max == static_cast<double>(std::numeric_limits<int>::max()));
    REQUIRE(std::holds_alternative<std::int64_t>(f.default_value));
    CHECK(std::get<std::int64_t>(f.default_value) == 0);
}

}  // namespace

TEST_CASE("Builtin catalog - Player One index range refuses values the int cast would wrap",
          "[catalog][playerone][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    // The thermal switch also takes -1, Auto (the one camera with a heater or fan).
    struct Target {
        DeviceKey key;
        const char* field;
        std::int64_t lowest;
    };
    const Target targets[]{{kPlayerOneCameraKey, "cameraIndex", 0},
                           {{"ioptron", DeviceType::Camera}, "cameraIndex", 0},
                           {kPlayerOneSwitchKey, "cameraIndex", -1},
                           {kPlayerOneWheelKey, "filterwheelIndex", 0}};
    for (const auto& [key, field, lowest] : targets) {
        for (const std::int64_t bad : {std::int64_t{1} << 31, lowest - 1}) {
            INFO(std::string(field) + " = " + std::to_string(bad));
            DeviceConfig config;
            config.set(field, bad);
            const auto result = catalog.normalize(key, config, Source::Api);
            REQUIRE(result.rejection.has_value());
            CHECK(result.rejection->find(field) != std::string::npos);
            // A camera must never learn the serial of camera zero from an invalid saved index.
            const auto persisted = catalog.normalize(key, config, Source::Persisted);
            CHECK_FALSE(persisted.rejection.has_value());
            CHECK(persisted.config.has(field) == (key.type == DeviceType::Camera));
            CHECK_FALSE(persisted.warnings.empty());
        }
        for (const std::int64_t good : {lowest, std::int64_t{0}, std::int64_t{std::numeric_limits<int>::max()}}) {
            DeviceConfig config;
            config.set(field, good);
            CHECK_FALSE(catalog.normalize(key, config, Source::Api).rejection.has_value());
        }
    }
}

TEST_CASE("Builtin catalog - Player One switch serial refuses control bytes and keeps a clean one",
          "[catalog][playerone][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig forged;
    forged.set("cameraIndex", std::int64_t{1});
    forged.set("serialNumber", std::string("POA\nforged"));
    const auto api = catalog.normalize(kPlayerOneSwitchKey, forged, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(api.rejection->find("serialNumber") != std::string::npos);
    // A stored entry loses the serial, keeps its index, and still registers.
    const auto persisted = catalog.normalize(kPlayerOneSwitchKey, forged, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK_FALSE(persisted.config.has("serialNumber"));
    CHECK(persisted.config.has("cameraIndex"));
    CHECK_FALSE(persisted.warnings.empty());

    DeviceConfig clean;
    clean.set("serialNumber", std::string("POA0123456"));
    const auto ok = catalog.normalize(kPlayerOneSwitchKey, clean, Source::Api);
    CHECK_FALSE(ok.rejection.has_value());
    CHECK(ok.config.has("serialNumber"));
}

// Falsified by: playerone_schema.cpp:41 `byte < 0x20` becomes `<=` (a space is refused); :43 serial.size() becomes 42
// or 0 (a 65-byte serial is kept); :43 `> 64` becomes `>=` (a 64-byte serial is refused).
TEST_CASE("Builtin catalog - Player One switch serial takes a space and 64 bytes and refuses 65",
          "[catalog][playerone][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto with_serial = [](const std::string& serial) {
        DeviceConfig config;
        config.set("serialNumber", serial);
        return config;
    };

    CHECK_FALSE(catalog.normalize(kPlayerOneSwitchKey, with_serial("POA 01"), Source::Api).rejection.has_value());
    CHECK_FALSE(
        catalog.normalize(kPlayerOneSwitchKey, with_serial(std::string(64, 'S')), Source::Api).rejection.has_value());

    const DeviceConfig too_long = with_serial(std::string(65, 'S'));
    CHECK(catalog.normalize(kPlayerOneSwitchKey, too_long, Source::Api).rejection.value_or("") ==
          "Invalid value for serialNumber");
    const auto persisted = catalog.normalize(kPlayerOneSwitchKey, too_long, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK_FALSE(persisted.config.has("serialNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Player One devices in every build",
          "[catalog][playerone][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kPlayerOneCameraKey, kPlayerOneWheelKey, kPlayerOneSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        // Two words: the router's first-word default would say "Player".
        CHECK(v->vendor_label == "Player One");
        CHECK(v->build_option == "ALPACACORE_ENABLE_PLAYERONE");
        CHECK_FALSE(v->available);
    }

    const DescriptorView* camera = find_view(views, kPlayerOneCameraKey);
    REQUIRE(camera->fields.size() == 3);
    CHECK(std::string_view(camera->fields[1].key) == "serialNumber");
    CHECK(std::string_view(camera->fields[2].key) == "cameraName");
    check_index_field(camera->fields[0], "cameraIndex");
    // The thermal switch binds to a camera by its index (-1 is Auto) or its serial.
    const DescriptorView* sw = find_view(views, kPlayerOneSwitchKey);
    REQUIRE(sw->fields.size() == 2);
    check_index_field(sw->fields[0], "cameraIndex", -1.0);
    CHECK(std::string_view(sw->fields[1].key) == "serialNumber");
    CHECK(sw->fields[1].kind == FieldRef::Kind::String);
    CHECK_FALSE(sw->fields[1].required);

    const DescriptorView* wheel = find_view(views, kPlayerOneWheelKey);
    REQUIRE(wheel->fields.size() == 2);
    check_index_field(wheel->fields[0], "filterwheelIndex");
    const FieldRef& names = wheel->fields[1];
    CHECK(std::string_view(names.key) == "filterNames");
    CHECK(names.kind == FieldRef::Kind::StringList);
    CHECK_FALSE(names.required);
    REQUIRE(std::holds_alternative<std::vector<std::string>>(names.default_value));
    CHECK(std::get<std::vector<std::string>>(names.default_value).empty());

    // Sanitize keeps each type's own fields, as the deleted router branch did.
    DeviceConfig all;
    all.set("cameraIndex", std::int64_t{3});
    all.set("filterwheelIndex", std::int64_t{2});
    all.set("filterNames", std::vector<std::string>{"L", "R"});
    all.set("switchType", std::string{"x"});
    const DeviceConfig cam_cfg = catalog.sanitize(kPlayerOneCameraKey, all);
    CHECK(cam_cfg.has("cameraIndex"));
    CHECK_FALSE(cam_cfg.has("filterwheelIndex"));
    CHECK_FALSE(cam_cfg.has("filterNames"));
    const DeviceConfig sw_cfg = catalog.sanitize(kPlayerOneSwitchKey, all);
    CHECK(sw_cfg.has("cameraIndex"));
    CHECK_FALSE(sw_cfg.has("switchType"));
    const DeviceConfig wheel_cfg = catalog.sanitize(kPlayerOneWheelKey, all);
    CHECK(wheel_cfg.has("filterwheelIndex"));
    CHECK_FALSE(wheel_cfg.has("cameraIndex"));
    const ConfigValue* kept = wheel_cfg.find_value("filterNames");
    REQUIRE(kept != nullptr);
    REQUIRE(std::holds_alternative<std::vector<std::string>>(*kept));
    CHECK(std::get<std::vector<std::string>>(*kept) == std::vector<std::string>{"L", "R"});
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the Player One devices available only when built",
          "[catalog][playerone][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kPlayerOneCameraKey, kPlayerOneWheelKey, kPlayerOneSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_PLAYERONE
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() without a Player One factory must throw");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_PLAYERONE") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_PLAYERONE
    DeviceConfig thermal;
    thermal.set("serialNumber", std::string("POA-17"));
    auto sw = catalog.create(kPlayerOneSwitchKey, thermal, 3);
    REQUIRE(sw);
    CHECK(sw->get_device_type() == DeviceType::Switch);
    CHECK(sw->get_device_number() == 3);
    // filterNames reaches the driver, as the deleted arm's set_names() did.
    DeviceConfig cfg;
    cfg.set("filterNames", std::vector<std::string>{"L", "R", "G"});
    auto driver = catalog.create(kPlayerOneWheelKey, cfg, 0);
    auto* wheel = dynamic_cast<FilterWheelDriver*>(driver.get());
    REQUIRE(wheel != nullptr);
    CHECK(wheel->get_names() == std::vector<std::string>{"L", "R", "G"});
#endif
}

#ifdef ALPACACORE_ENABLE_PLAYERONE
// Falsified by: playerone_catalog.cpp:45 config.find(kPlayerOneFilterNames) taken as always set (set_names()
// reads an empty optional).
TEST_CASE("Builtin catalog - a Player One wheel made without filterNames has no names", "[catalog][playerone][unit]") {
    auto driver = builtin_catalog().create(kPlayerOneWheelKey, DeviceConfig{}, 0);
    auto* wheel = dynamic_cast<FilterWheelDriver*>(driver.get());
    REQUIRE(wheel != nullptr);
    CHECK(wheel->get_names().empty());
}
#endif

#ifdef ALPACACORE_ENABLE_WEEWX

namespace {

// A loopback HTTP endpoint the WeeWX driver can be pointed at, on the shared test server (issue #1753). Answering,
// it serves a minimal current-conditions payload to every request; silent, it accepts each connection and never
// answers, so the client's own timeout ends the request. `requests()` counts connections accepted. `padding` spaces
// go inside the JSON body (still valid JSON); without `declare_length` the reply carries no Content-Length and the
// body ends when the connection closes.
class LoopbackWeeWx : public alpacacore::test::LoopbackHttpServer {
public:
    explicit LoopbackWeeWx(bool answer, std::size_t padding = 0, bool declare_length = true) {
        set_body("{" + std::string(padding, ' ') + R"("lcd_datasheet":{"current":{"outTemp":{"value":50.0}}}})");
        set_declare_length(declare_length);
        if (!answer) {
            set_mode(Mode::Stall);
        }
    }
    std::string url() const { return LoopbackHttpServer::url("/current.json"); }
};

std::string create_refusal(const DeviceCatalog& catalog, const DeviceConfig& config) {
    try {
        (void)catalog.create(kWeeWxKey, config, 0);
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidValue);
        return e.what();
    }
    FAIL("the WeeWX factory must refuse this config");
    return "";
}

}  // namespace

TEST_CASE("Builtin catalog - the WeeWX factory refuses what the router arm refused, with its text",
          "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig no_url;
    CHECK(create_refusal(catalog, no_url) == "WeeWX observing conditions requires weewxUrl");
    DeviceConfig empty_url;
    empty_url.set("weewxUrl", std::string{});
    CHECK(create_refusal(catalog, empty_url) == "WeeWX observing conditions requires weewxUrl");

    DeviceConfig poll_zero;
    poll_zero.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    poll_zero.set("pollIntervalSeconds", std::int64_t{0});
    CHECK(create_refusal(catalog, poll_zero) == "pollIntervalSeconds must be greater than 0");

    DeviceConfig timeout_negative;
    timeout_negative.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    timeout_negative.set("timeoutMs", std::int64_t{-1});
    CHECK(create_refusal(catalog, timeout_negative) == "timeoutMs must be greater than 0");
}

TEST_CASE("Builtin catalog - the WeeWX factory refuses an interval or timeout above the int range",
          "[catalog][weewx][unit]") {
    // The deleted arm read both fields as int. The schema's Int is 64-bit, and
    // 1e10 s converted to the nanoseconds wait_for() uses overflows, so the poll
    // thread waited 0 ms and fetched back to back.
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig poll_huge;
    poll_huge.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    poll_huge.set("pollIntervalSeconds", std::int64_t{10000000000});
    CHECK(create_refusal(catalog, poll_huge) == "pollIntervalSeconds must be at most 2147483647");

    DeviceConfig timeout_huge;
    timeout_huge.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    timeout_huge.set("timeoutMs", std::int64_t{10000000000});
    CHECK(create_refusal(catalog, timeout_huge) == "timeoutMs must be at most 60000");
}

// #2959 (Mull trial): only the boundary values tell `<=` from `<` and `>` from `>=`.
TEST_CASE("Builtin catalog - the WeeWX factory refuses a timeoutMs of 0", "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig timeout_zero;
    timeout_zero.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    timeout_zero.set("timeoutMs", std::int64_t{0});
    CHECK(create_refusal(catalog, timeout_zero) == "timeoutMs must be greater than 0");
}

TEST_CASE("Builtin catalog - the WeeWX factory accepts a pollIntervalSeconds of INT_MAX", "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    constexpr std::int64_t kIntMax = std::numeric_limits<int>::max();
    DeviceConfig at_max;
    at_max.set("weewxUrl", std::string{"http://weewx.test:8998/current.json"});
    at_max.set("pollIntervalSeconds", kIntMax);
    CHECK(catalog.create(kWeeWxKey, at_max, 0) != nullptr);

    DeviceConfig above_max = at_max;
    above_max.set("pollIntervalSeconds", kIntMax + 1);
    CHECK(create_refusal(catalog, above_max) == "pollIntervalSeconds must be at most 2147483647");
}

TEST_CASE("Builtin catalog - the WeeWX factory caps timeoutMs at 60000", "[catalog][weewx][unit]") {
    // One value governs connect and transfer; INT_MAX ms blocked a fetch for weeks.
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig at_max;
    at_max.set("weewxUrl", std::string{"http://192.0.2.10:8998/current.json"});
    at_max.set("timeoutMs", std::int64_t{60000});
    CHECK(catalog.create(kWeeWxKey, at_max, 0) != nullptr);

    DeviceConfig above_max;
    above_max.set("weewxUrl", std::string{"http://192.0.2.10:8998/current.json"});
    above_max.set("timeoutMs", std::int64_t{60001});
    CHECK(create_refusal(catalog, above_max) == "timeoutMs must be at most 60000");
}

TEST_CASE("Builtin catalog - the WeeWX fetch parses a body at the 1 MiB cap and refuses one past it",
          "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    // The minimal payload is 56 bytes; this padding brings it to exactly 1 MiB.
    constexpr std::size_t kCap = 1024 * 1024;
    constexpr std::size_t kPayload = 56;
    for (const bool declare_length : {true, false}) {
        CAPTURE(declare_length);
        const LoopbackWeeWx at_cap(true, kCap - kPayload, declare_length);
        DeviceConfig ok;
        ok.set("weewxUrl", at_cap.url());
        auto accepted = catalog.create(kWeeWxKey, ok, 7);
        REQUIRE(accepted != nullptr);
        accepted->set_connected(true);
        CHECK(accepted->get_connected());
        accepted->set_connected(false);

        const LoopbackWeeWx over_cap(true, kCap - kPayload + 1, declare_length);
        DeviceConfig big;
        big.set("weewxUrl", over_cap.url());
        auto refused = catalog.create(kWeeWxKey, big, 8);
        REQUIRE(refused != nullptr);
        require_alpaca_error([&] { refused->set_connected(true); }, AlpacaError::DriverException);
        CHECK_FALSE(refused->get_connected());
    }
}

TEST_CASE("Builtin catalog - the WeeWX factory passes weewxUrl and timeoutMs through", "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const LoopbackWeeWx silent(false);
    DeviceConfig config;
    config.set("weewxUrl", silent.url());
    config.set("timeoutMs", std::int64_t{300});
    auto driver = catalog.create(kWeeWxKey, config, 5);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::ObservingConditions);
    CHECK(driver->get_device_number() == 5);

    // The connect reaches this endpoint (the URL) and gives up after about
    // 300 ms (the timeout); the 5000 ms default would still be waiting.
    const auto start = std::chrono::steady_clock::now();
    require_alpaca_error([&] { driver->set_connected(true); }, AlpacaError::DriverException);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    // serve() counts after its own poll() wakes, which a starved runner can
    // schedule after the client has already given up.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (silent.requests() < 1 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(silent.requests() >= 1);
    CHECK(elapsed < std::chrono::milliseconds(3000));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("Builtin catalog - the WeeWX factory passes pollIntervalSeconds through", "[catalog][weewx][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const LoopbackWeeWx server(true);
    DeviceConfig config;
    config.set("weewxUrl", server.url());
    config.set("pollIntervalSeconds", std::int64_t{1});
    auto driver = catalog.create(kWeeWxKey, config, 6);
    REQUIRE(driver != nullptr);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // One fetch at connect, one as the poll thread starts, then one per
    // interval: a third request within 5 s means a 1 s interval, where the
    // 900 s default would leave the count at two.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (server.requests() < 3 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    CHECK(server.requests() >= 3);
    driver->set_connected(false);
}

#endif  // ALPACACORE_ENABLE_WEEWX

// ---------------------------------------------------------------------------
// Sky-Watcher direct (motor controller) telescope (open-astro#744). The first
// telescope descriptor and the first with source-dependent cross-field rules:
// Schema::normalize rejects a config from the API and warns about (or leaves
// alone) a saved one, exactly as the router arm it replaces did (#274, #380,
// #398, #508). The schema cases run in every build; the factory cases need the
// driver and construct without a scan (#659/#660): a nonexistent serial node
// refuses the connect, an auto config is only constructed, never connected.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kSkyWatcherKey{"skywatcher", DeviceType::Telescope};

// Rule 4 (#274): the arm's kMissingSite text, byte for byte.
const std::string kSkyWatcherMissingSite =
    "Site latitude and longitude are required for the Sky-Watcher direct driver: this mount stores no site of its "
    "own, and tracking direction, guide sign and pier side are all hemisphere-dependent";

std::string string_at(const DeviceConfig& config, std::string_view key) {
    const ConfigValue* v = config.find_value(key);
    REQUIRE(v != nullptr);
    REQUIRE(std::holds_alternative<std::string>(*v));
    return std::get<std::string>(*v);
}

// Scalar defaults compared by alternative and value (ConfigValue has no
// operator==: a DeviceConfig record list is not comparable).
bool same_scalar(const ConfigValue& a, const ConfigValue& b) {
    if (a.index() != b.index()) return false;
    if (const auto* s = std::get_if<std::string>(&a)) return *s == std::get<std::string>(b);
    if (const auto* i = std::get_if<std::int64_t>(&a)) return *i == std::get<std::int64_t>(b);
    if (const auto* d = std::get_if<double>(&a)) return *d == std::get<double>(b);
    if (const auto* f = std::get_if<bool>(&a)) return *f == std::get<bool>(b);
    return false;
}

bool any_contains(const std::vector<std::string>& messages, std::string_view fragment) {
    for (const std::string& m : messages) {
        if (m.find(fragment) != std::string::npos) return true;
    }
    return false;
}

// A serial config with a site: the smallest config every rule accepts.
DeviceConfig skywatcher_serial_with_site() {
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", std::string{"/dev/ttyUSB8"});
    config.set("baudRate", std::int64_t{9600});
    config.set("siteLatitude", 51.477833);
    config.set("siteLongitude", -0.0015);
    return config;
}

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the SkyWatcher telescope in every build",
          "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSkyWatcherKey);
    REQUIRE(v != nullptr);
    // One brand spelling (#1818): the web UI shows this and the SynScan
    // descriptor as one "Sky-Watcher" vendor entry, grouped by vendor_label,
    // and the router's "<label> support not enabled" text says Sky-Watcher.
    CHECK(v->display_name == "Sky-Watcher (EQMOD direct)");
    CHECK(v->vendor_label == "Sky-Watcher");
    CHECK(v->build_option == "ALPACACORE_ENABLE_SKYWATCHER");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet

    // Rule 3: the twelve fields the arm read, in this order, with its defaults,
    // then the two motion limits (#436).
    const std::vector<std::string_view> expected_keys{"connectionType",
                                                      "mountIndex",
                                                      "portPath",
                                                      "baudRate",
                                                      "host",
                                                      "udpPort",
                                                      "responseTimeoutMs",
                                                      "siteLatitude",
                                                      "siteLongitude",
                                                      "siteElevation",
                                                      "apertureDiameter",
                                                      "focalLength",
                                                      "minAltitudeDeg",
                                                      "meridianLimitMinutes",
                                                      "decAxisSense",
                                                      "backlashStepsRA",
                                                      "backlashEnabledRA",
                                                      "backlashStepsDec",
                                                      "backlashEnabledDec",
                                                      "allowRawMotionCommands",
                                                      "moveAxisTimeLimitSeconds",
                                                      "maxSyncOffsetDegrees"};
    REQUIRE(v->fields.size() == expected_keys.size());
    for (std::size_t i = 0; i < expected_keys.size(); ++i) {
        CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
    }

    struct Expect {
        std::string_view key;
        FieldRef::Kind kind;
        Role role;
        std::optional<std::string_view> applies_to;  // connectionType value, when applies_when is set
        ConfigValue default_value;
        std::optional<double> min;
        std::optional<double> max;
    };
    const std::vector<Expect> expectations{
        {"connectionType", FieldRef::Kind::String, Role::Discriminator, std::nullopt, std::string{"auto"}, {}, {}},
        {"mountIndex", FieldRef::Kind::Int, Role::EnumerationIndex, std::nullopt, std::int64_t{0}, {}, {}},
        {"portPath", FieldRef::Kind::String, Role::PortPath, "serial", std::string{}, {}, {}},
        {"baudRate", FieldRef::Kind::Int, Role::Plain, "serial", std::int64_t{9600}, {}, {}},
        {"host", FieldRef::Kind::String, Role::Host, "network", std::string{}, {}, {}},
        {"udpPort", FieldRef::Kind::Int, Role::Plain, "network", std::int64_t{11880}, {}, {}},
        {"responseTimeoutMs", FieldRef::Kind::Int, Role::Plain, std::nullopt, std::int64_t{1000}, {}, {}},
        {"siteLatitude", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, -90.0, 90.0},
        {"siteLongitude", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, -180.0, 180.0},
        {"siteElevation", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, {}, {}},
        {"apertureDiameter", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, {}, {}},
        {"focalLength", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, {}, {}},
        {"minAltitudeDeg", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, -90.0, 90.0},
        {"meridianLimitMinutes", FieldRef::Kind::Double, Role::Plain, std::nullopt, 0.0, 0.0, 360.0},
        {"decAxisSense", FieldRef::Kind::String, Role::Plain, std::nullopt, std::string{"auto"}, {}, {}},
        {"backlashStepsRA", FieldRef::Kind::Int, Role::Plain, std::nullopt, std::int64_t{0}, 0.0, 100000.0},
        {"backlashEnabledRA", FieldRef::Kind::Bool, Role::Plain, std::nullopt, false, {}, {}},
        {"backlashStepsDec", FieldRef::Kind::Int, Role::Plain, std::nullopt, std::int64_t{0}, 0.0, 100000.0},
        {"backlashEnabledDec", FieldRef::Kind::Bool, Role::Plain, std::nullopt, false, {}, {}},
    };
    for (const Expect& e : expectations) {
        INFO(e.key);
        const FieldRef* f = find_field(v->fields, e.key);
        REQUIRE(f != nullptr);
        CHECK(f->kind == e.kind);
        CHECK(f->role == e.role);
        CHECK_FALSE(f->required);          // rule 3: nothing is required; rule 4 is a cross-field rule
        CHECK(f->allowed_values.empty());  // rule 5: connectionType has NO allowed_values
        CHECK(same_scalar(f->default_value, e.default_value));
        CHECK(f->min == e.min);
        CHECK(f->max == e.max);
        if (e.applies_to) {
            REQUIRE(f->applies_when.has_value());
            CHECK(std::string_view(f->applies_when->discriminator_key) == "connectionType");
            CHECK(std::string_view(f->applies_when->value) == *e.applies_to);
        } else {
            CHECK_FALSE(f->applies_when.has_value());
        }
    }
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the SkyWatcher telescope available only when built",
          "[catalog][skywatcher][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSkyWatcherKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_SKYWATCHER
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kSkyWatcherKey, skywatcher_serial_with_site(), 0), std::runtime_error);
    try {
        (void)catalog.create(kSkyWatcherKey, skywatcher_serial_with_site(), 0);
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_SKYWATCHER") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - SkyWatcher normalize requires a site from the API and leaves a saved config alone (#274)",
          "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // Rule 4, Api: neither, latitude only, longitude only -> the exact kMissingSite text.
    for (const char* keep : {"", "siteLatitude", "siteLongitude"}) {
        INFO(std::string("keeping ") + keep);
        DeviceConfig config = skywatcher_serial_with_site();
        if (std::string_view(keep) != "siteLatitude") config.erase("siteLatitude");
        if (std::string_view(keep) != "siteLongitude") config.erase("siteLongitude");
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == kSkyWatcherMissingSite);

        // Rule 4, Persisted: no warning, no rejection, the config as it is. The
        // factory (not the schema) logs the WARNING, since only a saved config
        // reaches it with a coordinate missing.
        const auto persisted = catalog.normalize(kSkyWatcherKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
        CHECK(persisted.config.has("siteLatitude") == config.has("siteLatitude"));
        CHECK(persisted.config.has("siteLongitude") == config.has("siteLongitude"));
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        CHECK(string_at(persisted.config, "portPath") == "/dev/ttyUSB8");
    }

    // Null island is a real place: the rule is about presence, not value.
    DeviceConfig null_island = skywatcher_serial_with_site();
    null_island.set("siteLatitude", 0.0);
    null_island.set("siteLongitude", 0.0);
    CHECK_FALSE(catalog.normalize(kSkyWatcherKey, null_island, Source::Api).rejection.has_value());

    // The site check comes first among the cross-field rules, as in the arm:
    // a config missing its site AND carrying a bad connection type or an empty
    // endpoint is refused for the site.
    DeviceConfig no_site_bad_type;
    no_site_bad_type.set("connectionType", std::string{"carrier-pigeon"});
    no_site_bad_type.set("portPath", std::string{"/dev/ttyUSB9"});
    const auto bad_type = catalog.normalize(kSkyWatcherKey, no_site_bad_type, Source::Api);
    REQUIRE(bad_type.rejection.has_value());
    CHECK(*bad_type.rejection == kSkyWatcherMissingSite);
    DeviceConfig no_site_no_port;
    no_site_no_port.set("connectionType", std::string{"serial"});
    const auto no_port = catalog.normalize(kSkyWatcherKey, no_site_no_port, Source::Api);
    REQUIRE(no_port.rejection.has_value());
    CHECK(*no_port.rejection == kSkyWatcherMissingSite);
}

TEST_CASE(
    "Builtin catalog - SkyWatcher normalize accepts four connection types and reads any other as serial when saved",
    "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // Rule 5: "", "auto", "serial" and "network" are accepted from both
    // sources and left exactly as given ("" stays "", it is not rewritten to "auto").
    for (const char* type : {"", "auto", "serial", "network"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config = skywatcher_serial_with_site();
        config.set("connectionType", std::string{type});
        config.set("host", std::string{"192.168.4.1"});
        config.set("mountIndex", std::int64_t{2});
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(string_at(api.config, "connectionType") == type);
        const auto persisted = catalog.normalize(kSkyWatcherKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
        CHECK(string_at(persisted.config, "connectionType") == type);
    }

    // Any other value: the API gets the arm's exact text; a saved one is read
    // as "serial" (never "auto", #380: a saved unknown type must not
    // auto-probe) with a warning that keeps the arm's two fragments, which
    // the router wraps as "... config normalized: <warning>. ...".
    for (const char* type : {"carrier-pigeon", "usb"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config = skywatcher_serial_with_site();
        config.set("connectionType", std::string{type});
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");
        // A rejection returns the config as given.
        CHECK(string_at(api.config, "connectionType") == type);

        const auto persisted = catalog.normalize(kSkyWatcherKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0].find(std::string("has connectionType \"") + type + "\"") != std::string::npos);
        CHECK(persisted.warnings[0].find("treating it as \"serial\"") != std::string::npos);
        CHECK(persisted.warnings[0].find("\"auto\"") == std::string::npos);
    }

    // The substitution feeds rule 6: a saved unknown type with no port path is
    // read as serial AND warned about for the missing port, as the arm did.
    DeviceConfig no_port;
    no_port.set("connectionType", std::string{"carrier-pigeon"});
    no_port.set("siteLatitude", 51.477833);
    no_port.set("siteLongitude", -0.0015);
    const auto persisted = catalog.normalize(kSkyWatcherKey, no_port, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK(any_contains(persisted.warnings, "has connectionType \"carrier-pigeon\""));
    CHECK(any_contains(persisted.warnings, "Serial port path is required"));
}

TEST_CASE("Builtin catalog - SkyWatcher normalize refuses an empty endpoint and the catalog warns for a saved one",
          "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Case {
        const char* type;
        const char* endpoint_key;
        bool set_empty;  // true: key present and ""; false: key absent
        const char* text;
    };
    const Case cases[]{
        {"serial", "portPath", true, "Serial port path is required"},
        {"serial", "portPath", false, "Serial port path is required"},
        {"network", "host", true, "Host IP address is required"},
        {"network", "host", false, "Host IP address is required"},
    };
    for (const Case& c : cases) {
        INFO(std::string(c.type) + " with " + (c.set_empty ? "empty " : "absent ") + c.endpoint_key);
        DeviceConfig config;
        config.set("connectionType", std::string{c.type});
        if (c.set_empty) config.set(c.endpoint_key, std::string{});
        config.set("siteLatitude", 51.477833);
        config.set("siteLongitude", -0.0015);

        // Rule 6, Api: the arm's exact text.
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == c.text);

        // Rule 6, Persisted: the schema's rejection becomes a catalog warning
        // (device_catalog.cpp turns a persisted cross-field rejection into a
        // warning and keeps the per-field result), so the device registers.
        const auto persisted = catalog.normalize(kSkyWatcherKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == c.text);
        CHECK(string_at(persisted.config, "connectionType") == c.type);
        CHECK(persisted.config.has(c.endpoint_key) == c.set_empty);
    }

    // The other endpoint is not consulted: a serial config with no host and a
    // network config with no port path are both fine.
    DeviceConfig serial = skywatcher_serial_with_site();
    CHECK_FALSE(catalog.normalize(kSkyWatcherKey, serial, Source::Api).rejection.has_value());
    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.168.4.1"});
    network.set("siteLatitude", -33.87);
    network.set("siteLongitude", 151.21);
    CHECK_FALSE(catalog.normalize(kSkyWatcherKey, network, Source::Api).rejection.has_value());
    // Auto never needs an endpoint.
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    automatic.set("siteLatitude", -33.87);
    automatic.set("siteLongitude", 151.21);
    CHECK_FALSE(catalog.normalize(kSkyWatcherKey, automatic, Source::Api).rejection.has_value());
}

TEST_CASE(
    "Builtin catalog - SkyWatcher normalize refuses an unknown decAxisSense from the API and drops a saved one (#582)",
    "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* good : {"auto", "normal", "reversed"}) {
        INFO(good);
        DeviceConfig config = skywatcher_serial_with_site();
        config.set("decAxisSense", std::string{good});
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(string_at(api.config, "decAxisSense") == good);
    }

    DeviceConfig bogus = skywatcher_serial_with_site();
    bogus.set("decAxisSense", std::string{"bogus"});
    const auto api = catalog.normalize(kSkyWatcherKey, bogus, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "Invalid dec axis sense. Use 'auto', 'normal', or 'reversed'");

    const auto persisted = catalog.normalize(kSkyWatcherKey, bogus, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    REQUIRE(persisted.warnings.size() == 1);
    CHECK(persisted.warnings[0].find("decAxisSense \"bogus\"") != std::string::npos);
    CHECK_FALSE(persisted.config.has("decAxisSense"));
}

TEST_CASE("Builtin catalog - SkyWatcher site range is per-field and precedes the missing-site rule (#398, #508 item 5)",
          "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // Rule 7, Api: the per-field range message (the catalog's wording, which
    // replaces read_site_coordinates()' "200.000000 ... degrees" text) wins over
    // the cross-field missing-site rule, because per-field rules run first.
    struct Bad {
        const char* key;
        double value;
        const char* message;
    };
    const Bad bad[]{
        {"siteLatitude", 200.0, "siteLatitude is out of range (min -90) (max 90)"},
        {"siteLatitude", -90.5, "siteLatitude is out of range (min -90) (max 90)"},
        {"siteLongitude", 999.0, "siteLongitude is out of range (min -180) (max 180)"},
        {"siteLongitude", -180.5, "siteLongitude is out of range (min -180) (max 180)"},
        {"siteLatitude", std::numeric_limits<double>::quiet_NaN(), "siteLatitude is out of range (min -90) (max 90)"},
    };
    for (const Bad& b : bad) {
        INFO(std::string(b.key) + " = " + std::to_string(b.value));
        DeviceConfig config = skywatcher_serial_with_site();
        config.set(b.key, b.value);
        const auto api = catalog.normalize(kSkyWatcherKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == b.message);

        // Persisted: the value is dropped to unset with that one warning, and
        // rule 4 adds NO missing-site warning of its own -- the factory logs
        // it when it builds the driver (see the factory case below).
        const auto persisted = catalog.normalize(kSkyWatcherKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == b.message);
        CHECK_FALSE(persisted.config.has(b.key));
        CHECK(persisted.config.has(std::string_view(b.key) == "siteLatitude" ? "siteLongitude" : "siteLatitude"));
        CHECK_FALSE(any_contains(persisted.warnings, "Site latitude and longitude are required"));
    }

    // The limits are inclusive: the poles and the antimeridian are real places.
    for (const auto& [key, value] : std::vector<std::pair<const char*, double>>{
             {"siteLatitude", 90.0}, {"siteLatitude", -90.0}, {"siteLongitude", 180.0}, {"siteLongitude", -180.0}}) {
        INFO(std::string(key) + " = " + std::to_string(value));
        DeviceConfig config = skywatcher_serial_with_site();
        config.set(key, value);
        CHECK_FALSE(catalog.normalize(kSkyWatcherKey, config, Source::Api).rejection.has_value());
    }

    // An integer literal in a double field is a valid double (device_catalog.cpp
    // widens it before the range check): {"siteLatitude": 40} is not a type error.
    DeviceConfig whole = skywatcher_serial_with_site();
    whole.set("siteLatitude", std::int64_t{40});
    const auto widened = catalog.normalize(kSkyWatcherKey, whole, Source::Api);
    CHECK_FALSE(widened.rejection.has_value());
    const ConfigValue* lat = widened.config.find_value("siteLatitude");
    REQUIRE(lat != nullptr);
    REQUIRE(std::holds_alternative<double>(*lat));
    CHECK(std::get<double>(*lat) == 40.0);
}

TEST_CASE("Builtin catalog - SkyWatcher sanitize keeps every declared field whatever the connection type (ADR 0004)",
          "[catalog][skywatcher][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // Rule 8: "Sanitize keeps every declared non-secret field; only the UI
    // honours applies_when". The arm kept portPath/baudRate only for "serial"
    // and host/udpPort only for "network"; the catalog keeps all four either
    // way. tcpPort is not a Sky-Watcher field and still drops.
    for (const char* type : {"serial", "network", "auto", ""}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("mountIndex", std::int64_t{1});
        config.set("portPath", std::string{"/dev/ttyUSB6"});
        config.set("baudRate", std::int64_t{9600});
        config.set("host", std::string{"192.168.4.1"});
        config.set("udpPort", std::int64_t{11880});
        config.set("responseTimeoutMs", std::int64_t{4000});
        config.set("siteLatitude", 51.477833);
        config.set("siteLongitude", -0.0015);
        config.set("siteElevation", 42.0);
        config.set("apertureDiameter", 0.2);
        config.set("focalLength", 1.0);
        config.set("tcpPort", std::int64_t{1});
        config.set("junk", true);
        const DeviceConfig sanitized = catalog.sanitize(kSkyWatcherKey, config);
        for (const char* key :
             {"connectionType", "mountIndex", "portPath", "baudRate", "host", "udpPort", "responseTimeoutMs",
              "siteLatitude", "siteLongitude", "siteElevation", "apertureDiameter", "focalLength"}) {
            INFO(key);
            CHECK(sanitized.has(key));
        }
        CHECK_FALSE(sanitized.has("tcpPort"));
        CHECK_FALSE(sanitized.has("junk"));
        CHECK(sanitized.entries().size() == 12);
    }
}

#ifdef ALPACACORE_ENABLE_SKYWATCHER

#include <alpacacore/vendor/skywatcher/skywatcher_telescope_driver.h>

namespace {

// Every WARN the block logs, by message (the component is not part of the contract).
struct WarnCapture {
    std::vector<std::string> messages;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    WarnCapture() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) messages.emplace_back(message);
            });
    }
    ~WarnCapture() { alpacacore::logging::set_log_sink(previous); }
    WarnCapture(const WarnCapture&) = delete;
    WarnCapture& operator=(const WarnCapture&) = delete;
};

}  // namespace

TEST_CASE("Builtin catalog - the SkyWatcher factory passes the values through and constructs without a scan",
          "[catalog][skywatcher][unit]") {
    const DeviceCatalog catalog = builtin_catalog();

    // Rule 9, serial: create_skywatcher_telescope with the endpoint and site;
    // apertureDiameter and focalLength applied because they are > 0.
    {
        const std::string path = "/dev/ttyUSB-skywatcher-none";
        DeviceConfig config;
        config.set("connectionType", std::string{"serial"});
        config.set("portPath", path);
        config.set("baudRate", std::int64_t{115200});
        config.set("responseTimeoutMs", std::int64_t{250});
        config.set("siteLatitude", -33.87);
        config.set("siteLongitude", 151.21);
        config.set("siteElevation", 42.0);
        config.set("apertureDiameter", 0.2);
        config.set("focalLength", 1.0);
        WarnCapture warns;
        std::unique_ptr<AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = catalog.create(kSkyWatcherKey, config, 7));
        REQUIRE(driver != nullptr);
        CHECK(driver->get_device_type() == DeviceType::Telescope);
        CHECK(driver->get_device_number() == 7);
        CHECK_FALSE(driver->get_connected());
        auto* telescope = dynamic_cast<TelescopeDriver*>(driver.get());
        REQUIRE(telescope != nullptr);
        // #2818: the raw-motion override is off unless the config turns it on.
        CHECK_FALSE(telescope->allow_raw_motion_commands());
        config.set("allowRawMotionCommands", true);
        std::unique_ptr<AlpacaDriver> allowed;
        REQUIRE_NOTHROW(allowed = catalog.create(kSkyWatcherKey, config, 12));
        REQUIRE(allowed != nullptr);
        CHECK(dynamic_cast<TelescopeDriver&>(*allowed).allow_raw_motion_commands());
        // The site getters are NotConnected while disconnected (#3921); the seam reads what the factory injected.
        require_alpaca_error([&] { (void)telescope->get_site_latitude(); }, AlpacaError::NotConnected);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).latitude == -33.87);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).longitude == 151.21);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).elevation == 42.0);
        // The optics are ASCOM members, NotConnected while disconnected; the seam reads what the factory injected.
        require_alpaca_error([&] { (void)telescope->get_aperture_diameter(); }, AlpacaError::NotConnected);
        CHECK(alpacacore::vendor::skywatcher::optics_for_testing(*telescope) == std::pair{0.2, 1.0});
        // A complete saved config logs nothing (rule 4's WARNING is for a missing site only).
        CHECK(warns.messages.empty());
        // The node does not exist: the connect is refused, and by the serial
        // path, not by the auto-detect scan.
        try {
            driver->set_connected(true);
            FAIL("set_connected(true) must throw with no motor controller on " + path);
        } catch (const AlpacaException& e) {
            INFO(e.what());
            CHECK_FALSE(driver->get_connected());
            CHECK(std::string(e.what()).find("auto-detect") == std::string::npos);
            CHECK(std::string(e.what()).find("Site latitude and longitude must be set") == std::string::npos);
        }
    }

    // Rule 9, the arm's "applied only when > 0": zero and absent leave the
    // driver's own defaults (the setters would accept 0.0, so this is the
    // factory's choice, not the driver's).
    {
        DeviceConfig defaults = skywatcher_serial_with_site();
        defaults.set("apertureDiameter", 0.0);
        std::unique_ptr<AlpacaDriver> zero = catalog.create(kSkyWatcherKey, defaults, 8);
        DeviceConfig absent = skywatcher_serial_with_site();
        std::unique_ptr<AlpacaDriver> untouched = catalog.create(kSkyWatcherKey, absent, 9);
        auto* a = dynamic_cast<TelescopeDriver*>(zero.get());
        auto* b = dynamic_cast<TelescopeDriver*>(untouched.get());
        REQUIRE(a != nullptr);
        REQUIRE(b != nullptr);
        CHECK(alpacacore::vendor::skywatcher::optics_for_testing(*a) ==
              alpacacore::vendor::skywatcher::optics_for_testing(*b));
    }

    // Rule 9, network: create_skywatcher_telescope with the host; constructs
    // without touching the network.
    {
        DeviceConfig config;
        config.set("connectionType", std::string{"network"});
        config.set("host", std::string{"192.0.2.1"});  // TEST-NET-1: never routable
        config.set("udpPort", std::int64_t{11880});
        config.set("siteLatitude", 51.477833);
        config.set("siteLongitude", -0.0015);
        std::unique_ptr<AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = catalog.create(kSkyWatcherKey, config, 10));
        REQUIRE(driver != nullptr);
        CHECK_FALSE(driver->get_connected());
    }

    // Rule 9, auto ("" and "auto"): create_skywatcher_telescope_auto. The
    // #659/#660 contract: construction must not scan. A scan here with no
    // hardware would throw "nothing answered the auto-detect probe"; the
    // resolver runs only inside Connected=true, which this case never issues
    // (a real scan DTR-resets every CP210x/CH340 on the box).
    for (const char* type : {"", "auto"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("mountIndex", std::int64_t{3});
        config.set("siteLatitude", 51.477833);
        config.set("siteLongitude", -0.0015);
        config.set("siteElevation", 42.0);
        std::unique_ptr<AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = catalog.create(kSkyWatcherKey, config, 11));
        REQUIRE(driver != nullptr);
        CHECK(driver->get_device_type() == DeviceType::Telescope);
        CHECK_FALSE(driver->get_connected());
        auto* telescope = dynamic_cast<TelescopeDriver*>(driver.get());
        REQUIRE(telescope != nullptr);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).latitude == 51.477833);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).longitude == -0.0015);
        CHECK(alpacacore::vendor::skywatcher::site_for_testing(*telescope).elevation == 42.0);
    }
}

TEST_CASE("Builtin catalog - the SkyWatcher factory warns about a saved config with no site and still builds it (#274)",
          "[catalog][skywatcher][unit]") {
    const DeviceCatalog catalog = builtin_catalog();

    // Rule 4: only a saved config reaches the factory with a coordinate
    // missing (the API is refused in normalize). The factory logs the arm's
    // exact WARNING, names the missing half, and builds the driver, which
    // connects and refuses to point until the site is set (decision 0019).
    struct Case {
        bool latitude;
        bool longitude;
        const char* missing;
    };
    const Case cases[]{
        {false, false, "site coordinates"},
        {true, false, "site longitude"},
        {false, true, "site latitude"},
    };
    int device_number = 20;
    for (const Case& c : cases) {
        INFO(c.missing);
        DeviceConfig config;
        config.set("connectionType", std::string{"serial"});
        config.set("portPath", std::string{"/dev/ttyUSB-skywatcher-none"});
        if (c.latitude) config.set("siteLatitude", 51.477833);
        if (c.longitude) config.set("siteLongitude", -0.0015);
        const int number = device_number++;
        const std::string expected = "Persisted Sky-Watcher telescope " + std::to_string(number) + " has no " +
                                     c.missing + "; it connects but refuses to point until the site is set. " +
                                     kSkyWatcherMissingSite;

        WarnCapture warns;
        std::unique_ptr<AlpacaDriver> driver;
        REQUIRE_NOTHROW(driver = catalog.create(kSkyWatcherKey, config, number));
        REQUIRE(driver != nullptr);
        REQUIRE(warns.messages.size() == 1);
        CHECK(warns.messages[0] == expected);

        CHECK_FALSE(driver->get_connected());
    }
}

// Falsified by: skywatcher_catalog.cpp:118 powerOnState not mapped into SynlinkSwitchConfig (off stays leave, so the
// start never tries the heaters).
TEST_CASE("Builtin catalog - the SynLink switch's powerOnState reaches the driver", "[catalog][skywatcher][unit]") {
    alpacacore::test::TempPowerPortDir dir;
    const DeviceCatalog catalog = builtin_catalog();
    const DeviceKey key{"skywatcher", DeviceType::Switch};
    // Any log from the board means the start tried the heaters: off tries them (and, off a SynLink, fails to open
    // them), leave never does.
    auto board_logs = [&](const std::string& state) {
        DeviceConfig cfg;
        cfg.set("powerOnState", state);
        auto driver = catalog.create(key, cfg, 0);
        std::vector<std::string> logs;
        const auto previous = logging::get_log_sink();
        logging::set_log_sink([&logs](logging::LogLevel, std::string_view component, std::string_view message) {
            if (component == "SKYWATCHER_SYNLINK") logs.emplace_back(message);
        });
        driver->apply_power_on_state(true);
        logging::set_log_sink(previous);
        return logs.size();
    };
    CHECK(board_logs("leave") == 0);
    CHECK(board_logs("off") > 0);
}

#endif  // ALPACACORE_ENABLE_SKYWATCHER

// ---------------------------------------------------------------------------
// Bisque / Paramount (TheSkyX) telescope
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kBisqueKey{"bisque", DeviceType::Telescope};
const std::string kBisqueHostMissing = "Host is required for Bisque/TheSkyX connection";

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Bisque telescope in every build",
          "[catalog][bisque][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kBisqueKey);
    REQUIRE(v != nullptr);
    // The first word is exactly "Bisque" so vendor_label() keeps the arm's texts.
    CHECK(v->display_name == "Bisque Paramount (TheSkyX)");
    CHECK(v->build_option == "ALPACACORE_ENABLE_BISQUE");

    // An absent host reads as the arm's default "localhost", so it is not refused.
    CHECK_FALSE(catalog.normalize(kBisqueKey, DeviceConfig{}, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the Bisque telescope available only when built",
          "[catalog][bisque][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kBisqueKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_BISQUE
    CHECK(v->available);
#else
    CHECK_FALSE(v->available);
    try {
        (void)catalog.create(kBisqueKey, DeviceConfig{}, 0);
        FAIL("create() must throw when Bisque is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_BISQUE") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - Bisque normalize refuses an empty host from the API and warns for a saved config",
          "[catalog][bisque][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("host", std::string{""});

    const auto api = catalog.normalize(kBisqueKey, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == kBisqueHostMissing);

    // A saved config is registered anyway so it stays editable in the web UI.
    const auto persisted = catalog.normalize(kBisqueKey, config, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK(any_contains(persisted.warnings, kBisqueHostMissing));

    config.set("host", std::string{"skyx.local"});
    const auto ok = catalog.normalize(kBisqueKey, config, Source::Api);
    CHECK_FALSE(ok.rejection.has_value());
    CHECK(string_at(ok.config, "host") == "skyx.local");
}

// ---------------------------------------------------------------------------
// OnStep telescope. Serial, or a network host and TCP port (#2220); the
// auto-detect factory constructs without a scan (#659) and scans the serial
// ports only, so no port or socket is opened here.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kOnStepKey{"onstep", DeviceType::Telescope};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the OnStep telescope in every build",
          "[catalog][onstep][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOnStepKey);
    REQUIRE(v != nullptr);
    // The first word is exactly "OnStep" so vendor_label() keeps the arm's texts.
    CHECK(v->display_name == "OnStep");
    CHECK(v->build_option == "ALPACACORE_ENABLE_ONSTEP");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet

    const std::vector<std::string_view> expected_keys{"connectionType",
                                                      "mountIndex",
                                                      "portPath",
                                                      "baudRate",
                                                      "host",
                                                      "tcpPort",
                                                      "responseTimeoutMs",
                                                      "siteLatitude",
                                                      "siteLongitude",
                                                      "siteElevation",
                                                      "syncTimeOnConnect",
                                                      "apertureDiameter",
                                                      "focalLength",
                                                      "allowRawMotionCommands",
                                                      "moveAxisTimeLimitSeconds",
                                                      "maxSyncOffsetDegrees"};
    REQUIRE(v->fields.size() == expected_keys.size());
    for (std::size_t i = 0; i < expected_keys.size(); ++i) {
        CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
    }
    const FieldRef* type = find_field(v->fields, "connectionType");
    REQUIRE(type != nullptr);
    CHECK(type->allowed_values.empty());  // normalize owns the rule (#380)
    CHECK(same_scalar(type->default_value, std::string{"auto"}));
    const FieldRef* timeout = find_field(v->fields, "responseTimeoutMs");
    REQUIRE(timeout != nullptr);
    CHECK(same_scalar(timeout->default_value, std::int64_t{5000}));
    const FieldRef* port = find_field(v->fields, "portPath");
    REQUIRE(port != nullptr);
    REQUIRE(port->applies_when.has_value());
    CHECK(std::string_view(port->applies_when->value) == "serial");
    // #2220: the network endpoint. 9998 is a persistent OnStepX channel (9999 closes a client after 2 s).
    const FieldRef* host = find_field(v->fields, "host");
    REQUIRE(host != nullptr);
    CHECK(host->role == Role::Host);
    REQUIRE(host->applies_when.has_value());
    CHECK(std::string_view(host->applies_when->value) == "network");
    const FieldRef* tcp_port = find_field(v->fields, "tcpPort");
    REQUIRE(tcp_port != nullptr);
    CHECK(same_scalar(tcp_port->default_value, std::int64_t{9998}));
    REQUIRE(tcp_port->applies_when.has_value());
    CHECK(std::string_view(tcp_port->applies_when->value) == "network");
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the OnStep telescope available only when built",
          "[catalog][onstep][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOnStepKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ONSTEP
    CHECK(v->available);
    // Auto-detect is lazy: constructing it scans nothing and succeeds with no mount.
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    auto driver = catalog.create(kOnStepKey, config, 4);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Telescope);
    CHECK(driver->get_device_number() == 4);
    CHECK_FALSE(driver->get_connected());

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyUSB-no-such-onstep"});
    auto serial_driver = catalog.create(kOnStepKey, serial, 5);
    REQUIRE(serial_driver != nullptr);
    CHECK(serial_driver->get_device_number() == 5);

    // A network entry constructs without opening a socket (#2220).
    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    auto network_driver = catalog.create(kOnStepKey, network, 6);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_device_number() == 6);
    CHECK_FALSE(network_driver->get_connected());
    // #2818: the raw-motion override is off unless the config turns it on, on the auto and configured paths.
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*driver).allow_raw_motion_commands());
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*network_driver).allow_raw_motion_commands());
    config.set("allowRawMotionCommands", true);
    auto allowed_auto = catalog.create(kOnStepKey, config, 7);
    REQUIRE(allowed_auto != nullptr);
    CHECK(dynamic_cast<TelescopeDriver&>(*allowed_auto).allow_raw_motion_commands());
    network.set("allowRawMotionCommands", true);
    auto allowed_network = catalog.create(kOnStepKey, network, 8);
    REQUIRE(allowed_network != nullptr);
    CHECK(dynamic_cast<TelescopeDriver&>(*allowed_network).allow_raw_motion_commands());
#else
    CHECK_FALSE(v->available);
    try {
        (void)catalog.create(kOnStepKey, DeviceConfig{}, 0);
        FAIL("create() must throw when OnStep is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_ONSTEP") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - OnStep normalize accepts '', auto, serial and network, and refuses other types",
          "[catalog][onstep][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* type : {"", "auto", "serial", "network"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        config.set("host", std::string{"192.168.0.1"});
        const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(string_at(api.config, "connectionType") == type);
        const auto persisted = catalog.normalize(kOnStepKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
    }

    // No site is required: the arm never asked for one.
    DeviceConfig no_site;
    no_site.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kOnStepKey, no_site, Source::Api).rejection.has_value());

    for (const char* type : {"wifi", "carrier-pigeon", "usb"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");

        // #380: a saved one is read as serial, never auto.
        const auto persisted = catalog.normalize(kOnStepKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0].find(std::string("has connectionType \"") + type + "\"") != std::string::npos);
        CHECK(persisted.warnings[0].find("treating it as \"serial\"") != std::string::npos);
    }
}

TEST_CASE("Builtin catalog - OnStep normalize requires a serial port path from the API only",
          "[catalog][onstep][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (bool set_empty : {true, false}) {
        INFO(std::string(set_empty ? "empty" : "absent") + " portPath");
        DeviceConfig config;
        config.set("connectionType", std::string{"serial"});
        if (set_empty) config.set("portPath", std::string{});
        const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Serial port path is required");
        const auto persisted = catalog.normalize(kOnStepKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == "Serial port path is required");
    }

    // A saved unknown type is read as serial, so it is warned about the port too.
    DeviceConfig unknown;
    unknown.set("connectionType", std::string{"usb"});
    const auto persisted = catalog.normalize(kOnStepKey, unknown, Source::Persisted);
    CHECK(any_contains(persisted.warnings, "has connectionType \"usb\""));
    CHECK(any_contains(persisted.warnings, "Serial port path is required"));

    // Auto never needs a port.
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kOnStepKey, automatic, Source::Api).rejection.has_value());
}

// #2220 (the #380 rule): a network entry needs a host and a TCP port in 1-65535. The API refuses the entry with a
// message naming the field; a saved one is warned about and kept as saved, so it stays listed and editable and the
// connect refuses it (the per-field range rule would have dropped the port to the default 9998 and connected there).
TEST_CASE("Builtin catalog - OnStep network needs a host and a TCP port in 1-65535", "[catalog][onstep][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // The default port: a host alone is a complete entry, connecting to 9998.
    DeviceConfig defaults;
    defaults.set("connectionType", std::string{"network"});
    defaults.set("host", std::string{"onstep.local"});
    const auto accepted = catalog.normalize(kOnStepKey, defaults, Source::Api);
    REQUIRE_FALSE(accepted.rejection.has_value());
    CHECK(accepted.config.find_value("tcpPort") == nullptr);  // unset: the factory connects to the field's 9998
    CHECK(catalog.normalize(kOnStepKey, defaults, Source::Persisted).warnings.empty());
    for (const std::int64_t port : {std::int64_t{1}, std::int64_t{9999}, std::int64_t{65535}}) {
        INFO("tcpPort " << port);
        DeviceConfig edge = defaults;
        edge.set("tcpPort", port);
        CHECK_FALSE(catalog.normalize(kOnStepKey, edge, Source::Api).rejection.has_value());
    }

    for (bool set_empty : {true, false}) {
        INFO(std::string(set_empty ? "empty" : "absent") + " host");
        DeviceConfig config;
        config.set("connectionType", std::string{"network"});
        if (set_empty) config.set("host", std::string{});
        const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Host IP address is required");
        const auto persisted = catalog.normalize(kOnStepKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == "Host IP address is required");
    }

    for (const std::int64_t port : {std::int64_t{0}, std::int64_t{65536}, std::int64_t{-1}}) {
        INFO("tcpPort " << port);
        DeviceConfig config = defaults;
        config.set("tcpPort", port);
        const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "tcpPort is out of range (min 1) (max 65535)");
        const auto persisted = catalog.normalize(kOnStepKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == "tcpPort is out of range (min 1) (max 65535)");
        const auto* kept = persisted.config.find_value("tcpPort");  // kept: the connect refuses it
        REQUIRE(kept != nullptr);
        CHECK(std::get<std::int64_t>(*kept) == port);
    }

    // The endpoint rules follow the connection type: a serial entry's unused network fields are not checked.
    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyACM0"});
    serial.set("tcpPort", std::int64_t{0});
    CHECK_FALSE(catalog.normalize(kOnStepKey, serial, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - OnStep site range is per-field", "[catalog][onstep][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("siteLatitude", 91.0);
    const auto api = catalog.normalize(kOnStepKey, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "siteLatitude is out of range (min -90) (max 90)");
    config.set("siteLatitude", 90.0);
    config.set("siteLongitude", -180.0);
    CHECK_FALSE(catalog.normalize(kOnStepKey, config, Source::Api).rejection.has_value());
}

// ---------------------------------------------------------------------------
// Rainbow Astro RST/MC telescope. Auto (the FTDI serial scan, then the mount's WiFi access point, both at connect),
// serial, or a network host and TCP port; the model is configured (the mount does not report it). The auto factory
// constructs without a scan (#659), so no port or socket is opened here.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kRainbowAstroKey{"rainbowastro", DeviceType::Telescope};

}  // namespace

// Falsified by: rainbowastro_schema.cpp register_rainbowastro_schema() dropping vendor_label or the build option, or
// rainbowastro_fields.h changing a field's order, default, role or applies_when, or
// kRainbowAstroSiteElevation dropping its range.
TEST_CASE("Builtin catalog - register_builtin_schemas describes the Rainbow Astro telescope in every build",
          "[catalog][rainbowastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRainbowAstroKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Rainbow Astro RST/MC mount");
    // The display name's first word ("Rainbow") is not the brand, so the schema states the label the router's
    // "<label> support not enabled" refusal and the web form's vendor list show.
    CHECK(v->vendor_label == "Rainbow Astro");
    CHECK(v->build_option == "ALPACACORE_ENABLE_RAINBOWASTRO");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet

    // No latitude, longitude, baud or time-sync field: the mount stores its latitude and longitude, the link is fixed
    // at 115200 8N1, and the host clock goes in only under the shared host clock trust. siteElevation only (the mount
    // stores no elevation).
    const std::vector<std::string_view> expected_keys{"connectionType",
                                                      "mountIndex",
                                                      "portPath",
                                                      "host",
                                                      "tcpPort",
                                                      "model",
                                                      "siteElevation",
                                                      "parkAltitude",
                                                      "parkAzimuth",
                                                      "apertureDiameter",
                                                      "focalLength",
                                                      "moveAxisTimeLimitSeconds",
                                                      "maxSyncOffsetDegrees"};
    REQUIRE(v->fields.size() == expected_keys.size());
    for (std::size_t i = 0; i < expected_keys.size(); ++i) {
        CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
    }
    const FieldRef* type = find_field(v->fields, "connectionType");
    REQUIRE(type != nullptr);
    CHECK(type->allowed_values.empty());  // normalize owns the rule (#380)
    CHECK(same_scalar(type->default_value, std::string{"auto"}));
    const FieldRef* index = find_field(v->fields, "mountIndex");
    REQUIRE(index != nullptr);
    CHECK(index->role == Role::EnumerationIndex);
    const FieldRef* port = find_field(v->fields, "portPath");
    REQUIRE(port != nullptr);
    REQUIRE(port->applies_when.has_value());
    CHECK(std::string_view(port->applies_when->value) == "serial");
    // The mount's own access point serves the Rainbow protocol on 192.168.5.1:7100.
    const FieldRef* host = find_field(v->fields, "host");
    REQUIRE(host != nullptr);
    CHECK(host->role == Role::Host);
    CHECK(same_scalar(host->default_value, std::string{"192.168.5.1"}));
    REQUIRE(host->applies_when.has_value());
    CHECK(std::string_view(host->applies_when->value) == "network");
    const FieldRef* tcp_port = find_field(v->fields, "tcpPort");
    REQUIRE(tcp_port != nullptr);
    CHECK(same_scalar(tcp_port->default_value, std::int64_t{7100}));
    CHECK_FALSE(tcp_port->min.has_value());  // normalize owns the range, so a saved bad port is kept (#2292)
    CHECK_FALSE(tcp_port->max.has_value());
    REQUIRE(tcp_port->applies_when.has_value());
    CHECK(std::string_view(tcp_port->applies_when->value) == "network");
    // The 13 models, exact names, RST-135 by default.
    const FieldRef* model = find_field(v->fields, "model");
    REQUIRE(model != nullptr);
    CHECK(same_scalar(model->default_value, std::string{"RST-135"}));
    const std::vector<std::string_view> models{"RST-135",  "RST-135E",  "RST-150H",  "RST-300", "RST-400",
                                               "RST-1500", "RST-2000F", "MC700GEII", "MC200GE", "MC300GE",
                                               "MC500GE",  "MC700GE",   "MC1300GE"};
    REQUIRE(model->allowed_values.size() == models.size());
    for (std::size_t i = 0; i < models.size(); ++i) {
        CHECK(std::string_view(model->allowed_values[i]) == models[i]);
    }
    // The host-side park position: the vendor's Park1 slot (Alt 0, Az 270) by default.
    const FieldRef* park_alt = find_field(v->fields, "parkAltitude");
    REQUIRE(park_alt != nullptr);
    CHECK(same_scalar(park_alt->default_value, 0.0));
    CHECK(park_alt->min == -90.0);
    CHECK(park_alt->max == 90.0);
    const FieldRef* park_az = find_field(v->fields, "parkAzimuth");
    REQUIRE(park_az != nullptr);
    CHECK(same_scalar(park_az->default_value, 270.0));
    CHECK(park_az->min == 0.0);
    CHECK(park_az->max == 360.0);
    // The setter's range: the API refuses a value outside it, a saved one is dropped.
    const FieldRef* elevation = find_field(v->fields, "siteElevation");
    REQUIRE(elevation != nullptr);
    CHECK(elevation->kind == FieldRef::Kind::Double);
    CHECK(elevation->role == Role::Plain);
    CHECK(same_scalar(elevation->default_value, 0.0));
    CHECK(elevation->min == -300.0);
    CHECK(elevation->max == 10000.0);
    CHECK_FALSE(elevation->applies_when.has_value());
}

// Falsified by: rainbowastro_catalog.cpp register_rainbowastro_factory() ignoring the configured model (the name reads
// RST-135), or fill_configured_connection() narrowing a saved TCP port outside 1-65535 instead of making it 0.
TEST_CASE("Builtin catalog - register_builtin_factories makes the Rainbow Astro telescope available only when built",
          "[catalog][rainbowastro][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRainbowAstroKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
    CHECK(v->available);
    // Auto-detect is lazy: constructing it scans nothing and succeeds with no mount.
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    auto driver = catalog.create(kRainbowAstroKey, config, 4);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Telescope);
    CHECK(driver->get_device_number() == 4);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "Rainbow Astro RST-135");  // the default model
    CHECK(dynamic_cast<TelescopeDriver&>(*driver).get_can_find_home());

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyUSB-no-such-rainbowastro"});
    serial.set("model", std::string{"MC200GE"});
    auto serial_driver = catalog.create(kRainbowAstroKey, serial, 5);
    REQUIRE(serial_driver != nullptr);
    CHECK(serial_driver->get_device_number() == 5);
    CHECK_FALSE(serial_driver->get_connected());
    // The configured model names the device, and an MC model without a home sensor cannot FindHome.
    CHECK(serial_driver->get_name() == "Rainbow Astro MC200GE");
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*serial_driver).get_can_find_home());

    // A network entry constructs without opening a socket.
    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    network.set("model", std::string{"MC700GEII"});
    auto network_driver = catalog.create(kRainbowAstroKey, network, 6);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_device_number() == 6);
    CHECK_FALSE(network_driver->get_connected());
    CHECK(network_driver->get_name() == "Rainbow Astro MC700GEII");  // never reselected as MC700GE
    CHECK(dynamic_cast<TelescopeDriver&>(*network_driver).get_can_find_home());

    // The optics reach the driver, and a saved TCP port outside 1-65535 becomes 0 (the connect refuses it) rather
    // than a port that wrapped.
    DeviceConfig optics;
    optics.set("connectionType", std::string{"network"});
    optics.set("tcpPort", std::int64_t{70000});
    optics.set("apertureDiameter", 0.13);
    optics.set("focalLength", 0.91);
    auto optics_driver = catalog.create(kRainbowAstroKey, optics, 7);
    REQUIRE(optics_driver != nullptr);
    std::string refused;
    CHECK(alpacacore::test::error_code_of([&] { optics_driver->set_connected(true); }, &refused) != 0);
    CHECK(refused.find("tcpPort is out of range") != std::string::npos);
    CHECK_FALSE(optics_driver->get_connected());

    // Every model the schema lists parses to a model whose name is that entry, and every model has an entry: the
    // field and the driver agree (rainbowastro_fields.h).
    const FieldRef* model = find_field(v->fields, "model");
    REQUIRE(model != nullptr);
    std::vector<std::string> listed;
    for (const auto& name : model->allowed_values) {
        INFO("model " << name);
        const auto parsed = vendor::rainbowastro::parse_model(name);
        REQUIRE(parsed.has_value());
        CHECK(vendor::rainbowastro::model_name(*parsed) == std::string_view(name));
        listed.emplace_back(name);
    }
    for (int i = 0; i <= static_cast<int>(vendor::rainbowastro::Model::Mc1300Ge); ++i) {
        const auto m = static_cast<vendor::rainbowastro::Model>(i);
        INFO("Model " << i);
        CHECK(std::count(listed.begin(), listed.end(), std::string(vendor::rainbowastro::model_name(m))) == 1);
    }
    CHECK_FALSE(vendor::rainbowastro::parse_model("MC700").has_value());    // no prefix match
    CHECK_FALSE(vendor::rainbowastro::parse_model("rst-135").has_value());  // case-sensitive
#else
    CHECK_FALSE(v->available);
    try {
        (void)catalog.create(kRainbowAstroKey, DeviceConfig{}, 0);
        FAIL("create() must throw when Rainbow Astro is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_RAINBOWASTRO") != std::string::npos);
    }
#endif
}

// Falsified by: rainbowastro_schema.cpp normalize_rainbowastro() accepting an unknown connectionType from the API, or
// reading a saved one as auto (it would auto-probe) instead of serial.
TEST_CASE("Builtin catalog - Rainbow Astro normalize accepts '', auto, serial and network, and refuses other types",
          "[catalog][rainbowastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* type : {"", "auto", "serial", "network"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        config.set("host", std::string{"192.168.5.1"});
        const auto api = catalog.normalize(kRainbowAstroKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(string_at(api.config, "connectionType") == type);
        const auto persisted = catalog.normalize(kRainbowAstroKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
    }

    for (const char* type : {"wifi", "carrier-pigeon", "usb"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        const auto api = catalog.normalize(kRainbowAstroKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");

        // #380: a saved one is read as serial, never auto, so it cannot auto-probe.
        const auto persisted = catalog.normalize(kRainbowAstroKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0].find(std::string("has connectionType \"") + type + "\"") != std::string::npos);
        CHECK(persisted.warnings[0].find("treating it as \"serial\"") != std::string::npos);
    }

    // An unknown model is refused from the API by the per-field rule, and a saved one falls back to the default.
    DeviceConfig unknown_model;
    unknown_model.set("connectionType", std::string{"auto"});
    unknown_model.set("model", std::string{"RST-999"});
    const auto api = catalog.normalize(kRainbowAstroKey, unknown_model, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(api.rejection->find("model must be one of: RST-135, ") != std::string::npos);
    const auto persisted = catalog.normalize(kRainbowAstroKey, unknown_model, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK(string_at(persisted.config, "model") == "RST-135");
}

// Falsified by: rainbowastro_schema.cpp normalize_rainbowastro() not requiring portPath for a serial entry from the
// API, or refusing a saved one instead of warning.
TEST_CASE("Builtin catalog - Rainbow Astro normalize requires a serial port path from the API only",
          "[catalog][rainbowastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (bool set_empty : {true, false}) {
        INFO(std::string(set_empty ? "empty" : "absent") + " portPath");
        DeviceConfig config;
        config.set("connectionType", std::string{"serial"});
        if (set_empty) config.set("portPath", std::string{});
        const auto api = catalog.normalize(kRainbowAstroKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Serial port path is required");
        const auto persisted = catalog.normalize(kRainbowAstroKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == "Serial port path is required");
    }

    // A saved unknown type is read as serial, so it is warned about the port too.
    DeviceConfig unknown;
    unknown.set("connectionType", std::string{"usb"});
    const auto persisted = catalog.normalize(kRainbowAstroKey, unknown, Source::Persisted);
    CHECK(any_contains(persisted.warnings, "has connectionType \"usb\""));
    CHECK(any_contains(persisted.warnings, "Serial port path is required"));

    // Auto never needs a port.
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kRainbowAstroKey, automatic, Source::Api).rejection.has_value());
}

// The #380 rule with OnStep's texts (#2220): a network entry needs a host and a TCP port in 1-65535. The API refuses
// the entry with a message naming the field; a saved one is warned about and kept, so the connect refuses it. Unlike
// OnStep the host has a default (the mount's access point), so only an empty one is refused.
// Falsified by: rainbowastro_schema.cpp normalize_rainbowastro() accepting an empty host or a TCP port outside 1-65535
// from the API, or refusing a saved one instead of warning.
TEST_CASE("Builtin catalog - Rainbow Astro network needs a host and a TCP port in 1-65535",
          "[catalog][rainbowastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // The defaults: "network" alone is a complete entry, connecting to 192.168.5.1:7100.
    DeviceConfig defaults;
    defaults.set("connectionType", std::string{"network"});
    const auto accepted = catalog.normalize(kRainbowAstroKey, defaults, Source::Api);
    REQUIRE_FALSE(accepted.rejection.has_value());
    CHECK(accepted.config.find_value("tcpPort") == nullptr);  // unset: the factory connects to the field's 7100
    CHECK(catalog.normalize(kRainbowAstroKey, defaults, Source::Persisted).warnings.empty());

    DeviceConfig empty_host;
    empty_host.set("connectionType", std::string{"network"});
    empty_host.set("host", std::string{});
    const auto api = catalog.normalize(kRainbowAstroKey, empty_host, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "Host IP address is required");
    const auto persisted = catalog.normalize(kRainbowAstroKey, empty_host, Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    REQUIRE(persisted.warnings.size() == 1);
    CHECK(persisted.warnings[0] == "Host IP address is required");

    // The out-of-range ports and a serial entry's unused port are pinned with the other mounts (#2292 table below).
}

// Falsified by: rainbowastro_fields.h kRainbowAstroSiteElevation dropping its .min/.max (a 20000 m saved value would
// then reach the driver, which reads it as unset with no warning).
TEST_CASE("Builtin catalog - Rainbow Astro site elevation keeps the setter range", "[catalog][rainbowastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    struct RangeCase {
        double invalid;
        double valid;
    };
    for (const RangeCase test : {RangeCase{-301.0, -300.0}, RangeCase{10001.0, 10000.0}}) {
        INFO(test.invalid);
        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set("siteElevation", test.invalid);
        const auto api = catalog.normalize(kRainbowAstroKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "siteElevation is out of range (min -300) (max 10000)");

        const auto persisted = catalog.normalize(kRainbowAstroKey, config, Source::Persisted);
        CHECK(persisted.config.find_value("siteElevation") == nullptr);
        CHECK_FALSE(persisted.warnings.empty());

        config.set("siteElevation", test.valid);
        CHECK_FALSE(catalog.normalize(kRainbowAstroKey, config, Source::Api).rejection.has_value());
    }
}

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
// Falsified by: rainbowastro_catalog.cpp register_rainbowastro_factory() not passing its roots to
// create_rainbowastro_telescope_auto(), or rainbowastro_telescope_driver.cpp create_rainbowastro_telescope_auto() not
// passing them to resolve_rainbowastro_auto() (the scan would read the real /dev and never reach the fake's port).
TEST_CASE("Builtin catalog - the Rainbow Astro auto factory scans the roots it was registered with",
          "[catalog][rainbowastro][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeRainbowAstroOptions options;
    options.transport = alpacacore::test::FakeRainbowAstroOptions::Transport::Serial;
    alpacacore::test::FakeRainbowAstroMount mount(clock, options);
    REQUIRE(mount.ok());
    alpacacore::test::FakeUsbSerialTree tree;
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART_A10001-if00-port0", mount.slave_path());
    DeviceCatalog catalog;
    register_rainbowastro_schema(catalog);
    register_rainbowastro_factory(catalog, tree.roots());

    // Index 1 of a tree with one mount: the scan probes the fake, then the resolver refuses the index, so the
    // driver never connects.
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("mountIndex", std::int64_t{1});
    auto driver = catalog.create(kRainbowAstroKey, config, 0);
    std::string refused;
    CHECK(alpacacore::test::error_code_of([&] { driver->set_connected(true); }, &refused) != 0);
    CHECK(refused == "Rainbow Astro mount index 1 out of range (detected 1)");
    CHECK_FALSE(driver->get_connected());
    CHECK(mount.count(":AV#") >= 1);
}
// Falsified by: rainbowastro_catalog.cpp configured_options() not copying siteElevation into TelescopeOptions (the
// driver then reads it as unset).
TEST_CASE("Builtin catalog - a Rainbow Astro entry's site elevation reaches the telescope",
          "[catalog][rainbowastro][unit][fake]") {
    alpacacore::test::HostClockTrustGuard trust{false};
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeRainbowAstroMount mount(clock, {});  // TCP transport by default
    REQUIRE(mount.ok());
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"network"});
    config.set("host", std::string{"127.0.0.1"});
    config.set("tcpPort", static_cast<std::int64_t>(mount.port()));
    config.set("siteElevation", 1234.5);
    const auto normalized = catalog.normalize(kRainbowAstroKey, config, Source::Api);
    REQUIRE_FALSE(normalized.rejection.has_value());
    auto driver = catalog.create(kRainbowAstroKey, normalized.config, 0);
    auto& telescope = dynamic_cast<TelescopeDriver&>(*driver);
    telescope.set_connected(true);
    REQUIRE(telescope.get_connected());
    CHECK(telescope.get_site_elevation() == 1234.5);
    telescope.set_connected(false);
}
#endif

// The OnStep focuser (#2223): the telescope's connection fields and rules, plus the focuser number 1-6; auto-detect
// is the telescope's scan with the same mount index, at connect time.
TEST_CASE("Builtin catalog - the OnStep focuser joins the telescope's connection fields with a focuser number 1-6",
          "[catalog][onstep][focuser][unit]") {
    const DeviceKey key{"onstep", DeviceType::Focuser};
    {
        DeviceCatalog catalog;
        register_builtin_schemas(catalog);
        const auto views = catalog.describe();
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->display_name == "OnStep");
        CHECK(v->build_option == "ALPACACORE_ENABLE_ONSTEP");
        const std::vector<std::string_view> expected_keys{"connectionType",    "mountIndex",   "portPath",
                                                          "baudRate",          "host",         "tcpPort",
                                                          "responseTimeoutMs", "focuserNumber"};
        REQUIRE(v->fields.size() == expected_keys.size());
        for (std::size_t i = 0; i < expected_keys.size(); ++i) {
            CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
        }
        const FieldRef* number = find_field(v->fields, "focuserNumber");
        REQUIRE(number != nullptr);
        CHECK(same_scalar(number->default_value, std::int64_t{1}));

        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set("focuserNumber", std::int64_t{7});
        const auto api = catalog.normalize(key, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "focuserNumber is out of range (min 1) (max 6)");
        config.set("focuserNumber", std::int64_t{6});
        CHECK_FALSE(catalog.normalize(key, config, Source::Api).rejection.has_value());
        // The telescope's endpoint rules apply as they are.
        DeviceConfig network;
        network.set("connectionType", std::string{"network"});
        const auto no_host = catalog.normalize(key, network, Source::Api);
        REQUIRE(no_host.rejection.has_value());
        CHECK(*no_host.rejection == "Host IP address is required");
    }
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, key);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ONSTEP
    CHECK(v->available);
    DeviceConfig config;  // auto: constructs without a scan
    config.set("connectionType", std::string{"auto"});
    config.set("focuserNumber", std::int64_t{2});
    auto driver = catalog.create(key, config, 3);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Focuser);
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "OnStepX focuser 2 (LX200 protocol)");
    CHECK_FALSE(driver->get_connected());
    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    auto network_driver = catalog.create(key, network, 4);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_description() == "OnStepX focuser 1 (LX200 protocol)");  // the default number
    CHECK_FALSE(network_driver->get_connected());
#else
    CHECK_FALSE(v->available);
#endif
}

// #2221: the rotator joins the controller's link with the telescope's connection fields and nothing else.
// Falsified by: onstep_schema.cpp register_onstep_schema() not adding the rotator Schema.
TEST_CASE("Builtin catalog - the OnStep rotator joins the telescope's connection fields",
          "[catalog][onstep][rotator][unit]") {
    const DeviceKey key{"onstep", DeviceType::Rotator};
    {
        DeviceCatalog catalog;
        register_builtin_schemas(catalog);
        const auto views = catalog.describe();
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->display_name == "OnStep");
        CHECK(v->build_option == "ALPACACORE_ENABLE_ONSTEP");
        const std::vector<std::string_view> expected_keys{
            "connectionType", "mountIndex", "portPath", "baudRate", "host", "tcpPort", "responseTimeoutMs"};
        REQUIRE(v->fields.size() == expected_keys.size());
        for (std::size_t i = 0; i < expected_keys.size(); ++i) {
            CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
        }
        // The telescope's endpoint rules apply as they are.
        DeviceConfig serial;
        serial.set("connectionType", std::string{"serial"});
        const auto no_port = catalog.normalize(key, serial, Source::Api);
        REQUIRE(no_port.rejection.has_value());
        CHECK(*no_port.rejection == "Serial port path is required");
        DeviceConfig network;
        network.set("connectionType", std::string{"network"});
        network.set("host", std::string{"192.0.2.1"});
        network.set("tcpPort", std::int64_t{65536});
        const auto bad_port = catalog.normalize(key, network, Source::Api);
        REQUIRE(bad_port.rejection.has_value());
        CHECK(*bad_port.rejection == "tcpPort is out of range (min 1) (max 65535)");
    }
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, key);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ONSTEP
    CHECK(v->available);
    DeviceConfig config;  // auto: constructs without a scan
    config.set("connectionType", std::string{"auto"});
    auto driver = catalog.create(key, config, 3);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Rotator);
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_name() == "OnStep Rotator");
    CHECK_FALSE(driver->get_connected());
    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    auto network_driver = catalog.create(key, network, 4);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_device_type() == DeviceType::Rotator);
    CHECK_FALSE(network_driver->get_connected());
#else
    CHECK_FALSE(v->available);
#endif
}

// #2222: the auxiliary features join the controller's link as one Switch, with the telescope's connection fields.
// Falsified by: onstep_schema.cpp register_onstep_schema() not adding the switch Schema.
TEST_CASE("Builtin catalog - the OnStep switch joins the telescope's connection fields",
          "[catalog][onstep][switch][unit]") {
    const DeviceKey key{"onstep", DeviceType::Switch};
    {
        DeviceCatalog catalog;
        register_builtin_schemas(catalog);
        const auto views = catalog.describe();
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->display_name == "OnStep");
        CHECK(v->build_option == "ALPACACORE_ENABLE_ONSTEP");
        const std::vector<std::string_view> expected_keys{
            "connectionType", "mountIndex", "portPath", "baudRate", "host", "tcpPort", "responseTimeoutMs"};
        REQUIRE(v->fields.size() == expected_keys.size());
        for (std::size_t i = 0; i < expected_keys.size(); ++i) {
            CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
        }
        DeviceConfig network;
        network.set("connectionType", std::string{"network"});
        const auto no_host = catalog.normalize(key, network, Source::Api);
        REQUIRE(no_host.rejection.has_value());
        CHECK(*no_host.rejection == "Host IP address is required");
    }
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, key);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ONSTEP
    CHECK(v->available);
    DeviceConfig config;  // auto: constructs without a scan
    config.set("connectionType", std::string{"auto"});
    auto driver = catalog.create(key, config, 3);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Switch);
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_name() == "OnStep Switch");
    CHECK_FALSE(driver->get_connected());
    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/null"});
    auto serial_driver = catalog.create(key, serial, 4);
    REQUIRE(serial_driver != nullptr);
    CHECK(serial_driver->get_device_type() == DeviceType::Switch);
#else
    CHECK_FALSE(v->available);
#endif
}

// ---------------------------------------------------------------------------
// Celestron telescope. NexStar serial/network/auto and CGX direct USB; the
// auto-detect factory constructs without a scan (#659), so no port is opened here.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kCelestronKey{"celestron", DeviceType::Telescope};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Celestron telescope in every build",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kCelestronKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Celestron");
    CHECK(v->build_option == "ALPACACORE_ENABLE_CELESTRON");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet

    const std::vector<std::string_view> expected_keys{"protocol",
                                                      "connectionType",
                                                      "mountIndex",
                                                      "portPath",
                                                      "baudRate",
                                                      "host",
                                                      "tcpPort",
                                                      "responseTimeoutMs",
                                                      "alignmentMode",
                                                      "siteLatitude",
                                                      "siteLongitude",
                                                      "siteElevation",
                                                      "syncTimeOnConnect",
                                                      "apertureDiameter",
                                                      "focalLength",
                                                      "allowRawMotionCommands",
                                                      "moveAxisTimeLimitSeconds",
                                                      "maxSyncOffsetDegrees"};
    REQUIRE(v->fields.size() == expected_keys.size());
    for (std::size_t i = 0; i < expected_keys.size(); ++i) {
        CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
    }
    const FieldRef* type = find_field(v->fields, "connectionType");
    REQUIRE(type != nullptr);
    CHECK(type->allowed_values.empty());  // normalize owns the rule (#380)
    const FieldRef* tcp = find_field(v->fields, "tcpPort");
    REQUIRE(tcp != nullptr);
    CHECK(same_scalar(tcp->default_value, std::int64_t{2000}));
    REQUIRE(tcp->applies_when.has_value());
    CHECK(std::string_view(tcp->applies_when->value) == "network");
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the Celestron telescope available only when built",
          "[catalog][celestron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kCelestronKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_CELESTRON
    CHECK(v->available);
    // Auto-detect is lazy: constructing it scans nothing and succeeds with no mount.
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("alignmentMode", std::string{"equatorial"});
    auto driver = catalog.create(kCelestronKey, config, 4);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Telescope);
    CHECK(driver->get_device_number() == 4);
    CHECK_FALSE(driver->get_connected());
    // #2818: the raw-motion override is off unless the config turns it on, on every NexStar path.
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*driver).allow_raw_motion_commands());

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyUSB-no-such-celestron"});
    serial.set("allowRawMotionCommands", true);
    auto serial_driver = catalog.create(kCelestronKey, serial, 5);
    REQUIRE(serial_driver != nullptr);
    CHECK(serial_driver->get_device_number() == 5);
    CHECK(dynamic_cast<TelescopeDriver&>(*serial_driver).allow_raw_motion_commands());

    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    network.set("allowRawMotionCommands", true);
    auto network_driver = catalog.create(kCelestronKey, network, 6);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_device_number() == 6);
    CHECK(dynamic_cast<TelescopeDriver&>(*network_driver).allow_raw_motion_commands());

    DeviceConfig direct_usb;
    direct_usb.set("protocol", std::string{"cgx-aux"});
    direct_usb.set("connectionType", std::string{"serial"});
    direct_usb.set("portPath", std::string{"/dev/ttyUSB-cgx"});
    direct_usb.set("siteLatitude", 45.0);
    direct_usb.set("siteLongitude", -75.0);
    direct_usb.set("siteElevation", 0.0);
    direct_usb.set("apertureDiameter", 0.2);
    direct_usb.set("focalLength", 1.0);
    auto direct_driver = catalog.create(kCelestronKey, direct_usb, 7);
    REQUIRE(direct_driver != nullptr);
    CHECK(direct_driver->get_device_number() == 7);
    CHECK(direct_driver->get_description() == "Celestron CGX/CGX-L direct USB mount");
#else
    CHECK_FALSE(v->available);
    try {
        (void)catalog.create(kCelestronKey, DeviceConfig{}, 0);
        FAIL("create() must throw when Celestron is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_CELESTRON") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - Celestron normalize accepts '', auto, serial and network, refuses others from the API",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* type : {"", "auto", "serial", "network"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        config.set("host", std::string{"192.0.2.1"});
        const auto api = catalog.normalize(kCelestronKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        const auto persisted = catalog.normalize(kCelestronKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
    }

    for (const char* type : {"carrier-pigeon", "usb"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        const auto api = catalog.normalize(kCelestronKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");

        // #380: a saved one is read as serial, never auto.
        const auto persisted = catalog.normalize(kCelestronKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0].find(std::string("has connectionType \"") + type + "\"") != std::string::npos);
    }
}

TEST_CASE("Builtin catalog - Celestron normalize requires the endpoint from the API only",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Case {
        const char* type;
        const char* message;
    };
    for (const Case& c :
         {Case{"serial", "Serial port path is required"}, Case{"network", "Host IP address is required"}}) {
        INFO(c.type);
        DeviceConfig config;
        config.set("connectionType", std::string{c.type});
        const auto api = catalog.normalize(kCelestronKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == c.message);
        const auto persisted = catalog.normalize(kCelestronKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == c.message);
    }

    // Auto never needs an endpoint, and no site is required.
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kCelestronKey, automatic, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - Celestron CGX AUX protocol requires an explicit USB or WiFi connection",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig direct;
    direct.set("protocol", std::string{"cgx-aux"});
    direct.set("connectionType", std::string{"serial"});
    direct.set("portPath", std::string{"/dev/ttyUSB3"});
    direct.set("siteLatitude", 45.0);
    direct.set("siteLongitude", -75.0);
    CHECK_FALSE(catalog.normalize(kCelestronKey, direct, Source::Api).rejection.has_value());

    DeviceConfig wifi;
    wifi.set("protocol", std::string{"cgx-aux"});
    wifi.set("connectionType", std::string{"network"});
    wifi.set("host", std::string{"1.2.3.4"});
    wifi.set("siteLatitude", 45.0);
    wifi.set("siteLongitude", -75.0);
    const auto wifi_api = catalog.normalize(kCelestronKey, wifi, Source::Api);
    CHECK_FALSE(wifi_api.rejection.has_value());
    CHECK(string_at(wifi_api.config, "connectionType") == "network");

    DeviceConfig no_site;
    no_site.set("protocol", std::string{"cgx-aux"});
    no_site.set("connectionType", std::string{"serial"});
    no_site.set("portPath", std::string{"/dev/ttyUSB3"});
    const auto missing_site = catalog.normalize(kCelestronKey, no_site, Source::Api);
    REQUIRE(missing_site.rejection.has_value());
    CHECK(*missing_site.rejection == "Direct Celestron CGX USB requires SiteLatitude and SiteLongitude");
    DeviceConfig wifi_no_site = wifi;
    wifi_no_site.erase("siteLatitude");
    const auto wifi_missing_site = catalog.normalize(kCelestronKey, wifi_no_site, Source::Api);
    REQUIRE(wifi_missing_site.rejection.has_value());
    CHECK(*wifi_missing_site.rejection == "Celestron CGX over WiFi requires SiteLatitude and SiteLongitude");

    for (const char* type : {"auto", "", "carrier-pigeon"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig other;
        other.set("protocol", std::string{"cgx-aux"});
        other.set("connectionType", std::string{type});
        other.set("portPath", std::string{"/dev/ttyUSB3"});
        other.set("siteLatitude", 45.0);
        other.set("siteLongitude", -75.0);
        const auto api = catalog.normalize(kCelestronKey, other, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection ==
              "Celestron CGX AUX requires Connection Type 'serial' (direct USB) or 'network' (SkyPortal WiFi)");
        // A saved one is the direct USB link, never WiFi and never an auto-probe.
        const auto persisted = catalog.normalize(kCelestronKey, other, Source::Persisted);
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        CHECK_FALSE(persisted.warnings.empty());
    }
}

TEST_CASE("Builtin catalog - a saved Celestron CGX entry without a connection type is direct USB",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    // The shape every saved CGX entry had before WiFi, minus the connection type: an older or hand-edited file.
    DeviceConfig saved;
    saved.set("protocol", std::string{"cgx-aux"});
    saved.set("portPath", std::string{"/dev/serial/by-id/usb-Celestron_CGX__CGX_v1-if00"});
    saved.set("host", std::string{"1.2.3.4"});  // a stale WiFi address does not select WiFi
    saved.set("siteLatitude", 45.0);
    saved.set("siteLongitude", -75.0);
    const auto persisted = catalog.normalize(kCelestronKey, saved, Source::Persisted);
    REQUIRE_FALSE(persisted.rejection.has_value());
    CHECK(string_at(persisted.config, "connectionType") == "serial");
    CHECK(string_at(persisted.config, "portPath") == "/dev/serial/by-id/usb-Celestron_CGX__CGX_v1-if00");
#ifdef ALPACACORE_ENABLE_CELESTRON
    register_builtin_factories(catalog);
    auto driver = catalog.create(kCelestronKey, persisted.config, 2);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_description() == "Celestron CGX/CGX-L direct USB mount");
#endif
}

TEST_CASE("Builtin catalog - Celestron CGX over WiFi takes the adapter's address or host name",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto wifi_with = [](const std::string& host) {
        DeviceConfig config;
        config.set("protocol", std::string{"cgx-aux"});
        config.set("connectionType", std::string{"network"});
        config.set("host", host);
        config.set("siteLatitude", 45.0);
        config.set("siteLongitude", -75.0);
        return config;
    };
    // The wrapper looks a name up inside the connect timeout since #2712, so the catalog takes one too.
    for (const char* host : {"1.2.3.4", "192.168.4.37", "fe80::1", "::1", "cgx.local", "skyportal.local"}) {
        INFO(host);
        const auto api = catalog.normalize(kCelestronKey, wifi_with(host), Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(api.warnings.empty());
        CHECK(string_at(api.config, "host") == host);
    }

    // The lookup reads up to a NUL, so "1.2.3.4\0evil" would reach 1.2.3.4: it is refused.
    const std::string with_nul("1.2.3.4\0evil", 12);
    const std::string nul_refusal = "Celestron CGX over WiFi: the host must not contain a NUL character";
    const auto api = catalog.normalize(kCelestronKey, wifi_with(with_nul), Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == nul_refusal);
    // A saved one is kept, so it stays listed and editable (#380).
    const auto persisted = catalog.normalize(kCelestronKey, wifi_with(with_nul), Source::Persisted);
    CHECK_FALSE(persisted.rejection.has_value());
    CHECK(string_at(persisted.config, "host") == with_nul);
    REQUIRE(persisted.warnings.size() == 1);
    CHECK(persisted.warnings[0] == nul_refusal);

    const auto empty = catalog.normalize(kCelestronKey, wifi_with(""), Source::Api);
    REQUIRE(empty.rejection.has_value());
    CHECK(*empty.rejection == "Host IP address is required");
    DeviceConfig bad_port = wifi_with("1.2.3.4");
    bad_port.set("tcpPort", std::int64_t{70000});
    CHECK(catalog.normalize(kCelestronKey, bad_port, Source::Api).rejection.has_value());

    // The NexStar network bridge keeps its host as it was: a name is still its business.
    DeviceConfig nexstar;
    nexstar.set("connectionType", std::string{"network"});
    nexstar.set("host", std::string{"skyportal.local"});
    CHECK_FALSE(catalog.normalize(kCelestronKey, nexstar, Source::Api).rejection.has_value());
}

#ifdef ALPACACORE_ENABLE_CELESTRON
TEST_CASE("Builtin catalog - the Celestron CGX factory follows the USB or WiFi selector",
          "[catalog][celestron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("protocol", std::string{"cgx-aux"});
    config.set("portPath", std::string{"/dev/ttyUSB-cgx"});
    config.set("host", std::string{"1.2.3.4"});
    config.set("tcpPort", std::int64_t{2000});
    config.set("siteLatitude", 45.0);
    config.set("siteLongitude", -75.0);

    config.set("connectionType", std::string{"serial"});
    auto usb = catalog.create(kCelestronKey, catalog.normalize(kCelestronKey, config, Source::Api).config, 1);
    REQUIRE(usb != nullptr);
    CHECK(usb->get_description() == "Celestron CGX/CGX-L direct USB mount");

    config.set("connectionType", std::string{"network"});
    auto wifi = catalog.create(kCelestronKey, catalog.normalize(kCelestronKey, config, Source::Api).config, 2);
    REQUIRE(wifi != nullptr);
    CHECK(wifi->get_device_number() == 2);
    CHECK(wifi->get_name() == "Celestron CGX/CGX-L");
    CHECK(wifi->get_description().find("SkyPortal WiFi") != std::string::npos);
    CHECK_FALSE(wifi->get_connected());
}
#endif

TEST_CASE("Builtin catalog - Celestron alignmentMode keeps a known value and drops an unknown one (#860)",
          "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    for (const char* mode : {"auto", "altaz", "equatorial"}) {
        INFO(mode);
        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set("alignmentMode", std::string{mode});
        for (Source source : {Source::Api, Source::Persisted}) {
            const auto r = catalog.normalize(kCelestronKey, config, source);
            CHECK_FALSE(r.rejection.has_value());
            CHECK(string_at(r.config, "alignmentMode") == mode);
        }
    }
    DeviceConfig unknown;
    unknown.set("connectionType", std::string{"auto"});
    unknown.set("alignmentMode", std::string{"wedge"});
    for (Source source : {Source::Api, Source::Persisted}) {
        const auto r = catalog.normalize(kCelestronKey, unknown, source);
        CHECK_FALSE(r.rejection.has_value());
        CHECK(r.config.find_value("alignmentMode") == nullptr);
    }
}

TEST_CASE("Builtin catalog - Celestron site range is per-field", "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("siteLongitude", 181.0);
    const auto api = catalog.normalize(kCelestronKey, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "siteLongitude is out of range (min -180) (max 180)");
    config.set("siteLongitude", 180.0);
    CHECK_FALSE(catalog.normalize(kCelestronKey, config, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - Celestron optics and elevation retain setter ranges", "[catalog][celestron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct RangeCase {
        const char* key;
        double invalid;
        double valid;
        const char* message;
    };
    const RangeCase cases[]{{"siteElevation", -301.0, -300.0, "siteElevation is out of range (min -300) (max 10000)"},
                            {"siteElevation", 10001.0, 10000.0, "siteElevation is out of range (min -300) (max 10000)"},
                            {"apertureDiameter", -0.1, 0.0, "apertureDiameter is out of range (min 0)"},
                            {"focalLength", -0.1, 0.0, "focalLength is out of range (min 0)"}};

    for (const auto& test : cases) {
        INFO(test.key);
        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set(test.key, test.invalid);
        const auto api = catalog.normalize(kCelestronKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == test.message);

        const auto persisted = catalog.normalize(kCelestronKey, config, Source::Persisted);
        CHECK(persisted.config.find_value(test.key) == nullptr);
        CHECK_FALSE(persisted.warnings.empty());

        config.set(test.key, test.valid);
        CHECK_FALSE(catalog.normalize(kCelestronKey, config, Source::Api).rejection.has_value());
    }
}

// ---------------------------------------------------------------------------
// SynScan telescope. Serial, network and auto; the auto-detect factory
// constructs without a scan (#659), so no port is opened here.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kSynScanKey{"synscan", DeviceType::Telescope};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the SynScan telescope in every build",
          "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSynScanKey);
    REQUIRE(v != nullptr);
    // One brand spelling (#1818); same vendor_label as the direct driver, so
    // the web UI groups the two under one "Sky-Watcher" entry.
    CHECK(v->display_name == "Sky-Watcher (SynScan hand controller)");
    CHECK(v->vendor_label == "Sky-Watcher");
    CHECK(v->build_option == "ALPACACORE_ENABLE_SYNSCAN");
    CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet

    const std::vector<std::string_view> expected_keys{"connectionType",
                                                      "mountIndex",
                                                      "synscanVersion",
                                                      "portPath",
                                                      "baudRate",
                                                      "host",
                                                      "tcpPort",
                                                      "responseTimeoutMs",
                                                      "alignmentMode",
                                                      "siteLatitude",
                                                      "siteLongitude",
                                                      "siteElevation",
                                                      "syncTimeOnConnect",
                                                      "apertureDiameter",
                                                      "focalLength",
                                                      "allowRawMotionCommands",
                                                      "moveAxisTimeLimitSeconds",
                                                      "maxSyncOffsetDegrees"};
    REQUIRE(v->fields.size() == expected_keys.size());
    for (std::size_t i = 0; i < expected_keys.size(); ++i) {
        CHECK(std::string_view(v->fields[i].key) == expected_keys[i]);
    }
    const FieldRef* type = find_field(v->fields, "connectionType");
    REQUIRE(type != nullptr);
    CHECK(type->allowed_values.empty());  // normalize owns the rule (#380)
    const FieldRef* tcp = find_field(v->fields, "tcpPort");
    REQUIRE(tcp != nullptr);
    CHECK(same_scalar(tcp->default_value, std::int64_t{11880}));
    REQUIRE(tcp->applies_when.has_value());
    CHECK(std::string_view(tcp->applies_when->value) == "network");
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the SynScan telescope available only when built",
          "[catalog][synscan][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSynScanKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_SYNSCAN
    CHECK(v->available);
    // Auto-detect is lazy: constructing it scans nothing and succeeds with no mount.
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("alignmentMode", std::string{"equatorial"});
    auto driver = catalog.create(kSynScanKey, config, 4);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Telescope);
    CHECK(driver->get_device_number() == 4);
    CHECK_FALSE(driver->get_connected());
    // #2818: the raw-motion override is off unless the config turns it on, on the auto and direct paths.
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*driver).allow_raw_motion_commands());

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    serial.set("portPath", std::string{"/dev/ttyUSB-no-such-synscan"});
    serial.set("allowRawMotionCommands", true);
    auto serial_driver = catalog.create(kSynScanKey, serial, 5);
    REQUIRE(serial_driver != nullptr);
    CHECK(serial_driver->get_device_number() == 5);
    CHECK(dynamic_cast<TelescopeDriver&>(*serial_driver).allow_raw_motion_commands());

    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    automatic.set("allowRawMotionCommands", true);
    auto auto_driver = catalog.create(kSynScanKey, automatic, 7);
    REQUIRE(auto_driver != nullptr);
    CHECK(dynamic_cast<TelescopeDriver&>(*auto_driver).allow_raw_motion_commands());

    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    network.set("host", std::string{"192.0.2.1"});
    auto network_driver = catalog.create(kSynScanKey, network, 6);
    REQUIRE(network_driver != nullptr);
    CHECK(network_driver->get_device_number() == 6);
#else
    CHECK_FALSE(v->available);
    try {
        (void)catalog.create(kSynScanKey, DeviceConfig{}, 0);
        FAIL("create() must throw when SynScan is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_SYNSCAN") != std::string::npos);
    }
#endif
}

TEST_CASE("Builtin catalog - SynScan normalize accepts '', auto, serial and network, refuses others from the API",
          "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* type : {"", "auto", "serial", "network"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        config.set("host", std::string{"192.0.2.1"});
        const auto api = catalog.normalize(kSynScanKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        const auto persisted = catalog.normalize(kSynScanKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(persisted.warnings.empty());
    }

    for (const char* type : {"carrier-pigeon", "usb"}) {
        INFO(std::string("connectionType \"") + type + "\"");
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        config.set("portPath", std::string{"/dev/ttyUSB3"});
        const auto api = catalog.normalize(kSynScanKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");

        // #380: a saved one is read as serial, never auto.
        const auto persisted = catalog.normalize(kSynScanKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        CHECK(string_at(persisted.config, "connectionType") == "serial");
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0].find(std::string("has connectionType \"") + type + "\"") != std::string::npos);
    }
}

TEST_CASE("Builtin catalog - SynScan normalize requires the endpoint from the API only", "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Case {
        const char* type;
        const char* message;
    };
    for (const Case& c :
         {Case{"serial", "Serial port path is required"}, Case{"network", "Host IP address is required"}}) {
        INFO(c.type);
        DeviceConfig config;
        config.set("connectionType", std::string{c.type});
        const auto api = catalog.normalize(kSynScanKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == c.message);
        const auto persisted = catalog.normalize(kSynScanKey, config, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == c.message);
    }

    // Auto never needs an endpoint, and no site is required.
    DeviceConfig automatic;
    automatic.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kSynScanKey, automatic, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - SynScan alignmentMode keeps a known value and drops an unknown one (#860)",
          "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    for (const char* mode : {"auto", "altaz", "equatorial"}) {
        INFO(mode);
        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set("alignmentMode", std::string{mode});
        for (Source source : {Source::Api, Source::Persisted}) {
            const auto r = catalog.normalize(kSynScanKey, config, source);
            CHECK_FALSE(r.rejection.has_value());
            CHECK(string_at(r.config, "alignmentMode") == mode);
        }
    }
    DeviceConfig unknown;
    unknown.set("connectionType", std::string{"auto"});
    unknown.set("alignmentMode", std::string{"wedge"});
    for (Source source : {Source::Api, Source::Persisted}) {
        const auto r = catalog.normalize(kSynScanKey, unknown, source);
        CHECK_FALSE(r.rejection.has_value());
        CHECK(r.config.find_value("alignmentMode") == nullptr);
    }
}

TEST_CASE("Builtin catalog - SynScan site range is per-field", "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("siteLongitude", 181.0);
    const auto api = catalog.normalize(kSynScanKey, config, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "siteLongitude is out of range (min -180) (max 180)");
    config.set("siteLongitude", 180.0);
    CHECK_FALSE(catalog.normalize(kSynScanKey, config, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - SynScan synscanVersion defaults to auto and the factory builds for every spelling",
          "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kSynScanKey);
    REQUIRE(v != nullptr);
    const FieldRef* version = find_field(v->fields, "synscanVersion");
    REQUIRE(version != nullptr);
    CHECK(same_scalar(version->default_value, std::string{"auto"}));
    const FieldRef* baud = find_field(v->fields, "baudRate");
    REQUIRE(baud != nullptr);
    CHECK(same_scalar(baud->default_value, std::int64_t{9600}));
#ifdef ALPACACORE_ENABLE_SYNSCAN
    const DeviceCatalog built = builtin_catalog();
    int number = 10;
    for (const char* spelling : {"auto", "v3", "V3", "3", "v4", "V4", "4", "bogus"}) {
        INFO(spelling);
        DeviceConfig config;
        config.set("connectionType", std::string{"auto"});
        config.set("synscanVersion", std::string{spelling});
        auto driver = built.create(kSynScanKey, config, number);
        REQUIRE(driver != nullptr);
        CHECK(driver->get_device_number() == number++);
    }
#endif
}

#ifdef ALPACACORE_ENABLE_SYNSCAN
// The schema gives siteElevation no range, so the factory's SiteElevation write is what refuses a saved value outside
// -300..10000 m; without it the driver would serve that elevation to clients.
TEST_CASE("Builtin catalog - the SynScan factory refuses a configured siteElevation out of range",
          "[catalog][synscan][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("connectionType", std::string{"auto"});
    config.set("siteElevation", 20000.0);
    require_alpaca_error([&] { (void)catalog.create(kSynScanKey, config, 0); }, AlpacaError::InvalidValue);
    config.set("siteElevation", 1200.0);
    CHECK(catalog.create(kSynScanKey, config, 0) != nullptr);
}

TEST_CASE("Builtin catalog - SynScan lists its USB serial identity", "[catalog][synscan][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto& identities = catalog.usb_serial_identities();
    const auto identity = std::find_if(identities.begin(), identities.end(),
                                       [](const UsbSerialIdentity& row) { return row.key == kSynScanKey; });
    REQUIRE(identity != identities.end());
    const auto& tokens = identity->tokens;
    CHECK(std::find(tokens.begin(), tokens.end(), "Prolific") != tokens.end());
}
#endif

// ---------------------------------------------------------------------------
// QHY camera, filter wheel (integrated and CFW3) and Q-Focuser. The CFW3 and
// Q-Focuser auto-detect factories construct without a scan (#659), so no port
// is opened here.
// ---------------------------------------------------------------------------

namespace {

const DeviceKey kQhyCameraKey{"qhy", DeviceType::Camera};
const DeviceKey kQhyWheelKey{"qhy", DeviceType::FilterWheel};
const DeviceKey kQhyFocuserKey{"qhy", DeviceType::Focuser};

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the QHY devices in every build",
          "[catalog][qhy][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key : {kQhyCameraKey, kQhyWheelKey, kQhyFocuserKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_QHY");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    }
    CHECK(keys_of(find_view(views, kQhyCameraKey)) == std::vector<std::string>{"cameraIndex", "cameraId"});
    CHECK(keys_of(find_view(views, kQhyWheelKey)) == std::vector<std::string>{"wheelType", "connectionType", "portPath",
                                                                              "filterwheelIndex", "cameraIndex",
                                                                              "cameraId", "filterNames"});
    CHECK(keys_of(find_view(views, kQhyFocuserKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "focuserIndex", "maxStep", "reverse", "speed",
                                   "holdForce", "holdIhold", "holdIrun", "temperatureSource"});

    const DescriptorView* wheel = find_view(views, kQhyWheelKey);
    const FieldRef* names = find_field(wheel->fields, "filterNames");
    REQUIRE(names != nullptr);
    CHECK(names->kind == FieldRef::Kind::StringList);
    const FieldRef* wheel_type = find_field(wheel->fields, "wheelType");
    REQUIRE(wheel_type != nullptr);
    CHECK(wheel_type->allowed_values.empty());  // normalize owns the rule, to keep its wording
    CHECK(same_scalar(wheel_type->default_value, std::string{"integrated"}));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the QHY devices available only when built",
          "[catalog][qhy][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kQhyCameraKey, kQhyWheelKey, kQhyFocuserKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_QHY
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when QHY is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_QHY") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_QHY
    const auto& identities = catalog.usb_serial_identities();
    const auto focuser_identity =
        std::find_if(identities.begin(), identities.end(), [](const auto& row) { return row.key == kQhyFocuserKey; });
    REQUIRE(focuser_identity != identities.end());
    CHECK_FALSE(focuser_identity->tokens.empty());
    CHECK(focuser_identity->config.empty());

    const auto wheel_identity =
        std::find_if(identities.begin(), identities.end(), [](const auto& row) { return row.key == kQhyWheelKey; });
    REQUIRE(wheel_identity != identities.end());
    CHECK_FALSE(wheel_identity->tokens.empty());
    const std::vector<std::pair<std::string, std::string>> cfw3_config{{"wheelType", "cfw3-usb"}};
    CHECK(wheel_identity->config == cfw3_config);

    // Nothing here touches the SDK or a port: the CFW3 and Q-Focuser auto
    // paths resolve at connect (#659), the camera and integrated wheel open at connect.
    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{1});
    auto camera_driver = catalog.create(kQhyCameraKey, camera, 3);
    REQUIRE(camera_driver != nullptr);
    CHECK(camera_driver->get_device_type() == DeviceType::Camera);
    CHECK(camera_driver->get_device_number() == 3);
    CHECK(camera_driver->get_unique_id() == "QHY_3");

    DeviceConfig explicit_camera;
    explicit_camera.set("cameraId", std::string{"QHY-TEST-1"});
    CHECK(catalog.create(kQhyCameraKey, explicit_camera, 4)->get_unique_id() == "QHY_QHY-TEST-1");
    CHECK(catalog.create(kQhyWheelKey, camera, 5)->get_unique_id() == "QHY_CFW_5");

    DeviceConfig integrated;
    integrated.set("cameraId", std::string{"QHY-TEST-1"});
    integrated.set("filterNames", std::vector<std::string>{"L", "R"});
    auto integrated_driver = catalog.create(kQhyWheelKey, integrated, 4);
    REQUIRE(integrated_driver != nullptr);
    CHECK(integrated_driver->get_device_type() == DeviceType::FilterWheel);
    CHECK(integrated_driver->get_unique_id() == "QHY_CFW_QHY-TEST-1");
    {
        // The factory's pass-through: filterNames reaches the driver.
        const auto names = dynamic_cast<FilterWheelDriver&>(*integrated_driver).get_names();
        REQUIRE(names.size() >= 2);
        CHECK(names[0] == "L");
        CHECK(names[1] == "R");
    }

    DeviceConfig cfw3_auto;
    cfw3_auto.set("wheelType", std::string{"cfw3-usb"});
    cfw3_auto.set("connectionType", std::string{"auto"});
    auto cfw3_driver = catalog.create(kQhyWheelKey, cfw3_auto, 5);
    REQUIRE(cfw3_driver != nullptr);
    CHECK_FALSE(cfw3_driver->get_connected());

    DeviceConfig cfw3_serial;
    cfw3_serial.set("wheelType", std::string{"cfw3-usb"});
    cfw3_serial.set("connectionType", std::string{"serial"});
    cfw3_serial.set("portPath", std::string{"/dev/ttyUSB-no-such-cfw3"});
    cfw3_serial.set("filterNames", std::vector<std::string>{"L", "R"});
    auto cfw3_serial_driver = catalog.create(kQhyWheelKey, cfw3_serial, 6);
    REQUIRE(cfw3_serial_driver != nullptr);
    {
        const auto names = dynamic_cast<FilterWheelDriver&>(*cfw3_serial_driver).get_names();
        REQUIRE(names.size() >= 2);
        CHECK(names[0] == "L");
        CHECK(names[1] == "R");
    }

    DeviceConfig focuser_auto;
    auto focuser_driver = catalog.create(kQhyFocuserKey, focuser_auto, 7);
    REQUIRE(focuser_driver != nullptr);
    CHECK(focuser_driver->get_device_type() == DeviceType::Focuser);
    CHECK_FALSE(focuser_driver->get_connected());

    DeviceConfig focuser_serial;
    focuser_serial.set("connectionType", std::string{"serial"});
    focuser_serial.set("portPath", std::string{"/dev/ttyACM-no-such-qfocuser"});
    focuser_serial.set("maxStep", std::int64_t{30000});
    auto focuser_serial_driver = catalog.create(kQhyFocuserKey, focuser_serial, 8);
    REQUIRE(focuser_serial_driver != nullptr);
    // MaxStep needs a connection (ASCOM IFocuserV4); the port above never opens, so the configured
    // value is not readable here and the disconnected read is the check.
    try {
        (void)dynamic_cast<FocuserDriver&>(*focuser_serial_driver).get_max_step();
        FAIL("MaxStep must refuse a read while disconnected");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::NotConnected);
    }

    // A saved config normalize could only warn about is refused here, never
    // built into a wheel that would auto-probe (it DTR-resets every CP210x).
    DeviceConfig no_port;
    no_port.set("wheelType", std::string{"cfw3-usb"});
    no_port.set("connectionType", std::string{"serial"});
    // #508 item 1: built anyway so a saved entry stays registered; its connect refuses (the wheel's
    // own test pins the text).
    CHECK(catalog.create(kQhyWheelKey, no_port, 9) != nullptr);
    require_alpaca_error([&] { (void)catalog.create(kQhyCameraKey, DeviceConfig{}, 10); }, AlpacaError::InvalidValue);
#endif
}

TEST_CASE("Builtin catalog - QHY camera and integrated wheel need a camera index or id", "[catalog][qhy][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Case {
        DeviceKey key;
        const char* message;
    };
    for (const Case& c : {Case{kQhyCameraKey, "QHY camera requires cameraIndex or cameraId"},
                          Case{kQhyWheelKey, "QHY filter wheel requires cameraIndex or cameraId"}}) {
        INFO(c.message);
        const auto api = catalog.normalize(c.key, DeviceConfig{}, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == c.message);

        DeviceConfig negative;
        negative.set("cameraIndex", std::int64_t{-1});
        REQUIRE(catalog.normalize(c.key, negative, Source::Api).rejection.has_value());

        // A saved config is warned about and kept.
        const auto persisted = catalog.normalize(c.key, DeviceConfig{}, Source::Persisted);
        CHECK_FALSE(persisted.rejection.has_value());
        REQUIRE(persisted.warnings.size() == 1);
        CHECK(persisted.warnings[0] == c.message);

        DeviceConfig by_index;
        by_index.set("cameraIndex", std::int64_t{0});
        CHECK_FALSE(catalog.normalize(c.key, by_index, Source::Api).rejection.has_value());
        DeviceConfig by_id;
        by_id.set("cameraId", std::string{"QHY-TEST-1"});
        CHECK_FALSE(catalog.normalize(c.key, by_id, Source::Api).rejection.has_value());
    }
}

TEST_CASE("Builtin catalog - QHY CFW3 wheel normalize refuses a bad wheelType, connectionType or endpoint",
          "[catalog][qhy][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    const auto cfw3 = [](const char* type) {
        DeviceConfig config;
        config.set("wheelType", std::string{"cfw3-usb"});
        config.set("connectionType", std::string{type});
        return config;
    };

    DeviceConfig bad_wheel;
    bad_wheel.set("wheelType", std::string{"cfw2-usb"});
    bad_wheel.set("cameraIndex", std::int64_t{0});
    const auto bad_wheel_api = catalog.normalize(kQhyWheelKey, bad_wheel, Source::Api);
    REQUIRE(bad_wheel_api.rejection.has_value());
    CHECK(*bad_wheel_api.rejection == "QHY filter wheel wheelType must be \"integrated\" or \"cfw3-usb\"");

    const auto bad_type = catalog.normalize(kQhyWheelKey, cfw3("network"), Source::Api);
    REQUIRE(bad_type.rejection.has_value());
    CHECK(*bad_type.rejection == "QHY CFW3 connectionType must be \"auto\" or \"serial\"");

    const auto no_port = catalog.normalize(kQhyWheelKey, cfw3("serial"), Source::Api);
    REQUIRE(no_port.rejection.has_value());
    CHECK(*no_port.rejection == "QHY CFW3 connectionType \"serial\" requires portPath");
    const auto no_port_saved = catalog.normalize(kQhyWheelKey, cfw3("serial"), Source::Persisted);
    CHECK_FALSE(no_port_saved.rejection.has_value());
    REQUIRE(no_port_saved.warnings.size() == 1);
    CHECK(no_port_saved.warnings[0] == "QHY CFW3 connectionType \"serial\" requires portPath");

    DeviceConfig negative_index = cfw3("auto");
    negative_index.set("filterwheelIndex", std::int64_t{-1});
    const auto negative = catalog.normalize(kQhyWheelKey, negative_index, Source::Api);
    REQUIRE(negative.rejection.has_value());
    CHECK(*negative.rejection == "QHY CFW3 filterwheelIndex must be 0 or greater");

    // "auto" needs no endpoint; "serial" with a port is fine.
    CHECK_FALSE(catalog.normalize(kQhyWheelKey, cfw3("auto"), Source::Api).rejection.has_value());
    DeviceConfig serial = cfw3("serial");
    serial.set("portPath", std::string{"/dev/ttyUSB7"});
    CHECK_FALSE(catalog.normalize(kQhyWheelKey, serial, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - QHY Q-Focuser settings are range checked per field", "[catalog][qhy][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Case {
        const char* key;
        std::int64_t value;
    };
    for (const Case& c : {Case{"maxStep", 0}, Case{"maxStep", 2000001}, Case{"speed", 0}, Case{"speed", 9},
                          Case{"holdIhold", 17}, Case{"holdIhold", -1}, Case{"holdIrun", 31}}) {
        INFO(std::string(c.key) + " " + std::to_string(c.value));
        DeviceConfig config;
        config.set(c.key, c.value);
        const auto api = catalog.normalize(kQhyFocuserKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(api.rejection->find(c.key) != std::string::npos);
        // A saved out-of-range value drops to unset, so the factory's default applies.
        const auto persisted = catalog.normalize(kQhyFocuserKey, config, Source::Persisted);
        CHECK_FALSE(persisted.config.has(c.key));
    }
    for (const Case& c : {Case{"maxStep", 1}, Case{"maxStep", 2000000}, Case{"speed", 8}, Case{"holdIhold", 16},
                          Case{"holdIrun", 30}, Case{"holdIrun", 0}}) {
        INFO(std::string(c.key) + " " + std::to_string(c.value));
        DeviceConfig config;
        config.set(c.key, c.value);
        CHECK_FALSE(catalog.normalize(kQhyFocuserKey, config, Source::Api).rejection.has_value());
    }

    DeviceConfig source;
    source.set("temperatureSource", std::string{"probe"});
    const auto bad_source = catalog.normalize(kQhyFocuserKey, source, Source::Api);
    REQUIRE(bad_source.rejection.has_value());
    CHECK(bad_source.rejection->find("temperatureSource") != std::string::npos);
    source.set("temperatureSource", std::string{"chip"});
    CHECK_FALSE(catalog.normalize(kQhyFocuserKey, source, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - QHY sanitize keeps the declared fields per device type", "[catalog][qhy][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig focuser;
    focuser.set("connectionType", std::string{"serial"});
    focuser.set("portPath", std::string{"/dev/ttyACM3"});
    focuser.set("focuserIndex", std::int64_t{1});
    focuser.set("maxStep", std::int64_t{30000});
    focuser.set("reverse", true);
    focuser.set("speed", std::int64_t{4});
    focuser.set("holdForce", true);
    focuser.set("holdIhold", std::int64_t{6});
    focuser.set("holdIrun", std::int64_t{12});
    focuser.set("temperatureSource", std::string{"chip"});
    focuser.set("cameraIndex", std::int64_t{7});  // a camera key, not a focuser one
    const DeviceConfig kept = catalog.sanitize(kQhyFocuserKey, focuser);
    CHECK(kept.entries().size() == 10);
    CHECK_FALSE(kept.has("cameraIndex"));
    CHECK(string_at(kept, "portPath") == "/dev/ttyACM3");

    DeviceConfig wheel;
    wheel.set("wheelType", std::string{"cfw3-usb"});
    wheel.set("filterNames", std::vector<std::string>{"L", "R", "G"});
    wheel.set("bogusKey", std::int64_t{1});
    const DeviceConfig kept_wheel = catalog.sanitize(kQhyWheelKey, wheel);
    CHECK(kept_wheel.has("filterNames"));
    CHECK_FALSE(kept_wheel.has("bogusKey"));

    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{1});
    camera.set("cameraId", std::string{"QHY-TEST-1"});
    camera.set("portPath", std::string{"/dev/x"});
    const DeviceConfig kept_camera = catalog.sanitize(kQhyCameraKey, camera);
    CHECK(kept_camera.entries().size() == 2);
}

namespace {
const DeviceKey kTouptekCameraKey{"touptek", DeviceType::Camera};
const DeviceKey kTouptekFocuserKey{"touptek", DeviceType::Focuser};
const DeviceKey kTouptekWheelKey{"touptek", DeviceType::FilterWheel};
const DeviceKey kTouptekSwitchKey{"touptek", DeviceType::Switch};

#ifdef ALPACACORE_ENABLE_TOUPTEK
// The ToupTek camera and switch are bind factories (#4124), as the router builds them.
std::unique_ptr<AlpacaDriver> bind_driver(const DeviceCatalog& catalog, const DeviceKey& key,
                                          const DeviceConfig& config, int device_number) {
    return catalog.bind(key, config, device_number, BindContext{Source::Persisted, {}}).driver;
}
#endif
}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the ToupTek devices in every build",
          "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key : {kTouptekCameraKey, kTouptekFocuserKey, kTouptekWheelKey, kTouptekSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_TOUPTEK");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    }
    CHECK(keys_of(find_view(views, kTouptekCameraKey)) ==
          std::vector<std::string>{"cameraIndex", "serialNumber", "cameraName"});
    CHECK(keys_of(find_view(views, kTouptekFocuserKey)) == std::vector<std::string>{"focuserIndex", "focuserId"});
    CHECK(keys_of(find_view(views, kTouptekWheelKey)) ==
          std::vector<std::string>{"filterwheelIndex", "filterwheelId", "filterNames"});
    CHECK(keys_of(find_view(views, kTouptekSwitchKey)) ==
          std::vector<std::string>{"switchType", "cameraIndex", "serialNumber", "gpioChip", "pwmFrequencyHz", "ports",
                                   "powerOnState"});

    const FieldRef* names = find_field(find_view(views, kTouptekWheelKey)->fields, "filterNames");
    REQUIRE(names != nullptr);
    CHECK(names->kind == FieldRef::Kind::StringList);
    const FieldRef* ports = find_field(find_view(views, kTouptekSwitchKey)->fields, "ports");
    REQUIRE(ports != nullptr);
    CHECK(ports->kind == FieldRef::Kind::RecordList);
    REQUIRE(ports->record_fields.size() == 2);
    CHECK(std::string_view(ports->record_fields[0].key) == "name");
    CHECK(std::string_view(ports->record_fields[1].key) == "pwm");
    const FieldRef* type = find_field(find_view(views, kTouptekSwitchKey)->fields, "switchType");
    REQUIRE(type != nullptr);
    CHECK(type->allowed_values.empty());  // normalize owns the rule, to keep its wording
    CHECK(same_scalar(type->default_value, std::string{"stellavita"}));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the ToupTek devices available only when built",
          "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kTouptekCameraKey, kTouptekFocuserKey, kTouptekWheelKey, kTouptekSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_TOUPTEK
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when ToupTek is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_TOUPTEK") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_TOUPTEK
    // Nothing here opens the SDK: every ToupTek driver binds at connect.
    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{1});
    auto camera_driver = bind_driver(catalog, kTouptekCameraKey, camera, 3);
    REQUIRE(camera_driver != nullptr);
    CHECK(camera_driver->get_device_type() == DeviceType::Camera);
    CHECK(camera_driver->get_device_number() == 3);

    DeviceConfig focuser;
    focuser.set("focuserId", std::string{"AAF-TEST-1"});
    auto focuser_driver = catalog.create(kTouptekFocuserKey, focuser, 4);
    REQUIRE(focuser_driver != nullptr);
    CHECK(focuser_driver->get_device_type() == DeviceType::Focuser);

    // No id: the factory binds by index (#2892).
    DeviceConfig focuser_by_index;
    focuser_by_index.set("focuserIndex", std::int64_t{2});
    auto focuser_by_index_driver = catalog.create(kTouptekFocuserKey, focuser_by_index, 9);
    REQUIRE(focuser_by_index_driver != nullptr);
    CHECK(focuser_by_index_driver->get_device_type() == DeviceType::Focuser);
    CHECK(focuser_by_index_driver->get_device_number() == 9);

    DeviceConfig wheel;
    wheel.set("filterwheelIndex", std::int64_t{1});
    wheel.set("filterNames", std::vector<std::string>{"L", "R"});
    auto wheel_driver = catalog.create(kTouptekWheelKey, wheel, 5);
    REQUIRE(wheel_driver != nullptr);
    {
        // The factory's pass-through: filterNames reaches the driver.
        const auto names = dynamic_cast<FilterWheelDriver&>(*wheel_driver).get_names();
        REQUIRE(names.size() >= 2);
        CHECK(names[0] == "L");
        CHECK(names[1] == "R");
    }

    DeviceConfig thermal;
    thermal.set("switchType", std::string{"thermal"});
    thermal.set("cameraIndex", std::int64_t{2});
    auto thermal_driver = bind_driver(catalog, kTouptekSwitchKey, thermal, 6);
    REQUIRE(thermal_driver != nullptr);
    CHECK(thermal_driver->get_device_type() == DeviceType::Switch);

    DeviceConfig bad_thermal;
    bad_thermal.set("switchType", std::string{"Thermal"});
    // The factory's own refusal, by its text: a build without StellaVita also answers InvalidValue ("not built").
    try {
        (void)bind_driver(catalog, kTouptekSwitchKey, bad_thermal, 7);
        FAIL("an unknown switchType must throw");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidValue);
        CHECK(std::string(e.what()) == "Unknown ToupTek switchType 'Thermal' (expected 'thermal' or 'stellavita')");
    }
#ifdef ALPACACORE_TOUPTEK_STELLAVITA
    auto powerbox = bind_driver(catalog, kTouptekSwitchKey, DeviceConfig{}, 8);  // the default is stellavita
    REQUIRE(powerbox != nullptr);
    CHECK(powerbox->get_device_type() == DeviceType::Switch);
#else
    try {
        (void)bind_driver(catalog, kTouptekSwitchKey, DeviceConfig{}, 8);
        FAIL("a stellavita switch must throw when StellaVita is not built");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()).find("ToupTek StellaVita switch not built") != std::string::npos);
    }
#endif
#endif
}

// attachedcameras?vendor=touptek / playerone (#2313): a built vendor registers its camera lister. Only the
// registration is checked here; the listers run over the vendors' fake C libraries in their *_c_api_tests.
TEST_CASE("Builtin catalog - ToupTek and Player One register a camera lister only when built",
          "[catalog][touptek][playerone][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto has = [&catalog](const char* vendor) {
        return std::ranges::any_of(catalog.camera_listers(),
                                   [vendor](const auto& entry) { return entry.vendor == vendor && entry.list; });
    };
#ifdef ALPACACORE_ENABLE_TOUPTEK
    CHECK(has("touptek"));
#else
    CHECK_FALSE(has("touptek"));
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
    CHECK(has("playerone"));
#else
    CHECK_FALSE(has("playerone"));
#endif
}

// Falsified by: touptek_thermal_listing.cpp:25 the built-in catalog not registering the ToupTek thermal lister (the
// thermal camera picker gets no list for touptek).
TEST_CASE("Builtin catalog - ToupTek registers a thermal camera lister only when built", "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
#ifdef ALPACACORE_ENABLE_TOUPTEK
    // The real ToupTek library: a runner has no camera, so only the registration is checked.
    CHECK(catalog.list_thermal_cameras("touptek").has_value());
#else
    CHECK_FALSE(catalog.list_thermal_cameras("touptek").has_value());
#endif
}

TEST_CASE("Builtin catalog - ToupTek switch normalize accepts thermal and stellavita and refuses others",
          "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    for (const char* ok : {"thermal", "stellavita"}) {
        DeviceConfig cfg;
        cfg.set("switchType", std::string{ok});
        CHECK_FALSE(catalog.normalize(kTouptekSwitchKey, cfg, Source::Api).rejection.has_value());
    }
    // Absent means stellavita, as the router arm defaulted it.
    CHECK_FALSE(catalog.normalize(kTouptekSwitchKey, DeviceConfig{}, Source::Api).rejection.has_value());

    for (const char* bad : {"Thermal", "", "powerbox"}) {
        DeviceConfig cfg;
        cfg.set("switchType", std::string{bad});
        const auto api = catalog.normalize(kTouptekSwitchKey, cfg, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection ==
              std::string("Unknown ToupTek switchType '") + bad + "' (expected 'thermal' or 'stellavita')");
    }
}

TEST_CASE("Builtin catalog - a ToupTek thermal cameraIndex below -1 is refused by the API and loads as Auto",
          "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig cfg;
    cfg.set("switchType", std::string{"thermal"});
    cfg.set("cameraIndex", std::int64_t{-2});

    const auto api = catalog.normalize(kTouptekSwitchKey, cfg, Source::Api);
    REQUIRE(api.rejection.has_value());
    CHECK(*api.rejection == "cameraIndex must be -1 (Auto) or a camera index");

    const auto stored = catalog.normalize(kTouptekSwitchKey, cfg, Source::Persisted);
    CHECK_FALSE(stored.rejection.has_value());
    CHECK(stored.warnings == std::vector<std::string>{"cameraIndex below -1 loads as Auto"});
}

// Falsified by: touptek_schema.cpp:51 the cameraIndex bound `< -1` becoming `<= -1` (Auto is refused by the API and
// warned about on load).
TEST_CASE("Builtin catalog - a ToupTek thermal cameraIndex of -1 is Auto and accepted with no warning",
          "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig cfg;
    cfg.set("switchType", std::string{"thermal"});
    cfg.set("cameraIndex", std::int64_t{-1});

    const auto api = catalog.normalize(kTouptekSwitchKey, cfg, Source::Api);
    CHECK_FALSE(api.rejection.has_value());
    CHECK(api.warnings.empty());
    const auto stored = catalog.normalize(kTouptekSwitchKey, cfg, Source::Persisted);
    CHECK_FALSE(stored.rejection.has_value());
    CHECK(stored.warnings.empty());
}

#ifdef ALPACACORE_TOUPTEK_STELLAVITA
TEST_CASE("Builtin catalog - ToupTek stellavita gpioChip must be the board chip", "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig board;
    board.set("gpioChip", std::string{"/dev/gpiochip0"});
    CHECK_FALSE(catalog.normalize(kTouptekSwitchKey, board, Source::Api).rejection.has_value());

    DeviceConfig other;
    other.set("gpioChip", std::string{"/dev/gpiochip1"});
    const auto refused = catalog.normalize(kTouptekSwitchKey, other, Source::Api);
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->rfind("Hardware config refused: 'gpioChip' must be '/dev/gpiochip0' for this board", 0) ==
          0);

    // The thermal backend opens no GPIO chip, so the field is not checked there.
    other.set("switchType", std::string{"thermal"});
    CHECK_FALSE(catalog.normalize(kTouptekSwitchKey, other, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - ToupTek stellavita factory refuses a foreign gpioChip", "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    register_builtin_factories(catalog);
#ifdef ALPACACORE_ENABLE_TOUPTEK
    DeviceConfig cfg;
    cfg.set("gpioChip", std::string{"/dev/gpiochip1"});
    try {
        (void)bind_driver(catalog, kTouptekSwitchKey, cfg, 9);
        FAIL("a foreign gpioChip must be refused on the persisted path");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()).rfind("Hardware config refused: 'gpioChip'", 0) == 0);
    }
#endif
}

// Issue #4124: an identity text no camera can have is refused from the API; a saved one is dropped with a warning, so
// the entry stays listed and learns it again.
TEST_CASE("Builtin catalog - a ToupTek or Altair serial number no camera can have is refused or dropped",
          "[catalog][touptek][altair][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    DeviceConfig thermal;
    thermal.set("switchType", std::string{"thermal"});
    const std::vector<std::pair<DeviceKey, DeviceConfig>> entries{
        {kTouptekCameraKey, DeviceConfig{}},
        {DeviceKey{"altair", DeviceType::Camera}, DeviceConfig{}},
        {kTouptekSwitchKey, thermal},
    };
    for (const auto& [key, base] : entries) {
        CAPTURE(key.vendor);
        DeviceConfig good = base;
        good.set("serialNumber", std::string{"TP2305111234567890ABCDEF12345678"});  // 32 characters, the longest
        CHECK_FALSE(catalog.normalize(key, good, Source::Api).rejection.has_value());
        CHECK(catalog.sanitize(key, good).find_value("serialNumber") != nullptr);

        for (const std::string& bad :
             {std::string(33, 'A') + "B", std::string("TP 1"), std::string("TP\n1"), std::string("0000000000")}) {
            DeviceConfig config = base;
            config.set("serialNumber", bad);
            const auto api = catalog.normalize(key, config, Source::Api);
            REQUIRE(api.rejection.has_value());
            CHECK(*api.rejection == "Invalid value for serialNumber");
            const auto saved = catalog.normalize(key, config, Source::Persisted);
            CHECK_FALSE(saved.rejection.has_value());
            CHECK(saved.warnings.size() == 1);
            CHECK(saved.config.find_value("serialNumber") == nullptr);
        }
    }
    DeviceConfig named;
    named.set("cameraName", std::string{"ATR\n2600M"});
    CHECK(catalog.normalize(kTouptekCameraKey, named, Source::Api).rejection == "Invalid value for cameraName");
    CHECK(catalog.normalize(kTouptekCameraKey, named, Source::Persisted).config.find_value("cameraName") == nullptr);
}

#ifdef ALPACACORE_ENABLE_TOUPTEK
// Falsified by: touptek_catalog.cpp:51 pwmFrequencyHz not passed to the switch (a fixed frequency is built).
TEST_CASE("Builtin catalog - ToupTek stellavita factory refuses a pwmFrequencyHz of 0 or above 100000",
          "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    for (const std::int64_t bad : {std::int64_t{0}, std::int64_t{100001}}) {
        DeviceConfig cfg;
        cfg.set("pwmFrequencyHz", bad);
        require_alpaca_error([&] { (void)bind_driver(catalog, kTouptekSwitchKey, cfg, 8); }, AlpacaError::InvalidValue);
    }
    DeviceConfig top;
    top.set("pwmFrequencyHz", std::int64_t{100000});
    CHECK(bind_driver(catalog, kTouptekSwitchKey, top, 8) != nullptr);
}

// Falsified by: touptek_catalog.cpp:53-58 the ports overrides dropped, applied from the wrong record or to the wrong
// port, a missing name or pwm read as set, or pwm false read as true.
TEST_CASE("Builtin catalog - ToupTek stellavita ports overrides set each port's name and pwm in order",
          "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig dew;
    dew.set("name", std::string{"Dew"});
    dew.set("pwm", true);
    DeviceConfig fan;
    fan.set("name", std::string{"Fan"});
    fan.set("pwm", false);
    DeviceConfig unnamed;
    unnamed.set("pwm", true);
    DeviceConfig cfg;
    cfg.set("ports", std::vector<DeviceConfig>{dew, fan, unnamed});
    auto driver = bind_driver(catalog, kTouptekSwitchKey, cfg, 8);
    auto& sw = dynamic_cast<SwitchDriver&>(*driver);
    REQUIRE(sw.get_max_switch() == 4);
    CHECK(sw.get_switch_name(0) == "Dew");
    CHECK(sw.get_switch_name(1) == "Fan");
    CHECK(sw.get_switch_name(2) == "Port 3");
    CHECK(sw.get_switch_name(3) == "Port 4");
    CHECK(sw.get_max_switch_value(0) == 100.0);
    CHECK(sw.get_max_switch_value(1) == 1.0);
    CHECK(sw.get_max_switch_value(2) == 100.0);
    CHECK(sw.get_max_switch_value(3) == 1.0);
}

// Falsified by: touptek_catalog.cpp:55 the override loop bound past the four ports (the fifth record is written past
// the port table).
TEST_CASE("Builtin catalog - ToupTek stellavita takes only the first four ports overrides",
          "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    std::vector<DeviceConfig> records;
    for (const char* name : {"A", "B", "C", "D", "E"}) {
        DeviceConfig record;
        record.set("name", std::string{name});
        records.push_back(record);
    }
    DeviceConfig cfg;
    cfg.set("ports", records);
    auto driver = bind_driver(catalog, kTouptekSwitchKey, cfg, 8);
    auto& sw = dynamic_cast<SwitchDriver&>(*driver);
    REQUIRE(sw.get_max_switch() == 4);
    CHECK(sw.get_switch_name(0) == "A");
    CHECK(sw.get_switch_name(3) == "D");
}

// Falsified by: touptek_catalog.cpp:61 powerOnState not mapped (leave becomes a policy that restores saved values).
TEST_CASE("Builtin catalog - ToupTek stellavita with powerOnState leave touches no port at start",
          "[catalog][touptek][unit]") {
    alpacacore::test::TempPowerPortDir dir;
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig cfg;
    cfg.set("powerOnState", std::string{"leave"});
    auto driver = bind_driver(catalog, kTouptekSwitchKey, cfg, 8);
    REQUIRE(util::PowerPortStateStore::save(driver->get_unique_id(), 0, 100.0));

    // Any log from the board (the INFO of a write, or the WARN of a chip that does not open) means a port was tried.
    std::vector<std::string> logs;
    const auto previous = logging::get_log_sink();
    logging::set_log_sink([&logs](logging::LogLevel, std::string_view component, std::string_view message) {
        if (component == "TOUPTEK_STELLAVITA") logs.emplace_back(message);
    });
    driver->apply_power_on_state(true);
    logging::set_log_sink(previous);
    CHECK(logs.empty());
}
#endif
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
// Falsified by: touptek_catalog.cpp:86 and :98 focuserId and filterwheelId ignored (the factory binds by index).
TEST_CASE("Builtin catalog - a ToupTek focuserId or filterwheelId names the device's UniqueID",
          "[catalog][touptek][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig focuser;
    focuser.set("focuserId", std::string{"AAF-TEST-1"});
    CHECK(catalog.create(kTouptekFocuserKey, focuser, 4)->get_unique_id() == "TOUPTEK_AAF_AAF-TEST-1");
    DeviceConfig wheel;
    wheel.set("filterwheelId", std::string{"W-1"});
    CHECK(catalog.create(kTouptekWheelKey, wheel, 5)->get_unique_id() == "TOUPTEK_AFW_W-1");
}
#endif

TEST_CASE("Builtin catalog - ToupTek sanitize keeps the declared fields per device type", "[catalog][touptek][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{1});
    camera.set("focuserIndex", std::int64_t{5});  // a focuser key, not a camera one
    const DeviceConfig kept_camera = catalog.sanitize(kTouptekCameraKey, camera);
    CHECK(kept_camera.entries().size() == 1);
    CHECK_FALSE(kept_camera.has("focuserIndex"));

    DeviceConfig focuser;
    focuser.set("focuserIndex", std::int64_t{2});
    focuser.set("focuserId", std::string{"AAF-1"});
    focuser.set("bogusKey", std::int64_t{1});
    const DeviceConfig kept_focuser = catalog.sanitize(kTouptekFocuserKey, focuser);
    CHECK(kept_focuser.entries().size() == 2);
    CHECK_FALSE(kept_focuser.has("bogusKey"));

    DeviceConfig wheel;
    wheel.set("filterwheelIndex", std::int64_t{1});
    wheel.set("filterwheelId", std::string{"AFW-1"});
    wheel.set("filterNames", std::vector<std::string>{"L", "R", "G"});
    wheel.set("cameraIndex", std::int64_t{3});
    const DeviceConfig kept_wheel = catalog.sanitize(kTouptekWheelKey, wheel);
    CHECK(kept_wheel.entries().size() == 3);
    CHECK(kept_wheel.has("filterNames"));
    CHECK_FALSE(kept_wheel.has("cameraIndex"));

    DeviceConfig sw;
    sw.set("switchType", std::string{"stellavita"});
    sw.set("cameraIndex", std::int64_t{2});
    sw.set("gpioChip", std::string{"/dev/gpiochip0"});
    sw.set("pwmFrequencyHz", std::int64_t{100});
    DeviceConfig port;
    port.set("name", std::string{"Flat Panel"});
    port.set("pwm", true);
    port.set("bogusKey", true);
    sw.set("ports", std::vector<DeviceConfig>{port});
    sw.set("bogusKey", std::int64_t{1});
    const DeviceConfig kept_switch = catalog.sanitize(kTouptekSwitchKey, sw);
    CHECK(kept_switch.entries().size() == 5);
    CHECK_FALSE(kept_switch.has("bogusKey"));
    const ConfigValue* ports_value = kept_switch.find_value("ports");
    REQUIRE(ports_value != nullptr);
    const auto* kept_ports = std::get_if<std::vector<DeviceConfig>>(ports_value);
    REQUIRE(kept_ports != nullptr);
    REQUIRE(kept_ports->size() == 1);
    CHECK((*kept_ports)[0].has("name"));
    CHECK((*kept_ports)[0].has("pwm"));
    CHECK_FALSE((*kept_ports)[0].has("bogusKey"));
}

// ---------------------------------------------------------------------------
// Gemini focuser, flat panel and Power & Data Hub switch. The focuser, flat
// panel and hub auto-detect factories construct without a scan (#659), so no
// port is opened here.
// ---------------------------------------------------------------------------

namespace {
const DeviceKey kGeminiFocuserKey{"gemini", DeviceType::Focuser};
const DeviceKey kGeminiPanelKey{"gemini", DeviceType::CoverCalibrator};
const DeviceKey kGeminiSwitchKey{"gemini", DeviceType::Switch};
}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Gemini devices in every build",
          "[catalog][gemini][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key : {kGeminiFocuserKey, kGeminiPanelKey, kGeminiSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_GEMINI");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    }
    CHECK(keys_of(find_view(views, kGeminiFocuserKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "baudRate", "focuserIndex"});
    CHECK(keys_of(find_view(views, kGeminiPanelKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "baudRate", "flatPanelModel", "panelIndex"});
    CHECK(keys_of(find_view(views, kGeminiSwitchKey)) ==
          std::vector<std::string>{"switchType", "connectionType", "portPath", "baudRate", "hubIndex"});

    // The hub's serial default differs from the focuser's and the panel's.
    CHECK(same_scalar(find_field(find_view(views, kGeminiFocuserKey)->fields, "baudRate")->default_value,
                      std::int64_t{9600}));
    CHECK(same_scalar(find_field(find_view(views, kGeminiPanelKey)->fields, "baudRate")->default_value,
                      std::int64_t{9600}));
    CHECK(same_scalar(find_field(find_view(views, kGeminiSwitchKey)->fields, "baudRate")->default_value,
                      std::int64_t{19200}));
    CHECK(same_scalar(find_field(find_view(views, kGeminiPanelKey)->fields, "flatPanelModel")->default_value,
                      std::string{"lite"}));
    CHECK(same_scalar(find_field(find_view(views, kGeminiSwitchKey)->fields, "switchType")->default_value,
                      std::string{"pdh-adv3"}));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the Gemini devices available only when built",
          "[catalog][gemini][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kGeminiFocuserKey, kGeminiPanelKey, kGeminiSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_GEMINI
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when Gemini is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_GEMINI") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_GEMINI
    // Nothing here opens a port: the by-index paths resolve at connect (#659).
    auto focuser_auto = catalog.create(kGeminiFocuserKey, DeviceConfig{}, 3);
    REQUIRE(focuser_auto != nullptr);
    CHECK(focuser_auto->get_device_type() == DeviceType::Focuser);
    CHECK(focuser_auto->get_device_number() == 3);
    CHECK_FALSE(focuser_auto->get_connected());

    DeviceConfig focuser_serial;
    focuser_serial.set("connectionType", std::string{"serial"});
    focuser_serial.set("portPath", std::string{"/dev/ttyUSB-no-such-gemini"});
    REQUIRE(catalog.create(kGeminiFocuserKey, focuser_serial, 4) != nullptr);
    // Serial with no port falls back to auto-detect, as the router arm did.
    DeviceConfig focuser_no_port;
    focuser_no_port.set("connectionType", std::string{"serial"});
    REQUIRE(catalog.create(kGeminiFocuserKey, focuser_no_port, 5) != nullptr);

    for (const char* model : {"lite", "v2", "pro", "unknown"}) {
        INFO(model);
        DeviceConfig panel;
        panel.set("flatPanelModel", std::string{model});
        auto by_index = catalog.create(kGeminiPanelKey, panel, 6);
        REQUIRE(by_index != nullptr);
        CHECK(by_index->get_device_type() == DeviceType::CoverCalibrator);
        panel.set("connectionType", std::string{"serial"});
        panel.set("portPath", std::string{"/dev/ttyUSB-no-such-gemini"});
        REQUIRE(catalog.create(kGeminiPanelKey, panel, 7) != nullptr);
    }

    auto hub_auto = catalog.create(kGeminiSwitchKey, DeviceConfig{}, 8);
    REQUIRE(hub_auto != nullptr);
    CHECK(hub_auto->get_device_type() == DeviceType::Switch);
    DeviceConfig hub_serial;
    hub_serial.set("connectionType", std::string{"serial"});
    hub_serial.set("portPath", std::string{"/dev/ttyUSB-no-such-gemini"});
    REQUIRE(catalog.create(kGeminiSwitchKey, hub_serial, 9) != nullptr);

    // A serial hub with no port is built (#508 item 1) so a saved entry stays registered, but
    // never into a hub that would auto-detect behind the user's back: its connect refuses.
    DeviceConfig hub_no_port;
    hub_no_port.set("connectionType", std::string{"serial"});
    auto hub_unported = catalog.create(kGeminiSwitchKey, hub_no_port, 10);
    REQUIRE(hub_unported != nullptr);
    require_alpaca_error([&] { hub_unported->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(hub_unported->get_connected());
    DeviceConfig hub_bad_type;
    hub_bad_type.set("switchType", std::string{"not-a-backend"});
    require_alpaca_error([&] { (void)catalog.create(kGeminiSwitchKey, hub_bad_type, 11); }, AlpacaError::InvalidValue);
#endif
}

#ifdef ALPACACORE_ENABLE_GEMINI
TEST_CASE("Builtin catalog - Gemini publishes the USB scan tokens for each device", "[catalog][gemini][unit]") {
    namespace gemini = alpacacore::vendor::gemini;
    const DeviceCatalog catalog = builtin_catalog();
    const auto& identities = catalog.usb_serial_identities();
    const auto check_tokens = [&](const DeviceKey& key, const std::vector<std::string>& expected) {
        CAPTURE(static_cast<int>(key.type));
        const auto found = std::find_if(identities.begin(), identities.end(),
                                        [&](const UsbSerialIdentity& row) { return row.key == key; });
        REQUIRE(found != identities.end());
        CHECK(found->tokens == expected);
    };
    check_tokens(kGeminiFocuserKey, gemini::gemini_focuser_usb_tokens());
    check_tokens(kGeminiPanelKey, gemini::gemini_flatpanel_usb_tokens());
    check_tokens(kGeminiSwitchKey, gemini::gemini_pdh_usb_tokens());
}
TEST_CASE("Builtin catalog - Gemini focuser connects to the configured serial path or index",
          "[catalog][gemini][unit]") {
    namespace gemini = alpacacore::vendor::gemini;
    const int route = GENERATE(0, 1, 2);
    CAPTURE(route);
    alpacacore::test::FakeGeminiFocuser first;
    alpacacore::test::FakeGeminiFocuser second;
    gemini::GeminiFocuserScanHooks hooks;
    hooks.enumerate = [&] {
        std::vector<gemini::GeminiPortInfo> ports{{first.slave_path(), ""}};
        if (route == 1) ports.push_back({second.slave_path(), ""});
        return ports;
    };
    gemini::set_gemini_focuser_scan_hooks_for_testing(std::move(hooks));
    struct ResetScan {
        ~ResetScan() { gemini::set_gemini_focuser_scan_hooks_for_testing({}); }
    } reset_scan;

    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("focuserIndex", std::int64_t{route == 1 ? 1 : 0});
    if (route == 2) config.set("portPath", second.slave_path());
    auto driver = builtin_catalog().create(kGeminiFocuserKey, config, 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(first.count(":08#") == (route == 0 ? 1 : 0));
    CHECK(second.count(":08#") == (route == 0 ? 0 : 1));
    driver->set_connected(false);
}

TEST_CASE("Builtin catalog - Gemini flat panel scans only when the serial path is empty", "[catalog][gemini][unit]") {
    namespace gemini = alpacacore::vendor::gemini;
    const bool explicit_port = GENERATE(false, true);
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeGeminiFlatPanelLite scanned;
    alpacacore::test::FakeGeminiFlatPanelLite configured;
    gemini::GeminiFlatPanelScanHooks hooks;
    hooks.enumerate = [&] { return std::vector<gemini::GeminiFlatPanelPortInfo>{{scanned.slave_path(), ""}}; };
    gemini::set_gemini_flatpanel_scan_hooks_for_testing(std::move(hooks));
    struct ResetScan {
        ~ResetScan() { gemini::set_gemini_flatpanel_scan_hooks_for_testing({}); }
    } reset_scan;

    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    if (explicit_port) config.set("portPath", configured.slave_path());
    auto driver = builtin_catalog().create(kGeminiPanelKey, config, 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK((scanned.count(">H#") > 0) == !explicit_port);
    CHECK((configured.count(">H#") > 0) == explicit_port);
    driver->set_connected(false);
}

TEST_CASE("Builtin catalog - Gemini PDH connects to the configured hub index", "[catalog][gemini][unit]") {
    namespace gemini = alpacacore::vendor::gemini;
    const int index = GENERATE(0, 1);
    CAPTURE(index);
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeGeminiPdh first;
    alpacacore::test::FakeGeminiPdh second;
    gemini::GeminiPdhScanHooks hooks;
    hooks.enumerate = [&] {
        return std::vector<gemini::GeminiPdhPortInfo>{{first.slave_path(), ""}, {second.slave_path(), ""}};
    };
    gemini::set_gemini_pdh_scan_hooks_for_testing(std::move(hooks));
    struct ResetScan {
        ~ResetScan() { gemini::set_gemini_pdh_scan_hooks_for_testing({}); }
    } reset_scan;

    DeviceConfig config;
    config.set("hubIndex", std::int64_t{index});
    auto driver = builtin_catalog().create(kGeminiSwitchKey, config, 0);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK((first.count(">G#") > 0) == (index == 0));
    CHECK((second.count(">G#") > 0) == (index == 1));
    driver->set_connected(false);
}
#endif

TEST_CASE("Builtin catalog - Gemini switch normalize refuses a bad switchType, a missing port or a negative hubIndex",
          "[catalog][gemini][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    CHECK_FALSE(catalog.normalize(kGeminiSwitchKey, DeviceConfig{}, Source::Api).rejection.has_value());

    DeviceConfig bad_type;
    bad_type.set("switchType", std::string{"not-a-backend"});
    const auto bad = catalog.normalize(kGeminiSwitchKey, bad_type, Source::Api);
    REQUIRE(bad.rejection.has_value());
    CHECK(*bad.rejection == "Unknown Gemini switchType: not-a-backend (supported: pdh-adv3)");

    DeviceConfig no_port;
    no_port.set("connectionType", std::string{"serial"});
    const auto no_port_api = catalog.normalize(kGeminiSwitchKey, no_port, Source::Api);
    REQUIRE(no_port_api.rejection.has_value());
    CHECK(*no_port_api.rejection == "portPath is required when connectionType is 'serial' (or use 'auto').");
    // A saved config is kept and warned about, so it stays editable.
    const auto no_port_saved = catalog.normalize(kGeminiSwitchKey, no_port, Source::Persisted);
    CHECK_FALSE(no_port_saved.rejection.has_value());
    REQUIRE(no_port_saved.warnings.size() == 1);

    no_port.set("portPath", std::string{"/dev/ttyUSB-gemini"});
    CHECK_FALSE(catalog.normalize(kGeminiSwitchKey, no_port, Source::Api).rejection.has_value());

    DeviceConfig negative;
    negative.set("hubIndex", std::int64_t{-1});
    const auto negative_api = catalog.normalize(kGeminiSwitchKey, negative, Source::Api);
    REQUIRE(negative_api.rejection.has_value());
    CHECK(*negative_api.rejection == "hubIndex must be >= 0.");
    negative.set("hubIndex", std::int64_t{0});
    CHECK_FALSE(catalog.normalize(kGeminiSwitchKey, negative, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - Gemini sanitize keeps the declared fields per device type", "[catalog][gemini][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig panel;
    panel.set("connectionType", std::string{"serial"});
    panel.set("portPath", std::string{"/dev/ttyUSB3"});
    panel.set("baudRate", std::int64_t{19200});
    panel.set("flatPanelModel", std::string{"pro"});
    panel.set("panelIndex", std::int64_t{2});
    panel.set("focuserIndex", std::int64_t{5});  // a focuser key, not a panel one
    panel.set("hubIndex", std::int64_t{1});      // a switch key, not a panel one
    const DeviceConfig kept_panel = catalog.sanitize(kGeminiPanelKey, panel);
    CHECK(kept_panel.entries().size() == 5);
    CHECK_FALSE(kept_panel.has("focuserIndex"));
    CHECK_FALSE(kept_panel.has("hubIndex"));
    CHECK(string_at(kept_panel, "flatPanelModel") == "pro");

    DeviceConfig hub;
    hub.set("switchType", std::string{"pdh-adv3"});
    hub.set("connectionType", std::string{"auto"});
    hub.set("hubIndex", std::int64_t{1});
    hub.set("portPath", std::string{"/dev/ttyUSB3"});
    hub.set("panelIndex", std::int64_t{2});
    const DeviceConfig kept_hub = catalog.sanitize(kGeminiSwitchKey, hub);
    CHECK(kept_hub.has("switchType"));
    CHECK(kept_hub.has("hubIndex"));
    CHECK(kept_hub.has("portPath"));  // a declared field is kept whatever connectionType is (ADR 0004)
    CHECK_FALSE(kept_hub.has("panelIndex"));

    DeviceConfig focuser;
    focuser.set("focuserIndex", std::int64_t{1});
    focuser.set("flatPanelModel", std::string{"v2"});
    const DeviceConfig kept_focuser = catalog.sanitize(kGeminiFocuserKey, focuser);
    CHECK(kept_focuser.has("focuserIndex"));
    CHECK_FALSE(kept_focuser.has("flatPanelModel"));
}

// ---------------------------------------------------------------------------
// WandererAstro cover calibrator, rotator, filter wheel and WandererBox switch.
// Every auto-detect factory constructs without a scan (#659), so no port is
// opened here.
// ---------------------------------------------------------------------------

namespace {
const DeviceKey kWandererCoverKey{"wandererastro", DeviceType::CoverCalibrator};
const DeviceKey kWandererRotatorKey{"wandererastro", DeviceType::Rotator};
const DeviceKey kWandererWheelKey{"wandererastro", DeviceType::FilterWheel};
const DeviceKey kWandererBoxKey{"wandererastro", DeviceType::Switch};
}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the WandererAstro devices in every build",
          "[catalog][wandererastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key : {kWandererCoverKey, kWandererRotatorKey, kWandererWheelKey, kWandererBoxKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_WANDERERASTRO");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
        CHECK(same_scalar(find_field(v->fields, "baudRate")->default_value, std::int64_t{19200}));
    }
    CHECK(keys_of(find_view(views, kWandererCoverKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "baudRate", "coverIndex"});
    CHECK(keys_of(find_view(views, kWandererRotatorKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "baudRate", "rotatorIndex"});
    CHECK(
        keys_of(find_view(views, kWandererWheelKey)) ==
        std::vector<std::string>{"connectionType", "portPath", "baudRate", "wandererFilterwheelIndex", "filterNames"});
    CHECK(keys_of(find_view(views, kWandererBoxKey)) ==
          std::vector<std::string>{"switchType", "connectionType", "portPath", "baudRate", "boxIndex"});

    // filterNames is a declared string list, so the catalog (not the router) rejects a wrong type.
    CHECK(find_field(find_view(views, kWandererWheelKey)->fields, "filterNames")->kind == FieldRef::Kind::StringList);
    CHECK(same_scalar(find_field(find_view(views, kWandererBoxKey)->fields, "switchType")->default_value,
                      std::string{"wandererbox-pro-v3"}));
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the WandererAstro devices available only when built",
          "[catalog][wandererastro][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kWandererCoverKey, kWandererRotatorKey, kWandererWheelKey, kWandererBoxKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when WandererAstro is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_WANDERERASTRO") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    const auto& identities = catalog.usb_serial_identities();
    const std::pair<DeviceKey, DeviceType> keys[] = {{kWandererCoverKey, DeviceType::CoverCalibrator},
                                                     {kWandererRotatorKey, DeviceType::Rotator},
                                                     {kWandererWheelKey, DeviceType::FilterWheel},
                                                     {kWandererBoxKey, DeviceType::Switch}};
    for (const auto& [key, type] : keys) {
        // Nothing here opens a port: the by-index paths resolve at connect (#659).
        const auto identity = std::find_if(identities.begin(), identities.end(),
                                           [&](const UsbSerialIdentity& row) { return row.key == key; });
        REQUIRE(identity != identities.end());
        CHECK(std::find(identity->tokens.begin(), identity->tokens.end(), "CH340") != identity->tokens.end());

        auto auto_mode = catalog.create(key, DeviceConfig{}, 3);
        REQUIRE(auto_mode != nullptr);
        CHECK(auto_mode->get_device_type() == type);
        CHECK(auto_mode->get_device_number() == 3);
        CHECK_FALSE(auto_mode->get_connected());

        DeviceConfig serial;
        serial.set("connectionType", std::string{"serial"});
        serial.set("portPath", std::string{"/dev/ttyUSB-no-such-wanderer"});
        REQUIRE(catalog.create(key, serial, 4) != nullptr);

        // Serial mode means an explicit port: no silent auto-detect. A saved entry with none is
        // still built (#508 item 1) and its connect refuses naming portPath.
        DeviceConfig no_port;
        no_port.set("connectionType", std::string{"serial"});
        auto unported = catalog.create(key, no_port, 5);
        REQUIRE(unported != nullptr);
        require_alpaca_error([&] { unported->set_connected(true); }, AlpacaError::NotConnected);
        CHECK_FALSE(unported->get_connected());
    }

    DeviceConfig names;
    const std::vector<std::string> filters{"L", "R", "G", "B", "Ha", "OIII", "SII", "Dark"};
    names.set("filterNames", filters);
    auto wheel = catalog.create(kWandererWheelKey, names, 6);
    REQUIRE(wheel != nullptr);
    CHECK(wheel->get_device_type() == DeviceType::FilterWheel);
    CHECK(dynamic_cast<FilterWheelDriver&>(*wheel).get_names() == filters);

    DeviceConfig bad_type;
    bad_type.set("switchType", std::string{"not-a-backend"});
    require_alpaca_error([&] { (void)catalog.create(kWandererBoxKey, bad_type, 7); }, AlpacaError::InvalidValue);
#endif
}

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
// Falsified by: wandererastro_catalog.cpp is_serial ignoring an explicitly chosen serial port.
TEST_CASE("Builtin catalog - WandererAstro serial factories connect on the configured ports",
          "[catalog][wandererastro][unit][fake]") {
    using alpacacore::test::FakeSerialStreamer;
    // If the factory accidentally auto-detects, its scan stays in this empty tree.
    const alpacacore::test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    register_wandererastro_schema(catalog);
    register_wandererastro_factory(catalog, tree.roots());
    const auto check_port = [&](const DeviceKey& key, const std::string& port) {
        CAPTURE(key.type, port);
        DeviceConfig serial;
        serial.set("connectionType", std::string{"serial"});
        serial.set("portPath", port);
        auto driver = catalog.create(key, serial, 0);
        REQUIRE(driver);
        driver->set_connected(true);
        CHECK(driver->get_connected());
        driver->set_connected(false);
    };

    SECTION("cover") {
        FakeSerialStreamer cover("WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                 std::chrono::milliseconds(20));
        check_port(kWandererCoverKey, cover.slave_path());
    }
    SECTION("rotator") {
        alpacacore::test::FakeWandererRotator rotator;
        check_port(kWandererRotatorKey, rotator.slave_path());
    }
    SECTION("filter wheel") {
        FakeSerialStreamer wheel("WSFW368A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n", std::chrono::milliseconds(20));
        check_port(kWandererWheelKey, wheel.slave_path());
    }
    SECTION("box") {
        FakeSerialStreamer box(
            "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
            std::chrono::milliseconds(20));
        check_port(kWandererBoxKey, box.slave_path());
    }
}

// Falsified by: wandererastro_catalog.cpp cover factory passing index zero instead of configured index.
TEST_CASE("Builtin catalog - WandererAstro auto factories keep the selected index",
          "[catalog][wandererastro][unit][fake]") {
    using alpacacore::test::FakeSerialStreamer;
    alpacacore::test::FakeUsbSerialTree tree;
    DeviceCatalog catalog;
    register_wandererastro_schema(catalog);
    register_wandererastro_factory(catalog, tree.roots());
    const auto check_index = [&](const DeviceKey& key, std::string_view field, const auto& first, const auto& second) {
        tree.add_linked_port("ttyUSB0", first.slave_path(), "1a86", "", "USB Serial", "usb-CH340-first");
        tree.add_linked_port("ttyUSB1", second.slave_path(), "1a86", "", "USB Serial", "usb-CH340-second");

        const auto check_selected = [&](const DeviceConfig& config, const std::string& selected,
                                        const std::string& unused) {
            auto driver = catalog.create(key, config, 0);
            REQUIRE(driver);
            driver->set_connected(true);
            CHECK(driver->get_connected());
            CHECK(alpacacore::util::is_serial_port_in_use(selected));
            CHECK_FALSE(alpacacore::util::is_serial_port_in_use(unused));
            driver->set_connected(false);
        };

        check_selected(DeviceConfig{}, first.slave_path(), second.slave_path());

        DeviceConfig config;
        config.set(std::string(field), std::int64_t{-1});
        require_alpaca_error([&] { (void)catalog.create(key, config, 0); }, AlpacaError::InvalidValue);
        config.set(std::string(field), std::int64_t{1});
        check_selected(config, second.slave_path(), first.slave_path());
    };

    SECTION("cover") {
        const std::string frame = "WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n";
        FakeSerialStreamer first(frame, std::chrono::milliseconds(20));
        FakeSerialStreamer second(frame, std::chrono::milliseconds(20));
        check_index(kWandererCoverKey, "coverIndex", first, second);
    }
    SECTION("rotator") {
        alpacacore::test::FakeWandererRotator first;
        alpacacore::test::FakeWandererRotator second;
        check_index(kWandererRotatorKey, "rotatorIndex", first, second);
    }
    SECTION("filter wheel") {
        const std::string frame = "WSFW368A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";
        FakeSerialStreamer first(frame, std::chrono::milliseconds(20));
        FakeSerialStreamer second(frame, std::chrono::milliseconds(20));
        check_index(kWandererWheelKey, "wandererFilterwheelIndex", first, second);
    }
    SECTION("box") {
        const std::string frame =
            "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";
        FakeSerialStreamer first(frame, std::chrono::milliseconds(20));
        FakeSerialStreamer second(frame, std::chrono::milliseconds(20));
        check_index(kWandererBoxKey, "boxIndex", first, second);
    }
}
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
TEST_CASE("Builtin catalog - WandererAstro publishes each device USB scan identity", "[catalog][wandererastro][unit]") {
    namespace wanderer = alpacacore::vendor::wandererastro;
    const auto catalog = builtin_catalog();
    const auto& identities = catalog.usb_serial_identities();
    const auto check_tokens = [&](const DeviceKey& key, const std::vector<std::string>& expected) {
        CAPTURE(static_cast<int>(key.type));
        const auto entry = std::find_if(identities.begin(), identities.end(),
                                        [&](const UsbSerialIdentity& row) { return row.key == key; });
        REQUIRE(entry != identities.end());
        CHECK(entry->tokens == expected);
    };
    check_tokens(kWandererCoverKey, wanderer::wanderer_cover_usb_tokens());
    check_tokens(kWandererWheelKey, wanderer::wanderer_filterwheel_usb_tokens());
    check_tokens(kWandererRotatorKey, wanderer::wanderer_rotator_usb_tokens());
    check_tokens(kWandererBoxKey, wanderer::wandererbox_usb_tokens());
}
#endif

TEST_CASE("Builtin catalog - WandererAstro normalize refuses a missing port, a negative index or a bad switchType",
          "[catalog][wandererastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    const std::pair<DeviceKey, const char*> indexed[] = {{kWandererCoverKey, "coverIndex"},
                                                         {kWandererRotatorKey, "rotatorIndex"},
                                                         {kWandererWheelKey, "wandererFilterwheelIndex"},
                                                         {kWandererBoxKey, "boxIndex"}};
    for (const auto& [key, index_key] : indexed) {
        INFO(index_key);
        CHECK_FALSE(catalog.normalize(key, DeviceConfig{}, Source::Api).rejection.has_value());

        DeviceConfig no_port;
        no_port.set("connectionType", std::string{"serial"});
        const auto no_port_api = catalog.normalize(key, no_port, Source::Api);
        REQUIRE(no_port_api.rejection.has_value());
        CHECK(*no_port_api.rejection == "portPath is required when connectionType is 'serial' (or use 'auto').");
        // A saved config is kept and warned about, so it stays editable.
        const auto no_port_saved = catalog.normalize(key, no_port, Source::Persisted);
        CHECK_FALSE(no_port_saved.rejection.has_value());
        REQUIRE(no_port_saved.warnings.size() == 1);

        no_port.set("portPath", std::string{"/dev/ttyUSB-wanderer"});
        CHECK_FALSE(catalog.normalize(key, no_port, Source::Api).rejection.has_value());

        DeviceConfig negative;
        negative.set(index_key, std::int64_t{-1});
        const auto negative_api = catalog.normalize(key, negative, Source::Api);
        REQUIRE(negative_api.rejection.has_value());
        CHECK(*negative_api.rejection == std::string(index_key) + " must be >= 0.");
        negative.set(index_key, std::int64_t{0});
        CHECK_FALSE(catalog.normalize(key, negative, Source::Api).rejection.has_value());
    }

    DeviceConfig bad_type;
    bad_type.set("switchType", std::string{"not-a-backend"});
    const auto bad = catalog.normalize(kWandererBoxKey, bad_type, Source::Api);
    REQUIRE(bad.rejection.has_value());
    CHECK(*bad.rejection == "Unknown WandererAstro switchType: not-a-backend (supported: wandererbox-pro-v3)");

    // filterNames of the wrong type is rejected by the declared StringList field.
    DeviceConfig wrong_names;
    wrong_names.set("filterNames", std::string{"L,R,G,B"});
    CHECK(catalog.normalize(kWandererWheelKey, wrong_names, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - WandererAstro sanitize keeps the declared fields per device type",
          "[catalog][wandererastro][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig cover;
    cover.set("connectionType", std::string{"auto"});
    cover.set("coverIndex", std::int64_t{1});
    cover.set("rotatorIndex", std::int64_t{2});  // a rotator key, not a cover one
    cover.set("filterNames", std::vector<std::string>{"L"});
    const DeviceConfig kept_cover = catalog.sanitize(kWandererCoverKey, cover);
    CHECK(kept_cover.has("coverIndex"));
    CHECK_FALSE(kept_cover.has("rotatorIndex"));
    CHECK_FALSE(kept_cover.has("filterNames"));

    DeviceConfig wheel;
    wheel.set("wandererFilterwheelIndex", std::int64_t{1});
    wheel.set("filterNames", std::vector<std::string>{"L", "R"});
    wheel.set("filterwheelIndex", std::int64_t{5});  // the ZWO key, not a Wanderer one
    wheel.set("boxIndex", std::int64_t{2});
    const DeviceConfig kept_wheel = catalog.sanitize(kWandererWheelKey, wheel);
    CHECK(kept_wheel.has("wandererFilterwheelIndex"));
    CHECK(kept_wheel.has("filterNames"));
    CHECK_FALSE(kept_wheel.has("filterwheelIndex"));
    CHECK_FALSE(kept_wheel.has("boxIndex"));

    DeviceConfig box;
    box.set("switchType", std::string{"wandererbox-pro-v3"});
    box.set("boxIndex", std::int64_t{1});
    box.set("portPath", std::string{"/dev/ttyUSB4"});
    box.set("coverIndex", std::int64_t{3});
    const DeviceConfig kept_box = catalog.sanitize(kWandererBoxKey, box);
    CHECK(kept_box.has("switchType"));
    CHECK(kept_box.has("boxIndex"));
    CHECK(kept_box.has("portPath"));  // a declared field is kept whatever connectionType is (ADR 0004)
    CHECK_FALSE(kept_box.has("coverIndex"));
}

// ---------------------------------------------------------------------------
// ZWO telescope, camera, EFW filter wheel, EAF focuser, CAA rotator and the switch
// (dew heater, ASIAIR Pro / Plus CM4, ASIAIR Plus RK3568). Every create-based
// factory constructs without touching the SDK or the bus; the camera binds
// through its bind hook (test_zwo_camera_catalog.cpp).
// ---------------------------------------------------------------------------

namespace {
const DeviceKey kZwoTelescopeKey{"zwo", DeviceType::Telescope};
const DeviceKey kZwoCameraKey{"zwo", DeviceType::Camera};
const DeviceKey kZwoWheelKey{"zwo", DeviceType::FilterWheel};
const DeviceKey kZwoFocuserKey{"zwo", DeviceType::Focuser};
const DeviceKey kZwoRotatorKey{"zwo", DeviceType::Rotator};
const DeviceKey kZwoSwitchKey{"zwo", DeviceType::Switch};

DeviceConfig zwo_port(std::int64_t gpio) {
    DeviceConfig port;
    port.set("gpio", gpio);
    return port;
}
}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the ZWO devices in every build",
          "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key :
         {kZwoTelescopeKey, kZwoCameraKey, kZwoWheelKey, kZwoFocuserKey, kZwoRotatorKey, kZwoSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_ZWO");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
        // A stored selector normalize drops is forgotten in the file (it replaces a router vendor test).
        CHECK(v->forget_dropped_selectors);
    }
    // The camera's selectors are its own: unlike the dew heater switch's, they carry no applies_when.
    CHECK(keys_of(find_view(views, kZwoCameraKey)) ==
          std::vector<std::string>{"cameraIndex", "cameraId", "serialNumber", "cameraName", "usbBandwidth"});
    CHECK_FALSE(find_field(find_view(views, kZwoCameraKey)->fields, "cameraIndex")->applies_when.has_value());
    CHECK(find_field(find_view(views, kZwoCameraKey)->fields, "cameraIndex")->role == Role::EnumerationIndex);
    CHECK(find_field(find_view(views, kZwoCameraKey)->fields, "cameraId")->role == Role::DeviceId);

    CHECK(keys_of(find_view(views, kZwoWheelKey)) ==
          std::vector<std::string>{"filterwheelIndex", "filterwheelId", "filterNames"});
    CHECK(keys_of(find_view(views, kZwoFocuserKey)) ==
          std::vector<std::string>{"focuserIndex", "focuserId", "maxStep"});
    CHECK(keys_of(find_view(views, kZwoRotatorKey)) == std::vector<std::string>{"rotatorIndex", "rotatorId"});
    CHECK(keys_of(find_view(views, kZwoSwitchKey)) ==
          std::vector<std::string>{"switchType", "cameraIndex", "cameraId", "serialNumber", "gpioChip", "devicePath",
                                   "pwmFrequencyHz", "ports", "powerOnState"});
    CHECK(find_field(find_view(views, kZwoWheelKey)->fields, "filterNames")->kind == FieldRef::Kind::StringList);
    CHECK(find_field(find_view(views, kZwoSwitchKey)->fields, "ports")->kind == FieldRef::Kind::RecordList);
    CHECK(same_scalar(find_field(find_view(views, kZwoSwitchKey)->fields, "switchType")->default_value,
                      std::string{"dewheater"}));
    CHECK(same_scalar(find_field(find_view(views, kZwoTelescopeKey)->fields, "tcpPort")->default_value,
                      std::int64_t{4030}));
}

// open-astro#1152. Falsified by: zwo_fields.h kZwoFocuserMaxStep dropping .min = 1 (maxStep 0 is accepted)
// or filling a default when the key is absent (the persisted config gains maxStep).
TEST_CASE("Builtin catalog - the ZWO focuser maxStep is optional and range-checked", "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig absent;
    absent.set("focuserIndex", std::int64_t{0});
    const auto unset = catalog.normalize(kZwoFocuserKey, absent, Source::Persisted);
    CHECK(unset.warnings.empty());
    CHECK_FALSE(unset.config.has("maxStep"));  // absent stays absent: no default is written
    CHECK_FALSE(catalog.normalize(kZwoFocuserKey, absent, Source::Api).rejection.has_value());

    for (const std::int64_t bad : {std::int64_t{0}, std::int64_t{-5}, std::int64_t{2000001}}) {
        INFO(bad);
        DeviceConfig config = absent;
        config.set("maxStep", bad);
        const auto api = catalog.normalize(kZwoFocuserKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == "maxStep is out of range (min 1) (max 2000000)");
        const auto persisted = catalog.normalize(kZwoFocuserKey, config, Source::Persisted);
        CHECK_FALSE(persisted.config.has("maxStep"));  // dropped to unset
    }
    for (const std::int64_t good : {std::int64_t{1}, std::int64_t{60000}, std::int64_t{2000000}}) {
        INFO(good);
        DeviceConfig config = absent;
        config.set("maxStep", good);
        const auto api = catalog.normalize(kZwoFocuserKey, config, Source::Api);
        CHECK_FALSE(api.rejection.has_value());
        CHECK(api.config.has("maxStep"));
    }
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the ZWO devices available only when built",
          "[catalog][zwo][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key :
         {kZwoTelescopeKey, kZwoCameraKey, kZwoWheelKey, kZwoFocuserKey, kZwoRotatorKey, kZwoSwitchKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_ZWO
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when ZWO is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_ZWO") != std::string::npos);
        }
#endif
    }
#ifdef ALPACACORE_ENABLE_ZWO
    // SDK-bound types: an index or an id binds. An unbound factory result is
    // also allowed so persisted entries with a dropped selector stay listed.
    const std::tuple<DeviceKey, DeviceType, const char*, const char*> bound[] = {
        {kZwoWheelKey, DeviceType::FilterWheel, "filterwheelIndex", "filterwheelId"},
        {kZwoFocuserKey, DeviceType::Focuser, "focuserIndex", "focuserId"},
        {kZwoRotatorKey, DeviceType::Rotator, "rotatorIndex", "rotatorId"}};
    for (const auto& [key, type, index_key, id_key] : bound) {
        INFO(index_key);
        auto unbound = catalog.create(key, DeviceConfig{}, 1);
        REQUIRE(unbound != nullptr);
        CHECK(unbound->get_device_type() == type);
        CHECK(unbound->get_device_number() == 1);
        CHECK_FALSE(unbound->get_connected());
        DeviceConfig by_index;
        by_index.set(index_key, std::int64_t{0});
        auto a = catalog.create(key, by_index, 2);
        REQUIRE(a != nullptr);
        CHECK(a->get_device_type() == type);
        CHECK(a->get_device_number() == 2);
        CHECK_FALSE(a->get_connected());
        DeviceConfig by_id;
        by_id.set(id_key, std::int64_t{3});
        REQUIRE(catalog.create(key, by_id, 3) != nullptr);
    }

    DeviceConfig scope;
    scope.set("connectionType", std::string{"serial"});
    scope.set("portPath", std::string{"/dev/ttyUSB-no-such-zwo"});
    auto telescope = catalog.create(kZwoTelescopeKey, scope, 4);
    REQUIRE(telescope != nullptr);
    CHECK(telescope->get_device_type() == DeviceType::Telescope);
    CHECK_FALSE(telescope->get_connected());
    // #2818: the raw-motion override is off unless the config turns it on.
    CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*telescope).allow_raw_motion_commands());
    scope.set("allowRawMotionCommands", true);
    auto allowed_telescope = catalog.create(kZwoTelescopeKey, scope, 12);
    REQUIRE(allowed_telescope != nullptr);
    CHECK(dynamic_cast<TelescopeDriver&>(*allowed_telescope).allow_raw_motion_commands());
    // Auto mode scans at connect, never at registration.
    REQUIRE(catalog.create(kZwoTelescopeKey, DeviceConfig{}, 5) != nullptr);

    DeviceConfig dew;
    dew.set("cameraIndex", std::int64_t{1});
    auto dew_switch = catalog.create(kZwoSwitchKey, dew, 6);
    REQUIRE(dew_switch != nullptr);
    CHECK(dew_switch->get_device_type() == DeviceType::Switch);
    auto unbound_dew = catalog.create(kZwoSwitchKey, DeviceConfig{}, 7);
    REQUIRE(unbound_dew != nullptr);
    CHECK(unbound_dew->get_device_type() == DeviceType::Switch);
    CHECK_FALSE(unbound_dew->get_connected());

    DeviceConfig names;
    names.set("filterwheelIndex", std::int64_t{0});
    names.set("filterNames", std::vector<std::string>{"L", "R", "G", "B", "Ha"});
    REQUIRE(catalog.create(kZwoWheelKey, names, 8) != nullptr);

    DeviceConfig bad_type;
    bad_type.set("switchType", std::string{"not-a-backend"});
    require_alpaca_error([&] { (void)catalog.create(kZwoSwitchKey, bad_type, 9); }, AlpacaError::InvalidValue);
#endif
}

TEST_CASE("Builtin catalog - ZWO normalize keeps the arms' refusals and texts", "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    const auto refusal_of = [&](const DeviceKey& key, const DeviceConfig& config) {
        const auto result = catalog.normalize(key, config, Source::Api);
        return result.rejection.value_or("");
    };

    CHECK(refusal_of(kZwoWheelKey, DeviceConfig{}) == "ZWO filter wheel requires filterwheelIndex or filterwheelId");
    CHECK(refusal_of(kZwoFocuserKey, DeviceConfig{}) == "ZWO EAF focuser requires focuserIndex or focuserId");
    CHECK(refusal_of(kZwoRotatorKey, DeviceConfig{}) == "ZWO rotator requires rotatorIndex or rotatorId");
    // A dew heater with no camera selector is Auto, so nothing is refused; a non-hex serial is.
    CHECK(refusal_of(kZwoSwitchKey, DeviceConfig{}).empty());
    DeviceConfig forged_serial;
    forged_serial.set("serialNumber", std::string{"not-hex"});
    CHECK(refusal_of(kZwoSwitchKey, forged_serial) == "Invalid value for serialNumber");
    CHECK(refusal_of(kZwoCameraKey, DeviceConfig{}) == "ZWO camera requires cameraIndex or cameraId");

    DeviceConfig index;
    index.set("filterwheelIndex", std::int64_t{0});
    CHECK(refusal_of(kZwoWheelKey, index).empty());
    DeviceConfig id;
    id.set("focuserId", std::int64_t{0});
    CHECK(refusal_of(kZwoFocuserKey, id).empty());

    // filterNames of the wrong type is rejected by the declared StringList field.
    DeviceConfig wrong_names = index;
    wrong_names.set("filterNames", std::string{"L,R,G,B"});
    CHECK(catalog.normalize(kZwoWheelKey, wrong_names, Source::Api).rejection.has_value());

    DeviceConfig bad_type;
    bad_type.set("switchType", std::string{"nope"});
    CHECK(refusal_of(kZwoSwitchKey, bad_type) ==
          "ZWO switchType must be 'dewheater', 'asiair', 'asiair-plus-picm4', or 'asiair-plus-rk3568'");
    // The match is case-insensitive, as the arm's was.
    DeviceConfig upper;
    upper.set("switchType", std::string{"ASIAIR"});
    CHECK(refusal_of(kZwoSwitchKey, upper).empty());

    DeviceConfig rk;
    rk.set("switchType", std::string{"asiair-plus-rk3568"});
    rk.set("devicePath", std::string{"/dev/null"});
    CHECK(refusal_of(kZwoSwitchKey, rk).rfind("Hardware config refused: 'devicePath'", 0) == 0);

    DeviceConfig chip;
    chip.set("switchType", std::string{"asiair"});
    chip.set("gpioChip", std::string{"/dev/gpiochip3"});
    CHECK(refusal_of(kZwoSwitchKey, chip).rfind("Hardware config refused: 'gpioChip'", 0) == 0);
    chip.set("switchType", std::string{"asiair-plus-picm4"});
    CHECK(refusal_of(kZwoSwitchKey, chip).rfind("Hardware config refused: 'gpioChip'", 0) == 0);

    DeviceConfig ports;
    ports.set("switchType", std::string{"asiair"});
    ports.set("ports", std::vector<DeviceConfig>{DeviceConfig{}});
    CHECK(refusal_of(kZwoSwitchKey, ports) == "ASIAIR port entry requires integer 'gpio'");
    ports.set("ports", std::vector<DeviceConfig>{zwo_port(5)});
    CHECK(refusal_of(kZwoSwitchKey, ports).rfind("Hardware config refused: 'ports[].gpio'", 0) == 0);
    ports.set("ports", std::vector<DeviceConfig>{zwo_port(12), zwo_port(12)});
    CHECK(refusal_of(kZwoSwitchKey, ports).find("at most once") != std::string::npos);
    ports.set("ports", std::vector<DeviceConfig>{zwo_port(12), zwo_port(13), zwo_port(26), zwo_port(18)});
    CHECK(refusal_of(kZwoSwitchKey, ports).empty());
    // The RK3568 layout ignores gpio.
    DeviceConfig rk_ports;
    rk_ports.set("switchType", std::string{"asiair-plus-rk3568"});
    rk_ports.set("ports", std::vector<DeviceConfig>{DeviceConfig{}});
    CHECK(refusal_of(kZwoSwitchKey, rk_ports).empty());
}

TEST_CASE("Builtin catalog - ZWO telescope connection type and endpoint rules", "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // An empty or absent connectionType is "auto" for every mount, this one included (#508 item 3): accepted from
    // the API and read as auto when saved, with no "not one this driver knows" warning.
    const auto type_of = [](const NormalizeResult& r) {
        const ConfigValue* v = r.config.find_value("connectionType");
        return v ? std::get<std::string>(*v) : std::string{"<unset>"};
    };
    DeviceConfig empty_type;
    empty_type.set("connectionType", std::string{});
    for (const DeviceConfig& config : {DeviceConfig{}, empty_type}) {
        for (const Source source : {Source::Api, Source::Persisted}) {
            const auto result = catalog.normalize(kZwoTelescopeKey, config, source);
            CHECK_FALSE(result.rejection.has_value());
            CHECK(result.warnings.empty());
            CHECK(type_of(result) == "auto");
        }
    }

    DeviceConfig autod;
    autod.set("connectionType", std::string{"auto"});
    CHECK_FALSE(catalog.normalize(kZwoTelescopeKey, autod, Source::Api).rejection.has_value());

    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    const auto no_port = catalog.normalize(kZwoTelescopeKey, serial, Source::Api);
    REQUIRE(no_port.rejection.has_value());
    CHECK(*no_port.rejection == "Serial port path is required");
    CHECK_FALSE(catalog.normalize(kZwoTelescopeKey, serial, Source::Persisted).rejection.has_value());

    DeviceConfig network;
    network.set("connectionType", std::string{"network"});
    const auto no_host = catalog.normalize(kZwoTelescopeKey, network, Source::Api);
    REQUIRE(no_host.rejection.has_value());
    CHECK(*no_host.rejection == "Host IP address is required");

    DeviceConfig bogus;
    bogus.set("connectionType", std::string{"usb"});
    const auto bogus_api = catalog.normalize(kZwoTelescopeKey, bogus, Source::Api);
    REQUIRE(bogus_api.rejection.has_value());
    CHECK(*bogus_api.rejection == "Invalid connection type. Use 'serial', 'network', or 'auto'");
    // A non-empty unknown saved value is unchanged: warned about and read as serial.
    const auto bogus_saved = catalog.normalize(kZwoTelescopeKey, bogus, Source::Persisted);
    CHECK_FALSE(bogus_saved.rejection.has_value());
    REQUIRE_FALSE(bogus_saved.warnings.empty());
    CHECK(bogus_saved.warnings.front().find("has connectionType \"usb\"") != std::string::npos);
    CHECK(type_of(bogus_saved) == "serial");
}

TEST_CASE("Builtin catalog - ZWO sanitize keeps the declared fields per device type", "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig wheel;
    wheel.set("filterwheelIndex", std::int64_t{1});
    wheel.set("filterwheelId", std::int64_t{5});
    wheel.set("filterNames", std::vector<std::string>{"L", "R"});
    wheel.set("focuserIndex", std::int64_t{2});  // a focuser key, not a wheel one
    const DeviceConfig kept_wheel = catalog.sanitize(kZwoWheelKey, wheel);
    CHECK(kept_wheel.has("filterwheelIndex"));
    CHECK(kept_wheel.has("filterwheelId"));
    CHECK(kept_wheel.has("filterNames"));
    CHECK_FALSE(kept_wheel.has("focuserIndex"));

    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{1});
    camera.set("cameraId", std::int64_t{7});
    camera.set("serialNumber", std::string{"0c190e111d020900"});
    camera.set("cameraName", std::string{"ZWO ASI533MC Pro"});
    camera.set("uniqueId", std::string{"ZWO_UID_00112233445566ff"});
    camera.set("switchType", std::string{"asiair"});  // a switch key, not a camera one
    const DeviceConfig kept_camera = catalog.sanitize(kZwoCameraKey, camera);
    for (const char* key : {"cameraIndex", "cameraId", "serialNumber", "cameraName"}) {
        INFO(key);
        CHECK(kept_camera.has(key));
    }
    CHECK_FALSE(kept_camera.has("switchType"));
    // uniqueId is the router's key for every device (decision 0018), not a ZWO camera field.
    CHECK_FALSE(kept_camera.has("uniqueId"));

    DeviceConfig scope;
    scope.set("connectionType", std::string{"network"});
    scope.set("host", std::string{"192.168.4.1"});
    scope.set("tcpPort", std::int64_t{4030});
    scope.set("rotatorId", std::int64_t{1});
    const DeviceConfig kept_scope = catalog.sanitize(kZwoTelescopeKey, scope);
    CHECK(kept_scope.has("host"));
    CHECK(kept_scope.has("tcpPort"));
    CHECK_FALSE(kept_scope.has("rotatorId"));

    DeviceConfig port;
    port.set("gpio", std::int64_t{12});
    port.set("name", std::string{"Mount"});
    port.set("pwm", true);
    port.set("secretish", std::string{"x"});
    DeviceConfig sw;
    sw.set("switchType", std::string{"asiair"});
    sw.set("gpioChip", std::string{"/dev/gpiochip0"});
    sw.set("ports", std::vector<DeviceConfig>{port});
    sw.set("focuserId", std::int64_t{1});
    const DeviceConfig kept_sw = catalog.sanitize(kZwoSwitchKey, sw);
    CHECK(kept_sw.has("switchType"));
    CHECK(kept_sw.has("gpioChip"));
    CHECK_FALSE(kept_sw.has("focuserId"));
    const ConfigValue* ports_value = kept_sw.find_value("ports");
    REQUIRE(ports_value != nullptr);
    const auto* kept_ports = std::get_if<std::vector<DeviceConfig>>(ports_value);
    REQUIRE(kept_ports != nullptr);
    REQUIRE(kept_ports->size() == 1);
    CHECK((*kept_ports)[0].has("gpio"));
    CHECK((*kept_ports)[0].has("pwm"));
    CHECK_FALSE((*kept_ports)[0].has("secretish"));
}

#ifdef ALPACACORE_ENABLE_ZWO
TEST_CASE("Builtin catalog - ZWO mount lists its USB serial identity", "[catalog][zwo][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto& identities = catalog.usb_serial_identities();
    const auto identity = std::find_if(identities.begin(), identities.end(),
                                       [](const UsbSerialIdentity& row) { return row.key == kZwoTelescopeKey; });
    REQUIRE(identity != identities.end());
    CHECK(identity->tokens == std::vector<std::string>{"ZWO", "03c3"});
}
#endif

TEST_CASE("Builtin catalog - ZWO camera identity strings and selector rule", "[catalog][zwo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig by_index;
    by_index.set("cameraIndex", std::int64_t{1});
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, by_index, Source::Api).rejection.has_value());
    // A serial or a model name alone also names a camera, as the arm allowed.
    DeviceConfig by_serial;
    by_serial.set("serialNumber", std::string{"0c190e111d020900"});
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, by_serial, Source::Api).rejection.has_value());
    DeviceConfig by_name;
    by_name.set("cameraName", std::string{"ZWO ASI533MC Pro"});
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, by_name, Source::Api).rejection.has_value());
    // The sentinel -1 is "not set", so it is not a selector.
    DeviceConfig sentinel;
    sentinel.set("cameraIndex", std::int64_t{-1});
    sentinel.set("cameraId", std::int64_t{-1});
    CHECK(catalog.normalize(kZwoCameraKey, sentinel, Source::Api).rejection.value_or("") ==
          "ZWO camera requires cameraIndex or cameraId");
    // A saved entry without a selector registers anyway, so it stays listed and editable.
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, DeviceConfig{}, Source::Persisted).rejection.has_value());

    struct Bad {
        const char* field;
        const char* value;
    };
    const Bad bad[] = {{"serialNumber", "not-hex!"},
                       {"serialNumber", "0c19\nforged"},
                       {"cameraName", "ZWO\nASI"},
                       {"cameraName", "ZWO\x7f"}};
    for (const Bad& b : bad) {
        INFO(b.field << "=" << b.value);
        DeviceConfig config = by_index;
        config.set(b.field, std::string{b.value});
        const auto api = catalog.normalize(kZwoCameraKey, config, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection == std::string("Invalid value for ") + b.field);

        // A saved entry loses the bad key (to be relearned) and still registers.
        const auto saved = catalog.normalize(kZwoCameraKey, config, Source::Persisted);
        CHECK_FALSE(saved.rejection.has_value());
        CHECK_FALSE(saved.config.has(b.field));
        CHECK(saved.config.has("cameraIndex"));
        REQUIRE(saved.warnings.size() == 1);
        CHECK(saved.warnings.front().find(b.field) == 0);
    }

    // 64 hex digits are the limit; 65 are refused.
    DeviceConfig long_serial = by_index;
    long_serial.set("serialNumber", std::string(64, 'a'));
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, long_serial, Source::Api).rejection.has_value());
    long_serial.set("serialNumber", std::string(65, 'a'));
    CHECK(catalog.normalize(kZwoCameraKey, long_serial, Source::Api).rejection.has_value());

    // The selector range is -1 to INT_MAX and keeps the arm's text, cameraId read before cameraIndex.
    struct Range {
        const char* field;
        std::int64_t value;
    };
    for (const Range& r : {Range{"cameraIndex", std::int64_t{1} << 32}, Range{"cameraId", -2},
                           Range{"cameraIndex", std::int64_t{std::numeric_limits<int>::max()} + 1}}) {
        INFO(r.field << "=" << r.value);
        DeviceConfig out_of_range;
        out_of_range.set(r.field, r.value);
        const auto api = catalog.normalize(kZwoCameraKey, out_of_range, Source::Api);
        REQUIRE(api.rejection.has_value());
        CHECK(*api.rejection ==
              std::string("Invalid value for ") + r.field + ": expected an integer from -1 to 2147483647");
        // A saved entry loses the selector and still registers.
        const auto saved = catalog.normalize(kZwoCameraKey, out_of_range, Source::Persisted);
        CHECK_FALSE(saved.rejection.has_value());
        CHECK_FALSE(saved.config.has(r.field));
        REQUIRE(saved.warnings.size() == 1);
        CHECK(saved.warnings.front().find(r.field) == 0);
    }
    DeviceConfig both_bad;
    both_bad.set("cameraIndex", std::int64_t{-2});
    both_bad.set("cameraId", std::int64_t{-2});
    CHECK(catalog.normalize(kZwoCameraKey, both_bad, Source::Api).rejection.value_or("").find("cameraId") !=
          std::string::npos);
    // INT_MAX itself is a valid selector.
    DeviceConfig max_index;
    max_index.set("cameraIndex", std::int64_t{std::numeric_limits<int>::max()});
    CHECK_FALSE(catalog.normalize(kZwoCameraKey, max_index, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - connectionType is folded to lower case (#508 item 2)", "[catalog][synscan][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    const auto folded = [&](const char* given, Source source, const char* extra_key = nullptr,
                            const char* extra_value = nullptr) {
        DeviceConfig in;
        in.set("connectionType", std::string{given});
        if (extra_key) in.set(extra_key, std::string{extra_value});
        return catalog.normalize(kSynScanKey, in, source);
    };
    const auto stored = [](const NormalizeResult& r) {
        const ConfigValue* v = r.config.find_value("connectionType");
        REQUIRE(v != nullptr);
        return std::get<std::string>(*v);
    };

    for (const Source source : {Source::Api, Source::Persisted}) {
        const auto network = folded("Network", source, "host", "192.0.2.60");
        CHECK_FALSE(network.rejection.has_value());
        CHECK(network.warnings.empty());
        CHECK(stored(network) == "network");

        const auto serial = folded("SERIAL", source, "portPath", "/dev/ttyUSB9");
        CHECK_FALSE(serial.rejection.has_value());
        CHECK(serial.warnings.empty());
        CHECK(stored(serial) == "serial");

        const auto autod = folded("Auto", source);
        CHECK_FALSE(autod.rejection.has_value());
        CHECK(autod.warnings.empty());
        CHECK(stored(autod) == "auto");
    }

    // The folded form still gets its endpoint rule, and an unknown value is still unknown.
    const auto no_host = folded("Network", Source::Api);
    REQUIRE(no_host.rejection.has_value());
    CHECK(*no_host.rejection == "Host IP address is required");
    CHECK(folded("Carrier-Pigeon", Source::Api).rejection.has_value());
}

// ---------------------------------------------------------------------------
// iOptron telescope, iMate PowerBox switch, iEAF focuser, iEFW filter wheel and
// iCAM camera. Every auto-detect factory constructs without a scan (#659), so no
// port is opened here.
// ---------------------------------------------------------------------------

namespace {
const DeviceKey kIoptronTelescopeKey{"ioptron", DeviceType::Telescope};
const DeviceKey kIoptronSwitchKey{"ioptron", DeviceType::Switch};
const DeviceKey kIoptronFocuserKey{"ioptron", DeviceType::Focuser};
const DeviceKey kIoptronFilterWheelKey{"ioptron", DeviceType::FilterWheel};
const DeviceKey kIoptronCameraKey{"ioptron", DeviceType::Camera};

#ifdef ALPACACORE_ENABLE_IOPTRON
class ScopedIoptronCatalogScan {
public:
    explicit ScopedIoptronCatalogScan(alpacacore::vendor::ioptron::iOptronScanHooks hooks = {}) {
        namespace ioptron = alpacacore::vendor::ioptron;
        if (!hooks.enumerate_ports) {
            hooks.enumerate_ports = [] { return std::vector<ioptron::iOptronPortInfo>{}; };
        }
        if (!hooks.enumerate_hosts) {
            hooks.enumerate_hosts = [] { return std::vector<ioptron::iOptronNetworkHostInfo>{}; };
        }
        ioptron::set_ioptron_scan_hooks_for_testing(std::move(hooks));
    }

    ~ScopedIoptronCatalogScan() { alpacacore::vendor::ioptron::set_ioptron_scan_hooks_for_testing({}); }
    ScopedIoptronCatalogScan(const ScopedIoptronCatalogScan&) = delete;
    ScopedIoptronCatalogScan& operator=(const ScopedIoptronCatalogScan&) = delete;
};
#endif
}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the iOptron devices in every build",
          "[catalog][ioptron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();

    const auto keys_of = [](const DescriptorView* v) {
        std::vector<std::string> keys;
        for (const FieldRef& f : v->fields) keys.emplace_back(f.key);
        return keys;
    };
    for (const DeviceKey& key : {kIoptronTelescopeKey, kIoptronSwitchKey, kIoptronFocuserKey, kIoptronFilterWheelKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        CHECK(v->build_option == "ALPACACORE_ENABLE_IOPTRON");
        CHECK_FALSE(v->available);  // schemas only: no factory has been registered yet
    }
    // The iCAM is a rebadged Player One: it follows that option, not the iOptron one.
    const DescriptorView* camera = find_view(views, kIoptronCameraKey);
    REQUIRE(camera != nullptr);
    CHECK(camera->build_option == "ALPACACORE_ENABLE_PLAYERONE");
    CHECK_FALSE(camera->available);
    CHECK(keys_of(camera) == std::vector<std::string>{"cameraIndex", "serialNumber", "cameraName"});
    CHECK(find_field(camera->fields, "cameraIndex")->min == 0);

    CHECK(keys_of(find_view(views, kIoptronTelescopeKey)) ==
          std::vector<std::string>{"connectionType", "mountIndex", "portPath", "baudRate", "host", "tcpPort",
                                   "responseTimeoutMs", "siteLatitude", "siteLongitude", "siteElevation",
                                   "syncTimeOnConnect", "apertureDiameter", "focalLength", "allowRawMotionCommands",
                                   "acceptLowAltitudeLimit", "moveAxisTimeLimitSeconds", "maxSyncOffsetDegrees"});
    CHECK(keys_of(find_view(views, kIoptronSwitchKey)) ==
          std::vector<std::string>{"gpioChip", "pwmFrequencyHz", "ports", "powerOnState"});
    CHECK(keys_of(find_view(views, kIoptronFocuserKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "focuserIndex", "model"});
    CHECK(keys_of(find_view(views, kIoptronFilterWheelKey)) ==
          std::vector<std::string>{"connectionType", "portPath", "filterwheelIndex", "model", "filterNames"});

    const DescriptorView* telescope = find_view(views, kIoptronTelescopeKey);
    CHECK(same_scalar(find_field(telescope->fields, "baudRate")->default_value, std::int64_t{115200}));
    CHECK(same_scalar(find_field(telescope->fields, "tcpPort")->default_value, std::int64_t{4030}));
    CHECK(same_scalar(find_field(telescope->fields, "responseTimeoutMs")->default_value, std::int64_t{5000}));
    CHECK(same_scalar(find_field(find_view(views, kIoptronFocuserKey)->fields, "model")->default_value,
                      std::string{"ieaf"}));
    CHECK(same_scalar(find_field(find_view(views, kIoptronFilterWheelKey)->fields, "model")->default_value,
                      std::string{"iefw15"}));
    CHECK(same_scalar(find_field(find_view(views, kIoptronSwitchKey)->fields, "gpioChip")->default_value,
                      std::string{"/dev/gpiochip1"}));
    const FieldRef* ports = find_field(find_view(views, kIoptronSwitchKey)->fields, "ports");
    REQUIRE(ports != nullptr);
    CHECK(ports->kind == FieldRef::Kind::RecordList);
    const FieldRef* names = find_field(find_view(views, kIoptronFilterWheelKey)->fields, "filterNames");
    REQUIRE(names != nullptr);
    CHECK(names->kind == FieldRef::Kind::StringList);
}

TEST_CASE("Builtin catalog - register_builtin_factories makes the iOptron devices available only when built",
          "[catalog][ioptron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kIoptronTelescopeKey, kIoptronSwitchKey, kIoptronFocuserKey, kIoptronFilterWheelKey}) {
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_IOPTRON
        CHECK(v->available);
#else
        CHECK_FALSE(v->available);
        try {
            (void)catalog.create(key, DeviceConfig{}, 0);
            FAIL("create() must throw when iOptron is not built");
        } catch (const std::runtime_error& e) {
            CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_IOPTRON") != std::string::npos);
        }
#endif
    }
    const DescriptorView* camera = find_view(views, kIoptronCameraKey);
    REQUIRE(camera != nullptr);
#ifdef ALPACACORE_ENABLE_PLAYERONE
    CHECK(camera->available);
#else
    CHECK_FALSE(camera->available);
    try {
        (void)catalog.create(kIoptronCameraKey, DeviceConfig{}, 0);
        FAIL("create() must throw when Player One is not built");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("ALPACACORE_ENABLE_PLAYERONE") != std::string::npos);
    }
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
    const auto& identities = catalog.usb_serial_identities();
    for (const auto& key : {kIoptronTelescopeKey, kIoptronFocuserKey, kIoptronFilterWheelKey}) {
        CAPTURE(static_cast<int>(key.type));
        const auto identity = std::find_if(identities.begin(), identities.end(),
                                           [&](const UsbSerialIdentity& row) { return row.key == key; });
        REQUIRE(identity != identities.end());
        const auto& tokens = identity->tokens;
        CHECK(std::find(tokens.begin(), tokens.end(), "Prolific") != tokens.end());
        const bool matches_ftdi = std::find(tokens.begin(), tokens.end(), "FTDI") != tokens.end();
        CHECK(matches_ftdi == (key.type == DeviceType::Telescope));
    }
    // Nothing here opens a port: the auto paths resolve at connect (#659).
    for (const char* type : {"auto", "serial", "network"}) {
        DeviceConfig config;
        config.set("connectionType", std::string{type});  // serial: no port yet; network: no host, sweeps at connect
        auto telescope = catalog.create(kIoptronTelescopeKey, config, 3);
        REQUIRE(telescope != nullptr);
        CHECK(telescope->get_device_type() == DeviceType::Telescope);
        CHECK(telescope->get_device_number() == 3);
        CHECK_FALSE(telescope->get_connected());
        // #2818: the raw-motion override is off unless the config turns it on, on every connection type.
        CHECK_FALSE(dynamic_cast<TelescopeDriver&>(*telescope).allow_raw_motion_commands());
        config.set("allowRawMotionCommands", true);
        auto allowed = catalog.create(kIoptronTelescopeKey, config, 3);
        REQUIRE(allowed != nullptr);
        CHECK(dynamic_cast<TelescopeDriver&>(*allowed).allow_raw_motion_commands());
        // #2766: the "Accept a low altitude limit" override is off unless the config turns it on.
        CHECK_FALSE(alpacacore::vendor::ioptron::accept_low_altitude_limit(dynamic_cast<TelescopeDriver&>(*telescope)));
        config.set("acceptLowAltitudeLimit", true);
        auto accepting = catalog.create(kIoptronTelescopeKey, config, 3);
        REQUIRE(accepting != nullptr);
        CHECK(alpacacore::vendor::ioptron::accept_low_altitude_limit(dynamic_cast<TelescopeDriver&>(*accepting)));
    }
    DeviceConfig serial_focuser;
    serial_focuser.set("connectionType", std::string{"serial"});
    serial_focuser.set("portPath", std::string{"/dev/ttyUSB-no-such-ioptron"});
    serial_focuser.set("model", std::string{"iafs2"});
    auto focuser = catalog.create(kIoptronFocuserKey, serial_focuser, 4);
    REQUIRE(focuser != nullptr);
    CHECK(focuser->get_device_type() == DeviceType::Focuser);
    // Serial with no port falls back to auto-detect, as the router arm did.
    DeviceConfig focuser_no_port;
    focuser_no_port.set("connectionType", std::string{"serial"});
    REQUIRE(catalog.create(kIoptronFocuserKey, focuser_no_port, 5) != nullptr);

    auto wheel = catalog.create(kIoptronFilterWheelKey, DeviceConfig{}, 6);
    REQUIRE(wheel != nullptr);
    CHECK(wheel->get_device_type() == DeviceType::FilterWheel);
    DeviceConfig named_wheel;
    named_wheel.set("filterNames", std::vector<std::string>{"L", "R", "G"});
    auto named = catalog.create(kIoptronFilterWheelKey, named_wheel, 7);
    REQUIRE(named != nullptr);
    CHECK(named->get_device_number() == 7);
    CHECK(dynamic_cast<FilterWheelDriver&>(*named).get_names() == std::vector<std::string>{"L", "R", "G"});
    // The factory refuses what normalize refuses: a serial wheel with no port.
    DeviceConfig wheel_no_port;
    wheel_no_port.set("connectionType", std::string{"serial"});
    require_alpaca_error([&] { (void)catalog.create(kIoptronFilterWheelKey, wheel_no_port, 8); },
                         AlpacaError::InvalidValue);

    // The switch is registered whether or not libgpiod was found.
    DeviceConfig sw;
    sw.set("gpioChip", std::string{"/dev/gpiochip7"});
#ifdef ALPACACORE_IOPTRON_POWERBOX
    try {
        (void)catalog.create(kIoptronSwitchKey, sw, 9);
        FAIL("a gpioChip off the board's list must be refused");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()).find("gpioChip") != std::string::npos);
    }
    DeviceConfig pass_through;
    pass_through.set("name", std::string{"Always on"});
    pass_through.set("pwm", true);
    DeviceConfig mount;
    mount.set("name", std::string{"Mount"});
    mount.set("pwm", true);
    DeviceConfig camera_port;
    camera_port.set("name", std::string{"Camera"});
    camera_port.set("pwm", false);

    DeviceConfig ports_cfg;
    ports_cfg.set("ports", std::vector<DeviceConfig>{pass_through, mount, camera_port});
    auto hub = catalog.create(kIoptronSwitchKey, ports_cfg, 10);
    auto* switches = dynamic_cast<SwitchDriver*>(hub.get());
    REQUIRE(switches != nullptr);
    CHECK_FALSE(switches->get_connected());
    CHECK(switches->get_max_switch() == 3);
    CHECK(switches->get_switch_name(0) == "Always on");
    CHECK(switches->get_switch_name(1) == "Mount");
    CHECK(switches->get_switch_name(2) == "Camera");
    CHECK(switches->get_max_switch_value(0) == 1.0);
    CHECK(switches->get_max_switch_value(1) == 100.0);
    CHECK(switches->get_max_switch_value(2) == 1.0);
    CHECK_FALSE(switches->get_can_write(0));

    ports_cfg.set("pwmFrequencyHz", std::int64_t{0});
    require_alpaca_error([&] { (void)catalog.create(kIoptronSwitchKey, ports_cfg, 10); }, AlpacaError::InvalidValue);
#else
    try {
        (void)catalog.create(kIoptronSwitchKey, sw, 9);
        FAIL("the PowerBox is not built here");
    } catch (const AlpacaException& e) {
        CHECK(std::string(e.what()).find("iMate PowerBox switch not built") != std::string::npos);
    }
#endif
#endif
}

#ifdef ALPACACORE_IOPTRON_POWERBOX
TEST_CASE("Builtin catalog - iOptron PowerBox applies overrides only to its three ports", "[catalog][ioptron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const std::size_t override_count = GENERATE(0, 1, 4);
    CAPTURE(override_count);
    DeviceConfig config;
    if (override_count > 0) {
        std::vector<DeviceConfig> overrides(override_count);
        for (std::size_t i = 0; i < overrides.size(); ++i) {
            if (i != 1) overrides[i].set("name", "Override " + std::to_string(i));
        }
        config.set("ports", std::move(overrides));
    }

    auto device = catalog.create(kIoptronSwitchKey, config, 10);
    const auto* power_box = dynamic_cast<SwitchDriver*>(device.get());
    REQUIRE(power_box != nullptr);
    REQUIRE(power_box->get_max_switch() == 3);
    CHECK_FALSE(power_box->get_connected());
    CHECK(power_box->get_switch_name(0) == (override_count > 0 ? "Override 0" : "DC3 (always on)"));
    CHECK(power_box->get_switch_name(1) == "DC1");
    CHECK(power_box->get_switch_name(2) == (override_count > 2 ? "Override 2" : "DC2"));
}

TEST_CASE("Builtin catalog - iOptron PowerBox leave policy ignores a saved output", "[catalog][ioptron][unit]") {
    // An incorrect startup policy would try the configured chip. Exercise
    // that refusal only when the chip path cannot reach a real GPIO bank.
    std::error_code error;
    if (std::filesystem::exists("/dev/gpiochip1", error) || error) {
        WARN("This startup-policy test requires an absent GPIO chip");
        return;
    }

    alpacacore::test::TempPowerPortDir dir;
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("gpioChip", std::string{"/dev/gpiochip1"});
    config.set("powerOnState", std::string{"leave"});
    auto driver = catalog.create(kIoptronSwitchKey, config, 10);
    REQUIRE(util::PowerPortStateStore::save(driver->get_unique_id(), 1, 100.0));

    std::vector<std::string> output;
    const alpacacore::test::CaseLogSink sink(logging::LogLevel::Warn, [&](auto, std::string_view message) {
        if (message.starts_with("Could not apply the power-on state:")) output.emplace_back(message);
    });
    driver->apply_power_on_state(true);
    CHECK(output.empty());
}
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
TEST_CASE("Builtin catalog - iOptron registers iGuider and rejects an invalid capture path",
          "[catalog][ioptron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const DeviceKey key{"iguider", DeviceType::Camera};
    const auto views = catalog.describe();
    const auto* camera = find_view(views, key);
    REQUIRE(camera != nullptr);
    CHECK(camera->available);

    auto driver = catalog.create(key, DeviceConfig{}, 2);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == DeviceType::Camera);
    CHECK(driver->get_device_number() == 2);

    DeviceConfig invalid;
    invalid.set("devicePath", std::string{"/tmp/non-video-device"});
    REQUIRE(catalog.normalize(key, invalid, Source::Api).rejection.has_value());
    require_alpaca_error([&] { (void)catalog.create(key, invalid, 2); }, AlpacaError::InvalidValue);

    // The catalog accepts at most 256 characters. Construction defers all device I/O until Connect.
    DeviceConfig capture;
    std::string path = "/dev/video";
    path.resize(256, '0');
    capture.set("devicePath", path);
    const auto valid = catalog.normalize(key, capture, Source::Api);
    REQUIRE_FALSE(valid.rejection.has_value());
    CHECK(string_at(valid.config, "devicePath") == path);
    CHECK(catalog.create(key, capture, 2) != nullptr);

    path.push_back('0');
    capture.set("devicePath", path);
    REQUIRE(catalog.normalize(key, capture, Source::Api).rejection.has_value());
    require_alpaca_error([&] { (void)catalog.create(key, capture, 2); }, AlpacaError::InvalidValue);
}

TEST_CASE("Builtin catalog - iOptron iFR exposes both device halves and validates their configuration",
          "[catalog][ioptron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const auto& identities = catalog.usb_serial_identities();
    const auto device_type = GENERATE(DeviceType::Focuser, DeviceType::Rotator);
    const DeviceKey key{"ifr", device_type};
    const auto* view = find_view(views, key);
    REQUIRE(view != nullptr);
    CHECK(view->available);

    auto driver = catalog.create(key, DeviceConfig{}, 2);
    REQUIRE(driver != nullptr);
    CHECK(driver->get_device_type() == device_type);
    CHECK(driver->get_device_number() == 2);

    const auto identity = std::find_if(identities.begin(), identities.end(),
                                       [&](const UsbSerialIdentity& row) { return row.key == key; });
    REQUIRE(identity != identities.end());
    CHECK(std::find(identity->tokens.begin(), identity->tokens.end(), "PL2303") != identity->tokens.end());

    DeviceConfig no_port;
    no_port.set("connectionType", std::string{"serial"});
    require_alpaca_error([&] { (void)catalog.create(key, no_port, 2); }, AlpacaError::InvalidValue);
    DeviceConfig bad_model;
    bad_model.set("model", std::string{"ifr9"});
    require_alpaca_error([&] { (void)catalog.create(key, bad_model, 2); }, AlpacaError::InvalidValue);
}

TEST_CASE("Builtin catalog - iOptron iEAF connects through the configured serial path", "[catalog][ioptron][unit]") {
    alpacacore::test::FakeIoptronIeaf hardware;
    hardware.set_position(4521);

    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", hardware.slave_path());

    const DeviceCatalog catalog = builtin_catalog();
    auto device = catalog.create(kIoptronFocuserKey, config, 4);
    auto* focuser = dynamic_cast<FocuserDriver*>(device.get());
    REQUIRE(focuser != nullptr);
    REQUIRE(hardware.connects() == 0);
    REQUIRE_NOTHROW(focuser->set_connected(true));
    REQUIRE(focuser->get_connected());
    CHECK(hardware.connects() == 1);
    CHECK(focuser->get_position() == 4521);
}

namespace {

// These factories use the system's scan roots. Empty-bus cases only run
// when discovery has no USB serial node to probe.
bool ioptron_discovery_bus_is_empty() {
    std::error_code error;
    const std::filesystem::path by_id = "/dev/serial/by-id";
    if ((std::filesystem::exists(by_id, error) && !std::filesystem::is_empty(by_id, error)) || error) {
        return false;
    }
    for (int i = 0; i < 10; ++i) {
        if (std::filesystem::exists("/dev/ttyUSB" + std::to_string(i), error) || error) {
            return false;
        }
    }
    return true;
}

}  // namespace

TEST_CASE("Builtin catalog - iOptron iEAF defers an empty serial path to discovery", "[catalog][ioptron][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    if (!ioptron_discovery_bus_is_empty()) {
        WARN("An empty USB serial bus is required for this discovery test");
        return;
    }

    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});

    const DeviceCatalog catalog = builtin_catalog();
    auto device = catalog.create(kIoptronFocuserKey, config, 4);
    REQUIRE(device != nullptr);
    CHECK_FALSE(device->get_connected());
    CHECK(alpacacore::test::alpaca_error_message([&] { device->set_connected(true); }, AlpacaError::NotConnected) ==
          "No iOptron iEAF focuser found on any serial port.");
}

// Falsified by: ioptron_filterwheel_driver.cpp treating an empty path as a serial device.
TEST_CASE("iOptron iEFW Filter Wheel Driver - an empty serial path falls back to discovery",
          "[catalog][ioptron][filterwheel][unit]") {
    // A retry, probe or port loop that never ends runs in the driver call on this thread, where no wait in the
    // case can bound it (#3149).
    alpacacore::test::CaseWatchdog watchdog(std::chrono::seconds(60));
    if (!ioptron_discovery_bus_is_empty()) {
        WARN("An empty USB serial bus is required for this discovery test");
        return;
    }

    auto wheel = alpacacore::vendor::ioptron::create_iefw_filterwheel(0, "");
    CHECK(alpacacore::test::alpaca_error_message([&] { wheel->set_connected(true); }, AlpacaError::NotConnected) ==
          "No iOptron iEFW filter wheel found on any serial port.");
    CHECK_FALSE(wheel->get_connected());
}

TEST_CASE("Builtin catalog - iOptron keeps default optics for zero measurements", "[catalog][ioptron][unit]") {
    const ScopedIoptronCatalogScan no_discovery;
    alpacacore::test::PtyIoptronMount mount;
    DeviceConfig config;
    config.set("connectionType", std::string{"serial"});
    config.set("portPath", mount.slave_path());
    config.set("syncTimeOnConnect", false);
    // Signed zero is valid input, but an unset optical measurement retains
    // the driver's default positive zero when exposed to an Alpaca client.
    config.set("apertureDiameter", -0.0);
    config.set("focalLength", -0.0);

    const DeviceCatalog catalog = builtin_catalog();
    auto device = catalog.create(kIoptronTelescopeKey, config, 3);
    auto* telescope = dynamic_cast<TelescopeDriver*>(device.get());
    REQUIRE(telescope != nullptr);
    telescope->set_connected(true);
    REQUIRE(telescope->get_connected());
    CHECK(telescope->get_aperture_diameter() == 0.0);
    CHECK_FALSE(std::signbit(telescope->get_aperture_diameter()));
    CHECK(telescope->get_focal_length() == 0.0);
    CHECK_FALSE(std::signbit(telescope->get_focal_length()));
}

TEST_CASE("Builtin catalog - iOptron telescope connects through its configured serial or TCP endpoint",
          "[catalog][ioptron][unit]") {
    const ScopedIoptronCatalogScan no_discovery;
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("apertureDiameter", 0.2);
    config.set("focalLength", 1.2);
    config.set("siteElevation", 256.0);
    config.set("syncTimeOnConnect", false);
    auto connect_and_check = [&] {
        auto device = catalog.create(kIoptronTelescopeKey, config, 3);
        auto* telescope = dynamic_cast<TelescopeDriver*>(device.get());
        REQUIRE(telescope != nullptr);
        REQUIRE_NOTHROW(telescope->set_connected(true));
        REQUIRE(telescope->get_connected());
        CHECK(telescope->get_aperture_diameter() == 0.2);
        CHECK(telescope->get_focal_length() == 1.2);
        CHECK(telescope->get_site_elevation() == 256.0);
        return device;
    };

    SECTION("TCP uses the configured loopback address, port and reply timeout") {
        alpacacore::test::FakeIoptronMount mount("0012", 0.0);
        REQUIRE(mount.ok());
        config.set("connectionType", std::string{"network"});
        config.set("host", std::string{"127.0.0.1"});
        config.set("tcpPort", static_cast<std::int64_t>(mount.port()));
        config.set("responseTimeoutMs", std::int64_t{2000});
        mount.set_command_reply_delay(":MountInfo#", std::chrono::milliseconds(350));
        auto device = connect_and_check();
        // Connect can succeed without a model reply. The name proves the delayed exchange completed.
        CHECK(device->get_name() == "iOptron HAE16 EQ");
        device->set_connected(false);
    }

    SECTION("serial opens the configured pseudo-terminal at the configured baud rate") {
        alpacacore::test::PtyIoptronMount mount;
        config.set("connectionType", std::string{"serial"});
        config.set("portPath", mount.slave_path());
        config.set("baudRate", std::int64_t{38400});
        auto device = connect_and_check();
        struct termios line {};
        REQUIRE(::tcgetattr(mount.keepalive_fd(), &line) == 0);
        CHECK(::cfgetispeed(&line) == B38400);
        CHECK(::cfgetospeed(&line) == B38400);
        device->set_connected(false);
    }
}

TEST_CASE("Builtin catalog - iOptron telescope discovers an omitted serial or network endpoint",
          "[catalog][ioptron][unit]") {
    namespace ioptron = alpacacore::vendor::ioptron;
    // A connect saves the found endpoint (#1452), and the next connect tries it before the scan. The default store is
    // config/device_locations.json in the working directory, shared by every test binary started there: another
    // copy's saved fake port then answered this connect, and that fake went away under it (#3149).
    alpacacore::test::TempLocationDir store;
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("mountIndex", std::int64_t{1});
    config.set("syncTimeOnConnect", false);
    auto connect_and_check = [&] {
        auto telescope = catalog.create(kIoptronTelescopeKey, config, 3);
        REQUIRE_NOTHROW(telescope->set_connected(true));
        CHECK(telescope->get_connected());
        telescope->set_connected(false);
    };

    SECTION("empty connection type selects the indexed serial discovery result") {
        alpacacore::test::PtyIoptronMount mount;
        ioptron::iOptronScanHooks hooks;
        hooks.enumerate_ports = [path = mount.slave_path()] {
            return std::vector<ioptron::iOptronPortInfo>{{"/dev/ttyUSB-nonexistent-ioptron", {}, "0012"},
                                                         {path, {}, "0012"}};
        };
        const ScopedIoptronCatalogScan scan(std::move(hooks));
        config.set("connectionType", std::string{});
        connect_and_check();
    }

    SECTION("empty host selects the indexed network discovery result") {
        alpacacore::test::FakeIoptronMount mount;
        REQUIRE(mount.ok());
        ioptron::iOptronScanHooks hooks;
        hooks.enumerate_hosts = [port = mount.port()] {
            return std::vector<ioptron::iOptronNetworkHostInfo>{{"127.0.0.1", 0, "0012"}, {"127.0.0.1", port, "0012"}};
        };
        const ScopedIoptronCatalogScan scan(std::move(hooks));
        config.set("connectionType", std::string{"network"});
        connect_and_check();
    }
}

TEST_CASE("Builtin catalog - iOptron telescope rejects an invalid configured site elevation",
          "[catalog][ioptron][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config;
    config.set("siteElevation", 10001.0);
    require_alpaca_error([&] { (void)catalog.create(kIoptronTelescopeKey, config, 3); }, AlpacaError::InvalidValue);
}
#endif

TEST_CASE("Builtin catalog - iOptron telescope normalize keeps the arm's refusals and texts",
          "[catalog][ioptron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    // An unknown connectionType: refused from the API, read as serial when saved (#380).
    DeviceConfig bad_type;
    bad_type.set("connectionType", std::string{"carrier-pigeon"});
    const auto bad = catalog.normalize(kIoptronTelescopeKey, bad_type, Source::Api);
    REQUIRE(bad.rejection.has_value());
    CHECK(*bad.rejection == "Invalid connection type. Use 'auto', 'serial', or 'network'");
    const auto saved = catalog.normalize(kIoptronTelescopeKey, bad_type, Source::Persisted);
    CHECK_FALSE(saved.rejection.has_value());
    CHECK(string_at(saved.config, "connectionType") == "serial");
    CHECK(saved.warnings ==
          std::vector<std::string>{R"(saved config has connectionType "carrier-pigeon", which is not one this driver )"
                                   R"(knows; treating it as "serial" so the connect fails on the port path instead of )"
                                   "auto-probing",
                                   "Serial port path is required"});

    // "", auto and network pass with no endpoint: an empty network host sweeps the subnet at connect.
    for (const char* type : {"", "auto", "network"}) {
        DeviceConfig config;
        config.set("connectionType", std::string{type});
        const auto result = catalog.normalize(kIoptronTelescopeKey, config, Source::Api);
        INFO(type);
        CHECK_FALSE(result.rejection.has_value());
        CHECK(result.warnings.empty());
    }

    // Serial needs a port from the API; a saved one is warned about and kept.
    DeviceConfig serial;
    serial.set("connectionType", std::string{"serial"});
    const auto serial_api = catalog.normalize(kIoptronTelescopeKey, serial, Source::Api);
    REQUIRE(serial_api.rejection.has_value());
    CHECK(*serial_api.rejection == "Serial port path is required");
    const auto serial_saved = catalog.normalize(kIoptronTelescopeKey, serial, Source::Persisted);
    CHECK_FALSE(serial_saved.rejection.has_value());
    CHECK(serial_saved.warnings == std::vector<std::string>{"Serial port path is required"});

    serial.set("portPath", std::string{"/dev/ttyUSB10"});
    for (const Source source : {Source::Api, Source::Persisted}) {
        const auto configured = catalog.normalize(kIoptronTelescopeKey, serial, source);
        CHECK_FALSE(configured.rejection.has_value());
        CHECK(configured.warnings.empty());
        CHECK(string_at(configured.config, "portPath") == "/dev/ttyUSB10");
    }

    // The site range is checked first, per field, with the router's wording.
    DeviceConfig site;
    site.set("connectionType", std::string{"carrier-pigeon"});
    site.set("siteLatitude", 200.0);
    site.set("siteLongitude", -33.0);
    const auto site_api = catalog.normalize(kIoptronTelescopeKey, site, Source::Api);
    REQUIRE(site_api.rejection.has_value());
    CHECK(*site_api.rejection == "siteLatitude 200 is out of range: must be between -90 and 90 degrees");
    const auto site_saved = catalog.normalize(kIoptronTelescopeKey, site, Source::Persisted);
    CHECK_FALSE(site_saved.rejection.has_value());
    CHECK(site_saved.config.find_value("siteLatitude") == nullptr);   // dropped to unset
    CHECK(site_saved.config.find_value("siteLongitude") != nullptr);  // the in-range one stays
    site.set("siteLatitude", -90.0);
    site.set("siteLongitude", 180.5);
    const auto longitude = catalog.normalize(kIoptronTelescopeKey, site, Source::Api);
    REQUIRE(longitude.rejection.has_value());
    CHECK(*longitude.rejection == "siteLongitude 180.5 is out of range: must be between -180 and 180 degrees");
    // An exact pole or antimeridian is a valid configured site.
    DeviceConfig endpoint;
    for (const double sign : {-1.0, 1.0}) {
        CAPTURE(sign);
        endpoint.set("siteLatitude", sign * 90.0);
        endpoint.set("siteLongitude", sign * 180.0);
        const auto result = catalog.normalize(kIoptronTelescopeKey, endpoint, Source::Api);
        REQUIRE_FALSE(result.rejection.has_value());
        const auto* latitude = result.config.find_value("siteLatitude");
        const auto* longitude = result.config.find_value("siteLongitude");
        REQUIRE(latitude != nullptr);
        REQUIRE(longitude != nullptr);
        CHECK(same_scalar(*latitude, ConfigValue{sign * 90.0}));
        CHECK(same_scalar(*longitude, ConfigValue{sign * 180.0}));
    }

    // No range on the elevation, as the arm had none.
    DeviceConfig elevation;
    elevation.set("connectionType", std::string{"auto"});
    elevation.set("siteElevation", 99999.0);
    CHECK_FALSE(catalog.normalize(kIoptronTelescopeKey, elevation, Source::Api).rejection.has_value());
}

TEST_CASE("Builtin catalog - iOptron filter wheel and PowerBox normalize refuse what the arms refused",
          "[catalog][ioptron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    CHECK_FALSE(catalog.normalize(kIoptronFilterWheelKey, DeviceConfig{}, Source::Api).rejection.has_value());
    DeviceConfig no_port;
    no_port.set("connectionType", std::string{"serial"});
    const auto no_port_api = catalog.normalize(kIoptronFilterWheelKey, no_port, Source::Api);
    REQUIRE(no_port_api.rejection.has_value());
    CHECK(*no_port_api.rejection == "portPath is required when connectionType is 'serial' (or use 'auto').");
    DeviceConfig negative;
    negative.set("filterwheelIndex", std::int64_t{-1});
    const auto negative_api = catalog.normalize(kIoptronFilterWheelKey, negative, Source::Api);
    REQUIRE(negative_api.rejection.has_value());
    CHECK(*negative_api.rejection == "filterwheelIndex must be >= 0.");
    // The index only matters off the serial path, as before.
    negative.set("connectionType", std::string{"serial"});
    negative.set("portPath", std::string{"/dev/ttyUSB1"});
    CHECK_FALSE(catalog.normalize(kIoptronFilterWheelKey, negative, Source::Api).rejection.has_value());

#ifdef ALPACACORE_IOPTRON_POWERBOX
    DeviceConfig sw;
    sw.set("gpioChip", std::string{"/dev/gpiochip0"});  // the stock BSP kernel's name for the bank
    CHECK_FALSE(catalog.normalize(kIoptronSwitchKey, sw, Source::Api).rejection.has_value());
    sw.set("gpioChip", std::string{"/dev/mem"});
    const auto bad_chip = catalog.normalize(kIoptronSwitchKey, sw, Source::Api);
    REQUIRE(bad_chip.rejection.has_value());
    CHECK(bad_chip.rejection->find("gpioChip") != std::string::npos);
    CHECK(bad_chip.rejection->find("'/dev/gpiochip1' or '/dev/gpiochip0'") != std::string::npos);
#endif
}

TEST_CASE("Builtin catalog - iOptron sanitize keeps the declared fields per device type", "[catalog][ioptron][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    DeviceConfig focuser;
    focuser.set("connectionType", std::string{"auto"});
    focuser.set("portPath", std::string{"/dev/ttyUSB7"});
    focuser.set("focuserIndex", std::int64_t{2});
    focuser.set("model", std::string{"iafs2"});
    focuser.set("baudRate", std::int64_t{9});  // the focuser has a fixed baud
    focuser.set("filterwheelIndex", std::int64_t{1});
    const DeviceConfig kept_focuser = catalog.sanitize(kIoptronFocuserKey, focuser);
    CHECK(kept_focuser.has("portPath"));  // a declared field is kept whatever connectionType is (ADR 0004)
    CHECK(kept_focuser.has("focuserIndex"));
    CHECK(string_at(kept_focuser, "model") == "iafs2");
    CHECK_FALSE(kept_focuser.has("baudRate"));
    CHECK_FALSE(kept_focuser.has("filterwheelIndex"));

    DeviceConfig port;
    port.set("name", std::string{"Camera"});
    port.set("pwm", true);
    port.set("bogusKey", std::int64_t{1});
    DeviceConfig sw;
    sw.set("gpioChip", std::string{"/dev/gpiochip1"});
    sw.set("pwmFrequencyHz", std::int64_t{100});
    sw.set("ports", std::vector<DeviceConfig>{port});
    sw.set("cameraIndex", std::int64_t{1});
    const DeviceConfig kept_switch = catalog.sanitize(kIoptronSwitchKey, sw);
    CHECK(kept_switch.has("gpioChip"));
    CHECK(kept_switch.has("pwmFrequencyHz"));
    CHECK_FALSE(kept_switch.has("cameraIndex"));
    const ConfigValue* ports_value = kept_switch.find_value("ports");
    REQUIRE(ports_value != nullptr);
    const auto* kept_ports = std::get_if<std::vector<DeviceConfig>>(ports_value);
    REQUIRE(kept_ports != nullptr);
    REQUIRE(kept_ports->size() == 1);
    CHECK((*kept_ports)[0].has("name"));
    CHECK((*kept_ports)[0].has("pwm"));
    CHECK_FALSE((*kept_ports)[0].has("bogusKey"));

    DeviceConfig wheel;
    wheel.set("connectionType", std::string{"serial"});
    wheel.set("portPath", std::string{"/dev/ttyUSB8"});
    wheel.set("filterNames", std::vector<std::string>{"L", "R"});
    wheel.set("host", std::string{"h"});
    const DeviceConfig kept_wheel = catalog.sanitize(kIoptronFilterWheelKey, wheel);
    CHECK(kept_wheel.has("filterNames"));
    CHECK(kept_wheel.has("portPath"));
    CHECK_FALSE(kept_wheel.has("host"));

    DeviceConfig camera;
    camera.set("cameraIndex", std::int64_t{2});
    camera.set("connectionType", std::string{"serial"});
    const DeviceConfig kept_camera = catalog.sanitize(kIoptronCameraKey, camera);
    CHECK(kept_camera.has("cameraIndex"));
    CHECK_FALSE(kept_camera.has("connectionType"));
}

TEST_CASE(
    "Builtin catalog - a network mount's port outside 1 to 65535 is refused from the API and kept when saved (#2292)",
    "[catalog][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);

    struct Row {
        DeviceKey key;
        const char* port_key;
        bool has_connection_type;
        bool needs_site;  // Sky-Watcher stores no site (decision 0019 rule 3)
    };
    const std::vector<Row> rows = {
        {kBisqueKey, "tcpPort", false, false},          {kCelestronKey, "tcpPort", true, false},
        {kIoptronTelescopeKey, "tcpPort", true, false}, {kSkyWatcherKey, "udpPort", true, true},
        {kSynScanKey, "tcpPort", true, false},          {kZwoTelescopeKey, "tcpPort", true, false},
        {kOnStepKey, "tcpPort", true, false},  // the rule's source (#2220)
        {kRainbowAstroKey, "tcpPort", true, false},
    };
    for (const Row& row : rows) {
        INFO(row.key.vendor);
        DeviceConfig site;
        if (row.needs_site) {
            site.set("siteLatitude", 40.0);
            site.set("siteLongitude", -74.0);
        }
        DeviceConfig network = site;
        if (row.has_connection_type) network.set("connectionType", std::string{"network"});
        network.set("host", std::string{"mount.local"});
        for (const std::int64_t port : {std::int64_t{1}, std::int64_t{65535}}) {
            DeviceConfig edge = network;
            edge.set(row.port_key, port);
            CHECK_FALSE(catalog.normalize(row.key, edge, Source::Api).rejection.has_value());
        }
        const std::string message = std::string(row.port_key) + " is out of range (min 1) (max 65535)";
        for (const std::int64_t port : {std::int64_t{0}, std::int64_t{65536}, std::int64_t{-1}}) {
            INFO(row.port_key << " " << port);
            DeviceConfig config = network;
            config.set(row.port_key, port);
            const auto api = catalog.normalize(row.key, config, Source::Api);
            REQUIRE(api.rejection.has_value());
            CHECK(*api.rejection == message);
            const auto persisted = catalog.normalize(row.key, config, Source::Persisted);
            CHECK_FALSE(persisted.rejection.has_value());
            REQUIRE(persisted.warnings.size() == 1);
            CHECK(persisted.warnings[0] == message);
            const auto* kept = persisted.config.find_value(row.port_key);  // kept: the factory hands 0, refused
            REQUIRE(kept != nullptr);
            CHECK(std::get<std::int64_t>(*kept) == port);
        }
        if (row.has_connection_type) {
            // A serial entry's port is unused, so it is not checked.
            DeviceConfig serial = site;
            serial.set("connectionType", std::string{"serial"});
            serial.set("portPath", std::string{"/dev/ttyUSB0"});
            serial.set(row.port_key, std::int64_t{0});
            CHECK_FALSE(catalog.normalize(row.key, serial, Source::Api).rejection.has_value());
        }
    }
}

// ---------------------------------------------------------------------------
// remotealpaca ObservingConditions, SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator,
// Dome and Camera (decision 0023, issue #1753): schema in every build, factory only when built. Each factory is a bind
// hook: it refuses an upstream that is this server from the listening addresses AlpacaHTTP passes.

namespace {

const DeviceKey kRemoteAlpacaKey{"remotealpaca", DeviceType::ObservingConditions};
const DeviceKey kRemoteAlpacaSafetyKey{"remotealpaca", DeviceType::SafetyMonitor};
const DeviceKey kRemoteAlpacaRotatorKey{"remotealpaca", DeviceType::Rotator};
const DeviceKey kRemoteAlpacaFilterWheelKey{"remotealpaca", DeviceType::FilterWheel};
const DeviceKey kRemoteAlpacaSwitchKey{"remotealpaca", DeviceType::Switch};
const DeviceKey kRemoteAlpacaTelescopeKey{"remotealpaca", DeviceType::Telescope};
const DeviceKey kRemoteAlpacaFocuserKey{"remotealpaca", DeviceType::Focuser};
const DeviceKey kRemoteAlpacaCameraKey{"remotealpaca", DeviceType::Camera};
const DeviceKey kRemoteAlpacaDomeKey{"remotealpaca", DeviceType::Dome};
const DeviceKey kRemoteAlpacaCoverKey{"remotealpaca", DeviceType::CoverCalibrator};

DeviceConfig remote_config(const std::string& host, std::int64_t port) {
    DeviceConfig config;
    config.set("upstreamHost", host);
    config.set("upstreamPort", port);
    return config;
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
// This server on port 6800, bound to every address.
BindContext listening_on_6800() {
    BindContext context{Source::Api, {}};
    context.listen_addresses = [] { return std::vector<ListenAddress>{{"0.0.0.0", 6800}, {"::", 6800}}; };
    return context;
}
#endif

}  // namespace

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca observing conditions in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaKey);
    REQUIRE(v != nullptr);
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    REQUIRE(std::holds_alternative<std::int64_t>(v->fields[3].default_value));
    CHECK(std::get<std::int64_t>(v->fields[3].default_value) == 2);
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca safety monitor in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaSafetyKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Safety Monitor");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the observing conditions: every proxied device takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaSafetyKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca rotator in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaRotatorKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Rotator");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaRotatorKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca filter wheel in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaFilterWheelKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Filter Wheel");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices, and no filterNames or focusOffsets: the upstream's lineup is
    // read at Connect.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaFilterWheelKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca switch in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaSwitchKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Switch");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaSwitchKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca telescope in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaTelescopeKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Telescope");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices; no optics or site field: those are the upstream's.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaTelescopeKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca focuser in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaFocuserKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Focuser");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaFocuserKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca camera in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaCameraKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Camera");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaCameraKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca dome in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaDomeKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Dome");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaDomeKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the remotealpaca cover calibrator in every build",
          "[catalog][remotealpaca][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kRemoteAlpacaCoverKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Remote Alpaca Cover Calibrator");
    CHECK(v->vendor_label == "Remote Alpaca");
    CHECK(v->build_option == "ALPACACORE_ENABLE_REMOTEALPACA");
    CHECK_FALSE(v->available);
    // The same four fields as the other proxied devices: every one takes one upstream.
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "upstreamHost");
    CHECK(v->fields[0].role == Role::Host);
    CHECK(std::string_view(v->fields[1].key) == "upstreamPort");
    CHECK(std::string_view(v->fields[2].key) == "upstreamDeviceNumber");
    CHECK(std::string_view(v->fields[3].key) == "pollPeriodSeconds");
    DeviceConfig all = remote_config("omnisim.local", 32323);
    all.set("upstreamDeviceNumber", std::int64_t{1});
    all.set("pollPeriodSeconds", std::int64_t{5});
    all.set("deviceNumber", std::int64_t{4});  // the router's own key, never the upstream's
    const DeviceConfig sanitized = catalog.sanitize(kRemoteAlpacaCoverKey, all);
    CHECK(sanitized.has("upstreamHost"));
    CHECK(sanitized.has("upstreamPort"));
    CHECK(sanitized.has("upstreamDeviceNumber"));
    CHECK(sanitized.has("pollPeriodSeconds"));
    CHECK_FALSE(sanitized.has("deviceNumber"));
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("Builtin catalog - the remotealpaca factory refuses each field out of range with InvalidValue",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message([&] { (void)catalog.bind(kRemoteAlpacaKey, config, 0, context); },
                                                      AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca observing conditions requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    CHECK(refusal(remote_config("127.0.0.1", 65536)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig number = remote_config("127.0.0.1", 32323);
    number.set("upstreamDeviceNumber", std::int64_t{-1});
    CHECK(refusal(number) == "upstreamDeviceNumber must be from 0 to 2147483647");
    number.set("upstreamDeviceNumber", std::int64_t{2147483648});
    CHECK(refusal(number) == "upstreamDeviceNumber must be from 0 to 2147483647");
    for (const std::int64_t seconds : {std::int64_t{0}, std::int64_t{61}}) {
        DeviceConfig poll = remote_config("127.0.0.1", 32323);
        poll.set("pollPeriodSeconds", seconds);
        CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    }
    CHECK(refusal(remote_config("http://omnisim", 32323)) == "Upstream host must be a host name or an IP address");
    // In range: built, touching no network.
    DeviceConfig good = remote_config("127.0.0.1", 32323);
    good.set("pollPeriodSeconds", std::int64_t{60});
    const BindResult built = catalog.bind(kRemoteAlpacaKey, good, 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK_FALSE(built.driver->get_connected());
}

TEST_CASE("Builtin catalog - the remotealpaca factory takes the ends of every field's range",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto builds = [&](const DeviceConfig& config) {
        return catalog.bind(kRemoteAlpacaKey, config, 0, context).driver != nullptr;
    };
    CHECK(builds(remote_config("127.0.0.1", 1)));
    CHECK(builds(remote_config("127.0.0.1", 65535)));
    for (const std::int64_t number : {std::int64_t{1}, std::int64_t{100}, std::int64_t{2147483647}}) {
        INFO(number);
        DeviceConfig config = remote_config("127.0.0.1", 32323);
        config.set("upstreamDeviceNumber", number);
        CHECK(builds(config));
    }
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{1});
    CHECK(builds(poll));
}

TEST_CASE("Builtin catalog - the remotealpaca factory asks the upstream for the configured device number",
          "[catalog][remotealpaca][unit]") {
    alpacacore::test::LoopbackHttpServer upstream;
    std::mutex mutex;
    std::vector<std::string> requests;
    upstream.set_responder([&](const std::string& request) {
        std::lock_guard<std::mutex> lock(mutex);
        requests.push_back(request.substr(0, request.find("\r\n")));
        return std::pair<std::string, std::string>{"200 OK", "{}"};
    });
    const DeviceCatalog catalog = builtin_catalog();
    DeviceConfig config = remote_config("127.0.0.1", upstream.port());
    config.set("upstreamDeviceNumber", std::int64_t{3});
    const BindResult built = catalog.bind(kRemoteAlpacaKey, config, 0, BindContext{Source::Api, {}});
    REQUIRE(built.driver != nullptr);
    try {
        built.driver->set_connected(true);  // the reply is no Alpaca answer: the Connect may refuse, the request stands
    } catch (const std::exception&) {
    }
    built.driver->set_connected(false);
    std::lock_guard<std::mutex> lock(mutex);
    REQUIRE_FALSE(requests.empty());
    for (const std::string& line : requests) {
        INFO(line);
        CHECK(line.find("/api/v1/observingconditions/3/") != std::string::npos);
    }
}

TEST_CASE("Builtin catalog - the remotealpaca factory refuses an upstream that is this server at configure",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    for (const char* self : {"127.0.0.1", "localhost", "::1"}) {
        INFO(self);
        const BindResult refused = catalog.bind(kRemoteAlpacaKey, remote_config(self, 6800), 0, listening_on_6800());
        REQUIRE(refused.rejection.has_value());
        CHECK(refused.rejection->find("is this server") != std::string::npos);
        CHECK(refused.driver == nullptr);
    }
    // The same host on another port is another server; with no listening addresses there is nothing to compare.
    CHECK(catalog.bind(kRemoteAlpacaKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver != nullptr);
    CHECK(catalog.bind(kRemoteAlpacaKey, remote_config("127.0.0.1", 6800), 0, BindContext{Source::Api, {}}).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca safety monitor factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaSafetyKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca safety monitor requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{61});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a SafetyMonitor, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaSafetyKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::SafetyMonitor);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the observing conditions.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaSafetyKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaSafetyKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca rotator factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaRotatorKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca rotator requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{0});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Rotator, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaRotatorKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Rotator);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaRotatorKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaRotatorKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca filter wheel factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaFilterWheelKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca filter wheel requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{0});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a FilterWheel, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaFilterWheelKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::FilterWheel);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaFilterWheelKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaFilterWheelKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca switch factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaSwitchKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca switch requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{0});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Switch, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaSwitchKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Switch);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaSwitchKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaSwitchKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca telescope factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaTelescopeKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca telescope requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{61});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Telescope, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaTelescopeKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Telescope);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaTelescopeKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaTelescopeKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca focuser factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaFocuserKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca focuser requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{0});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Focuser, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaFocuserKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Focuser);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaFocuserKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaFocuserKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca camera factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaCameraKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca camera requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 65536)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{61});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Camera, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaCameraKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Camera);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaCameraKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaCameraKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca dome factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaDomeKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca dome requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 65536)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{61});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a Dome, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaDomeKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::Dome);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaDomeKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaDomeKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}

TEST_CASE("Builtin catalog - the remotealpaca cover calibrator factory refuses bad fields and this server",
          "[catalog][remotealpaca][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const BindContext context{Source::Api, {}};
    const auto refusal = [&](const DeviceConfig& config) {
        return alpacacore::test::alpaca_error_message(
            [&] { (void)catalog.bind(kRemoteAlpacaCoverKey, config, 0, context); }, AlpacaError::InvalidValue);
    };
    CHECK(refusal(DeviceConfig{}) == "Remote Alpaca cover calibrator requires upstreamHost");
    CHECK(refusal(remote_config("127.0.0.1", 0)) == "upstreamPort must be from 1 to 65535");
    DeviceConfig poll = remote_config("127.0.0.1", 32323);
    poll.set("pollPeriodSeconds", std::int64_t{0});
    CHECK(refusal(poll) == "pollPeriodSeconds must be from 1 to 60");
    // In range: a CoverCalibrator, built touching no network.
    const BindResult built = catalog.bind(kRemoteAlpacaCoverKey, remote_config("127.0.0.1", 32323), 5, context);
    REQUIRE(built.driver != nullptr);
    CHECK(built.driver->get_device_type() == DeviceType::CoverCalibrator);
    CHECK_FALSE(built.driver->get_connected());
    // Decision 0023 rule 4 at configure, as for the other proxied devices.
    const BindResult refused =
        catalog.bind(kRemoteAlpacaCoverKey, remote_config("localhost", 6800), 0, listening_on_6800());
    REQUIRE(refused.rejection.has_value());
    CHECK(refused.rejection->find("is this server") != std::string::npos);
    CHECK(refused.driver == nullptr);
    CHECK(catalog.bind(kRemoteAlpacaCoverKey, remote_config("127.0.0.1", 6801), 0, listening_on_6800()).driver !=
          nullptr);
}
#endif

// #2642: every mount that uses the motion guards declares the MoveAxis cap (5-300 s, default 60) and the sync bound
// (1-30 deg, default 5). The catalog refuses a value outside them from the API, never clamps it, and drops a saved one
// to the default with a warning.
TEST_CASE("Builtin catalog - each guarded mount declares the MoveAxis cap and sync bound settings with their ranges",
          "[catalog][motion-limits][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    for (const DeviceKey& key : {kBisqueKey, kCelestronKey, kIoptronTelescopeKey, kOnStepKey, kRainbowAstroKey,
                                 kSkyWatcherKey, kSynScanKey, kZwoTelescopeKey}) {
        INFO(key.vendor);
        const DescriptorView* v = find_view(views, key);
        REQUIRE(v != nullptr);
        const FieldRef* cap = find_field(v->fields, "moveAxisTimeLimitSeconds");
        REQUIRE(cap != nullptr);
        CHECK(cap->kind == FieldRef::Kind::Int);
        CHECK(same_scalar(cap->default_value, std::int64_t{60}));
        CHECK(cap->min == 5.0);
        CHECK(cap->max == 300.0);
        const FieldRef* bound = find_field(v->fields, "maxSyncOffsetDegrees");
        REQUIRE(bound != nullptr);
        CHECK(bound->kind == FieldRef::Kind::Double);
        CHECK(same_scalar(bound->default_value, 5.0));
        CHECK(bound->min == 1.0);
        CHECK(bound->max == 30.0);

        for (const auto& [field, value] : std::vector<std::pair<std::string, ConfigValue>>{
                 {"moveAxisTimeLimitSeconds", ConfigValue{std::int64_t{4}}},
                 {"moveAxisTimeLimitSeconds", ConfigValue{std::int64_t{301}}},
                 {"maxSyncOffsetDegrees", ConfigValue{0.99}},
                 {"maxSyncOffsetDegrees", ConfigValue{30.01}}}) {
            INFO(field);
            DeviceConfig config;
            config.set("connectionType", std::string{"auto"});
            config.set(field, value);
            const auto api = catalog.normalize(key, config, Source::Api);
            REQUIRE(api.rejection.has_value());
            CHECK(api.rejection->find(field + " is out of range") != std::string::npos);
            const auto saved = catalog.normalize(key, config, Source::Persisted);
            CHECK_FALSE(saved.config.has(field));  // dropped, so the default applies
        }
        DeviceConfig inside;
        inside.set("connectionType", std::string{"auto"});
        inside.set("moveAxisTimeLimitSeconds", std::int64_t{5});
        inside.set("maxSyncOffsetDegrees", 30.0);
        const auto ok = catalog.normalize(key, inside, Source::Api);
        CHECK(ok.config.has("moveAxisTimeLimitSeconds"));
        CHECK(ok.config.has("maxSyncOffsetDegrees"));
    }
}

TEST_CASE("Builtin catalog - the factory injects the saved MoveAxis cap and sync bound, and the defaults when unset",
          "[catalog][motion-limits][unit]") {
    DeviceConfig config;
    alpacacore::TelescopeDriver* telescope = nullptr;
    std::unique_ptr<AlpacaDriver> owned;
    const DeviceCatalog catalog = builtin_catalog();
    const auto make = [&](const DeviceKey& key, const DeviceConfig& c) {
        owned = catalog.create(key, c, 7);
        telescope = dynamic_cast<alpacacore::TelescopeDriver*>(owned.get());
        REQUIRE(telescope != nullptr);
    };
#ifdef ALPACACORE_ENABLE_BISQUE
    make(kBisqueKey, config);
    CHECK(telescope->move_axis_time_limit() == std::chrono::seconds(60));
    CHECK(telescope->max_sync_offset_degrees() == 5.0);
    config.set("moveAxisTimeLimitSeconds", std::int64_t{20});
    config.set("maxSyncOffsetDegrees", 12.5);
    make(kBisqueKey, config);
    CHECK(telescope->move_axis_time_limit() == std::chrono::seconds(20));
    CHECK(telescope->max_sync_offset_degrees() == 12.5);
    // A config that skipped normalize gets the validator's refusal, never a clamped value.
    config.set("moveAxisTimeLimitSeconds", std::int64_t{301});
    require_alpaca_error([&] { (void)catalog.create(kBisqueKey, config, 8); }, AlpacaError::InvalidValue);
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
    // The auto and the configured paths both apply the settings (rainbowastro_catalog.cpp).
    for (const char* type : {"auto", "network"}) {
        INFO(std::string("Rainbow Astro ") + type);
        DeviceConfig rainbow;
        rainbow.set("connectionType", std::string{type});
        make(kRainbowAstroKey, rainbow);
        CHECK(telescope->move_axis_time_limit() == std::chrono::seconds(60));
        CHECK(telescope->max_sync_offset_degrees() == 5.0);
        rainbow.set("moveAxisTimeLimitSeconds", std::int64_t{20});
        rainbow.set("maxSyncOffsetDegrees", 12.5);
        make(kRainbowAstroKey, rainbow);
        CHECK(telescope->move_axis_time_limit() == std::chrono::seconds(20));
        CHECK(telescope->max_sync_offset_degrees() == 12.5);
        rainbow.set("moveAxisTimeLimitSeconds", std::int64_t{301});
        require_alpaca_error([&] { (void)catalog.create(kRainbowAstroKey, rainbow, 8); }, AlpacaError::InvalidValue);
    }
#endif
    (void)make;
}

TEST_CASE("Builtin catalog - register_builtin_schemas describes the Open-Meteo observing conditions in every build",
          "[catalog][openmeteo][unit]") {
    DeviceCatalog catalog;
    register_builtin_schemas(catalog);
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOpenMeteoKey);
    REQUIRE(v != nullptr);
    CHECK(v->display_name == "Open-Meteo Observing Conditions");
    CHECK(v->build_option == "ALPACACORE_ENABLE_OPENMETEO");
    CHECK_FALSE(v->available);
    REQUIRE(v->fields.size() == 4);
    CHECK(std::string_view(v->fields[0].key) == "latitude");
    CHECK(std::string_view(v->fields[1].key) == "longitude");
    CHECK(std::string_view(v->fields[2].key) == "pollIntervalSeconds");
    CHECK(std::string_view(v->fields[3].key) == "timeoutMs");
    for (const FieldRef& f : v->fields) {
        INFO(f.key);
        CHECK(f.role == Role::Plain);
        CHECK_FALSE(f.required);
    }

    DeviceConfig good;
    good.set("latitude", 52.52);
    good.set("longitude", 13.405);
    CHECK_FALSE(catalog.normalize(kOpenMeteoKey, good, Source::Api).rejection.has_value());
    for (const auto& [key, value] :
         std::vector<std::pair<const char*, ConfigValue>>{{"latitude", 90.5},
                                                          {"longitude", -180.5},
                                                          {"pollIntervalSeconds", std::int64_t{60}},
                                                          {"timeoutMs", std::int64_t{60001}}}) {
        INFO(key);
        DeviceConfig bad = good;
        bad.set(key, value);
        CHECK(catalog.normalize(kOpenMeteoKey, bad, Source::Api).rejection.has_value());
    }
}

TEST_CASE(
    "Builtin catalog - register_builtin_factories makes the Open-Meteo observing conditions available only "
    "when built",
    "[catalog][openmeteo][unit]") {
    const DeviceCatalog catalog = builtin_catalog();
    const auto views = catalog.describe();
    const DescriptorView* v = find_view(views, kOpenMeteoKey);
    REQUIRE(v != nullptr);
#ifdef ALPACACORE_ENABLE_OPENMETEO
    CHECK(v->available);
    DeviceConfig config;
    config.set("latitude", 52.52);
    config.set("longitude", 13.405);
    const auto driver = catalog.create(kOpenMeteoKey, catalog.normalize(kOpenMeteoKey, config, Source::Api).config, 4);
    REQUIRE(driver);
    CHECK(driver->get_device_number() == 4);
    CHECK(driver->get_description() == "Open-Meteo current weather at 52.5200, 13.4050");
#else
    CHECK_FALSE(v->available);
    CHECK_THROWS_AS(catalog.create(kOpenMeteoKey, DeviceConfig{}, 0), std::runtime_error);
#endif
}
