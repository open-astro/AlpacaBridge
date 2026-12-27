// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#pragma once

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/alpacadriver.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/device_registry.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/power_port_state_store.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/thermal_camera_choice.h>
#include <alpacacore/util/unique_id.h>
#include <alpacahttp/config.h>
#include <alpacahttp/request.h>
#include <alpacahttp/router.h>
#include <alpacahttp/server.h>
#include <alpacahttp/software_update.h>
#include <alpacahttp/util/error_mapping.h>
#include <alpacahttp/util/host_timezone.h>
#include <alpacahttp/util/logging_adapter.h>
#include <alpacahttp/version.h>
#include <unistd.h>
#include <zlib.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <initializer_list>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <vector>

#include "fake_usb_serial_tree.h"
#include "route_table_stubs.h"
#include "test_assert.h"
#include "test_catalog_descriptor.h"

namespace {

alpacahttp::Response route_request(alpacahttp::Router& router, const std::string& method, const std::string& path,
                                   const std::string& body = std::string(),
                                   const std::string& remote_addr = std::string(),
                                   const std::string& extra_header = std::string()) {
    alpacahttp::Request request;
    request.set_remote_address(remote_addr);
    std::ostringstream raw;
    raw << method << " " << path << " HTTP/1.1\r\n";
    raw << "Host: localhost\r\n";
    if (!extra_header.empty()) {
        raw << extra_header << "\r\n";
    }
    if (!body.empty()) {
        raw << "Content-Type: application/json\r\n";
        raw << "Content-Length: " << body.size() << "\r\n";
    }
    raw << "\r\n";
    raw << body;

    EXPECT(request.parse(raw.str()));
    return router.route(request, 1);
}

// #2897: the Value of a device request that succeeded (null for a void PUT), or a
// "refused: ..." string naming the status and body of one that did not.
nlohmann::json routed_value(alpacahttp::Router& router, const std::string& method, const std::string& path,
                            const std::string& body = std::string()) {
    const auto response = route_request(router, method, path, body);
    const auto json = nlohmann::json::parse(response.body(), nullptr, false);
    if (response.status_code() != 200 || json.is_discarded() || json.value("ErrorNumber", -1) != 0) {
        return "refused: HTTP " + std::to_string(response.status_code()) + " " + response.body();
    }
    return json.value("Value", nlohmann::json());
}

// Inflate a gzip body (zlib windowBits 15 + 16) for the log-archive tests.
std::string gunzip_for_test(const std::string& gz) {
    z_stream stream{};
    if (inflateInit2(&stream, 15 + 16) != Z_OK) return {};
    std::string out;
    stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(gz.data()));
    stream.avail_in = static_cast<uInt>(gz.size());
    char buf[1 << 16];
    int rc = Z_OK;
    while (rc == Z_OK) {
        stream.next_out = reinterpret_cast<Bytef*>(buf);
        stream.avail_out = sizeof(buf);
        rc = inflate(&stream, Z_NO_FLUSH);
        out.append(buf, sizeof(buf) - stream.avail_out);
    }
    inflateEnd(&stream);
    return rc == Z_STREAM_END ? out : std::string();
}

// open-astro#392: route_request() with a chosen Host header, or none at all
// when `host` is std::nullopt (an empty string sends an empty Host header).
alpacahttp::Response route_with_host(alpacahttp::Router& router, const std::string& method, const std::string& path,
                                     const std::optional<std::string>& host, const std::string& body = std::string()) {
    alpacahttp::Request request;
    std::ostringstream raw;
    raw << method << " " << path << " HTTP/1.1\r\n";
    if (host) {
        raw << "Host: " << *host << "\r\n";
    }
    if (!body.empty()) {
        raw << "Content-Type: application/json\r\n";
        raw << "Content-Length: " << body.size() << "\r\n";
    }
    raw << "\r\n";
    raw << body;

    EXPECT(request.parse(raw.str()));
    return router.route(request, 1);
}

// True when the response is the open-astro#392 Host refusal for `host`. The
// message names the web UI field first: a browser refused by name is where a
// person meets it, and the IP address is always allowed.
bool is_host_refusal(const alpacahttp::Response& response, const std::string& host) {
    if (response.status_code() != 403) {
        return false;
    }
    const auto json = nlohmann::json::parse(response.body(), nullptr, false);
    return !json.is_discarded() && json.value("ErrorNumber", 0) == 0x401 &&
           json.value("ErrorMessage", "") ==
               "Host '" + host +
                   "' is not allowed; open the web UI by IP address and add it under Allowed host names, or add it "
                   "to http.allowed_hosts";
}

// Issue #102 back-fill helper: POST a device config, then read it back from
// configureddevices. Returns the round-tripped Config object for
// (device_type, device_number), or a null json if configuration failed or the
// device is missing — callers EXPECT(!cfg.is_null()) first, then assert every
// persisted field survived (the automated catch for sanitize_device_config
// allowlist gaps and FormData-style key loss).
// Decision 0018: every stored config carries the stored ID (a minted GUID or a
// kept ID) in uniqueId. The config helpers below check its shape and drop it, so the many exact
// config comparisons stay about the vendor's own fields; a case about the ID
// reads it through raw_listed_config().
nlohmann::json without_unique_id(nlohmann::json config) {
    if (config.is_object() && config.contains("uniqueId")) {
        EXPECT(config["uniqueId"].is_string() &&
               alpacacore::util::is_keepable_unique_id(config["uniqueId"].get<std::string>()));
        config.erase("uniqueId");
    }
    return config;
}

nlohmann::json roundtrip_config(alpacahttp::Router& router, const nlohmann::json& configure_body,
                                const std::string& device_type, int device_number) {
    const auto configure_response =
        route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
    // Non-JSON bodies (server error paths) yield a null return -- a clean
    // EXPECT diagnostic -- rather than an uncaught parse_error.
    const auto configure_json = nlohmann::json::parse(configure_response.body(), nullptr, false);
    if (configure_json.is_discarded() || configure_json.value("ErrorNumber", -1) != 0) {
        return nlohmann::json();
    }
    const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
    const auto configured_json = nlohmann::json::parse(configured_response.body(), nullptr, false);
    if (configured_json.is_discarded()) {
        return nlohmann::json();
    }
    // An error envelope has no "Value"; return null for a clean EXPECT
    // diagnostic instead of an uncaught json::out_of_range on the const
    // subscript below.
    if (!configured_json.contains("Value") || !configured_json["Value"].is_array()) {
        return nlohmann::json();
    }
    for (const auto& entry : configured_json["Value"]) {
        if (entry.value("DeviceType", "") == device_type && entry.value("DeviceNumber", -1) == device_number) {
            return without_unique_id(entry.value("Config", nlohmann::json()));
        }
    }
    return nlohmann::json();
}

void remove_device(alpacahttp::Router& router, const std::string& vendor, const std::string& device_type,
                   int device_number) {
    nlohmann::json body = {{"vendor", vendor}, {"deviceType", device_type}, {"deviceNumber", device_number}};
    const auto response = route_request(router, "POST", "/management/v1/removedevice", body.dump());
    const auto json = nlohmann::json::parse(response.body(), nullptr, false);
    // A failed cleanup leaves the device registered and poisons later blocks
    // that reuse the number or read configureddevices -- fail HERE instead.
    EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
}

// Issue open-astro/AlpacaBridge#647 helpers. roundtrip_config() above POSTs
// /management/v1/configuredevice, which registers with ConfigSource::Api. The
// only caller of ConfigSource::Persisted is Router::load_persisted_devices().
// It runs once, from the constructor (issue #2483: no request path calls it),
// so a config only reaches the persisted path when a NEW Router is constructed
// over a file that already holds it. These helpers do exactly that.

// POST a device config through the API and report what happened. On success
// `config` is the Config object configureddevices shows for the device.
struct ApiAttempt {
    bool ok = false;
    std::string message;
    int error_number = 0;
    nlohmann::json config;
};

// The whole configureddevices row for a device, matched on `device_type`
// exactly and case-sensitively ("Telescope"). A persisted entry that failed to
// register is listed too, but with a LOWER-CASE DeviceType, so it does not match
// here: null means "not registered", not "not listed". Use listed_failed_entry()
// for the failed row.
nlohmann::json listed_entry(alpacahttp::Router& router, const std::string& device_type, int device_number) {
    const auto listed =
        nlohmann::json::parse(route_request(router, "GET", "/management/v1/configureddevices").body(), nullptr, false);
    if (listed.is_discarded() || !listed.contains("Value") || !listed["Value"].is_array()) {
        return nlohmann::json();
    }
    for (const auto& entry : listed["Value"]) {
        if (entry.value("DeviceType", "") == device_type && entry.value("DeviceNumber", -1) == device_number) {
            return entry;
        }
    }
    return nlohmann::json();
}

nlohmann::json raw_listed_config(alpacahttp::Router& router, const std::string& device_type, int device_number) {
    const auto entry = listed_entry(router, device_type, device_number);
    return entry.is_null() ? nlohmann::json() : entry.value("Config", nlohmann::json());
}

nlohmann::json listed_config(alpacahttp::Router& router, const std::string& device_type, int device_number) {
    return without_unique_id(raw_listed_config(router, device_type, device_number));
}

// The "<vendor> (failed to load)" row GET /management/v1/faileddevices lists
// for a persisted entry that did not register (LoadError true, lower-case
// DeviceType). configureddevices never lists it (open-astro#576).
nlohmann::json listed_failed_entry(alpacahttp::Router& router, const std::string& lower_type, int device_number) {
    const auto listed =
        nlohmann::json::parse(route_request(router, "GET", "/management/v1/faileddevices").body(), nullptr, false);
    if (listed.is_discarded() || !listed.contains("Value") || !listed["Value"].is_array()) {
        return nlohmann::json();
    }
    for (const auto& entry : listed["Value"]) {
        if (entry.value("LoadError", false) && entry.value("DeviceType", "") == lower_type &&
            entry.value("DeviceNumber", -1) == device_number) {
            return entry;
        }
    }
    return nlohmann::json();
}

ApiAttempt api_attempt(alpacahttp::Router& router, const nlohmann::json& posted, const std::string& device_type) {
    ApiAttempt attempt;
    const auto response = nlohmann::json::parse(
        route_request(router, "POST", "/management/v1/configuredevice", posted.dump()).body(), nullptr, false);
    if (response.is_discarded()) {
        attempt.message = "<non-JSON response>";
        return attempt;
    }
    attempt.error_number = response.value("ErrorNumber", -1);
    if (attempt.error_number != 0) {
        attempt.message = response.value("ErrorMessage", "");
        return attempt;
    }
    attempt.ok = true;
    attempt.config = listed_config(router, device_type, posted.value("deviceNumber", -1));
    return attempt;
}

// What a fresh Router made of one entry in registered_devices.json.
struct PersistedAttempt {
    bool listed = false;          // REGISTERED: listed under its Alpaca type name, no LoadError
    nlohmann::json config;        // Config of the registered device
    bool failed_listed = false;   // not registered, but listed by faileddevices as "<vendor> (failed to load)"
    nlohmann::json failed_entry;  // that row (DeviceType lower-case, LoadError true, sanitized Config)
    std::string name;             // DeviceName of the registered device (what the factory was handed)
    std::vector<std::string> warnings;
    std::vector<std::string> errors;  // an exception out of a driver constructor is logged at ERROR, not WARN
};

// Runs in a scratch working directory of its own. The Router reads and rewrites
// the fixed relative path config/registered_devices.json, so writing the entry
// into the real one meant putting the original back on every exit path, and a
// scope guard cannot do that here: EXPECT is std::abort() (test_assert.h), no
// destructor runs, and a failure between the write and the restore left the
// entry in the real file to fail the next run with "already registered" (#657).
// With the file in a scratch directory the real one is never written, so there is
// nothing to restore on a return, a throw or an abort. The directory is entered
// only for this call, which is safe because nothing routes on another Router while
// it runs (the callers are sequential).
struct ScopedCwd {
    std::filesystem::path original = std::filesystem::current_path();
    std::filesystem::path dir = original / "persisted_attempt_cwd" / std::to_string(::getpid());
    ScopedCwd() {
        std::filesystem::remove_all(dir);
        std::filesystem::create_directories(dir);
        std::filesystem::current_path(dir);
    }
    ~ScopedCwd() {
        std::error_code ec;
        std::filesystem::current_path(original, ec);
        std::filesystem::remove_all(dir, ec);
    }
    ScopedCwd(const ScopedCwd&) = delete;
    ScopedCwd& operator=(const ScopedCwd&) = delete;
};

// Write [entry] as the whole registered_devices.json of a scratch directory,
// construct a Router (which loads it with ConfigSource::Persisted), read
// configureddevices, capture every WARN and ERROR the load logged, and
// unregister the device from the process-wide DeviceRegistry. `device_type` is
// the listed name ("Telescope"); the entry carries the lower-case one.
// `extend_catalog`, when set, adds test descriptors to the Router's catalog
// before the persisted file is loaded (open-astro#664): the load runs inside
// the constructor, so a descriptor added through Router::catalog() afterwards
// is too late for the ConfigSource::Persisted path.
PersistedAttempt persisted_attempt(
    const nlohmann::json& entry, const std::string& device_type,
    const std::function<void(alpacacore::catalog::DeviceCatalog&)>& extend_catalog = {}) {
    const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
    const std::string vendor = entry.value("vendor", "");
    const std::string lower_type = entry.value("deviceType", "");
    const int device_number = entry.value("deviceNumber", -1);

    const ScopedCwd scratch;
    // Only this entry: the Router below registers EVERY entry in the file, and
    // an entry left behind by an earlier block (or a real one on a dev box)
    // would be re-registered here as a side effect.
    nlohmann::json entries = nlohmann::json::array();
    entries.push_back(entry);
    std::filesystem::create_directories(persisted.parent_path());
    {
        std::ofstream out(persisted, std::ios::trunc);
        out << entries.dump();
    }

    PersistedAttempt result;
    std::mutex warnings_mutex;
    auto previous_sink = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            std::lock_guard<std::mutex> lock(warnings_mutex);
            // Only lines about THIS entry's load. Any other WARN/ERROR in the
            // process (a vendor SDK, another thread) is not this round trip's.
            const std::string text(message);
            if (text.find("persisted device") == std::string::npos && text.rfind("Persisted ", 0) != 0) {
                return;
            }
            if (level == alpacacore::logging::LogLevel::Warn) {
                result.warnings.emplace_back(text);
            } else if (level == alpacacore::logging::LogLevel::Error) {
                result.errors.emplace_back(text);
            }
        });
    alpacahttp::Router startup_router(extend_catalog);
    {
        const auto listed = listed_entry(startup_router, device_type, device_number);
        result.config =
            listed.is_null() ? nlohmann::json() : without_unique_id(listed.value("Config", nlohmann::json()));
        result.name = listed.is_null() ? std::string() : listed.value("DeviceName", "");
    }
    result.listed = !result.config.is_null();
    if (!result.listed) {
        result.failed_entry = listed_failed_entry(startup_router, lower_type, device_number);
        result.failed_listed = !result.failed_entry.is_null();
    }
    alpacacore::logging::set_log_sink(previous_sink);

    // A device the load dropped was never registered, so remove_device() (itself an
    // EXPECT) is only called for a listed one. It saves "[]" over the scratch file only.
    if (result.listed) {
        remove_device(startup_router, vendor, lower_type, device_number);
    }
    return result;
}

bool any_warning_contains(const std::vector<std::string>& warnings, const std::string& fragment) {
    return std::any_of(warnings.begin(), warnings.end(),
                       [&](const std::string& w) { return w.find(fragment) != std::string::npos; });
}

// Minimal driver used to verify the management configureddevices response
// surfaces get_device_firmware() and get_device_sdk_version() (web-UI only)
// when, and only when, the driver reports each value.
class FirmwareStubDriver final : public alpacacore::AlpacaDriver {
public:
    FirmwareStubDriver(int number, std::optional<std::string> firmware,
                       std::optional<std::string> sdk_version = std::nullopt)
        : number_(number), firmware_(std::move(firmware)), sdk_version_(std::move(sdk_version)) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Firmware Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "firmware-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override {
        get_connected_calls.fetch_add(1);
        if (connected_throws) {
            throw alpacacore::AlpacaException(connected_error, alpacacore::AlpacaError::DriverException);
        }
        return connected;
    }
    bool get_connecting() const override { return connecting; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    bool connected = true;
    bool connecting = false;
    mutable std::atomic<int> get_connected_calls{0};
    bool connected_throws = false;
    std::string connected_error = "link probe failed";
    std::string link_fault;
    bool link_fault_throws = false;

    std::string get_link_fault() const override {
        if (link_fault_throws) {
            throw alpacacore::AlpacaException("fault probe failed", alpacacore::AlpacaError::DriverException);
        }
        return link_fault;
    }

    std::optional<std::string> get_device_firmware() const override { return firmware_; }
    std::optional<std::string> get_device_sdk_version() const override { return sdk_version_; }

private:
    int number_;
    std::optional<std::string> firmware_;
    std::optional<std::string> sdk_version_;
};

// Telescope stub for the host-clock wiring tests (issue #302). Every
// TelescopeDriver member is a harmless default; only the UTCDate pair carries
// state, so a test can assert which time_point the router handed the driver
// and in what order relative to the clock step.
// Deliberately NOT an AsyncConnectable: these cases drive
// AlpacaDriver::connect()'s synchronous default, which is all the #289
// wiring needs, and inheriting the mixin without overriding connect(),
// disconnect() or get_connecting() would imply coverage of the async
// initiator that this block does not have. LockedSlowConnectStubDriver
// below is the stub that does exercise it.
class TelescopeClockStubDriver final : public alpacacore::TelescopeDriver {
public:
    explicit TelescopeClockStubDriver(int number) : number_(number) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Telescope Clock Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::Telescope; }
    std::string fallback_unique_id() const override { return "telescope-clock-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake telescope"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 4; }
    bool get_connected() const override { return connected_; }
    void set_connected(bool connected) override { connected_ = connected; }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    // The two members the #289 wiring actually drives.
    std::chrono::system_clock::time_point get_utc_date() const override { return utc_; }
    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        utc_ = utc;
        ++utc_writes;
        if (on_utc_write) {
            // Fires after utc_ and utc_writes are updated, so a test can
            // sample OTHER state (the host-clock step count) as of the moment
            // the driver was written to. It is not a pre-write hook.
            on_utc_write();
        }
        if (utc_throw_code != 0) {
            throw alpacacore::AlpacaException("stub rejects UTCDate", utc_throw_code);
        }
    }

    alpacacore::AlignmentMode get_alignment_mode() const override { return alpacacore::AlignmentMode::GermanPolar; }
    double get_altitude() const override { return 0.0; }
    double get_aperture_diameter() const override { return aperture_; }
    void set_aperture_diameter(double meters) override { aperture_ = meters; }
    double get_aperture_area() const override { return 0.0; }
    bool get_at_home() const override { return false; }
    bool get_at_park() const override { return false; }
    double get_azimuth() const override { return 0.0; }
    bool get_can_find_home() const override { return false; }
    bool get_can_park() const override { return false; }
    bool get_can_pulse_guide() const override { return false; }
    bool get_is_pulse_guiding() const override { return false; }
    bool get_can_set_declination_rate() const override { return false; }
    bool get_can_set_guide_rates() const override { return false; }
    bool get_can_set_park() const override { return false; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return false; }
    bool get_can_set_tracking() const override { return false; }
    bool get_can_slew_alt_az() const override { return can_slew_flags; }
    bool get_can_slew_alt_az_async() const override { return false; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return can_slew_flags; }
    bool get_can_slew_async() const override { return false; }
    bool get_can_sync() const override { return false; }
    bool get_can_unpark() const override { return false; }
    double get_declination() const override { return 0.0; }
    double get_declination_rate() const override { return 0.0; }
    void set_declination_rate(double) override {}
    bool get_tracking() const override { return false; }
    void set_tracking(bool) override {}
    double get_focal_length() const override { return focal_; }
    void set_focal_length(double meters) override { focal_ = meters; }
    alpacacore::GuideRate get_guide_rate() const override { return guide_rate; }
    void set_guide_rate(const alpacacore::GuideRate& rate) override { guide_rate = rate; }
    alpacacore::GuideRate guide_rate{};
    double get_right_ascension() const override { return 0.0; }
    double get_right_ascension_rate() const override { return 0.0; }
    void set_right_ascension_rate(double) override {}
    int get_side_of_pier() const override { return 0; }
    void set_side_of_pier(int) override {}
    int get_destination_side_of_pier(double, double) const override { return 0; }
    alpacacore::EquatorialSystem get_equatorial_system() const override {
        return alpacacore::EquatorialSystem::Topocentric;
    }
    bool get_does_refraction() const override { return false; }
    void set_does_refraction(bool) override {}
    int get_slew_settle_time() const override { return 0; }
    void set_slew_settle_time(int) override {}
    double get_sidereal_time() const override { return 0.0; }
    double get_site_elevation() const override { return 0.0; }
    void set_site_elevation(double) override {}
    double get_site_latitude() const override { return 0.0; }
    void set_site_latitude(double) override {}
    double get_site_longitude() const override { return 0.0; }
    void set_site_longitude(double) override {}
    // Slewing reads true for slewing_polls_left calls, then false (the router's
    // bounded wait for the synchronous slew forms polls it).
    mutable std::atomic<int> slewing_polls_left{0};
    bool get_slewing() const override { return slewing_polls_left.fetch_sub(1) > 0; }
    double get_target_declination() const override { return 0.0; }
    void set_target_declination(double) override { ++sync_slew_calls; }
    double get_target_right_ascension() const override { return 0.0; }
    void set_target_right_ascension(double) override { ++sync_slew_calls; }
    int get_tracking_rate() const override { return 0; }
    void set_tracking_rate(int) override {}
    std::vector<int> get_tracking_rates() const override { return {}; }
    void find_home() override {}
    void park() override {}
    void pulse_guide(int, int) override {}
    void set_park() override {}
    // #1660: the router serves the synchronous forms through the async calls
    // when the driver says it can slew; it never calls the blocking ones.
    bool can_slew_flags = false;
    int sync_slew_calls = 0;
    void slew_to_coordinates(double, double) override { ++sync_slew_calls; }
    void slew_to_coordinates_async(double, double) override { ++async_slew_calls; }
    void slew_to_target() override { ++sync_slew_calls; }
    void slew_to_target_async() override { ++async_slew_calls; }
    int async_slew_calls = 0;
    void sync_to_coordinates(double, double) override {}
    void sync_to_target() override {}
    void unpark() override {}
    // open-astro#2771: the MoveAxis calls the routes and the lease expiry make, and the AbortSlew count.
    bool can_move_axis_flag = false;
    bool get_can_move_axis(int) const override { return can_move_axis_flag; }
    std::vector<std::pair<int, double>> moves;
    void move_axis(int axis, double rate) override { moves.emplace_back(axis, rate); }
    int axis_stops() const {
        return static_cast<int>(
            std::count_if(moves.begin(), moves.end(), [](const auto& move) { return move.second == 0.0; }));
    }
    std::pair<double, double> get_axis_rate_range(int) const override { return {0.0, 0.0}; }
    int aborts = 0;
    void abort_slew() override { ++aborts; }
    void slew_to_alt_az(double, double) override { ++sync_slew_calls; }
    void slew_to_alt_az_async(double, double) override {}
    void sync_to_alt_az(double, double) override {}

    int utc_writes = 0;
    int utc_throw_code = 0;  // non-zero: set_utc_date throws AlpacaException with this code
    std::function<void()> on_utc_write;

    // open-astro#2419: what Router::check_host_clock() handed this telescope.
    void on_host_clock_changed(const alpacacore::util::HostClockEvent& event) noexcept override {
        ++host_clock_events;
        last_host_clock_event = event;
    }
    int host_clock_events = 0;
    alpacacore::util::HostClockEvent last_host_clock_event{};

private:
    double aperture_ = 0.0;
    double focal_ = 0.0;
    int number_;
    bool connected_ = false;
    std::chrono::system_clock::time_point utc_{};
};

// Connectable stub for the per-client Connected refcounting tests
// (issue #160): tracks real connect/disconnect calls so the tests can assert
// the upstream link is only touched by the first client in / last client out.
class ConnectStubDriver final : public alpacacore::AlpacaDriver {
public:
    explicit ConnectStubDriver(int number) : number_(number) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Connect Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "connect-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    std::function<bool()> disconnect_pending;
    bool get_connecting() const override { return disconnect_count > 0 && disconnect_pending && disconnect_pending(); }
    bool get_connected() const override { return connected_; }
    void set_connected(bool connected) override {
        if (!connected) cleanup_pending = false;
        if (connected && !connected_) {
            ++connect_count;
        } else if (!connected && connected_) {
            ++disconnect_count;
        }
        connected_ = connected;
    }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

    // Simulate the upstream link dying underneath the bridge (USB unplug,
    // serial wedge) without going through disconnect().
    void drop_link() {
        connected_ = false;
        cleanup_pending = true;
    }

    bool cleanup_pending = false;

    int connect_count = 0;
    int disconnect_count = 0;

private:
    int number_;
    bool connected_ = false;
};

// open-astro#2292: counts the Action and Command* calls that reach the driver,
// so a test can show a refused field never did.
class CommandRecordingStubDriver final : public alpacacore::AlpacaDriver {
public:
    explicit CommandRecordingStubDriver(int number) : number_(number) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Command Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "command-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override { return true; }
    void set_connected(bool) override {}
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override {
        ++calls;
        return "";
    }
    bool can_action(std::string_view) const override { return true; }
    std::string command_blind(std::string_view, bool) override {
        ++calls;
        return "";
    }
    bool command_bool(std::string_view, bool) override {
        ++calls;
        return false;
    }
    std::string command_string(std::string_view, bool) override {
        ++calls;
        return "";
    }

    int calls = 0;

private:
    int number_;
};

// Mirrors the shape the blocking-driver list in async_connectable.h guards
// against (that list is empty today; no real driver has it): an
// AsyncConnectable driver whose get_connected() takes the state mutex that
// set_connected() holds for the whole (slow) connect. The router must never
// read it while a connection task is in flight, or its own connect-wait
// deadline cannot fire and a polling GET connected stalls for the entire
// handshake (issue #130). SynScan is deliberately absent: it was the driver
// that produced #130, and its fix made its getter a bare atomic load, so it
// no longer has this shape -- see async_connectable.h for the full list.
class LockedSlowConnectStubDriver final : public alpacacore::AlpacaDriver, protected alpacacore::AsyncConnectable {
public:
    LockedSlowConnectStubDriver(int number, std::chrono::milliseconds connect_delay)
        : AsyncConnectable("LockedSlowStub"), number_(number), connect_delay_(connect_delay) {}
    ~LockedSlowConnectStubDriver() override { shutdown_connection(); }

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Locked Slow Connect Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "locked-slow-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override {
        std::lock_guard<std::mutex> lock(mutex_);  // blocks for the whole connect, like the real drivers
        return connected_;
    }
    bool get_connecting() const override { return connection_task_active(); }
    void connect() override { start_connection_task(true); }
    void disconnect() override { start_connection_task(false); }
    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected) {
            if (record_disconnect_if_connect_in_flight(connected_)) {
                return;
            }
            connected_ = false;
            return;
        }
        if (consume_pending_disconnect(connected_)) {
            return;
        }
        if (connected_) {
            return;
        }
        std::this_thread::sleep_for(connect_delay_);  // the "handshake", mutex held throughout
        connected_ = true;
    }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

private:
    int number_;
    std::chrono::milliseconds connect_delay_;
    mutable std::mutex mutex_;
    bool connected_ = false;
};

// Issue #358: a driver that refuses a connect and explains why, wired through
// AsyncConnectable the way all 38 real drivers are, so the router path under
// test is the real one.
class RefusingConnectStubDriver final : public alpacacore::AlpacaDriver, protected alpacacore::AsyncConnectable {
public:
    // `protected`, exactly as all 38 shipped drivers mix this base in, and the
    // reason reaches the router through the AlpacaDriver virtual rather than a
    // cross-cast. An earlier version of this stub inherited publicly, which is
    // the ONE shape in the tree that makes a dynamic_cast to AsyncConnectable
    // succeed -- so the test passed while every real driver fell back to the
    // bare constant. Keep it protected: that is what makes this case able to
    // fail.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // Deliberately the multi-clause shape a real driver's guard produces: the
    // sentence that tells the operator what to fix is the whole point, so a
    // test that pinned a one-word message would not show it survives.
    static constexpr const char* kReason =
        "Site latitude and longitude must be set before connecting: this mount stores no site of its own, "
        "and pointing math is hemisphere-dependent";

    explicit RefusingConnectStubDriver(int number) : AsyncConnectable("RefusingStub"), number_(number) {}
    ~RefusingConnectStubDriver() override { shutdown_connection(); }

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Refusing Connect Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "refusing-connect-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override { return false; }
    bool get_connecting() const override { return connection_task_active(); }
    void connect() override { start_connection_task(true); }
    void disconnect() override { start_connection_task(false); }
    void set_connected(bool connected) override {
        if (connected) {
            throw std::runtime_error(kReason);
        }
    }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

private:
    int number_;
};

// Issue #776: a driver whose synchronous connect() throws NotConnected (the
// default AlpacaDriver::connect() is set_connected(true)), counting disconnects.
class ThrowingSyncConnectStubDriver final : public alpacacore::AlpacaDriver {
public:
    static constexpr const char* kReason = "Serial port is busy: another program holds it";
    int disconnect_calls = 0;

    explicit ThrowingSyncConnectStubDriver(int number) : number_(number) {}

    int get_device_number() const override { return number_; }
    std::string get_name() const override { return "Throwing Sync Connect Stub"; }
    alpacacore::DeviceType get_device_type() const override { return alpacacore::DeviceType::CoverCalibrator; }
    std::string fallback_unique_id() const override { return "throwing-sync-stub-" + std::to_string(number_); }
    std::string get_description() const override { return "fake device"; }
    std::string get_driver_info() const override { return "fake driver"; }
    std::string get_driver_version() const override { return "0.0.1"; }
    int get_interface_version() const override { return 1; }
    bool get_connected() const override { return false; }
    bool get_connecting() const override { return false; }
    void set_connected(bool connected) override {
        if (connected) {
            throw alpacacore::AlpacaException(kReason, alpacacore::AlpacaError::NotConnected);
        }
    }
    void disconnect() override { ++disconnect_calls; }
    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view, std::string_view) override { return ""; }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override { return ""; }
    bool command_bool(std::string_view, bool) override { return false; }
    std::string command_string(std::string_view, bool) override { return ""; }

private:
    int number_;
};

// GET .../connected for a given ClientID (no ClientID when client_id is empty)
// and return the reported Value.
bool get_connected_value(alpacahttp::Router& router, const std::string& path_base, const std::string& client_id,
                         const std::string& remote_addr = std::string()) {
    std::string path = path_base + "/connected";
    if (!client_id.empty()) {
        path += "?ClientID=" + client_id;
    }
    const auto resp = route_request(router, "GET", path, "", remote_addr);
    const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
    EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
    return json.value("Value", false);
}

// PUT .../connected with a form body; expects success unless expect_error.
void put_connected(alpacahttp::Router& router, const std::string& path_base, const std::string& client_id,
                   bool connected, const std::string& remote_addr = std::string()) {
    std::string body = "Connected=" + std::string(connected ? "true" : "false");
    if (!client_id.empty()) {
        body += "&ClientID=" + client_id;
    }
    const auto resp = route_request(router, "PUT", path_base + "/connected", body, remote_addr);
    const auto json = nlohmann::json::parse(resp.body(), nullptr, false);
    EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
}

}  // namespace

// Each runner holds a run of the routing cases, in the order test_routing.cpp's main() calls them.
void run_host_time_zone();
void run_paths_and_camera_images(alpacahttp::Router& router);
void run_requests_and_telescope_motion(alpacahttp::Router& router);
void run_vendor_config_switches_and_serial(alpacahttp::Router& router);
void run_zwo_config(alpacahttp::Router& router);
void run_vendor_config_round_trips(alpacahttp::Router& router);
void run_remote_and_serial_vendor_config(alpacahttp::Router& router);
void run_skywatcher_config_and_site(alpacahttp::Router& router);
void run_persisted_config_validation(alpacahttp::Router& router);
void run_config_roundtrip_table(alpacahttp::Router& router);
void run_configureddevices_and_static_files(alpacahttp::Router& router);
void run_host_clock();
void run_clock_check_wifi_and_responses(alpacahttp::Router& router);
void run_connect_and_device_numbers();
void run_catalog_and_attached_devices();
void run_startup_guids_and_description();
void run_config_file_comments_and_refusals();
void run_http_errors_and_logs();
void run_client_limits_and_setters();
