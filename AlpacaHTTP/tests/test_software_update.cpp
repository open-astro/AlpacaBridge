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

// Software update (docs/software-update.md): dpkg version ordering, Packages
// index parsing, and the manager's policy over a scripted backend. The
// production backend (libcurl + sd-bus) runs over FakeSoftwareUpdateSystem, a
// fake network and a fake systemd behind SoftwareUpdateSystemCalls, so no case
// fetches anything or starts a unit; test_routing covers the endpoints over the
// scripted backend.

#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacahttp/software_update.h>
#include <alpacahttp/software_update_calls.h>
#include <alpacahttp/suite_install.h>
#include <alpacahttp/tailscale.h>
#include <alpacahttp/util/error_mapping.h>
#include <alpacahttp/version.h>
#include <sys/wait.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "test_assert.h"

namespace {

using alpacahttp::util::compare_debian_versions;
using alpacahttp::util::find_package_version;
using alpacahttp::util::InstallerState;
using alpacahttp::util::SoftwareUpdateBackend;
using alpacahttp::util::SoftwareUpdateError;
using alpacahttp::util::SoftwareUpdateManager;

// A fresh directory per run (mkdtemp), removed when the case's scope ends, so two runs on one machine never share
// one (#2581). An EXPECT failure aborts and runs no destructor: that run's directory stays, under its own name.
class TempDir {
public:
    explicit TempDir(const char* stem) {
        std::string tmpl = (std::filesystem::temp_directory_path() / (std::string(stem) + "-XXXXXX")).string();
        EXPECT(::mkdtemp(tmpl.data()) != nullptr);
        path_ = tmpl;
    }
    ~TempDir() {
        std::error_code ignored;
        std::filesystem::remove_all(path_, ignored);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

// What install() is told about the rig in every case that is not about a busy one.
const alpacahttp::util::RigBusyCheck kIdleRig = [] { return std::nullopt; };

// Scripted backend: canned index (or a throw), a recorded start, a settable
// installer state.
class FakeBackend final : public SoftwareUpdateBackend {
public:
    std::string index;
    bool fetch_throws = false;
    bool start_throws = false;
    int starts = 0;
    std::string last_url;
    std::vector<std::string> urls;  // every fetch, in order
    // Release notes served for a URL containing "notes"; empty = throw 404.
    std::string notes;
    InstallerState state;

    std::string fetch_url(const std::string& url, std::chrono::milliseconds) override {
        last_url = url;
        urls.push_back(url);
        if (fetch_throws) {
            throw SoftwareUpdateError(alpacahttp::util::ErrorCode::DRIVER_ERROR,
                                      "Update check failed: Could not resolve host: apt.example");
        }
        if (url.find("notes") != std::string::npos) {
            if (notes.empty()) {
                throw SoftwareUpdateError(alpacahttp::util::ErrorCode::DRIVER_ERROR,
                                          "Update check failed: the repository answered HTTP 404 for " + url);
            }
            return notes;
        }
        return index;
    }
    // Runs inside start_installer(), while install() has its in-flight flag set.
    std::function<void()> on_start;
    void start_installer() override {
        ++starts;
        if (on_start) on_start();
        if (start_throws) {
            throw SoftwareUpdateError(alpacahttp::util::ErrorCode::DRIVER_ERROR,
                                      "Update install failed: could not start unit: Access denied");
        }
        state.state = "running";
        state.detail = "ActiveState=activating SubState=start";
    }
    InstallerState installer_state() override { return state; }

    // Channel seam: the host's channel, the switches asked for, and the
    // state the channel helper reports. A switch starts "running" and does
    // not change `channel` (the test finishes it by hand).
    alpacahttp::util::UpdateChannel channel = alpacahttp::util::UpdateChannel::Stable;
    std::vector<alpacahttp::util::UpdateChannel> switches;
    bool switch_throws = false;
    InstallerState channel_state;
    alpacahttp::util::UpdateChannel read_channel() override { return channel; }
    void start_channel_switch(alpacahttp::util::UpdateChannel requested) override {
        if (switch_throws) {
            throw SoftwareUpdateError(alpacahttp::util::ErrorCode::DRIVER_ERROR,
                                      "Channel switch failed: could not start unit: Access denied");
        }
        switches.push_back(requested);
        channel_state.state = "running";
    }
    // Runs inside channel_switch_state(), the last thing install() reads from the system.
    std::function<void()> on_channel_switch_state;
    InstallerState channel_switch_state() override {
        if (on_channel_switch_state) on_channel_switch_state();
        return channel_state;
    }
};

// A fake libcurl and a fake systemd behind SoftwareUpdateSystemCalls (issue #2897), so the system backend itself
// runs in a case without the network or the system bus. One fake at a time: the table's functions are plain C
// function pointers, so they reach the fake through `current`, which the constructor sets.
//
// The harsher side (decision 0015 rule 4):
// - libcurl: a URL whose scheme CURLOPT_PROTOCOLS_STR does not list fails with CURLE_UNSUPPORTED_PROTOCOL, as in
//   libcurl; a URL no response is set for fails to resolve; the body reaches the write callback in two pieces, and
//   a callback that takes fewer bytes, or no callback at all, fails the transfer with CURLE_WRITE_ERROR; a body past
//   CURLOPT_MAXFILESIZE_LARGE fails with CURLE_FILESIZE_EXCEEDED; the response code reads 0 until a transfer ends.
//   An unknown handle is CURLE_BAD_FUNCTION_ARGUMENT.
// - systemd: LoadUnit answers any name with the unit's object path (LoadState not-found for a unit it does not
//   know, as systemd does); StartUnit of an unknown unit is NoSuchUnit, and its mode must be "replace"; another
//   destination, object, interface, method or signature fails; a property read must ask for the property's own
//   type; a read of a reply in another type, or a second read, is -ENXIO. Every error is heap-allocated
//   (sd_bus_error_set), so a caller that does not free it leaks under ASan, and every handle, bus and message
//   reference is counted (live()).
// - Single-threaded; never blocks.
//
// KNOWN PARITY GAPS (prefer closing one to listing it): no redirects, timeouts or TLS; a started unit keeps its
// job queued until the case changes the unit; polkit is not modelled (a refusal is scripted with start_error).
class FakeSoftwareUpdateSystem {
public:
    struct Response {
        CURLcode result = CURLE_OK;
        long code = 200;
        std::string body;
        long verify_result = 0;  // CURLINFO_SSL_VERIFYRESULT: 0, or the OpenSSL error of a refused certificate
    };
    struct Unit {
        std::string load_state = "loaded";
        std::string active = "inactive";
        std::string sub = "dead";
        std::string result = "success";
        std::uint32_t job = 0;
    };
    // What the backend set on the last handle it performed.
    struct Request {
        std::map<CURLoption, long> longs;
        std::map<CURLoption, std::string> strings;
        std::map<CURLoption, curl_off_t> sizes;
    };

    // libcurl
    bool init_fails = false;
    std::map<std::string, Response> responses;  // by URL
    std::vector<std::string> fetched;           // every URL performed, in order
    Request last_request;
    // systemd
    int open_result = 0;  // < 0: sd_bus_open_system fails with it
    std::map<std::string, Unit> units;
    std::string start_error;               // a D-Bus error name: the next StartUnit fails with it
    std::string load_error;                // the next LoadUnit fails with it
    bool load_reply_without_path = false;  // the next LoadUnit reply carries a string, not an object path
    bool job_property_fails = false;
    std::vector<std::string> started;  // every unit StartUnit started, in order

    FakeSoftwareUpdateSystem() {
        EXPECT(current == nullptr);
        current = this;
    }
    ~FakeSoftwareUpdateSystem() { current = nullptr; }
    FakeSoftwareUpdateSystem(const FakeSoftwareUpdateSystem&) = delete;
    FakeSoftwareUpdateSystem& operator=(const FakeSoftwareUpdateSystem&) = delete;

    static const alpacahttp::util::SoftwareUpdateSystemCalls& calls() {
        static const alpacahttp::util::SoftwareUpdateSystemCalls table{
            &curl_init, &curl_setopt, &curl_perform,     &curl_getinfo,   &curl_cleanup, &bus_open_system,
            &bus_unref, &bus_call,    &bus_get_property, &bus_get_string, &message_read, &message_unref,
        };
        return table;
    }

    // Handles, buses and messages not yet released.
    std::size_t live() const { return handles_.size() + buses_.size() + messages_.size(); }

    static std::string unit_path(const std::string& name) {
        std::string path = "/org/freedesktop/systemd1/unit/";
        static constexpr char kHex[] = "0123456789abcdef";
        for (const char c : name) {
            const auto b = static_cast<unsigned char>(c);
            if (std::isalnum(b)) {
                path += c;
            } else {
                path += '_';
                path += kHex[b >> 4];
                path += kHex[b & 0x0f];
            }
        }
        return path;
    }

private:
    struct Handle {
        curl_write_callback write = nullptr;
        void* data = nullptr;
        long code = 0;
        long verify_result = 0;
        Request request;
    };
    struct Message {
        std::string type;  // "o", "s" or "(uo)"
        std::string text;
        std::uint32_t number = 0;
        bool read = false;
    };

    static inline FakeSoftwareUpdateSystem* current = nullptr;
    std::map<CURL*, std::unique_ptr<Handle>> handles_;
    std::set<sd_bus*> buses_;
    std::map<sd_bus_message*, std::unique_ptr<Message>> messages_;
    std::map<std::string, std::string> paths_;  // unit object path -> unit name, as LoadUnit handed them out
    std::uint32_t next_job_ = 1;
    int next_token_ = 1;

    static FakeSoftwareUpdateSystem& fake() {
        EXPECT(current != nullptr);
        return *current;
    }
    // An opaque, never dereferenced pointer for a new handle or bus.
    template <typename T>
    T* token() {
        return reinterpret_cast<T*>(static_cast<std::uintptr_t>(0x1000 * next_token_++));
    }
    Handle* handle(CURL* h) {
        const auto it = handles_.find(h);
        return it == handles_.end() ? nullptr : it->second.get();
    }

    static CURL* curl_init() {
        auto& f = fake();
        if (f.init_fails) return nullptr;
        CURL* h = f.token<void>();
        f.handles_[h] = std::make_unique<Handle>();
        return h;
    }
    static CURLcode curl_setopt(CURL* h, CURLoption option, ...) {
        Handle* handle = fake().handle(h);
        if (handle == nullptr) return CURLE_BAD_FUNCTION_ARGUMENT;
        std::va_list args;
        va_start(args, option);
        CURLcode rc = CURLE_OK;
        if (option == CURLOPT_WRITEFUNCTION) {
            handle->write = va_arg(args, curl_write_callback);
        } else if (option == CURLOPT_WRITEDATA) {
            handle->data = va_arg(args, void*);
        } else if (option < CURLOPTTYPE_OBJECTPOINT) {
            handle->request.longs[option] = va_arg(args, long);
        } else if (option < CURLOPTTYPE_FUNCTIONPOINT) {
            const char* text = va_arg(args, const char*);
            handle->request.strings[option] = text != nullptr ? text : "";
        } else if (option >= CURLOPTTYPE_OFF_T && option < CURLOPTTYPE_BLOB) {
            handle->request.sizes[option] = va_arg(args, curl_off_t);
        } else {
            rc = CURLE_UNKNOWN_OPTION;
        }
        va_end(args);
        return rc;
    }
    static CURLcode curl_perform(CURL* h) {
        auto& f = fake();
        Handle* handle = f.handle(h);
        if (handle == nullptr) return CURLE_BAD_FUNCTION_ARGUMENT;
        f.last_request = handle->request;
        const std::string url = handle->request.strings[CURLOPT_URL];
        const auto scheme_end = url.find("://");
        if (scheme_end == std::string::npos) return CURLE_URL_MALFORMAT;
        const auto allowed = handle->request.strings.find(CURLOPT_PROTOCOLS_STR);
        if (allowed != handle->request.strings.end() &&
            ("," + allowed->second + ",").find("," + url.substr(0, scheme_end) + ",") == std::string::npos) {
            return CURLE_UNSUPPORTED_PROTOCOL;
        }
        f.fetched.push_back(url);
        const auto it = f.responses.find(url);
        if (it == f.responses.end()) return CURLE_COULDNT_RESOLVE_HOST;
        const Response& response = it->second;
        handle->verify_result = response.verify_result;
        if (response.result != CURLE_OK) return response.result;
        const auto cap = handle->request.sizes.find(CURLOPT_MAXFILESIZE_LARGE);
        if (cap != handle->request.sizes.end() && static_cast<curl_off_t>(response.body.size()) > cap->second) {
            return CURLE_FILESIZE_EXCEEDED;
        }
        const std::size_t half = response.body.size() / 2;
        for (std::string piece : {response.body.substr(0, half), response.body.substr(half)}) {
            if (piece.empty()) continue;
            if (handle->write == nullptr ||
                handle->write(piece.data(), 1, piece.size(), handle->data) != piece.size()) {
                return CURLE_WRITE_ERROR;
            }
        }
        handle->code = response.code;
        return CURLE_OK;
    }
    static CURLcode curl_getinfo(CURL* h, CURLINFO info, ...) {
        Handle* handle = fake().handle(h);
        if (handle == nullptr || (info != CURLINFO_RESPONSE_CODE && info != CURLINFO_SSL_VERIFYRESULT)) {
            return CURLE_BAD_FUNCTION_ARGUMENT;
        }
        std::va_list args;
        va_start(args, info);
        *va_arg(args, long*) = info == CURLINFO_RESPONSE_CODE ? handle->code : handle->verify_result;
        va_end(args);
        return CURLE_OK;
    }
    static void curl_cleanup(CURL* h) { EXPECT(fake().handles_.erase(h) == 1); }

    static int bus_open_system(sd_bus** bus) {
        auto& f = fake();
        if (f.open_result < 0) return f.open_result;
        *bus = f.token<sd_bus>();
        f.buses_.insert(*bus);
        return 1;
    }
    static sd_bus* bus_unref(sd_bus* bus) {
        EXPECT(fake().buses_.erase(bus) == 1);
        return nullptr;
    }
    sd_bus_message* reply(std::string type, std::string text, std::uint32_t number = 0) {
        auto message = std::make_unique<Message>();
        message->type = std::move(type);
        message->text = std::move(text);
        message->number = number;
        auto* m = reinterpret_cast<sd_bus_message*>(message.get());
        messages_[m] = std::move(message);
        return m;
    }
    static int bus_call(sd_bus* bus, const char* destination, const char* path, const char* interface,
                        const char* member, sd_bus_error* error, sd_bus_message** out, const char* types, ...) {
        auto& f = fake();
        EXPECT(f.buses_.count(bus) == 1);
        if (std::string_view(destination) != "org.freedesktop.systemd1" ||
            std::string_view(path) != "/org/freedesktop/systemd1") {
            return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_OBJECT, "Unknown object");
        }
        if (std::string_view(interface) != "org.freedesktop.systemd1.Manager") {
            return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_INTERFACE, "Unknown interface");
        }
        const std::string_view method(member);
        const std::string_view signature(types);
        if ((method == "LoadUnit" && signature != "s") || (method == "StartUnit" && signature != "ss")) {
            return sd_bus_error_set(error, SD_BUS_ERROR_INVALID_ARGS, "Invalid arguments");
        }
        std::va_list args;
        va_start(args, types);
        const std::string name = method == "LoadUnit" || method == "StartUnit" ? va_arg(args, const char*) : "";
        const std::string mode = method == "StartUnit" ? va_arg(args, const char*) : "";
        va_end(args);
        std::string fail;
        if (method == "LoadUnit") {
            std::swap(fail, f.load_error);
            if (!fail.empty()) return sd_bus_error_set(error, fail.c_str(), ("Cannot load " + name).c_str());
            f.paths_[unit_path(name)] = name;
            *out = f.load_reply_without_path ? f.reply("s", name) : f.reply("o", unit_path(name));
            f.load_reply_without_path = false;
            return 1;
        }
        if (method == "StartUnit") {
            std::swap(fail, f.start_error);
            if (!fail.empty()) return sd_bus_error_set(error, fail.c_str(), ("Refused to start " + name).c_str());
            if (mode != "replace") return sd_bus_error_set(error, SD_BUS_ERROR_INVALID_ARGS, "Unknown job mode");
            const auto unit = f.units.find(name);
            if (unit == f.units.end()) {
                return sd_bus_error_set(error, "org.freedesktop.systemd1.NoSuchUnit",
                                        ("Unit " + name + " not found.").c_str());
            }
            unit->second.job = f.next_job_++;
            f.started.push_back(name);
            *out = f.reply("o", "/org/freedesktop/systemd1/job/" + std::to_string(unit->second.job));
            return 1;
        }
        return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_METHOD, "Unknown method");
    }
    // The unit an object path names, with the defaults systemd reports for a unit file that does not exist.
    const Unit* unit_at(const char* path, Unit& not_found) const {
        const auto name = paths_.find(path);
        if (name == paths_.end()) return nullptr;
        const auto unit = units.find(name->second);
        if (unit != units.end()) return &unit->second;
        not_found = Unit{};
        not_found.load_state = "not-found";
        not_found.result = "";
        return &not_found;
    }
    static int bus_get_property(sd_bus* bus, const char* destination, const char* path, const char* interface,
                                const char* member, sd_bus_error* error, sd_bus_message** out, const char* type) {
        auto& f = fake();
        EXPECT(f.buses_.count(bus) == 1);
        Unit not_found;
        const Unit* unit =
            std::string_view(destination) == "org.freedesktop.systemd1" ? f.unit_at(path, not_found) : nullptr;
        if (unit == nullptr) return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_OBJECT, "Unknown object");
        if (std::string_view(interface) != "org.freedesktop.systemd1.Unit" || std::string_view(member) != "Job") {
            return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_PROPERTY, "Unknown property");
        }
        if (std::string_view(type) != "(uo)") {
            return sd_bus_error_set(error, SD_BUS_ERROR_INVALID_SIGNATURE, "Property type mismatch");
        }
        if (f.job_property_fails) return sd_bus_error_set(error, SD_BUS_ERROR_ACCESS_DENIED, "Access denied");
        *out = f.reply("(uo)", unit->job != 0 ? "/org/freedesktop/systemd1/job/" + std::to_string(unit->job) : "/",
                       unit->job);
        return 1;
    }
    static int bus_get_string(sd_bus* bus, const char* destination, const char* path, const char* interface,
                              const char* member, sd_bus_error* error, char** value) {
        auto& f = fake();
        EXPECT(f.buses_.count(bus) == 1);
        Unit not_found;
        const Unit* unit =
            std::string_view(destination) == "org.freedesktop.systemd1" ? f.unit_at(path, not_found) : nullptr;
        if (unit == nullptr) return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_OBJECT, "Unknown object");
        const std::string_view iface(interface);
        const std::string_view name(member);
        const std::string* text = nullptr;
        if (iface == "org.freedesktop.systemd1.Unit") {
            text = name == "LoadState"     ? &unit->load_state
                   : name == "ActiveState" ? &unit->active
                   : name == "SubState"    ? &unit->sub
                                           : nullptr;
        } else if (iface == "org.freedesktop.systemd1.Service" && name == "Result" && unit->load_state == "loaded") {
            text = &unit->result;
        }
        if (text == nullptr) return sd_bus_error_set(error, SD_BUS_ERROR_UNKNOWN_PROPERTY, "Unknown property");
        *value = ::strdup(text->c_str());
        return 1;
    }
    static int message_read(sd_bus_message* m, const char* types, ...) {
        auto& f = fake();
        const auto it = f.messages_.find(m);
        EXPECT(it != f.messages_.end());
        Message& message = *it->second;
        if (message.read || message.type != types) return -ENXIO;
        std::va_list args;
        va_start(args, types);
        if (message.type == "(uo)") *va_arg(args, std::uint32_t*) = message.number;
        *va_arg(args, const char**) = message.text.c_str();
        va_end(args);
        message.read = true;
        return 1;
    }
    static sd_bus_message* message_unref(sd_bus_message* m) {
        EXPECT(fake().messages_.erase(m) == 1);
        return nullptr;
    }
};

// An sd_bus_error a case owns, freed at scope end.
struct BusErrorForTest {
    sd_bus_error err = SD_BUS_ERROR_NULL;
    BusErrorForTest() = default;
    BusErrorForTest(const BusErrorForTest&) = delete;
    BusErrorForTest& operator=(const BusErrorForTest&) = delete;
    ~BusErrorForTest() { sd_bus_error_free(&err); }
    std::string name() const { return err.name != nullptr ? err.name : ""; }
};

// The index the live repository served on 2026-09-27, with the dbgsym stanza
// that must never be mistaken for the package itself.
const char* kLiveIndex =
    "Package: alpacabridge\n"
    "Version: 4.1.0\n"
    "Architecture: arm64\n"
    "Maintainer: OpenAstro <support@openastro.net>\n"
    "Depends: libc6 (>= 2.34), adduser\n"
    "Filename: pool/main/alpacabride/alpacabridge_4.1.0_arm64.deb\n"
    "Size: 16113008\n"
    "Description: ASCOM Alpaca HTTP server for astronomical devices\n"
    " AlpacaBridge provides an ASCOM Alpaca-compatible HTTP server\n"
    " .\n"
    " Includes bundled vendor SDKs.\n"
    "\n"
    "Package: alpacabridge-dbgsym\n"
    "Version: 9.9.9\n"
    "Architecture: arm64\n"
    "Filename: pool/main/alpacabride/alpacabridge-dbgsym_4.1.0_arm64.deb\n"
    "\n";

std::string status_state(const nlohmann::json& status) { return status["Installer"]["State"].get<std::string>(); }

alpacahttp::util::SoftwareUpdateSettings settings(const std::string& installed, const std::string& packages_url,
                                                  const std::string& notes_template = "",
                                                  const std::string& release_template = "") {
    return {installed, packages_url, "alpacabridge", notes_template, release_template};
}

}  // namespace

int main() {
    std::cout << "Testing software update helpers...\n";

    // --- compare_debian_versions: pinned against `dpkg --compare-versions`
    // on Debian 13 (each row was checked with the real tool).
    {
        struct Row {
            const char* a;
            const char* b;
            int expected;  // sign of compare(a, b)
        };
        const Row rows[] = {
            {"4.1.0", "4.2.0", -1},
            {"4.1.0", "4.10.0", -1},  // numeric, not lexical
            {"4.1.0", "4.1.0", 0},
            {"4.1.0~rc1", "4.1.0", -1},  // tilde sorts before the end of string
            {"4.1.0", "4.1.0-1", -1},    // a revision sorts after none
            {"4.1.0-1", "4.1.0-2", -1},
            {"1.0a", "1.0", 1},   // a letter sorts after the end
            {"1:1.0", "2.0", 1},  // epoch wins
            {"4.1.0+git1", "4.1.0", 1},
            {"4.1.0~beta", "4.1.0~alpha", 1},
            {"4.1.0-1~bpo", "4.1.0-1", -1},
            {"1.0.0", "1.0", 1},
            {"1a", "1b", -1},
            {"1.0-a", "1.0-1", 1},     // letters before digits in a non-digit run (a > end)
            {"4.01.0", "4.1.0", 0},    // leading zeros are ignored
            {" 4.1.0\n", "4.1.0", 0},  // surrounding whitespace is ignored
        };
        for (const auto& row : rows) {
            const int forward = compare_debian_versions(row.a, row.b);
            const int backward = compare_debian_versions(row.b, row.a);
            const int sign = forward < 0 ? -1 : (forward > 0 ? 1 : 0);
            const int back_sign = backward < 0 ? -1 : (backward > 0 ? 1 : 0);
            if (sign != row.expected || back_sign != -row.expected) {
                std::cerr << "compare(" << row.a << ", " << row.b << ") = " << forward << ", reverse " << backward
                          << ", expected sign " << row.expected << "\n";
            }
            EXPECT(sign == row.expected);
            EXPECT(back_sign == -row.expected);
        }
    }

    // --- find_package_version
    {
        const auto v = find_package_version(kLiveIndex, "alpacabridge");
        EXPECT(v.has_value());
        EXPECT(*v == "4.1.0");
        // The dbgsym stanza carries a higher number and must not match.
        EXPECT(!find_package_version(kLiveIndex, "alpacabridge-dbg").has_value());
        EXPECT(find_package_version(kLiveIndex, "alpacabridge-dbgsym").value_or("") == "9.9.9");
        EXPECT(!find_package_version("", "alpacabridge").has_value());
        EXPECT(!find_package_version("Package: other\nVersion: 1.0\n", "alpacabridge").has_value());
        // Several stanzas for one package (a repository keeping old
        // versions): the newest wins regardless of order.
        const std::string several =
            "Package: alpacabridge\nVersion: 4.2.0\n\nPackage: alpacabridge\nVersion: 4.10.0\n\n"
            "Package: alpacabridge\nVersion: 4.9.1\n";
        EXPECT(find_package_version(several, "alpacabridge").value_or("") == "4.10.0");
        // CRLF line endings and a missing trailing newline both parse.
        EXPECT(find_package_version("Package: alpacabridge\r\nVersion: 4.3.0\r\n", "alpacabridge").value_or("") ==
               "4.3.0");
        EXPECT(find_package_version("Package: alpacabridge\nVersion: 4.3.1", "alpacabridge").value_or("") == "4.3.1");
        // A stanza without a Version field contributes nothing.
        EXPECT(!find_package_version("Package: alpacabridge\nArchitecture: arm64\n", "alpacabridge").has_value());
    }

    // --- manager: status before any check
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = kLiveIndex;
        SoftwareUpdateManager manager(settings("4.1.0", "https://apt.example/Packages"), std::move(backend));

        const auto status = manager.status();
        EXPECT(status["InstalledVersion"] == "4.1.0");
        EXPECT(status["LatestVersion"].is_null());
        EXPECT(status["UpdateAvailable"] == false);
        EXPECT(status["CheckedAt"].is_null());
        EXPECT(status["CheckError"].is_null());
        EXPECT(status["PackagesUrl"] == "https://apt.example/Packages");
        EXPECT(status_state(status) == "idle");
        EXPECT(fake->last_url.empty());  // status never fetches

        // Install before any check is refused without touching the backend.
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        }
        EXPECT(threw);
        EXPECT(fake->starts == 0);
    }

    // --- manager: check finds the same version -> up to date, install refused
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = kLiveIndex;
        SoftwareUpdateManager manager(settings("4.1.0", "https://apt.example/Packages"), std::move(backend));

        const auto status = manager.check();
        EXPECT(fake->last_url == "https://apt.example/Packages");
        EXPECT(status["LatestVersion"] == "4.1.0");
        EXPECT(status["UpdateAvailable"] == false);
        EXPECT(status["CheckedAt"].is_number_integer());
        EXPECT(status["CheckError"].is_null());

        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        }
        EXPECT(threw);
        EXPECT(fake->starts == 0);
    }

    // --- manager: a dev build newer than the repository is "up to date" too
    {
        auto backend = std::make_unique<FakeBackend>();
        backend->index = kLiveIndex;
        SoftwareUpdateManager manager(settings("4.2.0", "u"), std::move(backend));
        const auto status = manager.check();
        EXPECT(status["LatestVersion"] == "4.1.0");
        EXPECT(status["UpdateAvailable"] == false);
    }

    // --- manager: newer version -> available, install starts the helper once
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));

        const auto checked = manager.check();
        EXPECT(checked["LatestVersion"] == "4.2.0");
        EXPECT(checked["UpdateAvailable"] == true);

        const auto installed = manager.install(kIdleRig);
        EXPECT(fake->starts == 1);
        EXPECT(status_state(installed) == "running");
        EXPECT(installed["Installer"]["Detail"].get<std::string>().find("activating") != std::string::npos);

        // A second install while the helper runs is refused, not restarted.
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        }
        EXPECT(threw);
        EXPECT(fake->starts == 1);

        // After the run the status carries the helper's transcript.
        fake->state.state = "succeeded";
        fake->state.log = "=== RESULT: success\n";
        const auto after = manager.status();
        EXPECT(status_state(after) == "succeeded");
        EXPECT(after["Installer"]["Log"] == "=== RESULT: success\n");
    }

    // --- manager: the helper unit is missing (source build) -> NOT_IMPLEMENTED
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->state.state = "unavailable";
        fake->state.detail = "alpacabridge-update.service is not installed on this host";
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        manager.check();
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::NOT_IMPLEMENTED);
            EXPECT(std::string(e.what()).find("not installed on this host") != std::string::npos);
        }
        EXPECT(threw);
        EXPECT(fake->starts == 0);
    }

    // --- manager: the backend cannot start the unit -> its error propagates
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->start_throws = true;
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        manager.check();
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::DRIVER_ERROR);
            EXPECT(std::string(e.what()).find("Access denied") != std::string::npos);
        }
        EXPECT(threw);
        EXPECT(fake->starts == 1);
    }

    // --- manager: a failed fetch throws AND is recorded as CheckError; a
    // later successful check clears it and a prior result never lingers.
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->fetch_throws = true;
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        bool threw = false;
        try {
            manager.check();
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::DRIVER_ERROR);
        }
        EXPECT(threw);
        auto status = manager.status();
        EXPECT(status["CheckError"].is_string());
        EXPECT(status["CheckError"].get<std::string>().find("Could not resolve host") != std::string::npos);
        EXPECT(status["CheckedAt"].is_number_integer());
        EXPECT(status["LatestVersion"].is_null());
        EXPECT(status["UpdateAvailable"] == false);

        // Install is still refused: no successful check has happened.
        threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        }
        EXPECT(threw);

        fake->fetch_throws = false;
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        status = manager.check();
        EXPECT(status["CheckError"].is_null());
        EXPECT(status["UpdateAvailable"] == true);
    }

    // --- manager: an index without the package is a failed check
    {
        auto backend = std::make_unique<FakeBackend>();
        backend->index = "Package: something-else\nVersion: 1.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", "https://apt.example/Packages"), std::move(backend));
        bool threw = false;
        try {
            manager.check();
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(std::string(e.what()).find("no 'alpacabridge' package listed") != std::string::npos);
        }
        EXPECT(threw);
        EXPECT(manager.status()["CheckError"].is_string());
    }

    // --- expand_version_template
    {
        using alpacahttp::util::expand_version_template;
        EXPECT(expand_version_template("https://x/v{version}/docs/releases/{version}.md", "4.2.0") ==
               "https://x/v4.2.0/docs/releases/4.2.0.md");
        EXPECT(expand_version_template("no placeholder", "4.2.0") == "no placeholder");
        EXPECT(expand_version_template("", "4.2.0").empty());
        EXPECT(expand_version_template(alpacahttp::util::kDefaultReleaseNotesUrl, "4.1.0") ==
               "https://raw.githubusercontent.com/open-astro/AlpacaBridge/v4.1.0/docs/releases/4.1.0.md");
        EXPECT(expand_version_template(alpacahttp::util::kDefaultReleaseUrl, "4.1.0") ==
               "https://github.com/open-astro/AlpacaBridge/releases/tag/v4.1.0");
        // A beta is X.Y.Z~betaN in the apt index but tagged vX.Y.Z-beta.N with
        // notes in docs/releases/X.Y.Z-beta.N.md (scripts/release_tag.py).
        EXPECT(expand_version_template(alpacahttp::util::kDefaultReleaseNotesUrl, "5.0.0~beta2") ==
               "https://raw.githubusercontent.com/open-astro/AlpacaBridge/v5.0.0-beta.2/docs/releases/5.0.0-beta.2.md");
        EXPECT(expand_version_template(alpacahttp::util::kDefaultReleaseUrl, "5.0.0~beta2") ==
               "https://github.com/open-astro/AlpacaBridge/releases/tag/v5.0.0-beta.2");
        EXPECT(expand_version_template("{version}", "5.0.0~beta10") == "5.0.0-beta.10");
        // Anything that is not the beta spelling passes through untouched.
        EXPECT(expand_version_template("{version}", "5.0.0~rc1") == "5.0.0~rc1");
        EXPECT(expand_version_template("{version}", "5.0.0~beta") == "5.0.0~beta");
        // scripts/release_tag_cases.txt pins this mapping and release_tag.py's
        // inverse to the same pairs: "<tag> <VERSION>" per line, '#' comments.
        {
            const std::filesystem::path cases =
                std::filesystem::path(ALPACAHTTP_REPO_ROOT) / "scripts" / "release_tag_cases.txt";
            std::ifstream in(cases);
            EXPECT(in.is_open());
            int pairs = 0;
            std::string line;
            while (std::getline(in, line)) {
                // Same rule as release_tag.py's read_cases(): a '#' starts a
                // comment (whole line or trailing), blanks are skipped, and
                // every other line holds exactly two fields.
                line = line.substr(0, line.find('#'));
                std::istringstream fields(line);
                std::string tag, version, extra;
                if (!(fields >> tag)) continue;
                EXPECT(static_cast<bool>(fields >> version));
                EXPECT(!(fields >> extra));
                EXPECT(expand_version_template("v{version}", version) == tag);
                ++pairs;
            }
            EXPECT(pairs >= 2);
        }
    }

    // --- release notes: fetched only when an update is available, from the
    // expanded template, and carried with both links in the status
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->notes = "# AlpacaBridge 4.2.0\n\n- **Update from the web UI.**\n";
        SoftwareUpdateManager manager(settings("4.1.0", "https://apt.example/Packages",
                                               "https://notes.example/{version}.md", "https://rel.example/v{version}"),
                                      std::move(backend));

        // No notes before a check, and none fetched by status().
        auto status = manager.status();
        EXPECT(status["ReleaseNotes"].is_null());
        EXPECT(status["ReleaseNotesUrl"].is_null());
        EXPECT(status["ReleaseUrl"].is_null());
        EXPECT(fake->urls.empty());

        status = manager.check();
        EXPECT(fake->urls.size() == 2);
        EXPECT(fake->urls[0] == "https://apt.example/Packages");
        EXPECT(fake->urls[1] == "https://notes.example/4.2.0.md");
        EXPECT(status["UpdateAvailable"] == true);
        EXPECT(status["ReleaseNotes"] == "# AlpacaBridge 4.2.0\n\n- **Update from the web UI.**\n");
        EXPECT(status["ReleaseNotesUrl"] == "https://notes.example/4.2.0.md");
        EXPECT(status["ReleaseUrl"] == "https://rel.example/v4.2.0");
        // status() keeps answering from the cache without refetching.
        status = manager.status();
        EXPECT(status["ReleaseNotes"].is_string());
        EXPECT(fake->urls.size() == 2);
    }

    // --- release notes: up to date -> no notes fetch at all
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = kLiveIndex;
        fake->notes = "would be wrong to show";
        SoftwareUpdateManager manager(settings("4.1.0", "u", "https://notes.example/{version}.md", "r"),
                                      std::move(backend));
        const auto status = manager.check();
        EXPECT(fake->urls.size() == 1);
        EXPECT(status["ReleaseNotes"].is_null());
        EXPECT(status["ReleaseNotesUrl"].is_null());
        EXPECT(status["ReleaseUrl"].is_null());
    }

    // --- release notes: a failed notes fetch does not fail the check, and
    // the links still point the operator at the release page
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->notes.clear();  // 404
        SoftwareUpdateManager manager(
            settings("4.1.0", "u", "https://notes.example/{version}.md", "https://rel.example/v{version}"),
            std::move(backend));
        const auto status = manager.check();
        EXPECT(fake->urls.size() == 2);
        EXPECT(status["UpdateAvailable"] == true);
        EXPECT(status["CheckError"].is_null());
        EXPECT(status["ReleaseNotes"].is_null());
        EXPECT(status["ReleaseUrl"] == "https://rel.example/v4.2.0");
        // Install is still allowed: the notes are informational.
        manager.install(kIdleRig);
        EXPECT(fake->starts == 1);
    }

    // --- release notes: an empty template disables the fetch; oversized
    // notes are truncated with a marker
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->notes = "x";
        SoftwareUpdateManager manager(settings("4.1.0", "u", "", ""), std::move(backend));
        auto status = manager.check();
        EXPECT(fake->urls.size() == 1);
        EXPECT(status["ReleaseNotes"].is_null());
        EXPECT(status["ReleaseNotesUrl"].is_null());
        EXPECT(status["ReleaseUrl"].is_null());

        auto big_backend = std::make_unique<FakeBackend>();
        auto* big = big_backend.get();
        big->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        big->notes = std::string(SoftwareUpdateManager::kReleaseNotesMaxBytes + 1000, 'n');
        SoftwareUpdateManager big_manager(settings("4.1.0", "u", "https://notes.example/{version}.md", ""),
                                          std::move(big_backend));
        status = big_manager.check();
        const std::string notes = status["ReleaseNotes"].get<std::string>();
        EXPECT(notes.size() < SoftwareUpdateManager::kReleaseNotesMaxBytes + 100);
        EXPECT(notes.find("(notes truncated)") != std::string::npos);
    }

    // --- the transcript path is fixed, root-owned, and the same on both
    // sides (PR #745 review: a transcript in the daemon's own log directory
    // let the root helper follow a symlink the service user planted).
    {
        using alpacahttp::util::kUpdateLogPath;
        const std::string path = kUpdateLogPath;
        EXPECT(path.rfind("/var/log/alpacabridge-update/", 0) == 0);
        EXPECT(path.find("/var/log/AlpacaBridge/") == std::string::npos);

        const std::filesystem::path repo = ALPACAHTTP_REPO_ROOT;
        const auto read = [](const std::filesystem::path& p) {
            std::ifstream in(p);
            return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        };
        const std::string script = read(repo / "debian" / "alpacabridge-software-update");
        EXPECT(!script.empty());
        EXPECT(script.find("LOG=" + path + "\n") != std::string::npos);
        const std::string unit = read(repo / "debian" / "alpacabridge-update.service");
        EXPECT(!unit.empty());
        // The directory component must be the helper unit's own LogsDirectory=.
        const std::string dir = std::filesystem::path(path).parent_path().filename().string();
        EXPECT(unit.find("LogsDirectory=" + dir + "\n") != std::string::npos);
        // And the daemon's own unit must not claim it.
        const std::string daemon_unit = read(repo / "debian" / "alpacabridge.service");
        EXPECT(!daemon_unit.empty());
        EXPECT(daemon_unit.find("LogsDirectory=" + dir + "\n") == std::string::npos);
    }

    // --- a failed check after a successful one keeps the last good answer:
    // UpdateAvailable stays true beside the CheckError, and install() still
    // goes ahead (the last good answer is still valid; the page shows both).
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        EXPECT(manager.check()["UpdateAvailable"] == true);
        fake->fetch_throws = true;
        bool threw = false;
        try {
            manager.check();
        } catch (const SoftwareUpdateError&) {
            threw = true;
        }
        EXPECT(threw);
        const auto status = manager.status();
        EXPECT(status["CheckError"].is_string());
        EXPECT(status["LatestVersion"] == "4.2.0");
        EXPECT(status["UpdateAvailable"] == true);
        manager.install(kIdleRig);
        EXPECT(fake->starts == 1);
    }

    {
        // case: a failed check is logged below WARNING
        using Core = alpacacore::logging::LogLevel;
        std::vector<std::pair<Core, std::string>> lines;
        alpacacore::logging::set_log_sink(
            [&lines](Core level, std::string_view, std::string_view message) { lines.emplace_back(level, message); });
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        SoftwareUpdateManager manager(settings("4.1.0", "u", "http://apt.example/notes"), std::move(backend));
        const auto fails = [&manager] {
            try {
                manager.check();
            } catch (const SoftwareUpdateError&) {
                return true;
            }
            return false;
        };
        fake->fetch_throws = true;
        EXPECT(fails());
        fake->fetch_throws = false;
        fake->index = "Package: other\nVersion: 4.2.0\n";
        EXPECT(fails());
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";  // and no release notes
        EXPECT(!fails());
        alpacacore::logging::set_log_sink(nullptr);
        for (const char* text :
             {"Could not resolve host", "no 'alpacabridge' package listed", "release notes for 4.2.0"}) {
            EXPECT(std::any_of(lines.begin(), lines.end(),
                               [text](const auto& line) { return line.second.find(text) != std::string::npos; }));
        }
        EXPECT(std::all_of(lines.begin(), lines.end(), [](const auto& line) { return line.first <= Core::Info; }));
    }

    // --- the check's fetches run outside the manager's mutex: a status()
    // poll from another thread returns while a fetch is still blocked.
    // Moving the fetch back under the lock makes this case hang until the
    // latch is released, and fail.
    {
        class BlockingBackend final : public SoftwareUpdateBackend {
        public:
            std::mutex m;
            std::condition_variable cv;
            bool release = false;
            bool blocked = false;
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override {
                std::unique_lock<std::mutex> lock(m);
                blocked = true;
                cv.notify_all();
                cv.wait(lock, [&] { return release; });
                return "Package: alpacabridge\nVersion: 4.2.0\n";
            }
            void start_installer() override {}
            InstallerState installer_state() override { return {}; }
            alpacahttp::util::UpdateChannel read_channel() override { return alpacahttp::util::UpdateChannel::Stable; }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override {}
            InstallerState channel_switch_state() override { return {}; }
        };
        auto backend = std::make_unique<BlockingBackend>();
        auto* blocking = backend.get();
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));

        std::thread checker([&] { manager.check(); });
        {
            std::unique_lock<std::mutex> lock(blocking->m);
            blocking->cv.wait(lock, [&] { return blocking->blocked; });
        }
        // The fetch is parked. status() must answer now, not after release.
        std::atomic<bool> status_returned{false};
        std::thread poller([&] {
            const auto status = manager.status();
            EXPECT(status["LatestVersion"].is_null());
            status_returned = true;
        });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!status_returned && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT(status_returned);
        {
            std::lock_guard<std::mutex> lock(blocking->m);
            blocking->release = true;
        }
        blocking->cv.notify_all();
        checker.join();
        poller.join();
        EXPECT(manager.status()["LatestVersion"] == "4.2.0");
    }

    // --- an empty packages_url disables the check: status says so, check()
    // is NOT_IMPLEMENTED, nothing is fetched and no CheckError is recorded.
    {
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", ""), std::move(backend));
        auto status = manager.status();
        EXPECT(status["CheckEnabled"] == false);
        bool threw = false;
        try {
            manager.check();
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::NOT_IMPLEMENTED);
            EXPECT(std::string(e.what()).find("turned off") != std::string::npos);
        }
        EXPECT(threw);
        EXPECT(fake->urls.empty());
        status = manager.status();
        EXPECT(status["CheckError"].is_null());
        EXPECT(status["CheckedAt"].is_null());
        EXPECT(status["UpdateAvailable"] == false);

        auto enabled = std::make_unique<FakeBackend>();
        enabled->index = kLiveIndex;
        SoftwareUpdateManager on(settings("4.1.0", "u"), std::move(enabled));
        EXPECT(on.status()["CheckEnabled"] == true);
    }

    // --- credentials in an operator's mirror URL never reach a client or the
    // log (issue #1765, decision 0007 rule 8): the userinfo part is removed
    // from PackagesUrl, the release links and every check error text.
    {
        // case: mirror credentials are removed from the status, the release links and the check errors
        using alpacahttp::util::redact_url_userinfo;
        EXPECT(redact_url_userinfo("https://user:secret@mirror.example/dists/Packages") ==
               "https://mirror.example/dists/Packages");
        EXPECT(redact_url_userinfo("https://secret@mirror.example:8443/x") == "https://mirror.example:8443/x");
        // Only the authority is userinfo: an '@' in the path or query stays.
        EXPECT(redact_url_userinfo("https://mirror.example/a@b?c=d@e") == "https://mirror.example/a@b?c=d@e");
        EXPECT(redact_url_userinfo("https://u:p@w@mirror.example/x") == "https://mirror.example/x");
        EXPECT(redact_url_userinfo("https://mirror.example/x") == "https://mirror.example/x");
        EXPECT(redact_url_userinfo("not a url") == "not a url");
        EXPECT(redact_url_userinfo("") == "");

        const std::string url = "https://user:secret@mirror.example/dists/Packages";
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: other\nVersion: 9.9.9\n";
        SoftwareUpdateManager manager(settings("4.1.0", url, "https://user:secret@mirror.example/notes/{version}.md",
                                               "https://user:secret@mirror.example/release/{version}"),
                                      std::move(backend));
        EXPECT(manager.status()["PackagesUrl"] == "https://mirror.example/dists/Packages");
        // The fetch itself still uses the credentials.
        bool threw = false;
        try {
            manager.check();
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(std::string(e.what()).find("secret") == std::string::npos);
        }
        EXPECT(threw);
        EXPECT(fake->last_url == url);
        EXPECT(manager.status().dump().find("secret") == std::string::npos);

        // A fetch failure whose backend text names the URL, then a check that
        // finds an update: the links in the status carry no credentials either.
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        fake->notes = "# notes";
        const auto ok = manager.check();
        EXPECT(ok["UpdateAvailable"] == true);
        EXPECT(ok["CheckInProgress"] == false);  // the check's own answer: it is finished
        EXPECT(ok["ReleaseUrl"] == "https://mirror.example/release/4.2.0");
        EXPECT(ok["ReleaseNotesUrl"] == "https://mirror.example/notes/4.2.0.md");
        EXPECT(ok.dump().find("secret") == std::string::npos);
    }

    // --- a check that arrives while another is fetching does not park its
    // caller (an HTTP worker) on the first one (issue #1765): it returns the
    // current status at once, with CheckInProgress set, and fetches nothing.
    {
        // case: a check that arrives while another is fetching returns at once with CheckInProgress
        class BlockingBackend final : public SoftwareUpdateBackend {
        public:
            std::mutex m;
            std::condition_variable cv;
            bool release = false;
            int fetches = 0;
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override {
                std::unique_lock<std::mutex> lock(m);
                ++fetches;
                cv.notify_all();
                cv.wait(lock, [&] { return release; });
                return "Package: alpacabridge\nVersion: 4.2.0\n";
            }
            void start_installer() override {}
            InstallerState installer_state() override { return {}; }
            alpacahttp::util::UpdateChannel read_channel() override { return alpacahttp::util::UpdateChannel::Stable; }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override {}
            InstallerState channel_switch_state() override { return {}; }
        };
        auto backend = std::make_unique<BlockingBackend>();
        auto* blocking = backend.get();
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        EXPECT(manager.status()["CheckInProgress"] == false);
        nlohmann::json first_result;
        std::thread first([&] { first_result = manager.check(); });
        {
            std::unique_lock<std::mutex> lock(blocking->m);
            blocking->cv.wait(lock, [&] { return blocking->fetches == 1; });
        }
        EXPECT(manager.status()["CheckInProgress"] == true);
        // Several more checks while the first is parked: each returns now.
        constexpr int kLate = 4;
        std::atomic<int> returned{0};
        std::vector<nlohmann::json> late(kLate);
        std::vector<std::thread> callers;
        for (int i = 0; i < kLate; ++i) {
            callers.emplace_back([&, i] {
                late[static_cast<std::size_t>(i)] = manager.check();
                ++returned;
            });
        }
        // Generous for a loaded CI runner: a parked caller never returns, so it still fails.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (returned < kLate && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT(returned == kLate);
        {
            std::lock_guard<std::mutex> lock(blocking->m);
            EXPECT(blocking->fetches == 1);
            blocking->release = true;
        }
        blocking->cv.notify_all();
        first.join();
        for (auto& t : callers) t.join();
        for (const auto& status : late) {
            EXPECT(status["CheckInProgress"] == true);
            EXPECT(status["LatestVersion"].is_null());
        }
        EXPECT(first_result["CheckInProgress"] == false);
        EXPECT(first_result["LatestVersion"] == "4.2.0");
        const auto after = manager.status();
        EXPECT(after["CheckInProgress"] == false);
        EXPECT(after["LatestVersion"] == "4.2.0");
    }

    // --- install() makes its sd-bus calls outside the mutex and refuses a
    // second install while the first is still starting: with the start
    // parked on a latch, status() answers and a concurrent install() throws
    // INVALID_OPERATION without a second start. Putting the start back under
    // the lock hangs the poll; dropping the in-flight flag doubles the start.
    {
        class BlockingInstallBackend final : public SoftwareUpdateBackend {
        public:
            std::mutex m;
            std::condition_variable cv;
            bool release = false;
            bool parked = false;
            int starts = 0;
            std::string fetch_url(const std::string&, std::chrono::milliseconds) override {
                return "Package: alpacabridge\nVersion: 4.2.0\n";
            }
            void start_installer() override {
                std::unique_lock<std::mutex> lock(m);
                ++starts;
                parked = true;
                cv.notify_all();
                cv.wait(lock, [&] { return release; });
                state.state = "running";
            }
            InstallerState installer_state() override {
                std::lock_guard<std::mutex> lock(m);
                return state;
            }
            alpacahttp::util::UpdateChannel read_channel() override { return alpacahttp::util::UpdateChannel::Stable; }
            void start_channel_switch(alpacahttp::util::UpdateChannel) override {}
            InstallerState channel_switch_state() override { return {}; }
            InstallerState state;
        };
        auto backend = std::make_unique<BlockingInstallBackend>();
        auto* blocking = backend.get();
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        EXPECT(manager.check()["UpdateAvailable"] == true);

        std::thread installer([&] { manager.install(kIdleRig); });
        {
            std::unique_lock<std::mutex> lock(blocking->m);
            blocking->cv.wait(lock, [&] { return blocking->parked; });
        }
        // The start is parked (state still idle). status() must answer now.
        std::atomic<bool> status_returned{false};
        std::thread poller([&] {
            const auto status = manager.status();
            EXPECT(status["UpdateAvailable"] == true);
            status_returned = true;
        });
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!status_returned && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT(status_returned);
        // A second install is refused by the in-flight flag, not started twice.
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = true;
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        }
        EXPECT(threw);
        {
            std::lock_guard<std::mutex> lock(blocking->m);
            EXPECT(blocking->starts == 1);
            blocking->release = true;
        }
        blocking->cv.notify_all();
        installer.join();
        poller.join();
        EXPECT(blocking->starts == 1);
        EXPECT(status_state(manager.status()) == "running");
    }

    // --- classify_installer_state: the durable-record contract, pure.
    {
        using alpacahttp::util::classify_installer_state;
        const std::string ok = "=== started\n=== RESULT: success 2026-09-30T00:00:00Z installed 4.2.0\n";
        const std::string bad = "=== started\n=== RESULT: failure 2026-09-30T00:00:00Z exit 100\n";
        const std::string both = bad + "=== started again\n=== RESULT: success\n";
        EXPECT(classify_installer_state("activating", "start", "", false, "").state == "running");
        EXPECT(classify_installer_state("active", "running", "", false, ok).state == "running");
        EXPECT(classify_installer_state("deactivating", "stop", "", false, "").state == "running");
        // A queued start job with the unit still inactive is running, and the
        // previous transcript's marker must not be reported as the result.
        const auto queued = classify_installer_state("inactive", "dead", "success", true, ok);
        EXPECT(queued.state == "running");
        EXPECT(queued.detail.find("Job=pending") != std::string::npos);
        EXPECT(classify_installer_state("failed", "failed", "exit-code", false, ok).state == "failed");
        EXPECT(classify_installer_state("inactive", "dead", "success", false, ok).state == "succeeded");
        EXPECT(classify_installer_state("inactive", "dead", "success", false, bad).state == "failed");
        EXPECT(classify_installer_state("inactive", "dead", "success", false, both).state == "succeeded");
        const auto killed = classify_installer_state("inactive", "dead", "success", false, "=== started\n");
        EXPECT(killed.state == "failed");
        EXPECT(killed.detail.find("no result recorded") != std::string::npos);
        const auto idle = classify_installer_state("inactive", "dead", "success", false, "");
        EXPECT(idle.state == "idle");
        EXPECT(idle.detail == "ActiveState=inactive SubState=dead Result=success");
        EXPECT(idle.log.empty());
        EXPECT(classify_installer_state("inactive", "dead", "success", false, ok).log == ok);
    }

    {
        // case: a finished channel switch reports the helper's result line as its detail
        using alpacahttp::util::classify_channel_switch_log;
        const auto failed = classify_channel_switch_log(
            "=== started\n=== RESULT: failure 2026-09-30T00:00:00Z apt-get update exit 100\n");
        EXPECT(failed.state == "failed");
        EXPECT(failed.detail == "failure 2026-09-30T00:00:00Z apt-get update exit 100");
        EXPECT(classify_channel_switch_log("").state == "idle");
    }

    // --- update channel (issue #1103) ---
    using alpacahttp::util::channel_apt_component;
    using alpacahttp::util::channel_name;
    using alpacahttp::util::channel_packages_url;
    using alpacahttp::util::channel_unit_name;
    using alpacahttp::util::kDefaultPackagesUrl;
    using alpacahttp::util::parse_channel;
    using alpacahttp::util::UpdateChannel;
    const std::filesystem::path repo_root = ALPACAHTTP_REPO_ROOT;
    const auto read_file = [](const std::filesystem::path& file) {
        std::ifstream in(file);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };

    {
        // case: polkit rule names the seven units by exact string and nothing else
        const std::string rules = read_file(repo_root / "debian" / "alpacabridge-update.polkit-rules");
        EXPECT(!rules.empty());
        EXPECT(rules.find("unit !== \"alpacabridge-update.service\"") != std::string::npos);
        for (const auto channel : {UpdateChannel::Stable, UpdateChannel::Beta}) {
            EXPECT(rules.find(std::string("unit !== \"") + channel_unit_name(channel) + "\"") != std::string::npos);
        }
        EXPECT(rules.find(std::string("unit !== \"") + alpacahttp::util::kSuiteInstallerUnit + "\"") !=
               std::string::npos);
        for (const char* unit : alpacahttp::util::kTailscaleUnits) {
            EXPECT(rules.find(std::string("unit !== \"") + unit + "\"") != std::string::npos);
        }
        EXPECT(rules.find("action.lookup(\"verb\") === \"start\"") != std::string::npos);
        // Exactly seven unit names appear in the code (comments excluded).
        std::string code;
        std::istringstream lines(rules);
        for (std::string line; std::getline(lines, line);) {
            if (line.rfind("//", 0) != 0) code += line + "\n";
        }
        // No prefix, regex or substring matching: string equality only.
        for (const char* forbidden : {"indexOf", "match(", "RegExp", "startsWith", "endsWith", "test(", "search("}) {
            EXPECT(code.find(forbidden) == std::string::npos);
        }
        const auto count = [&code](const std::string& needle) {
            std::size_t n = 0;
            for (std::size_t pos = 0; (pos = code.find(needle, pos)) != std::string::npos; ++pos) ++n;
            return n;
        };
        EXPECT(count("alpacabridge-") == 7);
        // YES for the start verb only: one YES, one verb read, and the YES is the start branch's body.
        EXPECT(count("polkit.Result.YES") == 1);
        EXPECT(count("action.lookup(\"verb\")") == 1);
        const std::string start_branch = "if (action.lookup(\"verb\") === \"start\") {";
        const auto branch = code.find(start_branch);
        EXPECT(branch != std::string::npos);
        const auto body = code.find_first_not_of(" \t\n", branch + start_branch.size());
        EXPECT(body != std::string::npos && code.compare(body, 25, "return polkit.Result.YES;") == 0);
    }

    {
        // case: channel helper refuses any argument but stable or beta before touching anything
        const std::string helper = (repo_root / "debian" / "alpacabridge-set-update-channel").string();
        const auto run = [&](const std::string& args) {
            // stderr goes to the null device: the usage message is expected.
            return std::system(("bash " + helper + " " + args + " >/dev/null 2>&1").c_str());
        };
        EXPECT(run("") != 0);
        EXPECT(run("bogus") != 0);
        EXPECT(run("beta stable") != 0);
        EXPECT(run("'beta;touch x'") != 0);
        EXPECT(run("Beta") != 0);
        EXPECT(run("../beta") != 0);
        const std::string text = read_file(helper);
        // The validation precedes the first write: the case statement comes
        // before the transcript is opened and before apt runs.
        const auto validated = text.find(std::string(channel_name(UpdateChannel::Stable)) + "|" +
                                         channel_name(UpdateChannel::Beta) + ") ;;");
        EXPECT(validated != std::string::npos);
        EXPECT(validated < text.find(": > \"$LOG\""));
        EXPECT(validated < text.find("apt-get update"));
        // Never edits openastro.list; both ends of the result marker exist.
        EXPECT(text.find("> /etc/apt/sources.list.d/openastro.list") == std::string::npos);
        EXPECT(text.find("=== RESULT: success") != std::string::npos);
        EXPECT(text.find("=== RESULT: failure") != std::string::npos);
        EXPECT(text.find("mktemp \"$DROPIN_DIR/") != std::string::npos);
        EXPECT(text.find("chmod 0644 \"$tmp\"") != std::string::npos);
        EXPECT(text.find("mv -f \"$tmp\" \"$DROPIN\"") != std::string::npos);
        EXPECT(text.find("rm -f \"$DROPIN\"") != std::string::npos);
        // A failing apt-get update is a failed switch: the exit status is
        // kept, the drop-in is put back, and the marker carries the status.
        const auto apt = text.find("apt-get update -o");
        EXPECT(apt != std::string::npos);
        const auto after_apt = text.substr(apt);
        EXPECT(after_apt.find("rc=$?") != std::string::npos);
        EXPECT(after_apt.find("if [ \"$rc\" -ne 0 ]") != std::string::npos);
        EXPECT(after_apt.find("=== RESULT: failure $(stamp) apt-get update exit $rc") != std::string::npos);
        EXPECT(after_apt.find("exit \"$rc\"") != std::string::npos);
        EXPECT(after_apt.find("mv -f \"$backup\" \"$DROPIN\"") != std::string::npos);
        EXPECT(after_apt.find("=== RESULT: failure") < after_apt.find("=== RESULT: success"));
    }

    {
        // case: the update fetch is https only, so a plain http URL is refused before any connection (#1741)
        // Falsified by: software_update.cpp fetch_url CURLOPT_PROTOCOLS_STR set back to "http,https" fails it
        // (curl then tries port 1 and reports "Couldn't connect to server" instead of "Unsupported protocol").
        alpacahttp::util::SystemSoftwareUpdateBackend backend("u.service", "", "", "");
        std::string what;
        try {
            backend.fetch_url("http://127.0.0.1:1/Packages", std::chrono::seconds(1));
        } catch (const SoftwareUpdateError& e) {
            what = e.what();
        }
        EXPECT(what.find("Unsupported protocol") != std::string::npos);
    }

    if (std::system("command -v bash >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1") == 0) {
        // case: a stop signal during the apt-get update puts the previous drop-in back and leaves no temp file
        // Falsified by: SystemSoftwareUpdateBackend::read_channel (software_update.cpp) always returning Beta fails
        // the Stable expectations; removing the trap from the helper also fails it (the beta drop-in stays behind,
        // the backup file stays, and no `killed by` line is written).
        namespace fs = std::filesystem;
        const TempDir temp("alpacabridge-channel-trap");
        const fs::path& dir = temp.path();
        fs::create_directories(dir / "bin");
        const std::string text = read_file((repo_root / "debian" / "alpacabridge-set-update-channel").string());
        const auto replace_line = [&](std::string body, const std::string& prefix, const std::string& value) {
            const auto at = body.find("\n" + prefix);
            EXPECT(at != std::string::npos);
            const auto end = body.find('\n', at + 1);
            return body.replace(at + 1, end - at - 1, prefix + value);
        };
        const fs::path dropin_dir = dir / "sources.list.d";
        const fs::path dropin = dropin_dir / "alpacabridge-beta.sources";
        const fs::path log = dir / "channel.log";
        const fs::path helper = dir / "helper.sh";
        std::ofstream(helper) << replace_line(replace_line(text, "DROPIN_DIR=", dropin_dir.string()),
                                              "LOG=", log.string());
        const auto stub = [&](const char* body) {
            std::ofstream(dir / "bin" / "apt-get") << "#!/bin/bash\n" << body << "\n";
            fs::permissions(dir / "bin" / "apt-get", fs::perms::owner_all);
        };
        const auto leftovers = [&] {
            int n = 0;
            for (const auto& e : fs::directory_iterator(dropin_dir)) {
                if (e.path().filename().string().rfind(".alpacabridge-beta.", 0) == 0) ++n;
            }
            return n;
        };
        const auto switch_to = [&](const char* channel, const char* previous, bool kill) {
            fs::remove_all(dropin_dir);
            fs::create_directories(dropin_dir);
            if (previous != nullptr) std::ofstream(dropin) << previous;
            // GNU timeout signals the whole process group, as systemd does for the unit.
            const std::string cmd = std::string("PATH=") + (dir / "bin").string() + ":$PATH " +
                                    (kill ? "timeout -s TERM 2 " : "") + "bash " + helper.string() + " " + channel +
                                    " >/dev/null 2>&1";
            const int status = std::system(cmd.c_str());
            return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        };
        const auto ends_with = [&](const std::string& tail) {
            const std::string t = read_file(log.string());
            const auto last = t.rfind("=== RESULT:");
            return last != std::string::npos && t.find(tail, last) != std::string::npos;
        };
        alpacahttp::util::SystemSoftwareUpdateBackend backend("alpacabridge-update.service", (dir / "u.log").string(),
                                                              dropin.string(), (dir / "c.log").string());
        const char* beta = channel_name(UpdateChannel::Beta);
        const char* stable = channel_name(UpdateChannel::Stable);
        const char* kBeta = "Types: deb\nURIs: https://beta.example.invalid\nComponents: beta\n";

        stub("sleep 30");
        EXPECT(switch_to(beta, nullptr, true) != 0);
        EXPECT(backend.read_channel() == UpdateChannel::Stable);
        EXPECT(!fs::exists(dropin));
        EXPECT(leftovers() == 0);
        EXPECT(ends_with("RESULT: failure"));
        EXPECT(ends_with("killed by SIGTERM"));

        EXPECT(switch_to(stable, kBeta, true) != 0);
        EXPECT(backend.read_channel() == UpdateChannel::Beta);
        EXPECT(read_file(dropin.string()) == kBeta);
        EXPECT(leftovers() == 0);
        EXPECT(ends_with("killed by SIGTERM"));

        EXPECT(switch_to(beta, kBeta, true) != 0);
        EXPECT(backend.read_channel() == UpdateChannel::Beta);
        EXPECT(read_file(dropin.string()) == kBeta);
        EXPECT(leftovers() == 0);
        EXPECT(ends_with("killed by SIGTERM"));

        // A finished switch keeps its result: the trap is gone once apt-get update has returned.
        stub("exit 0");
        EXPECT(switch_to(beta, nullptr, false) == 0);
        EXPECT(backend.read_channel() == UpdateChannel::Beta);
        EXPECT(fs::exists(dropin));
        EXPECT(leftovers() == 0);
        EXPECT(ends_with("RESULT: success"));
        EXPECT(switch_to(stable, kBeta, false) == 0);
        EXPECT(backend.read_channel() == UpdateChannel::Stable);
        EXPECT(!fs::exists(dropin));
        EXPECT(leftovers() == 0);
    }

    {
        // case: channel mapping ties the check URL, the apt component and the unit name
        EXPECT(parse_channel("stable") == UpdateChannel::Stable);
        EXPECT(parse_channel("beta") == UpdateChannel::Beta);
        EXPECT(!parse_channel("Beta").has_value());
        EXPECT(!parse_channel("stable.service").has_value());
        EXPECT(!parse_channel("").has_value());
        EXPECT(std::string(channel_name(UpdateChannel::Beta)) == "beta");
        EXPECT(channel_packages_url(UpdateChannel::Stable) == kDefaultPackagesUrl);
        for (const auto channel : {UpdateChannel::Stable, UpdateChannel::Beta}) {
            // Issue acceptance item 2: the check URL component and the apt
            // drop-in Components: are the same string, for each channel.
            const std::string component = channel_apt_component(channel);
            EXPECT(channel_packages_url(channel) ==
                   "https://apt.openastro.net/dists/trixie/" + component + "/binary-arm64/Packages");
            EXPECT(std::string(channel_unit_name(channel)) ==
                   std::string("alpacabridge-channel@") + channel_name(channel) + ".service");
        }
        EXPECT(std::string(channel_apt_component(UpdateChannel::Beta)) == "beta");
        EXPECT(std::string(channel_apt_component(UpdateChannel::Stable)) == "main");

        // The helper writes the Components: line for beta, and the paths it and
        // the unit use are the ones the daemon reads.
        const std::string helper = read_file(repo_root / "debian" / "alpacabridge-set-update-channel");
        EXPECT(!helper.empty());
        EXPECT(helper.find(std::string("Components: ") + channel_apt_component(UpdateChannel::Beta) + "\n") !=
               std::string::npos);
        EXPECT(helper.find(std::string("DROPIN=\"$DROPIN_DIR/") +
                           std::filesystem::path(alpacahttp::util::kChannelDropInPath).filename().string() + "\"\n") !=
               std::string::npos);
        EXPECT(helper.find(
                   "DROPIN_DIR=" + std::filesystem::path(alpacahttp::util::kChannelDropInPath).parent_path().string() +
                   "\n") != std::string::npos);
        EXPECT(helper.find(std::string("LOG=") + alpacahttp::util::kChannelLogPath + "\n") != std::string::npos);
        const std::string unit = read_file(repo_root / "debian" / "alpacabridge-channel@.service");
        EXPECT(unit.find("ExecStart=/usr/libexec/alpacabridge/set-update-channel %i\n") != std::string::npos);
        EXPECT(unit.find("Type=oneshot\n") != std::string::npos);
        EXPECT(unit.find("LogsDirectory=alpacabridge-update\n") != std::string::npos);
        EXPECT(unit.find("LogsDirectoryMode=0755\n") != std::string::npos);
        EXPECT(unit.find("PrivateTmp=true\n") != std::string::npos);
        EXPECT(unit.find("TimeoutStartSec=") != std::string::npos);
        EXPECT(unit.find("\n[Install]") == std::string::npos);
    }

    {
        // case: the check URL follows the channel unless update_packages_url overrides it
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 5.0.0~beta5\n";
        SoftwareUpdateManager manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(backend));
        auto status = manager.check();
        EXPECT(fake->last_url == channel_packages_url(UpdateChannel::Stable));
        EXPECT(status["Channel"] == "stable");
        EXPECT(status["ChannelOverridden"] == false);
        EXPECT(status["PackagesUrl"] == channel_packages_url(UpdateChannel::Stable));
        fake->channel = UpdateChannel::Beta;
        status = manager.check();
        EXPECT(fake->last_url == channel_packages_url(UpdateChannel::Beta));
        EXPECT(status["Channel"] == "beta");
        EXPECT(status["PackagesUrl"] == channel_packages_url(UpdateChannel::Beta));
        EXPECT(status["CheckEnabled"] == true);

        auto custom_backend = std::make_unique<FakeBackend>();
        auto* custom = custom_backend.get();
        custom->index = "Package: alpacabridge\nVersion: 5.0.0~beta5\n";
        custom->channel = UpdateChannel::Beta;
        SoftwareUpdateManager overridden(settings("5.0.0~beta4", "https://mirror.example/Packages"),
                                         std::move(custom_backend));
        status = overridden.check();
        EXPECT(custom->last_url == "https://mirror.example/Packages");
        EXPECT(status["ChannelOverridden"] == true);
        EXPECT(status["PackagesUrl"] == "https://mirror.example/Packages");

        // Empty still disables the check and is not an override.
        SoftwareUpdateManager disabled(settings("5.0.0~beta4", ""), std::make_unique<FakeBackend>());
        EXPECT(disabled.status()["CheckEnabled"] == false);
        EXPECT(disabled.status()["ChannelOverridden"] == false);
    }

    {
        // case: a check made for the other channel is not offered after a switch
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->channel = UpdateChannel::Beta;
        fake->index = "Package: alpacabridge\nVersion: 5.0.0~beta5\n";
        SoftwareUpdateManager manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(backend));
        EXPECT(manager.check()["UpdateAvailable"] == true);
        fake->channel = UpdateChannel::Stable;
        const auto status = manager.status();
        EXPECT(status["UpdateAvailable"] == false);
        EXPECT(status["LatestVersion"].is_null());
        EXPECT(status["ReleaseNotesUrl"].is_null());
        EXPECT(status["Channel"] == "stable");
        EXPECT(manager.status()["UpdateAvailable"] == false);
        bool threw = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            threw = e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION;
        }
        EXPECT(threw);
        EXPECT(fake->starts == 0);
    }

    {
        // case: set_channel starts the unit instance from the table and refuses while busy
        const auto expect_refused = [](SoftwareUpdateManager& manager, UpdateChannel channel, std::int32_t code) {
            try {
                manager.set_channel(channel);
            } catch (const SoftwareUpdateError& e) {
                return e.alpaca_error() == code;
            }
            return false;
        };
        const std::int32_t invalid_operation = alpacahttp::util::ErrorCode::INVALID_OPERATION;

        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        SoftwareUpdateManager manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(backend));
        auto status = manager.set_channel(UpdateChannel::Beta);
        EXPECT(fake->switches.size() == 1);
        EXPECT(fake->switches[0] == UpdateChannel::Beta);
        EXPECT(status["ChannelSwitch"]["State"] == "running");
        // A second switch, and an install, are refused while one is running.
        EXPECT(expect_refused(manager, UpdateChannel::Stable, invalid_operation));
        EXPECT(fake->switches.size() == 1);
        // Finished: another switch goes through, and the update installer is not refused by it.
        fake->channel_state.state = "succeeded";
        manager.set_channel(UpdateChannel::Stable);
        EXPECT(fake->switches.size() == 2);
        EXPECT(fake->switches[1] == UpdateChannel::Stable);

        // The update installer running refuses a switch.
        auto busy_backend = std::make_unique<FakeBackend>();
        busy_backend->state.state = "running";
        auto* busy = busy_backend.get();
        SoftwareUpdateManager busy_manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(busy_backend));
        EXPECT(expect_refused(busy_manager, UpdateChannel::Beta, invalid_operation));
        EXPECT(busy->switches.empty());

        // An explicit update_packages_url pins the channel.
        auto pinned_backend = std::make_unique<FakeBackend>();
        auto* pinned = pinned_backend.get();
        SoftwareUpdateManager pinned_manager(settings("5.0.0~beta4", "https://mirror.example/Packages"),
                                             std::move(pinned_backend));
        EXPECT(expect_refused(pinned_manager, UpdateChannel::Beta, invalid_operation));
        EXPECT(pinned->switches.empty());

        // No helper unit on this host: NOT_IMPLEMENTED, nothing started.
        auto missing_backend = std::make_unique<FakeBackend>();
        missing_backend->channel_state.state = "unavailable";
        auto* missing = missing_backend.get();
        SoftwareUpdateManager missing_manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(missing_backend));
        EXPECT(expect_refused(missing_manager, UpdateChannel::Beta, alpacahttp::util::ErrorCode::NOT_IMPLEMENTED));
        EXPECT(missing->switches.empty());

        // A refusal from systemd/polkit reaches the caller and does not wedge
        // the manager: the next switch is attempted.
        auto denied_backend = std::make_unique<FakeBackend>();
        auto* denied = denied_backend.get();
        denied->switch_throws = true;
        SoftwareUpdateManager denied_manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(denied_backend));
        EXPECT(expect_refused(denied_manager, UpdateChannel::Beta, alpacahttp::util::ErrorCode::DRIVER_ERROR));
        denied->switch_throws = false;
        denied_manager.set_channel(UpdateChannel::Beta);
        EXPECT(denied->switches.size() == 1);
    }

    {
        // case: an update installer run refuses nothing it did not before, but waits for a running switch
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 5.0.0\n";
        SoftwareUpdateManager manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(backend));
        manager.check();
        fake->channel_state.state = "running";
        bool refused = false;
        try {
            manager.install(kIdleRig);
        } catch (const SoftwareUpdateError& e) {
            refused = e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION;
        }
        EXPECT(refused);
        EXPECT(fake->starts == 0);
        fake->channel_state.state = "idle";
        manager.install(kIdleRig);
        EXPECT(fake->starts == 1);
    }

    {
        // case: an install is refused with the reason while the rig is busy and works once it is not
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        manager.check();
        std::string refusal;
        try {
            manager.install([] { return std::optional<std::string>("Test Mount is slewing."); });
        } catch (const SoftwareUpdateError& e) {
            EXPECT(e.alpaca_error() == alpacahttp::util::ErrorCode::INVALID_OPERATION);
            refusal = e.what();
        }
        EXPECT(refusal == "Test Mount is slewing.");
        EXPECT(fake->starts == 0);
        // The refusal left nothing behind that blocks the next try.
        EXPECT(status_state(manager.install(kIdleRig)) == "running");
        EXPECT(fake->starts == 1);
    }

    {
        // case: the rig is asked last, so work that starts while the system is read still refuses the install
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 4.2.0\n";
        SoftwareUpdateManager manager(settings("4.1.0", "u"), std::move(backend));
        manager.check();
        bool exposing = false;
        fake->on_channel_switch_state = [&] { exposing = true; };
        bool refused = false;
        try {
            manager.install([&] {
                return exposing ? std::optional<std::string>("Test Camera is taking an exposure.") : std::nullopt;
            });
        } catch (const SoftwareUpdateError&) {
            refused = true;
        }
        EXPECT(refused);
        EXPECT(fake->starts == 0);
    }

    {
        // case: the system backend reads the channel from the drop-in marker file
        const TempDir temp("alpacabridge-channel-marker");
        const std::filesystem::path& dir = temp.path();
        const std::string marker = (dir / "alpacabridge-beta.sources").string();
        alpacahttp::util::SystemSoftwareUpdateBackend backend("alpacabridge-update.service", (dir / "u.log").string(),
                                                              marker, (dir / "c.log").string());
        EXPECT(backend.read_channel() == UpdateChannel::Stable);
        std::ofstream(marker) << "Types: deb\n";
        EXPECT(backend.read_channel() == UpdateChannel::Beta);
        std::filesystem::remove(marker);
        EXPECT(backend.read_channel() == UpdateChannel::Stable);
    }

    using alpacahttp::util::SystemSoftwareUpdateBackend;
    // A system backend over `fake`, with its transcripts in `dir`.
    const auto system_backend = [](const std::filesystem::path& dir) {
        return SystemSoftwareUpdateBackend(alpacahttp::util::kDefaultInstallerUnit, (dir / "update.log").string(),
                                           (dir / "beta.sources").string(), (dir / "channel.log").string(),
                                           FakeSoftwareUpdateSystem::calls());
    };
    // The message and Alpaca error of what `op` throws; empty when it does not throw.
    const auto failure = [](const auto& op) -> std::pair<std::string, std::int32_t> {
        try {
            op();
        } catch (const SoftwareUpdateError& e) {
            return {e.what(), e.alpaca_error()};
        }
        return {"", 0};
    };
    const auto contains = [](const std::string& text, const std::string& part) {
        return text.find(part) != std::string::npos;
    };

    {
        // case: FakeSoftwareUpdateSystem answers like libcurl and systemd
        FakeSoftwareUpdateSystem fake;
        const auto& calls = FakeSoftwareUpdateSystem::calls();
        std::string body;
        const auto take_all = [](char* data, std::size_t size, std::size_t n, void* out) {
            static_cast<std::string*>(out)->append(data, size * n);
            return size * n;
        };
        const auto take_none = [](char*, std::size_t, std::size_t, void*) -> std::size_t { return 0; };
        fake.responses["https://repo.example/Packages"] = {CURLE_OK, 200, "Package: alpacabridge\n"};
        CURL* h = calls.curl_init();
        long code = -1;
        EXPECT(calls.curl_getinfo(h, CURLINFO_RESPONSE_CODE, &code) == CURLE_OK);
        EXPECT(code == 0);
        EXPECT(calls.curl_setopt(h, CURLOPT_PROTOCOLS_STR, "https") == CURLE_OK);
        EXPECT(calls.curl_setopt(h, CURLOPT_URL, "http://repo.example/Packages") == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_UNSUPPORTED_PROTOCOL);
        EXPECT(calls.curl_setopt(h, CURLOPT_URL, "https://unknown.example/Packages") == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_COULDNT_RESOLVE_HOST);
        EXPECT(calls.curl_setopt(h, CURLOPT_URL, "https://repo.example/Packages") == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_WRITE_ERROR);  // no write callback
        EXPECT(calls.curl_setopt(h, CURLOPT_WRITEFUNCTION, +take_none) == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_WRITE_ERROR);
        EXPECT(calls.curl_setopt(h, CURLOPT_WRITEFUNCTION, +take_all) == CURLE_OK);
        EXPECT(calls.curl_setopt(h, CURLOPT_WRITEDATA, &body) == CURLE_OK);
        EXPECT(calls.curl_setopt(h, CURLOPT_MAXFILESIZE_LARGE, static_cast<curl_off_t>(4)) == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_FILESIZE_EXCEEDED);
        EXPECT(calls.curl_setopt(h, CURLOPT_MAXFILESIZE_LARGE, static_cast<curl_off_t>(1024)) == CURLE_OK);
        EXPECT(calls.curl_perform(h) == CURLE_OK);
        EXPECT(body == "Package: alpacabridge\n");
        EXPECT(calls.curl_getinfo(h, CURLINFO_RESPONSE_CODE, &code) == CURLE_OK);
        EXPECT(code == 200);
        EXPECT(calls.curl_getinfo(h, CURLINFO_TOTAL_TIME, &code) == CURLE_BAD_FUNCTION_ARGUMENT);
        calls.curl_cleanup(h);
        EXPECT(calls.curl_perform(h) == CURLE_BAD_FUNCTION_ARGUMENT);

        fake.units["known.service"] = {};
        sd_bus* bus = nullptr;
        EXPECT(calls.bus_open_system(&bus) >= 0);
        BusErrorForTest error;
        sd_bus_message* reply = nullptr;
        const char* path = nullptr;
        EXPECT(calls.bus_call_method(bus, "org.freedesktop.systemd1", "/org/freedesktop/systemd1",
                                     "org.freedesktop.systemd1.Manager", "LoadUnit", &error.err, &reply, "s",
                                     "missing.service") >= 0);
        std::uint32_t job = 7;
        EXPECT(calls.bus_message_read(reply, "(uo)", &job, &path) == -ENXIO);  // its own type only
        EXPECT(calls.bus_message_read(reply, "o", &path) > 0);
        EXPECT(std::string(path) == FakeSoftwareUpdateSystem::unit_path("missing.service"));
        EXPECT(calls.bus_message_read(reply, "o", &path) == -ENXIO);  // read once
        char* state = nullptr;
        EXPECT(calls.bus_get_property_string(bus, "org.freedesktop.systemd1",
                                             FakeSoftwareUpdateSystem::unit_path("missing.service").c_str(),
                                             "org.freedesktop.systemd1.Unit", "LoadState", &error.err, &state) >= 0);
        EXPECT(std::string(state) == "not-found");
        std::free(state);
        calls.bus_message_unref(reply);
        reply = nullptr;
        EXPECT(calls.bus_call_method(bus, "org.freedesktop.systemd1", "/org/freedesktop/systemd1",
                                     "org.freedesktop.systemd1.Manager", "StartUnit", &error.err, &reply, "ss",
                                     "missing.service", "replace") < 0);
        EXPECT(error.name() == "org.freedesktop.systemd1.NoSuchUnit");
        EXPECT(reply == nullptr);
        BusErrorForTest mode_error;
        EXPECT(calls.bus_call_method(bus, "org.freedesktop.systemd1", "/org/freedesktop/systemd1",
                                     "org.freedesktop.systemd1.Manager", "StartUnit", &mode_error.err, &reply, "ss",
                                     "known.service", "fail") < 0);
        EXPECT(mode_error.name() == SD_BUS_ERROR_INVALID_ARGS);
        BusErrorForTest signature_error;
        EXPECT(calls.bus_call_method(bus, "org.freedesktop.systemd1", "/org/freedesktop/systemd1",
                                     "org.freedesktop.systemd1.Manager", "StartUnit", &signature_error.err, &reply, "s",
                                     "known.service") < 0);
        EXPECT(signature_error.name() == SD_BUS_ERROR_INVALID_ARGS);
        EXPECT(fake.started.empty());
        EXPECT(calls.bus_call_method(bus, "org.freedesktop.systemd1", "/org/freedesktop/systemd1",
                                     "org.freedesktop.systemd1.Manager", "StartUnit", &error.err, &reply, "ss",
                                     "known.service", "replace") >= 0);
        EXPECT(fake.started == std::vector<std::string>{"known.service"});
        calls.bus_message_unref(reply);
        EXPECT(fake.live() == 1);  // the bus
        calls.bus_unref(bus);
        EXPECT(fake.live() == 0);
    }

    {
        // case: the system backend fetch hands back the body the repository served, over https only
        const TempDir temp("alpacabridge-sw-fetch");
        FakeSoftwareUpdateSystem fake;
        const std::string url = "https://apt.example/dists/trixie/main/binary-arm64/Packages";
        fake.responses[url] = {CURLE_OK, 200, kLiveIndex};
        auto backend = system_backend(temp.path());
        EXPECT(backend.fetch_url(url, std::chrono::milliseconds(1500)) == kLiveIndex);
        EXPECT(fake.fetched == std::vector<std::string>{url});
        auto& sent = fake.last_request;
        EXPECT(sent.strings[CURLOPT_PROTOCOLS_STR] == "https");
        EXPECT(sent.strings[CURLOPT_REDIR_PROTOCOLS_STR] == "https");
        EXPECT(sent.strings[CURLOPT_USERAGENT] == std::string("AlpacaBridge/") + alpacahttp::kVersion);
        EXPECT(sent.longs[CURLOPT_TIMEOUT_MS] == 1500);
        EXPECT(sent.longs[CURLOPT_NOSIGNAL] == 1);
        EXPECT(sent.longs[CURLOPT_FOLLOWLOCATION] == 1);
        EXPECT(sent.sizes[CURLOPT_MAXFILESIZE_LARGE] == 8 * 1024 * 1024);
        EXPECT(fake.live() == 0);
        // A plain http URL never reaches the repository.
        EXPECT(
            contains(failure([&] { backend.fetch_url("http://apt.example/Packages", std::chrono::seconds(1)); }).first,
                     curl_easy_strerror(CURLE_UNSUPPORTED_PROTOCOL)));
        EXPECT(fake.fetched.size() == 1);
        EXPECT(fake.live() == 0);
    }

    {
        // case: the system backend fetch fails on an HTTP error status and names the URL without its userinfo
        const TempDir temp("alpacabridge-sw-status");
        FakeSoftwareUpdateSystem fake;
        fake.responses["https://user:secret@mirror.example/Packages"] = {CURLE_OK, 400, "<html>bad request</html>"};
        fake.responses["https://mirror.example/moved"] = {CURLE_OK, 399, "Package: alpacabridge\n"};
        auto backend = system_backend(temp.path());
        const auto [what, code] =
            failure([&] { backend.fetch_url("https://user:secret@mirror.example/Packages", std::chrono::seconds(1)); });
        EXPECT(what == "Update check failed: the repository answered HTTP 400 for https://mirror.example/Packages");
        EXPECT(code == alpacahttp::util::ErrorCode::DRIVER_ERROR);
        EXPECT(backend.fetch_url("https://mirror.example/moved", std::chrono::seconds(1)) == "Package: alpacabridge\n");
        EXPECT(fake.live() == 0);
    }

    {
        // case: a failed fetch says whether the internet, the server or this host's clock is at fault
        using alpacahttp::util::FetchFailure;
        const TempDir temp("alpacabridge-sw-failure");
        FakeSoftwareUpdateSystem fake;
        const std::string url = "https://apt.example/Packages";
        auto backend = system_backend(temp.path());
        const auto fault = [&] {
            try {
                backend.fetch_url(url, std::chrono::seconds(1));
            } catch (const alpacahttp::util::UpdateFetchError& e) {
                return e.failure();
            }
            EXPECT(false);
            return FetchFailure::ServerUnreachable;
        };
        EXPECT(fault() == FetchFailure::NoInternet);  // the name does not resolve
        fake.responses[url] = {CURLE_COULDNT_CONNECT, 0, ""};
        EXPECT(fault() == FetchFailure::ServerUnreachable);
        fake.responses[url] = {CURLE_OK, 503, ""};
        EXPECT(fault() == FetchFailure::ServerUnreachable);
        fake.responses[url] = {CURLE_PEER_FAILED_VERIFICATION, 0, "", 9};  // not yet valid
        EXPECT(fault() == FetchFailure::ClockWrong);
        fake.responses[url] = {CURLE_PEER_FAILED_VERIFICATION, 0, "", 512 | 2};  // the same from a GnuTLS libcurl
        EXPECT(fault() == FetchFailure::ClockWrong);
        fake.responses[url] = {CURLE_PEER_FAILED_VERIFICATION, 0, "", 10};  // expired
        EXPECT(fault() == FetchFailure::ServerUnreachable);
        fake.responses[url] = {CURLE_OPERATION_TIMEDOUT, 0, "", 9};  // no certificate was refused
        EXPECT(fault() == FetchFailure::ServerUnreachable);
        EXPECT(fake.live() == 0);
    }

    {
        // case: the system backend fetch fails cleanly when the HTTP client cannot start
        const TempDir temp("alpacabridge-sw-init");
        FakeSoftwareUpdateSystem fake;
        fake.init_fails = true;
        fake.responses["https://apt.example/Packages"] = {CURLE_OK, 200, kLiveIndex};
        auto backend = system_backend(temp.path());
        const auto [what, code] =
            failure([&] { backend.fetch_url("https://apt.example/Packages", std::chrono::seconds(1)); });
        EXPECT(what == "Update check failed: could not initialise the HTTP client");
        EXPECT(code == alpacahttp::util::ErrorCode::DRIVER_ERROR);
        EXPECT(fake.fetched.empty());
    }

    {
        // case: the system backend starts the helper units over sd-bus and releases every reference
        const TempDir temp("alpacabridge-sw-start");
        FakeSoftwareUpdateSystem fake;
        fake.units[alpacahttp::util::kDefaultInstallerUnit] = {};
        fake.units[channel_unit_name(UpdateChannel::Beta)] = {};
        fake.units[channel_unit_name(UpdateChannel::Stable)] = {};
        auto backend = system_backend(temp.path());
        backend.start_installer();
        EXPECT(fake.started == std::vector<std::string>{alpacahttp::util::kDefaultInstallerUnit});
        EXPECT(fake.live() == 0);
        // The start job is queued: the installer reads running until systemd finishes it.
        EXPECT(backend.installer_state().state == "running");
        backend.start_channel_switch(UpdateChannel::Beta);
        EXPECT(fake.started.size() == 2);
        EXPECT(fake.started[1] == channel_unit_name(UpdateChannel::Beta));
        EXPECT(backend.channel_switch_state().state == "running");
        EXPECT(fake.live() == 0);
    }

    {
        // case: a start systemd refuses names what the operator can do about it
        const TempDir temp("alpacabridge-sw-refused");
        FakeSoftwareUpdateSystem fake;
        fake.units[channel_unit_name(UpdateChannel::Stable)] = {};
        auto backend = system_backend(temp.path());
        const char* deb_hint = "The helper unit ships in the alpacabridge .deb";
        const char* polkit_hint = "The alpacabridge user is not authorised to start it";
        // Not installed: kDefaultInstallerUnit is not a unit this fake systemd knows.
        auto [what, code] = failure([&] { backend.start_installer(); });
        EXPECT(contains(what, "Update install failed: could not start alpacabridge-update.service: Unit "));
        // The suite install and remote access start their units here too, and are no update.
        alpacahttp::util::SystemSoftwareUpdateBackend other("other.service", "", "", "", fake.calls());
        EXPECT(contains(failure([&] { other.start_installer(); }).first,
                        "Start of the root helper failed: could not start other.service"));
        EXPECT(contains(what, deb_hint));
        EXPECT(!contains(what, polkit_hint));
        EXPECT(code == alpacahttp::util::ErrorCode::DRIVER_ERROR);
        const auto refused_with = [&](const char* error_name) {
            fake.start_error = error_name;
            return failure([&] { backend.start_channel_switch(UpdateChannel::Stable); }).first;
        };
        what = refused_with("org.freedesktop.systemd1.LoadFailed");
        EXPECT(contains(what, "Channel switch failed: could not start alpacabridge-channel@stable.service: Refused"));
        EXPECT(contains(what, deb_hint));
        for (const char* denied : {"org.freedesktop.DBus.Error.AccessDenied",
                                   "org.freedesktop.DBus.Error.InteractiveAuthorizationRequired"}) {
            what = refused_with(denied);
            EXPECT(contains(what, polkit_hint));
            EXPECT(!contains(what, deb_hint));
        }
        what = refused_with(SD_BUS_ERROR_FAILED);
        EXPECT(contains(what, "Refused to start alpacabridge-channel@stable.service"));
        EXPECT(!contains(what, polkit_hint));
        EXPECT(!contains(what, deb_hint));
        fake.open_result = -ENOENT;
        what = failure([&] { backend.start_channel_switch(UpdateChannel::Stable); }).first;
        EXPECT(what == "Channel switch failed: cannot reach systemd on the system bus: " +
                           alpacacore::util::errno_string(ENOENT));
        EXPECT(fake.started.empty());
        EXPECT(fake.live() == 0);
    }

    {
        // case: the system backend reads the installer state from systemd
        const TempDir temp("alpacabridge-sw-state");
        FakeSoftwareUpdateSystem fake;
        auto backend = system_backend(temp.path());
        const std::string unit = alpacahttp::util::kDefaultInstallerUnit;
        // Not installed: systemd loads no unit file for it.
        auto state = backend.installer_state();
        EXPECT(state.state == "unavailable");
        EXPECT(state.detail == unit +
                                   " is not installed on this host (LoadState=not-found); on a source build update "
                                   "with apt instead");
        fake.units[unit] = {};
        state = backend.installer_state();
        EXPECT(state.state == "idle");
        EXPECT(state.detail == "ActiveState=inactive SubState=dead Result=success");
        fake.units[unit].active = "active";
        fake.units[unit].sub = "start";
        EXPECT(backend.installer_state().state == "running");
        fake.units[unit] = {};
        fake.units[unit].job = 9;
        state = backend.installer_state();
        EXPECT(state.state == "running");
        EXPECT(contains(state.detail, "Job=pending"));
        // An unreadable Job reads as no job, never as an error.
        fake.job_property_fails = true;
        EXPECT(backend.installer_state().state == "idle");
        fake.job_property_fails = false;
        fake.units[unit] = {};
        fake.units[unit].active = "failed";
        fake.units[unit].result = "exit-code";
        state = backend.installer_state();
        EXPECT(state.state == "failed");
        EXPECT(contains(state.detail, "Result=exit-code"));
        // systemd out of reach, refusing LoadUnit, or answering it without an object path: unavailable.
        fake.load_error = SD_BUS_ERROR_ACCESS_DENIED;
        state = backend.installer_state();
        EXPECT(state.state == "unavailable");
        EXPECT(state.detail == unit + ": Cannot load " + unit);
        fake.load_reply_without_path = true;
        state = backend.installer_state();
        EXPECT(state.state == "unavailable");
        EXPECT(state.detail == unit + ": systemd returned no object path");
        fake.open_result = -ECONNREFUSED;
        state = backend.installer_state();
        EXPECT(state.state == "unavailable");
        EXPECT(state.detail ==
               "cannot reach systemd on the system bus: " + alpacacore::util::errno_string(ECONNREFUSED));
        EXPECT(fake.live() == 0);
    }

    {
        // case: the installer state carries the transcript tail from a line boundary
        const TempDir temp("alpacabridge-sw-tail");
        FakeSoftwareUpdateSystem fake;
        fake.units[alpacahttp::util::kDefaultInstallerUnit] = {};
        auto backend = system_backend(temp.path());
        const auto log = temp.path() / "update.log";
        EXPECT(backend.installer_state().log.empty());  // no transcript yet
        std::ofstream(log).flush();
        EXPECT(backend.installer_state().state == "idle");  // an empty transcript is no run
        std::string transcript;
        for (int i = 0; transcript.size() <= SoftwareUpdateManager::kLogTailBytes; ++i) {
            transcript += "Get:" + std::to_string(i) + " https://apt.example trixie/main arm64 Packages\n";
        }
        transcript += "=== RESULT: success\n";
        std::ofstream(log, std::ios::binary) << transcript;
        const auto state = backend.installer_state();
        EXPECT(state.state == "succeeded");
        EXPECT(state.log.size() < SoftwareUpdateManager::kLogTailBytes);
        EXPECT(state.log.rfind("Get:", 0) == 0);  // starts on a whole line
        EXPECT(transcript.compare(transcript.size() - state.log.size(), state.log.size(), state.log) == 0);
        EXPECT(transcript[transcript.size() - state.log.size() - 1] == '\n');
    }

    {
        // case: the system backend judges a channel switch by a running instance, else by the transcript
        const TempDir temp("alpacabridge-sw-switch");
        FakeSoftwareUpdateSystem fake;
        auto backend = system_backend(temp.path());
        const std::string stable = channel_unit_name(UpdateChannel::Stable);
        const std::string beta = channel_unit_name(UpdateChannel::Beta);
        fake.units[stable] = {};
        // The beta instance missing makes the whole helper unavailable, and says which.
        auto state = backend.channel_switch_state();
        EXPECT(state.state == "unavailable");
        EXPECT(contains(state.detail, beta + " is not installed"));
        fake.units[beta] = {};
        // An old failed instance does not mark the last run failed: the transcript does.
        fake.units[stable].active = "failed";
        std::ofstream(temp.path() / "channel.log") << "=== RESULT: success 2026-11-30 beta\n";
        state = backend.channel_switch_state();
        EXPECT(state.state == "succeeded");
        EXPECT(state.detail == "success 2026-11-30 beta");
        fake.units[beta].job = 4;
        state = backend.channel_switch_state();
        EXPECT(state.state == "running");
        EXPECT(contains(state.detail, "Job=pending"));
        fake.open_result = -EACCES;
        EXPECT(backend.channel_switch_state().state == "unavailable");
        EXPECT(fake.live() == 0);
    }

    {
        // case: a channel switch is refused while an install is starting
        auto backend = std::make_unique<FakeBackend>();
        auto* fake = backend.get();
        fake->index = "Package: alpacabridge\nVersion: 5.0.0\n";
        SoftwareUpdateManager manager(settings("5.0.0~beta4", kDefaultPackagesUrl), std::move(backend));
        manager.check();
        std::pair<std::string, std::int32_t> refused;
        fake->on_start = [&] { refused = failure([&] { manager.set_channel(UpdateChannel::Beta); }); };
        manager.install(kIdleRig);
        EXPECT(refused.first == "An update is being installed");
        EXPECT(refused.second == alpacahttp::util::ErrorCode::INVALID_OPERATION);
        EXPECT(fake->switches.empty());
        EXPECT(fake->starts == 1);
    }

    std::cout << "All software update tests passed!\n";
    return 0;
}
