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
#include "alpacahttp/tailscale.h"

#include <arpa/inet.h>
#include <curl/curl.h>
#include <netinet/in.h>

#include <algorithm>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <mutex>
#include <sstream>
#include <system_error>
#include <utility>

#include "alpacahttp/util/error_mapping.h"
#include "alpacahttp/util/logging_adapter.h"

namespace alpacahttp::util {

namespace {

// The helper's marker lines (debian/alpacabridge-tailscale).
constexpr std::string_view kStepTag = "=== STEP: ";
constexpr std::string_view kSuccessTag = "=== RESULT: success ";
constexpr std::string_view kFailureTag = "=== RESULT: failure ";
constexpr std::string_view kCodeTag = "code=";

// Every failure code the helper gives; another one is "internal".
constexpr std::array<std::string_view, 10> kFailureCodes{
    "no_internet",          "server_unreachable", "clock_wrong",  "not_enough_space", "not_supported",
    "other_update_running", "apt_failed",         "start_failed", "interrupted",      "internal"};

// More than any status without the peers; the answer is read into memory.
constexpr std::size_t kMaxStatusBytes = std::size_t{1024} * 1024;
// A longer link, or one with other than printable ASCII in it, is not shown.
constexpr std::size_t kMaxLinkBytes = 512;

// What is asked on the socket. The peers are other people's devices: left out.
constexpr const char* kStatus = "status?peers=false";
constexpr const char* kPrefs = "prefs";

bool starts_with(std::string_view text, std::string_view tag) { return text.substr(0, tag.size()) == tag; }

// Takes the first word off `text`.
std::string_view take_word(std::string_view& text) {
    const auto end = std::min(text.find(' '), text.size());
    const std::string_view word = text.substr(0, end);
    text.remove_prefix(std::min(end + 1, text.size()));
    return word;
}

const nlohmann::json& member(const nlohmann::json& object, const std::string& name) {
    static const nlohmann::json kNothing;
    if (!object.is_object()) return kNothing;
    const auto found = object.find(name);
    return found == object.end() ? kNothing : *found;
}
std::string text_of(const nlohmann::json& value) { return value.is_string() ? value.get<std::string>() : ""; }

void append_texts(const nlohmann::json& value, std::vector<std::string>& out) {
    if (!value.is_array()) return;
    for (const auto& entry : value) {
        if (entry.is_string()) out.push_back(entry.get<std::string>());
    }
}

// A web page makes a link of it, so nothing but a plain https address passes.
std::string safe_link(const std::string& url) {
    const bool printable = std::all_of(url.begin(), url.end(), [](unsigned char c) { return c > 0x20 && c < 0x7f; });
    return printable && url.size() <= kMaxLinkBytes && starts_with(url, "https://") ? url : "";
}

// "2027-06-30T01:02:03Z" in Unix seconds; nullopt for none, which Go writes as the year 1.
std::optional<std::int64_t> parse_time(const std::string& text) {
    std::tm utc{};
    std::istringstream in{text};
    in >> std::get_time(&utc, "%Y-%m-%dT%H:%M:%S");
    if (in.fail()) return std::nullopt;
    const auto seconds = static_cast<std::int64_t>(::timegm(&utc));
    return seconds > 0 ? std::optional<std::int64_t>(seconds) : std::nullopt;
}

std::string host_name(std::string name) {
    if (!name.empty() && name.back() == '.') name.pop_back();
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return std::tolower(c); });
    return name;
}

std::size_t append_body(const char* data, std::size_t size, std::size_t count, void* out) {
    auto& body = *static_cast<std::string*>(out);
    const std::size_t bytes = size * count;
    if (body.size() + bytes > kMaxStatusBytes) return 0;  // ends the transfer
    body.append(data, bytes);
    return bytes;
}

nlohmann::json null_if_empty(const std::string& text) {
    return text.empty() ? nlohmann::json(nullptr) : nlohmann::json(text);
}

// Where a board with an answering Tailscale is. `turning_on`: the helper connects it now.
std::string node_state(const TailscaleNode& node, bool turning_on) {
    if (node.backend_state == "Running") return "connected";
    if (node.backend_state == "NeedsMachineAuth") return "needs_approval";
    if (node.backend_state == "NeedsLogin" && !node.login_url.empty()) return "needs_login";
    // "NoState": a linked board that is on and has not reached the server since it started. It connects by itself.
    if (node.backend_state == "Starting" || (node.backend_state == "NoState" && node.linked) || turning_on) {
        return "connecting";
    }
    // Turned off, a board with a good key is "Stopped".
    if (node.backend_state == "NeedsLogin" && node.linked && !node.logged_out) return "expired";
    // Not "off": whoever has the link that is not given here can still link the board.
    return node.login_open && !node.linked ? "needs_login" : "off";
}

}  // namespace

std::optional<TailscaleNode> parse_tailscale_status(std::string_view body) {
    const auto status = nlohmann::json::parse(body, nullptr, /*allow_exceptions=*/false);
    TailscaleNode node;
    node.backend_state = text_of(member(status, "BackendState"));
    if (node.backend_state.empty()) return std::nullopt;
    const auto& have_key = member(status, "HaveNodeKey");
    node.linked = have_key.is_boolean() && have_key.get<bool>();
    const std::string link = text_of(member(status, "AuthURL"));
    node.login_open = !link.empty();
    node.login_url = safe_link(link);
    append_texts(member(status, "TailscaleIPs"), node.addresses);

    const auto& self = member(status, "Self");
    node.dns_name = host_name(text_of(member(self, "DNSName")));
    const auto& user_id = member(self, "UserID");
    if (user_id.is_number_integer()) {
        const auto& user = member(member(status, "User"), std::to_string(user_id.get<std::int64_t>()));
        node.account = text_of(member(user, "LoginName"));
    }
    if (node.account.empty()) node.account = text_of(member(member(status, "CurrentTailnet"), "Name"));
    node.key_expires_at = parse_time(text_of(member(self, "KeyExpiry")));
    // Without a name Tailscale does not know its own entry now, and then no expiry says nothing.
    node.key_never_expires = node.linked && !node.dns_name.empty() && !node.key_expires_at;
    return node;
}

bool read_tailscale_prefs(std::string_view body, TailscaleNode& node) {
    const auto prefs = nlohmann::json::parse(body, nullptr, /*allow_exceptions=*/false);
    const auto& ssh = member(prefs, "RunSSH");
    if (!ssh.is_boolean()) return false;
    if (ssh.get<bool>()) node.login_url.clear();
    const auto& logged_out = member(prefs, "LoggedOut");
    node.logged_out = logged_out.is_boolean() && logged_out.get<bool>();
    if (node.linked && node.account.empty()) {
        node.account = text_of(member(member(member(prefs, "Config"), "UserProfile"), "LoginName"));
    }
    return true;
}

void TailscaleTranscript::read_line(std::string_view text) {
    empty = false;
    if (starts_with(text, kStepTag)) {
        text.remove_prefix(kStepTag.size());
        step = take_word(text);
    } else if (starts_with(text, kSuccessTag)) {
        finished = true;
    } else if (starts_with(text, kFailureTag)) {
        finished = true;
        text.remove_prefix(kFailureTag.size());
        take_word(text);  // the time
        const std::string_view code = starts_with(text, kCodeTag) ? take_word(text).substr(kCodeTag.size()) : "";
        const bool known = std::find(kFailureCodes.begin(), kFailureCodes.end(), code) != kFailureCodes.end();
        failure_code = known ? code : "internal";
        failure_text = text;
    }
}

bool is_tailscale_address(const std::string& address) {
    in_addr v4{};
    if (::inet_pton(AF_INET, address.c_str(), &v4) == 1) {
        return (ntohl(v4.s_addr) & 0xffc00000U) == 0x64400000U;  // 100.64.0.0/10
    }
    in6_addr v6{};
    constexpr std::array<std::uint8_t, 6> kPrefix{0xfd, 0x7a, 0x11, 0x5c, 0xa1, 0xe0};
    return ::inet_pton(AF_INET6, address.c_str(), &v6) == 1 &&
           std::equal(kPrefix.begin(), kPrefix.end(), std::begin(v6.s6_addr));
}

std::optional<std::string> read_tailscale_socket(const std::string& socket_path, std::chrono::milliseconds timeout,
                                                 const std::string& what) {
    static std::once_flag curl_ready;
    std::call_once(curl_ready, []() { curl_global_init(CURL_GLOBAL_DEFAULT); });
    const std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(curl_easy_init(), &curl_easy_cleanup);
    if (!curl) return std::nullopt;
    std::string body;
    // Tailscale answers under this name only.
    curl_easy_setopt(curl.get(), CURLOPT_URL, ("http://local-tailscaled.sock/localapi/v0/" + what).c_str());
    curl_easy_setopt(curl.get(), CURLOPT_UNIX_SOCKET_PATH, socket_path.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_PROXY, "");
    curl_easy_setopt(curl.get(), CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(curl.get(), CURLOPT_FAILONERROR, 1L);
    curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS, static_cast<long>(timeout.count()));
    curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, &append_body);
    curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &body);
    if (curl_easy_perform(curl.get()) != CURLE_OK) return std::nullopt;
    return body;
}

TailscaleManager::TailscaleManager(TailscaleSettings settings, Units units, Ask ask)
    : settings_(std::move(settings)), units_(std::move(units)), ask_(std::move(ask)) {}

TailscaleManager::Reading TailscaleManager::read() {
    Reading now;
    now.available = true;
    for (std::size_t i = 0; i < units_.size(); ++i) {
        const std::string state = units_[i]->installer_state().state;
        if (state == "unavailable") now.available = false;
        if (state == "running") now.running = static_cast<TailscaleAction>(i);
    }
    // After the units: a run that ends in between has written its result by now.
    std::ifstream log(settings_.transcript_path);
    for (std::string line; std::getline(log, line);) now.transcript.read_line(line);
    if (const auto body = ask_(kStatus)) now.node = parse_tailscale_status(*body);
    std::error_code unknown;
    now.installed = now.node || std::filesystem::exists(settings_.program_path, unknown);
    // Half an answer is none: the preferences say whether a link may be given, and whether a key is in use.
    if (now.node && now.node->backend_state != "Running" && (now.node->login_open || now.node->linked) &&
        !read_tailscale_prefs(ask_(kPrefs).value_or(""), *now.node)) {
        now.node.reset();
    }
    return now;
}

nlohmann::json TailscaleManager::describe(const Reading& now, const std::string& remote_address) const {
    const bool turning_on = now.running == TailscaleAction::On;
    const TailscaleNode node = now.node.value_or(TailscaleNode{});
    std::string state;
    if (!now.available) {
        state = "unavailable";
    } else if (turning_on && now.transcript.step == "install") {
        state = "installing";
    } else if (now.node) {
        state = node_state(node, turning_on);
    } else if (turning_on) {
        state = "connecting";
    } else {
        state = now.installed ? "not_answering" : "not_installed";
    }

    std::string error_code;
    std::string error_text;
    // A board that is connected after all has nothing to report.
    if (now.available && !now.running && !now.transcript.empty && state != "connected") {
        error_code = now.transcript.failure_code;
        error_text = now.transcript.failure_text;
        if (!now.transcript.finished) {
            error_code = "interrupted";
            error_text = "The last change was cut off before it finished.";
        }
    }

    nlohmann::json value;
    value["ContractVersion"] = 1;
    value["State"] = state;
    value["Action"] = now.running ? nlohmann::json(kTailscaleActions.at(static_cast<std::size_t>(*now.running)))
                                  : nlohmann::json(nullptr);
    value["ErrorCode"] = null_if_empty(error_code);
    value["ErrorText"] = null_if_empty(error_text);
    value["Linked"] = node.linked;
    value["LoginUrl"] = null_if_empty(state == "needs_login" ? node.login_url : "");
    value["Account"] = null_if_empty(node.linked ? node.account : "");
    value["DnsName"] = null_if_empty(node.linked ? node.dns_name : "");
    value["Addresses"] = node.linked ? nlohmann::json(node.addresses) : nlohmann::json::array();
    value["KeyExpiresAt"] =
        node.linked && node.key_expires_at ? nlohmann::json(*node.key_expires_at) : nlohmann::json(nullptr);
    value["KeyNeverExpires"] = node.key_never_expires;
    value["ViaTailscale"] = (state == "connected" || state == "not_answering") && is_tailscale_address(remote_address);
    return value;
}

nlohmann::json TailscaleManager::status(const std::string& remote_address) { return describe(read(), remote_address); }

nlohmann::json TailscaleManager::perform(TailscaleAction action, bool update_running,
                                         const std::string& remote_address) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (start_in_flight_) {
            throw SoftwareUpdateError(ErrorCode::INVALID_OPERATION, "Remote access is being changed by another client");
        }
        start_in_flight_ = true;
    }
    struct InFlight {
        TailscaleManager& manager;
        ~InFlight() {
            std::lock_guard<std::mutex> lock(manager.mutex_);
            manager.start_in_flight_ = false;
        }
    } const in_flight{*this};

    const Reading now = read();
    if (!now.available) {
        throw SoftwareUpdateError(ErrorCode::NOT_IMPLEMENTED, "Remote access cannot be set up on this installation");
    }
    nlohmann::json value = describe(now, remote_address);
    if (now.running == action) return value;
    if (now.running) {
        throw SoftwareUpdateError(ErrorCode::INVALID_OPERATION,
                                  "Remote access is being changed; try again when that has finished");
    }
    const std::string state = value["State"];
    // A board that does not answer may be connected, so every action has something to do there.
    const bool is_off = state == "off" || state == "not_installed";
    // A login that is open can be taken back, whatever the state says. With a link that is not given, on gives one.
    const bool login_open = now.node && now.node->login_open;
    const bool needs_on = is_off || state == "expired" || state == "not_answering" ||
                          (state == "needs_login" && value["LoginUrl"].is_null());
    const bool nothing_to_do = action == TailscaleAction::On    ? !needs_on
                               : action == TailscaleAction::Off ? is_off && !login_open
                                                                : is_off && !login_open && !value["Linked"].get<bool>();
    if (nothing_to_do) return value;
    if (action == TailscaleAction::On && update_running) {
        throw SoftwareUpdateError(ErrorCode::INVALID_OPERATION,
                                  "An update is being installed; try again when it has finished");
    }
    const auto unit = static_cast<std::size_t>(action);
    log_info(std::string("Remote access: starting ") + kTailscaleUnits.at(unit));
    units_.at(unit)->start_installer();
    return status(remote_address);
}

bool TailscaleManager::turning_on() {
    return units_.at(static_cast<std::size_t>(TailscaleAction::On))->installer_state().state == "running";
}

std::string TailscaleManager::own_dns_name() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        if (name_read_at_ && now - *name_read_at_ < settings_.name_lifetime) return name_;
        // Taken before the read, so that requests meanwhile do not ask as well.
        name_read_at_ = now;
    }
    const auto body = ask_(kStatus);
    std::string name;
    if (body) {
        if (const auto node = parse_tailscale_status(*body); node && node->backend_state == "Running") {
            name = node->dns_name;
        }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    // A slow answer does not take the name away from somebody who comes by it.
    if (body) name_ = name;
    return name_;
}

}  // namespace alpacahttp::util
