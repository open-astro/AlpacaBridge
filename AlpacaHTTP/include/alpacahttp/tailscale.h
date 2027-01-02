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

// Remote access backend for the /management/v1/tailscale/* endpoints
// (docs/remote-access.md): Tailscale on this board, for the web UI and the Ara
// app.
//
// The same two halves as the software update (software_update.h). The daemon
// only reads: Tailscale's own status over its Unix socket, which answers any
// local user, and the helper's transcript. Everything that changes something
// is one of three root-owned oneshot units, alpacabridge-tailscale@on, @off and
// @unlink, which run /usr/libexec/alpacabridge/tailscale. The daemon asks
// systemd to start one and passes nothing.
//
// The login link is a key to this board: whoever opens it links the board to
// their account. It goes into the answer and nowhere else, not into our logs.

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "alpacahttp/software_update.h"

namespace alpacahttp::util {

enum class TailscaleAction : std::uint8_t { On, Off, Unlink };
inline constexpr std::size_t kTailscaleActionCount = 3;
// By TailscaleAction: the word of the endpoint, the transcript and the status.
inline constexpr std::array<const char*, kTailscaleActionCount> kTailscaleActions{"on", "off", "unlink"};
// The unit of each, a fixed table: no unit name is built from a request.
inline constexpr std::array<const char*, kTailscaleActionCount> kTailscaleUnits{
    "alpacabridge-tailscale@on.service", "alpacabridge-tailscale@off.service", "alpacabridge-tailscale@unlink.service"};

// Written by debian/alpacabridge-tailscale, in a directory of the unit that only root can write.
inline constexpr const char* kTailscaleLogPath = "/var/log/alpacabridge-tailscale/tailscale.log";
inline constexpr const char* kTailscaleSocketPath = "/run/tailscale/tailscaled.sock";
inline constexpr const char* kTailscaleProgramPath = "/usr/sbin/tailscaled";

// What Tailscale says of this board.
struct TailscaleNode {
    std::string backend_state;  // "Running", "Stopped", "NeedsLogin", ...
    bool linked = false;        // it holds a key of an account, also an expired one
    bool logged_out = false;    // it keeps that key but does not use it: an unlink that did not reach the server
    bool login_open = false;    // a login link works now, also when login_url does not give it
    std::string login_url;      // empty when nobody is asked to log in, or the link may not be given
    std::string account;
    std::string dns_name;  // the full name, lower case, without the final dot
    std::vector<std::string> addresses;
    std::optional<std::int64_t> key_expires_at;  // Unix seconds
    bool key_never_expires = false;
};
// The body of Tailscale's status; nullopt when it is none. Its format is not
// promised by Tailscale, so a field that is missing or of another type reads as empty.
std::optional<TailscaleNode> parse_tailscale_status(std::string_view body);

// Adds what only Tailscale's preferences say; false when `body` is none. The account of a linked board, when the status
// does not name it. And no login link while Tailscale SSH is on: who uses the link would decide who gets a shell.
bool read_tailscale_prefs(std::string_view body, TailscaleNode& node);

// What the helper's transcript says.
struct TailscaleTranscript {
    bool empty = true;
    std::string step;       // the last step begun: "install" or "connect"
    bool finished = false;  // it ends with a result
    std::string failure_code;
    std::string failure_text;

    void read_line(std::string_view text);
};

// An address that Tailscale gives out: 100.64.0.0/10 or fd7a:115c:a1e0::/48.
bool is_tailscale_address(const std::string& address);

// The body of GET /localapi/v0/<what> on Tailscale's socket; nullopt when nobody answers in time.
std::optional<std::string> read_tailscale_socket(const std::string& socket_path, std::chrono::milliseconds timeout,
                                                 const std::string& what);

struct TailscaleSettings {
    std::string transcript_path = kTailscaleLogPath;
    std::string program_path = kTailscaleProgramPath;
    // For own_dns_name(): how long until Tailscale is asked again.
    std::chrono::milliseconds name_lifetime{10000};
};

// Policy over the three units and Tailscale's socket. Thread-safe; no sd-bus
// call, socket or file read runs while mutex_ is held.
class TailscaleManager {
public:
    static constexpr std::chrono::milliseconds kSocketTimeout{2000};
    using Ask = std::function<std::optional<std::string>(const std::string& what)>;
    using Units = std::array<std::unique_ptr<SoftwareUpdateBackend>, kTailscaleActionCount>;

    // units: one backend over each of kTailscaleUnits. ask: read_tailscale_socket() in production.
    TailscaleManager(TailscaleSettings settings, Units units, Ask ask);

    // The payload docs/remote-access.md describes ("ContractVersion": 1). Changes nothing. remote_address: who asks.
    nlohmann::json status(const std::string& remote_address);

    // Start the unit of `action` and return status(). Nothing is started when the board is already there or the
    // same action runs. Throws SoftwareUpdateError: INVALID_OPERATION while another action runs, or for On when
    // `update_running`; NOT_IMPLEMENTED when the unit is not installed; otherwise whatever the backend throws.
    nlohmann::json perform(TailscaleAction action, bool update_running, const std::string& remote_address);

    // The unit that may run apt is at work, so an update must wait.
    bool turning_on();

    // The board's own full name in Tailscale, for the Host check; empty when it has none. Read at most once in
    // name_lifetime, so a page that repeats a refused request does not make the daemon ask each time.
    std::string own_dns_name();

private:
    struct Reading {
        bool available = false;
        std::optional<TailscaleAction> running;
        bool installed = false;
        std::optional<TailscaleNode> node;
        TailscaleTranscript transcript;
    };
    Reading read();
    nlohmann::json describe(const Reading& now, const std::string& remote_address) const;

    const TailscaleSettings settings_;
    const Units units_;
    const Ask ask_;

    std::mutex mutex_;
    bool start_in_flight_ = false;
    std::string name_;
    std::optional<std::chrono::steady_clock::time_point> name_read_at_;
};

}  // namespace alpacahttp::util
