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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/sexagesimal.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <thread>

namespace alpacacore::vendor::onstep {

namespace {

// Short timeout for :S-prefixed "set" command acks, which reply with a bare
// "1" and no '#' terminator on real OnStep firmware — the response arrives
// in well under 100ms on a working link, so this only bounds the failure
// case (mount silent/rejecting) rather than the normal-success path.
constexpr int kSetAckTimeoutMs = 1000;

// Operator-facing owner name for the serial-port registry (#1202): the probe
// and the connected link use the same one, so the auto-detect scan can tell
// a connected OnStep controller (a sibling) from another vendor's device. One
// name for every OnStep device on the link (decision 0017 rule 4, #2223).
constexpr const char* kSerialOwner = "OnStep";

// The connected link's read slice, the old VTIME=1 (100 ms) read window: the
// idle gap that ends drain_stale(), its shortest wait for a first byte, and
// how long read_response() waits past its timeout for the byte in flight.
// The fd is non-blocking and every read is poll()-bounded (util::read_until).
constexpr int kSerialReadSliceMs = 100;

// The TCP socket's receive and send timeout (SO_RCVTIMEO, SO_SNDTIMEO), and so
// the read slice over TCP: the window of the old byte-at-a-time recv() loop.
constexpr int kSocketTimeoutMs = 200;

// The longest reply the driver reads, the '#' included. No OnStep reply comes near it (the longest, the :GVC#
// product description and the :GU# status, are tens of bytes), so a reply that reaches it fails its read with
// DriverException at once instead of growing a buffer or waiting out the timeout (decisions 0007 and 0023, #2220). It
// is one failed exchange, as a silent reply is: it counts toward the decision 0009 fault latch (three in a row). The
// rest of such a flood is discarded before the next command (kMaxDrainLen at most per command).
constexpr std::size_t kMaxReplyLen = 1024;

// The most a drain or the pre-command discard takes in one go. The bytes are thrown away, so this only caps the
// buffer that holds them; the drain's time cap (kDrainCap) bounds a line that never goes quiet.
constexpr std::size_t kMaxDrainLen = 65536;

// The response timeout when the config gives none (0 or less).
constexpr int kDefaultResponseTimeoutMs = 5000;

// A socket the peer closed or reset (decision 0009 rule 2a, #2220). poll() with no wait, so no wire I/O: POLLRDHUP is
// the controller's FIN, POLLHUP and POLLERR a reset or a dead socket, POLLNVAL an fd that is no longer open.
bool socket_hung_up(int fd) {
    struct pollfd pfd {};
    pfd.fd = fd;
    pfd.events = POLLRDHUP;
    if (::poll(&pfd, 1, 0) <= 0) {
        return false;
    }
    return (pfd.revents & (POLLRDHUP | POLLHUP | POLLERR | POLLNVAL)) != 0;
}

// A send() error that means the connection is gone, not that the send timed out (EAGAIN) or was interrupted.
bool is_socket_loss_errno(int err) {
    return err == EPIPE || err == ECONNRESET || err == ENOTCONN || err == ENOTSOCK || err == EBADF;
}

// The longest drain_stale() runs, its first-byte wait included. A drain holds
// the wrapper lock, and the driver's io_mutex_ above it, so every command
// waits behind it (#1449). Blind commands ordinarily drain one read slice (100 ms serial, 200 ms TCP).
// Consecutive TCP stops share the final drain (#3062). A reply-bearing exchange after a deferred stop
// waits out its remaining ack window. A stray ack or a stale reply in flight costs well
// under a second. Only a line that never goes quiet for one slice reaches the
// cap; before it the bound was max_len idle gaps (about 6,554 s on serial).
constexpr std::chrono::milliseconds kDrainCap{2000};

// The probe keeps at most 31 bytes before the '#' (a '#' as the 31st byte still ends it).
constexpr std::size_t kProbeReplyMax = 31;

// The LX200 reply parse and the wire text are util/sexagesimal.h's (#1757).
using util::parse_sexagesimal;

std::string format_target_ra(double hours) { return ":Sr" + util::format_hms(hours) + "#"; }

std::string format_target_dec(double degrees) { return ":Sd" + util::format_dms(degrees, 2, '*') + "#"; }

std::string format_latitude(double latitude_degrees) { return ":St" + util::format_dm(latitude_degrees, 2, '*') + "#"; }

// :Sg#'s parser accepts a signed value literally (no conversion), but the
// firmware's OWN sidereal-time formula (which drives :GS# and therefore
// every Alt/Az computation) treats the stored value as WEST-positive —
// confirmed against real hardware: sending ASCOM's East-positive convention
// directly made the mount's :GS# disagree with the correct GMST+longitude
// value by 2x the true longitude (it was subtracting where it should add).
// Sending the NEGATED value here made :GS# match the astronomically correct
// value to within a second. get_site_info() negates back on read so this
// wrapper's public API stays in ASCOM's East-positive convention throughout.
std::string format_longitude(double longitude_degrees) {
    return ":Sg" + util::format_dm(-longitude_degrees, 3, '*') + "#";
}

// A whole number with an optional sign and nothing else (a reply like "60", "-5", "+10"), or nullopt.
std::optional<int> parse_whole_number(const std::string& text) {
    std::size_t first = 0;
    if (!text.empty() && (text[0] == '-' || text[0] == '+')) {
        first = 1;
    }
    if (text.size() == first || text.size() - first > 6) {
        return std::nullopt;
    }
    int value = 0;
    for (std::size_t i = first; i < text.size(); ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return std::nullopt;
        }
        value = value * 10 + (text[i] - '0');
    }
    return text[0] == '-' ? -value : value;
}

// A signed whole number of steps ("%ld": "-1500", "125000"), at most 10 digits, nothing else, or nullopt.
std::optional<long> parse_steps(const std::string& text) {
    std::size_t first = (!text.empty() && (text[0] == '-' || text[0] == '+')) ? 1 : 0;
    if (text.size() == first || text.size() - first > 10) {
        return std::nullopt;
    }
    long long value = 0;
    for (std::size_t i = first; i < text.size(); ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return std::nullopt;
        }
        value = value * 10 + (text[i] - '0');
    }
    // At most 10 digits: below 10^10, which a 64-bit long holds (arm64 only, AGENTS.md).
    static_assert(std::numeric_limits<long>::max() >= 9'999'999'999LL);
    return static_cast<long>(text[0] == '-' ? -value : value);
}

// A decimal number with a fractional part ("60.16427", "-0.50000000"), nothing else, or nullopt. The fraction is
// required: an unknown command answers a bare "0".
std::optional<double> parse_decimal(const std::string& text, bool require_fraction) {
    if (text.empty() || text.size() > 24) {
        return std::nullopt;
    }
    std::size_t first = (text[0] == '-' || text[0] == '+') ? 1 : 0;
    bool seen_dot = false;
    bool seen_digit = false;
    for (std::size_t i = first; i < text.size(); ++i) {
        if (text[i] == '.' && !seen_dot) {
            seen_dot = true;
        } else if (text[i] >= '0' && text[i] <= '9') {
            seen_digit = true;
        } else {
            return std::nullopt;
        }
    }
    if (!seen_digit || (require_fraction && !seen_dot)) {
        return std::nullopt;
    }
    return std::strtod(text.c_str(), nullptr);
}

// By value, moved in: nothing after `status` is built can throw, so its closing brace has no cleanup of its own.
MountStatus parse_status(std::string text) {
    MountStatus status;
    status.raw_status = std::move(text);
    const std::string& raw = status.raw_status;
    // See .github/instructions/onstep.instructions.md for the full :GU# status-character table,
    // verified against real OnStep firmware (Command.ino) and live hardware
    // during driver development: 'n' is only appended when tracking is NOT
    // sidereal, and 'N' is only appended when there is NO goto in progress —
    // both flags are the ABSENCE of the condition they're named for, the
    // opposite polarity of what the INDI reference driver's comments implied.
    // Unrecognized characters are ignored (forward-compatible with firmware
    // revisions); only total non-response is treated as an error upstream.
    status.is_tracking = raw.find('n') == std::string::npos;
    status.is_slewing = raw.find('N') == std::string::npos;
    status.is_at_home = raw.find('H') != std::string::npos;
    status.is_parked = raw.find('P') != std::string::npos;
    status.is_guide_active = raw.find('g') != std::string::npos;
    status.is_pulse_guide_active = raw.find('G') != std::string::npos;
    status.is_homing = raw.find('h') != std::string::npos;
    status.is_parking = raw.find('I') != std::string::npos;
    // OnStepX writes the mount type first ('E' GEM, 'K' fork, 'A' alt-az,
    // 'L' alt-alt), then the pier side: 'T' east, 'W' west, 'o' none. 'E' is
    // therefore always present on a GEM and says nothing about the pier
    // side (#1217; HM-17 traces nNpEW180 = west, nNpET1:0 = east); it is
    // what is_gem reads (#2179). Verified against OnStepX Status.command.cpp and OnStep 4.x Command.ino (the :GU#
    // builders): the type is written as exactly one of E/K/A/L (4.x: E/K/A, no L); no other :GU# flag uses
    // uppercase K, A or L ('O' is the solar rate, not alt-az), and the trailing general-error digit is '0'+code
    // with code <= 15 (Limits.cpp / Globals.h GeneralErrors), so it never reaches a letter. A find() over the frame is
    // therefore safe (#2214).
    if (raw.find('E') != std::string::npos) {
        status.mount_type = MountType::GermanEquatorial;
    } else if (raw.find('K') != std::string::npos) {
        status.mount_type = MountType::Fork;
    } else if (raw.find('A') != std::string::npos) {
        status.mount_type = MountType::AltAz;
    } else if (raw.find('L') != std::string::npos) {
        status.mount_type = MountType::AltAlt;
    }
    status.is_gem = status.mount_type == MountType::GermanEquatorial;
    // The tracking-rate letter and the compensation letters (see MountStatus). 'r' and 't' appear nowhere else in
    // the reply; '(' 'O' and 'k' are distinct from the mount-type 'K' and the pier-side 'o'.
    status.tracking_compensation = raw.find('r') != std::string::npos || raw.find('t') != std::string::npos;
    if (!status.tracking_compensation) {
        status.tracking_rate = raw.find('(') != std::string::npos   ? 1
                               : raw.find('O') != std::string::npos ? 2
                               : raw.find('k') != std::string::npos ? 3
                                                                    : 0;
    }
    // '<pulse rate><guide rate><error>' close the reply, so the pulse-guide rate digit is third from the end.
    if (raw.size() >= 3 && raw[raw.size() - 3] >= '0' && raw[raw.size() - 3] <= '9') {
        status.pulse_guide_rate_select = raw[raw.size() - 3] - '0';
    }
    // The general error closes the reply as '0' + code, 0-15, so '0' to '?' (#2296; 12, above the overhead limit, is
    // '<'). Both firmwares write the three code characters after the mount-type and pier-side letters, so it is read
    // only when the last three are all code characters; a reply without them reads as no error (-1).
    const auto is_code_char = [](char c) { return c >= '0' && c <= '?'; };
    if (raw.size() >= 3 && is_code_char(raw[raw.size() - 3]) && is_code_char(raw[raw.size() - 2]) &&
        is_code_char(raw.back())) {
        status.general_error = raw.back() - '0';
    }
    // Verified against both :GU# builders (OnStepX Status.command.cpp, OnStep 4.x Command.ino): 'F' is written only
    // for the park state (OnStepX PS_PARK_FAILED, 4.x "pIPF"[parkStatus], in place of p/I/P) and 'w' only for a GOTO
    // paused at home (OnStepX goTo.isHomePaused(), 4.x waitingHome). No other letter is either one (the pier side west
    // is 'W', the PEC character one of "/,~;^"), and the three closing characters are '0' plus a rate selection or an
    // error code of at most 15, so they cannot be either. A find() over the frame is therefore as safe as it is for the
    // mount type (#2214, #2296).
    status.is_park_failed = raw.find('F') != std::string::npos;
    status.is_waiting_at_home = raw.find('w') != std::string::npos;
    if (raw.find('T') != std::string::npos) {
        status.side_of_pier = 0;  // pier east
    } else if (raw.find('W') != std::string::npos) {
        status.side_of_pier = 1;  // pier west
    } else {
        status.side_of_pier =
            -1;  // 'o' (pier side none/unknown) or not reported — caller falls back to hour-angle calc
    }
    return status;
}

// Whether `text` can be a :GU# frame at all. Both builders (OnStepX Status.command.cpp, OnStep 4.x Command.ino)
// write letters, '(' and the PEC character (one of "/,~;^"), then three code characters '0' to '?'. A coordinate,
// angle or rate reply has a '.', '*', '+' or '-', or a ':' before those three (high-precision "16:47:30.2773",
// "-40*00:00.000", "HH:MM:SS"): the reply to an earlier command that came in after its timeout, read in place of the
// status. It has no 'g', so taken as the status it would end a MoveAxis the mount is still running.
bool is_status_frame(const std::string& text) {
    if (text.find_first_of(".*+-") != std::string::npos) {
        return false;
    }
    const auto colon = text.find(':');
    return colon == std::string::npos || colon + 3 >= text.size();
}

// Line settings shared by the probe and the connected link: 8N1 raw at
// @p speed, with HUPCL cleared so DTR stays asserted on close.
//
// OnStep firmware runs almost exclusively on Arduino/Teensy/ESP32/STM32
// boards behind CH340/CH341/CP2102/native-USB-CDC adapters. These reset the
// MCU when DTR asserts on port open (same issue as the Gemini focuser
// wrapper) -- keeping HUPCL clear means the probe's close does not drop DTR,
// so the driver's subsequent real connect() doesn't trigger a second reset.
void configure_onstep_line(struct termios& tty, speed_t speed) {
    util::make_raw_8n1(tty, speed);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
}

// Send one '#'-terminated query on an open probe link and collect the reply
// (without the '#') for at most @p budget_ms. Empty on a write failure,
// silence or a read error. The writes and reads go through the link
// (util::SerialLink, #2262); a probe judges only the bytes it got.
std::string probe_query(util::SerialLink& link, const char* cmd, int budget_ms) {
    if (!link.write_all(cmd, std::char_traits<char>::length(cmd))) {
        return "";
    }
    // Up to 31 bytes before the '#', CR/LF included; a timeout or a hangup
    // keeps what came, which then fails the identity check.
    util::ReadSpec spec;
    spec.skip.clear();
    spec.max_len = kProbeReplyMax;
    const auto r =
        util::read_until(link, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms));
    std::string resp = r.bytes;
    if (r.outcome == util::ReadOutcome::Terminator) {
        resp.pop_back();
    }
    return resp;
}

// Probe a serial port for an OnStep controller by sending :GVP# and checking
// for "OnStep" or "On-Step" in the response; on a match, also read :GVN#
// (into @p version) under the same claim, so no other scan or connect can
// take the port between the two. Returns the :GVP# identity, or "" when the
// port is not an OnStep controller or could not be opened (a refused claim
// is logged at DEBUG: the port belongs to a connected device or another
// scan is still probing it).
std::string probe_onstep_port(const std::string& port_path, std::string& version,
                              const detail::SerialScanForTesting& scan) {
    std::string error;
    util::SerialLink link = util::SerialLink::open(
        port_path, util::SerialClaimKind::Probe, kSerialOwner,
        [](struct termios& tty) { configure_onstep_line(tty, B9600); }, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("OnStep", "Not probing " + port_path + ": " + error);
        return "";
    }
    const int fd = link.fd();
    tcflush(fd, TCIOFLUSH);

    // Wait for the MCU to finish booting after the DTR-triggered reset, then
    // try the identity handshake. Two attempts: first waits for boot, second
    // is a quick retry in case the first command landed mid-boot.
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::this_thread::sleep_for(attempt == 0 ? scan.boot_wait : scan.retry_wait);
        tcflush(fd, TCIOFLUSH);

        const std::string response = probe_query(link, ":GVP#", 3000);
        if (response.find("OnStep") != std::string::npos || response.find("On-Step") != std::string::npos) {
            tcflush(fd, TCIOFLUSH);
            version = probe_query(link, ":GVN#", 2000);
            return response;
        }

        ALPACA_LOG_DEBUG("OnStep",
                         "Probe attempt " + std::to_string(attempt + 1) + " got no OnStep identity from " + port_path);
    }
    return "";
}

// The raw /dev/ttyUSB*//dev/ttyACM* fallback below has no by-id symlink name
// to filter on, so without this check it would open EVERY serial device on
// the box -- unrelated FTDI dongles, GPS receivers, or a flat panel/focuser
// sharing the same ttyUSB/ttyACM namespace -- not just OnStep-shaped
// hardware. Filters the raw fallback exactly as narrowly as the by-id loop
// below via the shared sysfs vendor-descriptor helper. Returns false --
// never probe -- if the descriptor can't be read.
bool raw_port_looks_like_onstep_candidate(const std::string& port_path, const std::string& tty_class_dir) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class_dir);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, onstep_usb_tokens());
}

// Lists /dev entries whose filename starts with prefix (e.g. "ttyUSB"),
// sorted for deterministic probe order. Unlike a fixed `for (i = 0; i < N;
// ++i)` loop over /dev/<prefix>0..N-1, this doesn't silently stop looking on
// a box with N or more matching devices already enumerated -- there's no
// hardware limit on how many USB-serial adapters can be plugged into a hub.
// Built entirely on std::error_code overloads (matching
// alpacacore::util::list_serial_by_id()'s pattern) so a mid-scan unplug ends
// the scan with whatever entries were already found instead of throwing
// filesystem_error out of the whole enumeration.
// `results` by value and filled in place (callers pass none): the caller owns it, so the closing brace here has no
// cleanup of its own.
std::vector<std::string> list_dev_nodes_with_prefix(const std::string& dev_dir, const std::string& prefix,
                                                    std::vector<std::string> results = {}) {
    std::error_code dir_ec;
    for (auto it = std::filesystem::directory_iterator(dev_dir, dir_ec);
         !dir_ec && it != std::filesystem::directory_iterator(); it.increment(dir_ec)) {
        const std::string name = it->path().filename().string();
        if (name.compare(0, prefix.size(), prefix) == 0) {
            results.push_back(it->path().string());
        }
    }
    std::sort(results.begin(), results.end());
    return results;
}

// The scan's roots and probe waits (detail::set_serial_scan_for_testing()); the defaults unless a test set them.
std::mutex& serial_scan_mutex() {
    static std::mutex m;
    return m;
}
std::optional<detail::SerialScanForTesting>& serial_scan_override() {
    static std::optional<detail::SerialScanForTesting> scan;
    return scan;
}
detail::SerialScanForTesting serial_scan_settings() {
    std::lock_guard<std::mutex> lock(serial_scan_mutex());
    return serial_scan_override().value_or(detail::SerialScanForTesting{});
}

// Never destroyed: a link still held at exit disconnects from its destructor,
// after function-local statics built later than it are gone.
std::mutex& link_loss_hook_mutex() {
    static auto* m = new std::mutex;  // NOLINT(cppcoreguidelines-owning-memory): never destroyed (exit order)
    return *m;
}

std::function<void(detail::LinkLossHookPoint)>& link_loss_hook() {
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): never destroyed (exit order)
    static auto* hook = new std::function<void(detail::LinkLossHookPoint)>;
    return *hook;
}

// Set while a test hook is installed, so the drivers' connection checks, which run on every member, skip the hook's
// mutex in production.
std::atomic<bool>& link_loss_hook_set() {
    static std::atomic<bool> set{false};
    return set;
}

void run_link_loss_hook(detail::LinkLossHookPoint point) {
    if (!link_loss_hook_set().load(std::memory_order_acquire)) {
        return;
    }
    std::function<void(detail::LinkLossHookPoint)> hook;
    {
        std::lock_guard<std::mutex> lock(link_loss_hook_mutex());
        hook = link_loss_hook();
    }
    if (hook) {
        hook(point);
    }
}

// The hook of detail::set_send_fault_for_testing(), with the same shape as the link-loss one: empty in production,
// never destroyed, and the flag spares each production write the mutex.
struct SendFault {
    std::atomic<bool> set{false};
    std::mutex mutex;
    std::function<int(const std::string&)> hook;
};

SendFault& send_fault() {
    static auto* fault = new SendFault;  // NOLINT(cppcoreguidelines-owning-memory): never destroyed (exit order)
    return *fault;
}

int send_fault_for(const std::string& data) {
    SendFault& fault = send_fault();
    if (!fault.set.load(std::memory_order_acquire)) {
        return 0;
    }
    std::function<int(const std::string&)> hook;
    {
        std::lock_guard<std::mutex> lock(fault.mutex);
        hook = fault.hook;
    }
    return hook ? hook(data) : 0;
}

// One link per controller (#2223): the live links by key, held weakly, so a link closes when its last holder lets
// go. Never destroyed (exit order, as above).
std::mutex& link_registry_mutex() {
    static auto* m = new std::mutex;  // NOLINT(cppcoreguidelines-owning-memory): never destroyed (exit order)
    return *m;
}

std::map<std::string, std::weak_ptr<OnStepProtocolWrapper>>& link_registry() {
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): never destroyed (exit order)
    static auto* registry = new std::map<std::string, std::weak_ptr<OnStepProtocolWrapper>>;
    return *registry;
}

// The controller a ConnectionInfo names: the serial port by its canonical path (a by-id symlink and the node it
// points at are one port), or the host and TCP port as typed.
std::string link_key(const ConnectionInfo& info) {
    if (info.type == ConnectionType::Network) {
        return "tcp:" + info.host + ":" + std::to_string(info.tcp_port);
    }
    std::error_code ec;
    const auto canonical = std::filesystem::canonical(info.port_path, ec);
    if (!ec) {
        return "serial:" + canonical.string();
    }
    return "serial:" + info.port_path;
}

// The focuser number of an addressed command, 1-6 (OnStepX Focuser.command.cpp: :F1...# to :F6...#).
char focuser_digit(int focuser) {
    if (focuser < 1 || focuser > 6) {
        throw AlpacaException("Invalid OnStep focuser number " + std::to_string(focuser) + " (1-6)",
                              AlpacaError::InvalidValue);
    }
    return static_cast<char>('0' + focuser);
}

// The slot of an auxiliary feature command, 1-8 (OnStepX Features.command.cpp: :GXY1# to :GXY8#).
std::string aux_slot_digit(int slot) {
    if (slot < 1 || slot > 8) {
        throw AlpacaException("Invalid OnStep auxiliary feature slot " + std::to_string(slot) + " (1-8)",
                              AlpacaError::InvalidValue);
    }
    return std::string(1, static_cast<char>('0' + slot));
}

std::string focuser_command(int focuser, const std::string& body) {
    return std::string(":F") + focuser_digit(focuser) + body + "#";
}

}  // namespace

bool is_onstepx_version(const std::string& version) {
    std::size_t digits = 0;
    while (digits < version.size() && std::isdigit(static_cast<unsigned char>(version[digits]))) ++digits;
    return digits > 0 && digits <= 4 && std::stoi(version.substr(0, digits)) >= 10;
}

std::vector<OnStepPortInfo> enumerate_onstep_ports() {
    const detail::SerialScanForTesting scan = serial_scan_settings();
    std::vector<OnStepPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    // One candidate, in scan order (#1202). A port another vendor's connected
    // device holds is never opened. A port a connected OnStep mount holds is
    // not probed either, but keeps its place in the results so the auto-detect
    // index of every other mount stays stable; a driver that picks it joins
    // that open link through acquire() (#2223), as the focuser's auto-detect does.
    auto consider = [&results, &scan](const std::string& resolved, const std::string& name) {
        switch (util::serial_candidate_use(resolved, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG("OnStep", "Skipping " + resolved + ": held by another connected device");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                ALPACA_LOG_DEBUG("OnStep", "Not probing " + resolved + ": a connected OnStep device holds it");
                results.push_back({resolved, name, ""});
                return;
            case util::SerialCandidateUse::Free:
                break;
        }
        ALPACA_LOG_INFO("OnStep", "Probing " + resolved + (name.empty() ? "" : " (" + name + ")") + "...");
        std::string version;
        const std::string identity = probe_onstep_port(resolved, version, scan);
        if (!identity.empty()) {
            ALPACA_LOG_INFO("OnStep", "Found OnStep mount on " + resolved + " (" + identity + ")");
            results.push_back({resolved, name, version});
        }
    };

    const std::filesystem::path serial_by_id(scan.by_id_dir);
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            const std::string& name = sym.name;

            bool is_candidate =
                (name.find("Prolific") != std::string::npos) || (name.find("PL2303") != std::string::npos) ||
                (name.find("067b") != std::string::npos) || (name.find("FTDI") != std::string::npos) ||
                (name.find("0403") != std::string::npos) || (name.find("CP210") != std::string::npos) ||
                (name.find("10c4") != std::string::npos) || (name.find("Silicon_Labs") != std::string::npos) ||
                (name.find("CH340") != std::string::npos) || (name.find("CH341") != std::string::npos) ||
                (name.find("1a86") != std::string::npos) || (name.find("USB_Serial") != std::string::npos) ||
                (name.find("USB-Serial") != std::string::npos) || (name.find("Arduino") != std::string::npos) ||
                (name.find("Teensy") != std::string::npos);
            if (!is_candidate) continue;

            // error_code overload: a device unplugged after the directory
            // scan leaves a dangling symlink; skip it instead of aborting
            // the whole enumeration and discarding results already found.
            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(sym.path, canon_ec).string();
            if (canon_ec) continue;
            probed.insert(resolved);
            consider(resolved, name);
        }
    }

    // Always also probe raw device nodes directly, not only when
    // /dev/serial/by-id is absent. Generic Prolific/FTDI/CP210x/CH340
    // adapters (used by OnStep's serial cable, and commonly also by other
    // devices on the same box) can report identical descriptor strings with
    // no per-device serial number, so when two such adapters are plugged in
    // at once, udev's by-id naming collides and only ONE of them gets a
    // symlink -- the other is silently absent from by-id even though the
    // directory itself exists, so the loop above never sees it. Cover BOTH
    // naming schemes here too: classic USB-serial adapters enumerate as
    // /dev/ttyUSBn, while Arduino Mega/Due/Teensy/ESP32 boards running
    // OnStep commonly enumerate as /dev/ttyACMn (native USB-CDC).
    for (const char* prefix : {"ttyUSB", "ttyACM"}) {
        for (const std::string& port : list_dev_nodes_with_prefix(scan.dev_dir, prefix)) {
            // Hot-pluggable node: it can vanish between the directory scan
            // above and here (or during the probe below). Use the
            // error_code overload so a mid-scan unplug skips this port
            // instead of throwing filesystem_error out of the whole
            // enumeration.
            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(port, canon_ec).string();
            if (canon_ec) continue;
            if (probed.count(resolved) != 0) continue;
            if (!raw_port_looks_like_onstep_candidate(resolved, scan.tty_class_dir)) continue;
            probed.insert(resolved);
            consider(resolved, "");
        }
    }

    return results;
}

class OnStepProtocolWrapper::Impl {
public:
    Impl() : connected_(false), connection_type_(ConnectionType::Serial) {
        serial_fd_ = -1;
        socket_fd_ = -1;
    }

    ~Impl() { disconnect(); }

    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
        std::lock_guard<std::mutex> lock(mutex_);

        // A lost link whose fd could not be closed when the loss was found
        // (an exchange held the mutex) is closed here, so a reconnect opens a
        // fresh link instead of finding the dead one still connected.
        if (connected_ && link_lost_) {
            disconnect_locked();
        }

        if (connected_) {
            // One link, one connection: a device that wants this controller
            // joins the link through acquire() instead of opening it again.
            throw AlpacaException("This OnStep link is already connected");
        }

        connection_type_ = info.type;
        connection_info_ = info;
        last_connect_error_.clear();

        // A saved config the catalog warned about (#380) is kept, and refused here with the field it lacks.
        if (const std::string fault = endpoint_fault(info); !fault.empty()) {
            ALPACA_LOG_ERROR("OnStep", "Not connecting: " + fault);
            last_connect_error_ = fault;
            return false;
        }

        bool success = false;
        if (info.type == ConnectionType::Serial) {
            success = connect_serial(info.port_path, info.baud_rate);
        } else {
            success = connect_network(info, cancel);
        }

        connected_ = success;
        if (success) {
            // Only a successful connect (or disconnect()) clears the loss
            // text; the driver's relink calls disconnect() first (decision
            // 0009 point 5). The stamps stay for the reconnecting driver.
            clear_loss();
            mark_alive();
        }
        return success;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
        clear_loss();
    }

    // acquire() replacing a lost link on the same key: its port is released for the fresh one, and the loss and
    // its reason stay for the holders that have not let go yet (decision 0009 rule 5).
    void close_lost_link() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_ && link_lost_) {
            disconnect_locked();
        }
    }

    std::unique_lock<std::recursive_mutex> hold_sequence() {
        return std::unique_lock<std::recursive_mutex>(sequence_mutex_);
    }

    const ConnectionInfo& connection_info() const { return connection_info_; }

    void disconnect_locked() {
        if (!connected_) {
            return;
        }
        {
            // Down, node cleared and generation bumped in one step, before the
            // port closes: a link_alive() that took its snapshot before this
            // cannot record a loss after it (open-astro#1289). connected_ is
            // published first, so link_alive() never reports a closing fd as live.
            std::lock_guard<std::mutex> id_lock(link_id_mutex_);
            connected_ = false;
            link_path_.clear();
            link_socket_fd_ = -1;
            ++link_generation_;
        }
        run_link_loss_hook(detail::LinkLossHookPoint::DisconnectBeforeClose);
        if (connection_type_ == ConnectionType::Serial) {
            disconnect_serial();
        } else {
            disconnect_network();
        }
        blind_ack_until_.reset();
    }

    // ── Link loss (decision 0009, #1241) ──

    // Decision 0005 (#1378): the loss and last-alive stamps read the clock of
    // the driver that uses this process-wide wrapper, so the driver's #521
    // outage is measured on one clock. Default: the process clock. A stamp
    // taken on another clock means nothing on the new one, so a change of
    // clock forgets them (#1460); production keeps one clock throughout.
    void set_task_clock(util::TaskClock& c) {
        if (clock_.exchange(&c) != &c) {
            forget_clock_stamps();
        }
    }
    void release_task_clock(util::TaskClock& c) {
        util::TaskClock* expected = &c;
        if (&c != &util::default_task_clock() &&
            clock_.compare_exchange_strong(expected, &util::default_task_clock())) {
            forget_clock_stamps();
        }
    }

    bool link_alive() {
        if (!connected_) {
            return false;
        }
        if (link_lost_) {
            // A loss found while an exchange held the fd: close it now if
            // nothing does, so the replugged adapter can take the old name.
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            // Re-checked under the lock: a connect may have cleared the loss
            // and opened a fresh link in between.
            if (lock.owns_lock() && connected_ && link_lost_) {
                disconnect_locked();
            }
            return false;
        }
        bool present = true;
        std::uint64_t generation = 0;
        std::string reason;
        {
            std::lock_guard<std::mutex> id_lock(link_id_mutex_);
            generation = link_generation_;
            if (!link_path_.empty()) {
                struct stat st {};
                if (::stat(link_path_.c_str(), &st) != 0) {
                    // Only a path that is gone counts; a transient lookup
                    // error (EACCES, EINTR) is not evidence of loss.
                    present = !(errno == ENOENT || errno == ENOTDIR);
                } else {
                    present = st.st_dev == link_dev_ && st.st_ino == link_ino_;
                }
                if (!present) {
                    reason = "the adapter at " + link_path_ + " was removed or re-enumerated";
                }
            } else if (link_socket_fd_ >= 0) {
                // The fd is recorded under this lock and cleared under it before the close (disconnect_locked()),
                // so it is still open here. A hangup is a lost link at once, as a removed node is (#2220).
                present = !socket_hung_up(link_socket_fd_);
                if (!present) {
                    reason = "the controller at " + link_endpoint_ + " closed the connection";
                }
            }
        }
        if (present) {
            mark_alive();
            return connected_;
        }
        run_link_loss_hook(detail::LinkLossHookPoint::AliveBeforeRecord);
        // Nothing holds mutex_ here, so a Disconnect or a reconnect can have
        // run since the stat(). Record the loss only for the link that was
        // checked: otherwise a deliberate Disconnect would leave a loss (and
        // the next Connect would send the #521 stops), or a relink would see
        // its fresh link marked lost and closed (open-astro#1289).
        if (!note_loss_if_current(generation, reason)) {
            return connected_ && !link_lost_;
        }
        run_link_loss_hook(detail::LinkLossHookPoint::AliveBeforeClose);
        // Best effort: an exchange in progress will find the loss itself.
        // Re-checked under the lock: a relink may have opened a fresh link
        // since the record, and a successful connect clears the loss.
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (lock.owns_lock() && connected_ && link_lost_) {
            disconnect_locked();
        }
        return connected_ && !link_lost_;
    }

    std::string link_lost_reason() const {
        std::lock_guard<std::mutex> lock(loss_mutex_);
        return link_lost_ ? lost_reason_ : std::string{};
    }

    std::optional<std::chrono::steady_clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    std::optional<std::chrono::steady_clock::time_point> consume_last_alive_before_loss() {
        std::lock_guard<std::mutex> lock(loss_mutex_);
        auto at = alive_before_loss_;
        alive_before_loss_.reset();
        return at;
    }

    std::string last_connect_error() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_connect_error_;
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    std::string send_command(const std::string& command, bool require_hash_terminator, int timeout_ms_override) {
        run_link_loss_hook(detail::LinkLossHookPoint::BeforeExchange);    // a test lands a sibling's exchange here
        std::lock_guard<std::recursive_mutex> sequence(sequence_mutex_);  // no other device's turn inside a Sequence
        std::lock_guard<std::mutex> lock(mutex_);
        require_live_link_locked();

        std::string full_command = normalize_command(command);

        // Discard any stale bytes before sending — anything already in the
        // receive buffer predates our write and would garble this command's
        // response framing if left in place (a reply that came after its
        // timeout, or the rest of an overlong one). Over TCP that is a read
        // that does not wait, and a hangup it meets loses the link.
        if (connection_type_ == ConnectionType::Serial) {
            if (serial_fd_ >= 0) {
                tcflush(serial_fd_, TCIFLUSH);
            }
        } else if (blind_ack_until_) {
            const auto remaining =
                std::chrono::ceil<std::chrono::milliseconds>(*blind_ack_until_ - std::chrono::steady_clock::now());
            drain_stale(std::max(std::chrono::milliseconds::zero(), remaining));
        } else {
            discard_pending_socket_input_locked();
        }

        if (!write_data(full_command)) {
            fail_write_locked();
        }

        int timeout_ms = timeout_ms_override;
        if (timeout_ms <= 0) {
            timeout_ms = connection_info_.response_timeout_ms;
        }
        if (timeout_ms <= 0) {
            timeout_ms = kDefaultResponseTimeoutMs;
        }
        std::string response = read_response(require_hash_terminator, timeout_ms);
        ALPACA_LOG_TRACE("OnStep", "CMD " + full_command + " RESP " + response);
        return response;
    }

    void send_command_blind(const std::string& command, bool drain_ack = true) {
        std::lock_guard<std::recursive_mutex> sequence(sequence_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        require_live_link_locked();

        std::string full_command = normalize_command(command);
        ALPACA_LOG_TRACE("OnStep", "CMD " + full_command + " (blind)");

        if (!write_data(full_command)) {
            fail_write_locked();
        }

        if (!drain_ack && connection_type_ != ConnectionType::Serial) {
            // #3062: over TCP each drain waits a whole 200 ms read slice, so
            // AbortSlew's five stops took 1 s. A stop that is not the last of
            // its run leaves its ack window open: the next blind command's
            // drain (a full slice after a later write) or the next exchange
            // (send_command() above) takes it.
            blind_ack_until_ = std::chrono::steady_clock::now() + read_slice();
            return;
        }

        // Many OnStep "blind" commands still ack with a stray byte on some
        // firmware. Drain whatever arrives within a short window rather than
        // leaving it to corrupt the next command's response framing — the
        // same lesson learned from iOptron's blind-command handling. Each
        // read waits a full kSerialReadSliceMs (100ms) when nothing arrives
        // regardless of this budget, so a lower value here still costs one
        // full read slice — kept short so that AbortSlew's five
        // sequential blind commands (:Q# + four :Qx#) stay under ASCOM's
        // 1.0s STANDARD response target instead of stacking multiple cycles
        // each (confirmed against real hardware: 120ms here cost ~1.04s
        // total; 50ms costs one read cycle per command, ~0.5s total).
        drain_stale(read_slice());
    }

    // Discard whatever the mount sends now: wait up to first_byte_wait for a
    // first byte (zero takes only what is already buffered), then read on until a read slice passes
    // with none, as the byte-at-a-time loop did, for at most kDrainCap. A line
    // still busy at the cap ends the drain without an error, like a quiet one;
    // its rest stays in the line. A hangup loses the link, on the tty and over
    // TCP (#2220).
    void drain_stale(std::chrono::milliseconds first_byte_wait) {
        blind_ack_until_.reset();  // a drain takes whatever a blind command's ack window holds
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::IdleGap;
        spec.idle_gap = read_slice();
        spec.first_byte_timeout = first_byte_wait;
        spec.skip.clear();  // every byte is stale, CR/LF included
        spec.max_len = kMaxDrainLen;
        // The deadline only ends a line that never goes idle.
        const auto r = checked_read(spec, std::chrono::steady_clock::now() + kDrainCap);
        if (r.outcome == util::ReadOutcome::Timeout && !r.bytes.empty()) {
            ALPACA_LOG_DEBUG("OnStep", "Stale-input drain stopped at its " + std::to_string(kDrainCap.count()) +
                                           " ms cap with the line still busy (" + std::to_string(r.bytes.size()) +
                                           " bytes discarded)");
        }
    }

    // ── High-level protocol operations ──

    std::string get_product_name() { return send_command(":GVP#", true, 0); }

    std::string get_version_number() { return send_command(":GVN#", true, 0); }

    std::string get_product_description() { return send_command(":GVC#", true, 0); }

    std::optional<int> get_mount_coords_mode() {
        // Bare digit, no '#' (OnStepX sets suppressFrame for :GXEE#).
        const std::string reply = send_command(":GXEE#", false, kSetAckTimeoutMs);
        if (reply.size() == 1 && reply[0] >= '0' && reply[0] <= '2') {
            return reply[0] - '0';
        }
        return std::nullopt;
    }

    // The pier-side settings (#2179), all '#'-terminated reads; a reply that does not parse is "unknown", never a
    // guess. A read that gets no reply throws, as every read does.
    std::optional<char> get_preferred_pier_side() {
        const std::string reply = send_command(":GX96#", true, kSetAckTimeoutMs);
        if (reply.size() == 1 && (reply[0] == 'E' || reply[0] == 'W' || reply[0] == 'B' || reply[0] == 'A')) {
            return reply[0];
        }
        return std::nullopt;
    }

    std::optional<bool> get_pier_flips_enabled() {
        const std::string reply = send_command(":GX94#", true, kSetAckTimeoutMs);
        if (reply.size() == 1 && reply[0] >= '0' && reply[0] <= '2') {
            return true;
        }
        if (reply.size() == 3 && reply[0] >= '0' && reply[0] <= '2' && reply[1] == ' ' && reply[2] == 'N') {
            return false;
        }
        return std::nullopt;
    }

    std::optional<int> get_meridian_limit_minutes(bool east) {
        return parse_whole_number(send_command(east ? ":GXE9#" : ":GXEA#", true, kSetAckTimeoutMs));
    }

    std::optional<int> get_axis1_limit_degrees(bool maximum) {
        return parse_whole_number(send_command(maximum ? ":GXEw#" : ":GXEe#", true, kSetAckTimeoutMs));
    }

    // A bare '1'/'0' with no '#' (OnStep 4.x suppresses the frame; OnStepX answers numerically). Anything else is
    // unknown.
    std::optional<bool> get_bare_flag(const char* command) {
        const std::string reply = send_command(command, false, kSetAckTimeoutMs);
        if (reply == "1") {
            return true;
        }
        if (reply == "0") {
            return false;
        }
        return std::nullopt;
    }

    std::optional<bool> get_tangent_arm() { return get_bare_flag(":GXEF#"); }

    std::optional<bool> get_sector_gear() { return get_bare_flag(":GXEG#"); }

    std::optional<double> get_base_slew_degrees_per_second() {
        const auto us_per_step = parse_decimal(send_command(":GX93#", true, kSetAckTimeoutMs), false);
        if (!us_per_step || !std::isfinite(*us_per_step) || !(*us_per_step > 0.0)) {
            return std::nullopt;
        }
        const auto steps_per_degree = parse_decimal(send_command(":GXE4#", true, kSetAckTimeoutMs), false);
        if (!steps_per_degree || !std::isfinite(*steps_per_degree) || !(*steps_per_degree > 0.0)) {
            return std::nullopt;
        }
        // Finite and above 0: parse_decimal() reads at most 24 characters, so each reading is in [1e-23, 1e24) and
        // the product in [1e-46, 1e48).
        return 1e6 / (*us_per_step * *steps_per_degree);
    }

    Position get_position() {
        Position pos;
        // :GRa#/:GDe# request OnStep's high-precision reply variants
        // (HH:MM:SS.SSSS# / sDD*MM:SS.SSSS#, 0.0001s / 0.001" resolution)
        // instead of the whole-second/whole-arcsecond :GR#/:GD# forms.
        // :GR#'s 1-second RA resolution (~15" at the equator) is too coarse
        // for ConformU's PulseGuide tolerance (0.07 s) on short (2-5s) guide
        // pulses — confirmed against real hardware (firmware "On-Step"
        // v10.23a responds to :GRa# with fractional seconds).
        std::string ra_resp = send_command(":GRa#", true, 0);
        std::string dec_resp = send_command(":GDe#", true, 0);
        auto ra = parse_sexagesimal(ra_resp);
        auto dec = parse_sexagesimal(dec_resp);
        if (!ra.has_value() || !dec.has_value()) {
            throw AlpacaException("Invalid OnStep position response");
        }
        pos.ra_hours = ra.value();
        pos.dec_degrees = dec.value();
        return pos;
    }

    AltAz get_alt_az() {
        AltAz altaz;
        auto alt = parse_sexagesimal(send_command(":GA#", true, 0));
        auto az = parse_sexagesimal(send_command(":GZ#", true, 0));
        if (!alt.has_value() || !az.has_value()) {
            throw AlpacaException("Invalid OnStep Alt/Az response");
        }
        altaz.altitude_degrees = alt.value();
        altaz.azimuth_degrees = az.value();
        return altaz;
    }

    AltitudeLimits get_altitude_limits() {
        auto horizon = parse_sexagesimal(send_command(":Gh#", true, 0));
        auto overhead = parse_sexagesimal(send_command(":Go#", true, 0));
        if (!horizon.has_value() || !overhead.has_value()) {
            throw AlpacaException("Invalid OnStep altitude limit response");
        }
        AltitudeLimits limits;
        limits.horizon_degrees = horizon.value();
        limits.overhead_degrees = overhead.value();
        return limits;
    }

    MountStatus get_status() {
        std::string reply = send_command(":GU#", true, 0);
        if (!is_status_frame(reply)) {
            throw AlpacaException("Invalid OnStep status response");
        }
        return parse_status(std::move(reply));
    }

    void set_target_ra(double ra_hours) {
        // :Sr#/:Sd# are the same "bare '1', no '#'" ack pattern as
        // :St#/:Sg# (see set_latitude()) — confirmed against real hardware:
        // every slew (sync and async) sets target RA/Dec first, so this bug
        // surfaced as SlewToCoordinatesAsync timing out.
        std::string response = send_command(format_target_ra(ra_hours), false, kSetAckTimeoutMs);
        if (response != "1") {
            throw AlpacaException("Mount rejected target right ascension");
        }
    }

    void set_target_dec(double dec_degrees) {
        std::string response = send_command(format_target_dec(dec_degrees), false, kSetAckTimeoutMs);
        if (response != "1") {
            throw AlpacaException("Mount rejected target declination");
        }
    }

    std::string slew_to_target() {
        // Same bare-digit-no-'#' ack as the :S-prefixed setters (see
        // set_latitude()) — confirmed against real firmware (Command.ino:
        // the :MS# handler explicitly sets supress_frame=true) and hardware
        // (the mount visibly started slewing while this call sat waiting
        // for a '#' that was never coming).
        // One digit: "0" means the slew was accepted; 1-9 is the refusal reason
        // (OnStep Command.ino, OnStepX Goto.command.cpp), which the driver reports (#1379).
        return send_command(":MS#", false, kSetAckTimeoutMs);
    }

    std::string goto_current_position_on_side(char side) {
        // :MNe#/:MNw# (OnStepX Goto.command.cpp): GOTO the current RA/Dec on the east or west side of the pier.
        // The reply is one digit with no '#' (suppressFrame, like :MS#); "0" accepted, 1-9 the :MS# refusal codes.
        return send_command(side == 'e' ? ":MNe#" : ":MNw#", false, kSetAckTimeoutMs);
    }

    std::string sync_to_target() {
        // "N/A#" on success, "En#" on a refusal (n the :MS# digit); the driver
        // reads it (#1379). Classic LX200 firmware returns an object name instead.
        return send_command(":CM#", true, 0);
    }

    void abort_slew(bool drain_ack) { send_command_blind(":Q#", drain_ack); }

    // :To#/:Tn# (originally guessed from the INDI driver's tracking-
    // compensation switches) do NOT toggle sidereal tracking — verified
    // against real OnStep firmware (Command.ino) and live hardware: :To#
    // only enables RA rate compensation ('t'/'s' appear in :GU#'s status but
    // 'n' — "not tracking sidereal" — never clears). The real control is
    // :ST[freq]# (set tracking rate in Hz, legacy AC-mains-relative units,
    // ignored while slewing): freq < 0.1 stops tracking (TrackingNone);
    // otherwise trackingState becomes TrackingSidereal and the rate is
    // freq/60.0/1.00273790935. Solving for an exact 1.0x (sidereal) result
    // gives freq = 60.0 * 1.00273790935.
    //
    // OnStepX: :Te# starts tracking at the selected rate (:ST sets the rate to sidereal, Mount.command.cpp
    // af1d26bf, which would cancel a lunar, solar or King selection).
    void start_tracking(bool use_enable_command) { send_command_blind(use_enable_command ? ":Te#" : ":ST60.164275#"); }

    // A numeric reply: one bare digit, no '#' (OnStepX ProcessCmds.cpp).
    bool set_tracking_checked(bool on, bool use_enable_command) {
        const char* const start = use_enable_command ? ":Te#" : ":ST60.164275#";
        const std::string reply = send_command(on ? start : ":ST0#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    // :TQ# :TL# :TS# :TK# have no reply (Mount.command.cpp, af1d26bf).
    void set_tracking_rate(int rate) {
        static constexpr const char* kCommands[] = {":TQ#", ":TL#", ":TS#", ":TK#"};
        if (rate < 0 || rate > 3) {
            throw AlpacaException("Invalid OnStep tracking rate");
        }
        send_command_blind(kCommands[rate]);
    }

    // "60.16427#", or "0#" when not tracking.
    std::optional<double> get_tracking_rate_hz() {
        return parse_decimal(send_command(":GT#", true, kSetAckTimeoutMs), /*require_fraction=*/false);
    }

    // :SXTR,n.n# / :SXTD,n.n#: a numeric reply, one bare digit (Mount.command.cpp, af1d26bf).
    bool set_rate_offset(char axis, double arcsec_per_sidereal_second) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), ":SXT%c,%.6f#", axis, arcsec_per_sidereal_second);
        const std::string reply = send_command(buf, false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    std::optional<double> get_rate_offset(char axis) {
        const char* const command = axis == 'R' ? ":GXTR#" : ":GXTD#";
        return parse_decimal(send_command(command, true, kSetAckTimeoutMs), /*require_fraction=*/true);
    }

    std::optional<double> get_pulse_guide_rate() {
        const auto rate = parse_decimal(send_command(":GX90#", true, kSetAckTimeoutMs), /*require_fraction=*/true);
        if (!rate || !(*rate > 0.0)) {
            return std::nullopt;
        }
        return rate;
    }

    bool park() {
        // Bare digit, no '#' (OnStepX numeric reply): '1' accepted, '0' refused.
        const std::string reply = send_command(":hP#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    bool set_park() {
        const std::string reply = send_command(":hQ#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    bool unpark() {
        const std::string reply = send_command(":hR#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    void find_home() { send_command_blind(":hC#"); }

    std::optional<int> get_last_command_error() {
        std::string reply;
        try {
            reply = send_command(":GE#", true, kSetAckTimeoutMs);
        } catch (const AlpacaException&) {
            if (!connected_ || link_lost_) {
                throw;  // the link went: not an unknown code
            }
            return std::nullopt;
        }
        if (reply.size() != 2 || !std::isdigit(static_cast<unsigned char>(reply[0])) ||
            !std::isdigit(static_cast<unsigned char>(reply[1]))) {
            return std::nullopt;
        }
        return (reply[0] - '0') * 10 + (reply[1] - '0');
    }

    void declare_link_lost(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_) {
            return;
        }
        note_loss(reason);
        disconnect_locked();
    }

    void select_max_slew_rate() { send_command_blind(":RS#"); }

    void move_axis_start(int direction, double rate_deg_per_sec) {
        static constexpr const char* kCommands[] = {":Mn#", ":Ms#", ":Me#", ":Mw#"};
        if (direction < 0 || direction > 3) {
            throw AlpacaException("Invalid OnStep move-axis direction");
        }
        // :RA[n.n]#/:RE[n.n]# set a true arbitrary custom rate (real
        // degrees/second) for the RA/Dec axis respectively — confirmed
        // against Command.ino: setting one flags currentGuideRate=-1, and
        // :Mn#/:Ms#/:Me#/:Mw# then resolve through enableGuideRate(-1),
        // which uses this custom rate rather than a discrete preset. This is
        // OnStep's actual ASCOM-MoveAxis-oriented rate command; the discrete
        // :RG#/:RC#/:RM#/:RS#/:Rn# presets are for the hand-paddle UI, not
        // arbitrary client-requested rates.
        const bool ra_axis = (direction == 2 || direction == 3);  // East/West
        char rate_buf[32];
        std::snprintf(rate_buf, sizeof(rate_buf), ra_axis ? ":RA%.4f#" : ":RE%.4f#", std::abs(rate_deg_per_sec));
        send_command_blind(rate_buf);
        send_command_blind(kCommands[direction]);
    }

    void move_axis_stop(int direction, bool drain_ack) {
        static constexpr const char* kCommands[] = {":Qn#", ":Qs#", ":Qe#", ":Qw#"};
        if (direction < 0 || direction > 3) {
            throw AlpacaException("Invalid OnStep move-axis direction");
        }
        send_command_blind(kCommands[direction], drain_ack);
    }

    void pulse_guide(int direction, int duration_ms) {
        static constexpr const char kCodes[] = {'n', 's', 'e', 'w'};
        if (direction < 0 || direction > 3) {
            throw AlpacaException("Invalid OnStep pulse guide direction");
        }
        // Defence in depth: the driver rejects anything past kMaxPulseGuideMs
        // (onstep_telescope_driver.cpp) first; keep the two limits equal.
        int clamped = std::clamp(duration_ms, 0, 9999);
        char buf[16];
        std::snprintf(buf, sizeof(buf), ":Mg%c%04d#", kCodes[direction], clamped);
        // Fire-and-forget: the mount times the pulse internally and does not
        // send a response for this command.
        send_command_blind(buf);
    }

    SiteInfo get_site_info() {
        SiteInfo info;
        auto lat = parse_sexagesimal(send_command(":Gt#", true, 0));
        auto lon = parse_sexagesimal(send_command(":Gg#", true, 0));
        if (!lat.has_value() || !lon.has_value()) {
            throw AlpacaException("Invalid OnStep site info response");
        }
        info.latitude_degrees = lat.value();
        // :Gg# echoes back whatever was stored by :Sg# — negated (West-
        // positive) per format_longitude() — negate again here so this
        // wrapper's public API stays in ASCOM's East-positive convention.
        info.longitude_degrees = -lon.value();
        return info;
    }

    void set_latitude(double latitude_degrees) {
        // :St#/:Sg#-style "set" commands ack with a bare "1" and NO trailing
        // '#' on real OnStep firmware (confirmed against hardware — unlike
        // the ':G'-prefixed getters, which do terminate with '#'). Requiring
        // a hash terminator here waited out the full response timeout on
        // every call despite the ack having already arrived.
        std::string response = send_command(format_latitude(latitude_degrees), false, kSetAckTimeoutMs);
        if (response != "1") {
            throw AlpacaException("Mount rejected site latitude");
        }
    }

    void set_longitude(double longitude_degrees) {
        std::string response = send_command(format_longitude(longitude_degrees), false, kSetAckTimeoutMs);
        if (response != "1") {
            throw AlpacaException("Mount rejected site longitude");
        }
    }

    TimeInfo get_time() {
        TimeInfo info;
        std::string time_resp = send_command(":GL#", true, 0);
        auto time_val = parse_sexagesimal(time_resp);
        if (!time_val.has_value()) {
            throw AlpacaException("Invalid OnStep local time response");
        }
        double hours = time_val.value();
        if (hours < 0.0 || hours >= 24.0) {
            throw AlpacaException("Invalid OnStep local time response");  // e.g. "25:00:00" (#1626 follow-up)
        }
        info.hour = static_cast<int>(hours);
        double rem_min = (hours - info.hour) * 60.0;
        info.minute = static_cast<int>(rem_min);
        info.second = static_cast<int>(std::lround((rem_min - info.minute) * 60.0));

        std::string date_resp = send_command(":GC#", true, 0);
        // "MM/DD/YY" — not a sexagesimal value, parse directly.
        // A reply that does not parse throws instead of leaving the defaults
        // (2000-01-01, offset 0) to be stored as the mount's clock (#1626).
        int mm = 0;
        int dd = 0;
        int yy = -1;
        // The 1..12 and 1..31 bounds come first: std::chrono::month and day keep
        // only 0..255, so 257 would wrap and pass the calendar check.
        if (std::sscanf(date_resp.c_str(), "%d/%d/%d", &mm, &dd, &yy) != 3 || yy < 0 || yy > 99 || mm < 1 || mm > 12 ||
            dd < 1 || dd > 31 ||
            !std::chrono::year_month_day{std::chrono::year{2000 + yy}, std::chrono::month{static_cast<unsigned>(mm)},
                                         std::chrono::day{static_cast<unsigned>(dd)}}
                 .ok()) {  // a real calendar date: 13/40 and 02/31 are refused too
            throw AlpacaException("Invalid OnStep date response");
        }
        info.month = mm;
        info.day = dd;
        info.year = yy;

        auto offset = parse_sexagesimal(send_command(":GG#", true, 0));
        if (!offset.has_value()) {
            throw AlpacaException("Invalid OnStep UTC offset response");
        }
        info.utc_offset_hours = offset.value();
        return info;
    }

    void set_time(const TimeInfo& info) {
        // :SG goes first. OnStepX reads :SL and :SC as local time and converts them to UT1 with the timezone it
        // already holds (Site.command.cpp :SC ~146 and :SL ~197: UT1ToLocal(now), set the field, localToUT1()); :SG
        // (~166) only stores location.timezone and leaves UT1 alone. Sent after them, a non-zero stored offset put
        // UT that many hours off until the next connect.
        // :SG# expects "sHH#" or "sHH:MM#" with MM restricted to :00/:30/:45
        // (parsed via a strict integer-hours-then-optional-fixed-minutes
        // scanner, not a decimal float) — confirmed against real firmware
        // (Command.ino) and hardware: the previous "%+05.1f" ("+01.0")
        // format was accepted-looking but silently rejected ("0" ack) by
        // the mount every time.
        const char offset_sign = info.utc_offset_hours < 0.0 ? '-' : '+';
        const double abs_offset_hours = std::abs(info.utc_offset_hours);
        const int offset_whole_hours = static_cast<int>(abs_offset_hours);
        const double offset_frac_hours = abs_offset_hours - offset_whole_hours;
        char offset_buf[24];
        if (offset_frac_hours >= 0.7) {
            std::snprintf(offset_buf, sizeof(offset_buf), ":SG%c%d:45#", offset_sign, offset_whole_hours);
        } else if (offset_frac_hours >= 0.4) {
            std::snprintf(offset_buf, sizeof(offset_buf), ":SG%c%d:30#", offset_sign, offset_whole_hours);
        } else {
            std::snprintf(offset_buf, sizeof(offset_buf), ":SG%c%d#", offset_sign, offset_whole_hours);
        }
        std::string offset_response = send_command(offset_buf, false, kSetAckTimeoutMs);
        if (offset_response != "1") {
            throw AlpacaException("Mount rejected UTC offset");
        }

        // See set_latitude() — :S-prefixed "set" commands ack with a bare
        // "1" and no '#' terminator on real hardware.
        char time_buf[24];
        std::snprintf(time_buf, sizeof(time_buf), ":SL%02d:%02d:%02d#", info.hour, info.minute, info.second);
        std::string time_response = send_command(time_buf, false, kSetAckTimeoutMs);
        if (time_response != "1") {
            throw AlpacaException("Mount rejected local time");
        }

        char date_buf[24];
        std::snprintf(date_buf, sizeof(date_buf), ":SC%02d/%02d/%02d#", info.month, info.day, info.year % 100);
        // :SC# on real LX200/OnStep firmware answers with two "1"-prefixed
        // strings (update-in-progress messages) rather than a single "1" —
        // tolerate any non-empty response rather than an exact match.
        std::string date_response = send_command(date_buf, false, kSetAckTimeoutMs);
        if (date_response.empty()) {
            throw AlpacaException("Mount rejected local date");
        }
    }

    // ── Focuser (OnStepX Focuser.command.cpp, af1d26bf; #2223) ──

    std::optional<FocuserStatus> focuser_status(int focuser) {
        // numericReply=false: "M3#" / "S3#". A controller without focuser n passes the command on and answers the
        // unknown-command "0", a bare digit, so the read does not need the '#'.
        const std::string reply = send_command(focuser_command(focuser, "T"), false, kSetAckTimeoutMs);
        if (reply.size() == 2 && (reply[0] == 'M' || reply[0] == 'S') && reply[1] >= '0' && reply[1] <= '9') {
            return FocuserStatus{reply[0] == 'M', reply[1] - '0'};
        }
        return std::nullopt;
    }

    std::optional<long> focuser_steps(int focuser, const char* what) {
        return parse_steps(send_command(focuser_command(focuser, what), true, kSetAckTimeoutMs));
    }

    std::optional<double> focuser_microns_per_step(int focuser) {
        const auto value = parse_decimal(send_command(focuser_command(focuser, "u"), true, kSetAckTimeoutMs),
                                         /*require_fraction=*/false);
        if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
            return std::nullopt;
        }
        return value;
    }

    std::optional<double> focuser_temperature(int focuser) {
        // "%3.1f" of the sensor channel, NAN with no probe ("nan"), which parse_decimal() refuses.
        const auto value = parse_decimal(send_command(focuser_command(focuser, "t"), true, kSetAckTimeoutMs),
                                         /*require_fraction=*/false);
        if (!value || !std::isfinite(*value)) {
            return std::nullopt;
        }
        return value;
    }

    std::optional<bool> focuser_temp_comp(int focuser) {
        // numericReply=true: a bare '1' enabled, '0' disabled (CE_0).
        const std::string reply = send_command(focuser_command(focuser, "c"), false, kSetAckTimeoutMs);
        if (reply == "1") {
            return true;
        }
        if (reply == "0") {
            return false;
        }
        return std::nullopt;
    }

    bool focuser_numeric(int focuser, const std::string& body) {
        const std::string reply = send_command(focuser_command(focuser, body), false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    void focuser_halt(int focuser) { send_command_blind(focuser_command(focuser, "Q")); }

    // ── Rotator (OnStepX Rotator.command.cpp, af1d26bf; #2221) ──

    std::optional<char> rotator_capability() {
        // numericReply=false: "D#" or "R#" (a firmware built with a rotator; Rotator.command.cpp), "N#" without one.
        // A firmware that does not know :GX98# answers the unknown-command "0", a bare digit.
        const std::string reply = send_command(":GX98#", false, kSetAckTimeoutMs);
        if (reply == "R" || reply == "D") {
            return reply[0];
        }
        return std::nullopt;
    }

    std::optional<RotatorStatus> rotator_status() {
        // numericReply=false: "M3#" while it moves, else "S" then "D" (derotation on) and "R" (derotator reversed)
        // then the goto-rate digit: "S3#", "SD3#", "SDR3#". A firmware without the rotator answers a bare "0".
        const std::string reply = send_command(":rT#", false, kSetAckTimeoutMs);
        if (reply.size() < 2 || reply.size() > 4 || reply.back() < '0' || reply.back() > '9') {
            return std::nullopt;
        }
        const std::string flags = reply.substr(0, reply.size() - 1);
        RotatorStatus status;
        status.goto_rate = reply.back() - '0';
        if (flags == "M") {
            status.moving = true;
        } else if (flags == "S" || flags == "SD" || flags == "SR" || flags == "SDR") {
            status.derotating = flags.find('D') != std::string::npos;
            status.derotation_reversed = flags.find('R') != std::string::npos;
        } else {
            return std::nullopt;
        }
        return status;
    }

    std::optional<double> rotator_angle() {
        // convert.doubleToDms(..., fullRange=true, signPresent=true, PM_LOW): "+123*45#", "-045*30#". The sign and
        // the '*' are required, so the unknown-command "0" never reads as 0 degrees.
        const std::string reply = send_command(":rG#", true, kSetAckTimeoutMs);
        if (reply.size() < 4 || (reply[0] != '+' && reply[0] != '-') || reply.find('*') == std::string::npos) {
            return std::nullopt;
        }
        const auto degrees = util::parse_sexagesimal(reply);
        if (!degrees || !std::isfinite(*degrees)) {
            return std::nullopt;
        }
        return degrees;
    }

    std::optional<long> rotator_limit(const char* command) {
        // "%ld" of the rounded limit in degrees.
        return parse_steps(send_command(command, true, kSetAckTimeoutMs));
    }

    std::optional<double> rotator_degrees_per_step() {
        const auto value = parse_decimal(send_command(":rD#", true, kSetAckTimeoutMs), /*require_fraction=*/false);
        if (!value || !std::isfinite(*value) || !(*value > 0.0)) {
            return std::nullopt;
        }
        return value;
    }

    bool rotator_goto(double degrees) {
        // :rS takes an optional sign, then "DDD*MM:SS" (Convert::dmsToDouble without a sign, 0-360 degrees); the
        // reply is the numeric '1' or '0'.
        const std::string reply =
            send_command(":rS" + util::format_dms(degrees, 3, '*') + "#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

    void rotator_halt() { send_command_blind(":rQ#"); }

    // ── Auxiliary features (OnStepX Features.command.cpp, af1d26bf; #2222) ──

    std::optional<std::string> aux_feature_slots() {
        // numericReply=false: eight '0'/'1', '#'-terminated. A firmware without the features answers a bare "0".
        std::string reply = send_command(":GXY0#", false, kSetAckTimeoutMs);
        if (reply.empty() || reply.size() > 8 || reply.find_first_not_of("01") != std::string::npos) {
            return std::nullopt;
        }
        return reply;
    }

    std::optional<AuxFeature> aux_feature(int slot) {
        // "name,purpose#", the name cut to 10 characters; a slot that is off answers CE_0, the bare "0". The name may
        // hold a ',', so the purpose is after the last one.
        const std::string reply = send_command(":GXY" + aux_slot_digit(slot) + "#", false, kSetAckTimeoutMs);
        const auto comma = reply.rfind(',');
        if (comma == std::string::npos) {
            return std::nullopt;
        }
        const auto purpose = parse_steps(reply.substr(comma + 1));
        if (!purpose || *purpose < 0 || *purpose > 99) {
            return std::nullopt;
        }
        return AuxFeature{reply.substr(0, comma), static_cast<int>(*purpose)};
    }

    std::optional<long> aux_feature_value(int slot) {
        // A switch or analog output: "value", a dew heater: "enabled,zero,span,deltaT", each with ";volts,amps,flags"
        // appended when power monitoring is built in. The first field is the value.
        const std::string reply = send_command(":GXX" + aux_slot_digit(slot) + "#", true, kSetAckTimeoutMs);
        return parse_steps(reply.substr(0, reply.find_first_of(",;")));
    }

    bool set_aux_feature_value(int slot, long value) {
        const std::string reply =
            send_command(":SXX" + aux_slot_digit(slot) + ",V" + std::to_string(value) + "#", false, kSetAckTimeoutMs);
        return !reply.empty() && reply[0] == '1';
    }

private:
    // By value and edited in place: no local for the closing brace to clean up.
    static std::string normalize_command(std::string full) {
        if (full.empty() || full.front() != ':') {
            full = ":" + full;
        }
        if (full.back() != '#') {
            full += "#";
        }
        return full;
    }

    bool connect_serial(const std::string& port_path, int baud_rate) {
        speed_t speed = B9600;
        switch (baud_rate) {
            case 9600:
                speed = B9600;
                break;
            case 19200:
                speed = B19200;
                break;
            case 38400:
                speed = B38400;
                break;
            case 57600:
                speed = B57600;
                break;
            case 115200:
                speed = B115200;
                break;
            case 230400:
                speed = B230400;
                break;
            default:
                speed = B9600;
                break;
        }

        // SerialLink claims the port (a port another connected device holds
        // is refused before it is opened), takes TIOCEXCL so no other program
        // can open and retune it, and keeps the fd non-blocking: every read
        // goes through util::tty_read(), bounded by poll(), so a retune to
        // VMIN=1/VTIME=0 by another program cannot park a read and hang every
        // telescope call (#1202, TeSeek HM-17 after Park). HUPCL stays clear
        // (matches the probe path): an OnStep controller behind
        // CH340/CH341/native-USB-CDC resets its MCU on a DTR edge, so tearing
        // HUPCL down here would reset the board every time the driver
        // reconnects.
        //
        // The read slice is kSerialReadSliceMs (100ms), NOT the probe path's
        // 2s: drain_stale() waits at least one slice and ends after a quiet
        // one, and read_response() reads one slice past its timeout for the
        // byte in flight. When the timeout budgets were enforced only in
        // increments of the slice (the byte-at-a-time loop), a long slice made every
        // non-acking blind command (e.g. pulse guide) and every
        // genuinely-silent response cost multiple real seconds instead of the
        // intended tens of milliseconds — confirmed against real hardware
        // (when this was VTIME), where this alone caused PulseGuide to block
        // ~2s and AbortSlew's multi-command stop sequence to cascade into a
        // timeout.
        std::string error;
        link_ = util::SerialLink::open(
            port_path, util::SerialClaimKind::Link, kSerialOwner,
            [speed](struct termios& tty) { configure_onstep_line(tty, speed); }, &error);
        if (!link_) {
            ALPACA_LOG_ERROR("OnStep", "Failed to open serial port [" + port_path + "]: " + error);
            last_connect_error_ = error;
            return false;
        }
        serial_fd_ = link_.fd();

        // Remember which node the configured path reached, so link_alive()
        // can tell when the adapter is gone or the path now points elsewhere.
        struct stat st {};
        if (::fstat(serial_fd_, &st) == 0) {
            std::lock_guard<std::mutex> id_lock(link_id_mutex_);
            link_path_ = port_path;
            link_dev_ = st.st_dev;
            link_ino_ = st.st_ino;
            ++link_generation_;
        }
        return true;
    }

    void disconnect_serial() {
        serial_fd_ = -1;
        link_.close();
    }

    // "" when the endpoint can be tried, else why not: a saved config the catalog warned about (#380) reaches here.
    static std::string endpoint_fault(const ConnectionInfo& info) {
        if (info.type == ConnectionType::Serial) {
            return info.port_path.empty() ? "no serial port path is configured" : "";
        }
        if (info.host.empty()) {
            return "no host is configured for the network connection (host)";
        }
        if (info.tcp_port < 1 || info.tcp_port > 65535) {
            return "the TCP port (tcpPort) is outside 1-65535";  // the factory passes a saved one out of range as 0
        }
        return "";
    }

    // The TCP command channel of a Wi-Fi or Ethernet OnStepX (#2220). The host name lookup and the connect end within
    // the response timeout (0 or less: kDefaultResponseTimeoutMs) through util::connect_tcp (#2711), so an unreachable
    // controller fails Connect within it; a refusal fails it at once. Either way last_connect_error_ names the host,
    // the port and why.
    bool connect_network(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
        const std::string endpoint = info.host + ":" + std::to_string(info.tcp_port);
        const int timeout_ms = info.response_timeout_ms > 0 ? info.response_timeout_ms : kDefaultResponseTimeoutMs;
        const util::TcpConnectResult connected =
            util::connect_tcp(info.host, info.tcp_port, timeout_ms, cancel, {}, AF_INET);
        if (connected.fd < 0) {
            last_connect_error_ = "could not connect to " + endpoint + ": " + connected.error;
            // Client-triggerable, so below WARNING (decision 0007 rule 9); the client gets the reason.
            ALPACA_LOG_INFO("OnStep", "Network connect failed: " + last_connect_error_);
            return false;
        }
        socket_fd_ = connected.fd;

        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = static_cast<decltype(timeout.tv_usec)>(kSocketTimeoutMs) * 1000;
        setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

        // What link_alive() polls for a hangup, recorded as the serial node is.
        {
            std::lock_guard<std::mutex> id_lock(link_id_mutex_);
            link_socket_fd_ = socket_fd_;
            link_endpoint_ = endpoint;
            ++link_generation_;
        }
        return true;
    }

    void disconnect_network() {
        if (socket_fd_ >= 0) {
            close(socket_fd_);
            socket_fd_ = -1;
        }
    }

    bool write_data(const std::string& data) {
        if (const int err = send_fault_for(data)) {
            errno = err;  // as a failed write leaves it, for fail_write_locked()
            return false;
        }
        if (connection_type_ == ConnectionType::Serial) {
            return link_.write_all(data);  // the util::SerialLink verdict judges a failure (#2262); errno is kept
        }
        return util::send_all(socket_fd_, data.c_str(), data.length(), MSG_NOSIGNAL);
    }

    // The read slice of the byte-at-a-time loop: kSerialReadSliceMs over
    // serial, the socket's SO_RCVTIMEO (kSocketTimeoutMs) over TCP.
    std::chrono::milliseconds read_slice() const {
        return std::chrono::milliseconds(connection_type_ == ConnectionType::Serial ? kSerialReadSliceMs
                                                                                    : kSocketTimeoutMs);
    }

    // One read for both transports: util::read_until on the tty or
    // util::read_until_socket on the TCP fd, poll()-bounded and held under
    // mutex_ by design (the mutex makes a command and its reply one
    // transaction). A hangup on the tty loses the link ("read failed:
    // <errno>"), and a read that ended on silence checks that the node is
    // still there, as each empty read slice did. A hangup on the socket (the
    // controller closed or reset the connection) loses the link too, at once
    // (decision 0009 rule 2a, #2220).
    util::ReadResult checked_read(const util::ReadSpec& spec, std::chrono::steady_clock::time_point deadline) {
        if (connection_type_ == ConnectionType::Serial) {
            // The link judges a LinkDead read (util::SerialLink, #2262): a hangup errno on its fd is a loss.
            const auto r = util::read_until(link_, spec, deadline);
            if (r.outcome == util::ReadOutcome::LinkDead) {
                lose_link_locked("read failed: " + util::errno_string(r.err));
            }
            if (r.outcome == util::ReadOutcome::Timeout || r.outcome == util::ReadOutcome::Idle) {
                run_link_loss_hook(detail::LinkLossHookPoint::ReadEndedQuiet);
                if (node_removed_locked()) {
                    lose_link_locked("the adapter was removed");
                }
            }
            return r;
        }
        const auto r = util::read_until_socket(socket_fd_, spec, deadline);
        if (r.outcome == util::ReadOutcome::LinkDead) {
            lose_link_locked(network_hangup_reason(r.err));
        }
        return r;
    }

    std::string network_hangup_reason(int err) const {
        return "the controller at " + connection_info_.host + ":" + std::to_string(connection_info_.tcp_port) +
               " closed the connection (" + util::errno_string(err) + ")";
    }

    // Over TCP, the bytes already waiting before a command (a reply that came after its timeout, the rest of an
    // overlong one): read with no wait at all and thrown away, at most kMaxDrainLen. Caller holds mutex_.
    void discard_pending_socket_input_locked() {
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::IdleGap;
        spec.idle_gap = std::chrono::milliseconds(0);
        spec.first_byte_timeout = std::chrono::milliseconds(0);
        spec.skip.clear();
        spec.max_len = kMaxDrainLen;
        const auto r = checked_read(spec, std::chrono::steady_clock::now());
        if (!r.bytes.empty()) {
            ALPACA_LOG_DEBUG("OnStep", "Discarded " + std::to_string(r.bytes.size()) + " stale bytes before a command");
        }
    }

    std::string read_response(bool require_hash_terminator, int timeout_ms) {
        // The '#' ends the reply; an unterminated ack ("0"/"1" with no '#')
        // ends when the line goes quiet for 100 ms after its first byte, or at
        // a '#'. CR/LF are dropped. The wait is poll()-bounded, so the old
        // 10 ms pacing sleep is gone, and a run of CR/LF cannot spin: the
        // deadline holds whatever arrives.
        util::ReadSpec spec;
        spec.max_len = kMaxReplyLen;  // a reply that reaches it fails at once (decisions 0007, 0023)
        if (!require_hash_terminator) {
            spec.stop = util::ReadSpec::Stop::TerminatorOrIdleGap;
            spec.idle_gap = std::chrono::milliseconds(100);
        }
        // The byte in flight when the timeout runs out settles the reply: a
        // late '#' ends it, any other byte is kept and the reply timed out.
        spec.late_byte_grace = read_slice();
        const auto r = checked_read(spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms));
        switch (r.outcome) {
            case util::ReadOutcome::Overflow:
                throw AlpacaException(
                    "OnStep response too long: " + std::to_string(kMaxReplyLen) + " bytes without its terminator",
                    AlpacaError::DriverException);
            case util::ReadOutcome::Timeout:
                if (!require_hash_terminator) return r.bytes;
                throw AlpacaException("Timeout waiting for OnStep response");
            case util::ReadOutcome::Terminator: {
                std::string bytes = r.bytes;
                bytes.pop_back();  // the '#'
                return bytes;
            }
            default:
                return r.bytes;
        }
    }

    // ── Link-loss helpers (decision 0009, #1241) ──

    // Caller holds mutex_. True when the open fd's node is gone.
    bool node_removed_locked() const {
        if (connection_type_ != ConnectionType::Serial || serial_fd_ < 0) {
            return false;
        }
        struct stat st {};
        return ::fstat(serial_fd_, &st) != 0 || st.st_nlink == 0;
    }

    // Caller holds mutex_. True when the controller closed or reset the TCP connection.
    bool socket_closed_locked() const {
        return connection_type_ == ConnectionType::Network && socket_fd_ >= 0 && socket_hung_up(socket_fd_);
    }

    // Marks the link lost once: the first detection keeps its reason and stamp.
    void note_loss(const std::string& reason) {
        if (record_loss(reason)) {
            ALPACA_LOG_WARN("OnStep", "Link to the mount lost: " + reason);
        }
    }

    // note_loss() for a loss found with no mutex_ held: records it only while
    // the link it was found on is still the current one. The generation check
    // and the record share link_id_mutex_, which connect and disconnect take
    // to change the node, so neither can slip in between (open-astro#1289).
    // False when the link changed and nothing was recorded.
    bool note_loss_if_current(std::uint64_t generation, const std::string& reason) {
        bool recorded = false;
        {
            std::lock_guard<std::mutex> id_lock(link_id_mutex_);
            if (generation != link_generation_) {
                return false;
            }
            recorded = record_loss(reason);
        }
        if (recorded) {
            ALPACA_LOG_WARN("OnStep", "Link to the mount lost: " + reason);
        }
        return true;
    }

    // The state half of note_loss(): true when this call marked the link lost.
    bool record_loss(const std::string& reason) {
        {
            std::lock_guard<std::mutex> lock(loss_mutex_);
            if (link_lost_) {
                return false;
            }
            lost_reason_ = reason;
            link_lost_ = true;
            const auto alive_ns = last_alive_ns_.load();
            if (alive_ns != 0) {  // stored + 1 ns, so 0 means never (see mark_alive())
                alive_before_loss_ = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(alive_ns - 1));
            }
        }
        (void)link_lost_at_.consume();  // an older, unclaimed loss is superseded by this one
        link_lost_at_.note(clock().now());
        return true;
    }

    // The last time the link was confirmed present (connect, a live
    // link_alive(), the check before an exchange). A loss happened after it,
    // so it bounds the outage from above even when nobody looked for a while.
    void mark_alive() {
        // Stored + 1 ns: 0 means "never", and a FakeTaskClock starts at the
        // epoch, where a real stamp would otherwise read as never.
        last_alive_ns_ =
            std::chrono::duration_cast<std::chrono::nanoseconds>(clock().now().time_since_epoch()).count() + 1;
    }

    util::TaskClock& clock() const { return *clock_.load(); }

    // The last-alive and loss stamps, as no loss and no alive time (#1460).
    // link_lost_ is kept on purpose: the driver times an outage from the
    // stamps, not the flag, so a link still lost after a clock change relinks
    // with no outage stamp and stops nothing; only tests change the clock.
    void forget_clock_stamps() {
        last_alive_ns_ = 0;
        {
            std::lock_guard<std::mutex> lock(loss_mutex_);
            alive_before_loss_.reset();
        }
        (void)link_lost_at_.consume();  // its own mutex, after loss_mutex_ as in record_loss()
    }

    // A successful connect and an explicit Disconnect (decision 0009 rule 5): the wrapper's latch and the serial
    // link's verdict both start clear. The port release after a loss (disconnect_locked()) keeps both.
    void clear_loss() {
        link_.clear_loss();
        std::lock_guard<std::mutex> lock(loss_mutex_);
        link_lost_ = false;
        lost_reason_.clear();
    }

    // Caller holds mutex_. Closes the dead link and reports it as NotConnected.
    [[noreturn]] void lose_link_locked(const std::string& reason) {
        note_loss(reason);
        disconnect_locked();
        throw AlpacaException("OnStep link lost (" + reason + "); set Connected true to reconnect",
                              AlpacaError::NotConnected);
    }

    // Caller holds mutex_. Every exchange starts here.
    void require_live_link_locked() {
        if (connected_ && link_lost_) {
            disconnect_locked();  // a loss found by link_alive() while an exchange held the fd
        }
        if (!connected_) {
            const std::string reason = link_lost_reason();
            if (!reason.empty()) {
                throw AlpacaException("OnStep link lost (" + reason + "); set Connected true to reconnect",
                                      AlpacaError::NotConnected);
            }
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
        if (node_removed_locked()) {
            lose_link_locked("the adapter was removed");
        }
        if (socket_closed_locked()) {
            lose_link_locked("the controller at " + connection_info_.host + ":" +
                             std::to_string(connection_info_.tcp_port) + " closed the connection");
        }
        mark_alive();
    }

    // Caller holds mutex_; errno is from the failed write. A write that failed
    // because the link is gone loses it (decision 0009 rule 2a); one that timed
    // out on a link still there stays a DriverException. Over serial the
    // verdict is the link's (util::SerialLink, #2262: EIO, ENXIO, ENODEV and
    // EBADF on its fd, judged by link_.write_all()); this wrapper keeps no
    // serial errno list.
    [[noreturn]] void fail_write_locked() {
        const int err = errno;
        run_link_loss_hook(detail::LinkLossHookPoint::WriteFailed);
        if (connection_type_ == ConnectionType::Serial) {
            if (link_.lost()) {
                lose_link_locked("write failed: " + util::errno_string(err));
            }
            if (node_removed_locked()) {
                lose_link_locked("the adapter was removed");
            }
        } else if (is_socket_loss_errno(err) || socket_closed_locked()) {
            lose_link_locked(network_hangup_reason(err));
        }
        throw AlpacaException("Failed to send command to mount");
    }

    std::atomic<util::TaskClock*> clock_{&util::default_task_clock()};
    // Above mutex_: an exchange takes it, then mutex_; a Sequence holds it across several exchanges (#2223).
    std::recursive_mutex sequence_mutex_;
    mutable std::mutex mutex_;
    std::atomic<bool> connected_;
    std::atomic<bool> link_lost_{false};
    mutable std::mutex loss_mutex_;  // leaf: lost_reason_ and the link_lost_ transitions
    std::string lost_reason_;
    util::LinkLostStamp link_lost_at_;
    std::atomic<std::int64_t> last_alive_ns_{0};
    std::optional<std::chrono::steady_clock::time_point> alive_before_loss_;  // under loss_mutex_
    // The node recorded at connect. Taken before loss_mutex_ and the
    // link_lost_at_ stamp's mutex (note_loss_if_current), never after them.
    mutable std::mutex link_id_mutex_;
    std::string link_path_;
    dev_t link_dev_{};
    ino_t link_ino_{};
    std::uint64_t link_generation_ = 0;  // under link_id_mutex_: bumped when the node is recorded or cleared
    int link_socket_fd_ = -1;            // under link_id_mutex_: the TCP fd link_alive() polls, -1 when none
    std::string link_endpoint_;          // under link_id_mutex_: "host:port", for the loss text
    ConnectionType connection_type_;
    ConnectionInfo connection_info_;
    util::SerialLink link_;  // the connected serial port (#1202); closed while disconnected
    int serial_fd_;          // link_.fd() while the serial link is open, else -1
    int socket_fd_;
    // Under mutex_, TCP only: the end of the last blind command's ack window, drained before the next exchange.
    std::optional<std::chrono::steady_clock::time_point> blind_ack_until_;
    std::string last_connect_error_;  // operator-facing reason the last connect() failed
};

OnStepProtocolWrapper::OnStepProtocolWrapper() : pimpl_(std::make_unique<Impl>()) {}
OnStepProtocolWrapper::~OnStepProtocolWrapper() = default;

std::shared_ptr<OnStepProtocolWrapper> OnStepProtocolWrapper::acquire(const ConnectionInfo& info, std::string* error,
                                                                      const std::atomic<bool>* cancel) {
    const std::string key = link_key(info);
    std::lock_guard<std::mutex> lock(link_registry_mutex());
    auto& registry = link_registry();
    if (const auto it = registry.find(key); it != registry.end()) {
        if (auto live = it->second.lock()) {
            if (live->link_alive()) {
                const ConnectionInfo& opened = live->pimpl_->connection_info();
                if (info.type == ConnectionType::Serial && info.baud_rate != opened.baud_rate) {
                    ALPACA_LOG_WARN("OnStep", "Joining the open link on " + info.port_path + " at its " +
                                                  std::to_string(opened.baud_rate) + " baud, not the " +
                                                  std::to_string(info.baud_rate) + " this device is set to");
                }
                return live;
            }
            run_link_loss_hook(detail::LinkLossHookPoint::AcquireFoundLost);
            live->pimpl_->close_lost_link();
        }
        registry.erase(it);
    }
    for (auto it = registry.begin(); it != registry.end();) {
        it = it->second.expired() ? registry.erase(it) : std::next(it);
    }
    auto link = std::make_shared<OnStepProtocolWrapper>();
    if (!link->connect(info, cancel)) {
        if (error != nullptr) {
            *error = link->last_connect_error();
        }
        return nullptr;
    }
    registry[key] = link;
    return link;
}

OnStepProtocolWrapper::Sequence OnStepProtocolWrapper::hold_sequence() { return Sequence(pimpl_->hold_sequence()); }

std::optional<FocuserStatus> OnStepProtocolWrapper::focuser_status(int focuser) {
    return pimpl_->focuser_status(focuser);
}

std::optional<long> OnStepProtocolWrapper::focuser_position(int focuser) { return pimpl_->focuser_steps(focuser, "g"); }

std::optional<long> OnStepProtocolWrapper::focuser_min_position(int focuser) {
    return pimpl_->focuser_steps(focuser, "i");
}

std::optional<long> OnStepProtocolWrapper::focuser_max_position(int focuser) {
    return pimpl_->focuser_steps(focuser, "m");
}

std::optional<double> OnStepProtocolWrapper::focuser_microns_per_step(int focuser) {
    return pimpl_->focuser_microns_per_step(focuser);
}

std::optional<double> OnStepProtocolWrapper::focuser_temperature(int focuser) {
    return pimpl_->focuser_temperature(focuser);
}

std::optional<bool> OnStepProtocolWrapper::focuser_temp_comp(int focuser) { return pimpl_->focuser_temp_comp(focuser); }

bool OnStepProtocolWrapper::set_focuser_temp_comp(int focuser, bool enabled) {
    return pimpl_->focuser_numeric(focuser, enabled ? "c1" : "c0");
}

bool OnStepProtocolWrapper::focuser_goto(int focuser, long steps) {
    return pimpl_->focuser_numeric(focuser, "s" + std::to_string(steps));
}

void OnStepProtocolWrapper::focuser_halt(int focuser) { pimpl_->focuser_halt(focuser); }

std::optional<char> OnStepProtocolWrapper::rotator_capability() { return pimpl_->rotator_capability(); }

std::optional<RotatorStatus> OnStepProtocolWrapper::rotator_status() { return pimpl_->rotator_status(); }

std::optional<double> OnStepProtocolWrapper::rotator_angle() { return pimpl_->rotator_angle(); }

std::optional<long> OnStepProtocolWrapper::rotator_min_angle() { return pimpl_->rotator_limit(":rI#"); }

std::optional<long> OnStepProtocolWrapper::rotator_max_angle() { return pimpl_->rotator_limit(":rM#"); }

std::optional<double> OnStepProtocolWrapper::rotator_degrees_per_step() { return pimpl_->rotator_degrees_per_step(); }

bool OnStepProtocolWrapper::rotator_goto(double degrees) { return pimpl_->rotator_goto(degrees); }

void OnStepProtocolWrapper::rotator_halt() { pimpl_->rotator_halt(); }

std::optional<std::string> OnStepProtocolWrapper::aux_feature_slots() { return pimpl_->aux_feature_slots(); }

std::optional<AuxFeature> OnStepProtocolWrapper::aux_feature(int slot) { return pimpl_->aux_feature(slot); }

std::optional<long> OnStepProtocolWrapper::aux_feature_value(int slot) { return pimpl_->aux_feature_value(slot); }

bool OnStepProtocolWrapper::set_aux_feature_value(int slot, long value) {
    return pimpl_->set_aux_feature_value(slot, value);
}

bool OnStepProtocolWrapper::connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
    return pimpl_->connect(info, cancel);
}

void OnStepProtocolWrapper::disconnect() { pimpl_->disconnect(); }

bool OnStepProtocolWrapper::is_connected() const { return pimpl_->is_connected(); }

void OnStepProtocolWrapper::set_task_clock(util::TaskClock& clock) { pimpl_->set_task_clock(clock); }

void OnStepProtocolWrapper::release_task_clock(util::TaskClock& clock) { pimpl_->release_task_clock(clock); }

bool OnStepProtocolWrapper::link_alive() { return pimpl_->link_alive(); }

std::string OnStepProtocolWrapper::link_lost_reason() const { return pimpl_->link_lost_reason(); }

std::optional<std::chrono::steady_clock::time_point> OnStepProtocolWrapper::consume_link_lost_at() {
    return pimpl_->consume_link_lost_at();
}

std::optional<std::chrono::steady_clock::time_point> OnStepProtocolWrapper::consume_last_alive_before_loss() {
    return pimpl_->consume_last_alive_before_loss();
}

std::string OnStepProtocolWrapper::last_connect_error() const { return pimpl_->last_connect_error(); }

std::string OnStepProtocolWrapper::get_product_name() { return pimpl_->get_product_name(); }

std::string OnStepProtocolWrapper::get_version_number() { return pimpl_->get_version_number(); }

std::string OnStepProtocolWrapper::get_product_description() { return pimpl_->get_product_description(); }

std::optional<int> OnStepProtocolWrapper::get_mount_coords_mode() { return pimpl_->get_mount_coords_mode(); }

std::optional<char> OnStepProtocolWrapper::get_preferred_pier_side() { return pimpl_->get_preferred_pier_side(); }

std::optional<bool> OnStepProtocolWrapper::get_pier_flips_enabled() { return pimpl_->get_pier_flips_enabled(); }

std::optional<int> OnStepProtocolWrapper::get_meridian_limit_minutes(bool east) {
    return pimpl_->get_meridian_limit_minutes(east);
}

std::optional<int> OnStepProtocolWrapper::get_axis1_limit_degrees(bool maximum) {
    return pimpl_->get_axis1_limit_degrees(maximum);
}

std::optional<bool> OnStepProtocolWrapper::get_tangent_arm() { return pimpl_->get_tangent_arm(); }

std::optional<bool> OnStepProtocolWrapper::get_sector_gear() { return pimpl_->get_sector_gear(); }

std::optional<double> OnStepProtocolWrapper::get_base_slew_degrees_per_second() {
    return pimpl_->get_base_slew_degrees_per_second();
}

std::string OnStepProtocolWrapper::goto_current_position_on_side(char side) {
    return pimpl_->goto_current_position_on_side(side);
}

Position OnStepProtocolWrapper::get_position() { return pimpl_->get_position(); }

AltAz OnStepProtocolWrapper::get_alt_az() { return pimpl_->get_alt_az(); }

AltitudeLimits OnStepProtocolWrapper::get_altitude_limits() { return pimpl_->get_altitude_limits(); }

MountStatus OnStepProtocolWrapper::get_status() { return pimpl_->get_status(); }

void OnStepProtocolWrapper::set_target_ra(double ra_hours) { pimpl_->set_target_ra(ra_hours); }

void OnStepProtocolWrapper::set_target_dec(double dec_degrees) { pimpl_->set_target_dec(dec_degrees); }

std::string OnStepProtocolWrapper::slew_to_target() { return pimpl_->slew_to_target(); }

std::string OnStepProtocolWrapper::sync_to_target() { return pimpl_->sync_to_target(); }

void OnStepProtocolWrapper::abort_slew(bool drain_ack) { pimpl_->abort_slew(drain_ack); }

void OnStepProtocolWrapper::start_tracking(bool use_enable_command) { pimpl_->start_tracking(use_enable_command); }

bool OnStepProtocolWrapper::set_tracking_checked(bool on, bool use_enable_command) {
    return pimpl_->set_tracking_checked(on, use_enable_command);
}

void OnStepProtocolWrapper::set_tracking_rate(int rate) { pimpl_->set_tracking_rate(rate); }

std::optional<double> OnStepProtocolWrapper::get_tracking_rate_hz() { return pimpl_->get_tracking_rate_hz(); }

bool OnStepProtocolWrapper::set_rate_offset_ra(double arcsec_per_sidereal_second) {
    return pimpl_->set_rate_offset('R', arcsec_per_sidereal_second);
}

bool OnStepProtocolWrapper::set_rate_offset_dec(double arcsec_per_sidereal_second) {
    return pimpl_->set_rate_offset('D', arcsec_per_sidereal_second);
}

std::optional<double> OnStepProtocolWrapper::get_rate_offset_ra() { return pimpl_->get_rate_offset('R'); }

std::optional<double> OnStepProtocolWrapper::get_rate_offset_dec() { return pimpl_->get_rate_offset('D'); }

std::optional<double> OnStepProtocolWrapper::get_pulse_guide_rate() { return pimpl_->get_pulse_guide_rate(); }

bool OnStepProtocolWrapper::park() { return pimpl_->park(); }

bool OnStepProtocolWrapper::set_park() { return pimpl_->set_park(); }

bool OnStepProtocolWrapper::unpark() { return pimpl_->unpark(); }

void OnStepProtocolWrapper::find_home() { pimpl_->find_home(); }

std::optional<int> OnStepProtocolWrapper::get_last_command_error() { return pimpl_->get_last_command_error(); }
void OnStepProtocolWrapper::declare_link_lost(const std::string& reason) { pimpl_->declare_link_lost(reason); }

void OnStepProtocolWrapper::select_max_slew_rate() { pimpl_->select_max_slew_rate(); }

void OnStepProtocolWrapper::move_axis_start(int direction, double rate_deg_per_sec) {
    pimpl_->move_axis_start(direction, rate_deg_per_sec);
}

void OnStepProtocolWrapper::move_axis_stop(int direction, bool drain_ack) {
    pimpl_->move_axis_stop(direction, drain_ack);
}

void OnStepProtocolWrapper::pulse_guide(int direction, int duration_ms) { pimpl_->pulse_guide(direction, duration_ms); }

SiteInfo OnStepProtocolWrapper::get_site_info() { return pimpl_->get_site_info(); }

void OnStepProtocolWrapper::set_latitude(double latitude_degrees) { pimpl_->set_latitude(latitude_degrees); }

void OnStepProtocolWrapper::set_longitude(double longitude_degrees) { pimpl_->set_longitude(longitude_degrees); }

TimeInfo OnStepProtocolWrapper::get_time() { return pimpl_->get_time(); }

void OnStepProtocolWrapper::set_time(const TimeInfo& info) { pimpl_->set_time(info); }

std::string OnStepProtocolWrapper::send_command(const std::string& command, bool require_hash_terminator,
                                                int timeout_ms_override) {
    return pimpl_->send_command(command, require_hash_terminator, timeout_ms_override);
}

void OnStepProtocolWrapper::send_command_blind(const std::string& command) { pimpl_->send_command_blind(command); }

namespace detail {
void set_link_loss_hook(std::function<void(LinkLossHookPoint)> hook) {
    std::lock_guard<std::mutex> lock(link_loss_hook_mutex());
    link_loss_hook_set().store(static_cast<bool>(hook), std::memory_order_release);
    link_loss_hook() = std::move(hook);
}

void set_send_fault_for_testing(std::function<int(const std::string&)> hook) {
    SendFault& fault = send_fault();
    std::lock_guard<std::mutex> lock(fault.mutex);
    fault.set.store(static_cast<bool>(hook), std::memory_order_release);
    fault.hook = std::move(hook);
}

void run_connection_check_hook() { run_link_loss_hook(LinkLossHookPoint::AfterConnectionCheck); }

void set_serial_scan_for_testing(std::optional<SerialScanForTesting> scan) {
    std::lock_guard<std::mutex> lock(serial_scan_mutex());
    serial_scan_override() = std::move(scan);
}

std::shared_ptr<OnStepProtocolWrapper> registered_link_for_testing(const ConnectionInfo& info) {
    std::lock_guard<std::mutex> lock(link_registry_mutex());
    const auto it = link_registry().find(link_key(info));
    return it == link_registry().end() ? nullptr : it->second.lock();
}
}  // namespace detail

const std::vector<std::string>& onstep_usb_tokens() {
    static const std::vector<std::string> tokens{"Prolific", "PL2303",     "067b",         "FTDI",    "0403",
                                                 "CP210",    "10c4",       "Silicon_Labs", "CH340",   "CH341",
                                                 "1a86",     "USB_Serial", "USB Serial",   "Arduino", "Teensy"};
    return tokens;
}

}  // namespace alpacacore::vendor::onstep
