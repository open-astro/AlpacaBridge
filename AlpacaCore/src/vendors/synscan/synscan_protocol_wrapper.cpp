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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/nexstar_frame.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/synscan_handset_probe.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::synscan {

namespace {

// A mount reply never nears this; it caps a runaway line instead of growing a string forever.
constexpr std::size_t kMaxReplyLen = 65536;

// The TCP socket's receive and send timeout (SO_RCVTIMEO, SO_SNDTIMEO), and so
// the read slice over TCP: the window of the old byte-at-a-time recv() loop.
constexpr int kSocketTimeoutMs = 200;

// One reply's wait in stop_axes_before_close(): well over a handset's answer at 9600 baud, and short enough to leave
// the echo its share of the budget.
constexpr int kFinalStopReplyMs = 200;

// Operator-facing owner of this wrapper's ports, for both the auto-detect
// probe and the connected link (issue #1202): a probe skips a port another
// device holds, and lists one a SynScan mount holds without opening it.
constexpr const char* kSerialOwner = "SynScan mount";

// 9600 8N1 raw, no flow control: the handset's only rate.
void configure_synscan_line(struct termios& tty, speed_t speed) { util::make_raw_8n1(tty, speed); }

// Probe a serial port for a SynScan hand controller using the echo command (Kx).
// Returns HC firmware version string (e.g. "04.42.00") on success, empty on failure.
// SynScan V command returns 6 hex-ASCII digits (e.g. "042A00#"), unlike NexStar binary format.
std::string probe_synscan_port(const std::string& port_path) {
    // Probe claim, held for exactly this function: a connected device's port
    // is refused before it is opened, another scan's probe is waited for.
    std::string error;
    util::SerialLink link = util::SerialLink::open(
        port_path, util::SerialClaimKind::Probe, kSerialOwner,
        [](struct termios& tty) { configure_synscan_line(tty, B9600); }, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("SynScan", "Skipping " + port_path + ": " + error);
        return "";
    }
    const int fd = link.fd();
    tcflush(fd, TCIOFLUSH);

    // Echo check ("K" + byte -> byte + "#"), shared with the Sky-Watcher
    // scan's handset guard (util/synscan_handset_probe.h) so the two probes
    // agree on what counts as a handset — including tolerating a stale
    // '#'-terminated reply ahead of the real one instead of mistaking it for
    // silence.
    if (!util::exchange_synscan_echo_on_fd(fd, 3000)) {
        return "";
    }

    // Echo confirmed — query firmware version with "V" command.
    // SynScan returns 6 hex-ASCII digits + '#' (e.g. "042A00#" for 4.42.00).
    tcflush(fd, TCIOFLUSH);
    if (!util::tty_write_all(fd, std::string("V"))) {
        return "";
    }

    // Binary-safe (nothing skipped); a '#' or seven kept bytes ends the read.
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "#";
    spec.skip.clear();
    spec.max_len = 7;
    const auto ver = util::read_until(fd, spec, std::chrono::steady_clock::now() + std::chrono::seconds(3));
    const std::string& ver_resp = ver.bytes;

    // Distinguish SynScan from NexStar by response length.
    // SynScan V: 6 hex-ASCII chars + '#' (7 bytes total).
    // NexStar V: 2 binary bytes + '#' (3 bytes total).
    bool is_synscan = (ver_resp.size() == 7 && ver_resp[6] == '#');
    link.close();

    if (is_synscan) {
        // Parse "XXYYZZ" as version XX.YY.ZZ (each pair is hex)
        std::string hex_str = ver_resp.substr(0, 6);
        bool all_hex = true;
        for (char c : hex_str) {
            if (!std::isxdigit(static_cast<unsigned char>(c))) {
                all_hex = false;
                break;
            }
        }
        if (!all_hex) {
            return "unknown";
        }

        auto parse_pair = [](const char* p) -> int {
            int val = 0;
            std::istringstream iss(std::string(p, 2));
            iss >> std::hex >> val;
            return val;
        };
        int major = parse_pair(ver_resp.data());
        int minor = parse_pair(ver_resp.data() + 2);
        int patch = parse_pair(ver_resp.data() + 4);

        std::ostringstream oss;
        oss << std::setw(2) << std::setfill('0') << major << "."
            << std::setw(2) << std::setfill('0') << minor << "."
            << std::setw(2) << std::setfill('0') << patch;
        return oss.str();
    }

    if (ver_resp.size() >= 2) {
        return "unknown";
    }

    return "";
}

// The raw /dev/ttyUSBn fallback below has no by-id symlink name to filter
// on, so without this check it would open EVERY serial device on the box --
// unrelated FTDI dongles, GPS receivers, or a mount controller sharing the
// ttyUSB namespace -- not just SynScan-shaped USB-serial hardware. Filters
// the raw fallback exactly as narrowly as the by-id loop below.
bool raw_port_looks_like_synscan_candidate(const std::string& port_path, const std::filesystem::path& tty_class_dir) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class_dir);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, synscan_usb_tokens());
}

// Issue #1202: whether the scan may probe @p resolved. A port another
// connected device holds is never opened. One a connected SynScan mount
// holds is listed at its scan position without being probed (firmware
// unknown), so a mount index stays stable; a driver that then picks it is
// refused by its link claim, which names the holder.
bool synscan_candidate_free(const std::string& resolved, const std::string& name,
                            std::vector<SynScanPortInfo>& results) {
    switch (alpacacore::util::serial_candidate_use(resolved, kSerialOwner)) {
        case alpacacore::util::SerialCandidateUse::HeldByOther:
            ALPACA_LOG_DEBUG("SynScan", "Skipping " + resolved + ": held by another connected device");
            return false;
        case alpacacore::util::SerialCandidateUse::HeldBySibling:
            ALPACA_LOG_DEBUG("SynScan", "Listing " + resolved + " unprobed: a connected SynScan mount holds it");
            results.push_back({resolved, name, ""});
            return false;
        case alpacacore::util::SerialCandidateUse::Free:
            break;
    }
    return true;
}

SynScanScanHooks& scan_hooks() {
    static SynScanScanHooks hooks;
    return hooks;
}

} // anonymous namespace

void set_synscan_scan_hooks_for_testing(SynScanScanHooks hooks) { scan_hooks() = std::move(hooks); }

std::vector<SynScanPortInfo> enumerate_synscan_ports() {
    const catalog::AttachedDeviceRoots& roots = scan_hooks().roots;
    std::vector<SynScanPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            const std::string& name = sym.name;

            bool is_candidate =
                (name.find("Prolific") != std::string::npos) || (name.find("PL2303") != std::string::npos) ||
                (name.find("067b") != std::string::npos) || (name.find("FTDI") != std::string::npos) ||
                (name.find("CP210") != std::string::npos) || (name.find("USB_Serial") != std::string::npos) ||
                (name.find("USB-Serial") != std::string::npos);
            if (!is_candidate) continue;

            // error_code overload: a device unplugged after the directory scan
            // leaves a dangling symlink; skip it instead of aborting the
            // enumeration.
            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(sym.path, canon_ec).string();
            if (canon_ec) continue;
            probed.insert(resolved);
            if (!synscan_candidate_free(resolved, name, results)) continue;
            std::string message = "Probing ";
            message.append(resolved).append(" (").append(name).append(")...");
            ALPACA_LOG_INFO("SynScan", message);

            std::string fw = probe_synscan_port(resolved);
            if (!fw.empty()) {
                message = "Found SynScan mount on ";
                message.append(resolved).append(" (HC firmware ").append(fw).append(")");
                ALPACA_LOG_INFO("SynScan", message);
                results.push_back({resolved, name, fw});
            }
        }
    }

    // Always also probe raw /dev/ttyUSB* nodes directly, not only when
    // /dev/serial/by-id is absent. Generic Prolific/FTDI/CP210x adapters
    // (used by SynScan's serial cable, and commonly also by other devices on
    // the same box) can report identical descriptor strings with no
    // per-device serial number, so when two such adapters are plugged in at
    // once, udev's by-id naming collides and only ONE of them gets a symlink
    // -- the other is silently absent from by-id even though the directory
    // itself exists, so the loop above never sees it. Deduplicated by
    // resolved canonical path so a port already tried via by-id isn't opened
    // a second time.
    for (int i = 0; i < 10; ++i) {
        std::string port = (roots.dev / ("ttyUSB" + std::to_string(i))).string();
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code canon_ec;
        std::string resolved = std::filesystem::canonical(port, canon_ec).string();
        if (canon_ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_synscan_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);
        if (!synscan_candidate_free(resolved, "", results)) continue;

        std::string message = "Probing ";
        message.append(resolved).append("...");
        ALPACA_LOG_INFO("SynScan", message);
        std::string fw = probe_synscan_port(resolved);
        if (!fw.empty()) {
            message = "Found SynScan mount on ";
            message.append(resolved).append(" (HC firmware ").append(fw).append(")");
            ALPACA_LOG_INFO("SynScan", message);
            results.push_back({resolved, "", fw});
        }
    }

    return results;
}

namespace {

// Wire bytes for the TRACE log: the protocol mixes ASCII commands with raw
// binary bytes (model id, echo payload), so escape anything non-printable.
// Escapes in place: the copy is the parameter, so no local is left for an exception to clean up.
std::string printable(std::string bytes) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        const auto c = static_cast<unsigned char>(bytes[i]);
        if (c >= 0x20 && c < 0x7f) {
            continue;
        }
        const char escaped[] = {'\\', 'x', kHex[c >> 4], kHex[c & 0x0F]};
        bytes.replace(i, 1, escaped, sizeof(escaped));
        i += sizeof(escaped) - 1;
    }
    return bytes;
}

// The caller has checked that value holds offset + 2 bytes.
int parse_hex_pair(std::string_view value, std::size_t offset) {
    int result = 0;
    std::istringstream iss(std::string(value.substr(offset, 2)));
    iss >> std::hex >> result;
    return result;
}

using util::build_hex;
using util::parse_axis_pair_response;
using util::parse_mode_byte;

} // namespace

class SynScanProtocolWrapper::Impl {
public:
    Impl() : connected_(false), connection_type_(ConnectionType::Serial) {
        serial_fd_ = -1;
        socket_fd_ = -1;
    }

    ~Impl() {
        disconnect();
    }

    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
        if (info.type == ConnectionType::Serial && info.port_path.empty()) {
            ALPACA_LOG_ERROR("SynScan", "Serial connection requested but port_path is empty");
            return false;
        }
        if (info.type == ConnectionType::Network && info.host.empty()) {
            ALPACA_LOG_ERROR("SynScan", "Network connection requested but host is empty");
            return false;
        }

        std::lock_guard<std::mutex> lock(mutex_);

        if (connected_) {
            // The protocol wrapper is a per-vendor singleton: a second device
            // connecting through it would silently steal/tear down the first
            // device's connection. Refuse instead.
            throw AlpacaException(
                "Only one SynScan mount per bridge: the shared SynScan "
                "protocol wrapper is already connected");
        }

        connection_type_ = info.type;
        connection_info_ = info;
        last_connect_error_.clear();
        shared_link_.clear_fault();
        util::SharedLink::forget();

        bool success = false;
        if (info.type == ConnectionType::Serial) {
            success = connect_serial(info.port_path, info.baud_rate);
        } else {
            success = connect_network(info.host, info.tcp_port, cancel);
        }

        connected_ = success;
        if (success) {
            // An interrupt that the entry before this one raised is not for this session (#3906).
            std::lock_guard<std::mutex> interrupt_lock(interrupt_mutex_);
            shared_link_.open();
            interrupt_.store(false);
        }
        return success;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (shared_link_.caller_owns()) disconnect_locked();
        util::SharedLink::release();
    }

    // Tear down the connection. Caller MUST already hold mutex_ (so connect()
    // can reuse it without the non-recursive mutex deadlocking on re-lock).
    void disconnect_locked() {
        if (!connected_) {
            return;
        }
        // Connection state first, then the port (#1202): nothing can see a
        // connected wrapper whose fd is already closed.
        connected_ = false;
        if (connection_type_ == ConnectionType::Serial) {
            disconnect_serial();
        } else {
            disconnect_network();
        }
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    std::string last_connect_error() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_connect_error_;
    }

    bool link_alive() const noexcept { return shared_link_.alive(); }

    // The check and the store are one step against connect(), so an entry that lost its link can neither raise the
    // interrupt of the session opened since nor clear one that session's own Disconnect raised (#3906).
    void set_interrupt(bool interrupt) noexcept {
        std::lock_guard<std::mutex> lock(interrupt_mutex_);
        if (shared_link_.caller_owns()) interrupt_.store(interrupt);
    }

    void set_send_fault(std::function<int(const std::string&)> hook) {
        std::lock_guard<std::mutex> lock(send_fault_mutex_);
        send_fault_ = std::move(hook);
    }

    std::string link_fault() const { return shared_link_.fault(); }

    std::string send_command(const std::string& command, bool require_hash_terminator, int timeout_ms_override,
                             int binary_bytes = 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        require_link_locked();

        discard_stale_input_locked();
        if (!write_data(command)) {
            fail_link_if_gone_locked(errno);
            throw AlpacaException("Failed to send command to mount");
        }

        int timeout_ms = timeout_ms_override;
        if (timeout_ms <= 0) {
            timeout_ms = connection_info_.response_timeout_ms;
        }
        // TRACE-only wire log: every handset command and its reply (or the
        // timeout). Without it a "commands time out" report cannot show
        // which command stalled or what the handset actually said. Unlike
        // ALPACA_LOG_INFO/WARN/etc., this call site gates on the level
        // itself: ALPACA_LOG_TRACE(component, message) is a bare
        // ::alpacacore::logging::log(...) call, so `message` - here two
        // printable() passes plus concatenation, each a heap allocation - is
        // built by the caller before log() gets a chance to drop it, on
        // every single wire round trip (position reads, GOTOs, pulse-guide,
        // tracking - dozens of calls per second while a client polls). Only
        // pay that cost when TRACE is actually active.
        try {
            std::string response = read_response(require_hash_terminator, timeout_ms, binary_bytes);
            if (alpacacore::logging::get_log_level() == alpacacore::logging::LogLevel::Trace) {
                ALPACA_LOG_TRACE("SynScan", "HC " + printable(command) + " -> " + printable(response));
            }
            return response;
        } catch (const AlpacaException& e) {
            if (alpacacore::logging::get_log_level() == alpacacore::logging::LogLevel::Trace) {
                ALPACA_LOG_TRACE("SynScan", "HC " + printable(command) + " -> " + e.what());
            }
            throw;
        }
    }

    void send_command_blind(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        require_link_locked();
        discard_stale_input_locked();  // or the drain below takes the reply before this one's
        if (!write_data(command)) {
            fail_link_if_gone_locked(errno);
            throw AlpacaException("Failed to send command to mount");
        }
        // Some firmware responds to binary motion commands while others do not.
        // Drain any immediate bytes so they don't corrupt the next request/response cycle.
        std::string drained;
        try {
            drained = read_response(false, 40);
        } catch (...) {
            // Ignore optional response drain errors for fire-and-forget commands, but not a lost link: the port is
            // already released, and the caller learns it in this call.
            if (shared_link_.lost()) throw;
        }
        // Same TRACE-only wire log as send_command(): moves, pulse guides and
        // landing nudges are all blind P commands, and without this line a rig
        // TRACE cannot show which direction byte a move sent.
        if (alpacacore::logging::get_log_level() == alpacacore::logging::LogLevel::Trace) {
            ALPACA_LOG_TRACE("SynScan", "HC " + printable(command) + " (blind) -> " + printable(drained));
        }
    }

    bool echo_test() {
        // "K" + chr(x) -> chr(x) + "#". connect_serial() succeeds on any open
        // port, so this is the one check that tells a handset apart from a
        // port with nothing listening - every later query would otherwise
        // burn its full response timeout and be swallowed by the driver's
        // connect sequence.
        //
        // Silence fails immediately (single attempt, no retry): nothing is
        // listening, and doubling that wait buys nothing. A framed reply that
        // does NOT match the echo gets exactly one retry before failing too:
        // a real handset can garble a single byte, but accepting a mismatch
        // outright (review finding on PR #3) let a port that merely answers
        // SOMETHING framed like the protocol - not necessarily a handset -
        // through to the firmware/model/site queries that follow, each of
        // which is individually caught and swallowed; that reproduces the
        // exact "Connected=true, then every command times out" bug this gate
        // exists to prevent, just triggered by a garbled echo instead of
        // total silence. A second mismatch (or a timeout on the retry) means
        // this is not trustworthy enough to proceed on.
        //
        // A mismatched token is not necessarily the handset's answer to us:
        // read_response() returns the FIRST '#'-terminated token on the line,
        // and right after the port opens that can be a stale reply to a
        // command the previous session never read (abrupt restart mid-poll;
        // connect_serial()'s tcflush clears the tty buffer but not a USB
        // adapter's own FIFO). So before spending the retry, keep reading
        // tokens for the rest of one response timeout - the real echo, if the
        // handset is alive, is queued right behind the stale one. This is the
        // same discard-and-continue rule util::exchange_synscan_echo_on_fd()
        // applies for the auto-detect scans (review finding on PR #3: the
        // connect path, the actual fix for issue #130, lacked it).
        constexpr char kEchoByte = 'B';
        const std::string want(1, kEchoByte);
        for (int attempt = 0; attempt < 2; ++attempt) {
            std::string reply;
            try {
                reply = send_command(std::string("K") + kEchoByte, true, 0);
            } catch (const AlpacaException&) {
                return false;
            }
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::milliseconds(connection_info_.response_timeout_ms);
            while (reply != want) {
                ALPACA_LOG_WARN("SynScan", "Echo test answered '" + printable(reply) +
                                               "' instead of the echoed byte; reading past it");
                const auto remaining =
                    std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
                if (remaining.count() <= 0) {
                    break;
                }
                try {
                    // Under mutex_ like every exchange: a hangup here releases the port (fail_link_locked()).
                    std::lock_guard<std::mutex> lock(mutex_);
                    require_link_locked();
                    reply = read_response(true, static_cast<int>(remaining.count()), 0);
                } catch (const AlpacaException&) {
                    break;  // nothing else queued behind the stale token
                }
            }
            if (reply == want) {
                return true;
            }
            ALPACA_LOG_WARN("SynScan", std::string("Echo test: no matching echo within the response timeout") +
                                           (attempt == 0 ? "; retrying once" : "; giving up"));
        }
        return false;
    }

    std::string get_handset_firmware_version() {
        std::string response = send_command("V", true, 0);
        if (response.size() < 6) {
            return "0.0.0";
        }
        int major = parse_hex_pair(response, 0);
        int minor = parse_hex_pair(response, 2);
        int patch = parse_hex_pair(response, 4);
        return std::to_string(major) + "." + std::to_string(minor) + "." + std::to_string(patch);
    }

    int get_model_id() {
        // "m" returns chr(model) & "#" — a single binary byte.
        // A binary read returns its one byte or throws.
        std::string response = send_command("m", true, 0, 1);
        return static_cast<unsigned char>(response[0]);
    }

    bool is_aligned() {
        // "J" returns chr(1)/chr(0) (ASCII '1'/'0' on some firmware) & "#".
        std::string response = send_command("J", true, 0, 1);  // one byte, or it throws
        const unsigned char ch = static_cast<unsigned char>(response[0]);
        // Aligned is chr(1) or ASCII '1', not aligned chr(0) or ASCII '0'.
        // Any other byte is no answer, not "not aligned": the host clock
        // re-sync only writes the clock once the handset says it is NOT
        // aligned (open-astro#2419), so a garbled reply must not read as that.
        if (ch == 1 || ch == '1') return true;
        if (ch == 0 || ch == '0') return false;
        throw AlpacaException("Invalid reply to SynScan alignment query", AlpacaError::DriverException);
    }

    bool is_goto_in_progress() {
        std::string response = send_command("L", true, 0);
        if (response.size() != 1 || (response[0] != '0' && response[0] != '1')) {
            throw AlpacaException("Invalid response to SynScan slew-status query", AlpacaError::DriverException);
        }
        return response[0] == '1';
    }

    void cancel_goto() {
        // Some handsets do not acknowledge cancel reliably; fire-and-forget avoids timeout stalls.
        send_command_blind("M");
    }

    char get_pointing_state() {
        // "p" returns a single byte & "#".
        std::string response = send_command("p", true, 0, 1);  // one byte, or it throws
        return response[0];
    }

    int get_tracking_mode() {
        // "t" returns chr(mode) & "#" — a single binary byte.
        std::string response = send_command("t", true, 0, 1);
        return parse_mode_byte(response);
    }

    void set_tracking_mode(int mode) {
        if (mode < 0) {
            mode = 0;
        } else if (mode > 3) {
            mode = 3;
        }
        std::string cmd = "T";
        cmd.push_back(static_cast<char>(mode));
        (void)send_command(cmd, true, 0);
    }

    void move_axis_fixed_rate(int axis, int rate) {
        if (axis < 0 || axis > 1) {
            throw AlpacaException("Invalid SynScan axis index");
        }

        const int dev = (axis == 0) ? 16 : 17;
        const int magnitude = std::clamp(std::abs(rate), 0, 9);

        auto send_fixed = [&](int direction_code, int slew_rate) {
            std::string cmd;
            cmd.reserve(8);
            cmd.push_back('P');
            cmd.push_back(static_cast<char>(2));
            cmd.push_back(static_cast<char>(dev));
            cmd.push_back(static_cast<char>(direction_code));
            cmd.push_back(static_cast<char>(slew_rate));
            cmd.push_back(static_cast<char>(0));
            cmd.push_back(static_cast<char>(0));
            cmd.push_back(static_cast<char>(0));
            // Some handsets/firmware do not acknowledge this low-level slew command.
            // Fire-and-forget avoids false timeout failures while keeping motion responsive.
            send_command_blind(cmd);
        };

        if (magnitude == 0) {
            // Issue both stop directions for robustness across handset/firmware variants.
            send_fixed(36, 0);
            send_fixed(37, 0);
            return;
        }

        const int direction_code = (rate > 0) ? 36 : 37;
        send_fixed(direction_code, magnitude);
    }

    void move_axis_variable_rate(int axis, double rate_deg_per_sec) {
        if (axis < 0 || axis > 1) {
            throw AlpacaException("Invalid SynScan axis index");
        }

        const int dev = (axis == 0) ? 16 : 17;
        const double abs_deg_per_sec = std::abs(rate_deg_per_sec);

        auto send_variable = [&](int direction_code, uint16_t scaled_rate) {
            std::string cmd;
            cmd.reserve(8);
            cmd.push_back('P');
            cmd.push_back(static_cast<char>(3));
            cmd.push_back(static_cast<char>(dev));
            cmd.push_back(static_cast<char>(direction_code));
            cmd.push_back(static_cast<char>((scaled_rate >> 8) & 0xFF));
            cmd.push_back(static_cast<char>(scaled_rate & 0xFF));
            cmd.push_back(static_cast<char>(0));
            cmd.push_back(static_cast<char>(0));
            send_command_blind(cmd);
        };

        if (abs_deg_per_sec < 1e-6) {
            send_variable(6, 0);
            send_variable(7, 0);
            // Also send fixed-mode stop to cover handset firmware differences.
            move_axis_fixed_rate(axis, 0);
            return;
        }

        const double rate_arcsec_per_sec = abs_deg_per_sec * 3600.0;
        double scaled = std::round(rate_arcsec_per_sec * 4.0);
        if (scaled < 1.0) {
            scaled = 1.0;
        }
        if (scaled > 65535.0) {
            scaled = 65535.0;
        }
        const auto scaled_rate = static_cast<uint16_t>(scaled);
        const int direction_code = (rate_deg_per_sec > 0.0) ? 6 : 7;
        send_variable(direction_code, scaled_rate);
    }

    void stop_axes_before_close(bool ra, bool dec, int tracking_mode, std::chrono::milliseconds budget) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_ || !shared_link_.caller_owns()) {
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
        struct IgnoreInterrupt {
            const std::atomic<bool>*& cancel;
            const std::atomic<bool>* saved;
            explicit IgnoreInterrupt(const std::atomic<bool>*& c) : cancel(c), saved(std::exchange(c, nullptr)) {}
            ~IgnoreInterrupt() { cancel = saved; }
        } ignore_interrupt(read_cancel_);
        // The interrupt left the reply of the read it ended on its way, so a reply to a stop proves nothing by itself.
        // This byte comes back after everything sent before it.
        constexpr char kEchoByte = 'z';
        std::vector<std::string> commands;
        for (const int axis : {0, 1}) {
            if (!(axis == 0 ? ra : dec)) continue;
            const auto stops = util::axis_stop_commands(axis);
            commands.insert(commands.end(), stops.begin(), stops.end());
        }
        if (tracking_mode > 0) commands.push_back(std::string{'T', static_cast<char>(tracking_mode)});
        const auto deadline = std::chrono::steady_clock::now() + budget;
        const auto left_ms = [&] {
            const auto left =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
            return static_cast<int>(std::max<std::int64_t>(left.count(), 0));
        };
        const auto write = [&](const std::string& command) {
            if (write_data(command)) return;
            fail_link_if_gone_locked(errno);
            throw AlpacaException("Failed to send command to mount");
        };
        bool answering = true;
        // Sent again until the echo comes back: behind an interrupted body's burst a handset can miss a command.
        while (true) {
            for (const auto& command : commands) {
                write(command);
                if (!answering) continue;
                try {
                    (void)read_response(true, std::min(left_ms(), kFinalStopReplyMs));
                } catch (const AlpacaException&) {
                    if (shared_link_.lost()) throw;
                    answering = false;
                }
            }
            write(std::string{'K', kEchoByte});
            try {
                while (true) {
                    const std::string token = read_response(true, std::min(left_ms(), kFinalStopReplyMs));
                    if (!token.empty() && token.back() == kEchoByte) return;  // a cut stale reply may stand before it
                }
            } catch (const AlpacaException&) {
                if (shared_link_.lost() || left_ms() <= 0) throw;
            }
        }
    }

    std::pair<uint32_t, uint32_t> get_ra_dec_raw(bool precise) {
        const char* cmd = precise ? "e" : "E";
        for (int attempt = 0; attempt < 2; ++attempt) {
            std::string response = send_command(cmd, true, 0);
            if (auto parsed = parse_axis_pair_response(response, precise); parsed.has_value()) {
                return parsed.value();
            }
        }
        throw AlpacaException("Invalid SynScan RA/Dec response");
    }

    std::pair<uint32_t, uint32_t> get_alt_az_raw(bool precise) {
        const char* cmd = precise ? "z" : "Z";
        for (int attempt = 0; attempt < 2; ++attempt) {
            std::string response = send_command(cmd, true, 0);
            if (auto parsed = parse_axis_pair_response(response, precise); parsed.has_value()) {
                return parsed.value();
            }
        }
        throw AlpacaException("Invalid SynScan Alt/Az response");
    }

    void goto_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise) {
        std::string ra_hex = build_hex(ra_raw, precise ? 6 : 4);
        std::string dec_hex = build_hex(dec_raw, precise ? 6 : 4);
        if (precise) {
            ra_hex += "00";
            dec_hex += "00";
        }
        std::string cmd = std::string(precise ? "r" : "R") + ra_hex + "," + dec_hex;
        (void)send_command(cmd, true, 0);
    }

    void goto_alt_az_raw(uint32_t az_raw, uint32_t alt_raw, bool precise) {
        std::string az_hex = build_hex(az_raw, precise ? 6 : 4);
        std::string alt_hex = build_hex(alt_raw, precise ? 6 : 4);
        if (precise) {
            az_hex += "00";
            alt_hex += "00";
        }
        std::string cmd = std::string(precise ? "b" : "B") + az_hex + "," + alt_hex;
        (void)send_command(cmd, true, 0);
    }

    void sync_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise) {
        std::string ra_hex = build_hex(ra_raw, precise ? 6 : 4);
        std::string dec_hex = build_hex(dec_raw, precise ? 6 : 4);
        if (precise) {
            ra_hex += "00";
            dec_hex += "00";
        }
        std::string cmd = std::string(precise ? "s" : "S") + ra_hex + "," + dec_hex;
        (void)send_command(cmd, true, 0);
    }

    LocationInfo get_location() {
        // "w" returns 8 binary bytes & "#" — degree/minute/second/sign values of
        // 10, 13 or 35 would otherwise be eaten by the text framing (CR/LF strip
        // and '#' terminator detection) and corrupt the parsed coordinates.
        std::string response = send_command("w", true, 0, 8);  // eight bytes, or it throws
        auto to_u8 = [&](std::size_t index) {
            return static_cast<unsigned char>(response[index]);
        };
        int lat_deg = to_u8(0);
        int lat_min = to_u8(1);
        int lat_sec = to_u8(2);
        int lat_sign = to_u8(3);
        int lon_deg = to_u8(4);
        int lon_min = to_u8(5);
        int lon_sec = to_u8(6);
        int lon_sign = to_u8(7);

        double lat = static_cast<double>(lat_deg) + lat_min / 60.0 + lat_sec / 3600.0;
        if (lat_sign != 0) {
            lat = -lat;
        }
        double lon = static_cast<double>(lon_deg) + lon_min / 60.0 + lon_sec / 3600.0;
        if (lon_sign != 0) {
            lon = -lon;
        }
        LocationInfo info;
        info.latitude_degrees = lat;
        info.longitude_degrees = lon;
        return info;
    }

    void set_location(const LocationInfo& info) {
        // NexStar "W" (uppercase) sets the location: util::location_command() (nexstar_frame.h).
        (void)send_command(util::location_command(info.latitude_degrees, info.longitude_degrees), true, 0);
    }

    TimeInfo get_time() {
        // "h" returns 8 binary bytes & "#" — hour/minute/second/day values of
        // 10, 13 or 35 would otherwise be eaten by the text framing.
        std::string response = send_command("h", true, 0, 8);  // eight bytes, or it throws
        auto to_u8 = [&](std::size_t index) {
            return static_cast<unsigned char>(response[index]);
        };
        TimeInfo info;
        info.hour = to_u8(0);
        info.minute = to_u8(1);
        info.second = to_u8(2);
        info.month = to_u8(3);
        info.day = to_u8(4);
        info.year = to_u8(5);
        int tz_raw = to_u8(6);
        info.dst_enabled = to_u8(7) != 0;
        if (tz_raw > 127) {
            tz_raw = tz_raw - 256;
        }
        info.timezone_offset_minutes = tz_raw * 60;
        return info;
    }

    void set_time(const TimeInfo& info) {
        int tz_hours = info.timezone_offset_minutes / 60;
        int tz_byte = tz_hours;
        if (tz_byte < 0) {
            tz_byte = 256 + tz_byte;
        }

        std::string cmd;
        cmd.reserve(1 + 8);
        cmd.push_back('H');
        cmd.push_back(static_cast<char>(info.hour));
        cmd.push_back(static_cast<char>(info.minute));
        cmd.push_back(static_cast<char>(info.second));
        cmd.push_back(static_cast<char>(info.month));
        cmd.push_back(static_cast<char>(info.day));
        cmd.push_back(static_cast<char>(info.year));
        cmd.push_back(static_cast<char>(tz_byte));
        cmd.push_back(static_cast<char>(info.dst_enabled ? 1 : 0));
        (void)send_command(cmd, true, 0);
    }

private:
    // Before each exchange. #3906: a command that waited for mutex_ while its driver's link was lost and another one
    // connected must not reach that other mount.
    void require_link_locked() const {
        if (!connected_) {
            throw AlpacaException("Not connected to mount");
        }
        if (!shared_link_.caller_owns()) {
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
    }

    bool connect_serial(const std::string& port_path, int baud_rate) {
        speed_t speed = B9600;
        switch (baud_rate) {
            case 9600: speed = B9600; break;
            case 19200: speed = B19200; break;
            case 38400: speed = B38400; break;
            case 57600: speed = B57600; break;
            case 115200: speed = B115200; break;
            default: speed = B9600; break;
        }
        // SerialLink (issue #1202) claims the port for this mount, so another
        // driver's connect or another vendor's auto-detect probe (the
        // Sky-Watcher scan shares Prolific/FTDI/CP210x adapter classes with a
        // SynScan handset) never opens it while it is ours, and locks it for
        // exclusive use so another program cannot either. The fd stays non-blocking; every
        // read and write below is bounded with poll().
        link_ = util::SerialLink::open(
            port_path, util::SerialClaimKind::Link, kSerialOwner,
            [speed](struct termios& tty) { configure_synscan_line(tty, speed); }, &last_connect_error_);
        if (!link_) {
            ALPACA_LOG_ERROR("SynScan", last_connect_error_);
            return false;
        }
        serial_fd_ = link_.fd();
        // Drop whatever is already queued on the port before the first
        // exchange - the same flush probe_synscan_port() does. A reply to a
        // command the previous session never read (abrupt service restart
        // mid-poll) is otherwise the first thing echo_test() reads (review
        // finding on PR #3). Only the tty layer's buffer is cleared: a USB
        // adapter's own FIFO can still deliver a late token after this, which
        // is what echo_test()'s drain-past-stale-tokens loop is for.
        tcflush(serial_fd_, TCIOFLUSH);
        return true;
    }

    // One deadline for the lookup and the connect, and @p cancel (#2711, #2712): this runs under the wrapper lock,
    // and a bare blocking connect() to an unreachable host would hold it for the kernel's ~127 s.
    bool connect_network(const std::string& host, int port, const std::atomic<bool>* cancel) {
        constexpr int kConnectTimeoutMs = 7000;
        const util::TcpConnectResult connected = util::connect_tcp(host, port, kConnectTimeoutMs, cancel);
        if (connected.fd < 0) {
            last_connect_error_ = "could not connect to " + host + ":" + std::to_string(port) + ": " + connected.error;
            // Client-triggerable, so below WARNING (decision 0007 rule 9); the client gets the reason.
            ALPACA_LOG_INFO("SynScan", "Network connect failed: " + last_connect_error_);
            return false;
        }
        socket_fd_ = connected.fd;
        configure_network_timeouts();
        return true;
    }

    void disconnect_serial() {
        serial_fd_ = -1;
        link_.close();
    }

    void disconnect_network() {
        if (socket_fd_ >= 0) {
            close(socket_fd_);
            socket_fd_ = -1;
        }
    }

    // What came in since the last exchange answers nothing that is still asked: a handset that stops a moving axis
    // acknowledges the blind stop commands after send_command_blind() has stopped reading (#4213). Left in the buffer,
    // one of those '#' ends the next reply before it arrives, and every reply after it is one behind. A dead link is
    // left to the write and the read that follow.
    void discard_stale_input_locked() {
        if (connection_type_ == ConnectionType::Serial) {
            tcflush(serial_fd_, TCIFLUSH);
            return;
        }
        // Bounded: a peer that sends without pause must not hold the wrapper lock here. The exchange that follows
        // fails on what is left.
        constexpr int kMaxStaleReads = 16;
        char stale[256];
        for (int reads = 0; reads < kMaxStaleReads && ::recv(socket_fd_, stale, sizeof stale, MSG_DONTWAIT) > 0;
             ++reads) {
        }
    }

    bool write_data(const std::string& data) {
        if (connection_type_ == ConnectionType::Serial) {
            return write_serial(data);
        }
        return write_network(data);
    }

    bool write_serial(const std::string& data) {
        return link_.write_all(data);  // the util::SerialLink verdict judges a failure (#2262); errno is kept
    }

    bool write_network(const std::string& data) {
        if (const int err = send_fault_for(data)) {
            errno = err;  // as a failed send() leaves it, for fail_link_if_gone_locked()
            return false;
        }
        // Loop over short sends; MSG_NOSIGNAL so a dropped peer can't SIGPIPE
        // the server.
        return util::send_all(socket_fd_, data.c_str(), data.length(), MSG_NOSIGNAL);
    }

    int send_fault_for(const std::string& data) const {
        std::function<int(const std::string&)> hook;
        {
            std::lock_guard<std::mutex> lock(send_fault_mutex_);
            hook = send_fault_;
        }
        return hook ? hook(data) : 0;
    }

    // One reply read for both transports: util::read_until on the tty or
    // util::read_until_socket on the TCP fd. The wait is poll()-bounded, so the
    // old 10 ms pacing sleep is gone.
    util::ReadResult read_reply(const util::ReadSpec& spec, std::chrono::steady_clock::time_point deadline) {
        if (connection_type_ == ConnectionType::Serial) {
            return util::read_until(link_, spec, deadline);
        }
        return util::read_until_socket(socket_fd_, spec, deadline);
    }

    // A hangup on a read (decision 0009 rule 2a): the port is gone over serial, the peer closed or reset the stream
    // over TCP (EOF reads as ECONNRESET). Either way the link is lost at once.
    [[noreturn]] void throw_link_lost(int err) {
        fail_link_locked(std::string("SynScan ") + (connection_type_ == ConnectionType::Serial ? "serial" : "network") +
                         " link lost (hangup): " + util::errno_string(err));
    }

    // A failed write that says the link is gone (`err` the write's errno) loses it at once: over serial the
    // util::SerialLink verdict (EIO/ENXIO/ENODEV/EBADF, #2262), over TCP util::socket_hangup_errno() (EPIPE,
    // ECONNRESET, ENOTCONN, EBADF, ENOTSOCK). A write timeout, EHOSTUNREACH or ENETUNREACH is not: that stays a failed
    // exchange for the fault latch.
    void fail_link_if_gone_locked(int err) {
        if (connection_type_ == ConnectionType::Serial ? link_.lost() : util::socket_hangup_errno(err)) {
            fail_link_locked(std::string("SynScan ") +
                             (connection_type_ == ConnectionType::Serial ? "serial" : "network") +
                             " link lost (write): " + util::errno_string(err));
        }
    }

    // Decision 0009 rule 2a: release the port so a replugged mount can be reopened, latch the loss for the driver
    // (its Connected getter, its poll and its connect) and fail with NotConnected. Caller holds mutex_ inside an
    // exchange, so the link is connected; the driver calls the wrapper with its own mutexes free, so no driver lock is
    // taken under this one.
    [[noreturn]] void fail_link_locked(const std::string& reason) {
        ALPACA_LOG_ERROR("SynScan", "Mount link lost on " + location_locked() + ": " + reason +
                                        " (port released; reconnect to resume)");
        shared_link_.lose(reason);
        disconnect_locked();
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    std::string location_locked() const {
        return connection_type_ == ConnectionType::Serial
                   ? connection_info_.port_path
                   : connection_info_.host + ":" + std::to_string(connection_info_.tcp_port);
    }

    // A read that set_interrupt(true) ended (#2070): the disconnect that raised it owns the link, so this is not a
    // fault and not a loss. NotConnected, the code of an exchange on a closing link; no fault text, no latch.
    [[noreturn]] static void throw_interrupted() {
        throw AlpacaException("SynScan exchange interrupted: the link is closing", AlpacaError::NotConnected);
    }

    // The read slice of the byte-at-a-time loop: 100 ms over serial, the
    // socket's SO_RCVTIMEO (kSocketTimeoutMs) over TCP. A reply read waits this
    // long past its timeout for the byte in flight (ReadSpec::late_byte_grace).
    std::chrono::milliseconds read_slice() const {
        return std::chrono::milliseconds(connection_type_ == ConnectionType::Serial ? 100 : kSocketTimeoutMs);
    }

    // The reply without its '#': a read that ended on the terminator holds it
    // as its last byte; an idle or timed-out read holds no '#'.
    static std::string without_terminator(const util::ReadResult& r) {
        std::string bytes = r.bytes;
        if (r.outcome == util::ReadOutcome::Terminator) bytes.pop_back();
        return bytes;
    }

    std::string read_response(bool require_hash_terminator, int timeout_ms, int binary_bytes = 0) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        util::ReadSpec spec;
        spec.max_len = kMaxReplyLen;
        spec.cancel = read_cancel_;  // a disconnect ends the read at once (#2070)
        // When binary_bytes > 0, read exactly that many raw bytes first
        // (no CR/LF filtering, no '#' detection) then drain the '#' terminator.
        // This prevents binary values like 0x23 ('#') or 0x0A/0x0D from being
        // misinterpreted as protocol framing characters.
        if (binary_bytes > 0) {
            spec.stop = util::ReadSpec::Stop::Length;
            spec.length = static_cast<std::size_t>(binary_bytes);
            spec.skip.clear();
            // The byte-at-a-time loop read on after each payload byte without
            // checking the timeout, so a payload byte that comes within one
            // read slice of the last (or of the timeout) is still payload.
            spec.late_byte_grace = read_slice();
            const auto r = read_reply(spec, deadline);
            if (r.outcome == util::ReadOutcome::LinkDead) throw_link_lost(r.err);
            if (r.outcome == util::ReadOutcome::Cancelled) throw_interrupted();
            if (r.outcome != util::ReadOutcome::Length) {
                if (!require_hash_terminator) return r.bytes;
                throw AlpacaException("Timeout waiting for SynScan response");
            }
            // The drain waits at least one read slice for the '#', as the
            // byte-at-a-time drain did.
            if (require_hash_terminator)
                drain_hash_terminator(std::max(deadline, std::chrono::steady_clock::now() + read_slice()));
            return r.bytes;
        }
        // The terminator ends the reply; without one the reply ends when the
        // line goes quiet for 100 ms after its first byte. CR/LF are dropped.
        if (!require_hash_terminator) {
            spec.stop = util::ReadSpec::Stop::TerminatorOrIdleGap;
            spec.idle_gap = std::chrono::milliseconds(100);
        }
        // The byte in flight when the timeout runs out settles the reply: a
        // late '#' ends it, any other byte is kept and the reply timed out.
        spec.late_byte_grace = read_slice();
        const auto r = read_reply(spec, deadline);
        switch (r.outcome) {
            case util::ReadOutcome::LinkDead:
                throw_link_lost(r.err);
            case util::ReadOutcome::Overflow:
                throw AlpacaException("SynScan response too long");
            case util::ReadOutcome::Cancelled:
                throw_interrupted();
            case util::ReadOutcome::Timeout:
                if (!require_hash_terminator) return r.bytes;
                throw AlpacaException("Timeout waiting for SynScan response");
            default:
                return without_terminator(r);
        }
    }

    void drain_hash_terminator(std::chrono::steady_clock::time_point deadline) {
        // Read and discard the byte after a binary payload (the '#', or anything
        // else); a terminator that never arrives leaves the payload valid.
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Length;
        spec.length = 1;
        spec.skip.clear();
        spec.cancel = read_cancel_;  // a cancelled drain leaves the payload valid, like a missing '#'
        const auto r = read_reply(spec, deadline);
        if (r.outcome == util::ReadOutcome::LinkDead) throw_link_lost(r.err);
    }

    void configure_network_timeouts() {
        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = kSocketTimeoutMs * 1000;
        setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    }

private:
    mutable std::mutex mutex_;
    bool connected_;
    // The session on the link, its loss (fail_link_locked(), until the next connect()) and the reason for the driver's
    // get_link_fault() (decision 0009 rule 5). A getter reads them without the wire (#3906).
    util::SharedLink shared_link_;
    // set_interrupt(): read without mutex_ by every reply read (ReadSpec::cancel), so a disconnect ends one in flight
    // without waiting for the lock that read holds (#2070). Cleared by set_interrupt(false) and the next connect().
    std::atomic<bool> interrupt_{false};
    std::mutex interrupt_mutex_;                          // leaf: a write of interrupt_ and the session it is for
    const std::atomic<bool>* read_cancel_ = &interrupt_;  // null while stop_axes_before_close() reads; under mutex_
    // set_send_fault_for_testing() (#2753); empty in production. Its own leaf mutex, never held across the hook.
    mutable std::mutex send_fault_mutex_;
    std::function<int(const std::string&)> send_fault_;
    ConnectionType connection_type_;
    ConnectionInfo connection_info_;

    util::SerialLink link_;
    int serial_fd_;  // link_.fd() while connected over serial, else -1
    int socket_fd_;
    std::string last_connect_error_;
};

SynScanProtocolWrapper::SynScanProtocolWrapper() : SynScanProtocolWrapper(/*any_session=*/false) {}
SynScanProtocolWrapper::SynScanProtocolWrapper(bool any_session) : pimpl_(shared_impl(), any_session) {}
SynScanProtocolWrapper::~SynScanProtocolWrapper() = default;

SynScanProtocolWrapper& SynScanProtocolWrapper::instance() {
    static SynScanProtocolWrapper wrapper(/*any_session=*/true);
    return wrapper;
}

const std::shared_ptr<SynScanProtocolWrapper::Impl>& SynScanProtocolWrapper::shared_impl() {
    static const auto impl = std::make_shared<Impl>();
    return impl;
}

bool SynScanProtocolWrapper::connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
    return pimpl_->connect(info, cancel);
}

void SynScanProtocolWrapper::disconnect() {
    pimpl_->disconnect();
}

void SynScanProtocolWrapper::set_interrupt(bool interrupt) noexcept { pimpl_->set_interrupt(interrupt); }

bool SynScanProtocolWrapper::is_connected() const {
    return pimpl_->is_connected();
}

std::string SynScanProtocolWrapper::last_connect_error() const { return pimpl_->last_connect_error(); }

bool SynScanProtocolWrapper::link_alive() const noexcept { return pimpl_->link_alive(); }

std::string SynScanProtocolWrapper::link_fault() const { return pimpl_->link_fault(); }

void SynScanProtocolWrapper::set_send_fault_for_testing(std::function<int(const std::string& command)> hook) {
    pimpl_->set_send_fault(std::move(hook));
}

std::string SynScanProtocolWrapper::send_command(const std::string& command,
                                                 bool require_hash_terminator,
                                                 int timeout_ms_override) {
    return pimpl_->send_command(command, require_hash_terminator, timeout_ms_override);
}

std::string SynScanProtocolWrapper::send_raw_command(const std::string& bytes,
                                                     bool require_hash_terminator,
                                                     int timeout_ms_override) {
    return pimpl_->send_command(bytes, require_hash_terminator, timeout_ms_override);
}

void SynScanProtocolWrapper::send_command_blind(const std::string& command) {
    pimpl_->send_command_blind(command);
}

bool SynScanProtocolWrapper::echo_test() { return pimpl_->echo_test(); }

std::string SynScanProtocolWrapper::get_handset_firmware_version() {
    return pimpl_->get_handset_firmware_version();
}

int SynScanProtocolWrapper::get_model_id() {
    return pimpl_->get_model_id();
}

bool SynScanProtocolWrapper::is_aligned() {
    return pimpl_->is_aligned();
}

bool SynScanProtocolWrapper::is_goto_in_progress() {
    return pimpl_->is_goto_in_progress();
}

void SynScanProtocolWrapper::cancel_goto() {
    pimpl_->cancel_goto();
}

char SynScanProtocolWrapper::get_pointing_state() {
    return pimpl_->get_pointing_state();
}

int SynScanProtocolWrapper::get_tracking_mode() {
    return pimpl_->get_tracking_mode();
}

void SynScanProtocolWrapper::set_tracking_mode(int mode) {
    pimpl_->set_tracking_mode(mode);
}

void SynScanProtocolWrapper::move_axis_fixed_rate(int axis, int rate) {
    pimpl_->move_axis_fixed_rate(axis, rate);
}

void SynScanProtocolWrapper::move_axis_variable_rate(int axis, double rate_deg_per_sec) {
    pimpl_->move_axis_variable_rate(axis, rate_deg_per_sec);
}

void SynScanProtocolWrapper::stop_axes_before_close(bool ra, bool dec, int tracking_mode,
                                                    std::chrono::milliseconds budget) {
    pimpl_->stop_axes_before_close(ra, dec, tracking_mode, budget);
}

std::pair<uint32_t, uint32_t> SynScanProtocolWrapper::get_ra_dec_raw(bool precise) {
    return pimpl_->get_ra_dec_raw(precise);
}

std::pair<uint32_t, uint32_t> SynScanProtocolWrapper::get_alt_az_raw(bool precise) {
    return pimpl_->get_alt_az_raw(precise);
}

void SynScanProtocolWrapper::goto_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise) {
    pimpl_->goto_ra_dec_raw(ra_raw, dec_raw, precise);
}

void SynScanProtocolWrapper::goto_alt_az_raw(uint32_t az_raw, uint32_t alt_raw, bool precise) {
    pimpl_->goto_alt_az_raw(az_raw, alt_raw, precise);
}

void SynScanProtocolWrapper::sync_ra_dec_raw(uint32_t ra_raw, uint32_t dec_raw, bool precise) {
    pimpl_->sync_ra_dec_raw(ra_raw, dec_raw, precise);
}

LocationInfo SynScanProtocolWrapper::get_location() {
    return pimpl_->get_location();
}

void SynScanProtocolWrapper::set_location(const LocationInfo& info) {
    pimpl_->set_location(info);
}

TimeInfo SynScanProtocolWrapper::get_time() {
    return pimpl_->get_time();
}

void SynScanProtocolWrapper::set_time(const TimeInfo& info) {
    pimpl_->set_time(info);
}

const std::vector<std::string>& synscan_usb_tokens() {
    static const std::vector<std::string> tokens{"Prolific", "PL2303",     "067b",      "FTDI",
                                                 "CP210",    "USB_Serial", "USB-Serial"};
    return tokens;
}

} // namespace alpacacore::vendor::synscan
