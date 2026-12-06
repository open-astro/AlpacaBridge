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
#include <alpacacore/vendor/gemini/gemini_pdh_protocol_wrapper.h>
#include <errno.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::gemini {

namespace {

// Tag letters the vendor driver splits the >G# payload on (C# String.Split).
constexpr std::string_view kFrameDelimiters = "DUATMBCSHVP";
constexpr int kFrameFieldCount = 17;

// Longest plausible frame: the >G# status is ~60 chars. Anything longer is
// garbage -- drop it and resynchronise on the next '#'.
constexpr std::size_t kMaxFrameLen = 256;

// Re-poll >G# when the cached frame is older than this. Two seconds keeps
// NINA's telemetry fresh while staying well under the firmware's own ~3 s
// sensor cadence the vendor app assumes.
constexpr int kStatusPollMs = 2000;

// Reply timeout for the identity/version/status requests at connect.
constexpr int kRequestTimeoutMs = 2500;

// Consecutive >G# polls that produce no status frame before the link is
// declared faulted (issue #237). Three polls at kStatusPollMs is ~6 s of
// silence: long enough that one lost frame or a slow reply never trips it,
// short enough that a client polling at 2-8 s sees the fault on its next
// read instead of half an hour of byte-identical telemetry. A failed poll
// write that fails with anything but a hangup errno counts the same as an
// unanswered one. A fault that stands for util::kLinkStalenessBound (30 s, so
// about 36 s after the last frame) loses the link (decision 0009 rule 2b); the
// bound is well past this threshold.
constexpr int kLinkFaultPolls = 3;

// Handshake cadence: the CH340 adapter asserts DTR on open, which resets the
// hub's MCU; the vendor driver sleeps a flat 2 s before its first >H#. Same
// staggered retry as the Gemini focuser (100 ms, 2 s, 1 s -- worst case ~9 s,
// inside the ASCOM client's 10 s connect budget).
constexpr int kHandshakeRetries = 3;

// Operator-facing owner name for the port registry (#1202), shared by the
// probe and the connected link, so a scan counts a connected hub's port as a
// sibling instead of opening it.
constexpr const char* kSerialOwner = "Gemini power hub";

// The reader's per-read window (the old VTIME of 0.5 s), so the loop notices
// its stop flag and the stale-cache poll promptly.
constexpr int kReadWindowMs = 500;

double parse_double_or(const std::string& text, double fallback) {
    if (text.empty()) return fallback;
    char* end = nullptr;
    const double v = std::strtod(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || !std::isfinite(v)) return fallback;
    return v;
}

int parse_int_or(const std::string& text, int fallback) {
    if (text.empty()) return fallback;
    char* end = nullptr;
    const long v = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0') return fallback;
    return static_cast<int>(v);
}

bool all_digits(const std::string& s, std::size_t at_least) {
    if (s.size() < at_least) return false;
    for (char c : s) {
        if (!std::isdigit(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

PdhDewMode mode_from_int(int m) {
    switch (m) {
        case 0:
            return PdhDewMode::Auto;
        case 2:
            return PdhDewMode::Switch;
        default:
            return PdhDewMode::Manual;
    }
}

std::string strip_frame(std::string frame) {
    std::erase_if(frame, [](char c) { return c == '\r' || c == '\n' || c == '#'; });
    return frame;
}

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340
// adapter asserts DTR on open, which pulses the MCU reset line; keeping DTR
// high across close means a subsequent reopen does not reset the hub again
// (Gemini focuser / flat panel lesson).
void configure_pdh_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~HUPCL;  // keep DTR high on close -- avoids CH340 MCU reset on reopen
}

// Read one '#'-terminated frame (terminator stripped, CR/LF skipped) within
// timeout_ms. @p carry preserves a partial frame across calls so a frame that
// straddles two poll windows keeps its leading bytes. The read goes through
// @p link, whose verdict judges a failure (util::SerialLink, #2262: EIO,
// ENXIO, ENODEV, EBADF). With @p hangup set, a read the link judges lost ends
// the call at once and stores the errno there; without it (the probe) the read
// backs off and keeps trying until the window ends.
std::optional<std::string> read_frame(util::SerialLink& link, int timeout_ms, std::string& carry,
                                      int* hangup = nullptr) {
    std::string frame = std::move(carry);
    carry.clear();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        char ch = 0;
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        // Bounded by poll() (util::tty_read), never by VMIN/VTIME: a port
        // another program retunes to VMIN=1 cannot park this read (#1202).
        const ssize_t r = link.read(&ch, 1, static_cast<int>(std::max<long long>(remaining.count(), 0)));
        if (r == 1) {
            if (ch == '#') {
                return frame;
            }
            if (ch == '\r' || ch == '\n') {
                continue;
            }
            frame += ch;
            if (frame.size() > kMaxFrameLen) {
                frame.clear();  // garbage -- resynchronise on the next terminator
            }
        } else if (r < 0) {
            // Persistent read error: the tty is hung up (unplugged adapter,
            // closed pty master), which tty_read reports at once as EIO
            // (issue #772). The connected reader hands it up as a lost link
            // (decision 0009); the probe backs off instead of spinning. A 0
            // is the window running out, which ends the loop.
            const int err = errno;
            if (hangup != nullptr && link.lost()) {
                *hangup = err;
                carry = std::move(frame);
                return std::nullopt;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
    carry = std::move(frame);
    return std::nullopt;
}

// Through @p link, whose verdict judges a failure (#2262); errno is kept.
bool write_line(util::SerialLink& link, const std::string& cmd) {
    // The vendor driver sends every command via SerialPort.WriteLine(), i.e.
    // ">X#\n". Mirror it exactly: the firmware is only proven against that.
    return link.write_all(cmd + "\n");
}

// Probe a serial port with the hub's identity handshake. Returns true only
// when is_pdh_handshake_reply() accepts the reply, so ports hosting the Gemini
// focuser or a flat panel (same CH340 adapter family) are rejected.
bool probe_pdh_port(const std::string& port_path) {
    // The probe's claim lasts exactly as long as `link`: a connect or another
    // scan waits for it, and a port a connected driver holds is refused here
    // without being opened (#1202).
    std::string error;
    auto link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_pdh_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("Gemini", "Power hub probe skipped " + port_path + ": " + error);
        return false;
    }
    const int fd = link.fd();
    tcflush(fd, TCIOFLUSH);

    bool found = false;
    for (int attempt = 0; attempt < 2 && !found; ++attempt) {
        // First attempt waits out the post-DTR-reset boot (vendor: 2 s flat).
        std::this_thread::sleep_for(std::chrono::seconds(attempt == 0 ? 2 : 1));
        tcflush(fd, TCIOFLUSH);
        if (!write_line(link, ">H#")) {
            continue;
        }
        // The firmware may interleave a streamed status frame before the
        // handshake reply; keep reading frames until the deadline.
        std::string carry;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kRequestTimeoutMs);
        while (std::chrono::steady_clock::now() < deadline) {
            const auto remaining =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
            auto frame = read_frame(link, static_cast<int>(std::max<long long>(remaining.count(), 1)), carry);
            if (!frame.has_value()) continue;
            if (is_pdh_handshake_reply(*frame)) {
                found = true;
                break;
            }
            if (frame->rfind("*HGeminiPowerBox", 0) == 0) {
                ALPACA_LOG_WARN("Gemini", "Port " + port_path + " answered '" + *frame +
                                              "' -- a Gemini power box, but not the Advanced 3 this driver supports");
                break;
            }
        }
        if (!found) {
            ALPACA_LOG_DEBUG("Gemini", "Power hub probe attempt " + std::to_string(attempt + 1) +
                                           " got no identity reply from " + port_path);
        }
    }

    // HUPCL is already cleared by configure_pdh_line(); DTR stays high when
    // `link` closes the port.
    return found;
}

// The raw /dev/ttyUSBn fallback has no by-id name to filter on, so without
// this check it would open (and DTR-reset) EVERY serial device on the box.
bool raw_port_looks_like_pdh_candidate(const std::string& port_path, const std::filesystem::path& tty_class_dir) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class_dir);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, gemini_pdh_usb_tokens());
}

}  // namespace

bool is_pdh_handshake_reply(const std::string& reply) {
    const std::string frame = strip_frame(reply);
    if (frame.rfind("*H", 0) != 0 || frame.size() == 2) return false;
    // Named other products on the same CH340 adapters: a flat panel, or the PowerBox Plus V3 and its frame layout.
    return frame.find("FlatPanel") == std::string::npos && frame.find("PowerBoxPlusV") == std::string::npos;
}

std::string format_pdh_firmware(int version) {
    if (version >= 100 && version <= 999) {
        const std::string digits = std::to_string(version);
        return std::string(1, digits[0]) + "." + digits[1] + "." + digits[2];
    }
    return std::to_string(version);
}

std::optional<PdhState> parse_pdh_status_frame(const std::string& frame_in) {
    const std::string frame = strip_frame(frame_in);
    if (frame.size() < 2 || frame[0] != '*' || frame[1] != 'G') {
        return std::nullopt;
    }

    // Split on the tag letters, keeping empty pieces (C# String.Split semantics)
    // so the positional indexes match the vendor driver exactly.
    std::vector<std::string> f;
    std::string cur;
    for (std::size_t i = 2; i < frame.size(); ++i) {
        const char c = frame[i];
        if (kFrameDelimiters.find(c) != std::string_view::npos) {
            f.push_back(cur);
            cur.clear();
        } else {
            cur += c;
        }
    }
    f.push_back(cur);
    if (f.size() < static_cast<std::size_t>(kFrameFieldCount)) {
        return std::nullopt;
    }
    if (!all_digits(f[0], 4) || !all_digits(f[1], 6)) {
        return std::nullopt;
    }

    PdhState s;
    for (std::size_t i = 0; i < s.dc.size(); ++i) {
        s.dc[i] = (f[0][i] != '0');
    }
    for (std::size_t i = 0; i < s.usb.size(); ++i) {
        s.usb[i] = (f[1][i] != '0');
    }
    s.aht20_attached = (f[2] == "1");
    s.ds18b20_attached = (f[3] == "1");

    s.dew6.enabled = (parse_int_or(f[4], 0) != 0);
    s.dew6.mode = mode_from_int(parse_int_or(f[5], 1));
    s.dew7.enabled = (parse_int_or(f[6], 0) != 0);
    s.dew7.mode = mode_from_int(parse_int_or(f[7], 1));
    s.dew6.manual_pwm = std::clamp(parse_int_or(f[8], 0), 0, kPdhDewPwmMax);
    s.dew7.manual_pwm = std::clamp(parse_int_or(f[9], 0), 0, kPdhDewPwmMax);

    // Absent sensors: the firmware's fields are meaningless (the vendor app
    // shows "NaN"), so apply the -127 degC / 0 % RH unconnected convention.
    s.lens_temp = s.ds18b20_attached ? parse_double_or(f[10], -127.0) : -127.0;
    s.ambient_temp = s.aht20_attached ? parse_double_or(f[11], -127.0) : -127.0;
    s.humidity = s.aht20_attached ? std::clamp(parse_double_or(f[12], 0.0), 0.0, 100.0) : 0.0;
    s.dew_point = s.aht20_attached ? parse_double_or(f[13], -127.0) : -127.0;

    s.input_voltage = std::max(0.0, parse_double_or(f[14], 0.0));
    s.output_current = std::max(0.0, parse_double_or(f[15], 0.0));
    s.output_power = std::max(0.0, parse_double_or(f[16], 0.0));
    s.valid = true;
    return s;
}

namespace {
GeminiPdhScanHooks& scan_hooks() {
    static GeminiPdhScanHooks hooks;
    return hooks;
}
}  // namespace

void set_gemini_pdh_scan_hooks_for_testing(GeminiPdhScanHooks hooks) { scan_hooks() = std::move(hooks); }

namespace {
std::mutex g_wrapper_hooks_mutex;
GeminiPdhWrapperHooks g_wrapper_hooks;  // guarded by g_wrapper_hooks_mutex

// Copies the hook under the mutex and runs it with none held.
void run_wrapper_hook(std::function<void()> GeminiPdhWrapperHooks::*member) {
    std::function<void()> hook;
    {
        std::lock_guard<std::mutex> lock(g_wrapper_hooks_mutex);
        hook = g_wrapper_hooks.*member;
    }
    if (hook) hook();
}
}  // namespace

void set_gemini_pdh_wrapper_hooks_for_testing(GeminiPdhWrapperHooks hooks) {
    std::lock_guard<std::mutex> lock(g_wrapper_hooks_mutex);
    g_wrapper_hooks = std::move(hooks);
}

bool probe_gemini_pdh_port(const std::string& port_path) {
    if (const auto& on_probe = scan_hooks().on_probe) on_probe(port_path);
    return probe_pdh_port(port_path);
}

std::vector<GeminiPdhPortInfo> enumerate_gemini_pdh_ports() {
    if (const auto& enumerate = scan_hooks().enumerate) return enumerate();
    const catalog::AttachedDeviceRoots& roots = scan_hooks().roots;
    std::vector<GeminiPdhPortInfo> results;

    // Canonical paths already queued from by-id, so the raw-node pass never
    // re-opens (and DTR-resets) a port the by-id pass already claimed.
    std::set<std::string> probed;

    struct Candidate {
        std::string path;
        std::string name;  // by-id symlink name, empty for raw nodes
    };
    std::vector<Candidate> candidates;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            const std::string& name = sym.name;
            // The hub uses a CH340/CH341 USB-serial bridge (vendor 1a86): the
            // vendor's ReadMe requires the CH341 driver on Windows.
            const bool is_candidate =
                (name.find("USB_Serial") != std::string::npos) || (name.find("CH340") != std::string::npos) ||
                (name.find("CH341") != std::string::npos) || (name.find("1a86") != std::string::npos);
            if (!is_candidate) continue;

            std::error_code ec;
            std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec) continue;  // unplugged mid-scan -- skip, don't abort the enumeration
            probed.insert(resolved);
            candidates.push_back({resolved, name});
        }
    }

    // Also probe raw /dev/ttyUSB* nodes: generic CH340 adapters report identical
    // descriptor strings with no serial number, so udev's by-id naming collides
    // when two are plugged in and only ONE gets a symlink.
    for (int i = 0; i < 10; ++i) {
        std::string port = (roots.dev / ("ttyUSB" + std::to_string(i))).string();
        if (!alpacacore::util::path_exists(port)) continue;
        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_pdh_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);
        candidates.push_back({resolved, ""});
    }

    // Probe every candidate concurrently: a non-responsive port costs the full
    // handshake timeout, so one thread per port bounds the scan to one port's
    // worst case (issue #218 lesson).
    //
    // A port a connected device holds is never opened (#1202). Another kind's
    // port is skipped; a connected hub's port keeps its place in the results
    // unprobed, so the auto-detect index stays stable while it is connected.
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        const auto use = util::serial_candidate_use(c.path, kSerialOwner);
        if (use == util::SerialCandidateUse::HeldByOther) {
            ALPACA_LOG_DEBUG("Gemini", "Skipping " + c.path + ": held by another connected device");
            continue;
        }
        if (use == util::SerialCandidateUse::HeldBySibling) {
            found[i] = 1;
            ALPACA_LOG_DEBUG("Gemini", "Counting " + c.path + " without probing it: a connected power hub holds it");
            continue;
        }
        ALPACA_LOG_INFO("Gemini", "Probing " + c.path + (c.name.empty() ? "" : " (" + c.name + ")") +
                                      " for a Power & Data Hubs Advanced 3...");
        workers.emplace_back([&, i] { found[i] = probe_pdh_port(candidates[i].path) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (!found[i]) continue;
        ALPACA_LOG_INFO("Gemini", "Found Power & Data Hubs Advanced 3 on " + candidates[i].path);
        results.push_back({candidates[i].path, candidates[i].name});
    }

    return results;
}

class GeminiPdhProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : clock_(clock) {}

    ~Impl() {
        // The teardown itself, not disconnect(): the on_disconnect test hook may throw.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        teardown_locked_free();
    }

    int connect(const PdhConnectionConfig& config) {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            if (connected_) {
                throw AlpacaException("Gemini power hub already connected; call disconnect() first",
                                      AlpacaError::InvalidOperation);
            }
        }
        // A session the link loss ended left its reader exited but not joined
        // (it never joins itself) and its loss reason kept: start clean. On a
        // wrapper that was disconnected this only re-clears what is clear.
        teardown_locked_free();
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            // configure_pdh_line() hardcodes B19200; reject any other rate
            // rather than silently ignoring it.
            if (config.baud_rate != kPdhBaudRate) {
                throw AlpacaException(
                    "Gemini power hub baud rate is fixed at 19200, got " + std::to_string(config.baud_rate),
                    AlpacaError::InvalidValue);
            }
            config_ = config;
            open_serial_locked();
        }
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            health_.reset();
            lost_reason_.clear();
        }
        connect_hangup_errno_.store(0);
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)

        // The reader thread owns every read from here on (handshake included),
        // so an unsolicited status frame arriving mid-handshake is routed to
        // the cache instead of being mistaken for the >H# reply.
        reader_running_.store(true);
        reader_thread_ = std::thread([this] { reader_loop(); });

        int firmware = 0;
        try {
            bool success = false;
            for (int attempt = 0; attempt < kHandshakeRetries && !success; ++attempt) {
                throw_if_lost_during_connect();
                if (attempt == 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                } else if (attempt == 1) {
                    std::this_thread::sleep_for(std::chrono::seconds(2));
                } else {
                    std::this_thread::sleep_for(std::chrono::seconds(1));
                }
                try {
                    const std::string reply = request(">H#", 'H', kRequestTimeoutMs);
                    if (is_pdh_handshake_reply(reply)) {
                        success = true;
                        unlisted_model_.store(strip_frame(reply) != kPdhHandshakeReply);
                        if (unlisted_model_.load()) {
                            ALPACA_LOG_WARN("Gemini", "Power hub reports an unlisted model: " + reply);
                        }
                    } else {
                        ALPACA_LOG_WARN("Gemini", "Power hub handshake attempt " + std::to_string(attempt + 1) +
                                                      " got an unexpected identity: " + reply);
                    }
                } catch (const std::exception& e) {
                    // A pulled cable is not worth another attempt.
                    throw_if_lost_during_connect();
                    ALPACA_LOG_WARN("Gemini", "Power hub handshake attempt " + std::to_string(attempt + 1) +
                                                  " failed: " + e.what());
                }
            }
            throw_if_lost_during_connect();
            if (!success) {
                throw AlpacaException(
                    "Gemini power hub handshake failed after " + std::to_string(kHandshakeRetries) + " attempts",
                    AlpacaError::NotConnected);
            }

            run_wrapper_hook(&GeminiPdhWrapperHooks::before_version_request);
            const std::string version_reply = request(">V#", 'V', kRequestTimeoutMs);
            firmware = parse_int_or(strip_frame(version_reply).substr(2), -1);
            if (firmware < 0) {
                throw AlpacaException("Gemini power hub returned an unparseable firmware version: " + version_reply,
                                      AlpacaError::NotConnected);
            }
            if (firmware < kPdhMinFirmware) {
                // Vendor behaviour: the frame layout below is only known for
                // 3.0.8+, so refuse rather than parse garbage.
                throw AlpacaException("Gemini power hub firmware " + format_pdh_firmware(firmware) +
                                          " is older than the minimum " + format_pdh_firmware(kPdhMinFirmware) +
                                          "; upgrade with the vendor's FirmwareUpgradeTool",
                                      AlpacaError::NotConnected);
            }

            // First status frame: the request is fulfilled by any >G frame,
            // streamed or in reply, and lands in the cache via the reader.
            const std::string status_reply = request(">G#", 'G', kRequestTimeoutMs);
            if (!parse_pdh_status_frame(status_reply).has_value()) {
                throw AlpacaException("Gemini power hub returned an unparseable status frame: " + status_reply,
                                      AlpacaError::NotConnected);
            }

            // The reader records a hangup under io_mutex_ and stops, so this
            // check and the store are one step against it: either it saw the
            // connect still running (the connect fails here, nothing latched)
            // or it sees connected_ and takes the loss path. The firmware goes
            // in first, so a loss right after the store clears it.
            std::lock_guard<std::mutex> lock(io_mutex_);
            throw_if_lost_during_connect();
            {
                std::lock_guard<std::mutex> state_lock(state_mutex_);
                firmware_ = format_pdh_firmware(firmware);
            }
            connected_ = true;
        } catch (...) {
            teardown_locked_free();
            throw;
        }
        ALPACA_LOG_INFO("Gemini", "Power & Data Hubs Advanced 3 connected on " + config_.serial_port + " (firmware " +
                                      format_pdh_firmware(firmware) + ")");
        return firmware;
    }

    void disconnect() {
        run_wrapper_hook(&GeminiPdhWrapperHooks::on_disconnect);
        std::lock_guard<std::mutex> transition(transition_mutex_);
        teardown_locked_free();
    }

    /// Forget the cached firmware now, ahead of disconnect(). The driver
    /// calls this before it stores connected_ = false (issue #387): the
    /// teardown clears the cache only after joining the reader, which can
    /// sit in a 500 ms read, and the driver's firmware getter relies on the
    /// cache being empty whenever the driver reports disconnected
    /// (driver-lifecycle.instructions.md) rather than consulting connected_.
    void clear_firmware() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        firmware_.clear();
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(io_mutex_);
        return connected_;
    }

    bool link_alive() const noexcept { return !link_lost_.load(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    PdhState get_state() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return state_;
    }

    bool is_unlisted_model() const { return unlisted_model_.load(); }

    std::optional<std::string> get_firmware() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (firmware_.empty()) {
            return std::nullopt;
        }
        return firmware_;
    }

    // The loss reason first (kept until the next connect or disconnect,
    // decision 0009 rule 5), else the latched fault.
    std::optional<std::string> link_fault() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!lost_reason_.empty()) {
            return lost_reason_;
        }
        if (!health_.faulted()) {
            return std::nullopt;
        }
        return health_.fault();
    }

    void set_output(int channel, bool on) {
        if (channel < kPdhOutputChannelMin || channel > kPdhOutputChannelMax) {
            throw AlpacaException("Output channel must be within [1, 11], got " + std::to_string(channel),
                                  AlpacaError::InvalidValue);
        }
        send_command((on ? ">O" : ">C") + std::to_string(channel) + "#");
    }

    void set_dew_manual_pwm(int channel, int percent) {
        validate_dew_channel(channel);
        if (percent < 0 || percent > kPdhDewPwmMax) {
            throw AlpacaException("Dew heater PWM must be within [0, 100], got " + std::to_string(percent),
                                  AlpacaError::InvalidValue);
        }
        send_command((channel == kPdhDewChannelFirst ? ">X" : ">Y") + std::to_string(percent) + "#");
    }

    void set_dew_enabled(int channel, bool on) {
        validate_dew_channel(channel);
        // >Z10#/>Z11# (DEW6), >Z20#/>Z21# (DEW7)
        send_command(">Z" + std::to_string(channel - 5) + (on ? "1" : "0") + "#");
    }

    void set_dew_mode(int channel, PdhDewMode mode) {
        validate_dew_channel(channel);
        // >M10#/>M11#/>M12# (DEW6), >M20#/>M21#/>M22# (DEW7)
        send_command(">M" + std::to_string(channel - 5) + std::to_string(static_cast<int>(mode)) + "#");
    }

    void request_status() { send_command(">G#"); }

private:
    static void validate_dew_channel(int channel) {
        if (channel < kPdhDewChannelFirst || channel > kPdhDewChannelLast) {
            throw AlpacaException("Dew heater channel must be 6 or 7, got " + std::to_string(channel),
                                  AlpacaError::InvalidValue);
        }
    }

    // Public set path: requires a completed connect().
    void send_command(const std::string& cmd) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (!connected_) {
            throw AlpacaException("Gemini power hub not connected", AlpacaError::NotConnected);
        }
        write_locked(cmd);
    }

    // Caller holds io_mutex_. A write the link judges lost (a hung-up tty, or
    // EBADF on its fd: util::SerialLink, #2262) is a lost link (decision 0009
    // point 2a): NotConnected, and once connected the loss is latched. Any
    // other failure stays a DriverException.
    void write_locked(const std::string& cmd) {
        if (!link_.is_open()) {
            throw AlpacaException("Gemini power hub serial port is not open", AlpacaError::NotConnected);
        }
        ALPACA_LOG_TRACE("Gemini", "Power hub command: " + cmd);
        if (!write_line(link_, cmd)) {
            const int err = errno;
            if (link_.lost()) {
                note_hangup_locked(err);
                throw AlpacaException(lost_text(err), AlpacaError::NotConnected);
            }
            throw AlpacaException("Serial write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
    }

    static std::string lost_text(int err) { return util::serial_link_lost_text(err); }

    // Caller holds io_mutex_. Once connected, latch the loss; during the
    // connect, record the errno for throw_if_lost_during_connect() and wake a
    // request waiting on a reply that cannot come. Never closes the port: the
    // reader is the one thread that reads the fd, so it closes it (at once
    // when it saw the hangup itself, else on its next pass) or the connect's
    // teardown does.
    void note_hangup_locked(int err) {
        if (connected_) {
            latch_loss_locked(lost_text(err));
            return;
        }
        connect_hangup_errno_.store(err);
        std::lock_guard<std::mutex> pl(pending_mutex_);
        pending_cv_.notify_all();
    }

    // Caller holds io_mutex_ and connected_ is true. Decision 0009 rule 3 in
    // one critical section under state_mutex_: the cached status and the
    // firmware go first (the driver's firmware getter relies on an empty
    // cache whenever Connected reads false), then the lock-free latch. The
    // reason stays for link_fault() until the next connect or disconnect.
    void latch_loss_locked(const std::string& reason) {
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = PdhState{};
            firmware_.clear();
            lost_reason_ = reason;
            link_lost_.store(true);
        }
        // Decision 0009 rule 3: stamped once, on the task clock, by the call that latched the loss.
        link_lost_at_.note(clock_.now());
        connected_ = false;
        ALPACA_LOG_ERROR("Gemini", "Power hub link lost on " + config_.serial_port + ": " + reason +
                                       " (port released; Connect again once the hub is back)");
    }

    // Caller holds io_mutex_; only the reader calls it. Releases the port
    // (and its registry claim) and ends the reader loop. The reader never
    // joins itself: the next connect() or disconnect() joins it.
    void release_lost_link_locked() {
        link_.close();
        reader_running_.store(false);
    }

    // A hangup the reader or a write saw while the connect was running: the
    // connect fails with NotConnected and keeps no reason (decision 0009).
    void throw_if_lost_during_connect() const {
        if (const int err = connect_hangup_errno_.load(); err != 0) {
            ALPACA_LOG_WARN("Gemini", "Power hub " + lost_text(err) + " during connect");
            throw AlpacaException("Gemini power hub link lost during connect", AlpacaError::NotConnected);
        }
    }

    // Send a query and wait for the reply whose command letter matches.
    // Serialized so only one request is ever pending; works before connect()
    // completes (handshake) because it gates on the open fd, not connected_.
    std::string request(const std::string& cmd, char letter, int timeout_ms) {
        std::lock_guard<std::mutex> rq(request_mutex_);
        {
            std::lock_guard<std::mutex> pl(pending_mutex_);
            pending_letter_ = letter;
            pending_reply_.reset();
            pending_active_ = true;
        }
        try {
            std::lock_guard<std::mutex> lock(io_mutex_);
            write_locked(cmd);
        } catch (...) {
            std::lock_guard<std::mutex> pl(pending_mutex_);
            pending_active_ = false;
            throw;
        }
        std::unique_lock<std::mutex> pl(pending_mutex_);
        const bool got = pending_cv_.wait_for(pl, std::chrono::milliseconds(timeout_ms), [&] {
            return pending_reply_.has_value() || connect_hangup_errno_.load() != 0;
        });
        pending_active_ = false;
        std::optional<std::string> reply = std::move(pending_reply_);
        pending_reply_.reset();
        pl.unlock();
        if (!reply.has_value()) {
            throw_if_lost_during_connect();
        }
        if (!got || !reply.has_value()) {
            throw AlpacaException("Timeout waiting for the reply to " + cmd, AlpacaError::DriverException);
        }
        return *reply;
    }

    // Route one received frame: status frames to the cache, everything else to
    // the pending request if its letter matches.
    void dispatch_frame(const std::string& frame) {
        if (frame.size() < 2 || frame[0] != '*') {
            ALPACA_LOG_TRACE("Gemini", "Power hub: ignoring malformed frame '" + frame + "'");
            return;
        }
        if (frame[1] == 'G') {
            auto state = parse_pdh_status_frame(frame);
            if (state.has_value()) {
                bool restored = false;
                {
                    std::lock_guard<std::mutex> state_lock(state_mutex_);
                    if (link_lost_.load()) {
                        return;  // a write saw the port gone: the cleared cache stays cleared
                    }
                    state_ = *state;
                    last_frame_ = std::chrono::steady_clock::now();
                    restored = health_.on_reply();
                }
                if (restored) {
                    ALPACA_LOG_INFO("Gemini", "Power hub: serial link restored, status frames are flowing again");
                }
            } else {
                ALPACA_LOG_DEBUG("Gemini", "Power hub: unparseable status frame '" + frame + "'");
            }
        }
        std::lock_guard<std::mutex> pl(pending_mutex_);
        if (pending_active_ && !pending_reply_.has_value() && frame[1] == pending_letter_) {
            pending_reply_ = frame;
            pending_cv_.notify_all();
        } else if (frame[1] != 'G') {
            // Set commands are fire-and-forget; whatever the firmware acks
            // with is informational only.
            ALPACA_LOG_TRACE("Gemini", "Power hub: unsolicited reply '" + frame + "'");
        }
    }

    // Consume the port: frames are dispatched as they complete, and a fresh
    // >G# is requested whenever the cache goes stale so Switch reads never
    // touch the wire. The reader is also the one thread that ends a lost link
    // (decision 0009): it reads the fd, so it is the one that may close it.
    void reader_loop() {
        std::string carry;
        auto last_poll = std::chrono::steady_clock::now();
        while (reader_running_.load()) {
            int fd;
            {
                std::lock_guard<std::mutex> lock(io_mutex_);
                if (link_lost_.load()) {
                    release_lost_link_locked();  // a command write saw the port gone
                    return;
                }
                // Open: only this thread closes the link mid-session (release_lost_link_locked), and teardown joins
                // this thread before it closes.
                fd = link_.fd();
            }
            run_wrapper_hook(&GeminiPdhWrapperHooks::reader_pass);
            int hangup = 0;
            // link_ itself, not a copy of its fd: the read feeds the link's verdict. Only this thread closes it
            // (release_lost_link_locked), and teardown joins this thread before it closes.
            auto frame = read_frame(link_, kReadWindowMs, carry, &hangup);
            if (frame.has_value()) {
                dispatch_frame(*frame);
            }
            if (hangup != 0) {
                // A pulled cable is a lost link at once (decision 0009 point
                // 2a); during the connect it fails the connect instead.
                std::lock_guard<std::mutex> lock(io_mutex_);
                note_hangup_locked(hangup);
                release_lost_link_locked();
                return;
            }

            const auto now = std::chrono::steady_clock::now();
            bool stale = false;
            {
                std::lock_guard<std::mutex> state_lock(state_mutex_);
                stale = (now - last_frame_) > std::chrono::milliseconds(kStatusPollMs);
            }
            if (stale && (now - last_poll) > std::chrono::milliseconds(kStatusPollMs)) {
                last_poll = now;
                std::optional<std::string> write_error;
                bool polled = false;
                {
                    std::lock_guard<std::mutex> lock(io_mutex_);
                    if (connected_ && link_.is_open()) {
                        polled = true;
                        if (!write_line(link_, ">G#")) {
                            const int err = errno;
                            if (link_.lost()) {
                                note_hangup_locked(err);
                                release_lost_link_locked();
                                return;
                            }
                            write_error = util::errno_string(err);
                        }
                    }
                }
                if (polled && record_poll_outcome(write_error)) {
                    // The link just latched faulted. If another program
                    // retuned the port (the #1202 flat panel scan left it at
                    // 9600 baud), put the hub's settings back so the next
                    // frames parse again. tty_read() does the same on a read
                    // timeout; this covers garbage that arrives without a gap.
                    // The fd stays open: teardown closes it only after joining
                    // this thread.
                    util::restore_serial_line_settings(fd);
                }
            }

            // A fault that has stood for util::kLinkStalenessBound on the task
            // clock is a lost link (decision 0009 point 2b). Checked on every
            // pass; only this thread clears the fault (dispatch_frame), so the
            // check cannot race a frame.
            if (lose_link_if_fault_stale()) {
                return;
            }
        }
    }

    // True when this call ended the link: the latched fault has stood for the
    // staleness bound. The loss reason is the fault text.
    bool lose_link_if_fault_stale() {
        const auto now = clock_.now();
        std::string reason;
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            if (!health_.fault_stale(now)) {
                return false;
            }
            reason = health_.fault();
        }
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (connected_) {
            latch_loss_locked(reason);
        }
        release_lost_link_locked();
        return true;
    }

    // Link health (issue #237): the cache is only as good as the link that
    // fills it. Every >G# poll that goes out while the cache is stale counts
    // as a failure; a status frame clears the count (dispatch_frame). At
    // kLinkFaultPolls the link is latched faulted, stamped on the task clock
    // -- the cache is invalidated and the driver refuses to serve it --
    // until a frame arrives again. Polling continues at the normal cadence so
    // recovery (a hub that answers again within the staleness bound) is
    // noticed without a reconnect; a re-plugged adapter is a hangup, which
    // loses the link instead. Returns true when this poll latched the fault (once per
    // latch, not on every later unanswered poll).
    bool record_poll_outcome(const std::optional<std::string>& write_error) {
        const std::string reason =
            write_error.has_value() ? "status poll write failed: " + *write_error : "no status frame after a >G# poll";
        const auto now = clock_.now();
        std::optional<std::string> latched;
        std::string transient;
        int polls = 0;
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            latched = health_.note_failure(reason, kLinkFaultPolls, now);
            polls = health_.consecutive_failures();
            if (health_.faulted()) {
                state_.valid = false;
            } else if (write_error.has_value() || polls > 1) {
                // First unanswered poll after a frame is normal cadence; a
                // failed write or a second silent poll is worth a warning.
                transient = reason;
            }
        }
        if (latched) {
            ALPACA_LOG_ERROR("Gemini", "Power hub: serial link faulted (" + *latched +
                                           "); cached status is invalid and reads will fail until frames resume");
        } else if (!transient.empty()) {
            ALPACA_LOG_WARN("Gemini", "Power hub: " + transient + " (" + std::to_string(polls) + "/" +
                                          std::to_string(kLinkFaultPolls) + " before the link is faulted)");
        } else if (write_error.has_value()) {
            ALPACA_LOG_DEBUG("Gemini", "Power hub: status poll write failed: " + *write_error);
        }
        return latched.has_value();
    }

    void open_serial_locked() {
        // Claims the port (#1202): a port another connected device holds is
        // refused before it is opened or retuned, the refusal names the
        // holder for the operator, and a concurrent auto-detect probe (ours,
        // or the focuser's/flat panel's) is waited out before the open.
        std::string error;
        auto link = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner,
                                           configure_pdh_line, &error);
        if (!link) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        link_ = std::move(link);
        tcflush(link_.fd(), TCIOFLUSH);
    }

    void close_serial_locked() { link_.close(); }

    // Full teardown; caller holds transition_mutex_. Marks disconnected under
    // io_mutex_ FIRST so no command can write after the join, joins the reader
    // WITHOUT io_mutex_ held (the reader takes it each iteration), then closes.
    void teardown_locked_free() {
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            connected_ = false;
        }
        reader_running_.store(false);
        if (reader_thread_.joinable()) {
            reader_thread_.join();
        }
        {
            std::lock_guard<std::mutex> pl(pending_mutex_);
            pending_active_ = false;
            pending_reply_.reset();
            pending_cv_.notify_all();
        }
        std::lock_guard<std::mutex> lock(io_mutex_);
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            state_ = PdhState{};
            firmware_.clear();
            last_frame_ = {};
            health_.reset();
            lost_reason_.clear();  // decision 0009 rule 5: a Disconnect clears the kept reason
            link_lost_.store(false);
        }
        connect_hangup_errno_.store(0);
        close_serial_locked();
        link_.clear_loss();  // the link's own verdict too (#2262)
    }

    util::TaskClock& clock_;          // the fault stamp only (decision 0005 rule 6)
    std::mutex transition_mutex_;     // serializes connect()/disconnect()
    mutable std::mutex io_mutex_;     // guards link_ + connected_/config_; taken before state_mutex_
    mutable std::mutex state_mutex_;  // guards state_/firmware_/last_frame_/health_/lost_reason_ (leaf)
    PdhConnectionConfig config_;
    bool connected_ = false;  // a completed connect whose link is not lost

    PdhState state_;
    std::string firmware_;  // "3.0.8", from >V#
    std::chrono::steady_clock::time_point last_frame_{};
    util::PolledLinkHealth health_;             // the #237 fault latch, stamped on clock_ (decision 0009)
    // Why the link was lost; kept until the next connect or disconnect. The wrapper publishes its own latch rather
    // than read link_.lost(): Connected must not read false before the cache and firmware are cleared (rule 3, one
    // critical section), and a fault past the staleness bound is a loss with no errno. The errno verdict itself is
    // the link's (util::SerialLink, #2262).
    std::string lost_reason_;
    std::atomic<bool> link_lost_{false};        // lock-free for link_alive(); set under both mutexes
    util::LinkLostStamp link_lost_at_;          // decision 0009 rule 3; consumed by the next connect()
    std::atomic<int> connect_hangup_errno_{0};  // a hangup seen before connected_, set under io_mutex_

    std::mutex request_mutex_;  // one in-flight request at a time
    std::mutex pending_mutex_;  // guards the pending_* fields
    std::condition_variable pending_cv_;
    char pending_letter_ = 0;
    bool pending_active_ = false;
    std::optional<std::string> pending_reply_;

    std::atomic<bool> unlisted_model_{false};
    std::atomic<bool> reader_running_{false};
    std::thread reader_thread_;

    util::SerialLink link_;  // the claimed, open port (#1202); guarded by io_mutex_
};

// --- GeminiPdhProtocolWrapper public interface forwarding ---

GeminiPdhProtocolWrapper::GeminiPdhProtocolWrapper(util::TaskClock& clock) : impl_(std::make_unique<Impl>(clock)) {}

GeminiPdhProtocolWrapper::~GeminiPdhProtocolWrapper() = default;

int GeminiPdhProtocolWrapper::connect(const PdhConnectionConfig& config) { return impl_->connect(config); }

void GeminiPdhProtocolWrapper::disconnect() { impl_->disconnect(); }
void GeminiPdhProtocolWrapper::clear_firmware() { impl_->clear_firmware(); }

bool GeminiPdhProtocolWrapper::is_connected() const { return impl_->is_connected(); }

bool GeminiPdhProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }

std::optional<util::TaskClock::clock::time_point> GeminiPdhProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}

PdhState GeminiPdhProtocolWrapper::get_state() const { return impl_->get_state(); }

std::optional<std::string> GeminiPdhProtocolWrapper::get_firmware() const { return impl_->get_firmware(); }

bool GeminiPdhProtocolWrapper::is_unlisted_model() const { return impl_->is_unlisted_model(); }

std::optional<std::string> GeminiPdhProtocolWrapper::link_fault() const { return impl_->link_fault(); }

void GeminiPdhProtocolWrapper::set_output(int channel, bool on) { impl_->set_output(channel, on); }

void GeminiPdhProtocolWrapper::set_dew_manual_pwm(int channel, int percent) {
    impl_->set_dew_manual_pwm(channel, percent);
}

void GeminiPdhProtocolWrapper::set_dew_enabled(int channel, bool on) { impl_->set_dew_enabled(channel, on); }

void GeminiPdhProtocolWrapper::set_dew_mode(int channel, PdhDewMode mode) { impl_->set_dew_mode(channel, mode); }

void GeminiPdhProtocolWrapper::request_status() { impl_->request_status(); }

const std::vector<std::string>& gemini_pdh_usb_tokens() {
    static const std::vector<std::string> tokens{"1a86", "CH340", "CH341", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::gemini
