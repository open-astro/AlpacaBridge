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
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>

#include "wandererastro_serial_scan.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <alpacacore/util/serial_link.h>
#include <errno.h>
#include <termios.h>
#endif

namespace alpacacore::vendor::wandererastro {

namespace {

// Both wheel models stream a token beginning with this prefix (WSFW508 for the
// SFW50/SFW50S, WSFW368 for the SFW36S).
constexpr char kFilterWheelModelPrefix[] = "WSFW";

// The wheel streams its status frame about every 1.5 s while idle; this much
// silence means the link is dead, not slow (issue #237).
constexpr int kFilterWheelLinkSilenceMs = 10000;
// The wheel sends nothing at all while it moves: from the move command until it
// arrives (SFW36S, firmware 20260124, strace of the reader, 2026-12-05). The
// connect's home command does not move the wheel by itself; the first move after
// it homes first, so it is the longest: up to 19.1 s on the rig, against 6.6 s
// for the slowest later move. While a commanded move has not reported its slot,
// the silence limit is this one, so a normal move never reads as a dead link
// (#2145).
constexpr int kFilterWheelMoveSilenceMs = 30000;
constexpr int MAX_TOKEN_LEN = 64;

// The registry owner name for this wrapper's probe AND connected link
// (issue #1202), see enumerate_wanderer_filterwheel_ports().
constexpr const char* kSerialOwner = "Wanderer filter wheel";

// Each read waits at most this long, so the reader loop and probe poll their
// stop flags at the cadence the old VTIME=5 window gave them. The fd is
// non-blocking (SerialLink), so a retune to VMIN=1/VTIME=0 by another program
// cannot park a read and hang Disconnect (#1202).
constexpr int kReadWindowMs = 500;

#ifndef _WIN32
// The errnos a tty returns once its device is gone (decision 0009 point 2(a)).
// EBADF is not one: the wrapper only meets it on an fd it closed itself.
bool is_hangup_errno(int err) { return err == EIO || err == ENXIO || err == ENODEV; }

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close (CH340
// adapters pulse the MCU reset line via DTR on open; keeping DTR high across
// close avoids a reset on reopen).
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}
#endif

bool token_is_model(const std::string& token) { return token.rfind(kFilterWheelModelPrefix, 0) == 0; }

// Incremental 'A'-delimited token-stream parser, anchored on the model token.
//
// The wheel's status frame is
//   <model>A<firmware>A<position>A<letters>A<8 per-filter fields>A<deviceID>A
// but line terminators may be omitted entirely while the wheel is moving, so a
// line-based reader (like the WandererCover's) can stall mid-move. Instead the
// stream is split on 'A' (filter letters are restricted to B-Z by the vendor
// precisely so 'A' stays unambiguous as the delimiter); CR/LF also end a token
// and empty tokens are skipped. Every model token restarts the field counter,
// so the parser resynchronises on each frame regardless of where it joined the
// stream.
class TokenStreamParser {
public:
    // Feed one character. Returns true when a field was committed into `status`
    // (the caller decides what to do with the update).
    bool feed(char ch, FilterWheelStatus& status) {
        if (ch == 'A' || ch == '\r' || ch == '\n') {
            if (token_.empty()) {
                return false;
            }
            std::string token;
            token.swap(token_);
            return handle_token(token, status);
        }
        if (token_.size() < MAX_TOKEN_LEN) {
            token_ += ch;
        } else {
            token_.clear();  // runaway garbage — drop and resync on the next model token
            field_index_ = -1;
        }
        return false;
    }

private:
    bool handle_token(const std::string& token, FilterWheelStatus& status) {
        if (token_is_model(token)) {
            pending_ = FilterWheelStatus{};
            pending_.model = token;
            field_index_ = 0;
            return false;
        }
        if (field_index_ < 0) {
            return false;  // not synced to a frame yet
        }
        ++field_index_;
        try {
            switch (field_index_) {
                case 1:
                    pending_.firmware_version = std::stoi(token);
                    return false;
                case 2: {
                    const int position = std::stoi(token);
                    if (position < 1 || position > kFilterWheelSlotCount) {
                        field_index_ = -1;  // implausible — resync on the next model token
                        return false;
                    }
                    pending_.position = position;
                    pending_.valid = true;
                    // Model + firmware + position are enough to publish; the
                    // remaining fields refine the same frame below.
                    status = merge_optional_fields(pending_, status);
                    return true;
                }
                case 3:
                    if (pending_.valid) {
                        pending_.letters = token;
                        status = merge_optional_fields(pending_, status);
                        return true;
                    }
                    return false;
                case 12:
                    if (pending_.valid) {
                        pending_.device_id = std::stoi(token);
                        status = merge_optional_fields(pending_, status);
                        return true;
                    }
                    return false;
                default:
                    return false;  // per-filter fields (4-11) are not exposed
            }
        } catch (const std::exception&) {
            field_index_ = -1;  // malformed numeric field — resync on the next model token
            return false;
        }
    }

    // Carry best-effort fields (letters, device ID) forward from the previous
    // published status when this frame hasn't reached them yet, so a position
    // update mid-frame doesn't blank them.
    static FilterWheelStatus merge_optional_fields(const FilterWheelStatus& fresh, const FilterWheelStatus& prev) {
        FilterWheelStatus merged = fresh;
        if (merged.letters.empty()) {
            merged.letters = prev.letters;
        }
        if (merged.device_id == 0) {
            merged.device_id = prev.device_id;
        }
        return merged;
    }

    std::string token_;
    FilterWheelStatus pending_;
    int field_index_ = -1;  // -1 = waiting for a model token
};

// Open a candidate port and listen passively for up to ~3s for the streamed
// status frame. Returns true if the port identifies a Wanderer filter wheel.
// No bytes are written during the probe.
bool probe_port(const std::string& port_path, FilterWheelPortInfo& info) {
#ifndef _WIN32
    // The probe claim is held for exactly this function: a driver that claimed
    // the port first refuses the probe before it opens anything, so the probe
    // never steals bytes from a connected device's stream.
    std::string error;
    util::SerialLink probe =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_line, &error);
    if (!probe) {
        ALPACA_LOG_DEBUG("WandererAstro", "Filter wheel probe skipped " + port_path + ": " + error);
        return false;
    }
    const int fd = probe.fd();
    tcflush(fd, TCIOFLUSH);

    TokenStreamParser parser;
    FilterWheelStatus status;
    bool found = false;
    // One read_until per token (A, CR or LF ends it); the parser sees every
    // byte, so its delimiter and runaway-token rules stay its own. A token of
    // MAX_TOKEN_LEN + 1 bytes without a delimiter is Overflow, and feeding it
    // makes the parser drop it as before.
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "A\r\n";
    spec.skip.clear();
    spec.max_len = MAX_TOKEN_LEN + 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
    for (; !found;) {
        const util::ReadResult token = util::read_until(fd, spec, deadline);
        for (const char ch : token.bytes) {
            if (parser.feed(ch, status) && status.valid) {
                found = true;
                break;
            }
        }
        if (token.outcome == util::ReadOutcome::LinkDead ||
            (token.outcome == util::ReadOutcome::Timeout && token.err != 0)) {
            // Persistent read error (device unplugged mid-probe): back off
            // explicitly so the loop does not spin until the deadline.
            if (std::chrono::steady_clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        } else if (token.outcome == util::ReadOutcome::Timeout) {
            break;  // silent until the deadline: not this device
        }
    }

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (found) {
        info.port_path = port_path;
        info.model = status.model;
        info.firmware_version = status.firmware_version;
        return true;
    }
#else
    (void)port_path;
    (void)info;
#endif
    return false;
}

#ifndef _WIN32
// The raw /dev/ttyUSBn fallback below has no by-id symlink name to filter
// on, so without this check it would open EVERY serial device on the box --
// unrelated FTDI dongles, GPS receivers, or a mount controller sharing the
// ttyUSB namespace -- not just CH340/CH341-class filter wheel hardware.
// Filters the raw fallback exactly as narrowly as the by-id loop below.
bool raw_port_looks_like_filterwheel_candidate(const std::string& port_path) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, {"1a86", "CH340", "CH341", "USB_Serial"});
}
#endif  // _WIN32

}  // namespace

std::vector<FilterWheelPortInfo> enumerate_wanderer_filterwheel_ports() {
    std::vector<FilterWheelPortInfo> results;

#ifndef _WIN32
    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path serial_by_id("/dev/serial/by-id");
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            const std::string& name = sym.name;

            // Wanderer boards use a CH340/CH341 USB-serial adapter (vendor 1a86).
            bool is_candidate = (name.find("USB_Serial") != std::string::npos) ||
                                (name.find("CH340") != std::string::npos) ||
                                (name.find("CH341") != std::string::npos) || (name.find("1a86") != std::string::npos);
            if (!is_candidate) continue;

            // Use the error_code overload: a device unplugged between the directory
            // scan and here leaves a dangling symlink, and the throwing canonical()
            // would abort the whole enumeration. Skip the stale entry.
            std::error_code ec;
            std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec) continue;
            probed.insert(resolved);

            if (!detail::admit_serial_candidate(resolved, name, kSerialOwner, results)) continue;
            std::string probe_msg = "Probing ";
            probe_msg.append(resolved).append(" (").append(name).append(") for filter wheel...");
            ALPACA_LOG_INFO("WandererAstro", probe_msg);

            FilterWheelPortInfo info;
            if (probe_port(resolved, info)) {
                info.device_id = name;
                ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                     std::to_string(info.firmware_version) + ")");
                results.push_back(info);
            }
        }
    }

    // Always also probe raw /dev/ttyUSB* nodes directly, not only when
    // /dev/serial/by-id is absent. Generic CH340/CH341 adapters (used by
    // this filter wheel, and commonly also by other devices on the same box)
    // report identical descriptor strings with no per-device serial number,
    // so when two such adapters are plugged in at once, udev's by-id naming
    // collides and only ONE of them gets a symlink -- the other is silently
    // absent from by-id even though the directory itself exists, so the loop
    // above never sees it. Deduplicated by resolved canonical path so a port
    // already tried via by-id isn't opened (and reset) a second time.
    for (int i = 0; i < 10; ++i) {
        std::string port = "/dev/ttyUSB" + std::to_string(i);
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_filterwheel_candidate(resolved)) continue;
        probed.insert(resolved);

        if (!detail::admit_serial_candidate(resolved, std::string(), kSerialOwner, results)) continue;
        ALPACA_LOG_INFO("WandererAstro", "Probing " + resolved + " for filter wheel...");
        FilterWheelPortInfo info;
        if (probe_port(resolved, info)) {
            ALPACA_LOG_INFO("WandererAstro", "Found " + info.model + " on " + resolved + " (firmware " +
                                                 std::to_string(info.firmware_version) + ")");
            results.push_back(info);
        }
    }
#endif

    return results;
}

class WandererFilterWheelProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : clock_(clock) {}

    ~Impl() { disconnect(); }

    std::string connect(const FilterWheelConnectionConfig& config) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Precondition: connect() requires a disconnected wrapper. While a
            // session is live the reader thread is joinable; re-spawning it
            // would overwrite a joinable std::thread and call std::terminate().
            // Every connect() failure path joins the reader before returning,
            // so connected_ == false guarantees no live thread.
            if (connected_) {
                throw AlpacaException("Wanderer filter wheel already connected; call disconnect() first",
                                      AlpacaError::InvalidOperation);
            }
            config_ = config;
            connect_hangup_ = false;
            open_serial();
        }

        // Start the background reader that keeps the latest streamed status.
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            link_.reset(clock_.now());
            silent_move_slot_ = 0;
            loss_reason_.clear();
        }
        link_lost_.store(false);
        running_.store(true);
        reader_thread_ = std::thread([this] { reader_loop(); });

        // Wait for the first valid frame that identifies a Wanderer wheel. A
        // hangup the reader meets first ends the wait at once and keeps no
        // loss reason: a session that never started is not lost (decision
        // 0009, issue #1988 rule 4).
        auto start = std::chrono::steady_clock::now();
        const int timeout_ms = config.serial_timeout_s * 1000;
        FilterWheelStatus s;
        while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() <
               timeout_ms) {
            s = get_status();
            if (s.valid || hung_up()) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        if (!s.valid || hung_up()) {
            teardown_after_failed_connect();
            throw AlpacaException("No Wanderer filter wheel status detected on " + config.serial_port,
                                  AlpacaError::NotConnected);
        }
        if (s.firmware_version < kFilterWheelMinFirmware) {
            teardown_after_failed_connect();
            throw AlpacaException("Wanderer filter wheel firmware " + std::to_string(s.firmware_version) +
                                      " is too old (minimum " + std::to_string(kFilterWheelMinFirmware) +
                                      "); update it with the vendor's WandererEmpire application",
                                  AlpacaError::NotConnected);
        }

        bool hangup_before_publish = false;
        {
            // Under mutex_, which the reader's loss path also takes: either the
            // reader sees connected_ and loses the link, or this sees its
            // hangup and fails the connect.
            std::lock_guard<std::mutex> lock(mutex_);
            hangup_before_publish = connect_hangup_;
            if (!hangup_before_publish) {
                connected_ = true;
            }
        }
        if (hangup_before_publish) {
            teardown_after_failed_connect();
            throw AlpacaException("No Wanderer filter wheel status detected on " + config.serial_port,
                                  AlpacaError::NotConnected);
        }
        ALPACA_LOG_INFO("WandererAstro", "Connected to " + s.model + " filter wheel (firmware " +
                                             std::to_string(s.firmware_version) + ")");
        return s.model;
    }

    void disconnect() {
        stop_reader();  // no concurrent writer of status_ after this returns
        // Invalidate the cached status BEFORE clearing connected_, so there is
        // no window where connected_ is already false but get_status() still
        // returns a stale valid=true frame.
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            status_ = FilterWheelStatus{};
            firmware_date_.clear();
            link_.reset(clock_.now());
            silent_move_slot_ = 0;
            loss_reason_.clear();  // decision 0009 point 5: a Disconnect clears the loss reason
        }
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        close_serial();  // a no-op after a lost link: the reader released the port
        link_lost_.store(false);
    }

    bool link_alive() const { return !link_lost_.load(); }

    std::optional<std::string> link_fault() const {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!loss_reason_.empty()) {
            return loss_reason_;
        }
        if (!link_.faulted()) {
            return std::nullopt;
        }
        return link_.fault();
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    FilterWheelStatus get_status() const {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return status_;
    }

    std::optional<std::string> get_firmware_date() const {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (firmware_date_.empty()) {
            return std::nullopt;
        }
        return firmware_date_;
    }

    void select_filter(int slot) {
        // Wrapper-level precondition; the driver validates the (0-based) Alpaca
        // position range before translating to this 1-based slot.
        if (slot < 1 || slot > kFilterWheelSlotCount) {
            throw AlpacaException("Filter slot " + std::to_string(slot) + " out of range [1, " +
                                      std::to_string(kFilterWheelSlotCount) + "]",
                                  AlpacaError::InvalidValue);
        }
        // Set before the write: the wheel goes silent as soon as it takes the
        // command, so the longer limit must already apply then.
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            silent_move_slot_ = slot;
        }
        try {
            send_command(std::to_string(2000 + slot));
        } catch (...) {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            silent_move_slot_ = 0;  // nothing went on the wire, so no silent move
            throw;
        }
    }

    void calibrate() { send_command("1500002"); }

private:
    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("Wanderer filter wheel not connected", AlpacaError::NotConnected);
        }
        if (link_lost_.load()) {
            throw AlpacaException("Wanderer filter wheel link lost; Connect again once the wheel is back",
                                  AlpacaError::NotConnected);
        }
    }

    bool hung_up() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connect_hangup_;
    }

#ifndef _WIN32
    // Decision 0009 point 3 (issue #1988): the port is gone. Caller holds
    // mutex_ and connected_ is true. The cached status and firmware date are
    // cleared before link_lost_ is stored, both under status_mutex_, where the
    // reader re-checks link_lost_ before it stores a frame, so a frame that
    // races the loss never refills the cache. The reader stops and releases
    // the port on its way out (it is the only thread reading the fd, so a
    // writer never closes it underneath a read).
    void lose_link_locked(const std::string& reason) {
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            status_ = FilterWheelStatus{};
            firmware_date_.clear();
            loss_reason_ = reason;
            link_lost_.store(true);
        }
        running_.store(false);
        ALPACA_LOG_ERROR("WandererAstro", "Wanderer filter wheel link lost on " + config_.serial_port + ": " + reason +
                                              " (port released)");
    }

    // The reader met a hangup or a fault that stood past the staleness bound.
    // Before connect() has published the session nothing latches: connect()
    // sees connect_hangup_ and fails with NotConnected (rule 4). That covers a
    // staleness loss too, which can only come first when serial_timeout_s is
    // over the 40 s a fault needs to go stale; the Connect then fails and
    // keeps no reason, like a hangup. A loss a command write already latched
    // is kept as it is: one reason, one log line.
    void end_link_from_reader(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!connected_) {
            connect_hangup_ = true;
            return;
        }
        if (link_lost_.load()) {
            return;
        }
        lose_link_locked(reason);
    }
#endif

    void send_command(const std::string& code) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        // Commands are '\r'-terminated (unlike the WandererCover's '\n'),
        // matching the vendor's INDI reference byte-for-byte.
        const std::string payload = code + "\r";
        ALPACA_LOG_TRACE("WandererAstro", "FilterWheel command: " + code);
#ifdef _WIN32
        std::size_t total = 0;
        while (total < payload.size()) {
            DWORD written = 0;
            // Guard written == 0: a WriteFile that returns TRUE with 0 bytes
            // would otherwise spin this loop forever while holding mutex_.
            if (!WriteFile(serial_handle_, payload.data() + total, static_cast<DWORD>(payload.size() - total), &written,
                           nullptr) ||
                written == 0) {
                throw AlpacaException("Serial write failed", AlpacaError::DriverException);
            }
            total += written;
        }
#else
        if (!util::tty_write_all(serial_link_.fd(), payload)) {
            const int err = errno;
            if (is_hangup_errno(err)) {
                const std::string reason = "Serial link lost (errno " + std::to_string(err) + ")";
                lose_link_locked(reason);
                throw AlpacaException("Wanderer filter wheel " + reason, AlpacaError::NotConnected);
            }
            throw AlpacaException("Serial write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
#endif
    }

    void reader_loop() {
        TokenStreamParser parser;
        while (running_.load()) {
            char ch = 0;
            bool got = false;
#ifdef _WIN32
            HANDLE handle;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                handle = serial_handle_;
            }
            if (handle == INVALID_HANDLE_VALUE) break;
            DWORD bytes_read = 0;
            if (ReadFile(handle, &ch, 1, &bytes_read, nullptr)) {
                if (bytes_read == 1) {
                    got = true;
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            const int fd = -1;
#else
            int fd;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                fd = serial_link_.fd();
            }
            if (fd < 0) break;
            // Bounded by poll(), not VTIME: the loop re-checks running_ every
            // read window even if another program retuned the port to a
            // blocking VMIN=1/VTIME=0 (#1202).
            ssize_t r = util::tty_read(fd, &ch, 1, kReadWindowMs);
            if (r == 1) {
                got = true;
            } else if (r < 0) {
                const int err = errno;
                if (is_hangup_errno(err)) {
                    // The device is gone (decision 0009 point 2(a)): a lost
                    // link at once, not a silence to wait out.
                    end_link_from_reader("Serial link lost (errno " + std::to_string(err) + ")");
                    break;
                }
                // Another persistent read error: the read window bounds the
                // no-data path but not errors, so back off to avoid a CPU spin
                // until stop_reader() runs.
                {
                    std::lock_guard<std::mutex> lock(status_mutex_);
                    link_.note_read_error(err);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
#endif
            if (check_link_silence(fd)) {
                break;  // the fault stood past the staleness bound: the link is lost
            }
            if (!got) {
                continue;  // read-window timeout — loop and re-check running_
            }
            FilterWheelStatus updated;
            {
                std::lock_guard<std::mutex> lock(status_mutex_);
                if (link_lost_.load()) {
                    continue;  // a write met the loss: the cache stays cleared
                }
                updated = status_;
                if (!parser.feed(ch, updated)) {
                    continue;
                }
                status_ = updated;
                if (silent_move_slot_ != 0 && updated.valid && updated.position == silent_move_slot_) {
                    silent_move_slot_ = 0;  // arrived: idle silence is a dead link again
                }
                if (link_.on_frame(clock_.now())) {
                    ALPACA_LOG_INFO("WandererAstro",
                                    "Filter wheel: serial link restored, status frames are flowing again");
                }
                // Cache the firmware date once (YYYYMMDD int -> YYYY-MM-DD).
                if (firmware_date_.empty() && updated.valid && updated.firmware_version > 0) {
                    const int fw = updated.firmware_version;
                    const int year = fw / 10000;
                    const int month = (fw / 100) % 100;
                    const int day = fw % 100;
                    char buf[16];
                    if (month >= 1 && month <= 12 && day >= 1 && day <= 31) {
                        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d", year, month, day);
                    } else {
                        // Not a plausible YYYYMMDD — surface the raw integer
                        // rather than an invalid date.
                        std::snprintf(buf, sizeof(buf), "%d", fw);
                    }
                    firmware_date_ = buf;
                }
            }
        }
#ifndef _WIN32
        if (link_lost_.load()) {
            // Release the port of a lost link here, on the one thread that
            // reads its fd (decision 0009 point 3). The next connect() or
            // disconnect() joins this thread.
            std::lock_guard<std::mutex> lock(mutex_);
            close_serial();
        }
#endif
    }

    // Issue #237: latch a link fault after kFilterWheelLinkSilenceMs without
    // a frame, or kFilterWheelMoveSilenceMs while a commanded move has not yet
    // reported its slot (the wheel is silent for the whole move). The cache is
    // invalidated (valid=false) and the driver refuses Position reads and
    // moves until the next frame clears the latch. On the latching pass only,
    // put back the line settings if another program retuned the port (#1202):
    // a stream arriving at the wrong baud never times out a read, so
    // tty_read()'s own restore would never run. A fault that has stood for
    // util::kLinkStalenessBound is a lost link (decision 0009 point 2(b),
    // issue #1988): returns true, and the reader stops. One clock read per
    // pass serves both checks.
    bool check_link_silence(int fd) {
        std::optional<std::string> latched;
        std::optional<std::string> stale;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            const int limit_ms = silent_move_slot_ != 0 ? kFilterWheelMoveSilenceMs : kFilterWheelLinkSilenceMs;
            const auto now = clock_.now();
            latched = link_.check_silence(now, std::chrono::milliseconds(limit_ms));
            if (latched.has_value()) {
                status_.valid = false;
            }
            if (link_.fault_stale(now)) {
                stale = link_.fault();
            }
        }
        if (latched.has_value()) {
            ALPACA_LOG_ERROR("WandererAstro", "Filter wheel: serial link faulted (" + *latched +
                                                  "); cached status is invalid until frames resume");
#ifndef _WIN32
            util::restore_serial_line_settings(fd);
#else
            (void)fd;
#endif
        }
#ifndef _WIN32
        if (stale.has_value()) {
            end_link_from_reader(*stale);
            return true;
        }
#endif
        return false;
    }

    void stop_reader() {
        running_.store(false);
        if (reader_thread_.joinable()) {
            reader_thread_.join();
        }
    }

    // Common teardown for connect() failure paths: join the reader, drop any
    // cached status (a firmware-rejected connect has already received a valid
    // frame), then close the port under the lock. Leaves the wrapper fully
    // reset and reusable for a retry, matching the disconnect() contract that
    // get_status() is invalid whenever the wrapper is disconnected.
    void teardown_after_failed_connect() {
        stop_reader();
        {
            std::lock_guard<std::mutex> status_lock(status_mutex_);
            status_ = FilterWheelStatus{};
            firmware_date_.clear();
        }
        std::lock_guard<std::mutex> lock(mutex_);
        close_serial();
    }

    void open_serial() {
#ifdef _WIN32
        std::string port_name = "\\\\.\\" + config_.serial_port;
        serial_handle_ =
            CreateFileA(port_name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (serial_handle_ == INVALID_HANDLE_VALUE) {
            throw AlpacaException("Failed to open serial port: " + config_.serial_port, AlpacaError::NotConnected);
        }
        DCB dcb = {};
        dcb.DCBlength = sizeof(dcb);
        if (!GetCommState(serial_handle_, &dcb)) {
            CloseHandle(serial_handle_);
            serial_handle_ = INVALID_HANDLE_VALUE;
            throw AlpacaException("Failed to get serial port state", AlpacaError::DriverException);
        }
        dcb.BaudRate = static_cast<DWORD>(config_.baud_rate);
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        if (!SetCommState(serial_handle_, &dcb)) {
            CloseHandle(serial_handle_);
            serial_handle_ = INVALID_HANDLE_VALUE;
            throw AlpacaException("Failed to configure serial port", AlpacaError::DriverException);
        }
        COMMTIMEOUTS timeouts = {};
        timeouts.ReadIntervalTimeout = 50;
        timeouts.ReadTotalTimeoutConstant = 500;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        SetCommTimeouts(serial_handle_, &timeouts);
        PurgeComm(serial_handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
#else
        // SerialLink claims the port before it opens it (a port another
        // connected device holds is refused untouched, a scan's probe is waited
        // for) and holds it exclusively until close_serial() (#1202).
        std::string error;
        serial_link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner,
                                              configure_line, &error);
        if (!serial_link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        tcflush(serial_link_.fd(), TCIOFLUSH);
#endif
    }

    void close_serial() {
#ifdef _WIN32
        if (serial_handle_ != INVALID_HANDLE_VALUE) {
            CloseHandle(serial_handle_);
            serial_handle_ = INVALID_HANDLE_VALUE;
        }
#else
        serial_link_.close();  // releases the port's claim with the fd
#endif
    }

    mutable std::mutex mutex_;         // guards serial handle + connected_/config_
    mutable std::mutex status_mutex_;  // guards the latest status frame
    FilterWheelConnectionConfig config_;
    bool connected_ = false;

    std::atomic<bool> running_{false};
    std::thread reader_thread_;
    FilterWheelStatus status_;
    util::StreamLinkHealth link_;  // issue #237; guarded by status_mutex_
    util::TaskClock& clock_;       // link_ timing only (issue #730); outlives the wrapper
    // Wire slot (1-8) of the commanded move that has not reported arrival, or 0.
    // Selects the longer silence limit; guarded by status_mutex_.
    int silent_move_slot_ = 0;
    // Firmware date (YYYY-MM-DD), captured once from the first valid frame and
    // cleared on disconnect; guarded by status_mutex_ alongside status_.
    std::string firmware_date_;
    // Decision 0009 (issue #1988): the loss reason for link_fault(), guarded by
    // status_mutex_; link_lost_ is the lock-free latch link_alive() reads. Both
    // are cleared by the next connect() or disconnect().
    std::string loss_reason_;
    std::atomic<bool> link_lost_{false};
    bool connect_hangup_ = false;  // the reader hung up before connect() published the session; guarded by mutex_

#ifdef _WIN32
    HANDLE serial_handle_ = INVALID_HANDLE_VALUE;
#else
    util::SerialLink serial_link_;  // the claimed, exclusively held port; guarded by mutex_
#endif
};

// --- WandererFilterWheelProtocolWrapper public interface forwarding ---

WandererFilterWheelProtocolWrapper::WandererFilterWheelProtocolWrapper(util::TaskClock& clock)
    : impl_(std::make_unique<Impl>(clock)) {}

WandererFilterWheelProtocolWrapper::~WandererFilterWheelProtocolWrapper() = default;

std::string WandererFilterWheelProtocolWrapper::connect(const FilterWheelConnectionConfig& config) {
    return impl_->connect(config);
}

void WandererFilterWheelProtocolWrapper::disconnect() { impl_->disconnect(); }

bool WandererFilterWheelProtocolWrapper::is_connected() const { return impl_->is_connected(); }

FilterWheelStatus WandererFilterWheelProtocolWrapper::get_status() const { return impl_->get_status(); }

std::optional<std::string> WandererFilterWheelProtocolWrapper::link_fault() const { return impl_->link_fault(); }

bool WandererFilterWheelProtocolWrapper::link_alive() const { return impl_->link_alive(); }

std::optional<std::string> WandererFilterWheelProtocolWrapper::get_firmware_date() const {
    return impl_->get_firmware_date();
}

void WandererFilterWheelProtocolWrapper::select_filter(int slot) { impl_->select_filter(slot); }

void WandererFilterWheelProtocolWrapper::calibrate() { impl_->calibrate(); }

}  // namespace alpacacore::vendor::wandererastro
