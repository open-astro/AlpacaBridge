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
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <termios.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

#include "wandererastro_serial_scan.h"
#include "wandererastro_stream_session.h"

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

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close (CH340
// adapters pulse the MCU reset line via DTR on open; keeping DTR high across
// close avoids a reset on reopen).
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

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
    // (the caller decides what to do with the update). `moves_sent` counts the move commands written so far.
    bool feed(char ch, FilterWheelStatus& status, std::uint64_t moves_sent = 0) {
        if (token_.empty()) {
            token_moves_ = moves_sent;
        }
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

    // `moves_sent` at the first byte of the frame being parsed.
    std::uint64_t frame_moves() const { return frame_moves_; }

private:
    bool handle_token(const std::string& token, FilterWheelStatus& status) {
        if (token_is_model(token)) {
            pending_ = FilterWheelStatus{};
            pending_.model = token;
            frame_moves_ = token_moves_;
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
                // Fields past the position follow a published one: a model token resets the index with pending_,
                // and an implausible or malformed position stops the count, so pending_ is valid here.
                case 3:
                    pending_.letters = token;
                    status = merge_optional_fields(pending_, status);
                    return true;
                case 12:
                    pending_.device_id = std::stoi(token);
                    status = merge_optional_fields(pending_, status);
                    return true;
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
    static FilterWheelStatus merge_optional_fields(FilterWheelStatus merged, const FilterWheelStatus& prev) {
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
    std::uint64_t token_moves_ = 0;
    std::uint64_t frame_moves_ = 0;
};

// Open a candidate port and listen passively for up to ~3s for the streamed
// status frame. Returns true if the port identifies a Wanderer filter wheel.
// No bytes are written during the probe.
bool probe_port(const std::string& port_path, FilterWheelPortInfo& info) {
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
    std::chrono::steady_clock::time_point read_at{};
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
    // Checked per token: read_until() only times out on a quiet line (see the Box probe).
    while (!found && std::chrono::steady_clock::now() < deadline) {
        const util::ReadResult token = util::read_until(fd, spec, deadline);
        for (const char ch : token.bytes) {
            if (parser.feed(ch, status) && status.valid) {
                found = true;
                read_at = std::chrono::steady_clock::now();
                break;
            }
        }
        if (token.outcome == util::ReadOutcome::LinkDead ||
            (token.outcome == util::ReadOutcome::Timeout && token.err != 0)) {
            // Persistent read error (device unplugged mid-probe): back off
            // explicitly so the loop does not spin until the deadline.
            if (std::chrono::steady_clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        // A quiet line: read_until() reports Timeout (no error) only once the deadline has passed, so the loop
        // condition ends the probe: not this device.
    }

    // Put back the HUPCL-clear settings if anything changed them, so DTR stays
    // asserted across the close below.
    probe.restore_line_settings();
    probe.close();

    if (found) {
        info.port_path = port_path;
        info.model = status.model;
        info.firmware_version = status.firmware_version;
        info.scan_frame = status;
        info.scan_frame_at = read_at;
        return true;
    }
    return false;
}

// The raw /dev/ttyUSBn fallback below has no by-id symlink name to filter
// on, so without this check it would open EVERY serial device on the box --
// unrelated FTDI dongles, GPS receivers, or a mount controller sharing the
// ttyUSB namespace -- not just CH340/CH341-class filter wheel hardware.
// Filters the raw fallback exactly as narrowly as the by-id loop below.
bool raw_port_looks_like_filterwheel_candidate(const std::string& port_path,
                                               const std::filesystem::path& tty_class_dir) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class_dir);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, wanderer_filterwheel_usb_tokens());
}

catalog::AttachedDeviceRoots& scan_roots() {
    static catalog::AttachedDeviceRoots roots;
    return roots;
}

}  // namespace

void set_wanderer_filterwheel_scan_roots_for_testing(catalog::AttachedDeviceRoots roots) {
    scan_roots() = std::move(roots);
}

std::vector<FilterWheelPortInfo> enumerate_wanderer_filterwheel_ports(std::size_t max_results) {
    const catalog::AttachedDeviceRoots& roots = scan_roots();
    std::vector<FilterWheelPortInfo> results;

    // Resolved (canonical) paths already probed via by-id, so the raw-node
    // pass below never re-opens a port the by-id pass already tried.
    std::set<std::string> probed;

    const std::filesystem::path& serial_by_id = roots.serial_by_id;
    if (alpacacore::util::path_exists(serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(serial_by_id)) {
            if (results.size() >= max_results) break;  // the requested match is listed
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
    for (int i = 0; i < 10 && results.size() < max_results; ++i) {
        std::string port = (roots.dev / ("ttyUSB" + std::to_string(i))).string();
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code ec;
        std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_filterwheel_candidate(resolved, roots.tty_class)) continue;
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

    return results;
}

class WandererFilterWheelProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : session_(clock, device()) {}

    std::string connect(const FilterWheelConnectionConfig& config) {
        // Ready on the first published slot that carries a firmware date: a frame reading firmware 0 is not yet the
        // wheel's identity, and a later frame may still carry the date.
        bool seen = false;  // a frame was read on this port: a silent port with no dated frame is "no status"
        int firmware = 0;
        std::string model;
        // A fresh frame from the auto-detect scan of this port is checked the same way before any read; an undated
        // scan frame does not count as a frame seen on this port, so a silent port after it is still "no status".
        bool seeded = false;
        pending_moves_ = moves_sent_.load();  // no move is in flight here, so the scan's frame counts
        auto seed = detail::scan_seed(config.scan_frame, config.scan_frame_at, pending_);
        if (seed) {
            seed = [scan = std::move(seed), &seeded] { return seeded = scan(); };
        }
        const auto result = session_.handshake(
            config.serial_port, config.serial_timeout_s * 1000, token_parser(),
            [&] {
                if (!std::exchange(seeded, false) || status_.firmware_version > 0) {
                    seen = true;  // a dated scan frame is the wheel's identity: too-old firmware is reported as such
                }
                firmware = status_.firmware_version;
                model = status_.model;
                return firmware > 0;
            },
            seed);
        if (result == detail::StreamSession::Handshake::Ready && firmware >= kFilterWheelMinFirmware) {
            session_.publish();
            ALPACA_LOG_INFO("WandererAstro",
                            "Connected to " + model + " filter wheel (firmware " + std::to_string(firmware) + ")");
            return model;
        }
        if (result == detail::StreamSession::Handshake::Ready) {
            session_.disconnect();  // the frame it read is dropped with the session
        }
        if (result == detail::StreamSession::Handshake::HungUp || !seen) {
            throw AlpacaException("No Wanderer filter wheel status detected on " + config.serial_port,
                                  AlpacaError::NotConnected);
        }
        throw AlpacaException("Wanderer filter wheel firmware " + std::to_string(firmware) + " is too old (minimum " +
                                  std::to_string(kFilterWheelMinFirmware) +
                                  "); update it with the vendor's WandererEmpire application",
                              AlpacaError::NotConnected);
    }

    void disconnect() { session_.disconnect(); }

    bool link_alive() const { return session_.link_alive(); }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return session_.consume_link_lost_at(); }

    std::optional<std::string> link_fault() const { return session_.link_fault(); }

    bool is_connected() const { return session_.is_connected(); }

    FilterWheelStatus get_status() const {
        const auto lock = session_.lock_state();
        return status_;
    }

    std::optional<std::string> get_firmware_date() const {
        const auto lock = session_.lock_state();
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
            const auto lock = session_.lock_state();
            silent_move_slot_ = slot;
        }
        try {
            session_.send(std::to_string(2000 + slot));
        } catch (...) {
            const auto lock = session_.lock_state();
            silent_move_slot_ = 0;  // nothing went on the wire, so no silent move
            throw;
        }
        // Counted after the write, so a frame is taken as newer than the command only when it is.
        const auto lock = session_.lock_state();
        moves_sent_.fetch_add(1);
        status_.since_move = false;
    }

    void end_pending_move() {
        const auto lock = session_.lock_state();
        silent_move_slot_ = 0;
    }

    void calibrate() { session_.send("1500002"); }

    void set_byte_hook(std::function<void(char)> hook) { session_.set_byte_hook(std::move(hook)); }

private:
    detail::StreamDevice device() {
        return {
            .name = "Wanderer filter wheel",
            .log_name = "Filter wheel",
            .unit = "wheel",
            .fault_note = "",
            .serial_owner = kSerialOwner,
            // Commands are '\r'-terminated (unlike the WandererCover's '\n'),
            // matching the vendor's INDI reference byte-for-byte.
            .terminator = '\r',
            .land = [this] { return land(); },
            .clear =
                [this] {
                    status_ = FilterWheelStatus{};
                    firmware_date_.clear();
                    silent_move_slot_ = 0;
                },
            .invalidate = [this] { status_.valid = false; },
            // Issue #237: kFilterWheelLinkSilenceMs without a frame, or kFilterWheelMoveSilenceMs while a commanded
            // move has not yet reported its slot (the wheel is silent for the whole move).
            .silence_limit =
                [this] {
                    return std::chrono::milliseconds(silent_move_slot_ != 0 ? kFilterWheelMoveSilenceMs
                                                                            : kFilterWheelLinkSilenceMs);
                },
        };
    }

    // The connection's token parser. Runs on the reading thread (the handshake's, then the reader's) with no lock
    // held; each published field waits in pending_ for land(). The parser merges into the last status it published,
    // so a position update mid-frame keeps the letters and device ID.
    std::function<bool(char)> token_parser() {
        return [this, parser = TokenStreamParser{}, published = FilterWheelStatus{}](char ch) mutable {
            if (!parser.feed(ch, published, moves_sent_.load())) {
                return false;
            }
            pending_ = published;
            pending_moves_ = parser.frame_moves();
            return true;
        };
    }

    // Under the session's state lock.
    bool land() {
        status_ = pending_;
        status_.since_move = pending_moves_ == moves_sent_.load();
        if (silent_move_slot_ != 0 && status_.since_move && pending_.valid && pending_.position == silent_move_slot_) {
            silent_move_slot_ = 0;  // arrived: idle silence is a dead link again
        }
        // Cache the firmware date once (YYYYMMDD int -> YYYY-MM-DD).
        if (firmware_date_.empty() && pending_.valid && pending_.firmware_version > 0) {
            const int fw = pending_.firmware_version;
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
        return true;
    }

    FilterWheelStatus pending_;  // the token parser's last published field; the reading thread only
    // moves_sent_ when the frame of pending_ began; the reading thread only.
    std::uint64_t pending_moves_ = 0;
    std::atomic<std::uint64_t> moves_sent_{0};  // move commands written; changed under the session's state lock
    FilterWheelStatus status_;                  // guarded by the session's state lock
    // Wire slot (1-8) of the commanded move that has not reported arrival, or 0.
    // Selects the longer silence limit; guarded by the session's state lock.
    int silent_move_slot_ = 0;
    // Firmware date (YYYY-MM-DD), captured once from the first valid frame and
    // cleared on disconnect; guarded by the session's state lock alongside status_.
    std::string firmware_date_;
    detail::StreamSession session_;  // last: its destructor joins the reader before the cache dies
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

std::optional<util::TaskClock::clock::time_point> WandererFilterWheelProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}

std::optional<std::string> WandererFilterWheelProtocolWrapper::get_firmware_date() const {
    return impl_->get_firmware_date();
}

void WandererFilterWheelProtocolWrapper::select_filter(int slot) { impl_->select_filter(slot); }

void WandererFilterWheelProtocolWrapper::end_pending_move() const { impl_->end_pending_move(); }

void WandererFilterWheelProtocolWrapper::calibrate() { impl_->calibrate(); }

void WandererFilterWheelProtocolWrapper::set_byte_hook_for_testing(std::function<void(char)> hook) {
    impl_->set_byte_hook(std::move(hook));
}

const std::vector<std::string>& wanderer_filterwheel_usb_tokens() {
    static const std::vector<std::string> tokens{"1a86", "CH340", "CH341", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::wandererastro
