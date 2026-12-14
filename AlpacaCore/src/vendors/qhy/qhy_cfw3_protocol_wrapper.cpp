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

// Protocol reference: QHY's published QHYCFW3 serial command table and INDI
// drivers/filter_wheel/qhycfw3.cpp, cross-checked against a 7-slot CFW3
// (firmware 20181114, CP2102 bridge) on 2026-09-15. Summary in
// AlpacaCore/external/QHY/QHYCFW3-USB-protocol.md.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/qhy/qhy_cfw3_protocol_wrapper.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::qhy {

namespace {

constexpr const char* kLogTag = "QHY";
// Operator-facing owner name for the serial-port registry (#1202), shared by
// the probe and the connected link so the auto-detect scan can tell a
// connected (or held) QHYCFW3 from another vendor's device.
constexpr const char* kSerialOwner = "QHY CFW3 filter wheel";
constexpr int kFirmwareReplyLen = 8;  // "yyyymmdd"
// Replies carry no terminator, so a multi-byte reply (VRS) is complete when
// the line goes quiet. At 9600 baud a byte takes ~1 ms; 50 ms of silence is
// a comfortable end-of-reply mark and far below the arrival wait it paces.
constexpr int kReplyIdleMs = 50;
// The goto wait is sliced so the cancel flag is polled while the wheel turns.
constexpr int kMoveSliceMs = 100;
// Held-port reconnect: how long the line must stay quiet before the handshake
// (a late arrival byte is ~1 ms long; this is generous, not a boot wait).
constexpr int kReconnectSettleMs = 300;
constexpr int kMaxSlot = 15;  // 'F'
// Bound on the TX drain after a command (#2038, the Q-Focuser's #2030 shape): a command is a few
// bytes, so a healthy CP2102 bridge drains in a millisecond; a bridge that never empties its queue
// is "not this device" to the probe and a failed exchange naming the replug on the link.
constexpr int kDrainTimeoutMs = 500;

// Edits its own copy in place: a local built and returned here left a closing line that only its exception
// cleanup runs (#2887).
std::string printable(std::string raw) {
    for (char& ch : raw) {
        if (!std::isprint(static_cast<unsigned char>(ch))) ch = '.';
    }
    return raw;
}

// 9600 8N1 raw. HUPCL is left as the port has it: the wheel resets on the
// DTR edge of the OPEN, and clearing HUPCL did not prevent that (see
// connect()). The fd stays non-blocking (SerialLink); reads go through
// util::read_until(SerialLink&, ...) and writes through SerialLink::write_all()
// (util::tty_read() and util::tty_write_all() underneath, so an EAGAIN on an
// idle USB endpoint is waited out instead of failing, the Q-Focuser lesson),
// and the link judges every failure (#2262).
void configure_tty(struct termios& tty) { util::make_raw_8n1(tty, B9600); }

// Read up to `max_len` bytes: wait up to `first_byte_ms` for the first byte,
// then keep collecting until `max_len` is reached or the line has been idle
// for kReplyIdleMs (util::read_until, IdleGap). The read goes through @p link,
// whose verdict judges a failure (util::SerialLink, #2262: a hangup, EOF, or
// EIO/ENXIO/ENODEV/EBADF); link_dead is that verdict, so the caller fails the
// transaction at once instead of re-polling to the deadline.
std::string read_reply(util::SerialLink& link, int first_byte_ms, std::size_t max_len, bool& link_dead) {
    // Bounded by poll() on the non-blocking fd: a retune to VMIN=1 by another
    // program cannot park this read (#1202). A hangup reads as LinkDead, never
    // as a quiet timeout. The reply is raw bytes, so nothing is skipped; the
    // overall deadline is the first-byte window plus one idle window per byte.
    // That cap cannot cut a reply the idle rule would accept: every byte after
    // the first must arrive within kReplyIdleMs of the one before it, so
    // max_len bytes need at most first_byte_ms + (max_len - 1) * kReplyIdleMs,
    // and the closing idle window of the last byte fits in the one spare window.
    link_dead = false;
    // max_len 0 asks for no bytes; read_until would still return one as Overflow.
    if (max_len == 0) return {};
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::IdleGap;
    spec.idle_gap = std::chrono::milliseconds(kReplyIdleMs);
    spec.skip.clear();
    spec.max_len = max_len;
    spec.first_byte_timeout = std::chrono::milliseconds(first_byte_ms);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(first_byte_ms) +
                          static_cast<std::int64_t>(max_len) * std::chrono::milliseconds(kReplyIdleMs);
    util::ReadResult reply = util::read_until(link, spec, deadline);
    link_dead = link.lost();
    return std::move(reply.bytes);
}

// Wait for the boot byte the wheel emits once it has homed after the DTR
// reset that opening the port caused. Returns the position it reported, or
// nullopt when nothing arrived (the port did not reset -- a pty, or a bridge
// that kept DTR steady). Any preceding noise is skipped; the LAST valid slot
// character wins so a repeated byte is harmless.
std::optional<int> wait_for_boot_byte(util::SerialLink& link, int timeout_ms, bool& link_dead) {
    link_dead = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::optional<int> position;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        const std::string chunk = read_reply(link, static_cast<int>(remaining), 8, link_dead);
        if (link_dead) return std::nullopt;
        if (chunk.empty()) break;  // deadline with nothing more
        for (char ch : chunk) {
            if (auto slot = cfw3_parse_slot(ch)) position = slot;
        }
        if (position) return position;
    }
    return position;
}

}  // namespace

std::optional<char> cfw3_slot_to_command(int slot) {
    if (slot < 0 || slot > kMaxSlot) return std::nullopt;
    if (slot < 10) return static_cast<char>('0' + slot);
    return static_cast<char>('A' + (slot - 10));
}

std::optional<int> cfw3_parse_slot(char reply) {
    if (reply >= '0' && reply <= '9') return reply - '0';
    if (reply >= 'A' && reply <= 'F') return 10 + (reply - 'A');
    return std::nullopt;
}

// Probe one port: open, sit out the boot, ask MXP then NOW. VRS is read too
// but optional. Returns true only when both single-character replies parse.
// The probe claim (#1202) is held for exactly the probe: a port a connected
// device holds is refused before it is opened (DEBUG log, "not found").
static bool probe_port(const std::string& port_path, int boot_timeout_ms, Cfw3DeviceInfo& info) {
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_tty, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLogTag, "Not probing " + port_path + " for QHYCFW3: " + error);
        return false;
    }
    const int fd = link.fd();
    tcflush(fd, TCIOFLUSH);
    bool link_dead = false;
    const auto boot = wait_for_boot_byte(link, boot_timeout_ms, link_dead);
    // A link that died in the boot wait (or in any ask) sends nothing more; the probe then fails on the empty replies.
    auto ask = [&](const char* cmd, std::size_t max_len) -> std::string {
        tcflush(fd, TCIFLUSH);
        if (!link.write_all(cmd, std::char_traits<char>::length(cmd))) return {};
        // A bridge that stops taking data never empties the TX queue (#2030 on the Q-Focuser; #2038 here): a
        // bare tcdrain() would park the probe forever with the port held. Not draining is "not this device".
        if (!util::tty_drain_bounded(fd, kDrainTimeoutMs)) return {};
        return read_reply(link, 3000, max_len, link_dead);
    };
    const std::string vrs = link_dead ? std::string() : ask("VRS", kFirmwareReplyLen);
    const std::string mxp = link_dead ? std::string() : ask("MXP", 1);
    const std::string now = link_dead ? std::string() : ask("NOW", 1);
    link.close();
    if (mxp.size() != 1 || now.size() != 1) return false;
    const auto slots = cfw3_parse_slot(mxp[0]);
    const auto pos = cfw3_parse_slot(now[0]);
    if (!slots || !pos) return false;
    info.firmware = vrs.size() == kFirmwareReplyLen ? vrs : std::string();
    info.slot_count = *slots;
    info.position = *pos;  // NOW is the fresher of the two; the boot byte only proves the reset happened
    (void)boot;
    return true;
}

namespace {
// The raw /dev/ttyUSBn fallback has no by-id name to filter on; restrict it
// to the Silicon Labs CP210x class the wheel ships with so the scan never
// DTR-resets an unrelated adapter (a CH340 mount cable, an FTDI focuser).
bool raw_port_looks_like_cfw3_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, cfw3_usb_tokens());
}
}  // namespace

std::vector<Cfw3PortInfo> enumerate_cfw3_ports(int boot_timeout_ms, const catalog::AttachedDeviceRoots& roots) {
    std::vector<Cfw3PortInfo> results;

    std::set<std::string> probed;

    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // held by a connected (or held-open) QHYCFW3: listed, never probed
    };
    std::vector<Candidate> candidates;

    // #1202: a port another vendor's connected device holds is never opened
    // (the probe DTR-resets whatever is behind it). A port another QHYCFW3
    // holds -- connected, or disconnected with its fd held to skip the boot
    // -- is not probed either but keeps its place in the scan order, so the
    // auto-detect index of every other wheel stays stable; a driver that
    // picks it is refused by its link claim, which names the holder.
    auto add_candidate = [&candidates](const std::string& resolved, const std::string& name) {
        switch (util::serial_candidate_use(resolved, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(kLogTag, "Skipping " + resolved + ": held by another connected device");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({resolved, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({resolved, name, false});
                return;
        }
    };

    if (alpacacore::util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(roots.serial_by_id)) {
            const std::string& name = sym.name;
            // udev name seen on hardware:
            // usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
            const bool is_candidate = (name.find("Silicon_Labs") != std::string::npos) ||
                                      (name.find("CP210") != std::string::npos) ||
                                      (name.find("10c4") != std::string::npos);
            if (!is_candidate) continue;

            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(sym.path, canon_ec).string();
            if (canon_ec) continue;
            probed.insert(resolved);
            add_candidate(resolved, name);
        }
    }

    // Raw /dev/ttyUSB* pass, run unconditionally: two CP2102s with the same
    // (absent) serial number collide on their by-id name and only one gets a
    // symlink. Descriptor-filtered and deduped against the by-id pass.
    for (int i = 0; i < 10; ++i) {
        const std::filesystem::path port = roots.dev / ("ttyUSB" + std::to_string(i));
        if (!alpacacore::util::path_exists(port)) continue;
        std::error_code canon_ec;
        std::string resolved = std::filesystem::canonical(port, canon_ec).string();
        if (canon_ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_cfw3_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);
        add_candidate(resolved, "");
    }

    const auto to_probe = static_cast<std::size_t>(
        std::count_if(candidates.begin(), candidates.end(), [](const Candidate& c) { return !c.sibling; }));
    if (to_probe != 0) {
        ALPACA_LOG_WARN(kLogTag, "Probing " + std::to_string(to_probe) +
                                     " CP210x port(s) for a QHYCFW3; opening a port resets the device behind "
                                     "it and a wheel takes ~17 s to home");
    }

    // Probe concurrently so the wall time is one boot, not one per adapter.
    std::vector<Cfw3DeviceInfo> infos(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) continue;
        ALPACA_LOG_INFO(kLogTag, "Probing " + c.path + (c.name.empty() ? "" : " (" + c.name + ")") + " for QHYCFW3...");
        workers.emplace_back([&, i] { found[i] = probe_port(candidates[i].path, boot_timeout_ms, infos[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_DEBUG(kLogTag, "Not probing " + c.path + ": another QHYCFW3 holds it");
            results.push_back({c.path, c.name, Cfw3DeviceInfo{}});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLogTag, "Found QHYCFW3 on " + c.path + " (" + std::to_string(infos[i].slot_count) +
                                     " slots, firmware " + (infos[i].firmware.empty() ? "unknown" : infos[i].firmware) +
                                     ")");
        results.push_back({c.path, c.name, infos[i]});
    }

    return results;
}

class Cfw3ProtocolWrapper::Impl {
public:
    explicit Impl(util::TaskClock& clock) : clock_(clock) {}
    ~Impl() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        close_port_locked();
    }

    Cfw3DeviceInfo connect(const Cfw3ConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (connected_) {
            throw AlpacaException("QHYCFW3 already connected", AlpacaError::InvalidOperation);
        }
        // Opening the port DTR-resets the wheel and costs its ~17 s boot, and
        // ConformU's Platform 7 Connect() abandons the device after 5 s of
        // Connecting. So the fd is HELD across logical disconnects: the first
        // connect of a process pays the boot, every later one on the same
        // port skips straight to the handshake (~10 ms). A different port, a
        // link loss (which released the fd) or a failed handshake (which
        // closes it) reopens and pays the boot again.
        bool held = link_.is_open() && opened_port_config_ == config.serial_port;
        // A held fd whose device node is gone is a dead fd (issue #3481): a wheel pulled, or pulled and replugged,
        // while logically disconnected reopens here rather than fail its handshake on the old fd. A by-id link that
        // udev moved is not a loss (util::SerialLink watches the node the link resolved to at open).
        if (held && (link_.lost() || link_.note_unplugged())) {
            ALPACA_LOG_INFO(kLogTag, "QHYCFW3 device held open on " + config.serial_port +
                                         " since the last session is gone; reopening");
            held = false;
        }
        config_ = config;
        clear_link_loss(false);  // no publish until the handshake ends: a loss in it fails the Connect instead
        if (!held) {
            close_port_locked();
            open_port_locked();
        }

        Cfw3DeviceInfo info;
        in_connect_ = true;
        try {
            if (held) {
                // A reconnect can land while the wheel is still finishing the
                // move the last session cancelled its wait on (PR #536 review).
                // The wheel is silent until it arrives, then emits one byte; a
                // flush alone leaves that byte free to land mid-handshake and
                // be read as the MXP or NOW answer. Drain until the line has
                // been idle for kReconnectSettleMs, so an arrival that is
                // already due is consumed here, and let the slot-count sanity
                // check below catch one that lands later.
                tcflush(serial_fd_, TCIOFLUSH);
                bool link_dead = false;
                const std::string stale = read_reply(link_, kReconnectSettleMs, 64, link_dead);
                if (link_dead) fail_link_locked();
                ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 port " + config_.serial_port +
                                              " held open since the last session; no reset, no boot wait" +
                                              (stale.empty() ? "" : "; drained " + printable(stale)));
            } else {
                bool link_dead = false;
                const auto boot = wait_for_boot_byte(link_, config_.boot_timeout_ms, link_dead);
                if (link_dead) fail_link_locked();
                if (boot) {
                    ALPACA_LOG_INFO(kLogTag,
                                    "QHYCFW3 finished its post-reset homing at slot " + std::to_string(*boot + 1));
                } else {
                    ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 sent no boot byte within " +
                                                  std::to_string(config_.boot_timeout_ms) +
                                                  " ms; assuming the port did not reset it");
                }
            }
            // VRS is optional: firmware before 201409 answers none of the
            // three queries, and a wheel that answers MXP/NOW but not VRS
            // still works. MXP and NOW are required -- without them there is
            // no slot count to validate against and no position to report.
            const std::string vrs = transact_locked("VRS", kFirmwareReplyLen, config_.reply_timeout_ms);
            if (vrs.size() == kFirmwareReplyLen) {
                info.firmware = vrs;
            } else if (!vrs.empty()) {
                ALPACA_LOG_WARN(kLogTag, "QHYCFW3 VRS reply has an unexpected shape: " + printable(vrs));
            }
            const std::string mxp = transact_locked("MXP", 1, config_.reply_timeout_ms);
            const std::string now = transact_locked("NOW", 1, config_.reply_timeout_ms);
            const auto slots = mxp.size() == 1 ? cfw3_parse_slot(mxp[0]) : std::nullopt;
            const auto pos = now.size() == 1 ? cfw3_parse_slot(now[0]) : std::nullopt;
            if (!slots || !pos) {
                throw AlpacaException(
                    "No QHYCFW3 answered on " + config_.serial_port +
                        ": check that the wheel's mode switch is in USB mode (red LED flash at power-on) and "
                        "that the port is the wheel's CP2102 bridge",
                    AlpacaError::NotConnected);
            }
            // The current slot must exist on the wheel. A count below the
            // position is what an arrival byte read as the MXP answer looks
            // like (a 7-slot wheel answering '2'); refuse rather than run with
            // a wheel that rejects most of its slots. The fd is released by the
            // catch below, so the next connect re-opens and re-homes.
            if (*slots <= 0 || *pos >= *slots) {
                throw AlpacaException("QHYCFW3 handshake is out of step (slot count " + std::to_string(*slots) +
                                          ", position " + std::to_string(*pos + 1) +
                                          "); the wheel may still have been moving. Try again in a few seconds",
                                      AlpacaError::DriverException);
            }
            info.slot_count = *slots;
            info.position = *pos;
        } catch (...) {
            in_connect_ = false;
            close_port_locked();
            clear_link_loss(false);  // a failed connect keeps no reason (the loss during it was not latched)
            throw;
        }
        in_connect_ = false;
        // A loss seen inside the handshake failed it above; a connect that got here starts with a clear verdict, and
        // a getter's latch that landed during the handshake is dropped with it (issue #3481). Only now may a getter
        // publish a loss.
        clear_link_loss(true);
        connected_ = true;
        ALPACA_LOG_INFO(kLogTag, "QHYCFW3 connected on " + config_.serial_port + " (" +
                                     std::to_string(info.slot_count) + " slots, firmware " +
                                     (info.firmware.empty() ? "unknown" : info.firmware) + ", at slot " +
                                     std::to_string(info.position + 1) + ")");
        return info;
    }

    // Logical only: the fd stays open so the next connect() does not reset
    // the wheel (see connect()). The port is released by the destructor, a
    // link loss, a failed handshake, or a connect() on a different port.
    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = false;
        clear_link_loss(false);
        if (serial_fd_ >= 0) {
            ALPACA_LOG_INFO(kLogTag, "QHYCFW3 disconnected; " + config_.serial_port +
                                         " stays open (and reserved) so the next connect skips the wheel's "
                                         "~17 s reset. Remove the device to release the port");
        }
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    // The wrapper's own latch. The wheel has no poll, so a pull with no move under way fails nothing; the node
    // check finds it here, so Connected reads false at once (issue #3481, decision 0009 point 2a). Never waits on
    // the I/O lock; the caller must not hold it (try_lock on a mutex the thread owns is undefined).
    bool link_alive() noexcept {
        const std::uint64_t session = session_.load();  // before the node check: see publish_link_loss()
        if (link_.note_unplugged()) {
            lose_unplugged_link(session);
        } else if (link_lost_.load() || link_.lost()) {
            // link_.lost() alone: a latch whose publish was refused for a session that ended meanwhile. The next
            // getter that finds the I/O lock free publishes it for the session under way, if any, and releases.
            release_lost_port();
        }
        return !link_lost_.load();
    }

    // Own leaf mutex: never the I/O mutex_, which a move holds for seconds (decision 0016).
    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return link_fault_;
    }
    std::optional<std::chrono::steady_clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

    int get_position() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const std::string now = transact_locked("NOW", 1, config_.reply_timeout_ms);
        const auto pos = now.size() == 1 ? cfw3_parse_slot(now[0]) : std::nullopt;
        if (!pos) {
            throw AlpacaException(
                "QHYCFW3 did not answer NOW" + (now.empty() ? std::string() : " (" + printable(now) + ")"),
                AlpacaError::DriverException);
        }
        return *pos;
    }

    int goto_slot(int slot, const std::atomic<bool>& cancel) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        const auto cmd = cfw3_slot_to_command(slot);
        if (!cmd) {
            throw AlpacaException("Filter position out of range for the QHYCFW3 protocol (max 16 slots)",
                                  AlpacaError::InvalidValue);
        }
        if (serial_fd_ < 0) fail_link_locked();
        tcflush(serial_fd_, TCIFLUSH);
        write_locked(&*cmd, 1);
        // The reply is the arrival report; the wheel is silent while turning.
        // Slice the wait so a disconnect can cancel it -- the wheel finishes
        // the move on its own, and the next connect's NOW reports where it is.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.move_timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (cancel.load()) {
                throw AlpacaException("QHYCFW3 move wait cancelled", AlpacaError::InvalidOperation);
            }
            bool link_dead = false;
            const std::string reply = read_reply(link_, kMoveSliceMs, 1, link_dead);
            if (link_dead) fail_link_locked();
            if (reply.empty()) continue;
            const auto arrived = cfw3_parse_slot(reply[0]);
            if (!arrived) {
                ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 ignoring non-slot byte during move: " + printable(reply));
                continue;
            }
            if (*arrived != slot) {
                // A slot byte that is not ours is a late arrival from a move a
                // previous session cancelled its wait on (PR #536 review): the
                // wheel only ever reports the slot it was sent to, so keep
                // waiting for that one rather than publishing a stale slot as
                // this goto's result.
                ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 ignoring arrival byte for slot " + std::to_string(*arrived + 1) +
                                              " while waiting for slot " + std::to_string(slot + 1));
                continue;
            }
            return *arrived;
        }
        throw AlpacaException("QHYCFW3 did not report arrival at slot " + std::to_string(slot + 1) + " within " +
                                  std::to_string(config_.move_timeout_ms) + " ms",
                              AlpacaError::DriverException);
    }

private:
    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("QHYCFW3 not connected", AlpacaError::NotConnected);
        }
    }

    // Claim, open, lock and configure the port (#1202). A port another
    // connected device holds is refused before it is opened, and the reason
    // (naming the holder) is the connect refusal the client sees. The link,
    // and with it the registry claim and TIOCEXCL, is held across logical
    // disconnects exactly as the fd is (see connect()).
    void open_port_locked() {
        std::string error;
        link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner, configure_tty,
                                       &error);
        if (!link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        serial_fd_ = link_.fd();
        opened_port_config_ = config_.serial_port;
        tcflush(serial_fd_, TCIOFLUSH);
    }

    // Release the port for real: the alias and the held-port record first,
    // then the link (TIOCNXCL, close, registry claim).
    void close_port_locked() {
        serial_fd_ = -1;
        opened_port_config_.clear();
        link_.close();
    }

    // The port is gone (unplug / re-enumeration): release the fd so a
    // replugged wheel can come back under the same name, latch link_lost_
    // for the driver's Connected getter, and fail with NotConnected. During
    // connect() nothing is latched; connect() closes the port itself.
    [[noreturn]] void fail_link_locked() {
        if (!in_connect_) {
            if (publish_link_loss("QHYCFW3 link lost on " + config_.serial_port, session_.load())) {
                ALPACA_LOG_ERROR(kLogTag, "QHYCFW3 link lost on " + config_.serial_port + " (port released)");
            } else {
                // The Connected getter already published this loss (a removed node while this exchange held the
                // port, issue #3481): keep its text, stamp and log, and only release the port.
                ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 port " + config_.serial_port + " released after the link loss");
            }
            connected_ = false;
            close_port_locked();
        }
        throw AlpacaException("QHYCFW3 link lost on " + config_.serial_port, AlpacaError::NotConnected);
    }

    // Publish a loss once: the text, the stamp and then the latch, under fault_mutex_ so a getter that reads the
    // latch finds both and clear_link_loss() never lands between them. False, publishing nothing, when a loss is
    // already published (the getter and an exchange both found it: one ERROR line, issue #3481), when a Connect or
    // Disconnect has run since @p session was read, or when no connected session is live (a Disconnect, or a Connect
    // still in its handshake): a getter that latched while a Disconnect held the I/O lock must not leave a fault text
    // after it (decision 0009 rule 5).
    bool publish_link_loss(std::string fault, std::uint64_t session) {
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (link_lost_.load() || !session_live_ || session_.load() != session) return false;
        link_fault_ = std::move(fault);
        link_lost_at_.note(now);
        link_lost_.store(true);
        return true;
    }

    // note_unplugged() latched the loss from a getter: publish and log it once, and release the port now unless an
    // exchange holds the I/O lock. That exchange releases it if it meets the dead fd, and release_lost_port() does
    // otherwise (decision 0009 rule 3); a Connect reopens a held port whose node is gone. Never waits on the I/O lock.
    void lose_unplugged_link(std::uint64_t session) noexcept {
        try {
            std::string reason = link_.fault();
            if (reason.empty()) reason = util::serial_link_unplugged_text();  // a Disconnect cleared it meanwhile
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock.owns_lock()) {
                if (publish_link_loss(reason, session)) {
                    ALPACA_LOG_ERROR(
                        kLogTag, "QHYCFW3 link lost: " + reason + " (port released when the exchange under way ends)");
                }
                return;
            }
            // Re-check under the lock: a Connect or Disconnect since the latch owns the verdict now, and a wheel
            // logically disconnected is not a lost link (its held port is reopened by the next Connect).
            if (!connected_ || !link_.lost()) return;
            if (publish_link_loss(reason, session_.load())) {
                ALPACA_LOG_ERROR(kLogTag,
                                 "QHYCFW3 link lost on " + config_.serial_port + ": " + reason + " (port released)");
            }
            connected_ = false;
            close_port_locked();
        } catch (...) {  // NOLINT(bugprone-empty-catch): the loss is already latched
            // The link's own verdict is latched; a failed stamp or log must not escape a noexcept getter.
        }
    }

    // A loss published while an exchange held the port (above): the exchange that meets the dead fd releases it, and
    // so does the next getter that finds the I/O lock free, so an exchange that ended without touching the fd (a move
    // that arrived, a cancelled wait) leaves no port held (issue #3481). connected_ is false once anything released it.
    // A link latch with no published loss (a getter's publish refused, or erased, by a session change while the latch
    // was in flight) is published here, once, for the session under way; connected_ under mutex_ means it is live.
    void release_lost_port() noexcept {
        try {
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock.owns_lock() || !connected_ || !(link_lost_.load() || link_.lost())) return;
            std::string reason = link_.fault();
            if (reason.empty()) reason = util::serial_link_unplugged_text();
            if (!link_lost_.load() && publish_link_loss(reason, session_.load())) {
                ALPACA_LOG_ERROR(kLogTag,
                                 "QHYCFW3 link lost on " + config_.serial_port + ": " + reason + " (port released)");
            } else {
                ALPACA_LOG_DEBUG(kLogTag, "QHYCFW3 port " + config_.serial_port + " released after the link loss");
            }
            connected_ = false;
            close_port_locked();
        } catch (...) {  // NOLINT(bugprone-empty-catch): the next free getter releases it
        }
    }

    // A write the link judges lost (a hung-up tty, or EBADF on its fd: util::SerialLink, #2262) is a lost link;
    // any other failure stays a DriverException.
    void write_locked(const char* data, std::size_t len) {
        if (!link_.write_all(data, len)) {
            const int err = errno;
            if (link_.lost()) fail_link_locked();
            throw AlpacaException("QHYCFW3 write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
        // Bounded (#2038, the Q-Focuser's #2030 shape): the kernel queued the command and nothing clocked it out.
        // The node is still there, so it is not a lost link; the exchange fails and names the replug.
        if (!util::tty_drain_bounded(serial_fd_, kDrainTimeoutMs)) {
            throw AlpacaException("QHYCFW3 on " + config_.serial_port +
                                      " is not taking data (USB endpoint stalled); unplug and replug it",
                                  AlpacaError::DriverException);
        }
    }

    // Send a query and read its reply (up to `max_len` bytes, ending on line
    // idle). Empty when the wheel stayed silent for `timeout_ms`.
    std::string transact_locked(const char* cmd, std::size_t max_len, int timeout_ms) {
        if (serial_fd_ < 0) fail_link_locked();
        ALPACA_LOG_TRACE(kLogTag, std::string("QHYCFW3 command: ") + cmd);
        tcflush(serial_fd_, TCIFLUSH);
        write_locked(cmd, std::char_traits<char>::length(cmd));
        bool link_dead = false;
        const std::string reply = read_reply(link_, timeout_ms, max_len, link_dead);
        if (link_dead) fail_link_locked();
        ALPACA_LOG_TRACE(kLogTag, "QHYCFW3 reply: " + printable(reply));
        return reply;
    }

    // A new Connect or a Disconnect ends the outage: drop the reason, the stamp (no #521 consumer yet) and the
    // link's own verdict (decision 0009 rule 5; the link is held across a logical disconnect). Called under mutex_;
    // the new session refuses a getter's publish that read the old one, and @p live (true only once a Connect's
    // handshake has passed) refuses any publish until then (publish_link_loss(), issue #3481). The link's verdict is
    // cleared under the same lock as the session bump, so a getter's latch lands wholly before it (cleared) or after
    // it (published for the new session, or by release_lost_port() when that publish is refused).
    void clear_link_loss(bool live) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        link_.clear_loss();
        session_.fetch_add(1);
        session_live_ = live;
        link_lost_.store(false);
        link_fault_.clear();
        link_lost_at_.consume();
    }

    mutable std::mutex mutex_;
    // The wrapper publishes its own latch and text rather than read link_.lost() and link_.fault(): the client sees
    // the vendor text ("QHYCFW3 link lost on <port>") and a LinkLostStamp stamped before the latch, a closed port
    // (serial_fd_ < 0) is a loss with no errno, and a loss inside connect() is not latched. The errno verdict itself
    // is the link's (util::SerialLink, #2262); this wrapper keeps no errno list. A removed node found by the
    // Connected getter publishes the link's text, serial_link_unplugged_text() (issue #3481).
    // Guards link_fault_ and session_live_; only the link's own leaf fault mutex is taken under it (clear_link_loss()).
    mutable std::mutex fault_mutex_;
    std::string link_fault_;
    util::TaskClock& clock_;
    util::LinkLostStamp link_lost_at_;
    Cfw3ConnectionConfig config_;
    bool connected_ = false;
    std::atomic<bool> link_lost_{false};
    // Bumped by clear_link_loss() under fault_mutex_ (each Connect and Disconnect); see publish_link_loss().
    std::atomic<std::uint64_t> session_{0};
    bool session_live_ = false;       // guarded by fault_mutex_: a Connect's handshake passed and no Disconnect since
    bool in_connect_ = false;         // guarded by mutex_
    util::SerialLink link_;           // held across logical disconnects (see connect())
    int serial_fd_ = -1;              // link_.fd() while the link is open, else -1
    std::string opened_port_config_;  // config path the held link was opened from
};

Cfw3ProtocolWrapper::Cfw3ProtocolWrapper(util::TaskClock& clock) : impl_(std::make_unique<Impl>(clock)) {}
Cfw3ProtocolWrapper::~Cfw3ProtocolWrapper() = default;

Cfw3DeviceInfo Cfw3ProtocolWrapper::connect(const Cfw3ConnectionConfig& config) { return impl_->connect(config); }
void Cfw3ProtocolWrapper::disconnect() { impl_->disconnect(); }
bool Cfw3ProtocolWrapper::is_connected() const { return impl_->is_connected(); }
bool Cfw3ProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }
std::string Cfw3ProtocolWrapper::link_fault() const { return impl_->link_fault(); }
std::optional<std::chrono::steady_clock::time_point> Cfw3ProtocolWrapper::consume_link_lost_at() {
    return impl_->consume_link_lost_at();
}
int Cfw3ProtocolWrapper::get_position() { return impl_->get_position(); }
int Cfw3ProtocolWrapper::goto_slot(int slot, const std::atomic<bool>& cancel) { return impl_->goto_slot(slot, cancel); }

const std::vector<std::string>& cfw3_usb_tokens() {
    static const std::vector<std::string> tokens{"10c4", "Silicon Labs", "CP210"};
    return tokens;
}

}  // namespace alpacacore::vendor::qhy
