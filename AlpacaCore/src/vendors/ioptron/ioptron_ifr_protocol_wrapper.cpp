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
#include <alpacacore/vendor/ioptron/ioptron_ifr_protocol_wrapper.h>
#include <errno.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::ioptron {

namespace {

constexpr int kMaxResponseLen = 32;
constexpr int kHandshakeRetries = 3;
constexpr int kHandshakeReadTimeoutMs = 2000;
// Status replies take 5-20 ms on the rig (:RI# is the slow one); a dead unit costs a getter this long.
constexpr int kReplyTimeoutMs = 1500;
// The one-byte ack of :RM came ~60 ms after the command on the rig, later than a 50 ms window: left unread it
// prefixes the next status reply ("1+023217...") and breaks the fixed-width parse, as on the iEAF.
constexpr int kAckTimeoutMs = 1000;
// 0.01 arcsec per unit: the :RI# position and offset fields and the :RM/:RY argument.
constexpr double kRotatorUnitsPerDegree = 360000.0;
constexpr long kRotatorUnitsPerTurn = 360L * 360000L;

// One owner name for the probe and the link (decision 0017 rule 4). The focuser and the rotator are one kind of
// device to the registry: the second driver's scan counts the first one's port as its sibling's.
constexpr const char* kSerialOwner = "iOptron iFR";

void configure_ifr_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }

// A fixed-width decimal field with an optional leading sign, every other character a digit. The firmware pads
// with zeros after the sign ("+0500000..."); a short reply or a stray byte fails the parse instead of shifting
// the fields after it.
std::optional<long> fixed_field(std::string_view text, std::size_t pos, std::size_t len) {
    if (pos + len > text.size() || len == 0) return std::nullopt;
    std::string_view f = text.substr(pos, len);
    bool negative = false;
    if (f.front() == '+' || f.front() == '-') {
        negative = f.front() == '-';
        f.remove_prefix(1);
    }
    if (f.empty()) return std::nullopt;
    long value = 0;
    for (const char c : f) {
        if (c < '0' || c > '9') return std::nullopt;
        value = value * 10 + (c - '0');
    }
    return negative ? -value : value;
}

std::string strip_hash(std::string reply) {
    if (!reply.empty() && reply.back() == '#') reply.pop_back();
    return reply;
}

bool parse_device_info(const std::string& resp, IfrDeviceInfo& out) {
    // "%6d%2d%4d": position field, model code, build. The position field reads 000000 on the iFR whatever the
    // focuser position is, so only the model and build are kept.
    const std::string r = strip_hash(resp);
    if (r.size() != 12) return false;
    const auto model = fixed_field(r, 6, 2);
    const auto build = fixed_field(r, 8, 4);
    if (!model || !build || !fixed_field(r, 0, 6)) return false;
    out.model = static_cast<std::int32_t>(*model);
    out.build = static_cast<std::int32_t>(*build);
    return true;
}

double rotator_degrees(long units) { return static_cast<double>(units) / kRotatorUnitsPerDegree; }

long rotator_units(double degrees) {
    long units = std::lround(degrees * kRotatorUnitsPerDegree);
    if (units < 0) units = 0;
    if (units >= kRotatorUnitsPerTurn) units = kRotatorUnitsPerTurn - 1;
    return units;
}

}  // namespace

IfrModel ifr_model_for(std::string_view model) {
    // Travel from the iFR product page (25 mm, 25 mm, 26 mm) at the 0.4 um step the page gives. The 3" was
    // measured on the rig: 62,822 steps between its limit stops, so 62,500 is reachable at both ends.
    if (model == "ifr2") return {20, "iFR 2\"", 62500};
    if (model == "ifr4") return {40, "iFR 4\"", 65000};
    return {30, "iFR 3\"", 62500};
}

bool is_ifr_model(std::int32_t model) {
    // INDI iafscaa.cpp: 02 iEAF, 03 iAFS, 04 iAFS without CAA, 05 iAFS + CAA. The iFR 3" answers 05 (rig,
    // 2026-11-03). Model 4 has no rotator; this driver needs both halves.
    return model == 5;
}

bool ifr_refuses_model(std::int32_t model) {
    // A focuser with no rotator half (2, 3, 4) or an iEFW wheel (98, 99): this driver needs both halves.
    return (model >= 2 && model <= 4) || model == 98 || model == 99;
}

bool probe_ifr_port(const std::string& port_path, IfrDeviceInfo& info) {
    // The probe claim waits out another scan's probe of this port (the mount, iEAF and iEFW scans match the same
    // Prolific adapters) and is held until this function returns.
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_ifr_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("iOptron", "iFR probe skipped " + port_path + ": " + error);
        return false;
    }
    const int fd = link.fd();
    for (int attempt = 0; attempt < 2; ++attempt) {
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 1000));
        tcflush(fd, TCIOFLUSH);
        const char* cmd = ":DeviceInfo#";
        if (!util::tty_write_all(fd, cmd, std::strlen(cmd))) continue;
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Terminator;
        spec.terminators = "#";
        spec.max_len = kMaxResponseLen;
        auto reply = util::read_until(
            fd, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(kHandshakeReadTimeoutMs));
        IfrDeviceInfo parsed;
        if (parse_device_info(reply.bytes, parsed) && !ifr_refuses_model(parsed.model)) {
            info = parsed;
            return true;
        }
    }
    return false;
}

namespace {
// The raw /dev/ttyUSBn fallback has no by-id name to filter on; keep it to the Prolific PL2303-class bridge the
// iFR carries (067b:23a3, like the iAFS2/3), so the scan does not open every serial device on the box.
bool raw_port_looks_like_ifr_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return util::usb_tty_descriptor_matches(*descriptor, ifr_usb_tokens());
}
}  // namespace

std::vector<IfrPortInfo> enumerate_ifr_ports(const catalog::AttachedDeviceRoots& roots) {
    std::vector<IfrPortInfo> results;
    std::set<std::string> seen;
    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // a connected iFR session holds it: count it, never open it
    };
    std::vector<Candidate> candidates;
    auto add_candidate = [&candidates](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG("iOptron", "iFR scan skipped " + path + ": another connected device holds it");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({path, name, false});
                return;
        }
    };

    // The iFR's two Type-C ports are two Prolific chips with ONE serial number, so udev gives both the same
    // by-id name and only one symlink survives. The raw-node pass below finds the other; the dedupe set keeps
    // a port from being probed twice.
    if (util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : util::list_serial_by_id(roots.serial_by_id)) {
            const std::string& name = sym.name;
            const bool is_candidate =
                name.find("Prolific") != std::string::npos || name.find("PL2303") != std::string::npos ||
                name.find("067b") != std::string::npos || name.find("USB-Serial") != std::string::npos ||
                name.find("USB_Serial") != std::string::npos;
            if (!is_candidate) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec || !seen.insert(resolved).second) continue;
            add_candidate(resolved, name);
        }
    }
    for (int i = 0; i < 10; ++i) {
        const std::filesystem::path port = roots.dev / ("ttyUSB" + std::to_string(i));
        if (!util::path_exists(port)) continue;
        std::error_code ec;
        const std::string resolved = std::filesystem::canonical(port, ec).string();
        if (ec || seen.count(resolved) != 0) continue;
        if (!raw_port_looks_like_ifr_candidate(resolved, roots.tty_class)) continue;
        seen.insert(resolved);
        add_candidate(resolved, "");
    }
    // Candidate order is the auto-detect index order: by-id first, then raw nodes, each in listing order.

    // Probe concurrently (issue #218): a port that is not an iFR costs the whole handshake timeout.
    std::vector<IfrDeviceInfo> infos(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        ALPACA_LOG_INFO("iOptron", "Probing " + candidates[i].path + " for an iFR...");
        workers.emplace_back([&, i] { found[i] = probe_ifr_port(candidates[i].path, infos[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO("iOptron", "Counted " + c.path + " without probing: a connected iFR holds it");
            results.push_back({c.path, c.name, IfrDeviceInfo{}});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO("iOptron", "Found iFR on " + c.path + " (model " + std::to_string(infos[i].model) + ")");
        results.push_back({c.path, c.name, infos[i]});
    }
    return results;
}

class IfrLink::Impl {
public:
    ~Impl() {
        std::lock_guard<std::mutex> lock(io_mutex_);
        close_locked();
    }

    // Open, handshake and read the firmware. Any throw leaves the port closed (the Impl destructor runs as the
    // half-built IfrLink unwinds, and close_locked() is idempotent).
    IfrDeviceInfo open(const std::string& port) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        port_ = port;
        std::string error;
        link_ = util::SerialLink::open(port, util::SerialClaimKind::Link, kSerialOwner, configure_ifr_line, &error);
        if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        tcflush(link_.fd(), TCIOFLUSH);
        IfrDeviceInfo info;
        bool answered = false;
        for (int attempt = 0; attempt < kHandshakeRetries && !answered; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 1000));
            try {
                answered = parse_device_info(query_locked(":DeviceInfo#", kHandshakeReadTimeoutMs), info);
            } catch (const AlpacaException& e) {
                if (!link_open_locked()) throw;  // the port went away during the handshake
                ALPACA_LOG_WARN("iOptron",
                                "iFR handshake attempt " + std::to_string(attempt + 1) + " failed: " + e.what());
            }
        }
        if (!answered) {
            throw AlpacaException("No iOptron iFR answered on " + port + " (no :DeviceInfo# reply after " +
                                      std::to_string(kHandshakeRetries) + " attempts)",
                                  AlpacaError::NotConnected);
        }
        if (ifr_refuses_model(info.model)) {
            throw AlpacaException("The device on " + port + " reported model code " + std::to_string(info.model) +
                                      ", not an iOptron iFR. An iEAF or iAFS focuser is configured "
                                      "under the iOptron vendor instead.",
                                  AlpacaError::NotConnected);
        }
        if (!is_ifr_model(info.model)) {
            ALPACA_LOG_WARN("iOptron", "iFR reports an unlisted model code " + std::to_string(info.model) +
                                           "; connecting under a generic name with the configured travel, unvalidated");
        }
        // Firmware for the web UI. A unit that does not answer :FW1# still works; a hangup does not.
        try {
            const std::string fw = strip_hash(query_locked(":FW1#", kReplyTimeoutMs));
            if (fw.size() >= 12) {
                info.focuser_firmware = fw.substr(0, 6);
                info.rotator_firmware = fw.substr(6, 6);
            }
        } catch (const AlpacaException& e) {
            if (!link_open_locked()) throw;
            ALPACA_LOG_WARN("iOptron", std::string("iFR firmware read failed: ") + e.what());
        }
        opened_ = true;
        ALPACA_LOG_INFO("iOptron", "iFR link open on " + port + " (model " + std::to_string(info.model) +
                                       ", focuser firmware " + info.focuser_firmware + ", rotator firmware " +
                                       info.rotator_firmware + ")");
        return info;
    }

    // The iFR has no poll, so a pull with no exchange under way fails nothing; the node check finds it here, so
    // Connected reads false for both devices at once (issue #3481, decision 0009 point 2a). It stat()s the node the
    // session opened, with no fd I/O, and never waits on the I/O lock. It never stamps: each device stamps when one
    // of its operations finds the session lost (decision 0016 rule 3).
    bool link_alive() noexcept {
        if (link_.note_unplugged()) {
            lose_unplugged_link();
        } else if (release_owed_.load()) {
            release_unplugged_port();
        }
        return !lost_.load();
    }

    std::string link_fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (lost_.load()) {
            if (release_owed_.load()) close_locked();  // a release the node check could not take (#3481)
            return true;
        }
        if (!opened_ || !stale()) return false;
        if (latch_lost(reason)) {
            ALPACA_LOG_ERROR("iOptron", "iFR link lost on " + port_ + ": " + reason + " (port released)");
        }
        close_locked();
        return true;
    }

    IfrFocuserStatus focuser_status() {
        std::unique_lock<std::mutex> lock(io_mutex_);
        yield_to_stops(lock);
        ensure_open_locked();
        const std::string r = strip_hash(query_locked(":FI#", kReplyTimeoutMs));
        const auto pos = fixed_field(r, 0, 7);
        const auto moving = fixed_field(r, 7, 1);
        const auto temp = fixed_field(r, 8, 5);
        const auto dir = fixed_field(r, 13, 1);
        if (r.size() != 14 || !pos || !moving || !temp || !dir) {
            throw AlpacaException("Failed to parse iFR focuser status: " + r, AlpacaError::DriverException);
        }
        IfrFocuserStatus s;
        s.position = static_cast<std::int32_t>(*pos);
        s.moving = *moving != 0;
        s.temperature_c = static_cast<double>(*temp) / 100.0 - 273.15;
        s.direction = static_cast<int>(*dir);
        return s;
    }

    IfrRotatorStatus rotator_status() {
        std::unique_lock<std::mutex> lock(io_mutex_);
        yield_to_stops(lock);
        ensure_open_locked();
        const std::string r = strip_hash(query_locked(":RI#", kReplyTimeoutMs));
        const auto offset = fixed_field(r, 0, 10);
        const auto moving = fixed_field(r, 10, 1);
        const auto pos = fixed_field(r, 11, 9);
        const auto dir = fixed_field(r, 20, 1);
        const auto size = fixed_field(r, 21, 2);
        if (r.size() != 23 || !offset || !moving || !pos || !dir || !size) {
            throw AlpacaException("Failed to parse iFR rotator status: " + r, AlpacaError::DriverException);
        }
        IfrRotatorStatus s;
        s.offset_deg = rotator_degrees(*offset);
        s.moving = *moving != 0;
        s.position_deg = rotator_degrees(*pos);
        s.reversed = *dir == 0;
        s.size_tenths = static_cast<int>(*size);
        return s;
    }

    // @p before_send runs with the I/O lock held, right before the command goes out; its throw sends nothing.
    IfrAck command(const std::string& cmd, const std::function<void()>& before_send = {}) {
        std::unique_lock<std::mutex> lock(io_mutex_);
        yield_to_stops(lock);
        ensure_open_locked();
        if (before_send) before_send();
        return ack_locked(cmd);
    }

    // A stop takes the next wire turn. std::mutex is not fair: without this a caller that sends one exchange after
    // another (a reversed Sync) could take the I/O lock again and again ahead of a waiting Halt.
    IfrAck stop(const std::string& cmd) {
        stops_waiting_.fetch_add(1);
        std::lock_guard<std::mutex> lock(io_mutex_);
        // Counted down with the lock held, so a waiter in yield_to_stops() cannot check the count and miss the wake.
        stops_waiting_.fetch_sub(1);
        stop_served_.notify_all();  // the woken wait for the I/O lock, so they send after this stop
        ensure_open_locked();
        return ack_locked(cmd);
    }

    bool stop_waiting() const noexcept { return stops_waiting_.load() > 0; }

private:
    // Called with the I/O lock just taken, before every exchange that is not a stop: each stop already waiting goes
    // first.
    void yield_to_stops(std::unique_lock<std::mutex>& lock) {
        stop_served_.wait(lock, [this] { return stops_waiting_.load() == 0; });
    }

    bool link_open_locked() const { return static_cast<bool>(link_); }

    void ensure_open_locked() {
        if (lost_.load() || !link_open_locked()) {
            if (release_owed_.load()) close_locked();  // a release the node check could not take (#3481)
            throw AlpacaException("iFR link lost; Connect again once the unit is back", AlpacaError::NotConnected);
        }
    }

    void close_locked() {
        release_owed_.store(false);
        link_.close();  // releases TIOCEXCL and the registry claim; a no-op once closed
    }

    // The first loss wins: keep its reason and turn link_alive() false. False when the session was already lost, so
    // an exchange's loss and the node check (#3481) racing each other log once and keep one text.
    bool latch_lost(const std::string& reason) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (lost_.load()) return false;
        fault_ = reason;
        lost_.store(true);
        return true;
    }

    // note_unplugged() latched the loss from a liveness read (#3481): keep the link's text, log it once and release
    // the port now unless another thread holds the I/O lock. Then the next holder of the I/O lock releases it, and so
    // does the next link_alive() that finds the lock free (decision 0009 rule 3, best effort). Never waits on the
    // I/O lock. The session is published only after open() set opened_, so opened_ needs no check here.
    void lose_unplugged_link() noexcept {
        try {
            // Owed before lost_ is published: a holder of the I/O lock that sees lost_ then sees the owed release
            // too. A spurious flag (latch_lost() false) is harmless: close_locked() is idempotent and clears it.
            release_owed_.store(true);
            if (!latch_lost(link_.fault())) return;  // an exchange's loss got there first, logged and released it
            std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
            if (!lock.owns_lock()) {
                ALPACA_LOG_ERROR("iOptron", "iFR link lost: " + link_fault() + " (port released when free)");
                return;
            }
            // port_ is read under the I/O lock only.
            ALPACA_LOG_ERROR("iOptron", "iFR link lost on " + port_ + ": " + link_fault() + " (port released)");
            close_locked();
        } catch (...) {
            // The link is gone whatever the text or the log did: Connected must read false, and a later
            // link_alive() releases the port (close_locked() is idempotent).
            release_owed_.store(true);
            lost_.store(true);
        }
    }

    // A release the I/O lock held off at the latch (#3481): retried by each liveness read until it lands, never
    // waiting. Re-checked under the lock: an exchange's loss handler may have released it already.
    void release_unplugged_port() noexcept {
        std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
        if (lock.owns_lock() && release_owed_.load()) close_locked();
    }

    // The port is gone: decision 0009 rule 2 loses the link at once, for both devices. Release the port so a
    // replugged unit can be reopened by a fresh session, keep the reason, fail with NotConnected. During open()
    // nothing is latched: the session is never published and its port closes as it unwinds.
    [[noreturn]] void fail_link_locked(const std::string& reason) {
        if (opened_ && latch_lost(reason)) {
            ALPACA_LOG_ERROR("iOptron", "iFR link lost on " + port_ + ": " + reason + " (port released)");
        }
        close_locked();
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    void write_locked(const std::string& data) {
        if (!link_.write_all(data)) {  // the util::SerialLink verdict judges the errno (#2262)
            const int err = errno;
            if (link_.lost()) {
                fail_link_locked("iFR serial link lost (errno " + std::to_string(err) + ")");
            }
            throw AlpacaException("iFR write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
    }

    // Flush stale input, send, read to the '#'. The reply keeps its '#'.
    std::string query_locked(const std::string& cmd, int timeout_ms) {
        ALPACA_LOG_TRACE("iOptron", "iFR command: " + cmd);
        tcflush(link_.fd(), TCIFLUSH);
        write_locked(cmd);
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Terminator;
        spec.terminators = "#";
        spec.max_len = kMaxResponseLen;
        const auto r =
            util::read_until(link_, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms));
        switch (r.outcome) {
            case util::ReadOutcome::Terminator:
                ALPACA_LOG_TRACE("iOptron", "iFR response: " + r.bytes);
                return r.bytes;
            case util::ReadOutcome::Overflow:
                throw AlpacaException("iFR response too long to " + cmd, AlpacaError::DriverException);
            case util::ReadOutcome::LinkDead:
                fail_link_locked("iFR serial link lost (errno " + std::to_string(r.err) + ")");
            default:
                throw AlpacaException("iFR did not answer " + cmd, AlpacaError::DriverException);
        }
    }

    // Motion and setting commands answer one byte and no '#': '1' accepted, '0' refused. Always consume it, or
    // it prefixes the next status reply. A hangup while waiting is a lost link, not silence.
    IfrAck ack_locked(const std::string& cmd) {
        ALPACA_LOG_TRACE("iOptron", "iFR command (ack): " + cmd);
        tcflush(link_.fd(), TCIFLUSH);
        write_locked(cmd);
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Length;
        spec.length = 1;
        const auto r =
            util::read_until(link_, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(kAckTimeoutMs));
        if (r.outcome == util::ReadOutcome::Length) {
            if (r.bytes == "1") return IfrAck::Accepted;
            if (r.bytes == "0") return IfrAck::Refused;
            ALPACA_LOG_WARN("iOptron", "iFR unexpected ack byte to " + cmd + ": " + r.bytes);
            return IfrAck::Silent;
        }
        if (r.outcome == util::ReadOutcome::LinkDead) {
            fail_link_locked("iFR serial link lost (errno " + std::to_string(r.err) + ")");
        }
        ALPACA_LOG_DEBUG("iOptron", "iFR no ack for " + cmd);
        return IfrAck::Silent;
    }

    // The per-link I/O lock: every exchange, the open and the close run under it.
    std::mutex io_mutex_;
    std::atomic<int> stops_waiting_{0};    // stops that wait for the I/O lock; see stop()
    std::condition_variable stop_served_;  // with io_mutex_
    std::string port_;
    bool opened_ = false;  // guarded by io_mutex_; true once open() has succeeded
    // Set by latch_lost() under fault_mutex_ and never cleared: a lost session is replaced by the next acquire().
    std::atomic<bool> lost_{false};
    // The node check latched the loss but an exchange held the I/O lock: the port is still open (#3481).
    std::atomic<bool> release_owed_{false};
    mutable std::mutex fault_mutex_;  // leaf: the loss reason only, never held across an exchange
    std::string fault_;
    util::SerialLink link_;
};

namespace {

// One live session per canonical port path. The map holds weak pointers: the drivers own the sessions, and a
// session closes its port when the last of them lets go.
std::mutex& registry_mutex() {
    static std::mutex m;
    return m;
}

std::map<std::string, std::weak_ptr<IfrLink>>& registry() {
    static std::map<std::string, std::weak_ptr<IfrLink>> sessions;
    return sessions;
}

}  // namespace

std::shared_ptr<IfrLink> IfrLink::acquire(const IfrConnectionConfig& config) {
    if (config.serial_port.empty()) {
        throw AlpacaException(
            "iOptron iFR: no serial port to open. Set portPath, or use connectionType 'auto' to scan.",
            AlpacaError::NotConnected);
    }
    std::error_code ec;
    std::string key = std::filesystem::canonical(config.serial_port, ec).string();
    if (ec) key = config.serial_port;  // a missing node: the open below reports it

    // Held across the open, so a focuser and a rotator connecting at the same moment open the port once and
    // the second joins. The open takes the serial-port registry's own lock inside; nothing takes this one
    // under that, so the order is one way only. One lock for every port: a connect waits out another unit's
    // handshake too (up to about 3 x (2 s read + 1 s sleep)). Only connects take it, never a getter, and a rig
    // carries one iFR, so a per-port slot is not worth its code yet.
    std::lock_guard<std::mutex> lock(registry_mutex());
    auto& slot = registry()[key];
    if (auto existing = slot.lock(); existing && existing->link_alive()) {
        return existing;
    }
    IfrConnectionConfig resolved = config;
    resolved.serial_port = key;
    auto session = std::make_shared<IfrLink>(OpenTag{}, resolved);
    slot = session;
    return session;
}

IfrLink::IfrLink(OpenTag, const IfrConnectionConfig& config)
    : impl_(std::make_unique<Impl>()), port_(config.serial_port), info_(impl_->open(config.serial_port)) {}

IfrLink::~IfrLink() = default;

bool IfrLink::link_alive() const noexcept { return impl_->link_alive(); }

std::string IfrLink::link_fault() const { return impl_->link_fault(); }

bool IfrLink::lose_link_if(const std::function<bool()>& stale, const std::string& reason) {
    return impl_->lose_link_if(stale, reason);
}

IfrFocuserStatus IfrLink::focuser_status() { return impl_->focuser_status(); }

IfrAck IfrLink::focuser_move(std::int32_t position, const std::function<void()>& before_send) {
    char cmd[24];
    std::snprintf(cmd, sizeof(cmd), ":FM%07u#", static_cast<unsigned>(position < 0 ? 0 : position));
    return impl_->command(cmd, before_send);
}

IfrAck IfrLink::focuser_halt() { return impl_->stop(":FQ#"); }

IfrRotatorStatus IfrLink::rotator_status() { return impl_->rotator_status(); }

IfrAck IfrLink::rotator_move(double position_deg, const std::function<void()>& before_send) {
    char cmd[24];
    std::snprintf(cmd, sizeof(cmd), ":RM%09ld#", rotator_units(position_deg));
    return impl_->command(cmd, before_send);
}

IfrAck IfrLink::rotator_halt() { return impl_->stop(":RQ#"); }

bool IfrLink::stop_waiting() const noexcept { return impl_->stop_waiting(); }

IfrAck IfrLink::rotator_sync(double position_deg) {
    char cmd[24];
    std::snprintf(cmd, sizeof(cmd), ":RY%09ld#", rotator_units(position_deg));
    return impl_->command(cmd);
}

IfrAck IfrLink::rotator_set_reverse(bool reversed) { return impl_->command(reversed ? ":RR0#" : ":RR1#"); }

void reset_ifr_link_registry_for_testing() {
    std::lock_guard<std::mutex> lock(registry_mutex());
    registry().clear();
}

const std::vector<std::string>& ifr_usb_tokens() {
    static const std::vector<std::string> tokens{"067b", "Prolific", "PL2303", "USB-Serial", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::ioptron
