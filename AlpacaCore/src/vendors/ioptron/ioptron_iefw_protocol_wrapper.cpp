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
#include <alpacacore/vendor/ioptron/ioptron_iefw_protocol_wrapper.h>
#include <errno.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::ioptron {

namespace {

constexpr int COMMAND_DELAY_MS = 5;  // read_response() waits for the '#' terminator
constexpr int MAX_RESPONSE_LEN = 32;
constexpr int HANDSHAKE_RETRIES = 3;
constexpr int HANDSHAKE_READ_TIMEOUT_S = 2;  // shorter than the 4s runtime timeout (INDI iEFW_TIMEOUT)
constexpr std::int32_t IEFW_MAX_SLOTS = 99;  // 2-digit slot field in :WMnn#

bool parse_device_info(const std::string& resp, IefwDeviceInfo& out) {
    // ":DeviceInfo#" -> 12 digits: "%6d%2d%4d" = position, model code, firmware.
    int pos = 0, model = 0, fw = 0;
    if (std::sscanf(resp.c_str(), "%6d%2d%4d", &pos, &model, &fw) != 3) {
        return false;
    }
    out.position = pos;
    out.model = model;
    out.firmware = fw;
    return true;
}

// Old VMIN=0/VTIME=10 per-character window, now the tty_read() bound.
constexpr int READ_CHAR_TIMEOUT_MS = 1000;

// Names this wrapper's probe and its connected link in the serial-port
// registry (#1202).
constexpr const char* kSerialOwner = "iOptron filter wheel";

// The iEFW's fixed 115200 8N1 raw mode. Shared by the auto-detect probe and
// the live connection.
void configure_iefw_line(struct termios& tty) { util::make_raw_8n1(tty, B115200); }

}  // namespace

bool is_iefw_model(std::int32_t model) {
    // 99 = iEFW-15 (5 slots), 98 = iEFW-18 (8 slots): INDI ioptron_wheel.cpp.
    return model == 98 || model == 99;
}

std::int32_t iefw_slot_count(std::int32_t model) {
    if (model == 99) return 5;
    if (model == 98) return 8;
    return 0;
}

std::string iefw_model_name(std::int32_t model) {
    if (model == 99) return "iEFW-15";
    if (model == 98) return "iEFW-18";
    return "iEFW";
}

bool iefw_refuses_model(std::int32_t model) {
    // The focuser family on the same protocol (INDI iafscaa.cpp).
    return model >= 2 && model <= 5;
}

// Probe a serial port with the :DeviceInfo# handshake. Returns true (and
// fills `info`) only if the reply parses and its code names no other product.
// Prolific PL2303 bridge like the focusers: no DTR-reset quirk on open.
bool probe_iefw_port(const std::string& port_path, IefwDeviceInfo& info) {
    // The probe claim waits out another scan's probe of this port (the mount
    // and the iEAF scans match the same Prolific adapters) and is held until
    // this function returns.
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(port_path, util::SerialClaimKind::Probe, kSerialOwner, configure_iefw_line, &error);
    if (!link) {
        ALPACA_LOG_DEBUG("iOptron", "iEFW probe skipped " + port_path + ": " + error);
        return false;
    }
    const int fd = link.fd();

    for (int attempt = 0; attempt < 2; ++attempt) {
        // First attempt is quick; second waits out any port-open settling.
        std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 1000));
        tcflush(fd, TCIOFLUSH);

        const char* cmd = ":DeviceInfo#";
        if (!util::tty_write_all(fd, cmd, std::strlen(cmd))) {
            continue;
        }

        // The '#' ends the reply and is not part of it; a reply of
        // MAX_RESPONSE_LEN kept bytes without one is Overflow and is parsed as is.
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Terminator;
        spec.terminators = "#";
        spec.max_len = MAX_RESPONSE_LEN;
        auto reply = util::read_until(
            fd, spec, std::chrono::steady_clock::now() + std::chrono::seconds(HANDSHAKE_READ_TIMEOUT_S));
        std::string resp = std::move(reply.bytes);
        if (reply.outcome == util::ReadOutcome::Terminator) resp.pop_back();

        IefwDeviceInfo parsed;
        if (parse_device_info(resp, parsed) && !iefw_refuses_model(parsed.model)) {
            info = parsed;
            return true;
        }
    }
    return false;
}

namespace {
// Raw /dev/ttyUSBn nodes have no by-id name to filter on; restrict the
// fallback to Prolific PL2303-class adapters. The iOptron mount and the
// iEAF/iAFS focusers enumerate the same way; the :DeviceInfo# model code
// is what tells an iEFW apart from them.
bool raw_port_looks_like_iefw_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = alpacacore::util::read_raw_tty_usb_descriptor(port_path, tty_class);
    if (!descriptor) return false;
    return alpacacore::util::usb_tty_descriptor_matches(*descriptor, iefw_usb_tokens());
}
}  // namespace

std::vector<IefwPortInfo> enumerate_iefw_ports(const catalog::AttachedDeviceRoots& roots) {
    std::vector<IefwPortInfo> results;

    std::set<std::string> probed;

    struct Candidate {
        std::string path;
        std::string name;      // by-id symlink name, empty for raw nodes
        bool sibling = false;  // a connected iOptron filter wheel holds it: count it, never open it
    };
    std::vector<Candidate> candidates;
    // A port another connected device holds is never opened. One a connected
    // wheel holds keeps its place in the list (no probe, identity unknown), so
    // "wheel index 1" stays the same unit while index 0 is connected; the
    // driver that picks it is then refused by its link claim, which names the holder.
    auto add_candidate = [&candidates](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, kSerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG("iOptron", "iEFW scan skipped " + path + ": another connected device holds it");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({path, name, false});
                return;
        }
    };

    if (alpacacore::util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : alpacacore::util::list_serial_by_id(roots.serial_by_id)) {
            const std::string& name = sym.name;
            bool is_candidate =
                (name.find("Prolific") != std::string::npos) || (name.find("PL2303") != std::string::npos) ||
                (name.find("067b") != std::string::npos) || (name.find("USB-Serial") != std::string::npos) ||
                (name.find("USB_Serial") != std::string::npos);
            if (!is_candidate) continue;

            std::error_code canon_ec;
            std::string resolved = std::filesystem::canonical(sym.path, canon_ec).string();
            if (canon_ec) continue;
            probed.insert(resolved);
            add_candidate(resolved, name);
        }
    }

    // Always also probe raw /dev/ttyUSB* nodes: generic Prolific adapters with
    // no per-device serial number collide in udev's by-id naming.
    for (int i = 0; i < 10; ++i) {
        const std::filesystem::path port = roots.dev / ("ttyUSB" + std::to_string(i));
        if (!alpacacore::util::path_exists(port)) continue;

        std::error_code canon_ec;
        std::string resolved = std::filesystem::canonical(port, canon_ec).string();
        if (canon_ec) continue;
        if (probed.count(resolved) != 0) continue;
        if (!raw_port_looks_like_iefw_candidate(resolved, roots.tty_class)) continue;
        probed.insert(resolved);
        add_candidate(resolved, "");
    }

    // Probe every candidate concurrently. A non-responsive port (an iOptron
    // mount shares the same Prolific chip class) costs the full handshake
    // timeout, so serial probing scaled linearly with adapter count (issue
    // #218); one thread per port bounds the scan to a single port's worst case.
    std::vector<IefwDeviceInfo> infos(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) continue;
        ALPACA_LOG_INFO("iOptron", "Probing " + c.path + (c.name.empty() ? "" : " (" + c.name + ")") + " for iEFW...");
        workers.emplace_back([&, i] { found[i] = probe_iefw_port(candidates[i].path, infos[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO("iOptron",
                            "Counted " + c.path + " without probing: a connected iOptron filter wheel holds it");
            results.push_back({c.path, c.name, IefwDeviceInfo{}});
            continue;
        }
        if (!found[i]) continue;
        const auto& info = infos[i];
        ALPACA_LOG_INFO("iOptron", "Found " + iefw_model_name(info.model) + " on " + c.path + " (firmware " +
                                       std::to_string(info.firmware) + ")");
        results.push_back({c.path, c.name, info});
    }

    return results;
}

class IefwProtocolWrapper::Impl {
public:
    Impl() = default;

    ~Impl() { disconnect(); }

    IefwDeviceInfo connect(const IefwConnectionConfig& config) {
        std::lock_guard<std::mutex> lock(mutex_);
        // A reconnect releases this wrapper's own port first: its link claim
        // would otherwise refuse the new open as held by "the connected iOptron filter wheel".
        disconnect_locked();
        config_ = config;

        connect_serial();

        IefwDeviceInfo info;
        bool success = false;
        int saved_timeout = config_.serial_timeout_s;
        config_.serial_timeout_s = HANDSHAKE_READ_TIMEOUT_S;

        for (int attempt = 0; attempt < HANDSHAKE_RETRIES && !success; ++attempt) {
            std::this_thread::sleep_for(std::chrono::milliseconds(attempt == 0 ? 100 : 1000));
            tcflush_port();
            try {
                std::string resp = send_command_locked(":DeviceInfo#");
                if (parse_device_info(resp, info)) {
                    success = true;
                }
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("iOptron",
                                "iEFW handshake attempt " + std::to_string(attempt + 1) + " failed: " + e.what());
            }
        }

        config_.serial_timeout_s = saved_timeout;

        if (!success) {
            disconnect_locked();
            throw AlpacaException("iEFW handshake failed after " + std::to_string(HANDSHAKE_RETRIES) + " attempts",
                                  AlpacaError::NotConnected);
        }
        if (iefw_refuses_model(info.model)) {
            disconnect_locked();
            throw AlpacaException("Device on " + config_.serial_port + " reported model code " +
                                      std::to_string(info.model) + ", another iOptron product, not an iEFW",
                                  AlpacaError::NotConnected);
        }
        if (!is_iefw_model(info.model)) {
            ALPACA_LOG_WARN("iOptron", "Filter wheel reports an unlisted model code " + std::to_string(info.model) +
                                           "; connecting as iOptron Filter Wheel, unvalidated");
        }

        connected_ = true;
        link_lost_.store(false);
        set_fault("");
        // The node check (issue #3481) can latch from a getter while the handshake holds mutex_, and its release
        // then waits for this lock: a link whose node went during the connect fails the connect here.
        if (link_.lost()) {
            const std::string reason = link_.fault();
            ALPACA_LOG_ERROR("iOptron", "iEFW link lost on " + config_.serial_port + " during connect: " + reason +
                                            " (port released)");
            disconnect_locked();
            throw AlpacaException(reason, AlpacaError::NotConnected);
        }
        ALPACA_LOG_INFO("iOptron", iefw_model_name(info.model) + " connected (model " + std::to_string(info.model) +
                                       ", firmware " + std::to_string(info.firmware) + ", " +
                                       std::to_string(iefw_slot_count(info.model)) + " slots)");
        return info;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
        set_fault("");
    }

    bool is_connected() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return connected_;
    }

    // Never waits on an exchange. The wheel has no poll, so a pull with no command under way fails nothing; the
    // node check finds it here, so Connected reads false at once (issue #3481, decision 0009 point 2a). A loss
    // latched in link_ and not yet released (the node check, or an exchange's errno, while mutex_ was busy) is
    // released by the first call that finds mutex_ free, so an exchange that ended without touching the dead fd
    // leaves no port held.
    bool link_alive() noexcept {
        (void)link_.note_unplugged();
        if (link_.lost() && !link_lost_.load()) lose_unplugged_link();
        return link_verdict_alive();
    }

    // The latched verdict only: no node check, no lock. link_.lost() is read first: lose_link_locked() sets
    // link_lost_ before disconnect_locked() clears link_'s verdict, so one of the two always reads lost.
    // link_.lost() covers the time until a release under mutex_ moves the verdict into link_lost_.
    bool link_verdict_alive() const noexcept { return !link_.lost() && !link_lost_.load(); }

    std::string link_fault() const {
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            if (!fault_.empty()) return fault_;
        }
        // The node check latched and no release has run yet (an exchange held mutex_): its text.
        return link_.lost() ? link_.fault() : std::string();
    }

    void lose_link(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        lose_link_locked(reason);
    }

    std::string get_firmware() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        std::string resp = send_command_locked(":FW1#");
        if (!resp.empty() && resp.back() == '#') {
            resp.pop_back();
        }
        return resp;
    }

    std::int32_t get_position() {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        // ":WP#" -> "nn#" (0-based slot) or "-1#" while moving.
        std::string resp = send_command_locked(":WP#");
        int pos = 0;
        if (std::sscanf(resp.c_str(), "%d", &pos) != 1) {
            throw AlpacaException("Failed to parse iEFW position: " + resp, AlpacaError::DriverException);
        }
        return pos < 0 ? -1 : pos;
    }

    void move_to(std::int32_t slot) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (slot < 0 || slot > IEFW_MAX_SLOTS) {
            throw AlpacaException("iEFW slot out of range", AlpacaError::InvalidValue);
        }
        char cmd[16];
        std::snprintf(cmd, sizeof(cmd), ":WM%02d#", static_cast<int>(slot));
        send_command_ack_locked(cmd);
    }

    std::int32_t get_stored_offset(std::int32_t slot) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (slot < 0 || slot > IEFW_MAX_SLOTS) {
            throw AlpacaException("iEFW slot out of range", AlpacaError::InvalidValue);
        }
        char cmd[16];
        std::snprintf(cmd, sizeof(cmd), ":WF%02d#", static_cast<int>(slot));
        // "snnnnn#": sign + 5 digits.
        std::string resp = send_command_locked(cmd);
        int offset = 0;
        if (std::sscanf(resp.c_str(), "%d", &offset) != 1) {
            throw AlpacaException("Failed to parse iEFW offset: " + resp, AlpacaError::DriverException);
        }
        return offset;
    }

    void set_stored_offset(std::int32_t slot, std::int32_t offset) {
        std::lock_guard<std::mutex> lock(mutex_);
        ensure_connected_locked();
        if (slot < 0 || slot > IEFW_MAX_SLOTS) {
            throw AlpacaException("iEFW slot out of range", AlpacaError::InvalidValue);
        }
        if (offset < -99999 || offset > 99999) {
            throw AlpacaException("iEFW offset out of range", AlpacaError::InvalidValue);
        }
        char cmd[24];
        // ":WOnnsnnnnn#": slot, sign, 5 zero-padded digits.
        std::snprintf(cmd, sizeof(cmd), ":WO%02d%c%05d#", static_cast<int>(slot), offset < 0 ? '-' : '+',
                      static_cast<int>(offset < 0 ? -offset : offset));
        send_command_ack_locked(cmd);
    }

private:
    void ensure_connected_locked() const {
        if (!connected_) {
            throw AlpacaException("iEFW not connected", AlpacaError::NotConnected);
        }
    }

    void connect_serial() {
        // SerialLink claims the port (a port another connected device holds is
        // refused, naming it), takes TIOCEXCL and keeps the fd non-blocking.
        std::string error;
        link_ = util::SerialLink::open(config_.serial_port, util::SerialClaimKind::Link, kSerialOwner,
                                       configure_iefw_line, &error);
        if (!link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        tcflush(link_.fd(), TCIOFLUSH);
    }

    void disconnect_locked() {
        connected_ = false;
        link_.close();  // releases TIOCEXCL and the registry claim
        // The wrapper keeps its own verdict (link_lost_, fault_): the closed link's must not outlive it (issue #3481).
        link_.clear_loss();
    }

    void set_fault(const std::string& text) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        fault_ = text;
    }

    // Decision 0009 rules 2 and 3: release the port so a replugged wheel can be reopened, keep the reason and latch
    // link_lost_ for the driver's Connected getter. A no-op when no session is open: during connect() the handshake
    // retries and connect() closes the port itself, and a link already lost keeps its first reason.
    void lose_link_locked(const std::string& reason) {
        if (connected_) {
            // A node-check latch that came first keeps its text (decision 0009 rule 5, issue #4177): the exchange's
            // errno is only the dead fd that latch already reported.
            const std::string latched = link_.fault();
            const std::string& kept = latched == util::serial_link_unplugged_text() ? latched : reason;
            ALPACA_LOG_ERROR("iOptron", "iEFW link lost on " + config_.serial_port + ": " + kept + " (port released)");
            set_fault(kept);
            link_lost_.store(true);
            disconnect_locked();
        }
    }

    // link_ latched a loss that no release has handled yet (issue #3481): release the port now, as
    // lose_link_locked() would, unless an exchange holds mutex_. That exchange meets the dead fd and
    // fail_link_locked() releases it, or a later link_alive() that gets the lock does; either one logs the loss
    // once. Never waits on mutex_ (decision 0016). The driver stamps the loss.
    void lose_unplugged_link() noexcept {
        try {
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock.owns_lock()) return;
            // Re-checked under the lock: a loss handler, a Connect or a Disconnect since the latch owns it now.
            if (!connected_ || !link_.lost() || link_lost_.load()) return;
            lose_link_locked(link_.fault());
        } catch (...) {  // NOLINT(bugprone-empty-catch): the loss is already latched
            // The verdict is already latched in link_: Connected reads false whatever the log or the lock did.
        }
    }

    // The port is gone (a hangup, or EIO/ENXIO/ENODEV/EBADF on the fd: the util::SerialLink verdict, #2262):
    // decision 0009 rule 2 loses the link at once and fails with NotConnected.
    [[noreturn]] void fail_link_locked(const std::string& reason) {
        lose_link_locked(reason);
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    void tcflush_port() {
        if (link_) {
            tcflush(link_.fd(), TCIOFLUSH);
        }
    }

    void write_data(const std::string& data) {
        if (!link_.write_all(data)) {
            const int err = errno;
            if (link_.lost()) {
                fail_link_locked("iEFW serial link lost (errno " + std::to_string(err) + ")");
            }
            throw AlpacaException("Write failed: " + util::errno_string(err), AlpacaError::DriverException);
        }
    }

    std::string read_response() {
        std::string response;
        util::ReadSpec spec;
        spec.max_len = MAX_RESPONSE_LEN;
        const auto r = util::read_until(
            link_, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.serial_timeout_s * 1000));
        switch (r.outcome) {
            case util::ReadOutcome::Terminator:
                response = r.bytes;
                break;
            case util::ReadOutcome::Overflow:
                throw AlpacaException("iEFW response too long", AlpacaError::DriverException);
            case util::ReadOutcome::LinkDead:
                fail_link_locked("iEFW serial link lost (errno " + std::to_string(r.err) + ")");
            default:
                throw AlpacaException("iEFW read timeout", AlpacaError::DriverException);
        }

        ALPACA_LOG_TRACE("iOptron", "iEFW response: " + response);
        return response;
    }

    // Flush stale input before every command so a late ack byte or a
    // half-read reply cannot prefix the next fixed-format response.
    std::string send_command_locked(const std::string& cmd) {
        ALPACA_LOG_TRACE("iOptron", "iEFW command: " + cmd);
        tcflush_port();
        write_data(cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(COMMAND_DELAY_MS));
        return read_response();
    }

    // :WM / :WO answer with a single '1' byte and no '#'. Consume it so it
    // cannot race the flush at the start of the next :WP# (the same leaked
    // ack race the iEAF driver hit on hardware). The ack is optional: a
    // silent firmware only costs READ_CHAR_TIMEOUT_MS. A hangup is not
    // silence: it loses the link like any other read.
    void send_command_ack_locked(const std::string& cmd) {
        ALPACA_LOG_TRACE("iOptron", "iEFW command (ack): " + cmd);
        tcflush_port();
        write_data(cmd);
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Length;
        spec.length = 1;
        const auto r = util::read_until(
            link_, spec, std::chrono::steady_clock::now() + std::chrono::milliseconds(READ_CHAR_TIMEOUT_MS));
        if (r.outcome == util::ReadOutcome::Length) {
            if (r.bytes != "1") {
                ALPACA_LOG_WARN("iOptron", std::string("iEFW unexpected ack byte: ") + r.bytes);
            }
            return;
        }
        if (r.outcome == util::ReadOutcome::LinkDead) {
            fail_link_locked("iEFW serial link lost (errno " + std::to_string(r.err) + ")");
        }
        ALPACA_LOG_DEBUG("iOptron", "iEFW no ack for " + cmd);
    }

    mutable std::mutex mutex_;
    IefwConnectionConfig config_;
    bool connected_ = false;
    // Set by lose_link_locked() under mutex_ (an exchange's loss, a stale fault or the node check), cleared by the
    // next connect.
    std::atomic<bool> link_lost_{false};
    // The loss reason for get_link_fault(); its own mutex, never held across an exchange, so a getter cannot wait on
    // the wire while mutex_ is held by one.
    mutable std::mutex fault_mutex_;
    std::string fault_;

    util::SerialLink link_;
};

// --- IefwProtocolWrapper public interface forwarding ---

IefwProtocolWrapper::IefwProtocolWrapper() : impl_(std::make_unique<Impl>()) {}

IefwProtocolWrapper::~IefwProtocolWrapper() = default;

IefwDeviceInfo IefwProtocolWrapper::connect(const IefwConnectionConfig& config) { return impl_->connect(config); }

void IefwProtocolWrapper::disconnect() { impl_->disconnect(); }

bool IefwProtocolWrapper::is_connected() const { return impl_->is_connected(); }

bool IefwProtocolWrapper::link_alive() const noexcept { return impl_->link_alive(); }

bool IefwProtocolWrapper::link_verdict_alive() const noexcept { return impl_->link_verdict_alive(); }

std::string IefwProtocolWrapper::link_fault() const { return impl_->link_fault(); }

void IefwProtocolWrapper::lose_link(const std::string& reason) { impl_->lose_link(reason); }

std::string IefwProtocolWrapper::get_firmware() { return impl_->get_firmware(); }

std::int32_t IefwProtocolWrapper::get_position() { return impl_->get_position(); }

void IefwProtocolWrapper::move_to(std::int32_t slot) { impl_->move_to(slot); }

std::int32_t IefwProtocolWrapper::get_stored_offset(std::int32_t slot) { return impl_->get_stored_offset(slot); }

void IefwProtocolWrapper::set_stored_offset(std::int32_t slot, std::int32_t offset) {
    impl_->set_stored_offset(slot, offset);
}

const std::vector<std::string>& iefw_usb_tokens() {
    static const std::vector<std::string> tokens{"067b", "Prolific", "PL2303", "USB-Serial", "USB_Serial"};
    return tokens;
}

}  // namespace alpacacore::vendor::ioptron
