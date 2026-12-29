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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/action_name.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_focuser_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_ieaf_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::ioptron {

namespace {
// Matches INDI's FocusAbsPos max for the iEAF; the protocol's 7-digit move
// field could carry more, but the hardware range is 0..99999 steps.
constexpr int IEAF_MAX_STEP = 99999;
}  // namespace

class IeafFocuserDriver : public FocuserDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    IeafFocuserDriver(int device_number, IeafConnectionConfig config,
                      util::ConnectionResolver<IeafConnectionConfig> connection_resolver = {},
                      util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("iOptron"),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          connection_resolver_(std::move(connection_resolver)),
          connected_(false),
          protocol_() {
        model_name_ = model_name_for(config_.model);
    }

    ~IeafFocuserDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            try {
                set_connected(false);  // NOLINT(clang-analyzer-optin.cplusplus.VirtualCall): most-derived class
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("iOptron", "Error during iEAF destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_move_hook_for_testing(std::function<void()> hook) { move_hook_ = std::move(hook); }

    // Name/Description follow the user-selected model (iEAF vs iAFS2/3 share
    // one protocol and one driver; the config "model" key picks the wording).
    std::string get_name() const override {
        return unlisted_model_.load() ? "iOptron Focuser" : "iOptron " + model_name();
    }

    DeviceType get_device_type() const override { return DeviceType::Focuser; }

    std::string fallback_unique_id() const override { return "IOPTRON_IEAF_" + std::to_string(device_number_); }

    std::string get_description() const override { return "iOptron " + model_name() + " Electronic Focuser Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore iOptron iEAF Focuser Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware captured at connect; surfaced in the web UI only (never
    // DriverInfo). Guarded solely by firmware_mutex_ — non-empty from connect
    // to disconnect; a lost link hides it (the wrapper's lock-free latch), so
    // the web UI never shows firmware beside Connected false.
    std::optional<std::string> get_device_firmware() const override {
        // This read may be the node check that finds a pull (issue #3481): link_up() runs it, and stamps a loss,
        // before firmware_mutex_ is taken, so any port release runs with no driver lock held.
        (void)link_up();
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty() || protocol_.link_loss_latched()) {
            return std::nullopt;
        }
        return firmware_;
    }

    int get_interface_version() const override { return 4; }

    // Connected follows the serial link (decision 0009 rule 2): once an exchange
    // has seen the port gone, or the node check found the device node gone with
    // no command under way (issue #3481), the wrapper latches the loss and
    // releases the port. Neither read waits on the wire.
    bool get_connected() const override { return connected_.load() && link_up(); }

    // Decision 0009 rule 5: the loss reason, kept after the link is lost; never waits on the wire.
    std::string get_link_fault() const override { return protocol_.link_fault(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // Serialize whole transitions against each other (issue #528): the
        // base's record/consume gates only see an ASYNC connect. With a sync
        // connect in flight on thread A, a sync disconnect on thread B saw
        // "not connected" twice (nothing in flight, idempotent) and returned
        // as a no-op while A went on to store true -- the client was told
        // the disconnect succeeded and the device ended up Connected. Held
        // only for set_connected() against set_connected(); getters stay free.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent and would be silently dropped
        // without the record; a connect must honor a newer pending disconnect.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        // The connect check reads the link-aware value, so Connect over a lost
        // link reconnects (decision 0009 rule 4); the disconnect check reads
        // the raw flag, so a lost link still runs the teardown (#1289).
        if (connected ? connected_.load() && protocol_.link_alive() : !connected_.load()) {
            return;
        }

        if (connected) {
            // Start clean: after a lost link the raw flag, the firmware and a
            // status frame from before the loss are still set, and the
            // reconnected focuser must not be served that frame.
            teardown_locked();
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            // An auto-detected focuser resolves its port here, not in the factory (#659).
            IeafDeviceInfo info;
            util::connect_resolved(
                config_, connection_resolved_, connection_resolver_,
                [this, &info](const IeafConnectionConfig& cfg) {
                    try {
                        info = protocol_.connect(cfg);
                    } catch (const AlpacaException& e) {
                        // Only a vanished node, or a port another connected device now holds (#1202), is stale; a
                        // handshake miss on a present port is not.
                        if (util::serial_endpoint_stale(cfg.serial_port))
                            throw util::StaleEndpoint(e.what(), e.error_code());
                        throw;
                    }
                },
                "iOptron");
            {
                std::lock_guard<std::mutex> lock(firmware_mutex_);
                firmware_ = info.firmware > 0 ? std::to_string(info.firmware) : std::string();
            }
            unlisted_model_.store(!is_ieaf_model(info.model));
            connected_.store(true);
            ALPACA_LOG_INFO("iOptron",
                            model_name_ + " focuser connected (model code " + std::to_string(info.model) + ")");
        } else {
            teardown_locked();
            ALPACA_LOG_INFO("iOptron", "iEAF focuser disconnected");
        }
    }

    std::vector<std::string> get_supported_actions() const override {
        return {std::string(util::kFocuserSetZeroAction)};
    }

    std::string action(std::string_view action_name, std::string_view) override {
        if (util::same_action_name(action_name, util::kFocuserSetZeroAction)) {
            // :FZ#: the current position becomes 0 and nothing moves. The wrapper refuses it while :FI# reports the
            // motor running, in the same hold of its exchange lock.
            const LossStamp loss_stamp{*this};
            ensure_connected();
            protocol_.set_zero();
            invalidate_status_cache();
            return "";
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return util::same_action_name(action_name, util::kFocuserSetZeroAction);
    }

    // --- Focuser interface ---

    bool get_absolute() const override { return true; }

    bool get_is_moving() const override {
        ensure_connected();
        return cached_status().moving;
    }

    int get_max_step() const override {
        ensure_connected();
        return IEAF_MAX_STEP;
    }

    int get_max_increment() const override {
        ensure_connected();
        return IEAF_MAX_STEP;
    }

    int get_position() const override {
        ensure_connected();
        return cached_status().position;
    }

    double get_step_size() const override {
        // The iEAF protocol does not expose step size in microns — it depends
        // on the focuser drawtube it is mounted to.
        // open-astro#309: connection check before the not-implemented throw,
        // the same order astroasis's get_step_size() already used.
        ensure_connected();
        throw AlpacaException("Step size not available for this focuser", AlpacaError::PropertyNotImplemented);
    }

    bool get_temp_comp_available() const override {
        // open-astro#309: the connection check comes first. driver-lifecycle.instructions.md's ASCOM
        // contract precedence rule is that only parameter/range validation
        // precedes it -- every other property throws NotConnected when
        // disconnected, with no early return that skips it. ensure_connected()
        // never waits on the wire, so this costs a getter nothing.
        ensure_connected();
        return false;
    }

    bool get_temp_comp() const override {
        ensure_connected();
        return false;
    }

    void set_temp_comp(bool) override {
        ensure_connected();
        throw AlpacaException("Temperature compensation not supported", AlpacaError::NotImplemented);
    }

    double get_temperature() const override {
        ensure_connected();
        return cached_status().temperature_c;
    }

    void halt() override {
        const LossStamp loss_stamp{*this};
        ensure_connected();
        ++motion_generation_;  // a move that was not sent yet is not sent after this stop
        protocol_.halt();
        invalidate_status_cache();
    }

    void move(int position) override {
        const LossStamp loss_stamp{*this};
        const std::uint64_t generation = motion_generation_.load();
        ensure_connected();
        // A target outside 0..MaxStep goes to that limit: ConformU moves below 0 and above MaxStep and expects the
        // focuser to stop there, not an InvalidValue (ascom-contract.instructions.md, issue #2028).
        position = std::clamp(position, 0, std::max(IEAF_MAX_STEP, 0));
        if (move_hook_) move_hook_();
        // Under the wrapper's exchange lock: a Halt or a Disconnect that came before this turn cancels the move (issue
        // #3922), and a Halt that comes later sends its stop after the move.
        protocol_.move_to(position, [&] {
            if (motion_generation_.load() != generation) {
                throw AlpacaException("The move was cancelled by a Halt or a Disconnect before it was sent",
                                      AlpacaError::InvalidOperation);
            }
        });
        invalidate_status_cache();
    }

private:
    // One :FI# round trip is ~60 ms on the PL2303 link. DeviceState reads
    // IsMoving + Position + Temperature back to back, which is three round
    // trips (~0.26 s) against a 0.1 s ASCOM FAST target. Serve a burst of
    // reads from one poll: the cache lives for STATUS_CACHE_TTL and is
    // dropped by move()/halt()/SetZero so the first read after a command is live.
    static constexpr auto STATUS_CACHE_TTL = std::chrono::milliseconds(100);

    // Decision 0009 rule 3: an operation that leaves the link lost stamps it, once, on the task clock (first call wins,
    // a client's own Disconnect never stamps). Declared before any lock the operation takes, so it runs with none held.
    // The check and the stamp hold firmware_mutex_, which teardown_locked() clears connected_ under before the port
    // closes and the relink consumes, so a guard that loses that race never stamps a closed or relinked focuser.
    struct LossStamp {
        const IeafFocuserDriver& driver;
        ~LossStamp() {
            std::lock_guard<std::mutex> lock(driver.firmware_mutex_);
            // The latch only, not link_alive(): its node check may take the wrapper's I/O lock and close the port,
            // which must not run under this state lock (issue #3481). The exchange that lost the link latched it.
            if (driver.connected_.load() && driver.protocol_.link_loss_latched()) {
                driver.link_lost_at_.note(driver.clock_.now());
            }
        }
    };

    // protocol_.link_alive() also runs the node check (issue #3481), so a getter with no operation under way can be
    // the read that finds a pull: stamp it then (first wins), as LossStamp does after an operation. link_alive() runs
    // first with no driver lock held (it may take the wrapper's I/O lock to release the port); the stamp re-checks
    // connected_ and the latch under firmware_mutex_ for the same reason as LossStamp's, so a Connect that relinked
    // in between is never stamped. Caller holds none of the driver's locks.
    bool link_up() const {
        if (protocol_.link_alive()) return true;
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (connected_.load() && protocol_.link_loss_latched()) link_lost_at_.note(clock_.now());
        return false;
    }

    IeafStatus cached_status() const {
        const LossStamp loss_stamp{*this};
        std::lock_guard<std::mutex> lock(status_mutex_);
        const auto now = clock_.now();
        if (!status_cache_ || now - status_cache_time_ > STATUS_CACHE_TTL) {
            status_cache_ = const_cast<IeafFocuserDriver*>(this)->protocol_.get_status();
            status_cache_time_ = now;
        }
        return *status_cache_;
    }

    void invalidate_status_cache() {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_cache_.reset();
    }

    // NotConnected while disconnected and once the wrapper has seen the port
    // gone (decision 0009 rule 3); never waits on the wire (only a lost link
    // takes firmware_mutex_ to stamp), and checked before the status cache, so
    // a frame from before the loss is never served.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("Focuser link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Disconnect body shared by the explicit disconnect and the connect. Caller
    // holds transition_mutex_. Driver state first, port close second
    // (driver-lifecycle.instructions.md, issue #387). The wrapper's disconnect()
    // also clears the kept loss reason; after a lost link the port is already
    // released and the close is a no-op.
    void teardown_locked() {
        ++motion_generation_;  // a move from this session is never sent in the next one
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
            connected_.store(false);  // under firmware_mutex_: LossStamp's check-and-stamp is ordered against it
        }
        invalidate_status_cache();
        protocol_.disconnect();
    }

    util::TaskClock& clock_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    mutable util::LinkLostStamp link_lost_at_;
    int device_number_;
    IeafConnectionConfig config_;
    // Set by the by-index factory; empty for an explicit port. connection_resolved_
    // is true once a connect has run the resolver, so a later connect retries
    // that port before scanning again (#659).
    util::ConnectionResolver<IeafConnectionConfig> connection_resolver_;
    bool connection_resolved_ = false;
    std::atomic<bool> connected_;
    // Counted up by each Halt and each teardown, before it asks for the wire: see move().
    std::atomic<std::uint64_t> motion_generation_{0};
    std::function<void()> move_hook_;  // set_ieaf_move_hook_for_testing(): null outside tests
    IeafProtocolWrapper protocol_;
    // firmware_ has its OWN mutex, NOT the base's connection mutex:
    // set_connected() runs on the connection thread and caches firmware, while
    // the base joins that thread — sharing one mutex would deadlock.
    // Config "model": "iafs2" -> iAFS2/3, anything else -> iEAF (the default).
    // Fixed at construction, so no locking needed.
    const std::string& model_name() const { return model_name_; }

    static std::string model_name_for(const std::string& model) { return model == "iafs2" ? "iAFS2/3" : "iEAF"; }

    mutable std::mutex firmware_mutex_;
    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    std::string firmware_;  // captured at connect; web-UI only (guarded by firmware_mutex_)
    std::atomic<bool> unlisted_model_{false};
    std::string model_name_;  // "iEAF" / "iAFS2/3" from config; fixed after construction
    mutable std::mutex status_mutex_;
    mutable std::optional<IeafStatus> status_cache_;
    mutable util::TaskClock::clock::time_point status_cache_time_{};
};

std::unique_ptr<FocuserDriver> create_ieaf_focuser(int device_number, const std::string& serial_port,
                                                   const std::string& model, util::TaskClock& clock) {
    IeafConnectionConfig config;
    config.serial_port = serial_port;
    config.model = model;
    return std::make_unique<IeafFocuserDriver>(device_number, std::move(config),
                                               util::ConnectionResolver<IeafConnectionConfig>{}, clock);
}

std::unique_ptr<FocuserDriver> create_ieaf_focuser_deferred(int device_number,
                                                            util::ConnectionResolver<IeafConnectionConfig> resolver,
                                                            const std::string& model, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("iOptron iEAF focuser: a connection resolver is required", AlpacaError::InvalidValue);
    }
    IeafConnectionConfig config;
    config.model = model;
    return std::make_unique<IeafFocuserDriver>(device_number, std::move(config), std::move(resolver), clock);
}

IeafConnectionConfig resolve_ieaf_focuser_by_index(int focuser_index, const std::string& model,
                                                   const catalog::AttachedDeviceRoots& roots) {
    auto ports = enumerate_ieaf_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("iOptron iEAF focuser"),
                              AlpacaError::NotConnected);
    }
    if (focuser_index < 0 || focuser_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Focuser index " + std::to_string(focuser_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }

    const auto& port = ports[static_cast<std::size_t>(focuser_index)];
    ALPACA_LOG_INFO("iOptron", "Auto-detected iEAF at " + port.port_path + " (firmware " +
                                   std::to_string(port.info.firmware) + ")");

    IeafConnectionConfig config;
    config.serial_port = port.port_path;
    config.model = model;
    return config;
}

std::unique_ptr<FocuserDriver> create_ieaf_focuser_by_index(int device_number, int focuser_index,
                                                            const std::string& model, util::TaskClock& clock) {
    // The serial scan runs at connect time (#659), not here.
    return create_ieaf_focuser_deferred(
        device_number, [focuser_index, model] { return resolve_ieaf_focuser_by_index(focuser_index, model); }, model,
        clock);
}

void set_ieaf_move_hook_for_testing(FocuserDriver& driver, std::function<void()> hook) {
    dynamic_cast<IeafFocuserDriver&>(driver).set_move_hook_for_testing(std::move(hook));
}

std::optional<util::TaskClock::clock::time_point> consume_ieaf_link_lost_at_for_testing(FocuserDriver& driver) {
    return dynamic_cast<IeafFocuserDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::ioptron
