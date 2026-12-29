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
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/astroasis/astroasis_focuser_driver.h>
#include <alpacacore/vendor/astroasis/astroasis_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::astroasis {

namespace {

// State poll (open-astro#1327, decision 0010), start to start. One poll is one
// 0x32 exchange, which fills position, motion and temperature. Getters read the
// state and make no exchange. The freshness bound is two periods; the cadence,
// the fault latch and the link-loss rule live in util::PolledState.
constexpr auto kStatePollPeriod = std::chrono::milliseconds(100);
constexpr int kFaultThreshold = 3;

}  // namespace

class AstroasisFocuserDriver : public FocuserDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    AstroasisFocuserDriver(int device_number, std::string hid_path,
                           util::ConnectionResolver<std::string> connection_resolver = {},
                           std::unique_ptr<AstroasisHidTransport> transport = nullptr,
                           util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("Astroasis"),
          clock_(clock),
          device_number_(device_number),
          hid_path_(std::move(hid_path)),
          connection_resolver_(std::move(connection_resolver)),
          connected_(false),
          protocol_(std::move(transport)),
          state_(
              clock_, state_poll_generation_, {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "Astroasis"},
              [this] { return probe(); },
              [this] {
                  // Decision 0009 rule 3: first detection wins, so a loss the probe already stamped keeps its time.
                  link_lost_at_.note(clock_.now());
                  protocol_.disconnect();
              }) {}

    ~AstroasisFocuserDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // Joins the poll body before the members it touches go away; a driver
        // that never finished a connect has no body, so this is a no-op.
        state_.stop_and_join();
        if (connected_.load()) {
            try {
                set_connected(false);  // NOLINT(clang-analyzer-optin.cplusplus.VirtualCall): most-derived class
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("Astroasis", "Error during focuser destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return "Astroasis Oasis Focuser"; }

    DeviceType get_device_type() const override { return DeviceType::Focuser; }

    std::string fallback_unique_id() const override { return "ASTROASIS_FOCUSER_" + std::to_string(device_number_); }

    std::string get_description() const override { return "Astroasis Oasis Focuser Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore Astroasis Focuser Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 4; }

    // Lock-free: two atomic reads, so a Connected poll landing during an
    // in-flight connect answers at once instead of waiting out the ~1.1 s HID
    // handshake. A failed HID exchange (the hidraw node is gone) or a poll that
    // has gone unanswered for util::kLinkStalenessBound (decision 0009) makes
    // Connected read false without a reconnect.
    bool get_connected() const override { return connected_.load() && link_up(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_move_race_hook(std::function<void(FocuserMoveRaceStep)> hook) { move_race_hook_ = std::move(hook); }
    void set_halt_sent_hook(std::function<void()> hook) { halt_sent_hook_ = std::move(hook); }

    void set_connected(bool connected) override {
        // Serializes whole transitions against each other (AsyncConnectable
        // obligations 4/5): this driver's disconnect() calls set_connected
        // synchronously, outside the task machinery, and without the lock two
        // set_connected(true) calls can both observe connected_==false and
        // both reach protocol_.connect(), leaking the first HID handle. Only
        // set_connected() takes it; no getter, move or halt does, and the poll
        // body takes no lock this thread holds across its join.
        std::lock_guard<std::mutex> lock(transition_mutex_);
        // A lost link counts as disconnected for a connect: Connected=true
        // against a lost link reconnects instead of taking the idempotency
        // return. The disconnect gate takes the raw connected_, so Connected=false
        // still tears down a lost link (QHY Q-Focuser shape, decision 0009).
        const bool live = connected_.load() && link_up();
        // See AsyncConnectable's class comment for why these gates run before
        // the idempotency check.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }

        if (connected) {
            if (connected_.load()) {
                // Stale connection over a lost link: start from a clean driver.
                teardown_locked();
            }
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            // An auto-detected focuser resolves its HID path here, not in the factory (#659).
            util::connect_resolved(
                hid_path_, connection_resolved_, connection_resolver_,
                [this](const std::string& path) {
                    try {
                        protocol_.connect(path);
                    } catch (const AlpacaException& e) {
                        // Only a vanished hidraw node is stale; a handshake miss on a present one is not.
                        if (util::device_node_missing(path)) throw util::StaleEndpoint(e.what(), e.error_code());
                        throw;
                    }
                },
                "Astroasis");
            // MaxStep is a device setting that does not change while connected:
            // read it once here so the getters and move() never go to the device
            // for it. A failure here must not leave the handle open.
            try {
                max_step_.store(protocol_.get_max_step());
            } catch (...) {
                protocol_.disconnect();
                throw;
            }
            // First frame before Connected reads true, so a getter has an
            // answer the moment Connect returns.
            state_.reset();
            // A lost or dropped first reply gets one retry. A connect whose
            // retry also publishes nothing fails: Connected true means the
            // getters have a frame to serve (decisions 0010 and 0016).
            if (!state_.start()) {
                state_.stop_and_join();
                state_.reset();
                protocol_.disconnect();
                throw AlpacaException("Astroasis focuser did not answer the first state poll",
                                      AlpacaError::DriverException);
            }
            connected_.store(true);
            ALPACA_LOG_INFO("Astroasis", "Focuser connected");
        } else {
            teardown_locked();
            ALPACA_LOG_INFO("Astroasis", "Focuser disconnected");
        }
    }

    // The disconnect body, shared by the explicit disconnect and the
    // stale-link reconnect. Caller holds transition_mutex_.
    void teardown_locked() {
        // Clear driver state BEFORE the SDK close (driver-lifecycle.instructions.md concurrency
        // checklist): a throwing close must not leave the driver
        // half-connected.
        connected_.store(false);
        // Join the poll before the transport closes; its body takes no lock
        // this thread holds.
        state_.stop_and_join();
        state_.reset();
        if (move_race_hook_) move_race_hook_(FocuserMoveRaceStep::TeardownBeforeClose);
        protocol_.disconnect();
    }

    // --- Focuser interface ---

    bool get_absolute() const override { return true; }

    bool get_is_moving() const override { return served_frame().moving; }

    int get_max_step() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_max_increment() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_position() const override { return served_frame().position; }

    double get_step_size() const override {
        // No transition_mutex_: touches nothing it guards -- ensure_connected() is
        // already a lock-free atomic read, and every path here throws
        // unconditionally, so taking the lock would only add a stall behind
        // an in-flight connect's full HID handshake for no protection.
        ensure_connected();
        // TODO: the vendor protocol does not expose step size in microns
        // (mechanical, varies by focuser model).
        throw AlpacaException("Step size not available for this focuser", AlpacaError::PropertyNotImplemented);
    }

    bool get_temp_comp_available() const override {
        // open-astro#309: the connection check comes first. driver-lifecycle.instructions.md's ASCOM
        // contract precedence rule is that only parameter/range validation
        // precedes it -- every other property throws NotConnected when
        // disconnected, with no early return that skips it. ensure_connected()
        // is a lock-free atomic read, so this costs a getter nothing.
        ensure_connected();
        return false;
    }

    bool get_temp_comp() const override {
        ensure_connected();
        return false;
    }

    void set_temp_comp(bool) override {
        // No transition_mutex_: same reasoning as get_step_size() above.
        ensure_connected();
        throw AlpacaException("Temperature compensation not supported", AlpacaError::PropertyNotImplemented);
    }

    double get_temperature() const override { return served_frame().temperature; }

    void halt() override {
        // No transition_mutex_: a command may reach the device while a disconnect runs. Accepted:
        // the wrapper's Impl::mutex_ and require_connected() order it before the close or make it
        // throw NotConnected.
        ensure_connected();
        // Never refused for a link fault: Halt is the safety stop, and the wrapper
        // serialises the exchange. The write drops a poll in flight whatever the
        // outcome: a halt whose reply was lost may still have stopped the device,
        // and the next poll measures which.
        // Held over the send and the write, as in move(): the state then shows the command that went out last (#3922).
        std::lock_guard<std::mutex> command(command_mutex_);
        try {
            protocol_.stop_move();
        } catch (...) {
            state_.write([](StateFrame&) {});
            throw;
        }
        if (halt_sent_hook_) halt_sent_hook_();
        // Write-through (decision 0010, point 3): IsMoving reads false now, not after the next poll.
        state_.write([](StateFrame& frame) { frame.moving = false; });
    }

    void move(int position) override {
        // No transition_mutex_: see halt().
        (void)served_frame();  // refused while the link is faulted or lost
        if (move_race_hook_) move_race_hook_(FocuserMoveRaceStep::MoveChecked);
        const int max_step = max_step_.load();
        // ConformU requires graceful clamping, not exceptions.
        if (position < 0) {
            position = 0;
        } else if (position > max_step) {
            position = max_step;
        }
        std::lock_guard<std::mutex> command(command_mutex_);  // see halt()
        try {
            protocol_.move_to(position);
        } catch (...) {
            state_.write([](StateFrame&) {});  // the device may have moved; the next poll measures it
            throw;
        }
        // Write-through: IsMoving must read true right after a successful Move,
        // not after the next poll. Position stays the measured one.
        state_.write([position](StateFrame& frame) { frame.moving = frame.position != position; });
    }

private:
    // What one poll measured: position, motion and the temperature the getter reports.
    struct StateFrame {
        int position = 0;
        bool moving = false;
        double temperature = 0.0;
    };

    // The single fault text (decision 0009, point 5): the latched poll fault,
    // kept after the link is lost so the management listing says why. A HID error comes first:
    // a poll fault that timeouts latched before the node vanished must not replace the transport text.
    std::string get_link_fault() const override {
        if (connected_.load() && !protocol_.link_alive()) return "HID transport error";
        auto fault = state_.fault();
        if (!fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    // The TimeStamp of DeviceState is when the frame was measured (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

    // True while the transport is up and the poll has not declared the link lost.
    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("Focuser link lost; Connect again once the focuser is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The frame the getters serve (decisions 0009 and 0010): stale is served,
    // a faulted link throws DriverException, a lost one NotConnected.
    StateFrame served_frame() const {
        ensure_connected();
        return state_.served().value;
    }

    // The poll's one exchange, on the poll thread with no driver lock held
    // (the protocol wrapper serialises it). A HID error, met by this exchange or
    // by a Move or Halt since the last poll, ends the poll in this tick
    // (decision 0009 rule 2a): stamped now (first wins), the transport released
    // once by the on-lost callback, and no fault latched against a node that is gone.
    StateFrame probe() {
        // A Move or Halt already met the HID error: write nothing to the dead node. The on-lost disconnect()
        // keeps the wrapper's latch, so link_alive() stays false until the next connect.
        if (!protocol_.link_alive()) {
            // Decision 0009 rule 3: stamped once, on the task clock, by the first poll that sees the HID error.
            link_lost_at_.note(clock_.now());
            state_.lose_link();
            throw AlpacaException("HID transport error", AlpacaError::NotConnected);
        }
        AstroasisProtocolWrapper::Status status;
        try {
            status = protocol_.get_status();
        } catch (...) {
            // The exchange that met the HID error is the loss: stamp it here, not a poll later (first wins).
            if (!protocol_.link_alive()) {
                link_lost_at_.note(clock_.now());
                state_.lose_link();
            }
            throw;
        }
        StateFrame frame;
        frame.position = status.position;
        frame.moving = status.moving;
        frame.temperature =
            status.temperature_external_valid ? status.temperature_external : status.temperature_internal;
        return frame;
    }

    util::TaskClock& clock_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    util::LinkLostStamp link_lost_at_;
    int device_number_;
    std::string hid_path_;
    // Set by the by-index factory; empty for an explicit path. connection_resolved_
    // is true once a connect has run the resolver, so a later connect retries
    // that path before scanning again (#659).
    util::ConnectionResolver<std::string> connection_resolver_;
    bool connection_resolved_ = false;
    std::atomic<bool> connected_;
    AstroasisProtocolWrapper protocol_;
    // Read at each connect and kept across a disconnect: a Move past its connection check clamps to it, and a cleared
    // limit would send that Move to position 0. Every reader checks the connection first.
    std::atomic<int> max_step_{0};
    std::function<void(FocuserMoveRaceStep)> move_race_hook_;  // test seam; empty in production
    std::function<void()> halt_sent_hook_;                     // test seam; empty in production
    std::mutex command_mutex_;  // halt() and move(): the command and its state write; taken before the wrapper's
    util::OperationGeneration state_poll_generation_;
    // Position, motion and temperature served to the getters (open-astro#1327).
    // Declared after clock_ and protocol_: it is destroyed first and joins its
    // poll body while both are still alive.
    util::PolledState<StateFrame> state_;
    // Serializes whole connect/disconnect transitions; see set_connected().
    std::mutex transition_mutex_;
};

std::unique_ptr<FocuserDriver> create_astroasis_focuser(int device_number, const std::string& hid_path) {
    return std::make_unique<AstroasisFocuserDriver>(device_number, hid_path);
}

std::unique_ptr<FocuserDriver> create_astroasis_focuser(int device_number, const std::string& hid_path,
                                                        std::unique_ptr<AstroasisHidTransport> transport) {
    return std::make_unique<AstroasisFocuserDriver>(device_number, hid_path, util::ConnectionResolver<std::string>{},
                                                    std::move(transport));
}

std::unique_ptr<FocuserDriver> create_astroasis_focuser(int device_number, const std::string& hid_path,
                                                        std::unique_ptr<AstroasisHidTransport> transport,
                                                        util::TaskClock& clock) {
    return std::make_unique<AstroasisFocuserDriver>(device_number, hid_path, util::ConnectionResolver<std::string>{},
                                                    std::move(transport), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FocuserDriver& driver) {
    return dynamic_cast<AstroasisFocuserDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_focuser_move_race_hook_for_testing(FocuserDriver& driver, std::function<void(FocuserMoveRaceStep)> hook) {
    dynamic_cast<AstroasisFocuserDriver&>(driver).set_move_race_hook(std::move(hook));
}

void set_focuser_halt_sent_hook_for_testing(FocuserDriver& driver, std::function<void()> hook) {
    dynamic_cast<AstroasisFocuserDriver&>(driver).set_halt_sent_hook(std::move(hook));
}

std::unique_ptr<FocuserDriver> create_astroasis_focuser_deferred(int device_number,
                                                                 util::ConnectionResolver<std::string> resolver) {
    if (!resolver) {
        throw AlpacaException("Astroasis focuser: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<AstroasisFocuserDriver>(device_number, std::string{}, std::move(resolver));
}

std::string resolve_astroasis_focuser_by_index(int focuser_index) {
    auto ports = enumerate_astroasis_focusers();
    if (ports.empty()) {
        throw AlpacaException("No Astroasis Oasis Focuser detected on the USB bus", AlpacaError::NotConnected);
    }
    if (focuser_index < 0 || focuser_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Focuser index " + std::to_string(focuser_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }

    const auto& port = ports[static_cast<std::size_t>(focuser_index)];
    ALPACA_LOG_INFO("Astroasis", "Auto-detected focuser at " + port.hid_path);
    return port.hid_path;
}

std::unique_ptr<FocuserDriver> create_astroasis_focuser_by_index(int device_number, int focuser_index) {
    // The USB HID scan runs at connect time (#659), not here.
    return create_astroasis_focuser_deferred(
        device_number, [focuser_index] { return resolve_astroasis_focuser_by_index(focuser_index); });
}

}  // namespace alpacacore::vendor::astroasis
