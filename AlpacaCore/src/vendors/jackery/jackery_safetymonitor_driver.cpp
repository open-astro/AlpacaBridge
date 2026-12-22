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

// The Jackery Explorer SafetyMonitor (jackery_safetymonitor_driver.h, decision 0028): unsafe below a battery charge
// threshold, with hysteresis, over the power station's one Bluetooth LE session (JackeryLink), which it shares with
// the unit's Switch. IsSafe is served from the polled frame (decision 0010); the hysteresis verdict is computed in the
// probe, which sees every frame, so a dip below the threshold between two client reads is never missed. A latched
// fault throws DriverException (decision 0009 rule 1); a lost link reads false with no throw (rule 3, #1753).
//
// Threads: the AsyncConnectable connect task runs set_connected() and the open; one PolledState slot runs the probe;
// getters read atomics and the frame only. Lock order: transition_mutex_ -> JackeryLink's io_mutex_ -> leaves (the
// link's open state, holds and fault mutexes, the session holder's stamp_mutex_, the PolledState internals). The
// driver needs no mutex_: the name is fixed, the hysteresis lives in the frame and the Description is built from the
// configuration.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "jackery_serial.h"
#include "jackery_session.h"

namespace alpacacore::vendor::jackery {

namespace {

constexpr const char* kLogTag = "Jackery safety monitor";

class JackerySafetyMonitorDriver final : public SafetyMonitorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    JackerySafetyMonitorDriver(int device_number, const JackeryConfig& config, JackeryLinkConfig link,
                               util::TaskClock& clock)
        : AsyncConnectable("Jackery"),
          clock_(clock),
          device_number_(device_number),
          config_(config),
          session_(std::move(link), clock),
          state_(
              clock_, state_poll_generation_, detail::poll_config<Frame>(kLogTag), [this] { return probe(); },
              [this] { lose_shared_link(); }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~JackerySafetyMonitorDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members the task touches die.
        shutdown_connection();
        // The poll body goes before the hold it reads; the last hold closes the radio here.
        state_.stop_and_join();
        session_.close();
    }

    JackerySafetyMonitorDriver(const JackerySafetyMonitorDriver&) = delete;
    JackerySafetyMonitorDriver& operator=(const JackerySafetyMonitorDriver&) = delete;

    int get_device_number() const override { return device_number_; }

    // Decision 0024: the brand and the model, once a Connect has identified the unit (code 8 is the only one served).
    std::string get_name() const override {
        return identified_.load() ? util::branded_name("Jackery", kModelName) : std::string("Jackery Explorer");
    }

    // From the configuration only: no I/O, and no serial beyond its last four characters (decision 0028 rule 11).
    std::string get_description() const override {
        return "Jackery Explorer power station over Bluetooth LE, serial " + detail::serial_tail_of(session_.serial()) +
               "; unsafe below " + std::to_string(config_.unsafe_below_percent) + "%, safe again at " +
               std::to_string(config_.unsafe_below_percent + config_.hysteresis_percent) + "%";
    }

    DeviceType get_device_type() const override { return DeviceType::SafetyMonitor; }

    std::string fallback_unique_id() const override { return "JACKERY_SM_" + std::to_string(device_number_); }

    std::string get_driver_info() const override {
        return "AlpacaCore Jackery SafetyMonitor driver (Bluetooth LE through BlueZ)";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }  // ISafetyMonitorV3 (Platform 7)

    // Lock-free (decision 0016) and never stamps: the connected flag, the held session's loss latch and the poll's.
    bool get_connected() const override { return connected_.load() && session_.alive() && !state_.link_lost(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the latched fault, or after a loss the reason it was lost, kept until the next Connect or
    // Disconnect. Empty while healthy, even after one failed exchange the latch has not counted to three.
    std::string get_link_fault() const override {
        if (!connected_.load()) return {};
        const bool lost = !session_.alive() || state_.link_lost();
        const std::string latched = state_.fault();
        if (!lost && latched.empty()) return {};
        return detail::fault_text(session_.link_fault(), latched, detail::no_reply_text());
    }

    void set_connected(bool connected) override {
        // Issue #528: the connect scans and connects over Bluetooth for up to a minute, so a sync Disconnect must not
        // slip in between its checks and its store. Guards set_connected() against set_connected() only; no getter
        // takes it.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        const bool live = connected_.load() && session_.alive() && !state_.link_lost();
        if (connected && consume_pending_disconnect(live)) {
            // A newer Disconnect wins. Over a lost link Connected already reads false, but a session is still held:
            // tear it down, or IsSafe and LinkFault would keep answering as if connected (decision 0009 rule 4).
            if (connected_.load() || session_.current()) teardown();
            return;
        }
        // A connect is a no-op only on a live link; a lost one relinks (decision 0009 rule 4). A disconnect is a no-op
        // only when nothing is held.
        if (connected ? live : !connected_.load() && !session_.current()) return;
        if (connected) {
            open();
            ALPACA_LOG_INFO(kLogTag, "Jackery safety monitor connected");
        } else {
            teardown();
            ALPACA_LOG_INFO(kLogTag, "Jackery safety monitor disconnected");
        }
    }

    // The hysteresis verdict of the served frame (a stale frame is served up to the loss bound). Never connected,
    // connecting, or disconnected by the client: NotConnected. Lost: false with no exception, so an observatory that
    // polls IsSafe closes rather than stops on an error. Faulted: DriverException "communications compromised".
    bool get_is_safe() const override {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        if (!connected_.load()) {
            throw AlpacaException("Jackery safety monitor is not connected", AlpacaError::NotConnected);
        }
        if (!session_.alive() || state_.link_lost()) return false;  // decision 0009 rule 3
        try {
            return state_.served().value.safe;
        } catch (const AlpacaException& e) {
            // served() itself can find the loss (a frame past the bound): still false, never NotConnected.
            if (e.error_code() == AlpacaError::NotConnected && (!session_.alive() || state_.link_lost())) return false;
            throw;
        }
    }

    // Test seams (jackery_safetymonitor_driver.h).
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return session_.consume_link_lost_at(); }
    void set_poll_paused(bool paused) { state_.pause_for_testing(paused); }
    // The test seams, for seams_for_testing().
    JackerySafetyMonitorSeams& seams() { return seams_; }

private:
    // One verdict per frame: the charge, and whether it reads safe given the previous verdict.
    struct Frame {
        std::int64_t percent = 0;
        bool safe = false;
    };

    // The connect body. Caller holds transition_mutex_; no poll runs.
    void open() {
        teardown();                             // a lost link: start from a clean driver
        (void)session_.consume_link_lost_at();  // the relink consumes the loss stamp (decision 0009 rule 3)
        std::shared_ptr<JackeryLink> link;
        try {
            link = session_.open(connect_cancel());
        } catch (const AlpacaException&) {
            const std::string cancelled = connect_cancel_message("Jackery");
            if (!cancelled.empty()) throw AlpacaException(cancelled, AlpacaError::NotConnected);
            throw;
        }
        try {
            session_.publish(std::move(link));
            state_.reset();  // the first frame has no previous verdict, so it fails closed
            // The first frame before Connected reads true (decisions 0010 and 0016); a failed query gets one retry
            // inside start().
            if (!state_.start()) {
                state_.stop_and_join();
                throw AlpacaException("The Jackery did not answer the first status query: " + first_poll_fault(),
                                      AlpacaError::DriverException);
            }
        } catch (...) {
            // Nothing half-connected stays: this hold goes (the radio closes when the Switch holds none either).
            state_.stop_and_join();
            session_.close();
            state_.reset();
            throw;
        }
        identified_.store(true);
        connected_.store(true);
    }

    // The disconnect body, shared with the relink over a lost link. Caller holds transition_mutex_. connected_ goes
    // false first, so IsSafe never reads false after an explicit Disconnect.
    void teardown() {
        connected_.store(false);
        state_.stop_and_join();  // the poll ends before the hold on the link goes
        session_.close();
        state_.reset();
    }

    std::string first_poll_fault() const {
        return detail::fault_text(session_.link_fault(), state_.fault(), "no valid reply");
    }

    // One poll, on the poll thread (or the connect's, before the poll starts) with no driver lock held; the link's
    // io_mutex_ serialises it with the Switch's. A lost link is positive evidence (decision 0009 rule 2a).
    Frame probe() {
        const auto link = session_.current();
        if (!link || !link->link_alive()) {
            state_.lose_link();
            throw AlpacaException("Jackery safety monitor link is down", AlpacaError::NotConnected);
        }
        JackeryStatus status;
        try {
            status = link->status(clock_.now());
        } catch (const AlpacaException&) {
            if (!link->link_alive()) state_.lose_link();  // the exchange saw BlueZ report the link gone
            throw;
        }
        // The link fails an exchange whose `rb` is missing or outside 0-100, so every status it returns carries a
        // real charge: a sentinel never reads safe.
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): the link refuses a reply without rb (see above)
        const std::int64_t percent = status.battery_percent.value();
        const auto previous = state_.read();
        const bool safe = next_is_safe(previous ? std::optional<bool>(previous->value.safe) : std::nullopt, percent,
                                       config_.unsafe_below_percent, config_.hysteresis_percent);
        return Frame{percent, safe};
    }

    // PolledState's on_lost (decision 0009 rule 2): a poll unanswered past util::kLinkStalenessBound takes the link
    // down for both devices of the unit. Idempotent when BlueZ already lost it.
    void lose_shared_link() {
        if (const auto link = session_.current()) link->declare_link_lost(detail::no_reply_text());
        session_.note_if_lost();
    }

    util::TaskClock& clock_;
    const int device_number_;
    JackerySafetyMonitorSeams seams_;  // test seams, bound in the constructor; empty in production
    const JackeryConfig config_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> identified_{false};  // a Connect has identified the unit: the Name carries the model
    detail::JackerySessionHolder session_;
    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    util::OperationGeneration state_poll_generation_;
    // Last: destroyed first, joining its poll body while the members it reads are alive.
    util::PolledState<Frame> state_;
};

}  // namespace

std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int device_number, const JackeryConfig& config) {
    return create_jackery_safetymonitor(
        device_number, config, [] { return make_bluez_jackery_ble(); }, util::default_task_clock());
}

std::unique_ptr<SafetyMonitorDriver> create_jackery_safetymonitor(int device_number, const JackeryConfig& config,
                                                                  JackeryBleFactory make_ble, util::TaskClock& clock,
                                                                  JackeryLinkTiming timing) {
    if (const auto refusal = jackery_config_refusal(config)) throw AlpacaException(*refusal, AlpacaError::InvalidValue);
    // The registry keys the unit by its upper-cased serial; a config built in code is not normalized by the catalog.
    JackeryLinkConfig link{jackery_serial_upper(config.serial_number), std::move(make_ble), timing};
    return std::make_unique<JackerySafetyMonitorDriver>(device_number, config, std::move(link), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SafetyMonitorDriver& driver) {
    return dynamic_cast<JackerySafetyMonitorDriver&>(driver).consume_link_lost_at();
}

void set_poll_paused_for_testing(SafetyMonitorDriver& driver, bool paused) {
    dynamic_cast<JackerySafetyMonitorDriver&>(driver).set_poll_paused(paused);
}

JackerySafetyMonitorSeams& seams_for_testing(SafetyMonitorDriver& driver) {
    return dynamic_cast<JackerySafetyMonitorDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::jackery
