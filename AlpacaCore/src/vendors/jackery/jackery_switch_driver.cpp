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

// The Jackery Explorer power gauges as a read-only Switch (jackery_switch_driver.h, decision 0028): battery %, input
// and output watts, battery temperature and the hours to empty and to full, over the power station's one Bluetooth LE
// session (JackeryLink), which it shares with the unit's SafetyMonitor. Every gauge is served from the polled frame
// (decision 0010); nothing is ever written to the unit but the status query (decision 0028 rule 7), so every write
// answers NotImplemented and the async writes and renames MethodNotImplemented.
//
// Threads: the AsyncConnectable connect task runs set_connected() and the open; one PolledState slot runs the probe;
// getters read atomics and the frame only. Lock order: transition_mutex_ -> JackeryLink's io_mutex_ -> leaves (the
// link's open state, holds and fault mutexes, the session holder's stamp_mutex_, the PolledState internals). The
// driver needs no mutex_: the gauge table and names are fixed and the Description is built from the configuration.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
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

constexpr const char* kLogTag = "Jackery switch";
constexpr const char* kDescriptionLead = "Jackery power station, serial ";

// What a gauge reads from the status JSON, and how.
enum class Source : std::uint8_t {
    BatteryPercent,  // rb
    InputWatts,      // ip
    OutputWatts,     // op
    BatteryTemp,     // bt, tenths of a degree C
    TimeToEmpty,     // ot, tenths of an hour; 999 = not discharging
    TimeToFull,      // it, tenths of an hour; 999 = not charging
};

struct GaugeInfo {
    const char* name;
    const char* description;
    double min;
    double max;
    double step;
    Source source;
};

constexpr int kGaugeCount = 6;

// Every gauge is read-only. The ranges are generous bounds so a live reading always sits inside [Min, Max] (ConformU
// checks it); a reading outside is clamped, with one DEBUG line per connect. Battery never is: the link fails an
// exchange whose charge is outside 0-100.
constexpr std::array<GaugeInfo, kGaugeCount> kGauges{{
    {"Battery", "Battery charge (%, read-only)", 0.0, 100.0, 1.0, Source::BatteryPercent},
    {"Input Power", "Total input power (W, read-only)", 0.0, 5000.0, 1.0, Source::InputWatts},
    {"Output Power", "Total output power (W, read-only)", 0.0, 5000.0, 1.0, Source::OutputWatts},
    {"Battery Temperature", "Battery temperature (deg C, read-only)", -40.0, 100.0, 0.1, Source::BatteryTemp},
    {"Hours To Empty", "Hours left at the present load (h; 99.9 = not discharging; read-only)", 0.0, 99.9, 0.1,
     Source::TimeToEmpty},
    {"Hours To Full", "Hours to full at the present input (h; 99.9 = not charging; read-only)", 0.0, 99.9, 0.1,
     Source::TimeToFull},
}};

// The app shows 999 tenths of an hour, or more, as 99.9 h: not discharging (ot) or not charging (it).
constexpr std::int64_t kNoEstimateTenths = 999;

const GaugeInfo& gauge(int id) { return kGauges[static_cast<std::size_t>(id)]; }

std::optional<std::int64_t> raw_of(Source source, const JackeryStatus& status) {
    switch (source) {
        case Source::BatteryPercent:
            return status.battery_percent;
        case Source::InputWatts:
            return status.input_watts;
        case Source::OutputWatts:
            return status.output_watts;
        case Source::BatteryTemp:
            return status.battery_temp_decic;
        case Source::TimeToEmpty:
            return status.time_to_empty_decih;
        default:  // Source::TimeToFull, the last
            return status.time_to_full_decih;
    }
}

// The gauge's value before the range clamp, or nullopt when the unit did not send it.
std::optional<double> unclamped_value(const GaugeInfo& info, const JackeryStatus& status) {
    const auto raw = raw_of(info.source, status);
    if (!raw) return std::nullopt;
    switch (info.source) {
        case Source::BatteryTemp:
            return static_cast<double>(*raw) / 10.0;
        case Source::TimeToEmpty:
        case Source::TimeToFull:
            return *raw >= kNoEstimateTenths ? info.max : static_cast<double>(*raw) / 10.0;
        default:
            return static_cast<double>(*raw);
    }
}

class JackerySwitchDriver final : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    JackerySwitchDriver(int device_number, JackeryLinkConfig link, util::TaskClock& clock)
        : AsyncConnectable("Jackery"),
          clock_(clock),
          device_number_(device_number),
          session_(std::move(link), clock),
          state_(
              clock_, state_poll_generation_, detail::poll_config<Frame>(kLogTag), [this] { return probe(); },
              [this] { lose_shared_link(); }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~JackerySwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members the task touches die.
        shutdown_connection();
        // The poll body goes before the hold it reads; the last hold closes the radio here.
        state_.stop_and_join();
        session_.close();
    }

    JackerySwitchDriver(const JackerySwitchDriver&) = delete;
    JackerySwitchDriver& operator=(const JackerySwitchDriver&) = delete;

    int get_device_number() const override { return device_number_; }

    // Decision 0024: the brand and the model, once a Connect has identified the unit (code 8 is the only one served).
    std::string get_name() const override {
        return identified_.load() ? util::branded_name("Jackery", kModelName) : std::string("Jackery Explorer");
    }

    // From the configuration and the last frame only: no I/O, and no serial beyond its last four characters (decision
    // 0028 rule 11).
    std::string get_description() const override {
        return kDescriptionLead + detail::serial_tail_of(session_.serial()) + fault_code_note();
    }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override { return "JACKERY_SWITCH_" + std::to_string(device_number_); }

    std::string get_driver_info() const override {
        return "AlpacaCore Jackery Switch driver (read-only gauges, Bluetooth LE through BlueZ)";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }  // ISwitchV3 (Platform 7)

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
            // tear it down, or LinkFault would keep the loss text and the hold would stay (decision 0009 rule 4).
            if (connected_.load() || session_.current()) teardown();
            return;
        }
        // A connect is a no-op only on a live link; a lost one relinks (decision 0009 rule 4). A disconnect is a no-op
        // only when nothing is held.
        if (connected ? live : !connected_.load() && !session_.current()) return;
        if (connected) {
            open();
            ALPACA_LOG_INFO(kLogTag, "Jackery switch connected");
        } else {
            teardown();
            ALPACA_LOG_INFO(kLogTag, "Jackery switch disconnected");
        }
    }

    // DeviceState's TimeStamp is when the served frame was measured, not the request time (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

    // --- Switch interface ---

    // The gauge table is fixed, so MaxSwitch answers disconnected too.
    int get_max_switch() const override { return kGaugeCount; }

    bool get_can_write(int id) const override {
        operation_checks(id);
        return false;
    }

    bool get_can_async(int id) const override {
        operation_checks(id);
        return false;
    }

    bool get_switch(int id) const override {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        const double value = value_of(id);  // checks the id first
        return value > gauge(id).min;
    }

    void set_switch(int id, bool /*state*/) override {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        refuse_write(id);
    }

    void set_async(int id, bool /*state*/) override {
        operation_checks(id);
        throw AlpacaException("Async switch control not supported", AlpacaError::MethodNotImplemented);
    }

    double get_switch_value(int id) const override {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        return value_of(id);
    }

    void set_switch_value(int id, double value) override {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        validate_switch_id(id);
        if (!std::isfinite(value)) {
            throw AlpacaException("Switch value must be a finite number", AlpacaError::InvalidValue);
        }
        if (value < gauge(id).min || value > gauge(id).max) {
            throw AlpacaException("Switch value out of range", AlpacaError::InvalidValue);
        }
        refuse_write(id);
    }

    void set_async_value(int id, double value) override {
        // NOLINTNEXTLINE(clang-analyzer-deadcode.DeadStores): a guard; its destructor runs as the throw unwinds
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        validate_switch_id(id);
        if (!std::isfinite(value)) {
            throw AlpacaException("Switch value must be a finite number", AlpacaError::InvalidValue);
        }
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::MethodNotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        operation_checks(id);
        return true;  // nothing is ever written, so nothing is ever in progress
    }

    std::string get_switch_name(int id) const override { return gauge_checked(id).name; }

    // The gauges are the unit's readings, not outputs an observer labels: their names are fixed.
    void set_switch_name(int id, const std::string& /*name*/) override {
        operation_checks(id);
        throw AlpacaException("Jackery gauge names are fixed", AlpacaError::MethodNotImplemented);
    }

    std::string get_switch_description(int id) const override { return gauge_checked(id).description; }

    double get_min_switch_value(int id) const override { return gauge_checked(id).min; }

    double get_max_switch_value(int id) const override { return gauge_checked(id).max; }

    double get_switch_step(int id) const override { return gauge_checked(id).step; }

    // Test seams (jackery_switch_driver.h).
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return session_.consume_link_lost_at(); }
    void set_poll_paused(bool paused) { state_.pause_for_testing(paused); }
    // The test seams, for seams_for_testing().
    JackerySwitchSeams& seams() { return seams_; }

private:
    // One poll: each gauge's value (nullopt when the unit did not send it) and the unit's fault code.
    struct Frame {
        std::array<std::optional<double>, kGaugeCount> values{};
        std::int64_t error_code = 0;
    };

    // InvalidValue before the connection check, even while disconnected.
    static void validate_switch_id(int id) {
        if (id < 0 || id >= kGaugeCount) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    // NotConnected while never connected, connecting or disconnected by the client, and once the link is lost
    // (decision 0009 rule 3), each with its own text. Lock-free: a getter never waits.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Jackery switch not connected", AlpacaError::NotConnected);
        }
        if (!session_.alive() || state_.link_lost()) {
            throw AlpacaException("Jackery link lost; Connect again once the power station is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The id, then the connection, as every per-id member starts; stamps a loss it finds (decision 0009 rule 3).
    void operation_checks(int id) const {
        const detail::JackerySessionHolder::LossStamp stamp{session_};
        validate_switch_id(id);
        ensure_connected();
    }

    // The fixed metadata of a gauge: answers while the link is faulted, since it does not depend on the unit.
    const GaugeInfo& gauge_checked(int id) const {
        operation_checks(id);
        return gauge(id);
    }

    // The served frame's value (stale is served; a faulted link throws DriverException, a lost one NotConnected).
    double value_of(int id) const {
        validate_switch_id(id);
        ensure_connected();
        const std::optional<double> value = state_.served().value.values[static_cast<std::size_t>(id)];
        if (!value) {
            throw AlpacaException(std::string("Jackery did not report ") + gauge(id).name,
                                  AlpacaError::DriverException);
        }
        return *value;
    }

    // Every write: the id, the connection, the link (a faulted link is DriverException, as for a read), then the
    // read-only refusal; nothing reaches the unit (decision 0028 rule 7).
    void refuse_write(int id) const {
        validate_switch_id(id);
        ensure_connected();
        (void)state_.served();
        throw AlpacaException("Switch " + std::to_string(id) + " (" + gauge(id).name + ") is read-only",
                              AlpacaError::NotImplemented);
    }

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
            state_.reset();
            // The first frame before Connected reads true (decisions 0010 and 0016); a failed query gets one retry
            // inside start().
            if (!state_.start()) {
                state_.stop_and_join();
                throw AlpacaException("The Jackery did not answer the first status query: " + first_poll_fault(),
                                      AlpacaError::DriverException);
            }
        } catch (...) {
            // Nothing half-connected stays: this hold goes (the radio closes when the SafetyMonitor holds none
            // either).
            state_.stop_and_join();
            clear_connect_state();
            session_.close();
            state_.reset();
            throw;
        }
        identified_.store(true);
        connected_.store(true);
    }

    // The disconnect body, shared with the relink over a lost link. Caller holds transition_mutex_.
    void teardown() {
        connected_.store(false);
        state_.stop_and_join();  // the poll ends before the hold on the link goes
        clear_connect_state();
        session_.close();
        state_.reset();
    }

    void clear_connect_state() { clamp_logged_.store(false); }

    // "; fault code N" while the last frame carries a fault code, else empty.
    std::string fault_code_note() const {
        const auto reading = state_.read();
        if (!reading || reading->value.error_code == 0) return {};
        return "; fault code " + std::to_string(reading->value.error_code);
    }

    std::string first_poll_fault() const {
        return detail::fault_text(session_.link_fault(), state_.fault(), "no valid reply");
    }

    // One gauge as served: the value clamped into [Min, Max]. Inputs are integers, so never NaN or infinite.
    std::optional<double> gauge_value(int id, const JackeryStatus& status) {
        const GaugeInfo& info = gauge(id);
        const auto value = unclamped_value(info, status);
        if (!value) return std::nullopt;
        const double clamped = std::clamp(*value, info.min, info.max);
        if (clamped != *value && !clamp_logged_.exchange(true)) {
            ALPACA_LOG_DEBUG(kLogTag, std::string("Jackery ") + info.name + " reading " + std::to_string(*value) +
                                          " is outside its range; served as " + std::to_string(clamped));
        }
        return clamped;
    }

    // One poll, on the poll thread (or the connect's, before the poll starts) with no driver lock held; the link's
    // io_mutex_ serialises it with the SafetyMonitor's. A lost link is positive evidence (decision 0009 rule 2a).
    Frame probe() {
        const auto link = session_.current();
        if (!link || !link->link_alive()) {
            state_.lose_link();
            throw AlpacaException("Jackery switch link is down", AlpacaError::NotConnected);
        }
        JackeryStatus status;
        try {
            status = link->status(clock_.now());
        } catch (const AlpacaException&) {
            if (!link->link_alive()) state_.lose_link();  // the exchange saw BlueZ report the link gone
            throw;
        }
        // The link refuses a reply without `rb` as a failed exchange, so Battery is always in the frame.
        Frame frame;
        for (int id = 0; id < kGaugeCount; ++id) frame.values[static_cast<std::size_t>(id)] = gauge_value(id, status);
        frame.error_code = status.error_code.value_or(0);
        return frame;
    }

    // PolledState's on_lost (decision 0009 rule 2): a poll unanswered past util::kLinkStalenessBound takes the link
    // down for both devices of the unit. Idempotent when BlueZ already lost it.
    void lose_shared_link() {
        if (const auto link = session_.current()) link->declare_link_lost(detail::no_reply_text());
        session_.note_if_lost();
    }

    util::TaskClock& clock_;
    const int device_number_;
    JackerySwitchSeams seams_;  // test seams, bound in the constructor; empty in production
    std::atomic<bool> connected_{false};
    std::atomic<bool> identified_{false};    // a Connect has identified the unit: the Name carries the model
    std::atomic<bool> clamp_logged_{false};  // one DEBUG line per connect for a reading outside its range
    detail::JackerySessionHolder session_;
    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    util::OperationGeneration state_poll_generation_;
    // Last: destroyed first, joining its poll body while the members it reads are alive.
    util::PolledState<Frame> state_;
};

}  // namespace

std::unique_ptr<SwitchDriver> create_jackery_switch(int device_number, const JackeryConfig& config) {
    return create_jackery_switch(
        device_number, config, [] { return make_bluez_jackery_ble(); }, util::default_task_clock());
}

std::unique_ptr<SwitchDriver> create_jackery_switch(int device_number, const JackeryConfig& config,
                                                    JackeryBleFactory make_ble, util::TaskClock& clock,
                                                    JackeryLinkTiming timing) {
    // The thresholds are checked too (the catalog's one refusal), though the Switch does not use them.
    if (const auto refusal = jackery_config_refusal(config)) throw AlpacaException(*refusal, AlpacaError::InvalidValue);
    // The registry keys the unit by its upper-cased serial; a config built in code is not normalized by the catalog.
    JackeryLinkConfig link{jackery_serial_upper(config.serial_number), std::move(make_ble), timing};
    return std::make_unique<JackerySwitchDriver>(device_number, std::move(link), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<JackerySwitchDriver&>(driver).consume_link_lost_at();
}

void set_poll_paused_for_testing(SwitchDriver& driver, bool paused) {
    dynamic_cast<JackerySwitchDriver&>(driver).set_poll_paused(paused);
}

JackerySwitchSeams& seams_for_testing(SwitchDriver& driver) {
    return dynamic_cast<JackerySwitchDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::jackery
