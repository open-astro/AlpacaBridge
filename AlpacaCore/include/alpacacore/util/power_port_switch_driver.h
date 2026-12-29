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

#pragma once

#include <alpacacore/async_connectable.h>
#include <alpacacore/switch_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/power_port_state_store.h>
#include <alpacacore/version.h>

#include <atomic>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::util {

// The value range of a read-only sensor port (an input voltage, a temperature).
struct PowerPortReadingRange {
    double min = 0.0;
    double max = 0.0;
    double step = 0.01;
};

// One port of a power-port board, as the shared driver serves it.
struct PowerPortProfilePort {
    std::string name;          // the switch name until a client renames it
    std::string description;   // SwitchDescription
    std::string range_error;   // the InvalidValue message for an out-of-range SetSwitchValue
    bool writable = true;      // CanWrite; a read-only port answers writes NotImplemented
    bool has_line = true;      // false for a port with no GPIO line (the iMate pass-through)
    bool pwm_enabled = false;  // 0-100 in steps of 1; otherwise 0-1
    // Set for a read-only sensor port (the SynLink's input voltage and temperatures): its Min/Max/SwitchStep, and the
    // wrapper's get_value() answers a double in that range. Such a port is never writable.
    std::optional<PowerPortReadingRange> reading;
};

// What one board tells the shared driver: plain data, built by the vendor's
// factory from its config. Adding a board means a profile and a port wrapper.
struct PowerPortProfile {
    std::string name;
    std::string description;
    std::string driver_info;
    std::string unique_id_prefix;  // fallback UniqueID = prefix + device number (decision 0018)
    std::string log_category;
    std::string not_connected_message;
    std::string destruction_warning;  // logged before the error when close() throws in the destructor
    std::vector<PowerPortProfilePort> ports;
    PowerOnState power_on_state = PowerOnState::Leave;  // decision 0021
};

// The SwitchDescription mode text the boards share.
inline const char* power_port_mode_text(bool pwm_enabled) { return pwm_enabled ? "PWM 0-100%" : "on/off"; }

// The Switch driver of the GPIO power-port boards that share one behaviour:
// the ASIAIR Pro and Plus CM4, the ASIAIR Plus RK3568, the iMate PowerBox
// (issue #2264) and the ToupTek StellaVita. Wrapper is the board's port wrapper: open(), close(),
// is_open(), port_count(), get_value(index) and set_value(index, int). It is built in place
// from the arguments after the profile, so each factory passes what its
// wrapper's constructor takes. The general rules are in the GPIO section of
// ascom-contract.instructions.md and in decision 0021. A board added from a
// new vendor directory also goes into SHARED_DRIVER_HEADERS in
// scripts/check_docs_drift.py (check 5 fails until it is listed) and
// DELEGATING_FACTORIES in scripts/check_stress_registration.py, or that gate
// misses it.
template <typename Wrapper>
class PowerPortSwitchDriver : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    template <typename... WrapperArgs>
    PowerPortSwitchDriver(int device_number, PowerPortProfile profile, WrapperArgs&&... wrapper_args)
        : AsyncConnectable(profile.log_category),
          device_number_(device_number),
          profile_(std::move(profile)),
          wrapper_(std::forward<WrapperArgs>(wrapper_args)...) {
        // port_count() is read here, before open(): every wrapper takes its port table from the config. A wrapper that
        // learns its ports only when opened would be refused, so it needs its own check instead of this one.
        for (const auto& p : profile_.ports) {
            if (p.reading && p.writable) {
                throw AlpacaException(profile_.name + ": sensor port " + p.name + " must be read-only",
                                      AlpacaError::InvalidValue);
            }
        }
        if (wrapper_.port_count() != profile_.ports.size()) {
            throw AlpacaException(profile_.name + ": the port wrapper has " + std::to_string(wrapper_.port_count()) +
                                      " ports but the profile lists " + std::to_string(profile_.ports.size()),
                                  AlpacaError::InvalidValue);
        }
        switch_names_.reserve(profile_.ports.size());
        for (const auto& p : profile_.ports) {
            switch_names_.emplace_back(p.name);
        }
    }

    ~PowerPortSwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one. MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        try {
            wrapper_.close();
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(profile_.log_category, profile_.destruction_warning + e.what());
        }
    }

    PowerPortSwitchDriver(const PowerPortSwitchDriver&) = delete;
    PowerPortSwitchDriver& operator=(const PowerPortSwitchDriver&) = delete;
    PowerPortSwitchDriver(PowerPortSwitchDriver&&) = delete;
    PowerPortSwitchDriver& operator=(PowerPortSwitchDriver&&) = delete;

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return profile_.name; }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override {
        return profile_.unique_id_prefix + std::to_string(device_number_);
    }

    std::string get_description() const override { return profile_.description; }

    std::string get_driver_info() const override { return profile_.driver_info; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }

    // Lock-free (issue #382): an atomic, so this never waits behind a connect
    // or disconnect and never nests a lock with AsyncConnectable's
    // pending_mutex_. Not the wrapper's is_open(): the lines may be held
    // since the server start without a client connected (decision 0021).
    // A wrapper whose link is lost reads disconnected (decision 0009 rule 3).
    bool get_connected() const override { return connected_.load(std::memory_order_acquire) && !wrapper_link_lost(); }

    // The wrapper's fault text when it has one (decision 0009 rule 5); a board with no link has none.
    std::string get_link_fault() const override {
        if constexpr (requires(const Wrapper& w) {
                          { w.link_fault() } -> std::convertible_to<std::string>;
                      }) {
            return wrapper_.link_fault();
        } else {
            return {};
        }
    }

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
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        // A lost link reads disconnected for a connect, so the client's Connect relinks it; the disconnect gate
        // takes the raw flag, so Connected=false still releases a lost link (decision 0009 rules 3 and 4).
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load(std::memory_order_acquire))) {
            return;
        }
        if (connected && consume_pending_disconnect(get_connected())) {
            return;
        }
        if (connected) {
            if (get_connected()) {
                return;
            }
            // A wrapper whose link was lost (under a client or held since the server start) starts over.
            if (wrapper_.is_open() && wrapper_link_lost()) {
                wrapper_.close();
            }
            // Lines held since the server start (decision 0021) are taken over as they are.
            if (!wrapper_.is_open()) {
                wrapper_.open();
            }
            connected_.store(true, std::memory_order_release);
        } else {
            // A Disconnect with no client connected keeps lines held since the
            // server start: releasing them would drop a PWM duty to full on.
            if (!connected_.load(std::memory_order_acquire)) {
                return;
            }
            connected_.store(false, std::memory_order_release);
            if (wrapper_.is_open()) {
                wrapper_.close();
            }
        }
    }

    void apply_power_on_state(bool new_boot) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (profile_.power_on_state == PowerOnState::Leave || get_connected()) {
            return;
        }
        // A port with no line, or a read-only one, is never written.
        std::vector<PowerOnPort> ports;
        ports.reserve(profile_.ports.size());
        for (const auto& p : profile_.ports) {
            ports.push_back({p.writable && p.has_line, p.pwm_enabled});
        }
        const auto plan =
            plan_power_on(profile_.power_on_state, new_boot, ports, PowerPortStateStore::load(get_unique_id()));
        try {
            for (std::size_t i = 0; i < plan.size(); ++i) {
                if (!plan[i]) {
                    continue;
                }
                // Keep the lines claimed after the start: a released line loses
                // a PWM duty, and the first Connect takes them over.
                if (!wrapper_.is_open()) {
                    wrapper_.open();
                }
                {
                    std::lock_guard<std::mutex> write(write_mutex_);
                    write_port_locked(static_cast<int>(i), *plan[i]);
                }
                ALPACA_LOG_INFO(profile_.log_category,
                                profile_.ports[i].name + " set to " + std::to_string(*plan[i]) + " at server start");
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(profile_.log_category, std::string("Could not apply the power-on state: ") + e.what());
        }
    }

    int get_max_switch() const override { return static_cast<int>(profile_.ports.size()); }

    bool get_can_write(int id) const override {
        validate_id(id);
        return port(id).writable;
    }

    bool get_can_async(int id) const override {
        validate_id(id);
        return false;
    }

    bool get_switch(int id) const override {
        validate_id(id);
        ensure_connected();
        // A value above 0 reads true. A heater or power port is never negative (0-1, or a 0-100 duty); a sensor
        // port at or below 0 (a temperature below freezing) reads false, which ASCOM allows for an analog switch.
        return wrapper_.get_value(static_cast<std::size_t>(id)) > 0;
    }

    void set_switch(int id, bool state) override {
        validate_id(id);
        // "On" is the port's maximum (100 for a PWM port, 1 for a boolean one)
        // and "off" is 0; set_switch_value checks the connection and writability.
        set_switch_value(id, state ? get_max_switch_value_unchecked(id) : 0.0);
    }

    void set_async(int id, bool /*state*/) override {
        validate_id(id);
        ensure_connected();
        ensure_writable(id);
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    double get_switch_value(int id) const override {
        validate_id(id);
        ensure_connected();
        return static_cast<double>(wrapper_.get_value(static_cast<std::size_t>(id)));
    }

    void set_switch_value(int id, double value) override {
        validate_id(id);
        // std::lround on NaN/Inf is undefined behaviour; reject non-finite
        // values from the HTTP API as InvalidValue first. The value checks
        // precede the connection check (ASCOM precedence, issue #2264).
        if (!std::isfinite(value)) {
            throw AlpacaException("Switch value must be a finite number", AlpacaError::InvalidValue);
        }
        if (const auto& reading = port(id).reading) {
            // A sensor port: a value in its range answers NotConnected, then NotImplemented (read-only).
            if (value < reading->min || value > reading->max) {
                throw AlpacaException(port(id).range_error, AlpacaError::InvalidValue);
            }
            ensure_connected();
            ensure_writable(id);
        }
        const long rounded = std::lround(value);
        if (rounded < 0 || rounded > static_cast<long>(get_max_switch_value_unchecked(id))) {
            throw AlpacaException(port(id).range_error, AlpacaError::InvalidValue);
        }
        ensure_connected();
        ensure_writable(id);
        std::lock_guard<std::mutex> write(write_mutex_);
        ensure_connected();  // a Disconnect may have ended the session while this write waited for another one
        write_port_locked(id, static_cast<int>(rounded));
    }

    void set_async_value(int id, double /*value*/) override {
        validate_id(id);
        ensure_connected();
        ensure_writable(id);
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        validate_id(id);
        ensure_connected();
        return true;
    }

    std::string get_switch_name(int id) const override {
        validate_id(id);
        std::lock_guard<std::mutex> lock(name_mutex_);
        return switch_names_[static_cast<std::size_t>(id)];
    }

    void set_switch_name(int id, const std::string& name) override {
        validate_id(id);
        std::lock_guard<std::mutex> lock(name_mutex_);
        switch_names_[static_cast<std::size_t>(id)] = name;
    }

    std::string get_switch_description(int id) const override {
        validate_id(id);
        return port(id).description;
    }

    double get_min_switch_value(int id) const override {
        validate_id(id);
        return port(id).reading ? port(id).reading->min : 0.0;
    }

    double get_max_switch_value(int id) const override {
        validate_id(id);
        return get_max_switch_value_unchecked(id);
    }

    double get_switch_step(int id) const override {
        validate_id(id);
        return port(id).reading ? port(id).reading->step : 1.0;
    }

private:
    const PowerPortProfilePort& port(int id) const { return profile_.ports[static_cast<std::size_t>(id)]; }

    // Sets a port and saves its state as one step, so of two concurrent writes the last one on the port is also the
    // one the wrapper reports and the store keeps. Caller holds write_mutex_.
    void write_port_locked(int id, int value) {
        wrapper_.set_value(static_cast<std::size_t>(id), value);
        save_port_state(id, value);
    }

    // Remembers what a client set, for a start that restores it (decision 0021).
    // A failed save is logged by the store; the port was still set.
    void save_port_state(int id, int value) {
        PowerPortStateStore::save(get_unique_id(), id, value * 100.0 / get_max_switch_value_unchecked(id));
    }

    // Whether the wrapper's link is lost: false for a board whose wrapper has no link (GPIO lines). Lock-free.
    bool wrapper_link_lost() const {
        if constexpr (requires(const Wrapper& w) {
                          { w.link_lost() } -> std::convertible_to<bool>;
                      }) {
            return wrapper_.link_lost();
        } else {
            return false;
        }
    }

    void ensure_connected() const {
        if (!get_connected()) {
            throw AlpacaException(profile_.not_connected_message, AlpacaError::NotConnected);
        }
    }

    void validate_id(int id) const {
        if (id < 0 || id >= static_cast<int>(profile_.ports.size())) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    // A read-only port (the iMate pass-through, or a StellaVita port configured
    // read-only) rejects writes with NotImplemented per the ASCOM Switch spec,
    // after the connection check.
    void ensure_writable(int id) const {
        if (!port(id).writable) {
            throw AlpacaException("Switch " + std::to_string(id) + " is read-only", AlpacaError::NotImplemented);
        }
    }

    // A PWM port is an analog channel [0,100]; a boolean port is [0,1]; a sensor port has its own range.
    double get_max_switch_value_unchecked(int id) const {
        if (port(id).reading) return port(id).reading->max;
        return port(id).pwm_enabled ? 100.0 : 1.0;
    }

    const int device_number_;
    const PowerPortProfile profile_;
    Wrapper wrapper_;

    mutable std::mutex name_mutex_;
    // Guards set_connected() against a concurrent set_connected() only (#528),
    // and against apply_power_on_state().
    std::mutex transition_mutex_;
    // Held across a port write and its save. Taken under transition_mutex_ at the server start; no getter takes it.
    std::mutex write_mutex_;
    std::atomic<bool> connected_{false};
    std::vector<std::string> switch_names_;
};

}  // namespace alpacacore::util
