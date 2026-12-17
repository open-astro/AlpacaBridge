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

// What the ALTO cover motor and the GIOTTO flat panel share: each is one PrimaLuceLab unit on its own USB port with
// its own link (the focuser's PrimaLuceLink is shared with the ARCO and has its own checks). UnitLink is the wire
// half, UnitHolder the driver half. Both are members, not bases (decision 0013 section 5). Private to the ALTO and
// GIOTTO.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "primalucelab_transport.h"

namespace alpacacore::vendor::primalucelab::detail {

// Each kind has its own owner name (decision 0017 rule 4): it is another kind of device to the serial-port registry
// than the focuser and the other unit, so no other scan counts a connected unit's port as one of its own.
inline constexpr TransportNames kAltoNames{"PrimaLuceLab ALTO", "PrimaLuceLab ALTO", "ALTO"};
inline constexpr TransportNames kGiottoNames{"PrimaLuceLab GIOTTO", "PrimaLuceLab GIOTTO", "GIOTTO"};

/// True when @p modname contains @p token (upper case) in any spelling: case, spaces, '_' and '-' do not count.
bool modname_contains(std::string_view modname, std::string_view token);

/// One port's probe: MODNAME under a probe claim for @p owner. True, with @p modname set, when @p is_model takes it.
bool probe_unit_port(const std::string& port_path, const char* owner, bool (*is_model)(std::string_view),
                     std::string& modname);

/// The config of the @p index-th of the @p ports a scan found. NotConnected when it found none, InvalidValue past it.
PrimaLuceConnectionConfig unit_port_by_index(const TransportNames& names, const std::vector<PrimaLucePortInfo>& ports,
                                             int index);

/// The serial link of one unit: the port, the connect handshake, and the link's health. The device's own link adds
/// its status and commands on require().
class UnitLink {
public:
    UnitLink(const TransportNames& names, bool (*is_model)(std::string_view)) : names_(names), is_model_(is_model) {}

    /// Drops any link held, then opens @p config's port and identifies the unit. @p read_mandatory, when set, reads
    /// what the device cannot be driven without, after the model check; what it throws refuses the unit. Nothing is
    /// written to the unit. Throws NotConnected with the operator-facing reason.
    PrimaLuceUnitInfo connect(const PrimaLuceConnectionConfig& config,
                              const std::function<void(Transport&)>& read_mandatory = {});

    void disconnect() { transport_.store(nullptr); }  // the port closes when the last exchange in flight lets go

    bool link_alive() const noexcept {
        const auto t = transport_.load();
        return !t || t->link_alive();
    }

    std::string link_fault() const {
        const auto t = transport_.load();
        return t ? t->link_fault() : std::string();
    }

    /// The open transport, or NotConnected while none is held.
    std::shared_ptr<Transport> require() const;

private:
    std::string optional_text(Transport& t, const char* key, const char* member) const;

    TransportNames names_;
    bool (*is_model_)(std::string_view);
    std::atomic<std::shared_ptr<Transport>> transport_;
};

/**
 * @brief The driver half of one unit: resolve and connect, the identity, the state poll, and the loss of the link.
 *
 * The driver declares it last, so its poll joins before the members the poll body touches. The driver keeps its own
 * set_connected(), its teardown and its lock order (decision 0016): it calls open(), publish(), unpublish() and
 * close() under its transition_mutex_, and takes whatever lock its commands need around unpublish().
 */
template <typename Link, typename Status>
class UnitHolder {
public:
    using Info = decltype(std::declval<Link&>().connect(std::declval<const PrimaLuceConnectionConfig&>()));
    using Reading = typename util::PolledState<Status>::Reading;

    /// @p poll reads one status frame off the link, on the poll thread; a throw is a failed poll.
    UnitHolder(const TransportNames& names, PrimaLuceConnectionConfig config,
               util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock,
               std::function<Status()> poll)
        : names_(names),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          clock_(clock),
          poll_(std::move(poll)),
          state_(
              clock_, state_poll_generation_, {kPollPeriod, kFaultThreshold, 2 * kPollPeriod, names.device},
              [this] { return probe(); },
              // A port the link saw gone is already released; its disconnect() would clear the loss reason
              // link_fault() keeps until the next Connect or Disconnect (decision 0009 rule 5).
              [this] {
                  // Decision 0009 rule 3: first detection wins, so a loss the probe already stamped keeps its time.
                  link_lost_at_.note(clock_.now());
                  if (link_.link_alive()) link_.disconnect();
              }) {}

    Link& link() { return link_; }
    util::PolledState<Status>& state() { return state_; }

    // --- Connect and disconnect: the caller holds its transition_mutex_ ---

    /// Resolves the port, connects the link and reads the first frame. Throws, with the link closed, when any of it
    /// fails. Connected stays false until publish().
    Info open() {
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
        Info info;
        std::string port;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &info, &port](const PrimaLuceConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException(
                        std::string(names_.device) + ": set portPath, or choose auto-detect with an index",
                        AlpacaError::NotConnected);
                }
                try {
                    info = link_.connect(cfg);
                    port = cfg.serial_port;
                } catch (const AlpacaException& e) {
                    // Only a vanished node, or a port another kind of device now holds, re-scans.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            "PrimaLuceLab");
        {
            // Kept across a disconnect, so the Name stays the model once one was read.
            std::lock_guard<std::mutex> lock(identity_mutex_);
            info_ = info;
            port_ = port;
        }
        state_.reset();
        if (!state_.start()) {
            const bool lost = !link_.link_alive();
            close();
            // The poll's own reason, so an ALTO without 12 V says so instead of reading as a dead link (#3601).
            const std::string why = last_poll_error_.empty() ? " did not answer the first status poll"
                                                             : "'s first status poll failed: " + last_poll_error_;
            throw AlpacaException(names_.device + (lost ? " link lost during connect" : why),
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        return info;
    }

    void publish() { connected_.store(true); }
    void unpublish() { connected_.store(false); }

    /// Stops the poll, then drops the frame and the link. No driver state lock held (the poll body takes it).
    void close() {
        state_.stop_and_join();
        state_.reset();
        link_.disconnect();
    }

    // --- Any thread ---

    /// True from publish() to unpublish(), a lost link included. Connected as ASCOM reports it is this and link_up()
    /// (decision 0009).
    const std::atomic<bool>& published() const { return connected_; }
    bool link_up() const { return link_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException(std::string(names_.device) + " not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException(std::string(names_.device) + " link lost; Connect again once the " + names_.noun +
                                      " is back",
                                  AlpacaError::NotConnected);
        }
    }

    /// The polled frame; NotConnected while disconnected or lost, DriverException while faulted.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    std::string link_fault() const {
        if (auto lost = link_.link_fault(); !lost.empty()) return lost;
        if (auto fault = state_.fault(); !fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    /// Decision 0024: the brand and the product until a MODNAME reply has named the model.
    std::string name() const {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        return info_.modname.empty() ? std::string(names_.device) : util::branded_name("PrimaLuceLab", info_.modname);
    }

    /// @p what, then the port and the serial number once known.
    std::string description(std::string what) const {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (!port_.empty()) what += " on " + port_;
        if (!info_.serial.empty()) what += ", SN " + info_.serial;
        return what;
    }

    /// SWVERS.SWAPP read at connect; hidden while disconnected.
    std::optional<std::string> firmware() const {
        if (!connected_.load()) return std::nullopt;
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (info_.firmware.empty()) return std::nullopt;
        return info_.firmware;
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }

private:
    // One or two exchanges a poll, ~30 ms each on the rig.
    static constexpr auto kPollPeriod = std::chrono::milliseconds(500);
    static constexpr int kFaultThreshold = 3;

    Status probe() {
        // An exchange that saw the port gone throws NotConnected and leaves the link's loss verdict set.
        last_poll_error_.clear();
        try {
            return poll_();
        } catch (const std::exception& e) {
            // Every throw on the link is an std::exception; a catch (...) arm would be a line no test can reach.
            last_poll_error_ = e.what();
            if (!link_.link_alive()) {
                link_lost_at_.note(clock_.now());
                state_.lose_link();
            }
            throw;
        }
    }

    TransportNames names_;
    PrimaLuceConnectionConfig config_;
    util::ConnectionResolver<PrimaLuceConnectionConfig> resolver_;
    bool resolved_ = false;  // under the driver's transition_mutex_
    util::TaskClock& clock_;
    std::function<Status()> poll_;
    // Written by probe() only. open() reads it when start() has failed, with no poll thread running.
    std::string last_poll_error_;
    std::atomic<bool> connected_{false};
    Link link_;  // its own state is lock-free or under its own locks

    mutable std::mutex identity_mutex_;  // leaf
    Info info_;
    std::string port_;

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect. Outlives state_'s poll
    util::OperationGeneration state_poll_generation_;
    util::PolledState<Status> state_;
};

/// The by-port factory of @p Driver.
template <typename Driver>
std::unique_ptr<CoverCalibratorDriver> create_unit(int device_number, const std::string& serial_port,
                                                   util::TaskClock& clock) {
    PrimaLuceConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<Driver>(device_number, std::move(config),
                                    util::ConnectionResolver<PrimaLuceConnectionConfig>{}, clock);
}

/// The factory of a @p Driver whose port comes from @p resolver at connect; InvalidValue without one.
template <typename Driver>
std::unique_ptr<CoverCalibratorDriver> create_unit_deferred(
    const TransportNames& names, int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver,
    util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException(std::string(names.device) + ": a connection resolver is required",
                              AlpacaError::InvalidValue);
    }
    return std::make_unique<Driver>(device_number, PrimaLuceConnectionConfig{}, std::move(resolver), clock);
}

}  // namespace alpacacore::vendor::primalucelab::detail
