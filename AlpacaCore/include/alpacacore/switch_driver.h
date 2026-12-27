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

#include <alpacacore/alpacadriver.h>
#include <alpacacore/util/error_handling.h>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore {

/**
 * @brief Pure virtual interface for Alpaca Switch drivers.
 *
 * Follows ASCOM Alpaca Switch API specification.
 * All switch drivers must implement this interface.
 */
class SwitchDriver : public AlpacaDriver {
public:
    virtual ~SwitchDriver() = default;

    /**
     * @brief Platform 7 DeviceState snapshot for Switch devices.
     *
     * Reports the per-switch operational properties (GetSwitchN, GetSwitchValueN,
     * StateChangeCompleteN for every id below MaxSwitch) plus a TimeStamp (a
     * disconnected driver returns the empty list, with no TimeStamp) by
     * calling this device's own public getters — the same ones the GET endpoints
     * use, which is what guarantees the DeviceState↔GET consistency ConformU
     * checks. A getter that throws (NotConnected, or an unwrapped vendor error)
     * causes that id's members to be omitted rather than failing the whole call.
     *
     * Per ascom-contract.instructions.md, DeviceState is intentionally NOT an atomic snapshot (each
     * getter locks separately) and vendors must NOT override this with a
     * single-lock or wrapper-direct per-vendor version: reading through anything
     * but the public getters is exactly what desyncs DeviceState from the GETs.
     */
    std::vector<DeviceState> get_device_state() const override final {
        if (!get_connected()) {
            return {};
        }
        // Read once, before the getters: the age of the served state, so the
        // TimeStamp names when it was measured (decision 0010).
        const auto age = device_state_age();
        std::vector<DeviceState> state;
        int count = 0;
        try {
            count = get_max_switch();
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): no MaxSwitch, no members
            // MaxSwitch itself unavailable -- no operational values can be collected.
        }
        // One allocation for every field (three per id and TimeStamp): GCC 14 -O2 reports -Werror=stringop-overflow
        // in std::variant when the vector grows by push_back (the rotator build, #1668; the filter wheel #1595 and
        // focuser bases already reserve).
        state.reserve(count > 0 ? static_cast<std::size_t>(count) * 3 + 1 : 0);
        for (int id = 0; id < count; ++id) {
            try {
                // Read all three before pushing: the getters acquire the driver
                // mutex independently, so a disconnect racing between them can
                // throw mid-id -- computing first keeps the push all-or-nothing
                // (no orphaned GetSwitchN without its siblings).
                const bool on = get_switch(id);
                const double value = get_switch_value(id);
                const bool complete = get_state_change_complete(id);
                state.push_back({"GetSwitch" + std::to_string(id), on});
                state.push_back({"GetSwitchValue" + std::to_string(id), value});
                state.push_back({"StateChangeComplete" + std::to_string(id), complete});
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): this id's members are omitted
                // Omit this id's members per the DeviceState contract.
            }
        }
        if (!state.empty()) {
            state.push_back(
                {"TimeStamp",
                 age ? device_state_timestamp(std::chrono::system_clock::now() -
                                              std::chrono::duration_cast<std::chrono::system_clock::duration>(*age))
                     : device_state_timestamp()});
        }
        return state;
    }

    // Switch-specific properties

    /**
     * @brief Get the number of switches.
     */
    virtual int get_max_switch() const = 0;

    /**
     * @brief Get whether a switch can be written.
     *
     * @param id Switch ID (0-based)
     */
    virtual bool get_can_write(int id) const = 0;

    /**
     * @brief Get whether a switch can operate asynchronously.
     *
     * @param id Switch ID (0-based)
     */
    virtual bool get_can_async(int id) const = 0;

    /**
     * @brief Get the switch state (boolean).
     *
     * @param id Switch ID (0-based)
     */
    virtual bool get_switch(int id) const = 0;

    /**
     * @brief Set the switch state (boolean).
     *
     * @param id Switch ID (0-based)
     * @param state Switch state
     */
    virtual void set_switch(int id, bool state) = 0;

    /**
     * @brief Set the switch state asynchronously (boolean).
     *
     * @param id Switch ID (0-based)
     * @param state Switch state
     */
    virtual void set_async(int id, bool state) = 0;

    /**
     * @brief Get the switch value.
     *
     * @param id Switch ID (0-based)
     */
    virtual double get_switch_value(int id) const = 0;

    /**
     * @brief Set the switch value.
     *
     * @param id Switch ID (0-based)
     * @param value Switch value
     */
    virtual void set_switch_value(int id, double value) = 0;

    /**
     * @brief Set the switch value asynchronously.
     *
     * @param id Switch ID (0-based)
     * @param value Switch value
     */
    virtual void set_async_value(int id, double value) = 0;

    /**
     * @brief Check whether an asynchronous state change is complete.
     *
     * @param id Switch ID (0-based)
     */
    virtual bool get_state_change_complete(int id) const = 0;

    /**
     * @brief Cancel an in-progress asynchronous state change (ISwitchV3 CancelAsync).
     *
     * The default is the answer of a driver with no asynchronous switch: the id is
     * checked through get_can_async() (InvalidValue), then the connection
     * (NotConnected; some drivers answer CanAsync while disconnected), then
     * NotImplemented, since nothing can be running to cancel (#576). A driver
     * whose switches can be asynchronous overrides it (the remotealpaca proxy
     * forwards it to its upstream).
     *
     * @param id Switch ID (0-based)
     */
    virtual void cancel_async(int id) {
        (void)get_can_async(id);
        if (!get_connected()) {
            throw AlpacaException("Switch is not connected", AlpacaError::NotConnected);
        }
        throw AlpacaException("Switch does not support cancelling an asynchronous operation",
                              AlpacaError::NotImplemented);
    }

    /**
     * @brief Get the switch name.
     *
     * @param id Switch ID (0-based)
     */
    virtual std::string get_switch_name(int id) const = 0;

    /**
     * @brief Set the switch name.
     *
     * @param id Switch ID (0-based)
     * @param name Switch name
     */
    virtual void set_switch_name(int id, const std::string& name) = 0;

    /**
     * @brief Get the switch description.
     *
     * @param id Switch ID (0-based)
     */
    virtual std::string get_switch_description(int id) const = 0;

    /**
     * @brief Get the minimum switch value.
     *
     * @param id Switch ID (0-based)
     */
    virtual double get_min_switch_value(int id) const = 0;

    /**
     * @brief Get the maximum switch value.
     *
     * @param id Switch ID (0-based)
     */
    virtual double get_max_switch_value(int id) const = 0;

    /**
     * @brief Get the switch step size.
     *
     * @param id Switch ID (0-based)
     */
    virtual double get_switch_step(int id) const = 0;

protected:
    /// How old the state get_device_state() serves is, when the driver serves
    /// it from a snapshot (decision 0010): the TimeStamp is then the time the
    /// state was measured. nullopt (the default) stamps the request time.
    virtual std::optional<std::chrono::nanoseconds> device_state_age() const { return std::nullopt; }
};

} // namespace alpacacore
