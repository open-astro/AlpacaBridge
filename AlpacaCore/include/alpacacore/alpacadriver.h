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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/util/error_handling.h>

#include <chrono>
#include <cstdio>
#include <ctime>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore {

/**
 * @brief Base interface for all Alpaca device drivers.
 *
 * All device drivers must implement this interface.
 * This provides the common Alpaca device API.
 */
class AlpacaDriver {
public:
    virtual ~AlpacaDriver() = default;

    // Common Alpaca device properties and methods

    /**
     * @brief Get the device number.
     */
    virtual int get_device_number() const = 0;

    /**
     * @brief Get the device name.
     */
    virtual std::string get_name() const = 0;

    /**
     * @brief Get the device type.
     */
    virtual DeviceType get_device_type() const = 0;

    /**
     * @brief The device's UniqueID, as the management API lists it.
     *
     * Decision 0018: the router assigns the stored ID persisted for this configured
     * device right after it builds the driver (assign_unique_id()). Until then,
     * which in practice means a driver a unit test builds directly, the driver's
     * own fallback_unique_id() answers. Not virtual: no driver builds its ID.
     * The fallback runs outside unique_id_mutex_, so a driver may call this
     * while holding its own mutex and its fallback may take that mutex.
     */
    std::string get_unique_id() const {
        {
            std::lock_guard<std::mutex> lock(unique_id_mutex_);
            if (!assigned_unique_id_.empty()) return assigned_unique_id_;
        }
        return fallback_unique_id();
    }

    /**
     * @brief Assign the stored ID (decision 0018). The router calls this
     * once, after construction and before the driver is registered.
     */
    void assign_unique_id(std::string unique_id) {
        std::lock_guard<std::mutex> lock(unique_id_mutex_);
        assigned_unique_id_ = std::move(unique_id);
    }

    /**
     * @brief Move state saved under the driver-built ID to the assigned ID
     * (decision 0018). The router calls this once, after registration, at the
     * start that gives a stored entry its first GUID: the upgrade. Never at
     * connect and never for a device added later, so a device configured on a
     * reused device number cannot take over what the old one saved under that
     * number. Default: nothing to move.
     */
    virtual void adopt_legacy_state() {}

    /**
     * @brief Put the device's outputs in their power-on state (decision 0021).
     * The router calls this once per server start, after registration, for
     * every configured device: never at connect and never for a device added
     * or edited later, so a client reconnecting or a config edit cannot change
     * a live output. @p new_boot is true on the first start since the machine
     * booted. Default: nothing to do. Implemented by the GPIO power-port
     * switches; must not throw out (log instead).
     */
    virtual void apply_power_on_state(bool new_boot) { (void)new_boot; }

    /**
     * @brief Get the device description.
     */
    virtual std::string get_description() const = 0;

    /**
     * @brief Get the driver info.
     */
    virtual std::string get_driver_info() const = 0;

    /**
     * @brief Get the driver version.
     */
    virtual std::string get_driver_version() const = 0;

    /**
     * @brief Get the device's reported hardware firmware revision, if available.
     *
     * Optional hook surfaced **only** in the AlpacaBridge web UI (the management
     * configureddevices response), never in the ASCOM @c DriverInfo string, so
     * @c DriverInfo stays clean for NINA and other Alpaca clients. This is the
     * **device's own firmware** (e.g. a mount handset version or a camera's
     * on-board firmware) — NOT the vendor SDK/library version, which has its own
     * hook below. Drivers that can read real firmware override this; the default
     * returns @c std::nullopt so nothing is shown. Implementations must be cheap
     * and non-blocking (return a value cached at connect, not a fresh device
     * round-trip) and should return @c std::nullopt when the device is not
     * connected and the value is unknown.
     */
    virtual std::optional<std::string> get_device_firmware() const { return std::nullopt; }

    /**
     * @brief Get the vendor SDK / library version backing this driver, if any.
     *
     * Same web-UI-only contract as get_device_firmware() (never in @c DriverInfo).
     * This is the version of the vendor SDK the driver links against (e.g. the
     * ZWO ASI SDK), reported separately from device firmware because it is a host
     * software version, not a property of the connected hardware. SDK-based
     * drivers (ZWO, QHY, Player One, ...) override this; the default returns
     * @c std::nullopt. Must be cheap and non-blocking.
     */
    virtual std::optional<std::string> get_device_sdk_version() const { return std::nullopt; }

    /**
     * @brief Get the ASCOM interface version.
     */
    virtual int get_interface_version() const = 0;

    /**
     * @brief Get whether the device is connected.
     */
    virtual bool get_connected() const = 0;

    /**
     * @brief Set whether the device is connected.
     */
    virtual void set_connected(bool connected) = 0;

    /**
     * @brief Start an asynchronous connect to the device.
     */
    virtual void connect() { set_connected(true); }

    /**
     * @brief Start an asynchronous disconnect from the device.
     */
    virtual void disconnect() { set_connected(false); }

    /**
     * @brief Get whether the device is currently connecting or disconnecting.
     */
    virtual bool get_connecting() const { return false; }

    /**
     * @brief Why the most recent connect attempt failed, or "" if none stands.
     *
     * Same web-UI / error-message contract as get_device_firmware(): cheap,
     * non-blocking, and never part of an ASCOM property. A driver that mixes in
     * AsyncConnectable forwards this to AsyncConnectable::last_connect_error()
     * with the ALPACA_EXPOSE_CONNECT_ERROR() macro; everything else keeps the
     * default and the router falls back to its generic "Connection failed".
     *
     * This is a virtual on AlpacaDriver rather than something the router
     * reaches by dynamic_cast to AsyncConnectable, because every driver mixes
     * that base in as @c protected (the documented style, which keeps
     * start_connection_task() out of the public API) and a cross-cast only
     * succeeds through a PUBLIC base path -- so the cast would compile,
     * always return nullptr, and silently drop every reason.
     */
    virtual std::string get_last_connect_error() const { return {}; }

    /**
     * @brief The latched link-fault text of a connected device, or "" when the
     *        link is healthy or the driver keeps no latch.
     *
     * Same contract as get_last_connect_error(): cheap, never touches the
     * hardware and never starts an exchange (it reads the latch a driver
     * already keeps, issue #237 / #505). `Connected` stays true while a link is
     * faulted and younger than the staleness bound (decision 0009; a driver
     * that adopted it keeps the last text after the link is lost), so the management listing reports this beside it and
     * the web UI shows a connected-but-silent device as red rather than green.
     */
    virtual std::string get_link_fault() const { return {}; }

    /**
     * @brief The failure GET Connecting raises, or "" when none stands.
     *
     * Issue #776: after a failed Connect() the completion property must report
     * the failure, not plain false, until the client's next Connect or
     * Disconnect, and for AsyncConnectable::kConnectingErrorHold (30 s) at
     * most, so a later client is not turned away by it (#3619). Differs
     * from get_last_connect_error(), which the management API keeps across a
     * Disconnect: this one is reset by every new request, and a failure the
     * client already superseded is never stored. Forwarded by
     * ALPACA_EXPOSE_CONNECT_ERROR(); a driver without AsyncConnectable
     * connects synchronously and reports its failure from Connect() itself.
     */
    virtual std::string get_connecting_error() const { return {}; }

    /**
     * @brief Get the device state snapshot.
     */
    virtual std::vector<DeviceState> get_device_state() const { return {}; }

    // The six ASCOM common members below have the "not implemented" answer as their default (issue #1757). A driver
    // overrides one only to give it real behaviour (a vendor action, a Command* pass-through to its protocol). They
    // are defined here, inline: an out-of-line virtual would become this class's key function and break the
    // per-vendor static-library link. The codes are the ones every copy used: ActionNotImplemented for Action and
    // 0x400 (MethodNotImplemented, the same value as NotImplemented) for Command*.

    /**
     * @brief Get the supported actions. Default: none.
     */
    virtual std::vector<std::string> get_supported_actions() const { return {}; }

    /**
     * @brief Invoke an action. Default: ActionNotImplemented, naming the action.
     *
     * @param action_name Action name
     * @param action_parameters Action parameters (JSON string)
     * @return Action result (JSON string)
     */
    virtual std::string action(std::string_view action_name, std::string_view action_parameters) {
        (void)action_parameters;
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    /**
     * @brief Get whether an action is supported. Default: false.
     */
    virtual bool can_action(std::string_view action_name) const {
        (void)action_name;
        return false;
    }

    /**
     * @brief Get the command blind result. Default: MethodNotImplemented.
     *
     * @param command Command string
     * @param raw Whether to return raw response
     * @return Command result
     */
    virtual std::string command_blind(std::string_view command, bool raw = false) {
        (void)command;
        (void)raw;
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }

    /**
     * @brief Get the command bool result. Default: MethodNotImplemented.
     *
     * @param command Command string
     * @param raw Whether to return raw response
     * @return Command result
     */
    virtual bool command_bool(std::string_view command, bool raw = false) {
        (void)command;
        (void)raw;
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }

    /**
     * @brief Get the command string result. Default: MethodNotImplemented.
     *
     * @param command Command string
     * @param raw Whether to return raw response
     * @return Command result
     */
    virtual std::string command_string(std::string_view command, bool raw = false) {
        (void)command;
        (void)raw;
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }

protected:
    /**
     * @brief The ID a driver reports when no ID was assigned (decision 0018):
     * a driver a unit test builds directly. Production drivers are always
     * assigned one by the router.
     */
    virtual std::string fallback_unique_id() const = 0;

    /**
     * @brief The stored ID the router assigned, or empty when none was. Never calls
     * fallback_unique_id(), so it is safe under the driver's own mutex.
     */
    std::string assigned_unique_id() const {
        std::lock_guard<std::mutex> lock(unique_id_mutex_);
        return assigned_unique_id_;
    }

private:
    mutable std::mutex unique_id_mutex_;
    std::string assigned_unique_id_;
};

/**
 * @brief Current UTC time formatted for a DeviceState "TimeStamp" entry.
 *
 * Returns an ISO 8601 / round-trippable string (YYYY-MM-DDTHH:MM:SS.mmmZ).
 * Every Platform 7 DeviceState response from a connected device includes a
 * TimeStamp recording when the state snapshot was taken; a disconnected device
 * returns the empty list instead, with no TimeStamp. This is the shared helper
 * the device base classes use to produce it. Defined inline so it is available in every translation
 * unit (including the per-vendor static libraries) without a link-order
 * dependency on the core library.
 */
inline std::string device_state_timestamp(std::chrono::system_clock::time_point now) {
    using clock = std::chrono::system_clock;
    const std::time_t secs = clock::to_time_t(now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;

    std::tm utc_tm{};
    gmtime_r(&secs, &utc_tm);

    char date_buf[24];
    std::strftime(date_buf, sizeof(date_buf), "%Y-%m-%dT%H:%M:%S", &utc_tm);

    char out[40];
    std::snprintf(out, sizeof(out), "%s.%03lldZ", date_buf, static_cast<long long>(ms));
    return out;
}

/// The request-time form: the TimeStamp of a state taken now.
inline std::string device_state_timestamp() { return device_state_timestamp(std::chrono::system_clock::now()); }

} // namespace alpacacore
