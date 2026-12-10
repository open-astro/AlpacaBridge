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

// The Jackery Bluetooth LE seam (decision 0015) over BlueZ (decision 0028). Its one real implementation,
// BluezJackeryBle in jackery_bluez_link.cpp, is the only file that includes <systemd/sd-bus.h>. Tests replace it
// with FakeJackeryBle (AlpacaCore/tests/fake_jackery_ble.h) behind LockedJackeryBle.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace alpacacore::vendor::jackery {

/// One advertisement BlueZ reported on org.bluez.Device1 during THIS discovery (raw bytes; the codec decodes).
struct BleAdvert {
    std::string address;                     // Device1.Address "AA:BB:CC:DD:EE:FF"
    std::uint16_t company_id = 0;            // ManufacturerData a{qv} key: high byte serial[0], low byte app type
    std::vector<std::uint8_t> manufacturer;  // its 'ay': serial[1..14]
    std::vector<std::uint8_t> service_data;  // ServiceData["0000bdee-0000-1000-8000-00805f9b34fb"] 'ay' (14 bytes);
                                             // empty when the advert carried none (the unit's wireless asleep)
};

/// Why a Bluetooth call failed; JackeryLink maps each to a connect refusal, a failed exchange or a loss.
enum class BleFailure : std::uint8_t {
    AdapterUnavailable,  // no bus, no Adapter1, PowerState off / off-blocked / Powered false. Not retried.
    ConnectAborted,      // org.bluez.Error.Failed (le-connection-abort-by-local), InProgress, NotReady, attempt
                         // timeout, ServicesResolved timeout. Retryable inside the client's Connect.
    DeviceRemoved,       // the device object went away (TemporaryTimeout): rescan, then retry
    Protocol,            // EE01 lacks write-without-response, EE02 lacks notify, StartNotify refused
    Timeout,             // a call passed its usec timeout (-ETIMEDOUT / NoReply)
    Gone,                // positive loss evidence (decision 0028 rule 9)
    Cancelled,           // the connect cancel flag was seen
    Bus,                 // any other sd-bus / BlueZ error: error name + message, never key material
};

/// A failed Bluetooth call. The Alpaca code is NotConnected for AdapterUnavailable and Gone, DriverException
/// otherwise; JackeryLink rewrites the operator text where it refuses a Connect. Never carries key material.
class BleError : public AlpacaException {
public:
    BleError(BleFailure failure, const std::string& message)
        : AlpacaException(message, code_for(failure)), failure_(failure) {}

    BleFailure failure() const noexcept { return failure_; }

private:
    static int code_for(BleFailure failure) noexcept {
        return failure == BleFailure::AdapterUnavailable || failure == BleFailure::Gone ? AlpacaError::NotConnected
                                                                                        : AlpacaError::DriverException;
    }

    BleFailure failure_;
};

/// Wire timing (decision 0005 rule 6: steady_clock). Tests pass tiny values; the adapter converts every value to
/// max(1 us, d), so no D-Bus call ever carries libsystemd's '0 = default' timeout (decision 0028 rule 4).
struct BluezTiming {
    std::chrono::milliseconds local_call{2000};        // Get/GetAll/GetManagedObjects/SetDiscoveryFilter/Start|Stop
    std::chrono::milliseconds connect_attempt{20000};  // one Device1.Connect (capped by the caller's deadline)
    std::chrono::milliseconds services_resolved{10000};
    std::chrono::milliseconds start_notify{3000};
    std::chrono::milliseconds write{1000};       // WriteValue type=command (the app's 1 s)
    std::chrono::milliseconds close_call{1000};  // StopNotify / Device1.Disconnect at close
    std::chrono::milliseconds wait_slice{50};    // sd_bus_wait slice; an open's wait checks the cancel flag between
};

/**
 * One Bluetooth LE GATT client session to one Jackery (decision 0015 seam; decision 0028).
 *
 * Owned by exactly one JackeryLink through unique_ptr (decision 0015 rule 3: public virtual destructor). Starts no
 * thread. Called by one thread at a time: the opening connect thread before the link is shared, then only under
 * JackeryLink's I/O lock. read() returning an empty vector MEANS the deadline has passed (a fake that returns empty
 * at once is the harsher side: an instant timeout), so the caller never loops on an empty read.
 */
class JackeryBle {
public:
    virtual ~JackeryBle() = default;

    /// Private bus, adapter check (first Adapter1 under GetManagedObjects), match rules,
    /// SetDiscoveryFilter{Transport: le, DuplicateData: true}, StartDiscovery (InProgress tolerated). Each call is
    /// waited for in wait_slice slices that check *cancel (`cancel` may be null).
    /// Throws BleError{AdapterUnavailable|Bus|Timeout|Cancelled}.
    virtual void start_scan(const std::atomic<bool>* cancel) = 0;

    /// The next advert carrying ManufacturerData and 0xBDEE ServiceData: first the cached advert of any such device
    /// BlueZ already holds connected (a connected unit stops advertising), then each one BlueZ refreshed after
    /// start_scan() (InterfacesAdded, or a Device1 PropertiesChanged followed by GetAll). nullopt at `deadline` or
    /// once *cancel is set (`cancel` may be null).
    virtual std::optional<BleAdvert> next_advert(std::chrono::steady_clock::time_point deadline,
                                                 const std::atomic<bool>* cancel) = 0;

    /// StopDiscovery, best effort.
    virtual void stop_scan() noexcept = 0;

    /// One attempt: Device1.Connect via sd_bus_call_async, waited in wait_slice slices that check *cancel and the
    /// deadline (on either, the call slot is unref'd and Device1.Disconnect aborts the LE create-connection); then
    /// ServicesResolved, EE01/EE02 by UUID under the device path (flags checked), StartNotify on EE02.
    /// Returns EE02's GattCharacteristic1.MTU, or 0 when BlueZ does not report it. The MTU is informational only:
    /// BlueZ may report 23 before the exchange completes while full pages still arrive, so nothing refuses on it.
    /// Throws BleError{ConnectAborted|DeviceRemoved|Protocol|Timeout|Cancelled|Bus|AdapterUnavailable}.
    virtual std::uint16_t connect(const std::string& address, std::chrono::steady_clock::time_point deadline,
                                  const std::atomic<bool>* cancel) = 0;

    /// WriteValue(bytes, {type: command}) on EE01. Throws BleError{Gone|Timeout|Bus}.
    virtual void write(std::span<const std::uint8_t> bytes) = 0;

    /// Processes queued bus messages; returns every EE02 notification received so far (arrival order). With none
    /// queued it waits (sd_bus_wait slices) until at least one arrives or `deadline`; pass a past deadline to drain.
    /// Throws BleError{Gone} once loss evidence was seen (it stays Gone).
    virtual std::vector<std::vector<std::uint8_t>> read(std::chrono::steady_clock::time_point deadline) = 0;

    /// Idempotent best effort: StopNotify, Device1.Disconnect (close_call timeouts, errors ignored), unref the match
    /// slots, sd_bus_close_unref (never the flush variant: sd_bus_flush waits with no timeout).
    virtual void disconnect() noexcept = 0;

protected:
    JackeryBle() = default;
    JackeryBle(const JackeryBle&) = default;
    JackeryBle& operator=(const JackeryBle&) = default;
};

using JackeryBleFactory = std::function<std::unique_ptr<JackeryBle>()>;

/// The BlueZ implementation; touches nothing until start_scan().
std::unique_ptr<JackeryBle> make_bluez_jackery_ble(BluezTiming timing = {});

}  // namespace alpacacore::vendor::jackery
