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

// A fake BlueZ (org.bluez) on a fake libsystemd sd-bus, for the Jackery BlueZ adapter cases (decision 0028 rule 12).
// fake_jackery_bluez_bus.cpp defines every sd_bus_* function jackery_bluez_link.cpp calls, including
// <systemd/sd-bus.h> so a signature drift from libsystemd fails to compile. It is the only file in
// alpacacore_jackery_c_api_tests that defines them; the executable links neither libsystemd nor alpacacore_jackery,
// so a symbol the fake lacks is a link error and no case can reach the host's system bus.
//
// Rules (decision 0015; testing instructions, "Vendor wrappers over a fake C library"):
// - The harsher side. Every call and every sd_bus_wait whose usec is 0 (libsystemd's "default") or above 20 s is
//   recorded in violations() (decision 0028 rule 4; a case's rig CHECKs it empty). A method on a missing object is
//   UnknownObject, as BlueZ answers. A Device1.Connect resolves services only on a LATER wait, never in its own
//   reply. Every bus, message and slot the adapter takes must be released (live_*() count them; reset() throws on a
//   leak), and a slot holds a bus reference, as in libsystemd, so a slot left behind keeps the bus alive.
// - Message rules follow libsystemd (as fake_nm_bus.h checked them against libsystemd 259): a type mismatch is
//   -ENXIO; at the end of an array peek returns 0; exiting a container with unread items is -EBUSY and stays inside;
//   an empty "ay" leaves the data pointer untouched and still reads as 1.
// - Never blocks. sd_bus_wait returns at once: 1 when it moved the next scripted batch (later()) onto the socket or
//   made a delayed call reply ready, else 0. sd_bus_process delivers one queued message per call (1), or returns 0.
// - Single-threaded: the cases call the adapter from the test thread only.
//
// KNOWN PARITY GAPS (prefer closing one to listing it):
// - No bus daemon: AddMatch installs at once and never fails unless scripted; no Hello, no auth, no policy.
// - Signals are delivered in FIFO order of emission; a real daemon interleaves several senders.
// - No MTU exchange: MTU is whatever the case stored (BlueZ may report 23 before the exchange finishes).
// - No TemporaryTimeout: a device object stays until a case removes it.
// - Device1.Connect never fails by itself (no le-connection-abort-by-local); a case scripts each failure.
// - A delayed call reply ignores the call's usec: only the adapter's own deadline and cancel end the wait, which is
//   the harsher side (libsystemd would deliver a NoReply error when the usec passes).

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::test::fake_bluez {

/// One D-Bus value: a single complete type and its payload.
struct DBusValue {
    std::string sig;               // "s", "o", "b", "q", "y", "n", "u", "ay", "as", "a{sv}", "v", "{sv}", ...
    std::string contents;          // a container's inner signature: element (a), value (v), key+value ({})
    std::string text;              // s and o, and the bytes of an ay
    std::int64_t number = 0;       // b, y, n, q, u
    std::vector<DBusValue> items;  // a: the elements (never for ay); {}: key, value; v: the one value

    static DBusValue s(std::string value);
    static DBusValue o(std::string value);
    static DBusValue b(bool value);
    static DBusValue q(std::uint16_t value);
    static DBusValue n(std::int16_t value);
    static DBusValue bytes(std::vector<std::uint8_t> value);    // ay
    static DBusValue strings(std::vector<std::string> values);  // as
    static DBusValue variant(DBusValue value);
    static DBusValue array(std::string element_sig, std::vector<DBusValue> elements);
    static DBusValue entry(DBusValue key, DBusValue value);
    /// a{sv} from (key, value) pairs; each value is wrapped in a variant.
    static DBusValue dict(std::vector<std::pair<std::string, DBusValue>> entries);
    /// A container opened with sd_bus_message_open_container(type, contents).
    static DBusValue container(char type, std::string contents);

    std::vector<std::uint8_t> as_bytes() const;  // an ay's payload
};

using Properties = std::vector<std::pair<std::string, DBusValue>>;

/// One BlueZ object: its path and, per interface, its properties in order.
struct FakeObject {
    std::string path;
    std::vector<std::pair<std::string, Properties>> interfaces;
};

/// How the fake answers one method call instead of its default behaviour.
struct FakeReply {
    std::string error_name;  // empty: success (a default body for the member)
    std::string message;
    int waits = 0;       // the reply becomes ready after this many sd_bus_wait calls
    bool never = false;  // no reply ever arrives (the adapter's deadline or cancel ends the wait)
};

class FakeBluezBus {
public:
    static constexpr int kPass = 0;
    static constexpr const char* kAdapterPath = "/org/bluez/hci0";
    static constexpr const char* kAddress = "AA:BB:CC:DD:EE:FF";
    static constexpr const char* kDevicePath = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF";
    static constexpr const char* kWritePath = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF/service0010/char0011";
    static constexpr const char* kNotifyPath = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF/service0010/char0013";
    static constexpr const char* kHeartbeatPath = "/org/bluez/hci0/dev_AA_BB_CC_DD_EE_FF/service0010/char0015";
    static constexpr std::uint16_t kCompanyId = 0x5401;  // 'T' (serial[0]) and app type 1

    struct Call {
        std::string member;  // a D-Bus member, or "AddMatch" (args[0] is the rule)
        std::string path;
        std::string interface;
        std::vector<DBusValue> args;
        std::uint64_t usec = 0;
    };

    /// Throws std::logic_error when a bus, message or slot is still live (a leak), then clears the model, scripts,
    /// ledger and violations.
    void reset();
    /// The same clearing without the leak check (a rig destructor that already CHECKed the counters).
    void clear();

    // ---- the model (cases edit it directly between adapter calls) ----
    std::vector<FakeObject> objects;
    FakeObject& add_object(const std::string& path);
    FakeObject* object(std::string_view path);
    void remove_object(std::string_view path);
    Properties* interface(std::string_view path, std::string_view iface);
    const DBusValue* property(std::string_view path, std::string_view iface, std::string_view name);
    void set_property(std::string_view path, std::string_view iface, const std::string& name, DBusValue value);

    /// hci0 with Powered and, unless nullopt, PowerState.
    void add_adapter(std::optional<std::string> power_state = "on", bool powered = true);
    /// The synthetic unit (serial TESTJACKERY0001) at kAddress, with ManufacturerData {kCompanyId: "ESTJACKERY0001"},
    /// 14 bytes of 0xBDEE ServiceData, and its GATT layout: EE01 write-without-response, EE02 notify (MTU `mtu`
    /// unless nullopt) and FF01, which the adapter never touches.
    void add_jackery(std::optional<std::uint16_t> mtu = 247);
    /// The Device1 properties add_jackery() stores (Address, ManufacturerData, ServiceData, Connected,
    /// ServicesResolved).
    static Properties jackery_device_properties();

    // ---- signals: now() queues on the socket at once; later() runs at the next sd_bus_wait (one batch per wait) ----
    void later(std::function<void()> batch);
    void properties_changed(const std::string& path, const std::string& iface, Properties changed);
    void interfaces_added(const std::string& path);  // from the stored object
    void interfaces_removed(const std::string& path, std::vector<std::string> ifaces);
    void name_owner_changed(const std::string& name, const std::string& old_owner, const std::string& new_owner);
    /// Any signal, body as given (a malformed one, or one no match takes).
    void signal(const std::string& sender, const std::string& path, const std::string& iface, const std::string& member,
                std::vector<DBusValue> body);
    void notify(const std::vector<std::uint8_t>& bytes);  // a Value PropertiesChanged on EE02

    // ---- behaviour ----
    /// Device1.Connect sets Connected (signal now) and, on the next wait, ServicesResolved (signal).
    bool connect_resolves_services = true;
    /// Runs at each sd_bus_wait before it answers (a case sets a cancel flag here).
    std::function<void()> on_wait;
    /// The next calls of a C function ("sd_bus_open_system", "sd_bus_process", "sd_bus_message_read_basic", ...)
    /// fail with these negative errnos without doing the work; kPass answers normally.
    void script(const std::string& function, std::vector<int> codes);
    /// The next calls of a D-Bus member ("Connect", "GetAll", "WriteValue", ...) answer these instead.
    void script_reply(const std::string& member, std::vector<FakeReply> replies);

    // ---- the ledger ----
    std::vector<Call> calls;
    std::size_t count(std::string_view member) const;
    const Call* last(std::string_view member) const;
    std::vector<std::string> violations;  // calls or waits with a 0 or over-20 s usec
    std::size_t waits = 0;

    int live_buses() const { return live_buses_; }
    int live_messages() const { return live_messages_; }
    int live_slots() const { return live_slots_; }

    // Implementation detail of fake_jackery_bluez_bus.cpp.
    int scripted(const std::string& function);
    std::optional<FakeReply> scripted_reply(const std::string& member);
    int live_buses_ = 0;
    int live_messages_ = 0;
    int live_slots_ = 0;
    std::map<std::string, std::vector<int>> scripts_;
    std::map<std::string, std::vector<FakeReply>> replies_;
};

/// The process-wide fake the sd_bus_* definitions answer from.
FakeBluezBus& fake_bluez_bus();

}  // namespace alpacacore::test::fake_bluez
