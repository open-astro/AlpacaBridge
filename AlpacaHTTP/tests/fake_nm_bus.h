// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#pragma once

// A fake NetworkManager on a fake sd-bus, and a fake nl80211, for the WiFi
// manager tests (issue #2898). fake_nm_bus.cpp defines every libsystemd sd-bus
// function wifi_manager.cpp calls, plus socket() for AF_NETLINK, send() and
// if_nametoindex(), so the manager runs unchanged against this model and never
// reaches the host's system bus or the kernel's nl80211. It is the only file in
// test_wifi_manager that defines those symbols; the binary links with
// --as-needed, so libsystemd is not loaded at all (a case checks it).
//
// Rules (decision 0015, testing instructions "Vendor wrappers over a fake C
// library"):
// - The harsher side. A property read must ask for the property's own D-Bus
//   type ("o" read as "s" fails, as in sd-bus); GetSettings never returns a
//   secret; an Update or Add that carries the legacy ipv4.addresses loses its
//   address-data, as in the daemon; an activation never completes by itself (State 40); a refused call
//   sets a heap-allocated error the caller must free, and every message and bus
//   reference must be released (live_*() count them). The nl80211 side answers
//   as the kernel does: a reply, then a separate ACK datagram when the request
//   asked for one, and EPERM for a regulatory change without CAP_NET_ADMIN.
// - Message rules follow libsystemd (checked against libsystemd 259 over a
//   private socketpair connection): a type mismatch is -ENXIO; at the end of an
//   array read, peek and enter return 0, at the end of the message read is
//   -ENXIO; exiting a container with unread items is -EBUSY and stays inside;
//   an empty "ay" leaves the data pointer untouched; an empty variant cannot
//   be closed (-EINVAL).
// - The only signal is Device.StateChanged, sent for every state change the model
//   makes. As in sd-bus (checked against libsystemd 257 on a private bus), it
//   reaches only a connection that matched it when it was sent, waits there
//   through any number of method calls, and runs its callback from
//   sd_bus_process(), one signal a call; a released match gets none that waited.
// - Never blocks: the netlink socket the manager gets is non-blocking, so a
//   withheld answer fails recv() at once with EAGAIN instead of hanging.
// - Single-threaded: one thread uses the fake at a time. The scan cases run the
//   manager on worker threads, whose calls its mutex serializes, and use the
//   fake only while those are parked on the fake clock (a mutex hand-off) or
//   done.
//
// KNOWN PARITY GAPS (prefer closing one to listing it):
// - Activation stops at 50 (CONFIG): no state walk to 100, no secret agent, no
//   IPv4 address appears; a case walks it on with change_state() or sets the end
//   state with activate_on().
// - Turning the radio off only clears WirelessEnabled; NetworkManager would
//   also take the devices down and deactivate their connections.
// - GetSettings lists the legacy ipv4 keys (addresses, routes) only when the test
//   stored them; NetworkManager always adds them beside address-data.
// - Polkit is not modelled apart from what a script() refusal says; NM's
//   connection normalization (defaults it adds) is not modelled: GetSettings
//   returns what was stored, minus secrets.
// - Other signals, D-Bus introspection and nl80211 dumps are not modelled; the
//   nl80211 side knows CTRL_CMD_GETFAMILY, NL80211_CMD_GET_INTERFACE and
//   NL80211_CMD_REQ_SET_REG only.

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

struct sd_bus;

namespace alpacahttp::test {

// One D-Bus value: a single complete type and its payload.
struct DBusValue {
    std::string sig;               // "s", "o", "b", "y", "i", "u", "ay", "a{sv}", "v", "{sv}", "aa{sv}", ...
    std::string contents;          // a container's inner signature: element (a), value (v), key+value ({})
    std::string text;              // s and o, and the bytes of an ay
    std::int64_t number = 0;       // b, y, i, u
    std::vector<DBusValue> items;  // a: the elements (never for ay); {}: key, value; v: the one value

    static DBusValue s(std::string value);
    static DBusValue o(std::string value);
    static DBusValue b(bool value);
    static DBusValue y(std::uint8_t value);
    static DBusValue i(std::int32_t value);
    static DBusValue u(std::uint32_t value);
    static DBusValue bytes(std::string value);  // ay
    static DBusValue variant(DBusValue value);
    static DBusValue array(std::string element_sig, std::vector<DBusValue> elements);
    static DBusValue entry(DBusValue key, DBusValue value);
    // A container opened with sd_bus_message_open_container(type, contents).
    static DBusValue container(char type, std::string contents);
};

// A connection's settings, a{sa{sv}}: section -> key -> value, in order.
using NmSection = std::vector<std::pair<std::string, DBusValue>>;
using NmSettings = std::vector<std::pair<std::string, NmSection>>;

DBusValue to_value(const NmSettings& settings);
NmSettings from_value(const DBusValue& value);
// The value at section.key, or nullptr.
const DBusValue* find_setting(const NmSettings& settings, std::string_view section, std::string_view key);

struct FakeAccessPoint {
    std::string path;
    std::string ssid;
    std::uint32_t frequency = 2437;
    std::uint8_t strength = 50;
    std::uint32_t wpa_flags = 0;
    std::uint32_t rsn_flags = 0;
};

struct FakeDevice {
    std::string path;
    std::string interface;
    std::uint32_t type = 2;    // NM_DEVICE_TYPE_WIFI; 1 is ethernet (no Device.Wireless interface)
    std::uint32_t state = 30;  // NM_DEVICE_STATE_DISCONNECTED
    std::string perm_hw_address;
    std::uint32_t capabilities = 0;
    std::vector<std::string> access_points;  // GetAllAccessPoints, in this order
    std::string active_access_point = "/";
    std::string ip4_config = "/";
    std::string active_connection = "/";
    std::uint32_t scan_requests = 0;
};

struct FakeIp4Config {
    std::string path;
    std::vector<std::pair<std::string, std::uint32_t>> addresses;  // address, prefix
};

struct FakeConnection {
    std::string path;
    NmSettings settings;  // as stored, secrets included
};

struct FakeActiveConnection {
    std::string path;
    std::string connection;
    std::string device;
};

// The kernel's nl80211 as the manager's generic netlink socket sees it.
struct FakeNl80211 {
    struct Interface {
        std::string name;
        unsigned index = 0;
        std::uint32_t iftype = 2;  // NL80211_IFTYPE_STATION; 3 is NL80211_IFTYPE_AP
        bool wireless = true;      // false: GET_INTERFACE answers -ENODEV (a netdev nl80211 does not know)
    };
    struct Request {
        std::uint16_t type = 0;
        std::uint16_t flags = 0;
        std::uint8_t cmd = 0;
        std::uint32_t ifindex = 0;
        std::string text;  // family name or alpha2, without the NUL
    };

    std::vector<Interface> interfaces;  // if_nametoindex answers from this list too
    bool family_present = true;         // false: the lookup answers -ENOENT (no cfg80211)
    bool family_reply_has_id = true;    // false: a family reply without CTRL_ATTR_FAMILY_ID
    std::uint16_t family_id = 0x1c;
    bool cap_net_admin = false;  // the harsher default: REQ_SET_REG answers -EPERM
    std::string regdom = "00";
    bool withhold_next = false;  // the next request gets no answer at all
    bool oversize_next = false;  // the next reply is padded past the manager's 32 KiB buffer
    std::vector<Request> requests;
    int sockets_opened = 0;

    // Netlink sockets the manager opened and has not closed.
    int open_sockets() const;

    // Implementation detail of fake_nm_bus.cpp: the manager's fd -> the fake's end.
    std::map<int, int> peers;
};

class FakeNmBus {
public:
    static constexpr int kPass = 0;

    struct Call {
        std::string op;  // "Get", "Set" or "Call"
        std::string path;
        std::string interface;
        std::string member;
        std::vector<DBusValue> args;
        std::vector<DBusValue> reply;  // what the fake answered, when it answered
    };

    // Clears the model, scripts and ledger. Throws std::logic_error when a bus
    // reference, message, error, signal match or netlink socket is still live (a leak).
    void reset();

    // The model. Tests edit it directly between manager calls.
    bool wireless_enabled = true;
    std::vector<FakeDevice> devices;
    std::vector<FakeAccessPoint> access_points;
    std::vector<FakeIp4Config> ip4_configs;
    std::vector<FakeConnection> connections;
    std::vector<FakeActiveConnection> active;
    FakeNl80211 nl;

    // ActivateConnection replies before the device changes state: the test walks it with change_state().
    bool activation_waits = false;

    // Builders. Returned references are valid until the next add of the same kind.
    FakeDevice& add_device(const std::string& interface, const std::string& mac = "", std::uint32_t capabilities = 0,
                           std::uint32_t type = 2);
    std::string add_access_point(const std::string& device_path, const std::string& ssid, std::uint32_t frequency,
                                 std::uint8_t strength, std::uint32_t wpa_flags = 0, std::uint32_t rsn_flags = 0);
    void set_ip4(const std::string& device_path, std::vector<std::pair<std::string, std::uint32_t>> addresses);
    std::string add_connection(NmSettings settings);  // stored as given, no checks
    // A completed activation (State 100) of a stored connection on a device.
    std::string activate_on(const std::string& connection_path, const std::string& device_path);
    // The device goes to this NMDeviceState for this NMDeviceStateReason, and says so in a StateChanged signal.
    void change_state(const std::string& device_path, std::uint32_t state, std::uint32_t reason = 0);
    // A failed activation: State 120, then the connection is gone and the device is at 30.
    void fail_activation(const std::string& device_path, std::uint32_t reason);

    FakeDevice* device(std::string_view path);
    FakeConnection* connection(std::string_view path);

    // The next calls matching key fail with these negative errnos (kPass answers
    // normally). A key is a C function ("sd_bus_open_system",
    // "sd_bus_message_new_method_call", "socket", "send"), a D-Bus member
    // ("GetSettings"), a property read or write ("Get.Ssid", "Set.WirelessEnabled"),
    // or either at one path ("GetSettings@/org/freedesktop/NetworkManager/Settings/2").
    void script(const std::string& key, std::vector<int> codes);

    std::vector<Call> calls;
    std::size_t count(std::string_view member) const;
    const Call* last(std::string_view member) const;

    // The system bus went away (dbus-daemon restarted). As in sd-bus, an open connection notices it only in its next
    // call (-ECONNRESET, then -ENOTCONN) or sd_bus_process() (checked against libsystemd 257 and a killed dbus-daemon).
    void drop_buses();

    int live_buses() const { return live_buses_; }
    int live_messages() const { return live_messages_; }
    int live_errors() const { return live_errors_; }
    int live_slots() const { return live_slots_; }

    // Implementation detail of fake_nm_bus.cpp.
    int scripted(const std::string& key);
    int live_buses_ = 0;
    std::vector<sd_bus*> buses_;
    int live_messages_ = 0;
    int live_errors_ = 0;
    int live_slots_ = 0;
    int next_id_ = 1;
    std::map<std::string, std::vector<int>> scripts_;
};

// The process-wide fake the sd-bus and netlink definitions answer from.
FakeNmBus& fake_nm_bus();

}  // namespace alpacahttp::test
