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

// Definitions of the sd-bus and netlink calls wifi_manager.cpp makes, answered
// by the model in fake_nm_bus.h (issue #2898). The real headers are included so
// a signature that drifts from libsystemd or glibc fails to compile.

#include "fake_nm_bus.h"

#include <fcntl.h>
#include <linux/genetlink.h>
#include <linux/netlink.h>
#include <linux/nl80211.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <systemd/sd-bus.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

using alpacahttp::test::DBusValue;

struct sd_bus_slot {
    sd_bus* bus;
    std::string path;
    std::string interface;
    std::string member;
    sd_bus_message_handler_t callback;
    void* userdata;
};

struct sd_bus {
    // Dropped: the peer is gone and nothing has noticed yet.
    enum class Link : std::uint8_t { Up, Dropped, Closing, Closed };
    int refs = 1;
    Link link = Link::Up;
    struct Signal {
        std::string path;
        std::string interface;
        std::string member;
        std::vector<DBusValue> body;
    };
    std::vector<sd_bus_slot*> slots;
    std::vector<Signal> waiting;  // matched and not processed yet, oldest first
};

namespace {
template <class Signal>
bool matches(const sd_bus_slot& slot, const Signal& signal) {
    return slot.path == signal.path && slot.interface == signal.interface && slot.member == signal.member;
}
}  // namespace

struct sd_bus_message {
    struct Frame {
        const DBusValue* container;
        std::size_t index;
    };
    int refs = 1;
    bool sealed = false;  // a reply, or a call once sent: readable, no longer writable
    std::string destination;
    std::string path;
    std::string interface;
    std::string member;
    std::vector<DBusValue> body;
    std::vector<DBusValue*> open;  // write side: open containers, innermost last
    std::vector<Frame> read;       // read side: entered containers, innermost last
    std::size_t root_index = 0;
};

namespace alpacahttp::test {

namespace {

constexpr const char* kNmService = "org.freedesktop.NetworkManager";
constexpr const char* kNmPath = "/org/freedesktop/NetworkManager";
constexpr const char* kSettingsPath = "/org/freedesktop/NetworkManager/Settings";
const std::string kNmIface = "org.freedesktop.NetworkManager";
const std::string kDeviceIface = "org.freedesktop.NetworkManager.Device";
const std::string kWirelessIface = "org.freedesktop.NetworkManager.Device.Wireless";
const std::string kApIface = "org.freedesktop.NetworkManager.AccessPoint";
const std::string kSettingsIface = "org.freedesktop.NetworkManager.Settings";
const std::string kConnIface = "org.freedesktop.NetworkManager.Settings.Connection";
const std::string kActiveIface = "org.freedesktop.NetworkManager.Connection.Active";
const std::string kIp4Iface = "org.freedesktop.NetworkManager.IP4Config";

[[noreturn]] void unsupported(const char* what) {
    std::fprintf(stderr, "fake_nm_bus: unsupported by the fake: %s\n", what);
    std::abort();
}

// Length of the complete type starting at sig[at], or 0 when it is malformed.
std::size_t complete_type_length(std::string_view sig, std::size_t at) {
    if (at >= sig.size()) return 0;
    const char c = sig[at];
    if (c == 'a') {
        const auto element = complete_type_length(sig, at + 1);
        return element ? element + 1 : 0;
    }
    if (c == '(' || c == '{') {
        const char close = c == '(' ? ')' : '}';
        std::size_t i = at + 1;
        while (i < sig.size() && sig[i] != close) {
            const auto n = complete_type_length(sig, i);
            if (n == 0) return 0;
            i += n;
        }
        return i < sig.size() ? i - at + 1 : 0;
    }
    return 1;
}

std::vector<std::string> split_types(std::string_view sig) {
    std::vector<std::string> out;
    for (std::size_t at = 0; at < sig.size();) {
        const auto n = complete_type_length(sig, at);
        if (n == 0) unsupported("a malformed signature");
        out.emplace_back(sig.substr(at, n));
        at += n;
    }
    return out;
}

bool is_container(const DBusValue& v) {
    return v.sig[0] == 'a' || v.sig[0] == 'v' || v.sig[0] == '{' || v.sig[0] == '(';
}

char type_of(const DBusValue& v) {
    if (v.sig[0] == '{') return 'e';
    if (v.sig[0] == '(') return 'r';
    return v.sig[0];
}

// ---- errors --------------------------------------------------------------------

int set_error(sd_bus_error* e, const char* name, const std::string& message, int code) {
    if (e && !e->name) {
        e->name = strdup(name);
        e->message = strdup(message.c_str());
        e->_need_free = 1;
        ++fake_nm_bus().live_errors_;
    }
    return code;
}

// What sd-bus answers when a property reply does not hold the asked type.
int type_mismatch(sd_bus_error* e) { return set_error(e, "System.Error.ENXIO", "No such device or address", -ENXIO); }

// ---- message writing -----------------------------------------------------------

bool may_append(const sd_bus_message& m, const std::string& sig) {
    if (m.open.empty()) return sig[0] != '{';
    const DBusValue& c = *m.open.back();
    if (c.sig[0] == 'a') return sig == c.contents;
    if (c.sig[0] == 'v') return c.items.empty() && sig == c.contents;
    const auto parts = split_types(c.contents);  // a dict entry or a struct
    return c.items.size() < parts.size() && sig == parts[c.items.size()];
}

std::vector<DBusValue>& append_target(sd_bus_message& m) { return m.open.empty() ? m.body : m.open.back()->items; }

int append_value(sd_bus_message& m, DBusValue v) {
    if (m.sealed) return -EPERM;
    if (!may_append(m, v.sig)) return -ENXIO;
    append_target(m).push_back(std::move(v));
    return 0;
}

// Basic types, and an a{sv} that must be empty (its count argument is 0): what the manager passes.
int append_from_va(sd_bus_message& m, const char* types, va_list* ap) {
    for (const auto& t : split_types(types ? types : "")) {
        int r = 0;
        if (t == "s" || t == "o") {
            const char* p = va_arg(*ap, const char*);
            if (!p) return -EINVAL;
            r = append_value(m, t == "s" ? DBusValue::s(p) : DBusValue::o(p));
        } else if (t == "b") {
            r = append_value(m, DBusValue::b(va_arg(*ap, int) != 0));
        } else if (t == "i") {
            r = append_value(m, DBusValue::i(va_arg(*ap, std::int32_t)));
        } else if (t == "u") {
            r = append_value(m, DBusValue::u(va_arg(*ap, std::uint32_t)));
        } else if (t == "a{sv}") {
            if (va_arg(*ap, int) != 0) unsupported("a non-empty a{sv} in a varargs call");
            r = append_value(m, DBusValue::array("{sv}", {}));
        } else {
            unsupported("this varargs signature");
        }
        if (r < 0) return r;
    }
    return 1;
}

// ---- message reading -----------------------------------------------------------

const std::vector<DBusValue>& read_items(const sd_bus_message& m) {
    return m.read.empty() ? m.body : m.read.back().container->items;
}

std::size_t& read_index(sd_bus_message& m) { return m.read.empty() ? m.root_index : m.read.back().index; }

const DBusValue* current(sd_bus_message& m) {
    const auto& items = read_items(m);
    const auto i = read_index(m);
    return i < items.size() ? &items[i] : nullptr;
}

// The end of an array reads as 0; the end of anything else is -ENXIO.
int end_code(const sd_bus_message& m) { return !m.read.empty() && m.read.back().container->sig[0] == 'a' ? 0 : -ENXIO; }

int read_basic(sd_bus_message& m, char type, void* out) {
    if (!m.sealed) return -EPERM;
    const DBusValue* v = current(m);
    if (!v) return end_code(m);
    if (v->sig.size() != 1 || v->sig[0] != type) return -ENXIO;
    switch (type) {
        case 's':
        case 'o':
            *static_cast<const char**>(out) = v->text.c_str();
            break;
        case 'b':
            *static_cast<int*>(out) = v->number != 0 ? 1 : 0;
            break;
        case 'i':
            *static_cast<std::int32_t*>(out) = static_cast<std::int32_t>(v->number);
            break;
        case 'u':
            *static_cast<std::uint32_t*>(out) = static_cast<std::uint32_t>(v->number);
            break;
        default:
            unsupported("reading this basic type");
    }
    ++read_index(m);
    return 1;
}

sd_bus_message* new_message() {
    ++fake_nm_bus().live_messages_;
    return new sd_bus_message;
}

sd_bus_message* sealed_reply(std::vector<DBusValue> body) {
    auto* m = new_message();
    m->sealed = true;
    m->body = std::move(body);
    return m;
}

// ---- the NetworkManager model --------------------------------------------------

std::string path_of(const char* base, int id) { return std::string(base) + "/" + std::to_string(id); }

std::string setting_text(const NmSettings& s, std::string_view section, std::string_view key) {
    const DBusValue* v = find_setting(s, section, key);
    return v ? v->text : std::string();
}

NmSection* section_of(NmSettings& s, std::string_view name) {
    for (auto& [section, entries] : s) {
        if (section == name) return &entries;
    }
    return nullptr;
}

void erase_key(NmSettings& s, std::string_view section, std::string_view key) {
    if (NmSection* entries = section_of(s, section)) {
        entries->erase(std::remove_if(entries->begin(), entries->end(), [&](const auto& e) { return e.first == key; }),
                       entries->end());
    }
}

// The daemon prefers the legacy ipv4.addresses: with it in the payload, address-data is ignored.
void prefer_legacy_addresses(NmSettings& s) {
    if (find_setting(s, "ipv4", "addresses")) erase_key(s, "ipv4", "address-data");
}

NmSettings without_secrets(NmSettings s) {
    erase_key(s, "802-11-wireless-security", "psk");
    return s;
}

int fail(sd_bus_error* e, const char* name, const std::string& message, int code = -EIO) {
    return set_error(e, name, message, code);
}

bool args_are(const std::vector<DBusValue>& args, std::initializer_list<const char*> sigs) {
    if (args.size() != sigs.size()) return false;
    std::size_t i = 0;
    for (const char* sig : sigs) {
        if (args[i++].sig != sig) return false;
    }
    return true;
}

int invalid_args(sd_bus_error* e, const std::string& member) {
    return fail(e, "org.freedesktop.DBus.Error.InvalidArgs", "Invalid arguments for " + member, -EINVAL);
}

// NetworkManager's verify step for the settings an Add or an Update carries.
int check_settings(const NmSettings& s, sd_bus_error* e) {
    for (const char* key : {"id", "type"}) {
        const DBusValue* v = find_setting(s, "connection", key);
        if (!v || v->sig != "s" || v->text.empty()) {
            return fail(e, "org.freedesktop.NetworkManager.Settings.Connection.MissingProperty",
                        std::string("connection.") + key + ": property is missing");
        }
    }
    if (setting_text(s, "connection", "type") == "802-11-wireless") {
        const DBusValue* ssid = find_setting(s, "802-11-wireless", "ssid");
        if (!ssid || ssid->sig != "ay" || ssid->text.empty()) {
            return fail(e, "org.freedesktop.NetworkManager.Settings.Connection.MissingProperty",
                        "802-11-wireless.ssid: property is missing");
        }
    }
    return 0;
}

FakeActiveConnection* active_by_path(FakeNmBus& nm, std::string_view path) {
    for (auto& a : nm.active) {
        if (a.path == path) return &a;
    }
    return nullptr;
}

// The end of a connection that did not fail, for this NMDeviceStateReason.
void deactivate(FakeNmBus& nm, const std::string& active_path, std::uint32_t reason) {
    for (auto& d : nm.devices) {
        if (d.active_connection == active_path) {
            nm.change_state(d.path, 110, reason);
            d.active_connection = "/";
            nm.change_state(d.path, 30, reason);
        }
    }
    nm.active.erase(std::remove_if(nm.active.begin(), nm.active.end(),
                                   [&](const FakeActiveConnection& a) { return a.path == active_path; }),
                    nm.active.end());
}

bool hosts_ap(FakeNmBus& nm, const FakeDevice& d) {
    const FakeActiveConnection* a = active_by_path(nm, d.active_connection);
    const FakeConnection* c = a ? nm.connection(a->connection) : nullptr;
    return c && setting_text(c->settings, "802-11-wireless", "mode") == "ap";
}

DBusValue object_paths(const std::vector<std::string>& paths) {
    std::vector<DBusValue> items;
    items.reserve(paths.size());
    for (const auto& p : paths) items.push_back(DBusValue::o(p));
    return DBusValue::array("o", std::move(items));
}

int get_property(FakeNmBus& nm, const std::string& path, const std::string& iface, const std::string& prop,
                 DBusValue& out, sd_bus_error* e) {
    const auto no_such = [&] {
        return fail(e, "org.freedesktop.DBus.Error.InvalidArgs",
                    "No such interface '" + iface + "' or property '" + prop + "'", -EINVAL);
    };
    if (path == kNmPath) {
        if (iface == kNmIface && prop == "WirelessEnabled") {
            out = DBusValue::b(nm.wireless_enabled);
            return 0;
        }
        return no_such();
    }
    if (const FakeDevice* d = nm.device(path)) {
        if (iface == kDeviceIface) {
            if (prop == "DeviceType") {
                out = DBusValue::u(d->type);
            } else if (prop == "Interface") {
                out = DBusValue::s(d->interface);
            } else if (prop == "State") {
                out = DBusValue::u(d->state);
            } else if (prop == "ActiveConnection") {
                out = DBusValue::o(d->active_connection);
            } else if (prop == "Ip4Config") {
                out = DBusValue::o(d->ip4_config);
            } else {
                return no_such();
            }
            return 0;
        }
        if (iface == kWirelessIface && d->type == 2) {
            if (prop == "PermHwAddress") {
                out = DBusValue::s(d->perm_hw_address);
            } else if (prop == "WirelessCapabilities") {
                out = DBusValue::u(d->capabilities);
            } else if (prop == "ActiveAccessPoint") {
                out = DBusValue::o(d->active_access_point);
            } else {
                return no_such();
            }
            return 0;
        }
        return no_such();
    }
    for (const auto& ap : nm.access_points) {
        if (ap.path != path) continue;
        if (iface != kApIface) return no_such();
        if (prop == "Ssid") {
            out = DBusValue::bytes(ap.ssid);
        } else if (prop == "Frequency") {
            out = DBusValue::u(ap.frequency);
        } else if (prop == "Strength") {
            out = DBusValue::y(ap.strength);
        } else if (prop == "WpaFlags") {
            out = DBusValue::u(ap.wpa_flags);
        } else if (prop == "RsnFlags") {
            out = DBusValue::u(ap.rsn_flags);
        } else {
            return no_such();
        }
        return 0;
    }
    if (const FakeActiveConnection* a = active_by_path(nm, path)) {
        const FakeConnection* c = nm.connection(a->connection);
        if (iface != kActiveIface || !c || (prop != "Id" && prop != "Uuid")) return no_such();
        out = DBusValue::s(setting_text(c->settings, "connection", prop == "Id" ? "id" : "uuid"));
        return 0;
    }
    for (const auto& cfg : nm.ip4_configs) {
        if (cfg.path != path) continue;
        if (iface != kIp4Iface || prop != "AddressData") return no_such();
        std::vector<DBusValue> addresses;
        for (const auto& [address, prefix] : cfg.addresses) {
            addresses.push_back(DBusValue::array(
                "{sv}", {DBusValue::entry(DBusValue::s("address"), DBusValue::variant(DBusValue::s(address))),
                         DBusValue::entry(DBusValue::s("prefix"), DBusValue::variant(DBusValue::u(prefix)))}));
        }
        out = DBusValue::array("a{sv}", std::move(addresses));
        return 0;
    }
    return fail(e, "org.freedesktop.DBus.Error.UnknownObject", "Unknown object '" + path + "'.", -EBADR);
}

int set_property(FakeNmBus& nm, const std::string& path, const std::string& iface, const std::string& prop,
                 const DBusValue& value, sd_bus_error* e) {
    if (path == kNmPath && iface == kNmIface && prop == "WirelessEnabled") {
        if (value.sig != "b") return invalid_args(e, prop);
        nm.wireless_enabled = value.number != 0;
        return 0;
    }
    return fail(e, "org.freedesktop.DBus.Error.PropertyReadOnly", "Property '" + prop + "' is not writable", -EPERM);
}

int call_method(FakeNmBus& nm, const std::string& path, const std::string& iface, const std::string& member,
                const std::vector<DBusValue>& args, std::vector<DBusValue>& out, sd_bus_error* e) {
    const auto unknown_method = [&] {
        return fail(e, "org.freedesktop.DBus.Error.UnknownMethod",
                    "Unknown method '" + member + "' or interface '" + iface + "'.", -EBADR);
    };
    if (path == kNmPath) {
        if (iface != kNmIface) return unknown_method();
        if (member == "GetDevices") {
            if (!args.empty()) return invalid_args(e, member);
            std::vector<std::string> paths;
            for (const auto& d : nm.devices) paths.push_back(d.path);
            out.push_back(object_paths(paths));
            return 0;
        }
        if (member == "ActivateConnection") {
            if (!args_are(args, {"o", "o", "o"})) return invalid_args(e, member);
            FakeConnection* c = nm.connection(args[0].text);
            if (!c) {
                return fail(e, "org.freedesktop.NetworkManager.UnknownConnection",
                            "Connection '" + args[0].text + "' is not known");
            }
            FakeDevice* d = nm.device(args[1].text);
            if (!d) return fail(e, "org.freedesktop.NetworkManager.UnknownDevice", "No device found");
            const std::string pinned = setting_text(c->settings, "connection", "interface-name");
            const bool wireless = setting_text(c->settings, "connection", "type") == "802-11-wireless";
            if ((!pinned.empty() && pinned != d->interface) || (wireless && d->type != 2)) {
                return fail(e, "org.freedesktop.NetworkManager.ConnectionNotAvailable",
                            "Connection '" + setting_text(c->settings, "connection", "id") +
                                "' is not available on device " + d->interface);
            }
            if (nm.activation_waits) {
                out.push_back(DBusValue::o(path_of("/org/freedesktop/NetworkManager/ActiveConnection", nm.next_id_++)));
                return 0;
            }
            // An activation at need-auth gets its stored passphrase and prepares again, here just before it is
            // replaced.
            if (d->state == 60) nm.change_state(d->path, 40);
            for (const auto& a : std::vector<FakeActiveConnection>(nm.active)) {
                if (a.connection == c->path || a.device == d->path) deactivate(nm, a.path, 60);  // NEW_ACTIVATION
            }
            const std::string active_path = path_of("/org/freedesktop/NetworkManager/ActiveConnection", nm.next_id_++);
            nm.active.push_back({active_path, c->path, d->path});
            d->active_connection = active_path;
            nm.change_state(d->path, 40);  // PREPARE, and CONFIG at once: activation never completes by itself
            nm.change_state(d->path, 50);
            out.push_back(DBusValue::o(active_path));
            return 0;
        }
        if (member == "DeactivateConnection") {
            if (!args_are(args, {"o"})) return invalid_args(e, member);
            if (!active_by_path(nm, args[0].text)) {
                return fail(e, "org.freedesktop.NetworkManager.ConnectionNotActive", "The connection was not active.");
            }
            deactivate(nm, args[0].text, 39);  // USER_REQUESTED
            return 0;
        }
        return unknown_method();
    }
    if (path == kSettingsPath) {
        if (iface != kSettingsIface) return unknown_method();
        if (member == "ListConnections") {
            if (!args.empty()) return invalid_args(e, member);
            std::vector<std::string> paths;
            for (const auto& c : nm.connections) paths.push_back(c.path);
            out.push_back(object_paths(paths));
            return 0;
        }
        if (member == "AddConnection") {
            if (!args_are(args, {"a{sa{sv}}"})) return invalid_args(e, member);
            NmSettings s = from_value(args[0]);
            if (const int r = check_settings(s, e); r < 0) return r;
            prefer_legacy_addresses(s);
            std::string uuid = setting_text(s, "connection", "uuid");
            if (uuid.empty()) {
                uuid = "fake-uuid-" + std::to_string(nm.next_id_++);
                section_of(s, "connection")->emplace_back("uuid", DBusValue::s(uuid));
            }
            for (const auto& c : nm.connections) {
                if (setting_text(c.settings, "connection", "uuid") == uuid) {
                    return fail(e, "org.freedesktop.NetworkManager.Settings.UuidExists",
                                "A connection with UUID '" + uuid + "' already exists");
                }
            }
            out.push_back(DBusValue::o(nm.add_connection(std::move(s))));
            return 0;
        }
        return unknown_method();
    }
    if (FakeDevice* d = nm.device(path)) {
        if (iface != kWirelessIface || d->type != 2) return unknown_method();
        if (member == "GetAllAccessPoints") {
            if (!args.empty()) return invalid_args(e, member);
            out.push_back(object_paths(d->access_points));
            return 0;
        }
        if (member == "RequestScan") {
            if (!args_are(args, {"a{sv}"})) return invalid_args(e, member);
            if (!nm.wireless_enabled) {
                return fail(e, "org.freedesktop.NetworkManager.Device.NotAllowed",
                            "Scanning not allowed while unavailable");
            }
            if (hosts_ap(nm, *d)) {
                return fail(e, "org.freedesktop.NetworkManager.Device.NotAllowed",
                            "Scanning not allowed while in AP mode");
            }
            ++d->scan_requests;
            return 0;
        }
        return unknown_method();
    }
    if (FakeConnection* c = nm.connection(path)) {
        if (iface != kConnIface) return unknown_method();
        if (member == "GetSettings") {
            if (!args.empty()) return invalid_args(e, member);
            out.push_back(to_value(without_secrets(c->settings)));
            return 0;
        }
        if (member == "Update") {
            if (!args_are(args, {"a{sa{sv}}"})) return invalid_args(e, member);
            NmSettings s = from_value(args[0]);
            if (const int r = check_settings(s, e); r < 0) return r;
            prefer_legacy_addresses(s);
            const std::string stored_uuid = setting_text(c->settings, "connection", "uuid");
            const std::string uuid = setting_text(s, "connection", "uuid");
            if (!uuid.empty() && uuid != stored_uuid) {
                return fail(e, "org.freedesktop.NetworkManager.Settings.Connection.InvalidProperty",
                            "connection.uuid: the UUID cannot be changed");
            }
            if (uuid.empty()) section_of(s, "connection")->emplace_back("uuid", DBusValue::s(stored_uuid));
            // A secret the payload leaves out stays stored when its section is still there.
            const DBusValue* stored_psk = find_setting(c->settings, "802-11-wireless-security", "psk");
            NmSection* security = section_of(s, "802-11-wireless-security");
            if (stored_psk && security && !find_setting(s, "802-11-wireless-security", "psk")) {
                security->emplace_back("psk", *stored_psk);
            }
            c->settings = std::move(s);
            return 0;
        }
        if (member == "Delete") {
            if (!args.empty()) return invalid_args(e, member);
            for (const auto& a : std::vector<FakeActiveConnection>(nm.active)) {
                if (a.connection == c->path) deactivate(nm, a.path, 38);  // CONNECTION_REMOVED
            }
            const std::string gone = c->path;
            nm.connections.erase(std::remove_if(nm.connections.begin(), nm.connections.end(),
                                                [&](const FakeConnection& x) { return x.path == gone; }),
                                 nm.connections.end());
            return 0;
        }
        return unknown_method();
    }
    return fail(e, "org.freedesktop.DBus.Error.UnknownObject", "Unknown object '" + path + "'.", -EBADR);
}

// One bus operation: the connection, ledger, script, destination, then the model.
int dispatch(sd_bus* bus, sd_bus_error* e, const char* op, const char* dest, const char* path, const char* iface,
             const char* member, std::vector<DBusValue> args, std::vector<DBusValue>& out) {
    auto& nm = fake_nm_bus();
    if (e && e->name) return -EINVAL;  // sd-bus refuses an error that is already set
    if (!path || !iface || !member) return -EINVAL;
    if (bus->link == sd_bus::Link::Dropped) {
        bus->link = sd_bus::Link::Closing;
        return -ECONNRESET;
    }
    if (bus->link != sd_bus::Link::Up) return -ENOTCONN;
    nm.calls.push_back({op, path, iface, member, args});
    const std::string key = std::string(op) == "Call" ? std::string(member) : std::string(op) + "." + member;
    for (const std::string& k : {key + "@" + path, key}) {
        if (const int code = nm.scripted(k); code != FakeNmBus::kPass) {
            return fail(e, "org.freedesktop.DBus.Error.Failed", "scripted failure: " + k, code);
        }
    }
    if (!dest || std::string(dest) != kNmService) {
        return fail(e, "org.freedesktop.DBus.Error.ServiceUnknown", "The name is not activatable", -EHOSTUNREACH);
    }
    const std::size_t entry = nm.calls.size() - 1;
    int r = 0;
    if (std::string(op) == "Get") {
        DBusValue value;
        r = get_property(nm, path, iface, member, value, e);
        if (r == 0) out.push_back(std::move(value));
    } else if (std::string(op) == "Set") {
        r = set_property(nm, path, iface, member, args.at(0), e);
    } else {
        r = call_method(nm, path, iface, member, args, out, e);
    }
    if (r == 0) nm.calls[entry].reply = out;
    return r;
}

int get(sd_bus* bus, sd_bus_error* e, const char* dest, const char* path, const char* iface, const char* member,
        DBusValue& value) {
    std::vector<DBusValue> out;
    const int r = dispatch(bus, e, "Get", dest, path, iface, member, {}, out);
    if (r < 0) return r;
    value = std::move(out.at(0));
    return 0;
}

// ---- nl80211 -------------------------------------------------------------------

void put_bytes(std::vector<char>& buffer, const void* data, std::size_t size) {
    const auto* p = static_cast<const char*>(data);
    buffer.insert(buffer.end(), p, p + size);
}

void put_attr(std::vector<char>& buffer, std::uint16_t type, const void* data, std::size_t size) {
    nlattr attr{};
    attr.nla_len = static_cast<std::uint16_t>(NLA_HDRLEN + size);
    attr.nla_type = type;
    put_bytes(buffer, &attr, sizeof attr);
    put_bytes(buffer, data, size);
    buffer.resize(buffer.size() + (NLA_ALIGN(size) - size), 0);
}

template <class T>
void put_attr(std::vector<char>& buffer, std::uint16_t type, T value) {
    put_attr(buffer, type, &value, sizeof value);
}

std::vector<char> genl_reply(std::uint16_t type, const nlmsghdr& request, std::uint8_t cmd,
                             const std::vector<char>& attrs) {
    nlmsghdr header{};
    header.nlmsg_len = static_cast<std::uint32_t>(NLMSG_LENGTH(GENL_HDRLEN + attrs.size()));
    header.nlmsg_type = type;
    header.nlmsg_seq = request.nlmsg_seq;
    genlmsghdr genl{};
    genl.cmd = cmd;
    genl.version = 1;
    std::vector<char> out;
    put_bytes(out, &header, sizeof header);
    put_bytes(out, &genl, sizeof genl);
    put_bytes(out, attrs.data(), attrs.size());
    out.resize(NLMSG_ALIGN(out.size()), 0);
    return out;
}

// NLMSG_ERROR: the ACK when error is 0.
std::vector<char> error_reply(const nlmsghdr& request, int error) {
    nlmsghdr header{};
    header.nlmsg_len = static_cast<std::uint32_t>(NLMSG_LENGTH(sizeof(nlmsgerr)));
    header.nlmsg_type = NLMSG_ERROR;
    header.nlmsg_seq = request.nlmsg_seq;
    nlmsgerr body{};
    body.error = error;
    body.msg = request;
    std::vector<char> out;
    put_bytes(out, &header, sizeof header);
    put_bytes(out, &body, sizeof body);
    return out;
}

// The kernel's side of one request: its answer datagrams, written to the fake's end.
void answer(FakeNl80211& nl, int peer, const char* data, std::size_t size) {
    if (size < NLMSG_HDRLEN + GENL_HDRLEN) unsupported("a netlink request shorter than its headers");
    nlmsghdr request{};
    std::memcpy(&request, data, sizeof request);
    genlmsghdr genl{};
    std::memcpy(&genl, data + NLMSG_HDRLEN, sizeof genl);
    FakeNl80211::Request seen{request.nlmsg_type, request.nlmsg_flags, genl.cmd, 0, {}};
    const std::size_t end = std::min<std::size_t>(size, request.nlmsg_len);
    for (std::size_t at = NLMSG_HDRLEN + GENL_HDRLEN; at + NLA_HDRLEN <= end;) {
        nlattr attr{};
        std::memcpy(&attr, data + at, sizeof attr);
        if (attr.nla_len < NLA_HDRLEN || at + attr.nla_len > end) break;
        const char* payload = data + at + NLA_HDRLEN;
        const std::size_t length = attr.nla_len - NLA_HDRLEN;
        const auto type = static_cast<std::uint16_t>(attr.nla_type & NLA_TYPE_MASK);
        if (type == NL80211_ATTR_IFINDEX && length == sizeof(std::uint32_t) && request.nlmsg_type != GENL_ID_CTRL) {
            std::memcpy(&seen.ifindex, payload, sizeof seen.ifindex);
        } else {
            seen.text.assign(payload, strnlen(payload, length));
        }
        at += NLA_ALIGN(attr.nla_len);
    }
    nl.requests.push_back(seen);
    if (nl.withhold_next) {
        nl.withhold_next = false;
        return;
    }
    std::vector<std::vector<char>> datagrams;
    int error = 0;
    if (request.nlmsg_type == GENL_ID_CTRL && genl.cmd == CTRL_CMD_GETFAMILY) {
        if (!nl.family_present || seen.text != "nl80211") {
            error = -ENOENT;
        } else {
            std::vector<char> attrs;
            put_attr(attrs, CTRL_ATTR_FAMILY_NAME, "nl80211", sizeof "nl80211");
            if (nl.family_reply_has_id) put_attr(attrs, CTRL_ATTR_FAMILY_ID, nl.family_id);
            put_attr(attrs, CTRL_ATTR_VERSION, std::uint32_t{1});
            put_attr(attrs, CTRL_ATTR_HDRSIZE, std::uint32_t{0});
            put_attr(attrs, CTRL_ATTR_MAXATTR, std::uint32_t{NL80211_ATTR_MAX});
            if (nl.oversize_next) {
                const std::vector<char> filler(40000, 0);
                put_attr(attrs, CTRL_ATTR_OPS, filler.data(), filler.size());
                nl.oversize_next = false;
            }
            datagrams.push_back(genl_reply(GENL_ID_CTRL, request, CTRL_CMD_NEWFAMILY, attrs));
        }
    } else if (nl.family_present && request.nlmsg_type == nl.family_id && genl.cmd == NL80211_CMD_GET_INTERFACE) {
        const auto it = std::find_if(nl.interfaces.begin(), nl.interfaces.end(),
                                     [&](const auto& i) { return i.index == seen.ifindex && i.wireless; });
        if (it == nl.interfaces.end()) {
            error = -ENODEV;
        } else {
            std::vector<char> attrs;
            put_attr(attrs, NL80211_ATTR_IFINDEX, std::uint32_t{it->index});
            put_attr(attrs, NL80211_ATTR_IFNAME, it->name.c_str(), it->name.size() + 1);
            put_attr(attrs, NL80211_ATTR_IFTYPE, std::uint32_t{it->iftype});
            put_attr(attrs, NL80211_ATTR_WIPHY, std::uint32_t{0});
            datagrams.push_back(genl_reply(nl.family_id, request, NL80211_CMD_NEW_INTERFACE, attrs));
        }
    } else if (nl.family_present && request.nlmsg_type == nl.family_id && genl.cmd == NL80211_CMD_REQ_SET_REG) {
        if (!nl.cap_net_admin) {
            error = -EPERM;
        } else if (seen.text.size() != 2) {
            error = -EINVAL;
        } else {
            nl.regdom = seen.text;
        }
    } else {
        error = -EOPNOTSUPP;
    }
    if (error != 0) {
        datagrams.assign(1, error_reply(request, error));  // an error is always answered, and is the ACK
    } else if ((request.nlmsg_flags & NLM_F_ACK) != 0) {
        datagrams.push_back(error_reply(request, 0));  // a separate datagram after the reply, as the kernel sends it
    }
    for (const auto& d : datagrams) {
        if (syscall(SYS_sendto, peer, d.data(), d.size(), MSG_NOSIGNAL, nullptr, 0) < 0) {
            unsupported("an answer the socketpair would not take");
        }
    }
}

bool hung_up(int peer) {
    pollfd p{peer, POLLIN, 0};
    return poll(&p, 1, 0) > 0 && (p.revents & POLLHUP) != 0;
}

}  // namespace

// ---- DBusValue -----------------------------------------------------------------

DBusValue DBusValue::s(std::string value) {
    DBusValue v;
    v.sig = "s";
    v.text = std::move(value);
    return v;
}

DBusValue DBusValue::o(std::string value) {
    DBusValue v;
    v.sig = "o";
    v.text = std::move(value);
    return v;
}

DBusValue DBusValue::b(bool value) {
    DBusValue v;
    v.sig = "b";
    v.number = value ? 1 : 0;
    return v;
}

DBusValue DBusValue::y(std::uint8_t value) {
    DBusValue v;
    v.sig = "y";
    v.number = value;
    return v;
}

DBusValue DBusValue::i(std::int32_t value) {
    DBusValue v;
    v.sig = "i";
    v.number = value;
    return v;
}

DBusValue DBusValue::u(std::uint32_t value) {
    DBusValue v;
    v.sig = "u";
    v.number = value;
    return v;
}

DBusValue DBusValue::bytes(std::string value) {
    DBusValue v;
    v.sig = "ay";
    v.contents = "y";
    v.text = std::move(value);
    return v;
}

DBusValue DBusValue::variant(DBusValue value) {
    DBusValue v;
    v.sig = "v";
    v.contents = value.sig;
    v.items.push_back(std::move(value));
    return v;
}

DBusValue DBusValue::array(std::string element_sig, std::vector<DBusValue> elements) {
    DBusValue v;
    v.sig = "a" + element_sig;
    v.contents = std::move(element_sig);
    v.items = std::move(elements);
    return v;
}

DBusValue DBusValue::entry(DBusValue key, DBusValue value) {
    DBusValue v;
    v.contents = key.sig + value.sig;
    v.sig = "{" + v.contents + "}";
    v.items.push_back(std::move(key));
    v.items.push_back(std::move(value));
    return v;
}

DBusValue DBusValue::container(char type, std::string contents) {
    DBusValue v;
    if (type == 'a') {
        v.sig = "a" + contents;
    } else if (type == 'v') {
        v.sig = "v";
    } else if (type == 'e') {
        v.sig = "{" + contents + "}";
    } else if (type == 'r') {
        v.sig = "(" + contents + ")";
    } else {
        unsupported("this container type");
    }
    v.contents = std::move(contents);
    return v;
}

DBusValue to_value(const NmSettings& settings) {
    std::vector<DBusValue> sections;
    for (const auto& [name, entries] : settings) {
        std::vector<DBusValue> pairs;
        for (const auto& [key, value] : entries) {
            pairs.push_back(DBusValue::entry(DBusValue::s(key), DBusValue::variant(value)));
        }
        sections.push_back(DBusValue::entry(DBusValue::s(name), DBusValue::array("{sv}", std::move(pairs))));
    }
    return DBusValue::array("{sa{sv}}", std::move(sections));
}

NmSettings from_value(const DBusValue& value) {
    NmSettings out;
    for (const auto& section : value.items) {
        NmSection entries;
        for (const auto& pair : section.items[1].items)
            entries.emplace_back(pair.items[0].text, pair.items[1].items[0]);
        out.emplace_back(section.items[0].text, std::move(entries));
    }
    return out;
}

const DBusValue* find_setting(const NmSettings& settings, std::string_view section, std::string_view key) {
    for (const auto& [name, entries] : settings) {
        if (name != section) continue;
        for (const auto& [k, v] : entries) {
            if (k == key) return &v;
        }
    }
    return nullptr;
}

// ---- FakeNl80211 / FakeNmBus ---------------------------------------------------

int FakeNl80211::open_sockets() const {
    return static_cast<int>(
        std::count_if(peers.begin(), peers.end(), [](const auto& p) { return !hung_up(p.second); }));
}

void FakeNmBus::reset() {
    std::string leaks;
    if (live_buses_ != 0) leaks += " bus";
    if (live_messages_ != 0) leaks += " message";
    if (live_errors_ != 0) leaks += " error";
    if (live_slots_ != 0) leaks += " slot";
    if (nl.open_sockets() != 0) leaks += " netlink-socket";
    for (const auto& [fd, peer] : nl.peers) close(peer);
    *this = FakeNmBus{};
    if (!leaks.empty()) throw std::logic_error("FakeNmBus::reset: still live:" + leaks);
}

FakeDevice& FakeNmBus::add_device(const std::string& interface, const std::string& mac, std::uint32_t capabilities,
                                  std::uint32_t type) {
    FakeDevice d;
    d.path = path_of("/org/freedesktop/NetworkManager/Devices", next_id_++);
    d.interface = interface;
    d.perm_hw_address = mac;
    d.capabilities = capabilities;
    d.type = type;
    devices.push_back(std::move(d));
    return devices.back();
}

std::string FakeNmBus::add_access_point(const std::string& device_path, const std::string& ssid,
                                        std::uint32_t frequency, std::uint8_t strength, std::uint32_t wpa_flags,
                                        std::uint32_t rsn_flags) {
    const std::string path = path_of("/org/freedesktop/NetworkManager/AccessPoint", next_id_++);
    access_points.push_back({path, ssid, frequency, strength, wpa_flags, rsn_flags});
    device(device_path)->access_points.push_back(path);
    return path;
}

void FakeNmBus::set_ip4(const std::string& device_path, std::vector<std::pair<std::string, std::uint32_t>> addresses) {
    const std::string path = path_of("/org/freedesktop/NetworkManager/IP4Config", next_id_++);
    ip4_configs.push_back({path, std::move(addresses)});
    device(device_path)->ip4_config = path;
}

std::string FakeNmBus::add_connection(NmSettings settings) {
    const std::string path = path_of(kSettingsPath, next_id_++);
    connections.push_back({path, std::move(settings)});
    return path;
}

std::string FakeNmBus::activate_on(const std::string& connection_path, const std::string& device_path) {
    const std::string path = path_of("/org/freedesktop/NetworkManager/ActiveConnection", next_id_++);
    active.push_back({path, connection_path, device_path});
    FakeDevice* d = device(device_path);
    d->active_connection = path;
    change_state(device_path, 40);
    change_state(device_path, 100);
    return path;
}

void FakeNmBus::change_state(const std::string& device_path, std::uint32_t state, std::uint32_t reason) {
    FakeDevice* d = device(device_path);
    const sd_bus::Signal signal{
        device_path, kDeviceIface, "StateChanged", {DBusValue::u(state), DBusValue::u(d->state), DBusValue::u(reason)}};
    d->state = state;
    for (sd_bus* bus : buses_) {
        const bool matched = std::any_of(bus->slots.begin(), bus->slots.end(),
                                         [&](const sd_bus_slot* slot) { return matches(*slot, signal); });
        if (bus->link == sd_bus::Link::Up && matched) bus->waiting.push_back(signal);
    }
}

void FakeNmBus::fail_activation(const std::string& device_path, std::uint32_t reason) {
    change_state(device_path, 120, reason);
    std::erase_if(active, [&](const FakeActiveConnection& a) { return a.device == device_path; });
    device(device_path)->active_connection = "/";
    change_state(device_path, 30);
}

FakeDevice* FakeNmBus::device(std::string_view path) {
    for (auto& d : devices) {
        if (d.path == path) return &d;
    }
    return nullptr;
}

FakeConnection* FakeNmBus::connection(std::string_view path) {
    for (auto& c : connections) {
        if (c.path == path) return &c;
    }
    return nullptr;
}

void FakeNmBus::script(const std::string& key, std::vector<int> codes) {
    auto& queue = scripts_[key];
    queue.insert(queue.end(), codes.begin(), codes.end());
}

int FakeNmBus::scripted(const std::string& key) {
    const auto it = scripts_.find(key);
    if (it == scripts_.end() || it->second.empty()) return kPass;
    const int code = it->second.front();
    it->second.erase(it->second.begin());
    return code;
}

std::size_t FakeNmBus::count(std::string_view member) const {
    return static_cast<std::size_t>(
        std::count_if(calls.begin(), calls.end(), [&](const Call& c) { return c.member == member; }));
}

const FakeNmBus::Call* FakeNmBus::last(std::string_view member) const {
    for (auto it = calls.rbegin(); it != calls.rend(); ++it) {
        if (it->member == member) return &*it;
    }
    return nullptr;
}

void FakeNmBus::drop_buses() {
    for (sd_bus* bus : buses_) {
        if (bus->link == sd_bus::Link::Up) bus->link = sd_bus::Link::Dropped;
    }
}

FakeNmBus& fake_nm_bus() {
    static FakeNmBus bus;
    return bus;
}

}  // namespace alpacahttp::test

// ---- the C functions ---------------------------------------------------------------

using alpacahttp::test::fake_nm_bus;
using alpacahttp::test::FakeNmBus;

extern "C" {

int sd_bus_open_system(sd_bus** ret) {
    auto& nm = fake_nm_bus();
    if (const int code = nm.scripted("sd_bus_open_system"); code != FakeNmBus::kPass) return code;
    *ret = new sd_bus;
    nm.buses_.push_back(*ret);
    ++nm.live_buses_;
    return 0;
}

int sd_bus_is_open(sd_bus* bus) {
    if (!bus) return -EINVAL;
    return bus->link == sd_bus::Link::Up || bus->link == sd_bus::Link::Dropped ? 1 : 0;
}

int sd_bus_process(sd_bus* bus, sd_bus_message** /*ret*/) {
    if (!bus) return -EINVAL;
    switch (bus->link) {
        case sd_bus::Link::Dropped:
            bus->link = sd_bus::Link::Closing;
            return 1;
        case sd_bus::Link::Closing:
            bus->link = sd_bus::Link::Closed;
            return 1;
        case sd_bus::Link::Closed:
            return -ECONNRESET;
        case sd_bus::Link::Up:
            break;
    }
    if (bus->waiting.empty()) return 0;
    const sd_bus::Signal signal = std::move(bus->waiting.front());
    bus->waiting.erase(bus->waiting.begin());
    for (const sd_bus_slot* slot : std::vector<sd_bus_slot*>(bus->slots)) {
        if (!matches(*slot, signal)) continue;
        sd_bus_message* m = alpacahttp::test::sealed_reply(signal.body);
        slot->callback(m, slot->userdata, nullptr);
        sd_bus_message_unref(m);
    }
    return 1;
}

int sd_bus_match_signal(sd_bus* bus, sd_bus_slot** ret, const char* sender, const char* path, const char* interface,
                        const char* member, sd_bus_message_handler_t callback, void* userdata) {
    auto& nm = fake_nm_bus();
    if (!bus || !ret || !path || !interface || !member) return -EINVAL;
    if (std::string_view(sender) != alpacahttp::test::kNmService) return -EINVAL;
    if (const int code = nm.scripted("sd_bus_match_signal"); code != FakeNmBus::kPass) return code;
    *ret = new sd_bus_slot{bus, path, interface, member, callback, userdata};
    bus->slots.push_back(*ret);
    ++nm.live_slots_;
    return 0;
}

sd_bus_slot* sd_bus_slot_unref(sd_bus_slot* slot) {
    if (slot) {
        std::erase(slot->bus->slots, slot);
        delete slot;
        --fake_nm_bus().live_slots_;
    }
    return nullptr;
}

sd_bus* sd_bus_unref(sd_bus* bus) {
    if (bus && --bus->refs == 0) {
        std::erase(fake_nm_bus().buses_, bus);
        delete bus;
        --fake_nm_bus().live_buses_;
    }
    return nullptr;
}

sd_bus_message* sd_bus_message_unref(sd_bus_message* m) {
    if (m && --m->refs == 0) {
        delete m;
        --fake_nm_bus().live_messages_;
    }
    return nullptr;
}

void sd_bus_error_free(sd_bus_error* e) {
    if (!e) return;
    if (e->_need_free > 0) {
        free(const_cast<char*>(e->name));
        free(const_cast<char*>(e->message));
        --fake_nm_bus().live_errors_;
    }
    *e = SD_BUS_ERROR_NULL;
}

int sd_bus_message_new_method_call(sd_bus* bus, sd_bus_message** ret, const char* destination, const char* path,
                                   const char* interface, const char* member) {
    if (!bus || !ret || !path || !interface || !member) return -EINVAL;
    if (const int code = fake_nm_bus().scripted("sd_bus_message_new_method_call"); code != FakeNmBus::kPass) {
        return code;
    }
    sd_bus_message* m = alpacahttp::test::new_message();
    m->destination = destination ? destination : "";
    m->path = path;
    m->interface = interface;
    m->member = member;
    *ret = m;
    return 0;
}

int sd_bus_call(sd_bus* bus, sd_bus_message* m, uint64_t /*usec*/, sd_bus_error* reterr_error,
                sd_bus_message** ret_reply) {
    if (!bus || !m) return -EINVAL;
    if (!m->open.empty()) return -EBADMSG;  // sealing a message with an open container fails
    m->sealed = true;
    std::vector<DBusValue> out;
    const int r = alpacahttp::test::dispatch(bus, reterr_error, "Call", m->destination.c_str(), m->path.c_str(),
                                             m->interface.c_str(), m->member.c_str(), m->body, out);
    if (r < 0) return r;
    if (ret_reply) *ret_reply = alpacahttp::test::sealed_reply(std::move(out));
    return 1;
}

int sd_bus_call_method(sd_bus* bus, const char* destination, const char* path, const char* interface,
                       const char* member, sd_bus_error* reterr_error, sd_bus_message** ret_reply, const char* types,
                       ...) {
    if (!bus) return -EINVAL;
    sd_bus_message call;  // built and dropped here, as sd-bus does internally
    va_list ap;
    va_start(ap, types);
    const int built = alpacahttp::test::append_from_va(call, types, &ap);
    va_end(ap);
    if (built < 0) return built;
    std::vector<DBusValue> out;
    const int r = alpacahttp::test::dispatch(bus, reterr_error, "Call", destination, path, interface, member,
                                             std::move(call.body), out);
    if (r < 0) return r;
    if (ret_reply) *ret_reply = alpacahttp::test::sealed_reply(std::move(out));
    return 1;
}

int sd_bus_get_property(sd_bus* bus, const char* destination, const char* path, const char* interface,
                        const char* member, sd_bus_error* reterr_error, sd_bus_message** ret_reply, const char* type) {
    if (!bus || !ret_reply || !type) return -EINVAL;
    DBusValue value;
    if (const int r = alpacahttp::test::get(bus, reterr_error, destination, path, interface, member, value); r < 0) {
        return r;
    }
    if (value.sig != type) return alpacahttp::test::type_mismatch(reterr_error);
    sd_bus_message* m = alpacahttp::test::sealed_reply({DBusValue::variant(std::move(value))});
    m->read.push_back({&m->body[0], 0});  // left inside the variant, as sd_bus_get_property leaves it
    *ret_reply = m;
    return 0;
}

int sd_bus_get_property_trivial(sd_bus* bus, const char* destination, const char* path, const char* interface,
                                const char* member, sd_bus_error* reterr_error, char type, void* ret) {
    if (!bus || !ret) return -EINVAL;
    DBusValue value;
    if (const int r = alpacahttp::test::get(bus, reterr_error, destination, path, interface, member, value); r < 0) {
        return r;
    }
    if (value.sig != std::string(1, type)) return alpacahttp::test::type_mismatch(reterr_error);
    // Only sizeof(the C type) bytes are written, as sd-bus does.
    switch (type) {
        case 'b':
            *static_cast<int*>(ret) = value.number != 0 ? 1 : 0;
            break;
        case 'y':
            *static_cast<std::uint8_t*>(ret) = static_cast<std::uint8_t>(value.number);
            break;
        case 'u':
            *static_cast<std::uint32_t*>(ret) = static_cast<std::uint32_t>(value.number);
            break;
        default:
            alpacahttp::test::unsupported("a trivial property of this type");
    }
    return 0;
}

int sd_bus_get_property_string(sd_bus* bus, const char* destination, const char* path, const char* interface,
                               const char* member, sd_bus_error* reterr_error, char** ret) {
    if (!bus || !ret) return -EINVAL;
    DBusValue value;
    if (const int r = alpacahttp::test::get(bus, reterr_error, destination, path, interface, member, value); r < 0) {
        return r;
    }
    if (value.sig != "s") return alpacahttp::test::type_mismatch(reterr_error);
    *ret = strdup(value.text.c_str());
    return 0;
}

int sd_bus_set_property(sd_bus* bus, const char* destination, const char* path, const char* interface,
                        const char* member, sd_bus_error* reterr_error, const char* type, ...) {
    if (!bus || !type) return -EINVAL;
    sd_bus_message value;
    va_list ap;
    va_start(ap, type);
    const int built = alpacahttp::test::append_from_va(value, type, &ap);
    va_end(ap);
    if (built < 0) return built;
    if (value.body.size() != 1) return -EINVAL;
    std::vector<DBusValue> out;
    const int r = alpacahttp::test::dispatch(bus, reterr_error, "Set", destination, path, interface, member,
                                             std::move(value.body), out);
    return r < 0 ? r : 1;
}

int sd_bus_message_append(sd_bus_message* m, const char* types, ...) {
    if (!m) return -EINVAL;
    va_list ap;
    va_start(ap, types);
    const int r = alpacahttp::test::append_from_va(*m, types, &ap);
    va_end(ap);
    return r;
}

int sd_bus_message_append_array(sd_bus_message* m, char type, const void* ptr, size_t size) {
    if (!m) return -EINVAL;
    if (type != 'y') alpacahttp::test::unsupported("append_array of a type other than y");
    return alpacahttp::test::append_value(
        *m, DBusValue::bytes(size ? std::string(static_cast<const char*>(ptr), size) : std::string()));
}

int sd_bus_message_open_container(sd_bus_message* m, char type, const char* contents) {
    if (!m || !contents) return -EINVAL;
    if (m->sealed) return -EPERM;
    DBusValue v = DBusValue::container(type, contents);
    if (!alpacahttp::test::may_append(*m, v.sig)) return -ENXIO;
    auto& target = alpacahttp::test::append_target(*m);
    target.push_back(std::move(v));
    m->open.push_back(&target.back());
    return 0;
}

int sd_bus_message_close_container(sd_bus_message* m) {
    if (!m) return -EINVAL;
    if (m->sealed) return -EPERM;
    if (m->open.empty()) return -EINVAL;
    const DBusValue& c = *m->open.back();
    if ((c.sig[0] == 'v' && c.items.empty()) || (c.sig[0] == '{' && c.items.size() != 2)) return -EINVAL;
    m->open.pop_back();
    return 0;
}

int sd_bus_message_copy(sd_bus_message* m, sd_bus_message* source, int all) {
    if (!m || !source) return -EINVAL;
    if (all) alpacahttp::test::unsupported("sd_bus_message_copy with all");
    if (!source->sealed) return -EPERM;
    const DBusValue* v = alpacahttp::test::current(*source);
    if (!v) return alpacahttp::test::end_code(*source);
    if (const int r = alpacahttp::test::append_value(*m, *v); r < 0) return r;
    ++alpacahttp::test::read_index(*source);
    return 1;
}

int sd_bus_message_read(sd_bus_message* m, const char* types, ...) {
    if (!m || !types) return -EINVAL;
    va_list ap;
    va_start(ap, types);
    int r = 1;
    for (const char* t = types; *t && r > 0; ++t) {
        if (std::strchr("sobiu", *t) == nullptr) alpacahttp::test::unsupported("reading a container with read()");
        r = alpacahttp::test::read_basic(*m, *t, va_arg(ap, void*));
    }
    va_end(ap);
    return r;
}

int sd_bus_message_read_array(sd_bus_message* m, char type, const void** ret_ptr, size_t* ret_size) {
    if (!m || !ret_ptr || !ret_size) return -EINVAL;
    if (type != 'y') alpacahttp::test::unsupported("read_array of a type other than y");
    if (!m->sealed) return -EPERM;
    const DBusValue* v = alpacahttp::test::current(*m);
    if (!v) return alpacahttp::test::end_code(*m);
    if (v->sig != "ay") return -ENXIO;
    if (!v->text.empty()) *ret_ptr = v->text.data();  // an empty array leaves the pointer as it was
    *ret_size = v->text.size();
    ++alpacahttp::test::read_index(*m);
    return 1;
}

int sd_bus_message_skip(sd_bus_message* m, const char* types) {
    if (!m) return -EINVAL;
    if (!m->sealed) return -EPERM;
    const auto list = types ? alpacahttp::test::split_types(types) : std::vector<std::string>{std::string()};
    for (const auto& t : list) {
        const DBusValue* v = alpacahttp::test::current(*m);
        if (!v) return alpacahttp::test::end_code(*m);
        if (!t.empty() && v->sig != t) return -ENXIO;
        ++alpacahttp::test::read_index(*m);
    }
    return 1;
}

int sd_bus_message_enter_container(sd_bus_message* m, char type, const char* contents) {
    if (!m) return -EINVAL;
    if (!m->sealed) return -EPERM;
    const DBusValue* v = alpacahttp::test::current(*m);
    if (!v) return alpacahttp::test::end_code(*m);
    if (!alpacahttp::test::is_container(*v)) return -ENXIO;
    if (type != 0 && type != alpacahttp::test::type_of(*v)) return -ENXIO;
    if (contents && v->contents != contents) return -ENXIO;
    if (v->sig == "ay") alpacahttp::test::unsupported("entering an ay (the manager reads it with read_array)");
    m->read.push_back({v, 0});
    return 1;
}

int sd_bus_message_exit_container(sd_bus_message* m) {
    if (!m) return -EINVAL;
    if (!m->sealed) return -EPERM;
    if (m->read.empty()) return -ENXIO;
    const auto& top = m->read.back();
    if (top.index < top.container->items.size()) return -EBUSY;  // unread items: sd-bus stays inside
    m->read.pop_back();
    ++alpacahttp::test::read_index(*m);
    return 1;
}

int sd_bus_message_peek_type(sd_bus_message* m, char* ret_type, const char** ret_contents) {
    if (!m) return -EINVAL;
    if (!m->sealed) return -EPERM;
    const DBusValue* v = alpacahttp::test::current(*m);
    if (!v) {
        if (ret_type) *ret_type = 0;
        if (ret_contents) *ret_contents = nullptr;
        return 0;
    }
    if (ret_type) *ret_type = alpacahttp::test::type_of(*v);
    if (ret_contents) *ret_contents = alpacahttp::test::is_container(*v) ? v->contents.c_str() : nullptr;
    return 1;
}

// ---- netlink: AF_NETLINK sockets are the fake's; everything else is the real call ----

int socket(int domain, int type, int protocol) noexcept {
    if (domain != AF_NETLINK) return static_cast<int>(syscall(SYS_socket, domain, type, protocol));
    auto& nm = fake_nm_bus();
    if (const int code = nm.scripted("socket"); code != FakeNmBus::kPass) {
        errno = -code;
        return -1;
    }
    if (protocol != NETLINK_GENERIC) {
        errno = EPROTONOSUPPORT;
        return -1;
    }
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair) != 0) return -1;
    // Non-blocking: an answer the fake withholds fails recv() at once instead of hanging.
    fcntl(pair[0], F_SETFL, fcntl(pair[0], F_GETFL) | O_NONBLOCK);
    if (const auto old = nm.nl.peers.find(pair[0]); old != nm.nl.peers.end()) close(old->second);
    nm.nl.peers[pair[0]] = pair[1];
    ++nm.nl.sockets_opened;
    return pair[0];
}

ssize_t send(int fd, const void* buf, size_t len, int flags) {
    auto& nm = fake_nm_bus();
    const auto it = nm.nl.peers.find(fd);
    if (it == nm.nl.peers.end() || alpacahttp::test::hung_up(it->second)) {
        return syscall(SYS_sendto, fd, buf, len, flags, nullptr, 0);
    }
    if (const int code = nm.scripted("send"); code != FakeNmBus::kPass) {
        errno = -code;
        return -1;
    }
    alpacahttp::test::answer(nm.nl, it->second, static_cast<const char*>(buf), len);
    return static_cast<ssize_t>(len);
}

unsigned int if_nametoindex(const char* ifname) noexcept {
    for (const auto& i : fake_nm_bus().nl.interfaces) {
        if (i.name == ifname) return i.index;
    }
    errno = ENODEV;
    return 0;
}

}  // extern "C"
