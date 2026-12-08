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

// Definitions of the sd_bus_* calls jackery_bluez_link.cpp makes, answered by the BlueZ model in
// fake_jackery_bluez_bus.h (decision 0028 rule 12). The real header is included so a signature that drifts from
// libsystemd fails to compile. Single-threaded and never blocking (see the header's rules).

#include "fake_jackery_bluez_bus.h"

#include <systemd/sd-bus.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <stdexcept>

using alpacacore::test::fake_bluez::DBusValue;
using alpacacore::test::fake_bluez::FakeBluezBus;
using alpacacore::test::fake_bluez::FakeReply;

struct sd_bus_message {
    struct Frame {
        const DBusValue* container;
        std::size_t index;
    };
    bool sealed = false;  // a reply or signal, or a call once sent: readable, no longer writable
    std::string destination;
    std::string sender;
    std::string path;
    std::string interface;
    std::string member;
    std::vector<DBusValue> body;
    std::vector<DBusValue*> open;  // write side: open containers, innermost last
    std::vector<Frame> read;       // read side: entered containers, innermost last
    std::size_t root_index = 0;
    bool is_error = false;
    std::string error_name;
    std::string error_message;
    sd_bus_error error{};  // points into error_name / error_message
};

struct sd_bus_slot {
    sd_bus* bus = nullptr;
    bool is_match = false;
    std::vector<std::pair<std::string, std::string>> rule;  // match: key, value
    sd_bus_message_handler_t callback = nullptr;
    void* userdata = nullptr;
};

struct sd_bus {
    struct Item {
        sd_bus_message* message;
        sd_bus_slot* reply_to;  // nullptr for a signal
    };
    struct Pending {
        sd_bus_slot* slot;
        sd_bus_message* reply;  // nullptr: never answered
        int waits_left;
    };
    int refs = 1;
    std::deque<Item> ready;
    std::vector<Pending> pending;
    std::vector<sd_bus_slot*> matches;
};

namespace alpacacore::test::fake_bluez {

namespace {

constexpr std::uint64_t kMaxUsec = 20000000;  // decision 0028 rule 4
const std::string kProps = "org.freedesktop.DBus.Properties";
const std::string kObjectManager = "org.freedesktop.DBus.ObjectManager";
const std::string kAdapterIface = "org.bluez.Adapter1";
const std::string kDeviceIface = "org.bluez.Device1";
const std::string kCharIface = "org.bluez.GattCharacteristic1";

std::vector<sd_bus*>& buses() {
    static std::vector<sd_bus*> open;  // connections not yet closed: they receive signals
    return open;
}

std::deque<std::function<void()>>& later_batches() {
    static std::deque<std::function<void()>> batches;
    return batches;
}

[[noreturn]] void unsupported(const char* what) {
    std::fprintf(stderr, "fake_jackery_bluez_bus: unsupported by the fake: %s\n", what);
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

bool is_container(const DBusValue& v) { return v.sig[0] == 'a' || v.sig[0] == 'v' || v.sig[0] == '{'; }

char type_of(const DBusValue& v) { return v.sig[0] == '{' ? 'e' : v.sig[0]; }

sd_bus_message* new_message() {
    ++fake_bluez_bus().live_messages_;
    return new sd_bus_message;
}

void free_message(sd_bus_message* m) {
    if (!m) return;
    delete m;
    --fake_bluez_bus().live_messages_;
}

void check_usec(const std::string& what, std::uint64_t usec) {
    if (usec == 0 || usec > kMaxUsec) {
        fake_bluez_bus().violations.push_back(what + " carried usec " + std::to_string(usec));
    }
}

// ---- message writing -----------------------------------------------------------------------------------------------

bool may_append(const sd_bus_message& m, const std::string& sig) {
    if (m.open.empty()) return sig[0] != '{';
    const DBusValue& c = *m.open.back();
    if (c.sig[0] == 'a') return sig == c.contents;
    if (c.sig[0] == 'v') return c.items.empty() && sig == c.contents;
    const auto parts = split_types(c.contents);  // a dict entry
    return c.items.size() < parts.size() && sig == parts[c.items.size()];
}

std::vector<DBusValue>& append_target(sd_bus_message& m) { return m.open.empty() ? m.body : m.open.back()->items; }

int append_value(sd_bus_message& m, DBusValue v) {
    if (m.sealed) return -EPERM;
    if (!may_append(m, v.sig)) return -ENXIO;
    append_target(m).push_back(std::move(v));
    return 0;
}

// ---- message reading -----------------------------------------------------------------------------------------------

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

// ---- the BlueZ model -----------------------------------------------------------------------------------------------

sd_bus_message* sealed(std::vector<DBusValue> body) {
    auto* m = new_message();
    m->sealed = true;
    m->body = std::move(body);
    return m;
}

sd_bus_message* error_reply(const std::string& name, const std::string& message) {
    auto* m = sealed({});
    m->is_error = true;
    m->error_name = name;
    m->error_message = message;
    m->error.name = m->error_name.c_str();
    m->error.message = m->error_message.c_str();
    return m;
}

DBusValue interfaces_value(const FakeObject& object) {
    std::vector<DBusValue> ifaces;
    for (const auto& [name, props] : object.interfaces) {
        ifaces.push_back(DBusValue::entry(DBusValue::s(name), DBusValue::dict(props)));
    }
    return DBusValue::array("{sa{sv}}", std::move(ifaces));
}

DBusValue managed_objects(const FakeBluezBus& fake) {
    std::vector<DBusValue> entries;
    for (const auto& object : fake.objects) {
        entries.push_back(DBusValue::entry(DBusValue::o(object.path), interfaces_value(object)));
    }
    return DBusValue::array("{oa{sa{sv}}}", std::move(entries));
}

const DBusValue* find_prop(const Properties& props, std::string_view name) {
    for (const auto& [key, value] : props) {
        if (key == name) return &value;
    }
    return nullptr;
}

// Sets a property and signals the change now.
void change(FakeBluezBus& fake, const std::string& path, const std::string& iface, const std::string& name,
            DBusValue value) {
    fake.set_property(path, iface, name, value);
    fake.properties_changed(path, iface, {{name, std::move(value)}});
}

std::string arg_text(const std::vector<DBusValue>& args, std::size_t i) { return i < args.size() ? args[i].text : ""; }

// The default answer to a call (a reply or an error), with its side effects on the model.
sd_bus_message* answer(FakeBluezBus& fake, const sd_bus_message& call) {
    const std::string& path = call.path;
    const std::string& iface = call.interface;
    const std::string& member = call.member;
    if (call.destination != "org.bluez") {
        return error_reply("org.freedesktop.DBus.Error.ServiceUnknown", "The name is not activatable");
    }
    if (path == "/" && iface == kObjectManager && member == "GetManagedObjects") {
        return sealed({managed_objects(fake)});
    }
    FakeObject* object = fake.object(path);
    if (!object) {
        return error_reply("org.freedesktop.DBus.Error.UnknownObject",
                           "Method \"" + member + "\" with signature on interface \"" + iface + "\" doesn't exist");
    }
    if (iface == kProps && (member == "Get" || member == "GetAll")) {
        const Properties* props = fake.interface(path, arg_text(call.body, 0));
        if (!props) return error_reply("org.freedesktop.DBus.Error.InvalidArgs", "No such interface");
        if (member == "GetAll") return sealed({DBusValue::dict(*props)});
        const DBusValue* value = find_prop(*props, arg_text(call.body, 1));
        if (!value) return error_reply("org.freedesktop.DBus.Error.InvalidArgs", "No such property");
        return sealed({DBusValue::variant(*value)});
    }
    if (!fake.interface(path, iface)) {
        return error_reply("org.freedesktop.DBus.Error.UnknownMethod", "Unknown method " + member);
    }
    if (iface == kAdapterIface && (member == "StartDiscovery" || member == "StopDiscovery")) {
        change(fake, path, iface, "Discovering", DBusValue::b(member == "StartDiscovery"));
    } else if (iface == kDeviceIface && member == "Connect") {
        change(fake, path, iface, "Connected", DBusValue::b(true));
        if (fake.connect_resolves_services) {
            fake.later([&fake, path] { change(fake, path, kDeviceIface, "ServicesResolved", DBusValue::b(true)); });
        }
    } else if (iface == kDeviceIface && member == "Disconnect") {
        change(fake, path, iface, "ServicesResolved", DBusValue::b(false));
        change(fake, path, iface, "Connected", DBusValue::b(false));
    } else if (iface == kCharIface && (member == "StartNotify" || member == "StopNotify")) {
        change(fake, path, iface, "Notifying", DBusValue::b(member == "StartNotify"));
    } else if (!(iface == kAdapterIface && member == "SetDiscoveryFilter") &&
               !(iface == kCharIface && member == "WriteValue")) {
        return error_reply("org.freedesktop.DBus.Error.UnknownMethod", "Unknown method " + member);
    }
    return sealed({});
}

// ---- match rules ---------------------------------------------------------------------------------------------------

std::vector<std::pair<std::string, std::string>> parse_rule(std::string_view rule) {
    std::vector<std::pair<std::string, std::string>> out;
    while (!rule.empty()) {
        const auto eq = rule.find("='");
        const auto close = eq == std::string_view::npos ? eq : rule.find('\'', eq + 2);
        if (close == std::string_view::npos) unsupported("a malformed match rule");
        const std::string key(rule.substr(0, eq));
        static const std::vector<std::string> kKeys{"type", "sender",         "interface", "member",
                                                    "path", "path_namespace", "arg0"};
        if (std::find(kKeys.begin(), kKeys.end(), key) == kKeys.end()) unsupported("this match rule key");
        out.emplace_back(key, std::string(rule.substr(eq + 2, close - eq - 2)));
        rule.remove_prefix(close + 1);
        if (!rule.empty() && rule[0] == ',') rule.remove_prefix(1);
    }
    return out;
}

bool rule_matches(const sd_bus_slot& slot, const sd_bus_message& m) {
    for (const auto& [key, value] : slot.rule) {
        const bool ok = key == "type"        ? value == "signal"
                        : key == "sender"    ? m.sender == value
                        : key == "interface" ? m.interface == value
                        : key == "member"    ? m.member == value
                        : key == "path"      ? m.path == value
                        : key == "path_namespace"
                            ? (value == "/" || m.path == value || m.path.starts_with(value + "/"))
                            : (!m.body.empty() && m.body[0].sig == "s" && m.body[0].text == value);
        if (!ok) return false;
    }
    return true;
}

void rewind(sd_bus_message& m) {
    m.read.clear();
    m.root_index = 0;
}

void bus_unref(sd_bus* bus) {
    if (!bus || --bus->refs > 0) return;
    for (auto& item : bus->ready) free_message(item.message);
    for (auto& p : bus->pending) free_message(p.reply);
    auto& open = buses();
    open.erase(std::remove(open.begin(), open.end(), bus), open.end());
    delete bus;
    --fake_bluez_bus().live_buses_;
}

}  // namespace

// ---- DBusValue -----------------------------------------------------------------------------------------------------

DBusValue DBusValue::s(std::string value) { return DBusValue{"s", "", std::move(value), 0, {}}; }
DBusValue DBusValue::o(std::string value) { return DBusValue{"o", "", std::move(value), 0, {}}; }
DBusValue DBusValue::b(bool value) { return DBusValue{"b", "", "", value ? 1 : 0, {}}; }
DBusValue DBusValue::q(std::uint16_t value) { return DBusValue{"q", "", "", value, {}}; }
DBusValue DBusValue::n(std::int16_t value) { return DBusValue{"n", "", "", value, {}}; }
DBusValue DBusValue::bytes(std::vector<std::uint8_t> value) {
    return DBusValue{"ay", "y", std::string(value.begin(), value.end()), 0, {}};
}
DBusValue DBusValue::strings(std::vector<std::string> values) {
    std::vector<DBusValue> items;
    for (auto& v : values) items.push_back(s(std::move(v)));
    return array("s", std::move(items));
}
DBusValue DBusValue::variant(DBusValue value) {
    std::string inner = value.sig;
    return DBusValue{"v", std::move(inner), "", 0, {std::move(value)}};
}
DBusValue DBusValue::array(std::string element_sig, std::vector<DBusValue> elements) {
    return DBusValue{"a" + element_sig, element_sig, "", 0, std::move(elements)};
}
DBusValue DBusValue::entry(DBusValue key, DBusValue value) {
    std::string inner = key.sig + value.sig;
    return DBusValue{"{" + inner + "}", std::move(inner), "", 0, {std::move(key), std::move(value)}};
}
DBusValue DBusValue::dict(std::vector<std::pair<std::string, DBusValue>> entries) {
    std::vector<DBusValue> items;
    for (auto& [key, value] : entries) items.push_back(entry(s(key), variant(std::move(value))));
    return array("{sv}", std::move(items));
}
DBusValue DBusValue::container(char type, std::string contents) {
    if (type == 'a') return DBusValue{"a" + contents, contents, "", 0, {}};
    if (type == 'v') return DBusValue{"v", std::move(contents), "", 0, {}};
    if (type == 'e') return DBusValue{"{" + contents + "}", contents, "", 0, {}};
    unsupported("opening this container type");
}
std::vector<std::uint8_t> DBusValue::as_bytes() const { return std::vector<std::uint8_t>(text.begin(), text.end()); }

// ---- FakeBluezBus --------------------------------------------------------------------------------------------------

void FakeBluezBus::reset() {
    if (live_buses_ != 0 || live_messages_ != 0 || live_slots_ != 0) {
        throw std::logic_error("fake_jackery_bluez_bus leak: " + std::to_string(live_buses_) + " buses, " +
                               std::to_string(live_messages_) + " messages, " + std::to_string(live_slots_) + " slots");
    }
    clear();
}

void FakeBluezBus::clear() {
    objects.clear();
    calls.clear();
    violations.clear();
    waits = 0;
    connect_resolves_services = true;
    on_wait = nullptr;
    scripts_.clear();
    replies_.clear();
    later_batches().clear();
}

FakeObject& FakeBluezBus::add_object(const std::string& path) {
    objects.push_back(FakeObject{path, {}});
    return objects.back();
}

FakeObject* FakeBluezBus::object(std::string_view path) {
    for (auto& o : objects) {
        if (o.path == path) return &o;
    }
    return nullptr;
}

void FakeBluezBus::remove_object(std::string_view path) {
    objects.erase(std::remove_if(objects.begin(), objects.end(), [&](const FakeObject& o) { return o.path == path; }),
                  objects.end());
}

Properties* FakeBluezBus::interface(std::string_view path, std::string_view iface) {
    FakeObject* o = object(path);
    if (!o) return nullptr;
    for (auto& [name, props] : o->interfaces) {
        if (name == iface) return &props;
    }
    return nullptr;
}

const DBusValue* FakeBluezBus::property(std::string_view path, std::string_view iface, std::string_view name) {
    const Properties* props = interface(path, iface);
    return props ? find_prop(*props, name) : nullptr;
}

void FakeBluezBus::set_property(std::string_view path, std::string_view iface, const std::string& name,
                                DBusValue value) {
    FakeObject* o = object(path);
    if (!o) o = &add_object(std::string(path));
    Properties* props = interface(path, iface);
    if (!props) props = &o->interfaces.emplace_back(std::string(iface), Properties{}).second;
    for (auto& [key, v] : *props) {
        if (key == name) {
            v = std::move(value);
            return;
        }
    }
    props->emplace_back(name, std::move(value));
}

void FakeBluezBus::add_adapter(std::optional<std::string> power_state, bool powered) {
    Properties props{{"Address", DBusValue::s("AA:BB:CC:DD:EE:F0")},
                     {"Powered", DBusValue::b(powered)},
                     {"Discovering", DBusValue::b(false)}};
    if (power_state) props.emplace_back("PowerState", DBusValue::s(*power_state));
    add_object(kAdapterPath).interfaces = {{kAdapterIface, std::move(props)}};
}

Properties FakeBluezBus::jackery_device_properties() {
    const std::string tail = "ESTJACKERY0001";  // serial[1..15) of the synthetic serial TESTJACKERY0001
    return {{"Address", DBusValue::s(kAddress)},
            {"AddressType", DBusValue::s("public")},
            {"RSSI", DBusValue::n(-60)},
            {"ManufacturerData",
             DBusValue::array("{qv}", {DBusValue::entry(DBusValue::q(kCompanyId),
                                                        DBusValue::variant(DBusValue::bytes(
                                                            std::vector<std::uint8_t>(tail.begin(), tail.end()))))})},
            {"ServiceData", DBusValue::dict({{"0000bdee-0000-1000-8000-00805f9b34fb",
                                              DBusValue::bytes({0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                                                                0x09, 0x0A, 0x0B, 0x0C, 0x0D})}})},
            {"Connected", DBusValue::b(false)},
            {"ServicesResolved", DBusValue::b(false)}};
}

void FakeBluezBus::add_jackery(std::optional<std::uint16_t> mtu) {
    add_object(kDevicePath).interfaces = {{kDeviceIface, jackery_device_properties()}};
    const std::string service = std::string(kDevicePath) + "/service0010";
    add_object(service).interfaces = {
        {"org.bluez.GattService1", {{"UUID", DBusValue::s("0000ee00-0000-1000-8000-00805f9b34fb")}}}};
    add_object(kWritePath).interfaces = {{kCharIface,
                                          {{"UUID", DBusValue::s("0000ee01-0000-1000-8000-00805f9b34fb")},
                                           {"Service", DBusValue::o(service)},
                                           {"Flags", DBusValue::strings({"write-without-response", "write"})}}}};
    Properties notify{{"UUID", DBusValue::s("0000ee02-0000-1000-8000-00805f9b34fb")},
                      {"Flags", DBusValue::strings({"notify"})},
                      {"Notifying", DBusValue::b(false)}};
    if (mtu) notify.emplace_back("MTU", DBusValue::q(*mtu));
    add_object(kNotifyPath).interfaces = {{kCharIface, std::move(notify)}};
    add_object(kHeartbeatPath).interfaces = {{kCharIface,
                                              {{"UUID", DBusValue::s("0000ff01-0000-1000-8000-00805f9b34fb")},
                                               {"Flags", DBusValue::strings({"write-without-response"})}}}};
}

void FakeBluezBus::later(std::function<void()> batch) { later_batches().push_back(std::move(batch)); }

void FakeBluezBus::signal(const std::string& sender, const std::string& path, const std::string& iface,
                          const std::string& member, std::vector<DBusValue> body) {
    for (sd_bus* bus : buses()) {
        sd_bus_message* m = sealed(body);
        m->sender = sender;
        m->path = path;
        m->interface = iface;
        m->member = member;
        bus->ready.push_back({m, nullptr});
    }
}

void FakeBluezBus::properties_changed(const std::string& path, const std::string& iface, Properties changed) {
    signal("org.bluez", path, kProps, "PropertiesChanged",
           {DBusValue::s(iface), DBusValue::dict(std::move(changed)), DBusValue::strings({})});
}

void FakeBluezBus::interfaces_added(const std::string& path) {
    const FakeObject* o = object(path);
    if (!o) unsupported("interfaces_added of an object the model lacks");
    signal("org.bluez", "/", kObjectManager, "InterfacesAdded", {DBusValue::o(path), interfaces_value(*o)});
}

void FakeBluezBus::interfaces_removed(const std::string& path, std::vector<std::string> ifaces) {
    signal("org.bluez", "/", kObjectManager, "InterfacesRemoved",
           {DBusValue::o(path), DBusValue::strings(std::move(ifaces))});
}

void FakeBluezBus::name_owner_changed(const std::string& name, const std::string& old_owner,
                                      const std::string& new_owner) {
    signal("org.freedesktop.DBus", "/org/freedesktop/DBus", "org.freedesktop.DBus", "NameOwnerChanged",
           {DBusValue::s(name), DBusValue::s(old_owner), DBusValue::s(new_owner)});
}

void FakeBluezBus::notify(const std::vector<std::uint8_t>& bytes) {
    properties_changed(kNotifyPath, kCharIface, {{"Value", DBusValue::bytes(bytes)}});
}

void FakeBluezBus::script(const std::string& function, std::vector<int> codes) {
    scripts_[function] = std::move(codes);
}

void FakeBluezBus::script_reply(const std::string& member, std::vector<FakeReply> replies) {
    replies_[member] = std::move(replies);
}

int FakeBluezBus::scripted(const std::string& function) {
    auto it = scripts_.find(function);
    if (it == scripts_.end() || it->second.empty()) return kPass;
    const int code = it->second.front();
    it->second.erase(it->second.begin());
    return code;
}

std::optional<FakeReply> FakeBluezBus::scripted_reply(const std::string& member) {
    auto it = replies_.find(member);
    if (it == replies_.end() || it->second.empty()) return std::nullopt;
    FakeReply reply = it->second.front();
    it->second.erase(it->second.begin());
    return reply;
}

std::size_t FakeBluezBus::count(std::string_view member) const {
    return static_cast<std::size_t>(
        std::count_if(calls.begin(), calls.end(), [&](const Call& c) { return c.member == member; }));
}

const FakeBluezBus::Call* FakeBluezBus::last(std::string_view member) const {
    for (auto it = calls.rbegin(); it != calls.rend(); ++it) {
        if (it->member == member) return &*it;
    }
    return nullptr;
}

FakeBluezBus& fake_bluez_bus() {
    static FakeBluezBus fake;
    return fake;
}

}  // namespace alpacacore::test::fake_bluez

// ---- the C functions -----------------------------------------------------------------------------------------------

namespace fb = alpacacore::test::fake_bluez;

extern "C" {

int sd_bus_open_system(sd_bus** ret) {
    if (!ret) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_open_system"); code != FakeBluezBus::kPass) return code;
    *ret = new sd_bus;
    fb::buses().push_back(*ret);
    ++fb::fake_bluez_bus().live_buses_;
    return 0;
}

sd_bus* sd_bus_close_unref(sd_bus* bus) {
    if (!bus) return nullptr;
    auto& open = fb::buses();
    open.erase(std::remove(open.begin(), open.end(), bus), open.end());  // a closed bus receives nothing
    fb::bus_unref(bus);
    return nullptr;
}

int sd_bus_add_match_async(sd_bus* bus, sd_bus_slot** slot, const char* match, sd_bus_message_handler_t callback,
                           sd_bus_message_handler_t install_callback, void* userdata) {
    if (!bus || !match || !callback) return -EINVAL;
    if (!slot) fb::unsupported("a floating match slot");
    if (install_callback) fb::unsupported("an install callback");
    auto& fake = fb::fake_bluez_bus();
    if (const int code = fake.scripted("sd_bus_add_match_async"); code != FakeBluezBus::kPass) return code;
    fake.calls.push_back({"AddMatch", "", "", {DBusValue::s(match)}, 0});
    auto* s = new sd_bus_slot{bus, true, fb::parse_rule(match), callback, userdata};
    ++bus->refs;
    bus->matches.push_back(s);
    ++fake.live_slots_;
    *slot = s;
    return 0;
}

sd_bus_slot* sd_bus_slot_unref(sd_bus_slot* slot) {
    if (!slot) return nullptr;
    sd_bus* bus = slot->bus;
    bus->matches.erase(std::remove(bus->matches.begin(), bus->matches.end(), slot), bus->matches.end());
    for (auto it = bus->pending.begin(); it != bus->pending.end();) {
        if (it->slot != slot) {
            ++it;
            continue;
        }
        fb::free_message(it->reply);
        it = bus->pending.erase(it);
    }
    for (auto it = bus->ready.begin(); it != bus->ready.end();) {
        if (it->reply_to != slot) {
            ++it;
            continue;
        }
        fb::free_message(it->message);
        it = bus->ready.erase(it);
    }
    delete slot;
    --fb::fake_bluez_bus().live_slots_;
    fb::bus_unref(bus);
    return nullptr;
}

int sd_bus_process(sd_bus* bus, sd_bus_message** r) {
    if (!bus) return -EINVAL;
    if (r) fb::unsupported("sd_bus_process returning the message");
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_process"); code != FakeBluezBus::kPass) return code;
    if (bus->ready.empty()) return 0;
    const sd_bus::Item item = bus->ready.front();
    bus->ready.pop_front();
    if (item.reply_to) {
        item.reply_to->callback(item.message, item.reply_to->userdata, nullptr);
    } else {
        const std::vector<sd_bus_slot*> matches = bus->matches;  // a callback could drop a slot
        for (sd_bus_slot* slot : matches) {
            if (!fb::rule_matches(*slot, *item.message)) continue;
            fb::rewind(*item.message);
            slot->callback(item.message, slot->userdata, nullptr);
        }
    }
    fb::free_message(item.message);
    return 1;
}

int sd_bus_wait(sd_bus* bus, uint64_t timeout_usec) {
    if (!bus) return -EINVAL;
    auto& fake = fb::fake_bluez_bus();
    fb::check_usec("sd_bus_wait", timeout_usec);
    ++fake.waits;
    if (const int code = fake.scripted("sd_bus_wait"); code != FakeBluezBus::kPass) return code;
    if (fake.on_wait) fake.on_wait();
    bool moved = false;
    if (!fb::later_batches().empty()) {
        auto batch = std::move(fb::later_batches().front());
        fb::later_batches().pop_front();
        batch();
        moved = true;
    }
    for (auto it = bus->pending.begin(); it != bus->pending.end();) {
        if (!it->reply || --it->waits_left > 0) {
            ++it;
            continue;
        }
        bus->ready.push_back({it->reply, it->slot});
        it = bus->pending.erase(it);
        moved = true;
    }
    return moved ? 1 : 0;
}

int sd_bus_call_async(sd_bus* bus, sd_bus_slot** slot, sd_bus_message* m, sd_bus_message_handler_t callback,
                      void* userdata, uint64_t usec) {
    if (!bus || !m || !callback) return -EINVAL;
    if (!slot) fb::unsupported("a floating call slot");
    auto& fake = fb::fake_bluez_bus();
    fb::check_usec(m->member, usec);
    if (const int code = fake.scripted("sd_bus_call_async"); code != FakeBluezBus::kPass) return code;
    if (!m->open.empty()) return -EBADMSG;  // sealing a message with an open container fails
    m->sealed = true;
    fake.calls.push_back({m->member, m->path, m->interface, m->body, usec});
    const std::optional<FakeReply> scripted = fake.scripted_reply(m->member);
    const FakeReply how = scripted.value_or(FakeReply{});
    sd_bus_message* reply = nullptr;
    if (!how.never) {
        reply = how.error_name.empty() ? fb::answer(fake, *m) : fb::error_reply(how.error_name, how.message);
    }
    auto* s = new sd_bus_slot{bus, false, {}, callback, userdata};
    ++bus->refs;
    ++fake.live_slots_;
    if (reply && how.waits == 0) {
        bus->ready.push_back({reply, s});
    } else {
        bus->pending.push_back({s, reply, how.waits});
    }
    *slot = s;
    return 1;
}

int sd_bus_message_new_method_call(sd_bus* bus, sd_bus_message** m, const char* destination, const char* path,
                                   const char* interface, const char* member) {
    if (!bus || !m || !path || !interface || !member) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_new_method_call"); code != FakeBluezBus::kPass) {
        return code;
    }
    sd_bus_message* call = fb::new_message();
    call->destination = destination ? destination : "";
    call->path = path;
    call->interface = interface;
    call->member = member;
    *m = call;
    return 0;
}

sd_bus_message* sd_bus_message_unref(sd_bus_message* m) {
    fb::free_message(m);  // every message the fake hands out has one reference
    return nullptr;
}

int sd_bus_message_append_basic(sd_bus_message* m, char type, const void* p) {
    if (!m || !p) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_append_basic"); code != FakeBluezBus::kPass) {
        return code;
    }
    switch (type) {
        case 's':
            return fb::append_value(*m, DBusValue::s(static_cast<const char*>(p)));
        case 'o':
            return fb::append_value(*m, DBusValue::o(static_cast<const char*>(p)));
        case 'b':
            return fb::append_value(*m, DBusValue::b(*static_cast<const int*>(p) != 0));
        default:
            fb::unsupported("appending this basic type");
    }
}

int sd_bus_message_append_array(sd_bus_message* m, char type, const void* ptr, size_t size) {
    if (!m) return -EINVAL;
    if (type != 'y') fb::unsupported("append_array of a type other than y");
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_append_array"); code != FakeBluezBus::kPass) {
        return code;
    }
    const auto* bytes = static_cast<const std::uint8_t*>(ptr);
    return fb::append_value(
        *m, DBusValue::bytes(size ? std::vector<std::uint8_t>(bytes, bytes + size) : std::vector<std::uint8_t>{}));
}

int sd_bus_message_open_container(sd_bus_message* m, char type, const char* contents) {
    if (!m || !contents) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_open_container"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (m->sealed) return -EPERM;
    DBusValue v = DBusValue::container(type, contents);
    if (!fb::may_append(*m, v.sig)) return -ENXIO;
    auto& target = fb::append_target(*m);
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

int sd_bus_message_read_basic(sd_bus_message* m, char type, void* p) {
    if (!m || !p) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_read_basic"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (!m->sealed) return -EPERM;
    const DBusValue* v = fb::current(*m);
    if (!v) return fb::end_code(*m);
    if (v->sig.size() != 1 || v->sig[0] != type) return -ENXIO;
    switch (type) {
        case 's':
        case 'o':
            *static_cast<const char**>(p) = v->text.c_str();
            break;
        case 'b':
            *static_cast<int*>(p) = v->number != 0 ? 1 : 0;
            break;
        case 'q':
            *static_cast<std::uint16_t*>(p) = static_cast<std::uint16_t>(v->number);
            break;
        case 'n':
            *static_cast<std::int16_t*>(p) = static_cast<std::int16_t>(v->number);
            break;
        default:
            fb::unsupported("reading this basic type");
    }
    ++fb::read_index(*m);
    return 1;
}

int sd_bus_message_read_array(sd_bus_message* m, char type, const void** ptr, size_t* size) {
    if (!m || !ptr || !size) return -EINVAL;
    if (type != 'y') fb::unsupported("read_array of a type other than y");
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_read_array"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (!m->sealed) return -EPERM;
    const DBusValue* v = fb::current(*m);
    if (!v) return fb::end_code(*m);
    if (v->sig != "ay") return -ENXIO;
    if (!v->text.empty()) *ptr = v->text.data();  // an empty array leaves the pointer as it was
    *size = v->text.size();
    ++fb::read_index(*m);
    return 1;
}

int sd_bus_message_skip(sd_bus_message* m, const char* types) {
    if (!m) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_skip"); code != FakeBluezBus::kPass) return code;
    if (!m->sealed) return -EPERM;
    const auto list = types ? fb::split_types(types) : std::vector<std::string>{std::string()};
    for (const auto& t : list) {
        const DBusValue* v = fb::current(*m);
        if (!v) return fb::end_code(*m);
        if (!t.empty() && v->sig != t) return -ENXIO;
        ++fb::read_index(*m);
    }
    return 1;
}

int sd_bus_message_enter_container(sd_bus_message* m, char type, const char* contents) {
    if (!m) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_enter_container"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (!m->sealed) return -EPERM;
    const DBusValue* v = fb::current(*m);
    if (!v) return fb::end_code(*m);
    if (!fb::is_container(*v)) return -ENXIO;
    if (type != 0 && type != fb::type_of(*v)) return -ENXIO;
    if (contents && v->contents != contents) return -ENXIO;
    if (v->sig == "ay") fb::unsupported("entering an ay (the adapter reads it with read_array)");
    m->read.push_back({v, 0});
    return 1;
}

int sd_bus_message_exit_container(sd_bus_message* m) {
    if (!m) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_exit_container"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (!m->sealed) return -EPERM;
    if (m->read.empty()) return -ENXIO;
    const auto& top = m->read.back();
    if (top.index < top.container->items.size()) return -EBUSY;  // unread items: sd-bus stays inside
    m->read.pop_back();
    ++fb::read_index(*m);
    return 1;
}

int sd_bus_message_peek_type(sd_bus_message* m, char* type, const char** contents) {
    if (!m) return -EINVAL;
    if (const int code = fb::fake_bluez_bus().scripted("sd_bus_message_peek_type"); code != FakeBluezBus::kPass) {
        return code;
    }
    if (!m->sealed) return -EPERM;
    const DBusValue* v = fb::current(*m);
    if (!v) {
        if (type) *type = 0;
        if (contents) *contents = nullptr;
        return 0;
    }
    if (type) *type = fb::type_of(*v);
    if (contents) *contents = fb::is_container(*v) ? v->contents.c_str() : nullptr;
    return 1;
}

const char* sd_bus_message_get_path(sd_bus_message* m) { return m && !m->path.empty() ? m->path.c_str() : nullptr; }

const char* sd_bus_message_get_member(sd_bus_message* m) {
    return m && !m->member.empty() ? m->member.c_str() : nullptr;
}

const sd_bus_error* sd_bus_message_get_error(sd_bus_message* m) { return m && m->is_error ? &m->error : nullptr; }

}  // extern "C"
