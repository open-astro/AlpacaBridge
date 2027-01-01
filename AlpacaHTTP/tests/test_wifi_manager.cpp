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

#include <alpacacore/util/logging.h>
#include <alpacahttp/wifi_manager.h>
#include <dlfcn.h>
#include <linux/genetlink.h>
#include <linux/netlink.h>
#include <linux/nl80211.h>
#include <net/if.h>
#include <sys/socket.h>
#include <systemd/sd-bus.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "fake_nm_bus.h"
#include "fake_task_clock.h"
#include "test_assert.h"
namespace alpacahttp::util {
struct WifiManagerTestAccess {
    static void persist_country(WifiManager& manager, const std::string& alpha2) { manager.persist_country(alpha2); }
};
}  // namespace alpacahttp::util

namespace {

using alpacahttp::util::WifiError;
using alpacahttp::util::WifiManager;
using alpacahttp::util::WifiManagerTestAccess;
using alpacahttp::util::detail::WifiAdapter;
using alpacahttp::util::detail::WifiDeviceRoles;
using alpacahttp::util::detail::WifiProfileBackend;
using alpacahttp::util::detail::WifiSettings;
using alpacahttp::util::detail::WifiSettingValue;

class FakeWifiProfileBackend final : public WifiProfileBackend {
public:
    enum class Failure { None, Connections, Roles, Add, Update };

    std::vector<Connection> connections;
    WifiDeviceRoles roles{"/client", "wlan0", "/ap", "ap0", 2};
    Failure failure = Failure::None;
    int connection_reads = 0;
    int role_reads = 0;
    int add_calls = 0;
    int patch_calls = 0;
    WifiSettings patched_overrides;
    std::vector<std::string> patched_paths;
    std::string updated_path;
    WifiSettings added_settings;
    // What NetworkManager holds per profile path.
    std::map<std::string, WifiSettings> stored;

    std::vector<Connection> wifi_connections() override {
        ++connection_reads;
        if (failure == Failure::Connections) throw WifiError("scripted connection-list failure");
        return connections;
    }

    WifiDeviceRoles device_roles() override {
        ++role_reads;
        if (failure == Failure::Roles) throw WifiError("scripted device-role failure");
        return roles;
    }

    void add_connection(const WifiSettings& settings) override {
        ++add_calls;
        added_settings = settings;
        if (failure == Failure::Add) throw WifiError("scripted add failure");
    }

    void patch_connection(const std::string& path, const WifiSettings& overrides) override {
        ++patch_calls;
        patched_paths.push_back(path);
        updated_path = path;
        patched_overrides = overrides;
        for (const auto& [section, entries] : overrides) {
            auto section_it = std::find_if(stored[path].begin(), stored[path].end(),
                                           [&](const auto& item) { return item.first == section; });
            if (section_it == stored[path].end()) section_it = stored[path].insert(stored[path].end(), {section, {}});
            for (const auto& [key, value] : entries) {
                auto key_it = std::find_if(section_it->second.begin(), section_it->second.end(),
                                           [&](const auto& item) { return item.first == key; });
                if (key_it == section_it->second.end()) {
                    section_it->second.push_back({key, value});
                } else {
                    key_it->second = value;
                }
            }
        }
        if (failure == Failure::Update) throw WifiError("scripted update failure");
    }
};

class TemporaryDirectory {
public:
    TemporaryDirectory() {
        auto base = (std::filesystem::temp_directory_path() / "alpacahttp-wifi-test-XXXXXX").string();
        path_.assign(base.begin(), base.end());
        path_.push_back('\0');
        char* result = mkdtemp(path_.data());
        EXPECT(result != nullptr);
        path_.resize(std::char_traits<char>::length(path_.c_str()));
    }

    ~TemporaryDirectory() { std::filesystem::remove_all(path_); }
    const std::string& path() const { return path_; }

private:
    std::string path_;
};

// Issue #856: a built-in radio (wlan0) carrying a hotspot on its virtual ap0,
// which reports the same permanent MAC, plus a USB adapter (wlan1).
constexpr const char* kBuiltinMac = "aa:aa:aa:aa:aa:01";
constexpr const char* kUsbMac = "bb:bb:bb:bb:bb:02";
WifiDeviceRoles dual_radio_roles() {
    WifiDeviceRoles roles{"/client", "wlan0", "/ap", "ap0", 3, {}};
    roles.adapters = {WifiAdapter{"/client", "wlan0", kBuiltinMac, false}, WifiAdapter{"/ap", "ap0", kBuiltinMac, true},
                      WifiAdapter{"/usb", "wlan1", kUsbMac, false}};
    return roles;
}

nlohmann::json saved_profile(const std::string& ssid, const std::string& mode = "infrastructure",
                             std::optional<std::string> id = std::string("Saved"), std::string uuid = "uuid-1") {
    nlohmann::json connection = {{"uuid", std::move(uuid)}};
    if (id) connection["id"] = *id;
    return {{"connection", std::move(connection)}, {"802-11-wireless", {{"ssid", ssid}, {"mode", mode}}}};
}

nlohmann::json pinned_profile(const std::string& ssid, const std::string& uuid, const std::string& interface_name,
                              const std::string& mode = "infrastructure") {
    auto profile = saved_profile(ssid, mode, std::string(ssid), uuid);
    if (!interface_name.empty()) profile["connection"]["interface-name"] = interface_name;
    return profile;
}

const WifiSettingValue& setting(const WifiSettings& settings, const std::string& section, const std::string& key) {
    const auto section_it =
        std::find_if(settings.begin(), settings.end(), [&](const auto& item) { return item.first == section; });
    EXPECT(section_it != settings.end());
    const auto value_it = std::find_if(section_it->second.begin(), section_it->second.end(),
                                       [&](const auto& item) { return item.first == key; });
    EXPECT(value_it != section_it->second.end());
    return value_it->second;
}

bool has_setting(const WifiSettings& settings, const std::string& section, const std::string& key) {
    const auto section_it =
        std::find_if(settings.begin(), settings.end(), [&](const auto& item) { return item.first == section; });
    return section_it != settings.end() && std::any_of(section_it->second.begin(), section_it->second.end(),
                                                       [&](const auto& item) { return item.first == key; });
}

bool has_section(const WifiSettings& settings, const std::string& section) {
    return std::any_of(settings.begin(), settings.end(), [&](const auto& item) { return item.first == section; });
}

std::string connection_id(const WifiSettings& settings) { return setting(settings, "connection", "id").string_value; }

// ---- the fake NetworkManager bus (issue #2898) ----------------------------------

using alpacahttp::test::DBusValue;
using alpacahttp::test::fake_nm_bus;
using alpacahttp::test::FakeNmBus;
using alpacahttp::test::find_setting;
using alpacahttp::test::from_value;
using alpacahttp::test::NmSection;
using alpacahttp::test::NmSettings;

constexpr const char* kNm = "org.freedesktop.NetworkManager";
constexpr const char* kNmRoot = "/org/freedesktop/NetworkManager";
constexpr const char* kDeviceIface = "org.freedesktop.NetworkManager.Device";
constexpr const char* kWirelessIface = "org.freedesktop.NetworkManager.Device.Wireless";
constexpr const char* kApIface = "org.freedesktop.NetworkManager.AccessPoint";
constexpr const char* kSettingsRoot = "/org/freedesktop/NetworkManager/Settings";
constexpr const char* kSettingsIface = "org.freedesktop.NetworkManager.Settings";
constexpr const char* kConnIface = "org.freedesktop.NetworkManager.Settings.Connection";
constexpr const char* kActiveIface = "org.freedesktop.NetworkManager.Connection.Active";
constexpr std::uint32_t kCaps2And5AndAp = 0x200 | 0x400 | 0x40;

// A clean model for one case; throws when the previous case leaked a bus, message, error or socket.
FakeNmBus& fresh_nm() {
    auto& nm = fake_nm_bus();
    nm.reset();
    return nm;
}

// Nothing the manager took from the bus or the kernel is still held.
bool quiet(const FakeNmBus& nm) {
    return nm.live_buses() == 0 && nm.live_messages() == 0 && nm.live_errors() == 0 && nm.live_slots() == 0 &&
           nm.nl.open_sockets() == 0;
}

NmSettings nm_profile(const std::string& id, const std::string& uuid, const std::string& ssid,
                      const std::string& mode = "infrastructure", const std::string& interface_name = "") {
    NmSection connection{
        {"id", DBusValue::s(id)}, {"uuid", DBusValue::s(uuid)}, {"type", DBusValue::s("802-11-wireless")}};
    if (!interface_name.empty()) connection.emplace_back("interface-name", DBusValue::s(interface_name));
    return {{"connection", std::move(connection)},
            {"802-11-wireless", {{"ssid", DBusValue::bytes(ssid)}, {"mode", DBusValue::s(mode)}}}};
}

void add_setting(NmSettings& settings, const std::string& section, const std::string& key, DBusValue value) {
    for (auto& [name, entries] : settings) {
        if (name == section) {
            entries.emplace_back(key, std::move(value));
            return;
        }
    }
    settings.push_back({section, {{key, std::move(value)}}});
}

// The settings the manager sent in the last call of `member` (AddConnection or Update).
NmSettings sent_settings(const FakeNmBus& nm, std::string_view member) {
    const auto* call = nm.last(member);
    EXPECT(call != nullptr && call->args.size() == 1);
    return from_value(call->args[0]);
}

std::string text_of(const NmSettings& settings, std::string_view section, std::string_view key) {
    const DBusValue* v = find_setting(settings, section, key);
    return v ? v->text : std::string("<absent>");
}

// Every key of a profile with its type and value, to compare a whole profile before and after.
std::string flat(const DBusValue& v) {
    std::string out = v.sig + ":" + v.text + ":" + std::to_string(v.number);
    for (const auto& item : v.items) out += "[" + flat(item) + "]";
    return out;
}

std::map<std::string, std::string> flat(const NmSettings& settings) {
    std::map<std::string, std::string> out;
    for (const auto& [section, entries] : settings) {
        for (const auto& [key, value] : entries) out[std::string(section).append(".").append(key)] = flat(value);
    }
    return out;
}

DBusValue string_list(const std::string& value) { return DBusValue::array("s", {DBusValue::s(value)}); }

DBusValue address_data(const std::string& address, std::uint32_t prefix) {
    return DBusValue::array(
        "a{sv}", {DBusValue::array(
                     "{sv}", {DBusValue::entry(DBusValue::s("address"), DBusValue::variant(DBusValue::s(address))),
                              DBusValue::entry(DBusValue::s("prefix"), DBusValue::variant(DBusValue::u(prefix)))})});
}

// The hotspot profile an OpenAstro image ships (issue #4355): every setting AlpacaBridge does not own is set.
NmSettings image_hotspot() {
    NmSettings hotspot = nm_profile("OpenAstro-AP", "uuid-ap", "OpenAstro-65CD", "ap", "wlan0");
    add_setting(hotspot, "connection", "autoconnect", DBusValue::b(true));
    add_setting(hotspot, "connection", "autoconnect-priority", DBusValue::i(-10));
    add_setting(hotspot, "802-11-wireless", "band", DBusValue::s("bg"));
    add_setting(hotspot, "802-11-wireless", "channel", DBusValue::u(6));
    add_setting(hotspot, "802-11-wireless-security", "key-mgmt", DBusValue::s("wpa-psk"));
    add_setting(hotspot, "802-11-wireless-security", "pmf", DBusValue::i(1));
    add_setting(hotspot, "802-11-wireless-security", "proto", string_list("rsn"));
    add_setting(hotspot, "802-11-wireless-security", "pairwise", string_list("ccmp"));
    add_setting(hotspot, "802-11-wireless-security", "group", string_list("ccmp"));
    add_setting(hotspot, "802-11-wireless-security", "psk", DBusValue::s("stored-secret"));
    add_setting(hotspot, "ipv4", "method", DBusValue::s("shared"));
    add_setting(hotspot, "ipv4", "address-data", address_data("172.24.1.1", 24));
    add_setting(hotspot, "ipv6", "method", DBusValue::s("disabled"));
    return hotspot;
}

void remove_setting(NmSettings& settings, const std::string& section, const std::string& key) {
    for (auto& [name, entries] : settings) {
        if (name == section) std::erase_if(entries, [&](const auto& entry) { return entry.first == key; });
    }
}

void replace_setting(NmSettings& settings, const std::string& section, const std::string& key, DBusValue value) {
    remove_setting(settings, section, key);
    add_setting(settings, section, key, std::move(value));
}

template <class F>
std::string wifi_error(F&& f) {
    try {
        f();
    } catch (const WifiError& e) {
        return e.what();
    }
    return {};
}

void write_text(const std::string& path, const std::string& text) { std::ofstream(path) << text; }

// Appends a value tree to a message through the sd-bus calls a caller would make.
void append_tree(sd_bus_message* m, const DBusValue& v) {
    switch (v.sig[0]) {
        case 's':
        case 'o':
            EXPECT(sd_bus_message_append(m, v.sig.c_str(), v.text.c_str()) > 0);
            break;
        case 'b':
        case 'i':
            EXPECT(sd_bus_message_append(m, v.sig.c_str(), static_cast<int>(v.number)) > 0);
            break;
        case 'u':
            EXPECT(sd_bus_message_append(m, "u", static_cast<std::uint32_t>(v.number)) > 0);
            break;
        case 'a':
            if (v.sig == "ay") {
                EXPECT(sd_bus_message_append_array(m, 'y', v.text.data(), v.text.size()) >= 0);
                break;
            }
            EXPECT(sd_bus_message_open_container(m, 'a', v.contents.c_str()) >= 0);
            for (const auto& item : v.items) append_tree(m, item);
            EXPECT(sd_bus_message_close_container(m) >= 0);
            break;
        default:  // v or {}
            EXPECT(sd_bus_message_open_container(m, v.sig[0] == 'v' ? 'v' : 'e', v.contents.c_str()) >= 0);
            for (const auto& item : v.items) append_tree(m, item);
            EXPECT(sd_bus_message_close_container(m) >= 0);
            break;
    }
}

// One nl80211 interface known to if_nametoindex and to the kernel's GET_INTERFACE.
void add_nl_interface(FakeNmBus& nm, const std::string& name, unsigned index, std::uint32_t iftype,
                      bool wireless = true) {
    nm.nl.interfaces.push_back({name, index, iftype, wireless});
}

// A raw generic-netlink request, built here so the fake's own cases do not use the manager's builder.
std::vector<char> genl_request(std::uint16_t type, std::uint16_t flags, std::uint8_t cmd, std::uint16_t attr_type,
                               const void* data, std::uint16_t size) {
    std::vector<char> out(NLMSG_SPACE(GENL_HDRLEN) + NLA_HDRLEN + NLA_ALIGN(size), 0);
    auto* header = reinterpret_cast<nlmsghdr*>(out.data());
    header->nlmsg_len = static_cast<std::uint32_t>(out.size());
    header->nlmsg_type = type;
    header->nlmsg_flags = flags;
    header->nlmsg_seq = 7;
    auto* genl = reinterpret_cast<genlmsghdr*>(NLMSG_DATA(header));
    genl->cmd = cmd;
    genl->version = 1;
    auto* attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(genl) + GENL_HDRLEN);
    attr->nla_type = attr_type;
    attr->nla_len = static_cast<std::uint16_t>(NLA_HDRLEN + size);
    std::memcpy(reinterpret_cast<char*>(attr) + NLA_HDRLEN, data, size);
    return out;
}

// The message type of each datagram waiting on fd (-1 for an error number, then the error).
std::vector<int> drain_types(int fd, std::vector<int>* errors = nullptr) {
    std::vector<int> types;
    char buffer[65536];
    for (;;) {
        const ssize_t n = recv(fd, buffer, sizeof buffer, 0);
        if (n < 0) break;
        const auto* header = reinterpret_cast<const nlmsghdr*>(buffer);
        types.push_back(header->nlmsg_type);
        if (header->nlmsg_type == NLMSG_ERROR && errors) {
            errors->push_back(static_cast<const nlmsgerr*>(NLMSG_DATA(header))->error);
        }
    }
    return types;
}

}  // namespace

int main() {
    {
        // case: WifiManager saves new profile IDs and exact SSID bytes
        const std::vector<std::pair<std::string, std::string>> cases = {{"HomeNet", "HomeNet"},
                                                                        {"\xc3\xa9", "\xc3\xa9"},
                                                                        {std::string("\xff", 1), "Wi-Fi ff"},
                                                                        {std::string("a\0b", 3), "Wi-Fi 610062"},
                                                                        {std::string(32, 'x'), std::string(32, 'x')}};
        for (const auto& [ssid, expected_id] : cases) {
            FakeWifiProfileBackend backend;
            WifiManager manager("unused", backend);
            const auto result = manager.save_profile(ssid, "password1", false, -7);
            EXPECT(backend.connection_reads == 1);
            EXPECT(backend.role_reads == 1);
            EXPECT(backend.add_calls == 1);
            EXPECT(backend.patch_calls == 0);
            EXPECT(!has_section(backend.added_settings, "ipv4"));
            const auto& id = setting(backend.added_settings, "connection", "id");
            EXPECT(id.type == 's');
            EXPECT(id.string_value == expected_id);
            const auto& connection_type = setting(backend.added_settings, "connection", "type");
            EXPECT(connection_type.type == 's');
            EXPECT(connection_type.string_value == "802-11-wireless");
            const auto& wire_ssid = setting(backend.added_settings, "802-11-wireless", "ssid");
            EXPECT(wire_ssid.type == 'y');
            EXPECT(wire_ssid.bytes == std::vector<std::uint8_t>(ssid.begin(), ssid.end()));
            const auto& mode = setting(backend.added_settings, "802-11-wireless", "mode");
            EXPECT(mode.type == 's');
            EXPECT(mode.string_value == "infrastructure");
            const auto& autoconnect = setting(backend.added_settings, "connection", "autoconnect");
            EXPECT(autoconnect.type == 'b');
            EXPECT(!autoconnect.boolean_value);
            EXPECT(setting(backend.added_settings, "connection", "autoconnect-priority").type == 'i');
            EXPECT(setting(backend.added_settings, "connection", "autoconnect-priority").integer_value == -7);
            EXPECT((result == nlohmann::json{{"Id", expected_id},
                                             {"Ssid", ssid},
                                             {"SsidHex", alpacahttp::util::ssid_to_hex(ssid)},
                                             {"Autoconnect", false},
                                             {"Priority", -7}}));
        }
    }

    {
        // case: WifiManager updates an exact profile and preserves its identity
        FakeWifiProfileBackend backend;
        backend.connections.emplace_back("/saved/ap", saved_profile(std::string("\xff", 1), "ap"));
        backend.connections.emplace_back("/saved/other", saved_profile(std::string("\xfe", 1)));
        backend.connections.emplace_back("/saved/replacement", saved_profile("\xef\xbf\xbd"));
        backend.connections.emplace_back(
            "/saved/exact", saved_profile(std::string("\xff", 1), "infrastructure", "Custom ID", "uuid-custom"));
        WifiManager manager("unused", backend);

        const auto result = manager.save_profile(std::string("\xff", 1), "", true, 4);
        EXPECT(backend.add_calls == 0);
        EXPECT(backend.patch_calls == 1);
        EXPECT(backend.updated_path == "/saved/exact");
        const auto& autoconnect = setting(backend.patched_overrides, "connection", "autoconnect");
        EXPECT(autoconnect.type == 'b');
        EXPECT(autoconnect.boolean_value);
        const auto& priority = setting(backend.patched_overrides, "connection", "autoconnect-priority");
        EXPECT(priority.type == 'i');
        EXPECT(priority.integer_value == 4);
        // Identity is left as stored, never rewritten.
        EXPECT(!has_setting(backend.patched_overrides, "connection", "id"));
        EXPECT(!has_setting(backend.patched_overrides, "connection", "uuid"));
        EXPECT(!has_section(backend.patched_overrides, "802-11-wireless"));
        EXPECT((result == nlohmann::json{{"Id", "Custom ID"},
                                         {"Ssid", std::string("\xff", 1)},
                                         {"SsidHex", "ff"},
                                         {"Autoconnect", true},
                                         {"Priority", 4}}));
    }

    {
        // case: WifiManager supplies a safe ID when an existing profile has none
        FakeWifiProfileBackend backend;
        backend.connections.emplace_back(
            "/saved/no-id", saved_profile(std::string("a\0b", 3), "infrastructure", std::nullopt, "uuid-no-id"));
        WifiManager manager("unused", backend);
        const auto result = manager.save_profile(std::string("a\0b", 3), "", true, 0);
        EXPECT(backend.patch_calls == 1);
        EXPECT(connection_id(backend.patched_overrides) == "Wi-Fi 610062");
        EXPECT(!has_setting(backend.patched_overrides, "connection", "uuid"));
        EXPECT(result["Id"] == "Wi-Fi 610062");
    }

    {
        // case: WifiManager preserves security settings and never returns secrets
        FakeWifiProfileBackend new_open_backend;
        WifiManager new_open_manager("unused", new_open_backend);
        const auto open_result = new_open_manager.save_profile("OpenNet", "", true, 0);
        EXPECT(!has_section(new_open_backend.added_settings, "802-11-wireless-security"));
        EXPECT(!open_result.contains("Passphrase"));

        FakeWifiProfileBackend existing_backend;
        auto secured = saved_profile("SecureNet");
        secured["802-11-wireless-security"] = {{"key-mgmt", "wpa-psk"}};
        existing_backend.connections.emplace_back("/saved/secured", std::move(secured));
        WifiManager existing_manager("unused", existing_backend);
        const auto retained_result = existing_manager.save_profile("SecureNet", "", true, 0);
        EXPECT(!has_section(existing_backend.patched_overrides, "802-11-wireless-security"));
        EXPECT(!retained_result.contains("Passphrase"));

        FakeWifiProfileBackend password_backend;
        WifiManager password_manager("unused", password_backend);
        const auto password_result = password_manager.save_profile("SecureNet", "password1", true, 0);
        const auto& connection_type = setting(password_backend.added_settings, "connection", "type");
        EXPECT(connection_type.type == 's');
        EXPECT(connection_type.string_value == "802-11-wireless");
        const auto& key_mgmt_new = setting(password_backend.added_settings, "802-11-wireless-security", "key-mgmt");
        EXPECT(key_mgmt_new.type == 's');
        EXPECT(key_mgmt_new.string_value == "wpa-psk");
        const auto& psk = setting(password_backend.added_settings, "802-11-wireless-security", "psk");
        EXPECT(psk.type == 's');
        EXPECT(psk.string_value == "password1");
        EXPECT(!password_result.contains("Passphrase"));

        FakeWifiProfileBackend replacement_backend;
        auto replacement = saved_profile("SecureNet", "infrastructure", "Saved SecureNet", "uuid-secure");
        replacement["802-11-wireless-security"] = {{"key-mgmt", "wpa-psk"}};
        replacement_backend.connections.emplace_back("/saved/secure", std::move(replacement));
        WifiManager replacement_manager("unused", replacement_backend);
        const auto replacement_result = replacement_manager.save_profile("SecureNet", "newpassword1", true, 3);
        EXPECT(replacement_backend.add_calls == 0);
        EXPECT(replacement_backend.patch_calls == 1);
        EXPECT(replacement_backend.updated_path == "/saved/secure");
        EXPECT(!has_setting(replacement_backend.patched_overrides, "connection", "id"));
        EXPECT(!has_setting(replacement_backend.patched_overrides, "connection", "uuid"));
        // The stored key-mgmt stays; only the secret changes.
        EXPECT(!has_setting(replacement_backend.patched_overrides, "802-11-wireless-security", "key-mgmt"));
        const auto& replacement_psk = setting(replacement_backend.patched_overrides, "802-11-wireless-security", "psk");
        EXPECT(replacement_psk.type == 's');
        EXPECT(replacement_psk.string_value == "newpassword1");
        EXPECT(!replacement_result.contains("Passphrase"));
    }

    {
        // case: WifiManager keeps every stored setting when it edits an existing profile
        using alpacahttp::util::detail::WifiSettingSection;
        FakeWifiProfileBackend backend;
        auto profile = saved_profile("RealNet", "infrastructure", "Real Net", "uuid-real");
        profile["802-11-wireless-security"] = {{"key-mgmt", "sae"}};
        backend.connections.emplace_back("/saved/real", profile);
        backend.stored["/saved/real"] = {
            {"connection",
             {{"id", WifiSettingValue::str("Real Net")},
              {"type", WifiSettingValue::str("802-11-wireless")},
              {"uuid", WifiSettingValue::str("uuid-real")}}},
            {"802-11-wireless",
             {{"ssid", WifiSettingValue::bytearr("RealNet")},
              {"mode", WifiSettingValue::str("infrastructure")},
              {"bssid", WifiSettingValue::str("00:11:22:33:44:55")}}},
            {"802-11-wireless-security", {{"key-mgmt", WifiSettingValue::str("sae")}}},
            {"ipv4", {{"method", WifiSettingValue::str("manual")}, {"gateway", WifiSettingValue::str("192.0.2.1")}}},
            {"802-1x", {{"identity", WifiSettingValue::str("observer")}}}};
        WifiManager manager("unused", backend);
        manager.save_profile("RealNet", "", false, 7);
        const auto& kept = backend.stored["/saved/real"];
        EXPECT(setting(kept, "ipv4", "method").string_value == "manual");
        EXPECT(setting(kept, "ipv4", "gateway").string_value == "192.0.2.1");
        EXPECT(setting(kept, "802-11-wireless", "bssid").string_value == "00:11:22:33:44:55");
        EXPECT(setting(kept, "802-1x", "identity").string_value == "observer");
        EXPECT(setting(kept, "802-11-wireless-security", "key-mgmt").string_value == "sae");
        EXPECT(setting(kept, "connection", "uuid").string_value == "uuid-real");
        EXPECT(setting(kept, "connection", "id").string_value == "Real Net");
        EXPECT(!setting(kept, "connection", "autoconnect").boolean_value);
        EXPECT(setting(kept, "connection", "autoconnect-priority").integer_value == 7);
    }

    {
        // case: WifiManager sets a new passphrase on an existing profile and keeps its other sections
        FakeWifiProfileBackend backend;
        auto profile = saved_profile("RealNet");
        profile["802-11-wireless-security"] = {{"key-mgmt", "sae"}};
        backend.connections.emplace_back("/saved/real", profile);
        backend.stored["/saved/real"] = {
            {"connection", {{"id", WifiSettingValue::str("Saved")}, {"uuid", WifiSettingValue::str("uuid-1")}}},
            {"802-11-wireless-security", {{"key-mgmt", WifiSettingValue::str("sae")}}},
            {"ipv4", {{"method", WifiSettingValue::str("manual")}}},
            {"802-1x", {{"identity", WifiSettingValue::str("observer")}}}};
        WifiManager manager("unused", backend);
        manager.save_profile("RealNet", "newpassword1", true, 0);
        const auto& kept = backend.stored["/saved/real"];
        EXPECT(setting(kept, "802-11-wireless-security", "psk").string_value == "newpassword1");
        EXPECT(setting(kept, "802-11-wireless-security", "key-mgmt").string_value == "sae");
        EXPECT(setting(kept, "ipv4", "method").string_value == "manual");
        EXPECT(setting(kept, "802-1x", "identity").string_value == "observer");

        // An open profile that gains a passphrase becomes wpa-psk.
        FakeWifiProfileBackend open_backend;
        open_backend.connections.emplace_back("/saved/open", saved_profile("OpenNet"));
        WifiManager open_manager("unused", open_backend);
        open_manager.save_profile("OpenNet", "newpassword1", true, 0);
        EXPECT(setting(open_backend.patched_overrides, "802-11-wireless-security", "key-mgmt").string_value ==
               "wpa-psk");
        EXPECT(setting(open_backend.patched_overrides, "802-11-wireless-security", "psk").string_value ==
               "newpassword1");
    }

    {
        // case: WifiManager pins dual-interface profiles to the client interface
        FakeWifiProfileBackend dual;
        dual.roles = {"/client", "wlan0", "/ap", "ap0", 2};
        WifiManager dual_manager("unused", dual);
        dual_manager.save_profile("Dual", "", true, 0);
        const auto& interface_name = setting(dual.added_settings, "connection", "interface-name");
        EXPECT(interface_name.type == 's');
        EXPECT(interface_name.string_value == "wlan0");

        FakeWifiProfileBackend single;
        single.roles = {"/client", "wlan0", "/client", "wlan0", 1};
        WifiManager single_manager("unused", single);
        single_manager.save_profile("Single", "", true, 0);
        EXPECT(!has_setting(single.added_settings, "connection", "interface-name"));

        FakeWifiProfileBackend missing_interface;
        missing_interface.roles = {"/client", "", "/ap", "ap0", 2};
        WifiManager missing_manager("unused", missing_interface);
        missing_manager.save_profile("NoInterface", "", true, 0);
        EXPECT(!has_setting(missing_interface.added_settings, "connection", "interface-name"));
    }

    {
        // case: WifiManager validates profile inputs before backend access
        struct InvalidProfile {
            std::string ssid;
            std::string passphrase;
            std::string expected_error;
        };
        for (const auto& invalid : std::vector<InvalidProfile>{
                 {"", "", "Ssid must be 1-32 bytes"},
                 {std::string(33, 'x'), "", "Ssid must be 1-32 bytes"},
                 {"Home", "1234567", "Passphrase must be 8-63 characters (or empty for open networks)"},
                 {"Home", std::string(64, 'p'), "Passphrase must be 8-63 characters (or empty for open networks)"},
                 // #2292: a NUL inside a passphrase of valid length would reach NetworkManager cut short.
                 {"Home", std::string("pass\0word", 9), "Passphrase must not contain a NUL byte"}}) {
            FakeWifiProfileBackend backend;
            WifiManager manager("unused", backend);
            bool rejected = false;
            try {
                manager.save_profile(invalid.ssid, invalid.passphrase, true, 0);
            } catch (const WifiError& error) {
                rejected = true;
                EXPECT(std::string(error.what()) == invalid.expected_error);
            }
            EXPECT(rejected);
            EXPECT(backend.connection_reads == 0);
            EXPECT(backend.role_reads == 0);
            EXPECT(backend.add_calls == 0);
            EXPECT(backend.patch_calls == 0);
        }
        FakeWifiProfileBackend backend;
        WifiManager manager("unused", backend);
        manager.save_profile(std::string(32, 'x'), std::string(63, 'p'), true, 0);
        EXPECT(backend.add_calls == 1);
    }

    {
        // case: WifiManager propagates profile backend failures without success
        for (const auto failure : {FakeWifiProfileBackend::Failure::Connections, FakeWifiProfileBackend::Failure::Roles,
                                   FakeWifiProfileBackend::Failure::Add}) {
            FakeWifiProfileBackend backend;
            backend.failure = failure;
            WifiManager manager("unused", backend);
            bool rejected = false;
            try {
                manager.save_profile("New", "", true, 0);
            } catch (const WifiError&) {
                rejected = true;
            }
            EXPECT(rejected);
            EXPECT(backend.add_calls == (failure == FakeWifiProfileBackend::Failure::Add ? 1 : 0));
            EXPECT(backend.connection_reads == 1);
            EXPECT(backend.role_reads == (failure == FakeWifiProfileBackend::Failure::Connections ? 0 : 1));
            EXPECT(backend.patch_calls == 0);
        }
        FakeWifiProfileBackend backend;
        backend.connections.emplace_back("/saved", saved_profile("Existing"));
        backend.failure = FakeWifiProfileBackend::Failure::Update;
        WifiManager manager("unused", backend);
        bool rejected = false;
        try {
            manager.save_profile("Existing", "", true, 0);
        } catch (const WifiError&) {
            rejected = true;
        }
        EXPECT(rejected);
        EXPECT(backend.add_calls == 0);
        EXPECT(backend.patch_calls == 1);
    }

    {
        // case: WifiManager country guard cannot reach NetworkManager in injected mode
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        WifiManager manager(dir.path(), backend);
        bool country_required = false;
        try {
            manager.set_ap("TestAP", "password1", "a", 0, true);
        } catch (const WifiError& error) {
            country_required = std::string(error.what()).find("regulatory country") != std::string::npos;
        }
        EXPECT(country_required);

        {
            std::ofstream country(std::filesystem::path(dir.path()) / "wifi_country");
            country << "US\n";
        }
        bool injected_operation_refused = false;
        try {
            manager.set_ap("TestAP", "password1", "a", 0, true);
        } catch (const WifiError& error) {
            injected_operation_refused =
                std::string(error.what()).find("injected Wi-Fi profile backend") != std::string::npos;
        }
        EXPECT(injected_operation_refused);
        EXPECT(backend.connection_reads == 0);
        EXPECT(backend.role_reads == 0);
        EXPECT(backend.add_calls == 0);
        EXPECT(backend.patch_calls == 0);
    }

    {
        // case: WifiManager persist_country replaces the file atomically and reports a failed write
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        WifiManager manager(dir.path(), backend);
        const auto country = std::filesystem::path(dir.path()) / "wifi_country";
        std::filesystem::create_symlink("/dev/full", country);
        bool threw = false;
        try {
            WifiManagerTestAccess::persist_country(manager, "US");
        } catch (const WifiError&) {
            threw = true;
        }
        // Bounded read: before the fix the path is still the /dev/full symlink, which reads as endless NULs.
        char stored[3] = {};
        std::ifstream in(country);
        in.read(stored, 2);
        EXPECT(threw || std::string(stored) == "US");
    }

    {
        // case: set_ap refuses a NUL in the passphrase before backend access (#2292)
        FakeWifiProfileBackend backend;
        WifiManager manager("unused", backend);
        std::string message;
        try {
            manager.set_ap("Hotspot", std::string("pass\0word", 9), "bg", 0, true);
        } catch (const WifiError& e) {
            message = e.what();
        }
        EXPECT(message == "Passphrase must not contain a NUL byte");
        EXPECT(backend.connection_reads == 0 && backend.add_calls == 0 && backend.patch_calls == 0);
    }

    {
        // case: set_ap refuses an empty passphrase unless a secured hotspot profile exists (#1715)
        // {open profile, enabled}: no profile refuses even a disabled hotspot; an open one refuses to start.
        for (const auto& [has_open_profile, enabled] :
             {std::pair{false, true}, std::pair{false, false}, std::pair{true, true}}) {
            FakeWifiProfileBackend backend;
            if (has_open_profile) backend.connections.emplace_back("/saved/ap", saved_profile("Hotspot", "ap"));
            WifiManager manager("unused", backend);
            std::string message;
            try {
                manager.set_ap("Hotspot", "", "bg", 0, enabled);
            } catch (const WifiError& e) {
                message = e.what();
            }
            EXPECT(message.find("Passphrase") != std::string::npos);
            EXPECT(backend.add_calls == 0 && backend.patch_calls == 0);
        }
    }

    {
        // case: set_ap lets an empty passphrase past the check on a secured hotspot profile (#1715)
        FakeWifiProfileBackend backend;
        auto secured = saved_profile("Hotspot", "ap");
        secured["802-11-wireless-security"] = {{"key-mgmt", "wpa-psk"}};
        backend.connections.emplace_back("/saved/ap", std::move(secured));
        WifiManager manager("unused", backend);
        std::string message;
        try {
            manager.set_ap("Hotspot", "", "bg", 0, true);
        } catch (const WifiError& e) {
            message = e.what();
        }
        EXPECT(message.find("Passphrase") == std::string::npos);
        EXPECT(message.find("injected") != std::string::npos);
    }

    {
        // case: set_ap lets an empty passphrase turn off an open hotspot profile (#1715)
        FakeWifiProfileBackend backend;
        backend.connections.emplace_back("/saved/ap", saved_profile("Hotspot", "ap"));
        WifiManager manager("unused", backend);
        std::string message;
        try {
            manager.set_ap("Hotspot", "", "bg", 0, false);
        } catch (const WifiError& e) {
            message = e.what();
        }
        EXPECT(message.find("Passphrase") == std::string::npos);
        EXPECT(message.find("injected") != std::string::npos);
    }

    {
        // case: WifiManager pins a new profile to the preferred client adapter and keeps the choice (#856)
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        {
            WifiManager manager(dir.path(), backend);
            const auto set = manager.set_client_adapter("BB:BB:BB:BB:BB:02");
            EXPECT(set.value("PreferredMac", "") == kUsbMac);
            EXPECT(set.value("Device", "") == "wlan1");
            manager.save_profile("Home", "", true, 0);
            EXPECT(setting(backend.added_settings, "connection", "interface-name").string_value == "wlan1");
        }
        // A new manager (a restart) reads the stored MAC, never an interface name.
        WifiManager restarted(dir.path(), backend);
        backend.roles.adapters[2].interface = "wlan7";  // a udev rename of the same dongle
        restarted.save_profile("Cabin", "", true, 0);
        EXPECT(setting(backend.added_settings, "connection", "interface-name").string_value == "wlan7");
    }

    {
        // case: WifiManager falls back to the automatic pick when the preferred adapter is absent (#856)
        TemporaryDirectory dir;
        { std::ofstream(dir.path() + "/wifi_client_adapter") << "cc:cc:cc:cc:cc:03\n"; }
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        WifiManager manager(dir.path(), backend);
        manager.save_profile("Home", "", true, 0);
        EXPECT(setting(backend.added_settings, "connection", "interface-name").string_value == "wlan0");
        std::string note;
        const auto roles =
            alpacahttp::util::detail::apply_client_preference(dual_radio_roles(), "cc:cc:cc:cc:cc:03", note);
        EXPECT(roles.client_if == "wlan0");
        EXPECT(note.find("cc:cc:cc:cc:cc:03") != std::string::npos);
        EXPECT(note.find("wlan0") != std::string::npos);
        // The built-in radio's MAC is shared by its hotspot interface; the client is never the hotspot one,
        // even when NetworkManager lists the hotspot interface first.
        auto ap_first = dual_radio_roles();
        std::swap(ap_first.adapters[0], ap_first.adapters[1]);
        const auto builtin = alpacahttp::util::detail::apply_client_preference(ap_first, kBuiltinMac, note);
        EXPECT(builtin.client_if == "wlan0" && note.empty());
    }

    {
        // case: an absent preferred adapter is logged once at INFO, not on every lookup (#856)
        struct LoggingRestore {
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~LoggingRestore() {
                alpacacore::logging::set_log_sink(sink);
                alpacacore::logging::set_log_level(level);
            }
        } logging_restore;
        std::vector<std::pair<alpacacore::logging::LogLevel, std::string>> captured;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                captured.emplace_back(level, std::string(message));
            });
        TemporaryDirectory dir;
        { std::ofstream(dir.path() + "/wifi_client_adapter") << "cc:cc:cc:cc:cc:03\n"; }
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        WifiManager manager(dir.path(), backend);
        manager.save_profile("Home", "", true, 0);
        manager.save_profile("Cabin", "", true, 0);
        int info_notes = 0;
        for (const auto& [level, message] : captured) {
            if (message.find("cc:cc:cc:cc:cc:03") == std::string::npos) continue;
            EXPECT(level == alpacacore::logging::LogLevel::Info);
            ++info_notes;
        }
        EXPECT(info_notes == 1);
        for (const auto& [level, message] : captured) {
            EXPECT(level != alpacacore::logging::LogLevel::Warn && level != alpacacore::logging::LogLevel::Error);
        }
    }

    {
        // case: setting the client adapter re-pins saved client profiles and leaves the hotspot profile alone (#856)
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        backend.connections.emplace_back("/saved/home", pinned_profile("Home", "uuid-home", "wlan0"));
        backend.connections.emplace_back("/saved/cabin", pinned_profile("Cabin", "uuid-cabin", ""));
        backend.connections.emplace_back("/saved/moved", pinned_profile("Moved", "uuid-moved", "wlan1"));
        backend.connections.emplace_back("/saved/ap", pinned_profile("Hotspot", "uuid-ap", "ap0", "ap"));
        WifiManager manager(dir.path(), backend);
        manager.set_client_adapter(kUsbMac);
        EXPECT((backend.patched_paths == std::vector<std::string>{"/saved/home", "/saved/cabin"}));
        // Only interface-name is written: every other key of the profile stays as stored (issue #1690).
        EXPECT(backend.patched_overrides.size() == 1 && backend.patched_overrides[0].first == "connection" &&
               backend.patched_overrides[0].second.size() == 1);
        EXPECT(setting(backend.patched_overrides, "connection", "interface-name").string_value == "wlan1");
        EXPECT(backend.add_calls == 0);
    }

    {
        // case: the client adapter refuses a malformed MAC, an unlisted MAC and the hotspot's own interface (#856)
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        backend.roles.adapters[1].mac = "dd:dd:dd:dd:dd:04";  // a hotspot interface with a MAC of its own
        WifiManager manager(dir.path(), backend);
        const auto refused = [&](const std::string& mac) {
            try {
                manager.set_client_adapter(mac);
            } catch (const WifiError& e) {
                return std::string(e.what());
            }
            return std::string();
        };
        for (const char* malformed : {"bb:bb:bb:bb:bb", "bb-bb-bb-bb-bb-02", "bb:bb:bb:bb:bb:0g", "wlan1"}) {
            EXPECT(refused(malformed).find("six hex pairs") != std::string::npos);
        }
        EXPECT(backend.role_reads == 0);  // refused before NetworkManager is asked
        EXPECT(refused("ee:ee:ee:ee:ee:05").find("no Wi-Fi adapter") != std::string::npos);
        EXPECT(refused("dd:dd:dd:dd:dd:04").find("hotspot") != std::string::npos);
        EXPECT(!std::filesystem::exists(dir.path() + "/wifi_client_adapter"));
        EXPECT(backend.patch_calls == 0);
    }

    {
        // case: clearing the client adapter returns saved and new profiles to the automatic pick (#856)
        TemporaryDirectory dir;
        FakeWifiProfileBackend backend;
        backend.roles = dual_radio_roles();
        backend.connections.emplace_back("/saved/home", pinned_profile("Home", "uuid-home", "wlan1"));
        WifiManager manager(dir.path(), backend);
        manager.set_client_adapter(kUsbMac);
        EXPECT(std::filesystem::exists(dir.path() + "/wifi_client_adapter"));
        const auto cleared = manager.set_client_adapter("");
        EXPECT(cleared.value("PreferredMac", "x").empty() && cleared.value("Device", "") == "wlan0");
        EXPECT(!std::filesystem::exists(dir.path() + "/wifi_client_adapter"));
        EXPECT(backend.updated_path == "/saved/home");
        EXPECT(setting(backend.patched_overrides, "connection", "interface-name").string_value == "wlan0");
        manager.save_profile("Cabin", "", true, 0);
        EXPECT(setting(backend.added_settings, "connection", "interface-name").string_value == "wlan0");
    }

    {
        // case: connecting a saved profile re-pins a stale interface name on a dual-radio board only (#856)
        FakeWifiProfileBackend dual;
        dual.roles = dual_radio_roles();
        dual.connections.emplace_back("/saved/home", pinned_profile("Home", "uuid-home", "wlan9"));
        WifiManager dual_manager("unused", dual);
        std::string message;
        try {
            dual_manager.connect_profile("uuid-home");
        } catch (const WifiError& e) {
            message = e.what();
        }
        EXPECT(message.find("injected") != std::string::npos);  // activation needs the real bus
        EXPECT(dual.patched_paths == std::vector<std::string>{"/saved/home"});
        EXPECT(setting(dual.patched_overrides, "connection", "interface-name").string_value == "wlan0");

        FakeWifiProfileBackend single;
        single.roles = {"/client", "wlan0", "/client", "wlan0", 1, {}};
        single.connections.emplace_back("/saved/home", pinned_profile("Home", "uuid-home", "wlan9"));
        WifiManager single_manager("unused", single);
        try {
            single_manager.connect_profile("uuid-home");
        } catch (const WifiError&) {
        }
        EXPECT(single.patch_calls == 0);
    }

    {
        // case: FakeNmBus keeps libsystemd out of the process and counts the bus it hands out
        // Safety (issue #2898): every sd-bus symbol this binary uses is the fake's, so the real library is
        // not loaded and nothing here can reach the host's system bus.
        EXPECT(dlsym(RTLD_DEFAULT, "sd_bus_default_system") == nullptr);
        auto& nm = fresh_nm();
        sd_bus* bus = nullptr;
        EXPECT(sd_bus_open_system(&bus) >= 0 && bus != nullptr);
        EXPECT(nm.live_buses() == 1);
        sd_bus_unref(bus);
        EXPECT(nm.live_buses() == 0);
        nm.script("sd_bus_open_system", {-ECONNREFUSED});
        bus = nullptr;
        EXPECT(sd_bus_open_system(&bus) == -ECONNREFUSED && bus == nullptr);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus shows a dropped connection only to a call or a process, as sd-bus does
        auto& nm = fresh_nm();
        for (const bool by_call : {false, true}) {
            sd_bus* bus = nullptr;
            EXPECT(sd_bus_open_system(&bus) >= 0);
            EXPECT(sd_bus_process(bus, nullptr) == 0 && sd_bus_is_open(bus) == 1);
            nm.drop_buses();
            EXPECT(sd_bus_is_open(bus) == 1);
            if (by_call) {
                int on = 0;
                EXPECT(sd_bus_get_property_trivial(bus, kNm, kNmRoot, kNm, "WirelessEnabled", nullptr, 'b', &on) ==
                       -ECONNRESET);
            } else {
                EXPECT(sd_bus_process(bus, nullptr) == 1);
            }
            EXPECT(sd_bus_is_open(bus) == 0);
            EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "GetDevices", nullptr, nullptr, "") == -ENOTCONN);
            EXPECT(sd_bus_process(bus, nullptr) == 1);  // the Disconnected signal
            EXPECT(sd_bus_process(bus, nullptr) == -ECONNRESET);
            sd_bus_unref(bus);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus reads and builds messages by libsystemd's rules
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        nm.add_device("wlan1");
        NmSettings profile = nm_profile("Home", "uuid-home", "Home");
        add_setting(profile, "ipv4", "dns", DBusValue::array("u", {DBusValue::u(0x08080808)}));
        const std::string conn = nm.add_connection(profile);
        sd_bus* bus = nullptr;
        sd_bus_open_system(&bus);
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "GetDevices", &err, &m, "") >= 0);
        const char* path = nullptr;
        EXPECT(sd_bus_message_read(m, "s", &path) == -ENXIO);  // a type mismatch
        EXPECT(sd_bus_message_enter_container(m, 'a', "s") == -ENXIO);
        EXPECT(sd_bus_message_enter_container(m, 'a', "o") > 0);
        EXPECT(sd_bus_message_read(m, "o", &path) > 0);
        EXPECT(sd_bus_message_exit_container(m) == -EBUSY);  // an unread element: stays inside
        EXPECT(sd_bus_message_read(m, "o", &path) > 0 && std::string(path) == nm.devices[1].path);
        char type = 'x';
        const char* contents = "x";
        EXPECT(sd_bus_message_peek_type(m, &type, &contents) == 0 && type == 0 && contents == nullptr);
        EXPECT(sd_bus_message_read(m, "o", &path) == 0);  // the end of an array reads 0
        EXPECT(sd_bus_message_exit_container(m) > 0);
        EXPECT(sd_bus_message_read(m, "o", &path) == -ENXIO);  // the end of the message does not
        EXPECT(sd_bus_message_exit_container(m) == -ENXIO);
        sd_bus_message_unref(m);

        m = nullptr;
        EXPECT(sd_bus_call_method(bus, kNm, conn.c_str(), kConnIface, "GetSettings", &err, &m, "") >= 0);
        EXPECT(sd_bus_message_enter_container(m, 'a', "{sa{sv}}") > 0);
        EXPECT(sd_bus_message_enter_container(m, 'e', "sa{sv}") > 0);
        const char* name = nullptr;
        EXPECT(sd_bus_message_read(m, "s", &name) > 0 && std::string(name) == "connection");
        EXPECT(sd_bus_message_exit_container(m) == -EBUSY);  // the entry's value is unread
        EXPECT(sd_bus_message_skip(m, "a{sv}") > 0);
        EXPECT(sd_bus_message_exit_container(m) > 0);
        EXPECT(sd_bus_message_skip(m, "{sa{sv}}") > 0);  // 802-11-wireless
        EXPECT(sd_bus_message_enter_container(m, 'e', nullptr) > 0);
        EXPECT(sd_bus_message_read(m, "s", &name) > 0 && std::string(name) == "ipv4");
        EXPECT(sd_bus_message_enter_container(m, 'a', "{sv}") > 0);
        EXPECT(sd_bus_message_enter_container(m, 'e', "sv") > 0);
        EXPECT(sd_bus_message_read(m, "s", &name) > 0 && std::string(name) == "dns");
        EXPECT(sd_bus_message_peek_type(m, &type, &contents) > 0 && type == 'v' && std::string(contents) == "au");
        EXPECT(sd_bus_message_enter_container(m, 'v', "u") == -ENXIO);
        sd_bus_message* copy = nullptr;
        EXPECT(sd_bus_message_new_method_call(bus, &copy, kNm, conn.c_str(), kConnIface, "Update") >= 0);
        EXPECT(sd_bus_message_copy(copy, m, 0) > 0);  // one complete type, and the source moves past it
        EXPECT(sd_bus_message_peek_type(m, &type, &contents) == 0);
        EXPECT(sd_bus_call(bus, copy, 0, &err, nullptr) == -EINVAL);  // an Update of one variant: refused, but seen
        sd_bus_error_free(&err);
        EXPECT(nm.last("Update")->args.size() == 1 && nm.last("Update")->args[0].sig == "v" &&
               nm.last("Update")->args[0].contents == "au");
        sd_bus_message_unref(copy);
        sd_bus_message_unref(m);

        // An empty ay leaves the data pointer as it was, as sd-bus does.
        nm.add_access_point(nm.devices[0].path, "", 2412, 10);
        m = nullptr;
        EXPECT(sd_bus_get_property(bus, kNm, nm.access_points[0].path.c_str(), kApIface, "Ssid", &err, &m, "ay") >= 0);
        const void* data = &nm;
        std::size_t size = 99;
        EXPECT(sd_bus_message_read_array(m, 'y', &data, &size) > 0 && size == 0 && data == &nm);
        sd_bus_message_unref(m);

        // Building: an empty variant cannot close, a variant holds one value, a dict entry needs an array.
        sd_bus_message* call = nullptr;
        EXPECT(sd_bus_message_new_method_call(bus, &call, kNm, conn.c_str(), kConnIface, "Update") >= 0);
        EXPECT(sd_bus_message_open_container(call, 'e', "sv") == -ENXIO);
        EXPECT(sd_bus_message_open_container(call, 'v', "s") >= 0);
        EXPECT(sd_bus_message_close_container(call) == -EINVAL);
        EXPECT(sd_bus_message_append(call, "u", 1u) == -ENXIO);
        EXPECT(sd_bus_message_append(call, "s", "one") > 0);
        EXPECT(sd_bus_message_append(call, "s", "two") == -ENXIO);
        EXPECT(sd_bus_message_close_container(call) >= 0);
        EXPECT(sd_bus_message_close_container(call) == -EINVAL);
        EXPECT(sd_bus_message_open_container(call, 'a', "s") >= 0);
        EXPECT(sd_bus_call(bus, call, 0, &err, nullptr) == -EBADMSG);  // an open container cannot be sent
        sd_bus_message_unref(call);
        sd_bus_unref(bus);
        EXPECT(err.name == nullptr);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus checks property types and interfaces as sd-bus and NetworkManager do
        auto& nm = fresh_nm();
        nm.add_device("wlan0", "AA:AA:AA:AA:AA:01");
        nm.add_device("eth0", "", 0, 1);
        nm.add_access_point(nm.devices[0].path, "Home", 5180, 70);
        sd_bus* bus = nullptr;
        sd_bus_open_system(&bus);
        const std::string wlan0 = nm.devices[0].path;
        sd_bus_error err = SD_BUS_ERROR_NULL;
        char* text = nullptr;
        // ActiveConnection is an object path: reading it as a string fails sd-bus's type check.
        EXPECT(sd_bus_get_property_string(bus, kNm, wlan0.c_str(), kDeviceIface, "ActiveConnection", &err, &text) ==
               -ENXIO);
        EXPECT(text == nullptr && err.name != nullptr && nm.live_errors() == 1);
        sd_bus_error_free(&err);
        EXPECT(err.name == nullptr && nm.live_errors() == 0);
        sd_bus_message* m = nullptr;
        EXPECT(sd_bus_get_property(bus, kNm, wlan0.c_str(), kDeviceIface, "ActiveConnection", &err, &m, "o") >= 0);
        const char* path = nullptr;
        EXPECT(sd_bus_message_read(m, "o", &path) > 0 && std::string(path) == "/");
        sd_bus_message_unref(m);
        EXPECT(sd_bus_get_property_string(bus, kNm, wlan0.c_str(), kWirelessIface, "PermHwAddress", &err, &text) >= 0);
        EXPECT(std::string(text) == "AA:AA:AA:AA:AA:01");
        free(text);
        // The wrong interface, an ethernet device's Wireless interface, an unknown object.
        EXPECT(sd_bus_get_property_string(bus, kNm, wlan0.c_str(), kDeviceIface, "PermHwAddress", &err, &text) ==
               -EINVAL);
        sd_bus_error_free(&err);
        std::uint64_t value = 0;
        EXPECT(sd_bus_get_property_trivial(bus, kNm, nm.devices[1].path.c_str(), kWirelessIface, "WirelessCapabilities",
                                           &err, 'u', &value) == -EINVAL);
        sd_bus_error_free(&err);
        EXPECT(sd_bus_get_property_trivial(bus, kNm, "/org/freedesktop/NetworkManager/Devices/99", kDeviceIface,
                                           "State", &err, 'u', &value) == -EBADR);
        EXPECT(std::string(err.name) == "org.freedesktop.DBus.Error.UnknownObject");
        sd_bus_error_free(&err);
        // A trivial read writes only the asked type's bytes, and only of the property's own type.
        value = 0xffffffffffffff00ULL;
        const char* ap = nm.access_points[0].path.c_str();
        EXPECT(sd_bus_get_property_trivial(bus, kNm, ap, kApIface, "Strength", &err, 'y', &value) >= 0);
        EXPECT(value == 0xffffffffffffff46ULL);
        EXPECT(sd_bus_get_property_trivial(bus, kNm, ap, kApIface, "Strength", &err, 'u', &value) == -ENXIO);
        sd_bus_error_free(&err);
        // A different destination is not NetworkManager.
        EXPECT(sd_bus_get_property_trivial(bus, "org.example.Other", ap, kApIface, "Strength", &err, 'y', &value) < 0);
        sd_bus_error_free(&err);
        // Only WirelessEnabled is writable, and only as a boolean.
        EXPECT(sd_bus_set_property(bus, kNm, kNmRoot, kNm, "WirelessEnabled", &err, "b", 0) >= 0);
        EXPECT(!nm.wireless_enabled);
        EXPECT(sd_bus_set_property(bus, kNm, kNmRoot, kNm, "WirelessEnabled", &err, "u", 1u) == -EINVAL);
        sd_bus_error_free(&err);
        EXPECT(sd_bus_set_property(bus, kNm, wlan0.c_str(), kDeviceIface, "State", &err, "u", 100u) == -EPERM);
        sd_bus_error_free(&err);
        sd_bus_unref(bus);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus stores settings as NetworkManager does, without secrets on the way out
        auto& nm = fresh_nm();
        sd_bus* bus = nullptr;
        sd_bus_open_system(&bus);
        sd_bus_error err = SD_BUS_ERROR_NULL;
        const auto send_settings = [&](const char* path, const char* iface, const char* member,
                                       const NmSettings& settings, sd_bus_message** reply) {
            sd_bus_message* call = nullptr;
            sd_bus_message_new_method_call(bus, &call, kNm, path, iface, member);
            append_tree(call, alpacahttp::test::to_value(settings));
            const int r = sd_bus_call(bus, call, 0, &err, reply);
            sd_bus_message_unref(call);
            return r;
        };
        NmSettings no_id = nm_profile("", "uuid-x", "Net");
        EXPECT(send_settings(kSettingsRoot, kSettingsIface, "AddConnection", no_id, nullptr) < 0);
        EXPECT(std::string(err.message) == "connection.id: property is missing");
        sd_bus_error_free(&err);
        NmSettings no_ssid = nm_profile("Net", "uuid-x", "");
        EXPECT(send_settings(kSettingsRoot, kSettingsIface, "AddConnection", no_ssid, nullptr) < 0);
        sd_bus_error_free(&err);
        // A missing uuid is generated; a duplicate is refused.
        NmSettings secured = nm_profile("Net", "", "Net");
        secured[0].second.erase(secured[0].second.begin() + 1);
        add_setting(secured, "802-11-wireless-security", "key-mgmt", DBusValue::s("wpa-psk"));
        add_setting(secured, "802-11-wireless-security", "psk", DBusValue::s("secret-psk"));
        sd_bus_message* reply = nullptr;
        EXPECT(send_settings(kSettingsRoot, kSettingsIface, "AddConnection", secured, &reply) > 0);
        const char* path = nullptr;
        EXPECT(sd_bus_message_read(reply, "o", &path) > 0);
        const std::string conn = path;
        sd_bus_message_unref(reply);
        const std::string uuid = text_of(nm.connection(conn)->settings, "connection", "uuid");
        EXPECT(uuid.rfind("fake-uuid-", 0) == 0);
        EXPECT(send_settings(kSettingsRoot, kSettingsIface, "AddConnection", nm.connection(conn)->settings, nullptr) <
               0);
        sd_bus_error_free(&err);
        // GetSettings never returns the secret; an Update that leaves it out keeps it.
        reply = nullptr;
        EXPECT(sd_bus_call_method(bus, kNm, conn.c_str(), kConnIface, "GetSettings", &err, &reply, "") > 0);
        EXPECT(text_of(from_value(nm.last("GetSettings")->reply.at(0)), "802-11-wireless-security", "psk") ==
               "<absent>");
        EXPECT(text_of(from_value(nm.last("GetSettings")->reply.at(0)), "802-11-wireless-security", "key-mgmt") ==
               "wpa-psk");
        sd_bus_message_unref(reply);
        NmSettings renamed = from_value(alpacahttp::test::to_value(nm.connection(conn)->settings));
        renamed[0].second[0].second = DBusValue::s("Renamed");
        alpacahttp::test::NmSection& security = renamed[2].second;
        security.erase(security.begin() + 1);  // psk out
        EXPECT(send_settings(conn.c_str(), kConnIface, "Update", renamed, nullptr) > 0);
        EXPECT(text_of(nm.connection(conn)->settings, "802-11-wireless-security", "psk") == "secret-psk");
        EXPECT(text_of(nm.connection(conn)->settings, "connection", "id") == "Renamed");
        // An Update that drops the security section drops the secret; one without a uuid keeps it; another uuid is
        // refused.
        NmSettings open = nm_profile("Renamed", "", "Net");
        open[0].second.erase(open[0].second.begin() + 1);
        EXPECT(send_settings(conn.c_str(), kConnIface, "Update", open, nullptr) > 0);
        EXPECT(text_of(nm.connection(conn)->settings, "802-11-wireless-security", "psk") == "<absent>");
        EXPECT(text_of(nm.connection(conn)->settings, "connection", "uuid") == uuid);
        EXPECT(send_settings(conn.c_str(), kConnIface, "Update", nm_profile("Renamed", "other", "Net"), nullptr) < 0);
        EXPECT(std::string(err.message) == "connection.uuid: the UUID cannot be changed");
        sd_bus_error_free(&err);
        // Delete removes the profile and its activation.
        nm.add_device("wlan0");
        nm.activate_on(conn, nm.devices[0].path);
        EXPECT(sd_bus_call_method(bus, kNm, conn.c_str(), kConnIface, "Delete", &err, nullptr, "") > 0);
        EXPECT(nm.connections.empty() && nm.active.empty() && nm.devices[0].active_connection == "/");
        EXPECT(sd_bus_call_method(bus, kNm, conn.c_str(), kConnIface, "GetSettings", &err, nullptr, "") == -EBADR);
        sd_bus_error_free(&err);
        sd_bus_unref(bus);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus refuses an activation NetworkManager refuses and never completes one by itself
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string ap0 = nm.add_device("ap0").path;
        const std::string eth0 = nm.add_device("eth0", "", 0, 1).path;
        const std::string pinned =
            nm.add_connection(nm_profile("Home", "uuid-home", "Home", "infrastructure", "wlan0"));
        const std::string hotspot = nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        sd_bus* bus = nullptr;
        sd_bus_open_system(&bus);
        sd_bus_error err = SD_BUS_ERROR_NULL;
        const auto activate = [&](const std::string& conn, const std::string& dev) {
            sd_bus_message* reply = nullptr;
            const int r = sd_bus_call_method(bus, kNm, kNmRoot, kNm, "ActivateConnection", &err, &reply, "ooo",
                                             conn.c_str(), dev.c_str(), "/");
            std::string active;
            const char* p = nullptr;
            if (r >= 0 && sd_bus_message_read(reply, "o", &p) > 0) active = p;
            sd_bus_message_unref(reply);
            if (r < 0) sd_bus_error_free(&err);
            return active;
        };
        EXPECT(activate(pinned, ap0).empty());  // pinned to wlan0: not available on ap0
        EXPECT(activate(pinned, eth0).empty());
        EXPECT(activate(kSettingsRoot + std::string("/99"), wlan0).empty());
        EXPECT(activate(pinned, kNmRoot + std::string("/Devices/99")).empty());
        EXPECT(nm.active.empty());
        const std::string first = activate(pinned, wlan0);
        EXPECT(!first.empty() && nm.device(wlan0)->active_connection == first && nm.device(wlan0)->state == 50);
        char* text = nullptr;
        EXPECT(sd_bus_get_property_string(bus, kNm, first.c_str(), kActiveIface, "Uuid", &err, &text) >= 0);
        EXPECT(std::string(text) == "uuid-home");
        free(text);
        // The hotspot replaces nothing on wlan0; on ap0 it refuses scans while it runs.
        const std::string ap_active = activate(hotspot, ap0);
        EXPECT(!ap_active.empty() && nm.active.size() == 2);
        EXPECT(sd_bus_call_method(bus, kNm, ap0.c_str(), kWirelessIface, "RequestScan", &err, nullptr, "a{sv}", 0) < 0);
        EXPECT(std::string(err.message) == "Scanning not allowed while in AP mode");
        sd_bus_error_free(&err);
        EXPECT(sd_bus_call_method(bus, kNm, wlan0.c_str(), kWirelessIface, "RequestScan", &err, nullptr, "a{sv}", 0) >
               0);
        EXPECT(nm.device(wlan0)->scan_requests == 1);
        nm.wireless_enabled = false;
        EXPECT(sd_bus_call_method(bus, kNm, wlan0.c_str(), kWirelessIface, "RequestScan", &err, nullptr, "a{sv}", 0) <
               0);
        sd_bus_error_free(&err);
        // Activating the hotspot again moves it, Deactivate clears the device, an unknown active is refused.
        EXPECT(!activate(hotspot, ap0).empty() && nm.active.size() == 2);
        EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "DeactivateConnection", &err, nullptr, "o", first.c_str()) >
               0);
        EXPECT(nm.device(wlan0)->active_connection == "/" && nm.device(wlan0)->state == 30 && nm.active.size() == 1);
        EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "DeactivateConnection", &err, nullptr, "o", first.c_str()) <
               0);
        sd_bus_error_free(&err);
        // Arguments of the wrong D-Bus type are refused.
        EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "DeactivateConnection", &err, nullptr, "s", first.c_str()) ==
               -EINVAL);
        sd_bus_error_free(&err);
        sd_bus_unref(bus);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNmBus hands a matched device state change to sd_bus_process only, in order, as libsystemd does
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string wlan1 = nm.add_device("wlan1").path;
        sd_bus* bus = nullptr;
        sd_bus_open_system(&bus);
        std::vector<std::vector<std::uint32_t>> seen;
        const auto collect = [](sd_bus_message* m, void* userdata, sd_bus_error*) {
            std::uint32_t a = 0, b = 0, c = 0;
            EXPECT(sd_bus_message_read(m, "uuu", &a, &b, &c) > 0);
            static_cast<std::vector<std::vector<std::uint32_t>>*>(userdata)->push_back({a, b, c});
            return 0;
        };
        nm.change_state(wlan0, 40);  // nothing matched it yet
        sd_bus_slot* slot = nullptr;
        EXPECT(sd_bus_match_signal(bus, &slot, kNm, wlan0.c_str(), kDeviceIface, "StateChanged", collect, &seen) >= 0);
        nm.change_state(wlan1, 40);  // another device
        nm.change_state(wlan0, 60);
        nm.fail_activation(wlan0, 7);
        EXPECT(sd_bus_call_method(bus, kNm, kNmRoot, kNm, "GetDevices", nullptr, nullptr, "") > 0);
        EXPECT(seen.empty());
        EXPECT(sd_bus_process(bus, nullptr) == 1 && seen.size() == 1);
        while (sd_bus_process(bus, nullptr) > 0) {
        }
        EXPECT((seen == std::vector<std::vector<std::uint32_t>>{{60, 40, 0}, {120, 60, 7}, {30, 120, 0}}));
        nm.change_state(wlan0, 40);
        EXPECT(nm.live_slots() == 1);
        sd_bus_slot_unref(slot);
        EXPECT(sd_bus_process(bus, nullptr) == 1 && seen.size() == 3);  // one that waited for a released match
        sd_bus_unref(bus);
        EXPECT(quiet(nm));
    }

    {
        // case: FakeNl80211 answers a request with its reply and then a separate ACK, as the kernel does
        auto& nm = fresh_nm();
        add_nl_interface(nm, "ap0", 7, NL80211_IFTYPE_AP);
        EXPECT(if_nametoindex("ap0") == 7 && if_nametoindex("wlan9") == 0);
        const int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_GENERIC);
        EXPECT(fd >= 0 && nm.nl.open_sockets() == 1);
        const char family[] = "nl80211";
        auto request = genl_request(GENL_ID_CTRL, NLM_F_REQUEST | NLM_F_ACK, CTRL_CMD_GETFAMILY, CTRL_ATTR_FAMILY_NAME,
                                    family, sizeof family);
        EXPECT(send(fd, request.data(), request.size(), 0) == static_cast<ssize_t>(request.size()));
        std::vector<int> errors;
        EXPECT((drain_types(fd, &errors) == std::vector<int>{GENL_ID_CTRL, NLMSG_ERROR}));
        EXPECT(errors == std::vector<int>{0});
        // Without NLM_F_ACK only the reply comes back.
        request =
            genl_request(GENL_ID_CTRL, NLM_F_REQUEST, CTRL_CMD_GETFAMILY, CTRL_ATTR_FAMILY_NAME, family, sizeof family);
        send(fd, request.data(), request.size(), 0);
        EXPECT((drain_types(fd) == std::vector<int>{GENL_ID_CTRL}));
        // GET_INTERFACE of a known and an unknown index; REQ_SET_REG without and with CAP_NET_ADMIN.
        std::uint32_t index = 7;
        request = genl_request(nm.nl.family_id, NLM_F_REQUEST | NLM_F_ACK, NL80211_CMD_GET_INTERFACE,
                               NL80211_ATTR_IFINDEX, &index, sizeof index);
        send(fd, request.data(), request.size(), 0);
        EXPECT((drain_types(fd) == std::vector<int>{nm.nl.family_id, NLMSG_ERROR}));
        index = 8;
        request = genl_request(nm.nl.family_id, NLM_F_REQUEST | NLM_F_ACK, NL80211_CMD_GET_INTERFACE,
                               NL80211_ATTR_IFINDEX, &index, sizeof index);
        send(fd, request.data(), request.size(), 0);
        errors.clear();
        EXPECT((drain_types(fd, &errors) == std::vector<int>{NLMSG_ERROR}) && errors == std::vector<int>{-ENODEV});
        const char alpha2[] = "DE";
        request = genl_request(nm.nl.family_id, NLM_F_REQUEST | NLM_F_ACK, NL80211_CMD_REQ_SET_REG,
                               NL80211_ATTR_REG_ALPHA2, alpha2, sizeof alpha2);
        send(fd, request.data(), request.size(), 0);
        errors.clear();
        EXPECT(drain_types(fd, &errors).size() == 1 && errors == std::vector<int>{-EPERM} && nm.nl.regdom == "00");
        nm.nl.cap_net_admin = true;
        send(fd, request.data(), request.size(), 0);
        errors.clear();
        EXPECT(drain_types(fd, &errors).size() == 1 && errors == std::vector<int>{0} && nm.nl.regdom == "DE");
        // A withheld answer: nothing arrives, and the socket does not block.
        nm.nl.withhold_next = true;
        send(fd, request.data(), request.size(), 0);
        char buffer[64];
        EXPECT(recv(fd, buffer, sizeof buffer, 0) < 0 && errno == EAGAIN);
        EXPECT(nm.nl.requests.size() == 7 && nm.nl.requests[2].ifindex == 7 && nm.nl.requests[4].text == "DE");
        close(fd);
        EXPECT(nm.nl.open_sockets() == 0);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager reports Wi-Fi unavailable without the bus, NetworkManager or a Wi-Fi device
        auto& nm = fresh_nm();
        {
            WifiManager manager("unused");
            nm.script("sd_bus_open_system", {-ECONNREFUSED, -ECONNREFUSED});
            EXPECT(!manager.available());
            EXPECT(wifi_error([&] { manager.status(); }).find("cannot connect to system bus: ") == 0);
            EXPECT(nm.live_buses() == 0);
            nm.add_device("eth0", "", 0, 1);  // a wired device only
            EXPECT(!manager.available());
            EXPECT((manager.status() == nlohmann::json{{"Available", false}}));
            nm.add_device("wlan0");
            nm.script("GetDevices", {-EIO});
            EXPECT(!manager.available());  // NetworkManager not answering lists no device
            EXPECT(manager.available());
            EXPECT(nm.live_buses() == 1);  // one bus, opened once and kept
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager opens a new bus connection once the old one has dropped
        // Issue #3922: the system bus restarted; every request after it answered an error until the server restarted.
        auto& nm = fresh_nm();
        {
            WifiManager manager("unused");
            nm.add_device("wlan0");
            EXPECT(manager.available());
            nm.drop_buses();
            EXPECT(manager.available());
            EXPECT(nm.live_buses() == 1);  // the dead one is released
            EXPECT(manager.status().value("Available", false));
            nm.drop_buses();
            nm.script("sd_bus_open_system", {-ECONNREFUSED});
            EXPECT(wifi_error([&] { manager.status(); }).find("cannot connect to system bus: ") == 0);
            EXPECT(nm.live_buses() == 0);
            EXPECT(manager.status().value("Available", false));  // the bus is back
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager status reports the client device, its association and a hotspot on another interface
        TemporaryDirectory dir;
        write_text(dir.path() + "/wifi_country", "US\n");
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0", "AA:AA:AA:AA:AA:01", kCaps2And5AndAp).path;
        const std::string ap0 = nm.add_device("ap0", "AA:AA:AA:AA:AA:01").path;
        nm.add_device("eth0", "", 0, 1);
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        const std::string hotspot = nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap", "ap0"));
        nm.activate_on(home, wlan0);
        nm.activate_on(hotspot, ap0);
        nm.device(wlan0)->active_access_point = nm.add_access_point(wlan0, "Home", 2437, 70);
        nm.add_access_point(wlan0, "Cabin", 5180, 30);
        nm.set_ip4(wlan0, {{"192.168.1.20", 24}, {"192.168.1.21", 24}});
        nlohmann::json status;
        {
            WifiManager manager(dir.path());
            status = manager.status();
        }
        const nlohmann::json expected = {{"Available", true},
                                         {"Device", "wlan0"},
                                         {"ApDevice", "ap0"},
                                         {"DeviceCount", 2},
                                         {"Adapters",
                                          {{{"Interface", "wlan0"}, {"Mac", "aa:aa:aa:aa:aa:01"}, {"IsAp", false}},
                                           {{"Interface", "ap0"}, {"Mac", "aa:aa:aa:aa:aa:01"}, {"IsAp", true}}}},
                                         {"PreferredMac", ""},
                                         {"WirelessEnabled", true},
                                         {"Capabilities", {{"Freq2GHz", true}, {"Freq5GHz", true}, {"Ap", true}}},
                                         {"State", "connected"},
                                         {"ConnectionId", "Home"},
                                         {"ConnectionUuid", "uuid-home"},
                                         {"ApActive", true},
                                         {"Ssid", "Home"},
                                         {"SsidHex", "486f6d65"},
                                         {"FrequencyMhz", 2437},
                                         {"SignalPercent", 70},
                                         {"Ip4Address", "192.168.1.20"},
                                         {"ScanSees5GHz", true},
                                         {"Country", "US"}};
        EXPECT(status == expected);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager status names each device state and leaves out what the device does not have
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.wireless_enabled = false;
        {
            WifiManager manager("unused");
            for (const auto& [state, label] :
                 std::vector<std::pair<std::uint32_t, std::string>>{{20, "unavailable"},
                                                                    {30, "disconnected"},
                                                                    {50, "connecting"},
                                                                    {100, "connected"},
                                                                    {110, "deactivating"}}) {
                nm.device(wlan0)->state = state;
                EXPECT(manager.status().value("State", "") == label);
            }
            const auto status = manager.status();
            EXPECT(!status.contains("ConnectionId") && !status.contains("Ssid") && !status.contains("FrequencyMhz"));
            EXPECT(status["Ip4Address"] == "" && status["ScanSees5GHz"] == false && status["Country"] == "");
            EXPECT(status["WirelessEnabled"] == false && status["ApActive"] == false && status["ApDevice"] == "wlan0");
            EXPECT(status["Adapters"][0]["Mac"] == "" && status["Adapters"][0]["IsAp"] == false);
            EXPECT((status["Capabilities"] == nlohmann::json{{"Freq2GHz", false}, {"Freq5GHz", false}, {"Ap", false}}));
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager status falls back to empty values when NetworkManager cannot answer a property
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0", "aa:aa:aa:aa:aa:01", kCaps2And5AndAp).path;
        nm.activate_on(nm.add_connection(nm_profile("Home", "uuid-home", "Home")), wlan0);
        nm.device(wlan0)->active_access_point = nm.add_access_point(wlan0, "Home", 5180, 70);
        nm.set_ip4(wlan0, {{"192.168.1.20", 24}});
        nm.script("Get.Id", {-EIO});
        nm.script("Get.WirelessCapabilities", {-EIO});
        nm.script("Get.Ssid", {-EIO});
        nm.script("Get.AddressData", {-EIO});
        nm.script("GetAllAccessPoints", {-EIO});
        nlohmann::json status;
        {
            WifiManager manager("unused");
            status = manager.status();
        }
        EXPECT(status["ConnectionId"] == "" && status["ConnectionUuid"] == "uuid-home");
        EXPECT((status["Capabilities"] == nlohmann::json{{"Freq2GHz", false}, {"Freq5GHz", false}, {"Ap", false}}));
        EXPECT(status["Ssid"] == "" && status["FrequencyMhz"] == 5180 && status["Ip4Address"] == "");
        EXPECT(status["ScanSees5GHz"] == false);
        // The same reads unscripted: the access point list sees 5 GHz.
        {
            WifiManager manager("unused");
            status = manager.status();
        }
        EXPECT(status["ConnectionId"] == "Home" && status["Ssid"] == "Home" && status["ScanSees5GHz"] == true);
        EXPECT(status["Ip4Address"] == "192.168.1.20" && status["Capabilities"]["Freq5GHz"] == true);
        // An object-path property NetworkManager cannot answer reads as no object.
        nm.script("Get.ActiveAccessPoint", {-EIO});
        {
            WifiManager manager("unused");
            status = manager.status();
        }
        EXPECT(!status.contains("Ssid") && !status.contains("FrequencyMhz") && status["ConnectionId"] == "Home");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager finds the hotspot interface by its nl80211 type when no profile names it
        auto& nm = fresh_nm();
        nm.add_device("wlan0", "aa:aa:aa:aa:aa:01");
        nm.add_device("ap0", "aa:aa:aa:aa:aa:01");
        add_nl_interface(nm, "wlan0", 3, NL80211_IFTYPE_STATION);
        add_nl_interface(nm, "ap0", 4, NL80211_IFTYPE_AP);
        nlohmann::json status;
        {
            WifiManager manager("unused");
            status = manager.status();
        }
        EXPECT(status["Device"] == "wlan0" && status["ApDevice"] == "ap0" && status["Adapters"][1]["IsAp"] == true);
        EXPECT(std::any_of(nm.nl.requests.begin(), nm.nl.requests.end(),
                           [](const auto& r) { return r.cmd == NL80211_CMD_GET_INTERFACE && r.ifindex == 4; }));
        // Every interface an AP type: the first hosts the hotspot, the next one is the client.
        nm.nl.interfaces[0].iftype = NL80211_IFTYPE_AP;
        {
            WifiManager manager("unused");
            status = manager.status();
        }
        EXPECT(status["Device"] == "ap0" && status["ApDevice"] == "wlan0");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager treats an interface nl80211 cannot describe as not an AP interface
        auto& nm = fresh_nm();
        nm.add_device("ap0");
        nm.add_device("wlan0");
        add_nl_interface(nm, "ap0", 4, NL80211_IFTYPE_AP);
        add_nl_interface(nm, "wlan0", 3, NL80211_IFTYPE_STATION);
        const auto client = [&] {
            WifiManager manager("unused");
            return manager.status().value("Device", "");
        };
        EXPECT(client() == "wlan0");  // described: ap0 is the hotspot interface
        nm.script("socket", {-EMFILE, -EMFILE, -EMFILE});
        EXPECT(client() == "ap0");
        nm.nl.family_present = false;
        EXPECT(client() == "ap0");
        nm.nl.family_present = true;
        nm.nl.interfaces[0].wireless = false;  // a netdev nl80211 does not know: -ENODEV
        EXPECT(client() == "ap0");
        nm.nl.interfaces.clear();  // names if_nametoindex does not know
        EXPECT(client() == "ap0");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager picks the hotspot interface by its pinned profile, then by where the hotspot runs
        auto& nm = fresh_nm();
        const std::string uap0 = nm.add_device("uap0").path;
        nm.add_device("wlan0");
        const std::string hotspot = nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        nm.activate_on(hotspot, uap0);
        const auto roles = [&] {
            WifiManager manager("unused");
            const auto status = manager.status();
            return status.value("Device", "") + "/" + status.value("ApDevice", "");
        };
        EXPECT(roles() == "wlan0/uap0");  // where the hotspot runs
        add_setting(nm.connection(hotspot)->settings, "connection", "interface-name", DBusValue::s("wlan0"));
        EXPECT(roles() == "uap0/wlan0");  // the pin wins
        nm.connection(hotspot)->settings[0].second.back().second = DBusValue::s("wlan5");
        EXPECT(roles() == "wlan0/uap0");  // a pin to a missing interface does not
        // One radio carries both roles, even while it hosts the hotspot.
        nm.devices.erase(nm.devices.begin() + 1);
        EXPECT(roles() == "uap0/uap0");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager scan waits on its clock after the scan request, then lists the access points
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_access_point(wlan0, "Home", 2437, 40, 0, 0x100);
        nm.add_access_point(wlan0, "Home", 5180, 80, 0, 0x100);  // the stronger BSS of the same SSID
        nm.add_access_point(wlan0, "Home", 2462, 60, 0, 0x100);
        nm.add_access_point(wlan0, "", 2412, 99);  // hidden
        nm.add_access_point(wlan0, "Cafe", 2412, 20);
        nm.add_access_point(wlan0, "Old", 2412, 30, 0x100, 0);
        nm.add_access_point(wlan0, "Sae", 5200, 50, 0, 0x400);
        nm.add_access_point(wlan0, "Mixed", 5220, 70, 0, 0x500);
        alpacacore::test::FakeTaskClock clock;
        nlohmann::json result;
        {
            WifiManager manager("unused", clock);
            std::thread worker([&] { result = manager.scan(); });
            const bool parked = clock.wait_for_waiters(1, std::chrono::milliseconds(2000));
            // Parked on the clock (a hand-off under the clock's mutex): the request went out, no AP was read yet.
            const bool waiting = nm.count("RequestScan") == 1 && nm.count("GetAllAccessPoints") == 0;
            clock.advance(std::chrono::milliseconds(1500));
            worker.join();
            EXPECT(parked && waiting);
        }
        EXPECT(nm.device(wlan0)->scan_requests == 1);
        const auto bss = [](const char* ssid, std::uint32_t mhz, std::uint32_t signal, const char* security) {
            return nlohmann::json{{"Ssid", ssid},
                                  {"SsidHex", alpacahttp::util::ssid_to_hex(ssid)},
                                  {"FrequencyMhz", mhz},
                                  {"SignalPercent", signal},
                                  {"Security", security}};
        };
        EXPECT((result == nlohmann::json::array({bss("Home", 5180, 80, "WPA2"), bss("Mixed", 5220, 70, "WPA2/WPA3"),
                                                 bss("Sae", 5200, 50, "WPA3"), bss("Old", 2412, 30, "WPA"),
                                                 bss("Cafe", 2412, 20, "Open")})));
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager runs one scan at a time and answers every other request at once
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_access_point(wlan0, "Cafe", 2412, 20);
        alpacacore::test::FakeTaskClock clock;
        const auto ssids = [](const nlohmann::json& list) {
            std::vector<std::string> names;
            for (const auto& entry : list) names.push_back(entry["Ssid"]);
            return names;
        };
        using Names = std::vector<std::string>;
        {
            WifiManager manager("unused", clock);
            const auto scan = [&] { return std::async(std::launch::async, [&] { return ssids(manager.scan()); }); };
            // Scans `others` times while one scan waits; the answers of the others, then of the one.
            const auto storm = [&](std::size_t others, const std::function<void()>& while_waiting) {
                auto running = scan();
                EXPECT(clock.wait_for_waiters(1, std::chrono::milliseconds(2000)));
                while_waiting();
                std::vector<std::future<Names>> rest;
                for (std::size_t i = 0; i < others; ++i) rest.push_back(scan());
                rest.push_back(std::async(std::launch::async, [&] { return Names{manager.status()["Device"]}; }));
                bool at_once = true;
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                for (auto& other : rest) {
                    at_once = other.wait_until(deadline) == std::future_status::ready && at_once;
                }
                EXPECT(at_once);  // no answer needed the clock to move
                const Names status = rest.back().get();
                rest.pop_back();
                EXPECT(status == Names{"wlan0"});
                std::vector<Names> answers;
                for (auto& other : rest) answers.push_back(other.get());
                clock.advance(std::chrono::milliseconds(1500));
                answers.push_back(running.get());
                return answers;
            };
            // Before any scan has ended the others get what NetworkManager lists, read once for all of them.
            const auto first = storm(31, [] {});
            EXPECT(first == std::vector<Names>(32, Names{"Cafe"}));
            EXPECT(nm.count("RequestScan") == 1);
            EXPECT(nm.count("GetAllAccessPoints") == 3);  // the others, the status and the scan
            // Later they get the last scan's list, and the scan itself a new one.
            const auto second = storm(3, [&] { nm.add_access_point(wlan0, "New", 2437, 90); });
            EXPECT(second == std::vector<Names>({{"Cafe"}, {"Cafe"}, {"Cafe"}, {"New", "Cafe"}}));
            EXPECT(nm.count("RequestScan") == 2);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager scan skips the wait and lists cached access points when NetworkManager refuses the scan
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_access_point(wlan0, "Cafe", 2412, 20);
        nm.activate_on(nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap")), wlan0);
        alpacacore::test::FakeTaskClock clock;
        nlohmann::json result;
        {
            WifiManager manager("unused", clock);
            std::thread worker([&] { result = manager.scan(); });
            // Asserts a wait that must not happen, so it passes its own short bound.
            const bool waited = clock.wait_for_waiters(1, std::chrono::milliseconds(200));
            if (waited) clock.advance(std::chrono::milliseconds(1500));
            worker.join();
            EXPECT(!waited);
        }
        EXPECT(nm.count("RequestScan") == 1 && nm.device(wlan0)->scan_requests == 0);  // refused: AP mode
        EXPECT(result.size() == 1 && result[0]["Ssid"] == "Cafe");
        nm.devices.clear();
        nm.active.clear();
        {
            WifiManager manager("unused", clock);
            EXPECT(wifi_error([&] { manager.scan(); }) == "no wifi device");
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager switches the radio through NetworkManager's WirelessEnabled and reports a refusal
        auto& nm = fresh_nm();
        {
            WifiManager manager("unused");
            manager.set_wireless_enabled(false);
            const auto* set = nm.last("WirelessEnabled");
            EXPECT(!nm.wireless_enabled && set && set->op == "Set" && set->path == kNmRoot);
            EXPECT(set->args.size() == 1 && set->args[0].sig == "b" && set->args[0].number == 0);
            manager.set_wireless_enabled(true);
            EXPECT(nm.wireless_enabled);
            nm.script("Set.WirelessEnabled", {-EACCES});
            EXPECT(wifi_error([&] { manager.set_wireless_enabled(false); }) ==
                   "set WirelessEnabled failed: scripted failure: Set.WirelessEnabled");
            EXPECT(nm.wireless_enabled);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager lists saved Wi-Fi profiles with their mode, priority and whether each is active
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        NmSettings home = nm_profile("Home", "uuid-home", "Home");
        add_setting(home, "connection", "autoconnect", DBusValue::b(false));
        add_setting(home, "connection", "autoconnect-priority", DBusValue::i(-3));
        const std::string home_path = nm.add_connection(home);
        nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        nm.add_connection({{"connection",
                            {{"id", DBusValue::s("Wired")},
                             {"uuid", DBusValue::s("uuid-wired")},
                             {"type", DBusValue::s("802-3-ethernet")}}}});
        const std::string locked = nm.add_connection(nm_profile("Locked", "uuid-locked", "Locked"));
        nm.add_connection({{"connection",
                            {{"id", DBusValue::s("Bare")},
                             {"uuid", DBusValue::s("uuid-bare")},
                             {"type", DBusValue::s("802-11-wireless")}}}});  // no 802-11-wireless section
        nm.activate_on(home_path, wlan0);
        nm.script("GetSettings@" + locked, {-EACCES});  // one NetworkManager will not show: skipped
        nlohmann::json list;
        {
            WifiManager manager("unused");
            list = manager.profiles();
        }
        const auto profile = [](const char* id, const char* uuid, const char* ssid, const char* mode, bool autoconnect,
                                int priority, bool active) {
            return nlohmann::json{{"Id", id},
                                  {"Uuid", uuid},
                                  {"Ssid", ssid},
                                  {"SsidHex", alpacahttp::util::ssid_to_hex(ssid)},
                                  {"Mode", mode},
                                  {"Autoconnect", autoconnect},
                                  {"Priority", priority},
                                  {"Active", active}};
        };
        EXPECT((list == nlohmann::json::array({profile("Home", "uuid-home", "Home", "infrastructure", false, -3, true),
                                               profile("OpenAstro-AP", "uuid-ap", "Rig", "ap", true, 0, false),
                                               profile("Bare", "uuid-bare", "", "infrastructure", true, 0, false)})));
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager adds a new profile over the bus with the fields NetworkManager needs
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        nm.add_device("wlan1");  // two radios: the profile is pinned to the client one
        {
            WifiManager manager("unused");
            EXPECT(manager.save_profile("Cabin", "password1", false, 4)["Id"] == "Cabin");
        }
        EXPECT(nm.connections.size() == 1);
        const NmSettings& stored = nm.connections[0].settings;
        EXPECT(text_of(stored, "connection", "id") == "Cabin" &&
               text_of(stored, "connection", "type") == "802-11-wireless");
        EXPECT(text_of(stored, "connection", "interface-name") == "wlan0");
        EXPECT(find_setting(stored, "connection", "autoconnect")->sig == "b" &&
               find_setting(stored, "connection", "autoconnect")->number == 0);
        EXPECT(find_setting(stored, "connection", "autoconnect-priority")->sig == "i" &&
               find_setting(stored, "connection", "autoconnect-priority")->number == 4);
        EXPECT(find_setting(stored, "802-11-wireless", "ssid")->sig == "ay" &&
               text_of(stored, "802-11-wireless", "ssid") == "Cabin");
        EXPECT(text_of(stored, "802-11-wireless", "mode") == "infrastructure");
        EXPECT(text_of(stored, "802-11-wireless-security", "key-mgmt") == "wpa-psk" &&
               text_of(stored, "802-11-wireless-security", "psk") == "password1");
        EXPECT(find_setting(stored, "ipv4", "method") == nullptr);  // a client profile is not pinned to the AP subnet
        {
            WifiManager manager("unused");
            nm.script("AddConnection", {-EACCES});
            EXPECT(wifi_error([&] { manager.save_profile("Lodge", "", true, 0); }) ==
                   "AddConnection failed: scripted failure: AddConnection");
            nm.script("sd_bus_message_new_method_call", {-ENOMEM});
            EXPECT(wifi_error([&] {
                       manager.save_profile("Lodge", "", true, 0);
                   }).find("AddConnection new_method_call: ") == 0);
        }
        EXPECT(nm.connections.size() == 1);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager edits a saved profile in place over the bus and keeps every setting it does not set
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        nm.add_device("wlan1");
        NmSettings real = nm_profile("Real Net", "uuid-real", "RealNet");
        add_setting(real, "connection", "autoconnect", DBusValue::b(true));
        add_setting(real, "802-11-wireless", "bssid", DBusValue::bytes(std::string("\x00\x11\x22\x33\x44\x55", 6)));
        add_setting(real, "802-11-wireless", "channel", DBusValue::u(6));
        add_setting(real, "802-11-wireless", "seen-bssids", DBusValue::bytes(""));
        add_setting(real, "802-11-wireless-security", "key-mgmt", DBusValue::s("sae"));
        add_setting(real, "802-11-wireless-security", "psk", DBusValue::s("stored-secret"));
        add_setting(real, "ipv4", "method", DBusValue::s("manual"));
        add_setting(
            real, "ipv4", "address-data",
            DBusValue::array(
                "a{sv}",
                {DBusValue::array(
                    "{sv}", {DBusValue::entry(DBusValue::s("address"), DBusValue::variant(DBusValue::s("192.0.2.10"))),
                             DBusValue::entry(DBusValue::s("prefix"), DBusValue::variant(DBusValue::u(24)))})}));
        add_setting(real, "ipv4", "dns", DBusValue::array("u", {DBusValue::u(0x01020304)}));
        add_setting(real, "802-1x", "identity", DBusValue::s("observer"));
        const std::string path = nm.add_connection(real);
        const std::string open_path = nm.add_connection(nm_profile("Open Net", "uuid-open", "OpenNet"));
        {
            WifiManager manager("unused");
            EXPECT(manager.save_profile("RealNet", "", false, 7)["Id"] == "Real Net");
            manager.save_profile("OpenNet", "newpassword1", true, 0);
        }
        EXPECT(nm.count("AddConnection") == 0 && nm.count("Update") == 2);
        const NmSettings& kept = nm.connection(path)->settings;
        EXPECT(text_of(kept, "802-11-wireless-security", "psk") == "stored-secret");  // NetworkManager kept it
        EXPECT(text_of(kept, "802-11-wireless-security", "key-mgmt") == "sae");
        EXPECT(text_of(kept, "ipv4", "method") == "manual");
        const DBusValue* addresses = find_setting(kept, "ipv4", "address-data");
        EXPECT(addresses && addresses->sig == "aa{sv}" && addresses->items.size() == 1 &&
               addresses->items[0].items.size() == 2 &&
               addresses->items[0].items[0].items[1].items[0].text == "192.0.2.10");
        EXPECT(find_setting(kept, "ipv4", "dns")->items.at(0).number == 0x01020304);
        EXPECT(text_of(kept, "802-11-wireless", "bssid") == std::string("\x00\x11\x22\x33\x44\x55", 6));
        EXPECT(find_setting(kept, "802-11-wireless", "channel")->number == 6);
        EXPECT(find_setting(kept, "802-11-wireless", "seen-bssids") != nullptr);
        EXPECT(text_of(kept, "802-1x", "identity") == "observer");
        EXPECT(find_setting(kept, "connection", "autoconnect")->number == 0);
        EXPECT(find_setting(kept, "connection", "autoconnect-priority")->number == 7);
        EXPECT(text_of(kept, "connection", "interface-name") == "wlan0");
        EXPECT(text_of(kept, "connection", "uuid") == "uuid-real" && text_of(kept, "connection", "id") == "Real Net");
        // The open profile gains the security section it did not have.
        const NmSettings& secured = nm.connection(open_path)->settings;
        EXPECT(text_of(secured, "802-11-wireless-security", "key-mgmt") == "wpa-psk" &&
               text_of(secured, "802-11-wireless-security", "psk") == "newpassword1");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager reports each bus failure of an in-place profile edit and releases what it read
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        const std::string path = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        {
            WifiManager manager("unused");
            // Listed, then read again for the device roles: the edit's own read is the third.
            nm.script("GetSettings@" + path, {FakeNmBus::kPass, FakeNmBus::kPass, -EACCES});
            EXPECT(wifi_error([&] { manager.save_profile("Home", "", true, 0); }) ==
                   "GetSettings failed: scripted failure: GetSettings@" + path);
            nm.script("sd_bus_message_new_method_call", {-ENOMEM});
            EXPECT(wifi_error([&] { manager.save_profile("Home", "", true, 0); }).find("Update new_method_call: ") ==
                   0);
            nm.script("Update", {-EACCES});
            EXPECT(wifi_error([&] { manager.save_profile("Home", "", true, 0); }) ==
                   "Update (patch) failed: scripted failure: Update");
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager deletes a client profile over the bus and refuses the hotspot and an unknown profile
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        const std::string cabin = nm.add_connection(nm_profile("Cabin", "uuid-cabin", "Cabin"));
        {
            WifiManager manager("unused");
            manager.delete_profile("uuid-home");
            EXPECT(nm.connections.size() == 2 && nm.count("Delete") == 1);
            EXPECT(wifi_error([&] { manager.delete_profile("uuid-ap"); }) ==
                   "refusing to delete a hotspot profile; use the AP settings");
            EXPECT(wifi_error([&] { manager.delete_profile("uuid-none"); }) == "no profile with that Uuid");
            nm.script("Delete", {-EACCES});
            EXPECT(wifi_error([&] { manager.delete_profile("uuid-cabin"); }) ==
                   "Delete failed: scripted failure: Delete");
        }
        EXPECT(nm.count("Delete") == 2 && nm.connection(cabin) != nullptr);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager activates a profile on its role's device and pins a stale client profile first
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string ap0 = nm.add_device("ap0").path;
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home", "infrastructure", "wlan9"));
        nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap", "ap0"));
        {
            WifiManager manager("unused");
            manager.connect_profile("uuid-home");  // NetworkManager refuses a profile pinned to another interface
            EXPECT(text_of(nm.connection(home)->settings, "connection", "interface-name") == "wlan0");
            const auto* call = nm.last("ActivateConnection");
            EXPECT(call && call->args[0].text == home && call->args[1].text == wlan0 && call->args[2].text == "/");
            EXPECT(nm.device(wlan0)->state == 50);
            manager.connect_profile("uuid-ap");
            EXPECT(nm.last("ActivateConnection")->args[1].text == ap0 && nm.device(ap0)->active_connection != "/");
            EXPECT(wifi_error([&] { manager.connect_profile("uuid-none"); }) == "no profile with that Uuid");
            nm.script("ActivateConnection", {-EACCES});
            EXPECT(wifi_error([&] { manager.connect_profile("uuid-home"); }) ==
                   "ActivateConnection failed: scripted failure: ActivateConnection");
            nm.devices.clear();
            nm.active.clear();
            EXPECT(wifi_error([&] { manager.connect_profile("uuid-home"); }) == "no wifi device");
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager status reports a failed join until that network is joined after all (#4415)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        const std::string hotspot = nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        nm.activate_on(hotspot, wlan0);  // one radio: the join takes it from the hotspot
        {
            WifiManager manager("unused");
            manager.connect_profile("uuid-home");
            EXPECT(nm.live_slots() == 1);
            auto status = manager.status();
            EXPECT(status["State"] == "connecting" && !status.contains("JoinFailure"));
            nm.change_state(wlan0, 60);      // the access point refused the key
            nm.fail_activation(wlan0, 7);    // no agent has another one
            nm.activate_on(hotspot, wlan0);  // and the hotspot is back before anybody asks
            status = manager.status();
            EXPECT(status["ApActive"] == true && status["State"] == "connected");
            EXPECT((status["JoinFailure"] ==
                    nlohmann::json{
                        {"Uuid", "uuid-home"}, {"Ssid", "Home"}, {"SsidHex", "486f6d65"}, {"Reason", "password"}}));
            EXPECT(manager.status().contains("JoinFailure"));  // still there for the next visit
            EXPECT(nm.live_slots() == 0);                      // nothing collects signals once it is settled
            // A new try withdraws it, and a good one leaves nothing.
            manager.connect_profile("uuid-home");
            EXPECT(!manager.status().contains("JoinFailure"));
            nm.change_state(wlan0, 100);
            EXPECT(!manager.status().contains("JoinFailure") && nm.live_slots() == 0);
            // A failed one that NetworkManager later joins by itself is over too.
            manager.connect_profile("uuid-home");
            nm.fail_activation(wlan0, 53);
            EXPECT(manager.status().contains("JoinFailure"));
            nm.activate_on(home, wlan0);
            EXPECT(!manager.status().contains("JoinFailure"));
            nm.change_state(wlan0, 30);
            EXPECT(!manager.status().contains("JoinFailure"));
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager status names why a join failed from NetworkManager's device state reason (#4415)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        WifiManager manager("unused");
        for (const auto& [reason, word] : std::vector<std::pair<std::uint32_t, std::string>>{{7, "password"},
                                                                                             {53, "not-found"},
                                                                                             {5, "no-address"},
                                                                                             {15, "no-address"},
                                                                                             {16, "no-address"},
                                                                                             {17, "no-address"},
                                                                                             {11, "other"}}) {
            manager.connect_profile("uuid-home");
            nm.fail_activation(wlan0, reason);
            EXPECT(manager.status()["JoinFailure"]["Reason"] == word);
        }
    }

    {
        // case: WifiManager blames a join only for its own failure and forgets one whose profile is gone (#4415)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        WifiManager manager("unused");
        // The hotspot takes the radio during the join, and then fails itself.
        manager.connect_profile("uuid-home");
        manager.connect_profile("uuid-ap");
        nm.fail_activation(wlan0, 7);
        EXPECT(!manager.status().contains("JoinFailure"));
        manager.connect_profile("uuid-home");
        nm.fail_activation(wlan0, 7);
        EXPECT(manager.status().contains("JoinFailure"));
        manager.delete_profile("uuid-home");
        EXPECT(!manager.status().contains("JoinFailure"));
    }

    {
        // case: WifiManager follows its own join when that replaces one NetworkManager had just started (#4415)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        WifiManager manager("unused");
        nm.activate_on(home, wlan0);
        nm.change_state(wlan0, 60);  // a saved profile that starts by itself, at need-auth
        manager.connect_profile("uuid-home");
        nm.fail_activation(wlan0, 7);
        EXPECT(manager.status()["JoinFailure"]["Reason"] == "password");
        // NetworkManager can also reply first: then the old connection ends, and only then does the join start.
        nm.activate_on(home, wlan0);
        nm.activation_waits = true;
        manager.connect_profile("uuid-home");
        for (const std::uint32_t state : {110U, 30U, 40U}) nm.change_state(wlan0, state);
        EXPECT(!manager.status().contains("JoinFailure"));
        nm.fail_activation(wlan0, 53);
        EXPECT(manager.status()["JoinFailure"]["Reason"] == "not-found");
    }

    {
        // case: WifiManager joins without the signal match, and a refused activation is no join to follow (#4415)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        {
            WifiManager manager("unused");
            nm.script("sd_bus_match_signal", {-ENOMEM});
            manager.connect_profile("uuid-home");
            EXPECT(nm.count("ActivateConnection") == 1 && nm.live_slots() == 0);
            nm.fail_activation(wlan0, 7);
            EXPECT(!manager.status().contains("JoinFailure"));
            // Refused at once: the caller has the error, and what the device does next is not this join.
            nm.script("ActivateConnection", {-EACCES});
            EXPECT(!wifi_error([&] { manager.connect_profile("uuid-home"); }).empty());
            nm.change_state(wlan0, 40);
            nm.fail_activation(wlan0, 7);
            EXPECT(!manager.status().contains("JoinFailure") && nm.live_slots() == 0);
            // A bus that drops during a join takes the match with it.
            manager.connect_profile("uuid-home");
            nm.drop_buses();
            EXPECT(!manager.status().contains("JoinFailure"));
            EXPECT(nm.live_buses() == 1 && nm.live_slots() == 0);
            manager.connect_profile("uuid-home");  // still open when the manager goes
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager reads the hotspot profile, preferring the well-known id over another AP profile
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        {
            WifiManager manager("unused");
            EXPECT((manager.get_ap() == nlohmann::json{{"Configured", false}}));
        }
        nm.add_connection(nm_profile("Renamed AP", "uuid-renamed", "Old", "ap"));
        nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        NmSettings hotspot = nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap");
        add_setting(hotspot, "802-11-wireless", "band", DBusValue::s("a"));
        add_setting(hotspot, "802-11-wireless", "channel", DBusValue::u(36));
        add_setting(hotspot, "connection", "autoconnect", DBusValue::b(false));
        nm.activate_on(nm.add_connection(hotspot), wlan0);
        {
            WifiManager manager("unused");
            EXPECT((manager.get_ap() == nlohmann::json{{"Configured", true},
                                                       {"Ssid", "Rig"},
                                                       {"SsidHex", "526967"},
                                                       {"Band", "a"},
                                                       {"Channel", 36},
                                                       {"Autoconnect", false},
                                                       {"Active", true},
                                                       {"Ip4Address", "172.24.1.1"}}));
            // Without the well-known profile, the first AP profile is the hotspot.
            nm.active.clear();
            nm.device(wlan0)->active_connection = "/";
            nm.connections.pop_back();
            const auto fallback = manager.get_ap();
            EXPECT(fallback["Ssid"] == "Old" && fallback["Active"] == false && fallback["Band"] == "");
            EXPECT(fallback["Channel"] == 0 && fallback["Autoconnect"] == true);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager creates the hotspot profile on the shared subnet and starts it on the AP interface
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        nlohmann::json result;
        {
            WifiManager manager("unused");
            result = manager.set_ap("Rig", "password1", "bg", 6, true);
        }
        EXPECT((result == nlohmann::json{{"Ssid", "Rig"},
                                         {"SsidHex", "526967"},
                                         {"Band", "bg"},
                                         {"Channel", 6},
                                         {"Enabled", true},
                                         {"Autoconnect", true}}));
        const NmSettings sent = sent_settings(nm, "AddConnection");
        EXPECT(text_of(sent, "connection", "id") == "OpenAstro-AP" &&
               text_of(sent, "connection", "type") == "802-11-wireless");
        EXPECT(find_setting(sent, "connection", "autoconnect")->number == 1);
        EXPECT(find_setting(sent, "connection", "interface-name") == nullptr &&
               find_setting(sent, "connection", "uuid") == nullptr);
        EXPECT(text_of(sent, "802-11-wireless", "mode") == "ap" && text_of(sent, "802-11-wireless", "band") == "bg");
        EXPECT(find_setting(sent, "802-11-wireless", "channel")->sig == "u" &&
               find_setting(sent, "802-11-wireless", "channel")->number == 6);
        EXPECT(text_of(sent, "802-11-wireless", "ssid") == "Rig");
        EXPECT(text_of(sent, "802-11-wireless-security", "key-mgmt") == "wpa-psk" &&
               text_of(sent, "802-11-wireless-security", "psk") == "password1");
        EXPECT(find_setting(sent, "ipv4", "addresses") == nullptr);
        EXPECT(text_of(sent, "ipv4", "method") == "shared");
        const DBusValue* address = find_setting(sent, "ipv4", "address-data");
        EXPECT(address && address->sig == "aa{sv}" && address->items.size() == 1 &&
               address->items[0].items.size() == 2);
        const auto& pairs = address->items[0].items;
        EXPECT(pairs[0].items[0].text == "address" && pairs[0].items[1].items[0].text == "172.24.1.1");
        EXPECT(pairs[1].items[0].text == "prefix" && pairs[1].items[1].items[0].sig == "u" &&
               pairs[1].items[1].items[0].number == 24);
        const auto* activate = nm.last("ActivateConnection");
        EXPECT(activate && activate->args[0].text == nm.connections[0].path && activate->args[1].text == wlan0);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager updates the hotspot profile, keeps its stored passphrase and stops only the hotspot
        TemporaryDirectory dir;
        write_text(dir.path() + "/wifi_country", "US\n");
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string ap0 = nm.add_device("ap0").path;
        NmSettings hotspot = nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap", "ap0");
        add_setting(hotspot, "802-11-wireless-security", "key-mgmt", DBusValue::s("wpa-psk"));
        add_setting(hotspot, "802-11-wireless-security", "psk", DBusValue::s("stored-secret"));
        const std::string path = nm.add_connection(hotspot);
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        nm.activate_on(home, wlan0);
        nm.activate_on(path, ap0);
        {
            WifiManager manager(dir.path());
            manager.set_ap("Rig5", "", "a", 0, false);
        }
        const NmSettings sent = sent_settings(nm, "Update");
        EXPECT(text_of(sent, "connection", "uuid") == "uuid-ap" &&
               text_of(sent, "connection", "interface-name") == "ap0");
        EXPECT(find_setting(sent, "connection", "autoconnect")->number == 0);
        EXPECT(text_of(sent, "802-11-wireless", "band") == "a" &&
               find_setting(sent, "802-11-wireless", "channel") == nullptr);
        EXPECT(text_of(sent, "802-11-wireless-security", "key-mgmt") == "wpa-psk" &&
               text_of(sent, "802-11-wireless-security", "psk") == "<absent>");
        EXPECT(text_of(nm.connection(path)->settings, "802-11-wireless-security", "psk") == "stored-secret");
        EXPECT(text_of(nm.connection(path)->settings, "802-11-wireless", "ssid") == "Rig5");
        EXPECT(nm.count("DeactivateConnection") == 1 && nm.device(ap0)->active_connection == "/");
        EXPECT(nm.device(wlan0)->active_connection != "/");
        {
            WifiManager manager(dir.path());
            manager.set_ap("Rig5", "", "a", 0, false);  // already down: nothing to stop
            EXPECT(nm.count("DeactivateConnection") == 1);
            nm.activate_on(path, ap0);
            nm.script("DeactivateConnection", {-EACCES});
            EXPECT(wifi_error([&] {
                       manager.set_ap("Rig5", "", "a", 0, false);
                   }).empty());  // a refused stop is not an error
            EXPECT(nm.count("DeactivateConnection") == 2);
            nm.activate_on(home, ap0);  // another profile on the AP interface is not the hotspot: it stays up
            manager.set_ap("Rig5", "", "a", 0, false);
            EXPECT(nm.count("DeactivateConnection") == 2);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager renames the hotspot in place and keeps every setting it does not own (#4355)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        NmSettings expected = image_hotspot();
        const std::string path = nm.add_connection(expected);
        {
            WifiManager manager("unused");
            const auto result = manager.set_ap("Rig", "", "bg", 6, true);
            EXPECT(!result.contains("Passphrase"));
        }
        replace_setting(expected, "802-11-wireless", "ssid", DBusValue::bytes("Rig"));
        EXPECT(flat(nm.connection(path)->settings) == flat(expected));
        EXPECT(nm.connections.size() == 1 && nm.device(wlan0)->active_connection != "/");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager switches the hotspot off and on and keeps every setting it does not own (#4355)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        NmSettings expected = image_hotspot();
        const std::string path = nm.add_connection(expected);
        nm.activate_on(path, wlan0);
        WifiManager manager("unused");
        for (const bool enabled : {false, true}) {
            manager.set_ap("OpenAstro-65CD", "", "bg", 6, enabled);
            replace_setting(expected, "connection", "autoconnect", DBusValue::b(enabled));
            EXPECT(flat(nm.connection(path)->settings) == flat(expected));
            EXPECT((nm.device(wlan0)->active_connection != "/") == enabled);
        }
    }

    {
        // case: WifiManager edits a hotspot on standby and keeps it starting by itself (#4414)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home"));
        NmSettings expected = image_hotspot();
        const std::string path = nm.add_connection(expected);
        nm.activate_on(home, wlan0);  // one radio, on a network: the hotspot is off
        const std::string joined = nm.device(wlan0)->active_connection;
        WifiManager manager("unused");
        const auto result = manager.set_ap("Rig", "", "bg", 6, false, true);
        EXPECT(result["Enabled"] == false && result["Autoconnect"] == true);
        replace_setting(expected, "802-11-wireless", "ssid", DBusValue::bytes("Rig"));
        EXPECT(flat(nm.connection(path)->settings) == flat(expected));  // autoconnect is still true
        EXPECT(nm.device(wlan0)->active_connection == joined && nm.count("ActivateConnection") == 0);
        EXPECT(manager.get_ap()["Autoconnect"] == true && manager.get_ap()["Active"] == false);
        // Running now and not by itself is the other half.
        manager.set_ap("Rig", "", "bg", 6, true, false);
        EXPECT(manager.get_ap()["Autoconnect"] == false && manager.get_ap()["Active"] == true);
    }

    {
        // case: set_ap refuses to leave an open hotspot starting by itself (#4414)
        FakeWifiProfileBackend backend;
        backend.connections.emplace_back("/saved/ap", saved_profile("Hotspot", "ap"));
        WifiManager manager("unused", backend);
        EXPECT(wifi_error([&] { manager.set_ap("Hotspot", "", "bg", 0, false, true); }).find("Passphrase") == 0);
        EXPECT(backend.patch_calls == 0);
    }

    {
        // case: WifiManager writes the requested hotspot channel and removes the stored one for channel 0 (#4355)
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        const std::string path = nm.add_connection(image_hotspot());
        WifiManager manager("unused");
        manager.set_ap("Rig", "", "bg", 11, false);
        const auto* channel = find_setting(nm.connection(path)->settings, "802-11-wireless", "channel");
        EXPECT(channel && channel->sig == "u" && channel->number == 11);
        manager.set_ap("Rig", "", "bg", 0, false);
        EXPECT(find_setting(nm.connection(path)->settings, "802-11-wireless", "channel") == nullptr);
        EXPECT(manager.get_ap()["Channel"] == 0);
    }

    {
        // case: WifiManager drops a hotspot pin to an interface that is gone, or moves it to the AP one (#4355)
        auto& nm = fresh_nm();
        const std::string wlan0 = nm.add_device("wlan0").path;
        NmSettings stale = image_hotspot();
        replace_setting(stale, "connection", "interface-name", DBusValue::s("wlan9"));
        const std::string path = nm.add_connection(stale);
        WifiManager manager("unused");
        manager.set_ap("Rig", "", "bg", 6, true);  // NetworkManager refuses a profile pinned to another interface
        EXPECT(find_setting(nm.connection(path)->settings, "connection", "interface-name") == nullptr);
        EXPECT(nm.device(wlan0)->active_connection != "/");

        nm.add_device("ap0");
        add_nl_interface(nm, "ap0", 7, NL80211_IFTYPE_AP);
        nm.active.clear();
        nm.device(wlan0)->active_connection = "/";
        nm.connection(path)->settings = stale;
        manager.set_ap("Rig", "", "bg", 6, true);
        EXPECT(text_of(nm.connection(path)->settings, "connection", "interface-name") == "ap0");
        EXPECT(nm.device(wlan0)->active_connection == "/");
    }

    {
        // case: WifiManager keeps a wpa-psk or sae hotspot as it is and writes wpa-psk over any other key-mgmt (#4355)
        for (const auto& [stored, written] : {std::pair{"none", "wpa-psk"}, std::pair{"wpa-eap", "wpa-psk"},
                                              std::pair{"wpa-psk", "wpa-psk"}, std::pair{"sae", "sae"}}) {
            auto& nm = fresh_nm();
            nm.add_device("wlan0");
            NmSettings hotspot = image_hotspot();
            replace_setting(hotspot, "802-11-wireless-security", "key-mgmt", DBusValue::s(stored));
            const std::string path = nm.add_connection(hotspot);
            WifiManager manager("unused");
            manager.set_ap("Rig", "", "bg", 6, true);
            const NmSettings& saved = nm.connection(path)->settings;
            EXPECT(text_of(saved, "802-11-wireless-security", "key-mgmt") == written);
            EXPECT(text_of(saved, "802-11-wireless-security", "psk") == "stored-secret");
            manager.set_ap("Rig", "newpassword1", "bg", 6, true);
            EXPECT(text_of(saved, "802-11-wireless-security", "key-mgmt") == written);
            EXPECT(text_of(saved, "802-11-wireless-security", "psk") == "newpassword1");
        }
    }

    {
        // case: WifiManager moves the hotspot to 172.24.1.1/24 when its profile holds the legacy ipv4.addresses (#4355)
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        NmSettings hotspot = image_hotspot();
        replace_setting(hotspot, "ipv4", "method", DBusValue::s("manual"));
        replace_setting(hotspot, "ipv4", "address-data", address_data("10.42.0.1", 24));
        add_setting(hotspot, "ipv4", "addresses",
                    DBusValue::array(
                        "au", {DBusValue::array("u", {DBusValue::u(0x01002a0a), DBusValue::u(24), DBusValue::u(0)})}));
        const std::string path = nm.add_connection(hotspot);
        WifiManager manager("unused");
        manager.set_ap("Rig", "", "bg", 6, true);
        const NmSettings& saved = nm.connection(path)->settings;
        const auto* address = find_setting(saved, "ipv4", "address-data");
        EXPECT(address && flat(*address) == flat(address_data("172.24.1.1", 24)));
        EXPECT(find_setting(saved, "ipv4", "addresses") == nullptr);
        EXPECT(text_of(saved, "ipv4", "method") == "shared");
    }

    {
        // case: WifiManager secures an open hotspot when it gets a passphrase and only then (#4355)
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        const std::string path = nm.add_connection(nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap"));
        WifiManager manager("unused");
        manager.set_ap("Rig", "", "bg", 0, false);
        EXPECT(find_setting(nm.connection(path)->settings, "802-11-wireless-security", "key-mgmt") == nullptr);
        manager.set_ap("Rig", "password1", "bg", 0, true);
        const NmSettings& saved = nm.connection(path)->settings;
        EXPECT(text_of(saved, "802-11-wireless-security", "key-mgmt") == "wpa-psk");
        EXPECT(text_of(saved, "802-11-wireless-security", "psk") == "password1");
    }

    {
        // case: WifiManager limits a hotspot with none of proto, pairwise and group to WPA2 with CCMP (#4355)
        const auto is_wpa2_ccmp = [](const NmSettings& settings) {
            const auto is = [&](const char* key, const char* value) {
                const auto* v = find_setting(settings, "802-11-wireless-security", key);
                return v && flat(*v) == flat(string_list(value));
            };
            return is("proto", "rsn") && is("pairwise", "ccmp") && is("group", "ccmp");
        };
        auto& nm = fresh_nm();
        nm.add_device("wlan0");
        WifiManager manager("unused");
        manager.set_ap("Rig", "password1", "bg", 0, true);  // a new profile
        EXPECT(nm.count("AddConnection") == 1 && is_wpa2_ccmp(nm.connections[0].settings));

        NmSettings bare = image_hotspot();
        for (const char* key : {"proto", "pairwise", "group"}) remove_setting(bare, "802-11-wireless-security", key);
        nm.connections[0].settings = bare;
        manager.set_ap("Rig", "", "bg", 0, true);
        EXPECT(is_wpa2_ccmp(nm.connections[0].settings));
        nm.connections[0].settings = nm_profile("OpenAstro-AP", "uuid-ap", "Rig", "ap");  // open: gets its first psk
        manager.set_ap("Rig", "password1", "bg", 0, true);
        EXPECT(is_wpa2_ccmp(nm.connections[0].settings));

        // One stored value of the three is a choice: it stays, and the other two are not added.
        for (const std::string stored : {"proto", "pairwise", "group"}) {
            nm.connections[0].settings = bare;
            add_setting(nm.connections[0].settings, "802-11-wireless-security", stored, string_list("other"));
            manager.set_ap("Rig", "newpassword1", "bg", 0, true);
            for (const std::string key : {"proto", "pairwise", "group"}) {
                const auto* v = find_setting(nm.connections[0].settings, "802-11-wireless-security", key);
                EXPECT(key == stored ? v && flat(*v) == flat(string_list("other")) : v == nullptr);
            }
        }
    }

    {
        // case: WifiManager refuses a hotspot without a Wi-Fi device and reports NetworkManager's refusals
        auto& nm = fresh_nm();
        {
            WifiManager manager("unused");
            const auto set = [&] { manager.set_ap("Rig", "password1", "bg", 0, true); };
            for (const std::string& bad : {std::string("short"), std::string(64, 'p')}) {
                EXPECT(wifi_error([&] { manager.set_ap("Rig", bad, "bg", 0, true); }) ==
                       "Passphrase must be 8-63 characters");
            }
            EXPECT(nm.calls.empty());  // refused before NetworkManager is asked
            EXPECT(wifi_error(set) == "no wifi device");
            nm.add_device("wlan0");
            nm.script("AddConnection", {-EACCES});
            EXPECT(wifi_error(set) == "AddConnection failed: scripted failure: AddConnection");
            nm.script("ActivateConnection", {-EACCES});
            EXPECT(wifi_error(set) == "ActivateConnection failed: scripted failure: ActivateConnection");
            nm.script("Update", {-EACCES});
            EXPECT(wifi_error(set) == "Update (patch) failed: scripted failure: Update");
            nm.script("sd_bus_message_new_method_call", {-ENOMEM});
            EXPECT(wifi_error(set).find("Update new_method_call: ") == 0);
        }
        EXPECT(nm.connections.size() == 1);
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager sets the client adapter over the bus and reports a store it cannot write
        auto& nm = fresh_nm();
        nm.add_device("wlan0", "aa:aa:aa:aa:aa:01");
        nm.add_device("wlan1", "BB:BB:BB:BB:BB:02");
        const std::string home = nm.add_connection(nm_profile("Home", "uuid-home", "Home", "infrastructure", "wlan0"));
        TemporaryDirectory dir;
        {
            WifiManager manager(dir.path());
            EXPECT((manager.set_client_adapter("bb:bb:bb:bb:bb:02") ==
                    nlohmann::json{{"PreferredMac", "bb:bb:bb:bb:bb:02"}, {"Device", "wlan1"}}));
            EXPECT(text_of(nm.connection(home)->settings, "connection", "interface-name") == "wlan1");
            const auto status = manager.status();
            EXPECT(status["Device"] == "wlan1" && status["PreferredMac"] == "bb:bb:bb:bb:bb:02");
        }
        write_text(dir.path() + "/blocker", "");
        {
            WifiManager manager(dir.path() + "/blocker");  // the state directory is a file
            EXPECT(wifi_error([&] {
                       manager.set_client_adapter("aa:aa:aa:aa:aa:01");
                   }).find("could not store the client adapter in " + dir.path() + "/blocker/wifi_client_adapter: ") ==
                   0);
        }
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager sets the regulatory country through nl80211 and persists it
        TemporaryDirectory dir;
        auto& nm = fresh_nm();
        nm.nl.cap_net_admin = true;
        {
            WifiManager manager(dir.path());
            EXPECT((manager.get_country() == nlohmann::json{{"Alpha2", ""}}));
            for (const char* bad : {"us", "USA", "U1", ""}) {
                EXPECT(wifi_error([&] { manager.set_country(bad); }) ==
                       "Alpha2 must be a two-letter uppercase ISO country code");
            }
            EXPECT(nm.nl.requests.empty());
            manager.set_country("DE");
            EXPECT((manager.get_country() == nlohmann::json{{"Alpha2", "DE"}}));
        }
        EXPECT(nm.nl.regdom == "DE" && nm.nl.requests.size() == 2);
        EXPECT(nm.nl.requests[0].type == GENL_ID_CTRL && nm.nl.requests[0].cmd == CTRL_CMD_GETFAMILY &&
               nm.nl.requests[0].text == "nl80211");
        EXPECT(nm.nl.requests[1].type == nm.nl.family_id && nm.nl.requests[1].cmd == NL80211_CMD_REQ_SET_REG &&
               nm.nl.requests[1].text == "DE" && (nm.nl.requests[1].flags & NLM_F_ACK) != 0);
        std::ifstream stored(dir.path() + "/wifi_country");
        std::string line;
        EXPECT(std::getline(stored, line) && line == "DE");
        // Applied, but the state directory is a file: the persist failure is reported.
        write_text(dir.path() + "/blocker", "");
        {
            WifiManager manager(dir.path() + "/blocker");
            EXPECT(wifi_error([&] {
                       manager.set_country("FR");
                   }).find("country applied but could not persist to " + dir.path() + "/blocker/wifi_country: ") == 0);
        }
        EXPECT(nm.nl.regdom == "FR");
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager reports a regulatory change the kernel refused and does not persist it
        TemporaryDirectory dir;
        auto& nm = fresh_nm();  // cap_net_admin false: the kernel answers EPERM
        {
            WifiManager manager(dir.path());
            EXPECT(wifi_error([&] { manager.set_country("DE"); }) ==
                   "REQ_SET_REG failed (needs CAP_NET_ADMIN): " + std::string(std::strerror(EPERM)));
            EXPECT((manager.get_country() == nlohmann::json{{"Alpha2", ""}}));
        }
        EXPECT(nm.nl.regdom == "00" && !std::filesystem::exists(dir.path() + "/wifi_country"));
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager reports each netlink failure of a regulatory change and persists nothing
        TemporaryDirectory dir;
        auto& nm = fresh_nm();
        nm.nl.cap_net_admin = true;
        struct Failure {
            void (*arrange)(FakeNmBus&);
            const char* prefix;
        };
        const Failure failures[] = {
            {[](FakeNmBus& f) { f.script("socket", {-EMFILE}); }, "netlink socket: "},
            {[](FakeNmBus& f) { f.script("send", {-ENOBUFS}); }, "netlink send: "},
            {[](FakeNmBus& f) { f.nl.withhold_next = true; }, "netlink recv: "},
            {[](FakeNmBus& f) { f.nl.oversize_next = true; }, "netlink reply truncated ("},
            {[](FakeNmBus& f) { f.nl.family_present = false; }, "nl80211 family lookup: "},
            {[](FakeNmBus& f) {
                 f.nl.family_present = true;
                 f.nl.family_reply_has_id = false;
             },
             "nl80211 family not found (no wireless stack?)"},
        };
        {
            WifiManager manager(dir.path());
            for (const auto& failure : failures) {
                failure.arrange(nm);
                const std::string error = wifi_error([&] { manager.set_country("DE"); });
                EXPECT(error.find(failure.prefix) == 0);
                EXPECT(nm.nl.open_sockets() == 0);
            }
        }
        EXPECT(nm.nl.regdom == "00" && !std::filesystem::exists(dir.path() + "/wifi_country"));
        EXPECT(quiet(nm));
    }

    {
        // case: WifiManager re-applies the persisted country at startup and never throws
        TemporaryDirectory dir;
        auto& nm = fresh_nm();
        {
            WifiManager manager(dir.path());
            manager.apply_persisted_country();  // nothing stored
            write_text(dir.path() + "/wifi_country", "USA\n");
            manager.apply_persisted_country();  // not two letters
            EXPECT(nm.nl.requests.empty());
            write_text(dir.path() + "/wifi_country", "US\n");
            manager.apply_persisted_country();  // refused without CAP_NET_ADMIN: reported, not thrown
            EXPECT(nm.nl.regdom == "00" && nm.nl.requests.size() == 2);
            nm.nl.cap_net_admin = true;
            manager.apply_persisted_country();
            EXPECT(nm.nl.regdom == "US");
        }
        EXPECT(quiet(nm));
    }

    std::cout << "Wi-Fi profile backend tests passed\n";
    return 0;
}
