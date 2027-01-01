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

#include "alpacahttp/wifi_manager.h"

#include <alpacacore/util/atomic_file.h>
#include <alpacacore/util/serial_io.h>
#include <linux/genetlink.h>
#include <linux/netlink.h>
#include <linux/nl80211.h>
#include <net/if.h>
#include <sys/socket.h>
#include <systemd/sd-bus.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <vector>

#include "alpacahttp/util/logging_adapter.h"

namespace alpacahttp::util {

namespace detail {

WifiSettingValue WifiSettingValue::str(std::string value) {
    WifiSettingValue result;
    result.type = 's';
    result.string_value = std::move(value);
    return result;
}

WifiSettingValue WifiSettingValue::boolean(bool value) {
    WifiSettingValue result;
    result.type = 'b';
    result.boolean_value = value;
    return result;
}

WifiSettingValue WifiSettingValue::i32(std::int32_t value) {
    WifiSettingValue result;
    result.type = 'i';
    result.integer_value = value;
    return result;
}

WifiSettingValue WifiSettingValue::u32(std::uint32_t value) {
    WifiSettingValue result;
    result.type = 'u';
    result.integer_value = value;
    return result;
}

WifiSettingValue WifiSettingValue::bytearr(const std::string& value) {
    return {'y', {}, 0, false, std::vector<std::uint8_t>(value.begin(), value.end()), {}};
}

WifiSettingValue WifiSettingValue::strlist(std::vector<std::string> values) {
    WifiSettingValue result;
    result.type = 'l';
    result.strings = std::move(values);
    return result;
}

WifiSettingValue WifiSettingValue::ip4_address(std::string address, std::uint32_t prefix) {
    WifiSettingValue result = str(std::move(address));
    result.type = 'a';
    result.integer_value = prefix;
    return result;
}

WifiSettingValue WifiSettingValue::removed() { return {}; }

}  // namespace detail

using detail::WifiDeviceRoles;
using detail::WifiProfileBackend;
using detail::WifiSettings;
using detail::WifiSettingSection;
using detail::WifiSettingValue;
using SVal = WifiSettingValue;
using Section = WifiSettingSection;
using SettingsSpec = WifiSettings;

std::string ssid_to_hex(std::string_view ssid) {
    constexpr char digits[] = "0123456789abcdef";
    std::string out(ssid.size() * 2, '\0');
    for (std::size_t i = 0; i < ssid.size(); ++i) {
        const auto byte = static_cast<unsigned char>(ssid[i]);
        out[2 * i] = digits[byte >> 4];
        out[2 * i + 1] = digits[byte & 0x0f];
    }
    return out;
}

std::string ssid_from_hex(std::string_view hex) {
    if (hex.empty() || hex.size() > 64 || hex.size() % 2 != 0) {
        throw WifiError("SsidHex must encode 1-32 bytes as even-length hexadecimal");
    }
    const auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    std::string out;
    out.reserve(hex.size() / 2);
    for (std::size_t i = 0; i < hex.size(); i += 2) {
        const int hi = nibble(hex[i]);
        const int lo = nibble(hex[i + 1]);
        if (hi < 0 || lo < 0) throw WifiError("SsidHex must contain only hexadecimal characters");
        out.push_back(static_cast<char>((hi << 4) | lo));
    }
    return out;
}

std::string ssid_connection_id(std::string_view ssid, const std::optional<std::string>& existing_id) {
    if (existing_id) return *existing_id;
    bool safe_text_id = ssid.find('\0') == std::string_view::npos;
    if (safe_text_id) {
        try {
            (void)nlohmann::json(std::string(ssid)).dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        } catch (const nlohmann::json::exception&) {
            safe_text_id = false;
        }
    }
    return safe_text_id ? std::string(ssid) : "Wi-Fi " + ssid_to_hex(ssid);
}

namespace {

constexpr const char* kNmService = "org.freedesktop.NetworkManager";
constexpr const char* kNmPath = "/org/freedesktop/NetworkManager";
constexpr const char* kNmIface = "org.freedesktop.NetworkManager";
constexpr const char* kNmDeviceIface = "org.freedesktop.NetworkManager.Device";
constexpr const char* kNmWirelessIface = "org.freedesktop.NetworkManager.Device.Wireless";
constexpr const char* kNmApIface = "org.freedesktop.NetworkManager.AccessPoint";
constexpr const char* kNmSettingsPath = "/org/freedesktop/NetworkManager/Settings";
constexpr const char* kNmSettingsIface = "org.freedesktop.NetworkManager.Settings";
constexpr const char* kNmConnIface = "org.freedesktop.NetworkManager.Settings.Connection";
constexpr const char* kNmActiveIface = "org.freedesktop.NetworkManager.Connection.Active";
constexpr const char* kNmIp4Iface = "org.freedesktop.NetworkManager.IP4Config";

// NMDeviceType
constexpr std::uint32_t kDeviceTypeWifi = 2;
// NMDeviceWifiCapabilities
constexpr std::uint32_t kCapAp = 0x40;
constexpr std::uint32_t kCapFreq2 = 0x200;
constexpr std::uint32_t kCapFreq5 = 0x400;
// NMDeviceState
constexpr std::uint32_t kStateDisconnected = 30;
constexpr std::uint32_t kStatePrepare = 40;
constexpr std::uint32_t kStateActivated = 100;
constexpr std::uint32_t kStateFailed = 120;

// Why a join failed, as status() names it, from the NMDeviceStateReason of the failure.
const char* join_failure_word(std::uint32_t reason) {
    switch (reason) {
        case 7:  // NO_SECRETS: mostly a wrong passphrase; an association that timed out ends here too
            return "password";
        case 53:  // SSID_NOT_FOUND: also a wrong WPA3 passphrase, where wpa_supplicant does the SAE exchange
            return "not-found";
        case 5:   // IP_CONFIG_UNAVAILABLE
        case 15:  // DHCP_START_FAILED
        case 16:  // DHCP_ERROR
        case 17:  // DHCP_FAILED
            return "no-address";
        default:
            return "other";
    }
}

void throw_bus(const char* what, int r, const sd_bus_error* err = nullptr) {
    std::string msg = std::string(what) + ": " +
                      (err && err->message ? std::string(err->message) : alpacacore::util::errno_string(-r));
    throw WifiError(msg);
}

// A tagged value for building a{sa{sv}} connection settings.
// Defined with the other nl80211 helpers below.
std::uint32_t nl80211_iftype(const std::string& ifname);

// The hotspot profile among the saved wifi connections: prefer the well-known
// id (kApProfileId, created by the OpenAstro imagers), falling back to the
// first ap-mode profile so a renamed hotspot is still manageable. Used by
// get_ap/set_ap/delete so they can never disagree about which profile is
// "the" hotspot (PR #198 review round 2).
std::pair<std::string, nlohmann::json> pick_ap_profile(const std::vector<WifiProfileBackend::Connection>& connections) {
    std::pair<std::string, nlohmann::json> fallback;
    for (const auto& [path, s] : connections) {
        if (!s.contains("802-11-wireless") || s["802-11-wireless"].value("mode", "") != "ap") {
            continue;
        }
        if (s["connection"].value("id", "") == WifiManager::kApProfileId) {
            return {path, s};
        }
        if (fallback.first.empty()) fallback = {path, s};
    }
    return fallback;
}

// Which wifi device handles client (infrastructure) operations and which
// hosts the hotspot. On single-radio boards both name the same device; on
// boards with a dedicated AP-type virtual interface (OPi 4 Pro ap0, ASIAIR
// uap0) they differ.
}  // namespace

struct WifiManager::BusHandle final : WifiProfileBackend {
    // Releases a reply message on every exit.
    struct Unref {
        void operator()(sd_bus_message* m) const { sd_bus_message_unref(m); }
    };
    using Reply = std::unique_ptr<sd_bus_message, Unref>;

    // The last join connect_profile() asked for (issue #4415). NetworkManager
    // keeps no record of a failed one: the device is back at disconnected, or
    // hosts the hotspot again, before a client can ask. Its StateChanged
    // signals wait on the connection until alive() reads them, so the next
    // request learns the outcome and no thread has to wait for it.
    struct Join {
        std::string uuid;
        bool started = false;
        bool accepted = false;  // at least every signal sent before NetworkManager's reply has been read
    };
    struct JoinFailure {
        std::string uuid;
        std::uint32_t reason = 0;
    };
    std::optional<Join> join;
    std::optional<JoinFailure> join_failure;
    sd_bus_slot* join_slot = nullptr;  // the signal match, held only while a join is open

    sd_bus* bus = nullptr;
    ~BusHandle() {
        sd_bus_slot_unref(join_slot);
        if (bus) sd_bus_unref(bus);
    }

    static int on_device_state(sd_bus_message* m, void* userdata, sd_bus_error* /*error*/) {
        auto& self = *static_cast<BusHandle*>(userdata);
        std::uint32_t state = 0;
        std::uint32_t previous = 0;
        std::uint32_t reason = 0;
        if (!self.join || sd_bus_message_read(m, "uuu", &state, &previous, &reason) <= 0) return 0;
        if (state == kStatePrepare) {
            self.join->started = true;
        } else if (!self.join->accepted) {
            // The end of the connection this join replaces, which may have been starting itself. Any other state can
            // be this join's own, sent right after the reply.
            if (state <= kStateDisconnected || state >= kStateActivated) self.join->started = false;
        } else if (!self.join->started) {
            return 0;  // the end of that connection, told after the reply
        } else if (state == kStateFailed) {
            log_info("wifi: joining profile " + self.join->uuid + " failed (NetworkManager device state reason " +
                     std::to_string(reason) + ")");
            self.join_failure = JoinFailure{self.join->uuid, reason};
            self.join.reset();
        } else if (state <= kStateDisconnected || state >= kStateActivated) {
            self.join.reset();  // joined, or another connection took the device
        }
        return 0;
    }

    // A failed join as status() reports it; `settings` is the profile's.
    static nlohmann::json join_failure_json(const JoinFailure& failure, const nlohmann::json& settings) {
        const std::string ssid = settings.value("802-11-wireless", nlohmann::json::object()).value("ssid", "");
        return {{"Uuid", failure.uuid},
                {"Ssid", ssid},
                {"SsidHex", ssid_to_hex(ssid)},
                {"Reason", join_failure_word(failure.reason)}};
    }

    // Activates a client profile and follows how that ends.
    void activate_join(const std::string& uuid, const std::string& conn_path, const std::string& device_path) {
        join.reset();
        sd_bus_slot_unref(join_slot);
        join_slot = nullptr;
        // Without the match (the bus refused it) the join still runs; only its outcome stays unknown.
        sd_bus_match_signal(bus, &join_slot, kNmService, device_path.c_str(), kNmDeviceIface, "StateChanged",
                            on_device_state, this);
        activate(conn_path, device_path);
        join_failure.reset();
        join = Join{uuid};
        read_signals();  // those NetworkManager sent before its reply
        join->accepted = true;
    }

    // Runs the callbacks of the signals that wait on the connection; never blocks.
    void read_signals() {
        while (sd_bus_process(bus, nullptr) > 0) {
        }
    }

    // False once the connection has dropped (the system bus restarted). sd-bus sees that only when it reads the
    // socket, so it reads what waits there first; it never blocks.
    bool alive() {
        read_signals();
        if (!join) join_slot = sd_bus_slot_unref(join_slot);  // settled: no more signals to collect
        return sd_bus_is_open(bus) > 0;
    }

    // ---- property helpers -------------------------------------------------

    std::string prop_string(const char* path, const char* iface, const char* prop) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        char* value = nullptr;
        int r = sd_bus_get_property_string(bus, kNmService, path, iface, prop, &err, &value);
        if (r < 0) {
            sd_bus_error_free(&err);
            return {};
        }
        std::string out = value ? value : "";
        free(value);
        return out;
    }

    // Object-path-typed property ("o") — ActiveConnection, Ip4Config,
    // ActiveAccessPoint. Reading these as "s" fails sd-bus's type check.
    std::string prop_path(const char* path, const char* iface, const char* prop) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        int r = sd_bus_get_property(bus, kNmService, path, iface, prop, &err, &m, "o");
        if (r < 0) {
            sd_bus_error_free(&err);
            return {};
        }
        const Reply reply(m);
        const char* p = nullptr;
        return sd_bus_message_read(m, "o", &p) > 0 && p ? p : "";
    }

    std::uint64_t prop_trivial(const char* path, const char* iface, const char* prop, char type,
                               std::uint64_t fallback = 0) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        std::uint64_t storage = 0;
        int r = sd_bus_get_property_trivial(bus, kNmService, path, iface, prop, &err, type, &storage);
        if (r < 0) {
            sd_bus_error_free(&err);
            return fallback;
        }
        // sd-bus writes only sizeof(actual type) bytes; storage was zeroed.
        return storage;
    }

    // Byte-array property (AP Ssid) as a string.
    std::string prop_bytes(const char* path, const char* iface, const char* prop) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        int r = sd_bus_get_property(bus, kNmService, path, iface, prop, &err, &m, "ay");
        if (r < 0) {
            sd_bus_error_free(&err);
            return {};
        }
        const Reply reply(m);
        const void* data = nullptr;
        size_t n = 0;
        if (sd_bus_message_read_array(m, 'y', &data, &n) >= 0 && data && n > 0) {
            return std::string(static_cast<const char*>(data), n);
        }
        return {};
    }

    // Call a method with no in-args that returns "ao".
    std::vector<std::string> call_objpaths(const char* path, const char* iface, const char* method) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        std::vector<std::string> out;
        int r = sd_bus_call_method(bus, kNmService, path, iface, method, &err, &m, "");
        if (r < 0) {
            sd_bus_error_free(&err);
            return out;
        }
        const Reply reply(m);
        r = sd_bus_message_enter_container(m, 'a', "o");
        if (r >= 0) {
            const char* p = nullptr;
            while (sd_bus_message_read(m, "o", &p) > 0) out.emplace_back(p);
            sd_bus_message_exit_container(m);
        }
        return out;
    }

    // Parse a connection's GetSettings() a{sa{sv}} into json (scalars and
    // ssid byte-arrays only; a nested container's key is kept with a null).
    nlohmann::json get_settings(const std::string& conn_path) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        nlohmann::json out = nlohmann::json::object();
        int r = sd_bus_call_method(bus, kNmService, conn_path.c_str(), kNmConnIface, "GetSettings", &err, &m, "");
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError("GetSettings failed: " + msg);
        }
        r = sd_bus_message_enter_container(m, 'a', "{sa{sv}}");
        if (r >= 0) {
            while (sd_bus_message_enter_container(m, 'e', "sa{sv}") > 0) {
                const char* section = nullptr;
                sd_bus_message_read(m, "s", &section);
                nlohmann::json sec = nlohmann::json::object();
                if (sd_bus_message_enter_container(m, 'a', "{sv}") >= 0) {
                    while (sd_bus_message_enter_container(m, 'e', "sv") > 0) {
                        const char* key = nullptr;
                        sd_bus_message_read(m, "s", &key);
                        const char* contents = nullptr;
                        char type = 0;
                        sd_bus_message_peek_type(m, &type, &contents);
                        if (sd_bus_message_enter_container(m, 'v', contents) >= 0) {
                            std::string ct = contents ? contents : "";
                            if (ct == "s") {
                                const char* v = nullptr;
                                sd_bus_message_read(m, "s", &v);
                                sec[key] = v ? v : "";
                            } else if (ct == "b") {
                                int v = 0;
                                sd_bus_message_read(m, "b", &v);
                                sec[key] = (v != 0);
                            } else if (ct == "i") {
                                std::int32_t v = 0;
                                sd_bus_message_read(m, "i", &v);
                                sec[key] = v;
                            } else if (ct == "u") {
                                std::uint32_t v = 0;
                                sd_bus_message_read(m, "u", &v);
                                sec[key] = v;
                            } else if (ct == "ay") {
                                const void* data = nullptr;
                                size_t n = 0;
                                sd_bus_message_read_array(m, 'y', &data, &n);
                                sec[key] = data && n ? std::string(static_cast<const char*>(data), n) : std::string();
                            } else {
                                sd_bus_message_skip(m, ct.c_str());
                                sec[key] = nullptr;
                            }
                            sd_bus_message_exit_container(m);  // v
                        }
                        sd_bus_message_exit_container(m);  // e
                    }
                    sd_bus_message_exit_container(m);  // a{sv}
                }
                if (section) out[section] = std::move(sec);
                sd_bus_message_exit_container(m);  // e
            }
            sd_bus_message_exit_container(m);
        }
        sd_bus_message_unref(m);
        return out;
    }

    static void append_entry(sd_bus_message* m, const std::string& key, const WifiSettingValue& val) {
        if (val.type == 0) return;  // removed: patch_connection has skipped the stored one
        sd_bus_message_open_container(m, 'e', "sv");
        sd_bus_message_append(m, "s", key.c_str());
        switch (val.type) {
            case 's':
                sd_bus_message_open_container(m, 'v', "s");
                sd_bus_message_append(m, "s", val.string_value.c_str());
                break;
            case 'b':
                sd_bus_message_open_container(m, 'v', "b");
                sd_bus_message_append(m, "b", val.boolean_value ? 1 : 0);
                break;
            case 'i':
                sd_bus_message_open_container(m, 'v', "i");
                sd_bus_message_append(m, "i", static_cast<std::int32_t>(val.integer_value));
                break;
            case 'u':
                sd_bus_message_open_container(m, 'v', "u");
                sd_bus_message_append(m, "u", static_cast<std::uint32_t>(val.integer_value));
                break;
            case 'y':
                sd_bus_message_open_container(m, 'v', "ay");
                sd_bus_message_append_array(m, 'y', val.bytes.data(), val.bytes.size());
                break;
            case 'l':
                sd_bus_message_open_container(m, 'v', "as");
                sd_bus_message_open_container(m, 'a', "s");
                for (const auto& value : val.strings) sd_bus_message_append(m, "s", value.c_str());
                sd_bus_message_close_container(m);
                break;
            case 'a':  // [{address: <string>, prefix: <u32>}]
                sd_bus_message_open_container(m, 'v', "aa{sv}");
                sd_bus_message_open_container(m, 'a', "a{sv}");
                sd_bus_message_open_container(m, 'a', "{sv}");
                sd_bus_message_open_container(m, 'e', "sv");
                sd_bus_message_append(m, "s", "address");
                sd_bus_message_open_container(m, 'v', "s");
                sd_bus_message_append(m, "s", val.string_value.c_str());
                sd_bus_message_close_container(m);
                sd_bus_message_close_container(m);
                sd_bus_message_open_container(m, 'e', "sv");
                sd_bus_message_append(m, "s", "prefix");
                sd_bus_message_open_container(m, 'v', "u");
                sd_bus_message_append(m, "u", static_cast<std::uint32_t>(val.integer_value));
                sd_bus_message_close_container(m);
                sd_bus_message_close_container(m);
                sd_bus_message_close_container(m);  // a{sv}
                sd_bus_message_close_container(m);  // a
                break;
        }
        sd_bus_message_close_container(m);  // v
        sd_bus_message_close_container(m);  // e
    }

    // Append a SettingsSpec as a{sa{sv}} to an open message.
    static void append_settings(sd_bus_message* m, const WifiSettings& spec) {
        sd_bus_message_open_container(m, 'a', "{sa{sv}}");
        for (const auto& [section, entries] : spec) {
            sd_bus_message_open_container(m, 'e', "sa{sv}");
            sd_bus_message_append(m, "s", section.c_str());
            sd_bus_message_open_container(m, 'a', "{sv}");
            for (const auto& [key, val] : entries) append_entry(m, key, val);
            sd_bus_message_close_container(m);  // a{sv}
            sd_bus_message_close_container(m);  // e
        }
        sd_bus_message_close_container(m);  // a{sa{sv}}
    }

    void add_connection(const WifiSettings& spec) override {
        sd_bus_message* m = nullptr;
        int r = sd_bus_message_new_method_call(bus, &m, kNmService, kNmSettingsPath, kNmSettingsIface, "AddConnection");
        if (r < 0) throw_bus("AddConnection new_method_call", r);
        append_settings(m, spec);
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* reply = nullptr;
        r = sd_bus_call(bus, m, 0, &err, &reply);
        sd_bus_message_unref(m);
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError("AddConnection failed: " + msg);
        }
        sd_bus_message_unref(reply);
    }

    // Set or remove the given keys on an existing profile, copying every other
    // section and key VERBATIM at the sd-bus message level. A JSON round-trip cannot
    // do this: get_settings() drops nested containers (static IP config,
    // 802.1x, bssid locks...), and NM's Update() replaces the whole settings
    // dict, so a rebuilt minimal spec would silently strip those settings from
    // profiles the app didn't create (PR #202 review). GetSettings omits
    // secrets; NM retains secrets absent from an Update payload, so a stored
    // psk survives unless the overrides set one.
    void patch_connection(const std::string& conn_path, const WifiSettings& overrides) override {
        auto overridden = [&](const char* section, const char* key) {
            for (const auto& [name, entries] : overrides) {
                if (name != section) continue;
                for (const auto& entry : entries) {
                    if (entry.first == key) return true;
                }
            }
            return false;
        };
        auto append_overrides = [&](sd_bus_message* m, const char* section) {
            for (const auto& [name, entries] : overrides) {
                if (name != section) continue;
                for (const auto& [key, val] : entries) append_entry(m, key, val);
            }
        };
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* src = nullptr;
        int r = sd_bus_call_method(bus, kNmService, conn_path.c_str(), kNmConnIface, "GetSettings", &err, &src, "");
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError("GetSettings failed: " + msg);
        }
        sd_bus_message* m = nullptr;
        r = sd_bus_message_new_method_call(bus, &m, kNmService, conn_path.c_str(), kNmConnIface, "Update");
        if (r < 0) {
            sd_bus_message_unref(src);
            throw_bus("Update new_method_call", r);
        }
        std::vector<std::string> seen;
        sd_bus_message_open_container(m, 'a', "{sa{sv}}");
        sd_bus_message_enter_container(src, 'a', "{sa{sv}}");
        while (sd_bus_message_enter_container(src, 'e', "sa{sv}") > 0) {
            const char* section_name = nullptr;
            sd_bus_message_read(src, "s", &section_name);
            const std::string section = section_name ? section_name : "";
            seen.push_back(section);
            sd_bus_message_open_container(m, 'e', "sa{sv}");
            sd_bus_message_append(m, "s", section.c_str());
            sd_bus_message_open_container(m, 'a', "{sv}");
            sd_bus_message_enter_container(src, 'a', "{sv}");
            while (sd_bus_message_enter_container(src, 'e', "sv") > 0) {
                const char* key = nullptr;
                sd_bus_message_read(src, "s", &key);
                if (key && overridden(section.c_str(), key)) {
                    sd_bus_message_skip(src, "v");
                } else {
                    sd_bus_message_open_container(m, 'e', "sv");
                    sd_bus_message_append(m, "s", key);
                    // Copies the variant as one complete type, however nested.
                    sd_bus_message_copy(m, src, 0);
                    sd_bus_message_close_container(m);
                }
                sd_bus_message_exit_container(src);
            }
            sd_bus_message_exit_container(src);
            append_overrides(m, section.c_str());
            sd_bus_message_close_container(m);  // a{sv}
            sd_bus_message_close_container(m);  // e
            sd_bus_message_exit_container(src);
        }
        sd_bus_message_exit_container(src);
        // Sections the profile did not have yet (e.g. first psk).
        for (const auto& [name, entries] : overrides) {
            if (std::find(seen.begin(), seen.end(), name) != seen.end()) continue;
            sd_bus_message_open_container(m, 'e', "sa{sv}");
            sd_bus_message_append(m, "s", name.c_str());
            sd_bus_message_open_container(m, 'a', "{sv}");
            for (const auto& [key, val] : entries) append_entry(m, key, val);
            sd_bus_message_close_container(m);  // a{sv}
            sd_bus_message_close_container(m);  // e
        }
        sd_bus_message_close_container(m);  // a{sa{sv}}
        sd_bus_message_unref(src);

        sd_bus_message* reply = nullptr;
        r = sd_bus_call(bus, m, 0, &err, &reply);
        sd_bus_message_unref(m);
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError("Update (patch) failed: " + msg);
        }
        sd_bus_message_unref(reply);
    }

    void simple_call(const char* path, const char* iface, const char* method) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* reply = nullptr;
        int r = sd_bus_call_method(bus, kNmService, path, iface, method, &err, &reply, "");
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError(std::string(method) + " failed: " + msg);
        }
        sd_bus_message_unref(reply);
    }

    void activate(const std::string& conn_path, const std::string& device_path) {
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* reply = nullptr;
        int r = sd_bus_call_method(bus, kNmService, kNmPath, kNmIface, "ActivateConnection", &err, &reply, "ooo",
                                   conn_path.c_str(), device_path.c_str(), "/");
        if (r < 0) {
            std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
            sd_bus_error_free(&err);
            throw WifiError("ActivateConnection failed: " + msg);
        }
        sd_bus_message_unref(reply);
    }

    // All wifi devices (path, interface-name), in NM enumeration order.
    std::vector<std::pair<std::string, std::string>> wifi_devices() {
        std::vector<std::pair<std::string, std::string>> out;
        const auto devices = call_objpaths(kNmPath, kNmIface, "GetDevices");
        for (const auto& dev : devices) {
            auto type = prop_trivial(dev.c_str(), kNmDeviceIface, "DeviceType", 'u');
            if (type == kDeviceTypeWifi) {
                out.emplace_back(dev, prop_string(dev.c_str(), kNmDeviceIface, "Interface"));
            }
        }
        return out;
    }

    // All saved wifi connections: (path, settings-json).
    std::vector<WifiProfileBackend::Connection> wifi_connections() override {
        std::vector<WifiProfileBackend::Connection> out;
        const auto paths = call_objpaths(kNmSettingsPath, kNmSettingsIface, "ListConnections");
        for (const auto& c : paths) {
            try {
                auto s = get_settings(c);
                if (s.contains("connection") && s["connection"].value("type", "") == "802-11-wireless") {
                    out.emplace_back(c, std::move(s));
                }
            } catch (const WifiError&) {
                // Skip connections we cannot read (e.g. permission-scoped).
                continue;
            }
        }
        return out;
    }

    std::pair<std::string, nlohmann::json> ap_profile() { return pick_ap_profile(wifi_connections()); }

    // Assign wifi devices to roles. Boards with a dedicated AP-type virtual
    // interface run hotspot and client on separate interfaces concurrently;
    // NM will otherwise happily activate a client profile on the AP
    // interface, displacing the hotspot (OPi 4 Pro field bug, 2026-08-13).
    // AP device preference: the hotspot profile's pinned interface-name >
    // the device currently hosting the hotspot > nl80211 iftype AP > the
    // client device (single radio). Client device: first non-AP-type device
    // that is not the AP device > any other device > the AP device.
    WifiDeviceRoles device_roles() override {
        WifiDeviceRoles out;
        auto devs = wifi_devices();
        out.count = devs.size();
        if (devs.empty()) return out;

        std::string pinned, ap_uuid;
        {
            auto [ap_prof_path, ap_prof] = ap_profile();
            if (!ap_prof_path.empty()) {
                pinned = ap_prof["connection"].value("interface-name", "");
                ap_uuid = ap_prof["connection"].value("uuid", "");
            }
        }

        const std::pair<std::string, std::string>* ap = nullptr;
        if (!pinned.empty()) {
            for (const auto& d : devs) {
                if (d.second == pinned) {
                    ap = &d;
                    break;
                }
            }
        }
        if (!ap && !ap_uuid.empty()) {
            for (const auto& d : devs) {
                if (active_uuid(d.first) == ap_uuid) {
                    ap = &d;
                    break;
                }
            }
        }
        if (!ap) {
            for (const auto& d : devs) {
                if (nl80211_iftype(d.second) == NL80211_IFTYPE_AP) {
                    ap = &d;
                    break;
                }
            }
        }

        const std::pair<std::string, std::string>* client = nullptr;
        for (const auto& d : devs) {
            if (ap && d.first == ap->first) continue;
            if (nl80211_iftype(d.second) != NL80211_IFTYPE_AP) {
                client = &d;
                break;
            }
        }
        if (!client) {
            for (const auto& d : devs) {
                if (!ap || d.first != ap->first) {
                    client = &d;
                    break;
                }
            }
        }
        if (!client) client = ap;
        if (!client) client = &devs.front();
        if (!ap) ap = client;

        out.client_path = client->first;
        out.client_if = client->second;
        out.ap_path = ap->first;
        out.ap_if = ap->second;
        // Issue #856: each device with its permanent MAC, read as a typed "s"
        // property and accepted only in the six-pair form (a virtual interface
        // or an older NM reports none, and that adapter cannot be chosen).
        const bool dedicated_ap = out.ap_path != out.client_path;
        for (const auto& d : devs) {
            detail::WifiAdapter adapter;
            adapter.path = d.first;
            adapter.interface = d.second;
            adapter.mac =
                detail::normalize_mac(prop_string(d.first.c_str(), kNmWirelessIface, "PermHwAddress")).value_or("");
            adapter.is_ap = dedicated_ap && d.first == out.ap_path;
            out.adapters.push_back(std::move(adapter));
        }
        return out;
    }

    // Uuids of the active connections across all wifi devices.
    std::vector<std::string> active_uuids() {
        std::vector<std::string> out;
        const auto devices = wifi_devices();
        for (const auto& d : devices) {
            auto u = active_uuid(d.first);
            if (!u.empty()) out.push_back(u);
        }
        return out;
    }

    // Uuid of the active connection on a device ("" if none).
    std::string active_uuid(const std::string& device_path) {
        auto active = prop_path(device_path.c_str(), kNmDeviceIface, "ActiveConnection");
        if (active.empty() || active == "/") return "";
        return prop_string(active.c_str(), kNmActiveIface, "Uuid");
    }

    std::string device_ip4(const std::string& device_path) {
        auto cfg = prop_path(device_path.c_str(), kNmDeviceIface, "Ip4Config");
        if (cfg.empty() || cfg == "/") return "";
        // AddressData is aa{sv}; read the first "address" string.
        sd_bus_error err = SD_BUS_ERROR_NULL;
        sd_bus_message* m = nullptr;
        std::string out;
        int r = sd_bus_get_property(bus, kNmService, cfg.c_str(), kNmIp4Iface, "AddressData", &err, &m, "aa{sv}");
        if (r < 0) {
            sd_bus_error_free(&err);
            return out;
        }
        if (sd_bus_message_enter_container(m, 'a', "a{sv}") >= 0) {
            if (sd_bus_message_enter_container(m, 'a', "{sv}") >= 0) {
                while (sd_bus_message_enter_container(m, 'e', "sv") > 0) {
                    const char* key = nullptr;
                    sd_bus_message_read(m, "s", &key);
                    const char* contents = nullptr;
                    char type = 0;
                    sd_bus_message_peek_type(m, &type, &contents);
                    if (sd_bus_message_enter_container(m, 'v', contents) >= 0) {
                        if (key && std::string(key) == "address" && contents && std::string(contents) == "s") {
                            const char* v = nullptr;
                            sd_bus_message_read(m, "s", &v);
                            if (v) out = v;
                        } else {
                            sd_bus_message_skip(m, contents);
                        }
                        sd_bus_message_exit_container(m);
                    }
                    sd_bus_message_exit_container(m);
                }
                sd_bus_message_exit_container(m);
            }
            sd_bus_message_exit_container(m);
        }
        sd_bus_message_unref(m);
        return out;
    }
};

// ---- nl80211 helpers ---------------------------------------------------------

namespace {

struct FdGuard {
    int fd;
    ~FdGuard() { close(fd); }
};

std::vector<char> genl_build(std::uint16_t nl_type, std::uint8_t genl_cmd, std::uint16_t attr_type,
                             const void* attr_data, std::uint16_t attr_len) {
    size_t attr_space = NLA_HDRLEN + NLA_ALIGN(attr_len);
    size_t total = NLMSG_SPACE(GENL_HDRLEN) + attr_space;
    std::vector<char> buf(total, 0);
    auto* nlh = reinterpret_cast<nlmsghdr*>(buf.data());
    nlh->nlmsg_len = static_cast<std::uint32_t>(total);
    nlh->nlmsg_type = nl_type;
    nlh->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
    nlh->nlmsg_seq = 1;
    auto* genl = reinterpret_cast<genlmsghdr*>(NLMSG_DATA(nlh));
    genl->cmd = genl_cmd;
    genl->version = 1;
    auto* attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(genl) + GENL_HDRLEN);
    attr->nla_type = attr_type;
    attr->nla_len = static_cast<std::uint16_t>(NLA_HDRLEN + attr_len);
    std::memcpy(reinterpret_cast<char*>(attr) + NLA_HDRLEN, attr_data, attr_len);
    return buf;
}

// Every request carries NLM_F_ACK, so the kernel answers with its reply
// datagram(s) and then a separate ACK (an NLMSG_ERROR, error 0 on success),
// or with the error alone. Read through that NLMSG_ERROR: reading one datagram
// left the ACK queued, and the next request on the socket read it as its own
// answer (issue #2898). `reply` holds every datagram read, in order.
void genl_send_recv(int fd, std::vector<char>& msg, std::vector<char>& reply) {
    if (send(fd, msg.data(), msg.size(), 0) < 0) {
        throw WifiError(std::string("netlink send: ") + alpacacore::util::errno_string(errno));
    }
    reply.clear();
    // The GETFAMILY descriptor can be large on some drivers. MSG_TRUNC
    // makes recv() return the real datagram length even when it exceeds
    // the buffer, so truncation is detected instead of parsing a partial
    // message (PR #198 review).
    std::vector<char> datagram(32768);
    for (bool acked = false; !acked;) {
        // Blocking recv under a WifiManager mutex is intentional: netlink
        // round-trips are local and fast, and the mutexes exist to serialize
        // whole operations, not to bound their latency.
        // NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection): local netlink, serialized on purpose
        ssize_t n = recv(fd, datagram.data(), datagram.size(), MSG_TRUNC);
        if (n < 0) throw WifiError(std::string("netlink recv: ") + alpacacore::util::errno_string(errno));
        if (static_cast<size_t>(n) > datagram.size()) {
            throw WifiError("netlink reply truncated (" + std::to_string(n) + " bytes)");
        }
        size_t remaining = static_cast<size_t>(n);
        for (auto* nlh = reinterpret_cast<nlmsghdr*>(datagram.data()); NLMSG_OK(nlh, remaining);
             nlh = NLMSG_NEXT(nlh, remaining)) {
            acked = acked || nlh->nlmsg_type == NLMSG_ERROR;
        }
        reply.insert(reply.end(), datagram.begin(), datagram.begin() + NLMSG_ALIGN(n));
    }
}

std::uint16_t nl80211_family_id(int fd) {
    const char family_name[] = "nl80211";
    auto req = genl_build(GENL_ID_CTRL, CTRL_CMD_GETFAMILY, CTRL_ATTR_FAMILY_NAME, family_name, sizeof(family_name));
    std::vector<char> reply;
    genl_send_recv(fd, req, reply);

    std::uint16_t family_id = 0;
    size_t remaining = reply.size();
    for (auto* nlh = reinterpret_cast<nlmsghdr*>(reply.data()); NLMSG_OK(nlh, remaining);
         nlh = NLMSG_NEXT(nlh, remaining)) {
        if (nlh->nlmsg_type == NLMSG_ERROR) {
            auto* e = static_cast<nlmsgerr*>(NLMSG_DATA(nlh));
            if (e->error != 0) {
                throw WifiError(std::string("nl80211 family lookup: ") + alpacacore::util::errno_string(-e->error));
            }
            continue;
        }
        auto* genl = static_cast<genlmsghdr*>(NLMSG_DATA(nlh));
        int len = static_cast<int>(nlh->nlmsg_len) - static_cast<int>(NLMSG_LENGTH(GENL_HDRLEN));
        auto* attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(genl) + GENL_HDRLEN);
        while (len > 0 && attr->nla_len >= NLA_HDRLEN && static_cast<int>(attr->nla_len) <= len) {
            if ((attr->nla_type & NLA_TYPE_MASK) == CTRL_ATTR_FAMILY_ID) {
                family_id = *reinterpret_cast<std::uint16_t*>(reinterpret_cast<char*>(attr) + NLA_HDRLEN);
            }
            int step = NLA_ALIGN(attr->nla_len);
            len -= step;
            attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(attr) + step);
        }
    }
    if (family_id == 0) throw WifiError("nl80211 family not found (no wireless stack?)");
    return family_id;
}

// Interface operating type via nl80211 GET_INTERFACE (the in-process
// equivalent of `iw dev <ifname> info` "type"). Unprivileged. Returns an
// NL80211_IFTYPE_* value, or UINT32_MAX when it cannot be determined —
// callers must treat that as "not an AP interface" rather than failing,
// so boards without nl80211 quirks keep working.
std::uint32_t nl80211_iftype(const std::string& ifname) {
    unsigned idx = if_nametoindex(ifname.c_str());
    if (idx == 0) return UINT32_MAX;
    int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_GENERIC);
    if (fd < 0) return UINT32_MAX;
    FdGuard guard{fd};
    try {
        auto family_id = nl80211_family_id(fd);
        std::uint32_t ifindex = idx;
        auto req = genl_build(family_id, NL80211_CMD_GET_INTERFACE, NL80211_ATTR_IFINDEX, &ifindex, sizeof(ifindex));
        std::vector<char> reply;
        genl_send_recv(fd, req, reply);
        size_t remaining = reply.size();
        for (auto* nlh = reinterpret_cast<nlmsghdr*>(reply.data()); NLMSG_OK(nlh, remaining);
             nlh = NLMSG_NEXT(nlh, remaining)) {
            if (nlh->nlmsg_type != family_id) continue;
            auto* genl = static_cast<genlmsghdr*>(NLMSG_DATA(nlh));
            int len = static_cast<int>(nlh->nlmsg_len) - static_cast<int>(NLMSG_LENGTH(GENL_HDRLEN));
            auto* attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(genl) + GENL_HDRLEN);
            while (len > 0 && attr->nla_len >= NLA_HDRLEN && static_cast<int>(attr->nla_len) <= len) {
                if ((attr->nla_type & NLA_TYPE_MASK) == NL80211_ATTR_IFTYPE) {
                    return *reinterpret_cast<std::uint32_t*>(reinterpret_cast<char*>(attr) + NLA_HDRLEN);
                }
                int step = NLA_ALIGN(attr->nla_len);
                len -= step;
                attr = reinterpret_cast<nlattr*>(reinterpret_cast<char*>(attr) + step);
            }
        }
    } catch (const WifiError&) {
        // Best-effort probe: callers treat "unknown" as "not an AP
        // interface" so boards without nl80211 quirks keep working.
        return UINT32_MAX;
    }
    return UINT32_MAX;
}

// Equivalent of `iw reg set <alpha2>` — a single generic-netlink request.
// Needs CAP_NET_ADMIN (granted to the service as an ambient capability).
void nl80211_set_regdom(const std::string& alpha2) {
    int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_GENERIC);
    if (fd < 0) throw WifiError(std::string("netlink socket: ") + alpacacore::util::errno_string(errno));
    FdGuard guard{fd};

    auto family_id = nl80211_family_id(fd);

    // Send REQ_SET_REG with the alpha2 (NUL-terminated).
    char cc[3] = {alpha2[0], alpha2[1], 0};
    auto set_req = genl_build(family_id, NL80211_CMD_REQ_SET_REG, NL80211_ATTR_REG_ALPHA2, cc, sizeof(cc));
    std::vector<char> ack;
    genl_send_recv(fd, set_req, ack);
    size_t ack_remaining = ack.size();
    for (auto* nlh = reinterpret_cast<nlmsghdr*>(ack.data()); NLMSG_OK(nlh, ack_remaining);
         nlh = NLMSG_NEXT(nlh, ack_remaining)) {
        if (nlh->nlmsg_type == NLMSG_ERROR) {
            auto* e = static_cast<nlmsgerr*>(NLMSG_DATA(nlh));
            if (e->error != 0) {
                throw WifiError(std::string("REQ_SET_REG failed (needs CAP_NET_ADMIN): ") +
                                alpacacore::util::errno_string(-e->error));
            }
        }
    }
}

std::string security_label(std::uint32_t wpa_flags, std::uint32_t rsn_flags) {
    constexpr std::uint32_t kKeyMgmtPsk = 0x100;  // NM_802_11_AP_SEC_KEY_MGMT_PSK
    constexpr std::uint32_t kKeyMgmtSae = 0x400;  // NM_802_11_AP_SEC_KEY_MGMT_SAE
    if (rsn_flags & kKeyMgmtSae) {
        return (rsn_flags & kKeyMgmtPsk) ? "WPA2/WPA3" : "WPA3";
    }
    if (rsn_flags != 0) return "WPA2";
    if (wpa_flags != 0) return "WPA";
    return "Open";
}

}  // namespace

// ---- WifiManager ------------------------------------------------------------

namespace detail {

std::optional<std::string> normalize_mac(std::string_view mac) {
    if (mac.size() != 17) return std::nullopt;
    std::string out(mac);
    for (std::size_t i = 0; i < out.size(); ++i) {
        const auto c = static_cast<unsigned char>(out[i]);
        if (i % 3 == 2) {
            if (c != ':') return std::nullopt;
        } else if (std::isxdigit(c) == 0) {
            return std::nullopt;
        } else {
            out[i] = static_cast<char>(std::tolower(c));
        }
    }
    return out;
}

WifiDeviceRoles apply_client_preference(WifiDeviceRoles roles, const std::string& preferred_mac, std::string& note) {
    note.clear();
    if (preferred_mac.empty() || roles.count == 0) return roles;
    const bool dedicated_ap = roles.ap_path != roles.client_path;
    for (const auto& adapter : roles.adapters) {
        if (adapter.mac != preferred_mac) continue;
        // The hotspot's own interface (often a virtual one on the same radio,
        // sharing its MAC) is never the client device on such a board.
        if (dedicated_ap && adapter.path == roles.ap_path) continue;
        roles.client_path = adapter.path;
        roles.client_if = adapter.interface;
        return roles;
    }
    note = "preferred Wi-Fi client adapter " + preferred_mac + " is absent; using " + roles.client_if;
    return roles;
}

}  // namespace detail

WifiManager::WifiManager(std::string state_dir, alpacacore::util::TaskClock& clock)
    : state_dir_(std::move(state_dir)), clock_(clock) {}

WifiManager::WifiManager(std::string state_dir, detail::WifiProfileBackend& backend)
    : state_dir_(std::move(state_dir)), clock_(alpacacore::util::default_task_clock()), profile_backend_(&backend) {}

WifiManager::~WifiManager() { delete bus_; }

void WifiManager::ensure_bus_locked() {
    if (profile_backend_) throw WifiError("operation unavailable with injected Wi-Fi profile backend");
    if (bus_ && bus_->alive()) return;
    delete bus_;
    bus_ = new BusHandle();
    // Its own connection, not sd_bus_default_system(): that one belongs to the thread that opened it, and a request's
    // thread ends before the connection does.
    int r = sd_bus_open_system(&bus_->bus);
    if (r < 0) {
        delete bus_;
        bus_ = nullptr;
        throw WifiError(std::string("cannot connect to system bus: ") + alpacacore::util::errno_string(-r));
    }
}

detail::WifiProfileBackend& WifiManager::profile_backend_locked() {
    if (profile_backend_) return *profile_backend_;
    ensure_bus_locked();
    return *bus_;
}

std::string WifiManager::country_file() const { return state_dir_ + "/wifi_country"; }

std::string WifiManager::client_adapter_file() const { return state_dir_ + "/wifi_client_adapter"; }

std::string WifiManager::preferred_mac_locked() const {
    std::ifstream f(client_adapter_file());
    std::string mac;
    if (!f || !std::getline(f, mac)) return {};
    return detail::normalize_mac(mac).value_or("");
}

detail::WifiDeviceRoles WifiManager::resolved_roles_locked(detail::WifiProfileBackend& backend) {
    std::string note;
    auto roles = detail::apply_client_preference(backend.device_roles(), preferred_mac_locked(), note);
    // Once per change: status() is polled, and an unplugged dongle is not an error (INFO, decision 0007 rule 9).
    if (note != logged_absent_note_) {
        if (!note.empty()) log_info("wifi: " + note);
        logged_absent_note_ = note;
    }
    return roles;
}

void WifiManager::repin_client_profiles_locked(detail::WifiProfileBackend& backend,
                                               const detail::WifiDeviceRoles& roles) {
    if (roles.count <= 1 || roles.client_if.empty()) return;  // single radio: no pin, as before
    for (const auto& [path, s] : backend.wifi_connections()) {
        const bool is_ap = s.contains("802-11-wireless") && s["802-11-wireless"].value("mode", "") == "ap";
        if (is_ap || !s.contains("connection")) continue;
        if (s["connection"].value("interface-name", "") == roles.client_if) continue;
        // Read-modify-write of the one key: every other setting stays as stored (issue #1690).
        backend.patch_connection(path, {{"connection", {{"interface-name", SVal::str(roles.client_if)}}}});
    }
}

nlohmann::json WifiManager::set_client_adapter(const std::string& mac) {
    std::string preferred;
    if (!mac.empty()) {
        auto normalized = detail::normalize_mac(mac);
        if (!normalized) throw WifiError("Mac must be six hex pairs separated by ':' (or empty to clear)");
        preferred = *normalized;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    auto& backend = profile_backend_locked();
    const auto roles = backend.device_roles();
    if (!preferred.empty()) {
        bool usable = false;
        bool hotspot_radio = false;
        for (const auto& adapter : roles.adapters) {
            if (adapter.mac != preferred) continue;
            if (adapter.is_ap) {
                hotspot_radio = true;
            } else {
                usable = true;
            }
        }
        if (!usable) {
            throw WifiError(hotspot_radio ? "Mac " + preferred + " is the hotspot's own interface; pick another adapter"
                                          : "no Wi-Fi adapter reports Mac " + preferred);
        }
    }
    last_scan_.reset();  // the list of the adapter in use until now
    std::error_code ec;
    std::filesystem::create_directories(state_dir_, ec);
    try {
        if (preferred.empty()) {
            std::filesystem::remove(client_adapter_file(), ec);
        } else {
            alpacacore::util::write_file_atomic(client_adapter_file(), preferred + "\n");
        }
    } catch (const std::exception& e) {
        throw WifiError("could not store the client adapter in " + client_adapter_file() + ": " + e.what());
    }
    std::string note;
    const auto resolved = detail::apply_client_preference(roles, preferred, note);
    repin_client_profiles_locked(backend, resolved);
    return {{"PreferredMac", preferred}, {"Device", resolved.client_if}};
}

bool WifiManager::available() {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
        ensure_bus_locked();
        return !bus_->wifi_devices().empty();
    } catch (const WifiError&) {
        return false;
    }
}

nlohmann::json WifiManager::status() {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_bus_locked();
    nlohmann::json out;
    auto roles = resolved_roles_locked(*bus_);
    out["Available"] = roles.count > 0;
    if (roles.count == 0) return out;
    const std::string& dev = roles.client_path;

    out["Device"] = roles.client_if;
    out["ApDevice"] = roles.ap_if;
    out["DeviceCount"] = roles.count;
    nlohmann::json adapters = nlohmann::json::array();
    for (const auto& adapter : roles.adapters) {
        adapters.push_back({{"Interface", adapter.interface}, {"Mac", adapter.mac}, {"IsAp", adapter.is_ap}});
    }
    out["Adapters"] = std::move(adapters);
    out["PreferredMac"] = preferred_mac_locked();
    out["WirelessEnabled"] = bus_->prop_trivial(kNmPath, kNmIface, "WirelessEnabled", 'b') != 0;

    auto caps =
        static_cast<std::uint32_t>(bus_->prop_trivial(dev.c_str(), kNmWirelessIface, "WirelessCapabilities", 'u'));
    out["Capabilities"] = {
        {"Freq2GHz", (caps & kCapFreq2) != 0}, {"Freq5GHz", (caps & kCapFreq5) != 0}, {"Ap", (caps & kCapAp) != 0}};

    auto state = bus_->prop_trivial(dev.c_str(), kNmDeviceIface, "State", 'u');
    std::string state_str = state == kStateActivated      ? "connected"
                            : state == kStateDisconnected ? "disconnected"
                            : state < kStateDisconnected  ? "unavailable"
                            : state < kStateActivated     ? "connecting"
                                                          : "deactivating";
    out["State"] = state_str;

    // Active connection details on the client device.
    auto active = bus_->prop_path(dev.c_str(), kNmDeviceIface, "ActiveConnection");
    if (!active.empty() && active != "/") {
        out["ConnectionId"] = bus_->prop_string(active.c_str(), kNmActiveIface, "Id");
        out["ConnectionUuid"] = bus_->prop_string(active.c_str(), kNmActiveIface, "Uuid");
    }
    // Explicit hotspot flag, checked across ALL wifi devices: on
    // dual-interface boards the hotspot lives on the AP interface while the
    // client device reports its own association, and a renamed hotspot
    // profile must still be recognized (PR #198 review round 5), so match
    // active uuids against ap-mode profiles rather than connection ids.
    bool ap_active = false;
    const auto conns = bus_->wifi_connections();
    {
        for (const auto& u : bus_->active_uuids()) {
            for (const auto& [cpath, cs] : conns) {
                if (cs["connection"].value("uuid", "") == u) {
                    if (cs.contains("802-11-wireless") && cs["802-11-wireless"].value("mode", "") == "ap") {
                        ap_active = true;
                    }
                    break;
                }
            }
            if (ap_active) break;
        }
    }
    out["ApActive"] = ap_active;
    // The last join failed (issue #4415), until that network is joined after all or its profile is gone.
    if (bus_->join_failure) {
        const auto& failure = *bus_->join_failure;
        const auto failed = std::find_if(conns.begin(), conns.end(), [&](const auto& c) {
            return c.second["connection"].value("uuid", "") == failure.uuid;
        });
        if (failed == conns.end() || (state == kStateActivated && out.value("ConnectionUuid", "") == failure.uuid)) {
            bus_->join_failure.reset();
        } else {
            out["JoinFailure"] = BusHandle::join_failure_json(failure, failed->second);
        }
    }
    auto ap = bus_->prop_path(dev.c_str(), kNmWirelessIface, "ActiveAccessPoint");
    if (!ap.empty() && ap != "/") {
        out["Ssid"] = bus_->prop_bytes(ap.c_str(), kNmApIface, "Ssid");
        out["SsidHex"] = ssid_to_hex(out["Ssid"].get<std::string>());
        out["FrequencyMhz"] = static_cast<std::uint32_t>(bus_->prop_trivial(ap.c_str(), kNmApIface, "Frequency", 'u'));
        out["SignalPercent"] = static_cast<std::uint32_t>(bus_->prop_trivial(ap.c_str(), kNmApIface, "Strength", 'y'));
    }
    out["Ip4Address"] = bus_->device_ip4(dev);

    // 5 GHz sanity cross-check: some vendor drivers (bcmdhd) under-report
    // WirelessCapabilities while 5 GHz works — if the last scan saw any BSS
    // above 5000 MHz the band is usable regardless of the flag.
    bool sees5 = false;
    for (const auto& p : bus_->call_objpaths(dev.c_str(), kNmWirelessIface, "GetAllAccessPoints")) {
        if (bus_->prop_trivial(p.c_str(), kNmApIface, "Frequency", 'u') > 5000) {
            sees5 = true;
            break;
        }
    }
    out["ScanSees5GHz"] = sees5;

    std::ifstream f(country_file());
    std::string cc;
    if (f && std::getline(f, cc))
        out["Country"] = cc;
    else
        out["Country"] = "";
    return out;
}

void WifiManager::set_wireless_enabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_bus_locked();
    sd_bus_error err = SD_BUS_ERROR_NULL;
    int r =
        sd_bus_set_property(bus_->bus, kNmService, kNmPath, kNmIface, "WirelessEnabled", &err, "b", enabled ? 1 : 0);
    if (r < 0) {
        std::string msg = err.message ? std::string(err.message) : alpacacore::util::errno_string(-r);
        sd_bus_error_free(&err);
        throw WifiError("set WirelessEnabled failed: " + msg);
    }
}

nlohmann::json WifiManager::scan() {
    // One scan at a time: each holds a server worker for its settle wait, so
    // parallel scans that all waited would leave no worker for anything else.
    const std::unique_lock<std::mutex> scanning(scan_mutex_, std::try_to_lock);
    if (!scanning.owns_lock()) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!last_scan_) last_scan_ = access_points_locked();
        return *last_scan_;
    }

    bool requested = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        requested = request_scan_locked();
    }
    if (requested) {
        // Give the driver a moment; NM has no synchronous scan API. mutex_ is
        // free meanwhile, so other calls use the bus. Nothing read before the
        // wait is used after it: the list below opens the bus and resolves the
        // device again.
        clock_.sleep_for(std::chrono::milliseconds(1500));
    }

    std::lock_guard<std::mutex> lock(mutex_);
    last_scan_.reset();  // a failed read leaves no list of an adapter that may be gone
    last_scan_ = access_points_locked();
    return *last_scan_;
}

bool WifiManager::request_scan_locked() {
    ensure_bus_locked();
    const auto roles = resolved_roles_locked(*bus_);
    if (roles.count == 0) throw WifiError("no wifi device");
    // Best-effort scan request; NM throttles ("Scanning not allowed...") and
    // refuses while the AP is up — in both cases the BSS list it holds is
    // still the freshest data available, so ignore the error.
    sd_bus_error err = SD_BUS_ERROR_NULL;
    sd_bus_message* reply = nullptr;
    const int r = sd_bus_call_method(bus_->bus, kNmService, roles.client_path.c_str(), kNmWirelessIface, "RequestScan",
                                     &err, &reply, "a{sv}", 0);
    if (r >= 0) sd_bus_message_unref(reply);
    sd_bus_error_free(&err);
    return r >= 0;
}

nlohmann::json WifiManager::access_points_locked() {
    ensure_bus_locked();
    const auto roles = resolved_roles_locked(*bus_);
    if (roles.count == 0) throw WifiError("no wifi device");
    // Scans go to the client device: a dedicated AP interface often cannot
    // scan while beaconing, and the client device is where a join lands.
    const std::string& dev = roles.client_path;

    // Deduplicate by SSID keeping the strongest signal.
    std::map<std::string, nlohmann::json> best;
    for (const auto& p : bus_->call_objpaths(dev.c_str(), kNmWirelessIface, "GetAllAccessPoints")) {
        auto ssid = bus_->prop_bytes(p.c_str(), kNmApIface, "Ssid");
        if (ssid.empty()) continue;  // hidden
        auto freq = static_cast<std::uint32_t>(bus_->prop_trivial(p.c_str(), kNmApIface, "Frequency", 'u'));
        auto strength = static_cast<std::uint32_t>(bus_->prop_trivial(p.c_str(), kNmApIface, "Strength", 'y'));
        auto wpa = static_cast<std::uint32_t>(bus_->prop_trivial(p.c_str(), kNmApIface, "WpaFlags", 'u'));
        auto rsn = static_cast<std::uint32_t>(bus_->prop_trivial(p.c_str(), kNmApIface, "RsnFlags", 'u'));
        auto it = best.find(ssid);
        if (it == best.end() || it->second["SignalPercent"].get<std::uint32_t>() < strength) {
            best[ssid] = {{"Ssid", ssid},
                          {"SsidHex", ssid_to_hex(ssid)},
                          {"FrequencyMhz", freq},
                          {"SignalPercent", strength},
                          {"Security", security_label(wpa, rsn)}};
        }
    }
    std::vector<nlohmann::json> list;
    list.reserve(best.size());
    for (auto& [k, v] : best) list.push_back(std::move(v));
    std::sort(list.begin(), list.end(), [](const auto& a, const auto& b) {
        return a["SignalPercent"].template get<std::uint32_t>() > b["SignalPercent"].template get<std::uint32_t>();
    });
    return nlohmann::json(list);
}

nlohmann::json WifiManager::profiles() {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_bus_locked();
    auto active = bus_->active_uuids();
    auto is_active = [&](const std::string& uuid) {
        return !uuid.empty() && std::find(active.begin(), active.end(), uuid) != active.end();
    };

    nlohmann::json list = nlohmann::json::array();
    for (const auto& [path, s] : bus_->wifi_connections()) {
        const auto& conn = s["connection"];
        std::string mode = "infrastructure";
        std::string ssid;
        if (s.contains("802-11-wireless")) {
            mode = s["802-11-wireless"].value("mode", "infrastructure");
            ssid = s["802-11-wireless"].value("ssid", "");
        }
        std::string uuid = conn.value("uuid", "");
        nlohmann::json entry;
        entry["Id"] = conn.value("id", "");
        entry["Uuid"] = uuid;
        entry["Ssid"] = ssid;
        entry["SsidHex"] = ssid_to_hex(ssid);
        entry["Mode"] = mode;
        entry["Autoconnect"] = conn.value("autoconnect", true);
        entry["Priority"] = conn.value("autoconnect-priority", 0);
        entry["Active"] = is_active(uuid);
        list.push_back(std::move(entry));
    }
    return list;
}

namespace {
// A NUL byte would cut the passphrase short where it reaches NetworkManager as a C string (sd_bus_message_append),
// so a profile would save a shorter secret than the 8-63 bytes the length check passed (#2292).
void refuse_nul_passphrase(const std::string& passphrase) {
    if (passphrase.find('\0') != std::string::npos) throw WifiError("Passphrase must not contain a NUL byte");
}
}  // namespace

nlohmann::json WifiManager::save_profile(const std::string& ssid, const std::string& passphrase, bool autoconnect,
                                         int priority) {
    if (ssid.empty() || ssid.size() > 32) throw WifiError("Ssid must be 1-32 bytes");
    if (!passphrase.empty() && (passphrase.size() < 8 || passphrase.size() > 63)) {
        throw WifiError("Passphrase must be 8-63 characters (or empty for open networks)");
    }
    refuse_nul_passphrase(passphrase);
    std::lock_guard<std::mutex> lock(mutex_);
    auto& backend = profile_backend_locked();

    // Existing client profile for this SSID → update in place.
    std::string existing_path;
    nlohmann::json existing;
    for (const auto& [path, s] : backend.wifi_connections()) {
        if (s.contains("802-11-wireless") && s["802-11-wireless"].value("ssid", "") == ssid &&
            s["802-11-wireless"].value("mode", "infrastructure") == "infrastructure") {
            existing_path = path;
            existing = s;
            break;
        }
    }

    // On dual-interface boards, pin client profiles to the managed
    // interface: without the pin NM may activate them on the dedicated AP
    // interface, displacing the hotspot (OPi 4 Pro field bug, 2026-08-13).
    std::string pin_interface;
    {
        auto roles = resolved_roles_locked(backend);
        if (roles.count > 1 && !roles.client_if.empty()) pin_interface = roles.client_if;
    }

    if (!existing_path.empty()) {
        // Read-modify-write: Update() replaces the whole profile, so a rebuilt
        // spec would drop static IP, BSSID lock, 802.1x... (issue #1690).
        // Secrets absent from the payload stay in NM, so psk is only set when given.
        WifiSettings overrides{
            {"connection",
             {{"autoconnect", SVal::boolean(autoconnect)}, {"autoconnect-priority", SVal::i32(priority)}}}};
        if (!pin_interface.empty()) overrides[0].second.push_back({"interface-name", SVal::str(pin_interface)});
        const std::string connection_id =
            ssid_connection_id(ssid, existing["connection"].contains("id")
                                         ? std::optional<std::string>(existing["connection"].value("id", ""))
                                         : std::nullopt);
        if (!existing["connection"].contains("id")) overrides[0].second.push_back({"id", SVal::str(connection_id)});
        if (!passphrase.empty()) {
            // Keep the stored key-mgmt (sae, wpa-psk...); wpa-psk only when it had no security section.
            Section security{{"psk", SVal::str(passphrase)}};
            if (!existing.contains("802-11-wireless-security")) {
                security.push_back({"key-mgmt", SVal::str("wpa-psk")});
            }
            overrides.push_back({"802-11-wireless-security", security});
        }
        backend.patch_connection(existing_path, overrides);
        return {{"Id", connection_id},
                {"Ssid", ssid},
                {"SsidHex", ssid_to_hex(ssid)},
                {"Autoconnect", autoconnect},
                {"Priority", priority}};
    }

    const std::string connection_id = ssid_connection_id(ssid);
    Section conn{{"id", SVal::str(connection_id)},
                 {"type", SVal::str("802-11-wireless")},
                 {"autoconnect", SVal::boolean(autoconnect)},
                 {"autoconnect-priority", SVal::i32(priority)}};
    if (!pin_interface.empty()) conn.push_back({"interface-name", SVal::str(pin_interface)});
    Section wifi{{"ssid", SVal::bytearr(ssid)}, {"mode", SVal::str("infrastructure")}};
    SettingsSpec spec{{"connection", conn}, {"802-11-wireless", wifi}};
    if (!passphrase.empty()) {
        spec.push_back(
            {"802-11-wireless-security", {{"key-mgmt", SVal::str("wpa-psk")}, {"psk", SVal::str(passphrase)}}});
    }
    backend.add_connection(spec);

    return {{"Id", connection_id},
            {"Ssid", ssid},
            {"SsidHex", ssid_to_hex(ssid)},
            {"Autoconnect", autoconnect},
            {"Priority", priority}};
}

void WifiManager::delete_profile(const std::string& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_bus_locked();
    for (const auto& [path, s] : bus_->wifi_connections()) {
        if (s["connection"].value("uuid", "") == uuid) {
            if (s.contains("802-11-wireless") && s["802-11-wireless"].value("mode", "") == "ap") {
                throw WifiError("refusing to delete a hotspot profile; use the AP settings");
            }
            bus_->simple_call(path.c_str(), kNmConnIface, "Delete");
            return;
        }
    }
    throw WifiError("no profile with that Uuid");
}

void WifiManager::connect_profile(const std::string& uuid) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& backend = profile_backend_locked();
    auto roles = resolved_roles_locked(backend);
    if (roles.count == 0) throw WifiError("no wifi device");
    for (const auto& [path, s] : backend.wifi_connections()) {
        if (s["connection"].value("uuid", "") == uuid) {
            // AP profiles activate on the AP device, client profiles on the
            // managed device — never let NM pick (OPi 4 Pro field bug).
            bool is_ap = s.contains("802-11-wireless") && s["802-11-wireless"].value("mode", "") == "ap";
            // Pre-fix client profiles lack the interface-name pin, and a udev
            // rename or a changed adapter preference leaves a stale one (issue
            // #856); pin it to the resolved client interface on connect so a
            // later nmcli join or a boot-time autoconnect race cannot land it
            // on the AP interface either. Message-level rewrite preserves every
            // other setting verbatim (PR #202 review: a rebuilt minimal spec
            // would strip static IPs, 802.1x, hidden-ssid flags... from
            // profiles the app didn't create).
            if (!is_ap && roles.count > 1 && !roles.client_if.empty() &&
                s["connection"].value("interface-name", "") != roles.client_if) {
                backend.patch_connection(path, {{"connection", {{"interface-name", SVal::str(roles.client_if)}}}});
            }
            ensure_bus_locked();  // activation needs the real bus; refuses an injected test backend
            if (is_ap) {
                bus_->activate(path, roles.ap_path);
            } else {
                bus_->activate_join(uuid, path, roles.client_path);
            }
            return;
        }
    }
    throw WifiError("no profile with that Uuid");
}

nlohmann::json WifiManager::get_ap() {
    std::lock_guard<std::mutex> lock(mutex_);
    ensure_bus_locked();
    auto active = bus_->active_uuids();

    auto [ap_path, ap_settings] = bus_->ap_profile();
    if (ap_path.empty()) return {{"Configured", false}};
    const auto& s = ap_settings;
    const auto& wifi = s["802-11-wireless"];
    std::string uuid = s["connection"].value("uuid", "");
    nlohmann::json out;
    out["Configured"] = true;
    out["Ssid"] = wifi.value("ssid", "");
    out["SsidHex"] = ssid_to_hex(wifi.value("ssid", ""));
    out["Band"] = wifi.value("band", "");
    out["Channel"] = wifi.value("channel", 0u);
    out["Autoconnect"] = s["connection"].value("autoconnect", true);
    out["Active"] = !uuid.empty() && std::find(active.begin(), active.end(), uuid) != active.end();
    out["Ip4Address"] = "172.24.1.1";
    return out;
}

nlohmann::json WifiManager::set_ap(const std::string& ssid, const std::string& passphrase, const std::string& band,
                                   std::uint32_t channel, bool enabled, std::optional<bool> autoconnect) {
    if (ssid.empty() || ssid.size() > 32) throw WifiError("Ssid must be 1-32 bytes");
    if (!passphrase.empty() && (passphrase.size() < 8 || passphrase.size() > 63)) {
        throw WifiError("Passphrase must be 8-63 characters");
    }
    refuse_nul_passphrase(passphrase);
    if (band != "a" && band != "bg") throw WifiError("Band must be \"a\" (5 GHz) or \"bg\" (2.4 GHz)");
    if (band == "a") {
        // Under the world regulatory domain (country 00) most 5 GHz channels
        // are forbidden or passive-scan, so NetworkManager can bring the AP
        // up on a channel clients refuse to join. Require a country first.
        std::lock_guard<std::mutex> country_lock(country_mutex_);
        std::ifstream f(country_file());
        std::string cc;
        if (!f || !std::getline(f, cc) || cc.size() != 2) {
            throw WifiError("Set the regulatory country before enabling 5 GHz");
        }
    }
    // "Not running now" is not "never start": a device with one radio has its
    // hotspot off whenever it is on a network (issue #4414).
    const bool starts_itself = autoconnect.value_or(enabled);
    std::lock_guard<std::mutex> lock(mutex_);
    // An empty passphrase keeps the stored secret only on a secured profile;
    // otherwise it would create or start an open, NAT-sharing hotspot (#1715),
    // now or at the next boot.
    // Turning an existing open hotspot off stays allowed.
    if (passphrase.empty()) {
        const auto [profile_path, profile] = pick_ap_profile(profile_backend_locked().wifi_connections());
        if (!profile.contains("802-11-wireless-security") && (enabled || starts_itself || profile_path.empty())) {
            throw WifiError("Passphrase must be 8-63 characters for a hotspot without a stored passphrase");
        }
    }
    ensure_bus_locked();  // the rest needs the real bus; refuses an injected test backend
    auto roles = bus_->device_roles();
    if (roles.count == 0) throw WifiError("no wifi device");
    const std::string& dev = roles.ap_path;

    auto [existing_path, existing] = bus_->ap_profile();

    Section conn{{"id", SVal::str(kApProfileId)},
                 {"type", SVal::str("802-11-wireless")},
                 {"autoconnect", SVal::boolean(starts_itself)}};
    // Keep the hotspot pinned to the AP-type interface on dual-interface
    // boards so a client join can never displace it (and vice versa). On a
    // board with one device a stored pin stays only when it names that device:
    // NetworkManager refuses to start a profile pinned to one that is gone.
    if (roles.count > 1 && !roles.ap_if.empty()) {
        conn.push_back({"interface-name", SVal::str(roles.ap_if)});
    } else if (!existing_path.empty() && existing["connection"].value("interface-name", roles.ap_if) != roles.ap_if) {
        conn.push_back({"interface-name", SVal::removed()});
    }
    Section wifi{{"ssid", SVal::bytearr(ssid)}, {"mode", SVal::str("ap")}, {"band", SVal::str(band)}};
    wifi.push_back({"channel", channel != 0 ? SVal::u32(channel) : SVal::removed()});
    // The OpenAstro fleet-wide AP subnet. NetworkManager lists the legacy
    // `addresses` beside address-data and ignores address-data when both are
    // sent, so the stored one must not be copied.
    Section ipv4{{"method", SVal::str("shared")},
                 {"address-data", SVal::ip4_address("172.24.1.1", 24)},
                 {"addresses", SVal::removed()}};
    SettingsSpec spec{{"connection", conn}, {"802-11-wireless", wifi}, {"ipv4", ipv4}};
    const bool secured = existing.contains("802-11-wireless-security");
    if (secured || !passphrase.empty()) {
        const auto stored = secured ? existing["802-11-wireless-security"] : nlohmann::json::object();
        Section security;
        // Any other stored value (none, wpa-eap...) is not a passphrase
        // hotspot; with "none" it would be an open one (decision 0007).
        const std::string key_mgmt = stored.value("key-mgmt", "");
        if (key_mgmt != "wpa-psk" && key_mgmt != "sae") security.push_back({"key-mgmt", SVal::str("wpa-psk")});
        // Without a psk in the payload NetworkManager keeps the stored secret.
        // Hardware-verified 2026-08-09 on the Pi 5 rig: Update() with only
        // key-mgmt left psk= untouched in the NM keyfile (PR #198 review).
        if (!passphrase.empty()) security.push_back({"psk", SVal::str(passphrase)});
        // With none of the three, NetworkManager also offers WPA1 and TKIP.
        if (!stored.contains("proto") && !stored.contains("pairwise") && !stored.contains("group")) {
            security.push_back({"proto", SVal::strlist({"rsn"})});
            security.push_back({"pairwise", SVal::strlist({"ccmp"})});
            security.push_back({"group", SVal::strlist({"ccmp"})});
        }
        spec.push_back({"802-11-wireless-security", security});
    }

    if (existing_path.empty()) {
        bus_->add_connection(spec);
    } else {
        // Read-modify-write, as save_profile does: an image's profile carries
        // settings its board needs (pmf=1 on the iMate, issue #4355).
        bus_->patch_connection(existing_path, spec);
    }

    // Re-resolve (AddConnection does not return the path through our helper)
    // and apply the enable state immediately.
    {
        auto [path, s] = bus_->ap_profile();
        if (!path.empty()) {
            if (enabled) {
                bus_->activate(path, dev);
            } else {
                auto active = bus_->prop_path(dev.c_str(), kNmDeviceIface, "ActiveConnection");
                // Compare by the resolved profile's uuid, not the literal
                // well-known id: ap_profile() may have fallen back to a
                // renamed hotspot profile (PR #198 review round 5).
                if (!active.empty() && active != "/" &&
                    bus_->prop_string(active.c_str(), kNmActiveIface, "Uuid") == s["connection"].value("uuid", "")) {
                    sd_bus_error err = SD_BUS_ERROR_NULL;
                    sd_bus_message* reply = nullptr;
                    int r = sd_bus_call_method(bus_->bus, kNmService, kNmPath, kNmIface, "DeactivateConnection", &err,
                                               &reply, "o", active.c_str());
                    if (r >= 0) sd_bus_message_unref(reply);
                    sd_bus_error_free(&err);
                }
            }
        }
    }

    return {{"Ssid", ssid},       {"SsidHex", ssid_to_hex(ssid)}, {"Band", band},
            {"Channel", channel}, {"Enabled", enabled},           {"Autoconnect", starts_itself}};
}

nlohmann::json WifiManager::get_country() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ifstream f(country_file());
    std::string cc;
    if (f) std::getline(f, cc);
    return {{"Alpha2", cc}};
}

void WifiManager::set_country(const std::string& alpha2) {
    if (alpha2.size() != 2 || !std::isupper(static_cast<unsigned char>(alpha2[0])) ||
        !std::isupper(static_cast<unsigned char>(alpha2[1]))) {
        throw WifiError("Alpha2 must be a two-letter uppercase ISO country code");
    }
    // country_mutex_ (not mutex_) serializes the whole apply+persist pair:
    // the netlink round-trip must not block bus users on mutex_, but two
    // concurrent set_country calls must not interleave the kernel regdom and
    // the persisted file either (PR #198 review round 6).
    std::lock_guard<std::mutex> country_lock(country_mutex_);
    nl80211_set_regdom(alpha2);
    persist_country(alpha2);
}

void WifiManager::persist_country(const std::string& alpha2) {
    std::error_code ec;
    std::filesystem::create_directories(state_dir_, ec);
    try {
        alpacacore::util::write_file_atomic(country_file(), alpha2 + "\n");
    } catch (const std::exception& e) {
        throw WifiError("country applied but could not persist to " + country_file() + ": " + e.what());
    }
}

void WifiManager::apply_persisted_country() {
    std::lock_guard<std::mutex> country_lock(country_mutex_);
    std::string cc;
    {
        std::ifstream f(country_file());
        if (!f || !std::getline(f, cc) || cc.size() != 2) return;
    }
    try {
        nl80211_set_regdom(cc);
    } catch (const std::exception& e) {
        // Best-effort at startup; the user can re-apply from the UI.
        std::fprintf(stderr, "wifi: could not re-apply persisted country %s: %s\n", cc.c_str(), e.what());
    }
}

}  // namespace alpacahttp::util
