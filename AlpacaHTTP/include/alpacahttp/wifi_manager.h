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

// WiFi management backend for the /management/v1/wifi/* endpoints.
//
// Talks to NetworkManager over the system D-Bus (sd-bus, in-process — no
// subprocesses per project policy). Authorization comes from the polkit rule
// shipped in debian/alpacabridge.polkit-rules, which grants the alpacabridge
// user the NetworkManager actions used here. The regulatory country is set
// via nl80211 (equivalent of `iw reg set`), which needs CAP_NET_ADMIN — the
// systemd unit grants it as an ambient capability (same mechanism as
// CAP_SYS_TIME for synctime).
//
// All methods are synchronous and thread-safe (serialized on an internal
// mutex; NM calls are fast and the management endpoints are low-traffic).
// The scan's settle wait holds no lock that another method needs.
// Every method returns nlohmann::json and throws WifiError on failure so the
// router can map failures onto Alpaca error responses uniformly.

#include <alpacacore/util/task_clock.h>

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacahttp::util {

namespace detail {

// Typed NetworkManager connection settings used by the profile test seam.
struct WifiSettingValue {
    // 's', 'b', 'i', 'u', 'y' (byte array), 'l' (string list), 'a' (one IPv4 address in the address-data form:
    // string_value/integer_value), or 0: the key is removed (patch_connection) or left out (add_connection).
    char type = 0;
    std::string string_value;
    std::int64_t integer_value = 0;
    bool boolean_value = false;
    std::vector<std::uint8_t> bytes;
    std::vector<std::string> strings;

    static WifiSettingValue str(std::string value);
    static WifiSettingValue boolean(bool value);
    static WifiSettingValue i32(std::int32_t value);
    static WifiSettingValue u32(std::uint32_t value);
    static WifiSettingValue bytearr(const std::string& value);
    static WifiSettingValue strlist(std::vector<std::string> values);
    static WifiSettingValue ip4_address(std::string address, std::uint32_t prefix);
    static WifiSettingValue removed();
};

using WifiSettingSection = std::vector<std::pair<std::string, WifiSettingValue>>;
using WifiSettings = std::vector<std::pair<std::string, WifiSettingSection>>;

// One Wi-Fi device as NetworkManager lists it (issue #856).
struct WifiAdapter {
    std::string path;
    std::string interface;
    std::string mac;     // permanent MAC, lower case; empty when NM reports none (a virtual interface)
    bool is_ap = false;  // the dedicated AP-type interface that carries the hotspot
};

struct WifiDeviceRoles {
    std::string client_path;
    std::string client_if;
    std::string ap_path;
    std::string ap_if;
    std::size_t count = 0;
    std::vector<WifiAdapter> adapters;  // every Wi-Fi device, in NetworkManager's order
};

// The client role after the operator's adapter preference (issue #856). The
// first adapter whose permanent MAC is `preferred_mac` and that is not the
// dedicated AP interface becomes the client device; with none, the automatic
// pick stays and `note` says the preferred adapter is absent. An empty
// preference changes nothing.
WifiDeviceRoles apply_client_preference(WifiDeviceRoles roles, const std::string& preferred_mac, std::string& note);

// "aa:bb:cc:dd:ee:ff" from six hex pairs in either case, or nullopt.
std::optional<std::string> normalize_mac(std::string_view mac);

class WifiProfileBackend {
public:
    using Connection = std::pair<std::string, nlohmann::json>;

    virtual std::vector<Connection> wifi_connections() = 0;
    virtual WifiDeviceRoles device_roles() = 0;
    virtual void add_connection(const WifiSettings& settings) = 0;
    // Read-modify-write: set (or remove) each given key on the stored profile and keep
    // every other section and key NetworkManager holds. Update() alone replaces them all.
    virtual void patch_connection(const std::string& path, const WifiSettings& overrides) = 0;

protected:
    ~WifiProfileBackend() = default;
};
}  // namespace detail

class WifiError : public std::runtime_error {
public:
    explicit WifiError(const std::string& what) : std::runtime_error(what) {}
};

// SSIDs are arbitrary octets; expose a JSON-safe hex form and validate its
// decoded size at the API boundary.
std::string ssid_to_hex(std::string_view ssid);
std::string ssid_from_hex(std::string_view hex);
// Preserve an existing ID; otherwise use safe SSID text or its hex form.
std::string ssid_connection_id(std::string_view ssid, const std::optional<std::string>& existing_id = std::nullopt);

class WifiManager {
public:
    // state_dir: writable directory for persistence (wifi country), normally
    // /var/lib/alpacabridge. Created lazily on first write. clock: the scan's
    // settle wait goes through it; tests pass a FakeTaskClock (issue #2898).
    explicit WifiManager(std::string state_dir,
                         alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock());
    // Test seam for profile operations. The backend is borrowed and must
    // outlive the manager; other bus-backed operations are unavailable.
    WifiManager(std::string state_dir, detail::WifiProfileBackend& backend);
    ~WifiManager();

    WifiManager(const WifiManager&) = delete;
    WifiManager& operator=(const WifiManager&) = delete;

    // True if NetworkManager is reachable on the system bus AND reports at
    // least one wifi device. The router hides the feature (404-style error)
    // when false so ethernet-only setups don't show a dead card.
    bool available();

    // Device roles: boards with a dedicated AP-type virtual interface (OPi 4
    // Pro ap0, ASIAIR uap0) run the hotspot and the client association on
    // separate interfaces concurrently. All client operations (status, scan,
    // join) target the managed-type device; hotspot operations target the
    // AP-type device; profiles the manager creates are pinned via
    // connection.interface-name so NM can never re-place them. Detection is
    // by interface type (hotspot profile pin > active hotspot > nl80211
    // iftype), never by name. Single-radio boards behave as before.
    //
    // {"Available":bool, "WirelessEnabled":bool, "Device":str,
    //  "ApDevice":str, "DeviceCount":u32,
    //  "Adapters":[{"Interface":str,"Mac":str,"IsAp":bool}], "PreferredMac":str,
    //  "State":str, "ConnectionId":str, "Ssid":display str, "SsidHex":exact bytes,
    //  "Mode":"infrastructure"|"ap",
    //  "FrequencyMhz":u32, "SignalPercent":u8, "Ip4Address":str,
    //  "Capabilities":{"Freq2GHz":bool,"Freq5GHz":bool,"Ap":bool},
    //  "ScanSees5GHz":bool, "Country":str,
    //  "JoinFailure":{"Uuid":str,"Ssid":display str,"SsidHex":exact bytes,
    //                 "Reason":"password"|"not-found"|"no-address"|"other"}}
    // JoinFailure is there only while the last connect_profile() of a client
    // profile ended in a failure (issue #4415).
    // Capability caveat: some vendor drivers under-report to NM (bcmdhd says
    // 2.4-only while 5 GHz APs work), so ScanSees5GHz reports whether the
    // last scan saw any BSS above 5000 MHz — the UI offers 5 GHz if either
    // source says yes (see docs/wifi-manager-design.md board matrix).
    nlohmann::json status();

    // Enable/disable the wifi radio (NM WirelessEnabled).
    void set_wireless_enabled(bool enabled);

    // Triggers a scan (best-effort) and returns the visible access points:
    // [{"Ssid":display str,"SsidHex":exact bytes,"FrequencyMhz":u32,
    //   "SignalPercent":u8,"Security":str}]
    // sorted by signal, hidden-SSID entries dropped, deduplicated by SSID
    // keeping the strongest BSS. One scan runs at a time (~1.5 s); a call that
    // comes during it gets the list of the last scan at once, or, before any
    // scan has ended, the list NetworkManager holds now.
    nlohmann::json scan();

    // Saved wifi profiles (802-11-wireless connections):
    // [{"Id":str,"Uuid":str,"Ssid":display str,"SsidHex":exact bytes,
    //   "Mode":"infrastructure"|"ap",
    //   "Autoconnect":bool,"Priority":int,"Active":bool}]
    // Passphrases are never returned.
    nlohmann::json profiles();

    // Add or update a client (infrastructure) profile. An empty passphrase
    // means "open network" for a NEW profile, and "keep the existing secret"
    // when updating an already-secured one - converting a secured profile to
    // open is deliberately not expressible (delete and re-add instead), so a
    // blank password field in the UI can never strip encryption
    // (PR #198 review round 3: intended contract). Returns Id, Ssid, SsidHex,
    // Autoconnect, and Priority.
    nlohmann::json save_profile(const std::string& ssid, const std::string& passphrase, bool autoconnect, int priority);

    // Delete a saved profile by UUID. Refuses to delete the AP profile.
    void delete_profile(const std::string& uuid);

    // Activate a saved profile by UUID (client or AP). The activation is
    // asynchronous on NM's side; this returns once NM accepts the request, and
    // status() reports a client join that failed afterwards.
    void connect_profile(const std::string& uuid);

    // AP (hotspot) configuration.
    // get: {"Configured":bool,"Ssid":display str,"SsidHex":exact bytes,
    //       "Band":"bg"|"a","Channel":u32,
    //       "Autoconnect":bool,"Active":bool,"Ip4Address":str}
    nlohmann::json get_ap();
    // set: creates or updates the AP profile (id kApProfileId). An empty
    // passphrase keeps the stored secret on a secured profile; otherwise it is
    // refused, except to turn an existing open profile off (#1715). band
    // "a"/"bg"; channel 0 lets NM pick. enabled activates or deactivates it
    // now; autoconnect is whether it starts by itself, and follows enabled when
    // left out (#4414). An existing profile is edited in place:
    // every setting not listed in docs/wifi-api.md stays as stored (#4355).
    // A new one, or one with none of proto, pairwise and group, is WPA2/CCMP only.
    nlohmann::json set_ap(const std::string& ssid, const std::string& passphrase, const std::string& band,
                          std::uint32_t channel, bool enabled, std::optional<bool> autoconnect = std::nullopt);

    // Client adapter preference (issue #856), stored as the adapter's
    // permanent MAC in <state_dir>/wifi_client_adapter, never as an interface
    // name. set takes "" to clear, or a MAC that a listed adapter reports and
    // that is not the dedicated AP interface; anything else is refused before
    // it is stored. A set re-pins every saved client profile to the resolved
    // client interface on a board with more than one Wi-Fi device. Returns
    // {"PreferredMac":str,"Device":str}.
    nlohmann::json set_client_adapter(const std::string& mac);

    // Regulatory country. get returns {"Alpha2":str} ("" if never set).
    // set validates [A-Z]{2}, applies via nl80211 REQ_SET_REG (needs
    // CAP_NET_ADMIN) and persists to <state_dir>/wifi_country so
    // apply_persisted_country() can re-apply it on daemon startup, before
    // any AP activation (some drivers refuse 5 GHz AP init under the
    // WORLD/00 domain — see docs/imate-image-nm-migration.md).
    nlohmann::json get_country();
    void set_country(const std::string& alpha2);
    // Called once at startup; no-op if nothing was persisted. Never throws.
    void apply_persisted_country();

    // The well-known NM connection id used for the hotspot across OpenAstro
    // images (the imager pre-creates it as OpenAstro-<MAC suffix>).
    static constexpr const char* kApProfileId = "OpenAstro-AP";

private:
    struct BusHandle;  // pimpl: keeps sd-bus out of this header

    // Implementation helpers live in wifi_manager.cpp; they assume mutex_ is
    // held and a bus connection is open.
    std::string state_dir_;
    alpacacore::util::TaskClock& clock_;
    std::mutex mutex_;
    // Serializes regdom apply + country-file persist as one unit; separate
    // from mutex_ so the netlink round-trip never blocks bus users.
    std::mutex country_mutex_;
    BusHandle* bus_ = nullptr;
    detail::WifiProfileBackend* profile_backend_ = nullptr;

    void ensure_bus_locked();
    detail::WifiProfileBackend& profile_backend_locked();
    std::string country_file() const;
    std::string client_adapter_file() const;
    // The stored preference, "" when unset or unreadable. mutex_ held.
    std::string preferred_mac_locked() const;
    // backend.device_roles() with the stored preference applied; logs an absent
    // preferred adapter once per change. mutex_ held.
    detail::WifiDeviceRoles resolved_roles_locked(detail::WifiProfileBackend& backend);
    // Pins every saved client profile whose interface-name differs to the
    // resolved client interface, on a board with more than one Wi-Fi device.
    void repin_client_profiles_locked(detail::WifiProfileBackend& backend, const detail::WifiDeviceRoles& roles);
    std::string logged_absent_note_;  // mutex_ held
    // Held by the one scan in progress, taken before mutex_ and only ever tried.
    std::mutex scan_mutex_;
    std::optional<nlohmann::json> last_scan_;  // mutex_ held
    // Ask NetworkManager for a scan; false when it refuses. mutex_ held.
    bool request_scan_locked();
    // The access points NetworkManager lists now, as scan() returns them. mutex_ held.
    nlohmann::json access_points_locked();
    // Persist step of set_country; split out so tests reach it without CAP_NET_ADMIN.
    void persist_country(const std::string& alpha2);
    friend struct WifiManagerTestAccess;
};

}  // namespace alpacahttp::util
