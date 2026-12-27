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

#include "test_routing_support.h"

void run_vendor_config_switches_and_serial(alpacahttp::Router& router) {
#ifdef ALPACACORE_ENABLE_ZWO
    // Ensure idempotent behavior across repeated test runs.
    {
        nlohmann::json remove_body = {{"vendor", "zwo"}, {"deviceType", "telescope"}, {"deviceNumber", 9101}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        nlohmann::json configure_body = {{"vendor", "zwo"},           {"deviceType", "telescope"},
                                         {"deviceNumber", 9101},      {"connectionType", "serial"},
                                         {"portPath", "/dev/null"},   {"baudRate", 9600},
                                         {"responseTimeoutMs", 2500}, {"apertureDiameter", 0.1},
                                         {"focalLength", 0.8},        {"siteLatitude", 34.5},
                                         {"siteLongitude", -117.2},   {"siteElevation", 450.0},
                                         {"syncTimeOnConnect", false}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_ZWO
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_device = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Telescope" && entry.value("DeviceNumber", -1) == 9101) {
                EXPECT(entry.value("Vendor", "") == "zwo");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "zwo");
                EXPECT(cfg.value("deviceType", "") == "telescope");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("responseTimeoutMs", -1) == 2500);
                EXPECT(std::abs(cfg.value("apertureDiameter", 0.0) - 0.1) < 1e-12);
                EXPECT(std::abs(cfg.value("focalLength", 0.0) - 0.8) < 1e-12);
                EXPECT(std::abs(cfg.value("siteLatitude", 0.0) - 34.5) < 1e-12);
                EXPECT(std::abs(cfg.value("siteLongitude", 0.0) - (-117.2)) < 1e-12);
                EXPECT(std::abs(cfg.value("siteElevation", 0.0) - 450.0) < 1e-12);
                EXPECT(cfg.value("syncTimeOnConnect", true) == false);
                found_device = true;
                break;
            }
        }
        EXPECT(found_device);

        // Regression: device-API array responses (SupportedActions, DeviceState,
        // AxisRates, Gains, ...) must serialize as a JSON array, not a string.
        // The structured-Value change in to_json briefly left these handlers
        // passing a ".dump()"-ed string to make_success_response, which ConformU
        // rejected ("The JSON value could not be converted to IList<String>").
        const auto actions_response = route_request(router, "GET", "/api/v1/telescope/9101/supportedactions");
        const auto actions_json = nlohmann::json::parse(actions_response.body());
        EXPECT(actions_json.value("ErrorNumber", -1) == 0);
        EXPECT(actions_json.contains("Value"));
        EXPECT(actions_json["Value"].is_array());

        nlohmann::json remove_body = {{"vendor", "zwo"}, {"deviceType", "telescope"}, {"deviceNumber", 9101}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- Regression: a malformed "ports" array must not crash the router ---
    // A non-object ports entry (null / string / number) previously made the
    // libgpiod switch registration call nlohmann contains()/value() on a
    // non-object, throwing type_error (an uncaught 500). The router now skips
    // non-object entries; registration must complete with a clean response.
#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
    {
        nlohmann::json ports = nlohmann::json::array();
        ports.push_back(nullptr);
        ports.push_back("foo");
        ports.push_back(42);
        ports.push_back({{"pwm", true}});  // only this valid entry is applied
        nlohmann::json configure_body = {
            {"vendor", "touptek"}, {"deviceType", "switch"}, {"deviceNumber", 9171}, {"ports", ports}};
        // Must return a well-formed response (no uncaught type_error → 500);
        // the malformed entries are skipped and registration succeeds.
        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "switch"}, {"deviceNumber", 9171}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
    }
#endif

    // --- ToupTek thermal switch routing test ---
    // The (touptek, switch) route selects between the StellaVita PowerBox and
    // the cooled-camera thermal switch (dew heater / fan / tail LED) via
    // switchType. The "thermal" backend is available on any ToupTek build (it
    // needs no libgpiod), registers without hardware, and must round-trip its
    // switchType discriminator and cameraIndex binding.
#ifdef ALPACACORE_ENABLE_TOUPTEK
    {
        nlohmann::json configure_body = {{"vendor", "touptek"},
                                         {"deviceType", "switch"},
                                         {"deviceNumber", 9181},
                                         {"switchType", "thermal"},
                                         {"cameraIndex", 2}};
        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        bool found_touptek_thermal = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Switch" && entry.value("DeviceNumber", -1) == 9181) {
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "touptek");
                EXPECT(cfg.value("switchType", "") == "thermal");
                EXPECT(cfg.value("cameraIndex", -1) == 2);
                found_touptek_thermal = true;
                break;
            }
        }
        EXPECT(found_touptek_thermal);

        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "switch"}, {"deviceNumber", 9181}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        EXPECT(nlohmann::json::parse(remove_response.body()).value("ErrorNumber", -1) == 0);
    }
    {
        // An unknown/typo'd switchType (e.g. wrong case "Thermal") must be
        // rejected, never silently fall through to a StellaVita registration.
        nlohmann::json configure_body = {
            {"vendor", "touptek"}, {"deviceType", "switch"}, {"deviceNumber", 9182}, {"switchType", "Thermal"}};
        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
    }
#endif

    // --- Player One thermal switch routing test ---
#ifdef ALPACACORE_ENABLE_PLAYERONE
    {
        // Runtime heater/fan control is switch-only by design: no connect-time
        // heater/fan camera config exists (a persisted "heater on" would
        // silently re-apply months later), so there is nothing camera-side to
        // round-trip beyond cameraIndex.
        nlohmann::json configure_body = {
            {"vendor", "playerone"}, {"deviceType", "camera"}, {"deviceNumber", 9210}, {"cameraIndex", 0}};
        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        nlohmann::json remove_body = {{"vendor", "playerone"}, {"deviceType", "camera"}, {"deviceNumber", 9210}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        EXPECT(nlohmann::json::parse(remove_response.body()).value("ErrorNumber", -1) == 0);
    }
    {
        // Thermal switch (dew heater / fan) registers without hardware and
        // persists its camera index.
        nlohmann::json configure_body = {
            {"vendor", "playerone"}, {"deviceType", "switch"}, {"deviceNumber", 9211}, {"cameraIndex", 1}};
        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        bool found_playerone_switch = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Switch" && entry.value("DeviceNumber", -1) == 9211) {
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "playerone");
                EXPECT(cfg.value("cameraIndex", -1) == 1);
                found_playerone_switch = true;
                break;
            }
        }
        EXPECT(found_playerone_switch);

        nlohmann::json remove_body = {{"vendor", "playerone"}, {"deviceType", "switch"}, {"deviceNumber", 9211}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        EXPECT(nlohmann::json::parse(remove_response.body()).value("ErrorNumber", -1) == 0);
    }
#endif

    // --- Celestron telescope routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_CELESTRON
    {
        nlohmann::json remove_body = {{"vendor", "celestron"}, {"deviceType", "telescope"}, {"deviceNumber", 9102}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        nlohmann::json configure_body = {
            {"vendor", "celestron"},      {"deviceType", "telescope"}, {"deviceNumber", 9102},
            {"connectionType", "serial"}, {"portPath", "/dev/null"},   {"baudRate", 9600},
            {"responseTimeoutMs", 5000},  {"apertureDiameter", 0.28},  {"focalLength", 2.8},
            {"siteLatitude", 33.85},      {"siteLongitude", -118.34},  {"siteElevation", 100.0},
            {"syncTimeOnConnect", true}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_CELESTRON
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_celestron = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Telescope" && entry.value("DeviceNumber", -1) == 9102) {
                EXPECT(entry.value("Vendor", "") == "celestron");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "celestron");
                EXPECT(cfg.value("deviceType", "") == "telescope");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 9600);
                EXPECT(cfg.value("responseTimeoutMs", -1) == 5000);
                EXPECT(std::abs(cfg.value("apertureDiameter", 0.0) - 0.28) < 1e-12);
                EXPECT(std::abs(cfg.value("focalLength", 0.0) - 2.8) < 1e-12);
                EXPECT(std::abs(cfg.value("siteLatitude", 0.0) - 33.85) < 1e-12);
                EXPECT(std::abs(cfg.value("siteLongitude", 0.0) - (-118.34)) < 1e-12);
                EXPECT(std::abs(cfg.value("siteElevation", 0.0) - 100.0) < 1e-12);
                EXPECT(cfg.value("syncTimeOnConnect", false) == true);
                found_celestron = true;
                break;
            }
        }
        EXPECT(found_celestron);

        // Test network connection type sanitization
        nlohmann::json net_configure_body = {{"vendor", "celestron"},   {"deviceType", "telescope"},
                                             {"deviceNumber", 9103},    {"connectionType", "network"},
                                             {"host", "192.168.1.100"}, {"tcpPort", 2000}};

        const auto net_response =
            route_request(router, "POST", "/management/v1/configuredevice", net_configure_body.dump());
        const auto net_json = nlohmann::json::parse(net_response.body());
        EXPECT(net_json.value("ErrorNumber", -1) == 0);

        const auto net_configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto net_configured_json = nlohmann::json::parse(net_configured_response.body());
        bool found_net_celestron = false;
        for (const auto& entry : net_configured_json["Value"]) {
            if (entry.value("DeviceNumber", -1) == 9103) {
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("connectionType", "") == "network");
                EXPECT(cfg.value("host", "") == "192.168.1.100");
                EXPECT(cfg.value("tcpPort", -1) == 2000);
                found_net_celestron = true;
                break;
            }
        }
        EXPECT(found_net_celestron);

        // Cleanup
        nlohmann::json remove_body = {{"vendor", "celestron"}, {"deviceType", "telescope"}, {"deviceNumber", 9102}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);

        nlohmann::json remove_net_body = {{"vendor", "celestron"}, {"deviceType", "telescope"}, {"deviceNumber", 9103}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_net_body.dump());
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- ToupTek camera routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_TOUPTEK
    {
        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "camera"}, {"deviceNumber", 9201}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        nlohmann::json configure_body = {
            {"vendor", "touptek"}, {"deviceType", "camera"}, {"deviceNumber", 9201}, {"cameraIndex", 2}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_TOUPTEK
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_touptek = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Camera" && entry.value("DeviceNumber", -1) == 9201) {
                EXPECT(entry.value("Vendor", "") == "touptek");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "touptek");
                EXPECT(cfg.value("deviceType", "") == "camera");
                EXPECT(cfg.value("cameraIndex", -1) == 2);
                found_touptek = true;
                break;
            }
        }
        EXPECT(found_touptek);

        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "camera"}, {"deviceNumber", 9201}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- ToupTek AAF focuser routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_TOUPTEK
    {
        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "focuser"}, {"deviceNumber", 9202}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        nlohmann::json configure_body = {{"vendor", "touptek"},
                                         {"deviceType", "focuser"},
                                         {"deviceNumber", 9202},
                                         {"focuserIndex", 0},
                                         {"focuserId", "tp-aaf-routing-test"}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_TOUPTEK
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_touptek_focuser = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Focuser" && entry.value("DeviceNumber", -1) == 9202) {
                EXPECT(entry.value("Vendor", "") == "touptek");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "touptek");
                EXPECT(cfg.value("deviceType", "") == "focuser");
                EXPECT(cfg.value("focuserId", "") == "tp-aaf-routing-test");
                found_touptek_focuser = true;
                break;
            }
        }
        EXPECT(found_touptek_focuser);

        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "focuser"}, {"deviceNumber", 9202}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- ToupTek AFW filter wheel routing/config persistence test ---
    // Guards against sanitize_device_config dropping the filter-wheel binding
    // and custom filter names on save (a strict allowlist silently strips any
    // field it does not copy).
#ifdef ALPACACORE_ENABLE_TOUPTEK
    {
        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9203}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        const std::vector<std::string> filter_names = {"Lum", "Red", "Green", "Blue", "Ha"};
        nlohmann::json configure_body = {{"vendor", "touptek"},
                                         {"deviceType", "filterwheel"},
                                         {"deviceNumber", 9203},
                                         {"filterwheelIndex", 0},
                                         {"filterwheelId", "tp-afw-routing-test"},
                                         {"filterNames", filter_names}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_TOUPTEK
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_touptek_wheel = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "FilterWheel" && entry.value("DeviceNumber", -1) == 9203) {
                EXPECT(entry.value("Vendor", "") == "touptek");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "touptek");
                EXPECT(cfg.value("deviceType", "") == "filterwheel");
                // The three fields that sanitize_device_config used to strip.
                EXPECT(cfg.value("filterwheelId", "") == "tp-afw-routing-test");
                EXPECT(cfg.contains("filterwheelIndex"));
                EXPECT(cfg.contains("filterNames"));
                EXPECT(cfg["filterNames"] == filter_names);
                found_touptek_wheel = true;
                break;
            }
        }
        EXPECT(found_touptek_wheel);

        nlohmann::json remove_body = {{"vendor", "touptek"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9203}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- QHY integrated CFW filter wheel routing/config persistence test ---
    // Guards against sanitize_device_config dropping filterNames on save (the
    // qhy branch only allowlisted cameraIndex/cameraId until this was added).
#ifdef ALPACACORE_ENABLE_QHY
    {
        nlohmann::json remove_body = {{"vendor", "qhy"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9204}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        const std::vector<std::string> filter_names = {"Lum", "Red", "Green", "Blue", "Ha"};
        nlohmann::json configure_body = {{"vendor", "qhy"},
                                         {"deviceType", "filterwheel"},
                                         {"deviceNumber", 9204},
                                         {"cameraIndex", 0},
                                         {"filterNames", filter_names}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_QHY
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_qhy_wheel = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "FilterWheel" && entry.value("DeviceNumber", -1) == 9204) {
                EXPECT(entry.value("Vendor", "") == "qhy");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "qhy");
                EXPECT(cfg.value("deviceType", "") == "filterwheel");
                EXPECT(cfg.contains("cameraIndex"));
                EXPECT(cfg.contains("filterNames"));
                EXPECT(cfg["filterNames"] == filter_names);
                found_qhy_wheel = true;
                break;
            }
        }
        EXPECT(found_qhy_wheel);

        nlohmann::json remove_body = {{"vendor", "qhy"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9204}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- iOptron iMate PowerBox switch routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_IOPTRON
    {
        nlohmann::json remove_body = {{"vendor", "ioptron"}, {"deviceType", "switch"}, {"deviceNumber", 9301}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        nlohmann::json configure_body = {{"vendor", "ioptron"},
                                         {"deviceType", "switch"},
                                         {"deviceNumber", 9301},
                                         {"gpioChip", "/dev/gpiochip1"},
                                         {"pwmFrequencyHz", 2000},
                                         {"powerOnState", "restore"},
                                         // Positional DC3/DC1/DC2 overlay: DC1 dimmable, DC2 plain on/off.
                                         {"ports", {nlohmann::json::object(), {{"pwm", true}}, {{"pwm", false}}}}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#if defined(ALPACACORE_ENABLE_IOPTRON) && defined(ALPACACORE_IOPTRON_POWERBOX)
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_powerbox = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Switch" && entry.value("DeviceNumber", -1) == 9301) {
                EXPECT(entry.value("Vendor", "") == "ioptron");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "ioptron");
                EXPECT(cfg.value("deviceType", "") == "switch");
                // The iMate PowerBox persists the GPIO chip override plus the
                // PWM frequency and per-port PWM overlay; the mount connection
                // fields must NOT leak into a switch config.
                EXPECT(cfg.value("gpioChip", "") == "/dev/gpiochip1");
                EXPECT(cfg.value("pwmFrequencyHz", 0) == 2000);
                EXPECT(cfg.value("powerOnState", "") == "restore");  // decision 0021
                EXPECT(cfg.contains("ports"));
                EXPECT(cfg["ports"].is_array());
                EXPECT(cfg["ports"].size() == 3);
                EXPECT(cfg["ports"][1].value("pwm", false) == true);
                EXPECT(cfg["ports"][2].value("pwm", true) == false);
                EXPECT(!cfg.contains("connectionType"));
                EXPECT(!cfg.contains("portPath"));
                found_powerbox = true;
                break;
            }
        }
        EXPECT(found_powerbox);

        // MaxSwitch reports the three DC outputs without needing hardware.
        const auto maxswitch_response = route_request(router, "GET", "/api/v1/switch/9301/maxswitch");
        const auto maxswitch_json = nlohmann::json::parse(maxswitch_response.body());
        EXPECT(maxswitch_json.value("ErrorNumber", -1) == 0);
        EXPECT(maxswitch_json.value("Value", -1) == 3);

        nlohmann::json remove_body = {{"vendor", "ioptron"}, {"deviceType", "switch"}, {"deviceNumber", 9301}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- WandererAstro CoverCalibrator routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    {
        nlohmann::json remove_body = {
            {"vendor", "wandererastro"}, {"deviceType", "covercalibrator"}, {"deviceNumber", 9401}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        // Serial mode with an explicit (dummy) port avoids the auto-detect scan
        // and registers the driver without opening a real device.
        nlohmann::json configure_body = {{"vendor", "wandererastro"}, {"deviceType", "covercalibrator"},
                                         {"deviceNumber", 9401},      {"connectionType", "serial"},
                                         {"portPath", "/dev/null"},   {"baudRate", 19200}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);
        EXPECT(configured_json.contains("Value"));
        EXPECT(configured_json["Value"].is_array());

        bool found_cover = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "CoverCalibrator" && entry.value("DeviceNumber", -1) == 9401) {
                EXPECT(entry.value("Vendor", "") == "wandererastro");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "wandererastro");
                EXPECT(cfg.value("deviceType", "") == "covercalibrator");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 19200);
                found_cover = true;
                break;
            }
        }
        EXPECT(found_cover);

        // MaxBrightness is a property: the registered cover is not connected, so the read answers NotConnected.
        const auto maxbright_response = route_request(router, "GET", "/api/v1/covercalibrator/9401/maxbrightness");
        const auto maxbright_json = nlohmann::json::parse(maxbright_response.body());
        EXPECT(maxbright_json.value("ErrorNumber", -1) == 0x407);

        nlohmann::json remove_body = {
            {"vendor", "wandererastro"}, {"deviceType", "covercalibrator"}, {"deviceNumber", 9401}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- WandererAstro Rotator routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    {
        nlohmann::json remove_body = {{"vendor", "wandererastro"}, {"deviceType", "rotator"}, {"deviceNumber", 9402}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        // Serial mode with an explicit (dummy) port avoids the auto-detect scan
        // and registers the driver without opening a real device.
        nlohmann::json configure_body = {{"vendor", "wandererastro"}, {"deviceType", "rotator"},
                                         {"deviceNumber", 9402},      {"connectionType", "serial"},
                                         {"portPath", "/dev/null"},   {"baudRate", 19200}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);

        bool found_rotator = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Rotator" && entry.value("DeviceNumber", -1) == 9402) {
                EXPECT(entry.value("Vendor", "") == "wandererastro");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "wandererastro");
                EXPECT(cfg.value("deviceType", "") == "rotator");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 19200);
                found_rotator = true;
                break;
            }
        }
        EXPECT(found_rotator);

        // CanReverse and StepSize are static capabilities that report without
        // hardware (1142 steps/degree worm drive).
        const auto canreverse_response = route_request(router, "GET", "/api/v1/rotator/9402/canreverse");
        const auto canreverse_json = nlohmann::json::parse(canreverse_response.body());
        EXPECT(canreverse_json.value("ErrorNumber", -1) == 0);
        EXPECT(canreverse_json.value("Value", false) == true);

        nlohmann::json remove_body = {{"vendor", "wandererastro"}, {"deviceType", "rotator"}, {"deviceNumber", 9402}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- WandererAstro FilterWheel routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    {
        nlohmann::json remove_body = {
            {"vendor", "wandererastro"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9403}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        // Serial mode with an explicit (dummy) port avoids the auto-detect scan
        // and registers the driver without opening a real device.
        nlohmann::json configure_body = {{"vendor", "wandererastro"},
                                         {"deviceType", "filterwheel"},
                                         {"deviceNumber", 9403},
                                         {"connectionType", "serial"},
                                         {"portPath", "/dev/null"},
                                         {"baudRate", 19200},
                                         {"filterNames", {"L", "R", "G", "B", "Ha", "OIII", "SII", "Clear"}}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);

        bool found_filterwheel = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "FilterWheel" && entry.value("DeviceNumber", -1) == 9403) {
                EXPECT(entry.value("Vendor", "") == "wandererastro");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "wandererastro");
                EXPECT(cfg.value("deviceType", "") == "filterwheel");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 19200);
                EXPECT(cfg.contains("filterNames"));
                EXPECT(cfg["filterNames"].size() == 8);
                EXPECT(cfg["filterNames"][4] == "Ha");
                found_filterwheel = true;
                break;
            }
        }
        EXPECT(found_filterwheel);

        // Names and FocusOffsets are driver-side state that report without
        // hardware (the whole Wanderer lineup is fixed at 8 slots).
        const auto names_response = route_request(router, "GET", "/api/v1/filterwheel/9403/names");
        const auto names_json = nlohmann::json::parse(names_response.body());
        EXPECT(names_json.value("ErrorNumber", -1) == 0);
        EXPECT(names_json["Value"].size() == 8);
        EXPECT(names_json["Value"][0] == "L");

        nlohmann::json remove_body = {
            {"vendor", "wandererastro"}, {"deviceType", "filterwheel"}, {"deviceNumber", 9403}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- WandererAstro WandererBox Pro V3 Switch routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    {
        nlohmann::json remove_body = {{"vendor", "wandererastro"}, {"deviceType", "switch"}, {"deviceNumber", 9404}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        // Serial mode with an explicit (dummy) port avoids the auto-detect scan
        // and registers the driver without opening a real device.
        nlohmann::json configure_body = {{"vendor", "wandererastro"},  {"deviceType", "switch"},
                                         {"deviceNumber", 9404},       {"switchType", "wandererbox-pro-v3"},
                                         {"connectionType", "serial"}, {"portPath", "/dev/null"},
                                         {"baudRate", 19200}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);

        bool found_switch = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Switch" && entry.value("DeviceNumber", -1) == 9404) {
                EXPECT(entry.value("Vendor", "") == "wandererastro");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "wandererastro");
                EXPECT(cfg.value("deviceType", "") == "switch");
                EXPECT(cfg.value("switchType", "") == "wandererbox-pro-v3");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 19200);
                found_switch = true;
                break;
            }
        }
        EXPECT(found_switch);

        // MaxSwitch is a static capability that reports without hardware (the
        // Pro V3 exposes 14 outputs + 10 sensor values).
        const auto maxswitch_response = route_request(router, "GET", "/api/v1/switch/9404/maxswitch");
        const auto maxswitch_json = nlohmann::json::parse(maxswitch_response.body());
        EXPECT(maxswitch_json.value("ErrorNumber", -1) == 0);
        EXPECT(maxswitch_json.value("Value", -1) == 24);

        // An unknown switchType must be rejected with a clear error.
        nlohmann::json bad_body = {{"vendor", "wandererastro"},
                                   {"deviceType", "switch"},
                                   {"deviceNumber", 9405},
                                   {"switchType", "not-a-backend"}};
        const auto bad_response = route_request(router, "POST", "/management/v1/configuredevice", bad_body.dump());
        const auto bad_json = nlohmann::json::parse(bad_response.body());
        EXPECT(bad_json.value("ErrorNumber", 0) != 0);

        nlohmann::json remove_body = {{"vendor", "wandererastro"}, {"deviceType", "switch"}, {"deviceNumber", 9404}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // --- Gemini Power & Data Hubs Advanced 3 Switch routing/config persistence test ---
#ifdef ALPACACORE_ENABLE_GEMINI
    {
        nlohmann::json remove_body = {{"vendor", "gemini"}, {"deviceType", "switch"}, {"deviceNumber", 9408}};
        (void)route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
    }
#endif

    {
        // Serial mode with an explicit (dummy) port avoids the auto-detect scan
        // and registers the driver without opening a real device.
        nlohmann::json configure_body = {
            {"vendor", "gemini"},         {"deviceType", "switch"},  {"deviceNumber", 9408}, {"switchType", "pdh-adv3"},
            {"connectionType", "serial"}, {"portPath", "/dev/null"}, {"baudRate", 19200}};

        const auto configure_response =
            route_request(router, "POST", "/management/v1/configuredevice", configure_body.dump());
        const auto configure_json = nlohmann::json::parse(configure_response.body());

#ifdef ALPACACORE_ENABLE_GEMINI
        EXPECT(configure_json.value("ErrorNumber", -1) == 0);

        const auto configured_response = route_request(router, "GET", "/management/v1/configureddevices");
        const auto configured_json = nlohmann::json::parse(configured_response.body());
        EXPECT(configured_json.value("ErrorNumber", -1) == 0);

        bool found_switch = false;
        for (const auto& entry : configured_json["Value"]) {
            if (entry.value("DeviceType", "") == "Switch" && entry.value("DeviceNumber", -1) == 9408) {
                EXPECT(entry.value("Vendor", "") == "gemini");
                EXPECT(entry.contains("Config"));
                const auto& cfg = entry["Config"];
                EXPECT(cfg.value("vendor", "") == "gemini");
                EXPECT(cfg.value("deviceType", "") == "switch");
                EXPECT(cfg.value("switchType", "") == "pdh-adv3");
                EXPECT(cfg.value("connectionType", "") == "serial");
                EXPECT(cfg.value("portPath", "") == "/dev/null");
                EXPECT(cfg.value("baudRate", -1) == 19200);
                found_switch = true;
                break;
            }
        }
        EXPECT(found_switch);

        // MaxSwitch is a static capability that reports without hardware (the
        // Advanced 3 exposes 15 outputs/modes + 9 telemetry values).
        const auto maxswitch_response = route_request(router, "GET", "/api/v1/switch/9408/maxswitch");
        const auto maxswitch_json = nlohmann::json::parse(maxswitch_response.body());
        EXPECT(maxswitch_json.value("ErrorNumber", -1) == 0);
        EXPECT(maxswitch_json.value("Value", -1) == 24);

        // An unknown switchType must be rejected with a clear error.
        nlohmann::json bad_body = {
            {"vendor", "gemini"}, {"deviceType", "switch"}, {"deviceNumber", 9409}, {"switchType", "not-a-backend"}};
        const auto bad_response = route_request(router, "POST", "/management/v1/configuredevice", bad_body.dump());
        const auto bad_json = nlohmann::json::parse(bad_response.body());
        EXPECT(bad_json.value("ErrorNumber", 0) != 0);

        nlohmann::json remove_body = {{"vendor", "gemini"}, {"deviceType", "switch"}, {"deviceNumber", 9408}};
        const auto remove_response = route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        const auto remove_json = nlohmann::json::parse(remove_response.body());
        EXPECT(remove_json.value("ErrorNumber", -1) == 0);
#else
        EXPECT(configure_json.value("ErrorNumber", 0) != 0);
#endif
    }

    // =====================================================================
    // Issue #102 back-fill: config save->load round-trips for every
    // (vendor, deviceType) that persists fields. Each block POSTs distinctive
    // values, reads configureddevices back, and asserts EVERY persisted field
    // survived sanitize_device_config. Required Test Case #6 for each driver.
    // Device numbers 96xx.
    // =====================================================================
}
