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

namespace {
// A Router catalog that makes a stub telescope for the vendor "stubvendor".
void add_stub_telescope(alpacacore::catalog::DeviceCatalog& catalog) {
    alpacacore::catalog::Schema schema;
    schema.key = {"stubvendor", alpacacore::DeviceType::Telescope};
    schema.display_name = "Stub";
    schema.build_option = "ALPACACORE_ENABLE_STUB";
    catalog.add(schema);
    catalog.add(alpacacore::catalog::Factory{schema.key, [](const alpacacore::catalog::DeviceConfig&, int number) {
                                                 return std::make_unique<TelescopeClockStubDriver>(number);
                                             }});
}
}  // namespace

void run_remote_and_serial_vendor_config(alpacahttp::Router& router) {
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
    {
        // case: remotealpaca observingconditions config round-trips every field (#1753)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "observingconditions"},
                                           {"deviceNumber", 9630},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32324},
                                           {"upstreamDeviceNumber", 2},
                                           {"pollPeriodSeconds", 7}},
                                          "ObservingConditions", 9630);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32324);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 2);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 7);
        remove_device(router, "remotealpaca", "observingconditions", 9630);
    }
    {
        // case: remotealpaca safetymonitor config round-trips every field (#1753)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "safetymonitor"},
                                           {"deviceNumber", 9632},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32325},
                                           {"upstreamDeviceNumber", 3},
                                           {"pollPeriodSeconds", 11}},
                                          "SafetyMonitor", 9632);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32325);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 3);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 11);
        remove_device(router, "remotealpaca", "safetymonitor", 9632);
    }
    {
        // case: remotealpaca rotator config round-trips every field (#2708)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9658},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32327},
                                           {"upstreamDeviceNumber", 4},
                                           {"pollPeriodSeconds", 17}},
                                          "Rotator", 9658);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32327);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 4);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 17);
        remove_device(router, "remotealpaca", "rotator", 9658);
    }
    {
        // case: remotealpaca filterwheel config round-trips every field (#1753)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "filterwheel"},
                                           {"deviceNumber", 9640},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32327},
                                           {"upstreamDeviceNumber", 4},
                                           {"pollPeriodSeconds", 17}},
                                          "FilterWheel", 9640);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32327);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 4);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 17);
        remove_device(router, "remotealpaca", "filterwheel", 9640);
    }
    {
        // case: remotealpaca switch config round-trips every field (#1753)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9640},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32327},
                                           {"upstreamDeviceNumber", 4},
                                           {"pollPeriodSeconds", 17}},
                                          "Switch", 9640);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32327);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 4);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 17);
        remove_device(router, "remotealpaca", "switch", 9640);
    }
    {
        // case: remotealpaca telescope config round-trips every field (#2710)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9660},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32328},
                                           {"upstreamDeviceNumber", 2},
                                           {"pollPeriodSeconds", 13}},
                                          "Telescope", 9660);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32328);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 2);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 13);
        remove_device(router, "remotealpaca", "telescope", 9660);
    }
    {
        // case: remotealpaca focuser config round-trips every field (#1753)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9634},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32326},
                                           {"upstreamDeviceNumber", 2},
                                           {"pollPeriodSeconds", 13}},
                                          "Focuser", 9634);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32326);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 2);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 13);
        remove_device(router, "remotealpaca", "focuser", 9634);
    }
    {
        // case: remotealpaca camera config round-trips every field (#2703)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9683},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32328},
                                           {"upstreamDeviceNumber", 2},
                                           {"pollPeriodSeconds", 13}},
                                          "Camera", 9683);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32328);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 2);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 13);
        remove_device(router, "remotealpaca", "camera", 9683);
    }
    {
        // case: remotealpaca dome config round-trips every field (#2705)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "dome"},
                                           {"deviceNumber", 9670},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32328},
                                           {"upstreamDeviceNumber", 2},
                                           {"pollPeriodSeconds", 23}},
                                          "Dome", 9670);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32328);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 2);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 23);
        remove_device(router, "remotealpaca", "dome", 9670);
    }
    {
        // case: remotealpaca cover calibrator config round-trips every field (#2704)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "remotealpaca"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9673},
                                           {"upstreamHost", "omnisim.test"},
                                           {"upstreamPort", 32328},
                                           {"upstreamDeviceNumber", 5},
                                           {"pollPeriodSeconds", 19}},
                                          "CoverCalibrator", 9673);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("upstreamHost", "") == "omnisim.test");
        EXPECT(cfg.value("upstreamPort", -1) == 32328);
        EXPECT(cfg.value("upstreamDeviceNumber", -1) == 5);
        EXPECT(cfg.value("pollPeriodSeconds", -1) == 19);
        remove_device(router, "remotealpaca", "covercalibrator", 9673);
    }
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
    {
        // ioptron / telescope — asserts mountIndex survival: it is read by the
        // auto-detect registration path but was missing from the sanitizer
        // allowlist until issue #102 (saved index silently reverted to 0).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "ioptron"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9615},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB6"},
                                           {"baudRate", 115200},
                                           {"mountIndex", 1}},
                                          "Telescope", 9615);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB6");
        EXPECT(cfg.value("baudRate", -1) == 115200);
        EXPECT(cfg.value("mountIndex", -1) == 1);
        remove_device(router, "ioptron", "telescope", 9615);
    }
    {
        // case: iguider camera devicePath round-trip
        // The iOptron iGuider guide camera, its own catalog vendor: devicePath
        // survives the sanitizer.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "iguider"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9625},
                                           {"devicePath", "/dev/v4l/by-id/usb-iOptron_iGuider_External-video-index0"}},
                                          "Camera", 9625);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "iguider");
        EXPECT(cfg.value("devicePath", "") == "/dev/v4l/by-id/usb-iOptron_iGuider_External-video-index0");
        remove_device(router, "iguider", "camera", 9625);
    }
    {
        // case: ifr focuser and rotator configs round-trip
        // The iOptron iFR focuser-rotator, its own catalog vendor: every field of both halves survives the
        // sanitizer (serial with portPath for the focuser, auto with ifrIndex for the rotator).
        const auto focuser = roundtrip_config(router,
                                              {{"vendor", "ifr"},
                                               {"deviceType", "focuser"},
                                               {"deviceNumber", 9626},
                                               {"connectionType", "serial"},
                                               {"portPath", "/dev/ttyUSB3"},
                                               {"ifrIndex", 1},
                                               {"model", "ifr4"}},
                                              "Focuser", 9626);
        EXPECT(focuser.is_object() && !focuser.empty());
        EXPECT(focuser.value("vendor", "") == "ifr");
        EXPECT(focuser.value("connectionType", "") == "serial");
        EXPECT(focuser.value("portPath", "") == "/dev/ttyUSB3");
        EXPECT(focuser.value("ifrIndex", -1) == 1);
        EXPECT(focuser.value("model", "") == "ifr4");
        remove_device(router, "ifr", "focuser", 9626);

        const auto rotator = roundtrip_config(router,
                                              {{"vendor", "ifr"},
                                               {"deviceType", "rotator"},
                                               {"deviceNumber", 9627},
                                               {"connectionType", "auto"},
                                               {"ifrIndex", 2},
                                               {"model", "ifr2"}},
                                              "Rotator", 9627);
        EXPECT(rotator.is_object() && !rotator.empty());
        EXPECT(rotator.value("vendor", "") == "ifr");
        EXPECT(rotator.value("connectionType", "") == "auto");
        EXPECT(rotator.value("ifrIndex", -1) == 2);
        EXPECT(rotator.value("model", "") == "ifr2");
        remove_device(router, "ifr", "rotator", 9627);
    }
    {
        // case: ifr config with an unknown model is refused
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "ifr"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9628},
                                           {"connectionType", "auto"},
                                           {"model", "ifr9"}},
                                          "Rotator", 9628);
        EXPECT(cfg.is_null());
    }
    {
        // ioptron / focuser (iEAF) — serial mode persists portPath (no
        // baudRate: the iEAF runs at a fixed 115200) and auto mode persists
        // focuserIndex through sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "ioptron"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9622},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB7"},
                                           {"focuserIndex", 2},
                                           {"model", "iafs2"}},
                                          "Focuser", 9622);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("model", "") == "iafs2");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB7");
        EXPECT(cfg.value("focuserIndex", -1) == 2);
        remove_device(router, "ioptron", "focuser", 9622);
    }
    {
        // ioptron / filterwheel (iEFW) — serial mode persists portPath (no
        // baudRate: fixed 115200), auto mode persists filterwheelIndex, and
        // filterNames survive sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "ioptron"},
                                           {"deviceType", "filterwheel"},
                                           {"deviceNumber", 9623},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB8"},
                                           {"filterwheelIndex", 1},
                                           {"model", "iefw18"},
                                           {"filterNames", {"L", "R", "G", "B", "Ha"}}},
                                          "FilterWheel", 9623);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("model", "") == "iefw18");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB8");
        EXPECT(cfg.value("filterwheelIndex", -1) == 1);
        EXPECT(cfg.contains("filterNames") && cfg["filterNames"].size() == 5);
        remove_device(router, "ioptron", "filterwheel", 9623);
    }
#endif

#ifdef ALPACACORE_ENABLE_QHY
    {
        // qhy / focuser (Q-Focuser) — serial mode persists portPath (no
        // baudRate: fixed 9600) plus every connect-time setting through
        // sanitize_device_config; an unknown key is dropped.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "qhy"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9640},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyACM3"},
                                           {"focuserIndex", 1},
                                           {"maxStep", 30000},
                                           {"reverse", true},
                                           {"speed", 4},
                                           {"holdForce", true},
                                           {"holdIhold", 6},
                                           {"holdIrun", 12},
                                           {"temperatureSource", "chip"},
                                           {"cameraIndex", 7}},
                                          "Focuser", 9640);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM3");
        EXPECT(cfg.value("focuserIndex", -1) == 1);
        EXPECT(cfg.value("maxStep", -1) == 30000);
        EXPECT(cfg.value("reverse", false) == true);
        EXPECT(cfg.value("speed", -1) == 4);
        EXPECT(cfg.value("holdForce", false) == true);
        EXPECT(cfg.value("holdIhold", -1) == 6);
        EXPECT(cfg.value("holdIrun", -1) == 12);
        EXPECT(cfg.value("temperatureSource", "") == "chip");
        EXPECT(!cfg.contains("cameraIndex"));
        remove_device(router, "qhy", "focuser", 9640);
    }
    {
        // qhy / focuser (Q-Focuser) — the router rejects out-of-range settings
        // with a specific message and a non-zero ErrorNumber, and registers
        // nothing. Covers the validation branch the valid round trip skips.
        const nlohmann::json bad = {{"vendor", "qhy"},
                                    {"deviceType", "focuser"},
                                    {"deviceNumber", 9641},
                                    {"connectionType", "serial"},
                                    {"portPath", "/dev/ttyACM4"},
                                    {"speed", 9}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", bad.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        EXPECT(json.value("ErrorMessage", "").find("speed") != std::string::npos);
        // Nothing should have been registered at 9641.
        const auto listed = route_request(router, "GET", "/management/v1/configureddevices");
        const auto listed_json = nlohmann::json::parse(listed.body(), nullptr, false);
        bool present = false;
        if (!listed_json.is_discarded() && listed_json.contains("Value") && listed_json["Value"].is_array()) {
            for (const auto& entry : listed_json["Value"]) {
                if (entry.value("DeviceType", "") == "Focuser" && entry.value("DeviceNumber", -1) == 9641)
                    present = true;
            }
        }
        EXPECT(!present);
    }
    {
        // qhy / filterwheel, wheelType "cfw3-usb" (standalone QHYCFW3 on its
        // own serial port) — serial mode persists wheelType, connectionType,
        // portPath, filterwheelIndex and filterNames through
        // sanitize_device_config; the catalog keeps every field the wheel
        // declares, so the integrated wheel's cameraIndex stays in the entry
        // (ADR 0004), and an undeclared key is dropped.
        const std::vector<std::string> names = {"L", "R", "G", "B", "Ha", "OIII", "SII"};
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "qhy"},
                                           {"deviceType", "filterwheel"},
                                           {"deviceNumber", 9642},
                                           {"wheelType", "cfw3-usb"},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB7"},
                                           {"filterwheelIndex", 1},
                                           {"filterNames", names},
                                           {"cameraIndex", 3},
                                           {"bogusKey", 1}},
                                          "FilterWheel", 9642);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("wheelType", "") == "cfw3-usb");
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB7");
        EXPECT(cfg.value("filterwheelIndex", -1) == 1);
        EXPECT(cfg["filterNames"] == names);
        EXPECT(cfg.value("cameraIndex", -1) == 3);
        EXPECT(!cfg.contains("bogusKey"));
        remove_device(router, "qhy", "filterwheel", 9642);
    }
    {
        // qhy / filterwheel — an unknown wheelType is refused with a message
        // naming the field, and nothing is registered.
        const nlohmann::json bad = {
            {"vendor", "qhy"},         {"deviceType", "filterwheel"}, {"deviceNumber", 9643},
            {"wheelType", "cfw2-usb"}, {"connectionType", "serial"},  {"portPath", "/dev/ttyUSB8"}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", bad.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        EXPECT(json.value("ErrorMessage", "").find("wheelType") != std::string::npos);
        const auto listed = route_request(router, "GET", "/management/v1/configureddevices");
        const auto listed_json = nlohmann::json::parse(listed.body(), nullptr, false);
        bool present = false;
        if (!listed_json.is_discarded() && listed_json.contains("Value") && listed_json["Value"].is_array()) {
            for (const auto& entry : listed_json["Value"]) {
                if (entry.value("DeviceType", "") == "FilterWheel" && entry.value("DeviceNumber", -1) == 9643)
                    present = true;
            }
        }
        EXPECT(!present);
    }
    {
        // qhy / filterwheel, wheelType "cfw3-usb" — serial mode with no port
        // is refused rather than falling through to the CP210x probe.
        const nlohmann::json bad = {{"vendor", "qhy"},
                                    {"deviceType", "filterwheel"},
                                    {"deviceNumber", 9645},
                                    {"wheelType", "cfw3-usb"},
                                    {"connectionType", "serial"}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", bad.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        EXPECT(json.value("ErrorMessage", "").find("portPath") != std::string::npos);
    }
    {
        // qhy / filterwheel, wheelType "cfw3-usb" — the connectionType
        // rejection is the sibling of the wheelType one above.
        const nlohmann::json bad = {
            {"vendor", "qhy"},         {"deviceType", "filterwheel"}, {"deviceNumber", 9644},
            {"wheelType", "cfw3-usb"}, {"connectionType", "network"}, {"portPath", "/dev/ttyUSB9"}};
        const auto response = route_request(router, "POST", "/management/v1/configuredevice", bad.dump());
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        EXPECT(json.value("ErrorMessage", "").find("connectionType") != std::string::npos);
        const auto listed = route_request(router, "GET", "/management/v1/configureddevices");
        const auto listed_json = nlohmann::json::parse(listed.body(), nullptr, false);
        bool present = false;
        if (!listed_json.is_discarded() && listed_json.contains("Value") && listed_json["Value"].is_array()) {
            for (const auto& entry : listed_json["Value"]) {
                if (entry.value("DeviceType", "") == "FilterWheel" && entry.value("DeviceNumber", -1) == 9644)
                    present = true;
            }
        }
        EXPECT(!present);
    }
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
    {
        // synscan / telescope — same mountIndex gap as ioptron; also the
        // synscanVersion discriminator must survive.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "synscan"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9616},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB5"},
                                           {"baudRate", 9600},
                                           {"synscanVersion", "v4"},
                                           {"mountIndex", 2}},
                                          "Telescope", 9616);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB5");
        EXPECT(cfg.value("baudRate", -1) == 9600);
        EXPECT(cfg.value("synscanVersion", "") == "v4");
        EXPECT(cfg.value("mountIndex", -1) == 2);
        remove_device(router, "synscan", "telescope", 9616);
    }
#endif

    {
        // case: each management handler that reads the saved list sees it on a fresh Router's first request (#2483)
        // The constructor's load is the only one: every handler below runs as the first request of a new
        // Router over the same file, so a handler that needed its own load would miss the entries.
        // attacheddevices is the first request of a fresh Router in the "attacheddevices lists a fake port
        // with its candidates, the configured marker and a lister error" case, so it is not repeated here.
        const ScopedCwd scratch;
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        // stubvendor has no descriptor, so every entry fails to load and stays saved. A full list
        // (128, PersistedConfigStore::kMaxEntries) makes configuredevice's entry cap read it.
        nlohmann::json saved = nlohmann::json::array();
        saved.push_back({{"vendor", "stubvendor"}, {"deviceType", "telescope"}, {"deviceNumber", 9670}});
        for (int number = 9700; saved.size() < 128; ++number) {
            saved.push_back({{"vendor", "stubvendor"}, {"deviceType", "focuser"}, {"deviceNumber", number}});
        }
        const auto file_entry = [&](const std::string& type, int number) {
            std::ifstream in(file);
            const auto parsed = nlohmann::json::parse(in, nullptr, false);
            if (parsed.is_array()) {
                for (const auto& entry : parsed) {
                    if (entry.value("deviceType", "") == type && entry.value("deviceNumber", -1) == number) {
                        return entry;
                    }
                }
            }
            return nlohmann::json();
        };
        // 128 failed loads per Router: keep them out of the test log.
        auto previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::set_log_sink([](alpacacore::logging::LogLevel, std::string_view, std::string_view) {});
        const auto fresh_router = [&](const alpacahttp::Router::CatalogExtension& extend_catalog = {}) {
            std::filesystem::create_directories(file.parent_path());
            {
                std::ofstream out(file, std::ios::trunc);
                out << saved.dump();
            }
            return std::make_unique<alpacahttp::Router>(extend_catalog);
        };
        const auto error_number = [](const alpacahttp::Response& r) {
            const auto json = nlohmann::json::parse(r.body(), nullptr, false);
            return json.is_discarded() ? -1 : json.value("ErrorNumber", -1);
        };
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        {
            // configureddevices: a live telescope at a saved number shows the saved entry's vendor.
            auto router = fresh_router();
            EXPECT(registry.register_device(std::make_shared<TelescopeClockStubDriver>(9670)));
            EXPECT(listed_entry(*router, "Telescope", 9670).value("Vendor", "") == "stubvendor");
            EXPECT(registry.unregister_device(alpacacore::DeviceType::Telescope, 9670));
        }
        {
            // faileddevices: the saved entry that did not load.
            auto router = fresh_router();
            EXPECT(!listed_failed_entry(*router, "focuser", 9700).is_null());
        }
        {
            // configuredevice: the saved list is full, so a new device is refused before it registers.
            auto router = fresh_router();
            const nlohmann::json body = {{"vendor", "stubvendor"}, {"deviceType", "focuser"}, {"deviceNumber", 9699}};
            const auto json = nlohmann::json::parse(
                route_request(*router, "POST", "/management/v1/configuredevice", body.dump()).body(), nullptr, false);
            EXPECT(!json.is_discarded() &&
                   json.value("ErrorNumber", -1) == alpacahttp::util::ErrorCode::INVALID_OPERATION);
            EXPECT(json.value("ErrorMessage", "").find("configured devices") != std::string::npos);
        }
        {
            // removedevice: a saved entry with no live driver is removed from the file.
            auto router = fresh_router();
            const nlohmann::json body = {{"vendor", "stubvendor"}, {"deviceType", "focuser"}, {"deviceNumber", 9701}};
            EXPECT(error_number(route_request(*router, "POST", "/management/v1/removedevice", body.dump())) == 0);
            EXPECT(file_entry("focuser", 9701).is_null() && !file_entry("focuser", 9702).is_null());
        }
        {
            // updatedevice: the optics reach the saved entry.
            auto router = fresh_router(add_stub_telescope);
            const nlohmann::json body = {{"deviceType", "telescope"}, {"deviceNumber", 9670}, {"focalLength", 0.7}};
            EXPECT(error_number(route_request(*router, "POST", "/management/v1/updatedevice", body.dump())) == 0);
            EXPECT(std::fabs(file_entry("telescope", 9670).value("focalLength", 0.0) - 0.7) < 1e-9);
            EXPECT(registry.unregister_device(alpacacore::DeviceType::Telescope, 9670));
        }
        alpacacore::logging::set_log_sink(previous_sink);
    }

    {
        // case: updatedevice sets telescope optics in place (#2057)
        // same driver instance, same uniqueId, persisted entry updated, every refusal HTTP 200 + ErrorNumber.
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        // Vendor-free: a second Router over a one-entry file (as the #274 block does), whose catalog makes a stub.
        std::string original;
        if (std::filesystem::exists(file)) {
            std::ifstream in(file);
            original.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        }
        std::filesystem::create_directories(file.parent_path());
        {
            std::ofstream out(file, std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "stubvendor"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9650},
                                           {"siteLatitude", -33.856784},
                                           {"siteLongitude", 151.215297},
                                           {"learnSiteFromClient", false}}})
                       .dump();
        }
        alpacahttp::Router router(add_stub_telescope);
        const auto driver_before =
            alpacacore::management::DeviceRegistry::instance().get_device(alpacacore::DeviceType::Telescope, 9650);
        EXPECT(driver_before != nullptr);
        const auto post = [&](const nlohmann::json& body, const std::string& method = "POST") {
            return route_request(router, method, "/management/v1/updatedevice", body.dump());
        };
        const auto error_of = [&](const alpacahttp::Response& r) {
            const auto json = nlohmann::json::parse(r.body(), nullptr, false);
            EXPECT(!json.is_discarded() && r.status_code() == 200);
            return json.is_discarded() ? nlohmann::json() : json;
        };
        const auto get_value = [&](const std::string& member) {
            const auto json = nlohmann::json::parse(
                route_request(router, "GET", "/api/v1/telescope/9650/" + member + "?ClientID=1").body(), nullptr,
                false);
            return json.is_discarded() ? -1e9 : json.value("Value", -1e9);
        };
        const auto file_entry = [&]() {
            std::ifstream in(file);
            const auto parsed = nlohmann::json::parse(in, nullptr, false);
            if (parsed.is_array()) {
                for (const auto& entry : parsed) {
                    if (entry.value("deviceNumber", -1) == 9650) {
                        return entry;
                    }
                }
            }
            return nlohmann::json();
        };
        const std::string stored_uid_before = file_entry().value("uniqueId", "");
        const std::string uid_before = driver_before->get_unique_id();
        const nlohmann::json id = {{"deviceType", "telescope"}, {"deviceNumber", 9650}};

        auto ok = id;
        ok["apertureDiameter"] = 0.1;
        ok["focalLength"] = 0.5;
        EXPECT(error_of(post(ok)).value("ErrorNumber", -1) == 0);
        EXPECT(std::fabs(get_value("aperturediameter") - 0.1) < 1e-9);
        EXPECT(std::fabs(get_value("focallength") - 0.5) < 1e-9);
        EXPECT(std::fabs(file_entry().value("apertureDiameter", 0.0) - 0.1) < 1e-9);
        EXPECT(std::fabs(file_entry().value("focalLength", 0.0) - 0.5) < 1e-9);
        EXPECT(alpacacore::management::DeviceRegistry::instance().get_device(alpacacore::DeviceType::Telescope, 9650) ==
               driver_before);
        EXPECT(!uid_before.empty() && driver_before->get_unique_id() == uid_before &&
               file_entry().value("uniqueId", "") == stored_uid_before);
        // learnSiteFromClient=false does not stop the optics being stored.
        // PUT works too, and one key alone is enough.
        auto only_focal = id;
        only_focal["focalLength"] = 0.6;
        EXPECT(error_of(post(only_focal, "PUT")).value("ErrorNumber", -1) == 0);
        EXPECT(std::fabs(file_entry().value("focalLength", 0.0) - 0.6) < 1e-9);
        EXPECT(std::fabs(file_entry().value("apertureDiameter", 0.0) - 0.1) < 1e-9);

        // Unchanged value: no file write.
        std::filesystem::remove(file);
        EXPECT(error_of(post(only_focal)).value("ErrorNumber", -1) == 0);
        EXPECT(!std::filesystem::exists(file));

        const auto refused = [&](nlohmann::json body, const std::string& text) {
            const auto json = error_of(post(body));
            EXPECT(json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find(text) != std::string::npos);
        };
        refused(id, "Nothing to update");
        auto unknown = ok;
        unknown["siteLatitude"] = 10.0;
        refused(unknown, "Allowed: deviceType, deviceNumber, apertureDiameter, focalLength");
        auto not_scope = ok;
        not_scope["deviceType"] = "focuser";
        refused(not_scope, "telescope");
        auto missing_number = ok;
        missing_number["deviceNumber"] = 9651;
        refused(missing_number, "Device not found");
        auto negative = id;
        negative["focalLength"] = -1.0;
        refused(negative, "finite and >= 0");
        auto wrong_type = id;
        wrong_type["apertureDiameter"] = "0.1";
        refused(wrong_type, "must be a number");
        EXPECT(error_of(route_request(router, "POST", "/management/v1/updatedevice",
                                      R"({"deviceType":"telescope","deviceNumber":9650,"focalLength":1e999})"))
                   .value("ErrorNumber", 0) != 0);
        // A deviceNumber that overflows int must not wrap onto 9650 (4294976946 = 2^32 + 9650).
        EXPECT(error_of(route_request(router, "POST", "/management/v1/updatedevice",
                                      R"({"deviceType":"telescope","deviceNumber":4294976946,"focalLength":0.9})"))
                   .value("ErrorNumber", 0) != 0);
        EXPECT(std::fabs(get_value("focallength") - 0.6) < 1e-9);

        // Wrong verb: 405 with Allow.
        const auto get = route_request(router, "GET", "/management/v1/updatedevice");
        EXPECT(get.status_code() == 405 && get.get_header("Allow") == "POST, PUT");

        // Cross-origin: refused, nothing changed.
        {
            const std::string body = ok.dump();
            std::ostringstream raw;
            raw << "POST /management/v1/updatedevice HTTP/1.1\r\nHost: localhost\r\nOrigin: http://evil.example\r\n"
                << "Content-Type: application/json\r\nContent-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            EXPECT(router.route(request, 1).status_code() == 403);
            EXPECT(std::fabs(get_value("focallength") - 0.6) < 1e-9);
        }
        alpacacore::management::DeviceRegistry::instance().unregister_device(alpacacore::DeviceType::Telescope, 9650);
        std::ofstream restore(file, std::ios::trunc);
        restore << (original.empty() ? std::string("[]") : original);
    }
}
