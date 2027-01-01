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

void run_config_roundtrip_table(alpacahttp::Router& router) {
    // =====================================================================
    // Issue open-astro/AlpacaBridge#647: every (vendor, deviceType) pair the
    // registration chain accepts is round-tripped from BOTH config sources.
    //   * API:       POST configuredevice -> ConfigSource::Api (roundtrip_config
    //                above; it never reaches the persisted path).
    //   * Persisted: the same config written to registered_devices.json and
    //                loaded by a new Router -> ConfigSource::Persisted.
    // Every field configureddevices shows must equal the expected object, and
    // no extra key may appear. Device numbers 97xx (assigned in order below).
    //
    // Since #659 no "auto", empty-connectionType or by-index arm touches
    // hardware while the driver is constructed: the auto paths of the
    // ioptron, synscan, skywatcher, onstep and celestron mounts, the ioptron
    // network auto-scan, the by-index paths of the ioptron, gemini, qhy and
    // astroasis focusers and of the qhy cfw3 wheel all hand the driver a
    // connect-time resolver, so they register with nothing attached and are
    // round-tripped below as "auto" variants. That is also the router-level
    // regression check for the #659 symptom ("(failed to load)" at start-up):
    // a factory that scans at construction again throws out of
    // register_device_from_config() here. The scan itself still runs only
    // inside Connected=true, which nothing in this test issues.
    // =====================================================================
    {
        struct RoundtripCase {
            std::string label;
            std::string alpaca_type;
            nlohmann::json posted;
            nlohmann::json expected;
        };
        std::vector<RoundtripCase> cases;
        int next_number = 9700;
        // `posted` and `expected` hold everything except the three identity
        // keys, which sanitize_device_config always copies (vendor, deviceType,
        // deviceNumber) and which are added to both here.
        const auto add = [&](const std::string& vendor, const std::string& device_type, const std::string& alpaca_type,
                             const std::string& variant, const char* posted_json, const char* expected_json) {
            const nlohmann::json identity = {
                {"vendor", vendor}, {"deviceType", device_type}, {"deviceNumber", ++next_number}};
            RoundtripCase c;
            c.label = vendor + "/" + device_type + (variant.empty() ? "" : " " + variant);
            c.alpaca_type = alpaca_type;
            c.posted = nlohmann::json::parse(posted_json);
            c.expected = nlohmann::json::parse(expected_json);
            c.posted.update(identity);
            c.expected.update(identity);
            cases.push_back(std::move(c));
        };
        // Vendor-agnostic tail that sanitize_device_config copies for every vendor.
        const char* const kTail =
            R"("responseTimeoutMs":4000,"apertureDiameter":0.2,"focalLength":1.0,"siteLatitude":51.477833,)"
            R"("siteLongitude":-0.0015,"siteElevation":42.0,"learnSiteFromClient":true,"syncTimeOnConnect":false)";
        const auto with_tail = [&](const std::string& base) {
            return std::string("{") + base + (base.empty() ? "" : ",") + kTail + "}";
        };

#ifdef ALPACACORE_ENABLE_ZWO
        add("zwo", "camera", "Camera", "", R"({"cameraIndex":1,"cameraId":7})", R"({"cameraIndex":1,"cameraId":7})");
        add("zwo", "filterwheel", "FilterWheel", "",
            R"({"filterwheelIndex":1,"filterwheelId":5,"filterNames":["L","R","G","B","Ha"]})",
            R"({"filterwheelIndex":1,"filterwheelId":5,"filterNames":["L","R","G","B","Ha"]})");
        add("zwo", "focuser", "Focuser", "", R"({"focuserIndex":1,"focuserId":3})",
            R"({"focuserIndex":1,"focuserId":3})");
        // open-astro#1152: maxStep survives the save; left out it stays absent (no default is filled in).
        add("zwo", "focuser", "Focuser", "maxStep", R"({"focuserIndex":1,"maxStep":40000})",
            R"({"focuserIndex":1,"maxStep":40000})");
        add("zwo", "rotator", "Rotator", "", R"({"rotatorIndex":1,"rotatorId":2})",
            R"({"rotatorIndex":1,"rotatorId":2})");
        add("zwo", "switch", "Switch", "dewheater", R"({"switchType":"dewheater","cameraIndex":1,"cameraId":4})",
            R"({"switchType":"dewheater","cameraIndex":1,"cameraId":4})");
        // Auto (-1) and a camera bound by serial, as the camera picker saves them.
        add("zwo", "switch", "Switch", "dewheater auto", R"({"switchType":"dewheater","cameraIndex":-1})",
            R"({"switchType":"dewheater","cameraIndex":-1})");
        add("zwo", "switch", "Switch", "dewheater serial",
            R"({"switchType":"dewheater","cameraIndex":1,"serialNumber":"2e18870f28000900"})",
            R"({"switchType":"dewheater","cameraIndex":1,"serialNumber":"2e18870f28000900"})");
        // Declared fields survive whatever the switchType (ADR 0004).
        add("zwo", "switch", "Switch", "asiair",
            R"({"switchType":"asiair","gpioChip":"/dev/gpiochip0","devicePath":"/dev/x","pwmFrequencyHz":200,)"
            R"("ports":[{"gpio":12,"name":"Mount","pwm":false},{"gpio":13,"name":"Dew","pwm":true}]})",
            R"({"switchType":"asiair","gpioChip":"/dev/gpiochip0","devicePath":"/dev/x","pwmFrequencyHz":200,)"
            R"("ports":[{"gpio":12,"name":"Mount","pwm":false},{"gpio":13,"name":"Dew","pwm":true}]})");
        add("zwo", "switch", "Switch", "asiair-plus-picm4",
            R"({"switchType":"asiair-plus-picm4","gpioChip":"/dev/gpiochip0","devicePath":"/dev/x","pwmFrequencyHz":200,)"
            R"("ports":[{"gpio":12,"name":"Mount","pwm":false}]})",
            R"({"switchType":"asiair-plus-picm4","gpioChip":"/dev/gpiochip0","devicePath":"/dev/x","pwmFrequencyHz":200,)"
            R"("ports":[{"gpio":12,"name":"Mount","pwm":false}]})");
        add("zwo", "switch", "Switch", "asiair-plus-rk3568",
            R"({"switchType":"asiair-plus-rk3568","gpioChip":"/dev/gpiochip0","devicePath":"/dev/pwm-gpio-misc",)"
            R"("pwmFrequencyHz":50,"ports":[{"name":"DC1","pwm":true}]})",
            R"({"switchType":"asiair-plus-rk3568","gpioChip":"/dev/gpiochip0","devicePath":"/dev/pwm-gpio-misc",)"
            R"("pwmFrequencyHz":50,)"
            R"("ports":[{"name":"DC1","pwm":true}]})");
        // zwo / telescope had no round-trip case at all before #647.
        add("zwo", "telescope", "Telescope", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB1","baudRate":9600,"host":"h","tcpPort":1,"cameraIndex":9})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB1","baudRate":9600,"host":"h","tcpPort":1})");
        add("zwo", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.4.1","tcpPort":4030,"portPath":"/dev/x","baudRate":9600})",
            R"({"connectionType":"network","host":"192.168.4.1","tcpPort":4030,"portPath":"/dev/x","baudRate":9600})");
        add("zwo", "telescope", "Telescope", "auto", R"({"connectionType":"auto","portPath":"/dev/x"})",
            R"({"connectionType":"auto","portPath":"/dev/x"})");
#endif

#ifdef ALPACACORE_ENABLE_QHY
        add("qhy", "camera", "Camera", "", R"({"cameraIndex":1,"cameraId":"QHY-TEST-1","bogusKey":1})",
            R"({"cameraIndex":1,"cameraId":"QHY-TEST-1"})");
        add("qhy", "focuser", "Focuser", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM3","focuserIndex":1,"maxStep":30000,"reverse":true,)"
            R"("speed":4,"holdForce":true,"holdIhold":6,"holdIrun":12,"temperatureSource":"chip","cameraIndex":7})",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM3","focuserIndex":1,"maxStep":30000,"reverse":true,)"
            R"("speed":4,"holdForce":true,"holdIhold":6,"holdIrun":12,"temperatureSource":"chip"})");
        add("qhy", "focuser", "Focuser", "auto", R"({"connectionType":"auto","focuserIndex":1})",
            R"({"connectionType":"auto","focuserIndex":1})");  // #659
        add("qhy", "filterwheel", "FilterWheel", "integrated",
            R"({"wheelType":"integrated","cameraIndex":3,"cameraId":"QHY-CFW-1","filterNames":["L","R"],)"
            R"("connectionType":"serial","portPath":"/dev/x","filterwheelIndex":4})",
            R"({"wheelType":"integrated","cameraIndex":3,"cameraId":"QHY-CFW-1","filterNames":["L","R"],)"
            R"("connectionType":"serial","portPath":"/dev/x","filterwheelIndex":4})");
        add("qhy", "filterwheel", "FilterWheel", "cfw3-usb",
            R"({"wheelType":"cfw3-usb","connectionType":"serial","portPath":"/dev/ttyUSB7","filterwheelIndex":1,)"
            R"("filterNames":["L","R","G"],"cameraIndex":3,"cameraId":"x"})",
            R"({"wheelType":"cfw3-usb","connectionType":"serial","portPath":"/dev/ttyUSB7","filterwheelIndex":1,)"
            R"("filterNames":["L","R","G"],"cameraIndex":3,"cameraId":"x"})");
        add("qhy", "filterwheel", "FilterWheel", "cfw3-usb auto",
            R"({"wheelType":"cfw3-usb","connectionType":"auto","filterwheelIndex":1,"filterNames":["L","R","G"]})",
            R"({"wheelType":"cfw3-usb","connectionType":"auto","filterwheelIndex":1,"filterNames":["L","R","G"]})");  // #659
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
        add("svbony", "camera", "Camera", "",
            R"({"cameraIndex":2,"serialNumber":"SV-17","cameraName":"SV905C2","cameraId":"x"})",
            R"({"cameraIndex":2,"serialNumber":"SV-17","cameraName":"SV905C2"})");
#endif
#ifdef ALPACACORE_ENABLE_GPHOTO
        add("gphoto", "camera", "Camera", "", R"({"cameraIndex":1,"cameraId":"x"})", R"({"cameraIndex":1})");
        add("gphoto", "camera", "Camera", "MLU and LENR",
            R"({"cameraIndex":1,"mirrorLockupSettleMs":3500,"longExposureNR":"on","bogusKey":1})",
            R"({"cameraIndex":1,"mirrorLockupSettleMs":3500,"longExposureNR":"on"})");
#endif

#ifdef ALPACACORE_ENABLE_TOUPTEK
        // touptek camera, focuser and filterwheel had no roundtrip_config() case before #647.
        // The catalog sanitize keeps the declared fields of each type (ADR 0004): the camera no longer
        // keeps the focuser keys and the focuser no longer keeps cameraIndex.
        add("touptek", "camera", "Camera", "",
            R"({"cameraIndex":1,"serialNumber":"TP2305","cameraName":"ATR2600M","focuserIndex":5,"focuserId":"z"})",
            R"({"cameraIndex":1,"serialNumber":"TP2305","cameraName":"ATR2600M"})");
        add("touptek", "focuser", "Focuser", "", R"({"focuserIndex":2,"focuserId":"AAF-1","cameraIndex":3})",
            R"({"focuserIndex":2,"focuserId":"AAF-1"})");
        add("touptek", "filterwheel", "FilterWheel", "",
            R"({"filterwheelIndex":1,"filterwheelId":"AFW-1","filterNames":["L","R","G","B","Ha"],"cameraIndex":3})",
            R"({"filterwheelIndex":1,"filterwheelId":"AFW-1","filterNames":["L","R","G","B","Ha"]})");
        add("touptek", "switch", "Switch", "thermal",
            R"({"switchType":"thermal","cameraIndex":2,"serialNumber":"TP2305","gpioChip":"/dev/x"})",
            R"({"switchType":"thermal","cameraIndex":2,"serialNumber":"TP2305","gpioChip":"/dev/x"})");
        add("touptek", "switch", "Switch", "thermal auto", R"({"switchType":"thermal","cameraIndex":-1})",
            R"({"switchType":"thermal","cameraIndex":-1})");
#ifdef ALPACACORE_TOUPTEK_STELLAVITA
        add("touptek", "switch", "Switch", "stellavita",
            R"({"switchType":"stellavita","gpioChip":"/dev/gpiochip0","pwmFrequencyHz":100,"cameraIndex":2,)"
            R"("ports":[{"name":"Flat Panel","pwm":true},{"name":"Camera","pwm":false}]})",
            R"({"switchType":"stellavita","gpioChip":"/dev/gpiochip0","pwmFrequencyHz":100,"cameraIndex":2,)"
            R"("ports":[{"name":"Flat Panel","pwm":true},{"name":"Camera","pwm":false}]})");
#endif
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
        add("playerone", "camera", "Camera", "", R"({"cameraIndex":3,"filterwheelIndex":2})", R"({"cameraIndex":3})");
        add("playerone", "filterwheel", "FilterWheel", "",
            R"({"filterwheelIndex":1,"filterNames":["L","R","G"],"cameraIndex":3})",
            R"({"filterwheelIndex":1,"filterNames":["L","R","G"]})");
        // playerone switch (the thermal dew heater/fan) had no roundtrip_config() case before #647.
        add("playerone", "switch", "Switch", "", R"({"cameraIndex":2,"switchType":"x"})", R"({"cameraIndex":2})");
        add("playerone", "switch", "Switch", "auto + serial", R"({"cameraIndex":-1,"serialNumber":"POA0123456"})",
            R"({"cameraIndex":-1,"serialNumber":"POA0123456"})");
        // iOptron iCAM is a rebadged Player One camera, routed to that SDK.
        add("ioptron", "camera", "Camera", "", R"({"cameraIndex":2,"connectionType":"serial"})",
            R"({"cameraIndex":2})");
#endif

#ifdef ALPACACORE_ENABLE_IOPTRON
#ifdef ALPACACORE_IOPTRON_POWERBOX
        // ioptron switch (iMate PowerBox) had no roundtrip_config() case before #647.
        add("ioptron", "switch", "Switch", "",
            R"({"gpioChip":"/dev/gpiochip0","pwmFrequencyHz":100,"ports":[{"name":"P1","pwm":true}],"cameraIndex":1})",
            R"({"gpioChip":"/dev/gpiochip0","pwmFrequencyHz":100,"ports":[{"name":"P1","pwm":true}]})");
#endif
        add("ioptron", "telescope", "Telescope", "serial + tail",
            with_tail(
                R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":115200,"mountIndex":1,"host":"h")")
                .c_str(),
            with_tail(
                R"("connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":115200,"mountIndex":1,"host":"h")")
                .c_str());
        // The catalog sanitize keeps every declared field whatever the connection type (ADR 0004).
        add("ioptron", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.1.9","tcpPort":4030,"mountIndex":2,"portPath":"/dev/x"})",
            R"({"connectionType":"network","host":"192.168.1.9","tcpPort":4030,"mountIndex":2,"portPath":"/dev/x"})");
        // #659: the auto arms construct without a scan, so they register here.
        add("ioptron", "telescope", "Telescope", "auto", R"({"connectionType":"auto","mountIndex":1})",
            R"({"connectionType":"auto","mountIndex":1})");
        add("ioptron", "telescope", "Telescope", "network auto-scan",
            R"({"connectionType":"network","tcpPort":4030,"mountIndex":1})",
            R"({"connectionType":"network","tcpPort":4030,"mountIndex":1})");
        add("ioptron", "focuser", "Focuser", "auto", R"({"connectionType":"auto","focuserIndex":1,"model":"ieaf"})",
            R"({"connectionType":"auto","focuserIndex":1,"model":"ieaf"})");
        add("ioptron", "focuser", "Focuser", "",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB7","focuserIndex":2,"model":"iafs2","baudRate":9})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB7","focuserIndex":2,"model":"iafs2"})");
        add("ioptron", "filterwheel", "FilterWheel", "",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","filterwheelIndex":1,"model":"iefw18",)"
            R"("filterNames":["L","R","G","B","Ha"],"baudRate":9})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","filterwheelIndex":1,"model":"iefw18",)"
            R"("filterNames":["L","R","G","B","Ha"]})");
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
        add("synscan", "telescope", "Telescope", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB5","baudRate":9600,"synscanVersion":"v4","mountIndex":2,"host":"h"})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB5","baudRate":9600,"synscanVersion":"v4","mountIndex":2,"host":"h"})");
        add("synscan", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.1.5","tcpPort":11880,"synscanVersion":"v3","portPath":"/dev/x"})",
            R"({"connectionType":"network","host":"192.168.1.5","tcpPort":11880,"synscanVersion":"v3","portPath":"/dev/x"})");
        add("synscan", "telescope", "Telescope", "auto",
            R"({"connectionType":"auto","synscanVersion":"v4","mountIndex":1})",
            R"({"connectionType":"auto","synscanVersion":"v4","mountIndex":1})");  // #659
        // #860: a known alignmentMode survives; an unknown string or a non-string drops.
        add("synscan", "telescope", "Telescope", "alignmentMode equatorial",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"equatorial"})",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"equatorial"})");
        add("synscan", "telescope", "Telescope", "alignmentMode altaz",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"altaz"})",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"altaz"})");
        add("synscan", "telescope", "Telescope", "alignmentMode unknown",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"wedge"})",
            R"({"connectionType":"auto","mountIndex":1})");
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
        // Site coordinates are mandatory for this vendor from the API (#274).
        // open-astro#744 rule 8: the catalog's sanitize keeps every declared
        // non-secret field whatever the connection type (ADR 0004; only the UI
        // honours applies_when), so a serial config now keeps host/udpPort
        // and a network config keeps portPath. tcpPort is not a Sky-Watcher
        // field and still drops.
        add("skywatcher", "telescope", "Telescope", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":9600,"siteLatitude":51.477833,)"
            R"("siteLongitude":-0.0015,"siteElevation":42.0,"mountIndex":1,"host":"h","udpPort":1})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB6","baudRate":9600,"siteLatitude":51.477833,)"
            R"("siteLongitude":-0.0015,"siteElevation":42.0,"mountIndex":1,"host":"h","udpPort":1})");
        add("skywatcher", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.4.1","udpPort":11880,"siteLatitude":-33.87,)"
            R"("siteLongitude":151.21,"portPath":"/dev/x","tcpPort":1})",
            R"({"connectionType":"network","host":"192.168.4.1","udpPort":11880,"siteLatitude":-33.87,)"
            R"("siteLongitude":151.21,"portPath":"/dev/x"})");
        add("skywatcher", "telescope", "Telescope", "auto",
            R"({"connectionType":"auto","mountIndex":1,"siteLatitude":51.477833,"siteLongitude":-0.0015})",
            R"({"connectionType":"auto","mountIndex":1,"siteLatitude":51.477833,"siteLongitude":-0.0015})");  // #659
#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
        // #2220: host and tcpPort are declared, so a serial entry keeps them too (ADR 0004); an undeclared
        // key (udpPort) still drops.
        add("onstep", "telescope", "Telescope", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM0","baudRate":9600,"mountIndex":1,"host":"h","udpPort":1})",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM0","baudRate":9600,"mountIndex":1,"host":"h"})");
        add("onstep", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.0.1","tcpPort":9998})",
            R"({"connectionType":"network","host":"192.168.0.1","tcpPort":9998})");
        add("onstep", "telescope", "Telescope", "auto", R"({"connectionType":"auto","mountIndex":1})",
            R"({"connectionType":"auto","mountIndex":1})");  // #659
#endif

#ifdef ALPACACORE_ENABLE_CELESTRON
        // celestron / telescope had no roundtrip_config() case before #647. It is a
        // catalog vendor since the Celestron slice: sanitize keeps every declared
        // field whatever the connection type (ADR 0004), so the unused endpoint survives.
        add("celestron", "telescope", "Telescope", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB4","baudRate":9600,"mountIndex":1,"host":"h"})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB4","baudRate":9600,"mountIndex":1,"host":"h"})");
        add("celestron", "telescope", "Telescope", "network",
            R"({"connectionType":"network","host":"192.168.1.7","tcpPort":2000,"mountIndex":2,"portPath":"/dev/x"})",
            R"({"connectionType":"network","host":"192.168.1.7","tcpPort":2000,"mountIndex":2,"portPath":"/dev/x"})");
        add("celestron", "telescope", "Telescope", "auto", R"({"connectionType":"auto","mountIndex":1})",
            R"({"connectionType":"auto","mountIndex":1})");  // #659
        add("celestron", "telescope", "Telescope", "cgx-aux direct USB",
            R"({"protocol":"cgx-aux","connectionType":"serial","portPath":"/dev/ttyUSB-cgx",)"
            R"("siteLatitude":-33.87,"siteLongitude":151.21,"siteElevation":0.0,)"
            R"("apertureDiameter":0.2,"focalLength":1.0})",
            R"({"protocol":"cgx-aux","connectionType":"serial","portPath":"/dev/ttyUSB-cgx",)"
            R"("siteLatitude":-33.87,"siteLongitude":151.21,"siteElevation":0.0,)"
            R"("apertureDiameter":0.2,"focalLength":1.0})");
        // The CGX over the SkyPortal WiFi adapter: the host and TCP port, and the USB port path it keeps unused.
        add("celestron", "telescope", "Telescope", "cgx-aux SkyPortal WiFi",
            R"({"protocol":"cgx-aux","connectionType":"network","host":"1.2.3.4","tcpPort":2000,)"
            R"("portPath":"/dev/ttyUSB-cgx","siteLatitude":45.5,"siteLongitude":-75.25,"siteElevation":80.0})",
            R"({"protocol":"cgx-aux","connectionType":"network","host":"1.2.3.4","tcpPort":2000,)"
            R"("portPath":"/dev/ttyUSB-cgx","siteLatitude":45.5,"siteLongitude":-75.25,"siteElevation":80.0})");
        // #860: a known alignmentMode survives; an unknown string or a non-string drops.
        add("celestron", "telescope", "Telescope", "alignmentMode auto",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"auto"})",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"auto"})");
        add("celestron", "telescope", "Telescope", "alignmentMode equatorial",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"equatorial"})",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":"equatorial"})");
        add("celestron", "telescope", "Telescope", "alignmentMode non-string",
            R"({"connectionType":"auto","mountIndex":1,"alignmentMode":2})",
            R"({"connectionType":"auto","mountIndex":1})");
        // Focus motor on its own USB port (issue #896): portPath is its only field.
        add("celestron", "focuser", "Focuser", "",
            R"({"portPath":"/dev/ttyUSB-focus","baudRate":9600,"connectionType":"serial"})",
            R"({"portPath":"/dev/ttyUSB-focus"})");
        // Smart DewHeater Controller: auto-detect by default, or a named port; it has no baud rate.
        add("celestron", "switch", "Switch", "auto", R"({"connectionType":"auto"})", R"({"connectionType":"auto"})");
        add("celestron", "switch", "Switch", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM-dew","baudRate":115200})",
            R"({"connectionType":"serial","portPath":"/dev/ttyACM-dew"})");
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
        {
            // case: rainbowastro telescope config round-trips
            // Every declared field of a network entry survives the sanitizer, the unused serial and auto ones included
            // (ADR 0004): the model, the site elevation, the host-side park position, the optics and the motion limits.
            const auto cfg = roundtrip_config(router,
                                              {{"vendor", "rainbowastro"},
                                               {"deviceType", "telescope"},
                                               {"deviceNumber", 9741},
                                               {"connectionType", "network"},
                                               {"host", "192.168.5.1"},
                                               {"tcpPort", 7101},
                                               {"portPath", "/dev/ttyUSB2"},
                                               {"mountIndex", 1},
                                               {"model", "MC700GE"},
                                               {"siteElevation", 1234.5},
                                               {"parkAltitude", 12.5},
                                               {"parkAzimuth", 180.0},
                                               {"apertureDiameter", 0.13},
                                               {"focalLength", 0.91},
                                               {"moveAxisTimeLimitSeconds", 45},
                                               {"maxSyncOffsetDegrees", 7.5}},
                                              "Telescope", 9741);
            EXPECT(cfg.is_object() && !cfg.empty());
            EXPECT(cfg.value("vendor", "") == "rainbowastro");
            EXPECT(cfg.value("connectionType", "") == "network");
            EXPECT(cfg.value("host", "") == "192.168.5.1");
            EXPECT(cfg.value("tcpPort", -1) == 7101);
            EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB2");
            EXPECT(cfg.value("mountIndex", -1) == 1);
            // The exact name, never a prefix match: MC700GE stays MC700GE, not MC700GEII.
            EXPECT(cfg.value("model", "") == "MC700GE");
            EXPECT(cfg.value("siteElevation", -1.0) == 1234.5);
            EXPECT(cfg.value("parkAltitude", -1.0) == 12.5);
            EXPECT(cfg.value("parkAzimuth", -1.0) == 180.0);
            EXPECT(cfg.value("apertureDiameter", -1.0) == 0.13);
            EXPECT(cfg.value("focalLength", -1.0) == 0.91);
            EXPECT(cfg.value("moveAxisTimeLimitSeconds", -1) == 45);
            EXPECT(cfg.value("maxSyncOffsetDegrees", -1.0) == 7.5);
            remove_device(router, "rainbowastro", "telescope", 9741);
        }
        {
            // case: rainbowastro telescope refuses a model it does not know
            // The catalog's per-field rule compares whole names, so a prefix or a different case is refused from the
            // API.
            const auto response =
                route_request(router, "POST", "/management/v1/configuredevice",
                              R"({"vendor":"rainbowastro","deviceType":"telescope","deviceNumber":9742,)"
                              R"("connectionType":"auto","model":"MC700"})");
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find("model") != std::string::npos);
        }
        {
            // case: rainbowastro telescope refuses a site elevation out of range
            // Falsified by: rainbowastro_fields.h kRainbowAstroSiteElevation dropping its .max (the entry would save,
            // and the driver would read the value as unset with no warning).
            const auto response =
                route_request(router, "POST", "/management/v1/configuredevice",
                              R"({"vendor":"rainbowastro","deviceType":"telescope","deviceNumber":9744,)"
                              R"("connectionType":"auto","siteElevation":10001})");
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find("siteElevation is out of range (min -300) (max 10000)") !=
                   std::string::npos);
        }
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
        add("bisque", "telescope", "Telescope", "", R"({"host":"skyx.test","tcpPort":3041,"connectionType":"serial"})",
            R"({"host":"skyx.test","tcpPort":3041})");
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
        // The catalog sanitize keeps the declared fields of each type (ADR 0004): the focuser and the
        // switch no longer keep each other's index keys, and a declared portPath/baudRate survives
        // connectionType "auto".
        add("gemini", "focuser", "Focuser", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB7","baudRate":19200,"focuserIndex":1,"panelIndex":2})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB7","baudRate":19200,"focuserIndex":1})");
        add("gemini", "focuser", "Focuser", "auto", R"({"connectionType":"auto","focuserIndex":1})",
            R"({"connectionType":"auto","focuserIndex":1})");  // #659
        add("gemini", "covercalibrator", "CoverCalibrator", "lite",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","baudRate":19200,"panelIndex":2})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","baudRate":19200,"panelIndex":2})");
        add("gemini", "covercalibrator", "CoverCalibrator", "v2",
            R"({"flatPanelModel":"v2","connectionType":"serial","portPath":"/dev/ttyUSB9","baudRate":19200,"panelIndex":3})",
            R"({"flatPanelModel":"v2","connectionType":"serial","portPath":"/dev/ttyUSB9","baudRate":19200,"panelIndex":3})");
        add("gemini", "covercalibrator", "CoverCalibrator", "pro",
            R"({"flatPanelModel":"pro","connectionType":"auto","panelIndex":1,"portPath":"/dev/x","baudRate":9})",
            R"({"flatPanelModel":"pro","connectionType":"auto","panelIndex":1,"portPath":"/dev/x","baudRate":9})");
        add("gemini", "switch", "Switch", "pdh-adv3 auto",
            R"({"switchType":"pdh-adv3","connectionType":"auto","hubIndex":1,"focuserIndex":4})",
            R"({"switchType":"pdh-adv3","connectionType":"auto","hubIndex":1})");
        add("gemini", "switch", "Switch", "pdh-adv3 serial",
            R"({"switchType":"pdh-adv3","connectionType":"serial","portPath":"/dev/ttyUSB3","baudRate":19200,"hubIndex":1})",
            R"({"switchType":"pdh-adv3","connectionType":"serial","portPath":"/dev/ttyUSB3","baudRate":19200,"hubIndex":1})");
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
        add("altair", "camera", "Camera", "", R"({"cameraIndex":3,"serialNumber":"AL2305"})",
            R"({"cameraIndex":3,"serialNumber":"AL2305"})");
#endif

#ifdef ALPACACORE_ENABLE_ASTROASIS
        add("astroasis", "focuser", "Focuser", "hidPath", R"({"hidPath":"/dev/hidraw3","focuserIndex":2})",
            R"({"hidPath":"/dev/hidraw3","focuserIndex":2})");
        add("astroasis", "focuser", "Focuser", "focuserIndex", R"({"focuserIndex":1})",
            R"({"focuserIndex":1})");  // #659
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        // wandererastro covercalibrator and filterwheel had no roundtrip_config() case before #647.
        add("wandererastro", "covercalibrator", "CoverCalibrator", "auto",
            R"({"connectionType":"auto","coverIndex":1,"portPath":"/dev/x"})",
            R"({"connectionType":"auto","coverIndex":1,"portPath":"/dev/x"})");  // declared fields survive (ADR 0004)
        add("wandererastro", "covercalibrator", "CoverCalibrator", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB1","baudRate":19200,"coverIndex":1})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB1","baudRate":19200,"coverIndex":1})");
        add("wandererastro", "rotator", "Rotator", "auto", R"({"connectionType":"auto","rotatorIndex":1})",
            R"({"connectionType":"auto","rotatorIndex":1})");
        add("wandererastro", "rotator", "Rotator", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB2","baudRate":19200,"rotatorIndex":1})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB2","baudRate":19200,"rotatorIndex":1})");
        add("wandererastro", "filterwheel", "FilterWheel", "auto",
            R"({"connectionType":"auto","wandererFilterwheelIndex":1,"filterNames":["L","R","G","B","Ha","OIII","SII","Dark"],"filterwheelIndex":5})",
            R"({"connectionType":"auto","wandererFilterwheelIndex":1,"filterNames":["L","R","G","B","Ha","OIII","SII","Dark"]})");
        add("wandererastro", "filterwheel", "FilterWheel", "serial",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB3","baudRate":19200,"filterNames":["L","R","G","B","Ha","OIII","SII","Dark"]})",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB3","baudRate":19200,"filterNames":["L","R","G","B","Ha","OIII","SII","Dark"]})");
        add("wandererastro", "switch", "Switch", "auto",
            R"({"switchType":"wandererbox-pro-v3","connectionType":"auto","boxIndex":1})",
            R"({"switchType":"wandererbox-pro-v3","connectionType":"auto","boxIndex":1})");
        add("wandererastro", "switch", "Switch", "serial",
            R"({"switchType":"wandererbox-pro-v3","connectionType":"serial","portPath":"/dev/ttyUSB4","baudRate":19200})",
            R"({"switchType":"wandererbox-pro-v3","connectionType":"serial","portPath":"/dev/ttyUSB4","baudRate":19200})");
#endif

#ifdef ALPACACORE_ENABLE_WEEWX
        add("weewx", "observingconditions", "ObservingConditions", "",
            R"({"weewxUrl":"http://weewx.test:8998/current.json","pollIntervalSeconds":300,"timeoutMs":2500,"cameraIndex":1})",
            R"({"weewxUrl":"http://weewx.test:8998/current.json","pollIntervalSeconds":300,"timeoutMs":2500})");
#endif

        for (const auto& c : cases) {
            const int number = c.posted.value("deviceNumber", -1);
            const std::string vendor = c.posted.value("vendor", "");
            const std::string device_type = c.posted.value("deviceType", "");

            auto api = api_attempt(router, c.posted, c.alpaca_type);
            if (!api.ok || api.config != c.expected) {
                std::cerr << "#647 API round trip differs for " << c.label << "\n  error:    " << api.message
                          << "\n  expected: " << c.expected.dump() << "\n  actual:   " << api.config.dump() << "\n";
            }
            EXPECT(api.ok);
            EXPECT(api.config == c.expected);
            remove_device(router, vendor, device_type, number);

            auto persisted = persisted_attempt(c.posted, c.alpaca_type);
            if (!persisted.listed || persisted.config != c.expected || !persisted.warnings.empty()) {
                std::cerr << "#647 persisted round trip differs for " << c.label << "\n  listed:   " << persisted.listed
                          << "\n  expected: " << c.expected.dump() << "\n  actual:   " << persisted.config.dump()
                          << "\n";
                for (const auto& w : persisted.warnings) {
                    std::cerr << "  WARN: " << w << "\n";
                }
            }
            EXPECT(persisted.listed);
            EXPECT(persisted.config == c.expected);
            // A valid saved config loads without a single WARN.
            EXPECT(persisted.warnings.empty());
        }
        // -----------------------------------------------------------------
        // Pinned behaviour: the two config sources DELIBERATELY differ on
        // invalid input (#380, generalising #353): the API rejects, a saved
        // config is registered anyway so it stays listed and editable in the
        // web UI. And the current, inconsistent behaviour behind
        // open-astro/AlpacaBridge#508, pinned AS IT IS TODAY. Each #508 case
        // below is commented with the item it pins and is expected to flip,
        // deliberately, when that item's fix lands. (Item 3, an empty
        // connectionType, is resolved: it is "auto" for every mount.)
        // -----------------------------------------------------------------
        struct Pin {
            std::string label;
            std::string alpaca_type;
            nlohmann::json posted;
            std::string api_error;  // empty: the API registers it
            nlohmann::json api_config;
            bool persisted_listed = false;
            nlohmann::json persisted_config;
            std::vector<std::string> warn;     // each must appear in some WARN of the load
            std::vector<std::string> no_warn;  // none may appear in any WARN of the load
        };
        std::vector<Pin> pins;
        const auto obj = [](std::initializer_list<std::string> parts) {
            std::string body;
            for (const auto& part : parts) {
                if (!part.empty()) {
                    body += (body.empty() ? "" : ",") + part;
                }
            }
            return "{" + body + "}";
        };
        const auto pin = [&](const std::string& label, const std::string& vendor, const std::string& device_type,
                             const std::string& alpaca_type, const std::string& posted_json,
                             const std::string& api_error, const std::string& api_config_json, bool persisted_listed,
                             const std::string& persisted_config_json, std::vector<std::string> warn,
                             std::vector<std::string> no_warn) {
            const nlohmann::json identity = {
                {"vendor", vendor}, {"deviceType", device_type}, {"deviceNumber", ++next_number}};
            Pin p;
            p.label = vendor + "/" + device_type + " " + label;
            p.alpaca_type = alpaca_type;
            p.posted = nlohmann::json::parse(posted_json);
            p.posted.update(identity);
            p.api_error = api_error;
            p.api_config = nlohmann::json::parse(api_config_json);
            p.api_config.update(identity);
            p.persisted_listed = persisted_listed;
            p.persisted_config = nlohmann::json::parse(persisted_config_json);
            p.persisted_config.update(identity);
            p.warn = std::move(warn);
            p.no_warn = std::move(no_warn);
            pins.push_back(std::move(p));
        };

        struct Mount {
            const char* vendor;
            const char* bad_type_message;  // the arm's own literal, they differ
            const char* site;              // mandatory from the API for this vendor (#274)
        };
        std::vector<Mount> mounts;
        const char* const kSite = R"("siteLatitude":51.477833,"siteLongitude":-0.0015)";
        const char* const kAutoOrSerialOrNetwork = "Invalid connection type. Use 'auto', 'serial', or 'network'";
#ifdef ALPACACORE_ENABLE_IOPTRON
        mounts.push_back({"ioptron", kAutoOrSerialOrNetwork, ""});
#endif
#ifdef ALPACACORE_ENABLE_SYNSCAN
        mounts.push_back({"synscan", kAutoOrSerialOrNetwork, ""});
#endif
#ifdef ALPACACORE_ENABLE_SKYWATCHER
        mounts.push_back({"skywatcher", kAutoOrSerialOrNetwork, kSite});
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
        mounts.push_back({"celestron", kAutoOrSerialOrNetwork, ""});
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        mounts.push_back({"onstep", kAutoOrSerialOrNetwork, ""});
#endif
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
        mounts.push_back({"rainbowastro", kAutoOrSerialOrNetwork, ""});
#endif
#ifdef ALPACACORE_ENABLE_ZWO
        mounts.push_back({"zwo", "Invalid connection type. Use 'serial', 'network', or 'auto'", ""});
#endif
        for (const auto& m : mounts) {
            const std::string site = m.site;
            const std::string vendor = m.vendor;
            const std::string warned_serial = "treating it as \"serial\"";

            // #380 / #353: an unrecognised connectionType. The API rejects with
            // the arm's own message. A saved one is normalised to "serial" IN
            // MEMORY (the WARN says so; connect then fails on the port path
            // instead of auto-probing), stays listed, and configureddevices
            // still shows the raw value: sanitize_device_config copies the file
            // value verbatim and only the registration sees the fallback.
            // A catalog vendor keeps the port path in the entry too (rule 8 of
            // open-astro#744): sanitize no longer tests == "serial".
            pin("connectionType \"carrier-pigeon\" (#380/#353)", vendor, "telescope", "Telescope",
                obj({R"("connectionType":"carrier-pigeon","portPath":"/dev/ttyUSB9")", site}), m.bad_type_message, "{}",
                true, obj({R"("connectionType":"carrier-pigeon","portPath":"/dev/ttyUSB9")", site}),
                {"has connectionType \"carrier-pigeon\"", warned_serial}, {"Skipping persisted device"});

            // #508 item 2: connectionType is folded to lower case once, on the
            // way into registration and into the stored entry, so "Network"
            // behaves exactly as "network" from the API and from a saved file:
            // registered as a network mount, host kept, no fallback WARN, and
            // configureddevices lists the folded "network" (OnStep too since
            // #2220).
            {
                const std::string network = obj({R"("connectionType":"network","host":"192.0.2.60")", site});
                pin("connectionType \"Network\" (#508 item 2)", vendor, "telescope", "Telescope",
                    obj({R"("connectionType":"Network","host":"192.0.2.60")", site}), "", network, true, network, {},
                    {warned_serial, "Skipping persisted device"});
            }

            // #508 item 1 (every mount, all catalog descriptors now): an empty
            // portPath on serial is rejected by the API and, from a saved
            // config, WARNED about and registered anyway. Contrast the entries
            // further down that drop the entry.
            // open-astro#744 rule 6: the WARN is the catalog's wrapper
            // ("Persisted <vendor> telescope N config normalized: Serial port
            // path is required. The saved value is not used: ..."), not the
            // deleted reject_invalid_config()'s "will refuse to connect" text.
            pin("serial with empty portPath (#508 item 1, mount arm)", vendor, "telescope", "Telescope",
                obj({R"("connectionType":"serial","portPath":"")", site}), "Serial port path is required", "{}", true,
                obj({R"("connectionType":"serial","portPath":"")", site}),
                std::vector<std::string>{"config normalized: Serial port path is required"},
                std::vector<std::string>{"Skipping persisted device", "will refuse to connect"});

            // #508 item 3: an empty connectionType is "auto" for every mount,
            // zwo included. Its normalize reads "" as auto for both sources, so
            // the API accepts it and a saved one registers with no WARN.
            // zwo only here: the other five arms are pinned by the probe cases.
            if (vendor == "zwo") {  // the other five: probe cases below
                // Both sources list the entry as posted or saved: the router stores the
                // sanitized request (only learned selectors merge back), never the
                // normalized config, so "auto" applies at registration and the listed
                // value stays "" (or absent).
                pin("empty connectionType is auto (#508 item 3)", vendor, "telescope", "Telescope",
                    obj({R"("connectionType":"")", site}), "", obj({R"("connectionType":"")", site}), true,
                    obj({R"("connectionType":"")", site}), {},
                    {"not one this driver knows", warned_serial, "Skipping persisted device"});
                pin("absent connectionType is auto (#508 item 3)", vendor, "telescope", "Telescope", obj({site}), "",
                    "{}", true, "{}", {}, {"not one this driver knows", warned_serial, "Skipping persisted device"});
            }
        }

#ifdef ALPACACORE_ENABLE_ONSTEP
        // #2220 (the #380 rule): an OnStep network entry with an empty host, or a
        // TCP port outside 1-65535, is refused from the API naming the field,
        // and a saved one is warned about, kept as saved and registered, so
        // the connect refuses it.
        pin("OnStep network with empty host (#2220)", "onstep", "telescope", "Telescope",
            R"({"connectionType":"network","host":""})", "Host IP address is required", "{}", true,
            R"({"connectionType":"network","host":""})", {"config normalized: Host IP address is required"},
            {"Skipping persisted device", "treating it as \"serial\""});
        pin("OnStep network with port 0 (#2220)", "onstep", "telescope", "Telescope",
            R"({"connectionType":"network","host":"192.0.2.61","tcpPort":0})",
            "tcpPort is out of range (min 1) (max 65535)", "{}", true,
            R"({"connectionType":"network","host":"192.0.2.61","tcpPort":0})",
            {"config normalized: tcpPort is out of range (min 1) (max 65535)"}, {"Skipping persisted device"});
#endif

#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
        // The #380 rule, with OnStep's texts: a Rainbow Astro network entry with an empty host, or a TCP port outside
        // 1-65535, is refused from the API naming the field, and a saved one is warned about, kept as saved and
        // registered, so the connect refuses it.
        pin("Rainbow Astro network with empty host", "rainbowastro", "telescope", "Telescope",
            R"({"connectionType":"network","host":""})", "Host IP address is required", "{}", true,
            R"({"connectionType":"network","host":""})", {"config normalized: Host IP address is required"},
            {"Skipping persisted device", "treating it as \"serial\""});
        pin("Rainbow Astro network with port 0", "rainbowastro", "telescope", "Telescope",
            R"({"connectionType":"network","host":"192.0.2.62","tcpPort":0})",
            "tcpPort is out of range (min 1) (max 65535)", "{}", true,
            R"({"connectionType":"network","host":"192.0.2.62","tcpPort":0})",
            {"config normalized: tcpPort is out of range (min 1) (max 65535)"}, {"Skipping persisted device"});
#endif

#ifdef ALPACACORE_ENABLE_SYNSCAN
        // The contrast that makes item 4 an inconsistency: SynScan rejects the
        // same config from the API and warns (but registers) from a saved one.
        pin("network with empty host (#508 item 4 contrast)", "synscan", "telescope", "Telescope",
            R"({"connectionType":"network","host":""})", "Host IP address is required", "{}", true,
            R"({"connectionType":"network","host":""})", {"config normalized: Host IP address is required"},
            {"Skipping persisted device"});
#endif

#ifdef ALPACACORE_ENABLE_SKYWATCHER
        // #508 item 5: an out-of-range coordinate. The API rejects it; a saved
        // one is WARNED about and ignored by the driver (the #398 test above
        // reads the driver back) and removed from the stored entry, so
        // configureddevices no longer shows 200.0 and the next save does not
        // write it back. The in-range field stays.
        // open-astro#744 rule 7: the range is the catalog's per-field rule, so
        // the API text is the catalog's ("siteLatitude is out of range (min
        // -90) (max 90)"; it was read_site_coordinates()' "siteLatitude
        // 200.000000 is out of range: must be between -90.000000 and 90.000000
        // degrees"). A saved value is dropped to unset with the catalog's
        // wrapped warning, so the factory then logs the missing-site WARNING
        // (#274, connect refusal moved to the pointing members by #1474) as
        // well: two WARNs, the persisted outcome unchanged.
        pin("siteLatitude 200 (#508 item 5)", "skywatcher", "telescope", "Telescope",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","siteLatitude":200.0,"siteLongitude":151.215297})",
            "siteLatitude is out of range (min -90) (max 90)", "{}", true,
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","siteLongitude":151.215297})",
            {"config normalized: siteLatitude is out of range (min -90) (max 90)", "Persisted Sky-Watcher telescope",
             "has no site latitude; it connects but refuses to point until the site is set"},
            {"Skipping persisted device", "The coordinate is ignored", "siteLatitude 200 is out of range: must be"});
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
        // Bisque moved into the catalog with the same range rule as Sky-Watcher:
        // the API text is the catalog's per-field message, and a saved value is
        // dropped to unset with the wrapped warning, so the listed entry has no
        // siteLatitude, as for Sky-Watcher above. Bisque has no missing-site
        // refusal, so there is no second WARN.
        pin("siteLatitude 200 (catalog range message)", "bisque", "telescope", "Telescope",
            R"({"host":"192.0.2.10","siteLatitude":200.0,"siteLongitude":151.215297})",
            "siteLatitude is out of range (min -90) (max 90)", "{}", true,
            R"({"host":"192.0.2.10","siteLongitude":151.215297})",
            {"config normalized: siteLatitude is out of range (min -90) (max 90)", "Persisted bisque telescope"},
            {"Skipping persisted device", "The coordinate is ignored", "siteLatitude 200 is out of range: must be"});
#endif
#ifdef ALPACACORE_ENABLE_IOPTRON
        // The ioptron schema's normalize words both the API refusal and the saved
        // config's WARN with the text read_site_coordinates() had: short numbers in both.
        pin("siteLatitude 200 (read_site_coordinates)", "ioptron", "telescope", "Telescope",
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","siteLatitude":200.0,"siteLongitude":151.215297})",
            "siteLatitude 200 is out of range: must be between -90 and 90 degrees", "{}", true,
            R"({"connectionType":"serial","portPath":"/dev/ttyUSB8","siteLongitude":151.215297})",
            {"config normalized: siteLatitude 200 is out of range: must be between -90 and 90 degrees"},
            {"200.000000"});
#endif

        // #508 item 1, the factories that still DROP a saved entry on an empty portPath
        // instead of registering it with a WARN (the iOptron filterwheel): it is rejected by
        // the API and is NOT registered after a restart. It is still listed, as a
        // "<vendor> (failed to load)" row (LoadError true, lower-case
        // DeviceType), which is how the web UI can show and edit it.
        const std::string kPortRequired = "portPath is required when connectionType is 'serial' (or use 'auto').";
#ifdef ALPACACORE_ENABLE_IOPTRON
        // The catalog turns the refusal into a normalize warning for a saved config, and the
        // factory then throws the same text, so the wheel is dropped as before.
        pin("serial with empty portPath is DROPPED (#508 item 1)", "ioptron", "filterwheel", "FilterWheel",
            R"({"connectionType":"serial","portPath":""})", kPortRequired, "{}", false, "{}",
            {"config normalized: " + kPortRequired}, {});
        // The iGuider opens its devicePath read-write and issues V4L2 ioctls on it, so a
        // path that is not a V4L2 node is refused (decision 0007 rule 6) and dropped the same way.
        const std::string kIguiderPath =
            "devicePath must be empty (auto-detect) or a /dev/video* or /dev/v4l/... capture node.";
        pin("devicePath outside /dev/video* and /dev/v4l/ is DROPPED", "iguider", "camera", "Camera",
            R"({"devicePath":"/dev/sda"})", kIguiderPath, "{}", false, "{}", {"config normalized: " + kIguiderPath},
            {});
        pin("devicePath with a parent step is DROPPED", "iguider", "camera", "Camera",
            R"({"devicePath":"/dev/v4l/../sda"})", kIguiderPath, "{}", false, "{}",
            {"config normalized: " + kIguiderPath}, {});
#endif
#ifdef ALPACACORE_ENABLE_QHY
        // The catalog turns the refusal into a normalize warning for a saved config and the
        // factory builds the wheel anyway, so it stays registered and listed; its connect
        // refuses with the same text (test_qhy_cfw3_filterwheel.cpp). The API still rejects it.
        pin("cfw3-usb serial with empty portPath registers and warns (#508 item 1)", "qhy", "filterwheel",
            "FilterWheel", R"({"wheelType":"cfw3-usb","connectionType":"serial","portPath":""})",
            "QHY CFW3 connectionType \"serial\" requires portPath", "{}", true,
            R"({"wheelType":"cfw3-usb","connectionType":"serial","portPath":""})",
            {"config normalized: QHY CFW3 connectionType \"serial\" requires portPath"}, {"Skipping persisted device"});
#endif
#ifdef ALPACACORE_ENABLE_GEMINI
        // Same shape: a warning, registered and listed, and the connect refuses.
        pin("serial with empty portPath registers and warns (#508 item 1)", "gemini", "switch", "Switch",
            R"({"connectionType":"serial","portPath":""})", kPortRequired, "{}", true,
            R"({"connectionType":"serial","portPath":""})", {"config normalized: " + kPortRequired},
            {"Skipping persisted device"});
#endif
#ifdef ALPACACORE_ENABLE_ALNITAK
        // The #380 rule: an unknown connectionType never falls through to the scan, which restarts other boards.
        pin("connectionType \"carrier-pigeon\" (#380/#353)", "alnitak", "covercalibrator", "CoverCalibrator",
            R"({"connectionType":"carrier-pigeon","portPath":"/dev/ttyUSB9"})",
            "Invalid connection type. Use 'auto' or 'serial'.", "{}", true,
            R"({"connectionType":"carrier-pigeon","portPath":"/dev/ttyUSB9"})",
            {"has connectionType \"carrier-pigeon\"", "treating it as \"serial\""}, {"Skipping persisted device"});
        pin("serial with empty portPath registers and warns (#508 item 1)", "alnitak", "covercalibrator",
            "CoverCalibrator", R"({"connectionType":"serial","portPath":""})", kPortRequired, "{}", true,
            R"({"connectionType":"serial","portPath":""})", {"config normalized: " + kPortRequired},
            {"Skipping persisted device"});
#endif
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
        for (const auto& [device_type, alpaca_type] :
             {std::pair<std::string, std::string>{"covercalibrator", "CoverCalibrator"},
              {"rotator", "Rotator"},
              {"filterwheel", "FilterWheel"},
              {"switch", "Switch"}}) {
            pin("serial with empty portPath registers and warns (#508 item 1)", "wandererastro", device_type,
                alpaca_type, R"({"connectionType":"serial","portPath":""})", kPortRequired, "{}", true,
                R"({"connectionType":"serial","portPath":""})", {"config normalized: " + kPortRequired},
                {"Skipping persisted device"});
        }
#endif

        // #508 item 1, the arms that fall through to by-index auto-detect on an
        // empty portPath: registered from both sources, no WARN, and the entry
        // keeps connectionType "serial" with the empty portPath. (Since #659
        // no arm probes hardware while constructing; the mount and focuser
        // auto arms are round-tripped in the #647 table below.)
        const auto silent_pin = [&](const std::string& vendor, const std::string& device_type,
                                    const std::string& alpaca_type, const std::string& extra) {
            const std::string body = obj({R"("connectionType":"serial","portPath":"")", extra});
            pin("serial with empty portPath silently auto-detects (#508 item 1)", vendor, device_type, alpaca_type,
                body, "", body, true, body, {}, {"Serial port path is required", "Skipping persisted device"});
        };
#ifdef ALPACACORE_ENABLE_GEMINI
        silent_pin("gemini", "covercalibrator", "CoverCalibrator", "");
        // #508 item 5 must not widen: a coordinate the descriptor does not declare
        // (sanitize_device_config keeps it for every device type) stays in the entry.
        silent_pin("gemini", "covercalibrator", "CoverCalibrator", R"("siteLatitude":-33.856784)");
#endif

        for (const auto& p : pins) {
            const int number = p.posted.value("deviceNumber", -1);
            const std::string vendor = p.posted.value("vendor", "");
            const std::string device_type = p.posted.value("deviceType", "");

            const auto api = api_attempt(router, p.posted, p.alpaca_type);
            if (api.ok != p.api_error.empty() || (api.ok && api.config != p.api_config) ||
                (!api.ok && api.message != p.api_error)) {
                std::cerr << "#647 API pin differs for " << p.label << "\n  expected error: " << p.api_error
                          << "\n  actual ok/error: " << api.ok << " / " << api.message
                          << "\n  expected config: " << p.api_config.dump()
                          << "\n  actual config:   " << api.config.dump() << "\n";
            }
            EXPECT(api.ok == p.api_error.empty());
            if (api.ok) {
                EXPECT(api.config == p.api_config);
                remove_device(router, vendor, device_type, number);
            } else {
                EXPECT(api.message == p.api_error);
            }

            const auto persisted = persisted_attempt(p.posted, p.alpaca_type);
            bool warnings_ok = true;
            for (const auto& fragment : p.warn) {
                warnings_ok = warnings_ok && any_warning_contains(persisted.warnings, fragment);
            }
            for (const auto& fragment : p.no_warn) {
                warnings_ok = warnings_ok && !any_warning_contains(persisted.warnings, fragment);
            }
            if (persisted.listed != p.persisted_listed ||
                (persisted.listed && persisted.config != p.persisted_config) || !warnings_ok) {
                std::cerr << "#647 persisted pin differs for " << p.label
                          << "\n  expected listed: " << p.persisted_listed << " actual: " << persisted.listed
                          << "\n  expected config: " << p.persisted_config.dump()
                          << "\n  actual config:   " << persisted.config.dump() << "\n";
                for (const auto& w : persisted.warnings) {
                    std::cerr << "  WARN: " << w << "\n";
                }
            }
            EXPECT(persisted.listed == p.persisted_listed);
            if (!p.persisted_listed) {
                // Not registered is not the same as not listed: the failed
                // entry is shown with LoadError and its saved Config.
                EXPECT(persisted.failed_listed);
                EXPECT(persisted.failed_entry.value("LoadError", false));
                EXPECT(persisted.failed_entry.value("DeviceName", "") == vendor + " (failed to load)");
                EXPECT(persisted.failed_entry["Config"].value("vendor", "") == vendor);
            }
            if (persisted.listed) {
                EXPECT(persisted.config == p.persisted_config);
            }
            EXPECT(warnings_ok);
        }
    }
}
