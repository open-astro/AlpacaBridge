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

void run_vendor_config_round_trips(alpacahttp::Router& router) {
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
    {
        // case: primalucelab focuser and rotator configs round-trip
        // The PrimaLuceLab focuser and the ARCO on it share one set of fields: every field of both survives the
        // sanitizer (serial with portPath for the focuser, auto with primaluceIndex for the rotator).
        const auto focuser = roundtrip_config(router,
                                              {{"vendor", "primalucelab"},
                                               {"deviceType", "focuser"},
                                               {"deviceNumber", 9871},
                                               {"connectionType", "serial"},
                                               {"portPath", "/dev/serial/by-id/usb-Silicon_Labs_CP2102-if00-port0"},
                                               {"primaluceIndex", 1}},
                                              "Focuser", 9871);
        EXPECT(focuser.is_object() && !focuser.empty());
        EXPECT(focuser.value("vendor", "") == "primalucelab");
        EXPECT(focuser.value("connectionType", "") == "serial");
        EXPECT(focuser.value("portPath", "") == "/dev/serial/by-id/usb-Silicon_Labs_CP2102-if00-port0");
        EXPECT(focuser.value("primaluceIndex", -1) == 1);
        remove_device(router, "primalucelab", "focuser", 9871);

        const auto rotator = roundtrip_config(router,
                                              {{"vendor", "primalucelab"},
                                               {"deviceType", "rotator"},
                                               {"deviceNumber", 9872},
                                               {"connectionType", "auto"},
                                               {"primaluceIndex", 2}},
                                              "Rotator", 9872);
        EXPECT(rotator.is_object() && !rotator.empty());
        EXPECT(rotator.value("vendor", "") == "primalucelab");
        EXPECT(rotator.value("connectionType", "") == "auto");
        EXPECT(rotator.value("primaluceIndex", -1) == 2);
        remove_device(router, "primalucelab", "rotator", 9872);
    }
    {
        // case: primalucelab ecco configs round-trip
        // The ECCO2 carries the same fields on its own port: both connection types survive the sanitizer.
        const auto serial =
            roundtrip_config(router,
                             {{"vendor", "primalucelab"},
                              {"deviceType", "observingconditions"},
                              {"deviceNumber", 9873},
                              {"connectionType", "serial"},
                              {"portPath", "/dev/serial/by-id/usb-FTDI_FT230X_Basic_UART_D30A-if00-port0"},
                              {"primaluceIndex", 1}},
                             "ObservingConditions", 9873);
        EXPECT(serial.is_object() && !serial.empty());
        EXPECT(serial.value("vendor", "") == "primalucelab");
        EXPECT(serial.value("connectionType", "") == "serial");
        EXPECT(serial.value("portPath", "") == "/dev/serial/by-id/usb-FTDI_FT230X_Basic_UART_D30A-if00-port0");
        EXPECT(serial.value("primaluceIndex", -1) == 1);
        remove_device(router, "primalucelab", "observingconditions", 9873);

        const auto automatic = roundtrip_config(router,
                                                {{"vendor", "primalucelab"},
                                                 {"deviceType", "observingconditions"},
                                                 {"deviceNumber", 9874},
                                                 {"connectionType", "auto"},
                                                 {"primaluceIndex", 2}},
                                                "ObservingConditions", 9874);
        EXPECT(automatic.is_object() && !automatic.empty());
        EXPECT(automatic.value("connectionType", "") == "auto");
        EXPECT(automatic.value("primaluceIndex", -1) == 2);
        remove_device(router, "primalucelab", "observingconditions", 9874);
    }
    {
        // case: primalucelab ALTO cover motor config round-trips
        // The ALTO uses the same fields on its own port: serial with portPath, then auto with primaluceIndex.
        const auto serial = roundtrip_config(router,
                                             {{"vendor", "primalucelab"},
                                              {"deviceType", "covercalibrator"},
                                              {"deviceNumber", 9873},
                                              {"connectionType", "serial"},
                                              {"portPath", "/dev/serial/by-id/usb-Silicon_Labs_CP2102N-if00-port0"},
                                              {"primaluceIndex", 0}},
                                             "CoverCalibrator", 9873);
        EXPECT(serial.is_object() && !serial.empty());
        EXPECT(serial.value("vendor", "") == "primalucelab");
        EXPECT(serial.value("connectionType", "") == "serial");
        EXPECT(serial.value("portPath", "") == "/dev/serial/by-id/usb-Silicon_Labs_CP2102N-if00-port0");
        EXPECT(serial.value("primaluceIndex", -1) == 0);
        remove_device(router, "primalucelab", "covercalibrator", 9873);

        const auto by_index = roundtrip_config(router,
                                               {{"vendor", "primalucelab"},
                                                {"deviceType", "covercalibrator"},
                                                {"deviceNumber", 9874},
                                                {"connectionType", "auto"},
                                                {"primaluceIndex", 1}},
                                               "CoverCalibrator", 9874);
        EXPECT(by_index.is_object() && !by_index.empty());
        EXPECT(by_index.value("connectionType", "") == "auto");
        EXPECT(by_index.value("primaluceIndex", -1) == 1);
        remove_device(router, "primalucelab", "covercalibrator", 9874);
    }
    {
        // case: primalucelab GIOTTO flat panel config round-trips
        // The GIOTTO shares the ALTO's (primalucelab, covercalibrator) entry; primaluceCoverModel picks it. An entry
        // with no model is an ALTO, and a model the catalog does not offer is refused.
        const auto giotto = roundtrip_config(router,
                                             {{"vendor", "primalucelab"},
                                              {"deviceType", "covercalibrator"},
                                              {"deviceNumber", 9875},
                                              {"primaluceCoverModel", "giotto"},
                                              {"connectionType", "serial"},
                                              {"portPath", "/dev/serial/by-id/usb-Silicon_Labs_CP2102N-if00-port0"}},
                                             "CoverCalibrator", 9875);
        EXPECT(giotto.is_object() && !giotto.empty());
        EXPECT(giotto.value("primaluceCoverModel", "") == "giotto");
        EXPECT(giotto.value("connectionType", "") == "serial");
        EXPECT(giotto.value("portPath", "") == "/dev/serial/by-id/usb-Silicon_Labs_CP2102N-if00-port0");
        remove_device(router, "primalucelab", "covercalibrator", 9875);

        const auto giotto_by_index = roundtrip_config(router,
                                                      {{"vendor", "primalucelab"},
                                                       {"deviceType", "covercalibrator"},
                                                       {"deviceNumber", 9878},
                                                       {"primaluceCoverModel", "giotto"},
                                                       {"connectionType", "auto"},
                                                       {"primaluceIndex", 1}},
                                                      "CoverCalibrator", 9878);
        EXPECT(giotto_by_index.is_object() && !giotto_by_index.empty());
        EXPECT(giotto_by_index.value("primaluceCoverModel", "") == "giotto");
        EXPECT(giotto_by_index.value("connectionType", "") == "auto");
        EXPECT(giotto_by_index.value("primaluceIndex", -1) == 1);
        remove_device(router, "primalucelab", "covercalibrator", 9878);

        const auto unnamed = roundtrip_config(router,
                                              {{"vendor", "primalucelab"},
                                               {"deviceType", "covercalibrator"},
                                               {"deviceNumber", 9876},
                                               {"connectionType", "auto"},
                                               {"primaluceIndex", 0}},
                                              "CoverCalibrator", 9876);
        EXPECT(unnamed.is_object() && !unnamed.empty());
        EXPECT(unnamed.value("primaluceCoverModel", "alto") == "alto");  // absent or the default: an ALTO
        remove_device(router, "primalucelab", "covercalibrator", 9876);

        const nlohmann::json arco = {{"vendor", "primalucelab"},
                                     {"deviceType", "covercalibrator"},
                                     {"deviceNumber", 9877},
                                     {"primaluceCoverModel", "arco"},
                                     {"connectionType", "auto"}};
        const auto refused = nlohmann::json::parse(
            route_request(router, "POST", "/management/v1/configuredevice", arco.dump()).body(), nullptr, false);
        EXPECT(!refused.is_discarded() && refused.value("ErrorNumber", 0) != 0);
    }
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_POWER
    {
        // case: svbony sv241 configs round-trip
        // The SV241 Switch beside the SVBONY cameras: both connection types survive the sanitizer.
        const auto serial = roundtrip_config(router,
                                             {{"vendor", "svbony"},
                                              {"deviceType", "switch"},
                                              {"deviceNumber", 9875},
                                              {"connectionType", "serial"},
                                              {"portPath", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"},
                                              {"sv241Index", 1}},
                                             "Switch", 9875);
        EXPECT(serial.is_object() && !serial.empty());
        EXPECT(serial.value("vendor", "") == "svbony");
        EXPECT(serial.value("connectionType", "") == "serial");
        EXPECT(serial.value("portPath", "") == "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0");
        EXPECT(serial.value("sv241Index", -1) == 1);
        remove_device(router, "svbony", "switch", 9875);

        const auto automatic = roundtrip_config(router,
                                                {{"vendor", "svbony"},
                                                 {"deviceType", "switch"},
                                                 {"deviceNumber", 9876},
                                                 {"connectionType", "auto"},
                                                 {"sv241Index", 2}},
                                                "Switch", 9876);
        EXPECT(automatic.is_object() && !automatic.empty());
        EXPECT(automatic.value("connectionType", "") == "auto");
        EXPECT(automatic.value("sv241Index", -1) == 2);
        remove_device(router, "svbony", "switch", 9876);
    }
#endif

#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
    {
        // case: svbony sv242 configs round-trip
        // The SV242 Focuser: both connection types survive the sanitizer.
        const auto serial = roundtrip_config(router,
                                             {{"vendor", "svbony"},
                                              {"deviceType", "focuser"},
                                              {"deviceNumber", 9877},
                                              {"connectionType", "serial"},
                                              {"portPath", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"},
                                              {"sv242Index", 1}},
                                             "Focuser", 9877);
        EXPECT(serial.is_object() && !serial.empty());
        EXPECT(serial.value("vendor", "") == "svbony");
        EXPECT(serial.value("connectionType", "") == "serial");
        EXPECT(serial.value("portPath", "") == "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0");
        EXPECT(serial.value("sv242Index", -1) == 1);
        remove_device(router, "svbony", "focuser", 9877);

        const auto automatic = roundtrip_config(router,
                                                {{"vendor", "svbony"},
                                                 {"deviceType", "focuser"},
                                                 {"deviceNumber", 9878},
                                                 {"connectionType", "auto"},
                                                 {"sv242Index", 2}},
                                                "Focuser", 9878);
        EXPECT(automatic.is_object() && !automatic.empty());
        EXPECT(automatic.value("connectionType", "") == "auto");
        EXPECT(automatic.value("sv242Index", -1) == 2);
        remove_device(router, "svbony", "focuser", 9878);
    }
#endif

#ifdef ALPACACORE_ENABLE_JACKERY
    {
        // case: jackery safetymonitor config round-trips
        // Every field of the Safety Monitor survives the sanitizer. configureddevices shows the serial as posted (the
        // raw config is sanitized, the normalized one registered: device_catalog.h); normalize and the link both
        // upper-case it, so either case meets the Switch of the same unit at Connect.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "jackery"},
                                           {"deviceType", "safetymonitor"},
                                           {"deviceNumber", 9890},
                                           {"serialNumber", "testjackery0001"},
                                           {"unsafeBelowPercent", 30},
                                           {"hysteresisPercent", 10}},
                                          "SafetyMonitor", 9890);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "jackery");
        EXPECT(cfg.value("serialNumber", "") == "testjackery0001");
        EXPECT(cfg.value("unsafeBelowPercent", -1) == 30);
        EXPECT(cfg.value("hysteresisPercent", -1) == 10);
        remove_device(router, "jackery", "safetymonitor", 9890);
    }
    {
        // case: jackery switch config round-trips
        // The Power Gauges read no threshold, so the serial is their one field; a threshold posted for the Switch is
        // not one of its declared fields and is dropped.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "jackery"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9891},
                                           {"serialNumber", "TestJackery0001"},
                                           {"unsafeBelowPercent", 30}},
                                          "Switch", 9891);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "jackery");
        EXPECT(cfg.value("serialNumber", "") == "TestJackery0001");
        EXPECT(!cfg.contains("unsafeBelowPercent"));
        EXPECT(!cfg.contains("hysteresisPercent"));
        remove_device(router, "jackery", "switch", 9891);
    }
    {
        // case: jackery refuses a short serial and thresholds over 100
        // The shared refusal (jackery_serial.h) runs in normalize: a serial that is not 15 letters and digits, or an
        // unsafe threshold plus hysteresis over 100, is refused by name with InvalidValue and nothing is registered.
        const auto short_serial = api_attempt(router,
                                              {{"vendor", "jackery"},
                                               {"deviceType", "safetymonitor"},
                                               {"deviceNumber", 9892},
                                               {"serialNumber", "TESTJACKERY01"}},
                                              "SafetyMonitor");
        EXPECT(!short_serial.ok);
        EXPECT(short_serial.error_number == 0x401);
        EXPECT(short_serial.message.find("serialNumber must be the 15 letters and digits") != std::string::npos);
        EXPECT(listed_entry(router, "SafetyMonitor", 9892).is_null());

        const auto switch_serial = api_attempt(router,
                                               {{"vendor", "jackery"},
                                                {"deviceType", "switch"},
                                                {"deviceNumber", 9893},
                                                {"serialNumber", "TESTJACKERY-001"}},
                                               "Switch");
        EXPECT(!switch_serial.ok);
        EXPECT(switch_serial.error_number == 0x401);
        EXPECT(switch_serial.message.find("serialNumber must be the 15 letters and digits") != std::string::npos);
        EXPECT(listed_entry(router, "Switch", 9893).is_null());

        const auto over_100 = api_attempt(router,
                                          {{"vendor", "jackery"},
                                           {"deviceType", "safetymonitor"},
                                           {"deviceNumber", 9894},
                                           {"serialNumber", "TESTJACKERY0001"},
                                           {"unsafeBelowPercent", 90},
                                           {"hysteresisPercent", 15}},
                                          "SafetyMonitor");
        EXPECT(!over_100.ok);
        EXPECT(over_100.error_number == 0x401);
        EXPECT(over_100.message.find("unsafeBelowPercent + hysteresisPercent must not exceed 100") !=
               std::string::npos);
        EXPECT(listed_entry(router, "SafetyMonitor", 9894).is_null());
    }
#endif

#ifdef ALPACACORE_ENABLE_ALLSKY
    {
        // case: allsky observingconditions settings survive the config round-trip (issue #3917)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "allsky"},
                                           {"deviceType", "observingconditions"},
                                           {"deviceNumber", 9963},
                                           {"imageUrl", "https://allsky.test/image.jpg"},
                                           {"latitude", -23.5},
                                           {"longitude", 11.25},
                                           {"clearSkyStars", 150},
                                           {"roiCenterX", 0.45},
                                           {"roiCenterY", 0.55},
                                           {"roiRadius", 0.3},
                                           {"pollIntervalSeconds", 90},
                                           {"timeoutSeconds", 120}},
                                          "ObservingConditions", 9963);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("imageUrl", "") == "https://allsky.test/image.jpg");
        EXPECT(cfg.value("latitude", 0.0) == -23.5);
        EXPECT(cfg.value("longitude", 0.0) == 11.25);
        EXPECT(cfg.value("clearSkyStars", -1) == 150);
        EXPECT(cfg.value("roiCenterX", -1.0) == 0.45);
        EXPECT(cfg.value("roiCenterY", -1.0) == 0.55);
        EXPECT(cfg.value("roiRadius", -1.0) == 0.3);
        EXPECT(cfg.value("pollIntervalSeconds", -1) == 90);
        EXPECT(cfg.value("timeoutSeconds", -1) == 120);
        remove_device(router, "allsky", "observingconditions", 9963);
    }
#endif

#ifdef ALPACACORE_ENABLE_CONDITIONS
    {
        // case: conditions safetymonitor sources, limits, ages and hold-off survive the config round-trip (issue #3631)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "conditions"},
                                           {"deviceType", "safetymonitor"},
                                           {"deviceNumber", 9962},
                                           {"weatherDevice", 2},
                                           {"cloudDevice", 3},
                                           {"maxCloudCover", 40.0},
                                           {"maxWindSpeed", 8.0},
                                           {"maxWindGust", 12.0},
                                           {"maxHumidity", 90.0},
                                           {"holdOffMinutes", 20},
                                           {"maxWeatherAgeMinutes", 45},
                                           {"maxCloudAgeMinutes", 10},
                                           {"pollIntervalSeconds", 20}},
                                          "SafetyMonitor", 9962);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("weatherDevice", -9) == 2);
        EXPECT(cfg.value("cloudDevice", -9) == 3);
        EXPECT(cfg.value("maxCloudCover", -1.0) == 40.0);
        EXPECT(cfg.value("maxWindSpeed", -1.0) == 8.0);
        EXPECT(cfg.value("maxWindGust", -1.0) == 12.0);
        EXPECT(cfg.value("maxHumidity", -1.0) == 90.0);
        EXPECT(cfg.value("holdOffMinutes", -1) == 20);
        EXPECT(cfg.value("maxWeatherAgeMinutes", -1) == 45);
        EXPECT(cfg.value("maxCloudAgeMinutes", -1) == 10);
        EXPECT(cfg.value("pollIntervalSeconds", -1) == 20);
        const auto safe = route_request(router, "GET", "/api/v1/safetymonitor/9962/issafe");
        EXPECT(safe.status_code() == 200);
        EXPECT(nlohmann::json::parse(safe.body(), nullptr, false).value("ErrorNumber", 0) == 0x407);  // NotConnected
        remove_device(router, "conditions", "safetymonitor", 9962);
    }
#endif

#ifdef ALPACACORE_ENABLE_QHY
    {
        // qhy / camera — cameraId is a STRING for QHY (char[32] ids).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "qhy"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9608},
                                           {"cameraIndex", 1},
                                           {"cameraId", "QHY-TEST-1"}},
                                          "Camera", 9608);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 1);
        EXPECT(cfg.value("cameraId", "") == "QHY-TEST-1");
        remove_device(router, "qhy", "camera", 9608);
    }
#endif

#ifdef ALPACACORE_ENABLE_SVBONY
    {
        // A serial stays with the camera on a renumber. A different device cannot take it.
        nlohmann::json entry = {{"vendor", "svbony"}, {"deviceType", "camera"},  {"deviceNumber", 9609},
                                {"cameraIndex", 2},   {"serialNumber", "SV-17"}, {"cameraName", "SV905C2"}};
        const auto cfg = roundtrip_config(router, entry, "Camera", 9609);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 2);
        EXPECT(cfg.value("serialNumber", "") == "SV-17");
        EXPECT(cfg.value("cameraName", "") == "SV905C2");
        entry["deviceNumber"] = 9709;
        EXPECT(roundtrip_config(router, entry, "Camera", 9709).is_null());
        entry["replaces"] = {{"deviceType", "camera"}, {"deviceNumber", 9609}, {"serialNumber", ""}};
        auto stale = entry;
        stale.erase("serialNumber");
        EXPECT(roundtrip_config(router, stale, "Camera", 9709).is_null());
        entry["replaces"]["serialNumber"] = "SV-17";
        entry["cameraName"] = "bad\nmodel";
        EXPECT(roundtrip_config(router, entry, "Camera", 9709).is_null());
        entry["cameraName"] = nullptr;  // null is absent even when a connection learned the model
        const auto edited = roundtrip_config(router, entry, "Camera", 9709);
        EXPECT(edited.is_object() && edited.value("serialNumber", "") == "SV-17");
        EXPECT(edited.value("cameraName", "") == "SV905C2");
        stale["deviceNumber"] = 9609;
        EXPECT(roundtrip_config(router, stale, "Camera", 9609).is_null());  // original was renumbered
        remove_device(router, "svbony", "camera", 9709);
        stale["replaces"]["deviceNumber"] = 9709;
        EXPECT(roundtrip_config(router, stale, "Camera", 9609).is_null());  // original was removed
        entry.erase("replaces");
        for (const auto* serial : {"SV-17", ""}) {
            entry["serialNumber"] = serial;
            EXPECT(roundtrip_config(router, entry, "Camera", 9709).is_object());
            stale["replaces"]["serialNumber"] = serial;
            stale["replaces"]["uniqueId"] = "a-different-camera-id";
            EXPECT(roundtrip_config(router, stale, "Camera", 9609).is_null());  // slot reused with matching serial
            remove_device(router, "svbony", "camera", 9709);
        }
    }
#endif

#ifdef ALPACACORE_ENABLE_GPHOTO
    {
        // gphoto / camera
        const auto cfg = roundtrip_config(
            router, {{"vendor", "gphoto"}, {"deviceType", "camera"}, {"deviceNumber", 9620}, {"cameraIndex", 1}},
            "Camera", 9620);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 1);
        remove_device(router, "gphoto", "camera", 9620);

        // Mirror lock-up settle and long-exposure NR survive the save (ADR 0004 catalog fields).
        const auto cfg_mlu = roundtrip_config(router,
                                              {{"vendor", "gphoto"},
                                               {"deviceType", "camera"},
                                               {"deviceNumber", 9621},
                                               {"cameraIndex", 1},
                                               {"mirrorLockupSettleMs", 3500},
                                               {"longExposureNR", "on"}},
                                              "Camera", 9621);
        EXPECT(cfg_mlu.is_object() && !cfg_mlu.empty());
        EXPECT(cfg_mlu.value("mirrorLockupSettleMs", -1) == 3500);
        EXPECT(cfg_mlu.value("longExposureNR", "") == "on");
        remove_device(router, "gphoto", "camera", 9621);
    }
#endif

#if defined(ALPACACORE_ENABLE_TOUPTEK) && defined(ALPACACORE_TOUPTEK_STELLAVITA)
    {
        // touptek / switch (StellaVita PowerBox) — field survival, not just
        // the existing no-crash test.
        nlohmann::json ports =
            nlohmann::json::array({{{"name", "Flat Panel"}, {"pwm", true}}, {{"name", "Camera"}, {"pwm", false}}});
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "touptek"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9610},
                                           {"switchType", "stellavita"},
                                           {"gpioChip", "/dev/gpiochip0"},
                                           {"pwmFrequencyHz", 100},
                                           {"powerOnState", "off"},
                                           {"ports", ports}},
                                          "Switch", 9610);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "stellavita");
        EXPECT(cfg.value("gpioChip", "") == "/dev/gpiochip0");
        EXPECT(cfg.value("pwmFrequencyHz", -1) == 100);
        EXPECT(cfg.value("powerOnState", "") == "off");  // decision 0021
        EXPECT(cfg.contains("ports"));
        EXPECT(cfg["ports"][0].value("pwm", false) == true);
        remove_device(router, "touptek", "switch", 9610);
        // Only the three spellings are accepted; nothing is saved otherwise.
        const auto refused = roundtrip_config(router,
                                              {{"vendor", "touptek"},
                                               {"deviceType", "switch"},
                                               {"deviceNumber", 9611},
                                               {"switchType", "stellavita"},
                                               {"powerOnState", "on"}},
                                              "Switch", 9611);
        EXPECT(refused.is_null());
    }
#endif

#ifdef ALPACACORE_ENABLE_PLAYERONE
    {
        // case: invalid saved Player One and iCAM indices stay editable without selecting camera zero
        for (const char* vendor : {"playerone", "ioptron"}) {
            for (const auto& index : nlohmann::json::array({"1", true, 1.5})) {
                const nlohmann::json entry = {
                    {"vendor", vendor}, {"deviceType", "camera"}, {"deviceNumber", 9611}, {"cameraIndex", index}};
                const auto saved = persisted_attempt(entry, "Camera");
                EXPECT(saved.listed);
                EXPECT(saved.config.is_object() && saved.config.at("cameraIndex") == -1);
                EXPECT(any_warning_contains(saved.warnings, "cameraIndex"));
                EXPECT(roundtrip_config(router, entry, "Camera", 9611).is_null());
                auto pinned = entry;
                pinned["serialNumber"] = "main";
                pinned["cameraName"] = 11;
                const auto repaired = persisted_attempt(pinned, "Camera");
                EXPECT(repaired.listed);
                EXPECT(repaired.config.is_object() && repaired.config.value("cameraIndex", -1) == 0);
                EXPECT(repaired.config.is_object() && repaired.config.value("serialNumber", "") == "main");
                EXPECT(!repaired.config.contains("cameraName"));
                EXPECT(any_warning_contains(repaired.warnings, "cameraName"));
                pinned["serialNumber"] = 27;
                pinned.erase("cameraIndex");
                const auto invalid = persisted_attempt(pinned, "Camera");
                EXPECT(invalid.listed);
                EXPECT(invalid.config.is_object() && !invalid.config.contains("serialNumber"));
                EXPECT(invalid.config.is_object() && invalid.config.at("cameraIndex") == -1);
                EXPECT(any_warning_contains(invalid.warnings, "serialNumber"));
                EXPECT(roundtrip_config(router, pinned, "Camera", 9611).is_null());
            }
        }
    }
    {
        // playerone / camera — full round-trip (previous test was configure-only).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "playerone"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9611},
                                           {"cameraIndex", 3},
                                           {"serialNumber", " SN-9611 "},
                                           {"cameraName", "Player One"}},
                                          "Camera", 9611);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 3);
        EXPECT(cfg.value("serialNumber", "") == " SN-9611 ");
        EXPECT(cfg.value("cameraName", "") == "Player One");
        nlohmann::json edit = {
            {"vendor", "playerone"},
            {"deviceType", "camera"},
            {"deviceNumber", 9611},
            {"cameraIndex", 3},
            {"serialNumber", " SN-9611 "},
            {"replaces", {{"deviceType", "camera"}, {"deviceNumber", 9611}, {"serialNumber", " SN-9611 "}}}};
        const auto unchanged = roundtrip_config(router, edit, "Camera", 9611);
        EXPECT(unchanged.is_object() && unchanged.value("cameraName", "") == "Player One");
        edit["serialNumber"] = "replacement";
        const auto changed = roundtrip_config(router, edit, "Camera", 9611);
        EXPECT(changed.is_object() && !changed.contains("cameraName"));
        remove_device(router, "playerone", "camera", 9611);
    }
    {
        // ioptron / camera (iCAM178M) — rebadged Player One camera routed to
        // the Player One driver; cameraIndex must survive the sanitizer.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "ioptron"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9624},
                                           {"cameraIndex", 2},
                                           {"serialNumber", " SN-9624 "},
                                           {"cameraName", "iCAM"}},
                                          "Camera", 9624);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "ioptron");
        EXPECT(cfg.value("cameraIndex", -1) == 2);
        EXPECT(cfg.value("serialNumber", "") == " SN-9624 ");
        EXPECT(cfg.value("cameraName", "") == "iCAM");
        remove_device(router, "ioptron", "camera", 9624);
    }
    {
        // playerone / filterwheel
        const auto cfg =
            roundtrip_config(router,
                             {{"vendor", "playerone"},
                              {"deviceType", "filterwheel"},
                              {"deviceNumber", 9612},
                              {"filterwheelIndex", 1},
                              {"filterNames", nlohmann::json::array({"Lum", "Red", "Green", "Blue", "Ha"})}},
                             "FilterWheel", 9612);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("filterwheelIndex", -1) == 1);
        EXPECT(cfg.contains("filterNames"));
        EXPECT(cfg["filterNames"].size() == 5);
        remove_device(router, "playerone", "filterwheel", 9612);
    }
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
    {
        // gemini / focuser
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "gemini"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9613},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB7"},
                                           {"baudRate", 19200},
                                           {"focuserIndex", 1}},
                                          "Focuser", 9613);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB7");
        EXPECT(cfg.value("baudRate", -1) == 19200);
        EXPECT(cfg.value("focuserIndex", -1) == 1);
        remove_device(router, "gemini", "focuser", 9613);
    }
    {
        // gemini / covercalibrator (Flat Panel Cover Lite) — shares the vendor
        // config block with the focuser above; guards panelIndex persistence
        // through sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "gemini"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9618},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB8"},
                                           {"baudRate", 19200},
                                           {"panelIndex", 2}},
                                          "CoverCalibrator", 9618);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB8");
        EXPECT(cfg.value("baudRate", -1) == 19200);
        EXPECT(cfg.value("panelIndex", -1) == 2);
        remove_device(router, "gemini", "covercalibrator", 9618);
    }
    {
        // gemini / covercalibrator (Astro Automatic FlatPanel v2, motorized
        // cover) — same vendor+deviceType slot as the Lite case above,
        // distinguished by flatPanelModel; guards that field's persistence
        // through sanitize_device_config and that it actually selects the v2
        // driver (the registered count/type is the same either way, so the
        // driver's own name is read back below).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "gemini"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9619},
                                           {"flatPanelModel", "v2"},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyUSB9"},
                                           {"baudRate", 19200},
                                           {"panelIndex", 3}},
                                          "CoverCalibrator", 9619);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("flatPanelModel", "") == "v2");
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB9");
        EXPECT(cfg.value("baudRate", -1) == 19200);
        EXPECT(cfg.value("panelIndex", -1) == 3);
        const auto name = route_request(router, "GET", "/api/v1/covercalibrator/9619/name");
        EXPECT(name.status_code() == 200);
        EXPECT(nlohmann::json::parse(name.body()).value("Value", "") == "Gemini Astro Automatic FlatPanel v2");
        remove_device(router, "gemini", "covercalibrator", 9619);
    }
    {
        // gemini / covercalibrator (Motorized Flat Panel V3, "pro" firmware) —
        // third model on the same slot; guards flatPanelModel="pro" survives
        // sanitize_device_config and routing accepts it.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "gemini"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9620},
                                           {"flatPanelModel", "pro"},
                                           {"connectionType", "auto"},
                                           {"panelIndex", 1}},
                                          "CoverCalibrator", 9620);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("flatPanelModel", "") == "pro");
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("panelIndex", -1) == 1);
        remove_device(router, "gemini", "covercalibrator", 9620);
    }
#endif

#ifdef ALPACACORE_ENABLE_ALTAIR
    {
        // case: altair camera cameraIndex survives the config round-trip
        // altair / camera — cameraIndex survives the catalog-sanitized save.
        // Construction runs one enumeration (a failure is logged), nothing is
        // opened until connect, so it registers with no camera attached.
        const auto cfg = roundtrip_config(
            router, {{"vendor", "altair"}, {"deviceType", "camera"}, {"deviceNumber", 9666}, {"cameraIndex", 2}},
            "Camera", 9666);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 2);
        remove_device(router, "altair", "camera", 9666);
    }
#endif

#ifdef ALPACACORE_ENABLE_ALNITAK
    {
        // case: alnitak covercalibrator serial port survives the config round-trip
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "alnitak"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9783},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyACM3"}},
                                          "CoverCalibrator", 9783);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM3");
        remove_device(router, "alnitak", "covercalibrator", 9783);
    }
    {
        // case: alnitak covercalibrator panelIndex survives the config round-trip
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "alnitak"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9784},
                                           {"connectionType", "auto"},
                                           {"panelIndex", 2}},
                                          "CoverCalibrator", 9784);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("panelIndex", -1) == 2);
        remove_device(router, "alnitak", "covercalibrator", 9784);
    }
#endif
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
    {
        // case: deepskydad covercalibrator serial port survives the config round-trip
        // deepskydad / covercalibrator — connectionType and portPath persist through
        // sanitize_device_config, and the factory builds the FP2 driver with no hardware.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "deepskydad"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9771},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyACM3"}},
                                          "CoverCalibrator", 9771);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM3");
        const auto name = route_request(router, "GET", "/api/v1/covercalibrator/9771/name");
        EXPECT(name.status_code() == 200);
        EXPECT(nlohmann::json::parse(name.body(), nullptr, false).value("Value", "") == "Deep Sky Dad Flat Panel");
        remove_device(router, "deepskydad", "covercalibrator", 9771);
    }
    {
        // case: deepskydad covercalibrator panelIndex survives the config round-trip
        // deepskydad / covercalibrator, auto-detect form: the by-index factory scans at
        // connect, so the entry registers with no panel attached and panelIndex survives.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "deepskydad"},
                                           {"deviceType", "covercalibrator"},
                                           {"deviceNumber", 9772},
                                           {"connectionType", "auto"},
                                           {"panelIndex", 2}},
                                          "CoverCalibrator", 9772);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("panelIndex", -1) == 2);
        remove_device(router, "deepskydad", "covercalibrator", 9772);
    }
#endif

#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
    {
        // case: pegasusastro rotator serial port survives the config round-trip
        // pegasusastro / rotator — connectionType and portPath persist through
        // sanitize_device_config, and the factory builds the driver with no hardware.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "pegasusastro"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9781},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyACM3"}},
                                          "Rotator", 9781);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM3");
        const auto name = route_request(router, "GET", "/api/v1/rotator/9781/name");
        EXPECT(name.status_code() == 200);
        EXPECT(nlohmann::json::parse(name.body(), nullptr, false).value("Value", "") ==
               "Pegasus Astro Falcon Rotator v2");
        remove_device(router, "pegasusastro", "rotator", 9781);
    }
    {
        // case: pegasusastro rotator rotatorIndex survives the config round-trip
        // pegasusastro / rotator, auto-detect form: the by-index factory scans at
        // connect, so the entry registers with no rotator attached and rotatorIndex survives.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "pegasusastro"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9782},
                                           {"connectionType", "auto"},
                                           {"rotatorIndex", 2}},
                                          "Rotator", 9782);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("rotatorIndex", -1) == 2);
        remove_device(router, "pegasusastro", "rotator", 9782);
    }
#endif

#ifdef ALPACACORE_ENABLE_ASTROASIS
    {
        // astroasis / focuser — explicit hidPath persists through
        // sanitize_device_config. (An empty hidPath instead falls back to
        // focuserIndex, whose USB scan runs at connect time since #659.)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "astroasis"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9621},
                                           {"hidPath", "/dev/hidraw3"},
                                           {"responseTimeoutMs", 2500}},
                                          "Focuser", 9621);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("hidPath", "") == "/dev/hidraw3");
        // A vendor-agnostic key survives the catalog-sanitized save.
        EXPECT(cfg.value("responseTimeoutMs", -1) == 2500);
        remove_device(router, "astroasis", "focuser", 9621);
    }
    {
        // astroasis / focuser, focuserIndex form (#659): the by-index factory
        // no longer scans the USB bus at construction, so a persisted
        // auto-detect device registers with no hardware attached instead of
        // becoming "(failed to load)", and focuserIndex survives the round-trip.
        const auto cfg = roundtrip_config(
            router, {{"vendor", "astroasis"}, {"deviceType", "focuser"}, {"deviceNumber", 9622}, {"focuserIndex", 1}},
            "Focuser", 9622);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("focuserIndex", -1) == 1);
        EXPECT(cfg.value("hidPath", "") == "");
        remove_device(router, "astroasis", "focuser", 9622);
    }
#endif

#ifdef ALPACACORE_ENABLE_WANDERERASTRO
    {
        // wandererastro / rotator (WandererRotator Mini) — auto mode persists
        // rotatorIndex through sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "wandererastro"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9619},
                                           {"connectionType", "auto"},
                                           {"rotatorIndex", 1}},
                                          "Rotator", 9619);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("rotatorIndex", -1) == 1);
        remove_device(router, "wandererastro", "rotator", 9619);
    }

    {
        // wandererastro / switch (WandererBox Pro V3) — auto mode persists
        // switchType and boxIndex through sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "wandererastro"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9620},
                                           {"switchType", "wandererbox-pro-v3"},
                                           {"connectionType", "auto"},
                                           {"boxIndex", 1}},
                                          "Switch", 9620);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "wandererbox-pro-v3");
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("boxIndex", -1) == 1);
        remove_device(router, "wandererastro", "switch", 9620);
    }
#endif

#ifdef ALPACACORE_ENABLE_GEMINI
    {
        // gemini / switch (Power & Data Hubs Advanced 3) -- auto mode persists
        // switchType and hubIndex through sanitize_device_config.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "gemini"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9625},
                                           {"switchType", "pdh-adv3"},
                                           {"connectionType", "auto"},
                                           {"hubIndex", 1}},
                                          "Switch", 9625);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "pdh-adv3");
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("hubIndex", -1) == 1);
        remove_device(router, "gemini", "switch", 9625);
    }
#endif

#ifdef ALPACACORE_ENABLE_WEEWX
    {
        // weewx / observingconditions
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "weewx"},
                                           {"deviceType", "observingconditions"},
                                           {"deviceNumber", 9614},
                                           {"weewxUrl", "http://weewx.test:8998/current.json"},
                                           {"pollIntervalSeconds", 300},
                                           {"timeoutMs", 2500}},
                                          "ObservingConditions", 9614);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("weewxUrl", "") == "http://weewx.test:8998/current.json");
        EXPECT(cfg.value("pollIntervalSeconds", -1) == 300);
        EXPECT(cfg.value("timeoutMs", -1) == 2500);
        remove_device(router, "weewx", "observingconditions", 9614);
    }
#endif

#ifdef ALPACACORE_ENABLE_OPENMETEO
    {
        // case: openmeteo observingconditions settings survive the config round-trip
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "openmeteo"},
                                           {"deviceType", "observingconditions"},
                                           {"deviceNumber", 9963},
                                           {"latitude", -23.5},
                                           {"longitude", 11.25},
                                           {"pollIntervalSeconds", 900},
                                           {"timeoutMs", 2500}},
                                          "ObservingConditions", 9963);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("latitude", 0.0) == -23.5);
        EXPECT(cfg.value("longitude", 0.0) == 11.25);
        EXPECT(cfg.value("pollIntervalSeconds", -1) == 900);
        EXPECT(cfg.value("timeoutMs", -1) == 2500);
        remove_device(router, "openmeteo", "observingconditions", 9963);
    }
#endif
#ifdef ALPACACORE_ENABLE_OPENWEATHER
    {
        // case: openweather observingconditions settings survive the config round-trip (issue #3916)
        const std::string key = "0123456789abcdef0123456789abcdef";
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "openweather"},
                                           {"deviceType", "observingconditions"},
                                           {"deviceNumber", 9964},
                                           {"apiKey", key},
                                           {"latitude", -23.5},
                                           {"longitude", 11.25},
                                           {"pollIntervalSeconds", 900},
                                           {"timeoutMs", 2500}},
                                          "ObservingConditions", 9964);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("latitude", 0.0) == -23.5);
        EXPECT(cfg.value("longitude", 0.0) == 11.25);
        EXPECT(cfg.value("pollIntervalSeconds", -1) == 900);
        EXPECT(cfg.value("timeoutMs", -1) == 2500);
        // The key is a Secret field: the row says it is set and never returns it (decision 0004 rule 5).
        const auto row = listed_entry(router, "ObservingConditions", 9964);
        EXPECT(row.value("SecretsSet", nlohmann::json()) == nlohmann::json::array({"apiKey"}));
        EXPECT(row.dump().find(key) == std::string::npos);
        remove_device(router, "openweather", "observingconditions", 9964);
    }
#endif
}
