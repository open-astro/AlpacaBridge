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

void run_persisted_config_validation(alpacahttp::Router& router) {
#ifdef ALPACACORE_ENABLE_SKYWATCHER
    {
        // issue #274, the other half: a config already on disk cannot be
        // corrected by its caller. Dropping it at startup would keep it out of
        // the device registry, and configureddevices -- the web UI's only
        // source of devices -- would then not list it, leaving the operator no
        // way to edit the very entry that is at fault. A persisted
        // skywatcher entry with no coordinates must still be registered and
        // still be listed; the driver's connect-time guard is what refuses it.
        const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
        std::string original;
        if (std::filesystem::exists(persisted)) {
            std::ifstream in(persisted);
            original.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        }
        // Only this entry, rather than appending to whatever is on disk: the
        // second Router below re-registers EVERY entry in the file and builds
        // that vendor's driver (construction is hardware-free for every arm
        // since #659, but an SDK-index vendor still opens its SDK). Appending
        // would make this case depend on every earlier block having removed
        // what it added, which nothing enforces. The original contents are
        // restored below.
        nlohmann::json entries = nlohmann::json::array();
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9630},
                           {"connectionType", "serial"},
                           {"portPath", "/dev/ttyUSB8"},
                           {"baudRate", 9600}});
        std::filesystem::create_directories(persisted.parent_path());
        {
            std::ofstream out(persisted, std::ios::trunc);
            out << entries.dump();
        }

        // A second Router: load_persisted_devices() is one-shot per instance,
        // so the startup path only runs on an instance that has not read the
        // file yet.
        alpacahttp::Router startup_router;
        const auto listed_json = nlohmann::json::parse(
            route_request(startup_router, "GET", "/management/v1/configureddevices").body(), nullptr, false);

        // Put the file back BEFORE anything that can abort, and not from a
        // destructor: EXPECT is abort(), which neither unwinds the stack nor
        // runs a scope guard. That includes remove_device() below, which is
        // itself an EXPECT -- and it is exactly the call that fails in the
        // regression this block guards against, since a device that was never
        // registered cannot be removed.
        const auto restore_original = [&] {
            std::ofstream restore(persisted, std::ios::trunc);
            restore << (original.empty() ? std::string("[]") : original);
        };
        restore_original();

        // Unregister from the process-wide DeviceRegistry so later blocks do
        // not see 9630. remove_device() saves from THIS router's in-memory
        // list, which was loaded from the synthetic one-entry file, so it
        // writes "[]" over the restore above; restore once more afterwards so
        // the file really is the original when this block ends (#408).
        remove_device(startup_router, "skywatcher", "telescope", 9630);
        restore_original();

        EXPECT(!listed_json.is_discarded() && listed_json.contains("Value") && listed_json["Value"].is_array());
        bool found = false;
        for (const auto& entry : listed_json["Value"]) {
            if (entry.value("DeviceType", "") == "Telescope" && entry.value("DeviceNumber", -1) == 9630) {
                found = true;
            }
        }
        EXPECT(found);
    }
    {
        // issue #398, the persisted half: an out-of-range coordinate already on
        // disk is WARNED about and CLEARED, not rejected and not applied. The
        // API half (reject with a message) is covered above; this arm has the
        // opposite shape on purpose (#353): dropping the entry would keep it
        // out of configureddevices, which is the web UI's only source of
        // devices, leaving the operator no way to edit the entry at fault.
        //
        // The assertion that matters is the CLEAR. Replacing the warn-and-skip
        // with `*field.out = value;` -- which restores the #398 bug for every
        // device already on disk, the larger population -- still registers the
        // device, so registration alone proves nothing. The site
        // getters are NotConnected here (#3921), so the factory's startup WARN
        // is read: it names the latitude as missing, and only the latitude.
        const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
        std::string original;
        if (std::filesystem::exists(persisted)) {
            std::ifstream in(persisted);
            original.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        }
        nlohmann::json entries = nlohmann::json::array();
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9633},
                           {"connectionType", "serial"},
                           {"portPath", "/dev/ttyUSB8"},
                           {"baudRate", 9600},
                           {"siteLatitude", 200.0},
                           {"siteLongitude", 172.6}});
        std::filesystem::create_directories(persisted.parent_path());
        {
            std::ofstream out(persisted, std::ios::trunc);
            out << entries.dump();
        }

        std::vector<std::string> warnings;
        std::mutex warnings_mutex;
        auto previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) {
                    std::lock_guard<std::mutex> lock(warnings_mutex);
                    warnings.emplace_back(message);
                }
            });
        alpacahttp::Router startup_router;
        const auto device =
            alpacacore::management::DeviceRegistry::instance().get_device(alpacacore::DeviceType::Telescope, 9633);
        alpacacore::logging::set_log_sink(previous_sink);

        const auto restore_original = [&] {
            std::ofstream restore(persisted, std::ios::trunc);
            restore << (original.empty() ? std::string("[]") : original);
        };
        restore_original();
        remove_device(startup_router, "skywatcher", "telescope", 9633);
        restore_original();

        // Registered despite the bad coordinate, which did NOT reach the driver.
        // The valid sibling on the same entry is still applied: the skip is per
        // field, so the WARN does not say "no site coordinates".
        EXPECT(device != nullptr);
        EXPECT(std::any_of(warnings.begin(), warnings.end(), [](const std::string& w) {
            return w.find("telescope 9633 has no site latitude;") != std::string::npos;
        }));
    }
    {
        // issue #408 (second item): the startup WARN for a half-configured
        // persisted entry names the half that is missing. Two entries, one
        // with only a latitude and one with only a longitude, loaded by a
        // fresh Router while the log sink is captured; the text is pinned so
        // swapping the two arms cannot pass.
        const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
        std::string original;
        if (std::filesystem::exists(persisted)) {
            std::ifstream in(persisted);
            original.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        }
        nlohmann::json entries = nlohmann::json::array();
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9631},
                           {"connectionType", "serial"},
                           {"portPath", "/dev/ttyUSB8"},
                           {"baudRate", 9600},
                           {"siteLatitude", 51.477833}});
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9632},
                           {"connectionType", "serial"},
                           {"portPath", "/dev/ttyUSB9"},
                           {"baudRate", 9600},
                           {"siteLongitude", -0.0015}});
        std::filesystem::create_directories(persisted.parent_path());
        {
            std::ofstream out(persisted, std::ios::trunc);
            out << entries.dump();
        }
        std::vector<std::string> warnings;
        std::mutex warnings_mutex;
        auto previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) {
                    std::lock_guard<std::mutex> lock(warnings_mutex);
                    warnings.emplace_back(message);
                }
            });
        alpacahttp::Router half_router;
        static_cast<void>(route_request(half_router, "GET", "/management/v1/configureddevices"));
        alpacacore::logging::set_log_sink(previous_sink);
        const auto restore_original = [&] {
            std::ofstream restore(persisted, std::ios::trunc);
            restore << (original.empty() ? std::string("[]") : original);
        };
        restore_original();
        remove_device(half_router, "skywatcher", "telescope", 9631);
        remove_device(half_router, "skywatcher", "telescope", 9632);
        restore_original();
        bool lat_only = false;
        bool lon_only = false;
        const std::string refusal = "; it connects but refuses to point until the site is set";
        for (const auto& w : warnings) {
            if (w.find("telescope 9631 has no site longitude" + refusal) != std::string::npos) {
                lat_only = true;
            }
            if (w.find("telescope 9632 has no site latitude" + refusal) != std::string::npos) {
                lon_only = true;
            }
        }
        EXPECT(lat_only);
        EXPECT(lon_only);
    }
    {
        // case: persisted deviceType with a control byte is escaped in the log
        // sanitize_device_config() logs the deviceType of an entry the catalog
        // does not recognise, and only the persisted-config load reaches it with
        // text the file's author chose: a control byte must be logged as \xNN.
        // Scratch working directory: the real config is never written.
        const ScopedCwd scratch;
        const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
        std::filesystem::create_directories(persisted.parent_path());
        {
            std::ofstream out(persisted, std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "bisque"},
                                           {"deviceType", std::string("tele\x1b[31mscope")},
                                           {"deviceNumber", 9711}}})
                       .dump();
        }
        std::vector<std::string> captured;
        std::mutex captured_mutex;
        struct LoggingRestore {
            alpacacore::logging::LogLevel level = alpacacore::logging::get_log_level();
            alpacacore::logging::LogSink sink = alpacacore::logging::get_log_sink();
            ~LoggingRestore() {
                alpacacore::logging::set_log_sink(sink);
                alpacacore::logging::set_log_level(level);
            }
        } logging_restore;
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Debug);
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel, std::string_view, std::string_view message) {
                std::lock_guard<std::mutex> lock(captured_mutex);
                captured.emplace_back(message);
            });
        {
            alpacahttp::Router startup_router;
            route_request(startup_router, "GET", "/management/v1/configureddevices");
        }
        alpacacore::logging::set_log_sink(logging_restore.sink);
        bool escaped_logged = false;
        bool raw_logged = false;
        {
            std::lock_guard<std::mutex> lock(captured_mutex);
            for (const auto& line : captured) {
                if (line.find("sanitize_device_config: device type \"tele\\x1b[31mscope\"") != std::string::npos) {
                    escaped_logged = true;
                }
                if (line.find('\x1b') != std::string::npos) {
                    raw_logged = true;
                    std::cerr << "raw ESC in log line: " << line << "\n";
                }
            }
        }
        EXPECT(escaped_logged);
        EXPECT(!raw_logged);
    }
    {
        // Issue #380: the portPath / host / connectionType checks follow the
        // same source rule as the site-coordinate check above. All three used
        // to `return false` regardless of source, so a persisted entry with an
        // empty portPath vanished from the web UI at startup -- the exact
        // failure the rule exists to prevent, and the one an operator is most
        // likely to hit, since the port path is what goes wrong after a USB
        // device is renamed.
        const std::filesystem::path persisted = std::filesystem::path("config") / "registered_devices.json";
        std::string original;
        if (std::filesystem::exists(persisted)) {
            std::ifstream in(persisted);
            original.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        }

        // One entry per check. Site coordinates are present throughout so a
        // failure here cannot be the #274 rule firing instead.
        nlohmann::json entries = nlohmann::json::array();
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9640},
                           {"connectionType", "serial"},
                           {"portPath", ""},
                           {"baudRate", 9600},
                           {"siteLatitude", 51.477833},
                           {"siteLongitude", -0.0015}});
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9641},
                           {"connectionType", "network"},
                           {"host", ""},
                           {"siteLatitude", 51.477833},
                           {"siteLongitude", -0.0015}});
        entries.push_back({{"vendor", "skywatcher"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9642},
                           {"connectionType", "carrier-pigeon"},
                           {"portPath", "/dev/ttyUSB8"},
                           {"baudRate", 9600},
                           {"siteLatitude", 51.477833},
                           {"siteLongitude", -0.0015}});
#ifdef ALPACACORE_ENABLE_ZWO
        // An entry with no connectionType key: the off-UI path (hand-edited,
        // or written by a non-web-UI client, since the form always sets the
        // field). ZWO reads it as auto like the other mount arms (#508 item 3),
        // so it registers and logs no connectionType WARN.
        entries.push_back({{"vendor", "zwo"}, {"deviceType", "telescope"}, {"deviceNumber", 9644}});
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
        // Review finding: the bisque branch has no connectionType at all --
        // it is TCP-only -- and its host check was the one telescope branch
        // still doing an inline `return false`, so a persisted entry with an
        // empty host was dropped at startup while the other six were kept.
        entries.push_back({{"vendor", "bisque"}, {"deviceType", "telescope"}, {"deviceNumber", 9646}, {"host", ""}});
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        // #2220: OnStep takes "network" too; a persisted one with an empty
        // host is warned about and registered (#380), not dropped.
        entries.push_back({{"vendor", "onstep"},
                           {"deviceType", "telescope"},
                           {"deviceNumber", 9645},
                           {"connectionType", "network"},
                           {"host", ""}});
#endif
        std::filesystem::create_directories(persisted.parent_path());
        {
            std::ofstream out(persisted, std::ios::trunc);
            out << entries.dump();
        }

        std::vector<std::string> warnings;
        std::mutex warnings_mutex;
        auto previous_sink = alpacacore::logging::get_log_sink();
        alpacacore::logging::set_log_sink(
            [&](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn) {
                    std::lock_guard<std::mutex> lock(warnings_mutex);
                    warnings.emplace_back(message);
                }
            });
        alpacahttp::Router startup_router;
        const auto listed_json = nlohmann::json::parse(
            route_request(startup_router, "GET", "/management/v1/configureddevices").body(), nullptr, false);
        alpacacore::logging::set_log_sink(previous_sink);

        // Restore before anything that can abort, and not from a destructor:
        // EXPECT is abort(), which neither unwinds nor runs a scope guard.
        const auto restore_original = [&] {
            std::ofstream restore(persisted, std::ios::trunc);
            restore << (original.empty() ? std::string("[]") : original);
        };
        restore_original();
        remove_device(startup_router, "skywatcher", "telescope", 9640);
        remove_device(startup_router, "skywatcher", "telescope", 9641);
        remove_device(startup_router, "skywatcher", "telescope", 9642);
#ifdef ALPACACORE_ENABLE_ZWO
        remove_device(startup_router, "zwo", "telescope", 9644);
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
        remove_device(startup_router, "bisque", "telescope", 9646);
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        remove_device(startup_router, "onstep", "telescope", 9645);
#endif
        restore_original();

        EXPECT(!listed_json.is_discarded() && listed_json.contains("Value") && listed_json["Value"].is_array());
        std::vector<int> expected_listed = {9640, 9641, 9642};
#ifdef ALPACACORE_ENABLE_ZWO
        expected_listed.push_back(9644);
#endif
#ifdef ALPACACORE_ENABLE_BISQUE
        expected_listed.push_back(9646);
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        expected_listed.push_back(9645);
#endif
        for (int device_number : expected_listed) {
            bool found = false;
            for (const auto& entry : listed_json["Value"]) {
                if (entry.value("DeviceType", "") == "Telescope" && entry.value("DeviceNumber", -1) == device_number) {
                    found = true;
                }
            }
            EXPECT(found);
        }

        // Each registration is accompanied by a WARN that names the reason, so
        // "registered anyway" never means "registered silently". The
        // connection-type line is distinct: that entry is not merely warned
        // about, it is normalised to serial, and the log has to say so or the
        // operator cannot explain the connect error they then get.
        bool warned_port = false;
        bool warned_host = false;
        bool warned_conn_type = false;
        for (const auto& w : warnings) {
            if (w.find("telescope 9640") != std::string::npos &&
                w.find("Serial port path is required") != std::string::npos) {
                warned_port = true;
            }
            if (w.find("telescope 9641") != std::string::npos &&
                w.find("Host IP address is required") != std::string::npos) {
                warned_host = true;
            }
            // The fallback VALUE is the judgement this whole change rests on:
            // "serial" makes the connect fail on the port path, while "auto"
            // would auto-probe and attach to whatever mount answers. Nothing
            // pinned it, so flipping the helper to "auto" kept the suite
            // green -- assert the fragment, not just that a WARN happened.
            if (w.find("telescope 9642") != std::string::npos &&
                w.find("has connectionType \"carrier-pigeon\"") != std::string::npos &&
                w.find("treating it as \"serial\"") != std::string::npos) {
                warned_conn_type = true;
            }
        }
        EXPECT(warned_port);
        EXPECT(warned_host);
        EXPECT(warned_conn_type);

#ifdef ALPACACORE_ENABLE_BISQUE
        bool warned_bisque_host = false;
#endif
#ifdef ALPACACORE_ENABLE_ZWO
        bool warned_zwo_empty = false;  // must stay false: empty is auto (#508 item 3)
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        bool warned_onstep_network = false;
#endif
        for (const auto& w : warnings) {
#ifdef ALPACACORE_ENABLE_BISQUE
            if (w.find("telescope 9646") != std::string::npos &&
                w.find("Host is required for Bisque/TheSkyX connection") != std::string::npos) {
                warned_bisque_host = true;
            }
#endif
#ifdef ALPACACORE_ENABLE_ZWO
            // Match the normalisation line's own distinctive wording, not a
            // bare "serial". ZWO must NOT emit it for an empty type.
            if (w.find("telescope 9644") != std::string::npos && w.find("has connectionType") != std::string::npos) {
                warned_zwo_empty = true;
            }
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
            if (w.find("telescope 9645") != std::string::npos &&
                w.find("Host IP address is required") != std::string::npos) {
                warned_onstep_network = true;
            }
#endif
        }
#ifdef ALPACACORE_ENABLE_BISQUE
        EXPECT(warned_bisque_host);
#endif
#ifdef ALPACACORE_ENABLE_ZWO
        EXPECT(!warned_zwo_empty);
#endif
#ifdef ALPACACORE_ENABLE_ONSTEP
        EXPECT(warned_onstep_network);
#endif
    }
    {
        // The other half of the rule, unchanged: the same three configs are
        // still rejected outright when they arrive through the API, where the
        // caller can fix them and nothing has been written to disk yet.
        alpacahttp::Router router;
        const nlohmann::json base = {{"vendor", "skywatcher"},
                                     {"deviceType", "telescope"},
                                     {"deviceNumber", 9643},
                                     {"siteLatitude", 51.477833},
                                     {"siteLongitude", -0.0015}};
        const auto reject = [&router](nlohmann::json body, const std::string& expected) {
            const auto response = route_request(router, "POST", "/management/v1/configuredevice", body.dump());
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ErrorNumber", 0) != 0);
            EXPECT(json.value("ErrorMessage", "").find(expected) != std::string::npos);
        };

        nlohmann::json no_port = base;
        no_port["connectionType"] = "serial";
        no_port["portPath"] = "";
        reject(no_port, "Serial port path is required");

        nlohmann::json no_host = base;
        no_host["connectionType"] = "network";
        no_host["host"] = "";
        reject(no_host, "Host IP address is required");

        nlohmann::json bad_type = base;
        bad_type["connectionType"] = "carrier-pigeon";
        bad_type["portPath"] = "/dev/ttyUSB8";
        reject(bad_type, "Invalid connection type");

#ifdef ALPACACORE_ENABLE_BISQUE
        // Bisque has no connectionType and no portPath: its host is the whole
        // config, so it gets its own API case rather than a variant of base.
        reject({{"vendor", "bisque"}, {"deviceType", "telescope"}, {"deviceNumber", 9647}, {"host", ""}},
               "Host is required for Bisque/TheSkyX connection");
#endif
#ifdef ALPACACORE_ENABLE_CELESTRON
        // The focus motor has no auto-detect, so the API refuses it without a port (issue #896).
        reject({{"vendor", "celestron"}, {"deviceType", "focuser"}, {"deviceNumber", 9648}, {"portPath", ""}},
               "Serial port path is required for the Celestron focus motor");
        // The dew heater controller auto-detects; Manual (serial) names the port, so it needs one.
        reject({{"vendor", "celestron"},
                {"deviceType", "switch"},
                {"deviceNumber", 9649},
                {"connectionType", "serial"},
                {"portPath", ""}},
               "Serial port path is required when Connection is Manual");
#endif
    }

#endif

#ifdef ALPACACORE_ENABLE_ONSTEP
    {
        // onstep / telescope — same mountIndex allowlist gap class as
        // ioptron/synscan above. #2220: host and tcpPort are declared fields
        // now (the network connection type), so every field of a network
        // entry survives, the unused serial ones included (ADR 0004).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "onstep"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9622},
                                           {"connectionType", "network"},
                                           {"host", "192.168.0.1"},
                                           {"tcpPort", 9996},
                                           {"responseTimeoutMs", 3000},
                                           {"portPath", "/dev/ttyACM0"},
                                           {"baudRate", 9600},
                                           {"mountIndex", 1}},
                                          "Telescope", 9622);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("connectionType", "") == "network");
        EXPECT(cfg.value("host", "") == "192.168.0.1");
        EXPECT(cfg.value("tcpPort", -1) == 9996);
        EXPECT(cfg.value("responseTimeoutMs", -1) == 3000);
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM0");
        EXPECT(cfg.value("baudRate", -1) == 9600);
        EXPECT(cfg.value("mountIndex", -1) == 1);
        remove_device(router, "onstep", "telescope", 9622);
    }
    {
        // case: onstep focuser config round-trips
        // #2223: the focuser shares the telescope's connection fields and adds focuserNumber; every field of a
        // serial entry survives the sanitizer, the unused network ones included (ADR 0004).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "onstep"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9629},
                                           {"connectionType", "serial"},
                                           {"portPath", "/dev/ttyACM0"},
                                           {"baudRate", 19200},
                                           {"host", "192.168.0.2"},
                                           {"tcpPort", 9997},
                                           {"responseTimeoutMs", 2500},
                                           {"mountIndex", 1},
                                           {"focuserNumber", 4}},
                                          "Focuser", 9629);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "onstep");
        EXPECT(cfg.value("connectionType", "") == "serial");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM0");
        EXPECT(cfg.value("baudRate", -1) == 19200);
        EXPECT(cfg.value("host", "") == "192.168.0.2");
        EXPECT(cfg.value("tcpPort", -1) == 9997);
        EXPECT(cfg.value("responseTimeoutMs", -1) == 2500);
        EXPECT(cfg.value("mountIndex", -1) == 1);
        EXPECT(cfg.value("focuserNumber", -1) == 4);
        remove_device(router, "onstep", "focuser", 9629);
    }
    {
        // case: onstep rotator config round-trips
        // #2221: the rotator shares the telescope's connection fields; every field of a network entry survives the
        // sanitizer, the unused serial ones included (ADR 0004).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "onstep"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9630},
                                           {"connectionType", "network"},
                                           {"portPath", "/dev/ttyACM1"},
                                           {"baudRate", 38400},
                                           {"host", "192.168.0.3"},
                                           {"tcpPort", 9996},
                                           {"responseTimeoutMs", 1500},
                                           {"mountIndex", 2}},
                                          "Rotator", 9630);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "onstep");
        EXPECT(cfg.value("connectionType", "") == "network");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyACM1");
        EXPECT(cfg.value("baudRate", -1) == 38400);
        EXPECT(cfg.value("host", "") == "192.168.0.3");
        EXPECT(cfg.value("tcpPort", -1) == 9996);
        EXPECT(cfg.value("responseTimeoutMs", -1) == 1500);
        EXPECT(cfg.value("mountIndex", -1) == 2);
        remove_device(router, "onstep", "rotator", 9630);
    }
    {
        // case: onstep switch config round-trips
        // #2222: the switch shares the telescope's connection fields; every field of an auto entry survives the
        // sanitizer, the unused serial and network ones included (ADR 0004).
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "onstep"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9631},
                                           {"connectionType", "auto"},
                                           {"portPath", "/dev/ttyUSB3"},
                                           {"baudRate", 57600},
                                           {"host", "192.168.0.4"},
                                           {"tcpPort", 9997},
                                           {"responseTimeoutMs", 3000},
                                           {"mountIndex", 3}},
                                          "Switch", 9631);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("vendor", "") == "onstep");
        EXPECT(cfg.value("connectionType", "") == "auto");
        EXPECT(cfg.value("portPath", "") == "/dev/ttyUSB3");
        EXPECT(cfg.value("baudRate", -1) == 57600);
        EXPECT(cfg.value("host", "") == "192.168.0.4");
        EXPECT(cfg.value("tcpPort", -1) == 9997);
        EXPECT(cfg.value("responseTimeoutMs", -1) == 3000);
        EXPECT(cfg.value("mountIndex", -1) == 3);
        remove_device(router, "onstep", "switch", 9631);
    }
#endif

#ifdef ALPACACORE_ENABLE_BISQUE
    {
        // bisque / telescope (TheSkyX TCP)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "bisque"},
                                           {"deviceType", "telescope"},
                                           {"deviceNumber", 9617},
                                           {"host", "skyx.test"},
                                           {"tcpPort", 3041}},
                                          "Telescope", 9617);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("host", "") == "skyx.test");
        EXPECT(cfg.value("tcpPort", -1) == 3041);
        remove_device(router, "bisque", "telescope", 9617);
    }
#endif
}
