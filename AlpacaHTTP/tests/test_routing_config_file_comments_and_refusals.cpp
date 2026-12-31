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

void run_config_file_comments_and_refusals() {
    // Saving a setting keeps the trailing comment of the line it replaces
    // (the help text default.yaml ships), and a '#' inside a quoted old value
    // is data, not a comment.
    {
        char path_template[] = "/tmp/alpacahttp_test_routing_comments_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "http:\n"
                   "  host_check_enabled: false  # help text\n"
                   "  allowed_hosts: \"\"\n"
                   "server:\n"
                   "  location: \"Obs #2\"\n"
                   "  profile_name: \"Old\"   # shown in the UI\n";
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        const auto put = [&router](const std::string& body) {
            return route_with_host(router, "PUT", "/management/v1/description", std::nullopt, body);
        };
        EXPECT(put(R"({"HostCheckEnabled": true, "AllowedHosts": ".lan", "Location": "Roof", "ProfileName": "New"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        const std::string text = buf.str();
        EXPECT(text.find("  host_check_enabled: \"true\"  # help text\n") != std::string::npos);
        EXPECT(text.find("  allowed_hosts: \".lan\"\n") != std::string::npos);
        EXPECT(text.find("  location: \"Roof\"\n") != std::string::npos);
        EXPECT(text.find("  profile_name: \"New\"   # shown in the UI\n") != std::string::npos);
        EXPECT(text.find("Obs") == std::string::npos);

        alpacahttp::Config reloaded;
        EXPECT(reloaded.load(config_path));
        EXPECT(reloaded.host_check_enabled());
        EXPECT((reloaded.allowed_hosts() == std::vector<std::string>{".lan"}));
        EXPECT(reloaded.location() == "Roof");
        EXPECT(reloaded.profile_name() == "New");
        std::remove(config_path.c_str());
    }

    // A blank line or a column-0 comment inside a section does not end it: the
    // existing key is updated in place and no duplicate key is appended.
    {
        const char* const kGaps[] = {"\n", "# note\n"};
        for (const char* gap : kGaps) {
            char path_template[] = "/tmp/alpacahttp_test_routing_gap_XXXXXX";
            int fd = ::mkstemp(path_template);
            EXPECT(fd >= 0);
            ::close(fd);
            const std::string config_path = path_template;
            {
                std::ofstream out(config_path);
                out << "http:\n"
                       "  host_check_enabled: false\n"
                    << gap
                    << "  allowed_hosts: \"\"\n"
                       "\n"
                       "# next section\n"
                       "server:\n"
                       "  location: \"Old\"\n";
            }
            alpacahttp::Router router;
            router.set_config_path(config_path);
            EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt,
                                   R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})")
                       .status_code() == 200);
            std::ifstream in(config_path);
            std::stringstream buf;
            buf << in.rdbuf();
            const std::string text = buf.str();
            const auto count = [&text](const std::string& needle) {
                std::size_t n = 0;
                for (auto pos = text.find(needle); pos != std::string::npos; pos = text.find(needle, pos + 1)) {
                    ++n;
                }
                return n;
            };
            EXPECT(count("host_check_enabled:") == 1);
            EXPECT(count("allowed_hosts:") == 1);
            EXPECT(text.find("  allowed_hosts: \".lan\"\n\n# next section\nserver:\n") != std::string::npos);
            std::remove(config_path.c_str());
        }
    }

    // A key indented with a tab (not valid YAML indentation, but a hand edit
    // can leave one) stays inside its section (issue #2087). The writer read
    // the tab as column 0: it ended the section there, appended both keys
    // above that line and left the old allowed_hosts below it as a duplicate.
    // The writer and the reader must agree, so the file is read back too.
    {
        // case: a tab-indented key stays inside its config section
        char path_template[] = "/tmp/alpacahttp_test_routing_tab_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "http:\n"
                   "\thost_check_enabled: false  # tabbed\n"
                   "  allowed_hosts: \"\"\n"
                   "server:\n"
                   "  location: \"Old\"\n";
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt,
                               R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        EXPECT(buf.str() ==
               "http:\n"
               "\thost_check_enabled: \"true\"  # tabbed\n"
               "  allowed_hosts: \".lan\"\n"
               "server:\n"
               "  location: \"Old\"\n");
        alpacahttp::Config reloaded;
        EXPECT(reloaded.load(config_path));
        EXPECT(reloaded.host_check_enabled());
        EXPECT((reloaded.allowed_hosts() == std::vector<std::string>{".lan"}));
        EXPECT(reloaded.location() == "Old");
        std::remove(config_path.c_str());
    }

    // A key missing from an existing section is added after the section's last
    // content line, ahead of its trailing blank and comment lines.
    {
        char path_template[] = "/tmp/alpacahttp_test_routing_append_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "http:\n"
                   "  host_check_enabled: false\n"
                   "\n"
                   "# next section\n"
                   "server:\n"
                   "  location: \"Old\"\n";
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt,
                               R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        const std::string text = buf.str();
        EXPECT(text.find("  allowed_hosts: \".lan\"\n\n# next section\nserver:") != std::string::npos);
        std::remove(config_path.c_str());
    }

    // Keys for a section the file lacks go under that section's new header,
    // not into the section the file ends with.
    {
        char path_template[] = "/tmp/alpacahttp_test_routing_new_section_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "server:\n"
                   "  location: \"Old\"\n";
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt,
                               R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        EXPECT(buf.str() ==
               "server:\n"
               "  location: \"Old\"\n"
               "\n"
               "http:\n"
               "  host_check_enabled: \"true\"\n"
               "  allowed_hosts: \".lan\"\n");
        std::remove(config_path.c_str());
    }

    // A lone double quote inside a plain old value does not hide its comment.
    {
        char path_template[] = "/tmp/alpacahttp_test_routing_lone_quote_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "server:\n"
                   "  location: 8\" Dob  # note\n";
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt, R"({"Location": "Roof"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        EXPECT(buf.str().find("  location: \"Roof\"  # note\n") != std::string::npos);
        std::remove(config_path.c_str());
    }

    // A single-quoted old value protects its '#' like a double-quoted one; a
    // single quote inside a plain value does not.
    // The second row's comment starts at its first '#', so "#2  # note" is kept whole.
    const char* const kQuoteRows[][2] = {{"  location: 'Obs #2'  # note\n", "  location: \"Roof\"  # note\n"},
                                         {"  location: Bob's #2  # note\n", "  location: \"Roof\" #2  # note\n"}};
    for (const auto& row : kQuoteRows) {
        char path_template[] = "/tmp/alpacahttp_test_routing_single_quote_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        {
            std::ofstream out(config_path);
            out << "server:\n" << row[0];
        }
        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(route_with_host(router, "PUT", "/management/v1/description", std::nullopt, R"({"Location": "Roof"})")
                   .status_code() == 200);
        std::ifstream in(config_path);
        std::stringstream buf;
        buf << in.rdbuf();
        EXPECT(buf.str() == std::string("server:\n") + row[1]);
        std::remove(config_path.c_str());
    }

#ifdef ALPACACORE_ENABLE_WEEWX
    // open-astro#731: the WeeWX refusals keep the router arm's exact text on
    // the API path, and a persisted entry that breaks one is still not
    // registered (listed as failed to load, so it stays editable). The first
    // three rows were green before the arm moved into the catalog and pin the
    // texts and outcome across it; the fourth pins the factory's INT_MAX bound
    // on pollIntervalSeconds, which keeps the int domain the arm read it in,
    // and the last two pin the 60000 ms cap on timeoutMs (open-astro#1718).
    {
        const char* const kBadConfigs[][2] = {
            {R"({"pollIntervalSeconds":300,"timeoutMs":2500})", "WeeWX observing conditions requires weewxUrl"},
            {R"({"weewxUrl":"http://weewx.test:8998/current.json","pollIntervalSeconds":0})",
             "pollIntervalSeconds must be greater than 0"},
            {R"({"weewxUrl":"http://weewx.test:8998/current.json","timeoutMs":0})", "timeoutMs must be greater than 0"},
            {R"({"weewxUrl":"http://weewx.test:8998/current.json","pollIntervalSeconds":10000000000})",
             "pollIntervalSeconds must be at most 2147483647"},
            {R"({"weewxUrl":"http://weewx.test:8998/current.json","timeoutMs":10000000000})",
             "timeoutMs must be at most 60000"},
            {R"({"weewxUrl":"http://weewx.test:8998/current.json","timeoutMs":60001})",
             "timeoutMs must be at most 60000"},
        };
        int number = 9265;
        for (const auto& bad : kBadConfigs) {
            nlohmann::json entry = nlohmann::json::parse(bad[0]);
            entry.update({{"vendor", "weewx"}, {"deviceType", "observingconditions"}, {"deviceNumber", ++number}});

            alpacahttp::Router router;
            const auto api = api_attempt(router, entry, "ObservingConditions");
            EXPECT(!api.ok);
            EXPECT(api.message == bad[1]);
            EXPECT(api.error_number == 0x401);  // InvalidValue
            EXPECT(listed_entry(router, "ObservingConditions", number).is_null());

            const auto persisted = persisted_attempt(entry, "ObservingConditions");
            EXPECT(!persisted.listed);
            EXPECT(persisted.failed_listed);
        }
    }
#else
    // open-astro#731: with the vendor built out, the catalog path reports the
    // deleted arm's exact text.
    {
        alpacahttp::Router router;
        const auto off = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"weewx","deviceType":"observingconditions","deviceNumber":9264,)"
                                  R"("weewxUrl":"http://weewx.test:8998/current.json"})"),
            "ObservingConditions");
        EXPECT(!off.ok);
        EXPECT(off.message == "WeeWX support not enabled. Rebuild with -DALPACACORE_ENABLE_WEEWX=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "ObservingConditions", 9264).is_null());
    }
#endif

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
    {
        // case: configuredevice refuses a remotealpaca upstream that is this server (decision 0023 rule 4)
        // The router knows the port the server listens on (here 6800) and that it binds every address, so a proxied
        // device whose upstream is 127.0.0.1:6800 would call itself: refused when configured, and not registered.
        // Another port of the same host is another server.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "observingconditions"},
                                     {"deviceNumber", 9631},
                                     {"upstreamHost", "127.0.0.1"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "ObservingConditions");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "ObservingConditions", 9631).is_null());

        nlohmann::json other = loop;
        other["upstreamPort"] = 6801;
        EXPECT(api_attempt(router, other, "ObservingConditions").ok);
        remove_device(router, "remotealpaca", "observingconditions", 9631);
    }
    {
        // case: configuredevice refuses a remotealpaca safetymonitor upstream that is this server (#1753)
        // Decision 0023 rule 4, as for the observing conditions above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "safetymonitor"},
                                     {"deviceNumber", 9633},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "SafetyMonitor");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "SafetyMonitor", 9633).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca rotator upstream that is this server (#2708)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "rotator"},
                                     {"deviceNumber", 9659},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Rotator");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Rotator", 9659).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca filterwheel upstream that is this server (#1753)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "filterwheel"},
                                     {"deviceNumber", 9641},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "FilterWheel");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "FilterWheel", 9641).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca switch upstream that is this server (#1753)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "switch"},
                                     {"deviceNumber", 9641},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Switch");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Switch", 9641).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca telescope upstream that is this server (#2710)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "telescope"},
                                     {"deviceNumber", 9661},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Telescope");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Telescope", 9661).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca focuser upstream that is this server (#1753)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "focuser"},
                                     {"deviceNumber", 9635},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Focuser");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Focuser", 9635).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca camera upstream that is this server (#2703)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "camera"},
                                     {"deviceNumber", 9684},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Camera");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Camera", 9684).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca dome upstream that is this server (#2705)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "dome"},
                                     {"deviceNumber", 9671},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "Dome");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "Dome", 9671).is_null());
    }
    {
        // case: configuredevice refuses a remotealpaca cover calibrator upstream that is this server (#2704)
        // Decision 0023 rule 4, as for the other proxied devices above.
        alpacahttp::Router router(alpacahttp::Router::CatalogExtension{}, 6800);
        const nlohmann::json loop = {{"vendor", "remotealpaca"},
                                     {"deviceType", "covercalibrator"},
                                     {"deviceNumber", 9674},
                                     {"upstreamHost", "localhost"},
                                     {"upstreamPort", 6800}};
        const auto refused = api_attempt(router, loop, "CoverCalibrator");
        EXPECT(!refused.ok);
        EXPECT(refused.message.find("is this server") != std::string::npos);
        EXPECT(listed_entry(router, "CoverCalibrator", 9674).is_null());
    }
#endif

    // case: invalid saved SVBONY indices stay editable without selecting camera zero
    for (const auto& index : nlohmann::json::array({"1", true, 1.5})) {
        const nlohmann::json entry = {
            {"vendor", "svbony"}, {"deviceType", "camera"}, {"deviceNumber", 9269}, {"cameraIndex", index}};
        const auto saved = persisted_attempt(entry, "Camera");
#ifdef ALPACACORE_ENABLE_SVBONY
        EXPECT(saved.listed);
        EXPECT(saved.config.is_object() && saved.config.at("cameraIndex") == -1);
        EXPECT(any_warning_contains(saved.warnings, "cameraIndex"));
        auto pinned = entry;
        pinned["serialNumber"] = "main";
        pinned["cameraName"] = 11;
        const auto repaired = persisted_attempt(pinned, "Camera");
        EXPECT(repaired.listed);
        EXPECT(repaired.config.is_object() && repaired.config.value("cameraIndex", -1) == 0);
        EXPECT(repaired.config.is_object() && repaired.config.value("serialNumber", "") == "main");
        EXPECT(!repaired.config.contains("cameraName"));
        EXPECT(any_warning_contains(repaired.warnings, "cameraName"));
        pinned["serialNumber"] = 42;
        pinned.erase("cameraIndex");
        const auto malformed = persisted_attempt(pinned, "Camera");
        EXPECT(malformed.listed);
        EXPECT(malformed.config.is_object() && !malformed.config.contains("serialNumber"));
        EXPECT(malformed.config.is_object() && malformed.config.at("cameraIndex") == -1);
        EXPECT(any_warning_contains(malformed.warnings, "serialNumber"));
#else
        EXPECT(!saved.listed);
        EXPECT(saved.failed_listed);
        EXPECT(any_warning_contains(saved.warnings, "SVBONY support not enabled"));
#endif
    }

#ifdef ALPACACORE_ENABLE_SVBONY
    // The catalog's Int field refuses what the deleted arm's get<int>()
    // truncated (1.5) or coerced (true): not registered, InvalidValue.
    {
        const char* const kBadIndexes[] = {"1.5", "true", "\"1\""};
        int number = 9266;
        for (const char* bad : kBadIndexes) {
            nlohmann::json entry = nlohmann::json::parse(std::string(R"({"cameraIndex":)") + bad + "}");
            entry.update({{"vendor", "svbony"}, {"deviceType", "camera"}, {"deviceNumber", ++number}});
            alpacahttp::Router router;
            const auto api = api_attempt(router, entry, "Camera");
            EXPECT(!api.ok);
            EXPECT(api.message.find("cameraIndex") != std::string::npos);
            EXPECT(api.error_number == 0x401);  // InvalidValue
            EXPECT(listed_entry(router, "Camera", number).is_null());
        }
    }
#else
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json::parse(R"({"vendor":"svbony","deviceType":"camera","deviceNumber":9265})"),
            "Camera");
        EXPECT(!off.ok);
        EXPECT(off.message == "SVBONY support not enabled. Rebuild with -DALPACACORE_ENABLE_SVBONY=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Camera", 9265).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_ZWO
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: zwo camera vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"zwo","deviceType":"camera","deviceNumber":9266,"cameraIndex":0})"),
            "Camera");
        EXPECT(!off.ok);
        EXPECT(off.message == "ZWO support not enabled. Rebuild with -DALPACACORE_ENABLE_ZWO=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Camera", 9266).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_GPHOTO
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: gphoto vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json::parse(R"({"vendor":"gphoto","deviceType":"camera","deviceNumber":9264})"),
            "Camera");
        EXPECT(!off.ok);
        EXPECT(off.message == "gphoto support not enabled. Rebuild with -DALPACACORE_ENABLE_GPHOTO=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Camera", 9264).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_BISQUE
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: Bisque vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json{{"vendor", "bisque"}, {"deviceType", "telescope"}, {"deviceNumber", 9268}},
            "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "Bisque support not enabled. Rebuild with -DALPACACORE_ENABLE_BISQUE=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Telescope", 9268).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_CELESTRON
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: Celestron vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json{{"vendor", "celestron"}, {"deviceType", "telescope"}, {"deviceNumber", 9272}},
            "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "Celestron support not enabled. Rebuild with -DALPACACORE_ENABLE_CELESTRON=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Telescope", 9272).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_SYNSCAN
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: SynScan vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json{{"vendor", "synscan"}, {"deviceType", "telescope"}, {"deviceNumber", 9273}},
            "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "Sky-Watcher support not enabled. Rebuild with -DALPACACORE_ENABLE_SYNSCAN=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Telescope", 9273).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_QHY
    // With the vendor built out, the catalog path reports the deleted arms' text.
    {
        // case: QHY vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router,
            nlohmann::json{{"vendor", "qhy"}, {"deviceType", "camera"}, {"deviceNumber", 9274}, {"cameraIndex", 0}},
            "Camera");
        EXPECT(!off.ok);
        EXPECT(off.message == "QHY support not enabled. Rebuild with -DALPACACORE_ENABLE_QHY=ON");
        EXPECT(listed_entry(router, "Camera", 9274).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_ONSTEP
    // With the vendor built out, the catalog path reports the deleted arm's text.
    {
        // case: OnStep vendors-OFF refusal text
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json{{"vendor", "onstep"}, {"deviceType", "telescope"}, {"deviceNumber", 9271}},
            "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "OnStep support not enabled. Rebuild with -DALPACACORE_ENABLE_ONSTEP=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Telescope", 9271).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_RAINBOWASTRO
    {
        // case: Rainbow Astro vendors-OFF refusal text
        // The schema's vendor_label, not the display name's first word ("Rainbow"), names the vendor.
        alpacahttp::Router router;
        const auto off = api_attempt(
            router, nlohmann::json{{"vendor", "rainbowastro"}, {"deviceType", "telescope"}, {"deviceNumber", 9743}},
            "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "Rainbow Astro support not enabled. Rebuild with -DALPACACORE_ENABLE_RAINBOWASTRO=ON");
        EXPECT(off.error_number == 0x400);  // NotImplemented
        EXPECT(listed_entry(router, "Telescope", 9743).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_PLAYERONE
    // With the vendor built out, the catalog path reports the deleted arms' text
    // for each Player One type: the two-word label comes from Schema::vendor_label.
    {
        // case: Player One vendors-OFF refusal text
        alpacahttp::Router router;
        const std::pair<const char*, const char*> types[] = {
            {"camera", "Camera"}, {"filterwheel", "FilterWheel"}, {"switch", "Switch"}};
        for (const auto& [device_type, listed_type] : types) {
            const auto off = api_attempt(
                router, nlohmann::json{{"vendor", "playerone"}, {"deviceType", device_type}, {"deviceNumber", 9265}},
                listed_type);
            EXPECT(!off.ok);
            EXPECT(off.message == "Player One support not enabled. Rebuild with -DALPACACORE_ENABLE_PLAYERONE=ON");
            EXPECT(off.error_number == 0x400);  // NotImplemented
            EXPECT(listed_entry(router, listed_type, 9265).is_null());
        }
    }
#endif

    {
        // case: failed-to-load entries are served by faileddevices, not configureddevices (#576)
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << R"([{"vendor":"nosuchvendor","deviceType":"focuser","deviceNumber":9577}])";
        }
        alpacahttp::Router router;
        const auto configured = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/configureddevices").body(), nullptr, false);
        EXPECT(!configured.is_discarded() && configured.value("ErrorNumber", -1) == 0);
        for (const auto& row : configured["Value"]) {
            EXPECT(!row.value("LoadError", false));
            EXPECT(row.value("UniqueID", "x") != "");
            EXPECT(row.value("Vendor", "") != "nosuchvendor");
        }
        for (const std::string path : {"/management/v1/faileddevices", "/management/faileddevices"}) {
            const auto failed = nlohmann::json::parse(route_request(router, "GET", path).body(), nullptr, false);
            EXPECT(!failed.is_discarded() && failed.value("ErrorNumber", -1) == 0);
            EXPECT(failed["Value"].is_array() && failed["Value"].size() == 1);
            const auto& row = failed["Value"][0];
            EXPECT(row.value("LoadError", false));
            EXPECT(row.value("DeviceName", "") == "nosuchvendor (failed to load)");
            EXPECT(row.value("DeviceType", "") == "focuser");
            EXPECT(row.value("DeviceNumber", -1) == 9577);
            // Decision 0018: a failed-to-load entry keeps the ID stored for it.
            EXPECT(alpacacore::util::is_unique_id(row.value("UniqueID", std::string())));
            EXPECT(row.value("UniqueID", std::string()) == row["Config"].value("uniqueId", std::string("x")));
            EXPECT(row["Config"].value("vendor", "") == "nosuchvendor");
        }
        const auto failed_put = route_request(router, "PUT", "/management/v1/faileddevices", "{}");
        EXPECT(failed_put.status_code() == 405);
        EXPECT(failed_put.get_header("Allow") == "GET");
    }
}
