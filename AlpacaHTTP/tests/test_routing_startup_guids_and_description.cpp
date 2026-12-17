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

void run_startup_guids_and_description() {
    {
        // case: a start drops the sync offset of a rotator no longer configured (#1473)
        // Removal cannot drop it, since the web UI's edit removes and re-adds the
        // entry with the same GUID; the next load does (decisions 0008 and 0018).
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        const std::string configured = alpacacore::util::generate_unique_id();
        const std::string removed = alpacacore::util::generate_unique_id();
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zzz"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9478},
                                           {"uniqueId", configured}}})
                       .dump();
        }
        using alpacacore::util::RotatorSyncOffsetStore;
        EXPECT(RotatorSyncOffsetStore::save(configured, 12.5));
        EXPECT(RotatorSyncOffsetStore::save(removed, 7.0));
        EXPECT(RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_3", 3.0));
        {
            alpacahttp::Router started;
        }
        EXPECT(RotatorSyncOffsetStore::load(configured) == 12.5);
        EXPECT(RotatorSyncOffsetStore::load(removed) == 0.0);
        EXPECT(RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_3") == 3.0);  // not a GUID key: never pruned
    }
    {
        // case: a start asks every device once for its power-on state and says whether it follows a reboot (#300)
        // Decision 0021: the hook runs at the start only, never for a device
        // configured on a running server (the web UI's edit removes and re-adds).
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9482}}})
                       .dump();
        }
        using alpacacore::util::PowerPortStateStore;
        const std::string previous_boot = PowerPortStateStore::set_current_boot_id_for_testing("boot-A");
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        auto& calls = alpacahttp::test_catalog::power_on_calls();
        const auto start = [&] {
            calls.clear();
            {
                alpacahttp::Router started(alpacahttp::test_catalog::add_schema_and_factory);
            }
            registry.unregister_device(alpacacore::DeviceType::Focuser, 9482);
            return calls;
        };
        using Calls = std::vector<std::pair<int, bool>>;
        EXPECT(start() == (Calls{{9482, true}}));   // first start of this boot
        EXPECT(start() == (Calls{{9482, false}}));  // a service restart
        PowerPortStateStore::set_current_boot_id_for_testing("boot-B");
        EXPECT(start() == (Calls{{9482, true}}));  // rebooted

        alpacahttp::Router running(alpacahttp::test_catalog::add_schema_and_factory);
        calls.clear();
        EXPECT(
            api_attempt(running, {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9483}}, "Focuser").ok);
        EXPECT(calls.empty());
        remove_device(running, "zzz", "focuser", 9483);
        registry.unregister_device(alpacacore::DeviceType::Focuser, 9482);
        PowerPortStateStore::set_current_boot_id_for_testing(previous_boot);
    }
    {
        // case: a start drops the saved power port states of a device no longer configured (#300)
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        const std::string configured = alpacacore::util::generate_unique_id();
        const std::string removed = alpacacore::util::generate_unique_id();
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zzz"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9484},
                                           {"uniqueId", configured}}})
                       .dump();
        }
        using alpacacore::util::PowerPortStateStore;
        EXPECT(PowerPortStateStore::save(configured, 0, 100.0));
        EXPECT(PowerPortStateStore::save(removed, 1, 40.0));
        {
            alpacahttp::Router started;
        }
        EXPECT(PowerPortStateStore::load(configured).size() == 1);
        EXPECT(PowerPortStateStore::load(removed).empty());
    }
    {
        // case: a start asks only the entries it gives a first GUID to adopt their old state (#1473)
        // An entry that already holds a GUID was configured after the upgrade, maybe
        // on the number of a device removed earlier; it must not take over what that
        // device saved under its driver-built ID (decisions 0008 and 0018).
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9480}},
                                          {{"vendor", "zzz"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9481},
                                           {"uniqueId", alpacacore::util::generate_unique_id()}}})
                       .dump();
        }
        auto& registry = alpacacore::management::DeviceRegistry::instance();
        const auto unregister = [&] {
            registry.unregister_device(alpacacore::DeviceType::Focuser, 9480);
            registry.unregister_device(alpacacore::DeviceType::Focuser, 9481);
        };
        alpacahttp::test_catalog::adopted_device_numbers().clear();
        {
            alpacahttp::Router started(alpacahttp::test_catalog::add_schema_and_factory);
            EXPECT(alpacahttp::test_catalog::adopted_device_numbers() == std::vector<int>{9480});
        }
        unregister();
        // The first start stored both GUIDs, so a second start asks nobody.
        alpacahttp::test_catalog::adopted_device_numbers().clear();
        {
            alpacahttp::Router again(alpacahttp::test_catalog::add_schema_and_factory);
        }
        EXPECT(alpacahttp::test_catalog::adopted_device_numbers().empty());
        unregister();
    }
    {
        // case: a start that cannot store the new GUIDs asks nobody to adopt (#1473)
        // Moving an offset onto a GUID the device file never kept would orphan it:
        // the next start mints another GUID and prunes the moved one.
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        {
            std::ofstream out(std::filesystem::path("config") / "registered_devices.json", std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9482}}})
                       .dump();
        }
        std::filesystem::permissions("config", std::filesystem::perms::owner_read | std::filesystem::perms::owner_exec);
        alpacahttp::test_catalog::adopted_device_numbers().clear();
        {
            alpacahttp::Router read_only(alpacahttp::test_catalog::add_schema_and_factory);
        }
        std::filesystem::permissions("config", std::filesystem::perms::owner_all);
        EXPECT(alpacahttp::test_catalog::adopted_device_numbers().empty());
        alpacacore::management::DeviceRegistry::instance().unregister_device(alpacacore::DeviceType::Focuser, 9482);
    }
    {
        // case: two configuredevice calls sending one unused GUID do not both keep it (#1471)
        // The first call is held inside its driver's construction, after it chose
        // the GUID and before it stored the entry; the second call must still see
        // the GUID as taken.
        const ScopedCwd scratch;
        struct Gate {
            std::mutex mutex;
            std::condition_variable cv;
            bool entered = false;
            bool released = false;
        };
        auto gate = std::make_shared<Gate>();
        const auto gated_create = [gate](const alpacacore::catalog::DeviceConfig&, int n) {
            if (n == 9483) {
                std::unique_lock<std::mutex> lock(gate->mutex);
                gate->entered = true;
                gate->cv.notify_all();
                gate->cv.wait(lock, [&] { return gate->released; });
            }
            return std::unique_ptr<alpacacore::AlpacaDriver>(new alpacahttp::test_catalog::StubFocuser(n, "gated"));
        };
        alpacahttp::Router router([&](alpacacore::catalog::DeviceCatalog& c) {
            c.add(alpacahttp::test_catalog::make_schema());
            c.add(alpacacore::catalog::Factory{alpacahttp::test_catalog::kKey, gated_create});
        });
        const std::string guid = alpacacore::util::generate_unique_id();
        const auto body = [&](int number) {
            return nlohmann::json{
                {"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", number}, {"uniqueId", guid}};
        };
        std::thread first([&] { api_attempt(router, body(9483), "Focuser"); });
        {
            std::unique_lock<std::mutex> lock(gate->mutex);
            gate->cv.wait(lock, [&] { return gate->entered; });
        }
        const auto second = api_attempt(router, body(9484), "Focuser");
        {
            std::lock_guard<std::mutex> lock(gate->mutex);
            gate->released = true;
        }
        gate->cv.notify_all();
        first.join();
        EXPECT(second.ok);
        const std::string first_id = listed_entry(router, "Focuser", 9483).value("UniqueID", std::string());
        const std::string second_id = listed_entry(router, "Focuser", 9484).value("UniqueID", std::string());
        EXPECT(first_id == guid);
        EXPECT(second_id != guid);
        EXPECT(alpacacore::util::is_unique_id(second_id));
        remove_device(router, "zzz", "focuser", 9483);
        remove_device(router, "zzz", "focuser", 9484);
    }
    {
        // case: re-configuring a stored entry at its own number keeps the GUID it sends back (#1471)
        // A script that fixes a failed-to-load entry by configuring the same number
        // again, without removing it first, replaces that entry, so the entry's own
        // GUID is not taken by another one.
        const ScopedCwd scratch;
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        std::filesystem::create_directories(file.parent_path());
        const std::string held = alpacacore::util::generate_unique_id();
        {
            std::ofstream out(file, std::ios::trunc);
            out << nlohmann::json::array(
                       {{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9487}, {"uniqueId", held}}})
                       .dump();
        }
        alpacahttp::Router stored;  // no zzz descriptor at load, so the entry fails to load
        EXPECT(listed_entry(stored, "Focuser", 9487).is_null());
        alpacahttp::test_catalog::add_schema_and_factory(stored.catalog());
        const auto again = api_attempt(
            stored, {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9487}, {"uniqueId", held}},
            "Focuser");
        EXPECT(again.ok);
        EXPECT(listed_entry(stored, "Focuser", 9487).value("UniqueID", std::string()) == held);
        remove_device(stored, "zzz", "focuser", 9487);
    }

    // open-astro#664 Part C: the router consults the catalog and has no vendor
    // arm left, so every outcome below is the catalog path.
    {
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_factory(router.catalog());

        // API, valid: registered through the catalog factory with the
        // normalized config (the stub's Name reports what it was handed) and
        // listed with the sanitized raw config: undeclared keys, nulls and the
        // secret dropped, a record's undeclared key dropped, and a field whose
        // applies_when does not match ("host" applies when mode is "b") kept.
        const auto ok = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9255,"count":3,"mode":"a",)"
                                  R"("host":"h","token":"s3cret","junk":1,"ratio":null,)"
                                  R"("ports":[{"name":"p0","pwm":true,"junk":2}]})"),
            "Focuser");
        EXPECT(ok.ok);
        const auto expected_config =
            nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9255,"count":3,"mode":"a",)"
                                  R"("host":"h","ports":[{"name":"p0","pwm":true}]})");
        EXPECT(ok.config.dump() == expected_config.dump());
        EXPECT(listed_entry(router, "Focuser", 9255).value("DeviceName", "") == "zzz count=3 mode=a");
        remove_device(router, "zzz", "focuser", 9255);

        // The vendor-agnostic keys sanitize_device_config() keeps for every
        // device (responseTimeoutMs, site, optics, syncTimeOnConnect) survive
        // a catalog-sanitized save too, as they did through the deleted arm.
        const auto shared = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9255,"count":3,)"
                                  R"("responseTimeoutMs":2500,"apertureDiameter":0.2,"focalLength":1.0,)"
                                  R"("siteLatitude":-33.856784,"siteLongitude":151.215297,"siteElevation":30.0,)"
                                  R"("learnSiteFromClient":true,"syncTimeOnConnect":false})"),
            "Focuser");
        EXPECT(shared.ok);
        EXPECT(shared.config.value("count", -1) == 3);
        EXPECT(shared.config.value("responseTimeoutMs", -1) == 2500);
        EXPECT(shared.config.value("apertureDiameter", -1.0) == 0.2);
        EXPECT(shared.config.value("focalLength", -1.0) == 1.0);
        EXPECT(shared.config.value("siteLatitude", 0.0) == -33.856784);
        EXPECT(shared.config.value("siteLongitude", 0.0) == 151.215297);
        EXPECT(shared.config.value("siteElevation", 0.0) == 30.0);
        EXPECT(shared.config.value("learnSiteFromClient", false) == true);
        EXPECT(shared.config.value("syncTimeOnConnect", true) == false);
        remove_device(router, "zzz", "focuser", 9255);

        // API, wrong type: the bridge's InvalidValue is reported as a
        // wrong-type refusal, and nothing registers.
        const auto wrong = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9255,"count":"seven"})"),
            "Focuser");
        EXPECT(!wrong.ok);
        EXPECT(wrong.message == "Device config field 'count' has the wrong type (got string)");
        EXPECT(listed_entry(router, "Focuser", 9255).is_null());

        // API, out of range: normalize's rejection is the error message, the
        // outcome the deleted reject_invalid_config() produced, and nothing registers.
        const auto rejected = api_attempt(
            router, nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9255,"count":99})"),
            "Focuser");
        EXPECT(!rejected.ok);
        EXPECT(rejected.message.find("count is out of range") != std::string::npos);
        EXPECT(listed_entry(router, "Focuser", 9255).is_null());

        // A key with no schema is refused as not yet supported.
        const auto unknown = api_attempt(
            router, nlohmann::json::parse(R"({"vendor":"yyy","deviceType":"focuser","deviceNumber":9255})"), "Focuser");
        EXPECT(!unknown.ok);
        EXPECT(unknown.message == "Vendor/device type combination not yet supported: yyy/focuser");
    }
    {
        // Persisted: the catalog consult's own warning text, one line per
        // warning -- distinct from the deleted reject_invalid_config()'s "will
        // refuse to connect" wording (that text is false here: normalize() has already
        // substituted a usable value, so the device is not refusing anything).
        // The device registers anyway with the normalized config (count
        // dropped to its default, mode substituted) while configureddevices
        // keeps showing the raw values, secret excluded, so the entry stays
        // editable.
        const auto persisted = persisted_attempt(
            nlohmann::json::parse(
                R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9256,"count":99,"mode":"zzz","token":"s3cret"})"),
            "Focuser", alpacahttp::test_catalog::add_schema_and_factory);
        EXPECT(persisted.listed);
        EXPECT(persisted.name == "zzz count=1 mode=a");
        EXPECT(persisted.config.value("count", -1) == 99);
        EXPECT(persisted.config.value("mode", "") == "zzz");
        EXPECT(!persisted.config.contains("token"));
        EXPECT(any_warning_contains(
            persisted.warnings,
            "Persisted zzz focuser 9256 config normalized: count is out of range (min 1) (max 8). "
            "The saved value is not used: the field falls back to its default, or stays unset if it has none. "
            "Registered so it stays listed and editable in the web UI."));
        EXPECT(any_warning_contains(
            persisted.warnings,
            "Persisted zzz focuser 9256 config normalized: mode must be one of: a, b. "
            "The saved value is not used: the field falls back to its default, or stays unset if it has none. "
            "Registered so it stays listed and editable in the web UI."));
        EXPECT(!any_warning_contains(persisted.warnings, "will refuse to connect"));
        EXPECT(persisted.errors.empty());
    }
    {
        // Persisted, wrong JSON type: the bridge's InvalidValue is thrown before
        // normalize() runs, so the entry fails to load as a wrong-type refusal.
        // It is not normalized to the default.
        const auto persisted = persisted_attempt(
            nlohmann::json::parse(R"({"vendor":"zzz","deviceType":"focuser","deviceNumber":9258,"count":"seven"})"),
            "Focuser", alpacahttp::test_catalog::add_schema_and_factory);
        EXPECT(!persisted.listed);
        EXPECT(persisted.failed_listed);
        EXPECT(!any_warning_contains(persisted.warnings, "config normalized"));
    }

#ifndef ALPACACORE_ENABLE_ALTAIR
    // With the vendor built out, the catalog path reports "<label> support not
    // enabled", the label being the display name's first word.
    {
        // case: altair built out reports support not enabled
        alpacahttp::Router router;
        const auto off = api_attempt(
            router,
            nlohmann::json::parse(R"({"vendor":"altair","deviceType":"camera","deviceNumber":9255,"cameraIndex":0})"),
            "Camera");
        EXPECT(!off.ok);
        EXPECT(off.message == "Altair support not enabled. Rebuild with -DALPACACORE_ENABLE_ALTAIR=ON");
        EXPECT(listed_entry(router, "Camera", 9255).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_ASTROASIS
    // open-astro#664 Part C step 3: with the vendor built out, the catalog path
    // reports the deleted arm's exact text. Green before the arm is deleted;
    // it pins the client-facing and web-UI text across the move.
    {
        alpacahttp::Router router;
        const auto off = api_attempt(
            router,
            nlohmann::json::parse(
                R"({"vendor":"astroasis","deviceType":"focuser","deviceNumber":9257,"hidPath":"/dev/hidraw3"})"),
            "Focuser");
        EXPECT(!off.ok);
        EXPECT(off.message == "Astroasis support not enabled. Rebuild with -DALPACACORE_ENABLE_ASTROASIS=ON");
        EXPECT(listed_entry(router, "Focuser", 9257).is_null());
    }
#endif

#ifndef ALPACACORE_ENABLE_SKYWATCHER
    // open-astro#744 rule 1 / test 3: with the vendor built out, the catalog
    // path reports the refusal text through vendor_label() (the schema's
    // vendor_label, "Sky-Watcher" for both telescope drivers). It pins the
    // client-facing and web-UI text. The
    // site is supplied because the catalog validates (rule 4) before it
    // answers "not enabled", where the arm answered first.
    {
        alpacahttp::Router router;
        const auto off = api_attempt(router,
                                     nlohmann::json::parse(R"({"vendor":"skywatcher","deviceType":"telescope",)"
                                                           R"("deviceNumber":9258,"connectionType":"serial",)"
                                                           R"("portPath":"/dev/ttyUSB6","siteLatitude":51.477833,)"
                                                           R"("siteLongitude":-0.0015})"),
                                     "Telescope");
        EXPECT(!off.ok);
        EXPECT(off.message == "Sky-Watcher support not enabled. Rebuild with -DALPACACORE_ENABLE_SKYWATCHER=ON");
        EXPECT(listed_entry(router, "Telescope", 9258).is_null());
    }
#endif

    // open-astro#392: Host allowlist against DNS rebinding. After a rebind
    // the browser sends the attacker's name as Host (and as Origin), so the
    // Origin==Host guard passes; route() now refuses any Host that is not an
    // IP literal, a reserved local name, the machine's own name or a
    // configured one, for every method and path. The check is opt-in
    // (http.host_check_enabled), so this block turns it on.
    {
        alpacahttp::Router router;
        router.set_host_check_enabled(true);
        const std::string apiversions = "/management/apiversions";

        char hostname_buffer[256] = {};
        EXPECT(::gethostname(hostname_buffer, sizeof(hostname_buffer) - 1) == 0);
        std::string hostname = hostname_buffer;
        std::transform(hostname.begin(), hostname.end(), hostname.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

        const std::vector<std::optional<std::string>> allowed = {
            "192.168.1.20",     "192.168.1.20:6800", "[::1]",       "[fe80::1]:6800", "localhost",   "LOCALHOST.",
            hostname,           hostname + ".local", "astro.local", "foo.home.arpa",  "pi.internal", "x.localhost",
            "Astro.Local:6800", std::nullopt,
        };
        for (const auto& host : allowed) {
            const auto response = route_with_host(router, "GET", apiversions, host);
            if (response.status_code() != 200) {
                std::cerr << "Host allowlist: refused " << host.value_or("<no Host>") << "\n";
            }
            EXPECT(response.status_code() == 200);
        }

        // Refused on a GET management route, a PUT device method and a
        // static file alike: the check runs before any of them.
        EXPECT(is_host_refusal(route_with_host(router, "GET", "/management/v1/configureddevices", "attacker.example"),
                               "attacker.example"));
        EXPECT(is_host_refusal(route_with_host(router, "PUT", "/api/v1/telescope/0/tracking", "attacker.example"),
                               "attacker.example"));
        EXPECT(
            is_host_refusal(route_with_host(router, "GET", "/web/index.html", "attacker.example"), "attacker.example"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", "/", "attacker.example:6800"), "attacker.example:6800"));
        // IP-literal tests parse, they do not pattern-match.
        for (const std::string host :
             {"1.2.3.4.evil.example", "0x7f.1", "::1", "fe80::1:6800", "evil.local.example.com",
              "localhost.evil.example", "[::1].evil.example", "[not-an-ip]", "local"}) {
            const auto response = route_with_host(router, "GET", apiversions, host);
            if (!is_host_refusal(response, host)) {
                std::cerr << "Host allowlist: allowed " << host << "\n";
            }
            EXPECT(is_host_refusal(response, host));
        }
        // The echoed name is cut to 255 bytes.
        {
            const std::string long_host(300, 'a');
            EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, long_host), long_host.substr(0, 255)));
        }

        // The 403 echoes ClientTransactionID: the query string's, else the
        // JSON body's (open-astro#384, #509).
        {
            const auto query_response =
                route_with_host(router, "GET", apiversions + "?ClientTransactionID=4242", "attacker.example");
            EXPECT(is_host_refusal(query_response, "attacker.example"));
            const auto from_query = nlohmann::json::parse(query_response.body(), nullptr, false);
            EXPECT(!from_query.is_discarded() && from_query.value("ClientTransactionID", 0) == 4242);
            const auto body_response =
                route_with_host(router, "PUT", "/api/v1/telescope/0/tracking", "attacker.example",
                                R"({"Tracking": true, "ClientTransactionID": 777})");
            EXPECT(is_host_refusal(body_response, "attacker.example"));
            const auto from_body = nlohmann::json::parse(body_response.body(), nullptr, false);
            EXPECT(!from_body.is_discarded() && from_body.value("ClientTransactionID", 0) == 777);
        }

        // A leading dot is a suffix entry; no dot matches only that name.
        // Entries are normalized like the request host.
        router.set_allowed_hosts({".LAN.", "astropi.home", " ", ""});
        EXPECT(route_with_host(router, "GET", apiversions, "pi.lan").status_code() == 200);
        EXPECT(route_with_host(router, "GET", apiversions, "lan").status_code() == 200);
        EXPECT(route_with_host(router, "GET", apiversions, "Pi.Lan:6800").status_code() == 200);
        EXPECT(route_with_host(router, "GET", apiversions, "astropi.home").status_code() == 200);
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "lan.evil.example"), "lan.evil.example"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "evillan"), "evillan"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "x.astropi.home"), "x.astropi.home"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "attacker.example"), "attacker.example"));
        // Replacing the list drops the old entries.
        router.set_allowed_hosts({});
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "pi.lan"), "pi.lan"));
    }

    // The Host check is off by default: a router or reverse-proxy name such as
    // astropi.lan is served, the API and the static UI alike. Turning it on
    // on the live Router changes the next request, turning it off restores it.
    // The Origin==Host guard does not depend on the flag.
    {
        alpacahttp::Router router;
        const std::string apiversions = "/management/apiversions";
        EXPECT(route_with_host(router, "GET", "/management/v1/description", "astropi.lan").status_code() == 200);
        EXPECT(route_with_host(router, "GET", "/", "astropi.lan").status_code() == 200);
        EXPECT(route_with_host(router, "GET", apiversions, "attacker.example").status_code() == 200);

        router.set_host_check_enabled(true);
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "astropi.lan"), "astropi.lan"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", "/", "astropi.lan"), "astropi.lan"));

        router.set_host_check_enabled(false);
        EXPECT(route_with_host(router, "GET", apiversions, "astropi.lan").status_code() == 200);

        // Origin differs from Host: refused with the check off.
        std::ostringstream raw;
        raw << "DELETE /management/v1/synctime HTTP/1.1\r\n"
            << "Host: astropi.lan\r\n"
            << "Origin: http://evil.example\r\n\r\n";
        alpacahttp::Request request;
        EXPECT(request.parse(raw.str()));
        EXPECT(router.route(request, 1).status_code() == 403);
    }

    // #1509: DiscoveryPort is a server setting next to HostCheckEnabled. GET
    // reports it (32227 by default), PUT validates 1-65535, writes it to the
    // config file's discovery: section and leaves the rest of the file alone.
    // The responder binds it on the next restart.
    {
        // case: DiscoveryPort in the management description is read, validated 1-65535 and saved under discovery
        const std::string description = "/management/v1/description";

        char path_template[] = "/tmp/alpacahttp_test_routing_discport_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        const std::string original_file =
            "http:\n"
            "  port: 6811\n"
            "discovery:\n"
            "  enabled: true\n";
        {
            std::ofstream out(config_path);
            out << original_file;
        }
        const auto file_text = [&config_path]() {
            std::ifstream in(config_path);
            std::stringstream buf;
            buf << in.rdbuf();
            return buf.str();
        };
        const auto reported = [&description](alpacahttp::Router& router) {
            const auto response = route_with_host(router, "GET", description, std::nullopt);
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            // Additive: the spec keys stay.
            EXPECT(json["Value"].contains("ServerName") && json["Value"].contains("Manufacturer"));
            EXPECT(json["Value"].contains("DiscoveryPort") && json["Value"]["DiscoveryPort"].is_number_integer());
            return json["Value"]["DiscoveryPort"].get<int>();
        };

        alpacahttp::Router router;
        router.set_config_path(config_path);
        EXPECT(reported(router) == 32227);

        for (const char* bad :
             {R"({"DiscoveryPort": 0})", R"({"DiscoveryPort": 65536})", R"({"DiscoveryPort": -1})",
              R"({"DiscoveryPort": "abc"})", R"({"DiscoveryPort": 1.5})", R"({"DiscoveryPort": true})"}) {
            const auto response = route_with_host(router, "PUT", description, std::nullopt, bad);
            EXPECT(response.status_code() == 400);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded());
            EXPECT(json.value("ErrorNumber", 0) == 0x401);
            EXPECT(json.value("ErrorMessage", "") == "DiscoveryPort must be an integer from 1 to 65535");
            EXPECT(file_text() == original_file);
        }
        EXPECT(reported(router) == 32227);

        const auto saved = route_with_host(router, "PUT", description, std::nullopt, R"({"DiscoveryPort": 40000})");
        EXPECT(saved.status_code() == 200);
        EXPECT(reported(router) == 40000);
        EXPECT(file_text() == "http:\n  port: 6811\ndiscovery:\n  enabled: true\n  port: \"40000\"\n");

        // A numeric string, the form the web UI's number input could send.
        EXPECT(
            route_with_host(router, "PUT", description, std::nullopt, R"({"DiscoveryPort": "41000"})").status_code() ==
            200);
        EXPECT(reported(router) == 41000);

        ::unlink(config_path.c_str());
    }

    // The Host check is a server setting: PUT /management/v1/description takes
    // HostCheckEnabled and AllowedHosts, writes them to the config file's
    // http: section and applies them to the next request; GET reports them.
    // A PUT whose own Host the resulting settings would refuse changes
    // nothing, so the operator cannot lock the web UI out from the web UI.
    {
        const std::string description = "/management/v1/description";
        const std::string apiversions = "/management/apiversions";

        char path_template[] = "/tmp/alpacahttp_test_routing_hostcheck_XXXXXX";
        int fd = ::mkstemp(path_template);
        EXPECT(fd >= 0);
        ::close(fd);
        const std::string config_path = path_template;
        const std::string original_file =
            "# AlpacaHTTP\n"
            "http:\n"
            "  port: 6811\n"
            "server:\n"
            "  location: \"Backyard\"\n"
            "  allowed_hosts: wrong.section\n"
            "discovery:\n"
            "  enabled: true\n";
        {
            std::ofstream out(config_path);
            out << original_file;
        }
        const auto file_text = [&config_path]() {
            std::ifstream in(config_path);
            std::stringstream buf;
            buf << in.rdbuf();
            return buf.str();
        };
        const auto error_number = [](const alpacahttp::Response& response) {
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            return json.is_discarded() ? -1 : json.value("ErrorNumber", -1);
        };
        // HTTP 400 InvalidValue with exactly this message.
        const auto is_refused_save = [](const alpacahttp::Response& response, const std::string& message) {
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            if (!json.is_discarded() && json.value("ErrorMessage", "") != message) {
                std::cerr << "Host check settings: got '" << json.value("ErrorMessage", "") << "'\n";
            }
            return response.status_code() == 400 && !json.is_discarded() && json.value("ErrorNumber", 0) == 0x401 &&
                   json.value("ErrorMessage", "") == message;
        };
        const auto lockout_message = [](const std::string& host) {
            return "Host '" + host +
                   "' would be refused by these settings; add it to the allowed host names or use the IP address";
        };
        const auto settings = [&description](alpacahttp::Router& router, const std::optional<std::string>& host) {
            const auto response = route_with_host(router, "GET", description, host);
            EXPECT(response.status_code() == 200);
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
            return json["Value"];
        };

        alpacahttp::Router router;
        router.set_config_path(config_path);

        // GET reports both values. open-astro#787: nothing marks either one
        // read-only; the web UI can always change them.
        {
            const auto v = settings(router, "astropi.lan");
            EXPECT(v.contains("HostCheckEnabled") && v["HostCheckEnabled"].is_boolean());
            EXPECT(v["HostCheckEnabled"].get<bool>() == false);
            EXPECT(v.contains("AllowedHosts") && v["AllowedHosts"].is_string());
            EXPECT(v["AllowedHosts"].get<std::string>().empty());
            EXPECT(!v.contains("HostCheckEnabledFixedByEnvironment"));
            EXPECT(!v.contains("AllowedHostsFixedByEnvironment"));
        }

        // Turning the check on from a name the list does not hold: 400,
        // nothing changes in memory or in the file.
        EXPECT(
            is_refused_save(route_with_host(router, "PUT", description, "astropi.lan", R"({"HostCheckEnabled": true})"),
                            lockout_message("astropi.lan")));
        EXPECT(route_with_host(router, "GET", apiversions, "attacker.example").status_code() == 200);
        EXPECT(settings(router, "astropi.lan").value("HostCheckEnabled", true) == false);
        EXPECT(file_text() == original_file);
        // The port is not part of the name, and the echoed Host keeps it.
        EXPECT(is_refused_save(
            route_with_host(router, "PUT", description, "AstroPi.lan:6800", R"({"HostCheckEnabled": true})"),
            lockout_message("AstroPi.lan:6800")));
        EXPECT(file_text() == original_file);

        // Both fields in one PUT are judged together: the new list allows the
        // request's Host, so the check turns on and the next request follows.
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "astropi.lan",
                                   R"({"HostCheckEnabled": true, "AllowedHosts": ".LAN., astropi.home, ,"})")) == 0);
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "attacker.example"), "attacker.example"));
        EXPECT(is_host_refusal(route_with_host(router, "GET", description, "attacker.example"), "attacker.example"));
        EXPECT(route_with_host(router, "GET", apiversions, "pi.lan").status_code() == 200);
        EXPECT(route_with_host(router, "GET", apiversions, "astropi.home").status_code() == 200);
        {
            // AllowedHosts reads back as the normalized entries, ", " joined.
            const auto v = settings(router, "astropi.lan");
            EXPECT(v.value("HostCheckEnabled", false) == true);
            EXPECT(v.value("AllowedHosts", "") == ".lan, astropi.home");
        }
        {
            // Written under http:, not server:, and the rest of the file is
            // kept. A fresh Config reads the same settings back.
            const std::string text = file_text();
            const auto http_at = text.find("http:\n");
            const auto server_at = text.find("server:\n");
            const auto flag_at = text.find("  host_check_enabled: \"true\"\n");
            const auto list_at = text.find("  allowed_hosts: \".lan, astropi.home\"\n");
            EXPECT(http_at != std::string::npos && server_at != std::string::npos);
            EXPECT(flag_at != std::string::npos && flag_at > http_at && flag_at < server_at);
            EXPECT(list_at != std::string::npos && list_at > http_at && list_at < server_at);
            EXPECT(text.find("  allowed_hosts: wrong.section\n") > server_at);
            EXPECT(text.find("  allowed_hosts: wrong.section\n") != std::string::npos);
            EXPECT(text.find("# AlpacaHTTP\n") == 0);

            alpacahttp::Config reloaded;
            EXPECT(reloaded.load(config_path));
            EXPECT(reloaded.host_check_enabled());
            EXPECT((reloaded.allowed_hosts() == std::vector<std::string>{".lan", "astropi.home"}));
            EXPECT(reloaded.http_port() == 6811);
            EXPECT(reloaded.location() == "Backyard");
            EXPECT(reloaded.discovery_enabled());
        }

        // AllowedHosts alone is judged against the current flag: the check is
        // on, so a list that drops the request's own name is refused.
        {
            const std::string before = file_text();
            EXPECT(is_refused_save(
                route_with_host(router, "PUT", description, "pi.lan", R"({"AllowedHosts": "astropi.home"})"),
                lockout_message("pi.lan")));
            EXPECT(route_with_host(router, "GET", apiversions, "pi.lan").status_code() == 200);
            EXPECT(settings(router, "pi.lan").value("AllowedHosts", "") == ".lan, astropi.home");
            EXPECT(file_text() == before);
            // A refused field refuses the whole request: the profile name
            // that came with it is not applied either.
            EXPECT(is_refused_save(route_with_host(router, "PUT", description, "pi.lan",
                                                   R"({"ProfileName": "Lockout", "AllowedHosts": ""})"),
                                   lockout_message("pi.lan")));
            EXPECT(settings(router, "pi.lan").value("ProfileName", "") != "Lockout");
            EXPECT(file_text() == before);
        }
        // The same list from an IP address, which is always allowed, is
        // accepted; so is a request with no Host header at all.
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "192.168.1.20:6800", R"({"AllowedHosts": ""})")) == 0);
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "pi.lan"), "pi.lan"));
        {
            alpacahttp::Config reloaded;
            EXPECT(reloaded.load(config_path));
            EXPECT(reloaded.host_check_enabled());
            EXPECT(reloaded.allowed_hosts().empty());
        }
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, std::nullopt, R"({"allowed_hosts": ".lan"})")) == 0);
        EXPECT(route_with_host(router, "GET", apiversions, "pi.lan").status_code() == 200);

        // Wrong types are InvalidValue and change nothing.
        EXPECT(error_number(route_with_host(router, "PUT", description, "pi.lan", R"({"HostCheckEnabled": 3})")) ==
               0x401);
        EXPECT(error_number(route_with_host(router, "PUT", description, "pi.lan", R"({"AllowedHosts": [".lan"]})")) ==
               0x401);
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "pi.lan", R"({"HostCheckEnabled": "maybe"})")) == 0x401);
        EXPECT(settings(router, "pi.lan").value("HostCheckEnabled", false) == true);
        EXPECT(settings(router, "pi.lan").value("AllowedHosts", "") == ".lan");

        // Off again (string form, camelCase key): every Host is served, the
        // list is kept, and the file says so.
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "pi.lan", R"({"hostCheckEnabled": "false"})")) == 0);
        EXPECT(route_with_host(router, "GET", apiversions, "attacker.example").status_code() == 200);
        {
            alpacahttp::Config reloaded;
            EXPECT(reloaded.load(config_path));
            EXPECT(!reloaded.host_check_enabled());
            EXPECT((reloaded.allowed_hosts() == std::vector<std::string>{".lan"}));
            const std::string text = file_text();
            EXPECT(text.find("host_check_enabled") == text.rfind("host_check_enabled"));  // replaced, not appended
        }
        // With the check off the list may be changed from any Host; turning
        // the check on alone is then judged against that stored list.
        EXPECT(error_number(route_with_host(router, "PUT", description, "astropi.lan",
                                            R"({"AllowedHosts": "astropi.home"})")) == 0);
        EXPECT(
            is_refused_save(route_with_host(router, "PUT", description, "astropi.lan", R"({"HostCheckEnabled": true})"),
                            lockout_message("astropi.lan")));
        EXPECT(route_with_host(router, "GET", apiversions, "attacker.example").status_code() == 200);
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "astropi.home", R"({"HostCheckEnabled": true})")) == 0);
        EXPECT(is_host_refusal(route_with_host(router, "GET", apiversions, "astropi.lan"), "astropi.lan"));

        // A Host that cannot name a host is refused like route() refuses it.
        EXPECT(error_number(
                   route_with_host(router, "PUT", description, "astropi.home", R"({"HostCheckEnabled": false})")) == 0);
        EXPECT(is_refused_save(
            route_with_host(router, "PUT", description, "fe80::1:6800", R"({"HostCheckEnabled": true})"),
            lockout_message("fe80::1:6800")));

        // Cross-origin: 403 from the same guard as the other description
        // fields, and the check stays off.
        {
            const std::string body = R"({"HostCheckEnabled": true})";
            std::ostringstream raw;
            raw << "PUT " << description << " HTTP/1.1\r\n"
                << "Host: localhost\r\n"
                << "Origin: http://evil.example\r\n"
                << "Content-Type: text/plain\r\n"
                << "Content-Length: " << body.size() << "\r\n\r\n"
                << body;
            alpacahttp::Request request;
            EXPECT(request.parse(raw.str()));
            const auto response = router.route(request, 1);
            EXPECT(response.status_code() == 403);
            EXPECT(error_number(response) == 0x401);
            EXPECT(settings(router, "localhost").value("HostCheckEnabled", true) == false);
            EXPECT(route_with_host(router, "GET", apiversions, "attacker.example").status_code() == 200);
        }

        // An entry that cannot match a Host header is refused, not dropped:
        // 400, the file and GET unchanged.
        {
            const std::string before_file = file_text();
            const std::string before_hosts = settings(router, "localhost")["AllowedHosts"].get<std::string>();
            const std::vector<std::string> bad_lists = {"a#b, .lan",
                                                        "*.lan",
                                                        "http://x.lan",
                                                        "a b",
                                                        std::string("a\x01.lan"),
                                                        "a..lan",
                                                        "[::zz]",
                                                        "x.lan:abc",
                                                        std::string("[::1\0junk]", 10)};
            for (const auto& list : bad_lists) {
                nlohmann::json body;
                body["AllowedHosts"] = list;
                const auto response = route_with_host(router, "PUT", description, "localhost", body.dump());
                const auto json = nlohmann::json::parse(response.body(), nullptr, false);
                EXPECT(response.status_code() == 400);
                EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x401);
                EXPECT(file_text() == before_file);
                EXPECT(settings(router, "localhost")["AllowedHosts"].get<std::string>() == before_hosts);
            }
            std::string many;
            for (int i = 0; i < 65; ++i) {
                many += "h" + std::to_string(i) + ".lan,";
            }
            nlohmann::json too_many;
            too_many["AllowedHosts"] = many;
            EXPECT(route_with_host(router, "PUT", description, "localhost", too_many.dump()).status_code() == 400);
            EXPECT(file_text() == before_file);
        }

        // A valid list, and a location holding '#', survive write and reload.
        {
            EXPECT(error_number(route_with_host(
                       router, "PUT", description, "localhost",
                       R"({"AllowedHosts": ".LAN, astropi.home:8080, [::1], my_host-1.", "Location": "Obs #2"})")) ==
                   0);
            alpacahttp::Config reloaded;
            EXPECT(reloaded.load(config_path));
            EXPECT(
                (reloaded.allowed_hosts() == std::vector<std::string>{".lan", "astropi.home", "[::1]", "my_host-1"}));
            EXPECT(settings(router, "localhost")["AllowedHosts"].get<std::string>() ==
                   ".lan, astropi.home, [::1], my_host-1");
            EXPECT(reloaded.location() == "Obs #2");
            EXPECT(error_number(route_with_host(router, "PUT", description, "localhost", R"({"AllowedHosts": ""})")) ==
                   0);
        }

        // A body with none of the settable properties names all of them.
        {
            const auto response = route_with_host(router, "PUT", description, "localhost", R"({"Unrelated": 1})");
            const auto json = nlohmann::json::parse(response.body(), nullptr, false);
            EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) == 0x402);
            EXPECT(json.value("ErrorMessage", "") ==
                   "Request must include a 'Location', 'ProfileName', 'SyncSystemClockFromClients', "
                   "'HostCheckEnabled', 'AllowedHosts' or 'DiscoveryPort' property");
        }
        ::unlink(config_path.c_str());

        // No file yet: the PUT creates it with both sections, each key under
        // its own.
        {
            alpacahttp::Router created;
            created.set_config_path(config_path);
            EXPECT(error_number(route_with_host(
                       created, "PUT", description, "pi.lan",
                       R"({"Location": "Roof", "HostCheckEnabled": true, "AllowedHosts": ".lan"})")) == 0);
            alpacahttp::Config reloaded;
            EXPECT(reloaded.load(config_path));
            EXPECT(reloaded.host_check_enabled());
            EXPECT((reloaded.allowed_hosts() == std::vector<std::string>{".lan"}));
            EXPECT(reloaded.location() == "Roof");
            ::unlink(config_path.c_str());
        }

        // A file that cannot be written: the PUT fails and memory keeps the
        // old settings.
        {
            alpacahttp::Router unwritable;
            unwritable.set_config_path("/nonexistent-alpacahttp-test-dir/default.yaml");
            const auto response = route_with_host(unwritable, "PUT", description, "localhost",
                                                  R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})");
            EXPECT(error_number(response) == 0x500);
            EXPECT(route_with_host(unwritable, "GET", apiversions, "attacker.example").status_code() == 200);
            EXPECT(settings(unwritable, "localhost").value("AllowedHosts", "x").empty());
        }

        // No config path (a Router built without a file): applied live, as
        // the other description fields are.
        {
            alpacahttp::Router no_file;
            EXPECT(error_number(route_with_host(no_file, "PUT", description, "localhost",
                                                R"({"HostCheckEnabled": true, "AllowedHosts": ".lan"})")) == 0);
            EXPECT(
                is_host_refusal(route_with_host(no_file, "GET", apiversions, "attacker.example"), "attacker.example"));
            EXPECT(route_with_host(no_file, "GET", apiversions, "pi.lan").status_code() == 200);
        }
    }
}
