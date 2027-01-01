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

void run_catalog_and_attached_devices() {
    // open-astro#664 Part B: GET /management/v1/devicecatalog serves the
    // catalog in the management envelope. The shape is pinned by the committed
    // fixture tests/fixtures/devicecatalog.json (a fixture change is a
    // deliberate commit). The catalog under test holds the built-in Altair, Astroasis
    // and the Bisque, Celestron, Gemini, gphoto, Jackery, OnStep, Player One, SkyWatcher (open-astro#744), QHY, SVBONY,
    // SynScan, ToupTek, WandererAstro, WeeWX, OpenWeather, Rainbow Astro, allsky, conditions, remotealpaca and ZWO
    // descriptors plus the "zzz" test descriptor, schema only, so its `available` is false.
    {
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema(router.catalog());

        const std::filesystem::path fixture_path = std::filesystem::path(ALPACAHTTP_ROUTER_SRC_DIR).parent_path() /
                                                   "tests" / "fixtures" / "devicecatalog.json";
        std::ifstream fixture_in(fixture_path);
        EXPECT(fixture_in.good());
        nlohmann::json fixture = nlohmann::json::parse(fixture_in, nullptr, false);
        EXPECT(!fixture.is_discarded() && fixture.is_array() && fixture.size() == 74);
        // The fixture is written for the all-vendors build. `available` is the
        // one value that depends on the build (true with the vendor on, false
        // with ALPACACORE_ENABLE_<VENDOR>=OFF), so it is set from this build
        // before the compare; every other byte must match.
        for (auto& entry : fixture) {
            if (entry.value("vendor", "") == "altair") {
#ifdef ALPACACORE_ENABLE_ALTAIR
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "astroasis") {
#ifdef ALPACACORE_ENABLE_ASTROASIS
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "bisque") {
#ifdef ALPACACORE_ENABLE_BISQUE
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "gphoto") {
#ifdef ALPACACORE_ENABLE_GPHOTO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "celestron") {
#ifdef ALPACACORE_ENABLE_CELESTRON
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "qhy") {
#ifdef ALPACACORE_ENABLE_QHY
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "synscan") {
#ifdef ALPACACORE_ENABLE_SYNSCAN
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "onstep") {
#ifdef ALPACACORE_ENABLE_ONSTEP
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "playerone") {
#ifdef ALPACACORE_ENABLE_PLAYERONE
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "rainbowastro") {
#ifdef ALPACACORE_ENABLE_RAINBOWASTRO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "skywatcher") {
#ifdef ALPACACORE_ENABLE_SKYWATCHER
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "svbony") {
                // The cameras follow the SVBONY option; the SV241 power box (Switch) and the SV242 focuser their own.
                const std::string type = entry.value("deviceType", "");
                entry["available"] = false;
#ifdef ALPACACORE_ENABLE_SVBONY
                if (type == "camera") entry["available"] = true;
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_POWER
                if (type == "switch") entry["available"] = true;
#endif
#ifdef ALPACACORE_ENABLE_SVBONY_FOCUSER
                if (type == "focuser") entry["available"] = true;
#endif
            }
            if (entry.value("vendor", "") == "ifr") {
                // The iOptron iFR focuser-rotator: iOptron drivers under their own vendor key.
#ifdef ALPACACORE_ENABLE_IOPTRON
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "iguider") {
                // The iOptron iGuider guide camera: an iOptron driver under its own vendor key.
#ifdef ALPACACORE_ENABLE_IOPTRON
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "ioptron") {
                // The iCAM camera is built by the Player One option; the other four follow the
                // iOptron option (the PowerBox switch is registered without libgpiod too and
                // refuses with its "not built" text).
                const std::string type = entry.value("deviceType", "");
                if (type == "camera") {
#ifdef ALPACACORE_ENABLE_PLAYERONE
                    entry["available"] = true;
#else
                    entry["available"] = false;
#endif
                } else {
#ifdef ALPACACORE_ENABLE_IOPTRON
                    entry["available"] = true;
#else
                    entry["available"] = false;
#endif
                }
            }
            if (entry.value("vendor", "") == "gemini") {
#ifdef ALPACACORE_ENABLE_GEMINI
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "wandererastro") {
#ifdef ALPACACORE_ENABLE_WANDERERASTRO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "zwo") {
#ifdef ALPACACORE_ENABLE_ZWO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "touptek") {
#ifdef ALPACACORE_ENABLE_TOUPTEK
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "alnitak") {
#ifdef ALPACACORE_ENABLE_ALNITAK
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "deepskydad") {
#ifdef ALPACACORE_ENABLE_DEEPSKYDAD
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "pegasusastro") {
#ifdef ALPACACORE_ENABLE_PEGASUSASTRO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "weewx") {
#ifdef ALPACACORE_ENABLE_WEEWX
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "openmeteo") {
#ifdef ALPACACORE_ENABLE_OPENMETEO
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "openweather") {
#ifdef ALPACACORE_ENABLE_OPENWEATHER
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "conditions") {
#ifdef ALPACACORE_ENABLE_CONDITIONS
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "allsky") {
#ifdef ALPACACORE_ENABLE_ALLSKY
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "remotealpaca") {
#ifdef ALPACACORE_ENABLE_REMOTEALPACA
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "primalucelab") {
#ifdef ALPACACORE_ENABLE_PRIMALUCELAB
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
            if (entry.value("vendor", "") == "jackery") {
#ifdef ALPACACORE_ENABLE_JACKERY
                entry["available"] = true;
#else
                entry["available"] = false;
#endif
            }
        }

        const auto response = route_request(router, "GET", "/management/v1/devicecatalog?ClientTransactionID=4242");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ErrorMessage", "x").empty());
        EXPECT(json.value("ClientTransactionID", 0) == 4242);
        EXPECT(json.contains("ServerTransactionID") && json["ServerTransactionID"].is_number_unsigned());
        EXPECT(json.contains("Value") && json["Value"].is_array());
        // Canonical compare: dump() of the parsed objects on both sides.
        EXPECT(json["Value"].dump() == fixture.dump());

        // The unversioned alias resolves to the same handler.
        const auto alias =
            nlohmann::json::parse(route_request(router, "GET", "/management/devicecatalog").body(), nullptr, false);
        EXPECT(!alias.is_discarded() && alias.value("ErrorNumber", -1) == 0);
        EXPECT(alias["Value"].dump() == fixture.dump());

        // GET only: a PUT or POST is refused the way the description endpoint
        // refuses one -- 405 with InvalidOperation (0x40B) in the envelope.
        const auto put = route_request(router, "PUT", "/management/v1/devicecatalog", "ClientTransactionID=77");
        EXPECT(put.status_code() == 405);
        EXPECT(put.get_header("Allow") == "GET");
        const auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", 0) == 0x40B);
        const auto post = route_request(router, "POST", "/management/v1/devicecatalog", "{}");
        EXPECT(post.status_code() == 405);
        EXPECT(post.get_header("Allow") == "GET");
    }

    // GET /management/v1/thermalcameras?vendor=<v> serves the catalog's camera
    // lister for a thermal switch's camera picker, in the management envelope.
    {
        // case: thermalcameras serves the vendor's camera listing from the catalog
        alpacahttp::Router router;
        int lister_calls = 0;
        router.catalog().add_thermal_camera_lister("zzz", [&lister_calls] {
            ++lister_calls;
            alpacacore::util::ThermalCameraCandidate mini;
            mini.index = 0;
            mini.name = "ZWO ASI290MM Mini";
            mini.serial = "2d0bd20224000900";
            alpacacore::util::ThermalCameraCandidate pro;
            pro.index = 1;
            pro.name = "ZWO ASI2600MM Pro";
            pro.serial = "2e18870f28000900";
            pro.has_thermal = true;
            return std::vector<alpacacore::util::ThermalCameraCandidate>{mini, pro};
        });
        const auto response =
            route_request(router, "GET", "/management/v1/thermalcameras?vendor=zzz&ClientTransactionID=31");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ClientTransactionID", 0) == 31);
        EXPECT(lister_calls == 1);
        EXPECT(json.contains("Value") && json["Value"].is_array() && json["Value"].size() == 2);
        if (json.contains("Value") && json["Value"].size() == 2) {
            const auto& first = json["Value"][0];
            EXPECT(first.value("Index", -1) == 0);
            EXPECT(first.value("Name", "") == "ZWO ASI290MM Mini");
            EXPECT(first.value("Serial", "") == "2d0bd20224000900");
            EXPECT(first.value("HasThermal", true) == false);
            const auto& second = json["Value"][1];
            EXPECT(second.value("Index", -1) == 1);
            EXPECT(second.value("Name", "") == "ZWO ASI2600MM Pro");
            EXPECT(second.value("HasThermal", false) == true);
        }
    }
    {
        // case: thermalcameras refuses a vendor with no lister and any verb but GET
        alpacahttp::Router router;
        router.catalog().add_thermal_camera_lister(
            "zzz", [] { return std::vector<alpacacore::util::ThermalCameraCandidate>{}; });
        const auto unknown = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/thermalcameras?vendor=nope").body(), nullptr, false);
        EXPECT(!unknown.is_discarded() && unknown.value("ErrorNumber", 0) == 0x401);
        const auto missing =
            nlohmann::json::parse(route_request(router, "GET", "/management/v1/thermalcameras").body(), nullptr, false);
        EXPECT(!missing.is_discarded() && missing.value("ErrorNumber", 0) == 0x401);
        const auto empty = nlohmann::json::parse(
            route_request(router, "GET", "/management/thermalcameras?vendor=zzz").body(), nullptr, false);
        EXPECT(!empty.is_discarded() && empty.value("ErrorNumber", -1) == 0 && empty["Value"].empty());
        const auto put = route_request(router, "PUT", "/management/v1/thermalcameras", "vendor=zzz");
        EXPECT(put.status_code() == 405);
        EXPECT(put.get_header("Allow") == "GET");
        const auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", 0) == 0x40B);
    }
    {
        // case: thermalcameras reports a throwing lister as an Alpaca error
        alpacahttp::Router router;
        router.catalog().add_thermal_camera_lister(
            "zzz", []() -> std::vector<alpacacore::util::ThermalCameraCandidate> {
                throw alpacacore::AlpacaException("SDK listing failed", alpacacore::AlpacaError::DriverException);
            });
        const auto response = route_request(router, "GET", "/management/v1/thermalcameras?vendor=zzz");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", 0) != 0);
        EXPECT(json.value("ErrorMessage", "").find("SDK listing failed") != std::string::npos);
    }

    // GET /management/v1/attachedcameras?vendor=<v> serves the catalog's camera
    // lister for the camera form's picker (#1970), in the management envelope.
    {
        // case: attachedcameras serves the vendor's camera listing from the catalog
        alpacahttp::Router router;
        int lister_calls = 0;
        router.catalog().add_camera_lister("zzz", [&lister_calls] {
            ++lister_calls;
            return std::vector<alpacacore::catalog::AttachedCamera>{{0, "ZWO ASI432MM", "1a2b3c4d5e6f7081"},
                                                                    {1, "ZWO ASI120MM Mini", ""}};
        });
        const auto response =
            route_request(router, "GET", "/management/v1/attachedcameras?vendor=zzz&ClientTransactionID=32");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ClientTransactionID", 0) == 32);
        EXPECT(lister_calls == 1);
        EXPECT(json.contains("Value") && json["Value"].is_array() && json["Value"].size() == 2);
        if (json.contains("Value") && json["Value"].size() == 2) {
            EXPECT(json["Value"][0] ==
                   nlohmann::json({{"Index", 0}, {"Name", "ZWO ASI432MM"}, {"Serial", "1a2b3c4d5e6f7081"}}));
            EXPECT(json["Value"][1] == nlohmann::json({{"Index", 1}, {"Name", "ZWO ASI120MM Mini"}, {"Serial", ""}}));
        }
        // The thermal listing is a separate lister: a vendor with only a camera lister has none.
        const auto thermal = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/thermalcameras?vendor=zzz").body(), nullptr, false);
        EXPECT(!thermal.is_discarded() && thermal.value("ErrorNumber", 0) == 0x401);
    }
    {
        // case: attachedcameras refuses an unknown vendor and any verb but GET, and reports a throwing lister
        alpacahttp::Router router;
        router.catalog().add_camera_lister("zzz", []() -> std::vector<alpacacore::catalog::AttachedCamera> {
            throw alpacacore::AlpacaException("SDK listing failed", alpacacore::AlpacaError::DriverException);
        });
        const auto unknown = nlohmann::json::parse(
            route_request(router, "GET", "/management/attachedcameras?vendor=nope").body(), nullptr, false);
        EXPECT(!unknown.is_discarded() && unknown.value("ErrorNumber", 0) == 0x401);
        const auto put = route_request(router, "PUT", "/management/v1/attachedcameras", "vendor=zzz");
        EXPECT(put.status_code() == 405);
        EXPECT(put.get_header("Allow") == "GET");
        const auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", 0) == 0x40B);
        const auto thrown = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/attachedcameras?vendor=zzz").body(), nullptr, false);
        EXPECT(!thrown.is_discarded() && thrown.value("ErrorNumber", 0) != 0);
        EXPECT(thrown.value("ErrorMessage", "").find("SDK listing failed") != std::string::npos);
    }

    // GET /management/v1/networkadapters?vendor=<v> serves the catalog's network adapter finder for the
    // Celestron CGX form's "Find adapter" button (the SkyPortal WiFi beacon), in the management envelope.
    {
        // case: networkadapters serves the vendor's finder result from the catalog
        alpacahttp::Router router;
        int finder_calls = 0;
        router.catalog().add_network_adapter_finder("zzz", [&finder_calls] {
            ++finder_calls;
            return std::vector<alpacacore::catalog::FoundNetworkAdapter>{{"1.2.3.4", "Celestron-AFFC", "Telit WE310G4"},
                                                                         {"192.168.4.20", "", ""}};
        });
        const auto response =
            route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz&ClientTransactionID=33");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded());
        EXPECT(json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ClientTransactionID", 0) == 33);
        EXPECT(finder_calls == 1);
        EXPECT(json.contains("Value") && json["Value"].is_array() && json["Value"].size() == 2);
        if (json.contains("Value") && json["Value"].size() == 2) {
            EXPECT(json["Value"][0] ==
                   nlohmann::json({{"Host", "1.2.3.4"}, {"Ssid", "Celestron-AFFC"}, {"Module", "Telit WE310G4"}}));
            EXPECT(json["Value"][1] == nlohmann::json({{"Host", "192.168.4.20"}, {"Ssid", ""}, {"Module", ""}}));
        }
        const auto unversioned = nlohmann::json::parse(
            route_request(router, "GET", "/management/networkadapters?vendor=zzz").body(), nullptr, false);
        EXPECT(!unversioned.is_discarded() && unversioned.value("ErrorNumber", -1) == 0);
    }
    {
        // case: networkadapters refuses an unknown vendor and any verb but GET, and reports a throwing finder
        alpacahttp::Router router;
        router.catalog().add_network_adapter_finder(
            "zzz", []() -> std::vector<alpacacore::catalog::FoundNetworkAdapter> {
                throw alpacacore::AlpacaException("Celestron SkyPortal beacon: cannot bind UDP port 55555",
                                                  alpacacore::AlpacaError::DriverException);
            });
        const auto unknown = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=nope").body(), nullptr, false);
        EXPECT(!unknown.is_discarded() && unknown.value("ErrorNumber", 0) == 0x401);
        const auto put = route_request(router, "PUT", "/management/v1/networkadapters", "vendor=zzz");
        EXPECT(put.status_code() == 405);
        EXPECT(put.get_header("Allow") == "GET");
        const auto thrown = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz").body(), nullptr, false);
        EXPECT(!thrown.is_discarded() && thrown.value("ErrorNumber", 0) == 0x500);
        EXPECT(thrown.value("ErrorMessage", "").find("cannot bind UDP port 55555") != std::string::npos);
        // A failed search ends the search: the next one runs.
        const auto again = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz").body(), nullptr, false);
        EXPECT(!again.is_discarded() && again.value("ErrorNumber", 0) == 0x500);
    }
    {
        // case: a networkadapters search holds no lock: other requests are served while it listens, and a second search
        // is refused at once
        alpacahttp::Router router;
        std::mutex gate_mutex;
        std::condition_variable gate_cv;
        bool entered = false;
        bool released = false;
        router.catalog().add_network_adapter_finder("zzz", [&] {
            std::unique_lock<std::mutex> lock(gate_mutex);
            entered = true;
            gate_cv.notify_all();
            // Bounded: a broken release fails the case instead of hanging it.
            gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return released; });
            return std::vector<alpacacore::catalog::FoundNetworkAdapter>{
                {"1.2.3.4", "Celestron-AFFC", "Telit WE310G4"}};
        });
        const auto release = [&] {
            std::lock_guard<std::mutex> lock(gate_mutex);
            released = true;
            gate_cv.notify_all();
        };
        auto search = std::async(std::launch::async, [&] {
            return route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz");
        });
        {
            std::unique_lock<std::mutex> lock(gate_mutex);
            EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return entered; }));
        }
        // A client and the web UI keep being served while the search listens.
        auto listing = std::async(std::launch::async,
                                  [&] { return route_request(router, "GET", "/management/v1/configureddevices"); });
        const bool listing_served = listing.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
        auto second = std::async(std::launch::async, [&] {
            return route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz");
        });
        const bool second_answered = second.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
        release();
        EXPECT(listing_served);
        EXPECT(listing.get().status_code() == 200);
        EXPECT(second_answered);
        const auto refused = nlohmann::json::parse(second.get().body(), nullptr, false);
        EXPECT(!refused.is_discarded() && refused.value("ErrorNumber", 0) == 0x40B);
        EXPECT(refused.value("ErrorMessage", "").find("already running") != std::string::npos);
        const auto first = nlohmann::json::parse(search.get().body(), nullptr, false);
        EXPECT(!first.is_discarded() && first.value("ErrorNumber", -1) == 0);
        EXPECT(first.contains("Value") && first["Value"].size() == 1);
        // Once the first search ended, the next one runs.
        const auto next = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz").body(), nullptr, false);
        EXPECT(!next.is_discarded() && next.value("ErrorNumber", -1) == 0);
    }

    {
        // case: networkadapters refuses an unknown vendor with InvalidValue while a search runs (#2542)
        // The vendor is checked before the one-search flag, so the request never touches the running search.
        alpacahttp::Router router;
        std::mutex gate_mutex;
        std::condition_variable gate_cv;
        bool entered = false;
        bool released = false;
        router.catalog().add_network_adapter_finder("zzz", [&] {
            std::unique_lock<std::mutex> lock(gate_mutex);
            entered = true;
            gate_cv.notify_all();
            // Bounded: a broken release fails the case instead of hanging it.
            gate_cv.wait_for(lock, std::chrono::seconds(10), [&] { return released; });
            return std::vector<alpacacore::catalog::FoundNetworkAdapter>{{"1.2.3.4", "", ""}};
        });
        auto search = std::async(std::launch::async, [&] {
            return route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz");
        });
        {
            std::unique_lock<std::mutex> lock(gate_mutex);
            EXPECT(gate_cv.wait_for(lock, std::chrono::seconds(5), [&] { return entered; }));
        }
        const auto unknown = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=nope").body(), nullptr, false);
        {
            std::lock_guard<std::mutex> lock(gate_mutex);
            released = true;
            gate_cv.notify_all();
        }
        EXPECT(!unknown.is_discarded() && unknown.value("ErrorNumber", 0) == 0x401);
        EXPECT(unknown.value("ErrorMessage", "").find("No network adapter search for vendor 'nope'") !=
               std::string::npos);
        const auto first = nlohmann::json::parse(search.get().body(), nullptr, false);
        EXPECT(!first.is_discarded() && first.value("ErrorNumber", -1) == 0);
        const auto next = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/networkadapters?vendor=zzz").body(), nullptr, false);
        EXPECT(!next.is_discarded() && next.value("ErrorNumber", -1) == 0);
    }

    // GET /management/v1/attacheddevices (#2312): every detected serial, HID and
    // camera device with the catalog entries it could be, over a fake tree.
    {
        // case: attacheddevices lists a fake port with its candidates, the configured marker and a lister error
        using alpacacore::catalog::FieldRef;
        using alpacacore::catalog::Role;
        static const std::vector<FieldRef> serial_fields = [] {
            FieldRef connection;
            connection.key = "connectionType";
            connection.role = Role::Discriminator;
            connection.default_value = std::string("auto");
            FieldRef port;
            port.key = "portPath";
            port.role = Role::PortPath;
            port.applies_when = alpacacore::catalog::AppliesWhen{"connectionType", "serial"};
            port.default_value = std::string();
            return std::vector<FieldRef>{connection, port};
        }();
        static const std::vector<FieldRef> camera_fields = [] {
            FieldRef index;
            index.key = "cameraIndex";
            index.kind = FieldRef::Kind::Int;
            index.role = Role::EnumerationIndex;
            index.default_value = std::int64_t{0};
            return std::vector<FieldRef>{index};
        }();
        const auto schema = [](alpacacore::catalog::DeviceKey key, const std::vector<FieldRef>& fields) {
            alpacacore::catalog::Schema s;
            s.key = std::move(key);
            s.display_name = "Attached";
            s.build_option = "ALPACACORE_ENABLE_ATTACHED";
            s.fields = fields;
            return s;
        };
        const alpacacore::catalog::DeviceKey focuser{"yyy", alpacacore::DeviceType::Focuser};
        const alpacacore::catalog::DeviceKey mount{"xxx", alpacacore::DeviceType::Telescope};

        alpacacore::test::FakeUsbSerialTree tree;
        const std::string node = tree.add_port("ttyUSB0", "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
        const std::string by_id = (tree.by_id() / "usb-1a86_USB_Serial-if00-port0").string();
        const std::string node_canonical = std::filesystem::canonical(node).string();

        // A saved yyy focuser on the raw node. yyy has no factory, so it fails
        // to load and stays a saved entry, which is what the marker reads.
        const ScopedCwd scratch;
        std::filesystem::create_directories("config");
        std::ofstream("config/registered_devices.json") << nlohmann::json::array({{{"vendor", "yyy"},
                                                                                   {"deviceType", "focuser"},
                                                                                   {"deviceNumber", 9491},
                                                                                   {"connectionType", "serial"},
                                                                                   {"portPath", node}}})
                                                               .dump();
        alpacahttp::Router router([&](alpacacore::catalog::DeviceCatalog& c) {
            c.add(schema(focuser, serial_fields));
            c.add(schema(mount, serial_fields));
            c.add(schema({"yyy", alpacacore::DeviceType::Camera}, camera_fields));
            c.add_usb_serial_identity({focuser, {"1a86", "CH340"}, {}});
            c.add_usb_serial_identity({mount, {"CH340", "USB_Serial"}, {}});
            c.add_camera_lister(
                "yyy", [] { return std::vector<alpacacore::catalog::AttachedCamera>{{0, "ZWO ASI432MM", "1a2b"}}; });
            c.add_hid_lister({"yyy", alpacacore::DeviceType::Focuser},
                             []() -> std::vector<alpacacore::catalog::AttachedHidDevice> {
                                 throw std::runtime_error("hid_init failed");
                             });
        });
        router.set_attached_device_roots(tree.roots());

        const auto response = route_request(router, "GET", "/management/v1/attacheddevices?ClientTransactionID=33");
        EXPECT(response.status_code() == 200);
        const auto json = nlohmann::json::parse(response.body(), nullptr, false);
        EXPECT(!json.is_discarded() && json.value("ErrorNumber", -1) == 0);
        EXPECT(json.value("ClientTransactionID", 0) == 33);
        // An all-vendors build registers the built-in serial identities and listers too: a built-in vendor that
        // ships a CH340 adds its own candidates to the same port, and a built-in lister may add a device or an
        // error. The test reads only the entries of its own vendors (yyy, xxx), in the order they were registered.
        const auto own = [](const nlohmann::json& list, const char* key) {
            nlohmann::json kept = nlohmann::json::array();
            for (const auto& item : list) {
                const std::string name = item.value(key, std::string());
                if (name == "yyy" || name == "xxx" || name.rfind("yyy ", 0) == 0) kept.push_back(item);
            }
            return kept;
        };
        const nlohmann::json devices = json["Value"].value("Devices", nlohmann::json::array());
        const nlohmann::json* port = nullptr;
        const nlohmann::json* camera = nullptr;
        for (const auto& device : devices) {
            if (device.value("Port", "") == by_id) port = &device;
            const auto candidates = device.value("Candidates", nlohmann::json::array());
            if (device.value("Kind", "") == "camera" && !candidates.empty() &&
                candidates[0].value("Vendor", "") == "yyy") {
                camera = &device;
            }
        }
        EXPECT(port != nullptr && camera != nullptr);
        if (port != nullptr && camera != nullptr) {
            EXPECT(port->value("Kind", "") == "serial");
            EXPECT(port->value("Node", "") == node_canonical);
            EXPECT(port->value("Name", "") == "usb-1a86_USB_Serial-if00-port0");
            EXPECT(own((*port)["Candidates"], "Vendor") == nlohmann::json::array({{{"Vendor", "yyy"},
                                                                                   {"DeviceType", "Focuser"},
                                                                                   {"Config",
                                                                                    {{"vendor", "yyy"},
                                                                                     {"deviceType", "focuser"},
                                                                                     {"connectionType", "serial"},
                                                                                     {"portPath", by_id}}}},
                                                                                  {{"Vendor", "xxx"},
                                                                                   {"DeviceType", "Telescope"},
                                                                                   {"Config",
                                                                                    {{"vendor", "xxx"},
                                                                                     {"deviceType", "telescope"},
                                                                                     {"connectionType", "serial"},
                                                                                     {"portPath", by_id}}}}}));
            EXPECT(port->value("Configured", false));
            EXPECT((*port)["ConfiguredAs"] ==
                   nlohmann::json::array({{{"DeviceType", "Focuser"}, {"DeviceNumber", 9491}}}));
            EXPECT(camera->value("Index", -1) == 0);
            EXPECT(camera->value("SerialNumber", "") == "1a2b");
            EXPECT(!camera->value("Configured", true));
            EXPECT((*camera)["Candidates"] ==
                   nlohmann::json::array(
                       {{{"Vendor", "yyy"},
                         {"DeviceType", "Camera"},
                         {"Config", {{"vendor", "yyy"}, {"deviceType", "camera"}, {"cameraIndex", 0}}}}}));
        }
        EXPECT(own(json["Value"]["Errors"], "Source") ==
               nlohmann::json::array({{{"Source", "yyy HID lister"}, {"Message", "hid_init failed"}}}));

        // The unversioned alias answers the same; any verb but GET is 405.
        const auto alias =
            nlohmann::json::parse(route_request(router, "GET", "/management/attacheddevices").body(), nullptr, false);
        EXPECT(!alias.is_discarded() && alias["Value"]["Devices"] == json["Value"]["Devices"]);
        const auto put = route_request(router, "PUT", "/management/v1/attacheddevices", "");
        EXPECT(put.status_code() == 405);
        EXPECT(put.get_header("Allow") == "GET");
        const auto put_json = nlohmann::json::parse(put.body(), nullptr, false);
        EXPECT(!put_json.is_discarded() && put_json.value("ErrorNumber", 0) == 0x40B);

        // attachedcameras keeps its own shape over the same lister.
        const auto cameras = nlohmann::json::parse(
            route_request(router, "GET", "/management/v1/attachedcameras?vendor=yyy").body(), nullptr, false);
        EXPECT(!cameras.is_discarded() &&
               cameras["Value"] ==
                   nlohmann::json::array({{{"Index", 0}, {"Name", "ZWO ASI432MM"}, {"Serial", "1a2b"}}}));
    }

    {
        // case: thermal switch camera bindings refuse a bad serial or an index below Auto
        alpacahttp::Router router;
        const auto refused = [&router](nlohmann::json body) {
            const auto json = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body(), nullptr, false);
            return !json.is_discarded() && json.value("ErrorNumber", 0) != 0;
        };
#ifdef ALPACACORE_ENABLE_ZWO
        EXPECT(refused({{"vendor", "zwo"},
                        {"deviceType", "switch"},
                        {"deviceNumber", 9601},
                        {"switchType", "dewheater"},
                        {"cameraIndex", 1},
                        {"serialNumber", "not-hex"}}));
        EXPECT(refused({{"vendor", "zwo"},
                        {"deviceType", "switch"},
                        {"deviceNumber", 9602},
                        {"switchType", "dewheater"},
                        {"cameraIndex", -2}}));
        // No index at all is Auto on the API path, and registers. A run that
        // aborted before the removal below left 9603 in the persisted file, so
        // clear it first or every later run fails here.
        nlohmann::json remove_body = {{"vendor", "zwo"}, {"deviceType", "switch"}, {"deviceNumber", 9603}};
        route_request(router, "POST", "/management/v1/removedevice", remove_body.dump());
        EXPECT(!refused(
            {{"vendor", "zwo"}, {"deviceType", "switch"}, {"deviceNumber", 9603}, {"switchType", "dewheater"}}));
        EXPECT(nlohmann::json::parse(
                   route_request(router, "POST", "/management/v1/removedevice", remove_body.dump()).body())
                   .value("ErrorNumber", -1) == 0);
#endif
#ifdef ALPACACORE_ENABLE_TOUPTEK
        EXPECT(refused({{"vendor", "touptek"},
                        {"deviceType", "switch"},
                        {"deviceNumber", 9661},
                        {"switchType", "thermal"},
                        {"cameraIndex", -2}}));
#endif
#ifdef ALPACACORE_ENABLE_PLAYERONE
        EXPECT(refused({{"vendor", "playerone"},
                        {"deviceType", "switch"},
                        {"deviceNumber", 9604},
                        {"cameraIndex", 0},
                        {"serialNumber", "POA\nforged"}}));
        EXPECT(
            refused({{"vendor", "playerone"}, {"deviceType", "switch"}, {"deviceNumber", 9605}, {"cameraIndex", -2}}));
#endif
    }

    {
        // case: router hands a catalog bind hook the stored peers and merges what it learns
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_bind_factory(router.catalog());
        const auto configure = [&](int number, int count) {
            return api_attempt(router,
                               nlohmann::json{{"vendor", "zzz"},
                                              {"deviceType", "focuser"},
                                              {"deviceNumber", number},
                                              {"count", count},
                                              {"ratio", 3.0}},
                               "Focuser");
        };
        // First entry: nothing stored yet, so no peers; the hook's learned host is
        // stored and its erased ratio is dropped from the saved entry.
        const auto first = configure(9260, 2);
        EXPECT(first.ok);
        EXPECT(first.config.value("host", std::string()) == "peers=0");
        EXPECT(!first.config.contains("ratio"));
        // Second entry: the stored first entry is a peer (count 2 already used).
        const auto clash = configure(9261, 2);
        EXPECT(!clash.ok);
        EXPECT(clash.message == "Invalid value for count: another zzz focuser already uses it");
        EXPECT(listed_entry(router, "Focuser", 9261).is_null());
        const auto second = configure(9261, 3);
        EXPECT(second.ok);
        EXPECT(second.config.value("host", std::string()) == "peers=1");
        remove_device(router, "zzz", "focuser", 9260);
        remove_device(router, "zzz", "focuser", 9261);
    }

    {
        // case: config a driver learns at connect is stored in its entry, and a removed entry ignores it
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_bind_factory(router.catalog());
        const auto add = [&] {
            return api_attempt(
                router,
                nlohmann::json{
                    {"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9262}, {"count", 7}, {"ratio", 3.0}},
                "Focuser");
        };
        EXPECT(add().ok);
        const auto store = alpacahttp::test_catalog::last_learned_at_connect;
        EXPECT(static_cast<bool>(store));
        alpacacore::catalog::DeviceConfig learned;
        learned.set("host", std::string("learned-at-connect"));
        store(learned);
        EXPECT(listed_entry(router, "Focuser", 9262).dump().find("learned-at-connect") != std::string::npos);
        remove_device(router, "zzz", "focuser", 9262);
        store(learned);
        EXPECT(listed_entry(router, "Focuser", 9262).is_null());
        // A new entry on that number has another UniqueID, so the old driver's late store leaves it alone.
        EXPECT(add().ok);
        store(learned);
        EXPECT(listed_entry(router, "Focuser", 9262).dump().find("learned-at-connect") == std::string::npos);
        remove_device(router, "zzz", "focuser", 9262);
    }

    {
        // case: a removed vendor's driver cannot store its learned config into another vendor's entry at that number
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_bind_factory(router.catalog());
        auto other_schema = alpacahttp::test_catalog::make_schema();
        other_schema.key.vendor = "yyy";
        auto other_factory = alpacahttp::test_catalog::make_factory();
        other_factory.key.vendor = "yyy";
        router.catalog().add(other_schema);
        router.catalog().add(other_factory);
        EXPECT(
            api_attempt(
                router,
                nlohmann::json{
                    {"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9263}, {"count", 7}, {"ratio", 3.0}},
                "Focuser")
                .ok);
        const auto store = alpacahttp::test_catalog::last_learned_at_connect;
        EXPECT(static_cast<bool>(store));
        const std::string uid = raw_listed_config(router, "Focuser", 9263).value("uniqueId", std::string());
        remove_device(router, "zzz", "focuser", 9263);
        // The web UI's edit flow: another vendor configured at the number, sending the old UniqueID (decision 0018).
        EXPECT(api_attempt(router,
                           nlohmann::json{{"vendor", "yyy"},
                                          {"deviceType", "focuser"},
                                          {"deviceNumber", 9263},
                                          {"count", 5},
                                          {"uniqueId", uid}},
                           "Focuser")
                   .ok);
        alpacacore::catalog::DeviceConfig learned;
        learned.set("host", std::string("learned-at-connect"));
        store(learned);
        const auto kept = listed_entry(router, "Focuser", 9263);
        EXPECT(!kept.is_null() && kept.dump().find("learned-at-connect") == std::string::npos);
        EXPECT(raw_listed_config(router, "Focuser", 9263).value("vendor", std::string()) == "yyy");
        remove_device(router, "yyy", "focuser", 9263);
    }

    {
        // case: a bind hook's registration warning reaches the configuredevice reply and the device card
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_bind_factory(router.catalog());
        // A run that aborted before the last removal left 9262 in the persisted file.
        route_request(router, "POST", "/management/v1/removedevice",
                      nlohmann::json{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9262}}.dump());
        const auto configure = [&](bool enabled) {
            nlohmann::json body = {
                {"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9262}, {"enabled", enabled}};
            return nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body(), nullptr, false);
        };
        const auto warned = configure(true);
        EXPECT(!warned.is_discarded() && warned.value("ErrorNumber", -1) == 0);
        EXPECT(warned.value("Value", "") == "Device registered successfully. Warning: zzz focuser 9262 is enabled");
        EXPECT(listed_entry(router, "Focuser", 9262).value("RegistrationWarning", "") == "zzz focuser 9262 is enabled");
        // The next registration of the number replaces it; one with nothing to say clears it.
        remove_device(router, "zzz", "focuser", 9262);
        const auto quiet = configure(false);
        EXPECT(!quiet.is_discarded() && quiet.value("Value", "") == "Device registered successfully");
        const auto listed = listed_entry(router, "Focuser", 9262);
        EXPECT(!listed.is_null() && !listed.contains("RegistrationWarning"));
        remove_device(router, "zzz", "focuser", 9262);
    }

    {
        // case: every configured device gets a persisted GUID as its UniqueID (#1471)
        alpacahttp::Router router;
        alpacahttp::test_catalog::add_schema_and_factory(router.catalog());
        const auto configure = [&](int number, const std::optional<std::string>& unique_id) {
            nlohmann::json body = {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", number}};
            if (unique_id) body["uniqueId"] = *unique_id;
            return api_attempt(router, body, "Focuser");
        };
        const auto listed_unique_id = [&](int number) {
            return listed_entry(router, "Focuser", number).value("UniqueID", std::string());
        };
        const auto first = configure(9471, std::nullopt);
        EXPECT(first.ok);
        const auto stored_id = [&](int number) {
            return raw_listed_config(router, "Focuser", number).value("uniqueId", std::string());
        };
        const std::string first_id = stored_id(9471);
        EXPECT(alpacacore::util::is_unique_id(first_id));
        EXPECT(listed_unique_id(9471) == first_id);  // the driver reports the stored ID

        // An ID another entry holds, or a device-number ID, is replaced.
        const auto copy = configure(9472, first_id);
        EXPECT(copy.ok);
        EXPECT(alpacacore::util::is_unique_id(stored_id(9472)));
        EXPECT(stored_id(9472) != first_id);
        // A stored-form ID (ZWO_UID_) is kept; a second entry sending it, or a device-number ID, gets a GUID.
        const auto legacy = configure(9473, std::string("ZWO_UID_00112233445566ff"));
        EXPECT(legacy.ok);
        EXPECT(stored_id(9473) == "ZWO_UID_00112233445566ff");
        const auto dup = configure(9475, std::string("ZWO_UID_00112233445566ff"));
        EXPECT(dup.ok);
        EXPECT(alpacacore::util::is_unique_id(stored_id(9475)));
        const auto slot = configure(9474, std::string("SkyWatcher_0"));
        EXPECT(slot.ok);
        EXPECT(alpacacore::util::is_unique_id(stored_id(9474)));
        // The web UI's edit of the ZWO_UID_ entry keeps it too.
        remove_device(router, "zzz", "focuser", 9473);
        EXPECT(configure(9473, std::string("ZWO_UID_00112233445566ff")).ok);
        EXPECT(stored_id(9473) == "ZWO_UID_00112233445566ff");

        // The web UI's edit removes the entry and re-adds it with its GUID: it is kept.
        remove_device(router, "zzz", "focuser", 9471);
        const auto edited = configure(9471, first_id);
        EXPECT(edited.ok);
        EXPECT(stored_id(9471) == first_id);
        EXPECT(listed_unique_id(9471) == first_id);
        for (const int number : {9471, 9472, 9473, 9474, 9475}) remove_device(router, "zzz", "focuser", number);
    }
    {
        // case: a stored entry gets a GUID once at load and keeps it across restarts (#1471)
        // The zzz factory is added after the constructor's load, so these entries
        // fail to load: faileddevices still lists each with its GUID.
        const ScopedCwd scratch;
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        std::filesystem::create_directories(file.parent_path());
        const std::string held = alpacacore::util::generate_unique_id();
        {
            std::ofstream out(file, std::ios::trunc);
            out << nlohmann::json::array(
                       {{{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9474}},
                        {{"vendor", "zzz"},
                         {"deviceType", "focuser"},
                         {"deviceNumber", 9475},
                         {"uniqueId", "ZWO_UID_00112233445566ff"}},
                        {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9476}, {"uniqueId", held}},
                        {{"vendor", "zzz"}, {"deviceType", "focuser"}, {"deviceNumber", 9477}, {"uniqueId", held}}})
                       .dump();
        }
        std::vector<std::string> first_ids;
        {
            alpacahttp::Router first;
            std::ifstream in(file);
            const auto stored = nlohmann::json::parse(in);
            EXPECT(stored.is_array() && stored.size() == 4);
            std::set<std::string> distinct;
            for (const auto& entry : stored) {
                const std::string id = entry.value("uniqueId", std::string());
                EXPECT(alpacacore::util::is_keepable_unique_id(id));
                first_ids.push_back(id);
                distinct.insert(id);
            }
            EXPECT(distinct.size() == 4);                        // the duplicated GUID is replaced in the later entry
            EXPECT(first_ids[1] == "ZWO_UID_00112233445566ff");  // a stored ZWO_UID_ is kept
            EXPECT(first_ids[2] == held);                        // the first holder keeps a valid GUID
            for (int i = 0; i < 4; ++i) {
                const auto row = listed_failed_entry(first, "focuser", 9474 + i);
                EXPECT(!row.is_null());
                EXPECT(row.value("UniqueID", std::string()) == first_ids[static_cast<std::size_t>(i)]);
            }
        }
        {
            alpacahttp::Router again;
            std::ifstream in(file);
            const auto stored = nlohmann::json::parse(in);
            for (std::size_t i = 0; i < 4; ++i) {
                EXPECT(stored[i].value("uniqueId", std::string()) == first_ids[i]);
            }
        }
    }
}
