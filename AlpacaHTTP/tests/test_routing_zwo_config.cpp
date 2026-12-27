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

void run_zwo_config(alpacahttp::Router& router) {
#ifdef ALPACACORE_ENABLE_ZWO
    {
        // zwo / camera
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9601},
                                           {"cameraIndex", 1},
                                           {"cameraId", 7},
                                           {"usbBandwidth", 65}},
                                          "Camera", 9601);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("cameraIndex", -1) == 1);
        EXPECT(cfg.value("cameraId", -1) == 7);
        EXPECT(cfg.value("usbBandwidth", -1) == 65);
        remove_device(router, "zwo", "camera", 9601);
        const auto restarted = persisted_attempt(cfg, "Camera");
        EXPECT(restarted.listed);
        EXPECT(restarted.config.value("usbBandwidth", -1) == 65);
    }
    {
        // case: zwo USB Limit rejects invalid API values and keeps blank unset
        nlohmann::json body = {{"vendor", "zwo"}, {"deviceType", "camera"}, {"deviceNumber", 9601}, {"cameraIndex", 0}};
        for (const auto& value : nlohmann::json::array({-1, 101, 40.5, true, "40", nlohmann::json::object()})) {
            body["usbBandwidth"] = value;
            const auto result = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body());
            EXPECT(result.value("ErrorNumber", 0) == 0x401);
            EXPECT(result.value("ErrorMessage", std::string()).find("usbBandwidth") != std::string::npos);
            const auto loaded = persisted_attempt(body, "Camera");
            if (value.is_number_integer()) {
                EXPECT(loaded.listed);
                EXPECT(!loaded.warnings.empty());
            } else {
                EXPECT(loaded.failed_listed);
                EXPECT(loaded.failed_entry.value("LoadError", false));
            }
        }
        body["usbBandwidth"] = nullptr;
        const auto cfg = roundtrip_config(router, body, "Camera", 9601);
        EXPECT(!cfg.contains("usbBandwidth") || cfg["usbBandwidth"].is_null());
        remove_device(router, "zwo", "camera", 9601);
        const auto restarted = persisted_attempt(cfg, "Camera");
        EXPECT(restarted.listed);
        EXPECT(!restarted.config.contains("usbBandwidth") || restarted.config["usbBandwidth"].is_null());
    }
    {
        // case: zwo device selectors are range-checked before narrowing
        constexpr std::uint64_t kTwoTo32 = std::uint64_t{1} << 32;
        struct SelectorCase {
            const char* device_type;
            const char* field;
            const char* other_field;
        };
        constexpr SelectorCase selectors[]{{"camera", "cameraIndex", "cameraId"},
                                           {"camera", "cameraId", "cameraIndex"},
                                           {"filterwheel", "filterwheelIndex", "filterwheelId"},
                                           {"filterwheel", "filterwheelId", "filterwheelIndex"},
                                           {"focuser", "focuserIndex", "focuserId"},
                                           {"focuser", "focuserId", "focuserIndex"},
                                           {"rotator", "rotatorIndex", "rotatorId"},
                                           {"rotator", "rotatorId", "rotatorIndex"},
                                           {"switch", "cameraIndex", "cameraId"},
                                           {"switch", "cameraId", "cameraIndex"}};
        int device_number = 9620;
        for (const auto& selector : selectors) {
            nlohmann::json body = {{"vendor", "zwo"},
                                   {"deviceType", selector.device_type},
                                   {"deviceNumber", device_number++},
                                   {selector.other_field, 0}};
            body[selector.field] = kTwoTo32 + 1;
            const auto result = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body());
            EXPECT(result.value("ErrorNumber", 0) == 0x401);
            EXPECT(result.value("ErrorMessage", std::string()).find(selector.field) != std::string::npos);
        }
        for (const char* field : {"cameraIndex", "cameraId"}) {
            nlohmann::json body = {{"vendor", "zwo"},
                                   {"deviceType", "camera"},
                                   {"deviceNumber", 9620},
                                   {"cameraIndex", 0},
                                   {"cameraId", 7}};
            body[field] = -2;
            const auto result = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body());
            EXPECT(result.value("ErrorNumber", 0) == 0x401);
            EXPECT(result.value("ErrorMessage", std::string()).find(field) != std::string::npos);
            // The camera keeps the arm's text for an out-of-range selector.
            EXPECT(result.value("ErrorMessage", std::string()) ==
                   std::string("Invalid value for ") + field + ": expected an integer from -1 to 2147483647");
        }
        for (const auto& [field, value, other_field] :
             {std::tuple{"cameraIndex", 0.0, "cameraId"}, std::tuple{"cameraId", 7.0, "cameraIndex"}}) {
            const int number = device_number++;
            nlohmann::json body = {{"vendor", "zwo"},
                                   {"deviceType", "camera"},
                                   {"deviceNumber", number},
                                   {field, value},
                                   {other_field, -1}};
            const auto result = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body());
            EXPECT(result.value("ErrorNumber", -1) == 0);
            const auto saved = listed_config(router, "Camera", number);
            EXPECT(saved.contains(field));
            EXPECT(saved.at(field).get<double>() == value);
            remove_device(router, "zwo", "camera", number);
        }

        const nlohmann::json max_index_config = {{"vendor", "zwo"},
                                                 {"deviceType", "camera"},
                                                 {"deviceNumber", 9630},
                                                 {"cameraIndex", std::numeric_limits<int>::max()}};
        const auto max_index = nlohmann::json::parse(
            route_request(router, "POST", "/management/v1/configuredevice", max_index_config.dump()).body());
        EXPECT(max_index.value("ErrorNumber", -1) == 0);
        remove_device(router, "zwo", "camera", 9630);

        for (const auto& [camera_index, camera_id, number] : {std::tuple{-1, 7, 9631}, std::tuple{0, -1, 9632}}) {
            const nlohmann::json sentinel_config = {{"vendor", "zwo"},
                                                    {"deviceType", "camera"},
                                                    {"deviceNumber", number},
                                                    {"cameraIndex", camera_index},
                                                    {"cameraId", camera_id}};
            const auto result = nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", sentinel_config.dump()).body());
            EXPECT(result.value("ErrorNumber", -1) == 0);
            remove_device(router, "zwo", "camera", number);
        }
    }
    {
        // case: zwo persisted out-of-range selectors are dropped without loading a different unit
        constexpr std::uint64_t kWrappedIndex = (std::uint64_t{1} << 32) + 1;
        struct PersistedSelectorCase {
            const char* device_type;
            const char* listed_type;
            const char* field;
        };
        constexpr PersistedSelectorCase selectors[]{{"camera", "Camera", "cameraIndex"},
                                                    {"camera", "Camera", "cameraId"},
                                                    {"filterwheel", "FilterWheel", "filterwheelIndex"},
                                                    {"filterwheel", "FilterWheel", "filterwheelId"},
                                                    {"focuser", "Focuser", "focuserIndex"},
                                                    {"focuser", "Focuser", "focuserId"},
                                                    {"rotator", "Rotator", "rotatorIndex"},
                                                    {"rotator", "Rotator", "rotatorId"},
                                                    {"switch", "Switch", "cameraIndex"},
                                                    {"switch", "Switch", "cameraId"}};
        int device_number = 9621;
        for (const auto& selector : selectors) {
            nlohmann::json entry = {
                {"vendor", "zwo"}, {"deviceType", selector.device_type}, {"deviceNumber", device_number}};
            entry[selector.field] = kWrappedIndex;
            const auto persisted = persisted_attempt(entry, selector.listed_type);
            if (!persisted.listed) {
                std::cerr << "Persisted ZWO selector failed to register: " << selector.device_type << "/"
                          << selector.field << " row=" << persisted.failed_entry.dump() << "\n";
                for (const auto& warning : persisted.warnings) std::cerr << "  warning: " << warning << "\n";
                for (const auto& error : persisted.errors) std::cerr << "  error: " << error << "\n";
            }
            EXPECT(persisted.listed);
            EXPECT(!persisted.config.contains(selector.field));
            EXPECT(any_warning_contains(persisted.warnings, selector.field));
            ++device_number;
        }
        const auto integral_float = persisted_attempt(
            {{"vendor", "zwo"}, {"deviceType", "camera"}, {"deviceNumber", device_number}, {"cameraIndex", 0.0}},
            "Camera");
        EXPECT(integral_float.listed);
        EXPECT(integral_float.config.contains("cameraIndex"));
        EXPECT(integral_float.config.at("cameraIndex").get<double>() == 0.0);
        const auto inapplicable_default = persisted_attempt({{"vendor", "zwo"},
                                                             {"deviceType", "switch"},
                                                             {"deviceNumber", device_number + 1},
                                                             {"switchType", "asiair"},
                                                             {"cameraIndex", -1}},
                                                            "Switch");
        EXPECT(inapplicable_default.listed);
        EXPECT(inapplicable_default.config.value("cameraIndex", 0) == -1);

        const ScopedCwd scratch;
        const std::filesystem::path persisted_file = std::filesystem::path("config") / "registered_devices.json";
        constexpr PersistedSelectorCase restart_cases[]{
            PersistedSelectorCase{"camera", "Camera", "cameraIndex"},
            PersistedSelectorCase{"filterwheel", "FilterWheel", "filterwheelIndex"},
            PersistedSelectorCase{"focuser", "Focuser", "focuserIndex"},
            PersistedSelectorCase{"rotator", "Rotator", "rotatorIndex"},
            PersistedSelectorCase{"switch", "Switch", "cameraIndex"},
        };
        nlohmann::json initial_entries = nlohmann::json::array();
        device_number = 9640;
        for (const auto& selector : restart_cases) {
            nlohmann::json entry = {{"vendor", "zwo"},
                                    {"deviceType", selector.device_type},
                                    {"deviceNumber", device_number++},
                                    {selector.field, kWrappedIndex}};
            initial_entries.push_back(entry);
        }
        std::filesystem::create_directories(persisted_file.parent_path());
        const auto write_entries = [&](const nlohmann::json& entries) {
            std::ofstream out(persisted_file, std::ios::trunc);
            out << entries.dump();
        };
        write_entries(initial_entries);

        nlohmann::json normalized_entries;
        {
            alpacahttp::Router first_startup;
            device_number = 9640;
            for (const auto& selector : restart_cases) {
                const auto row = listed_entry(first_startup, selector.listed_type, device_number++);
                EXPECT(!row.is_null());
                EXPECT(!row.value("LoadError", false));
            }
            std::ifstream in(persisted_file);
            in >> normalized_entries;
            device_number = 9640;
            for (const auto& selector : restart_cases) {
                remove_device(first_startup, "zwo", selector.device_type, device_number++);
            }
        }
        write_entries(normalized_entries);
        {
            alpacahttp::Router second_startup;
            device_number = 9640;
            for (const auto& selector : restart_cases) {
                const auto row = listed_entry(second_startup, selector.listed_type, device_number++);
                EXPECT(!row.is_null());
                EXPECT(!row.value("LoadError", false));
                EXPECT(!row.value("Config", nlohmann::json::object()).contains(selector.field));
                if (std::string_view(selector.device_type) == "camera") {
                    const auto connect = nlohmann::json::parse(
                        route_request(second_startup, "PUT", "/api/v1/camera/9640/connected", "Connected=true").body());
                    EXPECT(connect.value("ErrorNumber", 0) != 0);
                }
            }
            device_number = 9640;
            for (const auto& selector : restart_cases) {
                remove_device(second_startup, "zwo", selector.device_type, device_number++);
            }
        }
    }
    {
        // case: zwo persisted selectors that are not integers are dropped and the entry still loads
        // The arm dropped a stored "1" or true or 1.5 and registered the camera; the typed read
        // refuses the wrong type, so the router drops the key first and forgets it in the file.
        struct BadSelector {
            const char* device_type;
            const char* listed_type;
            const char* field;
        };
        constexpr BadSelector selectors[]{{"camera", "Camera", "cameraIndex"},
                                          {"camera", "Camera", "cameraId"},
                                          {"filterwheel", "FilterWheel", "filterwheelIndex"},
                                          {"focuser", "Focuser", "focuserId"},
                                          {"rotator", "Rotator", "rotatorIndex"},
                                          {"switch", "Switch", "cameraId"}};
        int device_number = 9680;
        for (const auto& selector : selectors) {
            for (const nlohmann::json& bad : {nlohmann::json("1"), nlohmann::json(true), nlohmann::json(1.5)}) {
                nlohmann::json entry = {
                    {"vendor", "zwo"}, {"deviceType", selector.device_type}, {"deviceNumber", device_number++}};
                entry[selector.field] = bad;
                const auto persisted = persisted_attempt(entry, selector.listed_type);
                EXPECT(persisted.listed);
                EXPECT(!persisted.config.contains(selector.field));
                EXPECT(any_warning_contains(persisted.warnings, selector.field));
            }
        }
        // An API request with such a selector is still refused.
        const nlohmann::json api_body = {
            {"vendor", "zwo"}, {"deviceType", "camera"}, {"deviceNumber", device_number}, {"cameraIndex", "1"}};
        const auto refused = nlohmann::json::parse(
            route_request(router, "POST", "/management/v1/configuredevice", api_body.dump()).body());
        EXPECT(refused.value("ErrorNumber", 0) == 0x401);
        EXPECT(refused.value("ErrorMessage", std::string()).find("cameraIndex") != std::string::npos);
    }
    {
        // case: zwo camera identity keys round trip and refuse control bytes (#914)
        // The form resends the learned identity after remove + add.
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9608},
                                           {"cameraIndex", 1},
                                           {"cameraId", 7},
                                           {"serialNumber", "0c190e111d020900"},
                                           {"cameraName", "ZWO ASI533MC Pro"}},
                                          "Camera", 9608);
        EXPECT(cfg.value("serialNumber", std::string()) == "0c190e111d020900");
        EXPECT(cfg.value("cameraName", std::string()) == "ZWO ASI533MC Pro");
        remove_device(router, "zwo", "camera", 9608);

        for (const char* field : {"serialNumber", "cameraName"}) {
            nlohmann::json bad = {{"vendor", "zwo"},
                                  {"deviceType", "camera"},
                                  {"deviceNumber", 9608},
                                  {"cameraIndex", 1},
                                  {field, "0c19\nforged log line"}};
            const auto response = route_request(router, "POST", "/management/v1/configuredevice", bad.dump());
            const auto json = nlohmann::json::parse(response.body());
            EXPECT(json.value("ErrorNumber", 0) == 0x401);
            EXPECT(json.value("ErrorMessage", std::string()).find(field) != std::string::npos);
        }
        nlohmann::json not_hex = {{"vendor", "zwo"},
                                  {"deviceType", "camera"},
                                  {"deviceNumber", 9608},
                                  {"cameraIndex", 1},
                                  {"serialNumber", "not-hex!"}};
        const auto not_hex_json = nlohmann::json::parse(
            route_request(router, "POST", "/management/v1/configuredevice", not_hex.dump()).body());
        EXPECT(not_hex_json.value("ErrorNumber", 0) == 0x401);
    }
    {
        // case: zwo camera refuses a serial another entry holds (#914)
        const auto configure = [&](int number, const char* field, const char* value) {
            nlohmann::json body = {{"vendor", "zwo"},
                                   {"deviceType", "camera"},
                                   {"deviceNumber", number},
                                   {"cameraIndex", number - 9600},
                                   {field, value}};
            return nlohmann::json::parse(
                route_request(router, "POST", "/management/v1/configuredevice", body.dump()).body());
        };
        EXPECT(configure(9608, "serialNumber", "0c190e111d020900").value("ErrorNumber", -1) == 0);
        const auto dup_serial = configure(9609, "serialNumber", "0c190e111d020900");
        EXPECT(dup_serial.value("ErrorNumber", 0) == 0x401);
        EXPECT(dup_serial.value("ErrorMessage", std::string()).find("serialNumber") != std::string::npos);
        remove_device(router, "zwo", "camera", 9608);
        EXPECT(configure(9609, "serialNumber", "0c190e111d020900").value("ErrorNumber", -1) == 0);
        remove_device(router, "zwo", "camera", 9609);
    }
    {
        // case: zwo camera stored entries with a bad or duplicate identity stay listed (#914)
        // The API refuses invalid identity fields; persisted invalid fields are dropped, and a
        // selector-less camera remains registered until an operator reconfigures it.
        const ScopedCwd scratch;
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        std::filesystem::create_directories(file.parent_path());
        {
            std::ofstream out(file, std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9712},
                                           {"cameraIndex", 0},
                                           {"serialNumber", "not-hex!"},
                                           {"cameraName", "ZWO ASI120MM Mini"}},
                                          {{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9713},
                                           {"cameraIndex", 1},
                                           {"serialNumber", "0c190e111d020900"},
                                           {"uniqueId", "ZWO_UID_00112233445566ff"}},
                                          {{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9714},
                                           {"cameraIndex", 2},
                                           {"serialNumber", "0c190e111d020900"},
                                           {"uniqueId", "ZWO_UID_00112233445566ff"}}})
                       .dump();
        }
        std::vector<std::string> first_ids;
        {
            alpacahttp::Router stored;
            for (const int number : {9713, 9714}) {
                EXPECT(!listed_entry(stored, "Camera", number).is_null());
                first_ids.push_back(raw_listed_config(stored, "Camera", number).value("uniqueId", std::string()));
            }
            EXPECT(!listed_entry(stored, "Camera", 9712).is_null());
            // Decision 0018: a stored ZWO_UID_ is kept; the later entry holding the same value
            // gets a minted GUID at load, written back.
            EXPECT(first_ids[0] == "ZWO_UID_00112233445566ff");
            EXPECT(alpacacore::util::is_unique_id(first_ids[1]));
            EXPECT(alpacacore::util::is_unique_id(
                raw_listed_config(stored, "Camera", 9712).value("uniqueId", std::string())));
            EXPECT(first_ids[0] != first_ids[1]);
            // Two stored entries sharing a serial: the first drops it, the second keeps it.
            EXPECT(listed_config(stored, "Camera", 9713).value("serialNumber", std::string()).empty());
            EXPECT(listed_config(stored, "Camera", 9714).value("serialNumber", std::string()) == "0c190e111d020900");
        }
        {
            // A second start over the same file reports the same ids.
            alpacahttp::Router again;
            EXPECT(raw_listed_config(again, "Camera", 9713).value("uniqueId", std::string()) == first_ids[0]);
            EXPECT(raw_listed_config(again, "Camera", 9714).value("uniqueId", std::string()) == first_ids[1]);
            for (const int number : {9712, 9713, 9714}) {
                remove_device(again, "zwo", "camera", number);
            }
        }
        {
            // A selector-less persisted entry stays listed; editing it removes the
            // unresolved driver first, and the form resends its saved GUID (decision 0018).
            {
                std::ofstream out(file, std::ios::trunc);
                out << nlohmann::json::array({{{"vendor", "zwo"},
                                               {"deviceType", "camera"},
                                               {"deviceNumber", 9715},
                                               {"uniqueId", "ZWO_UID_0011223344556677"}}})
                           .dump();
            }
            alpacahttp::Router unresolved;
            const auto listed = listed_entry(unresolved, "Camera", 9715);
            EXPECT(!listed.is_null());
            const std::string saved_id =
                listed.value("Config", nlohmann::json::object()).value("uniqueId", std::string());
            EXPECT(saved_id == "ZWO_UID_0011223344556677");  // a stored ZWO_UID_ is kept (decision 0018)
            remove_device(unresolved, "zwo", "camera", 9715);

            const nlohmann::json body = {{"vendor", "zwo"},
                                         {"deviceType", "camera"},
                                         {"deviceNumber", 9715},
                                         {"cameraIndex", 1},
                                         {"uniqueId", saved_id}};
            const auto reply = nlohmann::json::parse(
                route_request(unresolved, "POST", "/management/v1/configuredevice", body.dump()).body());
            EXPECT(reply.value("ErrorNumber", -1) == 0);
            EXPECT(raw_listed_config(unresolved, "Camera", 9715).value("uniqueId", std::string()) == saved_id);
            remove_device(unresolved, "zwo", "camera", 9715);
        }
        // Falsified by: dropping the uniqueId write-back in load_persisted_devices (the GUIDs are
        // not stored and differ on the second load) or clearing only the serial of a pair.
        // Falsified by: making the Persisted arm of check_identity_field or the duplicate block return
        // false (the entry would be skipped and not listed).
    }
    {
        // case: a stored entry that fails to load still holds its GUID against a new device (#1471)
        // A hand-edited numeric serialNumber fails that entry's own load; its GUID is
        // still taken, so a second camera sending the same value gets its own.
        const ScopedCwd scratch;
        const std::filesystem::path file = std::filesystem::path("config") / "registered_devices.json";
        std::filesystem::create_directories(file.parent_path());
        const std::string held = alpacacore::util::generate_unique_id();
        {
            std::ofstream out(file, std::ios::trunc);
            out << nlohmann::json::array({{{"vendor", "zwo"},
                                           {"deviceType", "camera"},
                                           {"deviceNumber", 9716},
                                           {"cameraIndex", 0},
                                           {"serialNumber", 5},
                                           {"uniqueId", held}}})
                       .dump();
        }
        alpacahttp::Router stored;
        EXPECT(listed_entry(stored, "Camera", 9716).is_null());
        const nlohmann::json body = {{"vendor", "zwo"},
                                     {"deviceType", "camera"},
                                     {"deviceNumber", 9717},
                                     {"cameraIndex", 1},
                                     {"uniqueId", held}};
        const auto reply =
            nlohmann::json::parse(route_request(stored, "POST", "/management/v1/configuredevice", body.dump()).body());
        EXPECT(reply.value("ErrorNumber", -1) == 0);
        const std::string given = raw_listed_config(stored, "Camera", 9717).value("uniqueId", std::string());
        EXPECT(alpacacore::util::is_unique_id(given));
        EXPECT(given != held);
        remove_device(stored, "zwo", "camera", 9717);
    }
    {
        // zwo / filterwheel
        const auto cfg =
            roundtrip_config(router,
                             {{"vendor", "zwo"},
                              {"deviceType", "filterwheel"},
                              {"deviceNumber", 9602},
                              {"filterwheelIndex", 1},
                              {"filterwheelId", 5},
                              {"filterNames", nlohmann::json::array({"Lum", "Red", "Green", "Blue", "Ha"})}},
                             "FilterWheel", 9602);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("filterwheelIndex", -1) == 1);
        EXPECT(cfg.value("filterwheelId", -1) == 5);
        EXPECT(cfg.contains("filterNames"));
        EXPECT(cfg["filterNames"].size() == 5);
        EXPECT(cfg["filterNames"][4] == "Ha");
        remove_device(router, "zwo", "filterwheel", 9602);
    }
    {
        // zwo / focuser
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "focuser"},
                                           {"deviceNumber", 9603},
                                           {"focuserIndex", 1},
                                           {"focuserId", 3}},
                                          "Focuser", 9603);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("focuserIndex", -1) == 1);
        EXPECT(cfg.value("focuserId", -1) == 3);
        remove_device(router, "zwo", "focuser", 9603);
    }
    {
        // zwo / rotator
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "rotator"},
                                           {"deviceNumber", 9604},
                                           {"rotatorIndex", 1},
                                           {"rotatorId", 2}},
                                          "Rotator", 9604);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("rotatorIndex", -1) == 1);
        EXPECT(cfg.value("rotatorId", -1) == 2);
        remove_device(router, "zwo", "rotator", 9604);
    }
    {
        // zwo / switch (dew heater — the default switchType)
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9605},
                                           {"switchType", "dewheater"},
                                           {"cameraIndex", 1},
                                           {"cameraId", 4}},
                                          "Switch", 9605);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "dewheater");
        EXPECT(cfg.value("cameraIndex", -1) == 1);
        EXPECT(cfg.value("cameraId", -1) == 4);
        remove_device(router, "zwo", "switch", 9605);
    }
    {
        // zwo / switch (ASIAIR Pro/CM4 — libgpiod backend): gpioChip +
        // pwmFrequencyHz + per-port gpio/name/pwm must all survive (the ports
        // array is copied wholesale; a deep-filter regression would strip gpio).
        nlohmann::json ports = nlohmann::json::array(
            {{{"gpio", 12}, {"name", "Mount"}, {"pwm", false}}, {{"gpio", 13}, {"name", "Dew Heater"}, {"pwm", true}}});
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9606},
                                           {"switchType", "asiair"},
                                           {"gpioChip", "/dev/gpiochip0"},
                                           {"pwmFrequencyHz", 200},
                                           {"powerOnState", "restore"},
                                           {"ports", ports}},
                                          "Switch", 9606);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "asiair");
        EXPECT(cfg.value("gpioChip", "") == "/dev/gpiochip0");
        EXPECT(cfg.value("pwmFrequencyHz", -1) == 200);
        EXPECT(cfg.value("powerOnState", "") == "restore");  // decision 0021
        EXPECT(cfg.contains("ports"));
        EXPECT(cfg["ports"].size() == 2);
        EXPECT(cfg["ports"][0].value("gpio", -1) == 12);
        EXPECT(cfg["ports"][1].value("name", "") == "Dew Heater");
        EXPECT(cfg["ports"][1].value("pwm", false) == true);
        remove_device(router, "zwo", "switch", 9606);
    }
    {
        // zwo / switch (ASIAIR Plus RK3568 — kernel-module backend):
        // devicePath instead of gpioChip; ports entries carry name/pwm only.
        nlohmann::json ports = nlohmann::json::array({{{"name", "DC1"}, {"pwm", true}}});
        const auto cfg = roundtrip_config(router,
                                          {{"vendor", "zwo"},
                                           {"deviceType", "switch"},
                                           {"deviceNumber", 9607},
                                           {"switchType", "asiair-plus-rk3568"},
                                           {"devicePath", "/dev/pwm-gpio-misc"},
                                           {"pwmFrequencyHz", 50},
                                           {"powerOnState", "off"},
                                           {"ports", ports}},
                                          "Switch", 9607);
        EXPECT(cfg.is_object() && !cfg.empty());
        EXPECT(cfg.value("switchType", "") == "asiair-plus-rk3568");
        EXPECT(cfg.value("devicePath", "") == "/dev/pwm-gpio-misc");
        EXPECT(cfg.value("pwmFrequencyHz", -1) == 50);
        EXPECT(cfg.value("powerOnState", "") == "off");  // decision 0021
        EXPECT(cfg.contains("ports"));
        EXPECT(cfg["ports"][0].value("pwm", false) == true);
        // The gpioChip key belongs to the libgpiod variants only.
        EXPECT(!cfg.contains("gpioChip"));
        remove_device(router, "zwo", "switch", 9607);
    }
#endif
}
