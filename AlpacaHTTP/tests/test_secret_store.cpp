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

// The device secrets file on its own (issue #3195), over a temp directory: the file mode, the record lookup by unique
// ID and type, the keep-other-keys write, the prune, and a corrupt or malformed file. No Router, no catalog.

#include <alpacacore/util/logging.h>
#include <sys/stat.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "http/secret_store.h"
#include "test_assert.h"

namespace {

namespace fs = std::filesystem;
using alpacahttp::SecretStore;

const std::string kUid = "123e4567-e89b-42d3-a456-426614174000";
const std::string kOtherUid = "223e4567-e89b-42d3-a456-426614174001";
const std::string kKey = "0123456789abcdef0123456789abcdef";

struct TempDir {
    fs::path path;
    TempDir() {
        static std::atomic<int> counter{0};
        path = fs::temp_directory_path() /
               ("alpacahttp_secrets_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
                "_" + std::to_string(counter++));
        fs::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
};

void write_text(const fs::path& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << text;
}

std::string read_text(const fs::path& path) {
    std::ifstream in(path);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

fs::perms mode_of(const fs::path& path) { return fs::status(path).permissions() & fs::perms::all; }

// Every log line one case sees.
struct Lines {
    std::mutex mutex;
    std::vector<std::string> lines;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    Lines() {
        alpacacore::logging::set_log_sink([this](alpacacore::logging::LogLevel, std::string_view, std::string_view m) {
            std::lock_guard<std::mutex> lock(mutex);
            lines.emplace_back(m);
        });
    }
    ~Lines() { alpacacore::logging::set_log_sink(previous); }
    bool any_contains(const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& l : lines) {
            if (l.find(text) != std::string::npos) return true;
        }
        return false;
    }
};

}  // namespace

int main() {
    std::cout << "Testing the device secrets file...\n";
    {
        // case: no file is an empty store, and a lookup writes nothing
        TempDir dir;
        SecretStore store(dir.path);
        EXPECT(store.file() == dir.path / "secrets.json");
        store.load();
        EXPECT(store.get(kUid, "observingconditions", 0).empty());
        EXPECT(!fs::exists(store.file()));
    }
    {
        // case: put writes the file 0600 under any umask, and a new store reads the key back by ID and type
        // Falsified by: secret_store.cpp save_locked() calling write_file_atomic() without kSecretsMode (0644).
        TempDir dir;
        const mode_t saved = ::umask(0);
        SecretStore store(dir.path);
        store.load();
        EXPECT(store.put(kUid, "ObservingConditions", 0, nlohmann::json{{"apiKey", kKey}}));
        ::umask(saved);
        EXPECT(mode_of(store.file()) == (fs::perms::owner_read | fs::perms::owner_write));
        SecretStore again(dir.path);
        again.load();
        EXPECT(again.get(kUid, "observingconditions", 0) == (nlohmann::json{{"apiKey", kKey}}));
        EXPECT(again.get(kUid, "OBSERVINGCONDITIONS", 0).value("apiKey", "") == kKey);
        EXPECT(again.get(kUid, "focuser", 0).empty());
        EXPECT(again.get(kOtherUid, "observingconditions", 0).empty());
        // Found by type, number and unique ID: the same device at another number has no key.
        // Falsified by: get() not comparing the device number (the key is found at number 1).
        EXPECT(again.get(kUid, "observingconditions", 1).empty());
    }
    {
        // case: remove deletes the device's record and saves; another device's record stays
        // Falsified by: remove() not saving (the deleted key stays in the file).
        TempDir dir;
        SecretStore store(dir.path);
        store.load();
        EXPECT(store.put(kUid, "observingconditions", 0, nlohmann::json{{"apiKey", kKey}}));
        EXPECT(store.put(kOtherUid, "observingconditions", 1, nlohmann::json{{"apiKey", "other"}}));
        EXPECT(store.remove(kUid, "ObservingConditions"));
        EXPECT(!store.remove(kUid, "observingconditions"));
        EXPECT(store.get(kUid, "observingconditions", 0).empty());
        EXPECT(read_text(store.file()).find(kKey) == std::string::npos);
        EXPECT(store.get(kOtherUid, "observingconditions", 1).value("apiKey", "") == "other");
    }
    {
        // case: put keeps the device's other keys, moves the record to a new device number, and writes nothing when
        // unchanged
        // Falsified by: put() replacing the record's secrets object (the other key is gone).
        TempDir dir;
        SecretStore store(dir.path);
        store.load();
        EXPECT(store.put(kUid, "observingconditions", 0, nlohmann::json{{"apiKey", kKey}, {"token", "t1"}}));
        EXPECT(store.put(kUid, "observingconditions", 2, nlohmann::json{{"apiKey", "new"}}));
        EXPECT(store.get(kUid, "observingconditions", 2) == (nlohmann::json{{"apiKey", "new"}, {"token", "t1"}}));
        const auto on_disk = nlohmann::json::parse(read_text(store.file()));
        EXPECT(on_disk["devices"].size() == 1);
        EXPECT(on_disk["devices"][0]["deviceNumber"] == 2);
        fs::remove(store.file());
        EXPECT(store.put(kUid, "observingconditions", 2, nlohmann::json{{"apiKey", "new"}}));
        EXPECT(!fs::exists(store.file()));
    }
    {
        // case: prune drops the records of unique IDs no longer configured, and saves only when it dropped one
        // Falsified by: prune() not saving (the dropped key stays in the file).
        TempDir dir;
        SecretStore store(dir.path);
        store.load();
        EXPECT(store.put(kUid, "observingconditions", 0, nlohmann::json{{"apiKey", kKey}}));
        EXPECT(store.put(kOtherUid, "observingconditions", 1, nlohmann::json{{"apiKey", "other"}}));
        EXPECT(store.prune({kUid, kOtherUid}) == 0);
        EXPECT(store.prune({kOtherUid}) == 1);
        EXPECT(store.get(kUid, "observingconditions", 0).empty());
        EXPECT(read_text(store.file()).find(kKey) == std::string::npos);
        EXPECT(read_text(store.file()).find("other") != std::string::npos);
    }
    {
        // case: a file that is not a secrets file is set aside with an ERROR, and the store starts empty
        // Falsified by: load() keeping the corrupt file in place (the next put overwrites what an operator could
        // recover).
        for (const std::string& text :
             {std::string("{not json"), std::string("[]"), std::string(R"({"devices":{}})")}) {
            TempDir dir;
            write_text(dir.path / "secrets.json", text);
            Lines log;
            SecretStore store(dir.path);
            store.load();
            EXPECT(store.get(kUid, "observingconditions", 0).empty());
            EXPECT(!fs::exists(store.file()));
            bool aside = false;
            for (const auto& item : fs::directory_iterator(dir.path)) {
                aside = aside || item.path().filename().string().rfind("secrets.json.corrupt-", 0) == 0;
            }
            EXPECT(aside);
            EXPECT(log.any_contains("is not a secrets file; set aside as"));
        }
    }
    {
        // case: a malformed record is dropped with a WARNING that names no value; the good one is kept
        // Falsified by: valid_record() accepting a secret that is not a string (a number reaches the driver config).
        TempDir dir;
        const nlohmann::json file = {
            {"devices",
             {{{"uniqueId", kUid},
               {"deviceType", "observingconditions"},
               {"deviceNumber", 0},
               {"secrets", {{"apiKey", kKey}}}},
              {{"uniqueId", kOtherUid},
               {"deviceType", "observingconditions"},
               {"deviceNumber", 1},
               {"secrets", {{"apiKey", 12345}}}},
              {{"uniqueId", ""}, {"deviceType", "focuser"}, {"deviceNumber", 0}, {"secrets", nlohmann::json::object()}},
              {{"uniqueId", kOtherUid}, {"deviceType", 7}, {"deviceNumber", 0}, {"secrets", nlohmann::json::object()}},
              {{"uniqueId", kOtherUid},
               {"deviceType", "focuser"},
               {"deviceNumber", "0"},
               {"secrets", nlohmann::json::object()}},
              {{"uniqueId", kOtherUid}, {"deviceType", "focuser"}, {"deviceNumber", 0}, {"secrets", "x"}},
              "not an object"}}};
        write_text(dir.path / "secrets.json", file.dump());
        Lines log;
        SecretStore store(dir.path);
        store.load();
        EXPECT(store.get(kUid, "observingconditions", 0).value("apiKey", "") == kKey);
        EXPECT(store.get(kOtherUid, "observingconditions", 1).empty());
        EXPECT(log.any_contains("Ignored 6 malformed record(s)"));
        EXPECT(!log.any_contains("12345"));
    }
    {
        // case: a file that cannot be written is an ERROR and put() returns false; no line names the key
        // Falsified by: save_locked() logging the JSON it failed to write (the key reaches the log).
        TempDir dir;
        SecretStore store(dir.path / "missing");  // a directory that does not exist
        store.load();
        Lines log;
        EXPECT(!store.put(kUid, "observingconditions", 0, nlohmann::json{{"apiKey", kKey}}));
        EXPECT(log.any_contains("Device secrets could NOT be written to"));
        EXPECT(!log.any_contains(kKey));
    }
    std::cout << "All secret store tests passed\n";
    return 0;
}
