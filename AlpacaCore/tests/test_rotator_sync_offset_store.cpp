// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include <alpacacore/util/flat_number_file.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/unique_id.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "rotator_sync_offset_test_dir.h"

using alpacacore::util::RotatorSyncOffsetStore;

TEST_CASE("Rotator sync offset store - round trip", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    CHECK(RotatorSyncOffsetStore::load("A") == 0.0);
    REQUIRE(RotatorSyncOffsetStore::save("A", 30.25));
    CHECK(RotatorSyncOffsetStore::load("A") == 30.25);
    REQUIRE(RotatorSyncOffsetStore::save("A", -12.5));
    CHECK(RotatorSyncOffsetStore::load("A") == -12.5);
}

TEST_CASE("Rotator sync offset store - two keys kept", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 30.0));
    REQUIRE(RotatorSyncOffsetStore::save("ZWO_CAA_SN_123", 90.5));
    CHECK(RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_0") == 30.0);
    CHECK(RotatorSyncOffsetStore::load("ZWO_CAA_SN_123") == 90.5);
    CHECK(RotatorSyncOffsetStore::load("other") == 0.0);
}

TEST_CASE("Rotator sync offset store - missing or corrupt file loads 0", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    CHECK(RotatorSyncOffsetStore::load("A") == 0.0);

    std::filesystem::create_directories(dir.file().parent_path());
    for (const char* bad : {"", "not json", "{\"A\": ", "{\"A\": \"x\"}", "[1,2]", "{\"A\" 3}"}) {
        {
            std::ofstream(dir.file(), std::ios::trunc) << bad;
        }
        CHECK(RotatorSyncOffsetStore::load("A") == 0.0);
    }
    // A save over a corrupt file recovers.
    REQUIRE(RotatorSyncOffsetStore::save("A", 5.0));
    CHECK(RotatorSyncOffsetStore::load("A") == 5.0);
}

TEST_CASE("Rotator sync offset store - failed save returns false without throwing", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    // A regular file where the parent directory should be.
    { std::ofstream(dir.file().parent_path().parent_path() / "state") << "x"; }
    bool ok = true;
    CHECK_NOTHROW(ok = RotatorSyncOffsetStore::save("A", 1.0));
    CHECK_FALSE(ok);
    CHECK(RotatorSyncOffsetStore::load("A") == 0.0);
}

TEST_CASE("Rotator sync offset store - unreadable file logs a warning", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    { std::ofstream(dir.file(), std::ios::trunc) << "not json"; }

    std::vector<std::string> warnings;
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&warnings](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn) {
                warnings.emplace_back(message);
            }
        });
    const double loaded = RotatorSyncOffsetStore::load("A");
    const bool saved = RotatorSyncOffsetStore::save("A", std::nan(""));
    alpacacore::logging::set_log_sink(previous);

    CHECK(loaded == 0.0);
    CHECK_FALSE(saved);
    REQUIRE(warnings.size() == 2);
    CHECK(warnings[0].find(dir.file().string()) != std::string::npos);
    CHECK(warnings[1].find("non-finite") != std::string::npos);
}

TEST_CASE("Rotator sync offset store - load_or_adopt moves a legacy entry to the new key once",
          "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    REQUIRE(RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_0", 12.5));
    // Decision 0018: the first connect after the upgrade moves the offset to the GUID.
    CHECK(RotatorSyncOffsetStore::load_or_adopt("guid-a", "WANDERERASTRO_ROTATOR_0") == 12.5);
    CHECK(RotatorSyncOffsetStore::load("guid-a") == 12.5);
    CHECK(RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_0") == 0.0);
    CHECK(RotatorSyncOffsetStore::load_or_adopt("guid-a", "WANDERERASTRO_ROTATOR_0") == 12.5);

    // An entry already under the new key wins and the legacy one is left alone.
    REQUIRE(RotatorSyncOffsetStore::save("legacy-b", 1.0));
    REQUIRE(RotatorSyncOffsetStore::save("guid-b", 2.0));
    CHECK(RotatorSyncOffsetStore::load_or_adopt("guid-b", "legacy-b") == 2.0);
    CHECK(RotatorSyncOffsetStore::load("legacy-b") == 1.0);

    // Neither key: 0. Same key twice: a plain load.
    CHECK(RotatorSyncOffsetStore::load_or_adopt("guid-c", "legacy-c") == 0.0);
    CHECK(RotatorSyncOffsetStore::load_or_adopt("guid-b", "guid-b") == 2.0);
}

TEST_CASE("Rotator sync offset store - prune drops GUID keys no device holds and keeps the rest",
          "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    const std::string live = alpacacore::util::generate_unique_id();
    const std::string removed = alpacacore::util::generate_unique_id();
    REQUIRE(RotatorSyncOffsetStore::save(live, 1.0));
    REQUIRE(RotatorSyncOffsetStore::save(removed, 2.0));
    REQUIRE(RotatorSyncOffsetStore::save("WANDERERASTRO_ROTATOR_3", 3.0));
    CHECK(RotatorSyncOffsetStore::prune_unknown_unique_ids({live}) == 1);
    CHECK(RotatorSyncOffsetStore::load(live) == 1.0);
    CHECK(RotatorSyncOffsetStore::load(removed) == 0.0);
    // Prune removes only GUID keys; a driver-built legacy key is left as it is.
    CHECK(RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_3") == 3.0);
    CHECK(RotatorSyncOffsetStore::prune_unknown_unique_ids({live}) == 0);
}

TEST_CASE("Rotator sync offset store - prune drops the Reverse entry of a removed rotator with its offset",
          "[rotator][sync-offset][unit][issue3912]") {
    alpacacore::test::TempSyncOffsetDir dir;
    const std::string suffix = RotatorSyncOffsetStore::kMirrorSuffix;
    const std::string live = alpacacore::util::generate_unique_id();
    const std::string removed = alpacacore::util::generate_unique_id();
    for (const std::string& key : {live, removed, std::string("WANDERERASTRO_ROTATOR_3")}) {
        REQUIRE(RotatorSyncOffsetStore::save(key, 5.0));
        REQUIRE(RotatorSyncOffsetStore::save(key + suffix, 1.0));
    }
    CHECK(RotatorSyncOffsetStore::prune_unknown_unique_ids({live}) == 2);
    CHECK(RotatorSyncOffsetStore::load(live + suffix) == 1.0);
    CHECK(RotatorSyncOffsetStore::load(removed + suffix) == 0.0);
    CHECK(RotatorSyncOffsetStore::load("WANDERERASTRO_ROTATOR_3" + suffix) == 1.0);
}

// open-astro#2896: the reader logs a WARN on a malformed file; a log sink that throws there reaches each catch.
TEST_CASE("Rotator sync offset store - a read that throws a non-std exception is swallowed",
          "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    { std::ofstream(dir.file(), std::ios::trunc) << "not json"; }
    const alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::NonStd, 4);
    double loaded = 9.0;
    bool saved = true;
    double adopted = 9.0;
    std::size_t pruned = 9;
    CHECK_NOTHROW(loaded = RotatorSyncOffsetStore::load("A"));
    CHECK_NOTHROW(saved = RotatorSyncOffsetStore::save("A", 1.5));
    CHECK_NOTHROW(adopted = RotatorSyncOffsetStore::load_or_adopt("A", "legacy"));
    CHECK_NOTHROW(pruned = RotatorSyncOffsetStore::prune_unknown_unique_ids({}));
    CHECK(sink.thrown() == 4);
    CHECK(loaded == 0.0);
    CHECK_FALSE(saved);
    CHECK(adopted == 0.0);
    CHECK(pruned == 0);
}

TEST_CASE("Rotator sync offset store - a prune whose read throws logs why and removes nothing",
          "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    { std::ofstream(dir.file(), std::ios::trunc) << "not json"; }
    const alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::StdException);
    CHECK(RotatorSyncOffsetStore::prune_unknown_unique_ids({}) == 0);
    const auto messages = sink.messages();
    REQUIRE(messages.size() == 1);
    CHECK(messages[0].find("Could not prune sync offsets") != std::string::npos);
}

TEST_CASE("Rotator sync offset store - a legacy move that cannot be written keeps the offset and warns",
          "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    { std::ofstream(dir.file(), std::ios::trunc) << R"({"legacy": 12.5})"; }
    // A directory where the store's temp file goes: the write fails, the file keeps the legacy key.
    std::filesystem::create_directories(dir.file().string() + ".tmp");
    std::vector<std::string> warnings;
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&warnings](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn) {
                warnings.emplace_back(message);
            }
        });
    const double adopted = RotatorSyncOffsetStore::load_or_adopt("guid", "legacy");
    alpacacore::logging::set_log_sink(previous);
    CHECK(adopted == 12.5);
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("Could not move the sync offset of legacy to guid") != std::string::npos);
    CHECK(RotatorSyncOffsetStore::load("legacy") == 12.5);
}

// open-astro#2896: the flat number file both stores share, read and written directly.
namespace {

std::map<std::string, double> read_flat(const std::filesystem::path& path, std::vector<std::string>& warnings) {
    const alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::NonStd, 0);  // records
    auto values = alpacacore::util::read_flat_number_file(path.string(), "Test", "test values");
    warnings = sink.messages();
    return values;
}

}  // namespace

TEST_CASE("Flat number file - an empty object reads empty with no warning", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    { std::ofstream(dir.file(), std::ios::trunc) << " { } "; }
    std::vector<std::string> warnings;
    CHECK(read_flat(dir.file(), warnings).empty());
    CHECK(warnings.empty());
}

TEST_CASE("Flat number file - a malformed object reads empty and warns", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    for (const char* text : {R"({1: 2})", R"({"a)", R"({"a": 1 x})", R"({"a": 1,)"}) {
        {
            std::ofstream(dir.file(), std::ios::trunc) << text;
        }
        std::vector<std::string> warnings;
        CHECK(read_flat(dir.file(), warnings).empty());
        REQUIRE(warnings.size() == 1);
        CHECK(warnings[0].find("is not valid") != std::string::npos);
    }
}

TEST_CASE("Flat number file - keys with quotes and backslashes survive a round trip", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    const std::map<std::string, double> values{{"a\"b\\c", 1.5}, {"plain", -2.0}};
    alpacacore::util::write_flat_number_file(dir.file().string(), values);
    std::vector<std::string> warnings;
    CHECK(read_flat(dir.file(), warnings) == values);
    CHECK(warnings.empty());
}

TEST_CASE("Flat number file - a file that exists but cannot be read warns", "[rotator][sync-offset][unit]") {
    alpacacore::test::TempSyncOffsetDir dir;
    std::filesystem::create_directories(dir.file().parent_path());
    REQUIRE(alpacacore::test::make_unopenable_file(dir.file()));
    std::vector<std::string> warnings;
    CHECK(read_flat(dir.file(), warnings).empty());
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("Could not read test values") != std::string::npos);
}
