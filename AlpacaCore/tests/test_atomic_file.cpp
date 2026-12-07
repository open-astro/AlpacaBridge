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

#include <alpacacore/util/atomic_file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "catch2_compat.h"

namespace {

namespace fs = std::filesystem;

std::string slurp(const fs::path& p) {
    std::ifstream in(p);
    std::stringstream buf;
    buf << in.rdbuf();
    return buf.str();
}

void spit(const fs::path& p, const std::string& text) {
    std::ofstream out(p);
    out << text;
}

// Makes any write past @p bytes fail with EFBIG; restores limit and SIGXFSZ.
struct FileSizeLimit {
    rlimit saved{};
    void (*saved_handler)(int);
    explicit FileSizeLimit(rlim_t bytes) {
        getrlimit(RLIMIT_FSIZE, &saved);
        saved_handler = std::signal(SIGXFSZ, SIG_IGN);
        rlimit lim = saved;
        lim.rlim_cur = bytes;
        setrlimit(RLIMIT_FSIZE, &lim);
    }
    ~FileSizeLimit() {
        setrlimit(RLIMIT_FSIZE, &saved);
        std::signal(SIGXFSZ, saved_handler);
    }
};

// A directory of this process's own under the temp directory: Mull runs several copies of the test binary at once, and
// a shared fixed name lets one copy remove or replace another's files mid-case (#3274).
fs::path own_temp_dir(const std::string& name) {
    return fs::temp_directory_path() / (name + "_" + std::to_string(::getpid()));
}

}  // namespace

TEST_CASE("write_file_atomic - replaces the file and leaves no temp", "[atomic-file][unit]") {
    const fs::path dir = own_temp_dir("atomic_file_ok");
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path target = dir / "state.json";
    spit(target, "old");
    alpacacore::util::write_file_atomic(target, "new content");
    CHECK(slurp(target) == "new content");
    CHECK_FALSE(fs::exists(target.string() + ".tmp"));
    fs::remove_all(dir);
}

TEST_CASE("write_file_atomic - a failed write keeps the old file and removes the temp", "[atomic-file][unit]") {
    const fs::path dir = own_temp_dir("atomic_file_fail");
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path target = dir / "state.json";
    spit(target, "old");
    {
        FileSizeLimit limit(8);
        CHECK_THROWS(alpacacore::util::write_file_atomic(target, std::string(4096, 'x')));
    }
    CHECK(slurp(target) == "old");
    CHECK_FALSE(fs::exists(target.string() + ".tmp"));
    fs::remove_all(dir);
}

// open-astro#2896
TEST_CASE("write_file_atomic - a directory it cannot open for its fsync throws after the rename",
          "[atomic-file][unit]") {
    if (::geteuid() == 0) {
        WARN("running as root: a directory without read permission still opens");
        return;
    }
    const fs::path dir = fs::temp_directory_path() / ("atomic_2896_dir_" + std::to_string(::getpid()));
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path target = dir / "f.json";
    fs::permissions(dir, fs::perms::owner_write | fs::perms::owner_exec);  // no read: open(O_RDONLY) fails
    std::string message;
    try {
        alpacacore::util::write_file_atomic(target, "new");
    } catch (const std::runtime_error& e) {
        message = e.what();
    }
    fs::permissions(dir, fs::perms::owner_all);
    CHECK(message.find("cannot open " + dir.string() + " for fsync") != std::string::npos);
    CHECK(slurp(target) == "new");  // the rename happened; only the directory's fsync failed
    fs::remove_all(dir);
}

TEST_CASE("write_file_atomic - a failed fsync keeps the old file and removes the temp", "[atomic-file][unit]") {
    const fs::path dir = fs::temp_directory_path() / ("atomic_2896_fsync_" + std::to_string(::getpid()));
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path target = dir / "f.json";
    spit(target, "old");
    alpacacore::util::fsync_for_testing().store([](int) {
        errno = EIO;
        return -1;
    });
    std::string message;
    try {
        alpacacore::util::write_file_atomic(target, "new");
    } catch (const std::runtime_error& e) {
        message = e.what();
    }
    alpacacore::util::fsync_for_testing().store(nullptr);
    CHECK(message.find("fsync failed for " + target.string() + ".tmp") != std::string::npos);
    CHECK(slurp(target) == "old");
    CHECK_FALSE(fs::exists(target.string() + ".tmp"));
    fs::remove_all(dir);
}

// Issue #3195: a file written with a mode has exactly that mode, whatever the umask and whatever mode the old file or a
// stale temp had, and the old file's mode does not carry over.
// Falsified by: atomic_file.cpp create_with_mode() without its permissions() call (the stale temp keeps its 0777
// through O_TRUNC, and so does the file).
TEST_CASE("write_file_atomic - a mode is exact and does not carry the old file's", "[atomic-file][unit]") {
    const fs::path dir = own_temp_dir("atomic_file_mode");
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path target = dir / "secrets.json";
    spit(target, "old");
    fs::permissions(target,
                    fs::perms::owner_read | fs::perms::owner_write | fs::perms::group_read | fs::perms::others_read);
    spit(target.string() + ".tmp", "stale");
    fs::permissions(target.string() + ".tmp", fs::perms::all);
    const mode_t saved = ::umask(0);
    alpacacore::util::write_file_atomic(target, "secret", fs::perms::owner_read | fs::perms::owner_write);
    ::umask(saved);
    CHECK(slurp(target) == "secret");
    CHECK((fs::status(target).permissions() & fs::perms::all) == (fs::perms::owner_read | fs::perms::owner_write));
    CHECK_FALSE(fs::exists(target.string() + ".tmp"));
    fs::remove_all(dir);
}

// A temp the mode cannot be created for (its directory is gone) throws and writes nothing.
// Falsified by: create_with_mode() ignoring a failed open() (the ofstream's own error text instead).
TEST_CASE("write_file_atomic - a mode on a temp it cannot create throws", "[atomic-file][unit]") {
    const fs::path target = own_temp_dir("atomic_file_no_dir") / "secrets.json";
    fs::remove_all(target.parent_path());
    try {
        alpacacore::util::write_file_atomic(target, "secret", fs::perms::owner_read | fs::perms::owner_write);
        FAIL("no throw");
    } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()).find("for writing: No such file or directory") != std::string::npos);
    }
}
