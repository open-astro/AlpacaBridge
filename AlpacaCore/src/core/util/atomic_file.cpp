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

#include "alpacacore/util/atomic_file.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>

namespace alpacacore::util {

namespace {

// fsync of a file or directory opened read-only (the directory entry of the rename needs it).
void fsync_path(const std::filesystem::path& p) {
    const int fd = ::open(p.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        throw std::runtime_error("cannot open " + p.string() + " for fsync: " + std::strerror(errno));
    }
    const FsyncFn fsync_fn = fsync_for_testing().load();
    const int rc = fsync_fn != nullptr ? fsync_fn(fd) : ::fsync(fd);
    const int err = errno;
    ::close(fd);
    if (rc != 0) {
        throw std::runtime_error("fsync failed for " + p.string() + ": " + std::strerror(err));
    }
}

}  // namespace

std::atomic<FsyncFn>& fsync_for_testing() {
    static std::atomic<FsyncFn> fn{nullptr};
    return fn;
}

namespace {

// Creates (or truncates) @p temp with exactly @p mode: open() applies the umask, so fchmod() sets the bits after.
void create_with_mode(const std::filesystem::path& temp, std::filesystem::perms mode) {
    const auto bits = static_cast<mode_t>(mode);
    const int fd = ::open(temp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, bits);
    if (fd < 0) {
        throw std::runtime_error("cannot open " + temp.string() + " for writing: " + std::strerror(errno));
    }
    const int rc = ::fchmod(fd, bits);
    const int err = errno;
    ::close(fd);
    if (rc != 0) {
        throw std::runtime_error("cannot set the mode of " + temp.string() + ": " + std::strerror(err));
    }
}

void write_file_atomic_impl(const std::filesystem::path& path, std::string_view content,
                            std::optional<std::filesystem::perms> mode) {
    const std::filesystem::path temp = path.string() + ".tmp";
    try {
        if (mode) {
            create_with_mode(temp, *mode);
        }
        {
            std::ofstream out(temp, std::ios::binary | std::ios::trunc);
            if (!out) {
                throw std::runtime_error("cannot open " + temp.string() + " for writing");
            }
            out.write(content.data(), static_cast<std::streamsize>(content.size()));
            out.flush();
            if (!out) {
                throw std::runtime_error("write failed for " + temp.string());
            }
        }
        fsync_path(temp);
        // The rename swaps the inode: carry over the mode an operator or the package set.
        std::error_code ec;
        const auto existing = std::filesystem::status(path, ec);
        if (!mode && !ec && std::filesystem::is_regular_file(existing)) {
            std::filesystem::permissions(temp, existing.permissions(), ec);
        }
        std::filesystem::rename(temp, path);
    } catch (...) {
        std::error_code ec;
        std::filesystem::remove(temp, ec);
        throw;
    }
    const auto dir = path.has_parent_path() ? path.parent_path() : std::filesystem::path(".");
    fsync_path(dir);
}

}  // namespace

void write_file_atomic(const std::filesystem::path& path, std::string_view content) {
    write_file_atomic_impl(path, content, std::nullopt);
}

void write_file_atomic(const std::filesystem::path& path, std::string_view content, std::filesystem::perms mode) {
    write_file_atomic_impl(path, content, mode);
}

}  // namespace alpacacore::util
