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

#pragma once

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"

namespace alpacacore::test::zwo {

// Keep descriptor zero occupied during fixture setup even when the runner started without stdin.
// release() lets the device take it, then teardown restores the original stdin or leaves it closed.
class StdinSlot {
public:
    StdinSlot() : flags_(::fcntl(0, F_GETFD)) {
        if (flags_ >= 0)
            saved_ = ::fcntl(0, F_DUPFD_CLOEXEC, 1);
        else if (errno == EBADF)
            saved_ = ::open("/dev/null", O_RDONLY | O_CLOEXEC);
    }
    ~StdinSlot() {
        if (saved_ > 0) ::dup3(saved_, 0, flags_ & FD_CLOEXEC ? O_CLOEXEC : 0);
        if (saved_ >= 0) ::close(saved_);
    }
    StdinSlot(const StdinSlot&) = delete;
    StdinSlot& operator=(const StdinSlot&) = delete;
    bool release() const { return saved_ >= 0 && ::close(0) == 0; }

private:
    int flags_;
    int saved_ = -1;
};

// Every message at @p level or above logged while it lives (the sink and level before it are restored).
struct Messages {
    std::mutex m;
    std::vector<std::string> lines;
    CaseLogSink sink;
    explicit Messages(alpacacore::logging::LogLevel level = alpacacore::logging::LogLevel::Warn)
        : sink(level, [this](alpacacore::logging::LogLevel, std::string_view message) {
              std::lock_guard<std::mutex> lock(m);
              lines.emplace_back(message);
          }) {}
    bool any_contains(const std::string& text) {
        std::lock_guard<std::mutex> lock(m);
        for (const auto& line : lines) {
            if (line.find(text) != std::string::npos) return true;
        }
        return false;
    }
    std::vector<std::string> all() {
        std::lock_guard<std::mutex> lock(m);
        return lines;
    }
};

inline constexpr auto kPastTtl = std::chrono::milliseconds(150);

// Three failed status reads latch the cache's fault, then a read past the staleness bound loses the link: Connected
// false, with the fault still latched in the cache.
template <class Driver, class Sdk, class Read>
void lose_link_to_staleness(Driver& driver, Sdk& sdk, FakeTaskClock& clock, Read read) {
    clock.advance(kPastTtl);
    sdk.fail_reads = true;
    for (int i = 0; i < 3; ++i) {
        CHECK(error_code_of(read) != 0);
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error(read, AlpacaError::NotConnected);
    REQUIRE_FALSE(driver.get_connected());
}

}  // namespace alpacacore::test::zwo
