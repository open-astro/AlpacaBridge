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

#include <alpacacore/util/stale_fault_loss.h>

#include <chrono>
#include <stdexcept>
#include <string>

#include "catch2_compat.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::FakeTaskClock;
using alpacacore::util::LostLinkLatch;
using alpacacore::util::TtlStatusCache;
using namespace std::chrono_literals;

// A cache on the fake clock whose fault ("link down") latched at the clock's current time.
struct Rig {
    FakeTaskClock clock;
    TtlStatusCache<int> cache{"Dev", 1s, 3, "Test", clock};
    LostLinkLatch link;
    LostLinkLatch::Word open{};
    int closes = 0;

    Rig() {
        (void)link.begin_connect();
        open = link.publish_open();
        for (int i = 0; i < 3; ++i) {
            try {
                (void)cache.get([]() -> int { throw std::runtime_error("link down"); });
            } catch (const std::exception&) {
            }
        }
    }

    bool lose(LostLinkLatch::Word captured) {
        return alpacacore::util::lose_link_if_fault_stale(cache, link, captured, "Unit 7", "Test", clock.now(),
                                                          [this] { ++closes; });
    }
};

}  // namespace

// Falsified by: stale_fault_loss.h stale_fault_reason() dropping printable_device_text() (the control characters pass).
// The expected text is split so "??)" is never read as a trigraph.
TEST_CASE("Stale fault loss - the reason names the unit, the bound, the sanitised fault and what to do",
          "[util][stale-fault-loss]") {
    CHECK(alpacacore::util::stale_fault_reason("Unit 7", "E_FAIL\r\n\x7f") ==
          "Unit 7 gave no good status reply for 30 s (E_FAIL??"
          "?); Connect again when it answers");
}

// Falsified by: ttl_status_cache.h stale_fault() returning fault_ without the fault_stale() check (the text is
// returned before the bound).
TEST_CASE("Stale fault loss - the cache gives the fault text only once it is stale", "[util][stale-fault-loss]") {
    Rig rig;
    CHECK_FALSE(rig.cache.stale_fault().has_value());
    rig.clock.advance(29s);
    CHECK_FALSE(rig.cache.stale_fault().has_value());
    rig.clock.advance(1s);
    REQUIRE(rig.cache.stale_fault().has_value());
    CHECK(rig.cache.stale_fault()->find("link down") != std::string::npos);
    rig.cache.reset();
    CHECK_FALSE(rig.cache.stale_fault().has_value());
}

// Falsified by: stale_fault_loss.h lose_link_if_fault_stale() calling latch_lost_link() without the stale check (the
// link is lost before the bound).
TEST_CASE("Stale fault loss - a fault younger than the bound loses nothing", "[util][stale-fault-loss]") {
    Rig rig;
    rig.clock.advance(29s);
    CHECK_FALSE(rig.lose(rig.open));
    CHECK(rig.link.is_open());
    CHECK(rig.closes == 0);
    CHECK(rig.link.reason().empty());
}

// Falsified by: stale_fault_loss.h latch_lost_link() not calling close() (closes stays 0), or passing another time
// than `now` to mark_lost() (the stamp differs).
TEST_CASE("Stale fault loss - a stale fault loses the link once: reason, stamp, close", "[util][stale-fault-loss]") {
    Rig rig;
    rig.clock.advance(30s);
    const auto lost_at = rig.clock.now();
    REQUIRE(rig.lose(rig.open));
    CHECK_FALSE(rig.link.is_open());
    CHECK(rig.closes == 1);
    const std::string reason = rig.link.reason();
    CHECK(reason.rfind("Unit 7 gave no good status reply for 30 s (", 0) == 0);
    CHECK(reason.find("link down") != std::string::npos);
    CHECK(reason.find("); Connect again when it answers") != std::string::npos);

    // A second finder of the same stale fault changes nothing.
    rig.clock.advance(5s);
    CHECK_FALSE(rig.lose(rig.open));
    CHECK(rig.closes == 1);
    CHECK(rig.link.consume_lost_at() == lost_at);
}

// Falsified by: stale_fault_loss.h latch_lost_link() running close() before, or regardless of, mark_lost() (the new
// session's open is closed on the old session's fault).
TEST_CASE("Stale fault loss - a word captured before a reconnect never drops the new session",
          "[util][stale-fault-loss]") {
    Rig rig;
    rig.clock.advance(30s);
    const auto old_word = rig.open;
    (void)rig.link.begin_connect();
    (void)rig.link.publish_open();
    CHECK_FALSE(rig.lose(old_word));
    CHECK(rig.link.is_open());
    CHECK(rig.closes == 0);
}

// Falsified by: stale_fault_loss.h latch_lost_link() without the try/catch round close() (the throw escapes).
TEST_CASE("Stale fault loss - the loss stands when the close throws", "[util][stale-fault-loss]") {
    Rig rig;
    rig.clock.advance(30s);
    bool lost = false;
    REQUIRE_NOTHROW(lost = alpacacore::util::latch_lost_link(rig.link, rig.open, "gone", "Test", rig.clock.now(),
                                                             [] { throw std::runtime_error("close failed"); }));
    CHECK(lost);
    CHECK_FALSE(rig.link.is_open());
    CHECK(rig.link.reason() == "gone");
}
