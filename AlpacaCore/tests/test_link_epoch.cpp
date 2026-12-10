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

// LinkEpoch (issue #1500, decision 0009): one atomic word, epoch << 1 | open bit. Every Connect and
// Disconnect starts a new epoch; a loss applies only to the epoch the failing call captured, so a stale
// failure that lands after a relink cannot drop the new link. Single-threaded and deterministic: the
// interleaving a driver test cannot force is written out step by step.

#include <alpacacore/util/link_epoch.h>

#include <chrono>
#include <string>

#include "catch2_compat.h"

using alpacacore::util::LinkEpoch;
using alpacacore::util::LostLinkLatch;

// Falsified by: mark_lost leaving the open bit set, applying a second loss of the same epoch, or reporting a
// loss for a word that was already closed.
TEST_CASE("Link epoch - A loss of the current epoch drops the link once", "[util][link]") {
    LinkEpoch link;
    CHECK_FALSE(link.is_open());
    CHECK_FALSE(link.mark_lost(link.load()));  // a closed word has no link to lose
    link.begin_transition();
    CHECK_FALSE(link.mark_lost(link.load()));
    const auto captured = link.publish_open();
    REQUIRE(link.is_open());

    CHECK(link.mark_lost(captured));
    CHECK_FALSE(link.is_open());
    CHECK_FALSE(link.mark_lost(captured));  // the loss is applied, and logged, once
    CHECK_FALSE(link.is_open());
}

// Falsified by: mark_lost storing the closed word without comparing the captured epoch (no CAS).
TEST_CASE("Link epoch - A loss captured before a relink is a no-op", "[util][link]") {
    LinkEpoch link;
    link.begin_transition();
    const auto before_removal = link.publish_open();
    CHECK(link.mark_lost(before_removal));  // the removal, seen by one call

    link.begin_transition();  // the client's Connect relinks the replugged device
    const auto relinked = link.publish_open();
    REQUIRE(link.is_open());
    CHECK(LinkEpoch::epoch_of(relinked) > LinkEpoch::epoch_of(before_removal));

    // A second call that took the old id before the removal fails only now.
    CHECK_FALSE(link.mark_lost(before_removal));
    CHECK(link.is_open());
    CHECK(link.load() == relinked);

    // A word captured while closed (a call racing the Connect) never drops the link either.
    link.begin_transition();
    const auto closed = link.load();
    CHECK_FALSE(LinkEpoch::is_open(closed));
    const auto reopened = link.publish_open();
    CHECK_FALSE(link.mark_lost(closed));
    CHECK(link.load() == reopened);
}

namespace {

const LostLinkLatch::time_point kT0{std::chrono::seconds(100)};

// A latch on an open link, as a driver's Connect leaves it.
LostLinkLatch::Word open(LostLinkLatch& latch) {
    (void)latch.begin_connect();
    return latch.publish_open();
}

std::string refusal(const LostLinkLatch& latch) {
    try {
        latch.throw_not_connected("Focuser not connected");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
        return e.what();
    }
    return {};
}

}  // namespace

// Issue #3308, decision 0009 rule 3: a loss closes the link once, keeps its reason and is stamped once.
// Falsified by: LostLinkLatch::mark_lost() overwriting the reason or the stamp on a second loss report, or
// returning true for it.
TEST_CASE("Lost link latch - a loss is latched once with its reason and stamp", "[util][link]") {
    LostLinkLatch latch;
    CHECK(refusal(latch) == "Focuser not connected");
    const auto captured = open(latch);
    CHECK(latch.reason().empty());

    CHECK(latch.mark_lost(captured, "EAF removed", kT0));
    CHECK_FALSE(latch.is_open());
    CHECK_FALSE(latch.mark_lost(captured, "a second report", kT0 + std::chrono::seconds(5)));
    CHECK(latch.reason() == "EAF removed");
    CHECK(refusal(latch) == "EAF removed");
    CHECK(latch.consume_lost_at() == kT0);
    CHECK_FALSE(latch.consume_lost_at().has_value());
}

// Falsified by: LostLinkLatch::mark_lost() keeping the reason or stamp when the word's CAS fails.
TEST_CASE("Lost link latch - a word captured before a relink cannot drop the new link", "[util][link]") {
    LostLinkLatch latch;
    const auto before = open(latch);
    REQUIRE(latch.mark_lost(before, "removed", kT0));
    CHECK(latch.begin_connect() == kT0);  // the relink consumes the stamp
    latch.publish_open();

    CHECK_FALSE(latch.mark_lost(before, "stale", kT0 + std::chrono::seconds(1)));
    CHECK(latch.is_open());
    CHECK(latch.reason().empty());
    CHECK_FALSE(latch.consume_lost_at().has_value());
}

// Decision 0009 rule 5 and Alternative E: the reason stands until the next Connect or Disconnect; a Disconnect keeps
// the stamp for the next Connect, which consumes it.
// Falsified by: LostLinkLatch::begin_disconnect() not clearing the reason, or consuming the stamp.
TEST_CASE("Lost link latch - the reason is kept until the next Connect or Disconnect", "[util][link]") {
    LostLinkLatch latch;
    REQUIRE(latch.mark_lost(open(latch), "removed", kT0));
    latch.begin_disconnect();
    CHECK(latch.reason().empty());
    CHECK(refusal(latch) == "Focuser not connected");
    CHECK(latch.begin_connect() == kT0);
    CHECK_FALSE(latch.begin_connect().has_value());

    REQUIRE(latch.mark_lost(latch.publish_open(), "removed again", kT0));
    CHECK(latch.begin_connect() == kT0);
    CHECK(latch.reason().empty());
}

// Issue #3308: the interleaving a driver test can only widen, written out. A clear that lands between a call's
// capture and its loss report is never followed by that report's reason.
// Falsified by: LostLinkLatch::mark_lost() setting the reason before (or without) the word's CAS.
TEST_CASE("Lost link latch - a clear is never followed by an old reason", "[util][link]") {
    LostLinkLatch latch;
    const auto captured = open(latch);
    latch.begin_disconnect();  // the client's Disconnect wins
    CHECK_FALSE(latch.mark_lost(captured, "removed", kT0));
    CHECK(latch.reason().empty());
    CHECK_FALSE(latch.consume_lost_at().has_value());
}
