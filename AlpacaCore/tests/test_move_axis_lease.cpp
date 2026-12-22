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

// open-astro#2771: the per-client MoveAxis lease book, clock-free (every call takes the caller's time).

#include <alpacacore/util/move_axis_lease.h>

#include <chrono>
#include <cstddef>
#include <string>

#include "catch2_compat.h"

using alpacacore::util::MoveAxisLeaseBook;
using std::chrono::seconds;

namespace {
const auto t0 = std::chrono::steady_clock::time_point(std::chrono::hours(1000));
}

TEST_CASE("MoveAxisLeaseBook - a leased MoveAxis expires once at its deadline", "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 5));
    CHECK(book.lease_seconds("a") == 5);
    CHECK(book.lease_seconds("b") == 0);
    book.note_move_axis("a", 0, 1.0, t0, book.generation());
    CHECK(book.move_axis_running());
    CHECK(book.take_expired(t0 + seconds(4)).empty());
    const auto expired = book.take_expired(t0 + seconds(5));
    REQUIRE(expired.size() == 1);
    CHECK(expired.front().axis == 0);
    CHECK(expired.front().client == "a");
    CHECK(book.take_expired(t0 + seconds(60)).empty());
    CHECK_FALSE(book.move_axis_running());
}

TEST_CASE("MoveAxisLeaseBook - only the leasing client's MoveAxis renews it", "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 5));
    book.note_move_axis("a", 1, 2.0, t0, book.generation());
    book.note_move_axis("a", 1, 2.0, t0 + seconds(4), book.generation());  // renewal
    CHECK(book.take_expired(t0 + seconds(8)).empty());
    CHECK(book.take_expired(t0 + seconds(9)).size() == 1);

    // A MoveAxis from a client with no lease takes the axis over: its entry is gone, the axis still runs.
    book.note_move_axis("a", 1, 2.0, t0 + seconds(20), book.generation());
    book.note_move_axis("b", 1, -2.0, t0 + seconds(21), book.generation());
    CHECK(book.take_expired(t0 + seconds(60)).empty());
    CHECK(book.move_axis_running());
}

TEST_CASE("MoveAxisLeaseBook - MoveAxis at rate 0 ends the axis entry", "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 2));
    book.note_move_axis("a", 0, 1.0, t0, book.generation());
    book.note_move_axis("a", 1, 1.0, t0, book.generation());
    book.note_move_axis("a", 0, 0.0, t0 + seconds(1), book.generation());
    const auto expired = book.take_expired(t0 + seconds(10));
    REQUIRE(expired.size() == 1);
    CHECK(expired.front().axis == 1);
}

TEST_CASE("MoveAxisLeaseBook - a motion end drops every entry and a MoveAxis noted from before it",
          "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 2));
    book.note_move_axis("a", 0, 1.0, t0, book.generation());
    const auto before = book.generation();  // a MoveAxis is in the driver when an AbortSlew or a GoTo lands
    book.note_motion_ended();
    CHECK_FALSE(book.move_axis_running());
    book.note_move_axis("a", 1, 1.0, t0, before);
    CHECK(book.move_axis_running());  // #2855: the late MoveAxis still runs on the mount, so it counts as running
    CHECK(book.take_expired(t0 + seconds(10)).empty());  // but it never gets a lease
    CHECK(book.lease_seconds("a") == 2);  // the lease is the client's, not the motion's
}

TEST_CASE("MoveAxisLeaseBook - clearing a lease drops its entries and the book is bounded", "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 2));
    book.note_move_axis("a", 0, 1.0, t0, book.generation());
    REQUIRE(book.set_lease("a", 0));
    CHECK(book.lease_seconds("a") == 0);
    CHECK(book.take_expired(t0 + seconds(10)).empty());
    CHECK(book.move_axis_running());  // the axis runs on as an unleased MoveAxis

    for (std::size_t i = 0; i < MoveAxisLeaseBook::kMaxLeasedClients; ++i) {
        REQUIRE(book.set_lease("client-" + std::to_string(i), 1));
    }
    CHECK_FALSE(book.set_lease("one-too-many", 1));
    CHECK(book.set_lease("client-0", 30));  // a client already in the book may change its lease
    CHECK(book.lease_seconds("client-0") == 30);
    CHECK(book.leased_clients().size() == MoveAxisLeaseBook::kMaxLeasedClients);
    book.clear();
    CHECK(book.leased_clients().empty());
    CHECK(book.lease_seconds("client-0") == 0);
    CHECK_FALSE(book.move_axis_running());
}

// open-astro#2856: the driver's own stop of one axis (its MoveAxis cap) ends that axis only.
TEST_CASE("MoveAxisLeaseBook - note_axis_stopped ends that axis's MoveAxis and lease entry only",
          "[move-axis-lease][unit]") {
    MoveAxisLeaseBook book;
    REQUIRE(book.set_lease("a", 5));
    book.note_move_axis("a", 0, 1.0, t0, book.generation());
    book.note_move_axis("a", 1, 1.0, t0, book.generation());
    const auto generation = book.generation();
    book.note_axis_stopped(0);
    CHECK(book.generation() == generation);  // a MoveAxis in the driver on another axis is still noted
    const auto expired = book.take_expired(t0 + seconds(5));
    REQUIRE(expired.size() == 1);  // axis 0 has no entry left to expire
    CHECK(expired.front().axis == 1);
    CHECK_FALSE(book.move_axis_running());
    CHECK(book.lease_seconds("a") == 5);  // the lease stays with the client
    book.note_axis_stopped(-1);           // outside 0..2: ignored
    book.note_axis_stopped(3);
}
