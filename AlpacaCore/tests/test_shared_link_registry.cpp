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

// util::SharedLinkRegistry (issue #3922) over a link that is only a flag: joining, replacing a lost link, and what a
// Connect meets while the port is opening or closing.

#include <alpacacore/util/shared_link_registry.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"

namespace {

using alpacacore::test::Latch;

// Counts the links whose port is open: two at once on one key is the "already in use" of a real port.
struct Port {
    std::atomic<int> open{0};
    std::atomic<int> opened{0};
    std::atomic<bool> shared{false};  // a second link opened the port while the first still held it
};

struct FakeLink {
    explicit FakeLink(Port& p) : port(p) {
        ++port.opened;
        if (++port.open > 1) port.shared.store(true);
    }
    ~FakeLink() { --port.open; }
    FakeLink(const FakeLink&) = delete;
    FakeLink& operator=(const FakeLink&) = delete;
    bool link_alive() const noexcept { return alive.load(); }
    Port& port;
    std::atomic<bool> alive{true};
};

using Registry = alpacacore::util::SharedLinkRegistry<FakeLink>;

std::shared_ptr<FakeLink> acquire(Registry& registry, Port& port, const std::string& key = "a") {
    return registry.acquire(key, [&port] { return std::make_unique<FakeLink>(port); });
}

}  // namespace

// Falsified by: shared_link_registry.h acquire() not returning the live link it finds, returning a lost one, or the
// Closer of a replaced link clearing the slot of the new one (the last acquire opens a third link).
TEST_CASE("SharedLinkRegistry - a live link is joined and a lost one replaced", "[util][shared-link]") {
    Registry registry;
    Port port;
    auto first = acquire(registry, port);
    CHECK(acquire(registry, port) == first);
    Port other;
    CHECK(acquire(registry, other, "b") != first);  // another key is another link
    CHECK(port.opened == 1);

    first->alive = false;
    const auto second = acquire(registry, port);
    CHECK(second != first);
    CHECK(port.opened == 2);
    first.reset();  // its end says nothing about the link that replaced it
    CHECK(acquire(registry, port) == second);
    CHECK(port.opened == 2);
}

// Falsified by: shared_link_registry.h ~OpenerRole() not ending the turn (the second acquire waits for ever), or
// update() not dropping an idle slot's open_id.
TEST_CASE("SharedLinkRegistry - a failed open and a closed link both free the key", "[util][shared-link]") {
    Registry registry;
    Port port;
    CHECK_THROWS_AS(registry.acquire("a", []() -> std::unique_ptr<FakeLink> { throw std::runtime_error("refused"); }),
                    std::runtime_error);
    acquire(registry, port).reset();
    CHECK(port.open == 0);
    acquire(registry, port).reset();
    CHECK(port.opened == 2);
    CHECK_FALSE(port.shared);
}

// Falsified by: shared_link_registry.h free_locked() not looking at open_id (the second link opens the port while the
// first still holds it).
TEST_CASE("SharedLinkRegistry - an acquire during the close waits for its end", "[util][shared-link]") {
    Registry registry;
    Port port;
    auto link = acquire(registry, port);
    std::atomic<bool> waits{false};
    registry.seams_for_testing().waiting.set([&] { waits.store(true); });
    std::future<std::shared_ptr<FakeLink>> next;
    bool ended_early = false;
    registry.seams_for_testing().closing.set([&] {
        registry.seams_for_testing().closing.set({});
        next = std::async(std::launch::async, [&] { return acquire(registry, port); });
        // Until it waits, or, with the wait gone, until it has opened the port under this link.
        while (!waits.load() && !ended_early) {
            ended_early = next.wait_for(std::chrono::milliseconds(1)) == std::future_status::ready;
        }
    });
    link.reset();
    REQUIRE(next.valid());
    link = next.get();
    CHECK_FALSE(ended_early);
    CHECK_FALSE(port.shared);
    CHECK(port.opened == 2);
    CHECK(link->link_alive());
}

// Falsified by: shared_link_registry.h free_locked() not looking at `opening` (the port is opened twice), or acquire()
// holding the registry mutex across the open (the other key waits too).
TEST_CASE("SharedLinkRegistry - an acquire during an open joins it and another key is not held up",
          "[util][shared-link]") {
    Registry registry;
    Port port;
    Port other;
    Latch opening;
    auto first = std::async(std::launch::async, [&] {
        return registry.acquire("a", [&] {
            opening.block();
            return std::make_unique<FakeLink>(port);
        });
    });
    REQUIRE(opening.wait_entered());
    Latch waits;
    registry.seams_for_testing().waiting.set([&] { waits.block(); });
    auto second = std::async(std::launch::async, [&] { return acquire(registry, port); });
    const bool waited = waits.wait_entered(std::chrono::seconds(5));
    auto third = std::async(std::launch::async, [&] { return acquire(registry, other, "b"); });
    const bool free = third.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    waits.release();
    opening.release();
    CHECK(waited);
    CHECK(free);
    CHECK(first.get() == second.get());
    CHECK(port.opened == 1);
}

// Falsified by: shared_link_registry.h clear_for_testing() keeping the slots, or update() using a slot that is gone.
TEST_CASE("SharedLinkRegistry - after a reset a held link is forgotten and its end is harmless",
          "[util][shared-link]") {
    Registry registry;
    Port port;
    auto old = acquire(registry, port);
    registry.clear_for_testing();
    old.reset();  // no slot to free
    old = acquire(registry, port);
    registry.clear_for_testing();
    const auto fresh = acquire(registry, port);
    CHECK(fresh != old);
    CHECK(port.opened == 3);
}
