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

// util::SharedLink (#3906): which entry the one link of a process-wide protocol wrapper belongs to.

#include <alpacacore/util/shared_link.h>

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include "catch2_compat.h"

namespace {

using alpacacore::util::SharedLink;
using alpacacore::util::SharedLinkHandle;

// The part of a protocol wrapper's implementation that every entry shares.
struct Impl {
    SharedLink link;
    void open() { link.open(); }
    void lose(const std::string& reason) { link.lose(reason); }
    void release() { SharedLink::release(); }
    void forget() { SharedLink::forget(); }
    void clear_fault() { link.clear_fault(); }
    bool owns() const { return link.caller_owns(); }
    bool alive() const { return link.alive(); }
    std::string fault() const { return link.fault(); }
    bool owns_during_a_call_of(const SharedLinkHandle<Impl>& other, bool& other_owns) const {
        other_owns = other->owns();
        return owns();
    }
};

struct Entries {
    std::shared_ptr<Impl> impl = std::make_shared<Impl>();
    SharedLinkHandle<Impl> first{impl};
    SharedLinkHandle<Impl> second{impl};
    SharedLinkHandle<Impl> any{impl, /*any_session=*/true};
};

}  // namespace

TEST_CASE("SharedLink - a session opened over a lost one belongs to the entry that opened it",
          "[util][shared_link][unit]") {
    Entries e;
    CHECK(e.first->alive());  // no session yet, so none is lost
    e.first->open();
    CHECK(e.first->owns());
    CHECK_FALSE(e.second->owns());
    CHECK(e.first->alive());

    e.first->lose("cable pulled");
    CHECK_FALSE(e.first->alive());
    CHECK(e.first->owns());  // nobody has connected since: its Disconnect still acts on the link

    e.second->open();
    CHECK(e.second->owns());
    CHECK(e.second->alive());
    CHECK_FALSE(e.first->owns());
    CHECK_FALSE(e.first->alive());  // the other entry's Connect does not end the loss
    CHECK(e.any->owns());
    CHECK(e.any->alive());
    e.second->lose("switched off");
    CHECK_FALSE(e.any->alive());
}

TEST_CASE("SharedLink - the reason of a loss is read and cleared by the entry that lost the link",
          "[util][shared_link][unit]") {
    Entries e;
    e.first->open();
    e.first->lose("cable pulled");
    CHECK(e.any->fault() == "cable pulled");
    e.second->open();
    CHECK(e.first->fault() == "cable pulled");
    CHECK(e.second->fault().empty());
    e.second->clear_fault();
    CHECK(e.first->fault() == "cable pulled");
    CHECK(e.any->fault().empty());  // of the present session
    e.first->clear_fault();
    CHECK(e.first->fault().empty());
}

TEST_CASE("SharedLink - an entry that disconnected does not read as lost when another one connects",
          "[util][shared_link][unit]") {
    Entries e;
    e.first->open();
    const bool lost_before = GENERATE(false, true);
    CAPTURE(lost_before);
    if (lost_before) e.first->lose("cable pulled");
    e.first->release();
    CHECK(e.first->alive() == !lost_before);  // as before the change: the loss stands until the next connect
    e.second->open();
    CHECK(e.first->alive());
    CHECK_FALSE(e.first->owns());
    e.any->release();  // the process-wide instance has no session of its own to give up
    e.any->forget();
    CHECK(e.second->owns());
}

TEST_CASE("SharedLink - an entry that begins a new Connect has no session that is lost", "[util][shared_link][unit]") {
    Entries e;
    e.first->open();
    e.first->lose("cable pulled");
    e.first->forget();
    CHECK(e.first->alive());
    CHECK_FALSE(e.first->owns());
}

TEST_CASE("SharedLink - a call made inside a call of another entry names its own entry only",
          "[util][shared_link][unit]") {
    Entries e;
    e.first->open();
    bool other_owns = true;
    CHECK(e.first->owns_during_a_call_of(e.second, other_owns));
    CHECK_FALSE(other_owns);
    CHECK_FALSE(e.second->owns_during_a_call_of(e.first, other_owns));  // the outer call is the second entry's again
    CHECK(other_owns);
}

TEST_CASE("SharedLink - a read during the entry's own Connect does not take the new session for a lost one",
          "[util][shared_link][unit]") {
    Entries e;
    std::atomic<bool> reading{false};
    std::atomic<bool> done{false};
    int read_as_lost = 0;
    std::thread reader([&] {
        while (!done) {
            if (!e.first->alive()) ++read_as_lost;
            reading = true;
        }
    });
    while (!reading) std::this_thread::yield();
    for (int connect = 0; connect < 200000; ++connect) {
        e.first->forget();
        e.first->open();
        e.first->release();
    }
    done = true;
    reader.join();
    CHECK(read_as_lost == 0);
}
