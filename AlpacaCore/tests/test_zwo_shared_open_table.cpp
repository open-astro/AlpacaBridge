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

// SharedOpenTable (issue #1500): the open bookkeeping the ZWO EAF wrapper and its fake share. Several drivers
// may hold one SDK id; each real open gets a link that is never handed out again, every per-device call runs
// under the caller's link, and a replug that puts another unit behind a held id retires the old link, so an
// idle holder cannot drive the unit that took its id. SDK-free: the raw units below stand in for the library,
// so these cases build and run on every host.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/zwo/shared_open_table.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

using alpacacore::AlpacaException;
using alpacacore::test::error_code_of;
using alpacacore::test::worker_code_of;
using alpacacore::vendor::zwo::SharedOpenTable;
namespace AlpacaError = alpacacore::AlpacaError;

// The library under the table: which unit answers on each SDK id ("" = a unit that reports no serial, as
// EAFGetSerialNumber does with EAF_ERROR_NOT_SUPPORTED), and how often each raw call ran.
struct RawUnits {
    std::map<int, std::string> serial_at;
    int opens{0};
    int closes{0};
    int reads{0};
    int open_failures{0};  // the next N real opens fail
    int read_losses{0};    // the next N serial reads fail with a loss code
    int read_failures{0};  // the next N serial reads fail with a generic error
    bool close_fails{false};

    static bool take(int& next_n) { return next_n > 0 && next_n-- > 0; }

    SharedOpenTable::Ops ops() {
        SharedOpenTable::Ops ops;
        ops.real_open = [this](int) {
            ++opens;
            if (take(open_failures))
                throw AlpacaException("EAFOpen: EAF_ERROR_ERROR_STATE", AlpacaError::DriverException);
        };
        ops.real_close = [this](int) {
            ++closes;
            if (close_fails) throw AlpacaException("EAFClose: EAF_ERROR_REMOVED", AlpacaError::NotConnected);
        };
        ops.read_serial = [this](int id) -> std::string {
            ++reads;
            if (take(read_losses))
                throw AlpacaException("EAFGetSerialNumber: EAF_ERROR_CLOSED", AlpacaError::NotConnected);
            if (take(read_failures))
                throw AlpacaException("EAFGetSerialNumber: EAF_ERROR_GENERAL_ERROR", AlpacaError::DriverException);
            const auto& serial = serial_at.at(id);
            if (serial.empty())
                throw AlpacaException("EAFGetSerialNumber: EAF_ERROR_NOT_SUPPORTED", AlpacaError::NotImplemented);
            return serial;
        };
        return ops;
    }
};

// A per-device call as a holder makes it: under its link, checked in the same hold as the call.
bool call_reaches(SharedOpenTable& table, int id, std::uint64_t link) {
    bool reached = false;
    table.with_link(id, link, [&] { table.call(id, [&] { reached = true; }); });
    return reached;
}

}  // namespace

// Falsified by: a real open for every holder, reuse without a fresh serial read, or a real close at count 1.
TEST_CASE("ZWO shared open table - A second open with the same serial shares the real open", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());

    const auto y = table.open(3);
    const auto x = table.open(3);
    CHECK(y.link != 0);
    CHECK(x.link == y.link);
    CHECK(y.serial == "EAF-SN-1");
    CHECK(x.serial == "EAF-SN-1");
    CHECK(units.opens == 1);
    CHECK(units.reads == 2);  // the shared open proves the unit again
    CHECK(table.open_count(3) == 2);

    table.close(3, x.link);
    CHECK(units.closes == 0);
    CHECK(call_reaches(table, 3, y.link));
    table.close(3, y.link);
    CHECK(units.closes == 1);
    CHECK(table.open_count(3) == 0);
}

// Falsified by: reusing a held open without comparing the serial read at its real open (B7).
TEST_CASE("ZWO shared open table - A different serial behind a held id retires its link", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);

    units.serial_at[3] = "EAF-SN-2";  // a replug put the other unit on id 3; Y is idle
    const auto x = table.open(3);
    CHECK(x.link != y.link);
    CHECK(x.serial == "EAF-SN-2");
    CHECK(units.closes == 1);  // the dead handle is closed when the entry dies (decision 0009 rule 3)
    CHECK(units.opens == 2);
    CHECK(table.open_count(3) == 1);

    bool reached = false;
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [&] { reached = true; }); }); }) ==
          AlpacaError::NotConnected);
    CHECK_FALSE(reached);  // refused before the call, under the same hold

    table.close(3, y.link);  // Y's Disconnect leaves X's open alone
    CHECK(table.open_count(3) == 1);
    CHECK(units.closes == 1);
    CHECK(call_reaches(table, 3, x.link));
}

// Falsified by: reusing the held open when the serial read on it fails with a loss code.
TEST_CASE("ZWO shared open table - A lost serial read behind a held id retires its link", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);

    units.read_losses = 1;  // the unit behind id 3 was replugged and answers CLOSED
    const auto x = table.open(3);
    CHECK(x.link != y.link);
    CHECK(x.serial == "EAF-SN-1");
    CHECK(units.opens == 2);
    CHECK(units.closes == 1);
    CHECK(table.open_count(3) == 1);
    CHECK(error_code_of([&] { (void)call_reaches(table, 3, y.link); }) == AlpacaError::NotConnected);
}

// Falsified by: a generic serial read failure on a held open reusing it, or retiring its link (B7b b).
TEST_CASE("ZWO shared open table - A generic serial read failure fails the open and keeps the held one",
          "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);

    units.read_failures = 2;
    CHECK(error_code_of([&] { (void)table.open(3); }) == AlpacaError::DriverException);
    CHECK(error_code_of([&] { (void)table.open_candidate(3); }) == AlpacaError::DriverException);
    CHECK(table.open_count(3) == 1);
    CHECK(units.opens == 1);
    CHECK(units.closes == 0);
    CHECK(call_reaches(table, 3, y.link));
}

// Falsified by: a link derived from the id or reused after the entry closed.
TEST_CASE("ZWO shared open table - A link is never handed out twice", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto first = table.open(3);
    table.close(3, first.link);
    const auto second = table.open(3);

    CHECK(second.link != first.link);
    CHECK(error_code_of([&] { (void)call_reaches(table, 3, first.link); }) == AlpacaError::NotConnected);
    table.close(3, first.link);  // a close with the old link leaves the new open alone
    CHECK(table.open_count(3) == 1);
    CHECK(call_reaches(table, 3, second.link));
}

// Falsified by: a per-device call outside with_link, or under another id's link, reaching the SDK (B12).
TEST_CASE("ZWO shared open table - A per-device call with no link for its id is refused", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}, {4, "EAF-SN-2"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    const auto x = table.open(4);

    bool reached = false;
    try {
        table.call(3, [&] { reached = true; });
        FAIL("a call outside with_link ran");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("no link for id 3") != std::string::npos);
    }
    CHECK_FALSE(reached);

    CHECK(error_code_of([&] { table.with_link(4, x.link, [&] { table.call(3, [&] { reached = true; }); }); }) ==
          AlpacaError::DriverException);
    CHECK_FALSE(reached);

    CHECK(table.unchecked([] { return 7; }) == 7);  // enumeration and info need no link
    CHECK(call_reaches(table, 3, y.link));
}

// Falsified by: keeping the dead handle open after a per-device call fails with a loss code (decision 0009
// rule 3), serving the other holder of that entry, or treating a generic error as a loss.
TEST_CASE("ZWO shared open table - A loss code from a call closes the handle at once", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    const auto x = table.open(3);
    units.close_fails = true;  // EAFClose on a removed unit fails; the close is best effort

    CHECK(error_code_of([&] {
              table.with_link(3, y.link, [&] {
                  table.call(
                      3, [] { throw AlpacaException("EAFGetPosition: EAF_ERROR_REMOVED", AlpacaError::NotConnected); });
              });
          }) == AlpacaError::NotConnected);
    CHECK(units.closes == 1);
    CHECK(table.open_count(3) == 0);

    bool reached = false;
    CHECK(error_code_of([&] { table.with_link(3, x.link, [&] { table.call(3, [&] { reached = true; }); }); }) ==
          AlpacaError::NotConnected);
    CHECK_FALSE(reached);
    table.close(3, y.link);
    table.close(3, x.link);
    CHECK(units.closes == 1);

    units.close_fails = false;
    const auto z = table.open(3);
    CHECK(units.opens == 2);
    CHECK(error_code_of([&] {
              table.with_link(3, z.link, [&] {
                  table.call(3, [] { throw AlpacaException("EAFGetPosition: EAF_ERROR_GENERAL_ERROR"); });
              });
          }) == AlpacaError::DriverException);
    CHECK(units.closes == 1);
    CHECK(table.open_count(3) == 1);
    CHECK(call_reaches(table, 3, z.link));
}

// Falsified by: with_link not restoring the outer link on throw or return, or holding the table lock while its
// body runs.
TEST_CASE("ZWO shared open table - with_link restores the outer link and holds no lock across its body",
          "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}, {4, "EAF-SN-2"}, {5, "EAF-SN-3"}};
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    const auto b = table.open(4);

    std::thread other;
    std::atomic<bool> other_opened{false};
    bool opened_while_body_ran = false;
    const int value = table.with_link(3, a.link, [&] {
        other = std::thread([&] {
            (void)table.open(5);
            other_opened = true;
        });
        for (int i = 0; i < 200 && !other_opened.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        opened_while_body_ran = other_opened.load();
        if (!opened_while_body_ran) return 0;  // the table lock is held: every call below would deadlock

        CHECK_THROWS(table.with_link(4, b.link, [] { throw std::runtime_error("body failed"); }));
        CHECK(error_code_of([&] { table.call(4, [] {}); }) == AlpacaError::DriverException);
        CHECK(error_code_of([&] { table.call(3, [] {}); }) == 0);
        return table.call(3, [] { return 42; });
    });
    other.join();

    CHECK(value == 42);
    CHECK(opened_while_body_ran);
    CHECK(error_code_of([&] { table.call(3, [] {}); }) == AlpacaError::DriverException);
}

// Falsified by: a candidate open sharing a held open whose unit reported no serial (B7b a): nothing proves
// which unit is behind that id now.
TEST_CASE("ZWO shared open table - A candidate open skips a held id whose unit has no serial", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, ""}, {4, "EAF-SN-2"}};
    SharedOpenTable table(units.ops());

    const auto y = table.open(3);
    CHECK(y.serial.empty());  // a unit with no serial still opens, as a connect accepts it today
    CHECK(table.open_count(3) == 1);

    CHECK_FALSE(table.open_candidate(3).has_value());
    CHECK(table.open_count(3) == 1);
    CHECK(units.opens == 1);

    const auto x = table.open_candidate(4);
    REQUIRE(x.has_value());
    CHECK(x->serial == "EAF-SN-2");
    const auto again = table.open_candidate(4);
    REQUIRE(again.has_value());
    CHECK(again->link == x->link);
    CHECK(table.open_count(4) == 2);
}

// Falsified by: a failed real open, or a unit gone during its first serial read, leaving an entry behind that
// a later open would reuse.
TEST_CASE("ZWO shared open table - A failed open leaves no entry behind", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());

    units.open_failures = 1;
    CHECK(error_code_of([&] { (void)table.open(3); }) == AlpacaError::DriverException);
    CHECK(table.open_count(3) == 0);

    units.read_losses = 1;
    CHECK(error_code_of([&] { (void)table.open(3); }) == AlpacaError::NotConnected);
    CHECK(table.open_count(3) == 0);
    CHECK(units.closes == 1);  // the handle the vanished unit left is closed

    const auto y = table.open(3);
    CHECK(units.opens == 3);
    CHECK(table.open_count(3) == 1);
    CHECK(call_reaches(table, 3, y.link));
}

// ---- call_unserialised(): the blocking download (issue #1667) ----

namespace {

// Counts under atomics: the table calls these from several threads.
struct CountingUnits {
    std::atomic<int> opens{0};
    std::atomic<int> closes{0};

    SharedOpenTable::Ops ops() {
        SharedOpenTable::Ops ops;
        ops.real_open = [this](int) { ++opens; };
        ops.real_close = [this](int) { ++closes; };
        ops.read_serial = [](int) -> std::string { return "ZWO-SN-1"; };
        return ops;
    }
};

using alpacacore::test::wait_until;

// A holder's blocking call: runs call_unserialised() on its own thread until released.
struct HeldDownload {
    std::atomic<bool> inside{false};
    std::atomic<bool> release{false};
    std::atomic<int> code{-1};
    std::thread thread;

    HeldDownload(SharedOpenTable& table, int id, std::uint64_t link, int outcome_code = 0) {
        thread = std::thread([this, &table, id, link, outcome_code] {
            code = worker_code_of([&] {
                table.with_link(id, link, [&] {
                    table.call_unserialised(id, [&] {
                        inside = true;
                        wait_until([&] { return release.load(); });
                        if (outcome_code != 0) throw AlpacaException("ASIGetDataAfterExp failed", outcome_code);
                    });
                });
            });
        });
    }
    ~HeldDownload() {
        release = true;
        if (thread.joinable()) thread.join();
    }
};

}  // namespace

// Falsified by: call_unserialised() holding the table mutex across the body (every other call queues behind a
// multi-second download, the reason ASIGetDataAfterExp is exempt from the wrapper lock).
TEST_CASE("ZWO shared open table - An unserialised call holds no lock while it runs", "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    const auto other = table.open(4);

    HeldDownload download(table, 3, y.link);
    REQUIRE(wait_until([&] { return download.inside.load(); }));

    CHECK(error_code_of([&] { table.call_unserialised(4, [] {}); }) == AlpacaError::DriverException);
    CHECK(call_reaches(table, 4, other.link));
    CHECK(table.open(5).link != 0);
    CHECK(download.code.load() == -1);  // still running
}

// Falsified by: retire() closing the id under a running unserialised call (the dead handle is closed while a
// transfer reads it), or a reopen of the id before that close happened.
TEST_CASE("ZWO shared open table - A loss closes the id only after the unserialised call returns", "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    HeldDownload download(table, 3, y.link);
    REQUIRE(wait_until([&] { return download.inside.load(); }));

    // Another call on the same open meets the removal code while the download runs.
    CHECK(error_code_of([&] {
              table.with_link(3, y.link, [&] {
                  table.call(3, [] { throw AlpacaException("ASI_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected); });
              });
          }) == AlpacaError::NotConnected);

    // Retired at once for every later caller ...
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [] {}); }); }) ==
          AlpacaError::NotConnected);
    // ... but the handle stays open under the transfer, and the id cannot be reopened until it is closed.
    CHECK(units.closes.load() == 0);
    CHECK(error_code_of([&] { (void)table.open(3); }) == AlpacaError::InvalidOperation);
    CHECK(units.opens.load() == 1);

    download.release = true;
    download.thread.join();
    CHECK(units.closes.load() == 1);  // the last call out closed it
    const auto fresh = table.open(3);
    CHECK(fresh.link != y.link);
    CHECK(units.opens.load() == 2);
    CHECK(call_reaches(table, 3, fresh.link));
}

// Falsified by: close() of the last holder really closing under a running unserialised call.
TEST_CASE("ZWO shared open table - The last close waits for a running unserialised call", "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    HeldDownload download(table, 3, y.link);
    REQUIRE(wait_until([&] { return download.inside.load(); }));

    table.close(3, y.link);
    CHECK(units.closes.load() == 0);
    CHECK(error_code_of([&] { (void)table.open(3); }) == AlpacaError::InvalidOperation);

    download.release = true;
    download.thread.join();
    CHECK(units.closes.load() == 1);
    CHECK(table.open_count(3) == 0);
}

// Falsified by: checked_entry() accepting link 0 (or a retired entry): the check must refuse both.
TEST_CASE("ZWO shared open table - A link 0 caller is refused on an entry retired under an unserialised call",
          "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    HeldDownload download(table, 3, y.link);
    REQUIRE(wait_until([&] { return download.inside.load(); }));
    // A loss code on another call retires the entry; the close waits for the download.
    CHECK(error_code_of([&] {
              table.with_link(3, y.link, [&] {
                  table.call(3, [] { throw AlpacaException("ASI_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected); });
              });
          }) == AlpacaError::NotConnected);

    bool ran = false;
    CHECK(error_code_of([&] { table.with_link(3, 0, [&] { table.call(3, [&] { ran = true; }); }); }) ==
          AlpacaError::NotConnected);
    CHECK(error_code_of([&] { table.with_link(3, 0, [&] { table.call_unserialised(3, [&] { ran = true; }); }); }) ==
          AlpacaError::NotConnected);
    CHECK_FALSE(ran);
}

// Falsified by: call_unserialised() not retiring the entry on a loss code from its own body.
TEST_CASE("ZWO shared open table - A loss code from the unserialised body retires the open", "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    {
        HeldDownload download(table, 3, y.link, AlpacaError::NotConnected);
        REQUIRE(wait_until([&] { return download.inside.load(); }));
        download.release = true;
        download.thread.join();
        CHECK(download.code.load() == AlpacaError::NotConnected);
    }
    CHECK(units.closes.load() == 1);
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [] {}); }); }) ==
          AlpacaError::NotConnected);
    CHECK(error_code_of([&] { table.close(3, y.link); }) == 0);  // a stale close is a no-op
    CHECK(units.closes.load() == 1);
}

// Falsified by: a failure that is not a loss (a timeout, a short read) retiring the open.
TEST_CASE("ZWO shared open table - Another error from the unserialised body keeps the open", "[zwo][link]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    {
        HeldDownload download(table, 3, y.link, AlpacaError::DriverException);
        REQUIRE(wait_until([&] { return download.inside.load(); }));
        download.release = true;
        download.thread.join();
        CHECK(download.code.load() == AlpacaError::DriverException);
    }
    CHECK(units.closes.load() == 0);
    CHECK(call_reaches(table, 3, y.link));
}

// Falsified by: close() erasing the entry only after real_close() succeeded (a close that fails on a removed unit
// leaves a held entry, so the next open shares it and never runs the real open, which includes ASIInitCamera).
TEST_CASE("ZWO shared open table - A close that throws still drops the entry", "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());

    const auto y = table.open(3);
    units.close_fails = true;  // the unit was pulled: the close reports it
    CHECK(error_code_of([&] { table.close(3, y.link); }) == AlpacaError::NotConnected);
    CHECK(table.open_count(3) == 0);
    units.close_fails = false;

    const auto again = table.open(3);
    CHECK(again.link != y.link);
    CHECK(units.opens == 2);  // really opened (and, for a camera, initialised) again
}

// ---- Ops::listed: a pull the SDK reports only as a generic failure (issue #1667) ----

namespace {

// A unit whose presence in the SDK's enumeration the test sets; counts every check.
struct ListedUnits : CountingUnits {
    std::atomic<bool> present{true};
    std::atomic<bool> check_throws{false};
    std::atomic<int> checks{0};

    SharedOpenTable::Ops ops() {
        auto ops = CountingUnits::ops();
        ops.listed = [this](int) {
            ++checks;
            if (check_throws) throw AlpacaException("ASIGetNumOfConnectedCameras failed", AlpacaError::DriverException);
            return present.load();
        };
        return ops;
    }
};

int call_error(SharedOpenTable& table, int id, std::uint64_t link, int code) {
    return error_code_of([&] {
        table.with_link(id, link,
                        [&] { table.call(id, [&] { throw AlpacaException("ASI_ERROR_GENERAL_ERROR", code); }); });
    });
}

}  // namespace

// Falsified by: shared_open_table.h run_locked() rethrowing a generic failure without asking Ops::listed.
TEST_CASE("ZWO shared open table - A generic failure on an id no longer enumerated retires the open", "[zwo][link]") {
    ListedUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    units.present = false;

    std::string message;
    try {
        table.with_link(3, y.link, [&] {
            table.call(3, [] { throw AlpacaException("ASIGetExpStatus: ASI_ERROR_GENERAL_ERROR"); });
        });
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::NotConnected);
        message = e.what();
    }
    CHECK(message.find("ASI_ERROR_GENERAL_ERROR") != std::string::npos);
    CHECK(message.find("no longer enumerated") != std::string::npos);
    CHECK(units.closes.load() == 1);
    CHECK(table.open_count(3) == 0);
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [] {}); }); }) ==
          AlpacaError::NotConnected);
}

// Falsified by: shared_open_table.h unlisted_locked() taking an enumeration check that throws as evidence of a pull.
TEST_CASE("ZWO shared open table - A generic failure on a listed id keeps the open", "[zwo][link]") {
    ListedUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);

    CHECK(call_error(table, 3, y.link, AlpacaError::DriverException) == AlpacaError::DriverException);
    CHECK(units.checks.load() == 1);

    units.present = false;
    units.check_throws = true;  // a check that cannot run is no evidence
    CHECK(call_error(table, 3, y.link, AlpacaError::DriverException) == AlpacaError::DriverException);
    CHECK(units.closes.load() == 0);
    CHECK(call_reaches(table, 3, y.link));
}

// Falsified by: shared_open_table.h is_generic_failure() accepting every AlpacaException code.
TEST_CASE("ZWO shared open table - Only a generic failure asks the enumeration", "[zwo][link]") {
    ListedUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    units.present = false;

    CHECK(call_reaches(table, 3, y.link));
    CHECK(call_error(table, 3, y.link, AlpacaError::InvalidValue) == AlpacaError::InvalidValue);
    CHECK(call_error(table, 3, y.link, AlpacaError::InvalidOperation) == AlpacaError::InvalidOperation);
    CHECK(units.checks.load() == 0);
    CHECK(units.closes.load() == 0);
}

// Falsified by: shared_open_table.h call(id, fn, failed) returning the result without the failed() check.
TEST_CASE("ZWO shared open table - A failed result on an id no longer enumerated retires the open", "[zwo][link]") {
    ListedUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    const auto failed = [](bool ok) { return !ok; };
    bool result = true;

    table.with_link(3, y.link, [&] { result = table.call(3, [] { return false; }, failed); });
    CHECK_FALSE(result);  // still enumerated: the failure is the caller's to report
    CHECK(units.checks.load() == 1);
    table.with_link(3, y.link, [&] { result = table.call(3, [] { return true; }, failed); });
    CHECK(units.checks.load() == 1);  // a good result asks nothing

    units.present = false;
    CHECK(error_code_of([&] {
              table.with_link(3, y.link, [&] { (void)table.call(3, [] { return false; }, failed); });
          }) == AlpacaError::NotConnected);
    CHECK(units.closes.load() == 1);
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [] {}); }); }) ==
          AlpacaError::NotConnected);
}

// Falsified by: shared_open_table.h call_unserialised() rethrowing a generic failure without asking Ops::listed.
TEST_CASE("ZWO shared open table - A generic unserialised failure on an unlisted id retires the open", "[zwo][link]") {
    ListedUnits units;
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);
    {
        HeldDownload download(table, 3, y.link, AlpacaError::DriverException);
        REQUIRE(wait_until([&] { return download.inside.load(); }));
        units.present = false;
        download.release = true;
        download.thread.join();
        CHECK(download.code.load() == AlpacaError::NotConnected);
    }
    CHECK(units.closes.load() == 1);  // by the download's own guard, after it returned
    CHECK(table.open_count(3) == 0);
    CHECK(error_code_of([&] { table.with_link(3, y.link, [&] { table.call(3, [] {}); }); }) ==
          AlpacaError::NotConnected);
}

TEST_CASE("ZWO shared open table - A second open of a held unit with no serial shares it without a serial read",
          "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, ""}};  // a unit that reports no serial
    SharedOpenTable table(units.ops());

    const auto y = table.open(3);
    const auto x = table.open(3);
    CHECK(y.serial.empty());
    CHECK(x.serial.empty());
    CHECK(x.link == y.link);
    CHECK(units.opens == 1);
    CHECK(units.reads == 1);  // only the first open read it: nothing could prove the unit again
    CHECK(table.open_count(3) == 2);
    table.close(3, x.link);
    table.close(3, y.link);
    CHECK(units.closes == 1);
}

TEST_CASE("ZWO shared open table - Another unit behind an id an unserialised call holds is refused until it closes",
          "[zwo][link]") {
    RawUnits units;
    units.serial_at = {{3, "EAF-SN-1"}};
    SharedOpenTable table(units.ops());
    const auto y = table.open(3);

    int code = 0;
    table.with_link(3, y.link, [&] {
        table.call_unserialised(3, [&] {
            // The unserialised body holds no table lock: a replug behind the id is seen by this open, which retires
            // the held entry but cannot close it under the running call.
            units.serial_at[3] = "EAF-SN-2";
            code = error_code_of([&] { (void)table.open(3); });
            CHECK(units.closes == 0);
        });
    });
    CHECK(code == AlpacaError::InvalidOperation);
    CHECK(units.opens == 1);
    CHECK(units.closes == 1);  // the call's guard closed the retired handle once it returned
    const auto fresh = table.open(3);
    CHECK(fresh.serial == "EAF-SN-2");
    CHECK(fresh.link != y.link);
    table.close(3, fresh.link);
}

namespace {

// A call_exclusive() on its own thread, held inside its body until release().
struct HeldExclusive {
    HeldExclusive(SharedOpenTable& table, int id, std::uint64_t link, std::function<void()> then = [] {}) {
        thread = std::thread([this, &table, id, link, then] {
            code = worker_code_of([&] {
                table.with_link(id, link, [&] {
                    table.call_exclusive(id, [&] {
                        latch.block();
                        then();
                    });
                });
            });
        });
    }
    ~HeldExclusive() { finish(); }
    HeldExclusive(const HeldExclusive&) = delete;
    HeldExclusive& operator=(const HeldExclusive&) = delete;
    int finish() {
        latch.release();
        if (thread.joinable()) thread.join();
        return code;
    }
    alpacacore::test::Latch latch;
    std::atomic<int> code{0};
    std::thread thread;
};

constexpr std::chrono::milliseconds kStaysBlocked{50};  // real time: a blocked thread must not get through

}  // namespace

// Falsified by: shared_open_table.h call_exclusive() running its body with the mutex held (another id's call then waits
// for it), or wait_turn() not waiting while the entry is exclusive (a second call on the same handle).
TEST_CASE("ZWO shared open table - An exclusive call holds back its own id only", "[zwo][link][issue3910]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    const auto b = table.open(4);
    HeldExclusive stop(table, 3, a.link);
    REQUIRE(stop.latch.wait_entered());

    std::atomic<bool> other{false};
    std::thread other_id([&] { other = call_reaches(table, 4, b.link); });
    CHECK(wait_until([&] { return other.load(); }));

    std::atomic<bool> same{false};
    std::thread same_id([&] { same = call_reaches(table, 3, a.link); });
    CHECK_FALSE(wait_until([&] { return same.load(); }, kStaysBlocked));

    CHECK(stop.finish() == 0);
    other_id.join();
    same_id.join();
    CHECK(same);
}

// Falsified by: shared_open_table.h close() (or open()) taking the mutex without waiting for the exclusive calls: the
// handle is closed under a running stop.
TEST_CASE("ZWO shared open table - A close, an open and the enumeration wait for an exclusive call",
          "[zwo][link][issue3910]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    HeldExclusive stop(table, 3, a.link);
    REQUIRE(stop.latch.wait_entered());

    std::atomic<bool> done{false};
    std::function<void()> work;
    SECTION("close") {
        work = [&] { table.close(3, a.link); };
    }
    SECTION("open") {
        work = [&] { (void)table.open(4); };
    }
    SECTION("open_candidate") {
        work = [&] { (void)table.open_candidate(4); };
    }
    SECTION("enumeration") {
        work = [&] { table.unchecked([] {}); };
    }
    std::thread worker([&] {
        work();
        done = true;
    });
    CHECK_FALSE(wait_until([&] { return done.load(); }, kStaysBlocked));
    CHECK(units.closes.load() == 0);
    CHECK(units.opens.load() == 1);
    CHECK(stop.finish() == 0);
    worker.join();
    CHECK(done);
}

// Falsified by: shared_open_table.h retire() closing at once while an exclusive call runs, or ExclusiveEnd not closing
// the retired entry.
TEST_CASE("ZWO shared open table - A loss on another id during an exclusive call closes it when that call returns",
          "[zwo][link][issue3910]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    const auto b = table.open(4);
    HeldExclusive stop(table, 3, a.link);
    REQUIRE(stop.latch.wait_entered());

    CHECK(error_code_of([&] {
              table.with_link(4, b.link, [&] {
                  table.call(4, [] { throw AlpacaException("ASI_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected); });
              });
          }) == AlpacaError::NotConnected);
    CHECK(error_code_of([&] { call_reaches(table, 4, b.link); }) == AlpacaError::NotConnected);
    CHECK(units.closes.load() == 0);
    CHECK(stop.finish() == 0);
    CHECK(units.closes.load() == 1);
    CHECK(call_reaches(table, 3, a.link));
}

// Falsified by: shared_open_table.h call_exclusive() rethrowing its body's error without run_locked(), so a loss code
// leaves the dead handle open.
TEST_CASE("ZWO shared open table - A loss code from an exclusive call retires the open", "[zwo][link][issue3910]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    HeldExclusive stop(table, 3, a.link,
                       [] { throw AlpacaException("ASI_ERROR_CAMERA_REMOVED", AlpacaError::NotConnected); });
    REQUIRE(stop.latch.wait_entered());
    // A call that waits for the stop finds the link gone, and never reaches the camera.
    std::atomic<int> waiting{0};
    std::thread waiter([&] { waiting = worker_code_of([&] { call_reaches(table, 3, a.link); }); });
    CHECK(stop.finish() == AlpacaError::NotConnected);
    waiter.join();
    CHECK(waiting == AlpacaError::NotConnected);
    CHECK(units.closes.load() == 1);
}

// Falsified by: shared_open_table.h close_retired_locked() not returning while an exclusive call runs: a download lost
// on another id then closes its handle under the running stop.
TEST_CASE("ZWO shared open table - A download lost during an exclusive call is closed when that call returns",
          "[zwo][link][issue3910]") {
    CountingUnits units;
    SharedOpenTable table(units.ops());
    const auto a = table.open(3);
    const auto b = table.open(4);
    HeldExclusive stop(table, 3, a.link);
    REQUIRE(stop.latch.wait_entered());
    {
        HeldDownload download(table, 4, b.link, AlpacaError::NotConnected);
        REQUIRE(wait_until([&] { return download.inside.load(); }));
        download.release = true;
        download.thread.join();
        CHECK(download.code.load() == AlpacaError::NotConnected);
    }
    CHECK(units.closes.load() == 0);
    CHECK(stop.finish() == 0);
    CHECK(units.closes.load() == 1);
    CHECK(call_reaches(table, 3, a.link));
}
