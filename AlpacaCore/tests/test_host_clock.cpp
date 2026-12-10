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

#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/host_clock.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/logging.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

using alpacacore::util::HostClock;
using Outcome = HostClock::Outcome;
using namespace std::chrono;

namespace {

struct Fake {
    bool synchronized = false;
    bool set_ok = true;
    bool rtc = false;  // the kernel loaded the clock from a plausible RTC at boot
    std::vector<system_clock::time_point> sets;
    HostClock::RtcWrite rtc_result = HostClock::RtcWrite::Written;
    int rtc_writes = 0;
    int rtc_probes = 0;

    HostClock clock() {
        return HostClock([this] { return synchronized; },
                         [this](system_clock::time_point tp, std::string& err) {
                             sets.push_back(tp);
                             if (!set_ok) {
                                 err = "EPERM";
                             }
                             return set_ok;
                         },
                         [this] {
                             ++rtc_probes;
                             return rtc;
                         },
                         [this](std::string& device, std::string& err) {
                             ++rtc_writes;
                             device = "/dev/rtc0";
                             if (rtc_result == HostClock::RtcWrite::Failed) {
                                 err = "EACCES";
                             }
                             return rtc_result;
                         });
    }
};

const system_clock::time_point kNow = system_clock::time_point(seconds(1786298276));  // 2026-08

}  // namespace

TEST_CASE("HostClock - undisciplined host takes the client's UTCDate", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    CHECK_FALSE(c.synchronized());
    CHECK(c.source() == "none");
    CHECK_FALSE(c.stepped_by_client());

    auto r = c.step_from_client(kNow + minutes(7), kNow);
    REQUIRE(r.outcome == Outcome::Stepped);
    CHECK(r.delta == minutes(7));
    REQUIRE(f.sets.size() == 1);
    CHECK(f.sets[0] == kNow + minutes(7));
    CHECK(c.stepped_by_client());
    CHECK(c.source() == "client");

    // A later, backwards correction is stepped too (the client is the only source).
    r = c.step_from_client(kNow - hours(3), kNow);
    CHECK(r.outcome == Outcome::Stepped);
    CHECK(r.delta == -hours(3));
    CHECK(f.sets.size() == 2);
}

TEST_CASE("HostClock - an NTP-disciplined host is never touched", "[util][hostclock][unit]") {
    Fake f;
    f.synchronized = true;
    auto c = f.clock();
    CHECK(c.synchronized());
    CHECK(c.source() == "ntp");
    auto r = c.step_from_client(kNow + hours(1), kNow);
    CHECK(r.outcome == Outcome::SkippedSynchronized);
    CHECK(r.delta == hours(1));  // the delta is still reported so the caller can log the disagreement
    CHECK(f.sets.empty());
    CHECK_FALSE(c.stepped_by_client());
}

TEST_CASE("HostClock - NTP taking over forgets an earlier client step", "[util][hostclock][unit]") {
    // Field sequence: no NTP, a client steps the clock; later NTP appears
    // (hotspot with internet), then disappears again. The clock is now
    // whatever NTP left plus drift, not the client's value: the state must
    // read "none" again and the connect-time warning must be armed again.
    Fake f;
    auto c = f.clock();
    REQUIRE(c.step_from_client(kNow + minutes(5), kNow).outcome == Outcome::Stepped);
    CHECK(c.source() == "client");
    CHECK(c.stepped_by_client());
    f.synchronized = true;
    CHECK(c.source() == "ntp");
    CHECK_FALSE(c.stepped_by_client());
    f.synchronized = false;
    CHECK(c.source() == "none");
    CHECK_FALSE(c.stepped_by_client());
    // and a fresh client step is accepted again
    CHECK(c.step_from_client(kNow + minutes(5), kNow).outcome == Outcome::Stepped);
    CHECK(c.source() == "client");
}

TEST_CASE("HostClock - opt-out disables the step but keeps the readout", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    CHECK(c.enabled());
    c.set_enabled(false);
    CHECK_FALSE(c.enabled());
    auto r = c.step_from_client(kNow + hours(1), kNow);
    CHECK(r.outcome == Outcome::SkippedDisabled);
    CHECK(f.sets.empty());
    CHECK(c.source() == "none");
    c.set_enabled(true);
    CHECK(c.step_from_client(kNow + hours(1), kNow).outcome == Outcome::Stepped);
}

TEST_CASE("HostClock - sanity window and small deltas", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    // 1999: below the window (a client with a dead CMOS battery)
    CHECK(c.step_from_client(system_clock::time_point(seconds(915148800)), kNow).outcome == Outcome::SkippedOutOfRange);
    // 2101: above the window
    CHECK(c.step_from_client(system_clock::time_point(seconds(4133980800)), kNow).outcome ==
          Outcome::SkippedOutOfRange);
    // Exactly the bounds are accepted
    CHECK(c.step_from_client(system_clock::time_point(seconds(HostClock::kMinEpoch)), kNow).outcome ==
          Outcome::Stepped);
    CHECK(c.step_from_client(system_clock::time_point(seconds(HostClock::kMaxEpoch)), kNow).outcome ==
          Outcome::Stepped);
    CHECK(f.sets.size() == 2);
    // Sub-second disagreement is HTTP jitter, not clock error
    CHECK(c.step_from_client(kNow + milliseconds(400), kNow).outcome == Outcome::SkippedSmall);
    CHECK(c.step_from_client(kNow - milliseconds(999), kNow).outcome == Outcome::SkippedSmall);
    CHECK(c.step_from_client(kNow + milliseconds(1000), kNow).outcome == Outcome::Stepped);
    CHECK(f.sets.size() == 3);
}

TEST_CASE("HostClock - a refused step latches, so callers know the clock is uncorrectable", "[util][hostclock][unit]") {
    // Without CAP_SYS_TIME every step is refused, so no client will ever fix
    // this clock. enabled() alone cannot tell a caller that (open-astro#292:
    // the connect-time line must stay a WARN in that state).
    Fake f;
    f.rtc = true;
    auto c = f.clock();
    CHECK_FALSE(c.step_ever_failed());
    f.set_ok = false;
    CHECK(c.step_from_client(kNow + seconds(40), kNow).outcome == Outcome::Failed);
    CHECK(c.step_ever_failed());
    CHECK(c.enabled());  // the policy is still on; the kernel is the problem
    // It stays latched even once the kernel starts accepting: the operator
    // needs to know the host was refused at least once this session.
    f.set_ok = true;
    CHECK(c.step_from_client(kNow + seconds(40), kNow).outcome == Outcome::Stepped);
    CHECK(c.step_ever_failed());
    // A skipped step never latches it.
    Fake g;
    auto d = g.clock();
    CHECK(d.step_from_client(kNow + milliseconds(200), kNow).outcome == Outcome::SkippedSmall);
    CHECK_FALSE(d.step_ever_failed());
    // A caller that sets the clock itself reports its own refusal the same way
    // through mark_step_failed().
    CHECK_FALSE(d.stepped_by_client());
    d.mark_step_failed();
    CHECK(d.step_ever_failed());
    CHECK_FALSE(d.stepped_by_client());  // a refusal is not a step
}

TEST_CASE("HostClock - a refused clock_settime is reported, not thrown", "[util][hostclock][unit]") {
    Fake f;
    f.set_ok = false;
    auto c = f.clock();
    auto r = c.step_from_client(kNow + hours(1), kNow);
    CHECK(r.outcome == Outcome::Failed);
    CHECK(r.error == "EPERM");
    CHECK(r.delta == hours(1));
    CHECK_FALSE(c.stepped_by_client());
    CHECK(c.source() == "none");
    CHECK(f.sets.size() == 1);
}

TEST_CASE("HostClock - a hardware RTC is reported as the source, and stepping is unchanged (#292)",
          "[util][hostclock][unit]") {
    Fake f;
    f.rtc = true;
    auto c = f.clock();
    // Booted from the RTC: the kernel still reports the clock undisciplined
    // (loading an RTC is a plain clock set), but the state is not "none".
    CHECK_FALSE(c.synchronized());
    CHECK(c.has_rtc());
    CHECK(c.source() == "rtc");
    // The label is about provenance only: it never changes the stepping rule,
    // so a client more than a second off still corrects the clock, and the
    // source then becomes "client" -- that IS where the time came from.
    CHECK(c.step_from_client(kNow + milliseconds(300), kNow).outcome == Outcome::SkippedSmall);
    CHECK(c.source() == "rtc");
    CHECK(c.step_from_client(kNow + seconds(40), kNow).outcome == Outcome::Stepped);
    CHECK(f.sets.size() == 1);
    CHECK(c.source() == "client");
    // NTP outranks both.
    f.synchronized = true;
    CHECK(c.source() == "ntp");
    // No RTC, and NTP having taken over already forgot the client step (that
    // rule comes from the base branch), so this reads "none".
    f.synchronized = false;
    f.rtc = false;
    // has_rtc() is a cached read since open-astro#314, so the fake's new
    // answer is not visible until something off the request path re-probes.
    CHECK(c.has_rtc());
    c.refresh_rtc();
    CHECK_FALSE(c.has_rtc());
    CHECK(c.source() == "none");
    Fake g;
    CHECK(g.clock().source() == "none");
    // The two-argument constructor means "no RTC probe": never "rtc".
    HostClock no_probe([] { return false; }, [](system_clock::time_point, std::string&) { return true; });
    CHECK_FALSE(no_probe.has_rtc());
    CHECK(no_probe.source() == "none");
}

TEST_CASE("HostClock - the RTC probe is primed at construction and never re-run implicitly (#314)",
          "[util][hostclock][unit]") {
    int probes = 0;
    HostClock c([] { return false; }, [](system_clock::time_point, std::string&) { return true; },
                [&probes] {
                    ++probes;
                    return true;
                });
    // Construction is startup: the one place where a wedged I2C bus may cost
    // a second, because nothing is waiting on it.
    CHECK(probes == 1);

    // Every reader is a memory read. source() goes through has_rtc(), and on
    // an undisciplined, unstepped clock that is the branch that reports "rtc".
    for (int i = 0; i < 10; ++i) {
        CHECK(c.has_rtc());
        CHECK(c.source() == "rtc");
    }
    CHECK(probes == 1);

    // Only an explicit refresh re-probes. That is what the server's RTC probe
    // thread calls after the stepping paths invalidate_rtc_probe() on an RTC write.
    c.refresh_rtc();
    CHECK(probes == 2);
}

TEST_CASE("HostClock - mark_stepped records an external clock set as a client step", "[util][hostclock][unit]") {
    Fake f;
    f.rtc = true;
    auto c = f.clock();
    CHECK(c.source() == "rtc");
    CHECK_FALSE(c.stepped_by_client());
    c.mark_stepped();
    CHECK(c.stepped_by_client());
    CHECK(c.source() == "client");
    CHECK(f.sets.empty());  // nothing was set through this object
    // NTP taking over still clears it, and the RTC label returns underneath.
    f.synchronized = true;
    CHECK(c.source() == "ntp");
    f.synchronized = false;
    CHECK(c.source() == "rtc");
}

TEST_CASE("HostClock - the real kernel RTC probe is callable and self-consistent", "[util][hostclock][unit]") {
    HostClock real;
    const bool probe = HostClock::host_booted_from_rtc();
    CHECK(real.has_rtc() == probe);
    CHECK(HostClock::host_booted_from_rtc() == probe);  // stable across calls
    if (!real.synchronized() && !real.stepped_by_client()) {
        CHECK(real.source() == (probe ? "rtc" : "none"));
    }
}

TEST_CASE("HostClock - outcome names are stable log text", "[util][hostclock][unit]") {
    CHECK(std::string(HostClock::outcome_name(Outcome::Stepped)) == "stepped");
    CHECK(std::string(HostClock::outcome_name(Outcome::SkippedSynchronized)).find("NTP") != std::string::npos);
    CHECK(std::string(HostClock::outcome_name(Outcome::SkippedDisabled)).find("syncSystemClockFromClients") !=
          std::string::npos);
    CHECK(std::string(HostClock::outcome_name(Outcome::SkippedOutOfRange)).find("2000-2100") != std::string::npos);
    CHECK(std::string(HostClock::outcome_name(Outcome::SkippedSmall)).find("1 s") != std::string::npos);
    CHECK(std::string(HostClock::outcome_name(Outcome::Failed)) == "failed");
}

TEST_CASE("HostClock - default construction queries the real kernel without stepping", "[util][hostclock][unit]") {
    // The real adjtimex() path must be callable unprivileged; whether this
    // host is synchronised depends on the machine, so the readout is compared
    // with the same probe rather than with a fixed value.
    HostClock real;
    const bool s = real.synchronized();
    CHECK(s == HostClock::kernel_is_synchronized());
    // "rtc" is what an NTP-less host with a plausible boot RTC reports, so the
    // readout is checked against the real probe, as the RTC case above does.
    const std::string src = real.source();
    if (s) {
        CHECK(src == "ntp");
    } else {
        CHECK(src == (HostClock::host_booted_from_rtc() ? "rtc" : "none"));
    }
    real.set_enabled(false);  // never call clock_settime from a unit test
    CHECK(real.step_from_client(kNow, kNow).outcome == Outcome::SkippedDisabled);
}

TEST_CASE("HostClock - mark_stepped after a manual set marks the clock client-stepped", "[util][hostclock][unit]") {
    // A caller that sets the clock itself, outside step_from_client, then calls
    // mark_stepped(); clock_settime leaves STA_UNSYNC set, so the readout must be told.
    alpacacore::util::HostClock c([] { return false; },
                                  [](std::chrono::system_clock::time_point, std::string&) { return true; });
    CHECK(c.source() == "none");
    c.mark_stepped();
    CHECK(c.source() == "client");
    CHECK(c.stepped_by_client());
}

// open-astro#399: the test seam replaces the hooks in place, so a reader that
// is mid-call cannot be left holding a freed object.
TEST_CASE("HostClock - set_hooks replaces the probes without disturbing the state", "[util][hostclock][unit]") {
    alpacacore::util::HostClock c([] { return false; },
                                  [](std::chrono::system_clock::time_point, std::string&) { return true; });
    c.set_enabled(false);
    c.mark_stepped();
    CHECK(c.source() == "client");

    // The hooks are what changes; the enabled flag and the step latches
    // describe what has happened to the HOST clock, which swapping the probes
    // does not undo. The old seam had to save and restore the flag by hand
    // around building a replacement object; carrying over is now the default
    // because there is no replacement.
    c.set_hooks([] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
    CHECK(c.enabled() == false);
    CHECK(c.stepped_by_client());
    CHECK(c.source() == "client");

    // The new probe really is the one being called: flipping it to
    // "synchronized" makes source() read "ntp" and clears the client latch,
    // which the old probe never would have.
    c.set_hooks([] { return true; }, [](std::chrono::system_clock::time_point, std::string&) { return true; });
    CHECK(c.synchronized());
    CHECK(c.source() == "ntp");

    // has_rtc() is re-probed by set_hooks() rather than left on the previous
    // hooks' cached answer until the next timer tick.
    c.set_hooks([] { return false; }, [](std::chrono::system_clock::time_point, std::string&) { return true; },
                [] { return true; });
    CHECK(c.has_rtc());
    CHECK(c.source() == "rtc");
}

// [stress-guard] puts this case in the sanitizers-tsan job, which runs only
// "[stress]" and "[stress-guard]". Without the tag, the TSan cleanliness this
// case exists to demonstrate is a local, manual result and CI only proves "no
// crash, no deadlock". [stress] is reserved for vendor driver registrations
// (check_stress_registration.py), and [stress-guard] is the tag that gate
// documents for a core/harness self-test that needs TSan.
TEST_CASE("HostClock - readers in flight survive a concurrent set_hooks", "[util][hostclock][unit][stress-guard]") {
    // The hazard the issue is about: every host_clock_ dereference in
    // Router::route() runs on a request thread, and since #314 the server's
    // RTC probe thread is a second, non-request reader. The old seam destroyed
    // the whole object, so a reader mid-call was left holding a freed one --
    // a use-after-free, not a stale read, prevented only by a comment saying
    // to call the seam before Server::start().
    //
    // Under TSan/ASan this case is the one that would report it. Without a
    // sanitizer it still pins that the swap neither crashes nor deadlocks,
    // and that a blocking probe cannot park a concurrent set_hooks().
    constexpr int kReaders = 4;
    std::atomic<bool> stop{false};
    std::atomic<int> reads{0};
    std::atomic<int> started{0};
    // A hang here (set_hooks() starved on the mutex, a reader wedged) would
    // otherwise run to the CI job timeout; the deadline turns it into a red
    // CHECK instead.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    const auto expired = [&] { return std::chrono::steady_clock::now() >= deadline; };
    alpacacore::util::HostClock c([] { return false; },
                                  [](std::chrono::system_clock::time_point, std::string&) { return true; });

    std::vector<std::thread> readers;
    readers.reserve(kReaders);
    for (int i = 0; i < kReaders; ++i) {
        readers.emplace_back([&] {
            started.fetch_add(1);
            // do/while, not while: a reader first scheduled after the writer
            // loop below has already stored stop would read nothing at all,
            // and the reads > 0 guard that used to end this case (#596
            // replaced it) would then report the scheduler rather than the
            // behaviour it existed to pin. That was
            // not hypothetical -- at -j 8 on a 4-core box under ASan+UBSan it
            // was a 3-in-10 red (PR #594, which took ctest from nproc to twice
            // nproc and so supplied the oversubscription that exposed it).
            do {
                // The three reads the router actually makes on a request path.
                static_cast<void>(c.source());
                static_cast<void>(c.enabled());
                static_cast<void>(c.has_rtc());
                reads.fetch_add(1);
            } while (!stop.load() && !expired());
        });
    }
    // A stand-in for the server's RTC probe thread, which is not a request path.
    std::thread prober([&] {
        while (!stop.load() && !expired()) {
            c.refresh_rtc();
        }
    });

    // Let every reader reach its loop before the swaps start, so they race
    // live readers rather than possibly all landing before the first one is
    // scheduled. This is what makes the case test overlap; the progress check
    // below keeps swapping until readers get past a swap, so it does not
    // depend on the scheduler either.
    while (started.load() < kReaders && !expired()) {
        std::this_thread::yield();
    }

    // open-astro#596: the guard is progress DURING the storm, sampled here.
    // The old CHECK(reads > 0) could not fail: the do/while above makes every
    // reader count at least once whether or not a swap ever let it through.
    // Each reader may also be part-way through a read at this sample and
    // count it afterwards without ever getting past a swap, so progress means
    // more than kReaders reads beyond it. Swapping continues past the 200
    // until readers show that, bounded by the deadline, so a set_hooks() that
    // starves readers until the deadline turns this red instead of passing
    // on reads that were already in flight.
    const int before_swaps = reads.load();
    const auto progressed = [&] { return reads.load() > before_swaps + kReaders; };
    for (int i = 0; (i < 200 || !progressed()) && !expired(); ++i) {
        const bool synced = (i % 2) == 0;
        c.set_hooks([synced] { return synced; },
                    [](std::chrono::system_clock::time_point, std::string&) { return true; },
                    [synced] { return !synced; });
    }
    const int after_swaps = reads.load();

    stop.store(true);
    for (auto& t : readers) {
        t.join();
    }
    prober.join();
    CHECK_FALSE(expired());
    CHECK(after_swaps > before_swaps + kReaders);
}

// ── The client-clock disagreement warning for mounts with their own clock (#409) ──

TEST_CASE("ClientUtcWarning - the pure rule reports only a disciplined host and only past the threshold",
          "[util][hostclock][unit]") {
    using alpacacore::util::ClientUtcWarning;
    const auto over = HostClock::kClientDisagreementWarn + milliseconds(1);
    const auto under = HostClock::kClientDisagreementWarn - milliseconds(1);

    // Undisciplined host: the client's time is the best the host will see
    // (#289), whatever the delta. Never a warning.
    CHECK_FALSE(ClientUtcWarning::disagreement(minutes(30), false).has_value());
    CHECK_FALSE(ClientUtcWarning::disagreement(-minutes(30), false).has_value());

    // Disciplined host: the shared threshold, both signs, exclusive at the
    // boundary (the router's rule is "more than", not "at least").
    CHECK_FALSE(ClientUtcWarning::disagreement(under, true).has_value());
    CHECK_FALSE(ClientUtcWarning::disagreement(-under, true).has_value());
    CHECK_FALSE(ClientUtcWarning::disagreement(HostClock::kClientDisagreementWarn, true).has_value());
    CHECK_FALSE(ClientUtcWarning::disagreement(-HostClock::kClientDisagreementWarn, true).has_value());
    REQUIRE(ClientUtcWarning::disagreement(over, true).has_value());
    CHECK(*ClientUtcWarning::disagreement(over, true) == over);
    REQUIRE(ClientUtcWarning::disagreement(-over, true).has_value());
    CHECK(*ClientUtcWarning::disagreement(-over, true) == -over);
    CHECK(*ClientUtcWarning::disagreement(minutes(30), true) == minutes(30));
}

namespace {

struct ProbeGuard {
    explicit ProbeGuard(bool synchronized) {
        alpacacore::util::ClientUtcWarning::set_host_synchronized_probe([synchronized] { return synchronized; });
    }
    ~ProbeGuard() { alpacacore::util::ClientUtcWarning::set_host_synchronized_probe(nullptr); }
};

struct WarnCounter {
    std::atomic<int> warns{0};
    std::string last;
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    WarnCounter() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn &&
                    message.find("Client UTCDate disagrees") != std::string::npos) {
                    ++warns;
                    last = std::string(message);
                }
            });
    }
    ~WarnCounter() { alpacacore::logging::set_log_sink(previous); }
};

}  // namespace

TEST_CASE("ClientUtcWarning - warn_once logs once per flag on a disciplined host and re-arms with the flag",
          "[util][hostclock][unit]") {
    using alpacacore::util::ClientUtcWarning;
    ProbeGuard probe(true);
    WarnCounter counter;
    bool warned = false;
    const auto far = system_clock::now() + minutes(30);

    // A write that agrees does not consume the once-per-connection budget:
    // the flag is set only when a line is logged, so a client whose FIRST
    // write is fine and whose later write is not is still reported.
    CHECK_FALSE(ClientUtcWarning::warn_once("Test", system_clock::now(), warned));
    CHECK_FALSE(warned);
    CHECK(counter.warns.load() == 0);

    CHECK(ClientUtcWarning::warn_once("Test", far, warned));
    CHECK(warned);
    CHECK(counter.warns.load() == 1);
    CHECK(counter.last.find("the driver's pointing now follows the client") != std::string::npos);
    CHECK(counter.last.find(" ms;") != std::string::npos);

    // Repeats within the same connection are silent.
    CHECK_FALSE(ClientUtcWarning::warn_once("Test", far + seconds(1), warned));
    CHECK_FALSE(ClientUtcWarning::warn_once("Test", far - hours(2), warned));
    CHECK(counter.warns.load() == 1);

    // The connect path resets the flag: the next disagreement is reported again.
    warned = false;
    CHECK(ClientUtcWarning::warn_once("Test", far, warned));
    CHECK(counter.warns.load() == 2);
}

TEST_CASE("ClientUtcWarning - warn_once is silent on an undisciplined host", "[util][hostclock][unit]") {
    using alpacacore::util::ClientUtcWarning;
    ProbeGuard probe(false);
    WarnCounter counter;
    bool warned = false;
    CHECK_FALSE(ClientUtcWarning::warn_once("Test", system_clock::now() + minutes(30), warned));
    CHECK_FALSE(warned);
    CHECK(counter.warns.load() == 0);
}

TEST_CASE("ClientUtcWarning - a null probe restores the kernel one", "[util][hostclock][unit]") {
    using alpacacore::util::ClientUtcWarning;
    // The opposite of the kernel's answer, so a probe that survives the null
    // reset disagrees with the restored kernel one on any host.
    const bool opposite = !HostClock::kernel_is_synchronized();
    ClientUtcWarning::set_host_synchronized_probe([opposite] { return opposite; });
    CHECK(ClientUtcWarning::host_synchronized() == opposite);
    ClientUtcWarning::set_host_synchronized_probe(nullptr);
    CHECK(ClientUtcWarning::host_synchronized() == HostClock::kernel_is_synchronized());
}

TEST_CASE("HostClock - a client step writes the system time to the RTC (#296)", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Stepped);
    CHECK(f.rtc_writes == 1);
}

TEST_CASE("HostClock - mark_stepped writes the RTC (#296)", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    c.mark_stepped();
    CHECK(f.rtc_writes == 1);
}

TEST_CASE("HostClock - Sync Time sets the clock, writes the RTC and marks trust (#2479)", "[util][hostclock][unit]") {
    alpacacore::util::HostClockTrust::reset_for_testing();
    Fake f;
    f.synchronized = true;  // the operator's request wins over NTP, unlike a client's
    auto c = f.clock();
    const auto r = c.set_from_operator(kNow + milliseconds(200), kNow);
    CHECK(r.outcome == Outcome::Stepped);
    REQUIRE(f.sets.size() == 1);
    CHECK(f.sets[0] == kNow + milliseconds(200));
    CHECK(f.rtc_writes == 1);
    CHECK(alpacacore::util::HostClockTrust::latched());
    alpacacore::util::HostClockTrust::reset_for_testing();
}

TEST_CASE("HostClock - a refused Sync Time latches the failure and trusts nothing (#2479)", "[util][hostclock][unit]") {
    alpacacore::util::HostClockTrust::reset_for_testing();
    Fake f;
    f.set_ok = false;
    auto c = f.clock();
    const auto r = c.set_from_operator(kNow + seconds(120), kNow);
    CHECK(r.outcome == Outcome::Failed);
    CHECK(r.error == "EPERM");
    CHECK(c.step_ever_failed());
    CHECK(f.rtc_writes == 0);
    CHECK_FALSE(alpacacore::util::HostClockTrust::latched());
}

TEST_CASE("HostClock - a UTCDate step marks trust only when it stepped or confirmed (#2479)",
          "[util][hostclock][unit]") {
    using alpacacore::util::HostClockTrust;
    HostClockTrust::reset_for_testing();
    Fake f;
    auto c = f.clock();
    CHECK(c.step_from_client(system_clock::time_point(seconds(HostClock::kMinEpoch - 1)), kNow).outcome ==
          Outcome::SkippedOutOfRange);
    CHECK_FALSE(HostClockTrust::latched());
    f.set_ok = false;
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Failed);
    CHECK_FALSE(HostClockTrust::latched());
    CHECK(c.step_from_client(kNow + milliseconds(200), kNow).outcome == Outcome::SkippedSmall);
    CHECK(HostClockTrust::latched());
    HostClockTrust::reset_for_testing();
    f.set_ok = true;
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Stepped);
    CHECK(HostClockTrust::latched());
    HostClockTrust::reset_for_testing();
}

TEST_CASE("HostClock - no RTC write unless the step happened (#296)", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    f.synchronized = true;
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::SkippedSynchronized);
    f.synchronized = false;
    CHECK(c.step_from_client(system_clock::time_point(seconds(HostClock::kMinEpoch - 1)), kNow).outcome ==
          Outcome::SkippedOutOfRange);
    CHECK(c.step_from_client(kNow + milliseconds(200), kNow).outcome == Outcome::SkippedSmall);
    f.set_ok = false;
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Failed);
    f.set_ok = true;
    c.set_enabled(false);
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::SkippedDisabled);
    CHECK(f.rtc_writes == 0);
}

TEST_CASE("HostClock - a failed RTC write leaves the step result alone and warns once (#296)",
          "[util][hostclock][unit]") {
    using alpacacore::logging::LogLevel;
    // A step now logs the trust latch once (#2479); latch it first so this test counts RTC lines only.
    alpacacore::util::HostClockTrust::mark_set("test");
    const auto old_sink = alpacacore::logging::get_log_sink();
    int warns = 0;
    int infos = 0;
    alpacacore::logging::set_log_sink([&](LogLevel level, std::string_view component, std::string_view) {
        if (component == "HostClock") {
            warns += level == LogLevel::Warn ? 1 : 0;
            infos += level == LogLevel::Info ? 1 : 0;
        }
    });
    Fake f;
    f.rtc_result = HostClock::RtcWrite::Failed;
    auto c = f.clock();
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Stepped);
    CHECK(c.step_from_client(kNow + seconds(240), kNow).outcome == Outcome::Stepped);
    CHECK(f.rtc_writes == 2);  // attempted each time; only the WARN is latched
    CHECK(warns == 1);
    CHECK(infos == 0);
    CHECK_FALSE(c.step_ever_failed());
    f.rtc_result = HostClock::RtcWrite::Written;
    c.mark_stepped();
    CHECK(infos == 1);
    alpacacore::logging::set_log_sink(old_sink);
    alpacacore::util::HostClockTrust::reset_for_testing();
}

TEST_CASE("HostClock - no boot RTC means no probe invalidation (#296)", "[util][hostclock][unit]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("hostclock_nortc_" + std::to_string(::getpid()));
    fs::create_directories(root / "rtc0");
    const auto put = [&](const char* file, const char* text) { std::ofstream(root / "rtc0" / file) << text; };
    put("hctosys", "1");
    put("since_epoch", "946684800");  // battery-less RTC: 2000-01-01
    HostClock::set_sysfs_root_for_test(root.string());
    HostClock::invalidate_rtc_probe();
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // settles "implausible"
    put("since_epoch", "1900000000");

    Fake f;
    f.rtc_result = HostClock::RtcWrite::NoDevice;
    auto c = f.clock();
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Stepped);
    CHECK(f.rtc_writes == 1);                        // attempted, but NoDevice: nothing written
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // probe still settled

    HostClock::set_sysfs_root_for_test("");
    HostClock::invalidate_rtc_probe();
    fs::remove_all(root);
}

TEST_CASE("HostClock - mark_stepped with the opt-out off does not write the RTC (#296)", "[util][hostclock][unit]") {
    Fake f;
    auto c = f.clock();
    c.set_enabled(false);
    c.mark_stepped();
    CHECK(f.rtc_writes == 0);
}

TEST_CASE("HostClock - a successful RTC write invalidates the settled probe (#296)", "[util][hostclock][unit]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("hostclock_rtc_" + std::to_string(::getpid()));
    fs::create_directories(root / "rtc0");
    const auto put = [&](const char* file, const char* text) { std::ofstream(root / "rtc0" / file) << text; };
    put("hctosys", "1");
    put("since_epoch", "946684800");  // battery-less RTC: 2000-01-01
    HostClock::set_sysfs_root_for_test(root.string());
    HostClock::invalidate_rtc_probe();
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // settles "implausible"
    put("since_epoch", "1900000000");
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // still settled

    Fake f;
    auto c = f.clock();
    CHECK(c.step_from_client(kNow + seconds(120), kNow).outcome == Outcome::Stepped);
    CHECK(HostClock::host_booted_from_rtc());  // invalidated, re-read

    HostClock::set_sysfs_root_for_test("");
    HostClock::invalidate_rtc_probe();
    fs::remove_all(root);
}

// open-astro#2419: the realtime-vs-monotonic step detector the server's timer runs, and the trust latch the
// mounts with their own clock gate their connect-time clock write on.
TEST_CASE("HostClockStepDetector - primes on the first sample and reports only a step past 1 s",
          "[util][hostclock][unit]") {
    alpacacore::util::HostClockStepDetector detector;
    const auto sys0 = system_clock::time_point(seconds(1700000000));
    const auto mono0 = steady_clock::time_point(seconds(1000));
    CHECK_FALSE(detector.observe(sys0, mono0).has_value());  // primes, even far from anything
    // Both clocks moved alike: no step.
    CHECK_FALSE(detector.observe(sys0 + seconds(1), mono0 + seconds(1)).has_value());
    // 500 ms of drift between two samples: inside the 1 s tolerance.
    CHECK_FALSE(detector.observe(sys0 + milliseconds(2500), mono0 + seconds(2)).has_value());
    // RC51: the Pi clock jumped 6 h 48 min forward between two 1 s ticks.
    const auto forward =
        detector.observe(sys0 + milliseconds(2500) + seconds(1) + milliseconds(24480000), mono0 + seconds(3));
    REQUIRE(forward.has_value());
    CHECK(forward->count() == 24480000);
    // Each sample re-primes: the next ordinary tick is quiet again.
    CHECK_FALSE(detector.observe(sys0 + milliseconds(2500) + seconds(2) + milliseconds(24480000), mono0 + seconds(4))
                    .has_value());
    // A step backwards is negative.
    const auto back = detector.observe(sys0 + milliseconds(2500) + seconds(3), mono0 + seconds(5));
    REQUIRE(back.has_value());
    CHECK(back->count() == -24480000);
}

TEST_CASE("HostClockTrust - the kernel probe or the latch trusts the host clock, and the latch stays set",
          "[util][hostclock][unit]") {
    using alpacacore::util::HostClockTrust;
    HostClockTrust::reset_for_testing();
    {
        ProbeGuard probe(false);
        CHECK_FALSE(HostClockTrust::trusted());
        CHECK_FALSE(HostClockTrust::latched());
    }
    {
        ProbeGuard probe(true);
        CHECK(HostClockTrust::trusted());  // NTP-synchronised
        CHECK_FALSE(HostClockTrust::latched());
    }
    {
        ProbeGuard probe(false);
        HostClockTrust::mark_set("test");
        CHECK(HostClockTrust::trusted());  // set by something, kernel still says unsynchronised
        CHECK(HostClockTrust::latched());
        HostClockTrust::mark_set("test again");  // idempotent
        CHECK(HostClockTrust::trusted());
        HostClockTrust::reset_for_testing();
        CHECK_FALSE(HostClockTrust::trusted());
    }
}

// open-astro#2896: the RTC probe's no-answer paths and its re-probe rate limit, over a temp sysfs tree.
TEST_CASE("HostClock - an RTC tree with no usable answer reads no RTC and is re-read only past the rate limit",
          "[util][hostclock][unit]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("hostclock_2896_probe_" + std::to_string(::getpid()));
    fs::remove_all(root);
    const auto put = [&](const char* file, const char* text) { std::ofstream(root / "rtc0" / file) << text; };

    // A "no device" probe keeps the last answer, so settle it to false first: a battery-less RTC.
    fs::create_directories(root / "rtc0");
    put("hctosys", "1");
    put("since_epoch", "946684800");
    HostClock::set_sysfs_root_for_test(root.string());
    HostClock::invalidate_rtc_probe();
    REQUIRE_FALSE(HostClock::host_booted_from_rtc());

    HostClock::set_sysfs_root_for_test((root / "absent").string());
    HostClock::invalidate_rtc_probe();
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // no sysfs tree at all

    fs::create_directories(root / "other");
    put("hctosys", "0");  // present, but the kernel did not set the clock from it
    put("since_epoch", "1900000000");
    HostClock::set_sysfs_root_for_test(root.string());
    HostClock::invalidate_rtc_probe();
    CHECK_FALSE(HostClock::host_booted_from_rtc());

    put("hctosys", "1");
    fs::remove(root / "rtc0" / "since_epoch");  // a read that fails is "not answered yet"
    HostClock::invalidate_rtc_probe();
    CHECK_FALSE(HostClock::host_booted_from_rtc());

    put("since_epoch", "1900000000");
    CHECK_FALSE(HostClock::host_booted_from_rtc());  // inside kRtcProbeRateLimit: the cached answer
    HostClock::invalidate_rtc_probe();
    CHECK(HostClock::host_booted_from_rtc());

    HostClock::set_sysfs_root_for_test("");
    HostClock::invalidate_rtc_probe();
    fs::remove_all(root);
}

TEST_CASE("HostClock - the kernel RTC write reports a node it cannot open or set", "[util][hostclock][unit]") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / ("hostclock_2896_write_" + std::to_string(::getpid()));
    fs::remove_all(root);
    fs::create_directories(root / "sys" / "rtc7");
    fs::create_directories(root / "dev");
    std::ofstream(root / "sys" / "rtc7" / "hctosys") << "1";
    HostClock::set_sysfs_root_for_test((root / "sys").string());
    HostClock::set_rtc_dev_root_for_test((root / "dev").string());

    std::string device;
    std::string error;
    CHECK(HostClock::kernel_write_rtc(device, error) == HostClock::RtcWrite::Failed);  // no node
    CHECK(device == (root / "dev" / "rtc7").string());
    CHECK(error.find("open failed") != std::string::npos);

    std::ofstream(root / "dev" / "rtc7") << "";  // a regular file: RTC_SET_TIME is ENOTTY, for root too
    error.clear();
    CHECK(HostClock::kernel_write_rtc(device, error) == HostClock::RtcWrite::Failed);
    CHECK(error.find("RTC_SET_TIME failed") != std::string::npos);

    HostClock::set_sysfs_root_for_test((root / "dev").string());  // no rtc entry with hctosys 1
    CHECK(HostClock::kernel_write_rtc(device, error) == HostClock::RtcWrite::NoDevice);

    HostClock::set_sysfs_root_for_test("");
    HostClock::set_rtc_dev_root_for_test("");
    HostClock::invalidate_rtc_probe();
    fs::remove_all(root);
}

TEST_CASE("HostClock - a refused kernel clock set names the missing capability", "[util][hostclock][unit]") {
    if (::geteuid() == 0) {
        WARN("running as root: clock_settime would succeed, so the refusal cannot be shown");
        return;
    }
    std::string error;
    CHECK_FALSE(HostClock::kernel_set_time(system_clock::now(), error));
    CHECK(error.find("requires CAP_SYS_TIME") != std::string::npos);
}

TEST_CASE("HostClock - a write_rtc hook that throws is a failed RTC write and warns", "[util][hostclock][unit]") {
    std::vector<std::string> warnings;
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&warnings](alpacacore::logging::LogLevel level, std::string_view, std::string_view message) {
            if (level == alpacacore::logging::LogLevel::Warn) {
                warnings.emplace_back(message);
            }
        });
    const auto set_ok = [](system_clock::time_point, std::string&) { return true; };
    HostClock std_throw(
        [] { return false; }, set_ok, [] { return false; },
        [](std::string&, std::string&) -> HostClock::RtcWrite { throw std::runtime_error("rtc bus fault"); });
    HostClock other_throw([] { return false; }, set_ok, [] { return false; },
                          [](std::string&, std::string&) -> HostClock::RtcWrite { throw 7; });
    const auto stepped = std_throw.step_from_client(kNow + seconds(120), kNow).outcome;
    other_throw.mark_stepped();
    alpacacore::logging::set_log_sink(previous);

    CHECK(stepped == Outcome::Stepped);
    REQUIRE(warnings.size() == 2);
    CHECK(warnings[0].find("rtc bus fault") != std::string::npos);
    CHECK(warnings[1].find("unknown error") != std::string::npos);
}

TEST_CASE("HostClock - an outcome outside the enum is named unknown", "[util][hostclock][unit]") {
    CHECK(std::string(HostClock::outcome_name(static_cast<Outcome>(99))) == "unknown");
}

TEST_CASE("HostClock - set_hooks with three hooks writes no RTC", "[util][hostclock][unit]") {
    std::vector<std::string> lines;
    const auto previous = alpacacore::logging::get_log_sink();
    alpacacore::logging::set_log_sink(
        [&lines](alpacacore::logging::LogLevel, std::string_view, std::string_view m) { lines.emplace_back(m); });
    HostClock c([] { return false; }, [](system_clock::time_point, std::string&) { return true; });
    c.set_hooks([] { return false; }, [](system_clock::time_point, std::string&) { return true; },
                [] { return false; });
    const auto outcome = c.step_from_client(kNow + seconds(120), kNow).outcome;
    alpacacore::logging::set_log_sink(previous);

    CHECK(outcome == Outcome::Stepped);
    for (const std::string& line : lines) {
        CHECK(line.find("hardware clock") == std::string::npos);
    }
}

TEST_CASE("HostClockTrust - a log sink that throws does not undo the latch", "[util][hostclock][unit]") {
    using alpacacore::util::HostClockTrust;
    HostClockTrust::reset_for_testing();
    {
        const alpacacore::test::ThrowingLogSink sink(alpacacore::test::ThrowingLogSink::Kind::NonStd);
        HostClockTrust::mark_set("test");
        CHECK(sink.thrown() == 1);
    }
    CHECK(HostClockTrust::latched());
    HostClockTrust::reset_for_testing();
}
