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

#include <sys/timex.h>
#include <time.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace alpacacore::util {

/**
 * Host clock discipline from Alpaca clients (open-astro#289).
 *
 * An SBC at a dark site has no NTP and (Raspberry Pi) no RTC, so its clock
 * starts wrong after every power cycle. Drivers that compute LST from the
 * host clock (every motor-controller driver whose mount stores no time)
 * then land every goto off in RA by 15 arcsec per second of clock error,
 * while still reporting the commanded target. Every Alpaca client already
 * writes Telescope.UTCDate on connect; this helper turns that write into a
 * system-clock step when, and only when, the kernel reports the clock as
 * undisciplined, so NTP/chrony/GPS always win when present.
 *
 * The decision is a pure function of (enabled, kernel-synchronised flag,
 * sanity window) so it is unit-testable; the two syscalls are injected.
 */
class HostClock {
public:
    enum class Outcome : std::uint8_t {
        Stepped,              // clock_settime succeeded
        SkippedSynchronized,  // the kernel says the clock is disciplined: leave it alone
        SkippedDisabled,      // syncSystemClockFromClients is off
        SkippedOutOfRange,    // outside the 2000-2100 sanity window
        SkippedSmall,         // |delta| below the step threshold: nothing to fix
        Failed,               // clock_settime refused (no CAP_SYS_TIME)
    };

    struct Result {
        Outcome outcome;
        std::chrono::milliseconds delta{0};  // requested - host, before the step
        std::string error;                   // errno text on Failed
    };

    using IsSynchronizedFn = std::function<bool()>;
    using SetTimeFn = std::function<bool(std::chrono::system_clock::time_point, std::string& error)>;
    using HasRtcFn = std::function<bool()>;

    // Result of writing the system time into the hardware RTC the host booted
    // from (open-astro#296). NoDevice means no RTC has hctosys = 1: nothing
    // was attempted and nothing is logged.
    enum class RtcWrite : std::uint8_t { NoDevice, Written, Failed };
    // Writes the CURRENT system time (hwclock --systohc semantics). `device`
    // is set to the node written; `error` to the errno text on Failed.
    using WriteRtcFn = std::function<RtcWrite(std::string& device, std::string& error)>;

    // Same window the /management/v1/synctime endpoint enforces.
    static constexpr std::int64_t kMinEpoch = 946684800;   // 2000-01-01T00:00:00Z
    static constexpr std::int64_t kMaxEpoch = 4102444800;  // 2100-01-01T00:00:00Z
    // A client's UTCDate carries the HTTP round trip and its own scheduling
    // jitter; stepping for sub-second deltas would only inject that noise.
    static constexpr std::chrono::milliseconds kMinStep{1000};
    // How far a client's time may disagree with a *disciplined* host clock
    // before either side says so out loud. The router logs it when it refuses
    // to step (open-astro#289); the Sky-Watcher driver logs it when it
    // decides to point by the host clock instead (open-astro#301); and the
    // five mounts with their own clock (OnStep, Celestron, SynScan, iOptron,
    // ZWO AM) log it through ClientUtcWarning when they resolve the same
    // event the OTHER way, pointing by the client because the write set the
    // mount's clock (open-astro#409). One event, one threshold, shared by
    // seven users through three sites (router, Sky-Watcher, ClientUtcWarning)
    // rather than literals that can drift apart.
    static constexpr std::chrono::milliseconds kClientDisagreementWarn{2000};
    // A client UTCDate offset no longer describes the host when realtime was
    // stepped independently of monotonic time. Shared by mount pointing clocks.
    static bool clock_was_stepped(std::chrono::system_clock::duration system_elapsed,
                                  std::chrono::steady_clock::duration steady_elapsed,
                                  std::chrono::milliseconds tolerance = std::chrono::milliseconds(1000)) {
        const auto system_ms = std::chrono::duration_cast<std::chrono::milliseconds>(system_elapsed);
        const auto steady_ms = std::chrono::duration_cast<std::chrono::milliseconds>(steady_elapsed);
        const auto drift = system_ms - steady_ms;
        return drift > tolerance || drift < -tolerance;
    }

    // A client offset is a pointing fallback only when the host was not
    // already disciplined at the UTCDate write.
    static bool pointing_uses_client_offset(bool offset_survives, bool host_was_synchronized) {
        return offset_survives && !host_was_synchronized;
    }
    // host_booted_from_rtc() re-probes a missing RTC at most this often; a
    // refresh_rtc() that lands sooner returns the cached answer. The server's
    // probe timer (Config::rtc_probe_interval_seconds) must run SLOWER than
    // this, or passes are swallowed and each one costs the process an extra
    // interval with nothing failing (with equal periods a pass that lands
    // even slightly early is swallowed, so the effective period can double);
    // Config derives its default from this constant so the two cannot drift
    // apart (open-astro#406).
    static constexpr std::chrono::seconds kRtcProbeRateLimit{30};

    // CONSTRUCTION CONTRACT (open-astro#406): the default constructor primes
    // the RTC probe, which reads /sys/class/rtc/... and on a bus-attached RTC
    // is an I2C transaction that can sit out the adapter timeout on a wedged
    // bus. Construct a HostClock at startup, never on a request path or per
    // request. Today the only production instance belongs to the only
    // production Router, built by the Server before it listens. Code that
    // must build one elsewhere injects a HasRtcFn that does no I/O.
    // One line: split, gcov counts the line holding only the temporaries' exception cleanup as never run (#2896).
    HostClock() : HostClock(&kernel_is_synchronized, &kernel_set_time, &host_booted_from_rtc, &kernel_write_rtc) {}
    HostClock(
        IsSynchronizedFn is_synchronized, SetTimeFn set_time, HasRtcFn has_rtc = [] { return false; },
        WriteRtcFn write_rtc = [](std::string&, std::string&) { return RtcWrite::NoDevice; })
        : hooks_(std::make_shared<const Hooks>(
              Hooks{std::move(is_synchronized), std::move(set_time), std::move(has_rtc), std::move(write_rtc)})) {
        // open-astro#314: prime the probe here, at construction, so that no
        // request path ever pays for it. Construction is startup, where a
        // wedged I2C bus costs a second that nobody is waiting on (see the
        // construction contract above).
        refresh_rtc();
    }

    /**
     * Replace the three injected syscalls in place (open-astro#399).
     *
     * Test-only seam. It exists so the #289/#292 clock wiring can be driven
     * without touching the machine's clock; nothing in production calls it.
     *
     * Replacing the hooks rather than the whole HostClock is what makes it
     * safe: the object is never destroyed, so a request thread or the
     * server's RTC probe thread that is mid-call cannot be left holding a
     * freed object. The previous seam swapped the Router's unique_ptr, which
     * was a use-after-free guarded only by a comment.
     *
     * The step latches (stepped_, step_failed_) are deliberately left alone:
     * they describe what has happened to the host clock, which swapping the
     * probes does not undo. enabled() likewise carries over.
     */
    void set_hooks(
        IsSynchronizedFn is_synchronized, SetTimeFn set_time, HasRtcFn has_rtc = [] { return false; },
        WriteRtcFn write_rtc = [](std::string&, std::string&) { return RtcWrite::NoDevice; }) {
        auto next = std::make_shared<const Hooks>(
            Hooks{std::move(is_synchronized), std::move(set_time), std::move(has_rtc), std::move(write_rtc)});
        {
            std::lock_guard<std::mutex> lock(mutex_);
            hooks_ = std::move(next);
        }
        // Outside the lock: the new probe may block, and re-running it here
        // means has_rtc() answers from the new hooks rather than keeping the
        // old hooks' cached answer until the next timer tick. Two set_hooks()
        // calls racing each other, or one racing the server's probe thread,
        // can leave rtc_ holding the losing snapshot's answer until the next
        // refresh_rtc(); a test-only seam does not need the generation
        // counter that would close that window.
        refresh_rtc();
    }

    void set_enabled(bool enabled) {
        std::lock_guard<std::mutex> lock(mutex_);
        enabled_ = enabled;
    }
    bool enabled() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return enabled_;
    }

    // True when the kernel's STA_UNSYNC flag is clear (NTP/chrony/PTP have
    // disciplined the clock). Always false on an internet-less SBC. Once a
    // daemon has disciplined the clock, a client's earlier step no longer
    // describes the current value: forget it, so that if discipline is lost
    // again later the state honestly reads "none" and the connect-time
    // warning fires again.
    bool synchronized() const {
        const bool s = hooks()->is_synchronized();
        if (s) {
            std::lock_guard<std::mutex> lock(mutex_);
            stepped_ = false;
        }
        return s;
    }

    // "ntp" (kernel-disciplined), "client" (this process stepped it from a
    // UTCDate write), "rtc" (undisciplined and never stepped, but the kernel
    // loaded the clock from a hardware RTC at boot -- open-astro#292), or
    // "none". The RTC answer is a cached atomic read since open-astro#314,
    // never a bus transaction: the probe runs on the server's timer thread,
    // so this cannot queue behind an I2C RTC. (A stepping step_from_client(),
    // set_from_operator() or mark_stepped() does pay one RTC write, #296.)
    std::string source() const {
        if (synchronized()) {
            return "ntp";
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stepped_) {
                return "client";
            }
        }
        return has_rtc() ? "rtc" : "none";
    }

    // True when the kernel loaded system time from a hardware RTC at boot and
    // that RTC is not obviously dead. This is a statement about where the
    // clock CAME FROM, not about how accurate it is: nothing on an NTP-less
    // host verifies the RTC (it is rewritten only after a client or Sync Time
    // step), so it may still be wrong or drifting.
    // Reporting only -- the stepping decision never looks at it.
    //
    // open-astro#314: a memory read in every case. The underlying probe reads
    // sysfs, which on a bus-attached RTC (DS3231, PCF85063) is a real I2C
    // transaction that can block for the adapter timeout on a wedged bus --
    // about a second. This is called from warn_if_clock_undisciplined() on the
    // ITelescopeV4 connect initiator, which ascom-contract.instructions.md times against the 1 s
    // STANDARD target and which holds the device connection op mutex, and from
    // the description endpoint the web UI polls. Neither may probe.
    bool has_rtc() const { return rtc_.load(std::memory_order_relaxed); }

    /**
     * Re-run the RTC probe and cache the answer. Called once at construction
     * and thereafter only from off the request path: the server's dedicated
     * RTC probe thread (open-astro#314). A step's RTC write only invalidates the
     * settled probe (open-astro#307); that thread re-reads on its next tick.
     *
     * Cheap and safe to call when the answer has already settled: the probe
     * itself short-circuits, and it is rate-limited to once per
     * kRtcProbeRateLimit while no device has been found.
     */
    void refresh_rtc() { rtc_.store(hooks()->has_rtc(), std::memory_order_relaxed); }

    // Kernel truth, evaluated once per process (positively; a miss is re-probed
    // in case the RTC registers late): the /sys/class/rtc device whose hctosys
    // attribute reads 1 is the one the kernel set the clock from at boot, and
    // its since_epoch reading must be after kMinPlausibleEpoch. A battery-less
    // Raspberry Pi 5 RTC hands the kernel 2000-01-01 and must not count.
    static bool host_booted_from_rtc();

    // Forget a settled host_booted_from_rtc() answer and the re-probe rate
    // limit, so the next probe reads the RTC afresh. Called after this process
    // wrote the RTC: a battery-less RTC that handed the kernel 2000-01-01 was
    // settled "implausible" and would otherwise read ClockSource "none" for
    // the life of the process (open-astro#307).
    static void invalidate_rtc_probe();

    // Test seam: read the RTC sysfs tree from `root` instead of
    // /sys/class/rtc ("" restores it).
    static void set_sysfs_root_for_test(const std::string& root);

    // Test seam: open the RTC device node under `root` instead of /dev ("" restores it).
    static void set_rtc_dev_root_for_test(const std::string& root);

    // ioctl(RTC_SET_TIME) with the current UTC system time on the /dev/rtcN
    // whose /sys/class/rtc/rtcN/hctosys reads 1. Throws only what an
    // allocation throws; write_rtc_after_step(), which runs it as the
    // write_rtc hook, catches that and reports Failed.
    static RtcWrite kernel_write_rtc(std::string& device, std::string& error);

    // A sanity floor, not an accuracy check: comfortably after the dead-RTC
    // defaults (1970 and 2000-01-01) and before any real deployment.
    static constexpr std::int64_t kMinPlausibleEpoch = 1577836800;  // 2020-01-01T00:00:00Z

    /**
     * A step was attempted and refused by the kernel (no CAP_SYS_TIME).
     * Latched, because it means no client will ever correct this clock, which
     * a caller cannot infer from enabled() alone.
     */
    bool step_ever_failed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return step_failed_;
    }

    /**
     * The same refusal, observed by a path that sets the clock itself rather
     * than through HostClock. Sync Time no longer needs it (set_from_operator()
     * latches its own failure, open-astro#2479).
     */
    void mark_step_failed() {
        std::lock_guard<std::mutex> lock(mutex_);
        step_failed_ = true;
    }

    bool stepped_by_client() const {
        if (synchronized()) {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        return stepped_;
    }

    /**
     * A client wrote Telescope.UTCDate = `requested` at host time `now`.
     * Step the system clock to it if the policy allows. Never throws.
     */
    Result step_from_client(std::chrono::system_clock::time_point requested,
                            std::chrono::system_clock::time_point now = std::chrono::system_clock::now()) {
        Result r{};
        r.delta = std::chrono::duration_cast<std::chrono::milliseconds>(requested - now);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!enabled_) {
                r.outcome = Outcome::SkippedDisabled;
                return r;
            }
        }
        const auto epoch = std::chrono::duration_cast<std::chrono::seconds>(requested.time_since_epoch()).count();
        if (epoch < kMinEpoch || epoch > kMaxEpoch) {
            r.outcome = Outcome::SkippedOutOfRange;
            return r;
        }
        // One snapshot for the rest of the decision: the synchronized() check
        // and the set_time() that acts on it must come from the same hooks, or
        // a set_hooks() landing between them would step the clock on the
        // strength of a check the new hooks never made.
        const auto snapshot = hooks();
        if (snapshot->is_synchronized()) {
            r.outcome = Outcome::SkippedSynchronized;
            return r;
        }
        if (r.delta < kMinStep && r.delta > -kMinStep) {
            r.outcome = Outcome::SkippedSmall;
            // The client confirmed the host clock to within 1 s.
            mark_trusted("client UTCDate");
            return r;
        }
        std::string error;
        if (!snapshot->set_time(requested, error)) {
            r.outcome = Outcome::Failed;
            r.error = error;
            std::lock_guard<std::mutex> lock(mutex_);
            step_failed_ = true;
            return r;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stepped_ = true;
        }
        r.outcome = Outcome::Stepped;
        write_rtc_after_step(*snapshot, r.delta);
        mark_trusted("client UTCDate");
        return r;
    }

    /**
     * The operator pressed Sync Time (/management/v1/synctime): set the system
     * clock to `requested`, write the RTC and mark the host clock trusted
     * (open-astro#2479). Unlike step_from_client() it skips the synchronized,
     * small-delta and enabled() checks: the operator asked for this time. The
     * caller checks the kMinEpoch..kMaxEpoch window. Returns Stepped or Failed
     * (`error` set); a failure latches step_ever_failed() and trusts nothing.
     * Never throws.
     */
    Result set_from_operator(std::chrono::system_clock::time_point requested,
                             std::chrono::system_clock::time_point now = std::chrono::system_clock::now()) {
        Result r{};
        r.delta = std::chrono::duration_cast<std::chrono::milliseconds>(requested - now);
        const auto snapshot = hooks();
        std::string error;
        if (!snapshot->set_time(requested, error)) {
            r.outcome = Outcome::Failed;
            r.error = error;
            std::lock_guard<std::mutex> lock(mutex_);
            step_failed_ = true;
            return r;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stepped_ = true;
        }
        r.outcome = Outcome::Stepped;
        write_rtc_after_step(*snapshot, r.delta);
        mark_trusted("Sync Time");
        return r;
    }

    /**
     * Something other than HostClock set the system clock through this
     * process. clock_settime does not clear STA_UNSYNC, so without this the
     * readout would keep saying the clock was never set and the connect-time
     * warning would keep firing. Does not mark trust; Sync Time uses
     * set_from_operator() instead (open-astro#2479).
     */
    void mark_stepped() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stepped_ = true;
        }
        // The caller set the clock itself and only calls this on success. It
        // does not know the delta, so the INFO line carries none.
        write_rtc_after_step(*hooks(), std::nullopt);
    }

    static const char* outcome_name(Outcome o) {
        switch (o) {
            case Outcome::Stepped:
                return "stepped";
            case Outcome::SkippedSynchronized:
                return "skipped: host clock is NTP-disciplined";
            case Outcome::SkippedDisabled:
                return "skipped: syncSystemClockFromClients is off";
            case Outcome::SkippedOutOfRange:
                return "skipped: outside the 2000-2100 sanity window";
            case Outcome::SkippedSmall:
                return "skipped: delta below 1 s";
            case Outcome::Failed:
                return "failed";
        }
        return "unknown";
    }

    // Kernel truth: adjtimex() reports STA_UNSYNC until an NTP/PTP daemon has
    // disciplined the clock. On a Pi without internet this stays set forever.
    static bool kernel_is_synchronized() {
        struct timex tx {};
        tx.modes = 0;  // read-only query
        // A failed query cannot tell: treat it as undisciplined so a client can fix it.
        return adjtimex(&tx) >= 0 && (tx.status & STA_UNSYNC) == 0;
    }

    // Never throws. On failure `error` reads "clock_settime failed (requires
    // CAP_SYS_TIME): <strerror text>".
    static bool kernel_set_time(std::chrono::system_clock::time_point tp, std::string& error);

private:
    // open-astro#399: the three injected syscalls live in one immutable
    // snapshot behind a shared_ptr, replaced wholesale by set_hooks().
    //
    // The seam used to work by having Router destroy its HostClock and build a
    // new one. Every host_clock_-> dereference in Router::route() runs on a
    // request thread, and since open-astro#314 the server's RTC probe thread
    // is a second, non-request reader -- so replacing the object frees
    // something another thread may be inside, which is a use-after-free
    // rather than a stale read. Nothing enforced the "call it before
    // Server::start()" rule but a comment on a public method of a shipped
    // header.
    //
    // Replacing the hooks instead means the object is never destroyed and the
    // pointer never changes. A reader copies the shared_ptr under mutex_ (a
    // refcount bump, no allocation) and then calls THROUGH IT with the lock
    // released, so a hook that blocks -- has_rtc() is an I2C transaction on a
    // bus-attached RTC and can cost a second on a wedged bus -- never parks
    // enabled() or source() behind it, and a concurrent set_hooks() cannot
    // free the snapshot the reader is still using.
    struct Hooks {
        IsSynchronizedFn is_synchronized;
        SetTimeFn set_time;
        HasRtcFn has_rtc;
        WriteRtcFn write_rtc;
    };

    // After a successful step: write the system time into the boot RTC, then
    // invalidate the settled probe. Never throws; a failure is logged once.
    void write_rtc_after_step(const Hooks& hooks, std::optional<std::chrono::milliseconds> delta);

    // HostClockTrust::mark_set(); out of line because host_clock_trust.h
    // includes this header.
    static void mark_trusted(const char* why) noexcept;

    std::shared_ptr<const Hooks> hooks() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return hooks_;
    }

    std::shared_ptr<const Hooks> hooks_;  // under mutex_; the pointee is never mutated
    // The probe's answer, so has_rtc() never touches the bus (#314). Atomic
    // rather than under mutex_: source() reads it while step_from_client()
    // may hold the mutex, and that was the reason the probe was outside it.
    std::atomic<bool> rtc_{false};
    mutable std::mutex mutex_;
    bool enabled_ = true;
    mutable bool stepped_ = false;
    bool step_failed_ = false;
    bool rtc_write_warned_ = false;  // under mutex_: the WARN is once until a write succeeds
};

}  // namespace alpacacore::util
