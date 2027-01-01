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

// The Rainbow Astro RST/MC mount (HUBO-i controller) as an ASCOM Telescope (ITelescopeV4). The wire protocol lives in
// rainbowastro_protocol_wrapper.{h,cpp}; this file is the Alpaca layer: connection lifecycle, the polled state frame,
// the getters served from it, the client writes and the motion operations. Protocol evidence and open questions:
// AlpacaCore/external/RainbowAstro/RST-protocol.md. Every protocol behaviour below is per the vendor driver and the
// protocol PDF; lines marked TODO(rainbowastro-hw) are unconfirmed on hardware.

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/device_description.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/host_clock_write_gate.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_policy.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::rainbowastro {

namespace {

constexpr const char* kLogTag = "RainbowAstro";
constexpr const char* kDeviceLabel = "Rainbow Astro mount";
constexpr const char* kDisconnectingText = ": the Rainbow Astro mount is disconnecting";
constexpr const char* kSeedNotPublishedText =
    "Failed to connect to Rainbow Astro mount: the first status frame was not published";

constexpr double kMinSiteElevationMeters = -300.0;
constexpr double kMaxSiteElevationMeters = 10000.0;

// The configured elevation (TelescopeOptions::site_elevation_m) in the setter's range, else NaN (unset). The catalog
// field's range already refuses or drops a bad value; this guards a direct caller.
double configured_site_elevation(const std::optional<double>& metres) {
    return metres && std::isfinite(*metres) && *metres >= kMinSiteElevationMeters && *metres <= kMaxSiteElevationMeters
               ? *metres
               : std::numeric_limits<double>::quiet_NaN();
}

// ── Constants (DESIGN C.1) ──────────────────────────────────────────────────────────────────────────────────────

// The status poll (decision 0010). Start to start on the task clock; a missed tick is skipped, never bunched.
constexpr auto kStatusPollPeriod = std::chrono::milliseconds(1000);
// A frame older than this is stale (served with `stale` set, never refused on age alone, decision 0010 point 6).
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(3000);
static_assert(kSnapshotMaxAge >= 2 * kStatusPollPeriod, "the frame must outlive one missed poll");
// Decision 0009 rule 2(b): the loss bound is the shared util::kLinkStalenessBound, named here (adoption check 23).
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "staleness must undercut the loss bound");
constexpr int kLinkFaultThreshold = 3;
// The poll's read schedule, in ticks: :GA#/:GZ# every 2nd, :CY#/:Ct?#(/:GH#) every 5th, diagnostics every 10th.
constexpr int kAltAzEvery = 2;
constexpr int kSlowEvery = 5;
constexpr int kDiagnosticsEvery = 10;
// An optional read that fails this many times in a row is asked only every kOptionalReadBackoffEvery-th tick.
constexpr int kOptionalReadBackoffAfter = 3;
constexpr int kOptionalReadBackoffEvery = 60;
// The longest the poll yields the I/O lock to one waiting client exchange (#2165 BackgroundIoScope shape).
constexpr auto kPollYieldBound = std::chrono::seconds(1);

// Motion timing (DESIGN C.6).
constexpr auto kSlewStartGrace = std::chrono::seconds(3);  // > the ~1.4 s WiFi tick (C19)
constexpr auto kHomeStartGrace = std::chrono::seconds(3);
constexpr auto kMotionBodyPoll = std::chrono::milliseconds(250);
constexpr auto kPulseGuideSettle = std::chrono::milliseconds(50);
constexpr auto kPulseMeasureBound = 2 * kStatusPollPeriod;
// A pulse's per-axis stop that fails without loss evidence is sent up to this many times in all.
constexpr int kPulseTurnOffTries = 3;
// A GOTO with no start evidence by kSlewStartGrace gets this long more for its position to settle before the driver
// decides it never started (DESIGN H.8).
constexpr auto kStartCheckBound = std::chrono::seconds(5);
// The position moving this far from where it stood at the dispatch is start evidence (the stillness tolerance).
constexpr double kStartMoveToleranceArcsec = util::kStillToleranceArcsec;
// An MME read this long after the driver's own stop verified is still the driver's (B.4).
constexpr auto kExpectedMmeWindow = std::chrono::seconds(2);
// Slewing reads true for this long after AbortSlew even before the stop check reads the mount (decision 0022 rule 2).
constexpr auto kStopHold = std::chrono::seconds(5);
// follow_dec_jog_locked(): the reported RA jumps by 12 h when the Dec axis passes a pole, so half of that tells.
constexpr double kPoleCrossingRaHours = 6.0;
// Nearer to a pole than this, a pointing model may spread the RA jump over several readings of a slow Dec jog.
constexpr double kClearOfPoleDegrees = 89.0;
// The Dec axis may still slow down through the pole after its jog's stop went out: it is watched this much longer.
constexpr auto kDecJogRunOut = std::chrono::seconds(5);

// The vendor's 1x (RST-protocol.md section 6). TODO(rainbowastro-hw): confirm the presets are 15.000"/s and not
// 15.041"/s per 1x on a bare mount.
constexpr double kSiderealDegPerSec = 15.0 / 3600.0;
// ASCOM's sidereal rate (15.0411"/s), which clients commonly use for "1x": the guide rate's argument bound accepts
// 1.0x in either unit, and set_shared_guide_rate() rounds it to the vendor's 0.1x steps and clamps it to 1.0x.
constexpr double kAscomSiderealDegPerSec = 15.0411 / 3600.0;  // the value the Celestron and SynScan drivers use
constexpr double kGuideRateMinX = 0.1;
constexpr double kGuideRateMaxX = 1.0;
constexpr double kMoveAxisMinX = 0.1;
constexpr int kPresetMaxX = 9999;
constexpr double kMoveAxisProtocolMaxDegPerSec = kPresetMaxX * kSiderealDegPerSec;  // the gate's argument bound
// One GuideRate pair is one rate on this mount: the two values may differ by this much (x sidereal).
constexpr double kGuideRatePairToleranceX = 0.05;
// A guide preset read back within this of the value written is the value written (:Cu0= carries one decimal).
constexpr double kGuidePresetToleranceX = 0.05;
// 10x the :Ck 0.001 degree resolution.
constexpr double kSyncConfirmToleranceArcsec = 36.0;
// :St/:Sg carry whole arcseconds.
constexpr double kSiteConfirmToleranceDegrees = 1.0 / 3600.0 + 1e-9;
constexpr auto kClockConfirmTolerance = std::chrono::seconds(2);
// :CU0#-:CU3# at connect: each asked up to this many times.
constexpr int kPresetReadTries = 2;

// The argument ranges, orders and texts of the telescope command gate (#2258) for this mount.
util::TelescopeCommandLimits make_command_limits() {
    util::TelescopeCommandLimits limits;
    limits.pulse_guide_max_ms = alpacacore::kDefaultMaxPulseGuideMs;
    limits.pulse_guide_order = util::ParkedFaultOrder::ParkedFirst;
    limits.move_axis_axes = 2;
    limits.move_axis_max_rate = kMoveAxisProtocolMaxDegPerSec;
    limits.move_axis_stop_epsilon = 1e-9;
    limits.move_axis_order = util::ParkedFaultOrder::ParkedFirst;
    // A MoveAxis stop goes out on a faulted link: the driver tries it and checks the fault afterwards.
    limits.stop_checks_fault = false;
    limits.slew_order = util::ParkedFaultOrder::ParkedFirst;
    // A hair of slack under and over the range, so 0.1x and 1.0x computed by a client in another order pass; the top
    // is 1.0x ASCOM sidereal, the larger of the two units (a client's 1.0x goes out as :Cu0=1.0#).
    limits.guide_rate_ra_min = kGuideRateMinX * kSiderealDegPerSec * (1.0 - 1e-9);
    limits.guide_rate_ra_max = kGuideRateMaxX * kAscomSiderealDegPerSec * (1.0 + 1e-9);
    limits.guide_rate_dec_min = limits.guide_rate_ra_min;
    limits.guide_rate_dec_max = limits.guide_rate_ra_max;
    limits.tracking_rate_max = 2;
    limits.alt_az_azimuth_360 = true;
    limits.alt_az_order = util::ParkedFaultOrder::ParkedFirst;
    limits.alt_az_site_first = false;
    limits.sync_order = util::ParkedFaultOrder::ParkedFirst;
    limits.texts.tracking_rate = "TrackingRate must be 0 (sidereal), 1 (lunar) or 2 (solar)";
    limits.texts.move_axis_axis = "MoveAxis axis must be 0 or 1";
    limits.texts.guide_rate_range = "GuideRate must be from 0.1x to 1.0x sidereal (0.000417 to 0.00418 deg/s)";
    return limits;
}

const util::TelescopeCommandLimits kCommandLimits = make_command_limits();

// ── Model table ─────────────────────────────────────────────────────────────────────────────────────────────────

struct ModelRow {
    Model model;
    std::string_view name;
    bool rst_series;  // home sensor: CanFindHome true, :GH#/:CT# polled
};

constexpr std::array<ModelRow, 13> kModels{{
    {Model::Rst135, "RST-135", true},
    {Model::Rst135E, "RST-135E", true},
    {Model::Rst150H, "RST-150H", true},
    {Model::Rst300, "RST-300", true},
    {Model::Rst400, "RST-400", true},
    {Model::Rst1500, "RST-1500", true},
    {Model::Rst2000F, "RST-2000F", true},
    {Model::Mc700GeII, "MC700GEII", true},
    {Model::Mc200Ge, "MC200GE", false},
    {Model::Mc300Ge, "MC300GE", false},
    {Model::Mc500Ge, "MC500GE", false},
    {Model::Mc700Ge, "MC700GE", false},
    {Model::Mc1300Ge, "MC1300GE", false},
}};

// Model is an enum class: every value has its row.
const ModelRow& model_row(Model model) {
    return *std::find_if(kModels.begin(), kModels.end(), [model](const ModelRow& row) { return row.model == model; });
}

// ── Snapshot frame (DESIGN C.2) ─────────────────────────────────────────────────────────────────────────────────

struct PolledFrame {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
    double altitude_degrees = 0.0;
    double azimuth_degrees = 0.0;
    bool alt_az_known = false;
    bool mount_slewing = false;                 // :CL#: a GoTo or park in progress
    std::uint64_t cl_seq = 0;                   // the wire sequence of that :CL# reply
    bool tracking = false;                      // :AT#
    std::optional<TrackingRateCode> rate_code;  // :Ct?#
    std::optional<AxisAngles> axis_angles;      // :CY#
    std::optional<HomeEnd> home_result;         // :GH# (RST series)
    std::uint64_t sample_seq = 0;
};

// ── Motion bookkeeping shapes ───────────────────────────────────────────────────────────────────────────────────

/// The four speed presets as the driver holds them (DESIGN A.6). Driver state under mutex_.
struct RateRegister {
    std::array<double, 4> baseline{};                // x sidereal, read at connect (CU0 D.D, CU1-3 integer)
    std::array<bool, 4> known{};                     // baseline read
    std::array<std::optional<double>, 4> written{};  // the value the driver wrote over the baseline, until restored
    std::array<std::uint8_t, 4> users{};             // MotionOwner axis bits driving through the slot
    std::optional<RateSlot> selected;                // the last slot selected on the wire this session

    void release_axes(std::uint8_t axes) {
        for (auto& user : users) {
            user = static_cast<std::uint8_t>(user & ~axes);
        }
    }
    void clear_session() {
        users.fill(0);
        selected.reset();
    }
};

/// GOTO, Park and FindHome share one motion slot and one kept error (DESIGN C.7).
enum class MotionFamily : std::uint8_t { Goto, Park, Home };

/// The Dec axis of a MoveAxis as the position reads show it (follow_dec_jog_locked(), #3986).
struct DecJogWatch {
    double ra_hours = 0.0;                        // the RA that goes with `past_pole`
    bool past_pole = false;                       // the pier side of the last reading
    util::MotionTime seen_at;                     // that reading
    std::optional<util::MotionTime> quiet_since;  // the first reading after the jog's stop
};

struct KeptMotionError {
    MotionFamily family = MotionFamily::Goto;
    std::string text;
};

/// The end of the GOTO, Park or FindHome the driver started, from the mount's own MM/CH frames and CL samples read
/// after its dispatch (the wire sequence decides "after").
struct GotoWatch {
    util::MotionClaim claim;
    MotionFamily family = MotionFamily::Goto;
    util::MountPosition target{};  // RA/Dec; an Alt/Az GOTO maps azimuth/15 into ra_hours and altitude into dec
    bool alt_az = false;
    std::uint64_t dispatch_seq = 0;  // the :MS#/:MA#/:Ch# write; 0 until it went out
    bool cl_seen = false;            // a CL1 read after the dispatch
    bool cl_ended = false;           // a CL0 read after that CL1
    bool moved = false;              // the mount was seen moving (this motion, or one it superseded)
    std::optional<GotoEnd> goto_end;
    std::optional<HomeEnd> home_end;
};

/// One GOTO, Park or FindHome as its initiator planned it and its body runs it (DESIGN C.6).
struct MotionPlan {
    MotionFamily family = MotionFamily::Goto;
    std::string who;
    bool alt_az = false;
    double first = 0.0;            // RA hours, or altitude degrees for an Alt/Az GOTO or Park
    double second = 0.0;           // Dec degrees, or azimuth degrees
    util::MountPosition target{};  // as GotoWatch::target
    bool pre_stop = false;         // Park over a running GOTO: a verified :Q# first, in the body
    bool tracking_at_dispatch = false;
    std::optional<util::MountPosition> start;  // the stationary position before the dispatch (start evidence)
    std::optional<HomeEnd> home_before;        // :GH# before :Ch#
    std::chrono::nanoseconds budget{};
    util::HoldWindow deadline;  // armed at the dispatch
    util::MotionTime dispatched_at{};
};

std::string format_firmware(int firmware) {
    std::array<char, 16> text{};
    std::snprintf(text.data(), text.size(), "%06d", firmware);
    return text.data();
}

std::string format_position(double ra_hours, double dec_degrees) {
    std::array<char, 64> text{};
    std::snprintf(text.data(), text.size(), "RA %.4f h, Dec %+.4f deg", ra_hours, dec_degrees);
    return text.data();
}

std::string format_utc(std::chrono::system_clock::time_point utc) {
    const auto day = std::chrono::floor<std::chrono::days>(utc);
    const std::chrono::year_month_day ymd{day};
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(utc - day).count();
    std::array<char, 40> text{};
    std::snprintf(text.data(), text.size(), "%04d-%02u-%02uT%02lld:%02lld:%02lldZ", static_cast<int>(ymd.year()),
                  static_cast<unsigned>(ymd.month()), static_cast<unsigned>(ymd.day()),
                  static_cast<long long>(seconds / 3600), static_cast<long long>((seconds / 60) % 60),
                  static_cast<long long>(seconds % 60));
    return text.data();
}

// The wrapper sets a detail on every failed exchange; the status is the fallback for one that has none.
template <typename T>
std::string reply_reason(const Reply<T>& reply) {
    return reply.detail.empty() ? "exchange status " + std::to_string(static_cast<int>(reply.status)) : reply.detail;
}

bool is_loss(ExchangeStatus status) { return status == ExchangeStatus::LinkLost || status == ExchangeStatus::NotOpen; }

/// :Ct?# to ASCOM DriveRates: CT0 sidereal (0), CT2 lunar (1), CT1 solar (2); CT3 (user) has none.
std::optional<int> drive_rate_of(TrackingRateCode code) {
    if (code == TrackingRateCode::Sidereal) {
        return 0;
    }
    if (code == TrackingRateCode::Lunar) {
        return 1;
    }
    if (code == TrackingRateCode::Solar) {
        return 2;
    }
    return std::nullopt;  // CT3, the mount's user rate
}

TrackingRateCode code_of_drive_rate(int rate) {
    switch (rate) {
        case 1:
            return TrackingRateCode::Lunar;
        case 2:
            return TrackingRateCode::Solar;
        default:
            return TrackingRateCode::Sidereal;
    }
}

/// The mount's local calendar date and time of day for `utc` at an east-positive whole-hour offset.
struct LocalClockFields {
    int year = 0;
    int month = 0;
    int day = 0;
    int seconds_of_day = 0;
};

LocalClockFields local_clock_fields(std::chrono::system_clock::time_point utc, int east_hours) {
    const auto local = utc + std::chrono::hours(east_hours);
    const auto day = std::chrono::floor<std::chrono::days>(local);
    const std::chrono::year_month_day ymd{day};
    LocalClockFields fields;
    fields.year = static_cast<int>(ymd.year());
    fields.month = static_cast<int>(static_cast<unsigned>(ymd.month()));
    fields.day = static_cast<int>(static_cast<unsigned>(ymd.day()));
    fields.seconds_of_day = static_cast<int>(std::chrono::duration_cast<std::chrono::seconds>(local - day).count());
    return fields;
}

class RainbowAstroTelescopeDriver final : public TelescopeDriver, protected AsyncConnectable {
    // Decision 0016: getters never wait on device I/O. Locks, in this order (DESIGN A.5):
    //   MoveAxisCap start locks -> transition_mutex_ -> initiator_mutex_ | clock_write_mutex_ (never both)
    //   -> io_mutex_ (the per-link I/O lock) -> mutex_ (the state lock) -> leaves
    // Leaves: firmware_mutex_, the test hooks' own (util::TestHook), io_turn_mutex_, the wrapper's mailbox/info mutexes
    // and loss latch, the PolledState mutexes and the AsyncOperation slot mutexes. Every exchange goes through Wire,
    // which needs the I/O lock and drops mutex_ for the call (util::LockGate::exchange), so the wrapper's link mutex
    // never nests with mutex_. The wrapper never calls into the driver: unsolicited frames wait in its mailbox
    // (take_events()).
    //
    // Decision 0010: the polled getters and DeviceState read polled_ (util::PolledState). Its probe samples the mount
    // every second under the I/O lock and publishes the frame itself under mutex_. A getter takes mutex_ alone
    // (StateLock::Mode::State) and never reaches the wire.

public:
    using StateLock = util::StateLock;

    RainbowAstroTelescopeDriver(int device_number, ConnectionInfo info,
                                util::ConnectionResolver<ConnectionInfo> resolver, const TelescopeOptions& options,
                                util::TaskClock& clock)
        : AsyncConnectable(kLogTag),
          clock_(clock),
          device_number_(device_number),
          options_(options),
          info_(std::move(info)),
          resolver_(std::move(resolver)),
          wire_(std::make_unique<RainbowAstroProtocolWrapper>()),
          park_altitude_degrees_(options.park_altitude_degrees),
          park_azimuth_degrees_(options.park_azimuth_degrees),
          site_elevation_m_(configured_site_elevation(options.site_elevation_m)) {
        wire_->set_task_clock(clock_);
        endpoint_text_ = configured_endpoint_text();
        seams_.status_poll_spawn.bind(polled_);
        seams_.motion_spawn.bind(motion_slot_);
        seams_.pulse_ra_spawn.bind(pulse_slot_[0]);
        seams_.pulse_dec_spawn.bind(pulse_slot_[1]);
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.stop_verify_spawn.bind(stop_slot_);
        seams_.clock_resync_spawn.bind(resync_slot_);
    }

    ~RainbowAstroTelescopeDriver() override {
        // The connection task first: it may be inside set_connected(), whose Disconnect order sends every owed pulse
        // turn-off and MoveAxis stop while the link is up, before any slot below is cancelled (DESIGN A.3).
        shutdown_connection();
        stop_status_poller();
        motion_slot_.cancel_all_and_join();
        pulse_slot_[0].cancel_all_and_join();
        pulse_slot_[1].cancel_all_and_join();
        resync_slot_.cancel_all_and_join();
        move_axis_cap_.cancel_all();
        move_axis_cap_.join();
        stop_slot_.cancel_all_and_join();
        if (connected_.load()) {
            try {
                // Qualified: no virtual dispatch from a destructor (bugprone-virtual-call-in-destructor).
                RainbowAstroTelescopeDriver::set_connected(false);
            } catch (...) {  // NOLINT(bugprone-empty-catch): a destructor must not throw; the wrapper closes below
            }
        }
    }

    RainbowAstroTelescopeDriver(const RainbowAstroTelescopeDriver&) = delete;
    RainbowAstroTelescopeDriver& operator=(const RainbowAstroTelescopeDriver&) = delete;

    ALPACA_ASYNC_CONNECT_FORWARDERS()
    ALPACA_EXPOSE_CONNECT_ERROR()

private:
    // Every exchange with the mount goes through this gate. The caller holds the I/O lock; the gate gives up mutex_
    // for the call and takes it back after (also when the call throws). A caller without the I/O lock is a defect:
    // it throws DriverException instead of reaching the wire.
    class Wire {
    public:
        explicit Wire(const RainbowAstroTelescopeDriver& driver) : driver_(driver) {}

        template <typename F>
        decltype(auto) call(F&& f) const {
            const util::LockGate& gate = driver_.lock_gate_;
            if (!gate.holds_io()) {
                throw AlpacaException("Rainbow Astro: a mount exchange without the I/O lock",
                                      AlpacaError::DriverException);
            }
            return gate.exchange([&]() -> decltype(auto) { return f(*driver_.wire_); });
        }

    private:
        const RainbowAstroTelescopeDriver& driver_;
    };

    // A multi-line exchange lambda is written wire().call(...), not through a local Wire: gcov counts the lambda's
    // first line only by code of the enclosing statement on it, and the wire() call is that code.
    Wire wire() const { return Wire(*this); }

    // A client command's I/O lock (StateLock::Mode::Io), taken with priority over the status poll: while it waits,
    // the poll gives up the lock between its exchanges (at most kPollYieldBound), so a client command waits behind
    // at most one poll exchange (#2165). `stop` also asks the non-motion writers to yield between their exchanges
    // (AbortSlew, DESIGN C.6).
    class ClientIo {
    public:
        explicit ClientIo(const RainbowAstroTelescopeDriver& driver, bool stop = false) : driver_(driver), stop_(stop) {
            take();
        }
        ClientIo(const ClientIo&) = delete;
        ClientIo& operator=(const ClientIo&) = delete;

        void lock() { take(); }
        void unlock() {
            if (lock_) {
                lock_->unlock();
            }
        }

        // Counted in client_io_waiting_ (and stop_waiting_ for a stop) while take() waits; uncounted, with the turn
        // signalled, however the wait ends.
        class Waiting {
        public:
            Waiting(const RainbowAstroTelescopeDriver& driver, bool stop) : driver_(driver), stop_(stop) {
                if (stop_) {
                    driver_.stop_waiting_.fetch_add(1);  // first: who sees the client count sees the stop too
                }
                driver_.client_io_waiting_.fetch_add(1);
            }
            ~Waiting() {
                driver_.client_io_waiting_.fetch_sub(1);
                if (stop_) {
                    driver_.stop_waiting_.fetch_sub(1);
                }
                const std::lock_guard<std::mutex> turn(driver_.io_turn_mutex_);
                driver_.io_turn_cv_.notify_all();
            }
            Waiting(const Waiting&) = delete;
            Waiting& operator=(const Waiting&) = delete;

        private:
            const RainbowAstroTelescopeDriver& driver_;
            bool stop_;
        };

    private:
        void take() {
            const Waiting waiting(driver_, stop_);
            if (lock_) {
                lock_->lock();
            } else {
                lock_.emplace(driver_.lock_gate_);
            }
        }

        const RainbowAstroTelescopeDriver& driver_;
        bool stop_;
        std::optional<StateLock> lock_;
    };

    // The checks object of the telescope command gate (telescope_command_gate.h). Called with mutex_ held.
    struct GateChecks {
        const RainbowAstroTelescopeDriver& driver;
        const char* who;

        void check_connected() const { driver.check_connected(); }
        void check_not_parked(bool stop) const {
            if (stop) {
                return;
            }
            if (driver.at_park_ || driver.parking_) {
                throw AlpacaException(std::string(who) + " is not allowed while the mount is parked",
                                      AlpacaError::InvalidWhileParked);
            }
        }
        void check_no_fault() const { driver.refuse_while_faulted_locked(who); }
        void require_tracking() const {
            if (!driver.served_frame_locked().tracking) {
                throw AlpacaException(std::string(who) + " is not allowed while Tracking is false",
                                      AlpacaError::InvalidOperation);
            }
        }
        void check_sidereal_rate() const {
            const auto code = driver.served_frame_locked().rate_code;
            if (!code || *code != TrackingRateCode::Sidereal) {
                throw AlpacaException(std::string(who) + " needs TrackingRate sidereal", AlpacaError::InvalidOperation);
            }
        }
        void check_site() const {
            if (!driver.site_) {
                throw AlpacaException(std::string(who) + " needs the site, which the mount did not report",
                                      AlpacaError::InvalidOperation);
            }
        }
        void check_not_tracking() const {
            if (driver.served_frame_locked().tracking) {
                throw AlpacaException(std::string(who) + " is not allowed while Tracking is true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };

    struct SlewGateChecks : GateChecks {
        void check_tracking() const { require_tracking(); }
    };

    // A PulseGuide's (#3909). While a motion of this driver runs, a pulse included, or the Tracking a MoveAxis dropped
    // is still to be put back, the frame does not say that the client turned Tracking off.
    struct PulseGateChecks : GateChecks {
        void check_tracking() const {
            if (driver.motion_owner_.slew_running() || driver.goto_watch_ || driver.jog_[0] || driver.jog_[1] ||
                driver.pulse_turn_off_owed_[0] || driver.pulse_turn_off_owed_[1] ||
                driver.tracking_before_move_.value_or(false)) {
                return;
            }
            require_tracking();
        }
    };

    GateChecks gate(const char* who) const { return GateChecks{*this, who}; }

public:
    // ── Identity (no I/O) ──────────────────────────────────────────────────────────────────────────────────────

    int get_device_number() const override { return device_number_; }

    // Brand and model only (ascom-contract "Name is brand and model").
    std::string get_name() const override {
        return util::branded_name("Rainbow Astro", util::without_qualifiers(model_row(options_.model).name));
    }

    DeviceType get_device_type() const override { return DeviceType::Telescope; }

    // The endpoint the last connect published, or the configured one before that; no I/O. The firmware does not fit in
    // a Description: get_device_firmware() has it.
    std::string get_description() const override {
        const std::lock_guard<std::mutex> lock(firmware_mutex_);
        return util::describe_device("Rainbow Astro " + std::string(model_row(options_.model).name) + " mount",
                                     {" over " + endpoint_text_});
    }

    std::string get_driver_info() const override { return "AlpacaCore Rainbow Astro RST/MC mount driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // The :AV# firmware (yymmdd) of the last connect; nullopt before the first one. Leaf mutex only.
    std::optional<std::string> get_device_firmware() const override {
        const std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_text_.empty()) {
            return std::nullopt;
        }
        return firmware_text_;
    }

    int get_interface_version() const override { return 4; }

    // Lock-free (decision 0016): a lost link reads false before on_lost() runs on the poll thread.
    bool get_connected() const override { return published_connected_.load() && link_alive(); }

    std::string get_link_fault() const override {
        if (!published_connected_.load() && !connected_.load()) {
            return {};
        }
        if (!link_alive()) {
            return "Link to the mount lost (" + loss_reason() + "); reconnect";
        }
        const std::string fault = polled_.fault();
        return fault.empty() ? std::string{} : "Mount not answering (" + fault + ")";
    }

    // ── Actions ────────────────────────────────────────────────────────────────────────────────────────────────

    std::vector<std::string> get_supported_actions() const override {
        if (!get_connected()) {
            return {};  // listed while connected, like every telescope action
        }
        return {std::string(util::kFindHomeSensorSearchAction), std::string(util::kMotionSafetyAction)};
    }

    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;
        if (util::is_findhome_sensor_search_action(action_name)) {
            check_connected_lock_free();
            // The RST series (and the MC700GEII) searches its home switches with :Ch#; the other MC models have no
            // home sensor and CanFindHome is false. TODO(rainbowastro-hw): confirm :Ch# is a sensor search on a
            // bare RST mount (RST-protocol.md section 9).
            const auto& row = model_row(options_.model);
            if (row.rst_series) {
                return util::format_findhome_sensor_search(true, util::kFindHomeSwitchSearch, row.name);
            }
            return util::format_findhome_sensor_search(false, util::kFindHomeNotSupported, row.name);
        }
        if (util::is_motion_safety_action(action_name)) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            // No Command* pass-through (raw motion filtered: true). SideOfPier is mechanical while past_pole_locked()
            // answers from the :CY# axis angle less :CG3#, else ha_model (its hour-angle prediction, or unknown):
            // read from the held frame, no I/O. The driver enforces no altitude or meridian limit of its own (the
            // mount's own limits apply).
            return util::format_motion_safety(
                true, pier_side_mechanical_locked() ? util::PierSideSource::Mechanical : util::PierSideSource::HaModel,
                false);
        }
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }

    bool can_action(std::string_view action_name) const override {
        return get_connected() &&
               (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name));
    }

    // ── Connection (DESIGN C.8) ────────────────────────────────────────────────────────────────────────────────

    // The whole call runs under transition_mutex_, which no getter takes. Every exchange goes through Wire with
    // mutex_ released; the I/O lock is held from the first state write to the end, except where a step below lets
    // go of every driver lock to join a slot (decision 0006 rule 4). A getter meanwhile reads NotConnected.
    void set_connected(bool connected) override {
        // open-astro#2419: declared before the transition lock, so it runs after the lock is released: a host clock
        // change on_host_clock_changed() could not act on while this call held the lock is acted on here.
        struct DrainPendingClockResync {
            RainbowAstroTelescopeDriver& self;
            ~DrainPendingClockResync() { self.drain_pending_clock_resync(); }
        } drain_pending_clock_resync_on_exit{*this};
        const std::lock_guard<std::mutex> transition(transition_mutex_);
        // A Connected=true against a lost or stale link reconnects, not returns as already connected (decision 0009
        // point 4): the old session is torn down first, with the relink roster noted if on_lost() has not run.
        if (connected && connected_.load() && !link_alive()) {
            tear_down_lost_session();
        }
        // A Disconnect waits behind one exchange of the poll or of a writer, not the rest of its reads, as AbortSlew
        // does: a MoveAxis may be running (#3904).
        std::optional<ClientIo::Waiting> waiting;
        if (!connected) waiting.emplace(*this, /*stop=*/true);
        StateLock lock(lock_gate_);
        waiting.reset();
        // Base gates BEFORE the idempotency check: a sync disconnect during an in-flight connect looks idempotent and
        // would be dropped without the record; a connect honours a newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        if (connected == connected_.load()) {
            return;  // a redundant Connected=true on a live link: no re-probe, motion bookkeeping untouched
        }
        if (connected) {
            connect_locked(lock);
        } else {
            disconnect_locked(lock);
        }
    }

private:
    void connect_locked(StateLock& lock) {
        loss_noted_ = false;
        host_clock_gate_.drop_owed();  // the connect decides on the mount clock itself
        host_clock_gate_.begin_connect();
        clear_session_state_locked();
        polled_.reset();
        // An auto-detected mount resolves its endpoint here, not in the factory (#659). The scan and the open run
        // with mutex_ released and the I/O lock held. info_ and info_resolved_ are touched only under
        // transition_mutex_, which this call holds.
        wire().call([this](RainbowAstroProtocolWrapper& protocol) {
            util::connect_resolved(
                info_, info_resolved_, resolver_,
                [this, &protocol](const ConnectionInfo& info) { open_endpoint(protocol, info); }, kLogTag);
        });
        connected_ = true;  // a session is open; clients read NotConnected until published_connected_
        if (const auto lost_at = link_lost_stamp_.consume()) {
            const auto outage = std::chrono::duration_cast<std::chrono::seconds>(clock_.now() - *lost_at).count();
            ALPACA_LOG_INFO(kLogTag, "Reconnecting " + std::to_string(outage) + " s after the link was lost");
        }
        try {
            finish_connect_locked(lock);
        } catch (...) {
            abandon_connect_locked(lock);
            throw;
        }
    }

    // try_connect for util::connect_resolved(): throws on failure, StaleEndpoint when the endpoint is gone or answered
    // nothing like a Rainbow mount (B.10), so a resolved endpoint falls through to a fresh scan.
    void open_endpoint(RainbowAstroProtocolWrapper& protocol, const ConnectionInfo& info) {
        if (protocol.connect(info, connect_cancel())) {
            return;
        }
        if (const std::string cancelled = connect_cancel_message(kDeviceLabel); !cancelled.empty()) {
            throw AlpacaException(cancelled);
        }
        const std::string text = "Failed to connect to Rainbow Astro mount: " + protocol.last_connect_error();
        if (info.type == ConnectionType::Serial && util::serial_endpoint_stale(info.port_path)) {
            // connect_resolved() marks even a sibling placeholder (a port another Rainbow Astro entry held during
            // the scan, never probed) resolved before the link claim refuses it. Once refused, that port must not
            // bypass the scan and the index selection on a later connect (decision 0029 rule 3). A fixed endpoint
            // (no resolver) never reads the flag.
            info_resolved_ = false;
            throw util::StaleEndpoint(text);
        }
        if (protocol.last_connect_failure_is_stale()) {
            throw util::StaleEndpoint(text);
        }
        throw AlpacaException(text);
    }

    // Everything after the open (DESIGN C.8 step 4). A throw is caught by connect_locked(), which closes the link.
    void finish_connect_locked(StateLock& lock) {
        // a. A link lost while the driver moved the mount owes a stop before anything else (decision 0009 rule 4), and
        // so does a stop that no check verified before the session ended (#4029).
        if (relink_stop_.stop_owed()) {
            run_relink_stop_locked();
            relink_stop_.stop_sent();
        }
        // b. A preset the driver wrote over is put back before the presets are read, so a modified preset is never
        // read back as a baseline (A.6).
        if (!restore_written_presets_locked()) {
            throw AlpacaException(
                "Failed to connect to Rainbow Astro mount: could not restore a speed preset the driver changed before "
                "the link was lost");
        }
        // c. The speed presets.
        read_presets_locked();
        // d. Site, the Dec-axis offset for SideOfPier, the mount clock.
        read_site_locked();
        read_dec_axis_offset_locked();
        read_mount_clock_locked();
        // e. The first frame, then the poll, started with no driver lock held (decision 0006 rule 4). Its first
        // probe is this seed, so start() sends nothing and the first tick is one period away.
        seed_frame_locked(lock);
        lock.unlock();
        const bool started = start_status_poller();
        lock.lock();
        if (!started) {
            throw AlpacaException("Failed to connect to Rainbow Astro mount: the status poll did not start");
        }
        if (const std::string cancelled = connect_cancel_message(kDeviceLabel); !cancelled.empty()) {
            throw AlpacaException(cancelled);
        }
        // f. Publish.
        const std::string firmware = format_firmware(wire_->firmware());
        const std::string endpoint = endpoint_description(info_.type, wire_->endpoint_text());
        {
            const std::lock_guard<std::mutex> fw(firmware_mutex_);
            firmware_text_ = firmware;
            endpoint_text_ = endpoint;
        }
        if (rates_.known[3]) {
            axis_rate_range_ =
                std::make_pair(kMoveAxisMinX * kSiderealDegPerSec, rates_.baseline[3] * kSiderealDegPerSec);
        }
        {
            std::array<char, 96> park{};
            std::snprintf(park.data(), park.size(), "Park position: altitude %.2f deg, azimuth %.2f deg",
                          park_altitude_degrees_, park_azimuth_degrees_);
            ALPACA_LOG_DEBUG(kLogTag, park.data());
        }
        published_connected_ = true;
        ALPACA_LOG_INFO(kLogTag, "Connected to Rainbow Astro " + std::string(model_row(options_.model).name) +
                                     " (firmware " + firmware + ") on " + endpoint);
    }

    // A connect that cannot finish is undone as a Disconnect is, without the pulse turn-offs and preset restores of a
    // clean one: Connected false and the session state cleared under mutex_ before the close (decision 0016 item 4).
    // Nothing here fails short of an allocation or lock error, which then reaches the client in place of the
    // connect's own exception (the wrapper's destructor still closes the link).
    void abandon_connect_locked(StateLock& lock) {
        published_connected_ = false;
        connected_ = false;
        cancel_session_work_locked();
        clear_session_state_locked();
        lock.unlock();
        join_all_slots();
        lock.lock();
        polled_.reset();
        wire().call([](RainbowAstroProtocolWrapper& protocol) { protocol.disconnect(); });
    }

    // Disconnect (DESIGN C.8): idempotent, safe on a lost link. It stops each axis a MoveAxis (#3904) or a pulse still
    // moves; a GOTO, Park or FindHome the client left running goes on.
    void disconnect_locked(StateLock& lock) {
        const bool link_up = wire_->link_alive() && !polled_.link_lost();
        if (!link_up) {
            note_link_lost_locked(loss_reason());  // the relink roster, if on_lost() has not run
        }
        const AxisStops stops = axis_stops_locked();
        for (int axis = 0; axis < 2; ++axis) {
            // #4029: the time limit's stop is not verified, so the mount can ignore the one below too.
            if (limit_stop_unverified_locked(axis)) relink_stop_.owe();
        }
        published_connected_ = false;
        connected_ = false;
        cancel_session_work_locked();
        clear_session_state_locked();
        polled_.reset();
        if (link_up) {
            stop_axes_before_close_locked(lock, stops);
            wire_->interrupt();  // a body still running meets Cancelled, never a silent mount's full timeout
        }
        lock.unlock();
        join_all_slots();
        lock.lock();
        polled_.reset();  // a loss latched by a tick that was in flight belongs to the closed session
        const Wire w = wire();
        if (link_up && wire_->link_alive()) {
            w.call([](RainbowAstroProtocolWrapper& protocol) { protocol.clear_interrupt(); });
            // After the stops: a write to the selected preset retimes an axis that still moves. With a stop owed the
            // next Connect stops the mount, then restores; a failed restore stays owed to it too.
            if (!relink_stop_.stop_owed()) (void)restore_written_presets_locked();
        }
        host_clock_gate_.drop_owed();
        w.call([](RainbowAstroProtocolWrapper& protocol) { protocol.disconnect(); });
        ALPACA_LOG_INFO(kLogTag, "Disconnected from Rainbow Astro mount");
    }

    // A Connect over a lost or stale link: the old session ends as a Disconnect on a lost link does. Called under
    // transition_mutex_ alone.
    void tear_down_lost_session() {
        ALPACA_LOG_WARN(kLogTag, "Connect requested on a lost link; reconnecting");
        {
            StateLock lock(lock_gate_);
            note_link_lost_locked(loss_reason());  // a jog or a pulse owes its stop to the Connect that follows
            published_connected_ = false;
            connected_ = false;
            cancel_session_work_locked();
            clear_session_state_locked();
        }
        join_all_slots();
        polled_.reset();
        StateLock lock(lock_gate_);
        wire().call([](RainbowAstroProtocolWrapper& protocol) { protocol.disconnect(); });
    }

    /// What a Disconnect stops and puts back, read before the session state is cleared.
    struct AxisStops {
        std::array<bool, 2> axes{};  // a MoveAxis, or a pulse that owes its turn-off
        bool tracking = false;       // the Tracking the stops must leave
        std::string fault;           // the poll's fault: the mount was not answering
    };

    AxisStops axis_stops_locked() const {
        return {{jog_[0] || pulse_turn_off_owed_[0], jog_[1] || pulse_turn_off_owed_[1]},
                tracking_before_stop_locked(),
                polled_.fault()};
    }

    // #3904: nothing is left to end a MoveAxis or a pulse once the link closes, so each axis gets its own stop first
    // (DESIGN C.8 Disconnect step 2), never the :Q# that would end a GOTO. Under the I/O lock. The stops have no
    // reply: the :AT# behind them tells whether the mount still answers, and Tracking goes back to what it was. A stop
    // that did not go out, or went to a mount that does not answer, is owed to the next Connect as a relink stop. A
    // silent mount costs at most the one :AT# timeout.
    void stop_axes_before_close_locked(StateLock& lock, const AxisStops& stops) {
        if (!stops.axes[0] && !stops.axes[1]) {
            return;
        }
        lock.unlock();
        seams_.motion("disconnect_before_axis_stop");
        lock.lock();
        const Wire w = wire();
        std::string error = stops.fault;
        for (int axis = 0; axis < 2; ++axis) {
            if (!stops.axes[static_cast<std::size_t>(axis)]) {
                continue;
            }
            const SendResult sent =
                w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
            if (!sent.ok()) error = reply_reason(sent);
        }
        if (error.empty()) {
            const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
            if (!at.ok()) {
                error = reply_reason(at);
            } else if (at.value != stops.tracking) {
                const bool wanted = stops.tracking;
                const SendResult sent =
                    w.call([wanted](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(wanted); });
                if (!sent.ok()) error = reply_reason(sent);
            }
        }
        if (error.empty()) {
            return;
        }
        relink_stop_.owe();
        ALPACA_LOG_WARN(kLogTag, "Disconnect: stopping the moving axis failed (" + error +
                                     "); the next Connect stops the mount first");
    }

    // With no driver lock held (decision 0006 rule 4), under transition_mutex_ or in the destructor.
    void join_all_slots() {
        stop_status_poller();
        motion_slot_.cancel_all_and_join();
        pulse_slot_[0].cancel_all_and_join();
        pulse_slot_[1].cancel_all_and_join();
        move_axis_cap_.cancel_all();
        move_axis_cap_.join();
        stop_slot_.cancel_all_and_join();
        resync_slot_.cancel_all_and_join();
    }

    // Under mutex_: ends every claim and every body of the session (cancel only, never a join: this also runs on the
    // poll thread from on_lost()). Releases every RateRegister user bit (A.6); `written` is kept for the next Connect.
    void cancel_session_work_locked() {
        motion_owner_.cancel(util::MotionOwner::kBothAxes);
        end_stop_check_locked();
        motion_slot_.cancel();
        pulse_slot_[0].cancel();
        pulse_slot_[1].cancel();
        resync_slot_.cancel();
        move_axis_cap_.cancel_all();
        rates_.release_axes(util::MotionOwner::kBothAxes);
        jog_ = {false, false};
        jog_rate_ = {0.0, 0.0};
        slew_hold_.clear();
        settle_.clear();
        stop_hold_.clear();
        pulse_hold_[0].clear();
        pulse_hold_[1].clear();
        drop_goto_watch_locked();  // MotionOwner::finished(): PulseGuide is accepted again after the reconnect
        parking_ = false;
    }

    // Under mutex_: the session state a connect and a disconnect both clear (DESIGN C.8 "Clears at connect").
    // RateRegister.written and relink_stop_ survive (A.6, decision 0009).
    void clear_session_state_locked() {
        ++session_;
        target_ra_.reset();
        target_dec_.reset();
        motion_error_.reset();
        cap_error_ = {std::nullopt, std::nullopt};
        stop_error_.reset();
        at_home_ = false;
        at_park_ = false;  // the mount cannot report park; a reconnect may follow a power cycle (DECISIONS)
        expected_mme_ = 0;
        expected_mme_window_.clear();
        ++stop_epoch_;
        rates_.clear_session();
        tracking_before_move_.reset();
        pulse_turn_off_owed_ = {false, false};
        pulse_error_ = {std::nullopt, std::nullopt};
        utc_offset_.clear();
        mount_utc_offset_east_.reset();
        client_utc_warned_ = false;
        pier_side_fallback_warned_ = false;
        pier_side_latch_.reset();
        dec_jog_watch_.reset();
        site_.reset();
        dec_axis_offset_.reset();
        axis_rate_range_.reset();
        optional_misses_.fill(0);
        last_diagnostics_.fill(std::string());
    }

    // Under mutex_: ends a running stop check (A.4); its hooks see the epoch move and send nothing more.
    void end_stop_check_locked() {
        ++stop_epoch_;
        stop_slot_.cancel();
        stop_hold_.clear();
    }

    // ── Link loss (DESIGN C.8, decision 0009) ──────────────────────────────────────────────────────────────────

    // The driver's view of the link, lock-free: the wrapper's latch and the poll's loss verdict.
    bool link_alive() const { return wire_->link_alive() && !polled_.link_lost(); }

    // Lock-free: the wrapper's loss reason, else the poll's fault, else "no reply".
    std::string loss_reason() const {
        const std::string wire_reason = wire_->link_lost_reason();
        const std::string fault = polled_.fault();
        return !wire_reason.empty() ? wire_reason : (!fault.empty() ? fault : std::string("no reply"));
    }

    // Motion the driver started that a relink must stop (one predicate for on_lost(), a control exchange's loss and
    // the Connect over a lost link): a GOTO, Park or FindHome, a jog, a pulse (running, holding or owing its
    // turn-off). A stop that is not verified is on record already (relink_stop_).
    bool motion_owed_on_loss_locked() const {
        const auto now = clock_.now();
        return motion_slot_.running() || parking_ || goto_watch_.has_value() || jog_[0] || jog_[1] ||
               pulse_slot_[0].running() || pulse_slot_[1].running() || pulse_hold_[0].active(now) ||
               pulse_hold_[1].active(now) || pulse_turn_off_owed_[0] || pulse_turn_off_owed_[1];
    }

    // Under mutex_: the state half of a loss, once per session. Cancels claims and slots (no join: this runs on the
    // poll thread too) and stamps the loss; no autonomous reconnect.
    void note_link_lost_locked(const std::string& reason) {
        if (loss_noted_ || !connected_.load()) {
            return;
        }
        loss_noted_ = true;
        relink_stop_.note_link_lost(motion_owed_on_loss_locked());
        published_connected_ = false;
        cancel_session_work_locked();
        link_lost_stamp_.note(clock_.now());
        ALPACA_LOG_ERROR(kLogTag, "Link to the Rainbow Astro mount lost (" + reason +
                                      "); set Connected false then true to reconnect" +
                                      (relink_stop_.stop_owed() ? "; the reconnect stops the mount first" : ""));
    }

    std::string poll_loss_reason() const {
        const std::string bound =
            std::to_string(std::chrono::duration_cast<std::chrono::seconds>(util::kLinkStalenessBound).count()) + " s";
        const std::string fault = polled_.fault();
        return fault.empty() ? "no state frame for " + bound : "no reply for " + bound + ": " + fault;
    }

    // PolledState's on_lost, on the poll thread with no driver lock held: a fault, or a frame no probe refreshed,
    // standing for util::kLinkStalenessBound, or a probe's positive evidence. The wrapper closes the transport
    // (with mutex_ released, A.5), then the state half runs under mutex_.
    // Nothing here throws short of an allocation or lock error, which ends the poll body (its slot logs it).
    void declare_poll_loss() {
        StateLock lock(lock_gate_);
        const std::string reason = poll_loss_reason();
        if (wire_->link_alive()) {
            wire().call([&reason](RainbowAstroProtocolWrapper& protocol) { protocol.declare_link_lost(reason); });
        }
        const std::string wire_reason = wire_->link_lost_reason();
        note_link_lost_locked(wire_reason.empty() ? reason : wire_reason);
    }

    // A control exchange's failure as the client's exception. A Cancelled exchange is a Disconnect in progress
    // (NotConnected, no fault); a lost link is latched for the poll and noted now (decision 0009 rule 2a).
    template <typename T>
    [[noreturn]] void throw_reply_failure_locked(const Reply<T>& reply, const std::string& what) {
        // Only an exchange that starts between disconnect_locked()'s interrupt and its join meets Cancelled; every
        // body re-checks its claim under the I/O lock first, so this guard is for a race no test can schedule.
        const bool disconnecting = reply.status == ExchangeStatus::Cancelled;
        if (disconnecting) throw AlpacaException(what + kDisconnectingText, AlpacaError::NotConnected);
        if (is_loss(reply.status)) {
            polled_.lose_link();
            note_link_lost_locked(reply_reason(reply));
            throw AlpacaException("Link to the mount lost (" + reply_reason(reply) + "); reconnect",
                                  AlpacaError::NotConnected);
        }
        throw AlpacaException(what + " failed: " + reply_reason(reply), AlpacaError::DriverException);
    }

    template <typename T>
    T require_locked(const Reply<T>& reply, const std::string& what) {
        if (!reply.ok()) {
            throw_reply_failure_locked(reply, what);
        }
        return reply.value;
    }

    // ── Connect steps ──────────────────────────────────────────────────────────────────────────────────────────

    // Step a: :Q# then the verified stop (util::StopVerifier, kStopVerifyBudget), inline on the connect thread with
    // the I/O lock held and mutex_ dropped for every exchange and wait. Failure fails the Connect and keeps the owed
    // stop. TODO(rainbowastro-hw): whether :CL# reports a :Mx# move; the stillness of :GR#/:GD# covers it either way.
    void run_relink_stop_locked() {
        ALPACA_LOG_WARN(kLogTag,
                        "The last session left a motion or a stop that is not verified; stopping the mount before "
                        "anything else");
        const Wire w = wire();
        const auto send_stop = [&] {
            const SendResult sent = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_all(); });
            if (!sent.ok()) {
                throw_reply_failure_locked(sent, "Connect: the stop owed since the last session");
            }
        };
        send_stop();
        util::StopVerifier verifier(clock_.now());
        for (;;) {
            w.call([this](RainbowAstroProtocolWrapper&) { clock_.sleep_for(util::kStopVerifyPollInterval); });
            if (const std::string cancelled = connect_cancel_message(kDeviceLabel); !cancelled.empty()) {
                throw AlpacaException(cancelled);
            }
            std::optional<util::MotionStatusReading> status;
            std::optional<util::PositionReading> position;
            const auto slewing = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_slewing(); });
            if (slewing.ok()) {
                status = util::MotionStatusReading{slewing.value, clock_.now()};
            } else if (is_loss(slewing.status) || slewing.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(slewing, "Connect: the relink stop check");
            }
            const auto ra =
                w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_right_ascension(); });
            const auto dec = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_declination(); });
            if (ra.ok() && dec.ok()) {
                position = util::PositionReading{{ra.value, dec.value}, clock_.now()};
            }
            switch (verifier.feed(clock_.now(), status, position)) {
                case util::StopStep::Verified:
                    ALPACA_LOG_INFO(kLogTag, "The mount is stopped");
                    return;
                case util::StopStep::Failed:
                    throw AlpacaException(
                        std::string("Failed to connect to Rainbow Astro mount: ") + util::kStopNotVerifiedText,
                        AlpacaError::DriverException);
                case util::StopStep::Resend:
                    send_stop();
                    verifier.stop_resent(clock_.now());
                    break;
                case util::StopStep::Wait:
                    break;
            }
        }
    }

    // Step b and Disconnect step 4: puts back each preset the driver wrote over and no axis uses. `written[s]` is
    // cleared only once its restore went out (A.6). False when a restore was due and did not go out.
    bool restore_written_presets_locked() {
        bool all_restored = true;
        for (std::size_t s = 0; s < rates_.written.size(); ++s) {
            if (!rates_.written[s] || rates_.users[s] != 0) {
                continue;
            }
            const auto slot = static_cast<RateSlot>(s);
            if (!rates_.known[s]) {
                ALPACA_LOG_WARN(kLogTag, "Speed preset " + std::to_string(s) +
                                             " was changed by the driver but its original value is unknown; it is "
                                             "left as it is");
                rates_.written[s].reset();
                continue;
            }
            const double baseline = rates_.baseline[s];
            const SendResult sent = wire().call([slot, baseline](RainbowAstroProtocolWrapper& protocol) {
                return slot == RateSlot::Guide
                           ? protocol.write_guide_preset(baseline)
                           : protocol.write_speed_preset(slot, static_cast<int>(std::lround(baseline)));
            });
            if (sent.ok()) {
                rates_.written[s].reset();
                ALPACA_LOG_INFO(kLogTag, "Speed preset " + std::to_string(s) + " restored to its original value");
            } else {
                all_restored = false;
                ALPACA_LOG_WARN(kLogTag, "Speed preset " + std::to_string(s) + " was not restored (" +
                                             reply_reason(sent) + "); the next Connect tries again");
            }
        }
        return all_restored;
    }

    // Step c: :CU0#..:CU3#, each up to kPresetReadTries times. CU3 (the MoveAxis maximum) is required; an unread CU0
    // leaves the guide rate unknown (its getters throw DriverException).
    void read_presets_locked() {
        const Wire w = wire();
        for (std::size_t s = 0; s < rates_.baseline.size(); ++s) {
            const auto slot = static_cast<RateSlot>(s);
            rates_.known[s] = false;
            Reply<double> reply;
            for (int attempt = 0; attempt < kPresetReadTries; ++attempt) {
                reply =
                    w.call([slot](RainbowAstroProtocolWrapper& protocol) { return protocol.read_rate_preset(slot); });
                if (reply.ok() || is_loss(reply.status) || reply.status == ExchangeStatus::Cancelled) {
                    break;
                }
            }
            if (reply.ok()) {
                rates_.baseline[s] = reply.value;
                rates_.known[s] = true;
                continue;
            }
            const std::string what = ":CU" + std::to_string(s) + "#";
            if (is_loss(reply.status) || reply.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(reply, "Connect: " + what);
            }
            if (slot == RateSlot::Max) {
                throw AlpacaException(
                    "Failed to connect to Rainbow Astro mount: could not read the mount's speed "
                    "presets (" +
                        what + " " + reply_reason(reply) + ")",
                    AlpacaError::DriverException);
            }
            ALPACA_LOG_WARN(kLogTag,
                            "The mount did not report speed preset " + std::to_string(s) + " (" + what + " " +
                                reply_reason(reply) + ")" +
                                (slot == RateSlot::Guide ? "; GuideRate is unknown until a client sets it" : ""));
        }
    }

    // Step d (site): an unanswered read leaves the site unset and the Connect goes on (decision 0019 rule 3 spirit);
    // SiderealTime and the Alt/Az slews then refuse InvalidOperation until a client writes the site.
    void read_site_locked() {
        const auto reply = wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_site(); });
        if (reply.ok()) {
            site_ = reply.value;
            if (site_->latitude_degrees < 0.0) {
                // Once per connect, from the site the mount reports. A client reaches it only by writing a southern
                // SiteLatitude (:St, logged at INFO there) and then reconnecting, once per Connect.
                ALPACA_LOG_WARN(kLogTag,
                                "The mount reports a southern site; the North/South sense of PulseGuide and MoveAxis "
                                "on axis 1 is verified in the northern hemisphere only (RST-protocol.md section 9 "
                                "item 11): check that a North pulse raises Declination before guiding");
            }
            return;
        }
        if (is_loss(reply.status) || reply.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(reply, "Connect: :Gt#/:Gg#");
        }
        ALPACA_LOG_WARN(kLogTag, "The mount did not report its site (" + reply_reason(reply) +
                                     "); SiderealTime and the Alt/Az slews refuse until a client sets it");
    }

    // Step d (:CG3#): the Dec-axis offset SideOfPier subtracts from the :CY# Dec-axis angle. A miss is re-read in the
    // poll's slow tier (sample_locked(), with the optional-read back-off) until it answers.
    void read_dec_axis_offset_locked() {
        const auto reply =
            wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_dec_axis_offset(); });
        if (reply.ok()) {
            dec_axis_offset_ = reply.value;
            return;
        }
        if (is_loss(reply.status) || reply.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(reply, "Connect: :CG3#");
        }
        ALPACA_LOG_WARN(kLogTag, "The mount did not report its Dec-axis offset (:CG3# " + reply_reason(reply) +
                                     "); it is asked again in the slow poll tier (every fifth poll, every 60th after "
                                     "three misses); until then SideOfPier and the North/South sense of PulseGuide "
                                     "and MoveAxis on axis 1 are predicted from the hour angle when the site and "
                                     "mount clock are known");
    }

    // Step d (clock): the mount clock seeds UTCDate; the host clock goes into the mount only when it is trusted
    // (open-astro#2480), with the mount's own UTC offset. A failed host write keeps the mount's time.
    void read_mount_clock_locked() {
        const auto reply = wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_clock(); });
        std::string mount_text;
        if (reply.ok()) {
            utc_offset_.set(reply.value.utc, clock_.now());
            mount_utc_offset_east_ = reply.value.utc_offset_east_hours;
            mount_text = "mount clock " + format_utc(reply.value.utc);
        } else if (is_loss(reply.status) || reply.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(reply, "Connect: :GC#/:GL#/:GG#");
        } else {
            ALPACA_LOG_WARN(kLogTag, "The mount did not report its clock (" + reply_reason(reply) +
                                         "); UTCDate and SiderealTime refuse until a client writes UTCDate");
        }
        if (!host_clock_gate_.may_write(mount_text)) {
            return;
        }
        if (!mount_utc_offset_east_) {
            ALPACA_LOG_WARN(kLogTag, "The mount's UTC offset is unknown, so the host clock is not written to it");
            return;
        }
        try {
            write_mount_clock_locked(nullptr, std::chrono::system_clock::now(), *mount_utc_offset_east_);
            ALPACA_LOG_INFO(kLogTag, "Mount clock set from the host clock");
        } catch (const AlpacaException& e) {
            if (e.error_code() == AlpacaError::NotConnected) {
                throw;
            }
            ALPACA_LOG_WARN(kLogTag, std::string("Setting the mount clock from the host failed; the mount keeps its "
                                                 "own clock: ") +
                                         e.what());
        }
    }

    // Under the I/O lock: :SG (the mount's offset), :SC, :SL, then the clock read back within kClockConfirmTolerance
    // (DriverException otherwise). The written UTC then seeds UTCDate. `io` is the client's lock when the caller is a
    // client write or the re-sync: it yields to a waiting AbortSlew between exchanges. TODO(rainbowastro-hw): whether
    // :SG must precede :SC/:SL and whether the mount answers the time read at once after :SL.
    void write_mount_clock_locked(ClientIo* io, std::chrono::system_clock::time_point utc, int east_hours) {
        const auto started = clock_.now();  // `utc` is the time now, before the reads below
        end_dec_jog_watch_locked("UTCDate");
        const Wire w = wire();
        const auto elapsed_utc = [&] {
            return utc + std::chrono::duration_cast<std::chrono::system_clock::duration>(clock_.now() - started);
        };
        const SendResult offset_sent =
            w.call([east_hours](RainbowAstroProtocolWrapper& protocol) { return protocol.set_utc_offset(east_hours); });
        if (!offset_sent.ok()) {
            throw_reply_failure_locked(offset_sent, "UTCDate (:SG)");
        }
        yield_to_stop(io);
        const LocalClockFields fields = local_clock_fields(elapsed_utc(), east_hours);
        const SendResult date_sent = wire().call([&fields](RainbowAstroProtocolWrapper& protocol) {
            return protocol.set_local_date(fields.year, fields.month, fields.day);
        });
        if (!date_sent.ok()) {
            throw_reply_failure_locked(date_sent, "UTCDate (:SC)");
        }
        const SendResult time_sent = wire().call([&fields](RainbowAstroProtocolWrapper& protocol) {
            return protocol.set_local_time(fields.seconds_of_day);
        });
        if (!time_sent.ok()) {
            throw_reply_failure_locked(time_sent, "UTCDate (:SL)");
        }
        yield_to_stop(io);
        const MountClock read = require_locked(
            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_clock(); }), "UTCDate read back");
        const auto expected = elapsed_utc();
        const auto miss = read.utc > expected ? read.utc - expected : expected - read.utc;
        if (miss > kClockConfirmTolerance) {
            throw AlpacaException("UTCDate was not confirmed: the mount now reads " + format_utc(read.utc),
                                  AlpacaError::DriverException);
        }
        utc_offset_.set(expected, clock_.now());
        mount_utc_offset_east_ = read.utc_offset_east_hours;
    }

    // Lets a waiting AbortSlew take the I/O lock between two exchanges of a non-motion writer (DESIGN C.6), at most
    // kPollYieldBound. The writer re-checks the connection once it holds the lock again.
    void yield_to_stop(ClientIo* io) {
        if (io == nullptr || stop_waiting_.load() == 0) {
            return;
        }
        io->unlock();
        wait_for_turn(stop_waiting_);
        io->lock();
        check_connected();
    }

    // With no driver lock held: waits until `waiting` reads zero, at most kPollYieldBound on the task clock.
    void wait_for_turn(const std::atomic<int>& waiting) const {
        std::unique_lock<std::mutex> turn(io_turn_mutex_);
        (void)clock_.wait_for(turn, io_turn_cv_, kPollYieldBound, [&waiting] { return waiting.load() == 0; });
    }

    std::string configured_endpoint_text() const {
        if (info_.type == ConnectionType::Network) {
            return endpoint_description(info_.type, info_.host + ":" + std::to_string(info_.tcp_port));
        }
        if (info_.port_path.empty()) {
            return "an auto-detected USB serial port or WiFi";
        }
        return endpoint_description(info_.type, info_.port_path);
    }

    static std::string endpoint_description(ConnectionType type, const std::string& endpoint) {
        if (type == ConnectionType::Network) return "WiFi " + endpoint;
        return "USB serial " + std::string(util::short_port_name(endpoint));
    }

    // ── Status poll (DESIGN C.3, decision 0010) ────────────────────────────────────────────────────────────────

    // The optional reads of the schedule, each with its own miss count (backoff after kOptionalReadBackoffAfter).
    enum OptionalRead : std::uint8_t {
        kReadAltitude,
        kReadAzimuth,
        kReadAxisAngles,
        kReadDecAxisOffset,
        kReadRateCode,
        kReadHomeResult,
        kReadHealth,
        kReadMotorPower,
        kReadVoltage,
        kReadTemperatures,
        kOptionalReadCount
    };

    static constexpr std::array<const char*, kOptionalReadCount> kOptionalReadNames{
        ":GA#", ":GZ#", ":CY#", ":CG3#", ":Ct?#", ":GH#", ":GY#", ":CP#", ":Cv#", ":CT#"};

    // Call with no driver lock held (decision 0006 rule 4), at the end of a connect, after the seed. False when the
    // poll did not start: the connect fails rather than serve its first frame for the whole session (#1895).
    bool start_status_poller() {
        if (status_poll_paused_for_testing_.load()) {
            return true;
        }
        next_poll_tick_ = 1;      // the seed was tick 0
        skip_next_probe_ = true;  // start()'s first probe is the seed the connect published
        const bool started = polled_.start();
        skip_next_probe_ = false;
        return started;
    }

    // With no driver lock held: ends the poll body and joins it.
    void stop_status_poller() {
        poll_cancel_requested_ = true;
        seams_.status_poll_stopping();
        polled_.stop_and_join();
        poll_cancel_requested_ = false;
    }

    // PolledState's probe, on the poll thread with no driver lock held (or on a test seam's thread). Each tick
    // publishes its own frame and returns nullopt; a failed mandatory read throws, which the module counts toward the
    // fault. The first call after a connect is the seed's: the connect already published that frame.
    std::optional<PolledFrame> probe() {
        if (skip_next_probe_.exchange(false)) {
            return std::nullopt;
        }
        const int forced = forced_poll_tick_.load();
        const int tick = forced >= 0 ? forced : next_poll_tick_.fetch_add(1);
        poll_tick(tick, /*yield=*/forced < 0, [this] { return poll_cancel_requested_.load(); });
        return std::nullopt;
    }

    // One tick: sample under the I/O lock (mutex_ dropped for each exchange), publish under mutex_ through
    // PolledState::publish(), so a client write between the sample and the publish drops the frame (decision 0010
    // point 4). Returns with nothing done when the connection is gone or `stopped()`.
    void poll_tick(int tick, bool yield, const std::function<bool()>& stopped) {
        StateLock lock(lock_gate_);
        // A Disconnect or a cancel since the module called the probe. A link lost since then meets its first exchange
        // (LinkLost through poll_failure()).
        if (!connected_.load() || stopped()) return;
        const auto previous = polled_.read();
        const auto token = polled_.begin_poll();
        const auto began = clock_.now();
        std::optional<PolledFrame> frame =
            sample_locked(lock, tick, previous ? previous->value : PolledFrame{}, yield, stopped);
        if (!frame) {
            return;
        }
        relink_stop_.note_poll(frame->mount_slewing, {frame->ra_hours, frame->dec_degrees}, began);
        publish_frame_locked(token, *frame);
    }

    // Under the I/O lock: the connect's first frame (tick 0 without the diagnostics), published before the poll
    // starts so the first DeviceState after Connect does no I/O. A failed mandatory read fails the Connect.
    void seed_frame_locked(StateLock& lock) {
        const auto token = polled_.begin_poll();
        std::optional<PolledFrame> frame =
            sample_locked(lock, 0, PolledFrame{}, /*yield=*/false, [] { return false; }, /*diagnostics=*/false);
        // Neither an abandoned sample nor a dropped publish has a cause here (no client yet, transition_mutex_ held):
        // either still fails the Connect rather than serve no frame.
        if (frame) publish_frame_locked(token, *frame);
        if (!polled_.read()) throw AlpacaException(kSeedNotPublishedText);
    }

    // Under mutex_: drains the mailbox, applies the events and publishes the frame.
    void publish_frame_locked(util::PolledState<PolledFrame>::Token token, PolledFrame frame) {
        frame.sample_seq = ++sample_seq_;
        apply_events_locked(wire_->take_events());
        if (polled_.publish(token, frame)) {
            note_frame_published_locked(frame);
            follow_dec_jog_locked(frame);
            (void)past_pole_of_locked(frame);  // records the side read, or predicts it when none was ever read
        }
    }

    // The schedule of one tick, under the I/O lock (mutex_ dropped for each exchange through Wire). `frame` starts
    // as the previous one, so an optional read that fails keeps its last value. Returns nullopt when the tick was
    // abandoned (a Disconnect or a cancel while it yielded); throws on a failed mandatory read (:GR# :GD# :CL# :AT#),
    // a lost link latched for the module first (decision 0009 rule 2a).
    std::optional<PolledFrame> sample_locked(StateLock& lock, int tick, PolledFrame frame, bool yield,
                                             const std::function<bool()>& stopped, bool diagnostics = true) {
        const Wire w = wire();
        const bool rst = model_row(options_.model).rst_series;
        // Of an earlier tick: a Dec jog may have passed the pole since, also in the run-out after its stop. Kept, the
        // old angle would write the old side over the one follow_dec_jog_locked() turned over (#3986).
        if (dec_jog_watch_) frame.axis_angles.reset();
        // Between exchanges: give a waiting client command the I/O lock, then make sure the tick may go on.
        const auto between = [&]() -> bool {
            if (yield && client_io_waiting_.load() > 0) {
                lock.unlock();
                wait_for_turn(client_io_waiting_);
                lock.lock();
            }
            return connected_.load() && !stopped();
        };
        const auto mandatory = [&](const auto& reply, const char* command) {
            if (!reply.ok()) {
                poll_failure(reply, command);
            }
            return reply.value;
        };

        frame.ra_hours =
            mandatory(w.call([](RainbowAstroProtocolWrapper& p) { return p.read_right_ascension(); }), ":GR#");
        if (!between()) return std::nullopt;
        frame.dec_degrees =
            mandatory(w.call([](RainbowAstroProtocolWrapper& p) { return p.read_declination(); }), ":GD#");
        if (!between()) return std::nullopt;
        const auto slewing = w.call([](RainbowAstroProtocolWrapper& p) { return p.read_slewing(); });
        frame.mount_slewing = mandatory(slewing, ":CL#");
        frame.cl_seq = slewing.seq;
        if (!between()) return std::nullopt;
        frame.tracking = mandatory(w.call([](RainbowAstroProtocolWrapper& p) { return p.read_tracking(); }), ":AT#");

        if (tick % kAltAzEvery == 0) {
            if (!between()) return std::nullopt;
            const auto altitude = optional_read(kReadAltitude, tick, [&] {
                return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_altitude(); });
            });
            if (!between()) return std::nullopt;
            const auto azimuth = optional_read(kReadAzimuth, tick, [&] {
                return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_azimuth(); });
            });
            if (altitude && azimuth) {
                frame.altitude_degrees = *altitude;
                frame.azimuth_degrees = *azimuth;
                frame.alt_az_known = true;
            }
        }
        if (tick % kSlowEvery == 0) {
            // The :CG3# offset the connect (or a Sync) could not read, asked before :CY# so one tick restores the
            // mechanical pier side. Not in the seed: the connect asked it a moment ago. Under mutex_ (between()
            // retook it), so the getters see the offset at once; it is not part of the frame, which a client write
            // may drop. Checked again after the yield: a Sync may have read it meanwhile.
            if (diagnostics && !dec_axis_offset_) {
                if (!between()) return std::nullopt;
                if (!dec_axis_offset_) {
                    if (const auto offset = optional_read(kReadDecAxisOffset, tick, [&] {
                            return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_dec_axis_offset(); });
                        })) {
                        dec_axis_offset_ = offset;
                        ALPACA_LOG_INFO(kLogTag,
                                        "The mount reported its Dec-axis offset (:CG3#); SideOfPier and the Dec guide "
                                        "direction come from the Dec-axis angle (:CY#) again");
                    }
                }
            }
            if (!between()) return std::nullopt;
            if (const auto angles = optional_read(kReadAxisAngles, tick, [&] {
                    return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_axis_angles(); });
                })) {
                frame.axis_angles = *angles;
            }
            if (!between()) return std::nullopt;
            if (const auto code = optional_read(kReadRateCode, tick, [&] {
                    return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_tracking_rate(); });
                })) {
                frame.rate_code = code;
            }
            if (rst) {
                if (!between()) return std::nullopt;
                if (const auto home = optional_read(kReadHomeResult, tick, [&] {
                        return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_home_result(); });
                    })) {
                    frame.home_result = home;
                }
            }
        }
        if (diagnostics && tick % kDiagnosticsEvery == 0) {
            // Logged at DEBUG on change, never published (DECISIONS: DeviceState).
            if (!between()) return std::nullopt;
            if (const auto health = optional_read(kReadHealth, tick, [&] {
                    return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_health(); });
                })) {
                note_diagnostic_locked(kReadHealth, "health", *health);
            }
            if (!between()) return std::nullopt;
            if (const auto power = optional_read(kReadMotorPower, tick, [&] {
                    return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_motor_power(); });
                })) {
                note_diagnostic_locked(kReadMotorPower, "motor power", *power);
            }
            if (!between()) return std::nullopt;
            if (const auto volts = optional_read(kReadVoltage, tick, [&] {
                    return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_voltage(); });
                })) {
                std::array<char, 32> text{};
                std::snprintf(text.data(), text.size(), "%.1f V", *volts);
                note_diagnostic_locked(kReadVoltage, "supply", text.data());
            }
            if (rst) {
                if (!between()) return std::nullopt;
                if (const auto temps = optional_read(kReadTemperatures, tick, [&] {
                        return w.call([](RainbowAstroProtocolWrapper& p) { return p.read_temperatures(); });
                    })) {
                    std::array<char, 64> text{};
                    std::snprintf(text.data(), text.size(), "board %.1f C, RA %.1f C, Dec %.1f C", temps->board,
                                  temps->ra, temps->dec);
                    note_diagnostic_locked(kReadTemperatures, "temperatures", text.data());
                }
            }
        }
        return frame;
    }

    // A mandatory poll read that failed: a lost link is latched for the module (it calls on_lost() after this cycle);
    // every failure throws, which the module counts toward the fault latch.
    template <typename T>
    [[noreturn]] void poll_failure(const Reply<T>& reply, const char* command) {
        if (is_loss(reply.status)) {
            polled_.lose_link();
            throw AlpacaException(
                std::string("Rainbow Astro mount link lost at ") + command + " (" + reply_reason(reply) + ")",
                AlpacaError::NotConnected);
        }
        throw AlpacaException(
            std::string("Rainbow Astro mount status read ") + command + " failed: " + reply_reason(reply),
            AlpacaError::DriverException);
    }

    // An optional read: skipped while backed off, its value on success, nullopt on a failure (the frame keeps its last
    // value). A lost link still throws: it is positive evidence for the module, whatever read met it.
    template <typename Read>
    auto optional_read(OptionalRead which, int tick, const Read& read) -> std::optional<decltype(read().value)> {
        int& misses = optional_misses_[which];
        if (misses >= kOptionalReadBackoffAfter && tick % kOptionalReadBackoffEvery != 0) {
            return std::nullopt;
        }
        const auto reply = read();
        if (reply.ok()) {
            if (misses >= kOptionalReadBackoffAfter) {
                ALPACA_LOG_INFO(kLogTag, std::string(kOptionalReadNames[which]) + " answers again");
            }
            misses = 0;
            return reply.value;
        }
        if (is_loss(reply.status)) {
            poll_failure(reply, kOptionalReadNames[which]);
        }
        if (reply.status == ExchangeStatus::Cancelled) return std::nullopt;  // a Disconnect: not a miss
        ++misses;
        if (misses == kOptionalReadBackoffAfter) {
            ALPACA_LOG_INFO(kLogTag, std::string(kOptionalReadNames[which]) + " did not answer " +
                                         std::to_string(kOptionalReadBackoffAfter) + " times (" + reply_reason(reply) +
                                         "); asked every " + std::to_string(kOptionalReadBackoffEvery) +
                                         "th poll from now on");
        } else {
            ALPACA_LOG_DEBUG(kLogTag, std::string(kOptionalReadNames[which]) + " failed: " + reply_reason(reply));
        }
        return std::nullopt;
    }

    void note_diagnostic_locked(OptionalRead which, const char* label, const std::string& value) {
        std::string& last = last_diagnostics_[which];
        if (value != last) {
            last = value;
            ALPACA_LOG_DEBUG(kLogTag, std::string("Mount ") + label + ": " + value);
        }
    }

    // Under mutex_: the unsolicited MM/CH/CM frames read since the last drain. An MM or CH counts for the GOTO, Park
    // or FindHome the driver is watching only when it was read after that operation's dispatch (seq after the
    // write's); an MME the driver's own :Q# caused is consumed by the expected-MME token (B.4).
    void apply_events_locked(const std::vector<MountEvent>& events) {
        if (expected_mme_ > 0 && expected_mme_window_.until() != util::HoldWindow::mono::min() &&
            !expected_mme_window_.active(clock_.now())) {
            expected_mme_ = 0;  // the stop verified long enough ago: a later MME is not ours
            expected_mme_window_.clear();
        }
        for (const MountEvent& event : events) {
            switch (event.kind) {
                case MountEvent::Kind::GotoEnded:
                    if (event.goto_end == GotoEnd::Cancelled && expected_mme_ > 0) {
                        --expected_mme_;
                        ALPACA_LOG_DEBUG(kLogTag, "GOTO end E after the driver's own stop");
                        break;
                    }
                    if (goto_watch_ && goto_watch_->dispatch_seq != 0 && event.seq > goto_watch_->dispatch_seq &&
                        goto_watch_->family != MotionFamily::Home) {
                        goto_watch_->goto_end = event.goto_end;
                    } else {
                        ALPACA_LOG_INFO(kLogTag,
                                        "GOTO end reported by the mount for a motion the driver did not "
                                        "start (MM" +
                                            event.payload + ")");
                    }
                    break;
                case MountEvent::Kind::HomeEnded:
                    if (goto_watch_ && goto_watch_->dispatch_seq != 0 && event.seq > goto_watch_->dispatch_seq &&
                        goto_watch_->family == MotionFamily::Home) {
                        goto_watch_->home_end = event.home_end;
                    } else {
                        ALPACA_LOG_INFO(kLogTag,
                                        "Homing end reported by the mount for a search the driver did not "
                                        "start (CH" +
                                            event.payload + ")");
                    }
                    break;
                case MountEvent::Kind::Alignment:
                    ALPACA_LOG_INFO(kLogTag, "Mount alignment report: CM" + event.payload);
                    break;
            }
        }
    }

    // Under mutex_, once a frame is published: the CL samples of the watched GOTO, Park or FindHome (only those read
    // after its dispatch: a CL1 sampled before a newer GOTO's :MS# and published after it is ignored, B.4).
    void note_frame_published_locked(const PolledFrame& frame) {
        if (!goto_watch_ || goto_watch_->dispatch_seq == 0 || frame.cl_seq <= goto_watch_->dispatch_seq) {
            return;
        }
        if (frame.mount_slewing) {
            goto_watch_->cl_seen = true;
        } else if (goto_watch_->cl_seen) {
            goto_watch_->cl_ended = true;
        }
    }

    // ── Checks ─────────────────────────────────────────────────────────────────────────────────────────────────

    // NotConnected exactly when Connected reads false. A connect in progress is not a connection to a client: until
    // it has finished (published_connected_) every caller reads NotConnected, also one that took the I/O lock while
    // the connect let go of it to start the status poll (finish_connect_locked()), so no client motion can start
    // inside the handshake. The connect's own steps never call this (decision 0016).
    void check_connected() const {
        if (!connected_.load() || !published_connected_.load()) {
            throw AlpacaException("Not connected to Rainbow Astro mount", AlpacaError::NotConnected);
        }
        if (!link_alive()) {
            throw AlpacaException("Link to the mount lost (" + loss_reason() + "); reconnect",
                                  AlpacaError::NotConnected);
        }
    }

    void check_connected_lock_free() const {
        if (!get_connected()) {
            throw AlpacaException("Not connected to Rainbow Astro mount", AlpacaError::NotConnected);
        }
    }

    // The latched poll fault refuses `who` (decision 0009 rule 1); a frame silent past the loss bound reads as a lost
    // link (PolledState::served()).
    void refuse_while_faulted_locked(const char* who) const {
        const std::string fault = polled_.fault();
        if (!fault.empty()) {
            throw AlpacaException(std::string(who) + ": Rainbow Astro mount communications compromised: " + fault,
                                  AlpacaError::DriverException);
        }
        (void)polled_.served();
    }

    // The frame for a getter: NotConnected when the link is lost, DriverException while a fault is latched.
    PolledFrame served_frame_locked() const { return polled_.served().value; }

    // Under mutex_: motion the driver started or the mount reports (the GOTO flag of the last frame). The clock and
    // site writers refuse during it and the re-sync waits for it to end (DESIGN C.8). Not the settle time after a
    // landing: the mount is at rest.
    bool motion_active_locked() const {
        const auto now = clock_.now();
        if (motion_slot_.running() || goto_watch_.has_value() || parking_ || slew_hold_.active(now) ||
            stop_hold_.active(now) || jog_[0] || jog_[1] || pulse_slot_[0].running() || pulse_slot_[1].running() ||
            pulse_hold_[0].active(now) || pulse_hold_[1].active(now) || stop_slot_.running()) {
            return true;
        }
        const auto frame = polled_.read();
        return frame.has_value() && frame->value.mount_slewing;
    }

    void refuse_while_moving_locked(const char* who) const {
        if (motion_active_locked()) {
            throw AlpacaException(std::string(who) + " is not allowed while the mount is moving",
                                  AlpacaError::InvalidOperation);
        }
    }

    // A kept motion failure (DESIGN C.7): Slewing raises any of them until the next motion command
    // (clear_kept_errors_locked()) or a reconnect clears it.
    void throw_kept_motion_error_locked() const {
        if (motion_error_) {
            throw AlpacaException(motion_error_->text, AlpacaError::DriverException);
        }
        // Each axis keeps its own text until its stop. Join two failures in the order they occurred (#4194).
        if (last_failed_cap_) {
            const auto& first = cap_error_[1 - *last_failed_cap_];
            const auto& last = cap_error_[*last_failed_cap_];
            if (first && last) {
                throw AlpacaException(util::MoveAxisCap::report(util::MoveAxisCap::Outcome::StopFailed, *first, *last),
                                      AlpacaError::DriverException);
            }
        }
        for (const auto& text : cap_error_) {
            if (text) {
                throw AlpacaException(*text, AlpacaError::DriverException);
            }
        }
        if (stop_error_) {
            throw AlpacaException(*stop_error_, AlpacaError::DriverException);
        }
    }

    // The client's motion initiators run one at a time (DESIGN A.5): serialised across validation, claim and send.
    // A waiting initiator counts itself, so a verified stop holds a resend for it (StopVerifyHooks::resend_deferred).
    class InitiatorScope {
    public:
        explicit InitiatorScope(RainbowAstroTelescopeDriver& driver) : lock_(wait_for_turn(driver)) {}

    private:
        // Counted in initiators_waiting_ while it waits, uncounted however the wait ends.
        class Waiting {
        public:
            explicit Waiting(std::atomic<int>& count) : count_(count) { count_.fetch_add(1); }
            ~Waiting() { count_.fetch_sub(1); }
            Waiting(const Waiting&) = delete;
            Waiting& operator=(const Waiting&) = delete;

        private:
            std::atomic<int>& count_;
        };

        static std::unique_lock<std::mutex> wait_for_turn(RainbowAstroTelescopeDriver& driver) {
            const Waiting waiting(driver.initiators_waiting_);
            return std::unique_lock<std::mutex>(driver.initiator_mutex_);
        }

        std::unique_lock<std::mutex> lock_;
    };

public:
    // ── Getters served from the frame or from memory (decision 0016: none reaches the wire) ────────────────────

    AlignmentMode get_alignment_mode() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return AlignmentMode::GermanPolar;  // every RST/MC model is a German equatorial or strain-wave EQ head
    }

    EquatorialSystem get_equatorial_system() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return EquatorialSystem::Topocentric;  // JNow (RST-protocol.md section 6)
    }

    double get_altitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const PolledFrame frame = served_frame_locked();
        if (!frame.alt_az_known) {
            throw AlpacaException("Altitude is not known: the mount has not answered :GA#",
                                  AlpacaError::DriverException);
        }
        return frame.altitude_degrees;
    }

    double get_azimuth() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const PolledFrame frame = served_frame_locked();
        if (!frame.alt_az_known) {
            throw AlpacaException("Azimuth is not known: the mount has not answered :GZ#",
                                  AlpacaError::DriverException);
        }
        return frame.azimuth_degrees;
    }

    double get_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_frame_locked().ra_hours;
    }

    double get_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_frame_locked().dec_degrees;
    }

    // The optics and SlewSettleTime are the client's values, not the mount's: lock-free and answered on a faulted
    // link, but NotConnected exactly when Connected reads false. The optics setters are not ASCOM members: the catalog
    // injects the configured values with them, connected or not.
    double get_aperture_diameter() const override {
        check_connected_lock_free();
        return aperture_diameter_m_.load();
    }

    void set_aperture_diameter(double meters) override {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw AlpacaException("Aperture diameter must be non-negative", AlpacaError::InvalidValue);
        }
        aperture_diameter_m_.store(meters);
    }

    double get_aperture_area() const override {
        check_connected_lock_free();
        const double d = aperture_diameter_m_.load();
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }

    double get_focal_length() const override {
        check_connected_lock_free();
        return focal_length_m_.load();
    }

    void set_focal_length(double meters) override {
        if (!std::isfinite(meters) || meters < 0.0) {
            throw AlpacaException("Focal length must be non-negative", AlpacaError::InvalidValue);
        }
        focal_length_m_.store(meters);
    }

    // A host latch: true only after a FindHome this driver started ended at the home switches (CHO); cleared by
    // every motion, Park and Unpark. A failed FindHome raises its kept error here.
    bool get_at_home() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        refuse_while_faulted_locked("AtHome");
        if (motion_error_ && motion_error_->family == MotionFamily::Home) {
            throw AlpacaException(motion_error_->text, AlpacaError::DriverException);
        }
        return at_home_;
    }

    // In memory: true only after this session's Park landed (the mount cannot report park; DECISIONS). A failed Park
    // raises its kept error here.
    bool get_at_park() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        refuse_while_faulted_locked("AtPark");
        if (motion_error_ && motion_error_->family == MotionFamily::Park) {
            throw AlpacaException(motion_error_->text, AlpacaError::DriverException);
        }
        return at_park_;
    }

    // Static capabilities: no connection check (contract_sweep.h).
    bool get_can_find_home() const override { return model_row(options_.model).rst_series; }
    bool get_can_park() const override { return true; }
    bool get_can_pulse_guide() const override { return true; }
    bool get_can_set_declination_rate() const override { return false; }
    bool get_can_set_guide_rates() const override { return true; }
    bool get_can_set_park() const override { return true; }
    bool get_can_set_pier_side() const override { return false; }
    bool get_can_set_right_ascension_rate() const override { return false; }
    bool get_can_set_tracking() const override { return true; }
    bool get_can_slew_alt_az() const override { return true; }
    bool get_can_slew_alt_az_async() const override { return true; }
    bool get_can_sync_alt_az() const override { return false; }
    bool get_can_slew() const override { return true; }
    bool get_can_slew_async() const override { return true; }
    bool get_can_sync() const override { return true; }
    bool get_can_unpark() const override { return true; }

    bool get_can_move_axis(int axis) const override {
        if (axis == 0 || axis == 1) {
            return true;
        }
        if (axis == 2) {
            return false;
        }
        throw AlpacaException("CanMoveAxis axis must be 0, 1 or 2", AlpacaError::InvalidValue);
    }

    // One continuous range per axis, [0.1x sidereal, the CU3 Max preset] (DECISIONS); the tertiary axis has none.
    std::pair<double, double> get_axis_rate_range(int axis) const override {
        const auto ranges = get_axis_rate_ranges(axis);
        return ranges.empty() ? std::make_pair(0.0, 0.0) : ranges.front();
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis < 0 || axis > 2) {
            throw AlpacaException("AxisRates axis must be 0, 1 or 2", AlpacaError::InvalidValue);
        }
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (axis == 2 || !axis_rate_range_) {
            return {};
        }
        return {*axis_rate_range_};
    }

    // No rate offsets on this mount (CanSetRightAscensionRate/CanSetDeclinationRate false).
    double get_declination_rate() const override {
        check_connected_lock_free();
        return 0.0;
    }

    void set_declination_rate(double rate) override {
        (void)rate;
        check_connected_lock_free();
        throw AlpacaException("DeclinationRate cannot be set on this mount", AlpacaError::PropertyNotImplemented);
    }

    double get_right_ascension_rate() const override {
        check_connected_lock_free();
        return 0.0;
    }

    void set_right_ascension_rate(double rate) override {
        (void)rate;
        check_connected_lock_free();
        throw AlpacaException("RightAscensionRate cannot be set on this mount", AlpacaError::PropertyNotImplemented);
    }

    bool get_does_refraction() const override {
        check_connected_lock_free();
        throw AlpacaException("DoesRefraction is not supported by this mount", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool does_refraction) override {
        (void)does_refraction;
        check_connected_lock_free();
        throw AlpacaException("DoesRefraction is not supported by this mount", AlpacaError::PropertyNotImplemented);
    }

    // One guide speed for both axes: the CU0 preset x sidereal (RST-protocol.md section 6).
    GuideRate get_guide_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        refuse_while_faulted_locked("GuideRate");
        if (!rates_.known[0]) {
            throw AlpacaException("GuideRate is not known: the mount did not report its guide speed (:CU0#)",
                                  AlpacaError::DriverException);
        }
        const double rate = rates_.baseline[0] * kSiderealDegPerSec;
        return GuideRate{rate, rate};
    }

    // past_pole_locked(): the mechanical :CY# Dec-axis angle less the :CG3# offset (more than 90 degrees is pierWest,
    // else pierEast), the hour-angle prediction while the mount has not answered either, pierUnknown (-1) when that
    // cannot be computed either. The same branch decides which way :Ms#/:Mn# move Declination (dec_wire_direction()).
    // TODO(rainbowastro-hw): confirm the labels with ConformU's extended SideOfPier read tests (the RST-135 run of
    // 2026-12-21 left them off; RST-protocol.md section 5, section 9 #11).
    int get_side_of_pier() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const auto past_pole = past_pole_locked();
        return !past_pole ? -1 : (*past_pole ? 1 : 0);
    }

    void set_side_of_pier(int side) override {
        (void)side;
        check_connected_lock_free();
        throw AlpacaException("SideOfPier cannot be set on this mount", AlpacaError::PropertyNotImplemented);
    }

    // The hour-angle rule every German mount here uses: a target east of the meridian lands pierWest (through the
    // pole), one on or west of it pierEast, from the LST SiderealTime answers. The mount reports no prediction
    // (RST-protocol.md section 6); a GOTO took opposite sides for hour angles -3/-9 and +3/+9 on an RST-135 (ConformU
    // 2026-12-21, firmware 260319). TODO(rainbowastro-hw): the side of a GOTO past the meridian but inside the
    // handset's meridian limit (unreadable, section 9 item 21), and an early flip from a sticky :Af1# the vendor
    // driver left set (we never send :Af#, section 9 item 16).
    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);  // InvalidValue first, even disconnected
        StateLock lock(lock_gate_, StateLock::Mode::State);
        util::check_destination_side_of_pier_state(kCommandLimits, gate("DestinationSideOfPier"));
        return predicted_past_pole(local_sidereal_hours_locked("DestinationSideOfPier"), ra) ? 1 : 0;
    }

    int get_slew_settle_time() const override {
        check_connected_lock_free();
        return settle_.seconds();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        check_connected_lock_free();
        settle_.set(seconds);
    }

    // From the mount's own clock (the UTCDate the connect read or a client wrote), never the host clock
    // (device-api-catalog.md, AC:174), and the mount's site.
    double get_sidereal_time() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return local_sidereal_hours_locked("SiderealTime");
    }

    // The mount stores no elevation (RST-protocol.md section 6): seeded from the device config's siteElevation
    // (TelescopeOptions), else unset until a client sets it (0 m is a real place, decision 0019). Only a client write
    // changes it afterward; a reconnect keeps it.
    double get_site_elevation() const override {
        check_connected_lock_free();
        const double elevation = site_elevation_m_.load();
        if (std::isnan(elevation)) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return elevation;
    }

    void set_site_elevation(double elevation) override {
        if (!std::isfinite(elevation) || elevation < kMinSiteElevationMeters || elevation > kMaxSiteElevationMeters) {
            throw AlpacaException("SiteElevation must be in range -300 to 10000 meters", AlpacaError::InvalidValue);
        }
        check_connected_lock_free();
        site_elevation_m_.store(elevation);
    }

    double get_site_latitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!site_) {
            throw AlpacaException("SiteLatitude is not known: the mount did not report its site; set it first",
                                  AlpacaError::InvalidOperation);
        }
        return site_->latitude_degrees;
    }

    double get_site_longitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!site_) {
            throw AlpacaException("SiteLongitude is not known: the mount did not report its site; set it first",
                                  AlpacaError::InvalidOperation);
        }
        return site_->longitude_east_degrees;
    }

    // A kept motion failure, else motion the driver started (its grace window, a running body, a jog, a stop
    // check's hold), the mount's own GOTO flag, or the settle time after a landed GOTO. A slew never ends on a window
    // alone (decision 0022 rules 1-3, 6).
    bool get_slewing() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // A link fault first (decision 0009 rule 1). A kept failure is raised once the link answers again (#4146).
        const PolledFrame frame = served_frame_locked();
        throw_kept_motion_error_locked();
        const auto now = clock_.now();
        return slew_hold_.active(now) || stop_hold_.active(now) || motion_slot_.running() || stop_slot_.running() ||
               goto_watch_.has_value() || parking_ || jog_[0] || jog_[1] || frame.mount_slewing || settle_.active(now);
    }

    // A pulse's hold (its duration plus kPulseGuideSettle, armed before the send) or its body, which clears the hold
    // once the turn-off went out and one fresh RA/Dec was read (OS:357-362 #1783). A turn-off that never went out is
    // raised until a command that stops the axis (PulseGuide, MoveAxis, a slew, AbortSlew) or a reconnect.
    bool get_is_pulse_guiding() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        refuse_while_faulted_locked("IsPulseGuiding");
        for (const auto& text : pulse_error_) {
            if (text) {
                throw AlpacaException(*text, AlpacaError::DriverException);  // the axis may still move (fails closed)
            }
        }
        const auto now = clock_.now();
        return pulse_hold_[0].active(now) || pulse_hold_[1].active(now) || pulse_slot_[0].running() ||
               pulse_slot_[1].running();
    }

    double get_target_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!target_dec_) {
            throw AlpacaException::asked_too_early("TargetDeclination has not been set");
        }
        return *target_dec_;
    }

    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        StateLock lock(lock_gate_, StateLock::Mode::State);  // no wire I/O
        util::check_target_state(kCommandLimits, gate("TargetDeclination"));
        target_dec_ = dec;
    }

    double get_target_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!target_ra_) {
            throw AlpacaException::asked_too_early("TargetRightAscension has not been set");
        }
        return *target_ra_;
    }

    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        StateLock lock(lock_gate_, StateLock::Mode::State);  // no wire I/O
        util::check_target_state(kCommandLimits, gate("TargetRightAscension"));
        target_ra_ = ra;
    }

    bool get_tracking() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        return served_frame_locked().tracking;
    }

    // :Ct?# to DriveRates (CT1 is solar, CT2 lunar). CT3, the mount's user rate, has no DriveRates value (DECISIONS).
    int get_tracking_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const PolledFrame frame = served_frame_locked();
        if (!frame.rate_code) {
            throw AlpacaException("TrackingRate is not known: the mount has not answered :Ct?#",
                                  AlpacaError::DriverException);
        }
        const auto rate = drive_rate_of(*frame.rate_code);
        if (!rate) {
            throw AlpacaException(
                "the mount tracks at its user rate, which has no ASCOM DriveRates value; set TrackingRate to "
                "sidereal, lunar or solar",
                AlpacaError::InvalidOperation);
        }
        return *rate;
    }

    std::vector<int> get_tracking_rates() const override {
        check_connected_lock_free();
        return {0, 1, 2};  // driveSidereal, driveLunar, driveSolar
    }

    // The mount clock as the connect read it or a client wrote it, advanced on the task clock (decision 0014).
    std::chrono::system_clock::time_point get_utc_date() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        const auto utc = utc_offset_.current(clock_.now());
        if (!utc) {
            throw AlpacaException("UTCDate is not known: the mount did not report its clock; set UTCDate first",
                                  AlpacaError::InvalidOperation);
        }
        return *utc;
    }

    // ── Client writes (each under its client I/O lock; the frame written through, never renewed) ───────────────

    // :CtA# (which also unparks, so it is refused while parked) or :CtL#. Off is a stop: it goes out while parked
    // and on a faulted link. Confirmed by the next poll.
    void set_tracking(bool tracking) override {
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        check_connected();
        if (tracking) {
            if (at_park_ || parking_) {
                throw AlpacaException("Tracking cannot be turned on while the mount is parked; Unpark first",
                                      AlpacaError::InvalidWhileParked);
            }
            refuse_while_faulted_locked("Tracking");
            end_stop_check_locked();  // a newer command ends a running stop check (DESIGN C.6)
        }
        const SendResult sent =
            wire().call([tracking](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(tracking); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "Tracking");
        }
        polled_.write([tracking](PolledFrame& frame) { frame.tracking = tracking; });
        if (tracking) {
            at_home_ = false;  // the drive leaves the home position (#3921)
        }
        if (jog_[0] || jog_[1]) {
            tracking_before_move_ = tracking;  // the client's choice is what a jog's end puts back
        }
    }

    // :CtR# / :CtM# / :CtS#, read back with :Ct?#.
    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kCommandLimits, rate);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_tracking_rate_state(kCommandLimits, gate("TrackingRate"));
        const TrackingRateCode code = code_of_drive_rate(rate);
        const SendResult sent =
            wire().call([code](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking_rate(code); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "TrackingRate");
        }
        yield_to_stop(&io);
        const TrackingRateCode read = require_locked(
            wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking_rate(); }),
            "TrackingRate read back");
        if (read != code) {
            throw AlpacaException(
                "TrackingRate was not confirmed: the mount reports rate code " + std::to_string(static_cast<int>(read)),
                AlpacaError::DriverException);
        }
        polled_.write([code](PolledFrame& frame) { frame.rate_code = code; });
    }

    // One guide speed for both axes (RST-protocol.md section 6): a write to either axis changes both (documented in
    // the vendor file). Both per-axis setters are overridden, so the base default's getter pre-read (NotConnected
    // before InvalidValue) never runs.
    void set_guide_rate_right_ascension(double value) override {
        set_shared_guide_rate(value, util::GuideRateAxis::RightAscension);
    }

    void set_guide_rate_declination(double value) override {
        set_shared_guide_rate(value, util::GuideRateAxis::Declination);
    }

    void set_guide_rate(const GuideRate& rate) override {
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::RightAscension, rate.ra);
        util::check_guide_rate_arguments(kCommandLimits, util::GuideRateAxis::Declination, rate.dec);
        if (std::abs(rate.ra - rate.dec) > kGuideRatePairToleranceX * kSiderealDegPerSec) {
            throw AlpacaException("this mount has one guide rate for both axes; set both to the same value",
                                  AlpacaError::InvalidValue);
        }
        set_shared_guide_rate(rate.ra, util::GuideRateAxis::RightAscension);
    }

    // ── Site and clock (clock_write_mutex_, then the client I/O lock; refused during motion) ───────────────────

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        write_site_coordinate(latitude, /*latitude_coordinate=*/true);
        if (latitude < 0.0) {
            // INFO, not WARN: a client write (decision 0007 rule 9). The connect's WARN covers a mount-reported site.
            ALPACA_LOG_INFO(kLogTag,
                            "SiteLatitude is southern; the North/South sense of PulseGuide and MoveAxis on axis 1 is "
                            "verified in the northern hemisphere only (RST-protocol.md section 9 item 11)");
        }
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        write_site_coordinate(longitude, /*latitude_coordinate=*/false);
    }

    // :SG (the mount's own UTC offset), :SC, :SL, read back within kClockConfirmTolerance. The mount stores a two-digit
    // year (:SCMM/DD/YY#), so a date outside 2000-2099 is refused before anything is sent.
    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        const std::chrono::year_month_day ymd{std::chrono::floor<std::chrono::days>(utc)};
        if (!ymd.ok() || ymd.year() < std::chrono::year(2000) || ymd.year() > std::chrono::year(2099)) {
            throw AlpacaException("UTCDate must be in the years 2000 to 2099 (the mount stores a two-digit year)",
                                  AlpacaError::InvalidValue);
        }
        const std::lock_guard<std::mutex> clock_write(clock_write_mutex_);
        ClientIo io(*this);
        check_connected();
        refuse_while_faulted_locked("UTCDate");
        refuse_while_moving_locked("UTCDate");
        (void)util::ClientUtcWarning::warn_once(kLogTag, utc, client_utc_warned_);
        // TODO(rainbowastro-hw): with the mount's offset unread, UTC (offset 0) is written; confirm the handset then
        // shows UTC rather than a shifted local time.
        const int east_hours = mount_utc_offset_east_.value_or(0);
        utc_write_generation_.fetch_add(1);  // a re-sync decided before this write sends nothing (#2286)
        write_mount_clock_locked(&io, utc, east_hours);
        ALPACA_LOG_INFO(kLogTag, "Mount clock set to " + format_utc(utc) + " by a client");
    }

    // ── Sync ───────────────────────────────────────────────────────────────────────────────────────────────────

    void sync_to_coordinates(double ra, double dec) override { sync_to(ra, dec, "SyncToCoordinates"); }

    void sync_to_target() override {
        double ra = 0.0;
        double dec = 0.0;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            if (!target_ra_ || !target_dec_) {
                throw AlpacaException::asked_too_early(
                    "SyncToTarget needs TargetRightAscension and TargetDeclination; set both first");
            }
            ra = *target_ra_;
            dec = *target_dec_;
        }
        sync_to(ra, dec, "SyncToTarget");
    }

    void sync_to_alt_az(double altitude, double azimuth) override {
        util::check_alt_az_arguments(kCommandLimits, altitude, azimuth, "SyncToAltAz");
        check_connected_lock_free();
        throw AlpacaException("SyncToAltAz is not supported by this mount", AlpacaError::MethodNotImplemented);
    }

    // ── Motion (DESIGN C.6) ────────────────────────────────────────────────────────────────────────────────────
    // Every initiator but AbortSlew runs under InitiatorScope (initiator_mutex_) and its client I/O lock: the gate,
    // the claim (util::MotionOwner), the hold windows, then the send. Bodies run in their slots with no driver lock
    // held between exchanges and re-check their claim under mutex_ before every wire turn (decision 0006 rule 6).

    void slew_to_coordinates(double ra, double dec) override {
        const util::MotionClaim claim = start_equatorial_goto(ra, dec, "SlewToCoordinates");
        wait_for_motion(claim);
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        (void)start_equatorial_goto(ra, dec, "SlewToCoordinatesAsync");
    }

    void slew_to_target() override {
        const auto [ra, dec] = target_or_throw("SlewToTarget");
        const util::MotionClaim claim = start_equatorial_goto(ra, dec, "SlewToTarget");
        wait_for_motion(claim);
    }

    void slew_to_target_async() override {
        const auto [ra, dec] = target_or_throw("SlewToTargetAsync");
        (void)start_equatorial_goto(ra, dec, "SlewToTargetAsync");
    }

    void slew_to_alt_az(double altitude, double azimuth) override {
        const util::MotionClaim claim = start_alt_az_goto(altitude, azimuth, "SlewToAltAz");
        wait_for_motion(claim);
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        (void)start_alt_az_goto(altitude, azimuth, "SlewToAltAzAsync");
    }

    // :Q# first, before any check that can fail (ascom-contract "Motion fails closed"); then InvalidWhileParked for a
    // completed park, else every driver motion ends and a verified stop follows on stop_slot_ (DESIGN C.6 AbortSlew).
    // No initiator_mutex_: it waits for the I/O lock only, and asks the poll and the non-motion writers to yield it.
    void abort_slew() override {
        ClientIo io(*this, /*stop=*/true);
        check_connected();
        const bool goto_running = goto_or_mount_slewing_locked();
        if (goto_running) {
            ++expected_mme_;  // the MME this :Q# makes a running GoTo send is the driver's own (B.4)
        }
        const SendResult sent =
            stop_to_owe_locked()
                ? stop_motion_wire_locked()
                : wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_all(); });
        if (!sent.ok()) {
            if (goto_running && expected_mme_ > 0) {
                --expected_mme_;
            }
            throw_reply_failure_locked(sent, "AbortSlew");
        }
        if (at_park_ && !parking_) {
            throw AlpacaException("AbortSlew is not allowed while the mount is parked",
                                  AlpacaError::InvalidWhileParked);
        }
        const bool tracking_before = tracking_before_stop_locked();
        const bool moving = motion_active_locked() || relink_stop_.stop_owed();
        const bool slew_moved = slew_moved_locked();
        end_all_motion_locked();
        clear_kept_errors_locked();
        if (!moving) {
            // Nothing the driver started, no GOTO the mount reports and no earlier stop that is not verified: no stop
            // check, so Slewing stays false. The :Q# may still have dropped Tracking, which the stop check would have
            // put back (ConformU calls AbortSlew on an idle tracking mount).
            end_stop_check_locked();
            ALPACA_LOG_INFO(kLogTag, "AbortSlew: the mount was told to stop (:Q#); it was not moving");
            keep_tracking_after_stop_locked(tracking_before, "AbortSlew");
            return;
        }
        const StopCheck check = arm_stop_check_locked("AbortSlew", tracking_before, slew_moved);
        ALPACA_LOG_INFO(kLogTag, "AbortSlew: the mount was told to stop (:Q#)");
        io.unlock();
        start_stop_check(check);
    }

    // RST series only (DECISIONS): :Ch# searches the home switches. The MC models without a home sensor answer
    // MethodNotImplemented once connected (CanFindHome false).
    void find_home() override {
        const ModelRow& row = model_row(options_.model);
        if (!row.rst_series) {
            check_connected_lock_free();
            throw AlpacaException(
                "FindHome is not supported by the Rainbow Astro " + std::string(row.name) + " (no home sensor)",
                AlpacaError::MethodNotImplemented);
        }
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        const GateChecks checks = gate("FindHome");
        checks.check_connected();
        checks.check_not_parked(false);
        checks.check_no_fault();
        refuse_while_goto_locked("FindHome");
        take_over_axes_locked("FindHome");
        // The home result before the search: a change counts as start evidence (DESIGN C.6 FindHome).
        const auto before =
            wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_home_result(); });
        if (is_loss(before.status) || before.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(before, "FindHome (:GH#)");
        }
        const PolledFrame frame = served_frame_locked();
        MotionPlan plan;
        plan.family = MotionFamily::Home;
        plan.who = "FindHome";
        plan.tracking_at_dispatch = frame.tracking;
        plan.start = stationary_position(frame, frame.tracking);
        if (before.ok()) {
            plan.home_before = before.value;
        }
        plan.budget = util::kMaxHomeSearchDuration;
        (void)dispatch_and_start(io, plan);
    }

    // Host-side park (DECISIONS): an Alt/Az GOTO to the SetPark position (or the configured one), then :CtL#. Park on a
    // parked mount, or during a park, is a no-op. A GOTO, FindHome or mount GOTO in flight is stopped first, inside the
    // body; running jogs and pulses get their per-axis stops here.
    void park() override {
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        check_connected();
        refuse_while_faulted_locked("Park");
        if (at_park_ || parking_) {
            // #4029: an earlier stop is not for this Park. The one of the GOTO that it replaces stays owed until the
            // park slew has gone out.
            if (at_park_ || (goto_watch_ && goto_watch_->dispatch_seq != 0)) relink_stop_.stop_sent();
            return;
        }
        const bool pre_stop = goto_or_mount_slewing_locked() || motion_slot_.live();
        take_over_axes_locked("Park");
        MotionPlan plan;
        plan.family = MotionFamily::Park;
        plan.who = "Park";
        plan.alt_az = true;
        plan.first = park_altitude_degrees_;
        plan.second = util::wrap_degrees(park_azimuth_degrees_);
        plan.target = alt_az_position(plan.first, plan.second);
        plan.pre_stop = pre_stop;
        plan.budget = util::park_time_budget();
        apply_events_locked(wire_->take_events());
        const util::MotionClaim claim = begin_motion_claim_locked(plan);
        std::array<char, 96> text{};
        std::snprintf(text.data(), text.size(), "Park: to altitude %.2f deg, azimuth %.2f deg%s", plan.first,
                      plan.second, pre_stop ? " after stopping the running GOTO" : "");
        ALPACA_LOG_INFO(kLogTag, text.data());
        io.unlock();
        start_motion_body(io, claim, plan);
    }

    // :CtA# unparks on the wire (RST-protocol.md section 6). A park in flight is stopped instead (:Q# and a verified
    // stop, as AbortSlew); a mount that is not parked is left alone.
    void unpark() override {
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        check_connected();
        refuse_while_faulted_locked("Unpark");
        if (parking_) {
            const bool dispatched = goto_watch_.has_value() && goto_watch_->dispatch_seq != 0;
            if (dispatched) {
                ++expected_mme_;
            }
            const SendResult sent = stop_motion_wire_locked();
            if (!sent.ok()) {
                if (dispatched && expected_mme_ > 0) {
                    --expected_mme_;
                }
                throw_reply_failure_locked(sent, "Unpark");
            }
            const bool slew_moved = slew_moved_locked();
            end_all_motion_locked();
            at_park_ = false;
            clear_kept_errors_locked();
            const StopCheck check = arm_stop_check_locked("Unpark", /*tracking_before=*/false, slew_moved);
            ALPACA_LOG_INFO(kLogTag, "Unpark: the park in flight was stopped");
            io.unlock();
            start_stop_check(check);
            return;
        }
        end_stop_check_locked();
        clear_kept_errors_locked();
        at_home_ = false;
        if (!at_park_) {
            return;
        }
        const SendResult sent =
            wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(true); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "Unpark");
        }
        at_park_ = false;
        polled_.write([](PolledFrame& frame) { frame.tracking = true; });
        ALPACA_LOG_INFO(kLogTag, "Unparked (:CtA#)");
    }

    // The current Alt/Az, in memory for this server run (DECISIONS; Celestron/SynScan precedent). Nothing is sent.
    void set_park() override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        refuse_while_faulted_locked("SetPark");
        refuse_while_moving_locked("SetPark");
        if (settle_.active(clock_.now())) {  // Slewing still reads true: the slew is not complete (#3921)
            throw AlpacaException("SetPark is not allowed until the settle time has ended",
                                  AlpacaError::InvalidOperation);
        }
        const PolledFrame frame = served_frame_locked();
        if (!frame.alt_az_known) {
            throw AlpacaException("SetPark: the mount has not reported its altitude and azimuth yet",
                                  AlpacaError::DriverException);
        }
        park_altitude_degrees_ = frame.altitude_degrees;
        park_azimuth_degrees_ = frame.azimuth_degrees;
        std::array<char, 96> text{};
        std::snprintf(text.data(), text.size(),
                      "SetPark: altitude %.2f deg, azimuth %.2f deg (kept until the server restarts)",
                      park_altitude_degrees_, park_azimuth_degrees_);
        ALPACA_LOG_INFO(kLogTag, text.data());
    }

    // One continuous range per axis (DECISIONS): a rate that is not a preset is written into the matching preset slot
    // and selected, and the slot is put back when the axis stops. The rate select is global on the mount, so a second
    // axis at another speed is refused (DESIGN A.6).
    void move_axis(int axis, double rate) override {
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        const bool stop = util::is_move_axis_stop(kCommandLimits, rate);
        if (!stop && std::abs(rate) < kMoveAxisMinX * kSiderealDegPerSec * (1.0 - 1e-9)) {
            std::array<char, 96> text{};
            std::snprintf(text.data(), text.size(), "MoveAxis rate must be 0 or at least %.7f deg/s",
                          kMoveAxisMinX * kSiderealDegPerSec);
            throw AlpacaException(text.data(), AlpacaError::InvalidValue);
        }
        std::optional<InitiatorScope> initiator;
        initiator.emplace(*this);
        ClientIo io(*this);
        util::check_move_axis_state(kCommandLimits, stop, gate("MoveAxis"));
        if (stop) {
            const std::optional<StopCheck> check = move_axis_stop_locked(axis);
            // ITelescopeV4 reports InvalidWhileParked even for a zero rate: the stop went out first (OS #2435).
            const bool parked = at_park_ || parking_;
            const std::string fault = polled_.fault();
            io.unlock();
            initiator.reset();
            if (check) {
                start_stop_check(*check);
            }
            if (parked) {
                throw AlpacaException("MoveAxis is not allowed while the mount is parked",
                                      AlpacaError::InvalidWhileParked);
            }
            if (!fault.empty()) {
                throw AlpacaException("MoveAxis: Rainbow Astro mount communications compromised: " + fault,
                                      AlpacaError::DriverException);
            }
            return;
        }
        start_jog_locked(io, initiator, axis, rate);
    }

    // Host-timed (the mount has no timed pulse): :RG# and the move go out now, the per-axis stop after `duration` ms
    // from pulse_slot_[axis] (DESIGN C.6 PulseGuide).
    void pulse_guide(int direction, int duration) override {
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_pulse_guide_state(kCommandLimits, PulseGateChecks{{*this, "PulseGuide"}});
        const int axis = direction >= 2 ? 0 : 1;  // 0 North, 1 South (Dec); 2 East, 3 West (RA)
        const std::uint8_t bit = axis_bit(axis);
        if (motion_owner_.slew_running() || goto_watch_.has_value()) {
            throw AlpacaException(kPulseDuringSlewText, AlpacaError::InvalidOperation);
        }
        util::refuse_pulse_in_settle_time(settle_.active(clock_.now()));
        motion_owner_.check_pulse_axis(axis);  // the owner's jog mirrors jog_[axis] (#3305)
        // The guide speed is slot 0 at its own value; a jog on the other axis through another speed would be retimed
        // by :RG# (DESIGN A.6).
        if (const auto other_slot = user_slot_locked(axis_bit(1 - axis));
            other_slot && (*other_slot != 0 || rates_.written[0].has_value())) {
            throw AlpacaException(
                "PulseGuide is not allowed while a MoveAxis drives the other axis at another speed: the mount has one "
                "speed select for both axes",
                AlpacaError::InvalidOperation);
        }
        if (duration == 0) {
            return;  // after the state checks (ascom-contract)
        }
        // The wire direction, refused while the pier side is unknown, before the CU0 restore, the earlier pulse's stop,
        // the claim and the hold. A running pulse keeps the command it started with: tracking never changes the branch.
        if (axis == 1) refresh_dec_jog_side_locked("PulseGuide");
        const Direction dir = axis == 0 ? (direction == 2 ? Direction::Positive : Direction::Negative)
                                        : dec_wire_direction(direction == 0, past_pole_or_throw_locked("PulseGuide"));
        // The guide speed is the CU0 preset at its connect-time value (GuideRate reports it). A slow MoveAxis that
        // wrote CU0 and was then ended by a stop that never put it back (AbortSlew or Tracking=true before its stop
        // check verified, or an unverified stop) leaves the jog speed there: put it back first, or refuse.
        if (rates_.written[0] && rates_.users[0] == 0) {
            (void)restore_written_presets_locked();
        }
        if (rates_.written[0]) {
            throw AlpacaException(
                "PulseGuide: the guide speed preset the driver changed for a MoveAxis could not be put back; see the "
                "log",
                AlpacaError::DriverException);
        }
        // East raises RA (:Me#), West lowers it (:Mw#) on both sides; North and South pick :Ms#/:Mn# by the pier side
        // (dec_wire_direction(), decided above before anything is sent). TODO(rainbowastro-hw): pulses of 1-14 ms are
        // sent as asked; the manual names 15 ms as the shortest effective one.
        const auto index = static_cast<std::size_t>(axis);
        const Wire w = wire();
        // A pulse still running on this axis the other way ends first; one the same way is taken over (its turn-off
        // becomes this pulse's).
        if (pulse_turn_off_owed_[index] && pulse_direction_[index] != dir) {
            const SendResult stopped =
                w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
            if (!stopped.ok()) {
                throw_reply_failure_locked(stopped, "PulseGuide (the earlier pulse's stop)");
            }
            pulse_turn_off_owed_[index] = false;
        }
        const util::MotionClaim claim =
            motion_owner_.claim(util::MotionCommand::PulseGuide, axis, kPulseDuringSlewText);
        end_stop_check_locked();
        at_home_ = false;
        const bool tracking = served_frame_locked().tracking;
        rates_.release_axes(bit);
        rates_.users[0] = static_cast<std::uint8_t>(rates_.users[0] | bit);
        // Decision 0022 rule 2: armed before the send, given back when it fails.
        pulse_hold_[index].arm(clock_.now(), std::chrono::milliseconds(duration) + kPulseGuideSettle);
        const SendResult selected =
            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.select_rate(RateSlot::Guide); });
        if (selected.ok()) rates_.selected = RateSlot::Guide;
        const auto move = [axis, dir](RainbowAstroProtocolWrapper& protocol) {
            return protocol.move(axis_of(axis), dir);
        };
        const SendResult moved = selected.ok() ? w.call(move) : selected;
        if (!moved.ok()) {
            pulse_hold_[index].clear();
            rates_.release_axes(bit);
            throw_reply_failure_locked(moved, selected.ok() ? "PulseGuide" : "PulseGuide (:RG#)");
        }
        pulse_turn_off_owed_[index] = true;
        pulse_direction_[index] = dir;
        pulse_error_[index].reset();  // this pulse owns the axis's turn-off now
        io.unlock();
        seams_.motion("pulse_before_start");
        try {
            pulse_slot_[index].start([this, axis, claim, duration, tracking](util::OperationContext& ctx) {
                run_pulse_body(ctx, axis, claim, duration, tracking);
            });
        } catch (const std::exception& e) {
            io.lock();
            std::string text = std::string("PulseGuide could not time the pulse (") + e.what() + ")";
            if (motion_owner_.stop_reason(claim) == util::StopReason::None && pulse_turn_off_owed_[index]) {
                const SendResult stopped =
                    w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
                if (stopped.ok()) {
                    pulse_turn_off_owed_[index] = false;
                    text += "; the axis was stopped";
                } else {
                    text += "; the stop failed: " + reply_reason(stopped);
                }
            }
            pulse_hold_[index].clear();
            rates_.release_axes(bit);
            ALPACA_LOG_INFO(kLogTag, text);  // rapid client commands can reach a refused start (decision 0007 rule 9)
            throw AlpacaException(text, AlpacaError::DriverException);
        }
    }

    // ── Host clock re-sync (open-astro#2419, #2480) ────────────────────────────────────────────────────────────

    // On the router's timer thread: no I/O, no join, no wait on a driver lock (decision 0006 rule 3).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        host_clock_gate_.owe(event);  // before the try_lock: a holder that lets go after it sees the flag
        drain_pending_clock_resync();
    }

protected:
    std::string fallback_unique_id() const override { return "RainbowAstro_" + std::to_string(device_number_); }

    // DeviceState's TimeSinceLastUpdate: the age of the polled frame (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return polled_.age(); }

private:
    // ── Motion helpers (DESIGN C.6, C.7) ───────────────────────────────────────────────────────────────────────

    static constexpr const char* kPulseDuringSlewText =
        "PulseGuide is not allowed while a slew, park or home is running";

    static constexpr std::uint8_t axis_bit(int axis) {
        return util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis);
    }

    static Axis axis_of(int axis) { return axis == 0 ? Axis::Primary : Axis::Secondary; }

    // Local sidereal time from the mount's clock (utc_offset_: the connect's :GC#/:GL#/:GG# read or a client's
    // UTCDate) and the mount's site, never the host clock; nullopt without either. Under mutex_ (a State lock).
    std::optional<double> mount_sidereal_hours_locked() const {
        if (!site_) return std::nullopt;
        const auto utc = utc_offset_.current(clock_.now());
        if (!utc) return std::nullopt;
        return util::local_sidereal_hours(*utc, site_->longitude_east_degrees);
    }

    // As mount_sidereal_hours_locked(), throwing InvalidOperation that names what is missing (decision 0019).
    double local_sidereal_hours_locked(const char* who) const {
        if (!site_) {
            throw AlpacaException(
                std::string(who) + " needs the site, which the mount did not report; set SiteLongitude",
                AlpacaError::InvalidOperation);
        }
        if (const auto lst = mount_sidereal_hours_locked()) return *lst;
        throw AlpacaException(std::string(who) + " needs the mount clock, which the mount did not report; set UTCDate",
                              AlpacaError::InvalidOperation);
    }

    // The Dec axis's branch from the mount: the mechanical :CY# Dec-axis angle less the :CG3# offset is past 90 degrees
    // (pierWest) or not (pierEast); nullopt while either is unread. It changes only when the Dec axis passes the pole
    // (a GOTO, a flip, a Dec jog); tracking never changes it. TODO(rainbowastro-hw): what :CY# reads past the visible
    // pole of a southern site (RST-protocol.md section 9 item 11): an angle under -90 or over 270 is not turned over.
    static std::optional<bool> dec_axis_past_pole(const PolledFrame& frame, const std::optional<double>& offset) {
        if (!frame.axis_angles || !offset) return std::nullopt;
        return frame.axis_angles->dec_axis_degrees - *offset > 90.0;
    }

    // The one source of truth for the pier side, under mutex_ (a State lock): SideOfPier and the Dec wire direction
    // both read it, so they always agree. True past the pole (pierWest), false short of it (pierEast).
    //  1. The mount's axis reading (dec_axis_past_pole()). It always wins, and pier_side_latch_ remembers it.
    //  2. While the mount has not answered :CY# or :CG3# (an MC model may never answer them, RST-protocol.md section 9
    //     item 16; a re-read after a move or a Sync failed): pier_side_latch_, the side last read, or, when none was,
    //     the hour-angle rule DestinationSideOfPier uses, on the served RA and the mount-clock sidereal time, taken
    //     when the fallback first applies. A GEM keeps its side while it tracks past the meridian (the RST tracks up to
    //     its handset limit), so a prediction made again on every call would flip SideOfPier and the Dec guide sense at
    //     hour angle 0 with no axis move. The side is predicted again only where a slew may have changed it: a GOTO,
    //     Park or FindHome that landed (a flip the mount chose included), or that failed or was stopped after the mount
    //     was seen moving (repredict_pier_side_locked()). A MoveAxis on axis 1 turns it over when it passes a pole
    //     (follow_dec_jog_locked()). A Sync moves no axis, and an RA MoveAxis and PulseGuide keep the side too. A slew
    //     the driver did not command (the handset's) can leave it wrong until the next driver slew or axis reading. One
    //     WARN per connection says the side is predicted; a reconnect logs it again, once (decision 0007 rule 9: a
    //     client can repeat it only by reconnecting).
    //  3. nullopt when neither is known (no site or no mount clock, decision 0019).
    std::optional<bool> past_pole_locked() const { return past_pole_of_locked(served_frame_locked()); }

    // past_pole_locked() on @p frame: the served one, or the one just published (publish_frame_locked(), so the latch
    // is set as each frame arrives, not at the first client read). No I/O, never throws but for logging.
    std::optional<bool> past_pole_of_locked(const PolledFrame& frame) const {
        if (const auto past = dec_axis_past_pole(frame, dec_axis_offset_)) {
            pier_side_latch_ = past;  // kept if the reading is lost later
            return past;
        }
        if (!pier_side_latch_) {
            latch_pier_side_locked(frame.ra_hours);
        }
        return pier_side_latch_;
    }

    // Under mutex_: the hour-angle prediction for @p ra_hours into pier_side_latch_, or no latch without the site or
    // the mount clock.
    void latch_pier_side_locked(double ra_hours) const {
        const auto lst = mount_sidereal_hours_locked();
        if (!lst) {
            pier_side_latch_.reset();
            return;
        }
        if (!pier_side_fallback_warned_) {
            pier_side_fallback_warned_ = true;
            ALPACA_LOG_WARN(kLogTag,
                            "The mount's Dec-axis angle is unavailable (:CY#/:CG3#); SideOfPier and the North/South "
                            "sense of PulseGuide and MoveAxis on axis 1 are predicted from the hour angle at the last "
                            "GOTO, Park or FindHome (or the connect), which is wrong after a handset slew");
        }
        pier_side_latch_ = predicted_past_pole(*lst, ra_hours);
    }

    // Under mutex_, after a GOTO, Park or FindHome ended (landed, failed or stopped): the side is predicted again from
    // the RA held now (the read-back RA of a landing or a stop; Park, an Alt/Az GOTO and a failure keep the RA the poll
    // last read). An axis reading in the held frame wins.
    void repredict_pier_side_locked() {
        const auto held = polled_.read();
        if (!held) return;
        dec_jog_watch_.reset();
        pier_side_latch_.reset();
        (void)past_pole_of_locked(held->value);
    }

    // #3986, under mutex_, before a MoveAxis on axis 1 goes out (the side is known: past_pole_or_throw_locked()).
    void watch_dec_jog_locked() {
        if (dec_jog_watch_) return;  // the last jog's, still followed
        dec_jog_watch_ =
            DecJogWatch{served_frame_locked().ra_hours, pier_side_latch_.value_or(false), clock_.now(), std::nullopt};
    }

    // #3986, under mutex_: what a new position reading says about the pole, from a MoveAxis on axis 1 until the axis
    // is at rest again. The Dec axis passing a pole (either one, in either hemisphere) puts the reported RA on the
    // other half of the hour circle, and nothing else moves it that far between two readings once the MoveAxis on
    // axis 0 is allowed for. The hour-angle rule is no substitute: after tracking past the meridian it would turn the
    // side over for a jog that passed no pole.
    // TODO(rainbowastro-hw): the RA jump at the pole was seen on the fake only. A mount that reports |Dec| over 90
    // with the RA unchanged instead (RST-protocol.md section 9 items 16 and 17) keeps the side it had.
    void follow_dec_jog_locked(const PolledFrame& frame) {
        if (!dec_jog_watch_) return;
        DecJogWatch& watch = *dec_jog_watch_;
        const auto now = clock_.now();
        const double elapsed = std::chrono::duration<double>(now - watch.seen_at).count();
        double expected = watch.ra_hours + jog_rate_[0] * elapsed / util::kPointingHoursToDegrees;
        const bool crossed = std::abs(util::shortest_ra_delta_hours(expected, frame.ra_hours)) > kPoleCrossingRaHours;
        if (crossed) {
            expected += 12.0;
            ALPACA_LOG_INFO(kLogTag, "MoveAxis took the Dec axis through the pole; the pier side changed");
        }
        watch.past_pole = crossed ? !watch.past_pole : pier_side_latch_.value_or(watch.past_pole);
        pier_side_latch_ = watch.past_pole;
        const bool ra_settled = std::abs(frame.dec_degrees) < kClearOfPoleDegrees || jog_[0];
        watch.ra_hours = ra_settled ? frame.ra_hours : expected;
        watch.seen_at = now;
        if (jog_[1]) {
            watch.quiet_since.reset();
        } else if (!watch.quiet_since) {
            watch.quiet_since = now;
        } else if (now - *watch.quiet_since >= kDecJogRunOut) {
            dec_jog_watch_.reset();
        }
    }

    // #3986, under the I/O lock: while a Dec jog is watched, a fresh position (and :CY# where :CG3# is known), so the
    // command that needs the pier side does not take the side of the last poll. Throws, with nothing else sent, when
    // the mount does not report its position.
    void refresh_dec_jog_side_locked(const char* who) {
        if (!dec_jog_watch_) return;
        const auto position = read_equatorial_locked(who);
        if (!position) {
            throw AlpacaException(std::string(who) +
                                      ": the mount did not report its position after the MoveAxis on axis 1, so the "
                                      "driver cannot tell the pier side; try again",
                                  AlpacaError::DriverException);
        }
        std::optional<AxisAngles> angles;
        if (dec_axis_offset_) {
            const auto read =
                wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_axis_angles(); });
            if (is_loss(read.status)) throw_reply_failure_locked(read, std::string(who) + " (:CY#)");
            if (read.ok()) angles = read.value;
        }
        polled_.write([&](PolledFrame& frame) {
            frame.ra_hours = position->position.ra_hours;
            frame.dec_degrees = position->position.dec_degrees;
            frame.axis_angles = angles;
        });
        follow_dec_jog_locked(served_frame_locked());
    }

    // #3986, under the I/O lock, before a command that moves the reported RA with no axis (a Sync, the mount clock,
    // the site): the watched Dec jog is read a last time, then no longer followed.
    void end_dec_jog_watch_locked(const char* who) {
        refresh_dec_jog_side_locked(who);
        dec_jog_watch_.reset();
    }

    // Under mutex_: whether past_pole_locked() answers from the mount's axis reading (Action("motionsafety")
    // pier_side_source "mechanical"), from the held frame (no I/O, no throw).
    bool pier_side_mechanical_locked() const {
        const auto held = polled_.read();
        return held && dec_axis_past_pole(held->value, dec_axis_offset_).has_value();
    }

    // The hour-angle rule (DestinationSideOfPier, and past_pole_locked() without the axis reading): a target east of
    // the meridian lands past the pole (pierWest), one on or west of it short of the pole (pierEast).
    static bool predicted_past_pole(double lst_hours, double ra_hours) {
        return util::pier_side_for_hour_angle(util::shortest_ra_delta_hours(lst_hours, ra_hours)) == 1;
    }

    // The wire direction that moves Declination north (sky_north) or south. RST-135 ConformU 2026-12-21, firmware
    // 260319, 45.9 N: :Ms# raised Dec past the pole (pierWest, hour angles -9 and -3) and lowered it short of the
    // pole (pierEast, +9 and +3). The vendor (always :Ms#) and INDI (always :Mn#) are each right on one side.
    // TODO(rainbowastro-hw): PulseGuide North/South and MoveAxis axis 1 are unverified south of the equator
    // (RST-protocol.md section 9 item 11). The same rule is applied there, and the connect logs a WARN for a southern
    // site: if the firmware does not mirror the Dec axis there, both are reversed (a guider calibration absorbs that,
    // a client's North button and ConformU's MoveAxis checks do not).
    static constexpr Direction dec_wire_direction(bool sky_north, bool past_pole) {
        return sky_north == past_pole ? Direction::Positive : Direction::Negative;
    }

    // Under the state lock (as served_frame_locked()). Throws when the side is unknown even from the hour angle: a
    // guess is wrong on one side, and guiding the wrong way raises no error anywhere.
    bool past_pole_or_throw_locked(const char* who) const {
        if (const auto past = past_pole_locked()) return *past;
        throw AlpacaException(std::string(who) +
                                  " cannot move Declination: the mount has not reported its Dec-axis angle (:CY#) and "
                                  "offset (:CG3#), and without the site or the mount clock the driver cannot predict "
                                  "the pier side either, so it cannot tell which way north is",
                              AlpacaError::DriverException);
    }

    static bool same_rate(double a, double b) { return std::abs(a - b) < 1e-6; }

    // The Alt/Az of a horizontal GOTO as the landing gate's position: azimuth / 15 in the hours field and altitude in
    // the degrees field. util::LandingGate takes the distance on the sky (util::landing_miss_arcsec), so a large
    // azimuth difference near the zenith is a short miss (#4147), and azimuth wraps at 360 as RA wraps at 24 h.
    static util::MountPosition alt_az_position(double altitude, double azimuth) {
        return util::MountPosition{util::wrap_degrees(azimuth) / util::kPointingHoursToDegrees, altitude};
    }

    // The position that stands still while the mount does not move: RA/Dec while it tracks, Alt/Az while it does not.
    static std::optional<util::MountPosition> stationary_position(const PolledFrame& frame, bool tracking) {
        if (tracking) {
            return util::MountPosition{frame.ra_hours, frame.dec_degrees};
        }
        return frame.alt_az_known ? std::optional(alt_az_position(frame.altitude_degrees, frame.azimuth_degrees))
                                  : std::nullopt;
    }

    std::pair<double, double> target_or_throw(const char* who) const {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();  // before the unset target (#2075)
        if (!target_ra_ || !target_dec_) {
            throw AlpacaException::asked_too_early(std::string(who) +
                                                   " needs TargetRightAscension and TargetDeclination; set both first");
        }
        return {*target_ra_, *target_dec_};
    }

    // The MoveAxis maximum (the CU3 preset) in deg/s, the slew deadline's rate; nullopt when unread.
    std::optional<double> max_slew_rate_locked() const {
        return rates_.known[3] ? std::optional(rates_.baseline[3] * kSiderealDegPerSec) : std::nullopt;
    }

    // ── Ownership ──

    // A body owns its motion while the session is up, its slot has not stopped it and no newer claim or stop reached
    // its axes. Under mutex_.
    bool owns_motion_locked(const util::MotionClaim& claim, const util::OperationContext& ctx) const {
        return connected_.load() && published_connected_.load() && link_alive() &&
               ctx.stop_reason() == util::StopReason::None &&
               motion_owner_.stop_reason(claim) == util::StopReason::None;
    }

    bool watch_is_locked(const util::MotionClaim& claim) const {
        return goto_watch_.has_value() && goto_watch_->claim.axes == claim.axes &&
               goto_watch_->claim.generation == claim.generation;
    }

    // Ends the watch of the driver's GOTO, Park or FindHome; PulseGuide is accepted again (util::MotionOwner). Every
    // path that drops the watch comes here. Under mutex_.
    void drop_goto_watch_locked() {
        if (goto_watch_) {
            motion_owner_.finished(goto_watch_->claim);
            goto_watch_.reset();
        }
    }

    // A driver GOTO, Park or FindHome in flight, or a GOTO the mount reports. Under mutex_.
    bool goto_or_mount_slewing_locked() const {
        if (goto_watch_.has_value()) {
            return true;
        }
        const auto frame = polled_.read();
        return frame.has_value() && frame->value.mount_slewing;
    }

    // #4122: whether the next Connect must send the stop of an AbortSlew again when this session ends before a check
    // has verified it: any motion but a guide pulse, which is short and ends by itself, so that later stop could only
    // end a slew that another client started since. A pulse whose turn-off did not go out (pulse_error_) does not end
    // by itself. The check of a stop that is not owed (stop_hold_, stop_slot_) is no motion. Under mutex_.
    bool stop_to_owe_locked() const {
        return relink_stop_.stop_owed() || motion_slot_.running() || parking_ || slew_hold_.active(clock_.now()) ||
               jog_[0] || jog_[1] || pulse_error_[0].has_value() || pulse_error_[1].has_value() ||
               goto_or_mount_slewing_locked();
    }

    // Whether the slew running now was seen moving the mount: the driver's own (GotoWatch::moved), or a GOTO the mount
    // reports. A stop before that leaves the pier side as it was. Under mutex_.
    bool slew_moved_locked() const {
        if (goto_watch_ && goto_watch_->moved) {
            return true;
        }
        const auto frame = polled_.read();
        return frame.has_value() && frame->value.mount_slewing;
    }

    // GOTO while GOTO is refused (DECISIONS): the driver's own, or one the mount runs that the driver did not start
    // (a stop check of the driver's own is not one). Under mutex_.
    void refuse_while_goto_locked(const char* who) const {
        if (goto_watch_.has_value() || motion_slot_.live()) {
            throw AlpacaException(std::string(who) + " is not allowed while a GOTO is running",
                                  AlpacaError::InvalidOperation);
        }
        const auto frame = polled_.read();
        if (frame.has_value() && frame->value.mount_slewing && !stop_slot_.live() && !stop_hold_.active(clock_.now())) {
            throw AlpacaException(std::string(who) +
                                      " is not allowed while the mount runs a GOTO it was given elsewhere (hand "
                                      "controller or another program)",
                                  AlpacaError::InvalidOperation);
        }
    }

    // The kept failures a new motion command clears (DESIGN C.7, ascom-contract "until the next command"): Slewing is
    // the completion property every motion shares, so a GOTO, Park, FindHome, Unpark, AbortSlew or a MoveAxis on
    // either axis ends every kept failure, a MoveAxis cap's included (the iOptron precedent clears its cap text on
    // every initiator). Otherwise a slew that lands would read as failed. The same commands end the settle time
    // (decision 0022 rule 6), and so do a MoveAxis stop of an idle axis and the end of the session. A PulseGuide does
    // not: it is refused until the settle time has ended.
    void clear_kept_errors_locked() {
        motion_error_.reset();
        stop_error_.reset();
        cap_error_ = {std::nullopt, std::nullopt};
        settle_.clear();
    }

    // Under mutex_: a failed body keeps its error for Slewing (and AtPark / AtHome), ends its watch and its hold. A
    // failure the client caused (a target the mount refused at its altitude limits) is logged at INFO, never WARN, so
    // a client cannot fill the log by repeating it (decision 0007 rule 9).
    void keep_motion_failure_locked(const util::MotionClaim& claim, MotionFamily family, const std::string& text,
                                    bool client_caused = false) {
        if (!watch_is_locked(claim)) {
            return;  // AbortSlew, a newer command or a disconnect owns the mount now
        }
        motion_error_ = KeptMotionError{family, text};
        const bool moved = goto_watch_.has_value() && goto_watch_->moved;
        drop_goto_watch_locked();
        if (moved) {
            repredict_pier_side_locked();  // a slew that failed on the way may have changed the side
        }
        slew_hold_.clear();
        parking_ = false;
        if (client_caused) {
            ALPACA_LOG_INFO(kLogTag, text);
        } else {
            ALPACA_LOG_WARN(kLogTag, text);
        }
    }

    void keep_motion_failure(const util::MotionClaim& claim, MotionFamily family, const std::string& text,
                             bool client_caused = false) {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        keep_motion_failure_locked(claim, family, text, client_caused);
    }

    // :Q# for a motion other than a guide pulse alone (stop_to_owe_locked()). The stop is owed until a check verifies
    // it, sent or not (relink_stop_, #4029).
    SendResult stop_motion_wire_locked() {
        const auto owe = [this](SendResult sent) {
            relink_stop_.owe(sent.ok() ? std::optional(clock_.now()) : std::nullopt);
            return sent;
        };
        return owe(wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_all(); }));
    }

    // A verified stop the driver's own :Q# made: an MME read within kExpectedMmeWindow from now is still its own. A
    // stop that a newer owner of the mount sent meanwhile stays owed.
    void note_driver_stop_verified(const util::OperationContext& ctx, const util::MotionClaim& claim) {
        seams_.motion("driver_stop_verified");
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (owns_motion_locked(claim, ctx)) relink_stop_.stop_sent();
        if (expected_mme_ > 0) {
            expected_mme_window_.arm(clock_.now(), kExpectedMmeWindow);
        }
    }

    // ── Reads under the I/O lock (mutex_ dropped for each exchange; a lost link throws NotConnected) ──

    std::optional<util::PositionReading> read_equatorial_locked(const std::string& who) {
        const Wire w = wire();
        const auto ra = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_right_ascension(); });
        if (is_loss(ra.status) || ra.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(ra, who + " (:GR#)");
        }
        const auto dec = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_declination(); });
        if (is_loss(dec.status) || dec.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(dec, who + " (:GD#)");
        }
        if (!ra.ok() || !dec.ok()) {
            return std::nullopt;
        }
        return util::PositionReading{{ra.value, dec.value}, clock_.now()};
    }

    // Alt/Az as alt_az_position() maps it.
    std::optional<util::PositionReading> read_horizontal_locked(const std::string& who) {
        const Wire w = wire();
        const auto alt = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_altitude(); });
        if (is_loss(alt.status) || alt.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(alt, who + " (:GA#)");
        }
        const auto az = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_azimuth(); });
        if (is_loss(az.status) || az.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(az, who + " (:GZ#)");
        }
        if (!alt.ok() || !az.ok()) return std::nullopt;
        return util::PositionReading{alt_az_position(alt.value, az.value), clock_.now()};
    }

    std::optional<bool> read_slewing_locked(const std::string& who) {
        const auto cl = wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_slewing(); });
        if (is_loss(cl.status) || cl.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(cl, who + " (:CL#)");
        }
        if (!cl.ok()) {
            return std::nullopt;
        }
        note_cl_sample_locked(cl.value, cl.seq);
        return cl.value;
    }

    // :CL# as a stop check's status reading; nullopt when it did not answer.
    std::optional<util::MotionStatusReading> read_status_locked(const std::string& who) {
        const auto slewing = read_slewing_locked(who);
        if (!slewing) return std::nullopt;
        return util::MotionStatusReading{*slewing, clock_.now()};
    }

    // Under mutex_: a :CL# sample of the watched GOTO, Park or FindHome, applied only when it was read after the
    // dispatch (B.4): a CL0 before the first CL1 of this GOTO is ignored (RST-protocol.md section 5).
    void note_cl_sample_locked(bool slewing, std::uint64_t seq) {
        if (!goto_watch_ || goto_watch_->dispatch_seq == 0 || seq <= goto_watch_->dispatch_seq) {
            return;
        }
        if (slewing) {
            goto_watch_->cl_seen = true;
        } else if (goto_watch_->cl_seen) {
            goto_watch_->cl_ended = true;
        }
    }

    // ── Taking over the axes for a GOTO, Park or FindHome ──

    // Under the I/O lock, before the claim: the pulses and jogs a both-axes motion supersedes get their per-axis
    // stops first (SS:42, ZWO #2408), their slots, holds and caps end, and the presets they wrote are put back. The
    // pre-jog Tracking state is not put back here: the slew's own Tracking precondition (true for an equatorial GOTO,
    // false for an Alt/Az one) has already been checked against what the client reads.
    void take_over_axes_locked(const char* who) {
        const Wire w = wire();
        for (int axis = 0; axis < 2; ++axis) {
            const auto index = static_cast<std::size_t>(axis);
            if (pulse_turn_off_owed_[index] || jog_[index]) {
                const SendResult stopped =
                    w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
                if (!stopped.ok()) {
                    throw_reply_failure_locked(stopped, std::string(who) + ": the stop of the running " +
                                                            (jog_[index] ? "MoveAxis" : "PulseGuide"));
                }
                pulse_turn_off_owed_[index] = false;
                owe_second_limit_stop_locked(axis);
                end_jog_locked(axis);
            }
            pulse_slot_[index].cancel();
            pulse_hold_[index].clear();
            pulse_error_[index].reset();
        }
        move_axis_cap_.cancel_all();
        rates_.release_axes(util::MotionOwner::kBothAxes);
        tracking_before_move_.reset();
        (void)restore_written_presets_locked();  // a failed restore stays owed (A.6)
    }

    // Under mutex_, after a :Q# went out: every driver motion ends (AbortSlew, a MoveAxis stop that ends a GOTO, an
    // Unpark of a park in flight). The :Q# stopped both axes, so no pulse owes a turn-off.
    void end_all_motion_locked() {
        motion_owner_.cancel(util::MotionOwner::kBothAxes);
        drop_goto_watch_locked();
        motion_slot_.cancel();
        move_axis_cap_.cancel_all();
        for (std::size_t axis = 0; axis < 2; ++axis) {
            pulse_slot_[axis].cancel();
            pulse_hold_[axis].clear();
        }
        pulse_turn_off_owed_ = {false, false};
        pulse_error_ = {std::nullopt, std::nullopt};
        jog_ = {false, false};
        jog_rate_ = {0.0, 0.0};
        rates_.release_axes(util::MotionOwner::kBothAxes);
        tracking_before_move_.reset();
        parking_ = false;
        slew_hold_.clear();
        at_home_ = false;
    }

    // The Tracking a stop should leave: the pre-jog state while a jog runs, else what the client reads now.
    bool tracking_before_stop_locked() const {
        if (tracking_before_move_) {
            return *tracking_before_move_;
        }
        const auto frame = polled_.read();
        return frame.has_value() && frame->value.tracking;
    }

    // ── GOTO, Park and FindHome: dispatch ──

    util::MotionClaim start_equatorial_goto(double ra, double dec, const char* who) {
        util::check_equatorial_slew_arguments(ra, dec, who);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, who}});
        refuse_while_goto_locked(who);
        target_ra_ = ra;  // both, once the checks passed (AC:66-67)
        target_dec_ = dec;
        take_over_axes_locked(who);
        const PolledFrame frame = served_frame_locked();
        MotionPlan plan;
        plan.family = MotionFamily::Goto;
        plan.who = who;
        plan.first = ra;
        plan.second = dec;
        plan.target = util::MountPosition{ra, dec};
        plan.tracking_at_dispatch = frame.tracking;
        plan.start = stationary_position(frame, frame.tracking);
        const double distance =
            util::angular_separation_arcsec(frame.ra_hours * util::kPointingHoursToDegrees, frame.dec_degrees,
                                            ra * util::kPointingHoursToDegrees, dec) /
            3600.0;
        plan.budget = util::slew_time_budget(distance, max_slew_rate_locked());
        ALPACA_LOG_INFO(kLogTag, std::string(who) + " to " + format_position(ra, dec));
        return dispatch_and_start(io, plan);
    }

    util::MotionClaim start_alt_az_goto(double altitude, double azimuth, const char* who) {
        util::check_alt_az_arguments(kCommandLimits, altitude, azimuth, who);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_alt_az_slew_state(kCommandLimits, gate(who));
        refuse_while_goto_locked(who);
        take_over_axes_locked(who);
        const PolledFrame frame = served_frame_locked();
        MotionPlan plan;
        plan.family = MotionFamily::Goto;
        plan.who = who;
        plan.alt_az = true;
        plan.first = altitude;
        plan.second = util::wrap_degrees(azimuth);
        plan.target = alt_az_position(altitude, azimuth);
        plan.tracking_at_dispatch = frame.tracking;
        plan.start = stationary_position(frame, frame.tracking);
        double distance = -1.0;  // no Alt/Az in the frame yet: slew_time_budget() gives the kMaxSlewDuration cap
        if (frame.alt_az_known) {
            distance =
                util::angular_separation_arcsec(frame.azimuth_degrees, frame.altitude_degrees, plan.second, altitude) /
                3600.0;
        }
        plan.budget = util::slew_time_budget(distance, max_slew_rate_locked());
        std::array<char, 96> text{};
        std::snprintf(text.data(), text.size(), "%s to altitude %.4f deg, azimuth %.4f deg", who, altitude,
                      plan.second);
        ALPACA_LOG_INFO(kLogTag, text.data());
        return dispatch_and_start(io, plan);
    }

    // Under the client I/O lock: claims both axes, sends the GOTO (or :Ch#), lets go of the I/O lock and starts the
    // body. A send that fails gives the claim and the hold back and throws: nothing moved.
    util::MotionClaim dispatch_and_start(ClientIo& io, MotionPlan& plan) {
        apply_events_locked(wire_->take_events());  // read before this dispatch: they belong to no new claim (B.4)
        const util::MotionClaim claim = begin_motion_claim_locked(plan);
        try {
            send_motion_locked(claim, plan);
        } catch (...) {
            if (watch_is_locked(claim)) {
                drop_goto_watch_locked();
                slew_hold_.clear();
                parking_ = false;
            }
            throw;
        }
        io.unlock();
        start_motion_body(io, claim, plan);
        return claim;
    }

    // Under mutex_: the claim of a GOTO, Park or FindHome (both axes; supersedes everything on them), its watch and
    // its start grace. Slewing reads true from here (decision 0022 rule 2).
    util::MotionClaim begin_motion_claim_locked(const MotionPlan& plan) {
        const bool moved = slew_moved_locked();  // Park over a running GOTO: that GOTO's move still counts
        drop_goto_watch_locked();
        const util::MotionClaim claim = motion_owner_.claim(util::MotionCommand::Slew);
        end_stop_check_locked();
        clear_kept_errors_locked();
        at_home_ = false;
        if (plan.family == MotionFamily::Park) {
            parking_ = true;
        }
        GotoWatch watch;
        watch.claim = claim;
        watch.family = plan.family;
        watch.target = plan.target;
        watch.alt_az = plan.alt_az;
        watch.moved = moved;
        goto_watch_ = watch;
        slew_hold_.arm(clock_.now(), plan.family == MotionFamily::Home ? kHomeStartGrace : kSlewStartGrace);
        return claim;
    }

    // Under the I/O lock: one sequence, :Sr (ack), :Sd (ack), :MS#; or :Sa, :Sz, :MA#; or :Ch#. Each wire turn checks
    // the claim first (send gate). The dispatch's wire sequence and time start the watch, the deadline and the grace.
    void send_motion_locked(const util::MotionClaim& claim, MotionPlan& plan) {
        const Wire w = wire();
        // Every taker of the claim (AbortSlew, Park, Disconnect) waits for the I/O lock this dispatch holds, so the
        // gate and the check after it only fail closed should that ever change.
        const auto gated = [&](const char* what, const auto& send) -> SendResult {
            const std::string late = plan.who + ": a newer command took over before " + what + " went out";
            const bool superseded =
                !watch_is_locked(claim) || motion_owner_.stop_reason(claim) != util::StopReason::None;
            if (superseded) throw AlpacaException(late, AlpacaError::InvalidOperation);
            const SendResult sent = w.call(send);
            if (sent.ok()) {
                return sent;
            }
            if (sent.status == ExchangeStatus::Refused) {
                throw AlpacaException(plan.who + ": the mount refused the target", AlpacaError::DriverException);
            }
            if (sent.status == ExchangeStatus::NoReply) {
                // TODO(rainbowastro-hw): whether the '1' ack comes on WiFi and on every firmware; without it every
                // GOTO fails closed here (RST-protocol.md section 9).
                throw AlpacaException(plan.who + ": the mount did not acknowledge the target",
                                      AlpacaError::DriverException);
            }
            throw_reply_failure_locked(sent, plan.who + " (" + what + ")");
        };
        const double first = plan.first;
        const double second = plan.second;
        SendResult dispatched;
        if (plan.family == MotionFamily::Home) {
            dispatched = gated(":Ch#", [](RainbowAstroProtocolWrapper& protocol) { return protocol.find_home(); });
        } else if (plan.alt_az) {
            (void)gated(":Sa",
                        [first](RainbowAstroProtocolWrapper& protocol) { return protocol.set_target_altitude(first); });
            (void)gated(
                ":Sz", [second](RainbowAstroProtocolWrapper& protocol) { return protocol.set_target_azimuth(second); });
            dispatched =
                gated(":MA#", [](RainbowAstroProtocolWrapper& protocol) { return protocol.goto_horizontal(); });
        } else {
            (void)gated(":Sr",
                        [first](RainbowAstroProtocolWrapper& protocol) { return protocol.set_target_ra(first); });
            (void)gated(":Sd",
                        [second](RainbowAstroProtocolWrapper& protocol) { return protocol.set_target_dec(second); });
            dispatched =
                gated(":MS#", [](RainbowAstroProtocolWrapper& protocol) { return protocol.goto_equatorial(); });
        }
        const std::string taken = plan.who + ": a newer command took over the mount";
        if (!watch_is_locked(claim) || !goto_watch_) throw AlpacaException(taken, AlpacaError::InvalidOperation);
        const auto now = clock_.now();
        goto_watch_->dispatch_seq = dispatched.seq;
        plan.dispatched_at = now;
        plan.deadline.arm(now, plan.budget);
        slew_hold_.arm(now, plan.family == MotionFamily::Home ? kHomeStartGrace : kSlewStartGrace);
        relink_stop_.stop_sent();  // #4029: a stop from before it is not for this motion
    }

    // With the client I/O lock released (`io` is re-taken only for a refused start): the body on motion_slot_. A
    // refused start stops the mount and publishes the AbortSlew state (decision 0006, start_slew_body pattern).
    // initiator_mutex_ stays held, so no other initiator's body can start between this claim and this start.
    void start_motion_body(ClientIo& io, const util::MotionClaim& claim, const MotionPlan& plan) {
        seams_.motion("goto_before_start");
        try {
            motion_slot_.start([this, claim, plan](util::OperationContext& ctx) { run_motion_body(ctx, claim, plan); });
        } catch (const std::exception& e) {
            io.lock();
            std::string text = plan.who + ": the motion could not start (" + e.what() + ")";
            if (watch_is_locked(claim)) {
                const bool dispatched = goto_watch_->dispatch_seq != 0;
                if (dispatched) {
                    ++expected_mme_;
                }
                const SendResult sent = stop_motion_wire_locked();
                text += sent.ok() ? std::string("; the mount was stopped") : "; the stop failed: " + reply_reason(sent);
                motion_owner_.cancel(util::MotionOwner::kBothAxes);
                drop_goto_watch_locked();
                slew_hold_.clear();
                parking_ = false;
            }
            ALPACA_LOG_INFO(kLogTag, text);  // rapid client commands can reach a refused start (decision 0007 rule 9)
            throw AlpacaException(text, AlpacaError::DriverException);
        }
    }

    // A synchronous slew: waits on the task clock, with no driver lock held, until its body ends, then until the
    // settle time ends; the body's failure is the call's. An AbortSlew from another client ends the wait without an
    // error, and so does a motion command in the settle time. NotConnected when the session ended meanwhile, also
    // when a reconnect has started another one: the slew belonged to the old one (#3921).
    void wait_for_motion(const util::MotionClaim& claim) {
        std::optional<std::uint64_t> session;
        for (;;) {
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                check_connected();
                if (session.value_or(session_) != session_) {
                    throw AlpacaException(
                        "The connection to the Rainbow Astro mount was replaced while the slew was awaited",
                        AlpacaError::NotConnected);
                }
                session = session_;
                if (!watch_is_locked(claim)) {
                    if (motion_error_ && motion_error_->family == MotionFamily::Goto) {
                        throw AlpacaException(motion_error_->text, AlpacaError::DriverException);
                    }
                    if (!settle_.active(clock_.now())) return;
                }
            }
            clock_.sleep_for(kMotionBodyPoll);
        }
    }

    // ── GOTO, Park and FindHome: the body ──

    // On motion_slot_. Every wire turn re-checks the claim and the watch under mutex_; a body that no longer owns the
    // mount returns sending nothing (decision 0006 rule 6). An exception while it still owns the mount is kept as its
    // failure, so Slewing never stays true on a body that is gone.
    void run_motion_body(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& planned) {
        MotionPlan plan = planned;
        try {
            MmeToken mme;
            const util::StopVerifyHooks hooks = motion_stop_hooks(ctx, claim, plan.who, mme);
            if (plan.pre_stop) {
                if (!run_pre_stop(ctx, claim, plan, hooks)) {
                    return;
                }
                mme.armed = false;  // that MME was consumed; a deadline stop of the park slew owes its own token
            }
            if (plan.family == MotionFamily::Park && !dispatch_park(ctx, claim, plan)) {
                return;
            }
            watch_motion(ctx, claim, plan, hooks);
        } catch (const std::exception& e) {
            const std::string what = e.what();
            keep_motion_failure(claim, plan.family,
                                what.rfind(plan.who, 0) == 0 ? what : plan.who + " failed: " + what);
        } catch (...) {
            keep_motion_failure(claim, plan.family, plan.who + " failed");
        }
    }

    // Whether a body's verified stop has already raised expected_mme_ for its :Q#. A struct, not a bare bool, because
    // the stop hooks hold it by reference across the body's calls.
    struct MmeToken {
        bool armed = false;
    };

    // The verified stop of a body (a deadline, a GOTO that never started, the Park pre-stop): :Q# with the
    // expected-MME token armed once, :CL# for the status and live :GR#/:GD# for stillness.
    // `hooks` by value, filled in place (callers pass none): the closing brace has no cleanup of its own.
    util::StopVerifyHooks motion_stop_hooks(util::OperationContext& ctx, const util::MotionClaim& claim,
                                            const std::string& who, MmeToken& mme, util::StopVerifyHooks hooks = {}) {
        hooks.send_stop = [this, &ctx, claim, who, &mme] { send_motion_stop(ctx, claim, who, mme); };
        hooks.read_status = [this, &ctx, claim, who] { return read_motion_status(ctx, claim, who); };
        hooks.read_position = [this, &ctx, claim, who] {
            seams_.motion("driver_stop_read_position");
            return read_motion_position(ctx, claim, who);
        };
        hooks.resend_deferred = [this] { return initiators_waiting_.load() > 0; };
        return hooks;
    }

    void send_motion_stop(const util::OperationContext& ctx, const util::MotionClaim& claim, const std::string& who,
                          MmeToken& mme) {
        ClientIo io(*this);
        if (!owns_motion_locked(claim, ctx)) return;
        if (!mme.armed) {
            ++expected_mme_;
            mme.armed = true;
        }
        const SendResult sent = stop_motion_wire_locked();
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, who + " stop");
        }
    }

    std::optional<util::MotionStatusReading> read_motion_status(const util::OperationContext& ctx,
                                                                const util::MotionClaim& claim,
                                                                const std::string& who) {
        ClientIo io(*this);
        if (!owns_motion_locked(claim, ctx)) return std::nullopt;
        return read_status_locked(who);
    }

    std::optional<util::PositionReading> read_motion_position(const util::OperationContext& ctx,
                                                              const util::MotionClaim& claim, const std::string& who) {
        ClientIo io(*this);
        if (!owns_motion_locked(claim, ctx)) return std::nullopt;
        return read_equatorial_locked(who);
    }

    // Park over a running GOTO, FindHome or mount GOTO: :Q#, verified, before the park slew (OS:930-987 #1430).
    bool run_pre_stop(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                      const util::StopVerifyHooks& hooks) {
        try {
            if (!util::run_verified_stop(ctx, clock_, hooks)) {
                return false;
            }
        } catch (const AlpacaException& e) {
            keep_motion_failure(claim, plan.family, plan.who + " failed: " + e.what());
            return false;
        }
        note_driver_stop_verified(ctx, claim);
        return true;
    }

    // Park's dispatch, from its body: :Sa, :Sz, :MA# as one I/O sequence after the mailbox is drained (B.4).
    // TODO(rainbowastro-hw): the Tracking state after :MA# (RST-protocol.md section 9 #9); the body sends :CtL# once
    // the mount is still at the park position.
    bool dispatch_park(util::OperationContext& ctx, const util::MotionClaim& claim, MotionPlan& plan) {
        ClientIo io(*this);
        if (!owns_motion_locked(claim, ctx) || !watch_is_locked(claim)) {
            return false;
        }
        apply_events_locked(wire_->take_events());
        if (const auto frame = polled_.read()) {
            plan.tracking_at_dispatch = frame->value.tracking;
            plan.start = stationary_position(frame->value, frame->value.tracking);
        }
        send_motion_locked(claim, plan);
        return true;
    }

    enum class TickAction : std::uint8_t { Continue, Return, Land, Fail, StopAndFail };

    struct TickOutcome {
        TickAction action = TickAction::Continue;
        std::string text;
        bool client_caused = false;  // a Fail the client's own target caused: logged at INFO (decision 0007 rule 9)
    };

    // What the body has seen of its motion so far.
    struct WatchProgress {
        bool started = false;
        bool ended = false;
        bool homing_seen = false;  // :AH# read 1 after the dispatch
        bool unknown_end_logged = false;
        std::optional<util::LandingGate> landing;
        std::optional<util::LandingGate> start_check;
        std::optional<util::PositionReading> landed_at;
    };

    // The body's loop: every kMotionBodyPoll one tick under the I/O lock, then the deadline (util::kMaxSlewDuration
    // cap, park_time_budget(), kMaxHomeSearchDuration) with no lock held.
    void watch_motion(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                      const util::StopVerifyHooks& hooks) {
        WatchProgress progress;
        const std::string deadline_text =
            plan.who + " failed: " +
            (plan.family == MotionFamily::Home ? std::string("the home search") : std::string("the slew")) +
            " did not end within " +
            std::to_string(std::chrono::duration_cast<std::chrono::seconds>(plan.budget).count()) +
            " s; the driver stopped the mount";
        for (;;) {
            if (!ctx.wait_for(kMotionBodyPoll)) {
                return;  // AbortSlew, Park over it, a disconnect: the canceller owns the mount
            }
            seams_.motion("goto_body_tick");
            const TickOutcome outcome = plan.family == MotionFamily::Home ? home_tick(ctx, claim, plan, progress)
                                                                          : goto_tick(ctx, claim, plan, progress);
            if (outcome.action == TickAction::Return) return;  // superseded or disconnected since the wait
            if (outcome.action != TickAction::Continue) {
                if (outcome.action == TickAction::Land) {
                    land_motion(ctx, claim, plan, progress);
                } else if (outcome.action == TickAction::Fail) {
                    keep_motion_failure(claim, plan.family, outcome.text, outcome.client_caused);
                } else {
                    stop_and_fail(ctx, claim, plan, hooks, outcome.text);
                }
                return;
            }
            try {
                if (!util::enforce_motion_deadline(ctx, clock_, plan.deadline, hooks, deadline_text)) return;
            } catch (const AlpacaException& e) {
                if (e.what() == deadline_text) {
                    note_driver_stop_verified(ctx, claim);
                }
                keep_motion_failure(claim, plan.family, e.what());
                return;
            }
        }
    }

    void stop_and_fail(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                       const util::StopVerifyHooks& hooks, const std::string& text) {
        try {
            if (!util::run_verified_stop(ctx, clock_, hooks)) {
                return;
            }
            note_driver_stop_verified(ctx, claim);
            keep_motion_failure(claim, plan.family, text + "; the driver stopped the mount");
        } catch (const AlpacaException& e) {
            keep_motion_failure(claim, plan.family, text + "; " + e.what());
        }
    }

    // One tick of a GOTO or Park, under the I/O lock: :CL#, the mailbox, then the position when the start or the
    // landing needs it. Started = an MM, a CL1 or the position moved, all read after the dispatch; ended = MM0, or CL
    // 1 -> 0. The landing is read from the device (util::LandingGate), never from a window (decision 0022).
    TickOutcome goto_tick(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                          WatchProgress& progress) {
        ClientIo io(*this);
        const auto owned = [&] { return owns_motion_locked(claim, ctx) && watch_is_locked(claim); };
        if (!owned()) return {TickAction::Return, {}};
        (void)read_slewing_locked(plan.who);
        apply_events_locked(wire_->take_events());
        if (!owned() || !goto_watch_.has_value()) return {TickAction::Return, {}};
        if (stop_waiting_.load() > 0) return {};  // AbortSlew waits for the I/O lock: give it at once
        if (const auto end = goto_watch_->goto_end) {
            switch (*end) {
                case GotoEnd::Done:
                    progress.ended = true;
                    break;
                case GotoEnd::BelowLimit:
                    // TODO(rainbowastro-hw): the MML/MMU codes and whether a refused GoTo answers at once (section 9
                    // #8).
                    return {TickAction::Fail,
                            plan.who + " failed: the mount refused the target (below the lower altitude limit)", true};
                case GotoEnd::AboveLimit:
                    return {TickAction::Fail,
                            plan.who + " failed: the mount refused the target (above the upper altitude limit)", true};
                case GotoEnd::Cancelled:
                    return {TickAction::Fail, plan.who +
                                                  " failed: the GOTO was cancelled at the mount (hand controller or "
                                                  "another program)"};
                case GotoEnd::Unknown:
                    if (!progress.unknown_end_logged) {
                        progress.unknown_end_logged = true;
                        ALPACA_LOG_INFO(kLogTag, plan.who +
                                                     ": the mount sent an unknown GOTO end code; waiting for "
                                                     ":CL# and the position");
                    }
                    break;
            }
        }
        if (goto_watch_->cl_ended) {
            progress.ended = true;
        }
        progress.started = progress.started || progress.ended || goto_watch_->cl_seen;
        goto_watch_->moved = goto_watch_->moved || progress.started;
        const auto now = clock_.now();
        if (progress.ended) {
            if (!progress.landing) {
                progress.landing.emplace(plan.target, now);
            }
            const auto position = plan.alt_az ? read_horizontal_locked(plan.who) : read_equatorial_locked(plan.who);
            switch (progress.landing->feed(position)) {
                case util::Landing::Landed:
                    progress.landed_at = position;
                    return {TickAction::Land, {}};
                case util::Landing::FarMiss: {
                    std::array<char, 32> arcmin{};
                    // A far miss is only ever judged on a reading, so the position is always there.
                    const double miss_arcsec =
                        position ? util::landing_miss_arcsec(position->position, plan.target) : 0.0;
                    std::snprintf(arcmin.data(), arcmin.size(), "%.1f", miss_arcsec / 60.0);
                    return {TickAction::Fail,
                            plan.who + " failed: the mount landed " + arcmin.data() + " arcmin from the target"};
                }
                case util::Landing::Settling:
                    return {};
            }
        }
        if (progress.started) {
            return {};
        }
        // Not started yet: the stationary position (RA/Dec while tracking, Alt/Az otherwise) moving is start evidence.
        const auto stationary =
            plan.tracking_at_dispatch ? read_equatorial_locked(plan.who) : read_horizontal_locked(plan.who);
        if (stationary && plan.start &&
            util::axis_movement_arcsec(stationary->position, *plan.start) > kStartMoveToleranceArcsec) {
            progress.started = true;
            if (goto_watch_) goto_watch_->moved = true;  // the read above dropped mutex_
            return {};
        }
        if (now - plan.dispatched_at < kSlewStartGrace) {
            return {};
        }
        // TODO(rainbowastro-hw): whether a GOTO to where the mount already is sends MM0 or CL1 at all (DESIGN H.8). A
        // still mount on the target has landed; a still mount elsewhere never started.
        const bool same_frame = plan.alt_az != plan.tracking_at_dispatch;
        const auto position = same_frame
                                  ? stationary
                                  : (plan.alt_az ? read_horizontal_locked(plan.who) : read_equatorial_locked(plan.who));
        if (!progress.start_check) {
            progress.start_check.emplace(plan.target, now);
        }
        const util::Landing landing = progress.start_check->feed(position);
        if (landing == util::Landing::Landed) {
            progress.landed_at = position;
            return {TickAction::Land, {}};
        }
        // A far miss, or still settling past the start check's bound.
        if (landing == util::Landing::FarMiss || now - plan.dispatched_at >= kSlewStartGrace + kStartCheckBound) {
            return {TickAction::StopAndFail, plan.who + " failed: the mount did not start the GOTO"};
        }
        return {};
    }

    // One tick of a FindHome, under the I/O lock (DESIGN C.6 FindHome): CH frames end it; :AH#, :GH#, CL1 and the
    // position are start evidence; :AH# 1 -> 0 without a CH frame lets :GH# decide. An :AH# that does not answer is
    // "unknown", never "not started". TODO(rainbowastro-hw): :AH# is unused by the vendor driver
    // (RST-protocol.md section 4); its meaning is per the protocol PDF only.
    TickOutcome home_tick(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                          WatchProgress& progress) {
        ClientIo io(*this);
        const auto owned = [&] { return owns_motion_locked(claim, ctx) && watch_is_locked(claim); };
        if (!owned()) return {TickAction::Return, {}};
        const Wire w = wire();
        (void)read_slewing_locked(plan.who);
        const auto homing = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_homing(); });
        if (is_loss(homing.status) || homing.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(homing, plan.who + " (:AH#)");
        }
        const auto result = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_home_result(); });
        if (is_loss(result.status) || result.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(result, plan.who + " (:GH#)");
        }
        const auto position =
            plan.tracking_at_dispatch ? read_equatorial_locked(plan.who) : read_horizontal_locked(plan.who);
        apply_events_locked(wire_->take_events());
        if (!owned()) return {TickAction::Return, {}};
        if (const auto end = goto_watch_->home_end) {
            switch (*end) {
                case HomeEnd::Found:
                    return {TickAction::Land, {}};
                case HomeEnd::RaFailed:
                    return {TickAction::Fail, "FindHome failed: the mount reports the RA home search failed"};
                case HomeEnd::DecFailed:
                    return {TickAction::Fail, "FindHome failed: the mount reports the Dec home search failed"};
                case HomeEnd::Unknown:
                    if (!progress.unknown_end_logged) {
                        progress.unknown_end_logged = true;
                        ALPACA_LOG_INFO(kLogTag,
                                        "FindHome: the mount sent an unknown homing end code; waiting for "
                                        ":AH# and :GH#");
                    }
                    break;
            }
        }
        if (homing.ok() && homing.value) {
            progress.homing_seen = true;
        }
        const bool moved = position && plan.start &&
                           util::axis_movement_arcsec(position->position, *plan.start) > kStartMoveToleranceArcsec;
        const bool result_changed = result.ok() && plan.home_before && result.value != *plan.home_before;
        progress.started = progress.started || progress.homing_seen || goto_watch_->cl_seen || moved || result_changed;
        goto_watch_->moved = goto_watch_->moved || progress.started;
        if (progress.homing_seen && homing.ok() && !homing.value) {
            // The search flag fell and no CH frame came: :GH# decides.
            if (result.ok() && result.value == HomeEnd::Found) {
                return {TickAction::Land, {}};
            }
            return {TickAction::Fail, "FindHome failed: the home search ended without reaching home"};
        }
        if (!progress.started && clock_.now() - plan.dispatched_at >= kHomeStartGrace && homing.ok() && !homing.value &&
            !moved) {
            return {TickAction::Fail, "FindHome failed: the mount did not start the home search"};  // nothing moves
        }
        return {};
    }

    // The landing (DESIGN C.6 landing step): the after-GOTO Tracking check (P3 pitfall 5) or Park's :CtL#, then :CY#
    // and, in one locked step, the position, the pier side, "no GOTO", AtPark / AtHome and Slewing false, for a GOTO
    // once the settle time that starts here has ended (decision 0022 rule 6). The body does not wait for that, so a
    // command that ends the settle time finds the landing work done.
    void land_motion(util::OperationContext& ctx, const util::MotionClaim& claim, const MotionPlan& plan,
                     const WatchProgress& progress) {
        ClientIo io(*this);
        const auto owned = [&] { return owns_motion_locked(claim, ctx) && watch_is_locked(claim); };
        if (!owned()) return;
        const Wire w = wire();
        std::optional<bool> tracking_now;
        if (plan.family == MotionFamily::Goto && !plan.alt_az && plan.tracking_at_dispatch) {
            // A GOTO that dropped Tracking gets it back. TODO(rainbowastro-hw): whether the mount keeps tracking
            // after :MS# (RST-protocol.md section 9 #9).
            const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
            if (is_loss(at.status) || at.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(at, plan.who + " (:AT#)");
            }
            if (at.ok()) {
                tracking_now = at.value;
                if (!at.value) {
                    const SendResult sent =
                        w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(true); });
                    if (sent.ok()) {
                        tracking_now = true;
                        ALPACA_LOG_INFO(kLogTag, plan.who + ": the GOTO left Tracking off; turned it back on");
                    } else if (is_loss(sent.status) || sent.status == ExchangeStatus::Cancelled) {
                        throw_reply_failure_locked(sent, plan.who + " (:CtA#)");
                    } else {
                        ALPACA_LOG_WARN(kLogTag, plan.who + ": Tracking could not be turned back on after the GOTO (" +
                                                     reply_reason(sent) + ")");
                    }
                }
            }
        }
        if (plan.family == MotionFamily::Park) {
            const SendResult sent =
                w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(false); });
            if (is_loss(sent.status) || sent.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(sent, "Park (:CtL#)");
            }
            const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
            if (is_loss(at.status) || at.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(at, "Park (:AT#)");
            }
            if (!owned()) return;
            if (!sent.ok() || !at.ok() || at.value) {
                keep_motion_failure_locked(claim, plan.family, "Park failed: tracking did not stop");
                return;
            }
            tracking_now = false;
        }
        std::optional<util::PositionReading> landed = progress.landed_at;
        if (plan.family == MotionFamily::Home) {
            landed = read_equatorial_locked(plan.who);
        }
        const auto angles = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_axis_angles(); });
        if (is_loss(angles.status) || angles.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(angles, plan.who + " (:CY#)");
        }
        if (!owned()) return;
        const bool horizontal = plan.alt_az;
        polled_.write([&](PolledFrame& frame) {
            if (landed) {
                if (horizontal) {
                    frame.altitude_degrees = landed->position.dec_degrees;
                    frame.azimuth_degrees = landed->position.ra_hours * util::kPointingHoursToDegrees;
                    frame.alt_az_known = true;
                } else {
                    frame.ra_hours = landed->position.ra_hours;
                    frame.dec_degrees = landed->position.dec_degrees;
                }
            }
            // A failed read leaves the branch unknown rather than the pre-move one: the motion may have crossed the
            // pole, and a stale branch would turn the Dec guide and jog sense (the next poll's :CY# re-reads it).
            if (angles.ok()) {
                frame.axis_angles = angles.value;
            } else {
                frame.axis_angles.reset();
            }
            frame.mount_slewing = false;
            if (tracking_now) {
                frame.tracking = *tracking_now;
            }
        });
        repredict_pier_side_locked();  // the landing may be on the other side (a flip the mount chose included)
        drop_goto_watch_locked();
        slew_hold_.clear();
        switch (plan.family) {
            case MotionFamily::Park:
                at_park_ = true;
                parking_ = false;
                ALPACA_LOG_INFO(kLogTag, "Parked");
                break;
            case MotionFamily::Home:
                // TODO(rainbowastro-hw): whether the mount still tracks after :Ch#. If it does, it leaves home while
                // AtHome reads true, and the landing has to turn Tracking off first (#3921).
                at_home_ = true;
                ALPACA_LOG_INFO(kLogTag, "FindHome: the mount is at home");
                break;
            case MotionFamily::Goto:
                settle_.landed(clock_.now());
                ALPACA_LOG_INFO(kLogTag, plan.who + ": landed");
                break;
        }
    }

    // ── The stop check (AbortSlew, Unpark of a park in flight, a MoveAxis stop that ended a GOTO) ──

    struct StopCheck {
        std::uint64_t epoch = 0;
        util::MotionClaim observed;
        bool tracking_before = false;
        bool slew_moved = false;  // the stop ended a slew that was moving: the pier side may have changed
        std::string who;
    };

    // Under mutex_, after the caller's :Q# went out: a stop check of its own epoch and its own hold (never the shared
    // slew_hold_). Any newer claim ends it (end_stop_check_locked()).
    StopCheck arm_stop_check_locked(const char* who, bool tracking_before, bool slew_moved) {
        end_stop_check_locked();
        stop_hold_.arm(clock_.now(), kStopHold);
        stop_check_epoch_ = stop_epoch_;
        return StopCheck{stop_epoch_, motion_owner_.observe(util::MotionOwner::kBothAxes), tracking_before, slew_moved,
                         who};
    }

    // With no driver lock held, so the StateLock below cannot find this thread's lock table full (its only throw). A
    // check the slot refuses to start verified nothing: Slewing raises it until the next command or a reconnect, and
    // the stop is owed (#4146).
    void start_stop_check(const StopCheck& check) noexcept {
        seams_.motion("abort_before_verify");
        // Held across the epoch check and stop_slot_.start(), so an older check never takes the place of a newer one
        // (issue #4057). Only a newer epoch skips the start: a MoveAxis(axis, 0) on an idle axis takes the axis but
        // starts no check, so the hold armed for this one stays.
        const std::lock_guard<std::mutex> start_lock(stop_check_start_mutex_);
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (stop_epoch_ != check.epoch) return;
        }
        try {
            stop_slot_.start([this, check](util::OperationContext& ctx) { run_stop_check(ctx, check); });
        } catch (const std::exception& e) {
            fail_stop_check_start(check, e.what());
        } catch (...) {
            fail_stop_check_start(check, "unknown exception");
        }
    }

    void fail_stop_check_start(const StopCheck& check, const std::string& what) noexcept {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (stop_epoch_ != check.epoch || !connected_.load()) return;
        stop_hold_.clear();
        keep_unverified_stop_locked(check, "the stop is not verified, the stop check did not start (" + what + ")");
    }

    // Under mutex_. #4122: a stop that no check could verify is owed, also when it was sent for a guide pulse.
    void keep_unverified_stop_locked(const StopCheck& check, const std::string& text) {
        if (!relink_stop_.stop_owed()) relink_stop_.owe(clock_.now());
        stop_error_ = text;
        ALPACA_LOG_ERROR(kLogTag, check.who + ": " + text);
    }

    bool owns_stop_check_locked(const StopCheck& check, const util::OperationContext& ctx) const {
        return connected_.load() && published_connected_.load() && link_alive() &&
               ctx.stop_reason() == util::StopReason::None && stop_epoch_ == check.epoch &&
               motion_owner_.stop_reason(check.observed) == util::StopReason::None;
    }

    // The stop check's hooks (run_stop_check()). The first send is skipped: the caller's :Q# already went out.
    void resend_check_stop(const util::OperationContext& ctx, const StopCheck& check, bool& first_already_sent) {
        if (std::exchange(first_already_sent, false)) return;
        ClientIo io(*this);
        if (!owns_stop_check_locked(check, ctx)) return;
        ALPACA_LOG_WARN(kLogTag, check.who + ": the mount still reports motion; sending :Q# again");
        const SendResult sent = wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_all(); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, check.who + " stop");
        }
    }

    std::optional<util::MotionStatusReading> read_check_status(const util::OperationContext& ctx,
                                                               const StopCheck& check) {
        seams_.motion("abort_read_status");
        ClientIo io(*this);
        if (!owns_stop_check_locked(check, ctx)) return std::nullopt;
        return read_status_locked(check.who);
    }

    std::optional<util::PositionReading> read_check_position(const util::OperationContext& ctx,
                                                             const StopCheck& check) {
        ClientIo io(*this);
        if (!owns_stop_check_locked(check, ctx)) return std::nullopt;
        return read_equatorial_locked(check.who);
    }

    // The body of the stop check: the :Q# already went out, so util::run_verified_stop()'s first send is skipped. Every
    // hook that sends or writes checks first that no newer claim ended the check (decision 0006 rule 6). Verified:
    // the presets no axis uses are put back, the landing step publishes, the hold ends and Tracking comes back if it
    // was on (TODO(rainbowastro-hw): whether :Q# stops tracking, RST-protocol.md section 9 #10). Not verified:
    // util::kStopNotVerifiedText is kept for Slewing.
    void run_stop_check(util::OperationContext& ctx, const StopCheck& check) {
        try {
            bool first_stop_already_sent = true;
            util::StopVerifyHooks hooks;
            hooks.send_stop = [&] { resend_check_stop(ctx, check, first_stop_already_sent); };
            hooks.read_status = [&] { return read_check_status(ctx, check); };
            hooks.read_position = [&] { return read_check_position(ctx, check); };
            hooks.resend_deferred = [this] { return initiators_waiting_.load() > 0; };
            bool verified = false;
            try {
                verified = util::run_verified_stop(ctx, clock_, hooks);
            } catch (const AlpacaException& e) {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (owns_stop_check_locked(check, ctx)) {
                    keep_unverified_stop_locked(check, e.what());
                }
                return;
            }
            if (!verified) return;
            seams_.motion("stop_check_before_restore");
            ClientIo io(*this);
            if (!owns_stop_check_locked(check, ctx)) return;
            relink_stop_.stop_sent();
            (void)restore_written_presets_locked();
            const Wire w = wire();
            std::optional<bool> tracking_now;
            if (check.tracking_before && !at_park_ && !parking_) {
                const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
                if (is_loss(at.status) || at.status == ExchangeStatus::Cancelled) {
                    throw_reply_failure_locked(at, check.who + " (:AT#)");
                }
                if (at.ok()) {
                    tracking_now = at.value;
                    if (!at.value && owns_stop_check_locked(check, ctx)) {
                        const SendResult sent =
                            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(true); });
                        if (sent.ok()) {
                            tracking_now = true;
                            ALPACA_LOG_INFO(kLogTag, check.who + ": the stop left Tracking off; turned it back on");
                        } else if (is_loss(sent.status) || sent.status == ExchangeStatus::Cancelled) {
                            throw_reply_failure_locked(sent, check.who + " (:CtA#)");
                        }
                    }
                }
            }
            const auto position = read_equatorial_locked(check.who);
            const auto angles =
                w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_axis_angles(); });
            if (is_loss(angles.status) || angles.status == ExchangeStatus::Cancelled) {
                throw_reply_failure_locked(angles, check.who + " (:CY#)");
            }
            if (!owns_stop_check_locked(check, ctx)) return;
            polled_.write([&](PolledFrame& frame) {
                if (position) {
                    frame.ra_hours = position->position.ra_hours;
                    frame.dec_degrees = position->position.dec_degrees;
                }
                if (angles.ok()) {
                    frame.axis_angles = angles.value;
                } else {
                    frame.axis_angles.reset();  // as the landing: never a pre-move angle after a move
                }
                frame.mount_slewing = false;
                if (tracking_now) {
                    frame.tracking = *tracking_now;
                }
            });
            if (check.slew_moved) {
                repredict_pier_side_locked();  // a stopped MoveAxis keeps the side, a stopped slew may not have
            }
            stop_hold_.clear();
            if (expected_mme_ > 0) {
                expected_mme_window_.arm(clock_.now(), kExpectedMmeWindow);
            }
            ALPACA_LOG_INFO(kLogTag, check.who + ": the mount is stopped");
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG(kLogTag, check.who + ": the stop check ended: " + e.what());
        }
    }

    // ── MoveAxis ──

    // The slot a MoveAxis drives through on `bit`'s axis, if any. Under mutex_.
    std::optional<std::size_t> user_slot_locked(std::uint8_t bit) const {
        for (std::size_t s = 0; s < rates_.users.size(); ++s) {
            if ((rates_.users[s] & bit) != 0) {
                return s;
            }
        }
        return std::nullopt;
    }

    // The value a slot holds on the mount now (x sidereal): what the driver wrote, else what connect read; nullopt
    // when neither is known.
    std::optional<double> slot_value_locked(std::size_t s) const {
        if (rates_.written[s]) {
            return rates_.written[s];
        }
        return rates_.known[s] ? std::optional(rates_.baseline[s]) : std::nullopt;
    }

    // A preset that already holds `encoded`, the planned slot first.
    std::optional<std::size_t> matching_preset_locked(RateSlot planned, double encoded) const {
        const auto first = static_cast<std::size_t>(planned);
        if (const auto value = slot_value_locked(first); value && same_rate(*value, encoded)) {
            return first;
        }
        for (std::size_t s = 0; s < rates_.baseline.size(); ++s) {
            if (const auto value = slot_value_locked(s); value && same_rate(*value, encoded)) {
                return s;
            }
        }
        return std::nullopt;
    }

    // Under the client I/O lock, after the gate (DESIGN C.6 MoveAxis, A.6): the range known only after connect, the
    // GOTO refusal, the slot and its compatibility with the other axis, the claim, the cap armed before the rate
    // command, then the preset write (when needed), :Rx# and :Mx#. The cap starts with every driver lock released
    // (move_axis_cap.h lock order), even when the rate command failed on a live link (brief item 45).
    void start_jog_locked(ClientIo& io, std::optional<InitiatorScope>& initiator, int axis, double rate) {
        // CU3 is a required connect read, so the range is known; without it every rate exceeds 0.
        const double max_rate = axis_rate_range_ ? axis_rate_range_->second : 0.0;
        if (std::abs(rate) > max_rate * (1.0 + 1e-9)) {
            std::array<char, 128> text{};
            std::snprintf(text.data(), text.size(),
                          "MoveAxis rate exceeds this mount's maximum speed of %.4f deg/s (handset Max speed)",
                          max_rate);
            throw AlpacaException(text.data(), AlpacaError::InvalidValue);
        }
        if (goto_watch_.has_value() || motion_slot_.live()) {
            throw AlpacaException(
                "MoveAxis is not allowed while a GOTO, Park or FindHome is running; call AbortSlew "
                "first",
                AlpacaError::InvalidOperation);
        }
        const auto index = static_cast<std::size_t>(axis);
        const std::uint8_t bit = axis_bit(axis);
        const int other = 1 - axis;
        const detail::MoveRatePlan rate_plan = detail::plan_move_rate(std::abs(rate) / kSiderealDegPerSec);
        // The rate select is global (A.6): the other axis's slot when it runs at the same speed, else refused; else
        // a preset that already holds the speed; else the planned slot, written.
        std::size_t slot = static_cast<std::size_t>(rate_plan.slot);
        if (const auto other_slot = user_slot_locked(axis_bit(other))) {
            const auto other_value = slot_value_locked(*other_slot);
            if (!other_value || !same_rate(*other_value, rate_plan.encoded_times_sidereal)) {
                if (jog_[static_cast<std::size_t>(other)]) {
                    std::array<char, 192> text{};
                    std::snprintf(text.data(), text.size(),
                                  "MoveAxis: the mount has one speed select for both axes, and axis %d is moving at "
                                  "%.6f deg/s; stop it first or use the same rate",
                                  other, std::fabs(jog_rate_[static_cast<std::size_t>(other)]));
                    throw AlpacaException(text.data(), AlpacaError::InvalidOperation);
                }
                throw AlpacaException(
                    "MoveAxis: the mount has one speed select for both axes, and a PulseGuide on the other axis uses "
                    "the guide speed; wait for it to end or use the guide rate",
                    AlpacaError::InvalidOperation);
            }
            slot = *other_slot;
        } else if (const auto preset = matching_preset_locked(rate_plan.slot, rate_plan.encoded_times_sidereal)) {
            slot = *preset;
        }
        // Sky-referenced, as Sky-Watcher (#297) and iOptron (#2424): a positive axis-0 rate raises RA (:Me#), a
        // positive axis-1 rate raises Dec on both pier sides (dec_wire_direction()). Refused while the side is
        // unknown, before anything is sent. The served :CY# is re-read at every GOTO, Park and FindHome landing, after
        // a verified stop check, for the next Dec command after a jog, and every fifth poll tick; a handset or
        // external slew can leave it up to one slow tick old.
        if (axis == 1) refresh_dec_jog_side_locked("MoveAxis");
        const Direction dir = axis == 0 ? (rate > 0.0 ? Direction::Positive : Direction::Negative)
                                        : dec_wire_direction(rate > 0.0, past_pole_or_throw_locked("MoveAxis"));
        if (axis == 1) watch_dec_jog_locked();
        const auto current = slot_value_locked(slot);
        const bool write = !current || !same_rate(*current, rate_plan.encoded_times_sidereal);
        {
            std::array<char, 160> text{};
            std::snprintf(text.data(), text.size(),
                          "MoveAxis axis %d at %.6f deg/s: sent as %gx sidereal through speed preset %zu%s", axis, rate,
                          rate_plan.encoded_times_sidereal, slot, write ? " (written for this move)" : "");
            ALPACA_LOG_INFO(kLogTag, text.data());
        }
        const Wire w = wire();
        // A pulse on this axis that still owes its turn-off ends first (a superseding MoveAxis stops the axis itself).
        if (pulse_turn_off_owed_[index]) {
            const SendResult stopped =
                w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
            if (!stopped.ok()) {
                throw_reply_failure_locked(stopped, "MoveAxis (the running pulse's stop)");
            }
            pulse_turn_off_owed_[index] = false;
        }
        pulse_slot_[index].cancel();
        pulse_hold_[index].clear();
        pulse_error_[index].reset();
        if (!jog_[0] && !jog_[1] && !tracking_before_move_) {
            tracking_before_move_ = served_frame_locked().tracking;  // put back once both axes are idle
        }
        // The owner's jog on this axis mirrors jog_[index] (#3305): pending from the claim, confirmed once the move
        // went out or its send failed.
        util::MotionOwner::JogStart jog_start;
        const util::MotionClaim claim = jog_start.claim(motion_owner_, axis);
        end_stop_check_locked();
        clear_kept_errors_locked();
        at_home_ = false;
        rates_.release_axes(bit);
        rates_.users[slot] = static_cast<std::uint8_t>(rates_.users[slot] | bit);
        // #4029: the old jog runs on when this move cannot be sent, and the new cap does not know the old one's stop.
        limit_stop_unverified_[index] = limit_stop_unverified_locked(axis);
        jog_[index] = true;
        jog_rate_[index] = rate;
        // Armed before the rate command (#2651): the cap owns the move from its first byte.
        const util::MoveAxisCap::Ticket ticket = move_axis_cap_.arm(axis, move_axis_time_limit());
        std::exception_ptr send_error;
        try {
            (void)restore_written_presets_locked();  // this axis's earlier slot, now unused (the new one has a user)
            if (write) {
                const double encoded = rate_plan.encoded_times_sidereal;
                const SendResult written = wire().call([slot, encoded](RainbowAstroProtocolWrapper& protocol) {
                    return slot == 0 ? protocol.write_guide_preset(encoded)
                                     : protocol.write_speed_preset(static_cast<RateSlot>(slot),
                                                                   static_cast<int>(std::lround(encoded)));
                });
                if (!written.ok()) {
                    throw_reply_failure_locked(written, "MoveAxis (speed preset " + std::to_string(slot) + ")");
                }
                // TODO(rainbowastro-hw): whether :Cu1-3= writes persist in flash (RST-protocol.md section 9 #19); the
                // driver puts the connect-time value back when the axis stops, or at the next Connect.
                if (rates_.known[slot] && same_rate(rates_.baseline[slot], encoded)) {
                    rates_.written[slot].reset();
                } else {
                    rates_.written[slot] = encoded;
                }
            }
            const SendResult selected = wire().call([slot](RainbowAstroProtocolWrapper& protocol) {
                return protocol.select_rate(static_cast<RateSlot>(slot));
            });
            if (!selected.ok()) {
                throw_reply_failure_locked(selected, "MoveAxis (rate select)");
            }
            rates_.selected = static_cast<RateSlot>(slot);
            const SendResult moved = w.call(
                [axis, dir](RainbowAstroProtocolWrapper& protocol) { return protocol.move(axis_of(axis), dir); });
            if (!moved.ok()) {
                throw_reply_failure_locked(moved, "MoveAxis");
            }
            jog_start.confirm();
            limit_stop_unverified_[index] = false;  // a new motion: the stop of the old limit is not for it
        } catch (const AlpacaException& e) {
            // The wire outcome is not known, so jog_[index] stays set and the axis stays jogging for PulseGuide until
            // a stop, the cap, or the loss or disconnect (cancel_session_work_locked()) ends both.
            jog_start.confirm();
            if (e.error_code() == AlpacaError::NotConnected || !connected_.load() || !link_alive()) {
                throw;  // a lost link: no cap; the next Connect stops the mount first (relink roster)
            }
            send_error = std::current_exception();
        }
        io.unlock();
        initiator.reset();
        seams_.motion("move_axis_cap_before_start");
        move_axis_cap_.start(ticket, move_axis_cap_body(axis, claim, ticket));  // a refused start stops and throws
        if (send_error) {
            std::rethrow_exception(send_error);
        }
    }

    // MoveAxis(axis, 0), under the client I/O lock: the per-axis stops go out even when parked or faulted. During the
    // driver's GOTO, Park or FindHome the stop also ends it as AbortSlew does (CE:28 #2458), and the stop check it
    // needs is returned for the caller to start once the locks are released. TODO(rainbowastro-hw): whether a
    // per-axis stop ends a GoTo at all (RST-protocol.md section 9 #10); the :Q# that follows does.
    std::optional<StopCheck> move_axis_stop_locked(int axis) {
        const auto index = static_cast<std::size_t>(axis);
        const std::uint8_t bit = axis_bit(axis);
        const bool jog_session = tracking_before_move_.has_value();  // restore_tracking_after_jogs_locked() owns it
        const bool tracking_before = tracking_before_stop_locked();
        const Wire w = wire();
        const SendResult stopped =
            w.call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
        if (!stopped.ok()) {
            throw_reply_failure_locked(stopped, "MoveAxis stop");
        }
        if (goto_watch_.has_value() || motion_slot_.live()) {
            ++expected_mme_;
            const SendResult sent = stop_motion_wire_locked();
            if (!sent.ok()) {
                if (expected_mme_ > 0) {
                    --expected_mme_;
                }
                throw_reply_failure_locked(sent, "MoveAxis stop");
            }
            const bool slew_moved = slew_moved_locked();
            end_all_motion_locked();
            clear_kept_errors_locked();
            ALPACA_LOG_INFO(kLogTag, "MoveAxis stop ended the driver's GOTO (:Q#)");
            return arm_stop_check_locked("MoveAxis", tracking_before, slew_moved);
        }
        owe_second_limit_stop_locked(axis);
        motion_owner_.cancel(bit);
        move_axis_cap_.cancel(axis);
        pulse_slot_[index].cancel();
        pulse_hold_[index].clear();
        pulse_turn_off_owed_[index] = false;
        pulse_error_[index].reset();
        jog_[index] = false;
        jog_rate_[index] = 0.0;
        cap_error_[index].reset();
        settle_.clear();
        rates_.release_axes(bit);
        (void)restore_written_presets_locked();
        if (jog_session) {
            restore_tracking_after_jogs_locked();
        } else {
            keep_tracking_after_stop_locked(tracking_before, "MoveAxis stop");  // no jog ran: a stop of an idle axis
        }
        return std::nullopt;
    }

    // Under the I/O lock, after a stop that runs no stop check (AbortSlew or a MoveAxis stop on an idle mount): if
    // Tracking was on, :AT# is read and :CtA# puts it back when the stop dropped it, as the stop check, the pulse body
    // and the end of a jog do. Not while parked (AbortSlew refuses a parked mount first). An :AT# that does not answer
    // leaves Tracking as it is (the poll reads it, and a lost link is the poll's to find); a :CtA# that does not go
    // out is the call's error (the stop itself went out).
    // TODO(rainbowastro-hw): whether :Q# or a per-axis stop drops tracking at all (RST-protocol.md section 9 #10).
    void keep_tracking_after_stop_locked(bool tracking_before, const std::string& who) {
        if (!tracking_before || at_park_) {
            return;
        }
        const Wire w = wire();
        const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
        if (!at.ok() || at.value) {
            return;
        }
        const SendResult sent =
            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(true); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, who + " (:CtA#)");
        }
        polled_.write([](PolledFrame& frame) { frame.tracking = true; });
        ALPACA_LOG_INFO(kLogTag, who + ": the stop left Tracking off; turned it back on");
    }

    // Once both axes are idle, Tracking goes back to what it was before the first jog, either way, never while parked
    // (ioptron.instructions.md:35, :57). Under the I/O lock; a failure is logged, the stop stands.
    // TODO(rainbowastro-hw): whether a per-axis stop drops tracking at all.
    void restore_tracking_after_jogs_locked() {
        if (jog_[0] || jog_[1] || !tracking_before_move_) {
            return;
        }
        const bool wanted = *tracking_before_move_;
        tracking_before_move_.reset();
        if (at_park_ || parking_) return;
        const Wire w = wire();
        const auto at = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
        if (is_loss(at.status) || at.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(at, "MoveAxis (:AT#)");
        }
        if (at.ok() && at.value == wanted) {
            polled_.write([wanted](PolledFrame& frame) { frame.tracking = wanted; });
            return;
        }
        const SendResult sent =
            w.call([wanted](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(wanted); });
        if (sent.ok()) {
            polled_.write([wanted](PolledFrame& frame) { frame.tracking = wanted; });
            return;
        }
        if (is_loss(sent.status) || sent.status == ExchangeStatus::Cancelled) {
            throw_reply_failure_locked(sent, "MoveAxis (Tracking)");
        }
        ALPACA_LOG_WARN(kLogTag, "Tracking could not be put back after MoveAxis (" + reply_reason(sent) + ")");
    }

    // ── The MoveAxis cap (util::MoveAxisCap, #2651) ──

    // #4029: the time limit of the jog on `axis` has begun a stop that no check has verified. Under mutex_.
    bool limit_stop_unverified_locked(int axis) const {
        const auto index = static_cast<std::size_t>(axis);
        return jog_[index] && (limit_stop_unverified_[index] || move_axis_cap_.stop_begun(axis));
    }

    // #4396: a stop that no check follows went out for the jog on `axis`, which ends now. A mount that ignored the stop
    // of the time limit can ignore this one too, so it is owed (relink_stop_). Before the jog and its cap end; mutex_.
    void owe_second_limit_stop_locked(int axis) {
        if (limit_stop_unverified_locked(axis) && !relink_stop_.stop_owed()) relink_stop_.owe(clock_.now());
    }

    // True while the cap body's jog still owns its axis: connected, not cancelled or superseded, the axis still
    // jogging. Under mutex_.
    bool jog_owned_locked(int axis, const util::MotionClaim& claim, const util::OperationContext* ctx) const {
        return connected_.load() && published_connected_.load() && link_alive() &&
               motion_owner_.stop_reason(claim) == util::StopReason::None && jog_[static_cast<std::size_t>(axis)] &&
               (ctx == nullptr || ctx->stop_reason() == util::StopReason::None);
    }

    // `body` by value, filled in place (callers pass none): the closing brace has no cleanup of its own.
    util::MoveAxisCap::Body move_axis_cap_body(int axis, const util::MotionClaim& claim,
                                               const util::MoveAxisCap::Ticket& ticket,
                                               util::MoveAxisCap::Body body = {}) {
        body.hooks = [this, axis, claim](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, claim, ctx); };
        body.outcome = std::bind_front(&RainbowAstroTelescopeDriver::keep_move_axis_cap_outcome, this, axis, claim);
        body.emergency_stop = [this, axis, claim, ticket] { return stop_refused_cap(axis, claim, ticket); };
        return body;
    }

    // The verified per-axis stop of the cap: the axis's own stops, :CL# for the status and the axis's own coordinate
    // (the other pinned at 0, so a jog on the other axis does not read as motion).
    // `hooks` by value, filled in place (callers pass none): the closing brace has no cleanup of its own.
    util::StopVerifyHooks move_axis_cap_hooks(int axis, const util::MotionClaim& claim, util::OperationContext& ctx,
                                              util::StopVerifyHooks hooks = {}) {
        hooks.send_stop = [this, axis, claim, &ctx] { send_cap_stop(axis, claim, ctx); };
        hooks.read_status = [this, axis, claim, &ctx] { return read_cap_status(axis, claim, ctx); };
        hooks.read_position = [this, axis, claim, &ctx] { return read_cap_position(axis, claim, ctx); };
        return hooks;
    }

    void send_cap_stop(int axis, const util::MotionClaim& claim, const util::OperationContext& ctx) {
        ClientIo io(*this);
        if (!jog_owned_locked(axis, claim, &ctx)) return;
        const SendResult sent =
            wire().call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "MoveAxis cap stop");
        }
    }

    std::optional<util::MotionStatusReading> read_cap_status(int axis, const util::MotionClaim& claim,
                                                             const util::OperationContext& ctx) {
        ClientIo io(*this);
        if (!jog_owned_locked(axis, claim, &ctx)) return std::nullopt;
        return read_status_locked("MoveAxis cap");
    }

    std::optional<util::PositionReading> read_cap_position(int axis, const util::MotionClaim& claim,
                                                           const util::OperationContext& ctx) {
        ClientIo io(*this);
        if (!jog_owned_locked(axis, claim, &ctx)) return std::nullopt;
        auto reading = read_equatorial_locked("MoveAxis cap");
        if (reading) {
            (axis == 0 ? reading->position.dec_degrees : reading->position.ra_hours) = 0.0;
        }
        return reading;
    }

    // The cap's outcome, kept for Slewing until the next motion command (clear_kept_errors_locked()), a MoveAxis stop
    // on its axis or a reconnect. A stopped
    // axis gives its slot back (restored once unused) and, with both idle, the pre-jog Tracking.
    // On the cap's slot: a throw (a link lost at the Tracking restore) ends the body, which the slot logs.
    void keep_move_axis_cap_outcome(int axis, const util::MotionClaim& claim, const util::OperationContext& ctx,
                                    util::MoveAxisCap::Outcome outcome, const std::string& text) {
        seams_.motion("move_axis_cap_before_outcome");
        ClientIo io(*this);
        if (!jog_owned_locked(axis, claim, &ctx)) return;
        const auto index = static_cast<std::size_t>(axis);
        cap_error_[index] = text;
        last_failed_cap_ = outcome == util::MoveAxisCap::Outcome::StopFailed ? std::optional{index} : std::nullopt;
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_ERROR(kLogTag, text);  // the axis may still move: the jog stays in the relink roster
            return;
        }
        ALPACA_LOG_INFO(kLogTag, text);
        end_jog_locked(axis);
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        rates_.release_axes(axis_bit(axis));
        (void)restore_written_presets_locked();
        restore_tracking_after_jogs_locked();
    }

    // The stop of a move whose cap the slot refused, as MoveAxis(axis, 0) sends it; false, sending nothing, when a
    // newer command owns the axis. Under the cap's start lock only.
    bool stop_refused_cap(int axis, const util::MotionClaim& claim, const util::MoveAxisCap::Ticket& ticket) {
        ClientIo io(*this);
        if (!move_axis_cap_.latest(ticket) || !jog_owned_locked(axis, claim, nullptr)) return false;
        const SendResult sent =
            wire().call([axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "MoveAxis stop");
        }
        owe_second_limit_stop_locked(axis);
        end_jog_locked(axis);
        rates_.release_axes(axis_bit(axis));
        (void)restore_written_presets_locked();
        restore_tracking_after_jogs_locked();
        return true;
    }

    // Under mutex_, once a stop of the jog on `axis` went out: jog_ and the owner's jog end together, so a PulseGuide
    // on the axis is accepted again (#3305). cancel_jog() leaves a newer claim on the axis alone.
    void end_jog_locked(int axis) {
        const auto index = static_cast<std::size_t>(axis);
        jog_[index] = false;
        jog_rate_[index] = 0.0;
        motion_owner_.cancel_jog(axis);
    }

    // ── PulseGuide ──

    bool pulse_owned_locked(const util::MotionClaim& claim, const util::OperationContext& ctx) const {
        return connected_.load() && published_connected_.load() && link_alive() &&
               ctx.stop_reason() == util::StopReason::None &&
               motion_owner_.stop_reason(claim) == util::StopReason::None;
    }

    // On pulse_slot_[axis]: waits the pulse out on the task clock, sends the per-axis stop, puts Tracking back if the
    // stop dropped it, then publishes one fresh RA/Dec kPulseGuideSettle after the end before IsPulseGuiding reads
    // false (OS:357-362 #1783). A superseded or cancelled body sends nothing: a newer pulse on the axis takes over its
    // turn-off; a GOTO, MoveAxis, AbortSlew or Disconnect stopped the axis itself.
    void run_pulse_body(util::OperationContext& ctx, int axis, const util::MotionClaim& claim, int duration_ms,
                        bool tracking_at_dispatch) {
        const auto index = static_cast<std::size_t>(axis);
        try {
            if (!ctx.wait_for(std::chrono::milliseconds(duration_ms))) {
                return;
            }
            seams_.motion("pulse_before_turn_off");
            const auto ended_at = clock_.now();
            {
                ClientIo io(*this);
                if (!pulse_owned_locked(claim, ctx)) return;
                const Wire w = wire();
                // Motion fails closed: a turn-off that does not go out (a write failure with no loss evidence) is
                // tried again, and one that never goes out is kept for IsPulseGuiding with the turn-off still owed
                // (the next command on the axis, a Disconnect or a relink stops it).
                std::string failure;
                for (int attempt = 0; attempt < kPulseTurnOffTries; ++attempt) {
                    const SendResult stopped = w.call(
                        [axis](RainbowAstroProtocolWrapper& protocol) { return protocol.stop_axis(axis_of(axis)); });
                    if (stopped.ok()) {
                        pulse_turn_off_owed_[index] = false;
                        failure.clear();
                        break;
                    }
                    if (is_loss(stopped.status) || stopped.status == ExchangeStatus::Cancelled) {
                        throw_reply_failure_locked(stopped, "PulseGuide turn-off");
                    }
                    failure = reply_reason(stopped);
                    ALPACA_LOG_WARN(kLogTag, "The PulseGuide turn-off did not go out (" + failure + ")");
                }
                rates_.release_axes(axis_bit(axis));
                if (!failure.empty()) {
                    const std::string text = std::string("PulseGuide failed: the ") + (axis == 0 ? "RA" : "Dec") +
                                             " turn-off did not go out after " + std::to_string(kPulseTurnOffTries) +
                                             " tries (" + failure + "); the axis may still be moving";
                    pulse_error_[index] = text;
                    pulse_hold_[index].clear();
                    ALPACA_LOG_ERROR(kLogTag, text);
                    return;
                }
                // TODO(rainbowastro-hw): whether a per-axis stop drops sidereal tracking (DESIGN H.5).
                if (tracking_at_dispatch && !at_park_ && !parking_ && pulse_owned_locked(claim, ctx)) {
                    const auto at =
                        w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_tracking(); });
                    if (is_loss(at.status) || at.status == ExchangeStatus::Cancelled) {
                        throw_reply_failure_locked(at, "PulseGuide (:AT#)");
                    }
                    if (at.ok() && !at.value && pulse_owned_locked(claim, ctx)) {
                        const SendResult sent =
                            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.set_tracking(true); });
                        if (sent.ok()) {
                            polled_.write([](PolledFrame& frame) { frame.tracking = true; });
                            ALPACA_LOG_INFO(kLogTag, "PulseGuide: the turn-off left Tracking off; turned it back on");
                        }
                    }
                }
            }
            if (!ctx.wait_for(kPulseGuideSettle)) return;
            ClientIo io(*this);
            if (!pulse_owned_locked(claim, ctx)) return;
            if (clock_.now() - ended_at <= kPulseMeasureBound) {
                // One fresh RA/Dec after the pulse, written through to the frame (it feeds no fault latch).
                const auto position = read_equatorial_locked("PulseGuide");
                if (position && pulse_owned_locked(claim, ctx)) {
                    polled_.write([&position](PolledFrame& frame) {
                        frame.ra_hours = position->position.ra_hours;
                        frame.dec_degrees = position->position.dec_degrees;
                    });
                }
            }
            if (pulse_owned_locked(claim, ctx)) {
                pulse_hold_[index].clear();
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG(kLogTag, std::string("PulseGuide body ended: ") + e.what());
        }
    }

    // :Cu0=D.D# then :CU0# read back (DESIGN C.4). Refused while a pulse or a slow MoveAxis drives through the guide
    // preset (A.6): a new value would retime it.
    void set_shared_guide_rate(double deg_per_sec, util::GuideRateAxis axis) {
        util::check_guide_rate_arguments(kCommandLimits, axis, deg_per_sec);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_guide_rate_state(kCommandLimits, gate("GuideRate"));
        if (rates_.users[0] != 0) {
            throw AlpacaException("GuideRate cannot change while a pulse or a slow MoveAxis is using the guide speed",
                                  AlpacaError::InvalidOperation);
        }
        // :Cu0= carries one decimal (0.1x steps).
        const double times_sidereal =
            std::clamp(std::round(deg_per_sec / kSiderealDegPerSec * 10.0) / 10.0, kGuideRateMinX, kGuideRateMaxX);
        const SendResult sent = wire().call([times_sidereal](RainbowAstroProtocolWrapper& protocol) {
            return protocol.write_guide_preset(times_sidereal);
        });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, "GuideRate");
        }
        yield_to_stop(&io);
        const double read = require_locked(wire().call([](RainbowAstroProtocolWrapper& protocol) {
            return protocol.read_rate_preset(RateSlot::Guide);
        }),
                                           "GuideRate read back");
        if (std::abs(read - times_sidereal) > kGuidePresetToleranceX) {
            std::array<char, 96> text{};
            std::snprintf(text.data(), text.size(), "GuideRate was not confirmed: the mount reports %.1fx sidereal",
                          read);
            throw AlpacaException(text.data(), AlpacaError::DriverException);
        }
        rates_.baseline[0] = read;
        rates_.known[0] = true;
        rates_.written[0].reset();  // the client's value is the new baseline
        std::array<char, 64> text{};
        std::snprintf(text.data(), text.size(), "Guide rate set to %.1fx sidereal on both axes", read);
        ALPACA_LOG_INFO(kLogTag, text.data());
    }

    // :St or :Sg, then :Gt#/:Gg# read back within one arcsecond (DESIGN C.4).
    void write_site_coordinate(double value, bool latitude_coordinate) {
        const char* who = latitude_coordinate ? "SiteLatitude" : "SiteLongitude";
        const std::lock_guard<std::mutex> clock_write(clock_write_mutex_);
        ClientIo io(*this);
        check_connected();
        refuse_while_faulted_locked(who);
        refuse_while_moving_locked(who);
        end_dec_jog_watch_locked(who);
        const SendResult sent = wire().call([value, latitude_coordinate](RainbowAstroProtocolWrapper& protocol) {
            return latitude_coordinate ? protocol.set_site_latitude(value) : protocol.set_site_longitude(value);
        });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, who);
        }
        yield_to_stop(&io);
        const Site read =
            require_locked(wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_site(); }),
                           std::string(who) + " read back");
        const double reported = latitude_coordinate ? read.latitude_degrees : read.longitude_east_degrees;
        // A longitude near 180 may come back as -180 (or the reverse): compare on the circle.
        double miss = std::abs(reported - value);
        if (!latitude_coordinate) {
            miss = std::min(miss, 360.0 - miss);
        }
        if (miss > kSiteConfirmToleranceDegrees) {
            std::array<char, 96> text{};
            std::snprintf(text.data(), text.size(), "%s was not confirmed: the mount reports %.6f degrees", who,
                          reported);
            throw AlpacaException(text.data(), AlpacaError::DriverException);
        }
        site_ = read;
    }

    // :Ck (blind), confirmed by a live :GR#/:GD# read within kSyncConfirmToleranceArcsec, then :CG3# re-read and the
    // landing step (:CY#) publish the new pointing and pier side (DESIGN C.6).
    void sync_to(double ra, double dec, const char* who) {
        util::check_sync_arguments(ra, dec, who);
        InitiatorScope initiator(*this);
        ClientIo io(*this);
        util::check_sync_state(kCommandLimits, gate(who));
        refuse_while_moving_locked(who);
        end_dec_jog_watch_locked(who);
        const PolledFrame frame = served_frame_locked();
        util::check_sync_bound(who, util::MountPosition{frame.ra_hours, frame.dec_degrees},
                               util::MountPosition{ra, dec}, max_sync_offset_degrees());
        target_ra_ = ra;
        target_dec_ = dec;
        // #4018: a sync can move the Dec-axis zero the mount reports (:CG3#), so the held zero and the angle that goes
        // with it are dropped before the send. Whatever fails from here on, the poll's slow tier reads both again
        // (sample_locked()); pier_side_latch_ keeps the side until then: a sync moves no axis.
        dec_axis_offset_.reset();
        polled_.write([](PolledFrame& held) { held.axis_angles.reset(); });
        const Wire w = wire();
        const SendResult sent =
            w.call([ra, dec](RainbowAstroProtocolWrapper& protocol) { return protocol.sync(ra, dec); });
        if (!sent.ok()) {
            throw_reply_failure_locked(sent, who);
        }
        yield_to_stop(&io);
        const double ra_read = require_locked(
            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_right_ascension(); }),
            std::string(who) + " read back (:GR#)");
        const double dec_read =
            require_locked(w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_declination(); }),
                           std::string(who) + " read back (:GD#)");
        const util::MountPosition now_reads{ra_read, dec_read};
        if (util::landing_miss_arcsec(now_reads, util::MountPosition{ra, dec}) > kSyncConfirmToleranceArcsec) {
            throw AlpacaException(
                std::string(who) + " was not confirmed: the mount now reads " + format_position(ra_read, dec_read),
                AlpacaError::DriverException);
        }
        // The new zero and the :CY# angle are published together below, in one locked step (#3986).
        const auto offset =
            w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_dec_axis_offset(); });
        if (is_loss(offset.status)) {
            throw_reply_failure_locked(offset, std::string(who) + " (:CG3#)");
        }
        const auto angles = w.call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_axis_angles(); });
        if (is_loss(angles.status)) {
            throw_reply_failure_locked(angles, std::string(who) + " (:CY#)");
        }
        if (offset.ok()) dec_axis_offset_ = offset.value;
        polled_.write([&](PolledFrame& held) {
            held.ra_hours = ra_read;
            held.dec_degrees = dec_read;
            if (angles.ok()) {
                held.axis_angles = angles.value;
            }
        });
        ALPACA_LOG_INFO(kLogTag, std::string(who) + " to " + format_position(ra, dec));
    }

    // Starts the re-sync a host clock change left pending, unless another thread holds transition_mutex_: its one
    // holder, set_connected(), calls this after letting go, so a change recorded while the lock was held is never
    // lost. Call with no driver lock held.
    void drain_pending_clock_resync() noexcept {
        try {
            for (;;) {
                std::unique_lock<std::mutex> transition(transition_mutex_, std::try_to_lock);
                if (!transition.owns_lock() || !host_clock_gate_.take_owed()) {
                    return;
                }
                start_clock_resync_transition_locked();
            }
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw
        }
    }

    // Under transition_mutex_ alone: starts a re-sync while connected (a change seen while disconnected is dropped).
    // A refused start() is logged; the next host clock change tries again.
    void start_clock_resync_transition_locked() noexcept {
        try {
            if (!published_connected_.load()) {
                return;
            }
            std::string why = host_clock_gate_.owed_why();
            const std::uint64_t decided_at = utc_write_generation_.load();
            resync_slot_.start([this, why = std::move(why), decided_at](util::OperationContext& ctx) {
                run_clock_resync(ctx, why, decided_at);
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN(kLogTag, std::string("Could not start the mount clock re-sync: ") + e.what());
        } catch (...) {
            ALPACA_LOG_WARN(kLogTag, "Could not start the mount clock re-sync");
        }
    }

    // The re-sync body. Each attempt holds clock_write_mutex_ and the I/O lock from the motion check through the
    // write, so no motion the driver starts and no client clock write lands between them. Under motion it waits
    // (util::kHostClockResyncMotionPoll on the task clock, cancellable) up to util::kHostClockResyncMotionBound, then
    // leaves the mount clock to the next host clock change or a client UTCDate write. A client UTCDate write since the
    // re-sync was decided wins: nothing is sent.
    void run_clock_resync(util::OperationContext& ctx, const std::string& why, std::uint64_t decided_at) {
        seams_.clock_resync_before_lock();  // test seam: no driver lock held
        if (!util::HostClockTrust::trusted()) {
            return;
        }
        const auto give_up_at = clock_.now() + util::kHostClockResyncMotionBound;
        bool waited = false;
        while (true) {
            {
                const std::lock_guard<std::mutex> clock_write(clock_write_mutex_);
                ClientIo io(*this);
                if (!connected_.load() || !published_connected_.load() || ctx.stop_reason() != util::StopReason::None) {
                    return;
                }
                if (utc_write_generation_.load() != decided_at) {
                    ALPACA_LOG_INFO(kLogTag, why + "; a client wrote UTCDate since, so the mount keeps that time");
                    return;
                }
                if (!polled_.fault().empty() || !link_alive()) {
                    ALPACA_LOG_WARN(kLogTag, why + "; the mount is not answering, so its clock is left alone");
                    return;
                }
                if (!motion_active_locked()) {
                    if (!mount_utc_offset_east_) {
                        ALPACA_LOG_WARN(kLogTag,
                                        why + "; the mount's UTC offset is unknown, so its clock is left alone");
                        return;
                    }
                    try {
                        write_mount_clock_locked(&io, std::chrono::system_clock::now(), *mount_utc_offset_east_);
                    } catch (const std::exception& e) {
                        ALPACA_LOG_WARN(kLogTag, why +
                                                     "; the mount clock re-sync failed, the mount keeps its own "
                                                     "clock: " +
                                                     e.what());
                        return;
                    }
                    ALPACA_LOG_INFO(kLogTag, why + "; mount clock re-synced to the host clock");
                    return;
                }
            }
            if (clock_.now() >= give_up_at) {
                ALPACA_LOG_WARN(kLogTag, why +
                                             "; the mount kept moving, so its clock is left alone: the next host "
                                             "clock change or a client UTCDate write sets the mount clock");
                return;
            }
            if (!waited) {
                ALPACA_LOG_INFO(kLogTag, why +
                                             "; the mount is moving, the mount clock re-sync waits for the motion "
                                             "to end");
                waited = true;
            }
            if (!ctx.wait_for(util::kHostClockResyncMotionPoll)) return;  // a Disconnect
        }
    }

public:
    // ── Test seams (rainbowastro_telescope_driver.h) ───────────────────────────────────────────────────────────

    // The hook and spawn seams, for seams_for_testing().
    RainbowAstroTelescopeSeams& seams() { return seams_; }

    void set_status_poll_paused_for_testing(bool paused) {
        const bool was_paused = status_poll_paused_for_testing_.exchange(paused);
        if (paused && !was_paused) {
            stop_status_poller();
        } else if (!paused && was_paused && published_connected_.load() && link_alive()) {
            polled_.restart_poll_for_testing();
        }
    }

    bool poll_status_tick_for_testing(int tick) {
        if (!published_connected_.load() || !link_alive()) {
            return false;
        }
        forced_poll_tick_ = tick;
        polled_.poll_now_for_testing();  // the module counts a failure and runs on_lost() as on the poll thread
        forced_poll_tick_ = -1;
        return published_connected_.load() && link_alive();
    }

    bool clock_resync_running_for_testing() const { return resync_slot_.running(); }

    int client_io_waiting_for_testing() const { return client_io_waiting_.load(); }

    std::optional<RatePresetForTesting> rate_preset_for_testing(RateSlot slot) const {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const auto s = static_cast<std::size_t>(slot);
        if (s >= rates_.baseline.size() || (!rates_.known[s] && !rates_.written[s])) {
            return std::nullopt;
        }
        return RatePresetForTesting{rates_.baseline[s], rates_.written[s]};
    }

    // One :GR# without the I/O lock: Wire refuses it with an AlpacaException and nothing reaches the wire.
    bool exchange_without_io_lock_for_testing() {
        return wire().call([](RainbowAstroProtocolWrapper& protocol) { return protocol.read_right_ascension(); }).ok();
    }

private:
    // ── Members (destroyed last-declared-first: the slots and the poll before the state they use, DESIGN A.3) ──

    // Decision 0005: every wait, sleep, hold window and deadline of this driver, and the wrapper's loss stamps.
    util::TaskClock& clock_;
    const int device_number_;
    const TelescopeOptions options_;
    // The endpoint. Touched only under transition_mutex_ (connect_resolved() rewrites it from the resolver, #659).
    ConnectionInfo info_;
    bool info_resolved_ = false;
    util::ConnectionResolver<ConnectionInfo> resolver_;
    // Early: outlives every slot body and the poll.
    std::unique_ptr<RainbowAstroProtocolWrapper> wire_;

    // Lock order: see the comment at the top of the class.
    std::mutex transition_mutex_;
    std::mutex initiator_mutex_;
    std::mutex clock_write_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    mutable std::mutex firmware_mutex_;  // leaf: firmware_text_, endpoint_text_
    mutable std::mutex io_turn_mutex_;   // leaf: the poll's and the writers' yield to a waiting client
    mutable std::condition_variable io_turn_cv_;
    util::LockGate lock_gate_{io_mutex_, mutex_, kLogTag};

    std::atomic<bool> connected_{false};            // a session is open (set by the connect thread before publish)
    std::atomic<bool> published_connected_{false};  // the connect finished; cleared at the first sign of a loss
    mutable std::atomic<int> client_io_waiting_{0};
    mutable std::atomic<int> stop_waiting_{0};
    std::atomic<int> initiators_waiting_{0};

    // Under firmware_mutex_.
    std::string firmware_text_;
    std::string endpoint_text_;

    // Under mutex_.
    std::optional<double> target_ra_;
    std::optional<double> target_dec_;
    bool at_park_ = false;
    bool parking_ = false;
    bool at_home_ = false;
    // Under mutex_: moves on with every connect and disconnect. After a link loss check_connected() refuses until then.
    std::uint64_t session_ = 0;
    double park_altitude_degrees_;  // the SetPark position (Park slews there with :Sa/:Sz/:MA#)
    double park_azimuth_degrees_;
    std::optional<Site> site_;
    std::optional<double> dec_axis_offset_;  // :CG3#
    util::UtcOffset utc_offset_;
    std::optional<int> mount_utc_offset_east_;
    bool client_utc_warned_ = false;
    mutable bool pier_side_fallback_warned_ = false;  // past_pole_locked()'s WARN, once per connection
    // The side past_pole_locked() answers without an axis reading (true: pierWest): the side last read, else the
    // hour-angle prediction. Predicted again when a slew ends (repredict_pier_side_locked()), turned over when a Dec
    // jog passes a pole (follow_dec_jog_locked()), never changed by a Sync.
    mutable std::optional<bool> pier_side_latch_;
    std::optional<DecJogWatch> dec_jog_watch_;  // from a MoveAxis on axis 1 until kDecJogRunOut after its stop
    std::atomic<std::uint64_t> utc_write_generation_{0};
    std::optional<std::pair<double, double>> axis_rate_range_;
    RateRegister rates_;
    util::MotionOwner motion_owner_;
    // The next Connect stops the mount first: a motion ran when the link was lost, or a :Q# for a motion is not
    // verified (#4029), or an axis stop after an unverified one of a time limit (#4396). A verified stop, polls of a
    // mount at rest or an accepted GOTO, Park or FindHome end it, a Disconnect does not. Under mutex_.
    util::RelinkMotionStop relink_stop_;
    std::optional<GotoWatch> goto_watch_;
    std::optional<KeptMotionError> motion_error_;
    std::array<std::optional<std::string>, 2> cap_error_;
    std::optional<std::size_t> last_failed_cap_;  // only read while both axes have a report
    std::optional<std::string> stop_error_;
    util::HoldWindow slew_hold_;
    util::SlewSettle settle_;  // SlewSettleTime (lock-free) and the settle time a landed GOTO opens (under mutex_)
    util::HoldWindow stop_hold_;
    std::array<util::HoldWindow, 2> pulse_hold_;
    std::array<bool, 2> pulse_turn_off_owed_{};
    std::array<std::optional<std::string>, 2> pulse_error_;  // a turn-off that never went out, for IsPulseGuiding
    std::array<Direction, 2> pulse_direction_{};             // of the pulse that owes the turn-off
    std::array<bool, 2> jog_{};
    std::array<double, 2> jog_rate_{};
    // #4029: per axis, the running jog had an earlier time limit whose stop no check has verified; mutex_. Read it with
    // limit_stop_unverified_locked().
    std::array<bool, 2> limit_stop_unverified_{};
    std::optional<bool> tracking_before_move_;
    int expected_mme_ = 0;  // MME frames the driver's own :Q# will cause (B.4)
    util::HoldWindow expected_mme_window_;
    std::mutex stop_check_start_mutex_;  // orders a newer stop check's start after an older one's (issue #4057)
    std::uint64_t stop_epoch_ = 0;
    std::optional<std::uint64_t> stop_check_epoch_;  // the epoch the running stop check started with
    bool loss_noted_ = false;
    util::LinkLostStamp link_lost_stamp_;
    std::uint64_t sample_seq_ = 0;
    std::array<int, kOptionalReadCount> optional_misses_{};
    std::array<std::string, kOptionalReadCount> last_diagnostics_{};

    // Lock-free client values.
    std::atomic<double> aperture_diameter_m_{0.0};
    std::atomic<double> focal_length_m_{0.0};
    std::atomic<double> site_elevation_m_;  // NaN until configured or a client sets it

    // The poll's control flags.
    std::atomic<bool> skip_next_probe_{false};
    std::atomic<bool> poll_cancel_requested_{false};
    std::atomic<bool> status_poll_paused_for_testing_{false};
    std::atomic<int> next_poll_tick_{0};
    std::atomic<int> forced_poll_tick_{-1};

    // Test seams, the spawns bound in the constructor; empty in production. Declared before the slots, whose bodies run
    // the hooks.
    RainbowAstroTelescopeSeams seams_;

    util::HostClockWriteGate host_clock_gate_{kLogTag};

    // One generation per slot (decision 0006 "Generations").
    util::OperationGeneration poll_gen_;
    util::OperationGeneration motion_gen_;
    std::array<util::OperationGeneration, 2> pulse_gen_;
    util::OperationGeneration stop_gen_;
    util::OperationGeneration resync_gen_;

    // LAST (destroyed first): the slots and the poll, whose bodies use everything above.
    util::AsyncOperation resync_slot_{"Rainbow Astro clock re-sync", resync_gen_, clock_};
    util::AsyncOperation stop_slot_{"Rainbow Astro stop verify", stop_gen_, clock_};
    std::array<util::AsyncOperation, 2> pulse_slot_{
        {{"Rainbow Astro pulse RA", pulse_gen_[0], clock_}, {"Rainbow Astro pulse Dec", pulse_gen_[1], clock_}}};
    util::AsyncOperation motion_slot_{"Rainbow Astro motion", motion_gen_, clock_};
    util::MoveAxisCap move_axis_cap_{"Rainbow Astro", clock_, "the driver stopped it"};
    mutable util::PolledState<PolledFrame> polled_{
        clock_, poll_gen_,
        util::PolledState<PolledFrame>::Config{kStatusPollPeriod, kLinkFaultThreshold, kSnapshotMaxAge, kDeviceLabel,
                                               util::kLinkStalenessBound},
        [this] { return probe(); }, [this] { declare_poll_loss(); }};
};

RainbowAstroTelescopeDriver* as_driver(TelescopeDriver& driver) {
    return dynamic_cast<RainbowAstroTelescopeDriver*>(&driver);
}

const RainbowAstroTelescopeDriver* as_driver(const TelescopeDriver& driver) {
    return dynamic_cast<const RainbowAstroTelescopeDriver*>(&driver);
}

}  // namespace

// ── Models ──────────────────────────────────────────────────────────────────────────────────────────────────────

std::optional<Model> parse_model(std::string_view name) {
    for (const auto& row : kModels) {
        if (row.name == name) {
            return row.model;
        }
    }
    return std::nullopt;
}

std::string_view model_name(Model model) { return model_row(model).name; }

// ── Factories ───────────────────────────────────────────────────────────────────────────────────────────────────

std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope(int device_number, const ConnectionInfo& connection_info,
                                                               const TelescopeOptions& options,
                                                               util::TaskClock& clock) {
    return std::make_unique<RainbowAstroTelescopeDriver>(device_number, connection_info,
                                                         util::ConnectionResolver<ConnectionInfo>{}, options, clock);
}

std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver, const TelescopeOptions& options,
    util::TaskClock& clock) {
    if (!connection_resolver) {
        throw AlpacaException("Rainbow Astro telescope: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<RainbowAstroTelescopeDriver>(device_number, ConnectionInfo{},
                                                         std::move(connection_resolver), options, clock);
}

// B.10: the mount_index-th serial mount of scan_rainbowastro_mounts() (FTDI ports, read-only probes; a port another
// connected Rainbow Astro entry holds is counted unprobed, so every mount keeps its index); with none at index 0, the
// mount's own WiFi access point, unprobed (a probe would take the access point's only client slot; the connect then
// runs the identity check and a silent :AV# reads as a stale endpoint). The index selection and the out-of-range
// refusal stay here, in the connection resolver (decision 0029 rule 3): no mount at all is the shared "found on any
// serial port" refusal, an index past the mounts found names the index and the count.
ConnectionInfo resolve_rainbowastro_auto(int mount_index, const catalog::AttachedDeviceRoots& roots) {
    const std::vector<std::string> mounts = scan_rainbowastro_mounts(roots, kDefaultResponseTimeoutMs);
    if (mount_index >= 0 && static_cast<std::size_t>(mount_index) < mounts.size()) {
        return ConnectionInfo{.type = ConnectionType::Serial,
                              .port_path = mounts[static_cast<std::size_t>(mount_index)],
                              .auto_resolved = true};
    }
    if (mount_index == 0) {
        ALPACA_LOG_INFO(kLogTag, std::string("No Rainbow Astro mount answered on a USB serial port; trying its WiFi "
                                             "access point ") +
                                     kDefaultHost + ":" + std::to_string(kDefaultTcpPort));
        ConnectionInfo info;
        info.type = ConnectionType::Network;
        info.host = kDefaultHost;
        info.tcp_port = kDefaultTcpPort;
        info.auto_resolved = true;
        return info;
    }
    if (mounts.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message(kDeviceLabel), AlpacaError::NotConnected);
    }
    throw AlpacaException(std::string(kDeviceLabel) + " index " + std::to_string(mount_index) +
                              " out of range (detected " + std::to_string(mounts.size()) + ")",
                          AlpacaError::NotConnected);
}

std::unique_ptr<TelescopeDriver> create_rainbowastro_telescope_auto(int device_number, int mount_index,
                                                                    const TelescopeOptions& options,
                                                                    const catalog::AttachedDeviceRoots& roots) {
    return create_rainbowastro_telescope_deferred(
        device_number, [mount_index, roots] { return resolve_rainbowastro_auto(mount_index, roots); }, options);
}

// ── Test seams ──────────────────────────────────────────────────────────────────────────────────────────────────

RainbowAstroTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<RainbowAstroTelescopeDriver&>(driver).seams();
}

void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* d = as_driver(driver)) {
        d->set_status_poll_paused_for_testing(paused);
    }
}

bool poll_status_tick_for_testing(TelescopeDriver& driver, int tick) {
    auto* d = as_driver(driver);
    return d != nullptr && d->poll_status_tick_for_testing(tick);
}

bool clock_resync_running_for_testing(const TelescopeDriver& driver) {
    const auto* d = as_driver(driver);
    return d != nullptr && d->clock_resync_running_for_testing();
}

int client_io_waiting_for_testing(const TelescopeDriver& driver) {
    const auto* d = as_driver(driver);
    return d != nullptr ? d->client_io_waiting_for_testing() : 0;
}

std::optional<RatePresetForTesting> rate_preset_for_testing(const TelescopeDriver& driver, RateSlot slot) {
    const auto* d = as_driver(driver);
    return d != nullptr ? d->rate_preset_for_testing(slot) : std::nullopt;
}

bool exchange_without_io_lock_for_testing(TelescopeDriver& driver) {
    auto* d = as_driver(driver);
    return d != nullptr && d->exchange_without_io_lock_for_testing();
}

}  // namespace alpacacore::vendor::rainbowastro
