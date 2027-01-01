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

#include <alpacacore/async_connectable.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/client_utc_warning.h>
#include <alpacacore/util/command_unanswered.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/device_location_store.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/findhome_sensor_search.h>
#include <alpacacore/util/gps_status.h>
#include <alpacacore/util/hold_window.h>
#include <alpacacore/util/host_clock_trust.h>
#include <alpacacore/util/host_clock_write_gate.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/lock_gate.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_owner.h>
#include <alpacacore/util/motion_safety.h>
#include <alpacacore/util/move_axis_cap.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/raw_command_policy.h>
#include <alpacacore/util/slew_settle.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/telescope_command_gate.h>
#include <alpacacore/util/units.h>
#include <alpacacore/util/utc_offset.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>
#include <alpacacore/vendor/ioptron/ioptron_telescope_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <ctime>
#include <functional>
#include <limits>
#include <mutex>
#include <numbers>
#include <optional>
#include <sstream>
#include <thread>
#include <type_traits>
#include <utility>

namespace alpacacore::vendor::ioptron {

// iOptron's limits for the telescope command gate (#2258). PulseGuide takes up to 99999 ms (the protocol's 5-digit
// duration field); MoveAxis moves axes 0 and 1, and its discrete arrow speeds stay the driver's check after the gate.
// The guide-rate static check is finite and greater than 0 (denorm_min is the smallest double above 0); the mount's
// range is validate_guide_rate_value()'s check, which also runs before the connection check (#2257).
constexpr util::TelescopeCommandLimits kCommandLimits = [] {
    util::TelescopeCommandLimits limits;
    limits.clock_range = util::MountClockRange::SinceJ2000;
    limits.pulse_guide_max_ms = 99999;
    limits.move_axis_axes = 2;
    limits.guide_rate_ra_min = std::numeric_limits<double>::denorm_min();
    limits.guide_rate_dec_min = std::numeric_limits<double>::denorm_min();
    limits.texts.pulse_direction = "PulseGuide direction must be 0-3";
    limits.texts.pulse_duration = "PulseGuide duration must be 0-99999 ms";
    limits.texts.move_axis_axis = "Axis must be 0 (Primary) or 1 (Secondary)";
    limits.texts.move_axis_rate_not_finite = "Axis rate out of range";
    limits.texts.guide_rate_not_finite = "GuideRate must be a finite number greater than 0";
    limits.texts.guide_rate_range = "GuideRate must be a finite number greater than 0";
    limits.tracking_rate_max = 4;  // DriveRates 0-3 and 4, the custom rate
    limits.texts.tracking_rate = "Invalid tracking rate";
    // The Alt/Az slews check the site before the parked state; azimuth 360 is refused.
    limits.alt_az_azimuth_360 = false;
    limits.alt_az_site_first = true;
    limits.texts.altitude_range = "altitude must be in [-90, 90] degrees";
    limits.texts.azimuth_range = "azimuth must be in [0, 360) degrees";
    limits.texts.alt_az_texts_name_member = true;
    return limits;
}();

// Decision 0010, iOptron adoption (#2491). One poll body reads :GLS#, :GEP# and :GAC# every kStatePollPeriod (start to
// start; ticks a slow probe ran over are skipped, never made up) and publishes them as one frame; the getters read the
// frame and send nothing. kSnapshotMaxAge is the FRESHNESS bound: a frame older than it reads stale and is still
// served. It is not the bound at which a getter refuses: that is the link-loss policy of decision 0009
// (util::kLinkStalenessBound).
constexpr auto kStatePollPeriod = std::chrono::milliseconds(250);
// Decision 0022 rule 3 (#3386): the pre-motion guard. A no-motion `:GLS#` status before any status since the command
// showed motion does not end a GOTO, Park or FindHome until this long after the command, in case the firmware still
// reports its old status. On the HAE29C (2026-12-20) the first `:GLS#` after `:MS1#`, `:MP1#`, `:MSH#` and `:MH#`
// already read 2, 21 to 179 ms after the command; HEM and CEM firmware was not measured, so the grace keeps a margin
// over that and over Wi-Fi latency. A status that shows motion ends the guard at once. The guard is
// stopped_counts_from_; slew_hold_, the client-facing Slewing window, has the same length and decides no landing.
constexpr auto kSlewStartGrace = std::chrono::seconds(2);
constexpr auto kSnapshotMaxAge = std::chrono::milliseconds(1000);
constexpr int kStatePollFaultThreshold = 3;
static_assert(kSnapshotMaxAge >= 2 * kStatePollPeriod, "two poll periods, or a healthy link reads stale");
static_assert(kSnapshotMaxAge < util::kLinkStalenessBound, "freshness must undercut the link-loss bound");
// After a :GAC# that timed out, Alt/Az is read on every this-many-th tick until it answers again (the status and the
// position are read on every tick), so a mount that never answers it adds one reply timeout per four probes.
constexpr int kAltAzBackoffTicks = 4;
// Issue #2766: a :GAL# altitude limit at or below this lets the firmware GOTO the tube into the ground or the tripod
// (builds before 5.0.0-beta.1 wrote -89 on a refused GOTO), so GOTOs (equatorial and Alt/Az) are refused until the hand
// controller raises it or the device's "Accept a low altitude limit" setting is on.
constexpr int kLowAltitudeLimitDeg = -30;
// Issue #2770: how often the MoveAxis cap body checks the jog's altitude against the :GAL# limit, the poll period.
constexpr auto kJogFloorCheckInterval = kStatePollPeriod;
// Issue #2770: the smallest altitude change the jog floor counts as motion, 1 arcsec.
constexpr double kJogFloorStepDeg = 1.0 / 3600.0;

// One polled frame (decision 0010). Raw, as the mount said it: the Sync offsets, the pulse holds and the read-back
// windows of a client's write stay driver state and are applied when a getter serves it. Small and copyable.
struct PolledFrame {
    bool position_known = false;
    double ra_hours = 0.0;  // :GEP#, with no Sync offset
    double dec_degrees = 0.0;
    int side_of_pier = -1;
    bool altaz_known = false;  // :GAC# is optional: a mount that answers the other two is alive
    double alt_degrees = 0.0;
    double az_degrees = 0.0;
    bool status_known = false;
    MountStatus status{};  // :GLS#, with no read-back overlay
    // Task clock, when the status exchange began: a status sampled inside a slew hold never ends it (decision 0022).
    std::chrono::steady_clock::time_point status_sampled_at{};
};

namespace {
// The driver whose state poll is running on this thread, null elsewhere. The poll's stop flag (poll_stop_) refuses the
// exchanges of that probe only: a watchdog's or a command's :Q# runs on its own thread and is never refused for it.
thread_local const void* tl_state_poll_driver = nullptr;
}  // namespace

/**
 * @brief iOptron mount telescope driver implementation.
 *
 * Implements the TelescopeDriver interface for iOptron mounts using
 * the RS-232 command protocol over serial or TCP connection.
 */
class iOptronTelescopeDriver final : public TelescopeDriver, protected alpacacore::AsyncConnectable {
    // Decision 0016 (#1829): getters never wait on device I/O. Two driver locks, in this order:
    //   transition_mutex_ -> io_mutex_ (the operation lock) -> mutex_ (the state lock, a leaf)
    // io_mutex_ keeps one command's exchanges and state writes together: every member that reaches the mount
    // (a command, a site getter whose TTL cache has lapsed, the poll's probe, the connect and the close) holds it for
    // the whole call. Some sequences must not be split: :SRA#/:Sd# set the target the :MS1# after them uses, and a
    // Park's :MP1# is followed by its park-position read. mutex_ is never held ACROSS an exchange: every call
    // through Wire drops it for the exchange and takes it back after. The protocol wrapper's own lock
    // serialises the wire itself; the slew and clock-sync bodies take the two locks like a command does.
    //
    // A member that needs no device access (Name, the targets, SiteElevation, UTCDate, the guide-rate cache,
    // the capability and limit getters) takes mutex_ alone (StateLock::Mode::State) and never waits behind
    // the wire. Every write to driver state happens under mutex_, so such a member never reads a torn value.
    // Most writers hold io_mutex_ as well, but some hold mutex_ alone (the clock-sync body publishing the
    // site and UTC offset, the slew-landing and failed-dispatch writes to slew_in_progress_), so a command
    // that read a value before an exchange and uses it after relies only on state that Mode::Io members write.
    //
    // The gate itself (which locks this thread holds, StateLock's two modes, dropping mutex_ around an
    // exchange) is util::LockGate (lock_gate.h, #1729). A full lock table refuses the StateLock with
    // DriverException before any lock is taken (decision 0016 Rule 6).

public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // The driver's state lock, with the operation lock above it in Mode::Io (util::StateLock). Mode::State is
    // for the members that take no operation lock and never reach the wire.
    using StateLock = util::StateLock;

private:
    // Every exchange with the mount goes through this gate (the driver's protocol wrapper behind it). The
    // caller holds the operation lock; it gives up the state lock for the call, if it holds it, and takes it
    // back after (also when the call throws). A caller without the operation lock is a defect: it throws
    // DriverException instead of reaching the wire.
    class Wire {
    public:
        explicit Wire(const iOptronTelescopeDriver& driver) : driver_(driver) {}

        template <typename F>
        decltype(auto) call(F&& f) const {
            auto& wrapper = driver_.wrapper_;
            const util::LockGate& gate = driver_.lock_gate_;
            if (!gate.holds_io()) {
                throw AlpacaException("iOptron: a mount exchange without the operation lock",
                                      AlpacaError::DriverException);
            }
            // A probe the Disconnect asked to stop sends nothing more (decision 0016 item 4): the exchange in
            // flight finishes, the next one is refused here, whichever effect of the probe asks for it.
            if (tl_state_poll_driver == &driver_) {
                driver_.throw_if_poll_stopped();
            }
            const LossStamp loss_stamp{driver_, wrapper, wrapper.link_alive()};
            return gate.exchange([&]() -> decltype(auto) { return f(wrapper); });
        }

        // Text under the wrapper's small mutexes, no I/O and never held across an exchange: called directly.
        std::string last_connect_error() const { return driver_.wrapper_.last_connect_error(); }
        std::string link_fault() const { return driver_.wrapper_.link_fault(); }

        bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) const {
            return call([&](auto& p) { return p.connect(info, cancel); });
        }
        void disconnect() const {
            call([](auto& p) { p.disconnect(); });
        }
        // Takes the wrapper's exchange mutex, so it is an exchange for the gate (decision 0009 rule 2b).
        void lose_link(const std::string& reason) const {
            call([&](auto& p) { p.lose_link(reason); });
        }
        MountInfo get_mount_info() const {
            return call([](auto& p) { return p.get_mount_info(); });
        }
        Position get_position() const {
            return call([](auto& p) { return p.get_position(); });
        }
        AltAz get_alt_az() const {
            return call([](auto& p) { return p.get_alt_az(); });
        }
        MountStatus get_status() const {
            return call([](auto& p) { return p.get_status(); });
        }
        SiteInfo get_site_info() const {
            return call([](auto& p) { return p.get_site_info(); });
        }
        SiteInfo get_site_info(const std::string& gut_reply) const {
            return call([&](auto& p) { return p.get_site_info(gut_reply); });
        }
        SiteInfo get_site_location() const {
            return call([](auto& p) { return p.get_site_location(); });
        }
        AltAz get_park_position() const {
            return call([](auto& p) { return p.get_park_position(); });
        }
        std::chrono::system_clock::time_point get_utc_time() const {
            return call([](auto& p) { return p.get_utc_time(); });
        }
        std::string read_utc_reply() const {
            return call([](auto& p) { return p.read_utc_reply(); });
        }
        void set_target_ra(double ra_hours) const {
            call([&](auto& p) { p.set_target_ra(ra_hours); });
        }
        void set_target_dec(double dec_degrees) const {
            call([&](auto& p) { p.set_target_dec(dec_degrees); });
        }
        GotoReply slew_to_ra_dec() const {
            return call([](auto& p) { return p.slew_to_ra_dec(); });
        }
        // A :Q# is owed until the stop check verifies it, sent or not (relink_stop_, #4029), but not with `owed` false:
        // the AbortSlew of a mount at rest. The caller holds the state gate, which guards relink_stop_; the Connect has
        // no need to (see there).
        void stop_slewing(bool owed = true) const {
            if (owed) driver_.relink_stop_.owe();
            call([](auto& p) { p.stop_slewing(); });
            if (owed) driver_.relink_stop_.owe(driver_.clock_.now());
        }
        void set_tracking(bool tracking) const {
            call([tracking](auto& p) {
                if (tracking) {
                    p.start_tracking();
                } else {
                    p.stop_tracking();
                }
            });
        }
        void park(bool zero_distance_workaround) const {
            call([&](auto& p) { p.park(zero_distance_workaround); });
        }
        void unpark() const {
            call([](auto& p) { p.unpark(); });
        }
        void set_park_position(double alt_degrees, double az_degrees) const {
            call([&](auto& p) { p.set_park_position(alt_degrees, az_degrees); });
        }
        void go_to_home() const {
            call([](auto& p) { p.go_to_home(); });
        }
        void find_home() const {
            call([](auto& p) { p.find_home(); });
        }
        void pulse_guide(int direction, int duration_ms) const {
            call([&](auto& p) { p.pulse_guide(direction, duration_ms); });
        }
        void set_longitude(double longitude_degrees) const {
            call([&](auto& p) { p.set_longitude(longitude_degrees); });
        }
        void set_latitude(double latitude_degrees) const {
            call([&](auto& p) { p.set_latitude(latitude_degrees); });
        }
        void set_hemisphere(bool is_northern) const {
            call([&](auto& p) { p.set_hemisphere(is_northern); });
        }
        void set_utc_time(std::chrono::system_clock::time_point utc_time) const {
            call([&](auto& p) { p.set_utc_time(utc_time); });
        }
        void set_timezone_offset(int offset_minutes) const {
            call([&](auto& p) { p.set_timezone_offset(offset_minutes); });
        }
        void set_dst_observed(bool observed) const {
            call([&](auto& p) { p.set_dst_observed(observed); });
        }
        void set_tracking_rate(int rate) const {
            call([&](auto& p) { p.set_tracking_rate(rate); });
        }
        void set_custom_tracking_rate(double rate_multiplier) const {
            call([&](auto& p) { p.set_custom_tracking_rate(rate_multiplier); });
        }
        std::pair<double, double> get_guide_rates() const {
            return call([](auto& p) { return p.get_guide_rates(); });
        }
        int get_altitude_limit() const {
            return call([](auto& p) { return p.get_altitude_limit(); });
        }
        void set_guide_rates(double ra_rate, double dec_rate) const {
            call([&](auto& p) { p.set_guide_rates(ra_rate, dec_rate); });
        }
        std::string send_command(const std::string& command) const {
            return call([&](auto& p) { return p.send_command(command); });
        }
        void send_command_blind(const std::string& command) const {
            call([&](auto& p) { p.send_command_blind(command); });
        }

    private:
        // Decision 0009 rule 3: the exchange that finds the link lost stamps it, once, on the task clock. A leaf
        // lock only, after the exchange returned or threw. Not while a Connect is still publishing: that
        // connect fails with NotConnected and the link was never Connected.
        struct LossStamp {
            const iOptronTelescopeDriver& driver;
            const iOptronProtocolWrapper& wrapper;
            const bool was_alive;
            ~LossStamp() {
                if (was_alive && !wrapper.link_alive() && driver.published_connected_.load()) {
                    driver.link_lost_at_.note(driver.clock_.now());
                }
            }
        };

        const iOptronTelescopeDriver& driver_;
    };

    Wire wire() const { return Wire(*this); }

public:
    /**
     * @brief Construct iOptron telescope driver.
     *
     * @param device_number Alpaca device number
     * @param connection_info Connection information (serial or network)
     */
    iOptronTelescopeDriver(int device_number, const ConnectionInfo& connection_info,
                           std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
                           std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect,
                           util::ConnectionResolver<ConnectionInfo> connection_resolver = {},
                           std::function<void()> before_slew_worker_lock = {},
                           std::function<void()> before_slew_reap = {}, std::function<void()> before_handoff_lock = {},
                           util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("iOptron"),
          clock_(clock),
          device_number_(device_number),
          connection_info_(connection_info),
          connection_resolver_(std::move(connection_resolver)),
          connected_(false),
          mount_info_(),
          target_ra_hours_(0.0),
          target_dec_degrees_(0.0),
          aperture_diameter_m_(0.0),
          focal_length_m_(0.0),
          site_latitude_cached_(0.0),
          site_longitude_cached_(0.0),
          site_info_valid_(false),
          hemisphere_north_(true),
          site_elevation_m_(site_elevation_m),
          timezone_offset_minutes_(0),
          timezone_offset_valid_(false),
          dst_observed_(false),
          last_site_info_fetch_(clock_.now()),
          cached_guide_rate_(),
          guide_rate_valid_(false),
          utc_query_supported_(true),
          fast_cache_until_(std::chrono::steady_clock::time_point{}),
          pending_site_latitude_(site_latitude_deg),
          pending_site_longitude_(site_longitude_deg),
          sync_time_on_connect_(sync_time_on_connect.value_or(true)),
          before_slew_worker_lock_(std::move(before_slew_worker_lock)),
          before_slew_reap_(std::move(before_slew_reap)),
          before_handoff_lock_(std::move(before_handoff_lock)) {
        // Initialize mount info (will be populated on connect)
        seams_.slew_spawn.bind(slew_);
        seams_.zero_search_watchdog_spawn.bind(zero_search_watchdog_);
        seams_.stop_verify_spawn.bind(stop_verify_);
        seams_.motion_bound_watchdog_spawn.bind(motion_bound_watchdog_);
        seams_.move_axis_cap_spawn.bind(move_axis_cap_);
        seams_.clock_sync_spawn.bind(clock_sync_);
        seams_.state_poll_spawn.bind(polled_);
    }

    ~iOptronTelescopeDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        // Cancel and join the async slew dispatch (slew slot) before any member it touches is
        // destroyed. Must run WITHOUT mutex_ held (the thread takes mutex_).
        reap_slew_dispatch();
        // The state poll too: it takes both locks, so it ends before the disconnect below closes the port, and a
        // probe the flag stopped sends nothing more.
        stop_state_poll();
        if (connected_) {
            // Destructors are implicitly noexcept; a throw from set_connected()
            // would call std::terminate(). Swallow any error during teardown.
            // Qualify the call so it binds statically (we want this class's
            // implementation, not virtual dispatch from a destructor).
            try {
                iOptronTelescopeDriver::set_connected(false);
            } catch (...) {
                // Best-effort disconnect on destruction; log and continue so
                // nothing escapes the noexcept destructor.
                ALPACA_LOG_WARN("iOptron", "Error disconnecting mount during destruction");
            }
        }
        // Unconditional, and last: both starts happen AFTER set_connected()
        // releases mutex_, so a connect can lose the race to a concurrent
        // disconnect and run its start_clock_sync() after that
        // disconnect's stop_clock_sync() has already returned. The
        // driver is then left with connected_ == false and a running clock-sync body
        // that the `if (connected_)` branch above never reaps, which would outlive
        // the members it touches. Both reapers are idempotent (each cancels and
        // joins its slot, a no-op when it is idle), so running them again here
        // costs nothing on the normal path. The zero search watchdog (#2432) is
        // started after find_home() releases its locks, so the same applies.
        stop_clock_sync();
        stop_zero_search_watchdog();
        stop_motion_bound_watchdog();
        move_axis_cap_.join();
        reap_slew_dispatch();
    }
    
    // AlpacaDriver interface
    
    int get_device_number() const override {
        return device_number_;
    }
    
    std::string get_name() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);  // no wire I/O: never waits behind a connect
        if (!mount_info_.model_name.empty()) {
            return "iOptron " + mount_info_.model_name;
        }
        return "iOptron Telescope";
    }
    
    DeviceType get_device_type() const override {
        return DeviceType::Telescope;
    }

    // Takes the state lock itself: call it with mutex_ released (the connect scan does, inside Wire::call), never
    // from a *_locked helper, since mutex_ is not recursive.
    std::string fallback_unique_id() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (mount_info_.model_code.empty()) {
            return "iOptron_" + std::to_string(device_number_);
        }
        return "iOptron_" + mount_info_.model_code + "_" + std::to_string(device_number_);
    }

    std::string get_description() const override {
        constexpr char description[] = "iOptron CEM, GEM, HEM, HAE, HAZ and SkyHunter mount";
        // Issue #2766: the last limit read's warning (the connect's, or a command's #3774), until the next connect or
        // disconnect.
        const int warning = altitude_limit_warning_.load();
        if (warning == kLimitNotRead) {
            return std::string(description) + " (warning: the mount's altitude limit could not be read; " +
                   (accept_low_altitude_limit_.load() ? "MoveAxis is refused)" : "GOTOs and MoveAxis are refused)");
        }
        if (warning != kNoLimitWarning) {
            return std::string(description) + " (warning: " + low_altitude_limit_text(warning) + ")";
        }
        return description;
    }

    // Issue #2766: the catalog factory's copy of the device's "Accept a low altitude limit" setting.
    void set_accept_low_altitude_limit(bool accept) { accept_low_altitude_limit_.store(accept); }
    bool accept_low_altitude_limit() const { return accept_low_altitude_limit_.load(); }

    std::string get_driver_info() const override {
        return "AlpacaCore iOptron Driver v1.0";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 4; }

    // Reads published_connected_, raised only at the end of a connect and dropped first on a
    // disconnect, so it takes no lock set_connected() holds and stays false while Connecting
    // is true (#910). The blocking-driver list lives in async_connectable.h. A lost link
    // (decision 0009: the wrapper's lock-free latch) reads false at once.
    bool get_connected() const override { return published_connected_.load() && !link_lost(); }

    // Takes no driver lock, never the coarse mutex_ that set_connected() holds across the connect. After a lost link,
    // the wrapper's loss reason, kept until the next Connect or Disconnect (decision 0009 rule 5); otherwise the poll's
    // latched fault, empty when none. The wrapper's text mutex and the module's health mutex are leaves no exchange
    // holds.
    std::string get_link_fault() const override {
        std::string lost = wrapper_.link_fault();
        if (!lost.empty()) {
            return lost;
        }
        return polled_.fault();
    }

    // Base always spawns (the old spawn-skip `if (connect == get_connected())`
    // is gone — it masked the no-op-connect flag-consumption bug, PR #115
    // round 4). A connect() on an already-connected mount costs one short
    // no-op task; a disconnect() racing that window is recorded and honored
    // by the task tail rather than spawning immediately.
    //
    // LATENCY NOTE: this driver's teardown joins the clock-sync body, which
    // can sit in multi-second serial protocol retries. When that teardown runs
    // as the base's DEFERRED disconnect (disconnect-races-connect path only),
    // connection_mutex_ is held throughout — concurrent connect()/disconnect()
    // and the destructor serialize behind it for the duration. Deliberate
    // (base class "COST" note); this driver is the worst case of it.
    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // The auto-detect factories need the driver's unique id inside the resolver,
    // and the id is assigned only after the driver exists. Call before the first connect.
    void set_location_index(int index) { location_index_ = index; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_connection_resolver(util::ConnectionResolver<ConnectionInfo> resolver) {
        connection_resolver_ = std::move(resolver);
    }

    static std::string location_of(const ConnectionInfo& info) {
        return info.type == ConnectionType::Network ? util::network_location_for(info.host, info.tcp_port)
                                                    : util::serial_location_for(info.port_path);
    }

    void set_connected(bool connected) override {
        // Decision 0016 (#1829): the whole call runs under transition_mutex_, which no getter takes, and holds
        // io_mutex_ from its first state write to its end. Every exchange below goes through Wire, so mutex_ is
        // free while the handshake, the post-connect reads and the close are on the wire: a getter meanwhile
        // reads NotConnected (check_connected()), its cache or its identity instead of waiting for them.
        // Issue #2419: a host clock change the server's timer saw while this call held transition_mutex_
        // (on_host_clock_changed() stores it as pending before it tries the lock) starts its re-sync on the way
        // out. Declared before the transition lock, so it drains after that lock is released: a change stored
        // after a check made under the lock would otherwise wait for the next set_connected().
        struct DrainPendingResync {
            iOptronTelescopeDriver& self;
            ~DrainPendingResync() { self.drain_pending_resync(); }
        } drain_pending_resync_on_exit{*this};
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Test seam: the last thing before transition_mutex_ is released, with no other driver lock held.
        struct ExitHook {
            const util::TestHook<void()>& hook;
            ~ExitHook() { hook.run_noexcept(); }
        } exit_hook{seams_.connected_exit};
        seams_.connected_entry();  // test seam: transition_mutex_ held
        const Wire protocol = wire();
        // Issue #2396 (AB-9): a GOTO or a MoveAxis that was running when the link dropped is stopped as the first
        // command of the next Connect that opens the port, never forgotten. The record is taken here, before the reap
        // below ends the slew body, on a Connect or a Disconnect over the lost link, and it is kept in
        // relink_stop_ until the stop check of a later session has verified the :Q#: a Connect that fails at any point
        // leaves it for the next one, although the session reset or the teardown has cleared the motion flags. A
        // Disconnect over a live link records only a MoveAxis stop that it could not send or that was not verified
        // (stop_jogs_before_close_locked(), #3904), and leaves a :Q# that was not verified on record (#4029): a GOTO
        // the client left running goes on.
        const auto end_session = [&](bool link_was_lost) {
            if (link_was_lost) {
                StateLock state(lock_gate_, StateLock::Mode::State);
                // A stop that was not verified counts: the mount may not have obeyed it (#3348).
                relink_stop_.note_link_lost(slew_in_progress_ || axis_move_active_primary_ ||
                                            axis_move_active_secondary_ || stop_unverified_locked());
            }
            // A disconnect, or a connect over a lost link (decision 0009 rule 4), ends the session's bodies
            // first, with no driver lock held: the clock-sync body and the slew dispatch take both locks, so a
            // join under either would deadlock, and a body mid-exchange must finish that exchange and then see
            // its stop before this call takes the operation lock, so it sends nothing more (the clock-sync
            // slot cases). transition_mutex_ keeps every other connect and disconnect out meanwhile. The zero
            // search watchdog takes both locks the same way (#2432), and so does the state poll: it is stopped first,
            // so a probe mid-exchange finishes that exchange and sends nothing more (poll_stop_).
            stop_state_poll();
            stop_clock_sync();
            stop_zero_search_watchdog();
            stop_motion_bound_watchdog();
            move_axis_cap_.join();
            {
                std::lock_guard<std::mutex> handoff_lock(slew_handoff_mutex_);
                reap_slew_dispatch();
            }
        };
        // Each decision below reads this one sample, so no path relinks with the old session's bodies still running. A
        // loss the sample misses is the next call's.
        bool lost = connected_ && link_lost();
        if (!connected || lost) end_session(lost);
        StateLock lock(lock_gate_);
        if (!lost && connected_ && link_lost()) {
            // #3921: the loss came after the sample, while this call joined or waited for the locks.
            lost = true;
            lock.unlock();
            end_session(lost);
            lock.lock();
        }

        ALPACA_LOG_INFO("iOptron", "set_connected called with: " + std::string(connected ? "true" : "false"));

        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_)) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_ && !lost)) {
            return;
        }
        // The connect check reads the link sample, so Connect over a lost link
        // reconnects (decision 0009 rule 4); the disconnect check reads the raw flag, so a
        // lost link still runs the teardown (#1289).
        if (connected ? connected_ && !lost : !connected_) {
            ALPACA_LOG_INFO("iOptron", "Already in requested state, returning");
            return;
        }

        if (connected) {
            ALPACA_LOG_INFO("iOptron", "Attempting to connect...");
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            if (connected_) {
                // Connect over a lost link (decision 0009 rule 4): end the dead session first, as
                // Disconnect does (its bodies were joined above), then connect afresh below, which
                // resets the rest of the session state.
                published_connected_ = false;
                connected_ = false;
                protocol.disconnect();  // the port is already released; clears the kept loss reason
            }

            // Auto-detected devices resolve their port or host here, not in the
            // factory: a persisted device is constructed at server start-up,
            // when a Wi-Fi mount has often not joined the network yet (#659).
            // The scan and the open run as one exchange: the state lock is released for them and taken
            // back before the outcome or its exception leaves. The connection members the scan writes are
            // read only under transition_mutex_, which this call holds; io_mutex_ stays held. The nested
            // exchanges inside rely on LockGate::exchange going straight through once the state lock is
            // dropped, and fallback_unique_id() takes mutex_ again inside the scan.
            protocol.call([&](auto&) {
                util::connect_resolved(
                    connection_info_, connection_resolved_, connection_resolver_,
                    [this, &protocol](const ConnectionInfo& info) {
                        ALPACA_LOG_INFO("iOptron", "Calling protocol.connect()...");
                        if (!protocol.connect(info, connect_cancel())) {
                            if (const std::string cancelled = connect_cancel_message("iOptron mount");
                                !cancelled.empty()) {
                                throw AlpacaException(cancelled);
                            }
                            ALPACA_LOG_ERROR("iOptron", "protocol.connect() returned false");
                            // The wrapper's reason (a port another connected device
                            // holds, a busy or missing port) reaches the client (#1202).
                            const std::string reason = protocol.last_connect_error();
                            const std::string message =
                                "Failed to connect to iOptron mount" + (reason.empty() ? std::string() : ": " + reason);
                            // A refused TCP connect, a vanished serial node, or a port another
                            // connected device now holds (#1202) means the
                            // resolved endpoint is gone: re-scan. A node that is present
                            // but would not open is not stale (busy, permissions).
                            if (info.type == ConnectionType::Network || util::serial_endpoint_stale(info.port_path)) {
                                throw util::StaleEndpoint(message);
                            }
                            throw AlpacaException(message);
                        }
                        // An auto-detected mount is remembered once it answered, so the next connect
                        // tries this place first. A configured port or host has no resolver and is
                        // never stored.
                        if (connection_resolver_) {
                            util::DeviceLocationStore::save(util::location_key(get_unique_id(), location_index_),
                                                            location_of(info));
                        }
                    },
                    "iOptron");
            });
            ALPACA_LOG_INFO("iOptron", "protocol.connect() returned true");
            const bool relink_stop_sent = relink_stop_.stop_owed();
            if (relink_stop_sent) {
                try {
                    protocol.stop_slewing();
                    ALPACA_LOG_WARN("iOptron", "Sent :Q# for the motion running when the last session ended");
                } catch (const std::exception& e) {
                    protocol.disconnect();
                    throw AlpacaException(
                        std::string("Failed to connect to iOptron mount: the stop for the motion running when the "
                                    "last session ended could not be sent: ") +
                        e.what());
                }
            }
            site_info_valid_ = false;
            site_latitude_known_ = site_longitude_known_ = false;
            guide_rate_valid_ = false;
            altitude_limit_deg_.reset();
            altitude_limit_warning_ = kNoLimitWarning;
            utc_offset_.clear();
            clock_sync_connect_pass_done_ = false;
            client_disagreement_warned_ = false;
            // The frame, the fault and the loss latch of the last session go, and the poll may run again (the stop
            // flag is only ever set with the poll joined).
            polled_.reset();
            poll_stop_ = false;
            altaz_skip_ticks_ = 0;
            dec_guide_calibration_attempted_ = false;
            dec_guide_calibrated_ = false;
            dec_guide_inverted_ = true;
            dec_guide_calibration_side_ = -1;
            dec_guide_calibration_in_progress_.store(false);
            axis_move_active_primary_ = false;
            axis_move_active_secondary_ = false;
            park_override_until_ = std::chrono::steady_clock::time_point{};
            park_finalize_pending_ = false;
            tracking_override_until_ = std::chrono::steady_clock::time_point{};
            tracking_rate_override_until_ = std::chrono::steady_clock::time_point{};
            clear_hold_windows_locked();
            slew_in_progress_ = false;
            reset_landing_sample_locked();
            note_unlanded_zero_search_locked();
            driver_motion_ = DriverMotion::None;
            utc_query_supported_ = true;
            pulse_guiding_hold_ra_hours_ = 0.0;
            pulse_guiding_ra_baseline_hours_ = 0.0;
            pulse_guiding_ra_expected_delta_hours_ = 0.0;
            pulse_guiding_dec_baseline_degrees_ = 0.0;
            pulse_guiding_dec_expected_delta_degrees_ = 0.0;
            pulse_guiding_hold_dec_degrees_ = 0.0;
            target_ra_set_ = false;
            target_dec_set_ = false;
            target_ra_hours_ = 0.0;
            target_dec_degrees_ = 0.0;
            sync_offset_ra_hours_ = 0.0;
            sync_offset_dec_degrees_ = 0.0;
            motion_owner_.cancel(util::MotionOwner::kBothAxes);
            invalidate_slew_error_locked();
            // The mount clock is sampled once, before Connected is published (the getter makes no exchange). The
            // one :GUT# reply also gives the site's timezone and DST to the prefetch below, so the connect sends
            // :GUT# once (#1784). The two fields are judged apart: an unusable UTC still leaves usable site fields.
            std::optional<std::string> gut_reply;
            try {
                gut_reply = protocol.read_utc_reply();
            } catch (const std::exception& e) {
                ALPACA_LOG_DEBUG("iOptron", "Mount UTC unavailable on connect: " + std::string(e.what()));
            }
            util::UtcOffset mount_time;
            if (gut_reply) {
                try {
                    mount_time.set(iOptronProtocolWrapper::parse_utc_time(*gut_reply), clock_.now());
                } catch (const std::exception& e) {
                    ALPACA_LOG_DEBUG("iOptron", "Mount UTC unavailable on connect: " + std::string(e.what()));
                }
            }
            utc_offset_ = mount_time;
            // The site cache is primed before connected_ is published: a getter that arrives during these reads
            // answers NotConnected at once (check_connected_before_lock()) instead of waiting behind them.
            prefetch_site_locked(gut_reply ? &*gut_reply : nullptr);
            read_guide_rate_locked();
            read_mount_limits_locked();
            mount_info_ = protocol.get_mount_info();  // a failed identity query returns an empty record
            // The reads above log and carry on when they fail; a cable pulled during them lost
            // the link (the wrapper released the port), so this Connect fails rather than
            // publishing a mount that is gone. The reason goes with the failure and is not kept.
            const auto fail_on_lost_link = [&] {
                if (!link_lost()) return;
                const std::string reason = protocol.link_fault();
                if (lock.owns_lock()) lock.unlock();
                stop_state_poll();  // with no driver lock held: it takes both
                polled_.reset();
                lock.lock();
                protocol.disconnect();
                throw AlpacaException("Failed to connect to iOptron mount: " + reason, AlpacaError::NotConnected);
            };
            fail_on_lost_link();
            // The first frame: the poll's first probe is the seed. It publishes a frame even when the mount answers
            // the connect's reads but not these (the getters then say "not known yet"), so a connect does not fail for
            // it. The poll starts with no driver lock held (AsyncOperation rule 10); it takes both for its reads, and
            // Connected is published only once a frame exists, so a getter never meets "no state frame" while
            // Connected is true.
            lock.unlock();
            seeding_ = true;
            bool poll_started = false;
            try {
                poll_started = polled_.start();
            } catch (...) {
                seeding_ = false;
                stop_state_poll();
                polled_.reset();
                lock.lock();
                protocol.disconnect();
                throw;
            }
            seeding_ = false;
            lock.lock();
            fail_on_lost_link();  // a pull the seed or an earlier read met: NotConnected, not "did not start"
            if (!poll_started) {
                lock.unlock();
                stop_state_poll();
                polled_.reset();
                lock.lock();
                protocol.disconnect();
                throw AlpacaException("Failed to connect to iOptron mount: the state poll did not start",
                                      AlpacaError::DriverException);
            }
            connected_ = true;
            unverified_stop_.reset();
            if (relink_stop_sent) {
                request_stop_verify_locked();  // checked and sent again, as AbortSlew's (#2760, #3348)
            }
            fast_cache_until_ = clock_.now() + kFastCacheGrace;
            std::string mount_desc = mount_info_.model_name.empty()
                                         ? "unknown model"
                                         : mount_info_.model_name + " (" + mount_info_.model_code + ")";
            ALPACA_LOG_INFO(
                "iOptron", "Connected to " + mount_desc + " over " +
                               std::string(connection_info_.type == ConnectionType::Serial ? "Serial/USB" : "Network"));
            published_connected_ = true;  // the connect is complete (#910)
            lock.unlock();
            // The connect's body reads the host clock's trust itself, so a change seen during the connect needs
            // no re-sync of its own (#2419), and its decision is this connection's first (#2480).
            host_clock_gate_.drop_owed();
            host_clock_gate_.begin_connect();
            // After the locks are released: the body takes both.
            start_clock_sync();
            start_pending_stop_verify();
            return;
        }

        ALPACA_LOG_INFO("iOptron", "Disconnecting...");
        // The bodies were joined above. The state is cleared under mutex_, then the close runs under io_mutex_
        // with mutex_ released for it (decision 0016 item 4), so a member that gets a lock meanwhile reads
        // NotConnected and no exchange sees a closed port.
        stop_jogs_before_close_locked();
        published_connected_ = false;
        connected_ = false;
        site_info_valid_ = false;
        site_latitude_known_ = site_longitude_known_ = false;
        guide_rate_valid_ = false;
        altitude_limit_deg_.reset();
        altitude_limit_warning_ = kNoLimitWarning;
        utc_offset_.clear();
        polled_.reset();  // the poll was joined above
        altaz_skip_ticks_ = 0;
        dec_guide_calibration_attempted_ = false;
        dec_guide_calibrated_ = false;
        dec_guide_inverted_ = true;
        dec_guide_calibration_side_ = -1;
        dec_guide_calibration_in_progress_.store(false);
        utc_query_supported_ = true;
        sync_offset_ra_hours_ = 0.0;
        sync_offset_dec_degrees_ = 0.0;
        fast_cache_until_ = std::chrono::steady_clock::time_point{};
        clear_jogs_locked();
        park_override_until_ = std::chrono::steady_clock::time_point{};
        park_finalize_pending_ = false;
        tracking_override_until_ = std::chrono::steady_clock::time_point{};
        tracking_rate_override_until_ = std::chrono::steady_clock::time_point{};
        clear_hold_windows_locked();
        slew_in_progress_ = false;
        reset_landing_sample_locked();
        note_unlanded_zero_search_locked();
        driver_motion_ = DriverMotion::None;
        pulse_guiding_hold_ra_hours_ = 0.0;
        pulse_guiding_ra_baseline_hours_ = 0.0;
        pulse_guiding_ra_expected_delta_hours_ = 0.0;
        pulse_guiding_dec_baseline_degrees_ = 0.0;
        pulse_guiding_dec_expected_delta_degrees_ = 0.0;
        pulse_guiding_hold_dec_degrees_ = 0.0;
        target_ra_set_ = false;
        target_dec_set_ = false;
        target_ra_hours_ = 0.0;
        target_dec_degrees_ = 0.0;
        motion_owner_.cancel(util::MotionOwner::kBothAxes);
        invalidate_slew_error_locked();
        protocol.disconnect();
        ALPACA_LOG_INFO("iOptron", "Disconnected from mount");
    }

    // "gps_status": whether the mount's GPS receiver holds a fix, with the receiver's own latitude and
    // longitude (issue #1277). Every iOptron mount answers :GLS#, so it is listed whenever connected.
    static constexpr std::string_view kGpsStatusAction = "gps_status";

    std::vector<std::string> get_supported_actions() const override {
        // connected_ and the wrapper's loss latch are atomic: no mutex_, so a command_* exchange holding it cannot
        // stall this getter. Every action is listed while connected.
        if (!connected_.load() || link_lost()) return {};
        constexpr std::array actions{kGpsStatusAction, util::kFindHomeSensorSearchAction, util::kMotionSafetyAction};
        return {actions.begin(), actions.end()};
    }

    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;  // neither action takes any
        if (util::is_findhome_sensor_search_action(action_name)) {
            // From the model code read at connect, no device I/O: FindHome is the :MSH# zero sensor search only on
            // the HAE29C (zero_search_active(), #2420); every other model's :MH# slews to the stored home.
            // The same connection test as the list and CanAction, so the three never disagree mid-transition.
            if (!connected_.load() || link_lost()) {
                throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
            }
            StateLock lock(lock_gate_, StateLock::Mode::State);
            const bool sensor_search = zero_search_active();
            return util::format_findhome_sensor_search(
                sensor_search, sensor_search ? util::kFindHomeZeroSensorSearch : util::kFindHomeGotoStoredHome,
                mount_info_.model_code);
        }
        if (util::is_motion_safety_action(action_name)) {
            // #2819: SideOfPier is the hour-angle model with a site (the :GEP# digit is not read); the altitude
            // limit is the firmware's. No :MS2# re-aim since #2510.
            if (!connected_.load() || link_lost()) {
                throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
            }
            return util::format_motion_safety(!allow_raw_motion_commands(), util::PierSideSource::HaModel, true);
        }
        if (!util::is_gps_status_action(action_name)) {
            throw AlpacaException("Action not supported: " + std::string(action_name),
                                  AlpacaError::ActionNotImplemented);
        }
        StateLock lock(lock_gate_);
        check_connected();
        // :GLS# digit 17 is 2 only for valid GPS data; the site in the same reply is then the receiver's
        // reading. Without a fix the reply holds the stored site, which must not be reported as GPS.
        const SiteInfo site = wire().get_site_location();
        const bool fix = (site.gps_status == 2);
        if (!fix) return util::format_gps_status(false, std::nullopt, std::nullopt);
        require_valid_site_coordinates(site);
        return util::format_gps_status(true, site.latitude_degrees, site.longitude_degrees);
    }

    bool can_action(std::string_view action_name) const override {
        if (util::is_findhome_sensor_search_action(action_name) || util::is_motion_safety_action(action_name)) {
            return connected_.load() && !link_lost();
        }
        return connected_.load() && !link_lost() && util::is_gps_status_action(action_name);
    }

    // #2818: each Command* member refuses a command off the iOptron read list (InvalidOperation) after the
    // connection check and before any I/O, whatever `raw` says, unless the device's "Allow raw motion commands"
    // setting is on; it sends the string the policy returns, never the client's original.
    std::string command_blind(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::Ioptron, util::kCommandBlindMember, command, allow_raw_motion_commands());

        const Wire protocol = wire();
        if (util::allowed_raw_read(util::RawCommandProtocol::Ioptron, checked)) {
            // A read has a reply. Sent blind, a reply later than the drain would answer the next exchange (#2858),
            // so it goes out as an exchange and the reply is dropped.
            (void)protocol.send_command(checked);
        } else {
            protocol.send_command_blind(checked);
        }
        return "";
    }

    // CommandBool reads its reply whatever `raw` says (#2858).
    bool command_bool(std::string_view command, bool raw) override {
        (void)raw;
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::Ioptron, util::kCommandBoolMember, command, allow_raw_motion_commands());
        return wire().send_command(checked) == "1";
    }

    std::string command_string(std::string_view command, bool /*raw*/) override {
        StateLock lock(lock_gate_);
        check_connected();
        const std::string checked = util::checked_raw_command(
            util::RawCommandProtocol::Ioptron, util::kCommandStringMember, command, allow_raw_motion_commands());

        return wire().send_command(checked);
    }

    // TelescopeDriver interface
    
    AlignmentMode get_alignment_mode() const override {
        // iOptron mounts are equatorial (German Polar)
        return AlignmentMode::GermanPolar;
    }

    // Decision 0010 rule 6, per getter: every getter of the poll's frame (Altitude, Azimuth, RightAscension,
    // Declination, SideOfPier, AtHome, AtPark, Slewing, Tracking, TrackingRate) answers from the frame under mutex_
    // alone and sends nothing. A frame older than kSnapshotMaxAge is served as it stands (stale is not lost); one older
    // than util::kLinkStalenessBound, or a latched fault, is the module's NotConnected / DriverException. A value the
    // frame does not hold yet (the seed's reads failed, or :GAC# never answered) is DriverException, never
    // InvalidOperation.
    double get_altitude() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return require_altaz(served_frame_locked()).alt_degrees;
    }

    // The optics and SlewSettleTime are the client's values, not the mount's: no lock, no fault refusal, but
    // NotConnected while disconnected, connecting or lost like every other member (ASCOM contract precedence). The
    // optics setters are not ASCOM members: the catalog and updatedevice (#2057) inject the configured values with
    // them, connected or not.
    double get_aperture_diameter() const override {
        check_connected_lock_free();
        return aperture_diameter_m_;
    }

    void set_aperture_diameter(double meters) override { aperture_diameter_m_ = meters; }

    double get_aperture_area() const override {
        check_connected_lock_free();
        // Derived from the atomic diameter so a live updatedevice cannot leave a stale area (#2057).
        const double d = aperture_diameter_m_;
        return d > 0.0 ? std::numbers::pi * (d / 2.0) * (d / 2.0) : 0.0;
    }
    
    bool get_at_home() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const MountStatus status = status_of_locked(served_frame_locked());
        // Issue #2420: the status 7 a zero search starts from is the false zero
        // it is there to correct. AtHome only once the search has landed.
        return driver_motion_ != DriverMotion::HomeSearch && status.is_at_home && !home_search_unconfirmed_;
    }

    bool get_at_park() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const PolledFrame frame = served_frame_locked();
        // The Unpark read-back window answers false whatever the firmware still says (kUnparkGrace).
        if (park_override_until_ > clock_.now()) {
            return false;
        }
        return status_of_locked(frame).is_parked;
    }

    double get_azimuth() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return require_altaz(served_frame_locked()).az_degrees;
    }

    bool get_can_find_home() const override {
        return true;
    }
    
    bool get_can_park() const override {
        return true;  // All iOptron mounts support parking
    }
    
    bool get_can_pulse_guide() const override {
        return true;  // All iOptron mounts support pulse guiding
    }
    
    bool get_is_pulse_guiding() const override {
        if (!connected_) {
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
        // Lock-free like the rest of this getter: the loss latch is an atomic and the poll's fault text has its own
        // leaf mutex (decision 0009 rules 1 and 3). The staleness loss is the poll's (rule 2b).
        throw_if_link_lost();
        if (const std::string fault = polled_.fault(); !fault.empty()) {
            throw AlpacaException("iOptron mount communications compromised: " + fault, AlpacaError::DriverException);
        }
        return pulse_window_open();
    }

    // True from PulseGuide until its duration plus kPulseGuideCompletionDelay (500 ms) has passed (decision 0022).
    bool pulse_window_open() const { return pulse_guide_hold_.load(std::memory_order_acquire).active(clock_.now()); }

    bool get_can_set_declination_rate() const override {
        return false;  // iOptron doesn't support setting Dec rate directly
    }
    
    bool get_can_set_guide_rates() const override {
        return true;  // iOptron supports guide rates
    }
    
    bool get_can_set_park() const override {
        return true;  // iOptron supports setting park position
    }
    
    bool get_can_set_pier_side() const override {
        return false;  // iOptron doesn't allow setting pier side directly
    }
    
    bool get_can_set_right_ascension_rate() const override {
        return false;  // iOptron doesn't support setting RA rate directly
    }
    
    bool get_can_set_tracking() const override {
        return true;  // iOptron supports start/stop tracking
    }

    bool get_can_slew_alt_az() const override {
        return true;
    }

    bool get_can_slew_alt_az_async() const override {
        return true;
    }

    bool get_can_sync_alt_az() const override {
        return false;
    }
    
    bool get_can_slew() const override {
        return true;  // All iOptron mounts support slewing
    }
    
    bool get_can_slew_async() const override {
        return true;  // iOptron supports async slewing
    }
    
    bool get_can_sync() const override {
        return true;  // iOptron supports sync
    }
    
    bool get_can_unpark() const override {
        return true;  // All iOptron mounts support unpark
    }
    
    double get_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const PolledFrame frame = served_frame_locked();
        const auto now = clock_.now();
        double dec_value = 0.0;
        if (pulse_position_hold_[kDecAxis].active(now)) {
            dec_value = pulse_guiding_hold_dec_degrees_;
        } else {
            dec_value = require_position(frame).dec_degrees;
        }
        // The first read after a Dec pulse serves the predicted position; any later read is live.
        if (pulse_position_correction_[kDecAxis].active(now)) {
            dec_value = pulse_guiding_dec_baseline_degrees_ + pulse_guiding_dec_expected_delta_degrees_;
        }
        pulse_position_correction_[kDecAxis].clear();
        // The Sync offset model adds a constant, so at the pole it would report past +-90 (Dec 90.71 at the
        // HAE29C's home after a plate-solve Sync, 2026-11-22). Declination is -90 to 90 (ASCOM); a slew target
        // past the pole is already clamped where the wrapper writes :Sd (set_target_dec()).
        return std::clamp(dec_value + sync_offset_dec_degrees_, -90.0, 90.0);
    }

    double get_declination_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // iOptron doesn't support getting Dec rate directly
        // Return 0 (not available)
        return 0.0;
    }
    
    void set_declination_rate(double rate) override {
        (void)rate;  // Unused - not supported
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException(
            "Declination rate is not implemented by this mount",
            AlpacaError::PropertyNotImplemented
        );
    }
    
    bool get_tracking() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return status_of_locked(served_frame_locked()).is_tracking;
    }

    void set_tracking(bool tracking) override {
        StateLock lock(lock_gate_);
        check_connected();
        const Wire protocol = wire();
        if (tracking) {
            ensure_not_parked_locked("Tracking");
        }
        protocol.set_tracking(tracking);
        write_tracking_locked(tracking);
        // The client's write wins over a restore that a stop still owes (#2762), and over what a GOTO's landing does to
        // Tracking: Tracking=true drops an owed :ST0#, Tracking=false while a GOTO moves, followed by the driver or
        // not, owes it, since the landing turns tracking on after this write.
        tracking_write_in_slew_ = tracking;
        const MountStatus held = held_frame_locked().status;
        untrack_after_slew_ = !tracking && (untrack_after_slew_ || slew_in_progress_ ||
                                            driver_motion_ == DriverMotion::Goto || reports_motion(held));
        tracking_after_motion_ = tracking;
        note_tracking_sent_locked();
    }

    double get_focal_length() const override {
        check_connected_lock_free();
        return focal_length_m_;
    }
    
    void set_focal_length(double meters) override {
        focal_length_m_ = meters;
    }

    // Issue #2434: the mount's own rate, read with :AG once on the connect path (read_guide_rate_locked())
    // and never here (decision 0016), or the rate the last write sent. A failed read leaves it unknown, and this
    // raises rather than invent a rate.
    GuideRate get_guide_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!guide_rate_valid_) {
            throw AlpacaException("GuideRate is unknown: the mount's guide rate (:AG#) could not be read at connect",
                                  AlpacaError::DriverException);
        }
        return cached_guide_rate_;
    }

    // #2257: the static checks (finite, > 0, inside the mount's range) run before the connection check, and out
    // of range is refused, never clamped. The range is 0.01-0.90 (RA) and 0.10-0.99 (Dec) of the sidereal rate;
    // kEps absorbs rounding at a bound, which set_guide_rate_locked() then clamps inside it.
    static void validate_guide_rate_value(double value, bool ra_axis) {
        util::check_guide_rate_arguments(
            kCommandLimits, ra_axis ? util::GuideRateAxis::RightAscension : util::GuideRateAxis::Declination, value);
        constexpr double kEps = 1e-9;
        const double fraction = value / kSiderealRateDegPerSec;
        const double low = ra_axis ? 0.01 : 0.10;
        const double high = ra_axis ? 0.90 : 0.99;
        if (fraction < low - kEps || fraction > high + kEps) {
            throw AlpacaException("GuideRate must be 0.01-0.90 (RA) and 0.10-0.99 (Dec) of the sidereal rate",
                                  AlpacaError::InvalidValue);
        }
    }

    void set_guide_rate(const GuideRate& rate) override {
        validate_guide_rate_value(rate.ra, true);
        validate_guide_rate_value(rate.dec, false);
        StateLock lock(lock_gate_);
        util::check_guide_rate_state(kCommandLimits, GateChecks{*this, "GuideRate"});
        set_guide_rate_locked(rate);
    }

    // The per-axis setters keep the other axis's rate. They are commands, so when that rate is unknown (the :AG#
    // read at connect failed) they read :AG# again here, not in the getter (decision 0016); a read that fails again
    // raises and nothing is written. The argument check precedes the connection check (#2257).
    void set_guide_rate_right_ascension(double value) override { set_one_guide_rate_axis(true, value); }
    void set_guide_rate_declination(double value) override { set_one_guide_rate_axis(false, value); }

    void set_one_guide_rate_axis(bool ra_axis, double value) {
        validate_guide_rate_value(value, ra_axis);
        StateLock lock(lock_gate_);
        util::check_guide_rate_state(kCommandLimits,
                                     GateChecks{*this, ra_axis ? "GuideRateRightAscension" : "GuideRateDeclination"});
        if (!guide_rate_valid_) read_guide_rate_locked();
        // A serial hangup during the re-read lost the link: NotConnected, not "unknown". Here and not in
        // read_guide_rate_locked(), whose connect-path caller closes the port on a lost link before it throws.
        if (!guide_rate_valid_) throw_if_link_lost();
        if (!guide_rate_valid_) {
            throw AlpacaException("GuideRate is unknown: the mount's guide rate (:AG#) could not be read",
                                  AlpacaError::DriverException);
        }
        GuideRate rate = cached_guide_rate_;
        (ra_axis ? rate.ra : rate.dec) = value;
        set_guide_rate_locked(rate);
    }

    void set_guide_rate_locked(const GuideRate& rate) {
        // validate_guide_rate_value() refused out of range (#2257); the clamp below only absorbs rounding inside
        // its kEps of a bound, because the protocol wrapper refuses a fraction past its bounds.
        const Wire protocol = wire();
        double ra_fraction = rate.ra / kSiderealRateDegPerSec;
        double dec_fraction = rate.dec / kSiderealRateDegPerSec;
        ra_fraction = std::clamp(ra_fraction, 0.01, 0.90);
        dec_fraction = std::clamp(dec_fraction, 0.10, 0.99);
        protocol.set_guide_rates(ra_fraction, dec_fraction);
        // Issue #2434: :RG# carries hundredths of the sidereal rate, so the cache keeps the rate that was sent, not
        // the request.
        cached_guide_rate_.ra = std::round(ra_fraction * 100.0) / 100.0 * kSiderealRateDegPerSec;
        cached_guide_rate_.dec = std::round(dec_fraction * 100.0) / 100.0 * kSiderealRateDegPerSec;
        guide_rate_valid_ = true;
    }

    double get_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const PolledFrame frame = served_frame_locked();
        const auto now = clock_.now();
        double ra_value = 0.0;
        if (pulse_position_hold_[kRaAxis].active(now)) {
            ra_value = pulse_guiding_hold_ra_hours_;
        } else {
            ra_value = require_position(frame).ra_hours;
        }
        // The first read after an RA pulse serves the predicted position; any later read is live.
        if (pulse_position_correction_[kRaAxis].active(now)) {
            ra_value = util::wrap_hours(pulse_guiding_ra_baseline_hours_ + pulse_guiding_ra_expected_delta_hours_);
        }
        pulse_position_correction_[kRaAxis].clear();
        return util::wrap_hours(ra_value + sync_offset_ra_hours_);
    }

    double get_right_ascension_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        // ASCOM RightAscensionRate is an OFFSET from sidereal tracking, in
        // seconds of RA per sidereal second — NOT the absolute tracking rate in
        // arcsec/sec. The driver never applies an RA-rate offset, so this is
        // always 0.0 (matches the SynScan/Celestron/Bisque drivers).
        return 0.0;
    }
    
    void set_right_ascension_rate(double rate) override {
        (void)rate;  // Unused - not supported
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException(
            "Right ascension rate is not implemented by this mount",
            AlpacaError::PropertyNotImplemented
        );
    }
    
    int get_side_of_pier() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        const PolledFrame frame = require_position(served_frame_locked());
        // No site cached: refused, never guessed from the raw pier digit (#2764; the site is not read here: it is not
        // part of the frame, #2491 rule 9).
        if (!site_info_valid_) throw_site_unknown("SideOfPier");
        const double lst = util::local_sidereal_hours(current_utc_time_locked(), site_longitude_cached_);
        // The mount's own frame: the pier side follows where the mount points, not the Sync-shifted RA clients see
        // (#2761).
        const double hour_angle = util::shortest_ra_delta_hours(lst, frame.ra_hours);
        return util::pier_side_for_hour_angle(hour_angle);
    }

    // A member whose answer needs the site refuses while it is not known; the client can set it (decision 0019).
    [[noreturn]] static void throw_site_unknown(const char* member) {
        throw AlpacaException(std::string(member) +
                                  " is not known: the mount's site could not be read; write SiteLatitude and "
                                  "SiteLongitude, or set the site in the device config",
                              AlpacaError::InvalidOperation);
    }

    int get_destination_side_of_pier(double ra, double dec) const override {
        util::check_destination_side_of_pier_arguments(ra, dec);
        return serve_cached_or_refill([&] { return site_info_valid_; },
                                      [&](bool cached) {
                                          if (!cached) {
                                              // A failed site read is "the site is not known", as for MoveAxis
                                              // (#2770): refused, never guessed from the pier digit (#2764).
                                              try {
                                                  ensure_site_info_cached_locked();
                                              } catch (const std::exception&) {
                                                  throw_if_link_lost();
                                              }
                                              if (!site_info_valid_) throw_site_unknown("DestinationSideOfPier");
                                          }

                                          const double lst = util::local_sidereal_hours(current_utc_time_locked(),
                                                                                        site_longitude_cached_);
                                          // The RA the GOTO sends, in the mount's frame (#2761).
                                          const double hour_angle = util::shortest_ra_delta_hours(
                                              lst, util::wrap_hours(ra - sync_offset_ra_hours_));

                                          return util::pier_side_for_hour_angle(hour_angle);
                                      });
    }

    EquatorialSystem get_equatorial_system() const override {
        return EquatorialSystem::Topocentric;
    }

    // The driver applies no refraction correction, so it neither knows nor computes the flag (ITelescopeV4).
    bool get_does_refraction() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    void set_does_refraction(bool) override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException("DoesRefraction is not implemented", AlpacaError::PropertyNotImplemented);
    }

    int get_slew_settle_time() const override {
        check_connected_lock_free();
        return settle_.seconds();
    }

    void set_slew_settle_time(int seconds) override {
        util::check_slew_settle_time(seconds);
        check_connected_lock_free();  // an ASCOM member: InvalidValue first, then NotConnected
        settle_.set(seconds);
    }
    
    void set_side_of_pier(int side) override {
        (void)side;  // Unused - not supported
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException(
            "Setting pier side not supported by iOptron mount",
            AlpacaError::PropertyNotImplemented
        );
    }
    
    double get_sidereal_time() const override {
        return read_site_member([&] {
            auto utc_now = current_utc_time_locked();
            return util::local_sidereal_hours(utc_now, site_longitude_cached_);
        });
    }
    
    double get_site_elevation() const override {
        check_connected_lock_free();
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!site_elevation_m_) {
            throw AlpacaException("SiteElevation has not been set", AlpacaError::InvalidOperation);
        }
        return *site_elevation_m_;
    }
    
    void set_site_elevation(double elevation) override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!std::isfinite(elevation) || elevation < -300.0 || elevation > 10000.0) {
            throw AlpacaException(
                "Site elevation must be between -300 and 10000 meters",
                AlpacaError::InvalidValue
            );
        }
        site_elevation_m_ = elevation;
    }
    
    double get_site_latitude() const override {
        return read_site_member([&] { return site_latitude_cached_; });
    }

    void set_site_latitude(double latitude) override {
        util::validate_latitude(latitude);
        StateLock lock(lock_gate_);
        check_connected();
        const MountStatus status = refuse_site_write_while_moving_locked("SiteLatitude");
        // Issue #2765: a hemisphere flip turns the mount's frame over (:SHE), so only a parked or homed mount takes it.
        // An unknown old latitude counts as a flip. A change within the hemisphere is accepted: ConformU writes one
        // 10 degrees away on a tracking mount.
        const bool known = site_latitude_known_;
        const double old_latitude = site_latitude_cached_;
        if (!known || (old_latitude >= 0.0) != (latitude >= 0.0)) {
            const bool parked = status.is_parked && park_override_until_ <= clock_.now();
            const bool home = status.is_at_home && !home_search_unconfirmed_;
            if (!parked && !home) {
                throw AlpacaException(
                    "SiteLatitude: a hemisphere change is allowed only while the mount is parked or at Home",
                    AlpacaError::InvalidOperation);
            }
        }
        const Wire protocol = wire();
        protocol.set_latitude(latitude);
        protocol.set_hemisphere(latitude >= 0.0);
        ALPACA_LOG_INFO("iOptron", "SiteLatitude changed from " + (known ? std::to_string(old_latitude) : "unknown") +
                                       " to " + std::to_string(latitude));
        site_latitude_cached_ = latitude;
        hemisphere_north_ = (latitude >= 0.0);
        ++site_latitude_write_generation_;  // the background clock sync must not publish over this write
        note_site_coordinate_locked(site_latitude_known_);
    }

    double get_site_longitude() const override {
        return read_site_member([&] { return site_longitude_cached_; });
    }

    void set_site_longitude(double longitude) override {
        util::validate_longitude(longitude);
        StateLock lock(lock_gate_);
        check_connected();
        refuse_site_write_while_moving_locked("SiteLongitude");
        const Wire protocol = wire();
        protocol.set_longitude(longitude);
        ALPACA_LOG_INFO("iOptron", "SiteLongitude changed from " +
                                       (site_longitude_known_ ? std::to_string(site_longitude_cached_) : "unknown") +
                                       " to " + std::to_string(longitude));
        site_longitude_cached_ = longitude;
        ++site_longitude_write_generation_;  // the background clock sync must not publish over this write
        note_site_coordinate_locked(site_longitude_known_);
    }

    // Issue #3005: one coordinate written. The site is known only when both are, so a write of one never makes the
    // other (never read, never written: the constructor's 0.0) look known; its getter keeps refilling from the mount.
    void note_site_coordinate_locked(bool& known) {
        known = true;
        site_info_valid_ = site_latitude_known_ && site_longitude_known_;
        last_site_info_fetch_ = clock_.now();
    }

    bool get_can_move_axis(int axis) const override {
        if (axis < 0 || axis > 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        return (axis == 0 || axis == 1);
    }

    void move_axis(int axis, double rate) override {
        const std::optional<util::MoveAxisCap::Ticket> cap = move_axis_under_lock(axis, rate);
        // Issue #2396 (AB-9), #2651: every MoveAxis with a non-zero rate restarts the cap of its own axis
        // (move_axis_time_limit()), once the locks are released (decision 0006 rule 4).
        if (cap) move_axis_cap_.start(*cap, move_axis_cap_body(cap->axis));
    }

    // Returns the cap's ticket when the move runs (a non-zero rate), armed when the rate command was accepted.
    std::optional<util::MoveAxisCap::Ticket> move_axis_under_lock(int axis, double rate) {
        util::check_move_axis_arguments(kCommandLimits, axis, rate);
        double abs_rate = std::abs(rate);
        if (!is_axis_rate_supported(abs_rate)) {
            throw AlpacaException("Axis rate out of range", AlpacaError::InvalidValue);
        }

        StateLock lock = initiator_lock();
        // #3905: nothing holds a stop back, neither a latched fault nor the status read the parked check may need. Both
        // are looked at once it is on the wire, as in AbortSlew.
        if (abs_rate == 0.0) {
            check_connected(/*allow_fault=*/true);
        } else {
            util::check_move_axis_state(kCommandLimits, /*stop=*/false, GateChecks{*this, "MoveAxis"});
            refuse_unchecked_jog_locked();
            refuse_jog_past_floor_locked(axis, rate);
        }

        const Wire protocol = wire();
        if (abs_rate > 0.0) {
            const int arrow_speed = arrow_speed_level_for_rate(abs_rate);
            std::ostringstream cmd;
            cmd << ":SR" << arrow_speed << "#";
            protocol.send_command_blind(cmd.str());
        }
        // Issue #2424: a positive rate turns the tube east on axis 0 (the reported RightAscension rises) and north
        // on axis 1 (the reported Declination rises), the convention in ascom-contract.instructions.md.
        if (axis == 0) {
            // iOptron calls :mw# "RA+" and :me# "RA-" (RS-232 v3.10). RA+ raises RA despite the letter: the :ZS (RA+)
            // and :ZQ (RA-) GOTO trim closes the HAE16/HAE29C landing error that way, and INDI found :mw# raises RA on
            // a CEM120. Confirmed for MoveAxis on the HAE29C on both pier sides (#2424, 2026-11-20).
            if (rate > 0.0) {
                protocol.send_command_blind(":mw#");  // RA+: RA rises, tube turns east
            } else if (rate < 0.0) {
                protocol.send_command_blind(":me#");  // RA-: RA falls, tube turns west
            } else {
                protocol.send_command_blind(":qR#"); // stop RA
            }
        } else if (axis == 1) {
            if (rate > 0.0 || rate < 0.0) {
                // :ms# is iOptron's "Dec+" and :mn# "Dec-", a mechanical sense. The Dec pulse-guide polarity picks
                // the command (shared with pulse_guide(), which this does not change): dec_guide_inverted_ (true; its
                // calibration is never called) and the :GEP# pier digit, so north is :mn# on side 0 and :ms# on
                // side 1. Confirmed on the HAE29C on both pier sides (#2424, 2026-11-20).
                bool north = (rate > 0.0);
                bool invert_dec = dec_guide_inverted_;
                // A command reads the mount itself: a pier digit up to one poll old, just after a meridian flip, would
                // invert the Dec direction (#2491 rule 8).
                if (should_flip_dec_for_pier(read_position_direct_locked().side_of_pier)) {
                    invert_dec = !invert_dec;
                }
                if (invert_dec) {
                    north = !north;
                }
                protocol.send_command_blind(north ? ":ms#" : ":mn#");
            } else {
                protocol.send_command_blind(":qD#"); // stop Dec
            }
        }

        // The stop is blind: over a faulted link nothing says that the mount heard it, so the jog and its cap stay.
        if (rate == 0.0) check_connected();

        // The cap this move replaces or ends sends no stop from here on (decision 0006 rules 3 and 6). Its stop runs
        // under the operation lock this call holds, and checks its stop reason there, so a body that woke at its
        // deadline while the rate command was on the wire finds itself cancelled. A rate command that threw never
        // gets here, and leaves the cap that was running.
        const bool limit_stop_unverified = limit_stop_unverified_locked(axis);  // the old cap's, before it ends
        move_axis_cap_.cancel(axis);
        std::optional<util::MoveAxisCap::Ticket> cap;
        // The operation lock keeps pulses out until the rate command has succeeded (#2522, #2503).
        if (rate == 0.0) {
            // #2856: here too, because no route notes a stop that throws below or a refused cap's emergency stop.
            move_axis_leases().note_axis_stopped(axis);
            motion_owner_.set_jogging(axis, false);
            (axis == 0 ? axis_move_active_primary_ : axis_move_active_secondary_) = false;
            motion_owner_.cancel(util::MotionOwner::axes_of(util::MotionCommand::MoveAxis, axis));
            if (parked_per_successful_read_locked()) {
                forget_motion_tracking_locked();
                throw AlpacaException("MoveAxis is not allowed while parked", AlpacaError::InvalidWhileParked);
            }
            if (limit_stop_unverified) owe_second_limit_stop_locked();
            restore_tracking_when_axes_idle_locked();
        } else {
            util::MotionOwner::JogStart jog;
            jog.claim(motion_owner_, axis);
            jog.confirm();
            // #2770: a new jog starts the floor afresh; a renewal keeps its baseline.
            if (!axis_move_active_locked(axis)) jog_floor_[axis] = JogFloor{clock_.now(), std::nullopt};
            jog_floor_[axis].direction = rate > 0.0 ? 1 : -1;
            (axis == 0 ? axis_move_active_primary_ : axis_move_active_secondary_) = true;
            // Read before the jog supersedes the slew. A GOTO under the jog runs on (#843) and a stop check that the
            // jog ends still owes its restore: both keep the value they have. A GOTO that a status showed stopped is
            // finished (issue #2063), so the jog returns to what the mount reports then.
            const MountStatus held = held_frame_locked().status;
            if (slew_in_progress_ && goto_seen_stopped_ && !reports_motion(held)) {
                take_tracking_at_rest_locked(held);
            } else if (tracking_restore_ == TrackingRestore::None) {
                tracking_after_motion_ = tracking_to_restore_after_stop_locked().value_or(tracking_after_motion_);
            }
            tracking_restore_ = TrackingRestore::Jog;
            cap = move_axis_cap_.arm(axis, move_axis_time_limit());
        }
        // open-astro#575: a fresh initiator is a clean start -- a client
        // that jogs an axis after a failed GOTO must not be told the OLD
        // goto failed.
        // A GOTO a status refresh already saw stopped is finished (issue #2063), not driver motion.
        const DriverMotion motion = (slew_in_progress_ && !goto_seen_stopped_) ? DriverMotion::Goto : driver_motion_;
        supersede_slew_dispatch_locked();
        clear_slew_hold_locked();  // MoveAxis starts no GOTO: Slewing follows the axis flags and the mount
        // open-astro#843: :qR#/:qD# stop arrow motion only ("other slewing and tracking are not affected",
        // RS-232 command language v3.10), so a GOTO, Park or FindHome the driver started keeps moving after
        // MoveAxis. Keep it as driver motion (a jog too: the protocol does not say it ends one) so a PulseGuide
        // does not mask it. The window cleared above is Slewing's only: the pre-motion guard (stopped_counts_from_)
        // stays, so the firmware's old status does not end that motion.
        driver_motion_ = motion;
        return cap;
    }

    // Both axes idle: sends the Tracking that an ended jog or a pending stop check owes. A MoveAxis stop, a cap stop,
    // an AbortSlew, a verified stop and an Unpark that ends the check share it. Throws what the tracking command
    // throws, and the restore then stays owed.
    void restore_tracking_when_axes_idle_locked() const {
        if (axis_move_active_primary_ || axis_move_active_secondary_ ||
            (tracking_restore_ != TrackingRestore::Jog && tracking_restore_ != TrackingRestore::StopCheck)) {
            return;
        }
        wire().set_tracking(tracking_after_motion_);
        write_tracking_locked(tracking_after_motion_);
        note_tracking_sent_locked();
    }

    // The mount got the Tracking that the motion leaves, so only a jog still owes it. An AbortSlew sends it again until
    // a status shows the mount at rest: the GOTO can run on, and its stop can leave the mount untracked.
    void note_tracking_sent_locked() const {
        if (tracking_restore_ != TrackingRestore::None && !axis_move_active_primary_ && !axis_move_active_secondary_) {
            tracking_restore_ = TrackingRestore::AbortOnly;
        }
    }

    // The mount is at rest and no stop owes Tracking, so it is what `status` reports.
    void take_tracking_at_rest_locked(const MountStatus& status) const {
        tracking_after_motion_ = overlay_status_locked(status).is_tracking;
        tracking_restore_ = TrackingRestore::None;
    }

    // A Park, a FindHome, a connect or a disconnect: no stop restores Tracking, which the motion leaves off.
    void forget_motion_tracking_locked() const {
        tracking_after_motion_ = false;
        tracking_restore_ = TrackingRestore::None;
    }

    std::pair<double, double> get_axis_rate_range(int axis) const override {
        if (axis == 0 || axis == 1) {
            const auto& rates = axis_rate_steps_deg_per_sec();
            return {rates.front(), rates.back()};
        }
        return {0.0, 0.0};
    }

    std::vector<std::pair<double, double>> get_axis_rate_ranges(int axis) const override {
        if (axis < 0 || axis > 2) {
            throw AlpacaException("Invalid axis: " + std::to_string(axis), AlpacaError::InvalidValue);
        }
        if (axis != 0 && axis != 1) {
            // Tertiary axis not supported; empty range set per ASCOM/ConformU (avoids min=max=0 issue).
            return {};
        }
        const auto& rates = axis_rate_steps_deg_per_sec();
        std::vector<std::pair<double, double>> ranges;
        ranges.reserve(rates.size());
        for (double rate : rates) {
            ranges.push_back({rate, rate});
        }
        return ranges;
    }

    bool get_slewing() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        return slewing_without_settle_locked() || settle_.active(clock_.now());
    }

    // Slewing without the settle time after a landing: what the driver's own waits ask.
    bool slewing_without_settle_locked() const {
        const PolledFrame frame = served_frame_locked();
        // open-astro#575: surface a stored async-slew failure as an error
        // instead of a silent false, until AbortSlew or a new slew initiator
        // clears it (see last_slew_error_).
        if (!last_slew_error_.empty()) {
            throw AlpacaException(last_slew_error_);
        }
        // #3907: a stop that went out is not a stopped mount until the stop check has verified it.
        if (stop_unverified_locked()) {
            return true;
        }
        return motion_reported_locked(frame);
    }

    // What Slewing reports as motion, stored errors and stop checks left out.
    bool motion_reported_locked(const PolledFrame& frame) const {
        if (axis_move_active_primary_ || axis_move_active_secondary_) {
            return true;
        }
        if (slew_hold_.active(clock_.now())) {
            return true;
        }
        const MountStatus status = status_of_locked(frame);
        // A Park or FindHome runs until ingest_status_locked() lands it, whatever the status reads meanwhile: the
        // firmware's old one (decision 0022 rule 3), or a zero search's (#2420). Its bound, AbortSlew and a new command
        // end it too, but a MoveAxis takes the bound of a GOTO, Park or :MH# FindHome away (slew_bound_claim_); a zero
        // search keeps its own. A GOTO under a jog (DriverMotion::Goto) follows the mount's status, a meridian flip (4)
        // too. A flip the firmware starts by itself is not Slewing: the client-silence watchdog would stop it half way.
        if (driver_motion_ != DriverMotion::None && (driver_motion_ != DriverMotion::Goto || reports_motion(status))) {
            return true;
        }
        if (status.is_slewing) {
            // open-astro#843: the firmware reports system status 2 (slewing) while it runs a pulse.
            // ASCOM keeps Slewing false during PulseGuide (IsPulseGuiding carries it). The mask covers
            // the pulse plus kPulseGuideCompletionDelay, and only with no driver-started GOTO still
            // under way (a motion kept in driver_motion_ returned above).
            return !pulse_masks_slewing_locked();
        }
        // Issue #2063: the client's pulse takes over from the landing gate of a GOTO the mount already finished.
        if (pulse_masks_slewing_locked()) {
            return false;
        }
        // The poll's advance_motion_locked() trims and lands the GOTO and clears this flag; the getter only reads it.
        return slew_in_progress_;
    }

    // What the poll decides once the status reads stopped and no early return applies: the GOTO's settle gate and
    // trim (goto_refine_active() mounts), the async landing gate and, when neither is pending, the end of the slew.
    // `frame` is the tick's own sample, `sampled_at` the task-clock time its status exchange began.
    void advance_motion_locked(PolledFrame& frame, std::chrono::steady_clock::time_point sampled_at) const {
        // Only the first probe after a connect may publish a partial position sample. A tick with no position sample
        // is no sample: it supplies neither a trim measurement nor either sample of a settle or landing pair.
        if (!frame.position_known) {
            reset_landing_sample_locked();
            return;
        }
        // The async GOTO's gates run while the GOTO's claim owns its axes; a synchronous GOTO has no
        // landing_gate_claim_ of its own, and its waiter's deadline bounds it (wait_for_slew_completion()).
        const bool async_gate =
            slew_in_progress_ && landing_gate_claim_.has_value() && owns_locked(*landing_gate_claim_);
        bool settled = false;
        // Issue #3449: the HAE29C and HAE16 status reads stopped about 0.3 s before the final ~12 arcsec RA creep of a
        // GOTO ends, so the trim is measured, and the GOTO lands, only once two position samples at least
        // kLandingSampleGap apart agree within kGotoSettleArcsec. Slewing stays true meanwhile; an async GOTO's wait is
        // bounded by its deadline as the landing gate is: still not settled then, it is stopped. The gate and the trim
        // need a frame that reads tracking: a mount at rest untracked (an Alt/Az GOTO, #1377, on a firmware that does
        // not turn tracking on when it lands) gains RA at the sidereal rate, so no RA pair of it agrees and no RA error
        // of it is a settle error; it lands on its first stopped status, as since #3328.
        if (slew_in_progress_ && goto_refine_active() && frame.status.is_tracking) {
            if (!landing_sample_pair_agrees_locked(frame, sampled_at, kGotoSettleArcsec, /*ra_on_sky=*/false)) {
                if (async_gate && sampled_at >= slew_bound_deadline_) stop_unsettled_goto_locked();
                return;
            }
            settled = true;
            // Not for an Alt/Az slew: its RA target grows old while a trim runs, so the trim would move it off (#4016).
            if (equatorial_slew_ && slew_refine_count_ < kMaxSlewRefines && send_settle_trim_locked(frame)) return;
        }
        // Issue #2396 (AB-7): an async GOTO ends only on a confirmed landing, never on the status alone.
        if (async_gate && equatorial_slew_ && !async_goto_landed_locked(frame, sampled_at, settled)) return;
        if (slew_in_progress_ && correct_alt_az_landing_locked(frame, sampled_at, async_gate, settled)) return;
        if (slew_in_progress_) stop_tracking_after_slew_locked(frame);
        if (slew_in_progress_ && last_slew_error_.empty()) settle_.landed(clock_.now());
        if (slew_in_progress_) take_tracking_at_rest_locked(frame.status);  // not what a stopped GOTO still owes
        slew_in_progress_ = false;
    }

    // The :MS1# a slew sends turns tracking on when the GOTO lands, "regardless of previous tracking status" (RS-232
    // v3.10). An Alt/Az slew ran with Tracking off (#1377), and so does an equatorial one after a client's
    // Tracking=false: :ST0# holds the mount where it is. Sent before Slewing reads false, and only when the tick reads
    // tracking. A failed send is kept for Slewing to raise. The tick publishes `frame`, so the stop is written there
    // and into the read-back window, not into the held frame. A stopped status may be too early, tracking or not
    // (wait_for_slew_completion()), and the landing after it turns tracking on again. So the debt stays, also after the
    // :ST0#, until run_poll_effects_locked() sees the mount at rest; Tracking reads false from it until then.
    void stop_tracking_after_slew_locked(PolledFrame& frame) const {
        if (!untrack_after_slew_ || !frame.status.is_tracking) return;
        try {
            wire().set_tracking(false);
        } catch (const std::exception& e) {
            untrack_after_slew_ = false;
            throw_if_link_lost();
            last_slew_error_ += std::string(last_slew_error_.empty() ? "" : "; ") +
                                "The slew landed, but Tracking could not be turned off: " + e.what();
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
            return;
        }
        frame.status.is_tracking = false;
        frame.status.system_status = 0;
        tracking_written_ = false;
        tracking_override_until_ = clock_.now() + std::chrono::seconds(2);
    }

    // Issue #4016: the GOTO of an Alt/Az slew aims at the RA/Dec its Alt/Az had when the slew started, and the sky
    // moves on by 15 arcsec per second of the slew. So a landing more than kAltAzCorrectionSkipArcsec off (each axis,
    // on the sky) gets one correcting GOTO: the request is converted again for now. It keeps the slew's claim and its
    // deadline, so AbortSlew, a newer motion and the bound end it as they end the slew. The miss is measured in the
    // mount's own RA/Dec, less the Sync offset as in the GOTO, never against :GAC#, which has no Sync offset. Like the
    // landing gate it waits for two position samples that agree, since a status can read stopped while the mount moves;
    // an untracked mount at rest gains the sidereal rate between them. A mount that came to rest far from the GOTO's
    // own target was stopped by something else (a limit, the hand controller) and is not sent on. A correction that
    // fails is the slew's error, for Slewing to raise. True while the slew goes on, or once it has failed.
    bool correct_alt_az_landing_locked(PolledFrame& frame, std::chrono::steady_clock::time_point sampled_at,
                                       bool async_gate, bool settled) const {
        if (!alt_az_correction_) return false;
        const AltAzCorrection request = *alt_az_correction_;
        const auto [ra, dec] = alt_az_to_ra_dec(request.altitude, request.azimuth, site_latitude_cached_,
                                                site_longitude_cached_, current_utc_time_locked());
        const double phys_ra = util::wrap_hours(ra - sync_offset_ra_hours_);
        const auto [ra_miss, dec_miss] = sky_miss_arcsec(frame, phys_ra, dec - sync_offset_dec_degrees_);
        const bool on_target = ra_miss <= kAltAzCorrectionSkipArcsec && dec_miss <= kAltAzCorrectionSkipArcsec;
        const bool overdue = sampled_at >= request.deadline;
        // As the landing gate: an async slew still off its target at the deadline failed (a synchronous one's waiter
        // fails it).
        if (!on_target && overdue && async_gate) stop_unsettled_goto_locked();
        if (!on_target && !overdue && !settled) {
            const double drift_arcsec = kSiderealRateDegPerSec * 3600.0 *
                                        std::chrono::duration<double>(sampled_at - landing_prev_time_).count();
            if (!landing_sample_pair_agrees_locked(frame, sampled_at, kLandingStableArcsec + drift_arcsec,
                                                   /*ra_on_sky=*/true)) {
                return true;
            }
        }
        alt_az_correction_.reset();
        const util::MountPosition own_target{slew_target_ra_hours_, slew_target_dec_degrees_};
        const double own_miss = util::landing_miss_arcsec({frame.ra_hours, frame.dec_degrees}, own_target);
        if (on_target || overdue || own_miss > util::kLandingFarMissArcsec) {
            return false;
        }
        stop_tracking_after_slew_locked(frame);
        if (!last_slew_error_.empty()) return false;  // the mount tracks on: the slew failed already
        const std::string miss = std::to_string(std::lround(std::hypot(ra_miss, dec_miss))) + " arcsec";
        try {
            const double phys_dec = physical_goto_dec_locked(dec, request.label);
            slew_target_ra_hours_ = phys_ra;
            slew_target_dec_degrees_ = phys_dec;
            dispatch_slew_command_locked(phys_ra, phys_dec, nullptr, request.label, /*correction=*/true);
        } catch (const std::exception& e) {
            slew_in_progress_ = false;
            throw_if_link_lost();
            last_slew_error_ = std::string(request.label) + " failed: the mount landed " + miss +
                               " from the requested Alt/Az, and the correcting GOTO failed: " + e.what();
            ALPACA_LOG_INFO("iOptron", last_slew_error_);  // a client-visible failure (decision 0007 rule 9)
            return true;
        }
        ALPACA_LOG_INFO("iOptron", std::string(request.label) + ": the sky moved " + miss +
                                       " during the slew; one correcting GOTO sent");
        return true;
    }

    // How far the frame's position is from an RA/Dec of the mount, in arcsec: RA on the sky (times cos Dec), and Dec.
    static std::pair<double, double> sky_miss_arcsec(const PolledFrame& frame, double ra_hours, double dec_degrees) {
        return {std::abs(util::shortest_ra_delta_hours(frame.ra_hours, ra_hours)) * 15.0 * 3600.0 *
                    std::cos(dec_degrees * std::numbers::pi / 180.0),
                std::abs(frame.dec_degrees - dec_degrees) * 3600.0};
    }

    // HAE29C/HAE16 firmware quirk (hardware-verified 2026-07-14 / 2026-08-25): GOTO stops compensating sidereal motion
    // during its final ~1 s approach, so slews settle a consistent ~11-16 arcsec east of the RA target (ConformU
    // tolerance is +/-10"). Re-issuing the GOTO does NOT fix it: the firmware deadbands slews shorter than ~15".
    // Instead, close the residual with a duration-computed pulse-guide trim (guide rate is known, so err/rate gives the
    // exact pulse length), re-measuring on a settled mount (#3449) and iterating up to kMaxSlewRefines. RA only: Dec
    // settles within ~0.2" on this firmware and Dec pulse polarity flips with pier side. Measures the settled sample
    // `frame`; returns true when a trim pulse went out (Slewing stays true while it runs, and the mount settles again
    // before the next measurement or the landing).
    bool send_settle_trim_locked(const PolledFrame& frame) const {
        ++slew_refine_count_;
        try {
            const Wire protocol = wire();
            const double ra_err_hours = util::shortest_ra_delta_hours(frame.ra_hours, slew_target_ra_hours_);
            const double ra_err_arcsec = ra_err_hours * 15.0 * 3600.0;
            constexpr double kTrimMinArcsec = 5.0;    // below this: on target
            constexpr double kTrimMaxArcsec = 120.0;  // above this: not a settle error
            if (std::fabs(ra_err_arcsec) <= kTrimMinArcsec || std::fabs(ra_err_arcsec) >= kTrimMaxArcsec) {
                return false;
            }
            double guide_fraction = kDefaultGuideRateFraction;
            try {
                guide_fraction = protocol.get_guide_rates().first;
            } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the default is kept
                // Unreadable guide rate — fall back to the default fraction.
            }
            if (guide_fraction < 0.1 || guide_fraction > 1.0) {
                guide_fraction = kDefaultGuideRateFraction;
            }
            const double trim_rate_arcsec_per_s = guide_fraction * 15.041;
            int duration_ms = static_cast<int>(std::fabs(ra_err_arcsec) / trim_rate_arcsec_per_s * 1000.0);
            duration_ms = std::clamp(duration_ms, 100, 8000);
            // Reported RA too large -> mount is east of target -> pulse
            // west (RA-, direction 3); too small -> east (RA+, 2).
            const int direction = ra_err_arcsec > 0 ? 3 : 2;
            ALPACA_LOG_INFO("iOptron", "GOTO settled " + std::to_string(ra_err_arcsec) +
                                           " arcsec from RA target; pulse-guide trim " +
                                           std::to_string(slew_refine_count_) + "/" + std::to_string(kMaxSlewRefines) +
                                           " (" + std::to_string(duration_ms) + " ms, final-approach firmware quirk)");
            // The wire call, not pulse_guide(): the #2504 refusal must not block the GOTO's own trim.
            send_with_slew_hold_locked(std::chrono::milliseconds(duration_ms + 500),
                                       [&] { protocol.pulse_guide(direction, duration_ms); });
            goto_seen_stopped_ = false;     // the trim pulse is part of the GOTO: Slewing stays true
            reset_landing_sample_locked();  // #3449: the next measurement waits for the mount to settle again
            return true;
        } catch (const std::exception&) {
            // Best-effort trim; fall through and report slew complete, unless the link was lost: then
            // NotConnected, never a "not slewing" from a mount that is gone.
            throw_if_link_lost();
        }
        return false;
    }

    // Issue #2396 (AB-7), #3449: keeps one position sample (landing_prev_*) and answers whether the tick's sample
    // `frame` and the kept one, at least kLandingSampleGap apart, agree within `tolerance_arcsec` on each axis: RA on
    // the sky (times cos Dec) when `ra_on_sky`, else as the RA axis angle the settle trim measures. A sample under the
    // gap is not taken; one past it becomes the kept sample. Never sleeps.
    bool landing_sample_pair_agrees_locked(const PolledFrame& frame, std::chrono::steady_clock::time_point now,
                                           double tolerance_arcsec, bool ra_on_sky) const {
        const double ra = frame.ra_hours;
        const double dec = frame.dec_degrees;
        if (!landing_prev_valid_) {
            landing_prev_valid_ = true;
            landing_prev_ra_hours_ = ra;
            landing_prev_dec_degrees_ = dec;
            landing_prev_time_ = now;
            return false;
        }
        if (now - landing_prev_time_ < kLandingSampleGap) {
            return false;
        }
        const double ra_delta = std::abs(util::shortest_ra_delta_hours(ra, landing_prev_ra_hours_)) * 15.0 * 3600.0 *
                                (ra_on_sky ? std::cos(dec * std::numbers::pi / 180.0) : 1.0);
        const double dec_delta = std::abs(dec - landing_prev_dec_degrees_) * 3600.0;
        landing_prev_ra_hours_ = ra;
        landing_prev_dec_degrees_ = dec;
        landing_prev_time_ = now;
        return ra_delta < tolerance_arcsec && dec_delta < tolerance_arcsec;
    }

    // A new GOTO, a trim pulse, AbortSlew, MoveAxis, a connect, a disconnect and a failed dispatch start the settle and
    // landing pair afresh (#3449), as does a tick with no position sample.
    void reset_landing_sample_locked() const { landing_prev_valid_ = false; }

    // Issue #2769: an async GOTO still not settled at its deadline is stopped with :Q#, and the stored error is raised
    // by Slewing (the failed-async-body rule). Throws.
    [[noreturn]] void stop_unsettled_goto_locked() const {
        landing_gate_claim_.reset();
        if (!stop_bounded_motion_locked("The slew did not settle within " + std::to_string(slew_budget_seconds()) +
                                        " s")) {
            throw_if_link_lost();  // NotConnected; the relink stop is recorded from the flags kept
        }
        throw AlpacaException(last_slew_error_);
    }

    // Issue #2396 (AB-7): the async GOTO landing gate, run by the poll once the status reads stopped. The
    // HAE29C status can read stopped while the mount still moves (over Wi-Fi by tens of degrees, and over USB 1 to 2 s
    // early, #2396 RC51 trace), so Slewing stays true until two position samples at least kLandingSampleGap apart agree
    // within kLandingStableArcsec, unless a sample finds it within kLandingOnTargetArcsec of the target, which lands it
    // at once (a GOTO that arrived reads as before). `settled`: the settle gate (#3449) already found such a pair on
    // this tick, so the gate does not wait for another. A tick with no position sample is no sample: Slewing stays
    // true. A mount that came to rest more than util::kLandingFarMissArcsec from the target did not land: the failure
    // is stored and raised (the mount is at rest, so no stop is sent). The gate keeps one sample and its time and never
    // sleeps.
    bool async_goto_landed_locked(const PolledFrame& frame, std::chrono::steady_clock::time_point now,
                                  bool settled) const {
        const auto [ra_sky_arcsec, dec_arcsec] =
            sky_miss_arcsec(frame, slew_target_ra_hours_, slew_target_dec_degrees_);
        // On the target: landed at once, so a GOTO that arrived reads as before (the gate only holds a mount that
        // reads stopped away from its target).
        if (ra_sky_arcsec <= kLandingOnTargetArcsec && dec_arcsec <= kLandingOnTargetArcsec) {
            landing_gate_claim_.reset();
            return true;
        }
        if (!settled) {
            // The gate is bounded too: a mount still not settled at the GOTO's deadline (#2769) is stopped.
            if (now >= slew_bound_deadline_) stop_unsettled_goto_locked();
            if (!landing_sample_pair_agrees_locked(frame, now, kLandingStableArcsec, /*ra_on_sky=*/true)) {
                return false;
            }
        }
        landing_gate_claim_.reset();
        const util::MountPosition own_target{slew_target_ra_hours_, slew_target_dec_degrees_};
        const double miss_arcsec = util::landing_miss_arcsec({frame.ra_hours, frame.dec_degrees}, own_target);
        if (miss_arcsec > util::kLandingFarMissArcsec) {
            slew_in_progress_ = false;
            take_tracking_at_rest_locked(frame.status);
            last_slew_error_ = "Async GoTo failed: the mount stopped " + std::to_string(std::lround(miss_arcsec)) +
                               " arcsec from the target";
            ALPACA_LOG_INFO("iOptron", last_slew_error_);  // a client-visible failure (decision 0007 rule 9)
            throw AlpacaException(last_slew_error_);
        }
        return true;
    }

    double get_target_declination() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!target_dec_set_) {
            throw AlpacaException::asked_too_early("Target declination has not been set");
        }
        return target_dec_degrees_;
    }
    
    void set_target_declination(double dec) override {
        util::check_target_declination_arguments(dec);
        StateLock lock(lock_gate_);
        util::check_target_state(kCommandLimits, GateChecks{*this, "TargetDeclination"});

        target_dec_degrees_ = dec;
        target_dec_set_ = true;
        const Wire protocol = wire();
        protocol.set_target_dec(dec);
    }
    
    double get_target_right_ascension() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        if (!target_ra_set_) {
            throw AlpacaException::asked_too_early("Target right ascension has not been set");
        }
        return target_ra_hours_;
    }
    
    void set_target_right_ascension(double ra) override {
        util::check_target_right_ascension_arguments(ra);
        StateLock lock(lock_gate_);
        util::check_target_state(kCommandLimits, GateChecks{*this, "TargetRightAscension"});

        target_ra_hours_ = ra;
        target_ra_set_ = true;
        const Wire protocol = wire();
        protocol.set_target_ra(ra);
    }
    
    int get_tracking_rate() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        // Alpaca TrackingRate uses DriveRates enum values (0-4).
        return static_cast<int>(status_of_locked(served_frame_locked()).tracking_rate);
    }

    void set_tracking_rate(int rate) override {
        util::check_tracking_rate_arguments(kCommandLimits, rate);
        StateLock lock(lock_gate_);
        util::check_tracking_rate_state(kCommandLimits, GateChecks{*this, "TrackingRate"});

        const Wire protocol = wire();

        protocol.set_tracking_rate(rate);
        if (rate == 4) {
            protocol.set_custom_tracking_rate(custom_tracking_rate_);
        }
        // The mount's read-back lags the write: the written rate holds for 2 s over any status a poll samples.
        tracking_rate_written_ = rate;
        tracking_rate_override_until_ = clock_.now() + std::chrono::seconds(2);
        polled_.write([rate](PolledFrame& frame) { frame.status.tracking_rate = rate; });
    }

    std::vector<int> get_tracking_rates() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        
        // Return supported tracking rates as DriveRates enum values:
        // 0 = driveSidereal, 1 = driveLunar, 2 = driveSolar, 3 = driveKing, 4 = driveCustom
        return {0, 1, 2, 3, 4};
    }
    
    std::chrono::system_clock::time_point get_utc_date() const override {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();

        if (const auto utc = utc_offset_.current(clock_.now())) return *utc;
        throw AlpacaException("UTCDate has not been established; set the mount time first",
                              AlpacaError::InvalidOperation);
    }
    
    void set_utc_date(std::chrono::system_clock::time_point utc) override {
        util::check_utc_date_arguments(kCommandLimits, utc);
        StateLock lock(lock_gate_);
        check_connected();

        const Wire protocol = wire();
        const auto client_minus_host = utc - host_utc_now();  // before the write (#409)
        protocol.set_utc_time(utc);
        utc_offset_.set(utc, clock_.now());
        ++utc_write_generation_;  // the background clock sync must not publish over this write
        // The mount now runs on the client's clock and so does the cached
        // pointing time; on a disciplined host say so once (open-astro#409).
        alpacacore::util::ClientUtcWarning::warn_once("iOptron", client_minus_host, client_disagreement_warned_);
    }
    
    // Telescope methods
    
    void find_home() override {
        bool zero_search = false;
        {
            StateLock lock = initiator_lock();
            check_connected();

            ensure_not_parked_locked("FindHome");
            zero_search = zero_search_active();
            // A new FindHome starts over; a zero search's own status 2 would clear the flag anyway, and a :MH# model
            // returns below at a status 7 it can trust.
            home_search_unconfirmed_ = false;
            // A direct read: a stale at-home flag (e.g. one set before a park/unpark cycle) short-circuits the whole
            // home operation and the client then sees AtHome == false, so the frame is not trusted here. A zero search
            // ignores is_at_home, so it reads the status only to end a search still running (the overdue stop): right
            // after ConformU's AbortSlew and Tracking writes the HAE29C took 0.8 s (USB) and 1.36 s (Wi-Fi) to answer
            // :GLS#, which put FindHome past its 1 s initiator target.
            std::optional<MountStatus> status;
            if (!zero_search || driver_motion_ == DriverMotion::HomeSearch) {
                status = read_status_direct_locked();
            }
            // Issue #2420: a mount with a zero sensor search wakes from a power loss at status 7 wherever it points,
            // so status 7 proves nothing there and the search always runs (about 20 s from a true zero too).
            if (!zero_search && status && status->is_at_home) {
                invalidate_slew_error_locked();
                relink_stop_.stop_sent();  // #4029: at home, as the client asked; an earlier stop is not for that
                return;
            }

            const bool limit_stop_ignored = stop_jogs_before_motion_locked();
            const Wire protocol = wire();
            // ASCOM FindHome locates home with sensors: :MSH# on the verified zero-search models, otherwise :MH#
            // (go to zero by the position model).
            send_with_slew_hold_locked(kSlewStartGrace, [&] {
                send_new_motion_locked([&] { zero_search ? protocol.find_home() : protocol.go_to_home(); },
                                       limit_stop_ignored);
            });
            claim_slew_locked();
            driver_motion_ = zero_search ? DriverMotion::HomeSearch : DriverMotion::Home;
            forget_motion_tracking_locked();
            arrival_deadline_.reset();
            if (zero_search) {
                home_search_deadline_ = clock_.now() + kZeroSearchTimeout;  // the search's own bound (#2432)
                home_search_seen_moving_ = false;
                home_search_resent_ = false;
                home_search_start_until_ = clock_.now() + kZeroSearchStartGrace;
            } else {
                // #2823: a :MH# go-to-home still moving at util::kMaxHomeSearchDuration is stopped by the motion
                // bound watchdog, and the stop is verified (run_stop_verify()).
                slew_bound_deadline_ = clock_.now() + util::kMaxHomeSearchDuration;
                slew_bound_claim_ = slew_claim_;
            }
        }
        // Issue #2432: the bound runs on its own slot, so the :Q# goes out at kZeroSearchTimeout whether or not a
        // client reads the status. Started with no driver lock held (decision 0006 rule 4).
        if (zero_search) {
            start_zero_search_watchdog();
        } else {
            start_motion_bound_watchdog();
        }
    }

    void park() override {
        if (send_park()) {
            start_motion_bound_watchdog();  // #2824: the park's deadline, started with no driver lock held
        }
    }

    // Park's exchange under the driver locks. False when the mount was already parked (nothing sent).
    bool send_park() {
        StateLock lock = initiator_lock();
        check_connected();

        // A direct read: the already-parked check must not take a frame the last poll sampled before the mount parked.
        if (read_status_direct_locked().is_parked) {
            invalidate_slew_error_locked();
            relink_stop_.stop_sent();  // #4029, as in find_home()
            return false;
        }

        const bool limit_stop_ignored = stop_jogs_before_motion_locked();
        const Wire protocol = wire();
        try {
            send_with_slew_hold_locked(kSlewStartGrace, [&] {
                send_new_motion_locked([&] { protocol.park(hae29c_quirks_active()); }, limit_stop_ignored);
            });
        } catch (const std::exception& e) {
            throw_if_link_lost();
            throw AlpacaException(std::string("Failed to park mount: ") + e.what(),
                                  AlpacaError::DriverException);
        }
        claim_slew_locked();
        driver_motion_ = DriverMotion::Park;
        forget_motion_tracking_locked();
        arrival_deadline_.reset();
        // #2824: a park still moving at util::park_time_budget() is stopped by the motion bound watchdog, and the stop
        // is verified (run_stop_verify()).
        slew_bound_deadline_ = clock_.now() + util::park_time_budget();
        slew_bound_claim_ = slew_claim_;
        park_override_until_ = std::chrono::steady_clock::time_point{};
        write_motion_started_locked();
        // HAE29C firmware quirk (hardware-verified 2026-07-14): :MP1# park
        // slews complete physically but the mount keeps reporting
        // system-status 2 ("slewing") forever instead of 6 ("parked");
        // tracking-off (:ST0#) finalizes the transition. Arm the finalizer —
        // the poll fires it once the mount is observed
        // stationary at the park target while still claiming to slew.
        park_finalize_pending_ = hae29c_quirks_active();
        park_target_valid_ = false;
        if (park_finalize_pending_) {
            try {
                park_target_ = protocol.get_park_position();
                park_target_valid_ = true;
            } catch (const std::exception&) {
                park_target_valid_ = false;
                throw_if_link_lost();  // :MP1# went out, but a pulled cable is reported in this call
            }
        }
        return true;
    }

    void abort_slew() override {
        std::lock_guard<std::mutex> handoff_lock(slew_handoff_mutex_);
        // The stop check (#2760) starts once the locks below are released: declared first, destroyed last.
        const StopVerifyStarter start_stop_verify_after{*this};
        // open-astro#768: fence the async slew dispatch first, so no :MS1#
        // can reach the mount after the stop below. Runs without mutex_ held
        // (the dispatch body takes it), like every other reap site. Taking
        // the handoff lock can wait for a concurrent initiator's in-flight
        // dispatch transaction before the stop can be sent.
        // Counted as a waiting initiator from before the reap: the stop check it joins holds a resend meanwhile.
        InitiatorWaiting waiting(*this);
        reap_slew_dispatch();
        StateLock lock(lock_gate_);
        waiting.release();
        // open-astro#728: a latched fault must not stop a client stopping the
        // mount. The fault refusal is skipped, never NotConnected, and the stop goes out with no status read in
        // front of it. The stop is not a poll, so it does not clear the latch: the next good poll does (decision 0009
        // rule 1). InvalidWhileParked is not raised while latched.
        // Issue #2395 (AB-3): the stop goes out before the parked check, which
        // may read the status; InvalidWhileParked comes only from a read that
        // succeeded, so a failed read never keeps the stop off the wire.
        const bool faulted = connected_ && !polled_.fault().empty();
        check_connected(/*allow_fault=*/true);
        end_fast_cache_grace_locked();
        // open-astro#768: the stop is sent even when the frame says the
        // mount is not slewing; that frame can lag a GOTO the mount accepted.
        const Wire protocol = wire();
        const PolledFrame held = held_frame_locked();
        const bool owed = !held.status_known || motion_reported_locked(held);
        try {
            protocol.stop_slewing(owed);
        } catch (const std::exception& e) {
            throw_if_link_lost();
            // #3921: the motion goes on, so its claim (its deadline) and a stored error stay. An earlier stop's check
            // was joined by the reap above: start it again.
            if (stop_unverified_locked()) {
                stop_verify_pending_.store(true);
            } else if (relink_stop_.stop_owed() && !slew_in_progress_ && driver_motion_ == DriverMotion::None &&
                       !axis_move_active_primary_ && !axis_move_active_secondary_) {
                // No deadline is left: a GOTO that failed, or that the reap above dropped unsent, had taken over the
                // motion that still runs. The stop check sends this stop.
                request_stop_verify_locked(/*stop_went_out=*/false);
            }
            throw AlpacaException(std::string("AbortSlew failed: ") + e.what(),
                                  AlpacaError::DriverException);
        }
        // #3905, #3921: only once the stop is out. A cap or a deadline that woke meanwhile waits for the operation lock
        // this call holds.
        motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
        move_axis_cap_.cancel_all();
        // open-astro#575: AbortSlew is a valid clearing command for a stored
        // slew failure -- the client acted on the error, so the next Slewing
        // read must answer normally again. Clear unconditionally (a
        // soft-failed goto never set is_slewing).
        invalidate_slew_error_locked();
        const bool parked = !faulted && parked_per_successful_read_locked();
        // Issue #2000, ITelescopeV4 AbortSlew: an equatorial slew ends with Tracking on, and an aborted MoveAxis
        // returns Tracking to its state before the motion. The firmware reports tracking off for a whole GOTO and
        // :Q# leaves it as it is, so a stopped GOTO would otherwise stay untracked. An Alt/Az slew needs Tracking
        // off (#1377), and it may have landed and track already with no status read since, so it gets the :ST0#. The
        // client's Tracking write during a GOTO of either kind wins over both. The :ST0# stays owed until the poll
        // sees the mount at rest: a mount that missed the :Q# (#2760) can still land, and track, after it. Park and
        // FindHome end without it, so those are left as the stop leaves them.
        std::optional<bool> restore_tracking = tracking_to_restore_after_stop_locked();
        if (untrack_after_slew_ && !restore_tracking) restore_tracking = false;
        owe_tracking_after_stop_locked(restore_tracking);
        slew_in_progress_ = false;
        equatorial_slew_ = false;
        if (restore_tracking.value_or(false)) untrack_after_slew_ = false;
        reset_landing_sample_locked();
        note_unlanded_zero_search_locked();
        driver_motion_ = DriverMotion::None;
        clear_jogs_locked();
        clear_slew_hold_locked();
        // The stop took: a frame sampled before it must not keep saying slewing (a read right after sends nothing).
        polled_.write([](PolledFrame& frame) { frame.status.is_slewing = false; });
        if (parked) {
            relink_stop_.stop_sent();  // a parked mount is at rest
            forget_motion_tracking_locked();
            throw AlpacaException("AbortSlew is not allowed while parked", AlpacaError::InvalidWhileParked);
        }
        // Issue #2760: every stop that went out is checked, whatever the flags say: an earlier AbortSlew or a status
        // read that lied "stopped" has cleared them, and the reap above ended that check.
        request_stop_verify_locked();
        if (restore_tracking.has_value()) {
            try {
                restore_tracking_when_axes_idle_locked();
            } catch (const std::exception& e) {
                throw_if_link_lost();
                throw AlpacaException(
                    std::string("AbortSlew stopped the mount but could not restore Tracking: ") + e.what(),
                    AlpacaError::DriverException);
            }
            // The mount is stopped: the frame that serves the read-back window must not keep the GOTO's status.
            polled_.write(
                [restore = *restore_tracking](PolledFrame& frame) { frame.status.system_status = restore ? 1 : 0; });
        }
    }
    
    void pulse_guide(int direction, int duration) override {
        // Argument validation precedes the connection and park checks (ASCOM).
        util::check_pulse_guide_arguments(kCommandLimits, direction, duration);
        StateLock lock(lock_gate_);
        const PulseGateChecks checks{{*this, "PulseGuide", /*fast_parked=*/true}};
        util::check_pulse_guide_state(kCommandLimits, checks);
        // Issue #2063: a GOTO nobody polled is still flagged here, and so is a Park or FindHome (#2504). Ask the
        // mount before the pulse starts, while its status is still the motion's: the pulse itself makes the
        // firmware report slewing. A stopped status too early to be the landing ends nothing (ingest_status_locked()).
        const auto own_motion_running = [&] { return goto_under_way_locked() || driver_motion_ != DriverMotion::None; };
        if (own_motion_running()) {
            read_status_direct_locked();
            // What landed unpolled (a Park, or a FindHome with Tracking off): the gate had the old frame.
            util::check_pulse_guide_state(kCommandLimits, checks);
        }
        // Issue #2504: a pulse would change the GOTO, Park or FindHome the driver started. That includes the settle
        // wait on a goto_refine_active() mount (#3449) and the time before the correcting GOTO of an Alt/Az slew
        // (#4052), which would undo the pulse.
        if (own_motion_running()) {
            throw AlpacaException("PulseGuide is not allowed while a slew, park or home is running",
                                  AlpacaError::InvalidOperation);
        }
        // Issue #4113: the read above can show the GOTO stopped before the poll lands it and starts the settle time.
        util::refuse_pulse_in_settle_time(settle_.active(clock_.now()) || (settle_.seconds() > 0 && slew_in_progress_));
        // Issue #4017: on firmware that reads status 2 during a pulse (#843) the check of a stop would take the pulse
        // for motion and stop it. A check that ended with an error (stop_check_failed_) refuses nothing.
        if (stop_check_runs_locked()) {
            throw AlpacaException("PulseGuide is not allowed until the stop check has verified the stop",
                                  AlpacaError::InvalidOperation);
        }
        const bool is_dec = (direction == 0 || direction == 1);
        const bool is_ra = (direction == 2 || direction == 3);
        motion_owner_.check_pulse_axis(is_dec ? 1 : 0);

        const Wire protocol = wire();
        // The pulse's baselines come from the frame the poll holds (0 when it holds no position yet), never from what a
        // client last read: a slew may have moved the mount since (#3921).
        const PolledFrame held_frame = held_frame_locked();
        int calibrated_direction = direction;
        if (is_dec) {
            bool invert_dec = dec_guide_inverted_;
            if (should_flip_dec_for_pier(held_frame.position_known ? held_frame.side_of_pier : -1)) {
                invert_dec = !invert_dec;
            }
            if (invert_dec) {
                calibrated_direction = (direction == 0) ? 1 : 0;
            }
        }
        // Decision 0022 rule 2: every window below is armed before the pulse command goes out.
        const auto now = clock_.now();
        const auto pulse = std::chrono::milliseconds(duration);
        if (duration > 0 && is_dec) {
            pulse_guiding_hold_ra_hours_ = held_frame.ra_hours;
            pulse_position_hold_[kRaAxis].arm(now, pulse + kPulseGuideCompletionDelay + kPulseGuideHoldGrace);
            pulse_position_hold_[kDecAxis].clear();
            GuideRate guide_rate;
            if (guide_rate_valid_) {
                guide_rate = cached_guide_rate_;
            } else {
                guide_rate.ra = kDefaultGuideRateFraction * kSiderealRateDegPerSec;
                guide_rate.dec = kDefaultGuideRateFraction * kSiderealRateDegPerSec;
            }
            double expected_delta_degrees = guide_rate.dec * (duration / 1000.0);
            if (direction == 1) {
                expected_delta_degrees = -expected_delta_degrees;
            }
            pulse_guiding_dec_expected_delta_degrees_ = expected_delta_degrees;
            pulse_guiding_dec_baseline_degrees_ = held_frame.dec_degrees;
            pulse_position_correction_[kDecAxis].arm(now,
                                                     pulse + kPulseGuideCompletionDelay + kPulseGuideCorrectionGrace);
        } else if (duration > 0 && is_ra) {
            pulse_guiding_hold_dec_degrees_ = held_frame.dec_degrees;
            pulse_position_hold_[kDecAxis].arm(now, pulse + kPulseGuideCompletionDelay + kPulseGuideHoldGrace);
            pulse_position_hold_[kRaAxis].clear();
            GuideRate guide_rate;
            if (guide_rate_valid_) {
                guide_rate = cached_guide_rate_;
            } else {
                guide_rate.ra = kDefaultGuideRateFraction * kSiderealRateDegPerSec;
                guide_rate.dec = kDefaultGuideRateFraction * kSiderealRateDegPerSec;
            }
            double expected_delta_hours = (guide_rate.ra * (duration / 1000.0)) / 15.0;
            if (direction == 3) {
                expected_delta_hours = -expected_delta_hours;
            }
            pulse_guiding_ra_expected_delta_hours_ = expected_delta_hours;
            pulse_guiding_ra_baseline_hours_ = held_frame.ra_hours;
            pulse_position_correction_[kRaAxis].arm(now,
                                                    pulse + kPulseGuideCompletionDelay + kPulseGuideCorrectionGrace);
        } else {
            pulse_position_hold_[kRaAxis].clear();
            pulse_position_hold_[kDecAxis].clear();
        }
        // IsPulseGuiding reads this window lock-free, so it is true while the command is on the wire. A zero
        // duration sends a pulse that ends at once: the window closes.
        util::HoldWindow guiding;
        if (duration > 0) {
            guiding.arm(now, pulse + kPulseGuideCompletionDelay);
        }
        pulse_guide_hold_.store(guiding, std::memory_order_release);
        try {
            protocol.pulse_guide(calibrated_direction, duration);
        } catch (...) {
            // A failed dispatch (decision 0022 rule 2): no pulse runs, so no window stays open.
            clear_pulse_windows_locked();
            throw;
        }
    }
    
    void set_park() override {
        StateLock lock(lock_gate_);
        check_connected();
        // It would store a passing position (#3921). As Slewing, but a meridian flip counts too; a guide pulse, which
        // the firmware reports as status 2, does not.
        const MountStatus status = status_for_command_locked();
        const auto now = clock_.now();
        if (driver_motion_active_locked() || stop_unverified_locked() || slew_hold_.active(now) ||
            settle_.active(now) || (reports_motion(status) && !(status.is_slewing && pulse_window_open()))) {
            throw AlpacaException("SetPark is not allowed while the mount is moving", AlpacaError::InvalidOperation);
        }

        // Get current position and set as park position
        const Wire protocol = wire();
        AltAz altaz = protocol.get_alt_az();
        protocol.set_park_position(altaz.altitude_degrees, altaz.azimuth_degrees);
    }
    
    void slew_to_coordinates(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinates");
        util::MotionClaim claim;
        std::chrono::nanoseconds budget{};
        {
            StateLock lock = initiator_lock();
            util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, "SlewToCoordinates"}});
            double phys_ra = util::wrap_hours(ra - sync_offset_ra_hours_);
            double phys_dec = physical_goto_dec_locked(dec, "SlewToCoordinates");
            refuse_goto_on_altitude_limit_locked("SlewToCoordinates");
            prepare_slew_state_locked(ra, dec, phys_ra, phys_dec, "SlewToCoordinates");
            equatorial_slew_ = true;
            dispatch_slew_command_locked(phys_ra, phys_dec, nullptr, "SlewToCoordinates");
            claim = slew_claim_;
            budget = slew_budget_;
        }
        wait_for_slew_completion("SlewToCoordinates", claim, budget);
    }

    void slew_to_coordinates_async(double ra, double dec) override {
        util::check_equatorial_slew_arguments(ra, dec, "SlewToCoordinatesAsync");
        if (before_handoff_lock_) before_handoff_lock_();
        std::lock_guard<std::mutex> handoff_lock(slew_handoff_mutex_);
        double phys_ra = 0.0;
        double phys_dec = 0.0;
        util::MotionClaim claim;
        std::string previous_slew_error;
        {
            StateLock lock = initiator_lock();
            previous_slew_error = last_slew_error_;
            util::check_equatorial_slew_state(kCommandLimits, SlewGateChecks{{*this, "SlewToCoordinatesAsync"}});
            phys_ra = util::wrap_hours(ra - sync_offset_ra_hours_);
            phys_dec = physical_goto_dec_locked(dec, "SlewToCoordinatesAsync");
            refuse_goto_on_altitude_limit_locked("SlewToCoordinatesAsync");
            prepare_slew_state_locked(ra, dec, phys_ra, phys_dec, "SlewToCoordinatesAsync");
            equatorial_slew_ = true;
            claim = slew_claim_;
            arm_slew_bound_locked(claim);
        }
        start_slew_body(claim, previous_slew_error, "Failed to start async slew",
                        [this, phys_ra, phys_dec, claim](util::OperationContext& ctx) {
                            run_slew_body(ctx, claim, "SlewToCoordinatesAsync", [&] {
                                dispatch_slew_command_locked(phys_ra, phys_dec, &ctx, "SlewToCoordinatesAsync");
                            });
                        });
        start_motion_bound_watchdog();
    }
    
    void slew_to_target() override {
        double ra = 0.0;
        double dec = 0.0;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates(ra, dec);
    }
    
    void slew_to_target_async() override {
        double ra = 0.0;
        double dec = 0.0;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            if (!target_ra_set_ || !target_dec_set_) {
                throw AlpacaException::asked_too_early("Target coordinates have not been set");
            }
            ra = target_ra_hours_;
            dec = target_dec_degrees_;
        }
        slew_to_coordinates_async(ra, dec);
    }
    
    void sync_to_coordinates(double ra, double dec) override {
        util::check_sync_arguments(ra, dec, "SyncToCoordinates");
        StateLock lock(lock_gate_);
        util::check_sync_state(kCommandLimits, GateChecks{*this, "SyncToCoordinates"});

        const Position position = read_position_direct_locked();
        check_sync_bound_locked("SyncToCoordinates", position, ra, dec);  // before the target is written
        target_ra_hours_ = ra;
        target_dec_degrees_ = dec;
        target_ra_set_ = true;
        target_dec_set_ = true;

        sync_offset_ra_hours_ = ra - position.ra_hours;
        sync_offset_dec_degrees_ = dec - position.dec_degrees;
        if (sync_offset_ra_hours_ > 12.0) sync_offset_ra_hours_ -= 24.0;
        if (sync_offset_ra_hours_ < -12.0) sync_offset_ra_hours_ += 24.0;
    }
    
    void sync_to_target() override {
        StateLock lock(lock_gate_);
        check_connected();
        if (!target_ra_set_ || !target_dec_set_) {
            throw AlpacaException::asked_too_early("Target coordinates have not been set");
        }
        ensure_not_parked_locked("SyncToTarget");

        const Position position = read_position_direct_locked();
        check_sync_bound_locked("SyncToTarget", position, target_ra_hours_, target_dec_degrees_);
        sync_offset_ra_hours_ = target_ra_hours_ - position.ra_hours;
        sync_offset_dec_degrees_ = target_dec_degrees_ - position.dec_degrees;
        if (sync_offset_ra_hours_ > 12.0) sync_offset_ra_hours_ -= 24.0;
        if (sync_offset_ra_hours_ < -12.0) sync_offset_ra_hours_ += 24.0;
    }

    // Issue #2764: a Sync may move the reported pointing (the mount's position plus the current offset, as the
    // getters serve it) by max_sync_offset_degrees() at most, else InvalidValue. The mount keeps its reference
    // across power-ups, so the first Sync of a session is bounded too.
    void check_sync_bound_locked(const char* label, const Position& mount, double ra, double dec) const {
        util::check_sync_bound(label,
                               {util::wrap_hours(mount.ra_hours + sync_offset_ra_hours_),
                                std::clamp(mount.dec_degrees + sync_offset_dec_degrees_, -90.0, 90.0)},
                               {ra, dec}, max_sync_offset_degrees());
    }

    // Issue #2995: the Dec a GOTO sends is the target less the Sync offset. One past a pole is refused before any wire
    // command: set_target_dec() would clamp it, so the mount would slew to the pole and the landing gate fail there.
    // It needs the session's offset, so it runs after the state gate (like the Sync bound) and before any state change.
    double physical_goto_dec_locked(double dec, const char* label) const {
        const double phys_dec = dec - sync_offset_dec_degrees_;
        if (phys_dec < -90.0 || phys_dec > 90.0) {
            throw AlpacaException(std::string(label) + ": Dec " + std::to_string(dec) + " less the Sync offset of " +
                                      std::to_string(sync_offset_dec_degrees_) + " degrees is " +
                                      std::to_string(phys_dec) + ", past the pole; the mount cannot reach it",
                                  AlpacaError::InvalidOperation);
        }
        return phys_dec;
    }

    void slew_to_alt_az_async(double altitude, double azimuth) override {
        util::check_alt_az_arguments(kCommandLimits, altitude, azimuth, "SlewToAltAzAsync");
        if (before_handoff_lock_) before_handoff_lock_();
        std::lock_guard<std::mutex> handoff_lock(slew_handoff_mutex_);
        util::MotionClaim claim;
        std::string previous_slew_error;
        double ra_hours = 0.0;
        double dec_degrees = 0.0;
        double phys_ra = 0.0;
        double phys_dec = 0.0;
        {
            StateLock lock = initiator_lock();
            util::check_alt_az_slew_state(
                kCommandLimits, GateChecks{*this, "SlewToAltAzAsync", /*fast_parked=*/false, /*refresh_site=*/false});
            // The gate cached a site, and the conversion is arithmetic: done here, a target past the pole is refused
            // by the call (InvalidValue), as on the other three initiators, not later through Slewing.
            const auto converted = alt_az_to_ra_dec(altitude, azimuth, site_latitude_cached_, site_longitude_cached_,
                                                    current_utc_time_locked());
            ra_hours = converted.first;
            dec_degrees = converted.second;
            // Issue #3004: the Alt/Az is a sky point, so the GOTO takes the Sync offset off.
            phys_ra = util::wrap_hours(ra_hours - sync_offset_ra_hours_);
            phys_dec = physical_goto_dec_locked(dec_degrees, "SlewToAltAzAsync");
            refuse_goto_on_altitude_limit_locked("SlewToAltAzAsync");  // the same :MS1# as an equatorial GOTO
            previous_slew_error = last_slew_error_;
            stop_jogs_before_motion_locked();
            claim_slew_locked();
            claim = slew_claim_;
            slew_in_progress_ = true;
            goto_seen_stopped_ = false;
            // Same reason as prepare_slew_state_locked(): Slewing must read
            // true from the moment this initiator returns, not from when the
            // dispatch body gets the mutex.
            arm_slew_hold_locked(kSlewStartGrace);
            slew_budget_ = goto_time_budget_locked(phys_ra, phys_dec);
            arm_slew_bound_locked(claim);
        }

        start_slew_body(claim, previous_slew_error, "Failed to start async Alt/Az slew",
                        [this, altitude, azimuth, ra_hours, dec_degrees, phys_ra, phys_dec,
                         claim](util::OperationContext& ctx) {
                            run_slew_body(ctx, claim, "SlewToAltAzAsync", [&] {
                                // The initiator already claimed both axes and published the state.
                                prepare_slew_state_locked(ra_hours, dec_degrees, phys_ra, phys_dec, "SlewToAltAzAsync",
                                                          false);
                                dispatch_slew_command_locked(phys_ra, phys_dec, &ctx, "SlewToAltAzAsync");
                                alt_az_correction_ =
                                    AltAzCorrection{altitude, azimuth, "SlewToAltAzAsync", slew_bound_deadline_};
                            });
                        });
        start_motion_bound_watchdog();
    }

    void slew_to_alt_az(double altitude, double azimuth) override {
        double ra_hours = 0.0;
        double dec_degrees = 0.0;
        util::MotionClaim claim;
        std::chrono::nanoseconds budget{};
        util::check_alt_az_arguments(kCommandLimits, altitude, azimuth, "SlewToAltAz");
        {
            StateLock lock = initiator_lock();
            util::check_alt_az_slew_state(kCommandLimits, GateChecks{*this, "SlewToAltAz"});
            refuse_goto_on_altitude_limit_locked("SlewToAltAz");
            auto converted = alt_az_to_ra_dec(
                altitude, azimuth, site_latitude_cached_, site_longitude_cached_, current_utc_time_locked());
            ra_hours = converted.first;
            dec_degrees = converted.second;
            // Issue #3004: the Alt/Az is a sky point, so the GOTO takes the Sync offset off.
            const double phys_ra = util::wrap_hours(ra_hours - sync_offset_ra_hours_);
            const double phys_dec = physical_goto_dec_locked(dec_degrees, "SlewToAltAz");
            prepare_slew_state_locked(ra_hours, dec_degrees, phys_ra, phys_dec, "SlewToAltAz");
            dispatch_slew_command_locked(phys_ra, phys_dec, nullptr, "SlewToAltAz");
            alt_az_correction_ = AltAzCorrection{altitude, azimuth, "SlewToAltAz", clock_.now() + slew_budget_};
            claim = slew_claim_;
            budget = slew_budget_;
        }
        wait_for_slew_completion("SlewToAltAz", claim, budget);
    }
    
    void sync_to_alt_az(double altitude, double azimuth) override {
        (void)altitude;
        (void)azimuth;
        StateLock lock(lock_gate_, StateLock::Mode::State);
        check_connected();
        throw AlpacaException(
            "Alt/Az sync not supported by iOptron driver",
            AlpacaError::MethodNotImplemented
        );
    }
    
    void unpark() override {
        StateLock lock = initiator_lock();
        check_connected();

        const Wire protocol = wire();
        try {
            send_with_slew_hold_locked(std::chrono::seconds(2), [&] { protocol.unpark(); });
        } catch (const std::exception& e) {
            throw_if_link_lost();
            throw AlpacaException(std::string("Failed to unpark mount: ") + e.what(),
                                  AlpacaError::DriverException);
        }
        // Ends a Park's claim and AbortSlew's stop check, as a stop. A GOTO (Unpark on a mount that is not parked) runs
        // on, so it keeps its claim and with it its deadline, also while a blocking slew settles after
        // slew_in_progress_ has ended (#3921).
        if (driver_motion_ != DriverMotion::None || stop_unverified_locked()) {
            motion_owner_.cancel_keep_jogs(util::MotionOwner::kBothAxes);
        }
        // Nor does it end the settle time of a landed one.
        if (!slew_in_progress_ && !settle_.active(clock_.now())) supersede_slew_dispatch_locked();
        write_motion_started_locked();
        park_override_until_ = clock_.now() + kUnparkGrace;
        park_finalize_pending_ = false;
        // Last, for it can throw: the stop check that ended above can still owe its restore (#4032).
        if (tracking_restore_ == TrackingRestore::StopCheck) restore_tracking_when_axes_idle_locked();
    }

private:
    static constexpr std::chrono::seconds kSiteInfoCacheTtl{60};
    static constexpr std::chrono::milliseconds kSlewPollInterval{250};
    static constexpr std::chrono::seconds kFastCacheGrace{30};
    static constexpr std::chrono::seconds kUnparkGrace{120};
    // How long past its duration a pulse is still reported (IsPulseGuiding, the #843 Slewing mask and the position
    // holds). Measured on the HAE29C (issue #2001, 2026-11-03): the firmware's guiding status (:GLS# system status 3)
    // ends 70 to 380 ms after the duration (300 ms pulses at 440-680 ms, 1 s at 1100-1280 ms, 3 s at 3350 ms). The
    // 1 s delay before it cost a guider about 0.6 s per correction.
    static constexpr std::chrono::milliseconds kPulseGuideCompletionDelay{500};
    static constexpr std::chrono::milliseconds kPulseGuideHoldGrace{2000};
    static constexpr std::chrono::milliseconds kPulseGuideCorrectionGrace{5000};
    static constexpr double kSlewCompletionToleranceArcsec = 60.0;
    static constexpr double kSiderealSeconds = 86164.0905;
    static constexpr double kSiderealRateDegPerSec = 360.0 / kSiderealSeconds;
    static constexpr double kDefaultGuideRateFraction = 0.5;

    // The HAE29C park firmware-quirk workarounds (wedged-park finalizer,
    // zero-distance park finalizer) are gated on the exact model code so
    // other iOptron mounts (HAE43, HEM27, ...) keep the original,
    // hardware-validated behavior.
    bool hae29c_quirks_active() const { return mount_info_.model_code == "0036"; }

    // Issue #2420: FindHome runs the :MSH# zero sensor search. Hardware-verified on the HAE29C EQ (0036, RC51,
    // 2026-11-19); other models (HAE29C EC/AA 0037-0039 and the CEM models the v3.10 spec lists included) keep
    // :MH# until a rig log verifies the search on them.
    bool zero_search_active() const { return mount_info_.model_code == "0036"; }

    // GOTO final-approach RA refinement. Hardware-verified on HAE29C EQ
    // (0036, 2026-07-14) and HAE16 EQ (0012, ConformU 2026-08-25: same
    // 11-16 arcsec east RA settle, Dec within 0.2 arcsec, park clean).
    bool goto_refine_active() const { return mount_info_.model_code == "0036" || mount_info_.model_code == "0012"; }

    // NotConnected while disconnected and once the link is lost (decision 0009 rule 3), checked before any frame;
    // DriverException while the poll's fault is latched (rule 1), which past util::kLinkStalenessBound loses the link
    // (rule 2b, the poll's). No command or getter probes a latched fault: the poll does, every tick, and its next good
    // frame clears it. AbortSlew alone passes `allow_fault`: a latched fault must not stop a client stopping the
    // mount (#728), and it is never excused from NotConnected.
    void check_connected(bool allow_fault = false) const {
        if (!connected_) {
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
        throw_if_link_lost();
        if (!allow_fault) {
            if (const std::string fault = polled_.fault(); !fault.empty()) {
                throw AlpacaException("iOptron mount communications compromised: " + fault,
                                      AlpacaError::DriverException);
            }
        }
    }

    // A getter that may reach the mount checks the lock-free flag before it takes the operation lock, so a
    // read that lands while a connect holds that lock answers NotConnected at once instead of waiting for the
    // handshake (decision 0016); check_connected() under the lock then closes the disconnect race.
    void check_connected_before_lock() const {
        if (!connected_) {
            throw AlpacaException("Not connected to mount", AlpacaError::NotConnected);
        }
    }

    // NotConnected while disconnected or connecting and once the link is lost (decision 0009 rule 3), with no lock
    // and no fault refusal: for the members that serve the client's own values (the optics, SlewSettleTime).
    void check_connected_lock_free() const {
        check_connected_before_lock();
        throw_if_link_lost();
    }

    // Decide under the state lock whether the site is ready for this read. A cache hit
    // remains usable throughout the critical section, even if the TTL expires meanwhile.
    // A miss must acquire the operation lock before it may reach the wire (decision 0016).
    template <typename Fresh, typename Body>
    std::invoke_result_t<Body&, bool> serve_cached_or_refill(Fresh&& fresh, Body&& body) const {
        check_connected_before_lock();
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            // Refuse the fault under the state lock, before a refill can queue behind an exchange (#2677).
            check_connected();
            if (fresh()) return body(true);
        }
        StateLock lock(lock_gate_);
        check_connected();
        return body(fresh());
    }

    template <typename Read>
    std::invoke_result_t<Read&> read_site_member(Read&& read) const {
        return serve_cached_or_refill([&] { return site_info_fresh_locked(); },
                                      [&](bool cached) {
                                          if (!cached) ensure_site_info_cached_locked();
                                          return read();
                                      });
    }

    bool site_info_fresh_locked() const {
        const auto now = clock_.now();
        return site_info_valid_ && (now < fast_cache_until_ || (now - last_site_info_fetch_) < kSiteInfoCacheTtl);
    }

    // Decision 0009 rule 2a: the wrapper saw the serial port gone (or lose_link() ran) and released it; or rule 2b: the
    // poll's fault stood for util::kLinkStalenessBound, or no frame was published for it (the module's loss latch, set
    // before on_state_poll_lost() releases the port). Lock-free.
    bool link_lost() const { return polled_.link_lost() || !wrapper_.link_alive(); }

    // A lost link is NotConnected with the loss reason: never a DriverException, and never a value read before the
    // loss. Called first in every catch that turns a failed exchange into a DriverException or into a value or "slew
    // done" served instead (the wedged-park finalizer included). The catches that only skip optional work (the GOTO
    // trim's guide-rate fallback, the clock-sync retries, the connect's reads, which the connect follows with its own
    // loss check) and the slew body, which records its failed dispatch, leave a loss to the next call through
    // check_connected(); Connected reads false at once either way.
    void throw_if_link_lost() const {
        const auto& link = wrapper_;  // link_alive() and link_fault() do no I/O
        if (!polled_.link_lost() && link.link_alive()) {
            return;
        }
        std::string reason = link.link_fault();
        if (reason.empty()) {
            reason = polled_.fault();
        }
        throw AlpacaException(
            reason.empty() ? std::string("Mount link lost; Connect again once the mount is back") : reason,
            AlpacaError::NotConnected);
    }

    // Decision 0009 rule 2b, the poll's loss callback: the fault stood for util::kLinkStalenessBound, or no frame was
    // published for it. Runs once per loss on the poll thread with no driver lock held, then the poll ends (no
    // autonomous reconnect). The wrapper releases the port and keeps the reason (rules 3 and 5); the call is an
    // exchange for the gate (it takes the wrapper's exchange mutex), so it runs under io_mutex_ with mutex_ released.
    void on_state_poll_lost() {
        const std::string fault = polled_.fault();
        const std::string bound = std::to_string(util::kLinkStalenessBound.count()) + " s";
        const std::string reason = fault.empty() ? "No mount state frame for " + bound
                                                 : "Mount fault stood for " + bound + " with no good reply: " + fault;
        try {
            StateLock lock(lock_gate_);
            wire().lose_link(reason);
        } catch (const std::exception&) {
            ALPACA_LOG_WARN("iOptron", "The mount link-loss handler reported an error");
        }
    }

    void throw_if_poll_stopped() const {
        if (poll_stop_.load()) {
            throw AlpacaException("iOptron state poll stopped", AlpacaError::DriverException);
        }
    }

    // Ends the state poll, with no driver lock held (it takes both for its reads, so a join under either would
    // deadlock). The stop flag first: a probe mid-exchange finishes that exchange and sends nothing after it (the
    // wrapper has no interrupt, so a Disconnect waits for one reply at most), see Wire::call.
    void stop_state_poll() {
        poll_stop_ = true;
        polled_.stop_and_join();
    }

    std::optional<std::chrono::nanoseconds> device_state_age() const override { return polled_.age(); }

    // The frame a getter serves, under mutex_: NotConnected while disconnected or once the link is lost,
    // DriverException with the poll's fault text while one is latched, else the held frame, stale or not (decision 0010
    // point 6).
    PolledFrame served_frame_locked() const {
        check_connected();
        return polled_.served().value;
    }

    // The held frame whatever its age or the fault, or an empty one: for a command that wants a number if there is one.
    PolledFrame held_frame_locked() const {
        const auto held = polled_.read();
        return held ? held->value : PolledFrame{};
    }

    // A value the frame does not hold (yet) is DriverException, never InvalidOperation (decision 0010 rule 8).
    static const PolledFrame& require_position(const PolledFrame& frame) {
        if (!frame.position_known) {
            throw AlpacaException("The mount position is not available yet", AlpacaError::DriverException);
        }
        return frame;
    }
    static const PolledFrame& require_altaz(const PolledFrame& frame) {
        if (!frame.altaz_known) {
            throw AlpacaException("Alt/Az is not available: the last read failed", AlpacaError::DriverException);
        }
        return frame;
    }

    // The status as the getters and the guards read it: the frame's, with the read-back windows of a client's write
    // over it (decision 0010 rule 14). The mount's read-back lags a Tracking or TrackingRate write, so inside its 2 s
    // window the written value is served whatever a poll sampled.
    MountStatus overlay_status_locked(MountStatus status) const {
        const auto now = clock_.now();
        if (tracking_override_until_ > now) {
            status.is_tracking = tracking_written_;
        }
        // The driver owes a slew's :ST0# (stop_tracking_after_slew_locked()): between the GOTO's
        // end and that command the mount tracks, but Tracking stays off for the client, so a new Alt/Az slew is
        // accepted.
        if (untrack_after_slew_) {
            status.is_tracking = false;
        }
        if (tracking_rate_override_until_ > now) {
            status.tracking_rate = tracking_rate_written_;
        }
        return status;
    }

    MountStatus status_of_locked(const PolledFrame& frame) const {
        if (!frame.status_known) {
            throw AlpacaException("The mount status is not available yet", AlpacaError::DriverException);
        }
        return overlay_status_locked(frame.status);
    }

    std::optional<MountStatus> known_status_locked() const {
        const PolledFrame frame = held_frame_locked();
        if (!frame.status_known) {
            return std::nullopt;
        }
        return overlay_status_locked(frame.status);
    }

    // Write-through of the frame (decision 0010 rule 4): a client write changes what a getter reports at once, in the
    // same mutex_ hold that changed the driver state. A poll never overlaps a command (it takes the I/O lock), so
    // none can overwrite a write, and the windows below cover the firmware's read-back lag.
    void write_tracking_locked(bool tracking) const {
        tracking_written_ = tracking;
        tracking_override_until_ = clock_.now() + std::chrono::seconds(2);
        polled_.write([tracking](PolledFrame& frame) { frame.status.is_tracking = tracking; });
    }

    // Park and Unpark: the mount is on its way, not parked and not at home, whatever the poll sampled before.
    void write_motion_started_locked() const {
        polled_.write([](PolledFrame& frame) {
            frame.status.is_parked = false;
            frame.status.is_slewing = true;
            frame.status.is_at_home = false;
        });
    }

    // A status read for the control path (a command, a watchdog's bound): the exchange under the operation lock, the
    // effects a fresh status settles, then the frame's write-through. The poll never reads on a command's behalf, and
    // a failed read counts for nothing: only the poll feeds the fault latch.
    MountStatus read_status_direct_locked() const {
        const auto sampled_at = clock_.now();
        MountStatus status;
        try {
            status = wire().get_status();
        } catch (const std::exception& e) {
            throw_if_link_lost();
            throw AlpacaException(std::string("Failed to refresh mount status: ") + e.what(),
                                  AlpacaError::DriverException);
        }
        ingest_status_locked(status, sampled_at);
        polled_.write([&status, sampled_at](PolledFrame& frame) {
            frame.status_known = true;
            frame.status = status;
            frame.status_sampled_at = sampled_at;
        });
        return overlay_status_locked(status);
    }

    // The same for the position (Sync, MoveAxis's Dec polarity, the synchronous slew's landing). The Sync offsets are
    // driver state applied when a getter serves the frame, so the frame holds the mount's own position.
    Position read_position_direct_locked() const {
        Position position;
        try {
            position = wire().get_position();
        } catch (const std::exception& e) {
            throw_if_link_lost();
            throw AlpacaException(std::string("Failed to refresh mount position: ") + e.what(),
                                  AlpacaError::DriverException);
        }
        polled_.write([&position](PolledFrame& frame) {
            frame.position_known = true;
            frame.ra_hours = position.ra_hours;
            frame.dec_degrees = position.dec_degrees;
            frame.side_of_pier = position.side_of_pier;
        });
        return position;
    }

    // The status a command decides on: the held frame's while it is fresh (younger than kSnapshotMaxAge), else a read
    // under the operation lock, as the TTL the cache had.
    MountStatus status_for_command_locked() const {
        const auto held = polled_.read();
        if (held && held->value.status_known && !held->stale) {
            return overlay_status_locked(held->value.status);
        }
        return read_status_direct_locked();
    }

    // Issue #2395 (AB-3): true only when a status that was read says parked (the frame, or a fresh read). A failed
    // read is not "parked": AbortSlew, which runs this after its stop, then returns normally. A lost link throws.
    bool parked_per_successful_read_locked() const {
        if (park_override_until_ > clock_.now()) {
            return false;
        }
        if (const auto held = known_status_locked(); held && !held->is_parked) {
            return false;
        }
        try {
            return status_for_command_locked().is_parked;
        } catch (const std::exception&) {
            throw_if_link_lost();
            return false;
        }
    }

    void ensure_not_parked_locked(const char* action) const {
        auto now = clock_.now();
        if (park_override_until_ > now) {
            park_override_until_ = now + kUnparkGrace;
            return;
        }
        if (status_for_command_locked().is_parked) {
            throw AlpacaException(std::string(action) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    void ensure_not_parked_fast_locked(const char* action) const {
        auto now = clock_.now();
        if (park_override_until_ > now) {
            park_override_until_ = now + kUnparkGrace;
            return;
        }
        if (const auto held = known_status_locked(); held && held->is_parked) {
            throw AlpacaException(std::string(action) + " is not allowed while parked",
                                  AlpacaError::InvalidWhileParked);
        }
    }

    static void require_valid_site_coordinates(const SiteInfo& site) {
        if (std::abs(site.latitude_degrees) > 90.0 || std::abs(site.longitude_degrees) > 180.0) {
            throw AlpacaException("Invalid site information reported by mount", AlpacaError::DriverException);
        }
    }

    void cache_site_locked(const SiteInfo& site, std::chrono::steady_clock::time_point now) const {
        require_valid_site_coordinates(site);
        site_longitude_cached_ = site.longitude_degrees;
        site_latitude_cached_ = site.latitude_degrees;
        hemisphere_north_ = site.is_northern_hemisphere;
        timezone_offset_minutes_ = site.timezone_offset_minutes;
        timezone_offset_valid_ = true;
        dst_observed_ = site.dst_observed;
        site_latitude_known_ = site_longitude_known_ = true;
        site_info_valid_ = true;
        last_site_info_fetch_ = now;
    }

    // `gut_reply`: the connect's :GUT# reply, for the site's timezone and DST; null when that read failed, and
    // the site read then sends its own :GUT# as before (#1784). Position, Alt/Az and status are the poll's seed.
    void prefetch_site_locked(const std::string* gut_reply) {
        const Wire protocol = wire();
        auto now = clock_.now();
        try {
            SiteInfo site = gut_reply ? protocol.get_site_info(*gut_reply) : protocol.get_site_info();
            cache_site_locked(site, now);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", "Failed to prefetch site info cache: " + std::string(e.what()));
        }
    }

    bool get_tracking_locked() const { return status_for_command_locked().is_tracking; }

    // The poll's probe (decision 0010, #2491), on the poll thread, or on the connect thread for the seed, with no
    // driver lock held. It takes the operation lock for the whole tick (a command waits for at most one probe, and
    // nothing interleaves between its reads and its effects), reads :GLS#, :GEP# and :GAC# through Wire (which drops
    // mutex_ for each exchange), runs the effects a fresh status settles, and publishes the frame itself, under mutex_
    // in the same hold as the effects' last state change. It returns nullopt: the module publishes nothing and counts
    // the tick good. A mandatory read (status, position) that fails ends the probe with a throw, which counts toward
    // the fault latch; the probe throws only fixed text and never logs a mount reply (CWE-117, AlpacaCore has no
    // escaper).
    std::optional<PolledFrame> probe() {
        // The 300 s bound stop the landing gate may send below asks for a stop check (#2760), started once the
        // operation lock is released: declared first, destroyed last.
        const StopVerifyStarter start_stop_verify_after{*this};
        struct PollThread {
            explicit PollThread(const iOptronTelescopeDriver* self) { tl_state_poll_driver = self; }
            ~PollThread() { tl_state_poll_driver = nullptr; }
            PollThread(const PollThread&) = delete;
            PollThread& operator=(const PollThread&) = delete;
        } poll_thread{this};
        const bool seed = seeding_.exchange(false);
        try {
            StateLock lock(lock_gate_);
            throw_if_poll_stopped();
            const auto token = polled_.begin_poll();
            const Wire protocol = wire();
            PolledFrame frame;
            frame.status_sampled_at = clock_.now();
            // The seed (the first probe of a connection) publishes what the mount answers, even nothing: a connect does
            // not fail because status or position is missing, and the getters say so until a poll answers. Every later
            // probe throws and feeds the fault latch.
            const auto mandatory = [&](auto&& read) {
                try {
                    read();
                } catch (const std::exception&) {
                    if (!seed || poll_stop_.load() || !wrapper_.link_alive()) throw;
                }
            };
            mandatory([&] {
                frame.status = protocol.get_status();
                frame.status_known = true;
            });
            mandatory([&] {
                const Position position = protocol.get_position();
                frame.ra_hours = position.ra_hours;
                frame.dec_degrees = position.dec_degrees;
                frame.side_of_pier = position.side_of_pier;
                frame.position_known = true;
            });
            read_altaz_optional_locked(protocol, frame);
            throw_if_poll_stopped();
            // Nothing the effects throw ends the probe (decision 0010 rule 7): a failed operation keeps its error in
            // last_slew_error_ for Slewing to raise and is not a failed poll, so the tick's frame is published whatever
            // an effect did. A stopped probe publishes nothing, and a lost link ends the poll after this tick.
            try {
                run_poll_effects_locked(frame, frame.status_sampled_at);
            } catch (const std::exception&) {
                if (poll_stop_.load()) throw;
                if (!wrapper_.link_alive()) polled_.lose_link();
                ALPACA_LOG_DEBUG("iOptron", "A state poll effect did not complete; the tick's frame is published");
            }
            throw_if_poll_stopped();
            polled_.publish(token, frame);
            return std::nullopt;
        } catch (...) {
            // Positive evidence (decision 0009 rule 2a): the wrapper saw the serial port gone, in this probe or in an
            // earlier exchange. The loss latch is set at once, so the poll ends after this tick.
            if (!wrapper_.link_alive()) polled_.lose_link();
            throw;
        }
    }

    // :GAC# is optional (a mount that answers the status and the position is alive), so its failure leaves the frame
    // with no Alt/Az and is not a failed poll. A reply that never came backs the read off to every
    // kAltAzBackoffTicks-th tick until it answers, so a mount that times out on it adds one reply timeout per four
    // probes. The probe never reads the message text: a failed :GAC# that took longer than a poll period on the real
    // clock (the wrapper's reply timeout is real, decision 0005) counts as a timeout; a parse failure or `0#` answers
    // at once and stays optional on every tick. A lost link is not a :GAC# failure and ends the probe.
    void read_altaz_optional_locked(const Wire& protocol, PolledFrame& frame) {
        if (altaz_skip_ticks_ > 0) {
            --altaz_skip_ticks_;
            return;
        }
        const auto began = std::chrono::steady_clock::now();
        try {
            const AltAz altaz = protocol.get_alt_az();
            frame.alt_degrees = altaz.altitude_degrees;
            frame.az_degrees = altaz.azimuth_degrees;
            frame.altaz_known = true;
        } catch (const std::exception&) {
            if (poll_stop_.load() || !wrapper_.link_alive()) throw;
            if (std::chrono::steady_clock::now() - began > kStatePollPeriod) {
                altaz_skip_ticks_ = kAltAzBackoffTicks - 1;
            }
        }
    }

    // The mount moves by itself: a GOTO, Park or FindHome (system status 2) or a meridian flip (4).
    static bool reports_motion(const MountStatus& status) { return status.is_slewing || status.system_status == 4; }

    // What a tick's status settles, in the order the Slewing getter ran it before the poll (decision 0010 rule 7):
    // the status effects, the zero search's start check, the early returns of the old getter (a stored failure, a jog,
    // a GOTO no status has shown stopped yet, a status that shows motion or a client's pulse leave slew_in_progress_ as
    // it is), then the trim, the landing gate and the clear. `frame` is the tick's own sample, not yet published.
    void run_poll_effects_locked(PolledFrame& frame, std::chrono::steady_clock::time_point sampled_at) const {
        if (!frame.status_known) {
            return;  // the seed's status read failed: nothing to settle
        }
        relink_stop_.note_poll(reports_motion(frame.status), {frame.ra_hours, frame.dec_degrees}, sampled_at);
        ingest_status_locked(frame.status, sampled_at);
        check_zero_search_started_locked(frame.status, sampled_at);
        // A GOTO the driver no longer follows (it landed, a MoveAxis took over, the next slew was refused, a stop was
        // sent) still owes its :ST0#, whatever failure is stored. The status can read stopped, tracking or not, while
        // the mount moves, so two position samples that agree end the debt, with a :ST0# if the mount tracks then.
        if (untrack_after_slew_ && !slew_in_progress_ && !driver_motion_active_locked() && goto_seen_stopped_ &&
            !reports_motion(frame.status) &&
            landing_sample_pair_agrees_locked(frame, sampled_at, kLandingStableArcsec, /*ra_on_sky=*/true)) {
            stop_tracking_after_slew_locked(frame);
            untrack_after_slew_ = false;
        }
        if (!last_slew_error_.empty() || axis_move_active_primary_ || axis_move_active_secondary_ ||
            !goto_seen_stopped_ || reports_motion(frame.status) || pulse_masks_slewing_locked()) {
            return;
        }
        advance_motion_locked(frame, sampled_at);
    }

    // ITelescopeV4: SlewToAltAz and SlewToAltAzAsync throw InvalidOperation while Tracking is true (#1377), since a
    // tracking mount drifts off the requested Alt/Az. Reads the same value as get_tracking(), from the frame under
    // mutex_: the same guard read the equatorial slews make (it sends one `:GLS#` when the frame is stale), or the
    // tracking write's read-back window. Runs after the argument, connected and parked checks and before anything is
    // sent or superseded.
    void refuse_alt_az_slew_while_tracking_locked(const char* label) const {
        if (get_tracking_locked()) {
            throw AlpacaException(std::string(label) + " is not allowed while Tracking is true",
                                  AlpacaError::InvalidOperation);
        }
    }

    // The command gate's state checks in iOptron's words (#2258): util/telescope_command_gate.h decides the order,
    // these answer each step with the driver's own texts and reads. check_connected() also refuses a latched fault,
    // so the gate's fault step has nothing left to check. PulseGuide reads the parked flag from the cache
    // (`fast_parked`); the other families may refresh it from the mount. SlewToAltAzAsync reads the site only while
    // none is cached (`refresh_site` false); SlewToAltAz also refreshes a cached site past its TTL.
    struct GateChecks {
        const iOptronTelescopeDriver& driver;
        const char* who = nullptr;
        bool fast_parked = false;
        bool refresh_site = true;
        void check_connected() const { driver.check_connected(); }
        void check_not_parked(bool /*stop*/) const {
            fast_parked ? driver.ensure_not_parked_fast_locked(who) : driver.ensure_not_parked_locked(who);
        }
        void check_no_fault() const {}
        void check_site() const {
            if (refresh_site || !driver.site_info_valid_) driver.ensure_site_info_cached_locked();
        }
        void check_not_tracking() const { driver.refuse_alt_az_slew_while_tracking_locked(who); }
    };

    // ITelescopeV4: an equatorial slew with Tracking false is InvalidOperation
    // (open-astro#1274). Runs after the parked check and before the new slew
    // supersedes a dispatch in flight, so a refusal leaves that motion alone.
    // Not part of prepare_slew_state_locked(): the Alt/Az slews share it.
    struct SlewGateChecks : GateChecks {
        void check_tracking() const {
            if (driver.tracking_off_for_slew_locked()) {
                throw AlpacaException(std::string(who) + " requires Tracking to be true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };

    // A PulseGuide's (#3909): the Tracking check reads the held frame and asks the mount nothing.
    struct PulseGateChecks : GateChecks {
        void check_tracking() const {
            if (driver.tracking_off_for_pulse_locked()) {
                throw AlpacaException(std::string(who) + " requires Tracking to be true",
                                      AlpacaError::InvalidOperation);
            }
        }
    };

    // As tracking_off_for_slew_locked(), from the held frame. During a motion of the driver the status shows the motion
    // and not Tracking, so it is no answer; pulse_guide() asks again once that motion has ended.
    bool tracking_off_for_pulse_locked() const {
        if (goto_under_way_locked() || driver_motion_ != DriverMotion::None || axis_move_active_primary_ ||
            axis_move_active_secondary_) {
            return false;
        }
        const auto status = known_status_locked();
        return status && tracking_off_locked(*status);
    }

    // Not get_tracking_locked(): :GLS reports slewing (2) instead of tracking,
    // so the getter reads a GOTO as off, and refusing there would refuse a
    // retarget of a GOTO in flight (guiding (3) and a meridian flip (4) read
    // as on since #2186). Off is a commanded Tracking=false still in its
    // read-back window, or a stopped mount (0, or 7 at home, or any stopped
    // status while a slew's :ST0# is owed, when Tracking reads false); parked
    // (6) is refused before this runs.
    bool tracking_off_for_slew_locked() const { return tracking_off_locked(status_for_command_locked()); }

    bool tracking_off_locked(const MountStatus& status) const {
        if (tracking_override_until_ > clock_.now()) {
            return !status.is_tracking;
        }
        return status.system_status == 0 || status.system_status == 7 ||
               (untrack_after_slew_ && !reports_motion(status));
    }

    void prepare_slew_state_locked(double ascom_ra, double ascom_dec, double phys_ra, double phys_dec,
                                   const char* label, bool supersede = true) {
        check_connected();
        ensure_not_parked_locked(label);
        if (supersede) {
            stop_jogs_before_motion_locked();
            claim_slew_locked();
            slew_budget_ = goto_time_budget_locked(phys_ra, phys_dec);
        }

        target_ra_hours_ = ascom_ra;
        target_dec_degrees_ = ascom_dec;
        target_ra_set_ = true;
        target_dec_set_ = true;
        slew_in_progress_ = true;
        goto_seen_stopped_ = false;
        slew_target_ra_hours_ = phys_ra;
        slew_target_dec_degrees_ = phys_dec;
        slew_refine_count_ = 0;
        reset_landing_sample_locked();  // #3449: the settle pair starts with this GOTO
        // Arm the post-dispatch Slewing override HERE, not only after the
        // mount accepts the GOTO: the async initiators hand the wire commands
        // to a thread, and a Slewing poll that wins the mutex before that
        // thread has sent :MS1 would otherwise see a not-slewing mount, run
        // the settle refinement against the pre-slew position and report the
        // slew complete before it started (caught by the loopback fake-mount
        // test). Every dispatch-failure path clears it again.
        arm_slew_hold_locked(kSlewStartGrace);
    }

    // Issue #2769: the deadline of a GOTO to the physical @p phys_ra / @p phys_dec from the held position. A German
    // mount may take either route, so the distance is the longest axis turn of the two: on this side the RA axis
    // turns the RA difference and the Dec axis the Dec difference; across the meridian the RA axis turns the rest of
    // 180 degrees and the Dec axis passes over the site's pole. The rate is the mount's maximum slewing speed as last
    // read (max_slew_deg_per_sec_, :GSR#; the dispatch reads it again, refresh_goto_deadline_locked()). With no
    // position, no site or no :GSR# read, only the 300 s cap applies.
    std::chrono::nanoseconds goto_time_budget_locked(double phys_ra, double phys_dec) const {
        const PolledFrame frame = held_frame_locked();
        if (!frame.position_known || !site_info_valid_) return util::kMaxSlewDuration;
        const double ra_turn = std::abs(util::shortest_ra_delta_hours(phys_ra, frame.ra_hours)) * 15.0;
        const double pole = site_latitude_cached_ >= 0.0 ? 90.0 : -90.0;
        const double distance = std::max({ra_turn, 180.0 - ra_turn, std::abs(phys_dec - frame.dec_degrees),
                                          std::abs(pole - phys_dec) + std::abs(pole - frame.dec_degrees)});
        return util::slew_time_budget(distance, max_slew_deg_per_sec_);
    }

    // The deadline of the GOTO the bound was armed for, in whole seconds rounded up, for the stop messages.
    long long slew_budget_seconds() const {
        return std::chrono::ceil<std::chrono::seconds>(slew_bound_budget_).count();
    }

    // Issue #2396 (AB-8): an async GOTO of @p claim that still moves slew_budget_ (#2769) after its start is stopped
    // by the motion bound watchdog (the synchronous waiter has its own bound).
    void arm_slew_bound_locked(const util::MotionClaim& claim) {
        slew_bound_budget_ = slew_budget_;  // kept with the claim: a later GOTO's budget does not change its messages
        slew_bound_deadline_ = clock_.now() + slew_budget_;
        slew_bound_claim_ = claim;
        landing_gate_claim_ = claim;  // AB-7: the Slewing read waits for a confirmed landing
        reset_landing_sample_locked();
    }

    // Issue #2522: true while @p claim still owns its axes: no newer claim and no stop (MoveAxis, AbortSlew, an Unpark
    // that ends a Park, a connect or a disconnect) reached them.
    bool owns_locked(const util::MotionClaim& claim) const {
        return motion_owner_.stop_reason(claim) == util::StopReason::None;
    }

    // A slew, Park or FindHome (#2263, #2522): claims both axes before the command sets its flags (decision 0006
    // rule 3), so every older slew body and waiter stands down, and clears the GOTO state it supersedes.
    void claim_slew_locked() {
        slew_claim_ = motion_owner_.claim(util::MotionCommand::Slew);
        supersede_slew_dispatch_locked();
    }

    // #3700: the firmware starts a GOTO, Park or FindHome without ending arrow motion, so a running MoveAxis is
    // stopped first. A stop that cannot be sent throws: the command is refused and the jog keeps its flag and cap.
    // Tracking is left as it is: :qR#/:qD# do not change it, and the new motion decides it. Returns whether one of the
    // jogs had a time limit whose stop is not verified; until the mount takes the new motion the stop is owed (#4408).
    bool stop_jogs_before_motion_locked() {
        for (int axis = 0; axis < 2; ++axis) {
            if (axis_move_active_locked(axis)) wire().send_command_blind(axis == 0 ? ":qR#" : ":qD#");
        }
        const bool limit_stop_ignored = limit_stop_unverified_locked(0) || limit_stop_unverified_locked(1);
        if (axis_move_active_primary_ || axis_move_active_secondary_) {
            if (limit_stop_ignored) owe_second_limit_stop_locked();
            move_axis_cap_.cancel_all();
            clear_jogs_locked();
            tracking_restore_ = TrackingRestore::AbortOnly;  // for a GOTO that ran under the jog
        }
        return limit_stop_ignored;
    }

    // Sends a Park or FindHome, which ends the record of an earlier stop (#4029). #4408: with no answer to it, nothing
    // says that the mount took it, so an axis that ignored its time limit (`limit_stop_ignored`) may run on.
    template <typename Send>
    void send_new_motion_locked(Send&& send, bool limit_stop_ignored) {
        try {
            util::send_new_motion(send, [this] { end_owed_stop_locked(); });
        } catch (const util::CommandUnanswered&) {
            if (limit_stop_ignored) owe_second_limit_stop_locked();
            throw;
        }
    }

    // #4029: the time limit or the altitude floor of the jog on `axis` has begun a stop that no check has verified.
    // Under mutex_, before the jog and its cap end.
    bool limit_stop_unverified_locked(int axis) const {
        return axis_move_active_locked(axis) && move_axis_cap_.stop_begun(axis);
    }

    // #4408: a stop that no check follows went out for a jog whose limit_stop_unverified_locked() was true. The mount
    // can ignore this one too. Under mutex_.
    void owe_second_limit_stop_locked() const {
        if (!relink_stop_.stop_unanswered()) relink_stop_.owe(clock_.now());
    }

    // #3904: a MoveAxis has no end of its own, so a Disconnect (and the destructor, through it) stops it before the
    // close, with the per-axis stops: a GOTO runs on. After a failed write nothing more is sent, so a stalled link
    // costs one write timeout. A stop that failed, or one sent to a mount whose poll is failing (the commands are
    // blind), is owed by the next Connect. So is the stop of a cap that is not verified: the mount ignored one (#4029).
    void stop_jogs_before_close_locked() {
        if (!axis_move_active_primary_ && !axis_move_active_secondary_) return;
        std::string error = polled_.fault();
        try {
            for (int axis = 0; axis < 2; ++axis) {
                if (axis_move_active_locked(axis)) wire().send_command_blind(axis == 0 ? ":qR#" : ":qD#");
            }
        } catch (const std::exception& e) {
            error = e.what();
        }
        for (int axis = 0; axis < 2; ++axis) {
            if (limit_stop_unverified_locked(axis)) relink_stop_.owe();
        }
        if (error.empty()) return;
        ALPACA_LOG_WARN("iOptron", "Disconnect: stopping MoveAxis failed: " + error);
        relink_stop_.owe();
    }

    void invalidate_slew_error_locked() {
        last_slew_error_.clear();
        settle_.clear();
    }

    void supersede_slew_dispatch_locked() {
        // Clear an unsent GOTO's state before a stale worker finds its claim lost (the caller claimed or cancelled
        // first), preventing a ghost slew/trim after newer motion.
        // The slew window is left to the caller: every initiator but MoveAxis arms its own, and MoveAxis clears it.
        invalidate_slew_error_locked();
        end_fast_cache_grace_locked();
        slew_in_progress_ = false;
        equatorial_slew_ = false;
        alt_az_correction_.reset();
        tracking_write_in_slew_.reset();
        reset_landing_sample_locked();
        note_unlanded_zero_search_locked();
        driver_motion_ = DriverMotion::None;
    }

    // Issue #2562: the post-connect grace serves the connect's reads to the getter burst after Connect. A motion the
    // driver starts (every initiator supersedes, and AbortSlew) ends it: the site caches then follow the mount on their
    // TTLs. (The frame has no grace: the poll keeps it at most one tick old.)
    void end_fast_cache_grace_locked() const { fast_cache_until_ = std::chrono::steady_clock::time_point{}; }

    void clear_slew_hold_locked() const { slew_hold_.clear(); }

    // Arms the Slewing window and, for as long, the pre-motion guard (stopped_counts_from_). The two then end apart: a
    // status that shows motion ends the guard, a landing, a stop or a MoveAxis ends the window.
    void arm_slew_hold_locked(std::chrono::milliseconds hold) const {
        const auto now = clock_.now();
        slew_hold_.arm(now, hold);
        stopped_counts_from_ = now + hold;
    }

    // Decision 0022 rule 2: arms the slew window and the guard for `hold` before `send` puts the command on the wire. A
    // send that throws takes its window and guard back (the ones before are restored), so a command that failed leaves
    // Slewing as it was.
    template <typename Send>
    void send_with_slew_hold_locked(std::chrono::milliseconds hold, Send&& send) const {
        const util::HoldWindow before = slew_hold_;
        const auto counts_from_before = stopped_counts_from_;
        arm_slew_hold_locked(hold);
        try {
            send();
        } catch (...) {
            slew_hold_ = before;
            stopped_counts_from_ = counts_from_before;
            throw;
        }
    }

    // Decision 0022 rule 2: a connect and a disconnect start with no window open.
    void clear_hold_windows_locked() const {
        clear_slew_hold_locked();
        clear_pulse_windows_locked();
        settle_.clear();
        untrack_after_slew_ = false;  // nor with a slew's :ST0# owed
        forget_motion_tracking_locked();
    }

    // Every pulse window: IsPulseGuiding's, and the position holds and predictions of PulseGuide.
    void clear_pulse_windows_locked() const {
        pulse_guide_hold_.store(util::HoldWindow{}, std::memory_order_release);
        for (auto& window : pulse_position_hold_) window.clear();
        for (auto& window : pulse_position_correction_) window.clear();
    }

    // `async_ctx` is the slew slot's context when the GOTO runs on its body: a rejection is then recorded in
    // last_slew_error_ and logged instead of thrown. Null: the synchronous initiators, which throw.
    // Issue #2395: a :MS1# the mount refuses is an error, never re-sent as the counterweight-up :MS2#: the firmware
    // is the only layer that knows the mount's limits. Issue #2396: a :MS1# with no reply or an unknown one is
    // accepted only when a status read right after it shows the mount slewing, and the read before it did not;
    // otherwise the mount is sent a stop (a GOTO that did arrive is stopped) and the slew fails. `correction`: the
    // second GOTO of an Alt/Az slew (#4016), which keeps the slew's deadline.
    void dispatch_slew_command_locked(double ra, double dec, util::OperationContext* async_ctx, const char* label,
                                      bool correction = false) const {
        const Wire protocol = wire();
        GotoReply reply = GotoReply::Refused;
        bool moving_before = true;
        bool goto_attempted = false;
        try {
            if (!correction) refresh_goto_deadline_locked(ra, dec, async_ctx != nullptr);
            moving_before = mount_moving_before_goto_locked();
            protocol.set_target_ra(ra);
            protocol.set_target_dec(dec);
            // Decision 0022 rule 2: re-armed before the :MS1# goes out, so the window runs from the GOTO itself
            // and not from an initiator whose body waited for mutex_.
            arm_slew_hold_locked(kSlewStartGrace);
            goto_seen_stopped_ = false;     // a stop seen while the body waited predates this GOTO
            reset_landing_sample_locked();  // #3449: and so does a sample taken meanwhile
            goto_attempted = true;
            reply = protocol.slew_to_ra_dec();
        } catch (...) {
            // An unplug can lose the reply after firmware accepted :MS1#. A target write by itself
            // cannot move the mount. Keep the distinction after the body clears its slew flags.
            relink_stop_.note_link_lost(goto_attempted && link_lost());
            slew_in_progress_ = false;
            clear_slew_hold_locked();
            reset_landing_sample_locked();
            throw;
        }
        std::string failure;
        if (reply == GotoReply::Refused) {
            failure = std::string(label) + " failed: mount rejected the target";
        } else if (reply != GotoReply::Accepted) {
            bool stop_sent = false;
            bool confirmed = false;
            try {
                confirmed = unanswered_goto_confirmed_locked(moving_before, stop_sent);
            } catch (...) {
                // The command got as far as its reply. If confirming or stopping it lost the link,
                // the next Connect must send its stop before it queries the mount.
                relink_stop_.note_link_lost(link_lost());
                slew_in_progress_ = false;
                clear_slew_hold_locked();
                reset_landing_sample_locked();
                throw;
            }
            if (!confirmed) {
                // An Alt/Az GOTO that did reach the mount may have landed before the stop, and tracks then.
                if (!tracking_write_in_slew_.value_or(equatorial_slew_)) {
                    untrack_after_slew_ = true;
                    tracking_after_motion_ = false;
                }
                failure = std::string(label) + " failed: the mount gave " +
                          (reply == GotoReply::NoReply ? "no reply" : "an unknown reply") +
                          " to the GOTO (:MS1#) and its status does not confirm the slew; " +
                          (stop_sent ? "the mount was sent a stop" : "the stop could not be sent");
            }
        }
        if (!failure.empty()) {
            slew_in_progress_ = false;
            clear_slew_hold_locked();
            reset_landing_sample_locked();
            if (async_ctx != nullptr) {
                // open-astro#575: a reap by a newer initiator is not a failure -- that
                // initiator already owns clearing/replacing last_slew_error_.
                // AbortSlew cancels and joins the slot (open-astro#768), so none can
                // record a failure after the abort cleared the error.
                if (async_ctx->stop_reason() == util::StopReason::None) {
                    last_slew_error_ = failure;
                }
                // Decision 0007 rule 9: a refusal answers the client's own target, so it is INFO; a missing or
                // unknown reply comes from the link and stays WARN.
                if (reply == GotoReply::Refused) {
                    ALPACA_LOG_INFO("iOptron", failure);
                } else {
                    ALPACA_LOG_WARN("iOptron", failure);
                }
                return;
            }
            if (reply == GotoReply::Refused) {
                throw AlpacaException("Slew rejected by mount - target may violate altitude limits");
            }
            throw AlpacaException(failure);
        }
        // The mount took the GOTO, so its landing replaces the last one's: an equatorial GOTO ends with Tracking on and
        // an Alt/Az one with Tracking off, unless the client wrote Tracking since the slew was started.
        relink_stop_.stop_sent();  // #4029: a stop from before it is not for this GOTO
        tracking_after_motion_ = tracking_write_in_slew_.value_or(equatorial_slew_);
        untrack_after_slew_ = !tracking_after_motion_;
        tracking_restore_ = TrackingRestore::AbortOnly;
    }

    // The hand controller can lower the maximum slewing speed while the driver is connected, and a deadline from the
    // speed read at connect would then stop a healthy GOTO. So every GOTO reads :GSR# again before its :MS1#, here and
    // not in the initiator, so an async one still returns at once. The deadline only grows: the motion bound watchdog
    // may already wait for the one the initiator armed, and a raised speed shortens the next GOTO's. A failed read
    // gives this GOTO the 300 s cap and keeps the last speed, so the next GOTO reads again. A mount whose :GSR# was not
    // read at connect is not asked (it has the cap, and each GOTO would pay the reply timeout). A lost link throws
    // NotConnected.
    void refresh_goto_deadline_locked(double phys_ra, double phys_dec, bool async) const {
        if (!max_slew_deg_per_sec_) return;
        const std::optional<double> speed = read_max_slew_speed_locked(/*on_connect=*/false);
        throw_if_link_lost();
        if (speed) max_slew_deg_per_sec_ = speed;
        const std::chrono::nanoseconds budget =
            speed ? goto_time_budget_locked(phys_ra, phys_dec) : std::chrono::nanoseconds(util::kMaxSlewDuration);
        if (budget <= slew_budget_) return;
        if (async) {  // armed by arm_slew_bound_locked(); a synchronous caller copies slew_budget_ after the dispatch
            slew_bound_deadline_ += budget - slew_budget_;
            slew_bound_budget_ = budget;
        }
        slew_budget_ = budget;
    }

    // Issue #2396: the status read before the :MS1#. Motion already running that reads 2 (a GOTO, a Park, or a pulse
    // on firmware that reports one as slewing, open-astro#843) or 4 (a meridian flip) would make the read after an
    // unanswered :MS1# look like confirmation, so it is recorded here. A pulse that reads 3 (the HAE29C, #2186)
    // confirms nothing either way. A failed read counts as moving: it confirms nothing, so an unanswered GOTO after
    // it is stopped. Its line is INFO: a client can repeat the GOTO (decision 0007 rule 9, #3806), and a GOTO it left
    // unconfirmed says so itself. A lost link throws NotConnected.
    bool mount_moving_before_goto_locked() const {
        try {
            const MountStatus status = wire().get_status();
            return reports_motion(status);
        } catch (const std::exception& e) {
            throw_if_link_lost();
            ALPACA_LOG_INFO("iOptron", std::string("Status read before a GOTO failed, so a GOTO without a clear :MS1# "
                                                   "reply will not be confirmed and the mount will be sent a stop: ") +
                                           e.what());
            return true;
        }
    }

    // Issue #2396: a :MS1# that got no reply, or an unknown one, may still have reached the mount. One status read
    // decides: slewing (2) or a meridian flip (4) is a GOTO the mount runs, unless the mount was already moving
    // before the :MS1# (@p moving_before), when the 2 or 4 may be that older motion. Anything else, a failed read
    // included, is not acceptance, and the mount is sent :Q#, so a GOTO that arrives or starts late is stopped,
    // and so is the older motion. A lost link throws NotConnected.
    bool unanswered_goto_confirmed_locked(bool moving_before, bool& stop_sent) const {
        const Wire protocol = wire();
        try {
            const MountStatus status = protocol.get_status();
            if (moving_before && reports_motion(status)) {
                ALPACA_LOG_WARN("iOptron", "GOTO with no clear :MS1# reply not confirmed: the mount reports status " +
                                               std::to_string(status.system_status) +
                                               ", but it was already moving before the GOTO");
            } else if (reports_motion(status)) {
                ALPACA_LOG_WARN("iOptron", "GOTO with no clear :MS1# reply confirmed: the mount reports status " +
                                               std::to_string(status.system_status));
                return true;
            }
        } catch (const std::exception& e) {
            throw_if_link_lost();
            ALPACA_LOG_WARN("iOptron", std::string("Status read after an unanswered :MS1# failed: ") + e.what());
        }
        try {
            protocol.stop_slewing();
            stop_sent = true;
        } catch (const std::exception& e) {
            throw_if_link_lost();
            ALPACA_LOG_WARN("iOptron", std::string("Stop after an unanswered :MS1# failed: ") + e.what());
        }
        return false;
    }

    // Issue #2396: a synchronous GOTO that fails after its dispatch (the 300 s bound, a far miss, failed position
    // reads) ends the slew state, hold included, and sends :Q# (best effort), as an unconfirmed GOTO does, so a
    // mount still moving is stopped. A stop that cannot be sent is logged and named in the error. @p claim is this
    // GOTO's both-axes claim: when a newer motion (another client's GOTO, a MoveAxis, Park, AbortSlew or a reconnect)
    // has taken or stopped an axis, the mount is that motion's, and neither the stop nor the state clear runs.
    // Issue #4017: the stop is checked as every other one, and once it is verified Tracking comes back as after an
    // async GOTO's deadline stop (#2762): on after an equatorial slew, off after an Alt/Az one, or as the client wrote
    // it during the slew. The poll can have ended the GOTO already (a status that read stopped too early), so this does
    // not ask slew_in_progress_. @p at_rest: the mount came to rest far from the target, maybe at a limit, and its
    // Tracking is left alone, as after an async far miss.
    [[noreturn]] void fail_synchronous_slew(std::string failure, const util::MotionClaim& claim, bool at_rest = false) {
        const StopVerifyStarter start_stop_verify_after{*this};  // NOLINT(clang-analyzer-deadcode.DeadStores): a guard
        StateLock lock(lock_gate_);
        require_own_slew_locked(claim);
        // The poll can have ended the GOTO already, so the slew's own answer comes first.
        if (!at_rest) {
            owe_tracking_after_stop_locked(
                tracking_write_in_slew_.value_or(equatorial_slew_) ? true : tracking_to_restore_after_stop_locked());
        }
        settle_.clear();
        slew_in_progress_ = false;
        clear_slew_hold_locked();
        bool stop_sent = false;
        try {
            wire().stop_slewing();
            stop_sent = true;
            failure += "; the mount was sent a stop";
            // The stop took: the frame sampled before it must not keep saying slewing (as after AbortSlew).
            polled_.write([](PolledFrame& frame) { frame.status.is_slewing = false; });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", "Stop after a failed synchronous slew failed: " + std::string(e.what()));
            failure += "; the stop could not be sent, so the mount may still be moving";
        }
        request_stop_verify_locked(stop_sent);
        throw AlpacaException(failure);
    }

    // #3921: a synchronous slew never reports success for a GOTO that something else ended.
    void require_own_slew_locked(const util::MotionClaim& claim) const {
        check_connected(/*allow_fault=*/true);
        if (owns_locked(claim)) return;
        throw AlpacaException("The slew was ended by another motion command, a stop or a new connection",
                              AlpacaError::InvalidOperation);
    }

    void wait_for_slew_completion(const char* label, const util::MotionClaim& claim, std::chrono::nanoseconds budget) {
        const auto deadline = clock_.now() + budget;
        const auto slewing = [this, &claim] {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            const bool moving = slewing_without_settle_locked();  // first: it raises a stored slew error
            if (moving) require_own_slew_locked(claim);
            return moving;
        };
        while (slewing()) {
            if (clock_.now() > deadline) {
                fail_synchronous_slew(std::string(label) + " timed out waiting for slew to complete", claim);
            }
            clock_.sleep_for(kSlewPollInterval);
        }

        // The mount may clear its slewing status well before the physical
        // slew finishes (observed on WiFi: GLS→0 while mount still moving
        // tens of degrees).  Wait for position readings to stabilize — two
        // consecutive reads within tolerance of each other — AND target
        // reached.  Uses the slew deadline, not a fixed iteration cap.
        bool has_target = false;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            has_target = target_ra_set_ && target_dec_set_;
        }
        if (has_target) {
            static constexpr double kStableThresholdArcsec = 30.0;
            static constexpr int kRequiredStableReads = 3;
            static constexpr int kSlewLandingFailedReads = 3;  // failed landing reads that fail the slew
            double prev_ra_hours = std::numeric_limits<double>::quiet_NaN();
            double prev_dec_degrees = std::numeric_limits<double>::quiet_NaN();
            int stable_count = 0;
            int failed_reads = 0;
            bool landed = false;

            while (clock_.now() < deadline) {
                std::optional<bool> target_reached;
                double cur_ra = 0, cur_dec = 0;
                double target_ra = 0, target_dec = 0;
                {
                    StateLock lock(lock_gate_);
                    require_own_slew_locked(claim);
                    target_reached = slew_target_reached_locked(cur_ra, cur_dec);
                    target_ra = slew_target_ra_hours_;
                    target_dec = slew_target_dec_degrees_;
                }

                if (target_reached.value_or(false)) {
                    landed = true;
                    break;
                }

                // Issue #2396: a failed position read is no sample, so it can neither count as stable nor land the
                // slew on the position from before it.
                if (!target_reached.has_value()) {
                    if (++failed_reads >= kSlewLandingFailedReads) {
                        fail_synchronous_slew(
                            std::string(label) + " failed: the mount position could not be read to confirm the landing",
                            claim);
                    }
                    prev_ra_hours = std::numeric_limits<double>::quiet_NaN();
                    stable_count = 0;
                    clock_.sleep_for(kSlewPollInterval);
                    continue;
                }
                failed_reads = 0;

                if (!std::isnan(prev_ra_hours)) {
                    double ra_delta = std::abs(util::shortest_ra_delta_hours(cur_ra, prev_ra_hours)) * 15.0 * 3600.0;
                    double dec_delta = std::abs(cur_dec - prev_dec_degrees) * 3600.0;
                    if (ra_delta < kStableThresholdArcsec && dec_delta < kStableThresholdArcsec) {
                        ++stable_count;
                    } else {
                        stable_count = 0;
                    }
                }
                prev_ra_hours = cur_ra;
                prev_dec_degrees = cur_dec;

                if (stable_count >= kRequiredStableReads) {
                    // Issue #2396 landing gate: a mount that stopped far from the target did not land. The
                    // miss is the distance on the sky, so a GOTO near the pole, where RA is loosely defined, is
                    // not failed for it.
                    const double miss_arcsec = util::landing_miss_arcsec({cur_ra, cur_dec}, {target_ra, target_dec});
                    if (miss_arcsec > util::kLandingFarMissArcsec) {
                        fail_synchronous_slew(std::string(label) + " failed: the mount stopped " +
                                                  std::to_string(std::lround(miss_arcsec)) + " arcsec from the target",
                                              claim, /*at_rest=*/true);
                    }
                    ALPACA_LOG_INFO("iOptron", std::string(label) +
                                    ": position stabilized but target not reached");
                    landed = true;
                    break;
                }

                clock_.sleep_for(kSlewPollInterval);
            }
            if (!landed) {
                fail_synchronous_slew(std::string(label) + " timed out waiting for the mount to land on the target",
                                      claim);
            }
        }

        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            require_own_slew_locked(claim);  // a newer motion owns slew_in_progress_ and the settle time
            slew_in_progress_ = false;
            settle_.landed(clock_.now());
        }
        // A disconnect or another command that takes the mount fails the slew during the settle time too (#3921).
        const auto settling = [this, &claim] {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            check_connected();
            require_own_slew_locked(claim);
            return settle_.active(clock_.now());
        };
        while (settling()) {
            clock_.sleep_for(kSlewPollInterval);
        }
    }

    // Takes a status the mount reported at `sampled_at` and runs what a fresh status settles: the wedged-park
    // finalizer (which may replace `status` by a re-read), the zero search's stop and motion note, and the end of a
    // driver-started Park or FindHome. Run by the poll on its tick's own sample and by a control-path read
    // (read_status_direct_locked()); the caller puts `status` in the frame.
    void ingest_status_locked(MountStatus& status, std::chrono::steady_clock::time_point sampled_at) const {
        const auto now = sampled_at;
        finalize_wedged_park_locked(status);
        stop_overdue_zero_search_locked(status, now);
        note_zero_search_motion_locked(status);
        if (!status.is_at_home) {
            home_search_unconfirmed_ = false;  // the mount left the 7 a failed search stopped at
        }
        // Decision 0022 rules 2 and 3 (#3328, #3898): the mount ends the motion, never the Slewing window. A stopped
        // status counts once a status showed the mount moving, or from stopped_counts_from_ on: before that it may be
        // the firmware's old one. This is the only place that decides it.
        const bool moving = reports_motion(status);
        if (moving) {
            stopped_counts_from_ = {};
            arrival_deadline_.reset();
        }
        const bool stopped = !moving && now >= stopped_counts_from_;
        // A driver-started motion ends on the first stopped status that counts; a :MH# FindHome also on any status 7,
        // since find_home() sends nothing to a mount that reads 7 already. A zero search (issue #2420) ends only on a
        // status 7 after a status 2 showed it moving: the false zero it starts from reads 7 too, so a 7 the mount never
        // left is not a landing. A Park or a :MH# FindHome that stops with no 6 or 7 waits for that status first, and
        // then fails (arrival_owed_locked(), #3907). With no driver_motion_, a stopped status that counts closes the
        // window of a GOTO, whose landing advance_motion_locked() completes. Runs after the finalizer, which may have
        // re-read the status.
        const bool landed = driver_motion_ == DriverMotion::HomeSearch
                                ? status.is_at_home && home_search_seen_moving_
                                : stopped || (driver_motion_ == DriverMotion::Home && status.is_at_home);
        if (landed && !arrival_owed_locked(status, now)) {
            driver_motion_ = DriverMotion::None;
            clear_slew_hold_locked();
        }
        // Issue #2063: the GOTO has ended for the PulseGuide mask and MoveAxis even if no client reads Slewing.
        // slew_in_progress_ stays for the poll's advance_motion_locked(), which still runs the settle trim and clears
        // it.
        if (stopped) {
            goto_seen_stopped_ = true;
            // While the driver follows the GOTO a stopped status can be too early: advance_motion_locked() ends it. The
            // restore of a stop check that ended without it ends here: the mount can stay at rest for hours, at a limit
            // too, and no later command may change its Tracking then.
            if (!slew_in_progress_ &&
                (tracking_restore_ == TrackingRestore::AbortOnly ||
                 (tracking_restore_ == TrackingRestore::StopCheck && !stop_check_runs_locked()))) {
                tracking_restore_ = TrackingRestore::None;
            }
        }
        // With no motion that decides it, Tracking is what the mount reports. A status that shows motion can hide it
        // (a pulse reads 2 on some firmware, #843), so then the last value stays.
        if (tracking_restore_ == TrackingRestore::None && driver_motion_ == DriverMotion::None &&
            (!moving || status.is_tracking)) {
            take_tracking_at_rest_locked(status);
        }
    }

    // A Park or a :MH# FindHome that stopped, asked at each such status (#3907). True while the mount may still report
    // the arrival (6 parked, 7 home): for util::kArrivalStatusGrace from the first stopped status. Past it the motion
    // stopped short, and Slewing raises that until the next command. A MoveAxis since then has taken an axis from the
    // motion, so where that motion ends says nothing.
    bool arrival_owed_locked(const MountStatus& status, std::chrono::steady_clock::time_point now) const {
        const bool park = driver_motion_ == DriverMotion::Park;
        if (!park && driver_motion_ != DriverMotion::Home) return false;
        if ((park ? status.is_parked : status.is_at_home) || !owns_locked(slew_claim_)) return false;
        if (!arrival_deadline_) arrival_deadline_ = now + util::kArrivalStatusGrace;
        if (now < *arrival_deadline_) return true;
        last_slew_error_ = park ? "Park failed: the mount stopped and does not report that it is parked"
                                : "FindHome failed: the mount stopped and does not report that it is at home";
        ALPACA_LOG_INFO("iOptron", last_slew_error_);  // a client-visible failure (decision 0007 rule 9)
        return false;
    }

    // Issue #2420: bound a zero sensor search. Past kZeroSearchTimeout with no status 7 the mount is stopped (:Q#,
    // best-effort like the park finalizer) and the failure is kept for Slewing until AbortSlew or a new initiator
    // (the failed-async-body rule). Runs before the landing clause, so a search that lands this read is not stopped.
    // Issue #2432: the watchdog slot (run_zero_search_watchdog()) reads the status at the bound, so this runs then
    // whether or not the poll is running; the poll's own tick past the bound that gets here first stops it the same
    // way.
    void stop_overdue_zero_search_locked(const MountStatus& status, std::chrono::steady_clock::time_point now) const {
        if (driver_motion_ != DriverMotion::HomeSearch || (status.is_at_home && home_search_seen_moving_) ||
            now < home_search_deadline_) {
            return;
        }
        stop_zero_search_locked("FindHome: the zero sensor search did not reach the zero position within " +
                                std::to_string(kZeroSearchTimeout.count()) + " s");
    }

    // Every fresh status during a zero search: a status 2 means the search started (it reads 2 until it lands on 7).
    void note_zero_search_motion_locked(const MountStatus& status) const {
        if (driver_motion_ == DriverMotion::HomeSearch && status.is_slewing) {
            home_search_seen_moving_ = true;
        }
    }

    // A zero search the mount never started. A running search reads status 2 until it lands on 7 (HAE29C traces over
    // USB and Wi-Fi, 2026-11-20). In one Wi-Fi ConformU run the mount ignored :MSH# and read 0 for the whole
    // kZeroSearchTimeout bound. So past its start grace, a status that is neither motion nor the zero, with no motion
    // seen since :MSH#, means the search did not start: send :MSH# once more with a fresh grace, and if that one does
    // not start either, stop the search with a stored error instead of waiting out the bound. A status 7 with no
    // motion seen counts the same: the HAE29C wakes from a power loss at a false zero that reads 7, and a :MSH# it
    // ignores there must not read as home. Every search traced, from the true zero too, read 2 for at least a
    // second, and the poll reads the status every tick, so a short search is not missed for want of a client poll.
    // Called by the poll on each tick's status, under the operation lock: an initiator's own status read must not put a
    // :MSH# on the wire just before its command supersedes the search. The grace is its own deadline, not the slew
    // hold, which MoveAxis clears while the search keeps running.
    void check_zero_search_started_locked(const MountStatus& status, std::chrono::steady_clock::time_point now) const {
        if (driver_motion_ != DriverMotion::HomeSearch) {
            return;
        }
        note_zero_search_motion_locked(status);
        if (home_search_seen_moving_ || status.is_slewing || now < home_search_start_until_) {
            return;
        }
        if (home_search_resent_) {
            stop_zero_search_locked("FindHome: the zero sensor search did not start (the mount stayed at status " +
                                    std::to_string(status.system_status) + " after :MSH# was sent twice)");
            return;
        }
        home_search_resent_ = true;
        ALPACA_LOG_WARN("iOptron", "FindHome: the zero sensor search did not start (status " +
                                       std::to_string(status.system_status) + "); sending :MSH# again");
        try {
            send_with_slew_hold_locked(kSlewStartGrace, [&] { wire().find_home(); });
        } catch (const std::exception& e) {
            throw_if_link_lost();  // a pulled cable is NotConnected
            stop_zero_search_locked(
                std::string("FindHome: the zero sensor search did not start, and sending :MSH# again failed: ") +
                e.what());
            return;
        }
        home_search_start_until_ = clock_.now() + kZeroSearchStartGrace;  // from the send, as find_home()
    }

    // A zero search that ends before it showed motion (AbortSlew, a superseding command, a connect or disconnect):
    // the 7 the mount may still read is the false zero it started from, so AtHome must not take it for home.
    void note_unlanded_zero_search_locked() const {
        if (driver_motion_ == DriverMotion::HomeSearch && !home_search_seen_moving_) {
            home_search_unconfirmed_ = true;
        }
    }

    // Ends the zero search the driver started: sends :Q# and keeps `failure` for Slewing (issue #2420, #2432).
    void stop_zero_search_locked(const std::string& failure) const {
        driver_motion_ = DriverMotion::None;
        // The search did not land: the 7 the mount may still read is the false zero it started from, not home.
        home_search_unconfirmed_ = true;
        clear_slew_hold_locked();
        // Stored before the stop goes out: the exchange gives up mutex_, and a reader in that gap must not take
        // the stale status for a finished search.
        last_slew_error_ = failure + "; the mount was stopped";
        try {
            wire().stop_slewing();
        } catch (const std::exception& e) {
            throw_if_link_lost();  // a pulled cable is NotConnected
            last_slew_error_ = failure + ", and stopping the mount failed: " + e.what();
        }
        ALPACA_LOG_WARN("iOptron", last_slew_error_);
    }

    // Issue #2432: the zero search's bound on its own slot. Call with no driver lock held (decision 0006 rule 4). The
    // body follows whichever search is current when it wakes, so two FindHome calls that start it in either order
    // leave the newer search bounded. A start the slot refuses fails closed: the search is stopped and FindHome
    // throws, so no zero search runs without its bound.
    void start_zero_search_watchdog() {
        try {
            zero_search_watchdog_.start([this](util::OperationContext& ctx) {
                try {
                    run_zero_search_watchdog(ctx);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("iOptron", std::string("Zero search watchdog failed: ") + e.what());
                    throw;
                }
            });
        } catch (const std::exception& e) {
            std::string failure = std::string("FindHome: the zero search watchdog could not start: ") + e.what();
            StateLock lock(lock_gate_);
            if (connected_ && driver_motion_ == DriverMotion::HomeSearch) {
                stop_zero_search_locked(failure);
                failure = last_slew_error_;
            }
            throw AlpacaException(failure, AlpacaError::DriverException);
        }
    }

    // Waits on the task clock for the current search's bound, then reads the status under the operation lock: a status
    // 7 after motion lands the search there (read_status_direct_locked()), anything else stops it with the stored
    // failure. A status read that fails at the bound stops it too (fail closed); a lost link ends the body, since the
    // loss already ends the session. The poll reads the status every tick and runs the start check, so this slot only
    // bounds the search. Ends at once when no search runs, the driver is disconnected or the slot stops it.
    void run_zero_search_watchdog(util::OperationContext& ctx) {
        while (true) {
            std::chrono::steady_clock::duration remaining{};
            {
                StateLock lock(lock_gate_);
                if (!connected_ || ctx.stop_reason() != util::StopReason::None ||
                    driver_motion_ != DriverMotion::HomeSearch) {
                    return;
                }
                const auto now = clock_.now();
                if (now >= home_search_deadline_) {
                    try {
                        read_status_direct_locked();
                    } catch (const std::exception& e) {
                        if (link_lost()) return;
                        if (driver_motion_ == DriverMotion::HomeSearch) {
                            const std::string read_failure = e.what();
                            stop_zero_search_locked("FindHome: no zero sensor search status could be read at its " +
                                                    std::to_string(kZeroSearchTimeout.count()) + " s bound (" +
                                                    read_failure + ")");
                        }
                    }
                    return;
                }
                remaining = home_search_deadline_ - now;
            }
            if (!ctx.wait_for(remaining)) return;
        }
    }

    // Cancel and join the zero search watchdog. Without mutex_ held; under transition_mutex_ (set_connected()) or in
    // the destructor, which serializes its reapers. The body never takes transition_mutex_.
    void stop_zero_search_watchdog() { zero_search_watchdog_.cancel_all_and_join(); }

    // Issue #2396 (AB-8): (re)starts the motion bound watchdog. Call with no driver lock held (decision 0006
    // rule 4), after the async GOTO, the Park (#2824) or the :MH# FindHome (#2823) published its deadline. The start
    // supersedes a body already waiting, so a body that saw no motion and is on its way out can never leave the new
    // motion unbounded. A start the slot refuses is logged and leaves the router's client-silence watchdog as the
    // bound. The MoveAxis cap is not here: it is util::MoveAxisCap (move_axis_cap_).
    void start_motion_bound_watchdog() {
        seams_.motion_bound_watchdog_before_start();
        try {
            motion_bound_watchdog_.start([this](util::OperationContext& ctx) {
                run_motion_bound_watchdog(ctx);
                start_pending_stop_verify();  // the cap stop it sent asks for a check, started with no lock held
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", std::string("Motion bound watchdog could not start: ") + e.what());
        }
    }

    // Waits on the task clock for the deadline of the async GOTO, the Park (#2824, util::park_time_budget()) or the
    // :MH# FindHome (#2823, util::kMaxHomeSearchDuration). A motion of the bounded claim is checked at its deadline: a
    // status that still reads slewing or a meridian flip, or one that cannot be read, stops it with :Q# and a stored
    // error that Slewing raises; a mount that reads stopped is left for the Slewing read (or the poll's status, for a
    // Park or a FindHome) to end. Ends when no bounded motion runs, on a disconnect or when the slot stops it.
    void run_motion_bound_watchdog(util::OperationContext& ctx) {
        while (true) {
            std::chrono::steady_clock::duration remaining{};
            {
                StateLock lock(lock_gate_);
                // A lost link is the relink stop's (relink_stop_, taken from the motion flags by the next
                // Connect or Disconnect): send nothing and leave the flags for it.
                if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None) return;
                // #2824: a Park the driver started is bounded the same way, by util::park_time_budget(); #2823: a
                // :MH# go-to-home by util::kMaxHomeSearchDuration.
                const bool park = driver_motion_ == DriverMotion::Park;
                const bool home = driver_motion_ == DriverMotion::Home;
                const bool slew_bounded = (slew_in_progress_ || park || home) && slew_bound_claim_.has_value() &&
                                          owns_locked(*slew_bound_claim_);
                if (!slew_bounded) return;
                const auto now = clock_.now();
                if (now >= slew_bound_deadline_) {
                    const std::string what = park ? "park" : home ? "FindHome" : "slew";
                    const auto seconds =
                        park   ? std::chrono::duration_cast<std::chrono::seconds>(util::park_time_budget()).count()
                        : home ? util::kMaxHomeSearchDuration.count()
                               : slew_budget_seconds();
                    try {
                        if (reports_motion(read_status_direct_locked())) {
                            stop_bounded_motion_locked("The " + what + " did not end within " +
                                                       std::to_string(seconds) + " s");
                            return;
                        }
                    } catch (const std::exception& e) {
                        if (link_lost()) return;
                        stop_bounded_motion_locked("The " + what + " status could not be read at its " +
                                                   std::to_string(seconds) + " s bound (" + e.what() + ")");
                        return;
                    }
                    slew_bound_claim_.reset();  // checked once: the Slewing read lands it
                    return;
                }
                remaining = slew_bound_deadline_ - now;
            }
            if (!ctx.wait_for(remaining)) return;
        }
    }

    // Ends the bounded motion: the error is stored before the stop goes out (the exchange gives up mutex_, and a
    // reader in that gap must not take the motion for finished), then :Q#. The motion flags are cleared only after
    // the stop was sent or failed on a live link: a stop the link loss refused leaves them, so the next Connect or
    // Disconnect records the relink stop (relink_stop_) from them. Returns false for that case (link lost).
    // A bound that ends the motion is a client-visible failure (INFO, decision 0007 rule 9); a stop that could not
    // be sent is WARN.
    bool stop_bounded_motion_locked(const std::string& failure) const {
        last_slew_error_ = failure + "; the mount was stopped";
        bool stop_failed = false;
        try {
            wire().stop_slewing();
        } catch (const std::exception& e) {
            if (link_lost()) {
                last_slew_error_ = failure + "; the link was lost before the stop could be confirmed";
                ALPACA_LOG_WARN("iOptron", last_slew_error_);
                return false;
            }
            last_slew_error_ = failure + ", and stopping the mount failed: " + e.what();
            stop_failed = true;
        }
        // Issue #2762: Tracking comes back as AbortSlew leaves it (#2000), once the stop check has verified the stop.
        owe_tracking_after_stop_locked(tracking_to_restore_after_stop_locked());
        slew_in_progress_ = false;
        equatorial_slew_ = false;
        clear_jogs_locked();
        move_axis_cap_.cancel_all();
        driver_motion_ = DriverMotion::None;
        slew_bound_claim_.reset();
        clear_slew_hold_locked();
        if (stop_failed) {
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
        } else {
            ALPACA_LOG_INFO("iOptron", last_slew_error_);
        }
        request_stop_verify_locked(/*stop_went_out=*/!stop_failed);
        return true;
    }

    // Issue #2000, #2762, #4032: the Tracking that a stop restores, read before the motion flags are cleared: on after
    // a slew that the client or its kind turns Tracking on for, also before its :MS1#, else what the motion that the
    // mount runs leaves. Nothing with no such motion (Park, FindHome, idle). It never asks the status, which reads
    // untracked for a whole GOTO. Nothing for a jog that ended without its restore, once the mount is at rest: only the
    // next MoveAxis sends that. The :ST0# a slew owes (untrack_after_slew_) is AbortSlew's own.
    std::optional<bool> tracking_to_restore_after_stop_locked() const {
        if (slew_in_progress_ && tracking_write_in_slew_.value_or(equatorial_slew_)) return true;
        const bool jogs = axis_move_active_primary_ || axis_move_active_secondary_;
        if (tracking_restore_ == TrackingRestore::None ||
            (tracking_restore_ == TrackingRestore::Jog && !jogs && !reports_motion(held_frame_locked().status))) {
            return std::nullopt;
        }
        return tracking_after_motion_;
    }

    // A stop went out: its Tracking is owed until a tracking command took it, whichever stop sends that. With nothing
    // to restore, an older restore ends too.
    void owe_tracking_after_stop_locked(std::optional<bool> tracking) const {
        tracking_after_motion_ = tracking.value_or(tracking_after_motion_);
        tracking_restore_ = tracking ? TrackingRestore::StopCheck : TrackingRestore::None;
    }

    // Issue #2760: a stop that went out (AbortSlew's, the 300 s bound's) is not a stopped mount, so the stop check
    // follows it. Under mutex_ this only notes the request; the caller starts the check with no driver lock held
    // (start_pending_stop_verify(), decision 0006 rule 4). The check observes both axes as they stand now
    // (util::MotionOwner::observe()): a newer claim (a GOTO, Park, FindHome, MoveAxis) or a stop (AbortSlew,
    // MoveAxis(axis, 0), a disconnect) ends it. The MoveAxis cap verifies its own stop (move_axis_cap_hooks()).
    // `stop_went_out` false (a bound's stop that failed): the check verifies nothing before its resend went out
    // (#3905).
    void request_stop_verify_locked(bool stop_went_out = true) const {
        stop_verify_went_out_ = stop_went_out;
        stop_verify_claim_ = motion_owner_.observe(util::MotionOwner::kBothAxes);
        unverified_stop_ = stop_verify_claim_;
        stop_check_failed_ = false;
        stop_verify_pending_.store(true);
    }

    // #4029: the mount took a Park or FindHome, or may have taken it: a stop from before that is not for it.
    void end_owed_stop_locked() {
        relink_stop_.stop_sent();
        unverified_stop_.reset();
    }
    bool stop_unverified_locked() const {
        return unverified_stop_ && motion_owner_.stop_reason(*unverified_stop_) == util::StopReason::None;
    }

    // The check of that stop runs or is about to start: it has not ended with an error, and nothing superseded it.
    bool stop_check_runs_locked() const { return stop_unverified_locked() && !stop_check_failed_; }

    // A sent stop still needs verification. Keep a start failure for Slewing while the original motion claim owns
    // the axes, including a deadline's existing error if the verifier was checking a deadline stop.
    void note_stop_verify_start_failure(const util::MotionClaim& claim, const char* reason) const {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (connected_ && !link_lost() && motion_owner_.stop_reason(claim) == util::StopReason::None) {
            if (!last_slew_error_.empty()) last_slew_error_ += "; ";
            stop_check_failed_ = true;
            last_slew_error_ += "The stop could not be verified: ";
            last_slew_error_ += reason;
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
        }
    }

    void start_pending_stop_verify() const noexcept {
        // Held across the pending-flag read and stop_verify_.start() so a newer stop's start cannot run first and
        // then be replaced by this older one (issue #4057).
        const std::lock_guard<std::mutex> start_lock(stop_verify_start_mutex_);
        if (!stop_verify_pending_.load()) return;
        util::MotionClaim claim;
        bool stop_went_out = true;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (!stop_verify_pending_.exchange(false) || !connected_) return;
            claim = stop_verify_claim_;
            stop_went_out = stop_verify_went_out_;
        }
        try {
            // Waits for the join of an AbortSlew or a disconnect, which would refuse this start (issue #4310).
            const std::lock_guard<std::mutex> reap_lock(stop_verify_reap_mutex_);
            stop_verify_.start([this, claim, stop_went_out](util::OperationContext& ctx) {
                run_stop_verify(ctx, claim, stop_went_out);
            });
        } catch (const std::exception& e) {
            note_stop_verify_start_failure(claim, e.what());
        } catch (...) {
            note_stop_verify_start_failure(claim, "unknown exception");
        }
    }

    // Starts the pending stop check when a scope that held the driver locks has ended.
    struct StopVerifyStarter {
        const iOptronTelescopeDriver& driver;
        ~StopVerifyStarter() { driver.start_pending_stop_verify(); }
    };

    // A motion initiator waiting for the operation lock (6.0 rig check, 2026-12-05): the stop check holds a resend
    // due while one waits (StopVerifyHooks::resend_deferred), because an initiator supersedes the check only once it
    // holds the lock. Without it a FindHome sent 0.8 s after AbortSlew waited out the resend's :Q#, :qR# and :qD#
    // (1.84 s on USB, past ConformU's 1 s target). release() ends the wait once the lock is held; the destructor ends
    // it on a throw.
    class InitiatorWaiting {
    public:
        explicit InitiatorWaiting(const iOptronTelescopeDriver& driver) : count_(driver.motion_initiators_waiting_) {
            count_.fetch_add(1);
        }
        InitiatorWaiting(const InitiatorWaiting&) = delete;
        InitiatorWaiting& operator=(const InitiatorWaiting&) = delete;
        ~InitiatorWaiting() { release(); }
        void release() noexcept {
            if (std::exchange(waiting_, false)) count_.fetch_sub(1);
        }

    private:
        std::atomic<int>& count_;
        bool waiting_ = true;
    };

    // The operation lock for a motion initiator (GOTO, MoveAxis, FindHome, Park, Unpark), counted as waiting until
    // it is held (InitiatorWaiting).
    StateLock initiator_lock() const {
        InitiatorWaiting waiting(*this);
        return StateLock(lock_gate_);
    }

    // The body of the stop check (#2760, the shared util::run_verified_stop): the caller already sent the stop, so the
    // first send_stop is skipped (it counts as failed when that stop was not sent, util::caller_sent_first_stop()).
    // Every 250 ms the mount's status and position are read; the stop is verified when the status shows no motion and
    // two position reads 500 ms apart agree within 30 arcsec, and sent again (:Q# with :qR#/:qD#) when a 1 s round ends
    // unverified, 3 stops in all. One that never verifies leaves util::kStopNotVerifiedText for Slewing, until the next
    // command or a reconnect clears it. Every hook takes the operation lock for its own exchange only. The body ends,
    // sending nothing more, as soon as it is cancelled (a disconnect, an AbortSlew that reaps it) or a newer claim or
    // stop reached either axis.
    void run_stop_verify(util::OperationContext& ctx, const util::MotionClaim& claim, bool stop_went_out) const {
        const auto owns_locked = [&] {
            if (connected_ && !link_lost() && ctx.stop_reason() == util::StopReason::None &&
                motion_owner_.stop_reason(claim) == util::StopReason::None) {
                return true;
            }
            stop_verify_.cancel_own(ctx);  // ends this body at its next check, never a newer stop's (#4057)
            return false;
        };
        bool first_call = true;
        bool seen_moving = false;
        const auto send_stop = [&] {
            if (util::caller_sent_first_stop(first_call, stop_went_out)) return;
            StateLock lock(lock_gate_);
            if (!owns_locked()) return;
            const Wire protocol = wire();
            protocol.stop_slewing(relink_stop_.stop_owed() || seen_moving);  // #4029: a mount at rest is owed none
            protocol.send_command_blind(":qR#");
            protocol.send_command_blind(":qD#");
            // The GOTO ran on after AbortSlew's tracking command, and this :Q# can leave the mount untracked: owed
            // again.
            if (seen_moving && tracking_restore_ == TrackingRestore::AbortOnly) {
                tracking_restore_ = TrackingRestore::StopCheck;
            }
        };
        const auto read_status = [&]() -> std::optional<util::MotionStatusReading> {
            StateLock lock(lock_gate_);
            if (!owns_locked()) return std::nullopt;
            const bool moving = reports_motion(wire().get_status());
            seen_moving = seen_moving || moving;
            return util::MotionStatusReading{moving, clock_.now()};
        };
        const auto read_position = [&]() -> std::optional<util::PositionReading> {
            StateLock lock(lock_gate_);
            if (!owns_locked()) return std::nullopt;
            const Position position = wire().get_position();
            return util::PositionReading{{position.ra_hours, position.dec_degrees}, clock_.now()};
        };
        util::StopVerifyHooks hooks{std::cref(send_stop), std::cref(read_status), std::cref(read_position)};
        hooks.resend_deferred = [this] { return motion_initiators_waiting_.load() > 0; };
        try {
            if (util::run_verified_stop(ctx, clock_, hooks)) {
                ALPACA_LOG_DEBUG("iOptron", "The stop is verified");
                seams_.stop_verified();  // test seam: no driver lock held
                restore_tracking_after_stop(ctx, claim);
            }
        } catch (const AlpacaException& e) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (connected_ && motion_owner_.stop_reason(claim) == util::StopReason::None &&
                ctx.stop_reason() == util::StopReason::None) {
                stop_check_failed_ = true;
                // Behind the failure whose stop this was: Slewing reports both, the first cause first (#4146).
                last_slew_error_ += std::string(last_slew_error_.empty() ? "" : "; ") + e.what();
                ALPACA_LOG_WARN("iOptron", last_slew_error_);
            }
        }
    }

    // Issue #2762: after a verified 300 s bound stop, Tracking is set back as AbortSlew sets it (#2000), unless a
    // client wrote Tracking meanwhile (set_tracking() pays the restore). A failure joins the stored bound error that
    // Slewing raises; a lost link is the relink's to report.
    void restore_tracking_after_stop(util::OperationContext& ctx, const util::MotionClaim& claim) const {
        StateLock lock(lock_gate_);
        if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None ||
            motion_owner_.stop_reason(claim) != util::StopReason::None) {
            return;
        }
        // The check ends in the lock hold that sends its restore, so no poll finds a restore that nothing owns.
        unverified_stop_.reset();
        relink_stop_.stop_sent();
        if (tracking_restore_ != TrackingRestore::StopCheck) return;
        try {
            restore_tracking_when_axes_idle_locked();
        } catch (const std::exception& e) {
            if (link_lost()) return;
            last_slew_error_ +=
                std::string(last_slew_error_.empty() ? "" : "; ") + "Tracking could not be restored: " + e.what();
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
            return;
        }
        // The mount is stopped: the frame that serves the read-back window must not keep the GOTO's status.
        polled_.write([tracking = tracking_after_motion_](PolledFrame& frame) {
            frame.status.is_slewing = false;
            frame.status.system_status = tracking ? 1 : 0;
        });
    }

    // Cancel and join the motion bound watchdog. Without mutex_ held; under transition_mutex_ or in the destructor.
    void stop_motion_bound_watchdog() { motion_bound_watchdog_.cancel_all_and_join(); }

    // ── The MoveAxis cap (#2651, #3304) ───────────────────────────────────────────────────────────────────────────
    // util::MoveAxisCap owns the per-axis slots, the start guard and the deadline run. The driver supplies one start's
    // body: the verified stop of that axis (:qR# or :qD#), the outcome for Slewing, and the stop of a refused start. A
    // renewal supersedes the body, MoveAxis(axis, 0) and AbortSlew cancel it, and a disconnect joins it. The other
    // axis's move does not renew it.
    //
    // Issue #2770: the body also checks the jog's altitude every kJogFloorCheckInterval (the module's early stop). The
    // firmware's :GAL# limit does not apply to arrow motion (RS-232 v3.10), so a jog whose altitude falls below it gets
    // the same verified stop as the 60 s cap, with the floor's text. A jog that raises the altitude from below the
    // limit runs on, so the tube can be brought back up.
    util::MoveAxisCap::Body move_axis_cap_body(int axis) {
        return {
            .hooks = [this, axis](util::OperationContext& ctx) { return move_axis_cap_hooks(axis, ctx); },
            .outcome = [this, axis](const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) { keep_move_axis_cap_outcome(axis, ctx, outcome, text); },
            // A start the slot refuses leaves the move with no cap: MoveAxis(axis, 0)'s own stop (fail closed).
            // Unlike Body's contract, it does not check that the move still owns the axis and always reports a stop:
            // as before #3304 (and as Bisque does), a stop that lands on a newer move errs on the safe side.
            .emergency_stop =
                [this, axis] {
                    static_cast<void>(move_axis_under_lock(axis, 0.0));
                    return true;
                },
            .early_stop =
                [this, axis](util::OperationContext& ctx) {
                    seams_.jog_floor_check();
                    return jog_floor_crossed(axis, ctx);
                },
            .early_stop_interval = kJogFloorCheckInterval,
        };
    }

    // The stop text when the jog of `axis` must stop: its altitude fell below the :GAL# limit since the last counted
    // check, or it can no longer be checked (fail closed). Empty while the jog may run on. The baseline is the axis's
    // (jog_floor_), kept across renewals, so a client that renews faster than two polls cannot hide a fall. Only a
    // frame the poll sampled after the jog began counts, so motion from before the jog (a GOTO's landing the poll has
    // not read yet) is not taken for the jog's. A frame's altitude is taken at its own sample time, so a frame read
    // twice gives the same altitude and the sky turning meanwhile does not read as the jog falling.
    // A body a renewal or a stop superseded writes nothing (decision 0006 rule 6): the initiator cancels it under the
    // operation lock, so the check under this lock orders it.
    std::optional<std::string> jog_floor_crossed(int axis, util::OperationContext& ctx) const {
        StateLock lock(lock_gate_, StateLock::Mode::State);
        if (!connected_ || link_lost()) return std::nullopt;  // a disconnect or the relink stop owns the axis
        if (ctx.stop_reason() != util::StopReason::None) return std::nullopt;
        JogFloor& floor = jog_floor_[axis];
        const PolledFrame frame = held_frame_locked();
        if (frame.status_sampled_at <= floor.started) return std::nullopt;
        const std::optional<double> altitude = jog_altitude_locked(frame);
        std::optional<double>& last = floor.altitude;
        if (!altitude_limit_deg_ || !altitude) {
            return std::string(
                "MoveAxis stopped: the altitude of the move can no longer be checked against the mount's altitude "
                "limit");
        }
        // A change under kJogFloorStepDeg is rounding, not motion (the position and LST come in whole 0.01 arcsec);
        // `last` stays until a real step, so a slow jog still adds up to one.
        if (last && std::abs(*altitude - *last) < kJogFloorStepDeg) return std::nullopt;
        const bool falling = last && *altitude < *last;
        last = altitude;
        if (falling && *altitude < *altitude_limit_deg_) {
            // #2967: the first mark wins. A stop of the other (raising) jog is tracking's fall, and replacing the mark
            // would re-open the lowering direction.
            if (jog_floor_stopped_[axis] == 0) jog_floor_stopped_[axis] = floor.direction;
            return "MoveAxis stopped at the mount's altitude limit " + std::to_string(*altitude_limit_deg_) + "°";
        }
        return std::nullopt;
    }

    void clear_jogs_locked() const {
        motion_owner_.set_jogging(0, false);
        motion_owner_.set_jogging(1, false);
        axis_move_active_primary_ = false;
        axis_move_active_secondary_ = false;
    }

    bool axis_move_active_locked(int axis) const {
        return axis == 0 ? axis_move_active_primary_ : axis_move_active_secondary_;
    }

    // The hooks of one axis's verified stop. Each takes the operation lock for its own exchange and holds none between
    // them (decision 0016). :qR# and :qD# stop that axis's arrow motion only, so the stop is per axis, and the
    // verification reads that axis alone: the status is the whole mount's and so is read as stopped while the other
    // axis jogs, and the position is the axis's own coordinate (the mount is a German equatorial: RA is axis 0, Dec
    // axis 1) with the other field pinned.
    util::StopVerifyHooks move_axis_cap_hooks(int axis, util::OperationContext& ctx) {
        const auto send_stop = [this, axis, &ctx] {
            StateLock lock(lock_gate_);
            // A stop that a newer command or a disconnect cancelled sends nothing: the initiator cancels the slot while
            // it holds this lock (decision 0006 rule 6), so the check inside the lock is the order on the wire.
            if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None ||
                !axis_move_active_locked(axis)) {
                return;
            }
            wire().send_command_blind(axis == 0 ? ":qR#" : ":qD#");
        };
        const auto read_status = [this, axis]() -> std::optional<util::MotionStatusReading> {
            StateLock lock(lock_gate_);
            if (!connected_ || link_lost()) return std::nullopt;
            if (axis_move_active_locked(1 - axis)) {
                // The other axis's jog is not this axis's motion.
                return util::MotionStatusReading{false, clock_.now()};
            }
            const bool moving = reports_motion(read_status_direct_locked());
            return util::MotionStatusReading{moving, clock_.now()};
        };
        const auto read_position = [this, axis]() -> std::optional<util::PositionReading> {
            StateLock lock(lock_gate_);
            if (!connected_ || link_lost()) return std::nullopt;
            const Position position = read_position_direct_locked();
            const util::MountPosition axis_position{axis == 0 ? position.ra_hours : 0.0,
                                                    axis == 0 ? 0.0 : position.dec_degrees};
            return util::PositionReading{axis_position, clock_.now()};
        };
        return {send_stop, read_status, read_position};
    }

    // What the cap kept: the stop verified, so the axis stands still and Slewing raises the text once (until the next
    // command); or the stop did not verify, so the flag stays and Slewing raises it while the axis may still move.
    // Only while the body is current and its axis still jogs: a stop, a renewal or a disconnect owns the axis
    // meanwhile. A lost link leaves the flags for the relink stop.
    void keep_move_axis_cap_outcome(int axis, const util::OperationContext& ctx, util::MoveAxisCap::Outcome outcome,
                                    const std::string& text) {
        StateLock lock(lock_gate_);
        if (!connected_ || link_lost() || ctx.stop_reason() != util::StopReason::None ||
            !axis_move_active_locked(axis)) {
            return;
        }
        last_slew_error_ = util::MoveAxisCap::report(outcome, last_slew_error_, text);
        if (outcome == util::MoveAxisCap::Outcome::StopFailed) {
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
            return;
        }
        move_axis_leases().note_axis_stopped(axis);  // #2856: the book's MoveAxis ends with the driver's jog
        motion_owner_.cancel_jog(axis);              // the cap ends only arrow motion, even under a newer GOTO
        (axis == 0 ? axis_move_active_primary_ : axis_move_active_secondary_) = false;
        try {
            restore_tracking_when_axes_idle_locked();
        } catch (const std::exception& e) {
            throw_if_link_lost();
            tracking_restore_ = TrackingRestore::AbortOnly;  // the cap does not try again
            last_slew_error_ += ", and Tracking could not be restored: " + std::string(e.what());
            ALPACA_LOG_WARN("iOptron", last_slew_error_);
            return;
        }
        ALPACA_LOG_INFO("iOptron", last_slew_error_);  // a client can cause it: decision 0007 rule 9
    }

    // See park(): once an :MP1# park has physically arrived, some firmware
    // (HAE29C) stays wedged in "slewing" until tracking is explicitly turned
    // off. Runs after every fresh status fetch; best-effort — a failure here
    // just retries on the next refresh. Known limit: while the finalizer keeps failing the mount stays
    // "slewing", so driver_motion_ stays Park until Unpark or AbortSlew (conservative: Slewing stays true).
    void finalize_wedged_park_locked(MountStatus& status) const {
        if (!park_finalize_pending_) {
            return;
        }
        if (status.is_parked) {
            park_finalize_pending_ = false;
            return;
        }
        if (!status.is_slewing || !park_target_valid_) {
            return;
        }
        const Wire protocol = wire();
        try {
            AltAz current = protocol.get_alt_az();
            constexpr double kEpsDeg = 0.01;  // 36 arcsec; GAC/GPC agree to 0.01"
            // Azimuth delta normalized to [-180, 180]: a mount at 359.995 with
            // a park azimuth of 0 is on target (issue #135).
            if (std::fabs(current.altitude_degrees - park_target_.altitude_degrees) >= kEpsDeg ||
                std::fabs(std::remainder(current.azimuth_degrees - park_target_.azimuth_degrees, 360.0)) >= kEpsDeg) {
                return;  // still genuinely slewing toward the park position
            }
            ALPACA_LOG_INFO("iOptron",
                            "Park slew arrived but mount still reports slewing; sending tracking-off "
                            "to finalize (HAE firmware quirk)");
            protocol.set_tracking(false);
            status = protocol.get_status();
            if (status.is_parked) {
                park_finalize_pending_ = false;
            }
        } catch (const std::exception&) {
            // A pulled cable is NotConnected, never the status read just before it served as AtPark or Slewing.
            throw_if_link_lost();
            // Otherwise best-effort: leave the flag armed and retry on the next tick.
        }
    }

    void ensure_site_info_cached_locked() const {
        auto now = clock_.now();
        if (site_info_fresh_locked()) {
            return;
        }
        const Wire protocol = wire();
        try {
            SiteInfo site = protocol.get_site_info();
            cache_site_locked(site, now);
        } catch (const std::exception& e) {
            throw_if_link_lost();
            if (site_info_valid_) {
                ALPACA_LOG_WARN("iOptron", std::string("Failed to read site info; using cached values: ") + e.what());
                last_site_info_fetch_ = now;
                return;
            }
            throw AlpacaException(std::string("Failed to read site info: ") + e.what(),
                                  AlpacaError::DriverException);
        }
    }

    struct LocalTimeInfo {
        int offset_minutes = 0;
        bool dst_active = false;
    };

    // `ctx`: the clock-sync body's retries stop when it is stopped; the synchronous
    // connect-path callers pass none and keep the plain delay.
    bool retry_mount_command(const char* label, const std::function<void()>& fn,
                             util::OperationContext* ctx = nullptr) {
        constexpr int kMaxAttempts = 3;
        const auto delay = std::chrono::milliseconds(750);
        std::string last_error;
        for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
            if (ctx && ctx->stop_reason() != util::StopReason::None) {
                return false;  // stopped between commands: send nothing more
            }
            try {
                fn();
                return true;
            } catch (const std::exception& e) {
                last_error = e.what();
                if (attempt < kMaxAttempts) {
                    if (ctx ? !ctx->wait_for(delay) : (clock_.sleep_for(delay), false)) {
                        break;  // the clock-sync body was stopped: stop retrying
                    }
                }
            }
        }
        ALPACA_LOG_WARN("iOptron", std::string("Failed to sync ") + label + ": " + last_error);
        return false;
    }

    // Issue #2434: one :AG# read on the connect path, and again from a per-axis setter while the rate is unknown. A
    // failed read leaves the rate unknown (GuideRate raises) and does not fail the connect; a hangup over serial
    // loses the link, which the connect's link check reports.
    void read_guide_rate_locked() {
        const Wire protocol = wire();
        try {
            const auto [ra_fraction, dec_fraction] = protocol.get_guide_rates();
            cached_guide_rate_.ra = ra_fraction * kSiderealRateDegPerSec;
            cached_guide_rate_.dec = dec_fraction * kSiderealRateDegPerSec;
            guide_rate_valid_ = true;
        } catch (const std::exception& e) {
            guide_rate_valid_ = false;
            ALPACA_LOG_WARN("iOptron", std::string("Guide rate unavailable on connect: ") + e.what());
        }
    }

    // Issue #2766: the mount's altitude limit, read at connect and kept; the driver never writes it (:SAL). A failed
    // :GAL# leaves the limit "not verified": GOTOs and MoveAxis read it again (#3774) and fail closed without it. A
    // failure at `on_connect` is a WARN and a low limit an ERROR; a command's are INFO, since a client can send it
    // (decision 0007 rule 9, #3806) and the refused command returns the error.
    void read_altitude_limit_locked(bool on_connect) {
        const Wire protocol = wire();
        try {
            altitude_limit_deg_ = protocol.get_altitude_limit();
        } catch (const std::exception& e) {
            altitude_limit_deg_.reset();
            altitude_limit_warning_ = kLimitNotRead;
            const std::string message = std::string(
                                            "Altitude limit (:GAL#) unavailable; the next GOTO or MoveAxis "
                                            "reads it again and is refused without it: ") +
                                        e.what();
            if (on_connect) {
                ALPACA_LOG_WARN("iOptron", message);
            } else {
                ALPACA_LOG_INFO("iOptron", message);
            }
            return;
        }
        altitude_limit_warning_ = kNoLimitWarning;
        if (*altitude_limit_deg_ <= kLowAltitudeLimitDeg) {
            altitude_limit_warning_ = *altitude_limit_deg_;
            alpacacore::logging::log(
                on_connect ? alpacacore::logging::LogLevel::Error : alpacacore::logging::LogLevel::Info, "iOptron",
                low_altitude_limit_text(*altitude_limit_deg_) +
                    (accept_low_altitude_limit_.load() ? " (accepted by the device setting)" : "; GOTOs are refused"));
        }
    }

    // Issue #3774: one more :GAL# for a command that needs the limit when no read has answered yet. A hangup during it
    // lost the link: NotConnected, not "could not be read".
    void ensure_altitude_limit_locked() {
        if (altitude_limit_deg_) return;
        read_altitude_limit_locked(/*on_connect=*/false);
        if (!altitude_limit_deg_) throw_if_link_lost();
    }

    // Issue #2766: the mount's own limits, read on the connect path; the driver never writes the meridian treatment
    // (:SMT) either.
    void read_mount_limits_locked() {
        read_altitude_limit_locked(/*on_connect=*/true);
        const Wire protocol = wire();
        try {
            const std::string treatment = protocol.send_command(":GMT");
            ALPACA_LOG_INFO("iOptron", "Mount meridian treatment (:GMT#): " + treatment);
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", std::string("Meridian treatment (:GMT#) unavailable on connect: ") + e.what());
        }
        max_slew_deg_per_sec_ = read_max_slew_speed_locked(/*on_connect=*/true);
    }

    // Issue #2769: the hand controller can lower the maximum slewing speed; the GOTO deadline uses it. :GSR# answers 7
    // (256x), 8 (512x) or 9 (the maximum), the :SRn# steps of the AxisRates table. The model-dependent maximum is taken
    // as the table's 6 degree/s: the slowest documented one, 900x (CEM70, 3.76 degree/s), stays inside the deadline's
    // factor 2. Read only; the driver never sends :MSRn#. Empty when the read failed or the reply is not one of these:
    // a WARN at `on_connect`, INFO before a GOTO, which a client can repeat (decision 0007 rule 9, #3806).
    std::optional<double> read_max_slew_speed_locked(bool on_connect) const {
        const char* const when = on_connect ? "on connect" : "before a GOTO";
        const auto level = on_connect ? alpacacore::logging::LogLevel::Warn : alpacacore::logging::LogLevel::Info;
        try {
            const std::string speed = wire().send_command(":GSR");
            if (speed == "7" || speed == "8" || speed == "9") {
                return axis_rate_steps_deg_per_sec()[static_cast<std::size_t>(speed[0] - '1')];
            }
            alpacacore::logging::log(level, "iOptron",
                                     std::string("Maximum slewing speed (:GSR#) reply ") + when +
                                         " not understood; the GOTO deadline is 300 s");
        } catch (const std::exception& e) {
            alpacacore::logging::log(level, "iOptron",
                                     std::string("Maximum slewing speed (:GSR#) unavailable ") + when +
                                         "; the GOTO deadline is 300 s: " + e.what());
        }
        return std::nullopt;
    }

    static constexpr const char* kLimitUnreadText =
        "the mount's altitude limit (:GAL#) could not be read; check the mount's connection (Wi-Fi or cable) and try "
        "again";

    static std::string low_altitude_limit_text(int limit_deg) {
        return "the mount's altitude limit is " + std::to_string(limit_deg) + "°; set it in the hand controller";
    }

    // Issue #2766: a GOTO (equatorial or Alt/Az, the same :MS1#) with a low or unread altitude limit is refused before
    // anything is sent, unless the device's "Accept a low altitude limit" setting is on. A low limit is
    // InvalidOperation (the user can change it in the hand controller); an unread one is DriverException, a value only
    // the device supplies that it did not answer (decision 0010 rule 8). Logged at INFO: a client started it (decision
    // 0007 rule 9).
    void refuse_goto_on_altitude_limit_locked(const char* label) {
        if (accept_low_altitude_limit_.load()) return;
        ensure_altitude_limit_locked();
        std::string reason;
        auto code = AlpacaError::InvalidOperation;
        if (!altitude_limit_deg_) {
            reason = kLimitUnreadText;
            code = AlpacaError::DriverException;
        } else if (*altitude_limit_deg_ <= kLowAltitudeLimitDeg) {
            reason = low_altitude_limit_text(*altitude_limit_deg_);
        } else {
            return;
        }
        const std::string message = std::string(label) + " refused: " + reason;
        ALPACA_LOG_INFO("iOptron", message);
        throw AlpacaException(message, code);
    }

    // Issue #2770, fail closed: a jog runs only while its altitude can be checked against the :GAL# limit, so a
    // MoveAxis with no limit read (DriverException, decision 0010 rule 8) or no site known (InvalidOperation: the
    // client can set it) is refused before anything is sent. The override does not lift it. The site read here is a
    // command's exchange under the operation lock, so the gate result above still holds (decision 0016 rule 6).
    void refuse_unchecked_jog_locked() {
        ensure_altitude_limit_locked();
        std::string reason;
        auto code = AlpacaError::InvalidOperation;
        if (!altitude_limit_deg_) {
            reason = kLimitUnreadText;
            code = AlpacaError::DriverException;
        } else {
            try {
                ensure_site_info_cached_locked();
            } catch (const std::exception&) {
                throw_if_link_lost();
            }
            if (!site_info_valid_) reason = "the site is not known";
        }
        if (reason.empty()) return;
        const std::string message = "MoveAxis refused: the altitude of the move cannot be checked: " + reason;
        ALPACA_LOG_INFO("iOptron", message);
        throw AlpacaException(message, code);
    }

    // Issue #2967: after the floor stopped a jog, the same direction on that axis is refused while the altitude is
    // below the :GAL# limit or unknown, since each restart would run about two polls lower before the floor stops it
    // again. The other direction runs, so the tube can be brought back up. Call after refuse_unchecked_jog_locked().
    void refuse_jog_past_floor_locked(int axis, double rate) const {
        const std::optional<int> limit = altitude_limit_deg_;
        if (!limit || jog_floor_stopped_[axis] != (rate > 0.0 ? 1 : -1)) return;
        const std::optional<double> altitude = jog_altitude_locked(held_frame_locked());
        if (altitude && *altitude >= *limit) {
            jog_floor_stopped_[axis] = 0;
            return;
        }
        if (!altitude) {  // a value only the mount supplies (decision 0010 rule 8)
            const std::string message =
                "MoveAxis refused: this direction was stopped at the altitude limit and the position is unknown";
            ALPACA_LOG_INFO("iOptron", message);
            throw AlpacaException(message, AlpacaError::DriverException);
        }
        const std::string message =
            "MoveAxis refused: a jog in this direction was stopped at the mount's altitude limit " +
            std::to_string(*limit) + "°; move the axis the other way";
        ALPACA_LOG_INFO("iOptron", message);
        throw AlpacaException(message, AlpacaError::InvalidOperation);
    }

    // Issue #2770: the altitude of a polled position at the cached site, at the frame's own sample time, or empty when
    // either is unknown. The frame holds the mount's own position (no Sync offset), the one the firmware's limit
    // applies to.
    std::optional<double> jog_altitude_locked(const PolledFrame& frame) const {
        if (!frame.position_known || !site_info_valid_) return std::nullopt;
        constexpr double kDegToRad = std::numbers::pi / 180.0;
        const auto sampled_utc = utc_offset_.current(frame.status_sampled_at)
                                     .value_or(std::chrono::system_clock::now() -
                                               std::chrono::duration_cast<std::chrono::system_clock::duration>(
                                                   clock_.now() - frame.status_sampled_at));
        const double lst = util::local_sidereal_hours(sampled_utc, site_longitude_cached_);
        const double hour_angle = util::shortest_ra_delta_hours(lst, frame.ra_hours) * 15.0 * kDegToRad;
        const double lat = site_latitude_cached_ * kDegToRad;
        const double dec = frame.dec_degrees * kDegToRad;
        const double sin_alt = std::sin(lat) * std::sin(dec) + std::cos(lat) * std::cos(dec) * std::cos(hour_angle);
        return std::asin(std::clamp(sin_alt, -1.0, 1.0)) / kDegToRad;
    }

    // Empty when the position read failed. `cur_ra` and `cur_dec` are the position it read (a direct read: the
    // synchronous slew's landing is a command's, not the poll's).
    std::optional<bool> slew_target_reached_locked(double& cur_ra, double& cur_dec) const {
        try {
            const Position position = read_position_direct_locked();
            cur_ra = position.ra_hours;
            cur_dec = position.dec_degrees;
        } catch (const std::exception&) {
            throw_if_link_lost();  // a synchronous slew ends with NotConnected, not "position stabilized"
            return std::nullopt;
        }
        const double ra_delta_hours = std::abs(util::shortest_ra_delta_hours(slew_target_ra_hours_, cur_ra));
        const double dec_delta_degrees = std::abs(slew_target_dec_degrees_ - cur_dec);
        const double ra_arcsec = ra_delta_hours * 15.0 * 3600.0;
        const double dec_arcsec = dec_delta_degrees * 3600.0;
        return ra_arcsec <= kSlewCompletionToleranceArcsec &&
               dec_arcsec <= kSlewCompletionToleranceArcsec;
    }

    // The host's timezone and DST at host time `now` (host_utc_now() in the clock-sync body, #2419).
    static LocalTimeInfo compute_local_timezone_info(std::time_t now) {
        LocalTimeInfo info;
        std::tm local_tm {};
        std::tm utc_tm{};
        // Reentrant: the clock-sync body runs on its own thread (std::localtime / std::gmtime share one buffer).
        localtime_r(&now, &local_tm);
        gmtime_r(&now, &utc_tm);
        std::time_t local_time = std::mktime(&local_tm);
        std::time_t utc_interpreted_as_local = std::mktime(&utc_tm);
        double offset_seconds = std::difftime(local_time, utc_interpreted_as_local);
        int offset_minutes = static_cast<int>(std::llround(offset_seconds / 60.0));
        if (offset_minutes < -720) {
            offset_minutes = -720;
        } else if (offset_minutes > 780) {
            offset_minutes = 780;
        }
        info.offset_minutes = offset_minutes;
        info.dst_active = (local_tm.tm_isdst > 0);
        return info;
    }

    // Starts the clock-sync body on the clock-sync slot (decision 0006). start() cancels nothing
    // itself: it supersedes the previous body, whose waits wake at once, and never waits for it.
    // Call without mutex_ held (the body takes it). Clock sync is not an ASCOM async operation and
    // ITelescopeV4 has no completion property for it, so a body that throws is kept by the slot
    // (clock_sync_failure()) and logged, until the next start().
    // `resync_why` is empty for the connect's own pass; otherwise it says what the host clock did after the
    // connect (#2419), and the body first checks the mount's clock against the host's. `decided_generation` is
    // utc_write_generation_ when a re-sync was decided (the connect's own pass ignores it).
    // A refused start (a slot still draining, a refused thread, earlier bodies stuck on a blocked link) is logged and
    // costs the sync only, never the connect (#3921); the next host clock change tries again.
    void start_clock_sync(const std::string& resync_why = {}, uint64_t decided_generation = 0) {
        const std::string refused =
            std::string("Could not start the mount clock ") + (resync_why.empty() ? "sync" : "re-sync");
        try {
            clock_sync_.start([this, why = resync_why, decided_generation](util::OperationContext& ctx) {
                try {
                    run_clock_sync(ctx, why, decided_generation);
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("iOptron", std::string("Clock sync failed: ") + e.what());
                    throw;
                }
            });
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", refused + ": " + e.what());
        } catch (...) {
            ALPACA_LOG_WARN("iOptron", refused);
        }
    }

    // Issue #2419: the server's timer saw the host clock step or become trusted. Re-syncs the mount clock on the
    // clock-sync slot. The timer thread calls this with no lock held. It does no I/O and joins nothing, and it does not
    // wait for transition_mutex_: it stores the change as pending first, and a connect or a disconnect holding the lock
    // drains it after letting go (drain_pending_resync()), so a change that arrives as set_connected() returns is not
    // lost. AsyncOperation::start() itself can wait up to kStaleReapTimeout (2 s) when three replaced bodies are still
    // running, for example on a blocked link (#2432).
    void on_host_clock_changed(const util::HostClockEvent& event) noexcept override {
        // sync_time_on_connect_ is fixed at construction; published_connected_ is lock-free.
        if (!sync_time_on_connect_ || !published_connected_.load()) return;
        host_clock_gate_.owe(event);
        drain_pending_resync(&event);
    }

    // Starts the re-sync a host clock change left pending, unless another thread holds transition_mutex_: every
    // holder (set_connected()) calls this after letting go, so a change stored while the lock was held is never lost.
    // A change seen while disconnected is dropped. Call with no driver lock held.
    void drain_pending_resync(const util::HostClockEvent* event = nullptr) noexcept {
        try {
            while (host_clock_gate_.owed()) {
                std::unique_lock<std::mutex> transition(transition_mutex_, std::try_to_lock);
                if (!transition.owns_lock()) {
                    seams_.host_clock_busy();  // test seam: no driver lock held
                    return;                    // its holder drains as it lets go
                }
                // Construct the message inside the noexcept boundary, before consuming the owed write.
                const std::string why = event ? util::HostClockWriteGate::describe(*event)
                                              : "Host clock changed during a connect or disconnect";
                if (!host_clock_gate_.take_owed()) return;
                start_resync_transition_locked(why);
            }
        } catch (...) {  // NOLINT(bugprone-empty-catch): a timer-thread hook must not throw
        }
    }

    // Under transition_mutex_ and no other driver lock: starts a re-sync when the mount is still connected. The re-sync
    // is decided here: a client UTCDate write after this point is newer, so the re-sync's :SUT does not go out over it.
    void start_resync_transition_locked(const std::string& why) {
        if (!published_connected_.load() || link_lost()) return;
        start_clock_sync(why, utc_write_generation_.load());
    }

    // Host UTC now: system_clock, or the test seam (set before connect).
    std::chrono::system_clock::time_point host_utc_now() const {
        return host_utc_source_ ? host_utc_source_() : std::chrono::system_clock::now();
    }

    static std::string format_utc(std::chrono::system_clock::time_point utc) {
        const std::time_t t = std::chrono::system_clock::to_time_t(utc);
        std::tm tm{};
        if (gmtime_r(&t, &tm) == nullptr) return "unknown";
        char text[32];
        if (std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%SZ", &tm) == 0) return "unknown";
        return text;
    }

    // Under mutex_: a GOTO, Park, FindHome or MoveAxis the driver started is still under way. A GOTO counts as
    // goto_under_way_locked() says, so a client that never polls Slewing does not hold a re-sync back for ever.
    bool driver_motion_active_locked() const {
        return driver_motion_ != DriverMotion::None || goto_under_way_locked() || axis_move_active_primary_ ||
               axis_move_active_secondary_;
    }

    // Under mutex_: the driver's GOTO is under way until a status read shows it stopped past the dispatch window
    // (goto_seen_stopped_, #2063). On a goto_refine_active() mount (#3449) and for an Alt/Az slew (#4052) it is until
    // the poll lands it: a settle trim or the correcting GOTO can still come after the stop and would undo a client
    // pulse, and the pulse mask would read Slewing false while the GOTO had not landed.
    bool goto_under_way_locked() const {
        return slew_in_progress_ && (!goto_seen_stopped_ || goto_refine_active() || !equatorial_slew_);
    }

    // Under mutex_: a client's pulse hides the mount's slewing status and holds the landing of a finished GOTO. A pulse
    // from before a GOTO does neither while that GOTO is under way (#4052).
    bool pulse_masks_slewing_locked() const { return pulse_window_open() && !goto_under_way_locked(); }

    // Issue #2765: a site write changes the limit maths of a motion under way. Moving is the driver's own motion, a
    // pulse, the post-dispatch Slewing hold, or a status of slewing (2) or meridian flip (4). A status that cannot be
    // read throws, so an unknown status never counts as stopped. Returns the status it decided on.
    MountStatus refuse_site_write_while_moving_locked(const char* who) const {
        const MountStatus status = status_for_command_locked();
        if (driver_motion_active_locked() || pulse_window_open() || slew_hold_.active(clock_.now()) ||
            reports_motion(status)) {
            throw AlpacaException(std::string(who) + " is not allowed while the mount is moving",
                                  AlpacaError::InvalidOperation);
        }
        return status;
    }

    // Issue #2419: a re-sync never changes the mount clock under motion the driver started, since the firmware aims
    // a GOTO by it. Waits through `ctx` (a disconnect or a newer start ends the wait) until the motion ends, looking
    // again every util::kHostClockResyncMotionPoll on the task clock. False when stopped or disconnected, or when the
    // mount still moves at `give_up_at` (one deadline per re-sync, util::kHostClockResyncMotionBound after it
    // started): that sets `gave_up`, and the re-sync leaves the mount clock for the next host clock change.
    bool wait_for_driver_motion_to_end(util::OperationContext& ctx, util::TaskClock::clock::time_point give_up_at,
                                       bool& gave_up) {
        bool logged = false;
        while (true) {
            {
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (!connected_ || ctx.stop_reason() != util::StopReason::None) return false;
                if (!driver_motion_active_locked()) return true;
            }
            if (clock_.now() >= give_up_at) {
                ALPACA_LOG_WARN("iOptron", "The mount was still moving after " +
                                               std::to_string(util::kHostClockResyncMotionBound.count()) +
                                               " min; the mount clock re-sync gives up until the next host clock "
                                               "change");
                gave_up = true;
                return false;
            }
            if (!logged) {
                ALPACA_LOG_INFO("iOptron", "The mount is moving; the mount clock re-sync waits for the motion to end");
                logged = true;
            }
            if (!ctx.wait_for(util::kHostClockResyncMotionPoll)) return false;
        }
    }

    void run_clock_sync(util::OperationContext& ctx, const std::string& resync_why, uint64_t decided_generation) {
        if (!ctx.wait_for(std::chrono::milliseconds(250))) {
            return;
        }
        seams_.clock_sync_body();  // test seam: no driver lock held
        std::optional<double> lat, lon;
        bool do_clock_sync = false;
        bool connect_pass_done = false;
        std::optional<std::chrono::system_clock::time_point> mount_utc;
        // Client write generations seen with our own successful send.
        uint64_t lat_generation = 0, lon_generation = 0;
        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                return;
            }
            lat = pending_site_latitude_;
            lon = pending_site_longitude_;
            do_clock_sync = sync_time_on_connect_;
            mount_utc = utc_offset_.current(clock_.now());
            connect_pass_done = clock_sync_connect_pass_done_;
        }
        // A re-sync that superseded the connect's own pass before that pass finished (a host clock change in the
        // first second after Connect), or that follows a connect pass that threw before it published, runs as the
        // connect pass: it must still send the site, and may not stop at a mount clock that already agrees (#2419).
        // It is still a host clock re-sync (`host_clock_resync`), so the motion wait and the write check below
        // apply to it too (#2432).
        const bool host_clock_resync = !resync_why.empty();
        const bool resync = host_clock_resync && connect_pass_done;
        // Issue #2419: the host clock goes into the mount only once it is trusted (NTP-synchronised, or set or
        // confirmed by a client, or a step seen since start). A Pi with no RTC boots on the time of its last
        // shutdown; :SUT from it put RC51's mount 6 h 48 min out. The site commands below do not depend on it.
        // A re-sync stops silently; the connect's pass asks the gate, which warns (#2480).
        if (do_clock_sync &&
            !(resync ? util::HostClockTrust::trusted()
                     : host_clock_gate_.may_write(mount_utc ? format_utc(*mount_utc) : std::string("unknown")))) {
            do_clock_sync = false;
            if (resync) return;
        }
        if (resync && !do_clock_sync) return;

        // Each command takes the operation lock and the state lock for itself, like a client's command, and
        // releases both before the retry wait: a getter or a command never waits behind a retry. A body that
        // was stopped, or that a disconnect's join missed (it started after it), sends nothing (#2419).
        const Wire protocol = wire();
        auto exchange = [this, &ctx](auto&& send) {
            StateLock lock(lock_gate_);
            if (!connected_ || ctx.stop_reason() != util::StopReason::None) return;
            send();
        };
        // Issue #2432: a re-sync's site and clock writes. The motion wait below is only a check, and a GOTO, Park,
        // FindHome or MoveAxis can start right after it, so each write checks again inside its own exchange: under
        // the operation lock, which every motion command takes, no motion can start between that check and the
        // write. A write that finds motion waits for it to end and checks again; a stop or a disconnect during that
        // wait sends nothing (fail closed). Any host clock re-sync checks, one that runs as the connect pass
        // included; the connect's own pass writes as before.
        // A re-sync waits out motion for at most kHostClockResyncMotionBound in all (#2419); once it gave up, no
        // later write goes out and the body ends without publishing.
        const auto motion_give_up_at = clock_.now() + util::kHostClockResyncMotionBound;
        bool motion_gave_up = false;
        auto gated_write = [&](auto&& send) {
            while (!motion_gave_up) {
                {
                    StateLock lock(lock_gate_);
                    if (!connected_ || ctx.stop_reason() != util::StopReason::None) return;
                    if (!host_clock_resync || !driver_motion_active_locked()) {
                        send();
                        return;
                    }
                }
                if (!wait_for_driver_motion_to_end(ctx, motion_give_up_at, motion_gave_up)) return;
            }
        };
        // The mount's own clock, fresh from :GUT#; nullopt when it cannot say.
        auto read_mount_utc = [&]() -> std::optional<std::chrono::system_clock::time_point> {
            std::optional<std::chrono::system_clock::time_point> utc;
            try {
                exchange([&] { utc = protocol.get_utc_time(); });
            } catch (const std::exception& e) {
                ALPACA_LOG_DEBUG("iOptron", "Mount UTC unavailable for the clock re-sync: " + std::string(e.what()));
            }
            return utc;
        };

        std::optional<std::chrono::system_clock::time_point> old_mount_utc;
        if (host_clock_resync) {
            if (!wait_for_driver_motion_to_end(ctx, motion_give_up_at, motion_gave_up)) return;
            seams_.clock_sync_resync();  // test seam: no driver lock held
        }
        if (resync) {
            old_mount_utc = read_mount_utc();
            if (old_mount_utc) {
                const auto diff =
                    std::chrono::duration_cast<std::chrono::milliseconds>(host_utc_now() - *old_mount_utc);
                if (diff < util::HostClock::kClientDisagreementWarn &&
                    diff > -util::HostClock::kClientDisagreementWarn) {
                    ALPACA_LOG_INFO("iOptron", resync_why + "; the mount clock (" + format_utc(*old_mount_utc) +
                                                   ") already agrees, no re-sync");
                    return;
                }
            }
        }

        // Only a coordinate whose commands all went through is published below: the mount points by its own site, so a
        // configured value it did not take must not become the driver's site.
        bool lat_taken = false, lon_taken = false;
        if (lat.has_value()) {
            double latitude = lat.value();
            const bool latitude_sent = retry_mount_command(
                "site latitude",
                [&]() {
                    gated_write([&] {
                        protocol.set_latitude(latitude);
                        lat_generation = site_latitude_write_generation_;
                    });
                },
                &ctx);
            const bool hemisphere_sent = retry_mount_command(
                "hemisphere", [&]() { gated_write([&] { protocol.set_hemisphere(latitude >= 0.0); }); }, &ctx);
            lat_taken = latitude_sent && hemisphere_sent;
        }
        if (lon.has_value()) {
            double longitude = lon.value();
            lon_taken = retry_mount_command(
                "site longitude",
                [&]() {
                    gated_write([&] {
                        protocol.set_longitude(longitude);
                        lon_generation = site_longitude_write_generation_;
                    });
                },
                &ctx);
        }

        const bool lat_failed = lat.has_value() && !lat_taken;
        const bool lon_failed = lon.has_value() && !lon_taken;
        if (lat_failed || lon_failed) {
            // A failed write can still have reached the mount (only its reply was lost), so ask the mount which site it
            // has. When that read fails too, a coordinate whose write failed is unknown: the next read asks the mount
            // again, and nothing serves the connect's value or computes with it.
            try {
                exchange([&] { cache_site_locked(protocol.get_site_info(), clock_.now()); });
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("iOptron",
                                std::string("Failed to read the site after a failed site write: ") + e.what());
                StateLock lock(lock_gate_, StateLock::Mode::State);
                if (!connected_ || ctx.stop_reason() != util::StopReason::None) return;
                if (lat_failed) site_latitude_known_ = false;
                if (lon_failed) site_longitude_known_ = false;
                site_info_valid_ = false;
            }
        }

        util::UtcOffset synced_time;
        uint64_t synced_generation = 0;
        bool client_utc_kept = false;
        LocalTimeInfo tz_info;
        if (do_clock_sync) {
            tz_info = compute_local_timezone_info(std::chrono::system_clock::to_time_t(host_utc_now()));
            retry_mount_command(
                "timezone offset",
                [&]() { gated_write([&] { protocol.set_timezone_offset(tz_info.offset_minutes); }); }, &ctx);
            retry_mount_command(
                "DST flag", [&]() { gated_write([&] { protocol.set_dst_observed(tz_info.dst_active); }); }, &ctx);
            retry_mount_command(
                "UTC clock",
                [&]() {
                    seams_.clock_sync_before_utc_exchange();  // no lock held
                    gated_write([&] {
                        // A client UTCDate write after the re-sync was decided (while it waited out a GOTO, say) is
                        // newer and keeps the mount clock. Checked here, under the operation lock that write takes
                        // too, so it cannot land between the check and the :SUT. The connect's own pass compares at
                        // publication only (#1780).
                        if (host_clock_resync && utc_write_generation_.load() != decided_generation) {
                            if (!client_utc_kept) {
                                ALPACA_LOG_INFO(
                                    "iOptron",
                                    resync_why + "; a client wrote UTCDate since, so the mount keeps that time");
                            }
                            client_utc_kept = true;
                            return;
                        }
                        seams_.clock_sync_utc(false);
                        // Fresh host time for each send attempt: a retry must not send the first attempt's time.
                        const auto now_utc = host_utc_now();
                        const auto sent_at = clock_.now();
                        protocol.set_utc_time(now_utc);
                        synced_time.set(now_utc, sent_at);
                        synced_generation = utc_write_generation_;
                    });
                },
                &ctx);
        }
        if (motion_gave_up) return;
        if (resync && synced_time.valid()) {
            const auto new_mount_utc = read_mount_utc();
            ALPACA_LOG_INFO("iOptron", resync_why + "; mount UTC " +
                                           (old_mount_utc ? format_utc(*old_mount_utc) : std::string("unknown")) +
                                           " -> " +
                                           (new_mount_utc ? format_utc(*new_mount_utc) : std::string("unknown")));
        }
        seams_.clock_sync_utc(true);

        {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
                return;
            }
            // A client site write after our own send is later on the wire, so it keeps its value.
            if (lat_taken && lat_generation == site_latitude_write_generation_) {
                site_latitude_cached_ = lat.value();
                hemisphere_north_ = (lat.value() >= 0.0);
                note_site_coordinate_locked(site_latitude_known_);
            }
            if (lon_taken && lon_generation == site_longitude_write_generation_) {
                site_longitude_cached_ = lon.value();
                note_site_coordinate_locked(site_longitude_known_);
            }
            if (do_clock_sync) {
                timezone_offset_minutes_ = tz_info.offset_minutes;
                timezone_offset_valid_ = true;
                dst_observed_ = tz_info.dst_active;
                // A client UTCDate write after our :SUT is later on the wire, so it keeps the anchor.
                if (synced_time.valid() && synced_generation == utc_write_generation_) utc_offset_ = synced_time;
            }
            clock_sync_connect_pass_done_ = true;
        }
    }

    // Cancel and join the clock-sync body. Without mutex_ held. clock_sync_reap_mutex_ serializes
    // reapers across the whole join (docs/failures/0011): a second caller would otherwise see an empty
    // slot while the first still owns the running body, and disconnect would tear the protocol down
    // under it. The body never takes it.
    void stop_clock_sync() {
        std::lock_guard<std::mutex> reap(clock_sync_reap_mutex_);
        clock_sync_.cancel_all_and_join();
    }

    // Cancel and join the async slew dispatch on the slew slot (decision 0006).
    // Must be called WITHOUT mutex_ held -- the body takes mutex_, so joining
    // under the lock would deadlock -- and every caller holds
    // slew_handoff_mutex_ (or is the destructor), because the slot requires
    // its reapers to be serialized across the whole join.
    // open-astro#768: only the stop paths (abort, disconnect, the destructor) fence the dispatch through this; a
    // motion command supersedes it (rule 3).
    // Also ends the stop check (#2760): an AbortSlew or a disconnect owns the mount, so no resend may follow. Its
    // starts do not hold slew_handoff_mutex_, so this join takes stop_verify_reap_mutex_ against them (#4310).
    void reap_slew_dispatch() {
        slew_.cancel_all_and_join();
        const std::lock_guard<std::mutex> reap_lock(stop_verify_reap_mutex_);
        stop_verify_.cancel_all_and_join();
    }

    // Starts `body` on the slew slot after the initiator published its state
    // and claimed both axes (`claim`). Call without mutex_ held, under
    // slew_handoff_mutex_, which keeps the starts in claim order. A refused start (no thread) undoes the published
    // state and restores the error the initiator cleared.
    // The older body is superseded, never joined (decision 0006 rule 3): the claim already took its axes, and it
    // checks that claim under the operation lock before it sends anything, so its GOTO either went out before this
    // claim or never goes out (open-astro#768).
    void start_slew_body(const util::MotionClaim& claim, std::string& previous_slew_error, const char* failure_prefix,
                         std::function<void(util::OperationContext&)> body) {
        try {
            if (before_slew_reap_) before_slew_reap_();
            slew_.start(std::move(body));
        } catch (const std::exception& e) {
            StateLock lock(lock_gate_, StateLock::Mode::State);
            if (owns_locked(claim)) {
                slew_in_progress_ = false;
                clear_slew_hold_locked();
                reset_landing_sample_locked();
                last_slew_error_ = std::move(previous_slew_error);
            }
            throw AlpacaException(std::string(failure_prefix) + ": " + e.what(), AlpacaError::DriverException);
        }
    }

    // The body of an async slew: takes mutex_, stands down when a newer
    // initiator, MoveAxis, Park, disconnect or AbortSlew got there first, and
    // records a real failure in last_slew_error_ (never one caused by its own
    // cancellation). `dispatch` runs under mutex_.
    template <typename Dispatch>
    void run_slew_body(util::OperationContext& ctx, const util::MotionClaim& claim, const char* label,
                       Dispatch&& dispatch) {
        if (before_slew_worker_lock_) before_slew_worker_lock_();
        StateLock lock(lock_gate_);
        // A newer motion command claimed or a stop cancelled one of this GOTO's axes, and already cleared or replaced
        // the GOTO state; never publish or clear state owned by that newer operation.
        if (!owns_locked(claim)) return;
        if (!connected_ || ctx.stop_reason() != util::StopReason::None) {
            slew_in_progress_ = false;
            clear_slew_hold_locked();
            reset_landing_sample_locked();
            return;
        }
        try {
            dispatch();
        } catch (const std::exception& e) {
            slew_in_progress_ = false;
            clear_slew_hold_locked();
            reset_landing_sample_locked();
            if (ctx.stop_reason() == util::StopReason::None) {
                last_slew_error_ = std::string(label) + " failed: " + e.what();
            }
            ALPACA_LOG_WARN("iOptron", std::string(label) + " dispatch failed: " + e.what());
        } catch (...) {
            slew_in_progress_ = false;
            clear_slew_hold_locked();
            reset_landing_sample_locked();
            if (ctx.stop_reason() == util::StopReason::None) {
                last_slew_error_ = std::string(label) + " failed with an unknown error";
            }
            ALPACA_LOG_WARN("iOptron", std::string(label) + " dispatch failed with unknown exception");
        }
    }

public:
    // The hook and spawn seams, for seams_for_testing().
    iOptronTelescopeSeams& seams() { return seams_; }
    bool motion_bound_watchdog_running_for_testing() const { return motion_bound_watchdog_.running(); }
    bool slew_dispatch_live_for_testing() const { return slew_.live(); }
    bool state_poll_stopping_for_testing() const { return poll_stop_.load(); }
    // Forward the module's seams (util::PolledState::pause_for_testing / poll_now_for_testing). A paused poll waits its
    // ticks on the task clock and probes nothing: a case that scripts the mount's replies or advances the clock while
    // it counts them pauses it so the poll does not consume them. poll_state_now_for_testing() is one full tick on the
    // calling thread, paused or not.
    void set_state_poll_paused_for_testing(bool paused) { polled_.pause_for_testing(paused); }
    void read_status_on_calling_thread_for_testing() const { (void)wire().get_status(); }

    void poll_state_now_for_testing() { polled_.poll_now_for_testing(); }
    void start_clock_sync_for_testing() { start_clock_sync(); }
    void set_host_utc_source_for_testing(std::function<std::chrono::system_clock::time_point()> source) {
        host_utc_source_ = std::move(source);
    }
    bool clock_sync_running_for_testing() const { return clock_sync_.running(); }
    std::optional<std::string> clock_sync_failure_for_testing() const { return clock_sync_.last_failure(); }

private:
    std::chrono::system_clock::time_point current_utc_time_locked() const {
        if (const auto utc = utc_offset_.current(clock_.now())) {
            return *utc;
        }
        return std::chrono::system_clock::now();
    }

    static std::pair<double, double> alt_az_to_ra_dec(double altitude_degrees,
                                                      double azimuth_degrees,
                                                      double latitude_degrees,
                                                      double longitude_degrees,
                                                      std::chrono::system_clock::time_point utc_time) {
        const double deg_to_rad = std::numbers::pi / 180.0;
        const double rad_to_deg = 180.0 / std::numbers::pi;
        const double alt_rad = altitude_degrees * deg_to_rad;
        const double az_rad = azimuth_degrees * deg_to_rad;
        const double lat_rad = latitude_degrees * deg_to_rad;

        const double sin_alt = std::sin(alt_rad);
        const double cos_alt = std::cos(alt_rad);
        const double sin_lat = std::sin(lat_rad);
        const double cos_lat = std::cos(lat_rad);

        double sin_dec = sin_alt * sin_lat + cos_alt * cos_lat * std::cos(az_rad);
        sin_dec = std::clamp(sin_dec, -1.0, 1.0);
        const double dec_rad = std::asin(sin_dec);
        const double cos_dec = std::cos(dec_rad);

        double ha_rad = 0.0;
        if (std::abs(cos_lat) > 1e-12 && std::abs(cos_dec) > 1e-12) {
            const double sin_h = -std::sin(az_rad) * cos_alt / cos_dec;
            const double cos_h = (sin_alt - sin_lat * sin_dec) / (cos_lat * cos_dec);
            ha_rad = std::atan2(sin_h, cos_h);
        }

        const double ha_hours = ha_rad * 12.0 / std::numbers::pi;
        const double lst_hours = util::local_sidereal_hours(utc_time, longitude_degrees);
        const double ra_hours = util::wrap_hours(lst_hours - ha_hours);
        const double dec_degrees = dec_rad * rad_to_deg;
        return {ra_hours, dec_degrees};
    }

    static const std::vector<double>& axis_rate_steps_deg_per_sec() {
        static const std::vector<double> rates = [] {
            const double sidereal_deg_per_sec = 15.0 / 3600.0;
            std::vector<double> values = {
                sidereal_deg_per_sec * 1.0,
                sidereal_deg_per_sec * 2.0,
                sidereal_deg_per_sec * 8.0,
                sidereal_deg_per_sec * 16.0,
                sidereal_deg_per_sec * 64.0,
                sidereal_deg_per_sec * 128.0,
                sidereal_deg_per_sec * 256.0,
                sidereal_deg_per_sec * 512.0,
                6.0
            };
            return values;
        }();
        return rates;
    }

    static bool is_axis_rate_supported(double abs_rate) {
        if (abs_rate == 0.0) {
            return true;
        }
        const auto& rates = axis_rate_steps_deg_per_sec();
        for (double rate : rates) {
            if (std::abs(abs_rate - rate) <= 1e-6) {
                return true;
            }
        }
        return false;
    }

    static int arrow_speed_level_for_rate(double abs_rate) {
        const auto& rates = axis_rate_steps_deg_per_sec();
        double best_delta = std::numeric_limits<double>::max();
        int best_index = 0;
        for (size_t i = 0; i < rates.size(); ++i) {
            const double delta = std::abs(abs_rate - rates[i]);
            if (delta < best_delta) {
                best_delta = delta;
                best_index = static_cast<int>(i);
            }
        }
        return std::clamp(best_index + 1, 1, 9);
    }

    // The :GEP# pier digit: side 1 flips the Dec pulse polarity; any other value (-1 unknown, 0, 2) does not.
    static bool should_flip_dec_for_pier(int side_of_pier) { return side_of_pier == 1; }

    // Task waits, settle/poll sleeps and deadlines run on this clock (open-astro#1223,
    // decision 0005). Real by default; UTC pointing time stays on system_clock
    // (decision 0001) and serial/TCP I/O timeouts stay real. Declared first:
    // later members are initialised from it.
    util::TaskClock& clock_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    mutable util::LinkLostStamp link_lost_at_;
    int device_number_;
    // This entry's own link (#3906): nothing sent, stopped or closed here can reach another entry's mount. mutable:
    // a getter's read is an exchange too.
    mutable iOptronProtocolWrapper wrapper_;
    ConnectionInfo connection_info_;
    // Set by the auto-detect factories; empty for an explicit port or host.
    // connection_resolved_ is true once a connect has run the resolver, so a
    // later connect retries that endpoint before scanning again.
    util::ConnectionResolver<ConnectionInfo> connection_resolver_;
    int location_index_ = 0;  // the mount index the resolver searches, part of the location key
    bool connection_resolved_ = false;
    std::atomic<bool> connected_{false};
    // What get_connected() reads: true only once a connect has fully finished (#910).
    std::atomic<bool> published_connected_{false};
    mutable MountInfo mount_info_;
    std::mutex transition_mutex_;
    // The operation lock (decision 0016): held by every member that reaches the mount for the whole member, and
    // by set_connected() from its first state write to its end. Taken before mutex_, never under it.
    mutable std::mutex io_mutex_;
    // The state lock, a leaf: never held across an exchange (Wire::call drops it for the call).
    mutable std::mutex mutex_;
    // Which of the two this thread holds (util::LockGate, #1729); it refers to the two mutexes above.
    const util::LockGate lock_gate_{io_mutex_, mutex_, "iOptron"};
    bool client_disagreement_warned_ = false;  // open-astro#409, re-armed on connect

    // Target coordinates
    double target_ra_hours_;
    double target_dec_degrees_;
    std::atomic<double> aperture_diameter_m_ = 0.0;
    std::atomic<double> focal_length_m_ = 0.0;
    // SlewSettleTime and the settle time after a GOTO lands (decision 0022 rule 6). The window is under mutex_.
    mutable util::SlewSettle settle_;
    double custom_tracking_rate_ = 1.0;
    // open-astro#346 (the shape #304 fixed on the Sky-Watcher driver): ASCOM
    // treats the two target properties as independent, so each must throw
    // InvalidOperation until that property itself has been written. One shared flag
    // let a write to either unlock both, and a client reading the one it did
    // not set got a default 0 instead of an error. The paths that legitimately
    // define both coordinates at once -- the slew and sync coordinate forms,
    // the position-override and arrival reads, and the connect/disconnect
    // resets -- still set or clear both.
    bool target_ra_set_ = false;
    bool target_dec_set_ = false;
    // Decision 0022: the pulse-guide windows, on the task clock. IsPulseGuiding's runs for the pulse plus
    // kPulseGuideCompletionDelay; the getter reads it without mutex_ (written under it), hence the atomic.
    mutable std::atomic<util::HoldWindow> pulse_guide_hold_{};
    static_assert(std::atomic<util::HoldWindow>::is_always_lock_free);
    // Per axis (kRaAxis, kDecAxis), under mutex_: the hold serves the axis a pulse on the other axis does not
    // move (pulse_guiding_hold_ra_hours_ / pulse_guiding_hold_dec_degrees_) and the correction serves the pulsed
    // axis's predicted position to its first read.
    static constexpr std::size_t kRaAxis = 0;
    static constexpr std::size_t kDecAxis = 1;
    mutable std::array<util::HoldWindow, 2> pulse_position_hold_{};
    mutable std::array<util::HoldWindow, 2> pulse_position_correction_{};
    mutable double pulse_guiding_hold_ra_hours_ = 0.0;
    mutable double pulse_guiding_ra_baseline_hours_ = 0.0;
    mutable double pulse_guiding_ra_expected_delta_hours_ = 0.0;
    mutable double pulse_guiding_dec_baseline_degrees_ = 0.0;
    mutable double pulse_guiding_dec_expected_delta_degrees_ = 0.0;
    mutable double pulse_guiding_hold_dec_degrees_ = 0.0;

    // Cached mount information
    mutable double site_latitude_cached_;
    mutable double site_longitude_cached_;
    mutable bool site_info_valid_;  // both coordinates known (#3005)
    mutable bool site_latitude_known_ = false;
    mutable bool site_longitude_known_ = false;
    mutable bool hemisphere_north_;
    mutable std::optional<double> site_elevation_m_;  // nullopt until set or configured
    mutable int timezone_offset_minutes_;
    mutable bool timezone_offset_valid_;
    mutable bool dst_observed_;
    mutable std::chrono::steady_clock::time_point last_site_info_fetch_;
    
    mutable double sync_offset_ra_hours_ = 0.0;
    mutable double sync_offset_dec_degrees_ = 0.0;

    mutable GuideRate cached_guide_rate_{};
    mutable bool guide_rate_valid_;

    // Issue #2766, under mutex_: the mount's own altitude limit, read at connect (:GAL#), again by a GOTO or MoveAxis
    // that finds it unread (#3774), and never written. Empty when no read answered: "not verified", never "limit OK".
    std::optional<int> altitude_limit_deg_;
    // Issue #2766: the Description's warning, lock-free (get_description() takes no driver lock): kNoLimitWarning,
    // kLimitNotRead, or the low limit in degrees.
    static constexpr int kNoLimitWarning = 1000;
    static constexpr int kLimitNotRead = 999;
    std::atomic<int> altitude_limit_warning_{kNoLimitWarning};
    // Issue #2766: the device's "Accept a low altitude limit" setting (config acceptLowAltitudeLimit), set once by the
    // catalog factory.
    std::atomic<bool> accept_low_altitude_limit_{false};
    // Issue #2770, under mutex_: one per axis, reset when a jog of that axis starts (not on a renewal). `started` is
    // the task time the jog began, `altitude` the last counted altitude.
    struct JogFloor {
        std::chrono::steady_clock::time_point started{};
        std::optional<double> altitude;
        int direction = 0;  // the sign of the jog's rate
    };
    mutable std::array<JogFloor, 2> jog_floor_{};
    mutable std::array<int, 2> jog_floor_stopped_{};  // #2967: per axis, the direction the floor stopped, or 0
    // Test seams, bound in the constructor; empty in production. The destructor joins every body that runs a hook
    // before any member dies.
    iOptronTelescopeSeams seams_;

    mutable bool dec_guide_calibration_attempted_ = false;
    mutable bool dec_guide_calibrated_ = false;
    mutable bool dec_guide_inverted_ = true;
    mutable int dec_guide_calibration_side_ = -1;
    std::atomic<bool> dec_guide_calibration_in_progress_{false};

    mutable bool axis_move_active_primary_ = false;
    mutable bool axis_move_active_secondary_ = false;
    // Under mutex_ (#4032): the Tracking that the motion under way leaves when it ends, or, with none, the Tracking of
    // the mount at rest. A GOTO sets it when the mount takes it (on for an equatorial one, off for an Alt/Az one), a
    // jog keeps the value it finds, and the client's write wins over both.
    mutable bool tracking_after_motion_ = false;
    // Under mutex_: which stop sends tracking_after_motion_. AbortOnly: a GOTO runs, whether or not the driver follows
    // it, until a status shows the mount at rest. Jog: a jog runs, and whatever ends it sends the value; a MoveAxis(0)
    // that could not send it leaves it to the next MoveAxis. StopCheck: a stop went out and its restore did not; the
    // stop check sends the value, or the command that ends the check, and a status at rest with no check ends it.
    enum class TrackingRestore : std::uint8_t { None, AbortOnly, Jog, StopCheck };
    mutable TrackingRestore tracking_restore_ = TrackingRestore::None;
    // Orders a newer stop check's start after an older one's (issue #4057). Lock order: this, then mutex_. No stop
    // check body and no holder of mutex_ takes it.
    mutable std::mutex stop_verify_start_mutex_;
    // Held over the slot's start and over the join in reap_slew_dispatch() (issue #4310). Not stop_verify_start_mutex_:
    // an AbortSlew must not wait behind a start that has not reached the slot. Taken after it; no stop check body takes
    // either.
    mutable std::mutex stop_verify_reap_mutex_;
    // Issue #2760: a stop that went out asked for a check (request_stop_verify_locked()); the flag is read without a
    // lock, the observed claim under mutex_.
    mutable std::atomic<bool> stop_verify_pending_{false};
    mutable util::MotionClaim stop_verify_claim_{};
    mutable bool stop_verify_went_out_ = true;  // under mutex_; false: the stop to check could not be sent (#3905)
    // The watch of a stop not yet verified, for this session; relink_stop_ outlives it (#3348). Under mutex_.
    mutable std::optional<util::MotionClaim> unverified_stop_{};
    mutable bool stop_check_failed_ = false;  // under mutex_; the check of unverified_stop_ ended with an error (#4017)
    mutable std::chrono::steady_clock::time_point park_override_until_{};
    // HAE29C wedged-park finalizer state — see park()/finalize_wedged_park_locked().
    mutable bool park_finalize_pending_ = false;
    mutable bool park_target_valid_ = false;
    mutable AltAz park_target_{};

    mutable util::UtcOffset utc_offset_;
    mutable bool slew_in_progress_ = false;
    // Issue #2396 (AB-9): the next Connect that opens the port sends :Q# first. A GOTO or MoveAxis was running when the
    // link was lost, or a stop that the driver sent is not verified (#4029). A verified stop check, polls of a mount at
    // rest or an accepted GOTO, Park or FindHome end it. It brings no Tracking command: the restore of a stop ends with
    // its session (forget_motion_tracking_locked(), #4032). Under mutex_,
    // but for the Connect's own :Q#: no poll and no stop check runs then.
    mutable util::RelinkMotionStop relink_stop_;
    // Under mutex_: a fresh status showed the mount stopped while slew_in_progress_ was still set (nobody read
    // Slewing). Reset by every GOTO initiator, by dispatch_slew_command_locked() and by a settle trim dispatch.
    mutable bool goto_seen_stopped_ = false;
    // Firmware motion from a Park or FindHome the driver started (no slew_in_progress_ for those), or
    // from a GOTO whose dispatch a MoveAxis superseded: keeps get_slewing() true for a Park or FindHome
    // and when a PulseGuide arrives mid-motion. Set by park()/find_home() and move_axis(), cleared by
    // ingest_status_locked() on the landing, and by AbortSlew, any new initiator but MoveAxis
    // (supersede_slew_dispatch_locked, which Unpark also calls when no GOTO runs) and disconnect.
    // HomeSearch (issue #2420) is a FindHome running the :MSH# zero sensor search: MoveAxis keeps it like the others,
    // and it ends only on a status 7 after a status 2, on its bound (home_search_deadline_) or on AbortSlew, a new
    // initiator or a disconnect.
    enum class DriverMotion : std::uint8_t { None, Park, Home, HomeSearch, Goto };
    // Under mutex_: the GOTO in slew_in_progress_ came from SlewToCoordinates* or SlewToTarget* (which route through
    // them), so AbortSlew turns Tracking back on (issue #2000). False for an Alt/Az slew, cleared by a superseding
    // initiator and by AbortSlew.
    mutable bool equatorial_slew_ = false;
    // Issue #4016: the request of an Alt/Az slew the mount took, until its landing is judged and the one correcting
    // GOTO went out (correct_alt_az_landing_locked()). Under mutex_; any other motion command ends it.
    struct AltAzCorrection {
        double altitude = 0.0;
        double azimuth = 0.0;
        const char* label = "";                            // the member that started the slew
        std::chrono::steady_clock::time_point deadline{};  // the slew's own
    };
    mutable std::optional<AltAzCorrection> alt_az_correction_;
    // Under mutex_: the GOTO that the mount runs owes a :ST0#: tracking the firmware turns on when it lands is turned
    // off again (stop_tracking_after_slew_locked()). Set when the mount takes (or may have taken) an Alt/Az GOTO, or by
    // a client's Tracking=false while a GOTO moves, never by a slew the mount refused. It outlives slew_in_progress_,
    // since the GOTO can run on when the driver no longer follows it. Cleared when the poll sees the mount
    // at rest, by a :ST0# that could not be sent, a client's Tracking=true, an AbortSlew that turns Tracking on, an
    // equatorial GOTO the mount took, a connect and a disconnect.
    mutable bool untrack_after_slew_ = false;
    // Under mutex_: the client's last Tracking write since the last motion command, none after a new one. Read only for
    // a slew: a write between an async slew's initiator and its :MS1# must hold at the landing.
    mutable std::optional<bool> tracking_write_in_slew_;
    mutable DriverMotion driver_motion_ = DriverMotion::None;
    // Under mutex_: until when a Park or :MH# FindHome that stopped may still report its arrival. Empty while it moves.
    mutable std::optional<std::chrono::steady_clock::time_point> arrival_deadline_;
    // Task-clock instant past which a zero search with no status 7 is stopped (issue #2420). Set by find_home() for a
    // zero search only (#2432) and read only while driver_motion_ is HomeSearch (the status refresh and the zero
    // search watchdog), so the sites that end the motion need not reset it.
    std::chrono::steady_clock::time_point home_search_deadline_{};
    // Issue #2396 (AB-8): the motion bound watchdog's deadline, task clock, under mutex_. An async GOTO whose claim
    // slew_bound_claim_ still owns its axes and still moves at slew_bound_deadline_ is stopped. (The MoveAxis cap's
    // window is the body's own: move_axis_cap_.)
    mutable std::chrono::steady_clock::time_point slew_bound_deadline_{};
    mutable std::optional<util::MotionClaim> slew_bound_claim_;
    // Issue #2769: the deadline of the latest GOTO (goto_time_budget_locked()), under mutex_.
    mutable std::chrono::nanoseconds slew_budget_{util::kMaxSlewDuration};
    // Issue #2769: slew_budget_ as arm_slew_bound_locked() armed it for slew_bound_claim_ (and as
    // refresh_goto_deadline_locked() lengthened it), under mutex_.
    mutable std::chrono::nanoseconds slew_bound_budget_{util::kMaxSlewDuration};
    // Issue #2769: the maximum slewing speed :GSR# last reported, in degree/s: read at connect and again for every GOTO
    // (refresh_goto_deadline_locked()). Empty when the connect could not read it.
    mutable std::optional<double> max_slew_deg_per_sec_;
    // Issue #2396 (AB-7): the async landing gate (async_goto_landed_locked()), under mutex_. The gate runs for the
    // GOTO of landing_gate_claim_ (empty: none) while that claim owns its axes. landing_prev_* is the one position
    // sample the landing gate and the settle gate (#3449) keep (landing_sample_pair_agrees_locked()).
    mutable std::optional<util::MotionClaim> landing_gate_claim_;
    mutable bool landing_prev_valid_ = false;
    mutable double landing_prev_ra_hours_ = 0.0;
    mutable double landing_prev_dec_degrees_ = 0.0;
    mutable std::chrono::steady_clock::time_point landing_prev_time_{};
    // Set by find_home() for a zero search and read only while driver_motion_ is HomeSearch: a fresh status since
    // :MSH# showed motion (status 2), and :MSH# was already sent a second time (check_zero_search_started_locked()).
    mutable bool home_search_seen_moving_ = false;
    mutable bool home_search_resent_ = false;
    // A zero search that ended without a landing (the driver stopped it because it never started or its bound
    // fired, or AbortSlew, a superseding command, a connect or a disconnect ended it before any status 2): AtHome
    // stays false while the mount reads 7, since that 7 is the false zero, until a new FindHome or a status other
    // than 7. Kept across a reconnect, which does not move the mount. Under mutex_.
    mutable bool home_search_unconfirmed_ = false;
    // Until this task-clock instant a zero search with no status 2 yet is still starting: set with each :MSH#.
    mutable std::chrono::steady_clock::time_point home_search_start_until_{};
    static constexpr std::chrono::seconds kZeroSearchStartGrace{5};
    // About 20 s from Orion on RC51 (HAE29C, 2026-11-19); the bound covers a worst-case start with margin.
    static constexpr std::chrono::seconds kZeroSearchTimeout{120};
    // Issue #2396 (AB-7): the async landing gate's two samples are at least this far apart and agree within this.
    static constexpr std::chrono::milliseconds kLandingSampleGap{500};
    static constexpr double kLandingStableArcsec = 30.0;
    // Issue #3449: the settle gate's tolerance on a goto_refine_active() mount, per axis (RA as the axis angle the
    // trim measures). On the HAE29C trace a settled mount's samples 0.5 s apart differed by about 1 arcsec (tracking
    // jitter), while the final-approach creep moved RA about 12 arcsec in 0.25 s after the status read stopped.
    static constexpr double kGotoSettleArcsec = 3.0;
    // A first read this close to the target (on the sky, each axis) lands the GOTO at once: the HAE29C settles 11 to
    // 16 arcsec off and the trim works up to 120 arcsec.
    static constexpr double kLandingOnTargetArcsec = 120.0;
    // Issue #4016: an Alt/Az slew that ends this close to its request (on the sky, each axis) gets no correcting GOTO.
    // OnStep's limit: 4 s of sky motion, and over the 11 to 16 arcsec a HAE29C settles off.
    static constexpr double kAltAzCorrectionSkipArcsec = 60.0;
    // open-astro#575: an async slew that fails AFTER the initiator returned
    // (mount rejects the GOTO, soft-failed and logged as a no-op) used to
    // leave Slewing read FALSE -- indistinguishable from a landed goto. Set
    // (under mutex_) on a REAL failure (never on the dispatch body's own
    // cancellation), cleared by the next slew initiator and by AbortSlew.
    // Consulted by get_slewing() before the cached status.
    mutable std::string last_slew_error_;
    // The per-axis motion owner (#2263, #2522), under mutex_. A slew, Park or FindHome claims both axes
    // (claim_slew_locked(), kept in slew_claim_), a moving MoveAxis its own axis; MoveAxis(axis, 0) cancels its axis,
    // and AbortSlew, a connect, a disconnect and an Unpark (not of a GOTO, #3921) cancel both. The mount runs every
    // motion itself, so no body calls finished() and a PulseGuide claims nothing (the "Motion claims" bullet in
    // ioptron.instructions.md).
    mutable util::MotionOwner motion_owner_;
    util::MotionClaim slew_claim_;
    // Motion initiators waiting for the operation lock (InitiatorWaiting); the stop check holds a resend while any is.
    mutable std::atomic<int> motion_initiators_waiting_{0};
    static constexpr int kMaxSlewRefines = 3;
    mutable int slew_refine_count_ = 0;
    mutable double slew_target_ra_hours_ = 0.0;
    mutable double slew_target_dec_degrees_ = 0.0;
    mutable bool utc_query_supported_;
    // The site cache's post-connect grace (decision 0016; #2562): the site members serve the connect's read for 30 s.
    mutable std::chrono::steady_clock::time_point fast_cache_until_{};
    // The read-back windows of a client's write (decision 0010 rule 14): the mount's status lags a Tracking or
    // TrackingRate write, so for 2 s the written value is served over whatever a poll sampled. Under mutex_.
    mutable std::chrono::steady_clock::time_point tracking_override_until_{};
    mutable bool tracking_written_ = false;
    mutable std::chrono::steady_clock::time_point tracking_rate_override_until_{};
    mutable int tracking_rate_written_ = 0;
    // The state poll (decision 0010): set before polled_.stop_and_join() on a disconnect, a connect over a lost link
    // and in the destructor, cleared by the connect's reset; the probe sends nothing once it is set (Wire::call). The
    // first probe of a connection is the seed (probe()). Both atomic: the probe reads them on the poll thread, and the
    // seed flag is set by the connect thread with no driver lock held.
    std::atomic<bool> poll_stop_{false};
    std::atomic<bool> seeding_{false};
    // Ticks of :GAC# still to skip after one timed out (read_altaz_optional_locked()); under mutex_.
    int altaz_skip_ticks_ = 0;
    // Decision 0022: Slewing reads true while it is active, from a GOTO, Park, FindHome, Unpark or GOTO trim
    // dispatch for that initiator's hold. Under mutex_.
    mutable util::HoldWindow slew_hold_;
    // Decision 0022 rule 3 (#3328, #3898): the pre-motion guard. A stopped status sampled before this may be the
    // firmware's old one (or a trim pulse still running) and lands nothing. Set with each command that arms slew_hold_,
    // zero once a status showed motion. MoveAxis leaves it on purpose; AbortSlew, connect and disconnect leave it too,
    // harmless because every command that starts a motion sets it again. Read only by ingest_status_locked(); under
    // mutex_.
    mutable std::chrono::steady_clock::time_point stopped_counts_from_{};
    // Serializes clock-sync reapers across the join; see stop_clock_sync().
    std::mutex clock_sync_reap_mutex_;
    // Test seam, set before connect: the host UTC the clock sync writes and set_utc_date() compares (#2419).
    std::function<std::chrono::system_clock::time_point()> host_utc_source_;
    // Issue #2419: a host clock change not acted on yet (owed): stored before on_host_clock_changed() tries
    // transition_mutex_, drained by whoever holds that lock as it lets go. Also the connect's untrusted warning.
    util::HostClockWriteGate host_clock_gate_{"iOptron"};
    // Issue #2419, under mutex_: a clock-sync body of this session ran to its end (cleared by connect). Until then a
    // re-sync that superseded the connect's pass runs that pass in its place.
    bool clock_sync_connect_pass_done_ = false;
    // Bumped by every client UTCDate write (under the operation lock); the clock sync compares it at publication,
    // and a host clock re-sync also at its :SUT against the value it was decided with (read under transition_mutex_
    // only, hence atomic).
    std::atomic<uint64_t> utc_write_generation_{0};
    // Bumped by each client site write (under mutex_), compared like utc_write_generation_; one per field.
    uint64_t site_latitude_write_generation_ = 0;
    uint64_t site_longitude_write_generation_ = 0;
    std::optional<double> pending_site_latitude_;
    std::optional<double> pending_site_longitude_;
    bool sync_time_on_connect_;
    const std::function<void()> before_slew_worker_lock_;
    const std::function<void()> before_slew_reap_;
    const std::function<void()> before_handoff_lock_;
    std::mutex slew_handoff_mutex_;
    // The async slew dispatch (decision 0006), declared last so the slot is destroyed, and its body
    // joined, before any member the body touches. Private generation: only start() bumps it, while the
    // motion owner's claims stay the supersede guard (MoveAxis, Park and FindHome claim without the handoff lock).
    // The state poll (decision 0010, #2491): every member its probe touches is declared above, and the slots below,
    // whose bodies call polled_.write() and link_lost(), are destroyed before it. The destructor stops it with the
    // other bodies.
    util::OperationGeneration poll_generation_;
    mutable util::PolledState<PolledFrame> polled_{
        clock_,
        poll_generation_,
        {kStatePollPeriod, kStatePollFaultThreshold, kSnapshotMaxAge, "iOptron mount"},
        [this] { return probe(); },
        [this] { on_state_poll_lost(); }};
    util::OperationGeneration slew_slot_generation_;
    util::AsyncOperation slew_{"iOptron slew", slew_slot_generation_, clock_};
    // The connect-time clock-sync body (decision 0006); its own generation, so a slew start never
    // supersedes it. Declared after everything the body touches.
    util::OperationGeneration clock_sync_generation_;
    util::AsyncOperation clock_sync_{"iOptron clock sync", clock_sync_generation_, clock_};
    // Issue #2432: the zero search's bound (run_zero_search_watchdog()); its own generation, so no other start
    // supersedes it. Declared after everything the body touches.
    util::OperationGeneration zero_search_watchdog_generation_;
    util::AsyncOperation zero_search_watchdog_{"iOptron zero search watchdog", zero_search_watchdog_generation_,
                                               clock_};
    // Issue #2396 (AB-8): the bound on an async GOTO (run_motion_bound_watchdog()); its own generation. Declared after
    // everything the body touches.
    util::OperationGeneration motion_bound_watchdog_generation_;
    util::AsyncOperation motion_bound_watchdog_{"iOptron motion bound watchdog", motion_bound_watchdog_generation_,
                                                clock_};
    // Issue #2651, #3304: the 60 s MoveAxis cap of each axis (move_axis_cap_body()). Declared after everything the
    // bodies touch.
    mutable util::MoveAxisCap move_axis_cap_{"iOptron", clock_, "the driver stopped it"};
    // Issue #2760: the check that a stop stopped the mount (run_stop_verify()); its own generation. A newer claim or
    // stop on either axis ends it (its observed claim). Declared after everything the body touches.
    util::OperationGeneration stop_verify_slot_generation_;
    mutable util::AsyncOperation stop_verify_{"iOptron stop check", stop_verify_slot_generation_, clock_};
};

// Factory function implementation
std::unique_ptr<TelescopeDriver> create_ioptron_telescope(int device_number, const ConnectionInfo& connection_info,
                                                          util::TaskClock& clock) {
    return std::make_unique<iOptronTelescopeDriver>(device_number, connection_info, std::nullopt, std::nullopt,
                                                    std::nullopt, std::nullopt,
                                                    util::ConnectionResolver<ConnectionInfo>{}, std::function<void()>{},
                                                    std::function<void()>{}, std::function<void()>{}, clock);
}

std::unique_ptr<TelescopeDriver> create_ioptron_telescope_with_slew_worker_hook(
    int device_number, const ConnectionInfo& connection_info, std::function<void()> before_worker_lock,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::function<void()> before_slew_reap, std::function<void()> before_handoff_lock, util::TaskClock& clock) {
    return std::make_unique<iOptronTelescopeDriver>(
        device_number, connection_info, site_latitude_deg, site_longitude_deg, std::nullopt, std::nullopt,
        util::ConnectionResolver<ConnectionInfo>{}, std::move(before_worker_lock), std::move(before_slew_reap),
        std::move(before_handoff_lock), clock);
}

std::unique_ptr<TelescopeDriver> create_ioptron_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock) {
    return std::make_unique<iOptronTelescopeDriver>(device_number, connection_info, site_latitude_deg,
                                                    site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                    util::ConnectionResolver<ConnectionInfo>{}, std::function<void()>{},
                                                    std::function<void()>{}, std::function<void()>{}, clock);
}

std::unique_ptr<TelescopeDriver> create_ioptron_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg, std::optional<double> site_longitude_deg,
    std::optional<double> site_elevation_m, std::optional<bool> sync_time_on_connect, util::TaskClock& clock) {
    if (!connection_resolver) {
        throw AlpacaException("iOptron telescope: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<iOptronTelescopeDriver>(device_number, ConnectionInfo{}, site_latitude_deg,
                                                    site_longitude_deg, site_elevation_m, sync_time_on_connect,
                                                    std::move(connection_resolver), std::function<void()>{},
                                                    std::function<void()>{}, std::function<void()>{}, clock);
}

ConnectionInfo resolve_ioptron_serial_auto(int mount_index, const std::string& location_key) {
    // The port that worked last time goes first: one :MountInfo# instead of the full scan.
    // :MountInfo# answers a model code only, so the check cannot tell two mounts of one model
    // apart; a port a connected driver holds is never probed (decision 0017).
    if (!location_key.empty()) {
        if (const auto remembered = util::recall_serial_location(
                location_key, [](const std::string& path) { return !probe_ioptron_serial_port(path).empty(); })) {
            ALPACA_LOG_INFO("iOptron", "Mount answered on remembered port " + *remembered);
            ConnectionInfo conn;
            conn.type = ConnectionType::Serial;
            conn.port_path = *remembered;
            conn.baud_rate = 115200;
            return conn;
        }
    }
    auto ports = enumerate_ioptron_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("iOptron mount"));
    }
    if (mount_index < 0 || mount_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Mount index " + std::to_string(mount_index) +
                              " out of range (found " + std::to_string(ports.size()) + " mount(s))");
    }

    const auto& port = ports[static_cast<std::size_t>(mount_index)];
    std::string model = model_code_to_name(port.model_code);
    ALPACA_LOG_INFO("iOptron", "Auto-detected mount on " + port.port_path +
                    " (model " + port.model_code +
                    (model.empty() ? "" : " / " + model) + ")");

    ConnectionInfo conn;
    conn.type = ConnectionType::Serial;
    conn.port_path = port.port_path;
    conn.baud_rate = 115200;
    return conn;
}

ConnectionInfo resolve_ioptron_network_auto(int mount_index, const std::string& location_key) {
    // The address that worked last time goes first: one handshake instead of the 2-5 s sweep.
    if (!location_key.empty()) {
        std::string host;
        int tcp_port = 0;
        const auto remembered = util::DeviceLocationStore::load(location_key);
        if (remembered && util::parse_network_location(*remembered, host, tcp_port)) {
            if (!probe_ioptron_network_host(host, tcp_port).empty()) {
                ALPACA_LOG_INFO("iOptron", "Mount answered at remembered address " + *remembered);
                return ConnectionInfo{
                    .type = ConnectionType::Network, .port_path = {}, .host = std::move(host), .tcp_port = tcp_port};
            }
            ALPACA_LOG_INFO("iOptron", "Remembered address " + *remembered + " did not answer; searching");
        }
    }
    ALPACA_LOG_INFO("iOptron", "Starting network auto-discovery...");
    auto hosts = enumerate_ioptron_network_hosts();
    if (hosts.empty()) {
        throw AlpacaException(
            "No iOptron mount found on the local network. "
            "Tried known default addresses and scanned local subnets on ports 8899 & 4030. "
            "Check the logs for details. Verify the mount WiFi is connected and the mount is powered on.");
    }
    if (mount_index < 0 || mount_index >= static_cast<int>(hosts.size())) {
        throw AlpacaException("Mount index " + std::to_string(mount_index) +
                              " out of range (found " + std::to_string(hosts.size()) + " mount(s) on network)");
    }

    const auto& found = hosts[static_cast<std::size_t>(mount_index)];
    std::string model = model_code_to_name(found.model_code);
    ALPACA_LOG_INFO("iOptron", "Network auto-detected mount at " + found.host +
                    ":" + std::to_string(found.tcp_port) +
                    " (model " + found.model_code +
                    (model.empty() ? "" : " / " + model) + ")");

    return ConnectionInfo{
        .type = ConnectionType::Network, .port_path = {}, .host = found.host, .tcp_port = found.tcp_port};
}

std::unique_ptr<TelescopeDriver> create_ioptron_telescope_auto(int device_number, int mount_index,
                                                               std::optional<double> site_latitude_deg,
                                                               std::optional<double> site_longitude_deg,
                                                               std::optional<double> site_elevation_m,
                                                               std::optional<bool> sync_time_on_connect,
                                                               util::TaskClock& clock) {
    // The serial scan runs at connect time (#659), not here.
    auto driver = std::make_unique<iOptronTelescopeDriver>(
        device_number, ConnectionInfo{}, site_latitude_deg, site_longitude_deg, site_elevation_m, sync_time_on_connect,
        util::ConnectionResolver<ConnectionInfo>{}, std::function<void()>{}, std::function<void()>{},
        std::function<void()>{}, clock);
    const iOptronTelescopeDriver* self = driver.get();
    driver->set_location_index(mount_index);
    driver->set_connection_resolver([self, mount_index] {
        return resolve_ioptron_serial_auto(mount_index, util::location_key(self->get_unique_id(), mount_index));
    });
    return driver;
}

std::unique_ptr<TelescopeDriver> create_ioptron_telescope_auto_network(int device_number, int mount_index,
                                                                       std::optional<double> site_latitude_deg,
                                                                       std::optional<double> site_longitude_deg,
                                                                       std::optional<double> site_elevation_m,
                                                                       std::optional<bool> sync_time_on_connect,
                                                                       util::TaskClock& clock) {
    // The subnet sweep runs at connect time (#659), not here: at server
    // start-up the mount is usually still joining the access point.
    auto driver = std::make_unique<iOptronTelescopeDriver>(
        device_number, ConnectionInfo{}, site_latitude_deg, site_longitude_deg, site_elevation_m, sync_time_on_connect,
        util::ConnectionResolver<ConnectionInfo>{}, std::function<void()>{}, std::function<void()>{},
        std::function<void()>{}, clock);
    const iOptronTelescopeDriver* self = driver.get();
    driver->set_location_index(mount_index);
    driver->set_connection_resolver([self, mount_index] {
        return resolve_ioptron_network_auto(mount_index, util::location_key(self->get_unique_id(), mount_index));
    });
    return driver;
}

void set_accept_low_altitude_limit(TelescopeDriver& driver, bool accept) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        ioptron->set_accept_low_altitude_limit(accept);
    }
}

bool accept_low_altitude_limit(const TelescopeDriver& driver) {
    const auto* ioptron = dynamic_cast<const iOptronTelescopeDriver*>(&driver);
    return ioptron != nullptr && ioptron->accept_low_altitude_limit();
}

iOptronTelescopeSeams& seams_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<iOptronTelescopeDriver&>(driver).seams();
}

bool slew_dispatch_live_for_testing(TelescopeDriver& driver) {
    const auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver);
    return ioptron != nullptr && ioptron->slew_dispatch_live_for_testing();
}

bool state_poll_stopping_for_testing(TelescopeDriver& driver) {
    const auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver);
    return ioptron != nullptr && ioptron->state_poll_stopping_for_testing();
}

bool motion_bound_watchdog_running_for_testing(TelescopeDriver& driver) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        return ioptron->motion_bound_watchdog_running_for_testing();
    }
    return false;
}

void set_state_poll_paused_for_testing(TelescopeDriver& driver, bool paused) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        ioptron->set_state_poll_paused_for_testing(paused);
    }
}

void read_status_on_calling_thread_for_testing(TelescopeDriver& driver) {
    dynamic_cast<iOptronTelescopeDriver&>(driver).read_status_on_calling_thread_for_testing();
}

void poll_state_now_for_testing(TelescopeDriver& driver) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        ioptron->poll_state_now_for_testing();
    }
}

void start_clock_sync_for_testing(TelescopeDriver& driver) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        ioptron->start_clock_sync_for_testing();
    }
}

void set_host_utc_source_for_testing(TelescopeDriver& driver,
                                     std::function<std::chrono::system_clock::time_point()> source) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        ioptron->set_host_utc_source_for_testing(std::move(source));
    }
}

std::optional<util::TaskClock::clock::time_point> consume_mount_link_lost_at_for_testing(TelescopeDriver& driver) {
    return dynamic_cast<iOptronTelescopeDriver&>(driver).consume_link_lost_at_for_testing();
}

bool clock_sync_running_for_testing(TelescopeDriver& driver) {
    if (auto* ioptron = dynamic_cast<iOptronTelescopeDriver*>(&driver)) {
        return ioptron->clock_sync_running_for_testing();
    }
    return false;
}

std::optional<std::string> clock_sync_failure_for_testing(const TelescopeDriver& driver) {
    if (const auto* ioptron = dynamic_cast<const iOptronTelescopeDriver*>(&driver)) {
        return ioptron->clock_sync_failure_for_testing();
    }
    return std::nullopt;
}

} // namespace alpacacore::vendor::ioptron
