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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/task_clock.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::onstep {

struct OnStepPortInfo {
    std::string port_path;
    std::string device_id;
    std::string version_string;  // :GVN# response, captured for logging/diagnostics
};

struct OnStepProbeWaits {
    std::chrono::milliseconds boot{};
    std::chrono::milliseconds retry{};
};

// Opening the serial port can reset the controller before the first :GVP#.
inline constexpr OnStepProbeWaits kDefaultOnStepProbeWaits{.boot = std::chrono::seconds(2),
                                                           .retry = std::chrono::seconds(1)};

std::vector<OnStepPortInfo> enumerate_onstep_ports(const catalog::AttachedDeviceRoots& roots = {},
                                                   OnStepProbeWaits waits = kDefaultOnStepProbeWaits);

/// OnStepX numbers its releases from 10 (`:GVN#` "10.23a"); OnStep 4.x and older are below it.
bool is_onstepx_version(const std::string& version);

/// The USB descriptor tokens of a OnStep mount adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& onstep_usb_tokens();

/**
 * @brief Connection type for the OnStep protocol wrapper.
 *
 * Serial: the USB port. Network: a TCP command channel of a Wi-Fi or Ethernet
 * OnStepX (ESP32, or the Smart Web Server add-on), host and port typed in by
 * the user (#2220); auto-detect never scans the network. Both follow decision
 * 0009: a removed node, or a TCP hangup or refused connect, is a lost link at
 * once.
 */
enum class ConnectionType : std::uint8_t { Serial, Network };

struct ConnectionInfo {
    ConnectionType type = ConnectionType::Serial;

    // Serial connection
    std::string port_path;
    int baud_rate = 9600;  // OnStep default per INDI reference driver

    // Network connection. 9998 is a persistent channel: OnStepX closes a client
    // of the standard channel, 9999, 2 s after accepting it, while 9996-9998
    // extend that on every byte read (Serial_IP_Wifi.cpp, af1d26bf). A port
    // outside 1-65535 is refused at connect.
    std::string host;
    int tcp_port = 9998;

    // Per-command response timeout, and the TCP connect's wait (0 or less: 5000)
    int response_timeout_ms = 5000;
};

struct Position {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
};

struct AltAz {
    double altitude_degrees = 0.0;
    double azimuth_degrees = 0.0;
};

// The firmware's horizon and overhead limits (:Gh#, :Go#), whole degrees.
// OnStepX accepts -30..30 and 60..90; 90 overhead means no overhead limit.
struct AltitudeLimits {
    double horizon_degrees = 0.0;
    double overhead_degrees = 90.0;
};

/**
 * @brief The mount type letter of :GU#. OnStepX writes exactly one of E, K, A or L before the pier-side letter
 * (Status.command.cpp); OnStep 4.x writes E, K or A (Command.ino). Unknown is a frame with no type letter (no frame
 * yet; no supported firmware omits it, so the driver's AlignmentMode throws on it).
 */
enum class MountType : std::uint8_t { Unknown, GermanEquatorial, Fork, AltAz, AltAlt };

/**
 * @brief Mount status decoded from the :GU# extended status string.
 *
 * side_of_pier: -1 = unknown/not reported, 0 = pier east ('T'), 1 = pier west
 * ('W'). 'E' in :GU# is the mount type (GEM), not the pier side (#1217).
 * mount_type: the mount-type letter (OnStepX writes 'E' GEM, 'K' fork, 'A' alt-az, 'L' alt-alt; OnStep 4.x the
 * same except 'L'; the uppercase letters appear nowhere else in the reply). Unknown when the reply has no type.
 * is_gem: mount_type is GermanEquatorial (the letter is 'E'); false for the other types and when the
 * reply has no type letter.
 * Some OnStep/OnStepX firmware revisions omit the pier-side character from
 * :GU# entirely (see .github/instructions/onstep.instructions.md) — callers must fall back to an
 * hour-angle computation when side_of_pier is -1.
 */
struct MountStatus {
    bool is_tracking = false;
    bool is_slewing = false;
    bool is_parked = false;
    bool is_at_home = false;
    // 'g' in :GU#: a guide move is running (OnStepX guide.active(): a
    // :Mn#/:Ms#/:Me#/:Mw# move, so a MoveAxis, and also a home or spiral
    // guide; not a pulse guide). Firmware without the letter never sets it.
    bool is_guide_active = false;
    // 'h': a home is running (Home state HS_HOMING). 'I': a park is running.
    bool is_homing = false;
    bool is_parking = false;
    // 'G': a pulse guide is running. While it runs OnStepX drops 'g' even
    // when a MoveAxis is still running on the other axis.
    bool is_pulse_guide_active = false;
    int side_of_pier = -1;
    MountType mount_type = MountType::Unknown;
    bool is_gem = false;
    // The tracking-rate letter OnStepX writes into :GU# (Status.command.cpp, af1d26bf): '(' lunar (1), 'O' solar
    // (2), 'k' King (3), none sidereal (0). The letters appear ONLY while tracking compensation is off; with it on
    // (`tracking_compensation`: 'r' refraction or 't' OnTrack model) the frame carries no rate letter, and
    // `tracking_rate` is 0 without saying the rate is sidereal. OnStep 4.x never writes a rate letter.
    int tracking_rate = 0;
    bool tracking_compensation = false;
    // The pulse-guide rate digit, the third character from the end of :GU# ('0' + pulseRateSelect, then the guide
    // rate digit and the error digit; OnStepX Status.command.cpp, OnStep 4.x Command.ino), or -1 when that
    // character is not a digit.
    int pulse_guide_rate_select = -1;
    // 'F': a park failed (OnStepX PS_PARK_FAILED, the park-sense check; OnStep 4.x ParkFailed), in place of p/I/P.
    bool is_park_failed = false;
    // 'w': a GOTO waits at home for the user (the meridian-flip pause-at-home setting; OnStepX goTo.isHomePaused(),
    // OnStep 4.x waitingHome). The park and home bound does not run while it shows (#2296).
    bool is_waiting_at_home = false;
    // The general error code, the last character of :GU# ('0' + code, 0-15, so 10-15 are ':' to '?'; OnStepX
    // Limits::errorCode(), OnStep 4.x generalError), or -1 when the reply does not end with the three code
    // characters (pulse-guide rate, guide rate, error), which reads as no error. See the onstep instructions.
    int general_error = -1;
    std::string raw_status;
};

struct SiteInfo {
    double latitude_degrees = 0.0;
    double longitude_degrees = 0.0;
};

/**
 * @brief Local date/time as reported by/sent to the mount over LX200 commands
 *        (:GL#/:GC#/:GG# and :SG#/:SL#/:SC#). The driver converts to/from UTC.
 */
struct TimeInfo {
    int hour = 0;
    int minute = 0;
    int second = 0;
    int month = 1;
    int day = 1;
    int year = 0;                   // two-digit year (e.g. 25 for 2025), per :SC#
    double utc_offset_hours = 0.0;  // :SG#/:GG#: hours to ADD to local time for UTC, e.g. +5.0 for EST
};

/// The :F<n>T# focuser status (OnStepX Focuser.command.cpp, af1d26bf): 'M' moving or 'S' stopped, then the goto-rate
/// digit.
struct FocuserStatus {
    bool moving = false;
    int goto_rate = 0;
};

/// One OnStepX auxiliary feature slot from :GXY<n># (OnStepX Features.command.cpp, af1d26bf): its name (at most 10
/// characters) and its purpose code (Constants.h: 1 switch, 2 analog output, 3 dew heater, 4 intervalometer, 6 hidden
/// switch; :GXY reports a momentary switch, 5, and a cover switch, 7, as 1).
struct AuxFeature {
    std::string name;
    int purpose = 0;
};

/// The :rT# rotator status (OnStepX Rotator.command.cpp, af1d26bf): 'M' moving, or 'S' stopped followed by 'D' while
/// derotation is enabled and 'R' while the derotator is reversed, then the goto-rate digit. The derotation letters are
/// written only while the rotator is stopped.
struct RotatorStatus {
    bool moving = false;
    bool derotating = false;
    bool derotation_reversed = false;
    int goto_rate = 0;
};

/**
 * @brief One link to one OnStep controller: the LX200-derived command set over
 *        its serial port or its TCP command channel.
 *
 * Every OnStep device on a controller (the telescope, a focuser, the rotator, the switch) shares one
 * link, which acquire() hands out (#2223, the iOptron iFR precedent of decision
 * 0017): the first device to connect opens it, later devices join it, and it
 * closes when the last holder lets go. Every exchange holds the link's own lock
 * for its command and reply, so wire turns never interleave; a command whose
 * error code is read next with :GE# holds a Sequence across both. A lost link
 * is lost for every holder (decision 0009). All platform-specific code is hidden
 * using the PIMPL pattern. See .github/instructions/onstep.instructions.md for
 * the command reference.
 */
class OnStepProtocolWrapper {
public:
    /**
     * @brief Join the live link to @p info's controller, or open one (#2223).
     *
     * The key is the serial port (its canonical path) or "host:port". A live
     * link on the key is returned as it is: its line settings and response
     * timeout are the first opener's. A lost one is closed and a fresh link
     * opened in its place; its holders keep it, and its loss reason, until they
     * let go (decision 0009 rule 5). Two connects at once on one key open the
     * port once: the second waits for the first, and a connect on another key
     * waits for neither. A connect also waits for a link whose last holder is
     * still closing it, so it never meets that link's port claim (#3922).
     * @p cancel (the driver's AsyncConnectable::connect_cancel()) ends either
     * wait within 50 ms. Returns null, with the operator-facing reason in
     * @p error, when the open fails or @p cancel is set.
     */
    static std::shared_ptr<OnStepProtocolWrapper> acquire(const ConnectionInfo& info, std::string* error = nullptr,
                                                          const std::atomic<bool>* cancel = nullptr);

    /// A link outside the registry, closed until connect(): what acquire() builds. Tests drive one directly.
    OnStepProtocolWrapper();
    ~OnStepProtocolWrapper();

    /// Opens this link. False, with last_connect_error(), when it cannot; a lost link still open is closed first.
    /// Over TCP @p cancel (the driver's AsyncConnectable::connect_cancel(), #2712) stops the lookup and the
    /// connect within 50 ms.
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    /// Closes this link and forgets its loss reason (the loss stamps stay for consume_*()).
    void disconnect();
    bool is_connected() const;

    /**
     * @brief Holds the link's sequence lock (#2223): the exchanges of the holding thread run back to back, with no
     *        other device's exchange between them.
     *
     * For a command and the :GE# that reads its error code: any later command on the channel replaces the code,
     * a sibling device's poll included. Recursive, so the holder's own exchanges take it again. Take it with no
     * driver state lock held (decision 0016); hold it only for the exchanges that must stay together.
     */
    class Sequence {
    public:
        Sequence() = default;
        explicit Sequence(std::unique_lock<std::recursive_mutex> lock) : lock_(std::move(lock)) {}

    private:
        std::unique_lock<std::recursive_mutex> lock_;
    };
    Sequence hold_sequence();

    /// Operator-facing reason the last connect() returned false (e.g. the
    /// serial port is held by another connected device, #1202); empty when
    /// it gave none.
    std::string last_connect_error() const;

    /**
     * @brief Whether the link is still there (decision 0009, #1241, #2220).
     *
     * False once the link is lost: over serial the configured port path no
     * longer reaches the node opened at connect (adapter unplugged or
     * re-enumerated), or a read or write failed with EIO, ENXIO, ENODEV or
     * EBADF; over TCP the controller closed or reset the connection (a
     * zero-wait poll() of the socket, or a hangup on a read or write). A loss
     * found here closes the port when no exchange holds it. No wire I/O.
     */
    bool link_alive();

    /**
     * @brief The clock the link-loss and last-alive stamps read (decision 0005,
     *        #1378): the telescope's injected TaskClock, set when it takes the
     *        link, so it times the #521 outage on the clock it runs on. Default:
     *        util::default_task_clock(). release_task_clock() puts the default
     *        back if `clock` is still the one set (a telescope letting go). A
     *        change of the clock in use forgets the loss and last-alive
     *        stamps: one taken on another clock means nothing here (#1460).
     */
    void set_task_clock(util::TaskClock& clock);
    void release_task_clock(util::TaskClock& clock);

    /// Why the link was lost, or "" while it is not lost. Cleared by
    /// disconnect() or a successful connect().
    std::string link_lost_reason() const;

    /**
     * @brief Ends the link as lost (decision 0009 point 2, #1414): records
     *        `reason` and the loss time as a pulled adapter does, and closes
     *        the port. For a fault that has stood past
     *        util::kLinkStalenessBound. A no-op when not connected.
     */
    void declare_link_lost(const std::string& reason);

    /// When the link was lost (first detection), read and cleared. Kept
    /// across disconnect() so a reconnect can tell how long the outage was.
    std::optional<std::chrono::steady_clock::time_point> consume_link_lost_at();

    /// The last time the link was confirmed present before the current loss,
    /// read and cleared. The adapter went away after this, so `now` minus it
    /// is an upper bound on the outage even when nothing looked meanwhile.
    std::optional<std::chrono::steady_clock::time_point> consume_last_alive_before_loss();

    /**
     * @brief Get the mount's reported product name.
     *
     * Sends :GVP#. Used both for auto-detect identification (must be
     * "OnStep" or "On-Step") and for driver metadata.
     */
    std::string get_product_name();

    /**
     * @brief Get the mount's firmware version string.
     *
     * Sends :GVN#.
     */
    std::string get_version_number();

    /**
     * @brief Get OnStepX's product description (its PRODUCT_DESCRIPTION build setting).
     *
     * Sends :GVC#. The firmware builder sets it ("the user friendly name for this device";
     * it defaults to the host name). A firmware without the command sends nothing back (an unknown :GV
     * command gets no reply at all), so the read waits out the response timeout.
     */
    std::string get_product_description();

    /**
     * @brief Get OnStepX's coordinate mode (the firmware's MOUNT_COORDS - 1).
     *
     * Sends :GXEE#, which replies with one bare digit and no '#':
     * 0 = observed place (no refraction applied to reported RA/Dec),
     * 1 = topocentric, 2 = topocentric strict (both apply refraction).
     * Returns std::nullopt for any other reply. Only meaningful on OnStepX:
     * legacy OnStep answers an unknown command with "0" too, so callers must
     * check the firmware version first (#1216).
     */
    std::optional<int> get_mount_coords_mode();

    /**
     * @brief Get OnStepX's preferred pier side (:GX96#, '#'-terminated).
     *
     * One letter: 'E' east, 'W' west, 'B' best, 'A' auto (main only; 10.23a has E/W/B). With the meridian flips
     * disabled the firmware answers 'E'. Returns std::nullopt for any other reply. OnStepX only (#2179).
     */
    std::optional<char> get_preferred_pier_side();

    /**
     * @brief Whether OnStepX does meridian flips (:GX94#, '#'-terminated).
     *
     * The reply is "<n>" with the flips on and "<n> N" with them off (n 0 none, 1 east, 2 west).
     * Returns the flips-enabled flag, or std::nullopt for any other reply. OnStepX only (#2179).
     */
    std::optional<bool> get_pier_flips_enabled();

    /**
     * @brief Get a meridian limit in minutes past the meridian (:GXE9# east, :GXEA# west).
     *
     * A whole number of minutes, which may be 0 or negative. std::nullopt for any other reply. OnStepX only.
     */
    std::optional<int> get_meridian_limit_minutes(bool east);

    /**
     * @brief Get an RA-axis limit in whole degrees (:GXEe# minimum, :GXEw# maximum).
     *
     * std::nullopt for any other reply. OnStepX only.
     */
    std::optional<int> get_axis1_limit_degrees(bool maximum);

    /**
     * @brief Whether the mount was built with a tangent arm on axis 2 (:GXEF#, FindHome on such a mount).
     *
     * One bare digit, no '#': '1' or '0'. OnStep 4.x answers it with the frame suppressed (Command.ino); OnStepX gives
     * a numeric reply (Mount.command.cpp, AXIS2_TANGENT_ARM). A firmware without the command answers the
     * unknown-command '0'. Returns std::nullopt for any other reply, or none.
     */
    std::optional<bool> get_tangent_arm();

    /**
     * @brief Whether the mount was built with a sector gear on axis 1 (:GXEG#, FindHome on such a mount).
     *
     * One bare digit, no '#': '1' or '0', OnStepX only (Mount.command.cpp, AXIS1_SECTOR_GEAR); OnStep 4.x answers the
     * unknown-command '0'. Returns std::nullopt for any other reply, or none.
     */
    std::optional<bool> get_sector_gear();

    /**
     * @brief The mount's base slew rate in degrees per second (the park and home bound, #2296).
     *
     * Sends :GX93# (the base slew period in microseconds per step: OnStepX usPerStepBase, Goto.command.cpp; OnStep
     * 4.x maxRateBaseActual, Command.ino) and :GXE4# (axis 1 steps per degree: OnStepX Mount.command.cpp, OnStep 4.x
     * Command.ino), both '#'-terminated, and returns 1e6 / (us per step x steps per degree). std::nullopt when either
     * reply is not a number greater than 0 (a firmware without the command answers '0') or the rate is not finite.
     */
    std::optional<double> get_base_slew_degrees_per_second();

    /**
     * @brief Get current RA/Dec position.
     *
     * Sends :GRa# and :GDe# (OnStep's high-precision reply variants —
     * fractional seconds/arcseconds — rather than :GR#/:GD#'s whole-second
     * resolution, which is too coarse for short PulseGuide pulses).
     */
    Position get_position();

    /**
     * @brief Get current Alt/Az position.
     *
     * Sends :GA# and :GZ#.
     */
    AltAz get_alt_az();

    /**
     * @brief Get the horizon and overhead limits.
     *
     * Sends :Gh# and :Go#.
     */
    AltitudeLimits get_altitude_limits();

    /**
     * @brief Get mount status (tracking/slewing/parked/home/pier side).
     *
     * Sends :GU#.
     */
    MountStatus get_status();

    /**
     * @brief Set target RA.
     *
     * Sends :Sr HH:MM:SS#.
     */
    void set_target_ra(double ra_hours);

    /**
     * @brief Set target Dec.
     *
     * Sends :Sd sDD*MM:SS#.
     */
    void set_target_dec(double dec_degrees);

    /**
     * @brief Slew to the previously set target RA/Dec.
     *
     * Sends :MS# and returns the mount's reply: "0" when it accepted the slew,
     * otherwise the OnStepX refusal digit (1 below the horizon limit ... 9
     * unspecified, see the OnStepX :MS# reference).
     */
    std::string slew_to_target();

    /**
     * @brief GOTO the mount's current RA/Dec on the given side of the pier (:MNe# for 'e', :MNw# for 'w').
     *
     * OnStepX only (10.02g and later). With the flips off it gets the unknown-command "0", read as accepted, so
     * the caller sends it only when CanSetPierSide holds (OnStepX GEM, flips on).
     * The reply is one digit with no '#', read like slew_to_target(): "0" accepted, otherwise the :MS# refusal
     * digit. Neither the targets nor the preferred-side setting change.
     */
    std::string goto_current_position_on_side(char side);

    /**
     * @brief Sync to the previously set target RA/Dec.
     *
     * Sends :CM# and returns the reply: "N/A" when the mount synced, "E1".."E9"
     * when it refused (the :MS# digits, OnStep Command.ino, OnStepX Goto.command.cpp).
     */
    std::string sync_to_target();

    /**
     * @brief Abort any slew in progress on all axes.
     *
     * Sends :Q#.
     *
     * @param drain_ack false over TCP leaves its ack window to the next blind
     *        command or exchange (a stop that is not the last of a run, #3062);
     *        serial always drains.
     */
    void abort_slew(bool drain_ack = true);

    /**
     * @brief Start tracking.
     *
     * With `use_enable_command` (OnStepX) sends :Te#, which starts tracking at the rate already selected
     * (Mount.command.cpp, af1d26bf); :ST sets the rate to sidereal there, which would cancel a lunar, solar or
     * King selection. Otherwise (OnStep 4.x) sends :ST60.164275# as below.
     *
     * The :ST form: sends :ST60.164275# — verified against real OnStep firmware
     * (Command.ino) and live hardware. OnStep's tracking on/off control is
     * :ST[freq]# (set tracking rate in legacy AC-mains-relative Hz), not a
     * dedicated on/off command; 60.164275 = 60.0 * 1.00273790935 solves for
     * an exact 1.0x (sidereal) rate. :To#/:Tn# (this wrapper's first guess,
     * inferred from the INDI driver's tracking-compensation switches) do
     * NOT toggle tracking — confirmed empirically against hardware.
     */
    void start_tracking(bool use_enable_command = false);

    /// @brief OnStepX :Td# (tracking off, as :ST0# does), sent blind. Undoes a start_tracking(true) whose reply is not
    /// read.
    void stop_tracking();

    /**
     * @brief Start or stop tracking and read the mount's answer.
     *
     * Sends what start_tracking() sends, or :ST0# (any rate below 0.1 Hz is TrackingNone), but reads the bare
     * '0'/'1' reply instead of draining it. Returns true when the mount
     * accepted it; on false, get_last_command_error() says why (OnStep 4.x
     * refuses it while slewing). `use_enable_command` sends :Te# instead of the :ST start (OnStepX, see
     * start_tracking()); stopping is :ST0# either way.
     */
    bool set_tracking_checked(bool on, bool use_enable_command = false);

    /**
     * @brief Select the tracking rate (OnStepX): :TQ# sidereal (0), :TL# lunar (1), :TS# solar (2), :TK# King (3).
     *
     * No reply (Mount.command.cpp, af1d26bf), sent blind. Changes neither tracking on/off nor the rate offsets.
     */
    void set_tracking_rate(int rate);

    /**
     * @brief The tracking rate in Hz (:GT#), 0 when the mount is not tracking (Mount.command.cpp, af1d26bf).
     *
     * std::nullopt for a reply that is not a number.
     */
    std::optional<double> get_tracking_rate_hz();

    /**
     * @brief Set a tracking-rate offset (OnStepX): :SXTR,n.n# RA, :SXTD,n.n# Dec, in arcseconds per sidereal
     *        second.
     *
     * Reads the bare '0'/'1' reply; true when accepted (on false, get_last_command_error() says why). The firmware
     * clamps silently to +/-1800, so the caller refuses a value beyond it first.
     */
    bool set_rate_offset_ra(double arcsec_per_sidereal_second);
    bool set_rate_offset_dec(double arcsec_per_sidereal_second);

    /**
     * @brief Read a tracking-rate offset (:GXTR# RA, :GXTD# Dec), arcseconds per sidereal second (8 decimals).
     *
     * std::nullopt for a reply that is not a decimal number (an unknown command answers "0").
     */
    std::optional<double> get_rate_offset_ra();
    std::optional<double> get_rate_offset_dec();

    /**
     * @brief The pulse-guide rate as a multiple of the sidereal rate (:GX90#, "%0.2f"; OnStepX
     *        Guide.command.cpp and OnStep 4.x Command.ino).
     *
     * std::nullopt for a reply that is not a positive decimal number (an unknown command answers "0").
     */
    std::optional<double> get_pulse_guide_rate();

    /**
     * @brief Park the mount at its configured park position.
     *
     * Sends :hP#. Returns true when the mount accepted the park (bare '1');
     * on false, get_last_command_error() says why (OnStepX, OnStep 4.x).
     */
    bool park();

    /**
     * @brief Set the current position as the park position.
     *
     * Sends :hQ#. Returns true when the mount accepted it (bare '1'); on false,
     * get_last_command_error() says why.
     */
    bool set_park();

    /**
     * @brief Unpark the mount.
     *
     * Sends :hR#. Returns true when the mount accepted it (bare '1'); on false,
     * get_last_command_error() says why (11: it was not parked).
     */
    bool unpark();

    /**
     * @brief Seek the mount's home position using its home sensors.
     *
     * Sends :hC#, which has no reply: on OnStepX, get_last_command_error()
     * right after it says whether the home started (checked on the HM-17,
     * OnStepX 10.23a, #1430).
     */
    void find_home();

    /**
     * @brief The error code of the last command on this link (:GE#).
     *
     * OnStepX and OnStep 4.x keep it per serial channel with the same codes
     * (0 no error, 22 mount in motion, 12 no park position set, ...;
     * OnStepX adds 25 for an explicit success: docs/reference/commands.md,
     * OnStep Globals.h CommandErrors). Any later command replaces it, so read
     * it right after the command it is about. Empty when the reply is not a
     * two-digit code (firmware without :GE#); waits at most 1 s.
     */
    std::optional<int> get_last_command_error();

    /**
     * @brief Select the mount's half-max slew rate for :Mn#/:Ms#/:Me#/:Mw#
     *        continuous-motion commands.
     *
     * Sends :RS#. Called once at connect as a safe default; move_axis_start()
     * selects the actual per-call rate via :RA[n.n]#/:RE[n.n]# (an arbitrary
     * custom rate) instead.
     */
    void select_max_slew_rate();

    /**
     * @brief Start continuous motion on one axis at the requested rate.
     *
     * Sends :RA[n.n]# (East/West, RA axis) or :RE[n.n]# (North/South, Dec
     * axis) to set a true arbitrary custom rate in real degrees/second,
     * then :Mn#/:Ms#/:Me#/:Mw# per direction.
     *
     * @param direction 0=North (Dec+), 1=South (Dec-), 2=East (RA+), 3=West (RA-)
     * @param rate_deg_per_sec Requested rate magnitude in degrees/second.
     */
    void move_axis_start(int direction, double rate_deg_per_sec);

    /**
     * @brief Stop continuous motion on one axis.
     *
     * Sends :Qn#/:Qs#/:Qe#/:Qw# per direction.
     *
     * @param direction 0=North, 1=South, 2=East, 3=West
     * @param drain_ack as for abort_slew()
     */
    void move_axis_stop(int direction, bool drain_ack = true);

    /**
     * @brief Hardware pulse guide with mount-side timing.
     *
     * Sends :Mgn####/:Mgs####/:Mge####/:Mgw#### (4-digit zero-padded
     * milliseconds). Fire-and-forget — the mount stops the guide pulse
     * itself after the requested duration.
     *
     * @param direction 0=North, 1=South, 2=East, 3=West
     * @param duration_ms Duration in milliseconds (0-9999)
     */
    void pulse_guide(int direction, int duration_ms);

    /**
     * @brief Get site latitude/longitude.
     *
     * Sends :Gt# and :Gg#.
     */
    SiteInfo get_site_info();

    /**
     * @brief Set site latitude.
     *
     * Sends :St sDD*MM#.
     */
    void set_latitude(double latitude_degrees);

    /**
     * @brief Set site longitude.
     *
     * Sends :Sg sDDD*MM#. Takes the ASCOM East-positive longitude and sends it
     * negated, West-positive, which is what the firmware's sidereal-time
     * formula expects (confirmed on real hardware; see format_longitude()).
     * get_site_info() negates it back on read.
     */
    void set_longitude(double longitude_degrees);

    /**
     * @brief Get local date/time and UTC offset from the mount.
     *
     * Sends :GL#, :GC#, :GG#.
     */
    TimeInfo get_time();

    /**
     * @brief Set local date/time and UTC offset on the mount.
     *
     * Sends :SG#, :SL#, :SC#.
     */
    void set_time(const TimeInfo& info);

    // Low-level protocol access (for advanced use)

    /**
     * @brief Send command and get response.
     *
     * @param command LX200 command (without leading ':' or trailing '#' is
     *        acceptable — both are normalized).
     * @return Response string (without # terminator).
     */
    std::string send_command(const std::string& command, bool require_hash_terminator = true,
                             int timeout_ms_override = 0);

    /**
     * @brief Send command and discard any response, tolerating silence.
     *
     * Many OnStep "blind" commands still ack with a stray byte; this drains
     * whatever arrives within a short window instead of leaving it to
     * corrupt the next command's response framing.
     */
    void send_command_blind(const std::string& command);

    // ── Focuser (OnStepX, #2223). Only the addressed form :F<n>...# with n 1-6 is sent: the controller's active
    // focuser (:FA<n>#), which the handset and the OnStepX web page use, is never changed, and the bare rate preset
    // :F<d># is never sent. Replies from OnStepX Focuser.command.cpp at af1d26bf.

    /// :F<n>T#: "M" or "S" then the goto-rate digit, '#'-terminated. std::nullopt for any other reply, which is what
    /// a controller without focuser n answers (the unknown-command "0").
    std::optional<FocuserStatus> focuser_status(int focuser);
    /// :F<n>g#: the position in steps ("%ld", '#'-terminated). std::nullopt when it does not parse.
    std::optional<long> focuser_position(int focuser);
    /// :F<n>i# / :F<n>m#: the minimum / maximum position in steps. std::nullopt when it does not parse.
    std::optional<long> focuser_min_position(int focuser);
    std::optional<long> focuser_max_position(int focuser);
    /// :F<n>u#: microns per step ("%7.5f"). std::nullopt for anything that is not a number above 0.
    std::optional<double> focuser_microns_per_step(int focuser);
    /// :F<n>t#: the temperature in degrees C ("%3.1f" of the firmware's sensor, which prints "nan" with no probe).
    /// std::nullopt for anything that is not a finite number.
    std::optional<double> focuser_temperature(int focuser);
    /// :F<n>c#: temperature compensation on ('1') or off ('0'), a bare digit. std::nullopt for any other reply.
    std::optional<bool> focuser_temp_comp(int focuser);
    /// :F<n>c0# / :F<n>c1#: a bare '1' accepted or '0' refused (get_last_command_error() says why).
    bool set_focuser_temp_comp(int focuser, bool enabled);
    /// :F<n>s<steps>#: an absolute goto in steps; a bare '1' accepted or '0' refused. std::nullopt when no usable
    /// answer came.
    std::optional<bool> focuser_goto(int focuser, long steps);
    /// :F<n>Q#: stop. No reply (sent blind).
    void focuser_halt(int focuser);

    // ── Rotator (OnStepX, #2221). Replies from OnStepX Rotator.command.cpp at af1d26bf. The derotator commands
    // (:r+#, :r-#, :rP#) and the derotation reverse toggle (:rR#) are never sent.

    /// :GX98#: 'R' rotate only or 'D' rotate and derotate. std::nullopt for anything else: 'N' (no rotator) or the
    /// unknown-command "0" of a firmware without the rotator.
    std::optional<char> rotator_capability();
    /// :rT#: the status, '#'-terminated. std::nullopt for any other reply (the unknown-command "0").
    std::optional<RotatorStatus> rotator_status();
    /// :rG#: the rotator's angle in degrees ("sDDD*MM", whole arcminutes; signed, inside the travel limits).
    /// std::nullopt when it does not parse.
    std::optional<double> rotator_angle();
    /// :rI# / :rM#: the travel limits in whole degrees ("%ld"). std::nullopt when they do not parse.
    std::optional<long> rotator_min_angle();
    std::optional<long> rotator_max_angle();
    /// :rD#: degrees per step ("%7.5f"). std::nullopt for anything that is not a number above 0.
    std::optional<double> rotator_degrees_per_step();
    /// :rS<sDDD*MM:SS>#: an absolute goto to `degrees` (inside the travel limits); a bare '1' accepted or '0' refused
    /// (get_last_command_error() says why). std::nullopt when no usable answer came.
    std::optional<bool> rotator_goto(double degrees);
    /// :rQ#: stop. No reply (sent blind).
    void rotator_halt();

    // ── Auxiliary features (OnStepX, #2222), slots 1-8. Replies from OnStepX Features.command.cpp at af1d26bf.

    /// :GXY0#: one '0'/'1' per slot, slot 1 first ("11010000#"). std::nullopt for anything else (the
    /// unknown-command "0" of a firmware without the features is read as one absent slot, not as nullopt).
    std::optional<std::string> aux_feature_slots();
    /// :GXY<n>#: "name,purpose#". std::nullopt for anything else (a slot that is off answers the bare "0").
    std::optional<AuxFeature> aux_feature(int slot);
    /// :GXX<n>#: the slot's value, the first field of the reply ('#'-terminated; a ',' or ';' ends it, so a dew
    /// heater's zero, span and delta-T and any power telemetry are not read). std::nullopt when it is not a whole
    /// number.
    std::optional<long> aux_feature_value(int slot);
    /// :SXX<n>,V<v>#: a bare '1' accepted or '0' refused (get_last_command_error() says why).
    bool set_aux_feature_value(int slot, long value);

    OnStepProtocolWrapper(const OnStepProtocolWrapper&) = delete;
    OnStepProtocolWrapper& operator=(const OnStepProtocolWrapper&) = delete;

private:
    class Impl;
    std::unique_ptr<Impl> pimpl_;
};

namespace detail {
/// Where the link-loss test hook runs (open-astro#1289).
enum class LinkLossHookPoint : std::uint8_t {
    AliveBeforeRecord,      ///< link_alive(): node found gone, loss not yet recorded; no lock held
    AliveBeforeClose,       ///< link_alive(): loss recorded, port not yet closed; no lock held
    DisconnectBeforeClose,  ///< disconnect_locked(): link marked down, port not yet closed; mutex_ held
    BeforeExchange,         ///< send_command(): before this exchange takes the wire; only a caller's Sequence held
    BeforeLinkRead,         ///< a focuser, rotator or switch is about to read its shared link; no lock of a getter held
    AfterConnectionCheck,   ///< a focuser, rotator or switch member passed its connection check; no lock held
    WriteFailed,            ///< fail_write_locked(): a command's write failed, before the loss checks; mutex_ held
    AcquireFoundLost,       ///< acquire(): the registered link reads lost, before it is closed; no lock held
    AcquireWaits,           ///< acquire(): about to wait for the key's opener or closing link; no lock held
    ReadEndedQuiet,         ///< checked_read(): a serial read ended on silence, before the node check; mutex_ held
};
/// Test hook: lets a test land a Disconnect, a reconnect or a sibling's exchange at the points above.
/// Empty in production.
void set_link_loss_hook(std::function<void(LinkLossHookPoint)> hook);
/// Runs the hook at AfterConnectionCheck: the OnStep focuser, rotator and switch call it at the end of their
/// connection check, so a test can land a Disconnect between that check and the member's read of the connect-time
/// state. Does nothing (and takes no lock) while no hook is set.
void run_connection_check_hook();
/// The same at BeforeLinkRead: between a read's connected flag and the shared link it then asks.
void run_link_read_hook();
/// The live registered link on @p info's key, or null; opens nothing. For tests that inspect a driver's link.
std::shared_ptr<OnStepProtocolWrapper> registered_link_for_testing(const ConnectionInfo& info);
/// Test seam, the shape of the iOptron and SynScan ones (#2753): @p hook sees each command before it is written and
/// returns 0 to write it or an errno to fail that write with, nothing written and the link left up, as a send timeout
/// or EHOSTUNREACH fails on a live link. An empty function clears it. The hook runs under the link's exchange lock and
/// must not call the link.
void set_send_fault_for_testing(std::function<int(const std::string& command)> hook);
/// The read slice over TCP: the drain after a blind command waits it for a first byte and ends after one quiet slice,
/// so each blind command costs at least one slice. Production keeps 200 ms (the socket timeout); a test binary that
/// connects thousands of times sets a shorter one (#3274). Zero puts the production slice back. Real time throughout
/// (decision 0005 rule 6): only the length changes. The serial slice is not affected.
void set_tcp_read_slice_for_testing(std::chrono::milliseconds slice);
}  // namespace detail

}  // namespace alpacacore::vendor::onstep
