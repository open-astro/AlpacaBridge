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

// The Rainbow Astro RST/MC mount wire protocol (HUBO-i controller), over USB serial (FTDI,
// 115200 8N1) or the mount's WiFi access point (TCP 192.168.5.1:7100). Protocol summary and evidence tags:
// AlpacaCore/external/RainbowAstro/RST-protocol.md. Everything below is per the vendor driver and the protocol PDF,
// unconfirmed on hardware unless a line says otherwise.
//
// Framing: commands are ":<letters><args>#"; replies are ":<echoed letters><payload>#" (the payload can hold ':'
// itself, as in ":GR21:12:12.7#" and ":GL04:32:42#"), except :Sr and :Sd, which answer one unterminated '1' that can
// arrive glued to the front of the next frame. The mount also sends unsolicited :MMx# (end of a GoTo), :CHx# (end of
// homing) and :CM...# (alignment) frames at any time, so replies are paired by prefix, never by order, and input is
// never flushed: a flush would eat those frames.
//
// No reader thread: the caller that holds the driver's per-link I/O lock reads until its own reply, and every other
// complete frame goes to a leaf mailbox (take_events()) or is dropped (set echoes, strays). The wrapper never calls
// into the driver. Every command written and every frame read bumps a wire sequence number (Reply::seq,
// MountEvent::seq), so the driver can tell an event or a sample read before a dispatch from one read after it.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/task_clock.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace alpacacore::vendor::rainbowastro {

/// The mount's own access point (RST-protocol.md section 3, WiFi).
inline constexpr const char* kDefaultHost = "192.168.5.1";
inline constexpr int kDefaultTcpPort = 7100;
inline constexpr int kSerialBaud = 115200;  ///< fixed; no config field
/// Connect refuses older firmware (maintainer decision); per-axis stops, :CU1-3, the clock commands and :AU/:AW/:AR
/// all need it. TODO(hardware): the vendor site names 200828 for some models (RST-protocol.md section 9 #3).
inline constexpr int kMinimumFirmware = 200625;
inline constexpr int kDefaultResponseTimeoutMs = 500;
/// Longest frame accepted between ':' and '#'; longer is an overflow (failed exchange, resync on the next ':').
inline constexpr std::size_t kMaxFrameLen = 64;
/// How long after its timeout a reply (or a '1' ack) is still owed: a frame of that reply identity read within it is
/// the late one and is dropped; after it the fence expires (the ZWO mount wrapper's kOwedReplyBoundMs).
inline constexpr std::chrono::milliseconds kOwedReplyBound{600};
/// The reply prefixes the mount sends. A ':' inside an open frame restarts the frame only when the next two bytes are
/// one of these (a torn frame); otherwise it is payload. The vendor driver resyncs on known prefixes the same way.
inline constexpr const char* kReplyPrefixes[] = {"AV", "AT", "AH", "CL", "CT", "CU", "CY", "CG",
                                                 "CP", "Cv", "GR", "GD", "GA", "GZ", "GL", "GC",
                                                 "GG", "Gt", "Gg", "GH", "GY", "MM", "CH", "CM"};

/// The USB descriptor tokens of the mount's adapter (FTDI, 0403), shared with the catalog's USB identity.
const std::vector<std::string>& rainbowastro_usb_tokens();

/// A read-only auto-detect probe of `path`, under one SerialClaimKind::Probe claim: first the SynScan hand controller
/// echo guard at 9600 (util/synscan_handset_probe.h; a port whose handset answers is skipped, since 115200 traffic
/// wedges such a handset), then :AV# alone at 115200 (never :AU/:AW/:AR, never :SPH/:SPE). Returns the firmware
/// (yymmdd) or nullopt when nothing answered like a Rainbow mount. Any firmware counts: Connect refuses an old one.
std::optional<int> probe_rainbowastro_port(const std::string& path, int response_timeout_ms);

/// The Auto scan's serial half, run only at connect, through util::scan_serial_ports (decision 0029): /dev/serial/by-id
/// links whose name carries a rainbowastro_usb_tokens() token, in name order, then the raw ttyUSB and ttyACM nodes in
/// numeric order whose sysfs USB descriptor matches those tokens, each canonical path once. A port another connected
/// device holds is skipped, one a connected Rainbow Astro entry holds is kept unprobed (so every other mount keeps its
/// index), and every free one is probed with probe_rainbowastro_port() concurrently. Returns the canonical paths of the
/// ports that answered or are held by a Rainbow Astro entry, in scan order. `roots` redirects the scan in tests.
std::vector<std::string> scan_rainbowastro_mounts(const catalog::AttachedDeviceRoots& roots = {},
                                                  int response_timeout_ms = kDefaultResponseTimeoutMs);

enum class ConnectionType : std::uint8_t { Serial, Network };

struct ConnectionInfo {
    ConnectionType type = ConnectionType::Serial;
    std::string port_path;                                ///< Serial
    std::string host = kDefaultHost;                      ///< Network
    int tcp_port = kDefaultTcpPort;                       ///< Network; 0 (an out-of-range config) is refused at connect
    int response_timeout_ms = kDefaultResponseTimeoutMs;  ///< per reply and per '1' ack; a test seam, not config
    /// True when Auto chose this endpoint: the identity check then sends only :AV# (no mode-recovery commands), and a
    /// silent :AV# is a stale endpoint that re-scans.
    bool auto_resolved = false;
};

// ── Wire vocabulary ─────────────────────────────────────────────────────────────────────────────────────────────

enum class Axis : std::uint8_t { Primary = 0, Secondary = 1 };  ///< RA, Dec
enum class Direction : std::uint8_t { Positive, Negative };

/// The four speed presets: guide (:Cu0=, :RG#), centering (:Cu1=, :RC#), find (:Cu2=, :RM#), max (:Cu3=, :RS#).
/// Selecting one is global: it applies to both axes (RST-protocol.md section 4 Motion).
enum class RateSlot : std::uint8_t { Guide = 0, Center = 1, Find = 2, Max = 3 };

/// :Ct?# answers. NOT the ASCOM DriveRates order: CT1 is solar and CT2 lunar; CT3 (user) has no ASCOM value.
enum class TrackingRateCode : std::uint8_t { Sidereal = 0, Solar = 1, Lunar = 2, User = 3 };

enum class GotoEnd : std::uint8_t { Done, BelowLimit, AboveLimit, Cancelled, Unknown };  ///< MM 0 / L / U / E
enum class HomeEnd : std::uint8_t { Found, RaFailed, DecFailed, Unknown };  ///< CH (letter O) / 0 (digit) / <

/// One unsolicited frame, as read by whichever exchange met it.
struct MountEvent {
    enum class Kind : std::uint8_t { GotoEnded, HomeEnded, Alignment };
    Kind kind = Kind::GotoEnded;
    GotoEnd goto_end = GotoEnd::Unknown;  ///< GotoEnded
    HomeEnd home_end = HomeEnd::Unknown;  ///< HomeEnded
    std::string payload;                  ///< raw payload, for the log
    std::chrono::steady_clock::time_point read_at{};
    /// The wire sequence when the frame was read. The driver applies an event to a GOTO, Park or FindHome only when it
    /// was read after that operation's :MS#/:MA#/:Ch# write (seq greater than the write's seq).
    std::uint64_t seq = 0;
};

struct Equatorial {
    double ra_hours = 0.0;
    double dec_degrees = 0.0;
};

struct Horizontal {
    double altitude_degrees = 0.0;
    double azimuth_degrees = 0.0;
};

/// :CY# mechanical axis angles: the Dec-axis angle first (RST-protocol.md section 5, Pier side).
/// TODO(hardware): seen on the RST-135 only.
struct AxisAngles {
    double dec_axis_degrees = 0.0;
    double ra_axis_degrees = 0.0;
};

/// :Gt# / :Gg#, longitude converted to east-positive (the wire is West-positive).
struct Site {
    double latitude_degrees = 0.0;
    double longitude_east_degrees = 0.0;
};

/// :GC# + :GL# + :GG#: the mount's local date and time and its UTC offset, east-positive (the wire sign is inverted:
/// GMT+9 reads "-09").
struct MountClock {
    int year = 0;  ///< four digits
    int month = 0;
    int day = 0;
    int seconds_of_day = 0;  ///< local time
    int utc_offset_east_hours = 0;
    std::chrono::system_clock::time_point utc{};
};

/// :CT# temperatures in degrees C (board, RA motor, Dec motor). Diagnostics only (logged, never published).
struct Temperatures {
    double board = 0.0;
    double ra = 0.0;
    double dec = 0.0;
};

/// The outcome of one exchange. NoReply, Malformed and Overflow are failed exchanges (DriverException; only the
/// status poll counts them toward the fault latch). Refused is a lone '0' where a :Sr/:Sd ack was owed (TODO(hardware):
/// whether the mount ever answers it). Cancelled is a Disconnect in progress (NotConnected, no fault, no loss).
/// LinkLost is positive evidence the transport is gone (decision 0009 rule 2a).
enum class ExchangeStatus : std::uint8_t { Ok, NoReply, Refused, Malformed, Overflow, Cancelled, LinkLost, NotOpen };

template <typename T>
struct Reply {
    ExchangeStatus status = ExchangeStatus::NotOpen;
    T value{};
    std::string detail;  ///< why it failed, for the error text and the log; empty when Ok
    /// Wire sequence: of the reply frame for a query, of the write for a command. 0 when nothing was read or written.
    std::uint64_t seq = 0;
    bool ok() const { return status == ExchangeStatus::Ok; }
};

/// A blind command's outcome: Ok once written.
using SendResult = Reply<std::monostate>;

/**
 * One connection to one mount. Not thread-safe by itself: every exchange runs under the caller's per-link I/O lock
 * (decision 0016). Locks inside: a link mutex that guards the transport against close, taken only by the wire calls
 * (exchanges, connect(), disconnect(), declare_link_lost(), clear_interrupt()); the driver makes those only with its
 * I/O lock held and its state mutex released, never under the state mutex. The mailbox mutex (take_events()), the
 * info mutex (firmware(), endpoint_text(), last_connect_error(), last_connect_failure_is_stale()) and the loss latch
 * (link_lost_reason()) are leaves, never held across I/O, so they may be read under the driver's state mutex.
 * interrupt() is lock-free;
 * link_alive() reads atomics and takes only a leaf id mutex around one stat() of the serial node or one zero-wait
 * poll() of the socket (no wire I/O, never the link mutex), so it may be called from any thread. The wrapper never
 * takes a driver lock and never calls into the driver.
 */
class RainbowAstroProtocolWrapper {
public:
    RainbowAstroProtocolWrapper();
    ~RainbowAstroProtocolWrapper();
    RainbowAstroProtocolWrapper(const RainbowAstroProtocolWrapper&) = delete;
    RainbowAstroProtocolWrapper& operator=(const RainbowAstroProtocolWrapper&) = delete;

    // ── Connection ──

    /// Opens the transport (SerialLink claim "Rainbow Astro mount", or an ExclusiveLink NetworkEndpointClaim then a
    /// bounded TCP connect) and runs the identity check: :AV# once; on a silent explicit endpoint :AU#/:AW# and :AR#
    /// 20 ms apart, then :AV# up to 3 tries; never :SPH#/:SPE#. Refuses firmware older than kMinimumFirmware with the
    /// client-facing update text. `cancel` (AsyncConnectable::connect_cancel()) ends any wait. False with
    /// last_connect_error() on failure; the transport is closed then.
    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel = nullptr);
    std::string last_connect_error() const;
    /// True when the last failed connect was a silent :AV# or a refused TCP connect: the endpoint is stale for
    /// util::connect_resolved(). False for a firmware refusal (a re-scan finds the same mount).
    bool last_connect_failure_is_stale() const;

    /// Closes the transport and releases the claims. Idempotent; safe on a lost link. Sends nothing.
    void disconnect();

    /// Raises the read cancel flag: an exchange in flight ends Cancelled within one read slice. Disconnect calls it
    /// before taking the I/O lock; connect() clears it.
    void interrupt();
    /// Lowers the read cancel flag, so a Disconnect can still send the owed pulse turn-offs and preset restores after
    /// it interrupted the exchange in flight. Call with the I/O lock held.
    void clear_interrupt();

    /// The :AV# firmware (yymmdd) of the current connection; 0 when not connected. Info leaf mutex only.
    int firmware() const;
    std::string endpoint_text() const;  ///< "/dev/ttyUSB0" or "192.168.5.1:7100"; info leaf mutex only

    // ── Link health (decision 0009) ──

    /// Lock-free. False once the link was lost (hangup, unplug, write failure) or closed.
    bool link_alive() const;
    std::string link_lost_reason() const;  ///< the loss latch only; never the link mutex
    /// Positive evidence from the driver (a poll's loss verdict): closes the transport, keeps `reason`. Takes the link
    /// mutex: call with the I/O lock held and the driver's state mutex released.
    void declare_link_lost(const std::string& reason);
    /// The loss stamps read this clock (decision 0005); call before connect().
    void set_task_clock(util::TaskClock& clock);

    // ── Unsolicited frames ──

    /// The MM/CH/CM frames read since the last call, oldest first. Takes only the mailbox leaf lock. connect() and
    /// disconnect() clear the mailbox, so no event of an earlier session reaches the next.
    std::vector<MountEvent> take_events();

    // ── Queries (one exchange each; strict parsers: a bad payload is Malformed, never a guessed value) ──

    Reply<double> read_right_ascension();           ///< :GR#, hours in [0, 24)
    Reply<double> read_declination();               ///< :GD#, beyond +-90 mirrored over the pole
    Reply<double> read_altitude();                  ///< :GA#
    Reply<double> read_azimuth();                   ///< :GZ#, [0, 360)
    Reply<bool> read_slewing();                     ///< :CL#, GoTo or park in progress
    Reply<bool> read_tracking();                    ///< :AT#, exactly AT0 / AT1
    Reply<TrackingRateCode> read_tracking_rate();   ///< :Ct?# -> CT0-3 (never confused with :CT#)
    Reply<bool> read_homing();                      ///< :AH#
    Reply<HomeEnd> read_home_result();              ///< :GH#, RST series
    Reply<AxisAngles> read_axis_angles();           ///< :CY#
    Reply<double> read_dec_axis_offset();           ///< :CG3#
    Reply<double> read_rate_preset(RateSlot slot);  ///< :CU0# (D.D) .. :CU3# (DDDD), x sidereal
    Reply<Site> read_site();                        ///< :Gt# + :Gg#; fails when either fails
    Reply<MountClock> read_clock();                 ///< :GC# + :GL# + :GC# (midnight) + :GG#
    Reply<std::string> read_health();               ///< :GY#, diagnostics
    Reply<std::string> read_motor_power();          ///< :CP#, Dec first; diagnostics
    Reply<Temperatures> read_temperatures();        ///< :CT#, diagnostics (RST series)
    Reply<double> read_voltage();                   ///< :Cv#, diagnostics

    // ── Commands ──

    /// :Sr / :Sd, each waiting for its '1' ack (glued or loose), read one byte at a time so a loose '1' ends the wait
    /// at once. Any ack credit left from an earlier command is dropped first, so a late '1' never satisfies this one.
    /// NoReply means no ack and Refused a lone '0': send no :MS#.
    SendResult set_target_ra(double hours);
    SendResult set_target_dec(double degrees);
    SendResult set_target_altitude(double degrees);        ///< :Sa, blind
    SendResult set_target_azimuth(double degrees);         ///< :Sz, blind
    SendResult goto_equatorial();                          ///< :MS#; the outcome arrives later as MM
    SendResult goto_horizontal();                          ///< :MA#; also the host-side park
    SendResult find_home();                                ///< :Ch#; the outcome arrives later as CH
    SendResult sync(double ra_hours, double dec_degrees);  ///< :Ck, blind; the driver confirms with a live read
    SendResult stop_all();                                 ///< :Q#: GoTo, homing, moves, both axes
    SendResult stop_axis(Axis axis);                       ///< :Qe#:Qw# or :Qs#:Qn# (fw >= 200625)
    SendResult select_rate(RateSlot slot);                 ///< :RG# :RC# :RM# :RS#, global
    SendResult move(Axis axis, Direction direction);       ///< :Me# :Mw# :Ms# :Mn#, until stopped
    SendResult set_tracking(bool on);                      ///< :CtA# (also unparks) / :CtL#
    /// :CtR# :CtS# :CtM#. User throws InvalidValue (the driver never selects :CtU#).
    SendResult set_tracking_rate(TrackingRateCode code);
    SendResult write_guide_preset(double times_sidereal);  ///< :Cu0=D.D#; outside 0.1 .. 1.0 throws InvalidValue
    /// :Cu1-3=DDDD#; slot Guide or a value outside 1 .. 9999 throws InvalidValue.
    SendResult write_speed_preset(RateSlot slot, int times_sidereal);
    SendResult set_site_latitude(double degrees);             ///< :St
    SendResult set_site_longitude(double east_degrees);       ///< :Sg, West positive on the wire
    SendResult set_utc_offset(int east_hours);                ///< :SG, sign inverted on the wire
    SendResult set_local_date(int year, int month, int day);  ///< :SC
    SendResult set_local_time(int seconds_of_day);            ///< :SL

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

namespace detail {

// ── Frame assembly (pure; fed bytes by the wrapper, by tests and by fuzzing; not a transport seam) ──────────────

struct RawFrame {
    std::string prefix;   ///< the two echoed letters after ':' ("GR", "MM", "CT", "CG", ...)
    std::string payload;  ///< the rest before '#' ("21:12:12.7", "E", "3+001.2500")
};

/**
 * Splits a byte stream into frames. Outside a frame a '1' credits an owed :Sr/:Sd ack when one is owed (expect_ack())
 * and a '0' then records a refusal; either is junk otherwise, as is any other byte before ':'. A ':' inside an open
 * frame is payload (":GR21:12:12.7#"), unless the next two bytes are one of kReplyPrefixes: then the open bytes were a
 * torn frame (junk) and a new frame starts; up to two bytes after an inner ':' are held to decide. A frame longer than
 * kMaxFrameLen is dropped (overflow) and assembly resumes at the next ':'. Never throws.
 */
class FrameAssembler {
public:
    void feed(std::string_view bytes);
    std::optional<RawFrame> next_frame();
    void expect_ack();        ///< one more '1' is owed
    bool take_ack();          ///< consumes one credited ack
    bool take_refusal();      ///< true once per '0' read while an ack was owed
    void discard_acks();      ///< drops credited acks left from earlier commands (start of every :Sr/:Sd exchange)
    void expire_owed_acks();  ///< an owed ack past kOwedReplyBound: the count drops to 0, a later '1' is junk
    std::size_t owed_acks() const;
    std::size_t take_junk_count();
    bool take_overflow();  ///< true once per dropped overlong frame
    void reset();          ///< at connect and disconnect

private:
    void feed_byte(char c);
    void flush_hold();
    void open_frame(std::string first_bytes);
    void close_frame();
    void append_payload(char c);

    std::string open_;              ///< the bytes of the open frame after its ':'
    std::string inner_colon_hold_;  ///< bytes after an inner ':' while it is undecided (at most two)
    bool in_frame_ = false;
    bool holding_ = false;  ///< an inner ':' was read and is not decided yet
    bool overflow_ = false;
    std::size_t owed_acks_ = 0;
    std::size_t credited_acks_ = 0;
    std::size_t refusals_ = 0;
    std::size_t junk_ = 0;
    std::deque<RawFrame> ready_;
};

/// True for one of kReplyPrefixes.
bool is_reply_prefix(std::string_view two_letters);

/// What the waiter of an exchange accepts. Preset carries the requested slot (a CU frame for another slot is
/// Unexpected, not Malformed).
enum class ReplyShape : std::uint8_t { Any, TrackingRate, Temperatures, Preset };

enum class FrameClass : std::uint8_t { Reply, Event, Echo, Unexpected };

/// Dispatch by prefix and shape. MM/CH/CM are events whatever is pending. A CT frame is a rate (one char 0-3) only
/// when TrackingRate is pending, temperatures ('|' present) only when Temperatures is pending, an echo when it is one
/// letter; never by its first digit (RST-protocol.md section 5 CT collision). A CU or CG frame is the reply only when
/// its first payload digit equals `preset_slot` (the :CU0#..:CU3# slot, the 3 of :CG3#); -1 accepts any digit.
FrameClass classify_frame(const RawFrame& frame, std::string_view pending_prefix, ReplyShape shape,
                          int preset_slot = -1);

/// The identity the owed-reply fence keys on: the prefix, split by shape ("CT/rate", "CT/temp"), by slot ("CU2") and
/// by digit ("CG3"). Two queries that share a prefix never fence each other.
std::string reply_identity(std::string_view prefix, ReplyShape shape, int preset_slot = -1);
/// The identity of a frame as read, by its shape: the same keys reply_identity() gives its waiter.
std::string frame_identity(const RawFrame& frame);

/// A device reply quoted in an error or a log line: control and non-ASCII bytes become '?', cut at 48 characters,
/// so a hostile reply cannot forge log lines (CWE-117) or the client-facing error.
std::string sanitize_for_log(std::string_view text);

/// The MM/CH/CM frame as an event; nullopt for any other prefix.
std::optional<MountEvent> to_event(const RawFrame& frame, std::chrono::steady_clock::time_point read_at);

// ── Command builders (always '.', never '\r' or spaces; rounding carries, never "60") ──

std::string format_target_ra(double hours);                          ///< ":SrHH:MM:SS.S#", wrapped to [0, 24)
std::string format_target_dec(double degrees);                       ///< ":SdsDD*MM:SS.S#", sign from the rounded value
std::string format_target_altitude(double degrees);                  ///< ":SasDD*MM:SS.S#"
std::string format_target_azimuth(double degrees);                   ///< ":SzDDD*MM:SS.S#", folded to [0, 360)
std::string format_sync(double ra_hours, double dec_degrees);        ///< ":CkDDD.DDDsDD.DDD#", RA in degrees
std::string format_site_latitude(double degrees);                    ///< ":StsDD*MM'SS#"
std::string format_site_longitude(double east_degrees);              ///< ":SgsDDD*MM'SS#", + = West
std::string format_utc_offset(int east_hours);                       ///< ":SGsHH#", GMT+9 -> ":SG-09#"
std::string format_local_date(int year, int month, int day);         ///< ":SCMM/DD/YY#"
std::string format_local_time(int seconds_of_day);                   ///< ":SLHH:MM:SS#"
std::string format_guide_preset(double times_sidereal);              ///< ":Cu0=D.D#"
std::string format_speed_preset(RateSlot slot, int times_sidereal);  ///< ":Cu1=0020#"
std::string_view select_rate_command(RateSlot slot);                 ///< ":RG#" ":RC#" ":RM#" ":RS#"
/// ":Me#" RA+, ":Mw#" RA-, ":Ms#" Dec+ (north), ":Mn#" Dec- (south). TODO(hardware): the vendor and the protocol PDF
/// say :Ms# is Dec+ and INDI swaps N/S; verify on a bare mount on both pier sides (RST-protocol.md section 8 #1).
std::string_view move_command(Axis axis, Direction direction);
/// Both directions of the axis: {":Qe#", ":Qw#"} or {":Qs#", ":Qn#"}.
std::pair<std::string_view, std::string_view> stop_commands(Axis axis);
std::string_view tracking_rate_command(TrackingRateCode code);  ///< ":CtR#" ":CtS#" ":CtM#"; "" for User

/// A MoveAxis rate as the mount can carry it: slot 0 in 0.1x steps (x <= 1.0), slots 1-3 in whole x (x > 1.0,
/// max(1, round(x)), slot by band). `encoded` is what goes on the wire; it can differ from the request by up to 33 %
/// (1.5x sent as 2x), which the driver logs at INFO. Pure.
struct MoveRatePlan {
    RateSlot slot = RateSlot::Guide;
    double encoded_times_sidereal = 0.0;
};
MoveRatePlan plan_move_rate(double times_sidereal);

// ── Reply parsers (payload without ':', prefix and '#'; strict: nullopt is "no sample") ──

std::optional<int> parse_firmware(std::string_view payload);           ///< exactly six digits
std::optional<double> parse_ra(std::string_view payload);              ///< "HH:MM:SS(.S)" -> [0, 24)
std::optional<double> parse_signed_dms(std::string_view payload);      ///< sign from the first char; '+', '-' or none
std::optional<double> parse_declination(std::string_view payload);     ///< parse_signed_dms, beyond +-90 mirrored
std::optional<double> parse_azimuth(std::string_view payload);         ///< unsigned, 360 folds to 0
std::optional<double> parse_latitude(std::string_view payload);        ///< parse_signed_dms within +-90
std::optional<double> parse_longitude_east(std::string_view payload);  ///< wire West-positive -> east-positive
std::optional<bool> parse_flag01(std::string_view payload);            ///< exactly "0" or "1"
std::optional<TrackingRateCode> parse_tracking_rate_code(std::string_view payload);
std::optional<Temperatures> parse_temperatures(std::string_view payload);          ///< "<b>|<ra>|<dec>"
std::optional<HomeEnd> parse_home_result(std::string_view payload);                ///< 'O' letter, '0' digit, '<'
std::optional<AxisAngles> parse_axis_angles(std::string_view payload);             ///< "sDDD.DD/sDDD.DD"
std::optional<double> parse_dec_axis_offset(std::string_view payload);             ///< "3sDDD.DDDD" (the CG3 reply)
std::optional<double> parse_rate_preset(std::string_view payload, RateSlot slot);  ///< "0=0.8", "3=1500"
std::optional<double> parse_voltage(std::string_view payload);
/// :GC# "MM/DD/YY" (month 1-12, a day the month has) -> {year (20YY), month, day}.
struct LocalDate {
    int year = 0;
    int month = 0;
    int day = 0;
};
std::optional<LocalDate> parse_local_date(std::string_view payload);
std::optional<int> parse_local_time(std::string_view payload);  ///< :GL# "HH:MM:SS" -> seconds of day (local time)
/// :GG# "sHH" -> east-positive hours: the wire sign is inverted (GMT+9 reads "-09").
std::optional<int> parse_utc_offset(std::string_view payload);
/// The mount clock fields to UTC: local time minus the east-positive offset.
std::optional<MountClock> parse_mount_clock(std::string_view date_payload, std::string_view time_payload,
                                            std::string_view offset_payload);

}  // namespace detail

}  // namespace alpacacore::vendor::rainbowastro
