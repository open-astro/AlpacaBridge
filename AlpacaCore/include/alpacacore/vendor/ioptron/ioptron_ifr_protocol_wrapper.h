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
#include <alpacacore/util/shared_link_registry.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::ioptron {

// The iOptron iFR focuser-rotator (2", 3", 4"): one unit, two ASCOM devices (a
// Focuser and a Rotator) over ONE USB-serial link. Protocol summary and sources
// (iOptron Commander 10.0.2, INDI iafscaa.cpp, rig captures on an iFR 3"):
// AlpacaCore/external/iOptron/iFR-protocol.md.

struct IfrConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyUSB0"; either of the unit's two Type-C ports
};

/// The body size the user picked (config "model": "ifr2", "ifr3" (default), "ifr4"). The user names the unit,
/// as on the iEAF and iEFW; the firmware's own size register (:RI#, 20/30/40) is only compared at connect and a
/// mismatch is logged. Unknown values read as the 3".
struct IfrModel {
    int size_tenths;        // 20, 30 or 40: what :RI# should report
    const char* label;      // "iFR 3\""
    std::int32_t max_step;  // focuser travel in 0.4 um steps (25 mm on the 2"/3", 26 mm on the 4")
};
IfrModel ifr_model_for(std::string_view model);

/// The :DeviceInfo# handshake ("%6d%2d%4d#": position field, model code, build) plus the :FW1# firmware
/// pair ("<6 focuser><6 CAA>#"), read once when the link opens.
struct IfrDeviceInfo {
    std::int32_t model = 0;        // 5 = iAFS + CAA (the iFR); 2 iEAF, 3 iAFS, 4 iAFS without CAA
    std::int32_t build = 0;        // the handshake's last 4 digits ("0100")
    std::string focuser_firmware;  // "260324"
    std::string rotator_firmware;  // "260324"
};

/// True for the iFR's :DeviceInfo# model code (5).
bool is_ifr_model(std::int32_t model);

/// True when the code names a unit this driver cannot drive. An unlisted code is not refused (#2204).
bool ifr_refuses_model(std::int32_t model);

/// :FI# -> "%7d%1d%5d%1d#": position (signed), moving, temperature (Kelvin x 100), direction flag.
struct IfrFocuserStatus {
    std::int32_t position = 0;
    bool moving = false;
    double temperature_c = 0.0;
    int direction = 0;  // the firmware's direction flag, toggled by :FR#; the driver never sends :FR#
};

/// :RI# -> "%10d%1d%9d%1d%2d#": sync offset (signed, 0.01 arcsec), moving, position (0.01 arcsec, the
/// synced angle, 0..360), direction (1 normal, 0 reversed), body size in tenths of an inch (20/30/40).
struct IfrRotatorStatus {
    double position_deg = 0.0;  // synced angle: the ASCOM Position
    double offset_deg = 0.0;    // Position - MechanicalPosition, as the firmware stores it
    bool moving = false;
    bool reversed = false;
    int size_tenths = 0;
};

/// A motion or setting command's one-byte answer (no '#'): '1' accepted, '0' refused (the focuser at an end
/// stop or outside its range), nothing at all within the ack wait.
enum class IfrAck : std::uint8_t { Accepted, Refused, Silent };

/// A serial port that answered the handshake as an iFR (or that a connected iFR session holds).
struct IfrPortInfo {
    std::string port_path;
    std::string device_id;  // by-id symlink name, empty for raw nodes
    IfrDeviceInfo info;     // empty when the port was counted without a probe (held by a connected iFR)
};

/// The auto-detect scan: Prolific candidates from /dev/serial/by-id and raw ttyUSB and ttyACM nodes. Probe with
/// :DeviceInfo# under a probe claim. A port held by a connected iFR session keeps its place without a probe
/// (decision 0017 rule 3). A unit with both cables plugged in shows as two ports here; the drivers pick by index,
/// so the focuser and the rotator of one unit land on the same port.
std::vector<IfrPortInfo> enumerate_ifr_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of a iFR focuser-rotator adapter: the raw-node filter of the scan above
/// matches them, and the catalog registers them as the device's USB identity
/// for the attacheddevices listing (#2312), so the two read one list.
const std::vector<std::string>& ifr_usb_tokens();

/// One port's probe: :DeviceInfo# under a probe claim. True, with @p info filled, unless ifr_refuses_model() refuses
/// the code.
bool probe_ifr_port(const std::string& port_path, IfrDeviceInfo& info);

/**
 * @brief The shared serial session of one iFR: both drivers talk to the unit through it.
 *
 * acquire() returns the live session on the same port when one exists, and otherwise opens the port
 * (util::SerialLink, owner "iOptron iFR") and runs the handshake. The port closes when the last holder drops
 * its pointer, so the focuser and the rotator connect and disconnect independently while sharing one fd.
 *
 * Every exchange runs under the session's I/O lock, the per-link lock of decision 0016; nothing else is held
 * across the wire. A hangup, or EIO/ENXIO/ENODEV/EBADF on a write, loses the link at once for both devices
 * (decision 0009 rule 2): the port is released, link_alive() turns false and the reason is kept for
 * link_fault(). So does a node removed while idle, found by link_alive() itself (issue #3481). The next acquire()
 * then opens a fresh session.
 */
class IfrLink {
public:
    /// Join the live session on @p config's port, or open one. Throws AlpacaException NotConnected with the
    /// operator-facing reason when the port cannot be opened or does not answer as an iFR.
    static std::shared_ptr<IfrLink> acquire(const IfrConnectionConfig& config);

    ~IfrLink();
    IfrLink(const IfrLink&) = delete;
    IfrLink& operator=(const IfrLink&) = delete;

    /// The port as opened (canonical). Fixed for the session's life.
    const std::string& port() const noexcept { return port_; }
    /// The handshake and firmware read at open. Fixed for the session's life.
    const IfrDeviceInfo& info() const noexcept { return info_; }

    /// False once an exchange has seen the port gone, or the device node the session opened is gone (issue #3481:
    /// util::SerialLink::note_unplugged(), no I/O on the fd). Never waits on the I/O lock: the node check releases
    /// the port only when no other thread holds it, else the next holder or liveness read does.
    bool link_alive() const noexcept;
    /// Why the link was lost ("iFR serial link lost (errno N)"), or empty. Never waits on the wire.
    std::string link_fault() const;
    /// Decision 0009 rule 2 for a unit that stays plugged in but stops answering: when @p stale() holds, lose the
    /// link for both devices, release the port and keep @p reason for link_fault(). @p stale runs under the I/O
    /// lock, so no exchange is in flight, and a driver's Connect (which resets its status cache before it joins a
    /// session) cannot interleave: a fresh session is never lost on an old fault. @p stale must take only leaf
    /// locks. True when the link is lost, by this call or before it.
    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason);

    IfrFocuserStatus focuser_status();
    /// :FM%07u#. The caller range-checks; Refused means the firmware would not move that way. @p before_send as in
    /// rotator_move().
    IfrAck focuser_move(std::int32_t position, const std::function<void()>& before_send = {});
    /// :FQ#, on the next wire turn: a stop goes ahead of every other exchange that waits.
    IfrAck focuser_halt();

    IfrRotatorStatus rotator_status();
    /// :RM%09u#, the target in synced degrees [0, 360): the firmware applies its own offset and never crosses
    /// 0/360 of the synced frame. @p before_send runs under the I/O lock right before the command goes out, with no
    /// wait after it, so what it checks still holds when the unit gets the move; when it throws nothing is sent. It
    /// must take only leaf locks and must not call back into this class.
    IfrAck rotator_move(double position_deg, const std::function<void()>& before_send = {});
    /// :RQ#, on the next wire turn, as focuser_halt().
    IfrAck rotator_halt();
    /// True while a stop waits for its wire turn. For tests; never waits.
    bool stop_waiting() const noexcept;
    /// :RY%09u#: Position becomes @p position_deg; the firmware keeps the offset across power loss.
    IfrAck rotator_sync(double position_deg);
    /// :RR0# reversed / :RR1# normal. Mirrors the reported Position.
    IfrAck rotator_set_reverse(bool reversed);
    /// While on, rotator_status() gives a frame read in the normal direction as the reversed one the client left: a
    /// reversed Sync puts the unit in the normal frame for two exchanges, and no getter may see that. Never waits.
    void rotator_serve_reversed(bool on) noexcept;

    struct OpenTag {};
    IfrLink(OpenTag, const IfrConnectionConfig& config);  // opens and handshakes; use acquire()

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
    std::string port_;
    IfrDeviceInfo info_;
};

/// Test seam: forget every registered session (each holder keeps its own pointer). For test isolation only.
void reset_ifr_link_registry_for_testing();

/// Test seams of the session registry; set only while no iFR connects or disconnects.
util::SharedLinkSeams& ifr_link_registry_seams_for_testing();

}  // namespace alpacacore::vendor::ioptron
