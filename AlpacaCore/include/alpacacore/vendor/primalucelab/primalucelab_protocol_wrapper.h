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

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::primalucelab {

// A PrimaLuceLab focuser (ESATTO, SESTO SENSO 3) on its USB port, and the ARCO rotator plugged into the
// focuser's rotator port: one serial link, a Focuser on MOT1 and a Rotator on MOT2, JSON requests at 115200
// baud. Protocol summary and sources (PrimaLuceLab's own ASCOM driver 3.7, INDI primalucacommandset.cpp):
// AlpacaCore/external/PrimaLuceLab/ESATTO-ARCO-protocol.md.

struct PrimaLuceConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyUSB0"
};

/// The focuser families this vendor drives. The link refuses any other host.
enum class PrimaLuceFamily : std::uint8_t { Esatto, SestoSenso3 };

/// What one family needs from the driver (vendor driver 3.7 and INDI).
struct PrimaLuceModel {
    PrimaLuceFamily family;
    const char* label;            // "ESATTO", "SESTO SENSO 3": the Name before the unit reports its model
    std::int32_t firmware_floor;  // packed a*10000+b*100+c; the vendor driver refuses a unit below it
};

/// The family of a MODNAME reply, or nullopt for a unit this vendor does not drive (an older SESTO SENSO 2,
/// a GIOTTO panel, anything else).
std::optional<PrimaLuceModel> primalucelab_model_for(std::string_view modname);

/// Microns per focuser step for a MODNAME (the vendor driver's table), or nullopt where it has none (the 2" LP,
/// the SESTO SENSO 3): StepSize is then PropertyNotImplemented.
std::optional<double> primalucelab_step_size_microns(std::string_view modname);

/// "3.05.28" -> 30528 (a*10000+b*100+c, the vendor driver's packing), nullopt when it is not three numbers.
std::optional<std::int32_t> primalucelab_pack_firmware(std::string_view version);

/// True for a packed version the vendor driver accepts for @p model: at or above the floor, or a prototype
/// (10901..10998).
bool primalucelab_firmware_accepted(const PrimaLuceModel& model, std::int32_t packed);

/// The unit's identity, read once when the link opens.
struct PrimaLuceDeviceInfo {
    std::string modname;   // "ESATTO2", as reported
    std::string submodel;  // the SESTO SENSO 3's GET_MODEL_SUBMODEL ("SESTOSENSO3SC"), empty elsewhere
    PrimaLuceModel model{};
    std::string serial;    // SN, empty when the unit does not answer it
    std::string firmware;  // SWVERS.SWAPP, "3.05.28"
};

/// MOT1 or MOT2: position and motion in one read.
struct PrimaLuceFocuserStatus {
    std::int32_t position = 0;  // ABS_POS_STEP
    bool moving = false;        // STATUS: BUSY == 1 or MST != "stop"
};

struct PrimaLuceRotatorStatus {
    double device_degrees = 0.0;  // POSITION_DEG, the ARCO's own frame (-180..+180)
    bool moving = false;
};

/// A set or cmd answer: "done", an ERROR (or "Error:") refusal, nothing within the reply wait, or a reply line that is
/// neither a "done" nor a refusal.
enum class PrimaLuceAck : std::uint8_t { Accepted, Refused, Silent, Unclear };

/// The identity of an ALTO or a GIOTTO, read once at connect.
struct PrimaLuceUnitInfo {
    std::string modname;   // as reported
    std::string serial;    // SN, empty when the unit does not answer it
    std::string firmware;  // SWVERS.SWAPP, empty when the unit does not answer it
};

struct PrimaLucePortInfo {
    std::string port_path;
    std::string device_id;  // by-id symlink name, empty for raw nodes
    std::string modname;    // empty when the port was counted without a probe (held by a connected link)
};

/// Auto-detect: CP210x and PrimaLuceLab-named candidates from /dev/serial/by-id and raw /dev/ttyUSB*/ttyACM*,
/// each probed with MODNAME under a probe claim. A port a connected PrimaLuceLab link holds keeps its place
/// without a probe (decision 0017 rule 3), so the focuser and the rotator of one unit take the same index.
std::vector<PrimaLucePortInfo> enumerate_primalucelab_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of the focuser's USB-UART bridge: the raw-node filter of the scan matches them,
/// and the catalog registers them as the device's USB identity for the attacheddevices listing (#2312).
const std::vector<std::string>& primalucelab_usb_tokens();

/// One port's probe: MODNAME under a probe claim. True, with @p modname set, for a family this vendor drives.
bool probe_primalucelab_port(const std::string& port_path, std::string& modname);

/**
 * @brief The shared serial session of one PrimaLuceLab focuser and its ARCO.
 *
 * acquire() returns the live session on the same port when one exists, and otherwise opens the port
 * (util::SerialLink, owner "PrimaLuceLab"), identifies the unit and runs the vendor driver's connect checks
 * (firmware floor, calibration). The port closes when the last holder drops its pointer, so the focuser and
 * the rotator connect and disconnect independently while sharing one fd.
 *
 * Every exchange runs under the session's I/O lock, the per-link lock of decision 0016. A hangup, or a loss
 * errno on a write or read, loses the link at once for both devices (decision 0009 rule 2): the port is
 * released, link_alive() turns false and the reason is kept for link_fault(). link_alive() also checks that the
 * device node is still there, so a pull with no exchange under way loses the link too (issue #3481). It only
 * try-locks the I/O lock, never waits on it, and must not be called with it held (a lose_link_if() stale() callback).
 */
class PrimaLuceLink {
public:
    /// Join the live session on @p config's port, or open one. Throws AlpacaException NotConnected with the
    /// operator-facing reason when the port cannot be opened, does not answer as a PrimaLuceLab focuser, runs
    /// firmware below the vendor's floor, or needs calibration.
    static std::shared_ptr<PrimaLuceLink> acquire(const PrimaLuceConnectionConfig& config);

    ~PrimaLuceLink();
    PrimaLuceLink(const PrimaLuceLink&) = delete;
    PrimaLuceLink& operator=(const PrimaLuceLink&) = delete;

    const std::string& port() const noexcept { return port_; }
    const PrimaLuceDeviceInfo& info() const noexcept { return info_; }

    bool link_alive() const noexcept;
    std::string link_fault() const;
    /// Decision 0009 rule 2 for a unit that stays plugged in but stops answering: when @p stale() holds, lose the
    /// link for both devices. @p stale runs under the I/O lock and must take only leaf locks. True when the link
    /// is lost, by this call or before it.
    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason);

    // --- Focuser (MOT1) ---
    PrimaLuceFocuserStatus focuser_status();
    /// CAL_MAXPOS: the travel the last calibration found, 0 when the unit has none.
    std::int32_t focuser_max_position();
    /// Temperature in degC: the external probe when one is plugged in (EXT_T above -120), else the motor's
    /// NTC_T; nullopt when the unit answers neither.
    std::optional<double> focuser_temperature();
    /// GOTO (the vendor driver's move); a unit that refuses it is sent INDI's MOVE_ABS {"STEP":n} instead, and
    /// keeps getting MOVE_ABS for the rest of the session. The caller clamps to 0..MaxStep.
    /// @p before_send runs under the I/O lock right before each of the two commands goes out, with no wait after it, so
    /// what it checks still holds when the unit gets the move; when it throws nothing more is sent. It must take only
    /// leaf locks and must not call back into this class.
    PrimaLuceAck focuser_goto(std::int32_t position, const std::function<void()>& before_send = {});
    PrimaLuceAck focuser_stop();
    /// A get of ABS_POS, its value unused: after MOT_STOP an ESATTO (3.05.28) keeps every position key on a stale
    /// value until this get, and reads the real stop from then on (#3599). On a SESTO SENSO 3 ABS_POS is in
    /// encoder units, so it is never a position. Throws as get() does.
    void focuser_refresh_position();

    // --- ARCO (MOT2) ---
    /// The unit-wide ARCO enable flag: true when the rotator port is on.
    bool arco_enabled();
    /// ARCO_SN, empty when the unit does not answer it.
    std::string arco_serial();
    PrimaLuceRotatorStatus rotator_status();
    /// MOVE_ABS DEG, @p device_degrees in the ARCO's frame (-180..+180). @p before_send as in focuser_goto().
    PrimaLuceAck rotator_move(double device_degrees, const std::function<void()>& before_send = {});
    PrimaLuceAck rotator_stop();

    struct OpenTag {};
    PrimaLuceLink(OpenTag, const PrimaLuceConnectionConfig& config);  // opens and checks; use acquire()

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
    std::string port_;
    PrimaLuceDeviceInfo info_;
    std::atomic<bool> move_abs_{false};         // this unit refused GOTO and took MOVE_ABS
    std::atomic<int> external_probe_skips_{0};  // EXT_T reads to skip: no probe was plugged in at the last look
};

/// Test seam: forget every registered session (each holder keeps its own pointer).
void reset_primalucelab_link_registry_for_testing();

/// Test seams of the session registry; set only while no PrimaLuceLab focuser or ARCO connects or disconnects.
util::SharedLinkSeams& primalucelab_link_registry_seams_for_testing();

}  // namespace alpacacore::vendor::primalucelab
