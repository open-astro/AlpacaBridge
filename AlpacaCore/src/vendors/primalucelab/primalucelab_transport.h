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

// The PrimaLuceLab JSON serial protocol on one port, with no product in it: framing, the vendor driver's reply
// markers, ERR: warning lines, the get retries, late replies, and the decision 0009 loss of the link. The focuser
// link (PrimaLuceLink: ESATTO, SESTO SENSO 3 and the ARCO) and the ALTO link each own one and add their own
// identity checks and commands on top. Private to the PrimaLuceLab vendor.

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "primalucelab_json.h"

namespace alpacacore::vendor::primalucelab::detail {

// The vendor driver reads with a 500 ms timeout; a little more here, for a reply behind an ERR: warning line.
inline constexpr int kReplyTimeoutMs = 1000;
inline constexpr int kHandshakeReadTimeoutMs = 1500;

/// How one product's link names itself: the serial-port owner (decision 0017 rule 4: one owner name per kind of
/// device, so a scan counts only its own kind's ports as siblings), and the words its error messages use.
struct TransportNames {
    const char* owner;   // "PrimaLuceLab" (focuser and ARCO), "PrimaLuceLab ALTO"
    const char* device;  // "PrimaLuceLab focuser", "PrimaLuceLab ALTO": the subject of a failed exchange
    const char* noun;    // "focuser", "ALTO": "Connect again once the <noun> is back"
};

/// No reply by the deadline (a DriverException): silence on the line, as opposed to an answer that refuses the
/// request or lacks the key. A caller that learns a unit's features from its answers must not learn from silence.
class NoReply : public AlpacaException {
public:
    using AlpacaException::AlpacaException;
};

/// {"req":{"<verb>":<body>}} with body {"<node>":<inner>} or, for a unit-wide key, <inner> itself.
std::string request(std::string_view verb, std::string_view node, const std::string& inner);

/// {"<key>":""}: the inner of a get.
std::string get_inner(std::string_view key);

/// A motor's STATUS object: moving while BUSY is 1 or MST is anything but "stop" (a braking ESATTO reads BUSY 0
/// with MST "dec"; INDI watches only MST on the ALTO).
bool motor_status_moving(const json::Value& status);

/// The vendor driver removes #GS!, #GR! and #GW! wherever they appear in a reply line; surrounding CR, LF and
/// spaces go too.
std::string strip_markers(std::string line);

/// MODNAME of the unit on @p port_path, read under a probe claim for @p owner (two tries), or nullopt.
std::optional<std::string> probe_modname(const std::string& port_path, const char* owner);

/// What one product's auto-detect looks for.
struct ScanSpec {
    const char* owner;                       // the probe and sibling owner name
    const std::vector<std::string>* tokens;  // by-id name tokens
    // The raw-node filter: the caller's usb_tty_descriptor_matches() over its own <x>_usb_tokens(), so the catalog's
    // USB identity and the scan read one list (#2312, check_docs_drift.py check 29).
    std::function<bool(const util::UsbTtyDescriptor&)> raw_node_matches;
    const char* what;  // "a PrimaLuceLab focuser": the probe log line's object
    std::function<bool(const std::string& port_path, std::string& modname)> probe;  // true for this product
};

/// Candidates from /dev/serial/by-id and raw /dev/ttyUSB*/ttyACM*, probed concurrently (issue #218). A port a
/// connected link of the same owner holds keeps its place without a probe (decision 0017 rule 3); a port another
/// kind of device holds is skipped.
std::vector<PrimaLucePortInfo> scan_ports(const catalog::AttachedDeviceRoots& roots, const ScanSpec& spec);

/**
 * @brief One open PrimaLuceLab serial port and its exchanges.
 *
 * Every exchange runs under the transport's I/O lock, the per-link lock of decision 0016. A hangup, or a loss errno
 * on a write or read, loses the link at once (decision 0009 rule 2): the port is released, link_alive() turns false
 * and the reason is kept for link_fault(). A device node removed with no exchange under way is found by
 * note_unplugged() instead (issue #3481). Before mark_opened() nothing is latched: a failed handshake closes the
 * port as its owner unwinds.
 */
class Transport {
public:
    explicit Transport(TransportNames names);
    ~Transport();
    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;

    /// Open @p port (115200 8N1, a link claim for the owner name). Throws NotConnected with the registry's reason.
    void open(const std::string& port);
    /// The handshake passed: a hangup its retries absorbed is not a loss, and a loss from now on is latched.
    void mark_opened();
    /// The port is still open (a failed exchange may have closed it).
    bool port_open() const;

    const TransportNames& names() const noexcept { return names_; }
    const std::string& port() const noexcept { return port_; }

    bool link_alive() const noexcept;
    /// Decision 0009 point 2a (issue #3481): when the device node the port was opened on is gone or names another
    /// device, lose the link as an exchange's hangup would (fault util::serial_link_unplugged_text()). No I/O on the
    /// fd, and it only try-locks the I/O lock: the port is released now unless an exchange holds the lock, and then
    /// by the next call that finds it free. Never call it with that lock held (from a stale() callback).
    void note_unplugged() noexcept;
    std::string link_fault() const;
    /// Decision 0009 rule 2 for a unit that stays plugged in but stops answering: when @p stale() holds, lose the
    /// link. @p stale runs under the I/O lock and must take only leaf locks. True when the link is lost.
    bool lose_link_if(const std::function<bool()>& stale, const std::string& reason);

    /// The value at res.get.<node>.<key> (a unit-wide key when @p node is empty). A refusal, a missing key or
    /// silence throws DriverException (silence as NoReply); a lost link NotConnected.
    json::Value get(std::string_view node, std::string_view key, int timeout_ms = kReplyTimeoutMs);

    /// Two values of one node (unit-wide keys when @p node is empty) under one hold of the I/O lock: one request
    /// with both keys where the unit answers it, else one request a key. The first frame of each node finds out
    /// which, and the answer holds.
    std::pair<json::Value, json::Value> get_pair(std::string_view node, std::string_view a, std::string_view b);

    /// A set or cmd: "done" anywhere under res.<verb>.<node> is Accepted, an ERROR or "Error:" is Refused, no reply
    /// within the wait is Silent, any other reply line Unclear, a line of this verb that was skipped because it names
    /// another key included. A hangup is a lost link (NotConnected).
    /// @p before_send runs under the I/O lock right before the request goes out and may take only leaf locks; when it
    /// throws, nothing is sent and the exception reaches the caller (issue #3922).
    PrimaLuceAck command(std::string_view verb, std::string_view node, const std::string& inner,
                         const std::function<void()>& before_send = {});

    /// One request and its reply line, as sent: for a verb with its own reply shape (the SESTO SENSO 3's srv).
    std::string exchange(const std::string& req, int timeout_ms = kReplyTimeoutMs);

private:
    class Io;
    TransportNames names_;
    std::string port_;  // set by open(), before any other thread sees the transport
    std::unique_ptr<Io> io_;
};

}  // namespace alpacacore::vendor::primalucelab::detail
