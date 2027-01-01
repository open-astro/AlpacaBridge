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

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::alnitak {

/// Highest >Bxxx level.
inline constexpr int kAlnitakMaxBrightness = 255;

/// One product of Optec's "Alnitak Generic Commands" (Rev 44): the two-digit id every reply carries says what the
/// device has. A DIY ArduinoFlatBox reports 99 unless its sketch was changed.
struct AlnitakModel {
    int product_id;
    const char* name;  // brand and model (decision 0024)
    bool has_cover;
    bool has_light;
};

/// The model of @p product_id, or nullptr for an id Optec's command list does not name.
const AlnitakModel* find_alnitak_model(int product_id);

/// The cover digit of the >S reply.
enum class AlnitakCover : std::uint8_t { Neither = 0, Closed = 1, Open = 2, TimedOut = 3 };

/// One poll of the device (>S, and >J when it has a light).
struct AlnitakStatus {
    bool motor_running = false;
    bool light_on = false;
    AlnitakCover cover = AlnitakCover::Neither;
    int brightness = 0;  // the stored level, also while the light is off
};

struct AlnitakConnectionConfig {
    std::string serial_port;      // e.g. "/dev/ttyACM0"
    int reply_timeout_ms = 1500;  // a busy ArduinoFlatBox can wait 1 s on a partial line before it reads on
    // How long a connect asks >P until the device answers: an Uno restarts when its port opens. Under ConformU's 5 s
    // Connect limit. TODO(alnitak): measure the boot on a real board.
    int connect_bound_ms = 4000;
};

/// What the connect handshake learned.
struct AlnitakIdentity {
    const AlnitakModel* model = nullptr;
    std::string firmware;      // the >V digits; empty when the device does not answer >V
    bool opened_port = false;  // false when the connect reused the port kept from the session before
};

/**
 * @brief The three characters after "*<letter><id>" when @p line is a reply to @p letter, else nullopt.
 *
 * @p line is one reply with its LF. Optec fills unused places with the letter O and other devices with zeros, so the
 * caller reads them only where the command defines digits (S, J, B, V). @p product_id receives the id.
 */
std::optional<std::string> parse_alnitak_reply(const std::string& line, char letter, int& product_id);

/// The @p text digits as a number, or nullopt when one is not a digit.
std::optional<int> parse_alnitak_number(const std::string& text);

/// USB descriptor tokens of genuine Arduino boards, shared by the scan and the catalog's attached-device identity
/// (issue #2312).
const std::vector<std::string>& alnitak_usb_tokens();

struct AlnitakPortInfo {
    std::string port_path;
    int product_id = 0;  // 0 when a connected sibling holds the port (not probed)
};

/// Ports that answer >P as an Alnitak device, in scan order. Opening a port can restart the board behind it.
std::vector<AlnitakPortInfo> enumerate_alnitak_ports(const catalog::AttachedDeviceRoots& roots = {});

/**
 * @brief Serial protocol wrapper for devices that speak the Alnitak generic commands (9600 8N1).
 *
 * A request is '>', a letter, three characters and CR; a reply is '*', the letter, the product id, three characters
 * and LF. The ArduinoFlatBox drops whatever follows a command in its buffer, so one exchange is on the wire at a time.
 *
 * disconnect() keeps a healthy port open: opening it restarts an Uno, and a restarted ArduinoFlatBox reports its cover
 * closed wherever it is. release_port(), a lost link, a failed connect, another port and the destructor close it.
 *
 * One mutex serialises the wire; the loss verdict is the util::SerialLink's and never waits on an exchange.
 */
class AlnitakProtocolWrapper {
public:
    AlnitakProtocolWrapper();
    ~AlnitakProtocolWrapper();

    AlnitakProtocolWrapper(const AlnitakProtocolWrapper&) = delete;
    AlnitakProtocolWrapper& operator=(const AlnitakProtocolWrapper&) = delete;

    /// Open the port, or reuse the one kept from the last session, and ask >P until the device answers.
    AlnitakIdentity connect(const AlnitakConnectionConfig& config);
    /// End the session. A healthy port stays open and reserved; false when there is none to keep.
    bool disconnect();
    /// Close the port after a lost link or a refused connect. Keeps the loss reason for link_fault().
    void release_port();

    /// False once an exchange saw the port gone (decision 0009 rule 2). Lock-free.
    bool link_alive() const noexcept;
    /// The loss reason, kept until the next connect or disconnect; empty when none.
    std::string link_fault() const;

    AlnitakStatus get_status();
    /// Throws UnconfirmedCommand when the command went out and no reply came: the cover may be moving.
    void move_cover(bool open);
    /// on: >Bxxx then >L, so the panel never lights at the level before; off: >D.
    void set_light(bool on, int brightness);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::alnitak
