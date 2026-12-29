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

// The SVBONY SV242 focuser wire protocol (AlpacaCore/external/SVBONY-SV242/SV242-protocol.md): binary frames
// "21 AB LEN CMD data CK" at 115200 8N1. The frame helpers are pure and know nothing of the transport, so a second
// transport (the focuser also has Wi-Fi) can use them as they are; the wrapper class owns the serial link and holds
// every wait the wire needs (decision 0005 rule 6).

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/util/serial_link.h>

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::svbony {

/// The request codes this driver sends (byte 3). A reply repeats the code, or carries Error.
enum class Sv242Command : std::uint8_t {
    Temperature = 0x09,
    Version = 0x0A,
    Stop = 0x0B,
    MoveTo = 0x0C,
    Config = 0x0F,
    IsMoving = 0x14,
    Diagnostics = 0x15,
    Error = 0xEE,
};

struct Sv242Frame {
    std::uint8_t command = 0;
    std::string data;
};

/// The Config (0F) reply, the parts the driver uses.
struct Sv242Config {
    std::int32_t position = 0;
    std::int32_t max_position = 0;
    std::uint8_t state = 0;  ///< kSv242State*
};
inline constexpr std::uint8_t kSv242StateMoving = 1;
inline constexpr std::uint8_t kSv242StateFault = 2;

/// The whole request frame for @p command.
std::string sv242_request(Sv242Command command, const std::string& data = {});
/// @p value as the protocol's 4 big-endian bytes.
std::string sv242_int32(std::int32_t value);

/// Takes the first valid frame out of @p buffer into @p out and returns 0, dropping whatever came before it (boot
/// text, a damaged frame). With no whole frame there, returns how many more bytes to read before trying again.
std::size_t sv242_take_frame(std::string& buffer, Sv242Frame& out);

std::optional<Sv242Config> sv242_parse_config(const std::string& data);
/// "major.minor.patch"; nullopt when the reply is too short.
std::optional<std::string> sv242_parse_version(const std::string& data);
/// Degrees Celsius; nullopt for the "no reading" value.
std::optional<double> sv242_temperature_c(std::uint32_t raw);
/// What a Diagnostics (15) reply says is wrong, for example "stall, over-current"; empty when it names nothing.
std::string sv242_fault_text(const std::string& data);

/// USB descriptor and by-id tokens of the focuser's serial bridge.
const std::vector<std::string>& sv242_usb_tokens();

/// Opens @p port_path as a probe and asks for the firmware version, the only request it sends. Nullopt when no SV242
/// answers.
std::optional<std::string> probe_sv242_port(const std::string& port_path);

struct Sv242PortInfo {
    std::string port_path;
    std::string by_id_name;  ///< empty for a raw node
    std::string firmware;    ///< empty for a port a connected SV242 holds
};
std::vector<Sv242PortInfo> enumerate_sv242_ports(const catalog::AttachedDeviceRoots& roots = {});

/// One SV242 over its serial port. Each call is one exchange under the link's I/O lock. A call throws NotConnected on
/// a closed or lost link and DriverException when the focuser gives no usable answer.
class Sv242ProtocolWrapper {
public:
    Sv242ProtocolWrapper() = default;
    ~Sv242ProtocolWrapper() { disconnect(); }
    Sv242ProtocolWrapper(const Sv242ProtocolWrapper&) = delete;
    Sv242ProtocolWrapper& operator=(const Sv242ProtocolWrapper&) = delete;

    /// Opens the port and returns the firmware version. Writes no setting.
    std::string connect(const std::string& port_path);
    void disconnect();
    /// Lock-free: false once an exchange has met a dead port, until the next connect() or disconnect().
    bool link_alive() const noexcept { return !link_.lost(); }

    Sv242Config read_config();
    bool is_moving();
    std::optional<double> read_temperature();
    std::string read_fault();
    void stop();
    /// Throws UnconfirmedCommand when the request went out and no answer came: the motor may be running.
    void move_to(std::int32_t position);

private:
    std::string exchange(Sv242Command command, const std::string& data = {});

    std::mutex io_mutex_;
    util::SerialLink link_;
};

}  // namespace alpacacore::vendor::svbony
