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

#include <alpacacore/vendor/svbony/svbony_sv241_protocol_wrapper.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_read.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <termios.h>
#endif

namespace alpacacore::vendor::svbony {

namespace {

constexpr std::uint8_t kStart = 0x24;  // '$'

// A reply is read until the line has been quiet this long after its first byte. At 115200 baud a 14-byte reply takes
// about 1.2 ms, so a gap this long means the box has finished; it also gathers boot text that runs on.
constexpr std::chrono::milliseconds kReplyIdleGap{20};
// The most bytes one read keeps (boot text included). Past it the read is noise.
constexpr std::size_t kMaxReadBytes = 512;

// The vendor driver sleeps 3 ms after a Set before it clears its buffers; a read-back follows ours, so give the box
// a little longer to apply the output.
constexpr std::chrono::milliseconds kSetSettle{10};
constexpr std::chrono::milliseconds kBootRetry{100};
constexpr std::chrono::milliseconds kReadbackRetry{50};
constexpr std::chrono::milliseconds kWarmupRetry{500};

// A restart's boot text: the ESP32 starts printing within this long of the lines dropping, and the banner ends it. A
// line quiet this long ends the read early (a firmware that prints no banner); none lasts past the bound. On the rig
// the whole text (464 bytes) came within 3 s.
constexpr std::chrono::milliseconds kBootFirstByte{1500};
constexpr std::chrono::milliseconds kBootQuiet{1000};
constexpr std::chrono::milliseconds kBootBound{6000};
constexpr std::size_t kMaxBootBytes = 4096;
constexpr std::int32_t kClimatePlaceholder = 25600;

std::int32_t big_endian_int32(const std::vector<std::uint8_t>& b, std::size_t at) {
    const std::uint32_t u = (static_cast<std::uint32_t>(b[at]) << 24) | (static_cast<std::uint32_t>(b[at + 1]) << 16) |
                            (static_cast<std::uint32_t>(b[at + 2]) << 8) | static_cast<std::uint32_t>(b[at + 3]);
    return static_cast<std::int32_t>(u);
}

double round_to(double value, int decimals) {
    const double scale = std::pow(10.0, decimals);
    return std::round(value * scale) / scale;
}

#ifndef _WIN32
void configure_line(struct termios& tty, speed_t speed) {
    util::make_raw_8n1(tty, speed);
    // A close leaves both lines where they are (low), so it sends the box no reset edge.
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
}

// The running rate. On a CH340 a change to it from B0 raises DTR and RTS.
void configure_running(struct termios& tty) { configure_line(tty, B115200); }

// B0: ch341 drops both lines and keeps the CH340 at its last real rate, and the next open raises neither.
void configure_parked(struct termios& tty) { configure_line(tty, B0); }

void drop_lines(util::SerialLink& link) {
    // Both lines in one request, so the box never sees one without the other.
    int lines = TIOCM_DTR | TIOCM_RTS;
    if (::ioctl(link.fd(), TIOCMBIC, &lines) != 0) {
        const int err = errno;
        // A pty (the tests' fake) has no modem lines. Anything else is worth a line in the log, not a refusal.
        ALPACA_LOG_DEBUG(kSv241SerialOwner,
                         "Could not drop DTR/RTS on " + link.path() + ": " + util::errno_string(err));
    }
}

// Both lines are high (the box is held in reset) and the CH340 runs at 115200: hold, drop them, park at B0 and read
// the boot text.
Sv241Boot finish_reset(util::SerialLink& link) {
    Sv241Boot boot;
    boot.reset = true;
    std::this_thread::sleep_for(kSv241ResetHold);
    tcflush(link.fd(), TCIOFLUSH);
    drop_lines(link);
    if (!link.reconfigure(configure_parked)) {
        boot.err = errno;
        boot.dead = link.lost() || util::is_serial_loss_errno(boot.err);
        return boot;
    }
    std::string text;
    const auto start = std::chrono::steady_clock::now();
    const auto bound = start + kBootBound;
    auto quiet_until = start + kBootFirstByte;
    while (!sv241_parse_banner(text) && text.size() < kMaxBootBytes) {
        const auto now = std::chrono::steady_clock::now();
        const auto until = std::min(quiet_until, bound);
        if (now >= until) break;
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::IdleGap;
        spec.idle_gap = kReplyIdleGap;
        spec.skip.clear();
        spec.max_len = kMaxBootBytes - text.size();
        spec.first_byte_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(until - now);
        const util::ReadResult r = util::read_until(link, spec, until);
        if (r.outcome == util::ReadOutcome::LinkDead) {
            boot.dead = true;
            boot.err = r.err;
            return boot;
        }
        if (r.bytes.empty()) break;
        text += r.bytes;
        quiet_until = std::chrono::steady_clock::now() + kBootQuiet;
    }
    boot.boot_text = sv241_looks_like_boot_text(text);
    boot.banner = sv241_parse_banner(text).value_or("");
    return boot;
}

// The result is a by-value parameter its callers leave at its default: a local returned by NRVO leaves its exception
// cleanup alone on the closing brace, which gcov counts as a line no test runs (#2896).
std::string hex(const std::string& bytes, std::string out = {}) {
    static const char* digits = "0123456789ABCDEF";
    const std::size_t n = std::min<std::size_t>(bytes.size(), 32);
    for (std::size_t i = 0; i < n; ++i) {
        const auto c = static_cast<unsigned char>(bytes[i]);
        if (i != 0) out += ' ';
        out += digits[c >> 4];
        out += digits[c & 0x0F];
    }
    if (bytes.size() > n) out += " ...";
    return out;
}

bool write_request(util::SerialLink& link, const std::array<std::uint8_t, kSv241RequestLength>& request, int* err) {
    if (link.write_all(request.data(), request.size())) return true;
    *err = errno;
    return false;
}

// open_sv241_link()'s second half, on the link by value for the same reason as hex(). @p saved_b0 is a reference: the
// open that sets it is the argument beside it, and arguments are evaluated in no fixed order.
util::SerialLink settle_sv241_open(util::SerialLink link, const bool& saved_b0, const std::string& port_path,
                                   Sv241Boot* boot, std::string* error) {
    if (!link) return link;
    if (saved_b0) {
        tcflush(link.fd(), TCIOFLUSH);
        return link;
    }
    *boot = finish_reset(link);
    if (boot->dead || boot->err != 0) {
        if (error != nullptr) {
            *error =
                "The SV241's port " + port_path + " failed while the box restarted: " + util::errno_string(boot->err);
        }
        link.close();
    }
    return link;
}
#endif

}  // namespace

std::uint8_t sv241_checksum(const std::uint8_t* bytes, std::size_t n) {
    unsigned sum = 0;
    for (std::size_t i = 0; i < n; ++i) sum += bytes[i];
    // By 255, not 256 (issue #3349), and a sum of exactly 255 too: the box ignores 0xFF for it (rig, 2026-12-09).
    return static_cast<std::uint8_t>(sum % 255);
}

std::array<std::uint8_t, kSv241RequestLength> sv241_request(Sv241Command command, std::uint8_t p1, std::uint8_t p2) {
    std::array<std::uint8_t, kSv241RequestLength> frame{
        kStart, static_cast<std::uint8_t>(kSv241RequestLength), static_cast<std::uint8_t>(command), p1, p2, 0};
    frame[5] = sv241_checksum(frame.data(), 5);
    return frame;
}

bool sv241_reply_valid(const std::vector<std::uint8_t>& reply, Sv241Command command, std::size_t length) {
    if (reply.size() != length || length < 4) return false;
    if (reply[0] != kStart || reply[1] != length) return false;
    if (reply[2] != static_cast<std::uint8_t>(command)) return false;
    return sv241_checksum(reply.data(), length - 1) == reply[length - 1];
}

std::optional<std::int32_t> sv241_parse_value(const std::vector<std::uint8_t>& reply, Sv241Command command) {
    if (!sv241_reply_valid(reply, command, kSv241ValueReplyLength)) return std::nullopt;
    return big_endian_int32(reply, 3);
}

std::optional<Sv241Outputs> sv241_parse_status(const std::vector<std::uint8_t>& reply) {
    if (!sv241_reply_valid(reply, Sv241Command::Status, kSv241StatusReplyLength)) return std::nullopt;
    Sv241Outputs out;
    for (int i = 0; i < kSv241SwitchedPorts; ++i) {
        out.ports[static_cast<std::size_t>(i)] = reply[3 + static_cast<std::size_t>(i)] != 0;
    }
    // A byte above 253 is outside the documented range; it is served clamped, so it always sits in [Min, Max].
    out.adjustable_raw = std::min<int>(reply[10], kSv241RawMax);
    out.pwm1_raw = std::min<int>(reply[11], kSv241RawMax);
    out.pwm2_raw = std::min<int>(reply[12], kSv241RawMax);
    return out;
}

std::optional<std::vector<std::uint8_t>> sv241_find_reply(const std::string& bytes, Sv241Command command,
                                                          std::size_t length) {
    if (bytes.size() < length) return std::nullopt;
    // From the end: a reply follows whatever noise came before it.
    for (std::size_t start = bytes.size() - length + 1; start-- > 0;) {
        std::vector<std::uint8_t> window(bytes.begin() + static_cast<std::ptrdiff_t>(start),
                                         bytes.begin() + static_cast<std::ptrdiff_t>(start + length));
        if (sv241_reply_valid(window, command, length)) return window;
    }
    return std::nullopt;
}

bool sv241_looks_like_boot_text(const std::string& bytes) {
    // The ESP32 boot ROM prints "ets Jun  8 2016 ...", "rst:0x1 (POWERON_RESET)", "load:0x3fff0030,len:...". The
    // vendor driver looks for "rst", "load", "len" and "ets"; the longer forms here keep a binary reply that happens
    // to hold "ets" from counting.
    for (const char* marker : {"rst:", "load:", "ets ", "boot:"}) {
        if (bytes.find(marker) != std::string::npos) return true;
    }
    return false;
}

std::optional<std::string> sv241_parse_banner(const std::string& text) {
    const std::size_t at = text.find("SV241");
    if (at == std::string::npos) return std::nullopt;
    std::string out;
    std::size_t pos = at;
    for (int line = 0; line < 3; ++line) {
        const std::size_t end = text.find('\n', pos);
        if (end == std::string::npos) return std::nullopt;  // not complete yet
        std::string part = text.substr(pos, end - pos);
        while (!part.empty() && (part.back() == '\r' || part.back() == ' ')) part.pop_back();
        if (!out.empty()) out += ' ';
        out += part;
        pos = end + 1;
    }
    // Printable ASCII only: it is shown in the device description.
    for (char& c : out) {
        if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) > 0x7E) c = '?';
    }
    return out;
}

bool sv241_is_startup_placeholder(Sv241Command command, std::int32_t raw) {
    switch (command) {
        case Sv241Command::InputVoltage:
        case Sv241Command::Power:
            return raw == 0;
        case Sv241Command::AmbientTemp:
        case Sv241Command::Humidity:
        case Sv241Command::LensTemp:
            return raw == kClimatePlaceholder;
        default:
            return false;
    }
}

namespace {
template <typename Reading>
auto& sensor_field(Reading& r, Sv241Sensor sensor) {
    switch (sensor) {
        case Sv241Sensor::InputVoltage:
            return r.input_volts;
        case Sv241Sensor::Power:
            return r.power_watts;
        case Sv241Sensor::AmbientTemp:
            return r.ambient_temp_c;
        case Sv241Sensor::Humidity:
            return r.humidity_percent;
        case Sv241Sensor::LensTemp:
        default:
            return r.lens_temp_c;
    }
}
}  // namespace

double& Sv241Reading::value(Sv241Sensor sensor) { return sensor_field(*this, sensor); }

double Sv241Reading::value(Sv241Sensor sensor) const { return sensor_field(*this, sensor); }

double sv241_input_volts(std::int32_t raw) { return raw / 100.0; }
double sv241_lens_temp_c(std::int32_t raw) { return raw / 100.0 - 255.5; }
double sv241_ambient_temp_c(std::int32_t raw) { return raw / 100.0 - 254.0; }
double sv241_humidity_percent(std::int32_t raw) { return raw / 100.0 - 254.0; }

double sv241_power_watts(std::int32_t raw, double input_volts) {
    return (15.57 * round_to(raw / 100.0 * input_volts, 2) + 269.39) / 1000.0;
}

double sv241_adjustable_volts(int raw) { return raw * kSv241AdjustableMaxVolts / kSv241RawMax; }

double sv241_adjustable_served_volts(int raw) {
    return std::round(sv241_adjustable_volts(raw) / kSv241AdjustableServedStep) * kSv241AdjustableServedStep;
}

int sv241_adjustable_raw(double volts) {
    const long raw = std::lround(volts * kSv241RawMax / kSv241AdjustableMaxVolts);
    return static_cast<int>(std::clamp<long>(raw, 0, kSv241RawMax));
}

#ifndef _WIN32
util::SerialLink open_sv241_link(const std::string& port_path, util::SerialClaimKind kind, Sv241Boot* boot,
                                 std::string* error) {
    *boot = Sv241Boot{};
    bool saved_b0 = false;
    // Keep B0 when it is the saved speed: the open raised no line, and the CH340 still runs at its last real rate.
    auto configure = [&saved_b0](struct termios& tty) {
        saved_b0 = cfgetospeed(&tty) == B0;
        configure_line(tty, saved_b0 ? B0 : B115200);
    };
    return settle_sv241_open(util::SerialLink::open(port_path, kind, kSv241SerialOwner, configure, error), saved_b0,
                             port_path, boot, error);
}

Sv241Boot sv241_reset(util::SerialLink& link) {
    tcflush(link.fd(), TCIOFLUSH);
    if (link.reconfigure(configure_running)) return finish_reset(link);
    Sv241Boot boot;
    boot.err = errno;
    boot.dead = link.lost() || util::is_serial_loss_errno(boot.err);
    return boot;
}

Sv241Exchange sv241_exchange(util::SerialLink& link, Sv241Command command, std::size_t reply_length) {
    Sv241Exchange out;
    tcflush(link.fd(), TCIFLUSH);
    if (!write_request(link, sv241_request(command), &out.err)) {
        out.dead = link.lost();
        return out;
    }
    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::IdleGap;
    spec.idle_gap = kReplyIdleGap;
    spec.skip.clear();  // binary
    spec.max_len = kMaxReadBytes;
    spec.first_byte_timeout = kSv241ReplyTimeout;
    const auto deadline = std::chrono::steady_clock::now() + kSv241ReplyTimeout + std::chrono::milliseconds(500);
    const util::ReadResult r = util::read_until(link, spec, deadline);
    if (r.outcome == util::ReadOutcome::LinkDead) {
        out.dead = true;
        out.err = r.err;
        return out;
    }
    out.reply = sv241_find_reply(r.bytes, command, reply_length);
    if (!out.reply && !r.bytes.empty()) {
        out.boot_text = sv241_looks_like_boot_text(r.bytes);
        out.noise = hex(r.bytes);
    }
    return out;
}

// Each exit returns a temporary, for the same reason as hex().
Sv241Exchange sv241_send_set(util::SerialLink& link, std::uint8_t channel, std::uint8_t value) {
    tcflush(link.fd(), TCIFLUSH);
    int err = 0;
    if (!write_request(link, sv241_request(Sv241Command::Set, channel, value), &err)) {
        return Sv241Exchange{std::nullopt, link.lost(), err, false, {}};
    }
    std::this_thread::sleep_for(kSetSettle);
    return Sv241Exchange{};
}

Sv241Exchange sv241_read_status(util::SerialLink& link) {
    return sv241_exchange(link, Sv241Command::Status, kSv241StatusReplyLength);
}

Sv241ReadAll sv241_read_all(util::SerialLink& link) {
    Sv241ReadAll out;
    Sv241Reading reading;
    struct ValueRead {
        Sv241Command command;
        const char* what;
    };
    // The vendor driver's order: voltage first, so the power conversion has it.
    constexpr ValueRead kValues[] = {{Sv241Command::InputVoltage, "input voltage"},
                                     {Sv241Command::Power, "power"},
                                     {Sv241Command::AmbientTemp, "ambient temperature"},
                                     {Sv241Command::Humidity, "humidity"},
                                     {Sv241Command::LensTemp, "lens temperature"}};
    auto fail = [&out](const Sv241Exchange& ex, const std::string& what) {
        out.dead = ex.dead;
        out.err = ex.err;
        out.boot_text = ex.boot_text;
        if (ex.dead) {
            out.failure = "the port went away reading the " + what + " (errno " + std::to_string(ex.err) + ")";
        } else if (ex.err != 0) {
            out.failure = "writing the " + what + " request failed: " + util::errno_string(ex.err);
        } else if (!ex.noise.empty()) {
            out.failure = "no valid reply to the " + what + " request (got " + ex.noise + ")";
        } else {
            out.failure = "no reply to the " + what + " request";
        }
        return out;
    };
    for (const auto& v : kValues) {
        const Sv241Exchange ex = sv241_exchange(link, v.command, kSv241ValueReplyLength);
        const auto raw = ex.reply ? sv241_parse_value(*ex.reply, v.command) : std::nullopt;
        if (!raw) return fail(ex, v.what);
        const bool startup = sv241_is_startup_placeholder(v.command, *raw);
        auto mark = [&reading, startup](Sv241Sensor s) { reading.startup[static_cast<std::size_t>(s)] = startup; };
        switch (v.command) {
            case Sv241Command::InputVoltage:
                reading.input_volts = sv241_input_volts(*raw);
                mark(Sv241Sensor::InputVoltage);
                break;
            case Sv241Command::Power:
                reading.power_watts = sv241_power_watts(*raw, reading.input_volts);
                mark(Sv241Sensor::Power);
                // The power is converted with the voltage: a placeholder voltage makes it one too.
                if (reading.startup[static_cast<std::size_t>(Sv241Sensor::InputVoltage)]) {
                    reading.startup[static_cast<std::size_t>(Sv241Sensor::Power)] = true;
                }
                break;
            case Sv241Command::AmbientTemp:
                reading.ambient_temp_c = sv241_ambient_temp_c(*raw);
                mark(Sv241Sensor::AmbientTemp);
                break;
            case Sv241Command::Humidity:
                reading.humidity_percent = sv241_humidity_percent(*raw);
                mark(Sv241Sensor::Humidity);
                break;
            case Sv241Command::LensTemp:
            default:
                reading.lens_temp_c = sv241_lens_temp_c(*raw);
                mark(Sv241Sensor::LensTemp);
                break;
        }
    }
    const Sv241Exchange status = sv241_read_status(link);
    const auto outputs = status.reply ? sv241_parse_status(*status.reply) : std::nullopt;
    if (!outputs) return fail(status, "output state");
    reading.outputs = *outputs;
    out.reading = reading;
    return out;
}
#endif

void sv241_wait_boot_retry() { std::this_thread::sleep_for(kBootRetry); }

void sv241_wait_readback_retry() { std::this_thread::sleep_for(kReadbackRetry); }

void sv241_wait_warmup_retry() { std::this_thread::sleep_for(kWarmupRetry); }

}  // namespace alpacacore::vendor::svbony
