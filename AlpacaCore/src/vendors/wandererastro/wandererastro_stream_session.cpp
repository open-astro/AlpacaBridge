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

#include "wandererastro_stream_session.h"

#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_io.h>
#include <errno.h>
#include <termios.h>

#include <algorithm>
#include <array>
#include <string_view>
#include <system_error>
#include <utility>

namespace alpacacore::vendor::wandererastro::detail {

namespace {

// Each read waits at most this long, so the handshake and the reader check their deadline and stop flag at the
// cadence the old VTIME=5 window gave them. The fd is non-blocking (SerialLink), so a retune to VMIN=1/VTIME=0 by
// another program cannot park a read and hang Disconnect (#1202).
constexpr int kReadWindowMs = 500;

// Every WandererAstro model token starts with one of these. The rotator answers only when asked, so its token is not
// expected on a passive listen; it is listed so that a late reply still names it.
constexpr std::array<std::string_view, 4> kProductPrefixes{"WandererCover", "WSFW", "ZXWBPro", "WandererRotator"};
constexpr std::size_t kMaxProductToken = 64;

// 19200 8N1 raw. HUPCL is cleared so DTR stays asserted on close: the CH340 adapter asserts DTR on open, which pulses
// the device's MCU reset line; keeping DTR high across close means a reopen does not reset the controller again.
void configure_line(struct termios& tty) {
    util::make_raw_8n1(tty, B19200);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);  // keep DTR high on close — avoids CH340 MCU reset on reopen
}

std::string loss_reason(int err) { return "Serial link lost (errno " + std::to_string(err) + ")"; }

}  // namespace

StreamSession::StreamSession(util::TaskClock& clock, StreamDevice device) : clock_(clock), device_(std::move(device)) {}

StreamSession::~StreamSession() { disconnect(); }

StreamSession::Handshake StreamSession::handshake(const std::string& port, int timeout_ms,
                                                  std::function<bool(char)> feed, const std::function<bool()>& ready,
                                                  const std::function<bool()>& seed) {
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        // While a session is live (or lost but not yet disconnected) the reader thread may still be joinable;
        // starting another would overwrite it and call std::terminate(). Every failed handshake closes before it
        // returns, so connected_ false means no live thread.
        if (connected_) {
            throw AlpacaException(device_.name + " already connected; call disconnect() first",
                                  AlpacaError::InvalidOperation);
        }
        // SerialLink claims the port before it opens it (a port another connected device holds is refused
        // untouched, a scan's probe is waited for) and holds it exclusively until it closes (#1202).
        std::string error;
        serial_link_ =
            util::SerialLink::open(port, util::SerialClaimKind::Link, device_.serial_owner, configure_line, &error);
        if (!serial_link_) {
            throw AlpacaException(error, AlpacaError::NotConnected);
        }
        tcflush(serial_link_.fd(), TCIOFLUSH);
        port_ = port;
    }
    feed_ = std::move(feed);  // no reader runs before publish()
    product_token_.clear();
    other_product_.clear();
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        device_.clear();
        health_.reset(clock_.now());
        loss_reason_.clear();
    }
    link_lost_.store(false);
    (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)

    // An auto-detect scan's frame lands as a read one would; a seed that is not ready (an SFW frame with no firmware
    // date) stays in the cache until a frame read here replaces it.
    if (seed) {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (seed() && device_.land() && ready()) return Handshake::Ready;
    }

    Handshake result = Handshake::TimedOut;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    for (;;) {
        const auto left =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0) break;
        const Pass pass = read_pass(false, static_cast<int>(std::min<long long>(left, kReadWindowMs)));
        if (pass.ended.has_value()) {
            result = Handshake::HungUp;
            break;
        }
        if (!other_product_.empty()) break;
        if (pass.landed) {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            if (ready()) return Handshake::Ready;
        }
    }
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        device_.clear();
    }
    std::lock_guard<std::mutex> lock(io_mutex_);
    serial_link_.close();  // releases the port's claim with the fd
    if (!other_product_.empty()) {
        // Proof that a remembered port is stale, as in the rotator's handshake. Silence is not (issue #3605).
        throw util::StaleEndpoint(
            "No " + device_.name + " detected on " + port + " (device reported '" + other_product_ + "')",
            AlpacaError::NotConnected);
    }
    return result;
}

// Splits on 'A' itself, not in the device's feed: the cover's feed waits for a line ending, which a moving wheel does
// not send. A CR or LF ends a token without completing it.
void StreamSession::note_product(char ch) {
    if (ch == 'A') {
        const auto starts = [this](std::string_view prefix) { return product_token_.starts_with(prefix); };
        if (!starts(device_.model_prefix) && std::any_of(kProductPrefixes.begin(), kProductPrefixes.end(), starts)) {
            other_product_ = product_token_;
        }
        product_token_.clear();
    } else if (ch == '\r' || ch == '\n' || product_token_.size() >= kMaxProductToken) {
        product_token_.clear();
    } else {
        product_token_ += ch;
    }
}

void StreamSession::publish() {
    std::unique_lock<std::mutex> lock(io_mutex_);
    running_.store(true);
    try {
        reader_thread_ = reader_spawn_([this] { reader_loop(); });
    } catch (const std::system_error& error) {
        // No reader, no session: undo the handshake, or the port stays claimed and every later Connect is refused.
        lock.unlock();
        disconnect();
        throw AlpacaException(device_.name + " could not start its reader thread: " + error.what(),
                              AlpacaError::DriverException);
    }
    connected_ = true;
}

void StreamSession::disconnect() {
    // Disconnected first, so a hangup the reader meets from here on latches nothing and no command writes after the
    // join. The join runs with no lock held: the reader takes io_mutex_ for the fd on every pass.
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        connected_ = false;
    }
    stop_reader();
    std::lock_guard<std::mutex> lock(io_mutex_);
    {
        // The cache goes before the port, so nothing reads a valid status from a session without its port.
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        device_.clear();
        health_.reset(clock_.now());
        loss_reason_.clear();  // decision 0009 point 5: a Disconnect clears the loss reason
    }
    serial_link_.close();  // a no-op after a lost link: the reader released the port
    link_lost_.store(false);
}

bool StreamSession::is_connected() const {
    std::lock_guard<std::mutex> lock(io_mutex_);
    return connected_;
}

std::optional<std::string> StreamSession::link_fault() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!loss_reason_.empty()) {
        return loss_reason_;
    }
    if (!health_.faulted()) {
        return std::nullopt;
    }
    return health_.fault();
}

void StreamSession::send(const std::string& code) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!connected_) {
        throw AlpacaException(device_.name + " not connected", AlpacaError::NotConnected);
    }
    if (link_lost_.load()) {
        throw AlpacaException(device_.name + " link lost; Connect again once the " + device_.unit + " is back",
                              AlpacaError::NotConnected);
    }
    ALPACA_LOG_TRACE("WandererAstro", device_.name + " command: " + code);
    // write_all() loops until the whole payload is written: a short write would drop the terminator and leave the
    // controller with a buffered partial command.
    if (!serial_link_.write_all(code + device_.terminator)) {
        const int err = errno;
        if (serial_link_.lost()) {  // the link's verdict (#2262)
            const std::string reason = loss_reason(err);
            lose_link_locked(reason);
            throw AlpacaException(device_.name + " " + reason, AlpacaError::NotConnected);
        }
        throw AlpacaException("Serial write failed: " + util::errno_string(err), AlpacaError::DriverException);
    }
}

// One read window: a byte, or a timeout, or an error. A hangup (the util::SerialLink verdict, #2262: EIO, ENXIO,
// ENODEV, EBADF) or a fault standing past util::kLinkStalenessBound ends the link; the caller decides what that means.
StreamSession::Pass StreamSession::read_pass(bool on_reader, int window_ms) {
    // Open for the whole pass: handshake() closes only after its last pass, and disconnect() and a lost link close
    // only after the reader stops.
    int fd;
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        fd = serial_link_.fd();
    }
    char ch = 0;
    bool got = false;
    // Bounded by poll(), not VTIME: the loop re-checks its deadline or stop flag every read window even if another
    // program retuned the port to a blocking VMIN=1/VTIME=0 (#1202).
    const ssize_t r = util::tty_read(fd, &ch, 1, window_ms);
    if (r == 1) {
        got = true;
        if (byte_hook_) byte_hook_(ch);
        if (!on_reader) note_product(ch);
    } else if (r < 0) {
        const int err = errno;
        if (util::is_serial_loss_errno(err) &&
            serial_link_.note_error(err)) {  // the link's verdict (#2262); not after our own close
            return Pass{false, loss_reason(err)};
        }
        // Another persistent read error: the read window bounds the no-data path but not errors, so back off to
        // avoid a CPU spin.
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            health_.note_read_error(err);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (auto stale = check_link_silence(fd)) {
        return Pass{false, std::move(stale)};
    }
    if (!got || !feed_(ch)) {
        return Pass{};
    }
    if (on_reader && frame_hook_) frame_hook_();
    bool landed = false;
    bool restored = false;
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (link_lost_.load()) {
            return Pass{};  // a write met the loss: the cache stays cleared
        }
        landed = device_.land();
        restored = landed && health_.on_frame(clock_.now());
    }
    if (restored) {
        ALPACA_LOG_INFO("WandererAstro", device_.log_name + ": serial link restored, status frames are flowing again");
    }
    return Pass{landed, std::nullopt};
}

// Issue #237: latch a link fault after the device's silence limit without a frame. The cache is invalidated and the
// wrapper refuses to serve it until the next frame clears the latch. On the latching pass only, put back the line
// settings if another program retuned the port (#1202): a stream arriving at the wrong baud never times out a read,
// so tty_read()'s own restore would never run. A fault that has stood for util::kLinkStalenessBound is a lost link
// (decision 0009 point 2(b), issue #1988): returns its reason. One clock read per pass serves both checks.
std::optional<std::string> StreamSession::check_link_silence(int fd) {
    std::optional<std::string> latched;
    std::optional<std::string> stale;
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        const auto now = clock_.now();
        latched = health_.check_silence(now, device_.silence_limit());
        if (latched.has_value()) {
            device_.invalidate();
        }
        if (health_.fault_stale(now)) {
            stale = health_.fault();
        }
    }
    if (latched.has_value()) {
        ALPACA_LOG_ERROR("WandererAstro", device_.log_name + ": serial link faulted (" + *latched +
                                              "); cached status is invalid" + device_.fault_note +
                                              " until frames resume");
        util::restore_serial_line_settings(fd);
    }
    return stale;
}

void StreamSession::reader_loop() {
    while (running_.load()) {
        const Pass pass = read_pass(true, kReadWindowMs);
        if (pass.ended.has_value()) {
            end_link_from_reader(*pass.ended);
            break;
        }
    }
    if (link_lost_.load()) {
        // Release the port of a lost link here, on the one thread that reads its fd (decision 0009 point 3). The
        // next handshake() or disconnect() joins this thread.
        std::lock_guard<std::mutex> lock(io_mutex_);
        serial_link_.close();
    }
}

// The reader met a hangup or a fault that stood past the staleness bound. After disconnect() has marked the session
// disconnected nothing latches, and a loss a command write already latched is kept as it is: one reason, one log line.
void StreamSession::end_link_from_reader(const std::string& reason) {
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (connected_ && !link_lost_.load()) {
        lose_link_locked(reason);
    }
}

// Decision 0009 point 3 (issue #1988): the port is gone. Caller holds io_mutex_ and connected_ is true. The cache is
// cleared before link_lost_ is stored, both under state_mutex_, where the reader re-checks link_lost_ before a frame
// lands, so a frame that races the loss never refills the cache. The reader stops and releases the port on its way
// out (it is the only thread reading the fd, so a writer never closes it underneath a read).
void StreamSession::lose_link_locked(const std::string& reason) {
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        device_.clear();
        loss_reason_ = reason;
        // Decision 0009 rule 3: stamped once, on the task clock, by the call that latched the loss. Before the latch
        // shows, so a client that sees the loss and moves time finds the instant it happened.
        link_lost_at_.note(clock_.now());
        link_lost_.store(true);
    }
    running_.store(false);
    ALPACA_LOG_ERROR("WandererAstro", device_.name + " link lost on " + port_ + ": " + reason + " (port released)");
}

void StreamSession::stop_reader() {
    running_.store(false);
    if (reader_thread_.joinable()) {
        reader_thread_.join();
    }
}

}  // namespace alpacacore::vendor::wandererastro::detail
