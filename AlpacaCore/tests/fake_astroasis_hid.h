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

#include <alpacacore/vendor/astroasis/astroasis_hid_transport.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::test {

// Scripted HID device (open-astro#294). Answers the wire protocol the wrapper
// speaks and counts transactions per command. The state is shared so a test
// keeps a handle after handing the transport to the driver.
struct FakeHidState {
    std::mutex mutex;
    int status_reads = 0;  // cmd 0x32
    int config_reads = 0;  // cmd 0x30 / 0x3a
    int moves = 0;         // cmd 0x36
    int halts = 0;         // cmd 0x37
    int position = 1234;
    bool moving = false;
    bool dead = false;         // reads time out, as a pulled cable does
    bool removed = false;      // write and read error out, as a vanished hidraw node does
    bool read_fails = false;   // writes succeed but reads error out
    bool fail_config = false;  // MaxStep (0x30) goes unanswered
    bool fail_status = false;  // the state poll (0x32) goes unanswered
    bool fail_move = false;    // the device moves (0x36) but the reply is lost
    bool fail_halt = false;    // the device stops (0x37) but the reply is lost
    int closes = 0;
    int opens = 0;                            // open() calls that returned true
    bool close_throws = false;                // the next close() throws once, after counting (no hidapi close can)
    std::int32_t internal_adc = 2048;         // 0x32 reply: the board NTC's raw 12-bit ADC count
    std::uint32_t external_raw = 0x80000000;  // 0x32 reply: the probe's raw 1/16 degC count; 0x80000000 is none
    std::uint8_t external_detected = 0;       // 0x32 reply: the probe's temperatureDetection flag
    int move_target = -1;                     // the last Move's (0x36) target as the wire carried it
    int reply_bytes = 0;                      // a read returns this many bytes when > 0 (a short report)
    bool wrong_echo = false;                  // replies echo a command other than the one sent
    bool move_reports_moving = true;          // the device reports "moving" after a Move (0x36)
    std::uint32_t handshake_nonce = 0;        // the last handshake's (0x11) 4 payload bytes, in host order
    std::vector<std::uint8_t> last_out;       // the last report write() was handed, all `length` bytes
    std::vector<std::size_t> read_lengths;    // the buffer length of every read() call, in order
    bool write_returns_zero = false;          // write() answers as usual but returns 0 bytes written
    // Opt-in: a Move (0x36) travels to its target at this many steps per second, worked out from steady_clock when
    // the device is asked, instead of leaving `position` alone. 0 (the default) keeps the scripted behaviour.
    // TODO: replace the stand-in rates callers set with the measured Oasis focuser speed.
    int travel_rate = 0;
    int travel_target = 0;
    std::chrono::steady_clock::time_point travel_stamp = std::chrono::steady_clock::now();
    std::uint8_t gate_cmd = 0;  // hold this command's exchange open until released
    bool gate_entered = false;  // the gated exchange reached the gate
    std::condition_variable cv;
    std::vector<std::uint8_t> pending;

    // Moves `position` along the Move for the time since the last look and clears `moving` on arrival. Caller holds
    // `mutex`.
    void advance_travel() {
        if (travel_rate <= 0 || !moving) return;
        const auto now = std::chrono::steady_clock::now();
        const auto step = static_cast<int>(std::chrono::duration<double>(now - travel_stamp).count() * travel_rate);
        if (step == 0) return;  // keep the stamp so a fast poll does not lose the fraction of a step
        travel_stamp = now;
        const int remaining = travel_target - position;
        if (std::abs(remaining) <= step) {
            position = travel_target;
            moving = false;
        } else {
            position += remaining > 0 ? step : -step;
        }
    }

    int transactions() {
        std::lock_guard<std::mutex> lock(mutex);
        return status_reads + config_reads + moves + halts;
    }
};

class FakeHidTransport final : public alpacacore::vendor::astroasis::AstroasisHidTransport {
public:
    explicit FakeHidTransport(std::shared_ptr<FakeHidState> state) : state_(std::move(state)) {}

    bool open(const std::string&) override {
        std::lock_guard<std::mutex> lock(state_->mutex);
        ++state_->opens;
        return true;
    }
    void close() override {
        std::lock_guard<std::mutex> lock(state_->mutex);
        ++state_->closes;
        if (state_->close_throws) {
            state_->close_throws = false;
            throw std::runtime_error("FakeHidTransport: scripted close failure");
        }
    }

    int write(const std::uint8_t* data, std::size_t length) override {
        std::unique_lock<std::mutex> lock(state_->mutex);
        if (state_->removed) return -1;
        state_->last_out.assign(data, data + length);
        const std::uint8_t cmd = data[1];
        std::vector<std::uint8_t> resp;
        auto be32 = [&resp](std::uint32_t v) {
            for (int shift = 24; shift >= 0; shift -= 8) resp.push_back(static_cast<std::uint8_t>(v >> shift));
        };
        resp.push_back(state_->wrong_echo ? static_cast<std::uint8_t>(cmd ^ 0xFF) : cmd);
        switch (cmd) {
            case 0x11:
                std::memcpy(&state_->handshake_nonce, data + 3, sizeof(state_->handshake_nonce));
                resp.insert(resp.end(), {1, 0});
                break;
            case 0x10:
                resp.push_back(4);
                be32(0);
                break;
            case 0x32:
                ++state_->status_reads;
                hold_gate(lock, cmd);
                state_->advance_travel();
                if (state_->fail_status) break;
                resp.push_back(14);
                be32(static_cast<std::uint32_t>(state_->internal_adc));
                be32(state_->external_raw);
                resp.push_back(state_->external_detected);
                resp.push_back(state_->moving ? 1 : 0);
                be32(static_cast<std::uint32_t>(state_->position));
                break;
            case 0x30:
                ++state_->config_reads;
                if (state_->fail_config) break;
                resp.push_back(18);
                be32(0xFFFFFFFF);
                be32(50000);
                resp.insert(resp.end(), 10, 0);
                break;
            case 0x3a:  // the newer firmware's config layout: counted, never answered (this fake is the older one)
                ++state_->config_reads;
                break;
            case 0x36:
                ++state_->moves;
                state_->move_target = static_cast<int>((std::uint32_t{data[3]} << 24) | (std::uint32_t{data[4]} << 16) |
                                                       (std::uint32_t{data[5]} << 8) | data[6]);
                state_->advance_travel();
                state_->moving = state_->move_reports_moving;
                if (state_->travel_rate > 0) {
                    state_->travel_target = state_->move_target;
                    state_->travel_stamp = std::chrono::steady_clock::now();
                }
                hold_gate(lock, cmd);
                if (state_->fail_move) break;
                resp.insert(resp.end(), {1, 0});
                break;
            case 0x37:
                ++state_->halts;
                state_->advance_travel();
                state_->moving = false;
                hold_gate(lock, cmd);
                if (state_->fail_halt) break;
                resp.insert(resp.end(), {1, 0});
                break;
            default:
                break;
        }
        state_->pending = std::move(resp);
        return state_->write_returns_zero ? 0 : static_cast<int>(length);
    }

    int read(std::uint8_t* data, std::size_t length, int) override {
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->read_lengths.push_back(length);
        if (state_->removed || state_->read_fails) return -1;
        if (state_->dead || state_->pending.empty()) {
            state_->pending.clear();
            return 0;
        }
        std::memset(data, 0, length);
        std::memcpy(data, state_->pending.data(), state_->pending.size());
        state_->pending.clear();
        if (state_->reply_bytes > 0) return std::min(state_->reply_bytes, static_cast<int>(length));
        return static_cast<int>(length);
    }

private:
    // Blocks the exchange of the gated command until the test clears gate_cmd.
    void hold_gate(std::unique_lock<std::mutex>& lock, std::uint8_t cmd) {
        if (state_->gate_cmd != cmd) return;
        state_->gate_entered = true;
        state_->cv.notify_all();
        state_->cv.wait(lock, [this] { return state_->gate_cmd == 0; });
    }

    std::shared_ptr<FakeHidState> state_;
};

// ---- hidapi (astroasis_hidapi_stubs.cpp) ----
//
// The production transport and the bus scan call hidapi itself, which no interface seam reaches, so
// astroasis_hidapi_stubs.cpp defines the hidapi C symbols the wrapper calls (hid_init, hid_enumerate,
// hid_free_enumeration, hid_open_path, hid_close, hid_write, hid_read_timeout) and the wrapper linked into the binary
// calls them instead of the shared library, as zwo_asiair_stubs.cpp does for libgpiod. Unlike that stub, this one
// forwards nothing: no test may reach a real hidraw node, so the default bus is empty, as on a host with no focuser.
// The definitions live in that one .cpp because an extern "C" override defined in two files of one binary is a
// duplicate symbol.
//
// A device on the bus answers through a FakeHidTransport over its own FakeHidState, so the protocol and its knobs are
// the ones above. Like hidapi it lists only the VID:PID asked for and opens only a listed path. It is harsher where
// they differ: I/O on a handle it did not give out (or already closed) fails with -1, and it counts live enumerations
// and handles so a case can check that every hid_enumerate is freed and every hid_open_path closed.
//
// KNOWN PARITY GAPS (prefer closing a gap):
// - hid_open_path does not call hid_init, as hidapi's does; HidapiTransport::open calls hid_init first anyway.
// - a hid_device_info carries only the path, the VID and the PID; the strings are null.
// - hid_enumerate lists the bus even when hid_init failed (hidapi's returns null), so a missing init check shows.
// - close_throws is for a FakeHidTransport a case holds; on a stub device it would throw out of hid_close.

struct HidapiStubDevice {
    std::string path;  // empty: the entry is listed with a null path
    std::shared_ptr<FakeHidState> state = std::make_shared<FakeHidState>();
    unsigned short vendor_id = 0x338F;  // the Oasis focuser's VID:PID
    unsigned short product_id = 0xA0F0;
};

// The bus for one case: the constructor puts these devices on it, the destructor empties it again.
class HidapiStubBus {
public:
    explicit HidapiStubBus(std::vector<HidapiStubDevice> devices = {}, bool init_fails = false);
    ~HidapiStubBus();
    HidapiStubBus(const HidapiStubBus&) = delete;
    HidapiStubBus& operator=(const HidapiStubBus&) = delete;
};

// hid_enumerate lists not yet passed to hid_free_enumeration.
int hidapi_stub_live_enumerations();
// hid_open_path handles not yet passed to hid_close.
int hidapi_stub_open_handles();

}  // namespace alpacacore::test
