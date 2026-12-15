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

// Hardware-free PrimaLuceLab GIOTTO flat field panel behind a pseudo-terminal. The driver opens the pty slave as it
// opens the GIOTTO's USB port; this fake answers the JSON protocol of
// AlpacaCore/external/PrimaLuceLab/GIOTTO-protocol.md, one CRLF-terminated line per request. Every key is unit-wide:
//
//   get MODNAME / SN / SWVERS{SWAPP} / MAX_BRIGHTNESS / LIGHT / BRIGHTNESS / LIGHT_STATUS, several keys in one get
//     answered in one reply (as the rig's GIOTTO answers {"LIGHT":"","BRIGHTNESS":""})
//   set {"BRIGHTNESS":n} -> {"res":{"set":{"BRIGHTNESS":"done"}}}, ERROR outside 0..MAX_BRIGHTNESS
//   set {"LIGHT":1|0}    -> {"res":{"set":{"LIGHT":"done"}}}, or no reply with set_light_replies(false)
// LIGHT_STATUS is "off", "lighting", or "fading" for the next set_fade_reads() reads of it after a LIGHT 1 set or a
// BRIGHTNESS set while lit (the rig's GIOTTO 150 fades for about half a second, one poll); LIGHT 0 is "off" at once.
//   anything else        -> "Error: ..." (the rig's GIOTTO), or {"res":{"<verb>":{"ERROR":"..."}}}

#include <atomic>
#include <cmath>
#include <mutex>
#include <string>

#include "fake_primalucelab_unit.h"

namespace alpacacore::test {

class FakePrimaLuceGiotto : public FakePrimaLuceUnit {
public:
    // As the rig's GIOTTO 150 behind the ALTO-1 answers; its serial number is GIOTTO, the size, the serial.
    FakePrimaLuceGiotto() : FakePrimaLuceUnit("FakePrimaLuceGiotto", "GIOTTO", "GIOTTO15000042", "1.03.09", true) {
        start_reader();
    }
    ~FakePrimaLuceGiotto() override { stop_reader(); }

    /// Sets of a whole value of @p key received, e.g. sets("LIGHT", 1).
    int sets(const std::string& key, int value) const {
        return count("\"set\":{\"" + key + "\":" + std::to_string(value) + "}");
    }

    // --- unit ---
    void set_max_brightness(int max) {
        std::lock_guard<std::mutex> lock(mutex_);
        max_ = max;
    }
    /// False: a LIGHT set is applied and left unanswered (INDI's GIOTTO reads no reply to it).
    void set_light_replies(bool on) { light_replies_.store(on); }
    /// Reads of LIGHT_STATUS a fade lasts (default 1); -1: the panel reads "fading" until set_panel() or LIGHT 0.
    void set_fade_reads(int reads) {
        std::lock_guard<std::mutex> lock(mutex_);
        fade_reads_ = reads;
    }

    // --- panel ---
    bool light() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return light_;
    }
    int brightness() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return level_;
    }
    /// A change the driver did not command (PLAY, the Wi-Fi Virtual HandPad); @p fading starts a fade of
    /// set_fade_reads() reads.
    void set_panel(bool light, int level, bool fading = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        light_ = light;
        level_ = level;
        fade_left_ = light && fading ? fade_reads_ : 0;
    }

private:
    std::string reply_locked(const std::string& req) override {
        const std::string verb = verb_of(req);
        auto value = [&](const std::string& key, const std::string& json) {
            return res(verb, "", "{" + quoted(key) + ":" + json + "}");
        };
        auto error = [&](const std::string& why) { return error_locked(verb, "", why); };
        if (const auto* why = refusal_locked(req)) return error(*why);
        if (verb == "get") {
            // Every key the request names, in one reply; one unknown key refuses the whole request.
            std::string members;
            for (const auto& key : asked_keys(req)) {
                const std::string v = value_locked(key);
                if (v.empty()) return error("unknown key");
                members += (members.empty() ? "" : ",") + quoted(key) + ":" + v;
            }
            if (members.empty()) return error("unknown key");
            return res(verb, "", "{" + members + "}");
        }
        if (verb == "set" && has(req, "\"BRIGHTNESS\"")) {
            const double b = number_after(req, "BRIGHTNESS");
            if (!std::isfinite(b) || b < 0 || b > max_) return error("brightness out of range");
            level_ = static_cast<int>(b);
            if (light_) fade_left_ = fade_reads_;
            return value("BRIGHTNESS", "\"done\"");
        }
        if (verb == "set" && has(req, "\"LIGHT\"")) {
            const double l = number_after(req, "LIGHT");
            if (l != 0.0 && l != 1.0) return error("light out of range");
            light_ = l == 1.0;
            fade_left_ = light_ ? fade_reads_ : 0;
            return light_replies_.load() ? value("LIGHT", "\"done\"") : std::string();
        }
        return error("unknown command");
    }

    std::string value_locked(const std::string& key) {
        if (std::string v = identity_locked(key); !v.empty()) return v;
        if (key == "MAX_BRIGHTNESS") return std::to_string(max_);
        if (key == "LIGHT") return light_ ? "1" : "0";
        if (key == "BRIGHTNESS") return std::to_string(level_);
        if (key != "LIGHT_STATUS") return {};  // unknown
        if (!light_) return "\"off\"";
        if (fade_left_ == 0) return "\"lighting\"";
        if (fade_left_ > 0) --fade_left_;
        return "\"fading\"";
    }

    std::atomic<bool> light_replies_{true};

    int max_ = 114;  // the rig's GIOTTO 150 (2026-12-08)
    bool light_ = false;
    int level_ = 0;
    int fade_reads_ = 1;  // the rig's fade lasts about one 500 ms poll
    int fade_left_ = 0;   // -1: fading until the panel changes
};

}  // namespace alpacacore::test
