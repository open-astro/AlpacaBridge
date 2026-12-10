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

#include <PlayerOnePW.h>

#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::test::fake_playerone_pw_c {

struct Slot {
    std::string alias;
    int focus_offset = 0;
};

struct Wheel {
    PWProperties properties{};
    std::vector<Slot> slots;
    bool listed = true;
    bool open = false;
    bool firmware_error = false;
    int position = 0;
    std::optional<int> destination;
    int one_way = 0;

    void finish_move();
};

struct State {
    std::vector<Wheel> wheels;
    std::vector<std::string_view> calls;
    std::map<std::string_view, std::deque<PWErrors>> failures;
    const char* sdk_version = "1.2.3";
    int api_version = 20200202;

    void fail_next(std::string_view function, PWErrors error);
    [[nodiscard]] std::size_t count(std::string_view function) const;
};

State& state();
void reset();

}  // namespace alpacacore::test::fake_playerone_pw_c
