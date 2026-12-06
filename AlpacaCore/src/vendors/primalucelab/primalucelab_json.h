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

// The JSON the PrimaLuceLab firmware answers, and nothing more. AlpacaCore carries no JSON library (the core
// rules keep heavy dependencies out of the driver layer), so the PrimaLuceLab link parses its one-line replies
// with this reader. Private to the primalucelab vendor: the tests reach it through the link's own behaviour.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::vendor::primalucelab::json {

class Value {
public:
    enum class Type : std::uint8_t { Null, Bool, Number, String, Object, Array };

    Type type() const noexcept { return type_; }
    bool is_object() const noexcept { return type_ == Type::Object; }
    bool is_string() const noexcept { return type_ == Type::String; }

    /// The member @p key of an object, or nullptr (also for a non-object).
    const Value* find(std::string_view key) const;

    /// A number, or a string that holds one whole ("23.50"): the firmware sends some readings as strings.
    std::optional<double> as_number() const;
    /// The text of a string, or the shortest text of a number; nullopt for anything else.
    std::optional<std::string> as_text() const;

    /// True when this value, or any value under it, is the string @p text.
    bool contains_string(std::string_view text) const;
    /// The first member named @p key at any depth under this value, or nullptr.
    const Value* find_deep(std::string_view key) const;

    /// The members of an object, in reply order.
    const std::vector<std::pair<std::string, Value>>& members() const noexcept { return members_; }

private:
    friend class Parser;
    Type type_ = Type::Null;
    bool boolean_ = false;
    double number_ = 0.0;
    std::string text_;  // String; also the source text of a Number
    std::vector<std::pair<std::string, Value>> members_;
    std::vector<Value> items_;
};

/// Parse one JSON document; nullopt when @p text is not exactly one (trailing whitespace allowed).
std::optional<Value> parse(std::string_view text);

/// A JSON string literal for @p text, quotes included. @p out is by value so the function has no cleanup path of its
/// own (a parameter is the caller's to destroy, #2878); leave it empty.
std::string quote(std::string_view text, std::string out = {});

}  // namespace alpacacore::vendor::primalucelab::json
