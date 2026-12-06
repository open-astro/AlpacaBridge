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

#include "primalucelab_json.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace alpacacore::vendor::primalucelab::json {

namespace {
// Nesting the firmware never comes near; a corrupt line cannot recurse deeper than this.
constexpr int kMaxDepth = 32;

bool parse_double(const std::string& text, double& out) {
    if (text.empty()) return false;
    errno = 0;
    char* end = nullptr;
    const double v = std::strtod(text.c_str(), &end);
    if (errno != 0 || end != text.c_str() + text.size() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

std::string trimmed(std::string_view s) {
    std::size_t b = 0, e = s.size();
    while (b < e && (s[b] == ' ' || s[b] == '\t')) ++b;
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t')) --e;
    return std::string(s.substr(b, e - b));
}
}  // namespace

class Parser {
public:
    explicit Parser(std::string_view text) : s_(text) {}

    std::optional<Value> document() {
        Value v;
        if (!value(v, 0)) return std::nullopt;
        skip_ws();
        if (pos_ != s_.size()) return std::nullopt;
        return v;
    }

private:
    void skip_ws() {
        while (pos_ < s_.size() && (s_[pos_] == ' ' || s_[pos_] == '\t' || s_[pos_] == '\r' || s_[pos_] == '\n'))
            ++pos_;
    }

    bool literal(std::string_view word) {
        if (s_.substr(pos_, word.size()) != word) return false;
        pos_ += word.size();
        return true;
    }

    bool value(Value& out, int depth) {
        if (depth > kMaxDepth) return false;
        skip_ws();
        if (pos_ >= s_.size()) return false;
        const char c = s_[pos_];
        if (c == '{') return object(out, depth);
        if (c == '[') return array(out, depth);
        if (c == '"') {
            out.type_ = Value::Type::String;
            return string(out.text_);
        }
        if (c == 't' && literal("true")) {
            out.type_ = Value::Type::Bool;
            out.boolean_ = true;
            return true;
        }
        if (c == 'f' && literal("false")) {
            out.type_ = Value::Type::Bool;
            return true;
        }
        if (c == 'n' && literal("null")) {
            out.type_ = Value::Type::Null;
            return true;
        }
        return number(out);
    }

    bool object(Value& out, int depth) {
        out.type_ = Value::Type::Object;
        ++pos_;  // '{'
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == '}') {
            ++pos_;
            return true;
        }
        for (;;) {
            skip_ws();
            std::string key;
            if (pos_ >= s_.size() || s_[pos_] != '"' || !string(key)) return false;
            skip_ws();
            if (pos_ >= s_.size() || s_[pos_] != ':') return false;
            ++pos_;
            Value member;
            if (!value(member, depth + 1)) return false;
            out.members_.emplace_back(std::move(key), std::move(member));
            skip_ws();
            if (pos_ >= s_.size()) return false;
            if (s_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (s_[pos_] == '}') {
                ++pos_;
                return true;
            }
            return false;
        }
    }

    bool array(Value& out, int depth) {
        out.type_ = Value::Type::Array;
        ++pos_;  // '['
        skip_ws();
        if (pos_ < s_.size() && s_[pos_] == ']') {
            ++pos_;
            return true;
        }
        for (;;) {
            Value item;
            if (!value(item, depth + 1)) return false;
            out.items_.push_back(std::move(item));
            skip_ws();
            if (pos_ >= s_.size()) return false;
            if (s_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (s_[pos_] == ']') {
                ++pos_;
                return true;
            }
            return false;
        }
    }

    // A string literal; \uXXXX outside ASCII becomes '?', which no key or value the driver reads contains.
    bool string(std::string& out) {
        ++pos_;  // opening quote
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') return true;
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (pos_ >= s_.size()) return false;
            const char e = s_[pos_++];
            switch (e) {
                case '"':
                    out.push_back('"');
                    break;
                case '\\':
                    out.push_back('\\');
                    break;
                case '/':
                    out.push_back('/');
                    break;
                case 'b':
                    out.push_back('\b');
                    break;
                case 'f':
                    out.push_back('\f');
                    break;
                case 'n':
                    out.push_back('\n');
                    break;
                case 'r':
                    out.push_back('\r');
                    break;
                case 't':
                    out.push_back('\t');
                    break;
                case 'u': {
                    if (pos_ + 4 > s_.size()) return false;
                    unsigned code = 0;
                    for (int i = 0; i < 4; ++i) {
                        const char h = s_[pos_++];
                        code <<= 4;
                        if (h >= '0' && h <= '9')
                            code |= static_cast<unsigned>(h - '0');
                        else if (h >= 'a' && h <= 'f')
                            code |= static_cast<unsigned>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F')
                            code |= static_cast<unsigned>(h - 'A' + 10);
                        else
                            return false;
                    }
                    out.push_back(code < 0x80 ? static_cast<char>(code) : '?');
                    break;
                }
                default:
                    return false;
            }
        }
        return false;
    }

    bool number(Value& out) {
        const std::size_t start = pos_;
        if (pos_ < s_.size() && (s_[pos_] == '-' || s_[pos_] == '+')) ++pos_;
        while (pos_ < s_.size()) {
            const char c = s_[pos_];
            if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' || c == '-' || c == '+') {
                ++pos_;
                continue;
            }
            break;
        }
        std::string text(s_.substr(start, pos_ - start));
        double v = 0.0;
        if (!parse_double(text, v)) return false;
        out.type_ = Value::Type::Number;
        out.number_ = v;
        out.text_ = std::move(text);
        return true;
    }

    std::string_view s_;
    std::size_t pos_ = 0;
};

const Value* Value::find(std::string_view key) const {
    if (type_ != Type::Object) return nullptr;
    for (const auto& [k, v] : members_) {
        if (k == key) return &v;
    }
    return nullptr;
}

std::optional<double> Value::as_number() const {
    if (type_ == Type::Number) return number_;
    if (type_ == Type::String) {
        double v = 0.0;
        if (parse_double(trimmed(text_), v)) return v;
    }
    return std::nullopt;
}

std::optional<std::string> Value::as_text() const {
    if (type_ == Type::String || type_ == Type::Number) return text_;
    return std::nullopt;
}

bool Value::contains_string(std::string_view text) const {
    if (type_ == Type::String) return text_ == text;
    for (const auto& [k, v] : members_) {
        if (v.contains_string(text)) return true;
    }
    for (const auto& item : items_) {
        if (item.contains_string(text)) return true;
    }
    return false;
}

const Value* Value::find_deep(std::string_view key) const {
    for (const auto& [k, v] : members_) {
        if (k == key) return &v;
    }
    for (const auto& [k, v] : members_) {
        if (const Value* found = v.find_deep(key)) return found;
    }
    for (const auto& item : items_) {
        if (const Value* found = item.find_deep(key)) return found;
    }
    return nullptr;
}

std::optional<Value> parse(std::string_view text) { return Parser(text).document(); }

std::string quote(std::string_view text, std::string out) {
    out.push_back('"');
    for (const char c : text) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
                    out += buf;
                } else {
                    out.push_back(c);
                }
        }
    }
    out.push_back('"');
    return out;
}

}  // namespace alpacacore::vendor::primalucelab::json
