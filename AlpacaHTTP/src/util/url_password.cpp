// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include <alpacahttp/util/url_password.h>

#include <algorithm>
#include <cctype>
#include <string_view>

namespace alpacahttp::util {

namespace {

constexpr std::string_view kMask = "********";

// Where the user information of a URL is: url[begin, end), with the '@' at end.
struct UserInfo {
    std::size_t begin{0};
    std::size_t end{0};
};

std::optional<UserInfo> find_user_info(const std::string& url) {
    // curl reads a URL with no scheme as an http one.
    const std::size_t scheme_end = url.find("://");
    const std::size_t begin = scheme_end < url.find_first_of("/?#") ? scheme_end + 3 : 0;
    const std::size_t authority_end = std::min(url.find_first_of("/?#", begin), url.size());
    // The last '@' of the authority: a hand-written password may hold one.
    const std::size_t at = url.substr(0, authority_end).rfind('@');
    if (at == std::string::npos || at < begin) return std::nullopt;
    return UserInfo{begin, at};
}

// The part of the user information that is secret begins here.
std::size_t secret_begin(const std::string& url, const UserInfo& info) {
    const std::size_t colon = url.find(':', info.begin);
    return colon < info.end ? colon + 1 : info.begin;
}

// Scheme and user, then host and port, in lower case where case has no meaning.
std::string destination(const std::string& url, const UserInfo& info) {
    const auto lower = [](std::string text) {
        std::transform(text.begin(), text.end(), text.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return text;
    };
    const std::string host = url.substr(info.end, url.find_first_of("/?#", info.end) - info.end);
    return lower(url.substr(0, info.begin)) + url.substr(info.begin, secret_begin(url, info) - info.begin) +
           lower(host);
}

}  // namespace

std::string mask_url_password(const std::string& url) {
    const auto info = find_user_info(url);
    if (!info) return url;
    const std::size_t begin = secret_begin(url, *info);
    if (begin == info->end) return url;  // "user:@host", or "@host"
    return url.substr(0, begin) + std::string(kMask) + url.substr(info->end);
}

bool has_masked_url_password(const std::string& url) {
    const auto info = find_user_info(url);
    if (!info) return false;
    const std::size_t begin = secret_begin(url, *info);
    return std::string_view(url).substr(begin, info->end - begin) == kMask;
}

std::optional<std::string> with_stored_url_password(const std::string& url, const std::string& stored) {
    const auto info = find_user_info(url);
    const auto stored_info = find_user_info(stored);
    if (!info || !stored_info || destination(url, *info) != destination(stored, *stored_info)) return std::nullopt;
    return url.substr(0, info->begin) + stored.substr(stored_info->begin, stored_info->end - stored_info->begin) +
           url.substr(info->end);
}

}  // namespace alpacahttp::util
