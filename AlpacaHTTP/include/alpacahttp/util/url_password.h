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

#pragma once

#include <optional>
#include <string>

namespace alpacahttp::util {

// A device address may carry a password ("http://user:password@host/"). A
// client sees it as "http://user:********@host/", and may send that form back.

// `url` with its password masked. User information with no ':' may be an access
// token, so it is masked whole. A URL without either comes back as it is.
std::string mask_url_password(const std::string& url);

// Whether `url` carries the mask instead of a password.
bool has_masked_url_password(const std::string& url);

// The masked `url` with the user information of `stored`, or nullopt when
// `stored` holds none for the same scheme, user, host and port: a client must
// not send a password it cannot see to a server of its choice.
std::optional<std::string> with_stored_url_password(const std::string& url, const std::string& stored);

}  // namespace alpacahttp::util
