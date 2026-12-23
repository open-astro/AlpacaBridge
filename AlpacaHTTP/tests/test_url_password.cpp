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

#include <iostream>
#include <string>

#include "test_assert.h"

using alpacahttp::util::has_masked_url_password;
using alpacahttp::util::mask_url_password;
using alpacahttp::util::with_stored_url_password;

int main() {
    {
        // case: only the password of an address is masked
        const std::string rows[][2] = {
            {"http://joe:pw@host:8080/a?b=c#d", "http://joe:********@host:8080/a?b=c#d"},
            {"https://joe:p@ss:word@host", "https://joe:********@host"},
            {"joe:pw@host/a", "joe:********@host/a"},
            {"http://token@host/a", "http://********@host/a"},
            {"http://:pw@[2001:db8::1]:80/", "http://:********@[2001:db8::1]:80/"},
        };
        for (const auto& [url, masked] : rows) {
            EXPECT(mask_url_password(url) == masked);
            EXPECT(!has_masked_url_password(url));
            EXPECT(has_masked_url_password(masked));
        }
        for (const std::string plain : {"", "http://host/a", "http://host/a@b:c", "host:80/?u=http://a:b@c",
                                        "http://joe:@host/", "http://@host/"}) {
            EXPECT(mask_url_password(plain) == plain);
            EXPECT(!has_masked_url_password(plain));
        }
    }

    {
        // case: a stored password returns only to the user, host and port it was saved for
        const std::string stored = "http://joe:p@ss@Host:80/a";
        EXPECT(with_stored_url_password("http://joe:********@host:80/b?c", stored) == "http://joe:p@ss@host:80/b?c");
        EXPECT(with_stored_url_password("http://********@h/b", "http://token@h/a") == "http://token@h/b");
        for (const std::string elsewhere :
             {"http://joe:********@evil:80/a", "http://joe:********@host:81/a", "http://joe:********@host/a",
              "http://jim:********@host:80/a", "https://joe:********@host:80/a", "joe:********@host:80/a",
              "http://host:80/a"}) {
            EXPECT(!with_stored_url_password(elsewhere, stored));
        }
        EXPECT(!with_stored_url_password("http://joe:********@host/a", "http://host/a"));
        EXPECT(!with_stored_url_password("http://joe:********@host/a", ""));
    }

    std::cout << "All URL password tests passed\n";
    return 0;
}
