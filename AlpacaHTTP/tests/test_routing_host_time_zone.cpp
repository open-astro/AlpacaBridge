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

#include "test_routing_support.h"

void run_host_time_zone() {
    // open-astro#354: host_time_zone() resolution table, through the seam
    // (explicit TZ and an /etc stand-in under a temp dir) so the answer does
    // not depend on the build host's own zone.
    {
        using alpacahttp::util::host_time_zone;
        using alpacahttp::util::looks_like_iana_zone;
        namespace fs = std::filesystem;

        EXPECT(looks_like_iana_zone("America/Denver"));
        EXPECT(looks_like_iana_zone("Etc/UTC"));
        EXPECT(looks_like_iana_zone("America/Argentina/Buenos_Aires"));
        EXPECT(looks_like_iana_zone("Etc/GMT+12"));
        EXPECT(!looks_like_iana_zone(""));
        EXPECT(!looks_like_iana_zone("UTC"));                     // no '/': a slash-free tzdb name, reported as unknown
        EXPECT(!looks_like_iana_zone("EST5EDT"));                 // likewise; the same shape as a POSIX rule prefix
        EXPECT(!looks_like_iana_zone("EST5EDT,M3.2.0,M11.1.0"));  // POSIX rule string, not an IANA name
        EXPECT(!looks_like_iana_zone("localtime"));               // zoneinfo/ files that are not zones: no '/'
        EXPECT(!looks_like_iana_zone("posixrules"));
        EXPECT(!looks_like_iana_zone("/America/Denver"));
        EXPECT(!looks_like_iana_zone("America/Denver/"));
        EXPECT(!looks_like_iana_zone("America//Denver"));
        EXPECT(!looks_like_iana_zone("America/Den ver"));
        EXPECT(!looks_like_iana_zone("../../etc/passwd"));

        char tmpl[] = "/tmp/ab_tz_etc_XXXXXX";
        const char* etc = ::mkdtemp(tmpl);
        EXPECT(etc != nullptr);
        const std::string etc_dir = etc ? etc : "";
        const std::string zoneinfo = etc_dir + "/zoneinfo";
        fs::create_directories(zoneinfo + "/Pacific");
        {
            std::ofstream(zoneinfo + "/Pacific/Auckland") << "TZif";
        }

        // Nothing configured: "".
        EXPECT(host_time_zone(nullptr, etc_dir) == "");

        // TZ wins outright, with the tzset() ':' prefix stripped and the
        // absolute-path form reduced to its zone.
        EXPECT(host_time_zone("Pacific/Auckland", etc_dir) == "Pacific/Auckland");
        EXPECT(host_time_zone(":Pacific/Auckland", etc_dir) == "Pacific/Auckland");
        EXPECT(host_time_zone(":/usr/share/zoneinfo/Pacific/Auckland", etc_dir) == "Pacific/Auckland");
        // A zoneinfo-relative TZ in the posix/ or right/ subtree, absolute or not.
        EXPECT(host_time_zone("posix/Pacific/Auckland", etc_dir) == "Pacific/Auckland");
        EXPECT(host_time_zone(":/usr/share/zoneinfo/right/Pacific/Auckland", etc_dir) == "Pacific/Auckland");

        // /etc/timezone, trimmed.
        {
            std::ofstream(etc_dir + "/timezone") << "America/Denver\n";
        }
        EXPECT(host_time_zone(nullptr, etc_dir) == "America/Denver");
        // A set-but-unusable TZ governs localtime_r() and must not be
        // contradicted by the file: "" rather than "America/Denver".
        EXPECT(host_time_zone("EST5EDT", etc_dir) == "");
        EXPECT(host_time_zone("", etc_dir) == "");

        // A junk /etc/timezone and no symlink: "".
        {
            std::ofstream(etc_dir + "/timezone") << "not a zone\n";
        }
        EXPECT(host_time_zone(nullptr, etc_dir) == "");
        fs::create_symlink(zoneinfo + "/Pacific/Auckland", etc_dir + "/localtime");
        EXPECT(host_time_zone(nullptr, etc_dir) == "Pacific/Auckland");
        // Debian's relative symlink form resolves the same way.
        fs::remove(etc_dir + "/localtime");
        fs::create_symlink("../usr/share/zoneinfo/Etc/UTC", etc_dir + "/localtime");
        EXPECT(host_time_zone(nullptr, etc_dir) == "Etc/UTC");
        // The symlink outranks /etc/timezone when the two disagree: glibc's
        // tzset() reads /etc/localtime and never /etc/timezone, so the link
        // is the zone localtime_r() (and the log lines) actually use.
        {
            std::ofstream(etc_dir + "/timezone") << "Europe/London\n";
        }
        EXPECT(host_time_zone(nullptr, etc_dir) == "Etc/UTC");
        // The symlink answering with a name this resolver cannot express
        // (timedatectl set-timezone UTC -> zoneinfo/UTC, no '/') is NOT the
        // symlink being absent: the file must not get to contradict it.
        fs::remove(etc_dir + "/localtime");
        fs::create_symlink("../usr/share/zoneinfo/UTC", etc_dir + "/localtime");
        EXPECT(host_time_zone(nullptr, etc_dir) == "");
        fs::remove(etc_dir + "/localtime");
        fs::create_symlink("../usr/share/zoneinfo/Etc/UTC", etc_dir + "/localtime");
        // A "posix/" or "right/" zoneinfo subtree is the same zone under a
        // name Intl rejects; the prefix is stripped.
        fs::remove(etc_dir + "/localtime");
        fs::create_symlink("/usr/share/zoneinfo/right/Europe/Berlin", etc_dir + "/localtime");
        EXPECT(host_time_zone(nullptr, etc_dir) == "Europe/Berlin");
        fs::remove(etc_dir + "/localtime");
        fs::create_symlink("/usr/share/zoneinfo/posix/Europe/Berlin", etc_dir + "/localtime");
        EXPECT(host_time_zone(nullptr, etc_dir) == "Europe/Berlin");
        // A regular-file /etc/localtime (no symlink) falls back to the file.
        fs::remove(etc_dir + "/localtime");
        {
            std::ofstream(etc_dir + "/localtime") << "TZif";
        }
        EXPECT(host_time_zone(nullptr, etc_dir) == "Europe/London");
        {
            std::ofstream(etc_dir + "/timezone") << "not a zone\n";
        }
        EXPECT(host_time_zone(nullptr, etc_dir) == "");

        fs::remove_all(etc_dir);
    }
}
