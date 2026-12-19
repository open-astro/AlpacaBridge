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

// The shared registries' first use, before main(). Two driver threads that raced for it took the compiler's static-init
// wait in some runs only, so identical runs covered different branches (#3371).

#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#ifdef ALPACACORE_ENABLE_ZWO
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>
#endif

namespace {

[[maybe_unused]] const bool kRegistriesBuilt = (static_cast<void>(alpacacore::util::detail::serial_line_registry()),
                                                static_cast<void>(alpacacore::util::detail::serial_registry()), true);

#ifdef ALPACACORE_ENABLE_ZWO
// The USB token list and the network endpoint registry. No serial port is looked at, and loopback port 1 refuses.
[[maybe_unused]] const bool kZwoMountStaticsBuilt =
    alpacacore::vendor::zwo::enumerate_zwo_mounts(100, {"/nonexistent", "/nonexistent", "/nonexistent"},
                                                  {"127.0.0.1", 1})
        .empty();
#endif

}  // namespace
