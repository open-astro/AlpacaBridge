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

#include <alpacacore/util/test_seams.h>

namespace alpacacore::vendor::remotealpaca {

/// Test seams of the proxied devices with no hook of their own (CoverCalibrator, FilterWheel, Focuser, Rotator,
/// Switch; issue #3888). Empty in production.
struct RemoteAlpacaCommandSeams {
    /// On the command slot's thread, first inside each command body, before its PUT, so a test can hold a body before
    /// anything reaches the upstream. No state lock is held; the command's caller holds the command order lock.
    util::TestHook<void()> command;
    /// In a command's caller that finds an earlier command still running, before it waits for it (commands reach the
    /// upstream in caller order), with no lock held, so a test knows the caller is waiting.
    util::TestHook<void()> command_waiting;
    /// In a Disconnect once no command but a stop can send, before it joins the poll and the command slot, with
    /// transition_mutex_ held and no other driver lock, so a test knows a command body that runs from then on is
    /// refused.
    util::TestHook<void()> disconnect;
};

}  // namespace alpacacore::vendor::remotealpaca
