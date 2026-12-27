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

#include <alpacacore/util/error_handling.h>

namespace alpacacore::util {

/// A mount's protocol wrapper throws this when a command went out and no answer came: the mount may have taken it. A
/// command that could not be sent, or that the mount refused, throws a plain AlpacaException. It keeps the text and the
/// error code of `cause`, not its type: a later `catch` of the read error's own subtype does not match it.
class CommandUnanswered : public AlpacaException {
public:
    explicit CommandUnanswered(const AlpacaException& cause) : AlpacaException(cause) {}
};

/// Sends a new motion of the client. `end_owed_stop` runs when the mount took the motion or may have taken it: a stop
/// from before is not for that motion (#4029). It does not run when the motion was refused or never went out. Every
/// exception of `send` goes on.
template <typename Send, typename EndOwedStop>
void send_new_motion(Send&& send, EndOwedStop&& end_owed_stop) {
    try {
        send();
    } catch (const CommandUnanswered&) {
        end_owed_stop();
        throw;
    }
    end_owed_stop();
}

}  // namespace alpacacore::util
