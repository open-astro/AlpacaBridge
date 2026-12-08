// STUB: replaced by link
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

// JackeryLink (jackery_protocol_wrapper.h): the registry, the open with its retry loop, the coalesced status
// exchange and loss handling.
//
// Foundation stub: acquire() and status() throw DriverException "not implemented"; the rest are inert.

#include <alpacacore/vendor/jackery/jackery_protocol_wrapper.h>

#include <utility>

namespace alpacacore::vendor::jackery {

class JackeryLink::Impl {
public:
    explicit Impl(JackeryLinkConfig c) : config(std::move(c)) {}
    JackeryLinkConfig config;
    JackeryUnitInfo info;
};

std::shared_ptr<JackeryLink> JackeryLink::acquire(const JackeryLinkConfig&, const std::atomic<bool>*) {
    throw AlpacaException("Jackery link not implemented", AlpacaError::DriverException);
}

JackeryLink::JackeryLink(OpenTag, JackeryLinkConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {}

JackeryLink::~JackeryLink() = default;

void JackeryLink::detach() noexcept {}

const JackeryUnitInfo& JackeryLink::info() const noexcept { return impl_->info; }

bool JackeryLink::link_alive() const noexcept { return false; }

std::string JackeryLink::link_fault() const { return {}; }

JackeryStatus JackeryLink::status(util::TaskClock::clock::time_point) {
    throw AlpacaException("Jackery link not implemented", AlpacaError::DriverException);
}

void JackeryLink::declare_link_lost(const std::string&) {}

void reset_jackery_link_registry_for_testing() {}

}  // namespace alpacacore::vendor::jackery
