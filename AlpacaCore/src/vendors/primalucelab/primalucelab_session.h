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

// The connect half both PrimaLuceLab drivers share: resolve the port (auto-detect at connect, #659), join or open
// the unit's PrimaLuceLink session, and hold it until the next Connect or Disconnect. The iOptron iFR's
// IfrSessionHolder shape. Private to the PrimaLuceLab drivers.

#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <atomic>
#include <memory>
#include <string>
#include <utility>

namespace alpacacore::vendor::primalucelab::detail {

class PrimaLuceSessionHolder {
public:
    PrimaLuceSessionHolder(PrimaLuceConnectionConfig config,
                           util::ConnectionResolver<PrimaLuceConnectionConfig> resolver)
        : config_(std::move(config)), resolver_(std::move(resolver)) {}

    /// Caller holds its driver's transition_mutex_. Drops any session it held (a lost one included), then
    /// resolves and acquires. Throws the operator-facing refusal.
    std::shared_ptr<PrimaLuceLink> open() {
        close();
        std::shared_ptr<PrimaLuceLink> link;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [&link](const PrimaLuceConnectionConfig& cfg) {
                try {
                    link = PrimaLuceLink::acquire(cfg);
                } catch (const AlpacaException& e) {
                    // Only a vanished node, or a port another kind of device now holds (#1202), is stale; a
                    // handshake miss on a present port is not, and must not start a scan.
                    if (util::serial_endpoint_stale(cfg.serial_port))
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    throw;
                }
            },
            "PrimaLuceLab");
        return link;
    }

    /// Publish the session once the driver's own connect checks have passed.
    void publish(std::shared_ptr<PrimaLuceLink> link) { link_.store(std::move(link)); }

    /// Drop this driver's hold; the port closes when the other device holds none either. Never called under the
    /// driver's state lock: the last release closes the port under the session's I/O lock.
    void close() {
        std::shared_ptr<PrimaLuceLink> old = link_.exchange(nullptr);
        old.reset();
    }

    std::shared_ptr<PrimaLuceLink> current() const { return link_.load(); }

    bool alive() const {
        const auto link = link_.load();
        return link && link->link_alive();
    }

    /// Decision 0009 rule 5: a lost session keeps its reason until the next Connect or Disconnect drops it.
    std::string link_fault() const {
        const auto link = link_.load();
        return link ? link->link_fault() : std::string();
    }

private:
    PrimaLuceConnectionConfig config_;
    util::ConnectionResolver<PrimaLuceConnectionConfig> resolver_;
    bool resolved_ = false;  // under the driver's transition_mutex_
    std::atomic<std::shared_ptr<PrimaLuceLink>> link_;
};

}  // namespace alpacacore::vendor::primalucelab::detail
