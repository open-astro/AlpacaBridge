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
#include "secret_store.h"

#include <alpacacore/util/atomic_file.h>
#include <alpacahttp/util/log_text.h>
#include <alpacahttp/util/logging_adapter.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <exception>
#include <fstream>
#include <system_error>
#include <utility>

namespace alpacahttp {

namespace {

constexpr auto kSecretsMode = std::filesystem::perms::owner_read | std::filesystem::perms::owner_write;

std::string lowercase(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return text;
}

// A record as the file holds it, or false when it is not one: the value of a secret is never named.
bool valid_record(const nlohmann::json& item) {
    if (!item.is_object()) return false;
    const auto uid = item.find("uniqueId");
    const auto type = item.find("deviceType");
    const auto number = item.find("deviceNumber");
    const auto secrets = item.find("secrets");
    if (uid == item.end() || !uid->is_string() || uid->get<std::string>().empty()) return false;
    if (type == item.end() || !type->is_string()) return false;
    if (number == item.end() || !number->is_number_integer()) return false;
    if (secrets == item.end() || !secrets->is_object()) return false;
    return std::all_of(secrets->begin(), secrets->end(), [](const nlohmann::json& v) { return v.is_string(); });
}

}  // namespace

SecretStore::SecretStore(const std::filesystem::path& directory) : file_(directory / "secrets.json") {}

void SecretStore::load() {
    std::lock_guard<std::mutex> lock(mutex_);
    records_.clear();
    std::error_code ec;
    if (!std::filesystem::exists(file_, ec)) return;
    nlohmann::json parsed = nlohmann::json::value_t::discarded;
    {
        std::ifstream in(file_);
        if (in) parsed = nlohmann::json::parse(in, nullptr, false);
    }
    const auto devices = parsed.is_object() ? parsed.find("devices") : parsed.end();
    if (!parsed.is_object() || devices == parsed.end() || !devices->is_array()) {
        const auto aside = std::filesystem::path(
            file_.string() + ".corrupt-" +
            std::to_string(std::chrono::system_clock::now().time_since_epoch() / std::chrono::seconds(1)));
        std::filesystem::rename(file_, aside, ec);
        util::log_error(
            file_.generic_string() + " is not a secrets file; " +
            (ec ? "it could not be set aside (" + ec.message() + ")" : "set aside as " + aside.generic_string()) +
            ". The keys it held must be entered again");
        return;
    }
    std::size_t dropped = 0;
    for (const auto& item : *devices) {
        if (!valid_record(item)) {
            ++dropped;
            continue;
        }
        records_.push_back(Record{item["uniqueId"].get<std::string>(), lowercase(item["deviceType"].get<std::string>()),
                                  item["deviceNumber"].get<int>(), item["secrets"]});
    }
    if (dropped > 0) {
        util::log_warning("Ignored " + std::to_string(dropped) + " malformed record(s) in " + file_.generic_string());
    }
}

nlohmann::json SecretStore::get(const std::string& unique_id, const std::string& device_type, int device_number) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string type = lowercase(device_type);
    for (const Record& r : records_) {
        if (r.unique_id == unique_id && r.device_type == type && r.device_number == device_number) return r.secrets;
    }
    return nlohmann::json::object();
}

bool SecretStore::put(const std::string& unique_id, const std::string& device_type, int device_number,
                      const nlohmann::json& secrets) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string type = lowercase(device_type);
    auto it = std::find_if(records_.begin(), records_.end(),
                           [&](const Record& r) { return r.unique_id == unique_id && r.device_type == type; });
    if (it == records_.end()) {
        records_.push_back(Record{unique_id, type, device_number, nlohmann::json::object()});
        it = std::prev(records_.end());
    }
    bool changed = it->device_number != device_number;
    it->device_number = device_number;
    for (const auto& [key, value] : secrets.items()) {
        if (it->secrets.value(key, nlohmann::json()) != value) {
            it->secrets[key] = value;
            changed = true;
        }
    }
    return !changed || save_locked();
}

bool SecretStore::remove(const std::string& unique_id, const std::string& device_type) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string type = lowercase(device_type);
    const auto it = std::find_if(records_.begin(), records_.end(),
                                 [&](const Record& r) { return r.unique_id == unique_id && r.device_type == type; });
    if (it == records_.end()) return false;
    records_.erase(it);
    save_locked();
    return true;
}

std::size_t SecretStore::prune(const std::set<std::string>& live) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto before = records_.size();
    records_.erase(
        std::remove_if(records_.begin(), records_.end(), [&](const Record& r) { return live.count(r.unique_id) == 0; }),
        records_.end());
    const std::size_t dropped = before - records_.size();
    if (dropped > 0) {
        save_locked();
    }
    return dropped;
}

bool SecretStore::save_locked() const {
    nlohmann::json devices = nlohmann::json::array();
    for (const Record& r : records_) {
        devices.push_back({{"uniqueId", r.unique_id},
                           {"deviceType", r.device_type},
                           {"deviceNumber", r.device_number},
                           {"secrets", r.secrets}});
    }
    try {
        alpacacore::util::write_file_atomic(file_, nlohmann::json{{"devices", devices}}.dump(2) + "\n", kSecretsMode);
        return true;
    } catch (const std::exception& e) {
        util::log_error("Device secrets could NOT be written to " + file_.generic_string() + ": " +
                        util::escape_for_log(e.what(), 4096));
        return false;
    }
}

}  // namespace alpacahttp
