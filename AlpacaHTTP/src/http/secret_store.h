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

// Internal seam (under src/, not include/): the Secret fields of configured devices, kept in config/secrets.json
// (issue #3195, decision 0004 rule 5). registered_devices.json never holds them, because people attach that file to
// bug reports, and no response returns them. A record is found by the device's type, number and unique ID (decision
// 0018), so a device moved to another number has no key until one is entered for it. A removal deletes the record,
// except an edit, by a client that removes a device and adds it again and says so (removedevice's keepSecrets); the
// start-up prune drops the record of an edit that never added the device again.
//
// The file is written with mode 0600 (util::write_file_atomic's mode overload), so only the service account reads it.
// Nothing here logs or throws a secret's value.

#include <cstddef>
#include <filesystem>
#include <mutex>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <vector>

namespace alpacahttp {

class SecretStore {
public:
    // The file is `directory`/secrets.json; nothing is read until load().
    explicit SecretStore(const std::filesystem::path& directory);
    SecretStore(const SecretStore&) = delete;
    SecretStore& operator=(const SecretStore&) = delete;

    const std::filesystem::path& file() const { return file_; }

    // Reads the file. An absent file is an empty store; an unreadable or malformed one is set aside as
    // secrets.json.corrupt-<time> with an ERROR (its keys must be entered again), and a record that is not
    // {uniqueId, deviceType, deviceNumber, secrets of strings} is dropped with a WARNING.
    void load();

    // The secrets stored for the device with this unique ID, type (compared lowercase) and number: an object of
    // strings, empty when there are none.
    nlohmann::json get(const std::string& unique_id, const std::string& device_type, int device_number) const;

    // Sets each key of `secrets` (strings) for this device, keeping its other keys, and saves. A record of the same
    // unique ID and type at another number moves to this one (the key was entered again for the new number). True
    // when the file was written, or nothing changed; false is already logged at ERROR.
    bool put(const std::string& unique_id, const std::string& device_type, int device_number,
             const nlohmann::json& secrets);

    // Deletes the record of the device with this unique ID and type, and saves. True when there was one.
    bool remove(const std::string& unique_id, const std::string& device_type);

    // Drops the records whose unique ID is not in `live`, and saves when it dropped one. Returns how many it dropped.
    std::size_t prune(const std::set<std::string>& live);

private:
    struct Record {
        std::string unique_id;
        std::string device_type;  // lowercase
        int device_number = -1;
        nlohmann::json secrets = nlohmann::json::object();
    };

    bool save_locked() const;

    std::filesystem::path file_;
    mutable std::mutex mutex_;  // a leaf: nothing else is taken or called under it
    std::vector<Record> records_;
};

}  // namespace alpacahttp
