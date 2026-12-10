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

const test = require('node:test');
const assert = require('node:assert/strict');
const { readCatalogFixture } = require('./catalog_form_fields.js');
const { controls, inputs, samples, submit } = require('./catalog_submit_form.js');

// Record explicit writes after the generic pass, even when the value written is identical.
// Accessors on absent keys stay non-enumerable until written, preserving the wire object.
function recordWrites(keys, seen) {
    let initialized = false;
    return {
        assign(target, ...sources) {
            Object.assign(target, ...sources);
            if (initialized) return target;
            initialized = true;
            for (const key of keys) {
                let value = target[key];
                Object.defineProperty(target, key, {
                    configurable: true, enumerable: Object.hasOwn(target, key),
                    get() { return value; },
                    set(next) {
                        seen.add(key);
                        value = next;
                        Object.defineProperty(target, key, { enumerable: true });
                    },
                });
            }
            return target;
        },
    };
}

test('the mapped keys written after catalog serialization match the manual save markers', async () => {
    for (const descriptor of readCatalogFixture()) {
        const { vendor, deviceType } = descriptor;
        const scope = vendor + '/' + deviceType;
        const mapped = controls.filter(field => field.vendor === vendor &&
            field.deviceType === deviceType && field.configKey);
        const keys = new Set(mapped.map(field => field.configKey));
        const manual = new Set(mapped.filter(field => field.save === 'manual').map(field => field.configKey));
        const seen = new Set();
        const cases = samples(descriptor);
        if (scope === 'celestron/telescope') cases.set('cgx', { protocol: 'cgx-aux' });
        for (const [sample, overrides] of cases) {
            const { fields, elements } = inputs(descriptor, sample, overrides);
            await submit(fields, elements, {
                Object: recordWrites(keys, seen),
                zwoCameraPicker: { read: () => ({ cameraIndex: 3, serialNumber: 'ABC', cameraName: 'ASI' }) },
            });
        }
        assert.deepEqual([...seen].sort(), [...manual].sort(), scope);
    }
});
