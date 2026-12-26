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

// The Devices page of app.js for tests: its list code (from "Persisted devices
// that did not register" to "Celestron focus motor calibration") and its status
// poll (from "Light poll of the Devices listing" to "Delete device"), run in a
// vm against a stub page. There is no DOM here, so drawDevices() is replaced by
// one that keeps the headline and the menu real and collects each row's markup.
// Used by stale_banner.test.js and device_page.test.js.

const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const APP_JS = path.join(__dirname, '..', '..', 'web', 'app.js');
const format = require('../../web/format.js');

function between(src, from, to) {
    const start = src.indexOf(from);
    const end = src.indexOf(to, start);
    assert.ok(start >= 0 && end > start, `app.js no longer has "${from}" before "${to}"`);
    return src.slice(start, end);
}

// globals: what the page's own code gets from the browser and may differ per
// test: fetch, onDevicesChanged, the timers and Date.
function loadDevicePage({ hidden = false, ...globals }) {
    const elements = new Map();
    const element = (id) => {
        if (!elements.has(id)) {
            elements.set(id, { id, className: '', hidden: false, textContent: '', innerHTML: '', options: [],
                               classList: { toggle() {} } });
        }
        return elements.get(id);
    };
    const src = fs.readFileSync(APP_JS, 'utf8');
    const context = vm.createContext({
        ...format,
        console: { error() {}, warn() {}, log() {} },
        API_BASE: '',
        AbortController,
        document: { hidden, activeElement: null, getElementById: element },
        window: { matchMedia: () => ({ matches: false, addEventListener() {} }) },
        updateAutoNumbering() {},
        // The Add page's part in a new list: add_page.test.js.
        onDevicesChanged() {},
        drawOnRig() {},
        // The This box page's part in an outage: box_page.test.js.
        renderBoxState() {},
        boxAnswersAgain() {},
        ...globals,
    });
    vm.runInContext([
        between(src, 'const ALPACA_DEVICE_ORDER', ';') + ';',
        'let currentDevices = [];',
        between(src, '// Persisted devices that did not register.', '// ---- Celestron focus motor calibration'),
        between(src, 'function normalizeDeviceType(', '\n}\n') + '\n}',
        between(src, 'function parseResponseValue(', '\n}\n') + '\n}',
        between(src, 'function escapeHtml(', '\n}\n') + '\n}',
        'function vendorName(vendor) { return vendor; }',
        between(src, '// Light poll of the Devices listing', '// Delete device'),
        'drawDevices = () => { settlePickedDevice(); drawDeviceTotals(); };',
        'globalThis.app = { startDeviceStatusPoll, loadDevices, showDevices, placeDeviceNodes,'
            + ' errorHtml: devicesErrorHtml, devices: () => currentDevices, rows: () => currentDevices.map(deviceRowHtml) };',
    ].join('\n'), context);
    return { app: context.app, element, rows: context.app.rows };
}

module.exports = { APP_JS, loadDevicePage };
