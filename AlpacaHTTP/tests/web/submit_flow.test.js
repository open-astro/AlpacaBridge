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

// What a save of the device form does around its request: one request however
// often the button is pressed, where the page goes after it, and where its
// result is said. The saved values are pinned by catalog_submit_form.js.
//
// Run: node --test AlpacaHTTP/tests/web/submit_flow.test.js

const test = require('node:test');
const assert = require('node:assert');

const format = require('../../web/format.js');
const { readWeb, submitCatalogScope } = require('./catalog_form_fields.js');

const app = readWeb('app.js');
const wholeFunction = (name) => app.match(new RegExp(`^function ${name}\\([\\s\\S]*?\\n\\}\\n`, 'm'))[0];

// A new OnStep mount in the form. save() presses the button; answer() ends the oldest open request.
function page(extra = {}) {
    const fields = { deviceType: 'telescope', deviceNumber: '0', vendor: 'onstep', onstepConnectionType: 'auto' };
    const requests = [];
    const seen = { log: [], fieldErrors: [], message: { style: {} } };
    const scope = {
        ...format, ...submitCatalogScope(), API_BASE: '', MM_PER_METER: 1000,
        FormData: class { get(name) { return fields[name] ?? null; } has(name) { return name in fields; } },
        document: { getElementById: id => (id === 'form-message' ? seen.message : null) },
        fetch: () => new Promise((resolve, reject) => requests.push({ resolve, reject })),
        clearFieldErrors() {}, showFieldError: (field, text) => seen.fieldErrors.push(text),
        resetDeviceForm: () => { scope.openForm += 1; seen.log.push('reset'); },
        showTab: tab => seen.log.push('open ' + tab), loadDevices: () => seen.log.push('load'),
        showToast: (text, kind) => seen.log.push((kind || 'ok') + ': ' + text),
        ...extra,
    };
    const marker = "document.getElementById('device-form').addEventListener('submit', ";
    const start = app.indexOf(marker);
    const handler = app.slice(start + marker.length, app.indexOf('\n});\n', start) + 2);
    const helpers = ['normalizeDeviceType', 'readOptionalNumber', 'applyOpticsMm', 'showDeviceChange'].map(wholeFunction).join('');
    const submit = new Function('scope', `with (scope) { ${helpers} return (${handler}); }`)(scope);
    return { scope, seen, requests, save: (dataset = {}) => submit.call({ dataset }, { preventDefault() {} }),
        answer: body => requests.shift().resolve({ json: async () => ({ ErrorNumber: 0, ErrorMessage: '', Value: '', ...body }) }) };
}

test('a second press while saving sends nothing', async () => {
    const p = page();
    const first = p.save();
    p.save();
    assert.strictEqual(p.requests.length, 1);
    p.answer();
    await first;
    assert.strictEqual(p.scope.savingForm, 0, 'the button stays blocked');
});

test('a save goes to Devices at once and says there what happened', async () => {
    const p = page();
    const saved = p.save();
    p.answer();
    await saved;
    assert.deepStrictEqual(p.seen.log, ['reset', 'open devices', 'ok: Device added.', 'load']);
});

test('a device edit shows a warning when the server cannot save it', async () => {
    const p = page();
    const saved = p.save({ editing: 'true', originalDeviceNumber: '0' });
    p.answer({ Value: 'Device registered successfully. Warning: file is read-only' });
    await saved;
    assert.deepStrictEqual(p.seen.log, ['reset', 'open devices', 'warning: Changes applied. file is read-only', 'load']);
});

test('a save that ends after the user went elsewhere moves nothing', async () => {
    const elsewhere = page({ addPageIsOpen: () => false });
    let saved = elsewhere.save();
    elsewhere.answer();
    await saved;
    assert.deepStrictEqual(elsewhere.seen.log, ['reset', 'ok: Device added.', 'load']);

    const otherForm = page();
    saved = otherForm.save();
    otherForm.scope.openForm += 1;
    otherForm.answer();
    await saved;
    assert.deepStrictEqual(otherForm.seen.log, ['ok: Device added.', 'load'], 'the form opened since was cleared');
});

test('a refused save keeps the form and says why under it, or in a toast once the user has left', async () => {
    const here = page();
    let saved = here.save();
    here.answer({ ErrorNumber: 1279, ErrorMessage: 'Device telescope 0 is already registered' });
    await saved;
    assert.deepStrictEqual(here.seen.log, []);
    assert.strictEqual(here.seen.message.textContent, 'Not saved: Device telescope 0 is already registered');

    const left = page({ addPageIsOpen: () => false });
    saved = left.save();
    left.requests.shift().reject(new Error('reset'));
    await saved;
    assert.deepStrictEqual(left.seen.log, ['error: No answer from this box: reset']);
});

test('an empty needed field stops the save at that field', async () => {
    const p = page({ firstEmptyField: () => ({ element: {}, name: 'serial port' }) });
    p.save();
    assert.deepStrictEqual(p.seen.fieldErrors, ['Fill in the serial port.']);
    assert.strictEqual(p.requests.length, 0);
    assert.strictEqual(p.scope.savingForm, 0);
});
