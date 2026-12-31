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

const assert = require('node:assert/strict');
const path = require('node:path');

const { WEB, readWeb, formFields } = require('./catalog_form_fields.js');

const app = readWeb('app.js');
const format = require(path.join(WEB, 'format.js'));

function wholeFunction(name) {
    const start = app.indexOf(`function ${name}(`);
    assert.ok(start >= 0, `app.js has no function ${name}`);
    return `${app.slice(start, app.indexOf('\n}\n', start))}\n}\n`;
}

// Submits the device form with `fields` and returns the configuredevice body.
async function submit(fields, elements, extraScope = {}, dataset = {}) {
    const marker = "document.getElementById('device-form').addEventListener('submit', ";
    const start = app.indexOf(marker);
    assert.ok(start >= 0, 'app.js has no device-form submit handler');
    const handlerSource = app.slice(start + marker.length, app.indexOf('\n});\n', start) + 2);
    const helpers = ['applyCameraEdit', 'normalizeDeviceType', 'readOptionalNumber', 'applyOpticsMm', 'parseFilterNamesInput']
        .map(wholeFunction).join('');
    class FormData {
        get(name) { return fields[name] ?? null; }
        has(name) { return name in fields; }
    }
    const posts = [];
    const fetch = async (url, init) => {
        posts.push({ url, body: JSON.parse(init.body) });
        return { json: async () => ({ ErrorNumber: 0 }) };
    };
    elements['form-message'] = { style: {} };
    const scope = {
        ...format,
        zwoCameraPicker: { read: () => ({ cameraIndex: 3 }) },
        zwoDewHeaterPicker: { read: () => ({ cameraIndex: 4 }) },
        playerOneThermalPicker: { read: () => ({ cameraIndex: 5 }) },
        touptekThermalPicker: { read: () => ({ cameraIndex: 6 }) },
        ...require('./catalog_form_fields.js').submitCatalogScope(),
        ...extraScope,
        document: { getElementById: (id) => elements[id] ?? null }, FormData, fetch, API_BASE: '',
        MM_PER_METER: 1000, showFieldError: (field, text) => assert.fail(`field error on ${field}: ${text}`),
        clearFieldErrors: () => {},
        resetDeviceForm: () => {}, setTimeout: () => {}, loadDevices: () => {}, showTab: () => {},
    };
    const handler = new Function('scope', `with (scope) { ${helpers} return (${handlerSource}); }`)(scope);
    await handler.call({ dataset, cameraEdit: dataset.cameraEdit }, { preventDefault: () => {} });
    assert.deepEqual(posts.map((p) => p.url), ['/management/v1/configuredevice']);
    return posts[0].body;
}

const controls = formFields(readWeb('index.html'));

function inputs(descriptor, sample, overrides) {
    const fields = {};
    const elements = {};
    for (const control of controls) {
        if (control.vendor && control.vendor !== descriptor.vendor) continue;
        if (control.deviceType && control.deviceType !== descriptor.deviceType) continue;
        let value = control.markupDefault;
        if (sample !== 'defaults') {
            if (control.control === 'checkbox') value = !value;
            if (control.control === 'number') value = control.name === 'zwoUsbBandwidth' ? '65' : '27.5';
            if (/^asiairPortGpio/.test(control.name)) value = control.markupDefault;
            if (['text', 'password', 'textarea'].includes(control.control)) value = '  Example  ';
        }
        if (control.name === 'celestronFocuserPortPath') value = '/dev/ttyUSB0';
        if (control.name === 'skywatcherSiteLatitude') value = '45';
        if (control.name === 'skywatcherSiteLongitude') value = '5';
        if (Object.hasOwn(overrides, control.configKey)) value = overrides[control.configKey];
        elements[control.id] = { value, checked: value === true };
        if (control.control === 'checkbox' || control.control === 'radio') {
            if (value === true) fields[control.name] = 'on';
        } else if (!(control.name in fields)) {
            fields[control.name] = value;
        }
    }
    Object.assign(fields, {
        deviceType: descriptor.deviceType, vendor: descriptor.vendor, deviceNumber: '2',
    });
    return { fields, elements };
}

// Choose each declared applicability branch, including the parent discriminator
// when the selected discriminator itself is conditional.
function samples(descriptor) {
    const cases = new Map([['defaults', {}], ['filled', {}]]);
    const byKey = new Map(descriptor.fields.map(field => [field.key, field]));
    for (const field of descriptor.fields) {
        const overrides = {};
        let when = field.appliesWhen;
        while (when && !Object.hasOwn(overrides, when.key)) {
            overrides[when.key] = when.value;
            when = byKey.get(when.key)?.appliesWhen;
        }
        if (Object.keys(overrides).length) {
            cases.set(Object.entries(overrides).map(pair => pair.join('=')).join(','), overrides);
        }
    }
    return cases;
}

const captureCameraEdit = new Function(wholeFunction('captureCameraEdit') + 'return captureCameraEdit;')();
module.exports = { controls, inputs, samples, submit, captureCameraEdit };
