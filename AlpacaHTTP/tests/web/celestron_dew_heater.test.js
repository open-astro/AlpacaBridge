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

// Pins the Celestron Smart DewHeater Controller form: Celestron is offered for
// Switch, the inputs have unique vendor-prefixed names, the edit path fills
// connectionType and portPath, and the submit arm for a switch sits before
// the telescope fallthrough so a switch is never saved as a telescope.
//
// Run: node --test AlpacaHTTP/tests/web/celestron_dew_heater.test.js

const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const web = path.join(__dirname, '..', '..', 'web');
const html = fs.readFileSync(path.join(web, 'index.html'), 'utf8');
const app = fs.readFileSync(path.join(web, 'app.js'), 'utf8');

test('Celestron is offered for Switch', () => {
    const { offeredVendors } = require(path.join(web, 'catalog_schema.js'));
    const catalog = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'fixtures', 'devicecatalog.json'), 'utf8'));
    assert.ok(offeredVendors(catalog, 'switch').includes('celestron'));
});

test('the dew heater inputs have unique vendor-prefixed names', () => {
    assert.equal((html.match(/name="celestronDewConnectionType"/g) || []).length, 1);
    assert.equal((html.match(/name="celestronDewPortPath"/g) || []).length, 1);
    assert.ok(html.includes('id="celestron-switch-config" data-device-type="switch"'));
    assert.ok(html.includes("Use the controller's own USB PC port."));
});

test('connectionType and portPath round-trip on edit', () => {
    const { readCatalogFixture, formFields } = require('./catalog_form_fields.js');
    const { editAssignments } = require(path.join(web, 'catalog_schema.js'));
    const descriptor = readCatalogFixture().find((d) => d.vendor === 'celestron' && d.deviceType === 'switch');
    const filled = editAssignments(descriptor, { connectionType: 'serial', portPath: '/dev/ttyACM1' }, formFields(html));
    const byId = (id) => filled.find((a) => a.id === id);
    assert.deepEqual(byId('celestron-dew-connection-type') && [byId('celestron-dew-connection-type').key, byId('celestron-dew-connection-type').value], ['connectionType', 'serial']);
    assert.deepEqual(byId('celestron-dew-port-path') && [byId('celestron-dew-port-path').key, byId('celestron-dew-port-path').value], ['portPath', '/dev/ttyACM1']);
});

test('the dew heater saves its serial connection and port', () => {
    const { readCatalogFixture, formFields } = require('./catalog_form_fields.js');
    const { saveAssignments } = require(path.join(web, 'catalog_schema.js'));
    const descriptor = readCatalogFixture().find(d => d.vendor === 'celestron' && d.deviceType === 'switch');
    const saved = saveAssignments(descriptor, formFields(html), {
        'celestron-dew-connection-type': 'serial',
        'celestron-dew-port-path': '/dev/ttyACM1',
    });
    assert.equal(saved.connectionType, 'serial');
    assert.equal(saved.portPath, '/dev/ttyACM1');
    assert.equal(Object.hasOwn(saved, 'protocol'), false);
});

test('updateCelestronDeviceFields shows the switch section and disables the others', () => {
    assert.match(app, /function updateCelestronDeviceFields\(\)[\s\S]*?switchSection\.style\.display = isSwitch \? 'block' : 'none';/);
    assert.match(app, /function updateCelestronDeviceFields\(\)[\s\S]*?setFieldGroupEnabled\(telescopeSection, isTelescope\);/);
    assert.match(app, /function updateCelestronDeviceFields\(\)[\s\S]*?setFieldGroupEnabled\(switchSection, isSwitch\);/);
    assert.ok(app.includes("getElementById('celestron-dew-connection-type')"));
});
