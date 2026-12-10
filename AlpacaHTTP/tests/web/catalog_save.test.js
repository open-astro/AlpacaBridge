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
const { saveAssignments } = require('../../web/catalog_schema');
const { readCatalogFixture, readWeb, formFields } = require('./catalog_form_fields');
const catalog = readCatalogFixture();
const controls = formFields(readWeb('index.html'));

test('save reads the selected Remote Alpaca form and keeps fractional numeric inputs', () => {
    const descriptor = catalog.find(d => d.vendor === 'remotealpaca' && d.deviceType === 'camera');
    const values = {
        'remotealpaca-host': 'another device',
        'remotealpaca-camera-host': '  observatory  ',
        'remotealpaca-camera-port': '6180.25',
        'remotealpaca-camera-device-number': '0',
        'remotealpaca-camera-poll-period': '',
    };
    assert.deepEqual(saveAssignments(descriptor, controls, values), {
        upstreamHost: 'observatory', upstreamPort: 6180.25, upstreamDeviceNumber: 0,
    });
});

test('mapped submit controls declare how to save blanks or who handles the field', () => {
    const modes = [null, 'manual', 'raw', 'trim', 'integer', 'integer-or-default', 'dom'];
    for (const element of controls.filter(control => control.configKey)) {
        assert.ok(modes.includes(element.save), element.id);
        if (element.save === 'manual') {
            assert.equal(element.blank, null, element.id);
        } else {
            assert.ok(['default', 'null', 'omit'].includes(element.blank), element.id);
            if (element.control === 'checkbox' && element.save !== 'dom') {
                assert.equal(element.blank, 'default', element.id);
            }
        }
    }
});

test('serial and network settings use the submitted discriminator and integer fallback', () => {
    const descriptor = catalog.find(d => d.vendor === 'synscan' && d.deviceType === 'telescope');
    const values = {
        'synscan-connection-type': 'network',
        'synscan-port-path': '/dev/unused',
        'synscan-baud-rate': '19200',
        'synscan-host': ' host ',
        'synscan-tcp-port': '0',
    };
    const saved = saveAssignments(descriptor, controls, values);
    assert.equal(saved.host, ' host ');
    assert.equal(saved.tcpPort, 11880);
    assert.equal(saved.allowRawMotionCommands, false);
    assert.ok(!Object.hasOwn(saved, 'portPath'));
    assert.ok(!Object.hasOwn(saved, 'baudRate'));
    values['synscan-connection-type'] = 'serial';
    values['synscan-baud-rate'] = '19200.5';
    const serial = saveAssignments(descriptor, controls, values);
    assert.equal(serial.baudRate, 19200);
    assert.equal(serial.portPath, '/dev/unused');
    assert.ok(!Object.hasOwn(serial, 'host'));
});

test('blank limits clear stored values and unchecked fields keep false', () => {
    const descriptor = catalog.find(d => d.vendor === 'skywatcher' && d.deviceType === 'telescope');
    const saved = saveAssignments(descriptor, controls, { 'skywatcher-backlash-enabled-dec': true });
    assert.equal(saved.minAltitudeDeg, null);
    assert.equal(saved.meridianLimitMinutes, null);
    assert.equal(saved.backlashEnabledRA, false);
    assert.equal(saved.backlashEnabledDec, true);
    assert.ok(!Object.hasOwn(saved, 'siteElevation'));
});

test('manual controls, secrets, record lists and read-only fields stay out of the generic payload', () => {
    const descriptor = { vendor: 'sample', deviceType: 'camera', fields: [
        { key: 'ports', type: 'recordList' },
        { key: 'password', type: 'string', role: 'Secret' },
        { key: 'locked', type: 'string' },
        { key: 'picker', type: 'string' },
        { key: 'editOnly', type: 'string' },
    ] };
    const fields = descriptor.fields.map(({ key }) => ({
        ...descriptor, id: key, configKey: key, save: key === 'picker' ? 'manual' : null,
        readOnly: key === 'locked', manual: key === 'editOnly',
    }));
    const values = Object.fromEntries(fields.map(field => [field.id, 'submitted']));
    assert.deepEqual(saveAssignments(descriptor, fields, values), { editOnly: 'submitted' });
    assert.deepEqual(saveAssignments(null, fields, values), {});
});
