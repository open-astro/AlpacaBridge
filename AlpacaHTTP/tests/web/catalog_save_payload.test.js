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
const path = require('node:path');
const { WEB, readCatalogFixture } = require('./catalog_form_fields.js');
const { controls, inputs, samples, submit, captureCameraEdit } = require('./catalog_submit_form.js');
const recorded = require('../fixtures/catalog_submit_payloads.json');
const schema = require(path.join(WEB, 'catalog_schema.js'));
const descriptors = readCatalogFixture();

test('device form preserves the configure payload for every catalog descriptor', async () => {
    const actual = {};
    for (const descriptor of descriptors) {
        const key = descriptor.vendor + '/' + descriptor.deviceType;
        actual[key] = {};
        for (const [sample, overrides] of samples(descriptor)) {
            const { fields, elements } = inputs(descriptor, sample, overrides);
            actual[key][sample] = await submit(fields, elements);
        }
    }
    assert.deepEqual(actual, recorded);
});

test('catalog save assignments reproduce the hand-written payload for every generic key', () => {
    for (const descriptor of descriptors) {
        const key = descriptor.vendor + '/' + descriptor.deviceType;
        const mapped = controls.filter(control =>
            control.vendor === descriptor.vendor && control.deviceType === descriptor.deviceType);
        const genericKeys = new Set(mapped.filter(control => {
            const field = descriptor.fields.find(field => field.key === control.configKey);
            return field && field.role !== 'Secret' && field.type !== 'recordList'
                && !control.readOnly && control.save !== 'manual';
        }).map(control => control.configKey));
        for (const [sample, overrides] of samples(descriptor)) {
            const { fields } = inputs(descriptor, sample, overrides);
            const values = Object.fromEntries(mapped.map(control => [control.id,
                control.control === 'checkbox' ? Object.hasOwn(fields, control.name) : fields[control.name] ?? null]));
            const expected = Object.fromEntries(Object.entries(recorded[key][sample])
                .filter(([field]) => genericKeys.has(field)));
            // The envelope initializes connectionType even when a conditional catalog field is inactive.
            const envelope = genericKeys.has('connectionType') ? { connectionType: fields.connectionType ?? null } : {};
            const assignments = schema.saveAssignments(descriptor, controls, values);
            assert.deepEqual({ ...envelope, ...assignments }, expected, key + ' ' + sample);
        }
    }
});

test('Player One and iCAM edits keep the saved camera serial', async () => {
    const zwoCamera = descriptors.find(d => d.vendor === 'zwo' && d.deviceType === 'camera');
    const qhyCamera = descriptors.find(d => d.vendor === 'qhy' && d.deviceType === 'camera');
    const qhy = inputs(qhyCamera, 'defaults', { cameraIndex: '0' });
    const byCameraId = captureCameraEdit('camera', 'zwo', { cameraId: 17 }, zwoCamera);
    const moved = await submit(qhy.fields, qhy.elements, {}, { editing: 'true', originalDeviceType: 'camera',
        originalDeviceNumber: '3', cameraEdit: byCameraId });
    assert.equal(moved.cameraIndex, 0);
    for (const vendor of ['touptek', 'altair']) {
        const camera = descriptors.find(d => d.vendor === vendor && d.deviceType === 'camera');
        const cameraEdit = captureCameraEdit('camera', vendor, { serialNumber: [] }, camera);
        const edit = { editing: 'true', originalDeviceType: 'camera', originalDeviceNumber: '3', cameraEdit };
        for (const cameraIndex of ['', '0']) {
            const { fields, elements } = inputs(camera, 'defaults', { cameraIndex, serialNumber: '[object Object]' });
            const unchanged = await submit(fields, elements, {}, edit);
            assert.equal(unchanged.replaces.damagedSerial, true);
            assert.equal(unchanged.serialNumber, undefined);
            assert.equal(unchanged.cameraIndex, undefined);
            const repaired = await submit(fields, elements, {}, { ...edit, cameraEdit: { ...cameraEdit, modified: new Set([vendor + '-camera-index']) } });
            assert.equal(repaired.cameraIndex, cameraIndex === '' ? undefined : 0);
        }
    }
    for (const vendor of ['playerone', 'ioptron', 'qhy', 'gphoto', 'touptek', 'altair', 'zwo']) {
        const camera = descriptors.find(d => d.vendor === vendor && d.deviceType === 'camera');
        for (const cameraIndex of [-1, 2 ** 53]) {
            const edit = { editing: 'true', originalDeviceType: 'camera', originalDeviceNumber: '3',
                cameraEdit: captureCameraEdit('camera', vendor, { cameraIndex }, camera) };
            const manual = { zwoCameraPicker: { read: () => ({ manual: true }) }, zwoCameraIdentityFields: () => ({}) };
            for (const value of ['', '0', '1e10', '0.1e1']) {
                const { fields, elements } = inputs(camera, 'defaults', { cameraIndex: value });
                const repair = await submit(fields, elements, manual, edit);
                assert.equal(repair.cameraIndex, value === '' ? undefined : Number(value), vendor);
            }
        }
    }
    for (const vendor of ['playerone', 'ioptron']) {
        const camera = descriptors.find(d => d.vendor === vendor && d.deviceType === 'camera');
        const exponent = inputs(camera, 'defaults', { cameraIndex: '0.1e1' });
        assert.equal((await submit(exponent.fields, exponent.elements)).cameraIndex, 1);
        // Startup marks an unreadable stored index as -1. An edit must not turn it into zero.
        const invalid = inputs(camera, 'defaults', { cameraIndex: -1 });
        assert.equal((await submit(invalid.fields, invalid.elements)).cameraIndex, -1);
        const saved = { cameraIndex: 1, serialNumber: ' POA-321 ' };
        const changes = schema.editAssignments(camera, saved, controls);
        const serial = changes.find(a => a.id === vendor + '-camera-serial');
        assert.equal(serial.value, saved.serialNumber);
        const { fields, elements } = inputs(camera, 'defaults', saved);
        const editing = { editing: 'true', originalDeviceType: 'camera', originalDeviceNumber: '3',
            originalUniqueId: 'slot-id' };
        const submitEdit = cameraEdit => submit(fields, elements, {}, { ...editing, cameraEdit });
        const capture = config => captureCameraEdit('camera', vendor, config, camera);
        const other = vendor === 'playerone' ? 'ioptron' : 'playerone';
        const switched = captureCameraEdit('camera', other, saved, camera);
        const alias = inputs(camera, 'defaults', { cameraIndex: '0' });
        const change = cameraEdit => submit(alias.fields, alias.elements, {}, { ...editing, cameraEdit });
        assert.equal((await change(switched)).cameraIndex, undefined);
        assert.equal((await change({ ...switched, modified: new Set([vendor + '-camera-index', other + '-camera-index']) })).cameraIndex, 0);
        const damaged = captureCameraEdit('camera', other, { cameraIndex: -1 }, camera);
        assert.equal((await change(damaged)).cameraIndex, undefined);
        assert.equal((await change({ ...damaged, modified: new Set([vendor + '-camera-index']) })).cameraIndex, 0);
        const zwo = descriptors.find(d => d.vendor === 'zwo' && d.deviceType === 'camera');
        const target = inputs(zwo, 'defaults', { cameraIndex: '0', cameraId: '7' });
        const manual = { zwoCameraPicker: { read: () => ({ manual: true }) }, zwoCameraIdentityFields: () => ({}) };
        const switchToZwo = cameraEdit => submit(target.fields, target.elements, manual, { ...editing, cameraEdit });
        assert.equal((await switchToZwo(capture(saved))).cameraIndex, undefined);
        const byIndex = await switchToZwo({ ...capture(saved), modified: new Set(['camera-index']) });
        assert.equal(byIndex.cameraIndex, 0);
        assert.equal(byIndex.cameraId, undefined);
        const byId = await switchToZwo({ ...capture(saved), modified: new Set(['camera-id']) });
        assert.equal(byId.cameraId, 7);
        assert.equal(byId.cameraIndex, undefined);
        const body = await submitEdit(capture(saved));
        const unpinned = await submitEdit(capture({}));
        assert.equal(unpinned.replaces.vendor, vendor);
        assert.equal(unpinned.replaces.cameraIndex, 0);
        const oversized = capture(JSON.parse('{"cameraIndex":9007199254740993}'));
        const blank = inputs(camera, 'defaults', { cameraIndex: '' });
        const omitted = await submit(blank.fields, blank.elements, {}, { ...editing, cameraEdit: oversized });
        assert.equal(omitted.cameraIndex, undefined);
        const corrected = inputs(camera, 'defaults', { cameraIndex: 0 });
        const repair = await submit(corrected.fields, corrected.elements, {}, { ...editing, cameraEdit: oversized });
        assert.equal(repair.cameraIndex, 0);
        assert.equal(repair.replaces.cameraIndex, 2 ** 53);
        assert.equal(repair.replaces.vendor, vendor);
        const stale = capture({ serialNumber: 'bad\nserial' });
        for (const cameraIndex of ['', '0']) {
            const choice = inputs(camera, 'defaults', { cameraIndex, serialNumber: '' });
            const cleared = { ...stale, modified: new Set([serial.id]) };
            const implicit = await submit(choice.fields, choice.elements, {}, { ...editing, cameraEdit: cleared });
            assert.equal(implicit.cameraIndex, undefined, vendor);
            const repairEdit = { ...cleared, modified: new Set([vendor + '-camera-index']) };
            const result = await submit(choice.fields, choice.elements, {}, { ...editing, cameraEdit: repairEdit });
            assert.equal(result.cameraIndex, cameraIndex === '' ? undefined : 0, vendor);
        }
        const untouched = await submitEdit(stale);
        assert.equal(untouched.serialNumber, stale.original.serialNumber);
        const repaired = await submitEdit({ ...stale, modified: new Set([serial.id]) });
        assert.equal(repaired.serialNumber, saved.serialNumber);
        assert.equal(body.replaces.serialNumber, saved.serialNumber);
        assert.equal(body.replaces.uniqueId, 'slot-id');
        assert.equal(body.serialNumber, saved.serialNumber);
        assert.equal(body.cameraIndex, 1);
    }
});

test('a ToupTek thermal switch sends the serial number its picker kept', async () => {
    const descriptor = { vendor: 'touptek', deviceType: 'switch', fields: [] };
    const { fields, elements } = inputs(descriptor, 'defaults', { switchType: 'thermal' });
    const body = await submit(fields, elements,
        { touptekThermalPicker: { read: () => ({ cameraIndex: 1, serialNumber: 'TP2305' }) } });
    assert.equal(body.cameraIndex, 1);
    assert.equal(body.serialNumber, 'TP2305');
});

test('editing a QHY camera keeps its SDK ID and omits the index', async () => {
    const camera = descriptors.find(d => d.vendor === 'qhy' && d.deviceType === 'camera');
    const saved = { cameraId: 'QHY268M-1234' };
    const { fields, elements } = inputs(camera, 'defaults', {});
    for (const { id, value } of schema.editAssignments(camera, saved, controls)) {
        if (value === null) continue;
        elements[id].value = value;
        fields[controls.find(c => c.id === id).name] = value;
    }
    const body = await submit(fields, elements);
    assert.equal(body.cameraId, saved.cameraId);
    assert.equal(elements['qhy-camera-id'].value, saved.cameraId);
    assert.ok(!Object.hasOwn(body, 'cameraIndex'));
});
