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

// Remote access on the This box page (docs/remote-access.md): its words and questions, the QR code in format.js, and
// the page code of app.js that follows a press. The sample answers are shared with test_tailscale.cpp and the Ara app.
//
// Run: node --test AlpacaHTTP/tests/web/tailscale.test.js

const test = require('node:test');
const assert = require('node:assert');
const crypto = require('node:crypto');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const WEB = path.join(__dirname, '..', '..', 'web');
const { remoteAccessView, remoteAccessQuestion, remoteAccessMoves, qrMatrix } = require(path.join(WEB, 'format.js'));
const samples = JSON.parse(fs.readFileSync(path.join(__dirname, '..', 'fixtures', 'tailscale_status.json'), 'utf8'));

test('each state of remote access offers only what works in it', () => {
    const buttons = status => Object.keys(remoteAccessView(status).buttons).join(' ');
    assert.strictEqual(buttons(samples.not_installed), 'on');
    assert.strictEqual(buttons(samples.failed_install), 'on');
    assert.strictEqual(buttons(samples.installing), '');
    assert.strictEqual(buttons(samples.needs_login), 'off');
    assert.strictEqual(buttons(samples.connected), 'off unlink');
    assert.strictEqual(buttons(samples.off_linked), 'on unlink');
    assert.strictEqual(buttons({ State: 'needs_approval', Linked: true }), 'off unlink');
    assert.strictEqual(buttons({ State: 'expired', Linked: true }), 'on unlink');
    assert.strictEqual(buttons({ State: 'unavailable' }), '');
    assert.strictEqual(buttons(samples.not_answering), 'on off unlink');
    assert.strictEqual(buttons(samples.needs_login_hidden), 'on off');
    assert.strictEqual(buttons({ ...samples.off_linked, State: 'connecting' }), 'off unlink');
    assert.strictEqual(buttons({ State: 'connecting' }), 'off');
    // While a unit works, another press would be refused.
    assert.strictEqual(buttons({ ...samples.connected, Action: 'off' }), '');
});

test('the linked account is named wherever the box is linked', () => {
    for (const status of [samples.connected, samples.off_linked, { ...samples.connected, State: 'needs_approval' },
                          { ...samples.connected, State: 'expired' }]) {
        assert.match(remoteAccessView(status).line, /observer@example\.com/);
    }
    assert.match(remoteAccessQuestion('unlink', samples.connected).title, /observer@example\.com/);
});

test('the login link is shown only while somebody has to log in, with the warning', () => {
    for (const [name, status] of Object.entries(samples)) {
        assert.strictEqual(remoteAccessView(status).login, name === 'needs_login', name);
    }
    assert.match(remoteAccessView(samples.needs_login).hint, /Do not share it/);
    assert.match(remoteAccessView(samples.needs_login_hidden).line, /the link is not shown/);
});

test('a failure is told in its own words and a state from the future is not guessed', () => {
    assert.strictEqual(remoteAccessView(samples.failed_install).error, 'This computer has no internet connection.');
    assert.match(remoteAccessView({ State: 'sleeping' }).line, /"sleeping"/);
});

test('the day of the next login is shown, and nothing when it is not known', () => {
    assert.match(remoteAccessView(samples.connected).hint, /good until .*2027/);
    assert.match(remoteAccessView({ ...samples.connected, KeyExpiresAt: null, KeyNeverExpires: true }).hint, /does not expire/);
    assert.strictEqual(remoteAccessView({ ...samples.connected, KeyExpiresAt: null }).hint, '');
});

test('the page asks before it links, unlinks or cuts itself off', () => {
    assert.match(remoteAccessQuestion('on', samples.not_installed).body, /the mount included/);
    assert.strictEqual(remoteAccessQuestion('on', samples.off_linked), null);
    assert.match(remoteAccessQuestion('off', samples.connected).body, /through Tailscale/);
    assert.match(remoteAccessQuestion('unlink', samples.connected).body, /through Tailscale/);
    const lan = { ...samples.connected, ViaTailscale: false };
    assert.strictEqual(remoteAccessQuestion('off', lan), null);
    assert.strictEqual(remoteAccessQuestion('off', samples.needs_login), null);
    assert.doesNotMatch(remoteAccessQuestion('unlink', lan).body, /through Tailscale/);
});

test('only a state that changes by itself is read again and again', () => {
    for (const name of ['installing', 'needs_login', 'not_answering']) assert.ok(remoteAccessMoves(samples[name]), name);
    for (const name of ['not_installed', 'connected', 'off_linked', 'failed_install']) {
        assert.ok(!remoteAccessMoves(samples[name]), name);
    }
    assert.ok(remoteAccessMoves({ ...samples.connected, Action: 'off' }));
    assert.ok(!remoteAccessMoves(null));
});

test('the QR code is the one that an independent reader decoded', () => {
    // Every length from 1 to 106 was read back with jsQR 1.4.0 when this was written; these sums pin those codes.
    const sum = text => crypto.createHash('sha256')
        .update(qrMatrix(text).map(row => row.map(Number).join('')).join('\n')).digest('hex').slice(0, 16);
    const codes = ['A', 'a'.repeat(32), samples.needs_login.LoginUrl, 'b'.repeat(78), 'c'.repeat(106)];
    assert.deepStrictEqual(codes.map(text => qrMatrix(text).length), [21, 25, 29, 33, 37]);
    assert.deepStrictEqual(codes.map(sum), ['f195dbbdf146dae0', '1570cde635246110', '63a0c8e2ca7f35f9', '1892b519b26585ba', 'bd01fa6663a59da9']);
    assert.strictEqual(qrMatrix('d'.repeat(107)), null);
});

// The page code around a press, with a page that only remembers what it is told.
function pressedPage(status, answer) {
    const source = fs.readFileSync(path.join(WEB, 'app.js'), 'utf8');
    const start = source.indexOf('let remoteStatus = null;');
    const end = source.indexOf('// -----', start);
    const elements = {};
    const element = () => ({ textContent: '', dataset: {}, classList: { toggle() {} }, replaceChildren() {}, addEventListener() {} });
    const sent = [];
    const context = vm.createContext({
        API_BASE: '', boxPageOpen: true, clearTimeout() {}, setTimeout: () => 1, window: { location: { port: '6800' } },
        document: { getElementById: id => (elements[id] ??= element()), createElement: element },
        remoteAccessView, remoteAccessQuestion, remoteAccessMoves, qrMatrix, confirmDialog: async () => true,
        fetch: async (url, options) => {
            sent.push(options.method + ' ' + url);
            return { json: async () => answer(options.method) };
        },
    });
    vm.runInContext(source.slice(start, end), context);
    context.remoteRender(status);
    return { press: action => context.remoteClicked(action), sent, text: id => elements[id].textContent };
}

test('a press that cuts the page off says so, also when the answer was lost', async () => {
    for (const lost of [false, true]) {
        const page = pressedPage(samples.connected, () => {
            if (lost) throw new Error('Failed to fetch');
            return { ErrorNumber: 0, Value: { ...samples.connected, Action: 'off' } };
        });
        await page.press('off');
        assert.match(page.text('remote-message'), /cut off now/);
        assert.deepStrictEqual(page.sent, ['POST /management/v1/tailscale/off'], 'not pressed or asked again');
    }
});

test('a refused press shows the reason of the box, also through Tailscale', async () => {
    for (const [status, action] of [[samples.not_installed, 'on'], [samples.connected, 'off'], [samples.connected, 'unlink']]) {
        const page = pressedPage(status, method => method === 'POST'
            ? { ErrorNumber: 1035, ErrorMessage: 'Remote access is being changed; try again when that has finished' }
            : { ErrorNumber: 0, Value: status });
        await page.press(action);
        assert.match(page.text('remote-message'), /^Remote access is being changed/);
    }
});
