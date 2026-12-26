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

// Unit tests for the text rules of Software update on This box (updateStatusText,
// installerStateText) in format.js -- docs/software-update.md.
//
// Run: node --test AlpacaHTTP/tests/web/update.test.js
//
// The server decides UpdateAvailable with dpkg's ordering; the browser only
// words it. The case that earns this file is the dev-build one: a build
// NEWER than the repository must read as up to date rather than offering the
// older release as an "update", and the wording must say why.

const test = require('node:test');
const assert = require('node:assert');
const path = require('node:path');

const { updateStatusText, installerStateText, renderReleaseNotes,
        channelSelectorState, channelDowngradeNotice, channelSwitchText } =
    require(path.join(__dirname, '..', '..', 'web', 'format.js'));

test('nothing checked yet', () => {
    assert.strictEqual(updateStatusText({ InstalledVersion: '4.1.0', LatestVersion: null, UpdateAvailable: false }),
                       'Not checked yet.');
    assert.strictEqual(updateStatusText(undefined), 'Not checked yet.');
});

test('a newer release is offered by number', () => {
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', LatestVersion: '4.2.0', UpdateAvailable: true }),
        'Version 4.2.0 is available.');
});

test('the same release is up to date', () => {
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', LatestVersion: '4.1.0', UpdateAvailable: false }),
        'Up to date.');
});

test('a dev build newer than the repository is up to date and says so', () => {
    const text = updateStatusText({ InstalledVersion: '4.2.0', LatestVersion: '4.1.0', UpdateAvailable: false });
    assert.match(text, /^Up to date\./);
    assert.match(text, /4\.2\.0/);
    assert.match(text, /4\.1\.0/);
    assert.doesNotMatch(text, /available/);
});

test('a failed check wins over a stale result', () => {
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', LatestVersion: '4.2.0', UpdateAvailable: true,
                           CheckError: 'Update check failed: Could not resolve host: apt.openastro.net' }),
        'Check failed: Update check failed: Could not resolve host: apt.openastro.net');
});

test('a check in progress says so, over a stale result or error', () => {
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', LatestVersion: '4.2.0', UpdateAvailable: true,
                           CheckError: 'timed out', CheckInProgress: true }),
        'Checking for updates...');
    assert.strictEqual(updateStatusText({ InstalledVersion: '4.1.0', CheckInProgress: false }), 'Not checked yet.');
    assert.strictEqual(updateStatusText({ CheckEnabled: false, CheckInProgress: true }),
                       'Checking for updates is turned off in the server configuration.');
});

test('installer states', () => {
    assert.strictEqual(installerStateText({ State: 'idle' }), '');
    assert.strictEqual(installerStateText(undefined), '');
    assert.match(installerStateText({ State: 'running' }), /Installing/);
    assert.match(installerStateText({ State: 'succeeded' }), /finished successfully/);
    assert.strictEqual(installerStateText({ State: 'failed' }), 'The last update failed.');
    assert.strictEqual(installerStateText({ State: 'failed', Detail: 'ActiveState=failed Result=exit-code' }),
                       'The last update failed. (ActiveState=failed Result=exit-code)');
    assert.strictEqual(
        installerStateText({ State: 'unavailable', Detail: 'alpacabridge-update.service is not installed' }),
        'Installing from this page is not available on this host: alpacabridge-update.service is not installed');
    assert.strictEqual(installerStateText({ State: 'unavailable' }),
                       'Installing from this page is not available on this host.');
});

// --- renderReleaseNotes: the docs/releases subset, and nothing from the
// network can become markup.

test('renders the release-notes subset and drops the title line', () => {
    const md = [
        '# AlpacaBridge 4.2.0',
        '',
        'One line summary with **bold** and `code`.',
        '',
        '## Read this first',
        '',
        '- **First bullet.** Details [here](https://example.org/x).',
        '- Second bullet',
        '  wrapped onto a second line.',
        '',
        '```sh',
        'sudo apt update && sudo apt install --only-upgrade alpacabridge',
        '```',
        '',
    ].join('\n');
    const html = renderReleaseNotes(md);
    assert.doesNotMatch(html, /AlpacaBridge 4\.2\.0/);
    assert.match(html, /<p>One line summary with <strong>bold<\/strong> and <code>code<\/code>\.<\/p>/);
    assert.match(html, /<h5>Read this first<\/h5>/);
    assert.match(html, /<ul>\n<li><strong>First bullet\.<\/strong> Details <a href="https:\/\/example\.org\/x" target="_blank" rel="noopener">here<\/a>\.<\/li>/);
    assert.match(html, /<li>Second bullet wrapped onto a second line\.<\/li>\n<\/ul>/);
    assert.match(html, /<pre><code>sudo apt update &amp;&amp; sudo apt install --only-upgrade alpacabridge<\/code><\/pre>/);
});

test('a second top-level heading is rendered, only the first is the title', () => {
    const html = renderReleaseNotes('# Title\n\n# Another\n\ntext');
    assert.match(html, /<h4>Another<\/h4>/);
    assert.doesNotMatch(html, /Title/);
});

test('markup in the notes is text, never tags', () => {
    const html = renderReleaseNotes('- <script>alert(1)</script> and <img src=x onerror=y>');
    assert.doesNotMatch(html, /<script>/);
    assert.doesNotMatch(html, /<img/);
    assert.match(html, /&lt;script&gt;alert\(1\)&lt;\/script&gt;/);
});

test('only http(s) links become anchors', () => {
    assert.match(renderReleaseNotes('[ok](https://a.example/p)'), /<a href="https:\/\/a\.example\/p"/);
    assert.match(renderReleaseNotes('[ok](http://a.example/p)'), /<a href="http:\/\/a\.example\/p"/);
    const bad = renderReleaseNotes('[no](javascript:alert(1)) [no](data:text/html,x)');
    assert.doesNotMatch(bad, /<a /);
    assert.match(bad, /javascript:alert/);
});

test('empty or missing notes render nothing', () => {
    assert.strictEqual(renderReleaseNotes(''), '');
    assert.strictEqual(renderReleaseNotes(undefined), '');
    assert.strictEqual(renderReleaseNotes('# Only a title\n'), '');
});

test('an unterminated fence still renders as code', () => {
    assert.match(renderReleaseNotes('```\nx < y\n'), /<pre><code>x &lt; y<\/code><\/pre>/);
});

test('markdown inside a code span stays literal', () => {
    const html = renderReleaseNotes('Use `[x](https://a.example)` and `**not bold**` here, but [y](https://b.example) is a link.');
    assert.match(html, /<code>\[x\]\(https:\/\/a\.example\)<\/code>/);
    assert.match(html, /<code>\*\*not bold\*\*<\/code>/);
    assert.match(html, /<a href="https:\/\/b\.example" target="_blank" rel="noopener">y<\/a>/);
    assert.doesNotMatch(html, /<code>[^<]*<a /);
});

test('a NUL byte in the notes cannot reach the code-span placeholders', () => {
    const html = renderReleaseNotes('a \u00000\u0000 b `c` d');
    assert.doesNotMatch(html, /undefined/);
    assert.match(html, /<p>a 0 b <code>c<\/code> d<\/p>/);
});

test('a disabled check is worded as such, before any stale result', () => {
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', CheckEnabled: false, LatestVersion: null, UpdateAvailable: false }),
        'Checking for updates is turned off in the server configuration.');
    assert.strictEqual(updateStatusText({ InstalledVersion: '4.1.0', CheckEnabled: true, LatestVersion: null }),
                       'Not checked yet.');
    // A stale answer and a stale error must not outrank the disabled wording.
    assert.strictEqual(
        updateStatusText({ InstalledVersion: '4.1.0', CheckEnabled: false, LatestVersion: '4.2.0', UpdateAvailable: true,
                           CheckError: 'timed out' }),
        'Checking for updates is turned off in the server configuration.');
});

// --- Stable/Beta channel selector (issue #1103)

test('selector shows the host channel and is enabled when idle', () => {
    assert.deepStrictEqual(channelSelectorState({ Channel: 'beta', ChannelOverridden: false }),
                           { value: 'beta', disabled: false, note: '' });
    assert.strictEqual(channelSelectorState({ Channel: 'stable' }).value, 'stable');
    assert.strictEqual(channelSelectorState(undefined).value, 'stable');
});

test('the selector note on Stable names the beta build that stays installed', () => {
    const note = channelSelectorState({ Channel: 'stable', InstalledVersion: '5.0.0~beta2' }).note;
    assert.match(note, /You stay on 5\.0\.0~beta2 until the stable release overtakes it/);
    assert.strictEqual(channelSelectorState({ Channel: 'stable', InstalledVersion: '5.0.0' }).note, '');
    assert.strictEqual(channelSelectorState({ Channel: 'beta', InstalledVersion: '5.0.0~beta2' }).note, '');
});

test('selector is disabled and says why when update_packages_url overrides the channel', () => {
    const state = channelSelectorState({ Channel: 'beta', ChannelOverridden: true });
    assert.strictEqual(state.disabled, true);
    assert.strictEqual(state.value, 'beta');
    assert.match(state.note, /set by update_packages_url/);
});

test('selector is disabled while a switch or an install runs, or the helper is missing', () => {
    assert.strictEqual(channelSelectorState({ Channel: 'stable', ChannelSwitch: { State: 'running' } }).disabled, true);
    assert.strictEqual(channelSelectorState({ Channel: 'stable', Installer: { State: 'running' } }).disabled, true);
    assert.strictEqual(channelSelectorState({ Channel: 'stable', ChannelSwitch: { State: 'unavailable' } }).disabled, true);
    assert.strictEqual(channelSelectorState({ Channel: 'stable', ChannelSwitch: { State: 'succeeded' } }).disabled, false);
});

test('choosing stable on a beta build says the build stays until stable overtakes it', () => {
    const text = channelDowngradeNotice('stable', '5.0.0~beta4');
    assert.match(text, /^You stay on 5\.0\.0~beta4 until the stable release overtakes it\./);
    assert.strictEqual(channelDowngradeNotice('stable', '5.0.0'), '');
    assert.strictEqual(channelDowngradeNotice('beta', '5.0.0~beta4'), '');
    assert.strictEqual(channelDowngradeNotice('stable', undefined), '');
});

test('channel switch progress and result text', () => {
    assert.match(channelSwitchText({ State: 'running' }), /Switching/);
    assert.match(channelSwitchText({ State: 'succeeded' }, true), /was switched/);
    assert.strictEqual(channelSwitchText({ State: 'succeeded' }), '');
    assert.strictEqual(channelSwitchText({ State: 'failed', Detail: 'x' }), '');
    assert.strictEqual(channelSwitchText({ State: 'failed', Detail: 'x' }, true), 'Switching the update channel failed. (x)');
    assert.strictEqual(channelSwitchText({ State: 'idle' }), '');
    assert.strictEqual(channelSwitchText(undefined), '');
});

// The card's HTML ships a disabled selector on Stable and "..." for the
// installed version; only updateRender() fills them in. Opening or reloading
// the page must ask for the status, or a beta host reads as Stable and the
// selector stays locked until Check for updates is pressed.
test('Software update loads its status when the page opens', () => {
    const fs = require('node:fs');
    const app = fs.readFileSync(path.join(__dirname, '..', '..', 'web', 'app.js'), 'utf8');
    const onLoad = app.match(/document\.addEventListener\('DOMContentLoaded', function\(\) \{([\s\S]*?)\n\}\);/);
    assert.ok(onLoad, 'no DOMContentLoaded handler in app.js');
    // Together with every other part of the This box page.
    assert.match(onLoad[1], /^\s*keepSectionInView\(refreshServerInfo\(\)\);$/m);
    assert.match(app, /function refreshServerInfo\(\) \{\n[^}]*\bupdateRefresh\(\)/);
});

// --- Install Update while the rig works: the card's real code from app.js and format.js, on a stub page.

// `replies` maps "GET status" or "POST install" to the Value the server answers, or to an Error with its message.
function updateCard(replies) {
    const fs = require('node:fs');
    const vm = require('node:vm');
    const web = (name) => fs.readFileSync(path.join(__dirname, '..', '..', 'web', name), 'utf8');
    const app = web('app.js');
    const start = app.indexOf('const UPDATE_BASE');
    const end = app.indexOf("// Sync the SBC's system clock", start);
    assert.ok(start > 0 && end > start, 'the software update code was not found in app.js');
    const els = {};
    const sent = [];
    const dialogs = [];
    const ctx = {
        API_BASE: '',
        document: {
            getElementById: (id) => els[id] || (els[id] = {
                textContent: '', dataset: {}, style: {}, options: [], setAttribute() {},
                classList: { add() {}, remove() {}, toggle(name, on) { this[name] = on; } },
            }),
            querySelectorAll: () => [],
        },
        // The headline and strip of the This box page: box_page.test.js.
        setBoxState() {},
        confirmDialog: async (options) => { dialogs.push(options); return true; },
        fetch: async (url, options) => {
            const call = options.method + ' ' + url.split('/').pop();
            sent.push(call);
            const reply = await replies[call];
            return { json: async () => (reply instanceof Error
                ? { ErrorNumber: 0x40B, ErrorMessage: reply.message } : { ErrorNumber: 0, Value: reply }) };
        },
        setInterval: () => 1,
        clearInterval() {},
        setTimeout: () => 1,
    };
    vm.createContext(ctx);
    vm.runInContext(web('format.js') + '\n' + app.slice(start, end), ctx);
    return { ctx, sent, dialogs, message: () => els['update-message'] };
}

const UPDATE_READY = { InstalledVersion: '4.1.0', LatestVersion: '4.2.0', UpdateAvailable: true, RigBusy: null,
                       Installer: { State: 'idle' } };

test('Install Update on a busy rig shows the reason and asks for nothing', async () => {
    const reason = 'Test Mount is tracking. Stop tracking or disconnect it, then try again.';
    const card = updateCard({ 'GET status': { ...UPDATE_READY, RigBusy: reason } });
    await card.ctx.updateInstallClicked();
    assert.strictEqual(card.message().textContent, reason);
    assert.strictEqual(card.message().classList.error, true);
    assert.strictEqual(card.dialogs.length, 0);
    assert.deepStrictEqual(card.sent, ['GET status']);
});

test('a rig that became busy behind the dialog: the refusal is shown on the card', async () => {
    const reason = 'Test Camera is taking an exposure. Try again when it has finished.';
    const card = updateCard({ 'GET status': UPDATE_READY, 'POST install': new Error(reason) });
    await card.ctx.updateInstallClicked();
    assert.strictEqual(card.dialogs.length, 1);
    assert.deepStrictEqual(card.sent, ['GET status', 'POST install']);
    assert.strictEqual(card.message().textContent, reason);
    assert.strictEqual(card.message().classList.error, true);
});

test('Check for updates stays off while its check runs, whatever else reads the status, and gets its name back', async () => {
    const current = { InstalledVersion: '4.2.0', LatestVersion: '4.2.0', CheckEnabled: true };
    let answer;
    const card = updateCard({ 'GET status': current, 'POST check': new Promise((resolve) => { answer = resolve; }) });
    const button = card.ctx.document.getElementById('update-check');
    button.textContent = 'Check for updates';
    const check = card.ctx.updateCheckClicked();
    assert.deepStrictEqual([button.textContent, button.disabled], ['Checking...', true]);
    await card.ctx.updateRefresh();  // This box was left and opened again
    assert.strictEqual(button.disabled, true, 'a second check could be started');
    await card.ctx.updateCheckClicked();
    assert.deepStrictEqual(card.sent, ['POST check', 'GET status']);
    answer(current);
    await check;
    assert.deepStrictEqual([button.textContent, button.disabled], ['Check for updates', false]);
});

test('a good read takes back "Could not read the update status" and no other message', async () => {
    const current = { InstalledVersion: '4.2.0', LatestVersion: '4.2.0', CheckEnabled: true };
    const replies = { 'GET status': new Error('Failed to fetch'), 'POST check': new Error('Could not resolve host') };
    const card = updateCard(replies);
    await card.ctx.updateRefresh();
    assert.strictEqual(card.message().textContent, 'Could not read the update status: Failed to fetch');
    replies['GET status'] = current;
    await card.ctx.updateRefresh();
    assert.strictEqual(card.message().textContent, '');
    await card.ctx.updateCheckClicked();
    await card.ctx.updateRefresh();
    assert.strictEqual(card.message().textContent, 'Could not resolve host', 'the reason a check failed was wiped');
});
