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

// Issue #1764 item 1: Sync time, Restart and Shut down each sit where they
// belong on the This box page, and Shut down is alone at its very bottom, away
// from Restart, so neither is pressed for the other. Pinned by reading
// index.html and app.js, as field_use.test.js does. The real tap sizes on a
// phone are a human check.
//
// Run: node --test AlpacaHTTP/tests/web/server_actions.test.js

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');

const WEB = path.join(__dirname, '..', '..', 'web');
const read = (name) => fs.readFileSync(path.join(WEB, name), 'utf8');

// The markup of the <section> with this id, nested sections included.
function sectionBlock(html, id) {
    const open = html.indexOf(`<section id="${id}"`);
    assert.ok(open >= 0, 'missing ' + id);
    let depth = 0;
    const tag = /<section\b|<\/section>/g;
    tag.lastIndex = open;
    let m;
    while ((m = tag.exec(html)) !== null) {
        depth += m[0] === '</section>' ? -1 : 1;
        if (depth === 0) return html.slice(open, tag.lastIndex);
    }
    assert.fail('unclosed section ' + id);
}

const SERVER_ACTIONS = ['syncTime', 'restartServer', 'shutdownServer'];
const serverActions = (block) => [...block.matchAll(/onclick="([a-zA-Z]+)\(\)"/g)].map((m) => m[1])
    .filter((name) => SERVER_ACTIONS.includes(name));

test('each server action has exactly one button, on the This box page (#1764 item 1)', () => {
    // A second copy could bypass the confirm steps.
    const html = read('index.html');
    assert.deepStrictEqual(serverActions(html), SERVER_ACTIONS);
    assert.deepStrictEqual(serverActions(sectionBlock(html, 'server-tab')), SERVER_ACTIONS);
});

test('Shut down is alone at the bottom, apart from Restart (#1764 item 1)', () => {
    const page = sectionBlock(read('index.html'), 'server-tab');
    const danger = sectionBlock(page, 'shutdown-section');
    assert.deepStrictEqual([...danger.matchAll(/<button/g)].length, 1);
    assert.match(danger, /<button class="btn btn-danger" type="button" onclick="shutdownServer\(\)">/);
    assert.match(sectionBlock(page, 'update-section'), /onclick="restartServer\(\)"/);
    // Nothing follows it, and other sections stand between it and Restart.
    assert.match(page.slice(page.indexOf(danger) + danger.length), /^\s*<\/section>$/);
    const between = page.slice(page.indexOf('restartServer()'), page.indexOf(danger));
    assert.ok((between.match(/<section /g) || []).length >= 2);
});

test('restart and shut down ask first (#1764 item 1)', () => {
    const js = read('app.js');
    for (const name of ['restartServer', 'shutdownServer']) {
        const at = js.indexOf(`async function ${name}()`);
        const body = js.slice(at, js.indexOf('\n}\n', at));
        assert.ok(at > 0 && body.indexOf('confirmDialog(') > 0 && body.indexOf('confirmDialog(') < body.indexOf('fetch('), name);
    }
});

test('the clock error message names the place of Sync time (#1764 item 1)', () => {
    const js = read('app.js');
    assert.ok(js.includes("press Sync time beside the clock on the This box page.')"));
    for (const old of ['bottom of the page', 'Server Actions card', 'Server Info tab']) assert.ok(!js.includes(old), old);
});
