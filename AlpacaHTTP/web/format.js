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

// Pure formatting helpers for the web UI, split out of app.js so they can be
// tested (open-astro#385).
//
// `node --check` was the only automated gate on the hand-written web UI
// JavaScript, and a syntax check catches a missing brace and nothing else.
// That was defensible while app.js was DOM wiring; these two functions have a
// real contract with three separate fallback guards, one of which (an engine
// that ignores hourCycle and answers in 12-hour form) renders a
// plausible-looking WRONG time rather than an obvious failure. They were
// verified by hand once, under several TZ settings and with
// Intl.DateTimeFormat monkey-patched; that table is now
// AlpacaHTTP/tests/web/format.test.js and runs in CI.
//
// Nothing here touches the DOM or any app.js global, which is the whole point:
// the file loads before app.js in index.html and is `require`-able from Node
// with no browser stub. Keep it that way -- a helper that reaches for
// `document` belongs in app.js.

// open-astro#354: the header clock rendered toISOString(), which is UTC by
// definition, while the server's own log lines are written through
// localtime_r() (logging_adapter.cpp, logging.cpp). The two disagreed about
// which zone they were in with nothing on screen saying so, and correlating a
// header reading against a log line meant knowing the host's offset and doing
// the arithmetic by eye.
//
// This renders the same instant in the SERVER's zone when the description
// payload names one (its TimeZone field, an IANA name read from the host,
// which is the zone the log lines are in), else in the viewer's own zone,
// and keeps a zone label either way so the reading stays unambiguous. The
// two tiers differ for a remote operator: a rig in a paddock twelve hours
// away should read as the rig's wall clock, since that is what its logs say.
//
// `timeZone` is optional. An empty or unrecognised value (Intl throws a
// RangeError for a name its tz database lacks) takes the viewer-zone tier,
// which was the whole behaviour before the field existed; and if Intl cannot
// produce the parts at all, the previous UTC rendering: a wrong-looking
// clock is worse than an unfashionable one.
function localZoneLabel(date, timeZone) {
    try {
        const options = { timeZoneName: 'short' };
        if (timeZone) {
            options.timeZone = timeZone;
        }
        const part = new Intl.DateTimeFormat(undefined, options)
            .formatToParts(date)
            .find((p) => p.type === 'timeZoneName');
        return part ? part.value : '';
    } catch (e) {
        return '';
    }
}

// True when a synctime Value (whole seconds) can become a valid Date. Number.isFinite
// alone passes 1e15, which is finite but far outside the +-8.64e15 ms Date range
// (issue #511); such a Value is the same error case as a non-numeric one.
function isValidClockSeconds(value) {
    return Number.isFinite(value) && !Number.isNaN(new Date(value * 1000).getTime());
}

// The text the live server clock shows when GET /management/v1/synctime answers
// with an Alpaca error, or '' when the reply is not one (issue #677). The #670
// refusal of a host clock outside 2000..2100 UTC carries the fix in its
// ErrorMessage, so the clock says it rather than keeping a stale time.
function serverClockError(result) {
    if (!result || typeof result.ErrorNumber !== 'number' || result.ErrorNumber === 0) {
        return '';
    }
    const message = typeof result.ErrorMessage === 'string' ? result.ErrorMessage.trim() : '';
    return message || 'Server clock error ' + result.ErrorNumber;
}

// What the live server clock knows after one GET /management/v1/synctime.
// `state` is the previous { offsetMs, errorText }; `result` is the parsed
// reply, or null when the fetch failed (server unreachable, or a body that is
// not JSON); `midpointMs` is the browser time halfway through the round trip,
// when the server is assumed to have read its clock (Value is whole seconds).
//
// A reply sets errorText from serverClockError() and, when it carries a usable
// time, the offset. The validity check is not paranoia about our own server
// (open-astro#389): a non-numeric Value would make the offset NaN, an Invalid
// Date that throws on every one-second tick; isValidClockSeconds() also rejects
// a finite but out-of-range Value (#511). Any other bad reply keeps the old
// offset.
//
// A failed fetch keeps the offset, so the clock keeps ticking locally rather
// than blanking to --:--:--, and clears errorText (issue #2087): an earlier
// refusal says nothing about the clock now, and its advice to use Sync Time
// cannot work while the server is unreachable.
function serverClockAfterRefresh(state, result, midpointMs) {
    if (result === null) {
        return { offsetMs: state.offsetMs, errorText: '' };
    }
    let offsetMs = state.offsetMs;
    if (result && result.ErrorNumber === 0 && isValidClockSeconds(result.Value)) {
        offsetMs = (result.Value * 1000) - midpointMs;
    }
    return { offsetMs: offsetMs, errorText: serverClockError(result) };
}

function formatServerClock(date, timeZone) {
    if (Number.isNaN(date.getTime())) {
        // No time to show; the UTC arm below would throw on toISOString().
        return '--:--:--';
    }
    if (timeZone) {
        // Prove the zone before using it: the viewer-zone tier is the right
        // fallback for a name this browser's Intl does not know, and it must
        // not be collapsed into the UTC tier below, which exists for a
        // broken engine, not a stale tz database.
        try {
            new Intl.DateTimeFormat('en-CA', { timeZone: timeZone });
        } catch (e) {
            return formatServerClock(date, '');
        }
    }
    try {
        const options = {
            year: 'numeric',
            month: '2-digit',
            day: '2-digit',
            hour: '2-digit',
            minute: '2-digit',
            second: '2-digit',
            hourCycle: 'h23',
            timeZoneName: 'short'
        };
        if (timeZone) {
            options.timeZone = timeZone;
        }
        const parts = new Intl.DateTimeFormat('en-CA', options).formatToParts(date).reduce((acc, part) => {
            acc[part.type] = part.value;
            return acc;
        }, {});
        if (!parts.year || !parts.month || !parts.day || !parts.hour || !parts.minute || !parts.second) {
            throw new Error('incomplete date parts');
        }
        // hourCycle predates neither Chrome 73 nor Safari 14.1; an older
        // browser ignores it, en-CA falls back to 12-hour, and the reduce
        // above drops the AM/PM part -- 23:30 would render as 11:30 with
        // nothing to say which half of the day it is. A dayPeriod part is
        // exactly that case, so treat it as unusable and take the fallback.
        if (parts.dayPeriod) {
            throw new Error('12-hour clock, hourCycle unsupported');
        }
        // The date parts come from en-CA for its year-month-day ordering, but
        // that locale renders most zones as a GMT offset (it carries only the
        // North American abbreviations). The label is asked for again in the
        // viewer's own locale, which yields the abbreviation an operator
        // recognises (NZST rather than GMT+12) wherever the browser has one,
        // and falls back to the offset where it does not.
        const zone = localZoneLabel(date, timeZone) || parts.timeZoneName || '';
        if (!zone) {
            // An engine that accepted the options but produced no zone part
            // would otherwise render a bare "2026-09-11 23:30:48" -- an
            // unlabelled local time, which is the exact ambiguity this
            // function exists to remove. Take the labelled UTC fallback.
            throw new Error('no zone label');
        }
        const suffix = ` (${zone})`;
        // Pad the hour rather than trusting hour: '2-digit': some ICU
        // versions hand back a single digit for 0-9 once hourCycle forces a
        // non-default cycle, which makes the header jitter by a character on
        // the hour. The other fields are unaffected, but pad them the same
        // way so one rule covers the line.
        const pad = (value) => String(value).padStart(2, '0');
        return `${parts.year}-${pad(parts.month)}-${pad(parts.day)} ` +
               `${pad(parts.hour)}:${pad(parts.minute)}:${pad(parts.second)}${suffix}`;
    } catch (e) {
        // Parenthesised like the normal path, so the two read as one format
        // and the only difference an operator sees is the zone itself.
        return date.toISOString().replace('T', ' ').substring(0, 19) + ' (UTC)';
    }
}

// Decides what the header build badge shows for a /management/v1/buildinfo
// payload: null to hide it, else {label, title, href} (href '' when there is
// nowhere to link). Pure, and here rather than in app.js because this is the
// one rule in the feature that has already been wrong once in review --
// updateHeaderBuildBadge() now does nothing but apply the result, and
// AlpacaHTTP/tests/web/buildbadge.test.js pins it.
//
// isRelease -- HEAD sits exactly on a vX.Y.Z tag -- is the ONLY release
// signal. The first cut also hid the badge when the branch name read "HEAD",
// as a proxy for the detached checkout that packaging does, but
// `git rev-parse --abbrev-ref HEAD` answers "HEAD" for EVERY detached
// checkout: a PR head fetched with `git fetch origin pull/N/head && git
// checkout FETCH_HEAD`, a `git checkout <sha>` to test an older commit, any
// actions/checkout build. Those are dev builds, and hiding the badge made
// them read as official releases -- the exact failure the badge exists to
// prevent. A detached non-release build is labelled by its commit instead,
// since "HEAD" names nothing to a reader.
function buildBadgeLabel(info) {
    const source = info || {};
    const branch = source.GitBranch || source.gitBranch || '';
    const commit = source.GitCommit || source.gitCommit || '';
    const dirty = !!(source.GitDirty !== undefined ? source.GitDirty : source.gitDirty);
    const isRelease = !!(source.GitIsRelease !== undefined ? source.GitIsRelease : source.gitIsRelease);
    const remoteUrl = source.GitRemoteUrl || source.gitRemoteUrl || '';

    if (isRelease || !branch || branch === 'unknown') {
        return null;
    }

    const detached = branch === 'HEAD';
    const haveCommit = !!commit && commit !== 'unknown';
    // Link to the commit, not the branch: a local checkout's branch name
    // (e.g. a PR head fetched under an arbitrary local name) often has no
    // matching ref on the remote, but the commit itself is always valid
    // there since it's the same object fetched from origin. A detached
    // checkout has no branch ref to link to at all.
    const href = (remoteUrl && haveCommit) ? remoteUrl + '/commit/' + encodeURIComponent(commit) : '';
    return {
        label: (detached ? 'detached' : branch) + (haveCommit ? '@' + commit : '') + (dirty ? '*' : ''),
        title: 'Running from a non-release checkout: ' +
            (detached ? 'detached HEAD' : 'branch ' + branch) +
            (haveCommit ? ', commit ' + commit : '') +
            (dirty ? ' (uncommitted changes present)' : '') +
            // Only promise a click when there is somewhere to go.
            (href ? ' -- click to open this commit on GitHub' : ''),
        href: href
    };
}

// Software update card (docs/software-update.md): the one-line summary of a
// /management/v1/update/status payload. Pure so node can pin every shape,
// including the one that matters most: a dev build NEWER than the repository
// must read as up to date, not as an available "update" backwards.
function updateStatusText(status) {
    const source = status || {};
    const installed = String(source.InstalledVersion || '');
    const latest = source.LatestVersion ? String(source.LatestVersion) : '';
    if (source.CheckEnabled === false) {
        return 'Checking for updates is turned off in the server configuration.';
    }
    if (source.CheckInProgress) {
        return 'Checking for updates...';
    }
    if (source.CheckError) {
        return 'Check failed: ' + source.CheckError;
    }
    if (!latest) {
        return 'Not checked yet.';
    }
    if (source.UpdateAvailable) {
        return 'Version ' + latest + ' is available.';
    }
    if (installed && installed !== latest) {
        return 'Up to date. This build (' + installed + ') is newer than the repository release ' + latest + '.';
    }
    return 'Up to date.';
}

// The installer half of the same payload. '' when there is nothing to say.
function installerStateText(installer) {
    const source = installer || {};
    const detail = source.Detail ? String(source.Detail) : '';
    switch (source.State) {
        case 'running':
            return 'Installing the update. The server restarts when it finishes.';
        case 'succeeded':
            return 'The last update finished successfully.';
        case 'failed':
            return 'The last update failed.' + (detail ? ' (' + detail + ')' : '');
        case 'unavailable':
            return 'Installing from this page is not available on this host' + (detail ? ': ' + detail : '.');
        default:
            return '';
    }
}

// Channel selector of the Software Update card (docs/software-update.md).
// `status` is the /management/v1/update/status payload. The selector shows the
// host's effective channel and is disabled, with the reason, while
// update_packages_url pins the check (ChannelOverridden) or a switch/install
// is running.
function channelSelectorState(status) {
    const source = status || {};
    const value = source.Channel === 'beta' ? 'beta' : 'stable';
    if (source.ChannelOverridden) {
        return { value, disabled: true, note: 'set by update_packages_url' };
    }
    const switching = (source.ChannelSwitch || {}).State === 'running';
    const installing = (source.Installer || {}).State === 'running';
    if (switching) return { value, disabled: true, note: 'Switching the channel...' };
    if (installing) return { value, disabled: true, note: 'An update is installing.' };
    if ((source.ChannelSwitch || {}).State === 'unavailable') {
        return { value, disabled: true, note: 'Not available on this host.' };
    }
    return { value, disabled: false, note: channelDowngradeNotice(value, source.InstalledVersion) };
}

// What choosing Stable does to a host on a beta build: apt never downgrades,
// so the build stays until the stable release overtakes it. '' when the
// installed version is not a pre-release, or the choice is not Stable.
function channelDowngradeNotice(choice, installedVersion) {
    const installed = String(installedVersion || '');
    if (choice !== 'stable' || installed.indexOf('~') < 0) return '';
    return 'You stay on ' + installed + ' until the stable release overtakes it. ' +
           'The update card then offers stable releases only.';
}

// The channel helper half of the payload; '' when there is nothing to say.
// A finished switch is reported only when this page started it: the helper's
// transcript outlives the run, and a reload weeks later must not repeat it.
function channelSwitchText(channelSwitch, startedHere) {
    const source = channelSwitch || {};
    if (source.State !== 'running' && !startedHere) return '';
    switch (source.State) {
        case 'running':
            return 'Switching the update channel...';
        case 'succeeded':
            return 'The update channel was switched. Check for updates to see what it offers.';
        case 'failed':
            return 'Switching the update channel failed.' + (source.Detail ? ' (' + source.Detail + ')' : '');
        default:
            return '';
    }
}

// Release notes for the Software Update card (docs/software-update.md).
//
// docs/releases/X.Y.Z.md is written in a small Markdown subset: "#"/"##"
// headings, "-" bullets, paragraphs, **bold**, `code`, [links](https://...)
// and fenced code blocks. This renders exactly that subset and nothing else.
// Everything is HTML-escaped BEFORE any tag is produced, tags come only
// from the parsed structure, and a link is emitted only for an http(s)
// target, so notes fetched from the network can never inject markup. The
// leading "# AlpacaBridge X.Y.Z" title is dropped: the card names the
// version itself.
function escapeNotesHtml(text) {
    return String(text)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;')
        .replace(/'/g, '&#39;');
}

function renderNotesInline(escaped) {
    // Operates on already-escaped text; the patterns contain no characters
    // that escaping changes. Code spans are lifted out first so that bold
    // and link syntax inside backticks stays literal, as Markdown means it.
    const spans = [];
    let out = escaped.replace(/`([^`]+)`/g, (match, code) => {
        spans.push('<code>' + code + '</code>');
        return '\u0000' + (spans.length - 1) + '\u0000';
    });
    out = out.replace(/\*\*([^*]+)\*\*/g, '<strong>$1</strong>');
    out = out.replace(/\[([^\]]+)\]\((https?:\/\/[^\s)]+)\)/g,
        '<a href="$2" target="_blank" rel="noopener">$1</a>');
    return out.replace(/\u0000(\d+)\u0000/g, (match, index) => spans[Number(index)]);
}

function renderReleaseNotes(markdown) {
    // NUL is the code-span placeholder delimiter below and has no place in
    // notes; strip it so notes carrying it cannot confuse the placeholders.
    const lines = String(markdown || '').replace(/\u0000/g, '').replace(/\r\n?/g, '\n').split('\n');
    const html = [];
    let paragraph = [];
    let inList = false;
    let inFence = false;
    let fence = [];
    let titleSeen = false;

    const flushParagraph = () => {
        if (paragraph.length) {
            html.push('<p>' + renderNotesInline(escapeNotesHtml(paragraph.join(' '))) + '</p>');
            paragraph = [];
        }
    };
    const closeList = () => {
        if (inList) {
            html.push('</ul>');
            inList = false;
        }
    };

    for (const raw of lines) {
        const line = raw.replace(/\s+$/, '');
        if (inFence) {
            if (/^```/.test(line)) {
                html.push('<pre><code>' + escapeNotesHtml(fence.join('\n')) + '</code></pre>');
                fence = [];
                inFence = false;
            } else {
                fence.push(line);
            }
            continue;
        }
        if (/^```/.test(line)) {
            flushParagraph();
            closeList();
            inFence = true;
            continue;
        }
        const heading = /^(#{1,6})\s+(.*)$/.exec(line);
        if (heading) {
            flushParagraph();
            closeList();
            if (heading[1].length === 1 && !titleSeen) {
                titleSeen = true;  // the "# AlpacaBridge X.Y.Z" title
                continue;
            }
            const level = heading[1].length === 1 ? 4 : 5;
            html.push('<h' + level + '>' + renderNotesInline(escapeNotesHtml(heading[2])) + '</h' + level + '>');
            continue;
        }
        const bullet = /^\s*[-*]\s+(.*)$/.exec(line);
        if (bullet) {
            flushParagraph();
            if (!inList) {
                html.push('<ul>');
                inList = true;
            }
            html.push('<li>' + renderNotesInline(escapeNotesHtml(bullet[1])) + '</li>');
            continue;
        }
        if (line.trim() === '') {
            flushParagraph();
            closeList();
            continue;
        }
        if (inList) {
            // A wrapped bullet continues the previous item.
            html[html.length - 1] = html[html.length - 1].replace(/<\/li>$/,
                ' ' + renderNotesInline(escapeNotesHtml(line.trim())) + '</li>');
            continue;
        }
        paragraph.push(line.trim());
    }
    if (inFence) {
        while (fence.length && fence[fence.length - 1] === '') fence.pop();
        html.push('<pre><code>' + escapeNotesHtml(fence.join('\n')) + '</code></pre>');
    }
    flushParagraph();
    closeList();
    return html.join('\n');
}

// open-astro#392: the Host check rows of the server settings area.
// The names default.yaml says are always allowed (the text after "Always
// allowed: ", no final dot); a test pins this to that file.
const HOST_CHECK_ALWAYS_ALLOWED =
    "IP addresses, localhost and *.localhost, this machine's hostname, *.local, *.home.arpa and *.internal";

// Issue #1764: the check applies to every request's Host (reject_disallowed_host
// in router.cpp), not only to the browser that turns it on, so the toggle row
// warns before another client is locked out.
const HOST_CHECK_LOCKOUT_NOTE =
    'Other clients (NINA, a phone, a second browser) that reach this server by a name that is not ' +
    'allowed will be refused, so add every name they use first.';

// What the two Host check rows render from the description Value. null when
// the server does not report the setting (an older build), so no row shows a
// toggle that reads as "off". Both rows are always editable (open-astro#787).
function hostCheckSettings(desc) {
    if (!desc || typeof desc.HostCheckEnabled !== 'boolean') {
        return null;
    }
    return {
        enabled: desc.HostCheckEnabled,
        hosts: typeof desc.AllowedHosts === 'string' ? desc.AllowedHosts : '',
    };
}

// #1509: the saved discovery port the description reports, or null when the
// server does not report one (an older build) so the row is not shown.
function discoveryPortSetting(desc) {
    const port = desc && desc.DiscoveryPort;
    return Number.isInteger(port) && port >= 1 && port <= 65535 ? port : null;
}

// The message to show for a settings PUT, or '' when it saved. The server
// refuses a lockout with HTTP 400 and the reason in ErrorMessage, so the body
// is read before the status decides anything.
function settingsSaveError(status, data) {
    const ok = status >= 200 && status < 300;
    const isEnvelope = data !== null && typeof data === 'object' && typeof data.ErrorNumber === 'number';
    if (ok && isEnvelope && data.ErrorNumber === 0) {
        return '';
    }
    const message = isEnvelope && typeof data.ErrorMessage === 'string' ? data.ErrorMessage.trim() : '';
    if (message) {
        return message;
    }
    if (!ok) {
        return `HTTP error! status: ${status}`;
    }
    return isEnvelope ? `Server error ${data.ErrorNumber}` : 'Unknown server error';
}

function wifiSsidKey(item) {
    return item && typeof item.SsidHex === 'string' ? item.SsidHex.toLowerCase() : String((item && item.Ssid) || '');
}

function wifiSsidLabel(item, displayCount) {
    const label = String((item && item.Ssid) || '');
    const hex = item && typeof item.SsidHex === 'string' ? item.SsidHex : '';
    return displayCount > 1 && hex ? `${label} (${hex})` : label;
}

// Issue #856: the Client adapter choices from GET wifi/status. The first is
// Automatic (no preference, value ""); then each adapter by interface and
// permanent MAC, its value the MAC. One that reports no MAC (a virtual
// interface) or is the hotspot's own interface is listed but cannot be chosen;
// its value is never a MAC, so a second interface sharing the radio's MAC
// keeps the selection. `selected` is the stored preference when an option can
// carry it, else "".
function wifiAdapterOptions(status) {
    const adapters = status && Array.isArray(status.Adapters) ? status.Adapters : [];
    const device = String((status && status.Device) || '');
    const options = [{ value: '', label: 'Automatic', disabled: false }];
    for (const adapter of adapters) {
        const iface = String((adapter && adapter.Interface) || '?');
        const mac = String((adapter && adapter.Mac) || '');
        const isAp = !!(adapter && adapter.IsAp);
        let label = iface + (mac ? ' (' + mac + ')' : ' (no MAC)');
        if (isAp) label += ', hotspot';
        else if (iface === device) label += ', in use';
        options.push({ value: isAp || !mac ? 'none:' + iface : mac, label, disabled: isAp || !mac });
    }
    const preferred = String((status && status.PreferredMac) || '');
    const selected = preferred && options.some((o) => o.value === preferred) ? preferred : '';
    return { options, selected };
}

// The server accepts each ASIAIR GPIO line on at most one port (router.cpp).
// Returns a message naming the first repeated line, or null. `gpios` holds one
// number per port row in order; NaN (a blank row) is skipped.
function asiairDuplicateGpioError(gpios) {
    const firstRow = new Map();
    for (let i = 0; i < gpios.length; i += 1) {
        const gpio = gpios[i];
        if (Number.isNaN(gpio)) continue;
        if (firstRow.has(gpio)) {
            return `GPIO ${gpio} is selected for ports ${firstRow.get(gpio) + 1} and ${i + 1}. ` +
                'Each GPIO line can be used on only one port.';
        }
        firstRow.set(gpio, i);
    }
    return null;
}

// The alignmentMode values the SynScan and Celestron drivers accept (#860);
// anything else reads as 'auto', as the server's sanitize drops it.
function normalizeAlignmentMode(value) {
    return value === 'altaz' || value === 'equatorial' ? value : 'auto';
}

// Status dot for a configureddevices row: green = driver loaded, a client
// Connected and a client request in the last 60 s, yellow "quiet" = Connected
// but no client request for longer than that (issue #1764), yellow "idle" =
// loaded and no client connected (the hardware is not probed until a connect),
// red = LoadError, LastConnectError, a LinkFault (connected or not), or
// Connected missing/non-boolean (unavailable).
// Green means a client is connected AND the device still replies, so any latched
// LinkFault turns the device red. Each red reason carries its own label, and the
// red text joins every reason. The activity fields come from the router's
// per-client registry (ActiveClients, LastClientRequestAgeMs, absent when no
// client request is inside the 10 minute window); a row without ActiveClients
// (an older server) keeps the plain Connected reading. A client that polls
// slower than 60 s shows yellow, by design.
const CLIENT_REQUEST_FRESH_MS = 60000;

function deviceStatus(device) {
    const d = device || {};
    const reasons = [];
    if (d.LoadError === true) reasons.push('Driver failed to load, see the server log');
    if (d.LastConnectError) reasons.push('Last connect failed: ' + String(d.LastConnectError));
    if (d.LinkFault) reasons.push('Device not responding: ' + String(d.LinkFault));
    if (reasons.length > 0) return { state: 'error', text: reasons.join('; ') };
    if (d.Connected === true && typeof d.ActiveClients === 'number') {
        const age = d.LastClientRequestAgeMs;
        if (typeof age === 'number' && Number.isFinite(age) && age >= 0) {
            if (age <= CLIENT_REQUEST_FRESH_MS) return { state: 'connected', text: 'Client connected' };
            return { state: 'quiet', text: 'Connected, no client request for ' + Math.floor(age / 1000) + ' s' };
        }
        return { state: 'quiet', text: 'Connected, no client request in the last 10 min' };
    }
    if (d.Connected === true) return { state: 'connected', text: 'Client connected' };
    if (d.Connected === false) return { state: 'idle', text: 'Idle, no client connected' };
    return { state: 'error', text: 'Status unavailable' };
}

// The stale-data banner (issue #1764 item 5). `failures` is the count of
// consecutive failed device status polls (refused, timed out, non-OK, not JSON
// or a non-zero ErrorNumber), `lastGoodAt` the browser time (ms) of the last
// good poll or null, `now` the browser time. The banner and the rows' stale
// marker show from the first failure and clear on the next good poll. The age
// is whole seconds on the browser's own clock, never the server's. The delay
// before the next poll backs off 5, 5, 10, then 15 s (the cap) after 1, 2, 3
// and 4 or more failures; a good poll resets it to 5 s. With the 4 s request
// timeout a stopped server shows the banner within 10 s: a refused poll fails
// at most 5 s after the stop, a hung one at most 9 s.
const STATUS_POLL_MS = 5000;
const STATUS_POLL_TIMEOUT_MS = 4000;
const STATUS_POLL_BACKOFF_MS = [5000, 5000, 10000, 15000];

function linkStatus(failures, lastGoodAt, now) {
    if (!(failures > 0)) return { banner: false, stale: false, text: '', nextDelayMs: STATUS_POLL_MS };
    const step = Math.min(failures, STATUS_POLL_BACKOFF_MS.length) - 1;
    let text = 'Connection to the bridge lost, retrying. ';
    if (typeof lastGoodAt === 'number' && Number.isFinite(lastGoodAt)) {
        text += 'Last update ' + Math.max(0, Math.floor((now - lastGoodAt) / 1000)) + ' s ago.';
    } else {
        text += 'No device data received yet.';
    }
    return { banner: true, stale: true, text, nextDelayMs: STATUS_POLL_BACKOFF_MS[step] };
}

// Site coordinates in the Configured Settings list: finite numbers print at a
// fixed 6 decimals (about 0.11 m); display only, the stored value keeps full
// precision. Any other type returns null so the caller keeps its own path.
// A value that rounds to zero from below prints "0.000000", never "-0.000000".
function formatSiteCoordinate(value) {
    if (typeof value !== 'number' || !Number.isFinite(value)) return null;
    const text = value.toFixed(6);
    return text === '-0.000000' ? '0.000000' : text;
}

// Camera picker for a camera-attached thermal switch (ZWO dew heater, ToupTek and
// Player One heater/fan). A bare "Camera Index" box let a dew heater bind to a
// camera with no heater (an ASI290MM Mini at index 0 beside an ASI2600MM Pro at
// index 1), and a rig can carry several heater cameras (2600MC, 6200, 2400), so
// the form always asks: nothing is preselected for a new switch and the submit
// refuses until a camera is picked. `cameras` is the Value of GET
// /management/v1/thermalcameras ({Index, Name, Serial, HasThermal} each), or
// null when the listing failed. `saved` is the edited device's {cameraIndex,
// serialNumber}, or null for a new one. `taken` lists the {cameraIndex,
// serialNumber} of this vendor's other thermal switches. Option values: ''
// (nothing picked yet), 'cam:<index>' (an attached camera, sent with its serial
// when it has one), 'saved' (the saved binding of a camera that is not attached
// now, sent back unchanged). The server still accepts cameraIndex -1 (Auto) for
// switches saved that way; the form never offers it.
const THERMAL_AUTO_INDEX = -1;
const THERMAL_UNLISTED_INDEXES = 4;

function thermalCameraTaken(camera, taken) {
    return (taken || []).some(t => (t.serialNumber && camera.Serial ? t.serialNumber === camera.Serial
                                                   : Number(t.cameraIndex) === camera.Index));
}

function thermalCameraLabel(camera, controls, taken) {
    return String(camera.Name) + ' (index ' + camera.Index + '), ' +
        (camera.HasThermal ? 'has a ' : 'no ') + controls +
        (camera.HasThermal && thermalCameraTaken(camera, taken) ? ', used by another switch' : '');
}

// Whether the listing cannot say if the saved camera is attached: it carries no
// serials (ToupTek, where only an open camera answers its own, #4124).
function thermalSerialsUnread(cameras) {
    return Array.isArray(cameras) && cameras.length > 0 && cameras.every(c => !c.Serial);
}

function thermalSavedIndex(saved) {
    return !saved || saved.cameraIndex === undefined || saved.cameraIndex === null
        ? null : Number(saved.cameraIndex);
}

// The value an edited switch's saved binding selects: an attached camera that
// has the controls, the not-attached 'saved' entry, or '' when it must be picked
// again (saved as Auto, or bound to a camera without the controls).
function thermalSavedValue(cameras, saved) {
    if (!saved) return '';
    const serial = saved.serialNumber ? String(saved.serialNumber) : '';
    const index = thermalSavedIndex(saved);
    if (!serial && (index === null || index === THERMAL_AUTO_INDEX)) return '';
    if (Array.isArray(cameras)) {
        const match = cameras.find(c => (serial ? c.Serial === serial : c.Index === index));
        if (!match) return 'saved';
        return match.HasThermal ? 'cam:' + match.Index : '';
    }
    if (!serial && index >= 0 && index < THERMAL_UNLISTED_INDEXES) return 'cam:' + index;
    return 'saved';
}

function thermalCameraOptions(cameras, saved, controls, current, taken) {
    const options = [{ value: '', label: 'Choose the camera this ' + controls + ' is on', disabled: true }];
    if (Array.isArray(cameras)) {
        // Cameras with the controls first; the rest are shown but cannot be picked.
        const ordered = cameras.filter(c => c.HasThermal).concat(cameras.filter(c => !c.HasThermal));
        ordered.forEach(c => options.push({
            value: 'cam:' + c.Index, label: thermalCameraLabel(c, controls, taken), disabled: !c.HasThermal,
        }));
    } else {
        for (let i = 0; i < THERMAL_UNLISTED_INDEXES; i += 1) {
            options.push({ value: 'cam:' + i, label: 'Camera index ' + i + ' (not checked)', disabled: false });
        }
    }
    const savedValue = thermalSavedValue(cameras, saved);
    if (savedValue === 'saved') {
        const label = saved.serialNumber
            ? 'Saved camera, serial ' + saved.serialNumber + (thermalSerialsUnread(cameras) ? '' : ' (not attached)')
            : 'Saved camera, index ' + saved.cameraIndex + ' (not attached)';
        options.push({ value: 'saved', label, disabled: false });
    }
    const pickable = value => options.some(o => o.value === value && !o.disabled);
    const selected = current && pickable(current) ? current : savedValue;
    return { options, selected };
}

// What the submit sends, or null when nothing is picked (the submit refuses).
function thermalCameraSelection(value, cameras, saved) {
    if (value === 'saved' && saved) {
        const result = { cameraIndex: Number(saved.cameraIndex ?? THERMAL_AUTO_INDEX) };
        if (saved.serialNumber) result.serialNumber = String(saved.serialNumber);
        return result;
    }
    if (typeof value === 'string' && value.startsWith('cam:')) {
        const index = Number.parseInt(value.slice(4), 10);
        const result = { cameraIndex: index };
        const camera = Array.isArray(cameras) ? cameras.find(c => c.Index === index) : null;
        if (camera && camera.Serial) result.serialNumber = String(camera.Serial);
        return result;
    }
    return null;
}

function thermalCameraHint(cameras, value, controls, listError, saved, taken) {
    if (!Array.isArray(cameras)) {
        return 'Could not list the attached cameras' + (listError ? ': ' + listError : '') +
            '. Pick the index of the camera this ' + controls + ' is on.';
    }
    if (value === 'saved') {
        return saved && saved.serialNumber && thermalSerialsUnread(cameras)
            ? 'This switch uses the camera with this serial number. Saving keeps it.'
            : 'The saved camera is not attached. Saving keeps it.';
    }
    const thermal = cameras.filter(c => c.HasThermal);
    if (value === '') {
        if (thermal.length === 0) {
            return 'No attached camera reports a ' + controls + '. Plug the camera in, then press Refresh.';
        }
        const index = thermalSavedIndex(saved);
        if (saved && !saved.serialNumber && index === null && Number(saved.cameraId) >= 0) {
            return 'This switch was saved with camera ID ' + saved.cameraId + ' by an older version. ' +
                'Choose the camera this ' + controls + ' is on.';
        }
        if (saved && !saved.serialNumber && (index === null || index === THERMAL_AUTO_INDEX)) {
            return 'This switch was saved as Auto. Choose the camera this ' + controls + ' is on.';
        }
        const bound = saved ? cameras.find(c => (saved.serialNumber ? c.Serial === String(saved.serialNumber)
                                                                    : c.Index === index)) : null;
        if (bound && !bound.HasThermal) {
            return 'The saved camera, ' + bound.Name + ' (index ' + bound.Index + '), has no ' + controls +
                '. Choose the camera this ' + controls + ' is on.';
        }
        return 'Choose the camera this ' + controls + ' is on.';
    }
    const camera = cameras.find(c => 'cam:' + c.Index === value);
    if (camera && thermalCameraTaken(camera, taken)) {
        return 'Another switch already uses ' + camera.Name + '.';
    }
    return '';
}

// Camera picker of the ZWO camera form (#1970). The form used to number the SDK
// index from the count of saved ZWO cameras, which assumes every camera is
// plugged in when it is added: a rig whose cameras were added one at a time had
// each one at index 0, the form sent 1 and 2, and those entries learned no serial
// (#1969). The picker lists what is attached and saves the picked camera's serial
// and model name, so the entry binds by serial from then on. `cameras` is the
// Value of GET /management/v1/attachedcameras?vendor=zwo ({Index, Name, Serial}
// each), or null when the listing failed. `saved` is the edited entry's
// {cameraIndex, cameraId, serialNumber, cameraName}, or null for a new one.
// `taken` lists the serials the other ZWO camera entries hold. Option values: ''
// (nothing picked yet), 'sn:<serial>' (an attached camera, so a Refresh after the
// SDK slots reorder keeps the same body picked), 'cam:<index>' (an attached
// camera with no serial), 'saved' (the saved binding, sent back unchanged),
// 'manual' (the index and ID boxes, for a camera that is not attached yet).
function zwoCameraValue(camera) {
    return camera.Serial ? 'sn:' + camera.Serial : 'cam:' + camera.Index;
}

function zwoCameraTaken(camera, taken) {
    return Boolean(camera.Serial) && (taken || []).includes(String(camera.Serial));
}

function zwoCameraLabel(camera, taken) {
    return String(camera.Name) + ' (index ' + camera.Index + ')' +
        (camera.Serial ? ', serial ' + camera.Serial : ', no serial') +
        (zwoCameraTaken(camera, taken) ? ', used by another camera entry' : '');
}

function zwoSavedHint(saved) {
    return Number(saved.cameraId) >= 0 ? 'camera ID ' + saved.cameraId : 'index ' + Number(saved.cameraIndex ?? 0);
}

// The value an edited entry's saved binding selects: its attached camera, else 'saved'.
// An entry with a serial binds only that serial; one with a model name and no serial
// binds by name, the saved index breaking a tie between bodies of one model, as the
// server's resolve_zwo_camera does.
function zwoSavedValue(cameras, saved) {
    if (!saved) return '';
    const serial = saved.serialNumber ? String(saved.serialNumber) : '';
    const name = saved.cameraName ? String(saved.cameraName) : '';
    if (Array.isArray(cameras) && (serial || name)) {
        const named = serial ? [] : cameras.filter(c => c.Name === name);
        const match = serial ? cameras.find(c => c.Serial === serial)
                             : (named.find(c => c.Index === Number(saved.cameraIndex)) || named[0]);
        if (match) return zwoCameraValue(match);
    }
    return 'saved';
}

function zwoCameraOptions(cameras, saved, current, taken) {
    const options = [{ value: '', label: 'Choose the camera', disabled: true }];
    if (Array.isArray(cameras)) {
        cameras.forEach(c => options.push({
            value: zwoCameraValue(c), label: zwoCameraLabel(c, taken), disabled: zwoCameraTaken(c, taken),
        }));
    }
    const savedValue = zwoSavedValue(cameras, saved);
    if (savedValue === 'saved') {
        const label = saved.serialNumber ? 'Saved camera, serial ' + saved.serialNumber + ' (not attached)'
            : saved.cameraName ? 'Saved camera, ' + saved.cameraName + ', no serial (not attached)'
            : 'Saved entry, ' + zwoSavedHint(saved) + ', no serial learned';
        options.push({ value: 'saved', label, disabled: false });
    }
    options.push({ value: 'manual', label: 'Enter the index by hand (camera not attached)', disabled: false });
    const pickable = value => options.some(o => o.value === value && !o.disabled);
    const selected = current && pickable(current) ? current : (pickable(savedValue) ? savedValue : '');
    return { options, selected };
}

// What the submit sends, or null when nothing is picked (the submit refuses).
// { manual: true } means the submit reads the index and ID boxes.
function zwoCameraSelection(value, cameras, saved) {
    if (value === 'manual') return { manual: true };
    if (value === 'saved' && saved) {
        const result = {};
        for (const key of ['cameraIndex', 'cameraId', 'serialNumber', 'cameraName']) {
            if (saved[key] !== undefined && saved[key] !== null && saved[key] !== '') result[key] = saved[key];
        }
        return result;
    }
    if (typeof value === 'string' && value !== '' && Array.isArray(cameras)) {
        const camera = cameras.find(c => zwoCameraValue(c) === value);
        if (!camera) return null;
        const result = { cameraIndex: camera.Index };
        if (camera.Serial) result.serialNumber = String(camera.Serial);
        if (camera.Name) result.cameraName = String(camera.Name);
        return result;
    }
    return null;
}

function zwoCameraHint(cameras, value, listError, saved) {
    if (value === 'manual') {
        return 'For a camera that is not plugged in yet. Until the entry learns a serial it binds whichever ' +
            'camera sits at this index, so pick the camera here once it is attached.';
    }
    if (value === 'saved' && saved) {
        return saved.serialNumber || saved.cameraName
            ? 'The saved camera is not attached. Saving keeps it.'
            : 'This entry never learned its camera\'s serial or model, so it binds whichever camera sits at ' +
              zwoSavedHint(saved) + '. Pick its camera to bind the entry to it.';
    }
    if (!Array.isArray(cameras)) {
        return 'Could not list the attached cameras' + (listError ? ': ' + listError : '') +
            '. Plug the camera in and press Refresh, or enter the index by hand.';
    }
    if (value === '') {
        return cameras.length === 0
            ? 'No ZWO camera is attached. Plug it in and press Refresh, or enter the index by hand.'
            : 'Choose the camera this entry is for.';
    }
    return '';
}

// The warning text a successful configuredevice reply carries (#1969), or ''.
const CONFIGURE_WARNING_PREFIX = 'Device registered successfully. Warning: ';

function configureWarning(value) {
    return typeof value === 'string' && value.startsWith(CONFIGURE_WARNING_PREFIX)
        ? value.slice(CONFIGURE_WARNING_PREFIX.length) : '';
}

// Saved-config keys the device card's settings list leaves out: the card shows
// them in its own rows (type, number, vendor, and the Unique ID row for the
// stored ID in `uniqueId`, decision 0018) or derives them (aperture area
// and focal length).
const HIDDEN_DEVICE_SETTING_KEYS = new Set(['vendor', 'deviceType', 'deviceNumber', 'uniqueId',
    'apertureDiameter', 'focalLength']);

function deviceSettingShown(key) {
    return !HIDDEN_DEVICE_SETTING_KEYS.has(key);
}

// Celestron focus motor calibration (issue #1411). The driver's
// CalibrationStatus action answers exactly "Calibrating", "Calibrated" or
// "NotCalibrated"; anything else (an error, a disconnected device, an unknown
// string) parses to 'unknown'. Abort is offered only for 'calibrating': the
// motor firmware can lose a good calibration to an abort sent while idle.
const CALIBRATION_STATUS_STATES = {
    Calibrating: 'calibrating',
    Calibrated: 'calibrated',
    NotCalibrated: 'not-calibrated',
};

function showsCalibrationControls(device) {
    if (!device) return false;
    const vendor = String(device.Vendor || (device.Config && device.Config.vendor) || '').toLowerCase();
    return vendor === 'celestron' && String(device.DeviceType || '').toLowerCase() === 'focuser';
}

function parseCalibrationStatus(value) {
    if (typeof value !== 'string') return 'unknown';
    return Object.prototype.hasOwnProperty.call(CALIBRATION_STATUS_STATES, value)
        ? CALIBRATION_STATUS_STATES[value] : 'unknown';
}

function isCalibrationRunning(state) {
    return state === 'calibrating';
}

function mayAbortCalibration(state) {
    return state === 'calibrating';
}

// A fresh CalibrationStatus answer, read just before AbortCalibration is sent,
// must still say "Calibrating"; a cached state is not enough.
function mayAbortFromStatus(value) {
    return mayAbortCalibration(parseCalibrationStatus(value));
}

// Whether to schedule another status read. Failed reads during a run keep
// the poll going (Abort stays hidden meanwhile); a failure after any other
// state ends it.
function keepPollingCalibration(lastGoodState, nextState, failed) {
    if (failed) return lastGoodState === 'calibrating';
    return isCalibrationRunning(nextState);
}

function calibrationStatusClass(state) {
    return state === 'not-calibrated' ? 'calibration-status calibration-status-warn' : 'calibration-status';
}

function mayStartCalibration(state) {
    return state === 'calibrated' || state === 'not-calibrated';
}

function calibrationStatusText(state, errorText) {
    if (state === 'calibrating') return 'Calibrating: the motor is driving between its end stops (about 5 minutes).';
    if (state === 'calibrated') return 'Calibrated.';
    if (state === 'not-calibrated') return 'Not calibrated.';
    return errorText ? 'Calibration status unavailable: ' + errorText : 'Calibration status unknown.';
}

function calibrationHint(state) {
    if (state === 'not-calibrated') {
        return 'The motor is not calibrated, so Position, MaxStep and moves are refused. Press Calibrate.';
    }
    return '';
}

function calibrationConfirmText() {
    return 'Calibrate the focus motor? It drives from one end of its travel to the other and back, ' +
        'which takes about 5 minutes. Check first that the motor is firmly seated on the focuser: ' +
        'a loose fit can make it bind during the run.';
}

// Body for PUT /api/v1/focuser/{n}/action (Alpaca form fields).
function calibrationActionBody(actionName, clientTransactionId) {
    return new URLSearchParams({
        Action: actionName,
        Parameters: '',
        ClientID: '1',
        ClientTransactionID: String(clientTransactionId),
    }).toString();
}

// Issue #1764: the header the web UI puts on its own device API requests, so
// the router does not count them as client activity (kWebUiClientHeader in
// router.cpp; tests/web/field_use.test.js keeps the two in step).
const WEB_UI_CLIENT_HEADER = { name: 'X-AlpacaBridge-Client', value: 'web-ui' };

// Issue #1764: on a narrow screen (480 px and below) the header clock drops its
// seconds, so it stays on the title row. `text` is formatServerClock() output;
// any other text (the '--:--:--' placeholder, 'clock error') is returned as is.
function headerClockText(text, narrow) {
    if (!narrow || typeof text !== 'string') return text;
    return text.replace(/^(\d{4}-\d{2}-\d{2} \d{2}:\d{2}):\d{2}(?= )/, '$1');
}

// Issue #1764: the tab a key moves to in the role="tablist" bar (the WAI-ARIA
// tabs pattern): ArrowLeft/ArrowRight wrap, Home and End go to the ends.
// Returns null for any other key, so the caller leaves the event alone.
function nextTabIndex(current, key, count) {
    if (!Number.isInteger(count) || count <= 0) return null;
    if (key === 'ArrowRight') return (current + 1) % count;
    if (key === 'ArrowLeft') return (current - 1 + count) % count;
    if (key === 'Home') return 0;
    if (key === 'End') return count - 1;
    return null;
}

function zwoUsbBandwidth(value) {
    if (value === null || value === undefined || String(value).trim() === '') return undefined;
    const bandwidth = Number(value);
    if (!Number.isInteger(bandwidth) || bandwidth < 0 || bandwidth > 100) {
        throw new Error('USB Limit must be a whole number from 0 to 100, or blank for the default.');
    }
    return bandwidth;
}

// The ASIAIR port (0-based) whose GPIO line repeats an earlier port's, the
// second port asiairDuplicateGpioError names, or -1 when no line repeats. The
// form shows the duplicate error under that port's field (issue #1764).
function asiairRepeatedGpioPort(gpios) {
    const seen = new Set();
    for (let i = 0; i < gpios.length; i += 1) {
        const gpio = gpios[i];
        if (Number.isNaN(gpio)) continue;
        if (seen.has(gpio)) return i;
        seen.add(gpio);
    }
    return -1;
}

// Celestron CGX over USB or the SkyPortal WiFi adapter. The CGX has no auto-detect, so anything but 'network' is
// its direct USB port, as the server reads a saved entry (celestron_schema.cpp). A new WiFi entry starts at the
// address the adapter has on its own hotspot network.
const CGX_SKYPORTAL_DEFAULT_HOST = '1.2.3.4';

function cgxConnectionType(value) {
    return value === 'network' ? 'network' : 'serial';
}

// The "Find adapter" result. `adapters` is the Value of GET /management/v1/networkadapters?vendor=celestron
// ({Host, Ssid, Module} each), or null when the search failed with `error`. One adapter fills the address at once
// (fill); two or more are listed for the operator to pick, and none is chosen for them. A pick or a fill only
// changes the form: Save still applies it, and the connect still checks the mount's identity. Ssid is the adapter's
// own access-point name, even while it is a station on another network, so the label calls it the adapter.
function skyPortalAdapterOptions(adapters, error) {
    if (!Array.isArray(adapters)) {
        return { options: [], fill: '', status: 'Search failed: ' + (error || 'no answer') };
    }
    if (adapters.length === 0) {
        return { options: [], fill: '',
                 status: 'No SkyPortal adapter answered in 5 s. Put this board on the adapter\'s own WiFi ' +
                         '(Celestron-XXXX), or the adapter on the same network as this board (this board\'s ' +
                         'hotspot works too), and try again, or type its address.' };
    }
    const label = a => String(a.Host) + (a.Ssid ? ' (adapter ' + a.Ssid + (a.Module ? ', ' + a.Module : '') + ')'
                                                : (a.Module ? ' (' + a.Module + ')' : ''));
    if (adapters.length === 1) {
        return { options: [], fill: String(adapters[0].Host),
                 status: 'Found ' + label(adapters[0]) + '; its address is filled in.' };
    }
    const options = [{ value: '', label: 'Choose the adapter (' + adapters.length + ' answered)', disabled: true }];
    adapters.forEach(a => options.push({ value: String(a.Host), label: label(a), disabled: false }));
    return { options, fill: '', status: adapters.length + ' adapters answered; pick the one on this mount.' };
}

// Issue #1764 item 6: the night theme. The choice is kept in local storage
// under this key; the inline script in index.html's <head> reads the same key
// to set the theme before the first paint.
const THEME_STORAGE_KEY = 'alpacabridge.theme';

// Sets or clears the night theme on `root` (document.documentElement), marks
// the toggle `button` pressed or not, and stores the choice. `storage` may be
// null or throw (private mode, blocked site data): the theme still changes,
// and lasts until the page reloads.
function setNightTheme(root, button, storage, night) {
    if (night) {
        root.setAttribute('data-theme', 'night');
    } else {
        root.removeAttribute('data-theme');
    }
    button.setAttribute('aria-pressed', night ? 'true' : 'false');
    try {
        storage.setItem(THEME_STORAGE_KEY, night ? 'night' : 'default');
    } catch (e) {
        // No storage: the choice is not remembered.
    }
}

// The line under the hotspot's switch, from wifi/status and wifi/ap. A hotspot
// that is off because the device is on a network starts again by itself; one that
// was switched off does not (issue #4414).
function wifiApStateText(status, ap) {
    if (status.ApActive) return 'On';
    if (!ap || !ap.Configured) return 'Off';
    if (!ap.Autoconnect) return 'Off. It stays off after a restart, until you turn it on.';
    if (!status.WirelessEnabled) return 'Off while WiFi is off.';
    // Its own interface: nothing keeps it waiting, so it was stopped and starts with the device.
    if (status.ApDevice !== status.Device) return 'Off. It starts again after a restart.';
    return 'On standby. It starts when no saved network is in range.';
}

// What the page says about the JoinFailure of wifi/status (issue #4415).
function wifiJoinFailureText(failure) {
    const name = '"' + wifiSsidLabel(failure, 1) + '"';
    switch (failure.Reason) {
    case 'password': return 'Could not join ' + name + ': the password is probably wrong. Tap the network to enter it again.';
    case 'not-found': return 'Could not join ' + name + ': it did not answer. It may be out of range, or the password may be wrong.';
    case 'no-address': return 'Could not join ' + name + ': the network gave this device no address.';
    default: return 'Could not join ' + name + '. It may be out of range, or the password may be wrong.';
    }
}

// Browsers ignore this; `node --test` uses it. Guarded rather than a real
// module so index.html can keep loading the file with a plain <script> tag.
if (typeof module !== 'undefined' && module.exports) {
    module.exports = { isValidClockSeconds, serverClockError, serverClockAfterRefresh, localZoneLabel, formatServerClock, buildBadgeLabel,
                       updateStatusText, installerStateText, renderReleaseNotes,
                       channelSelectorState, channelDowngradeNotice, channelSwitchText,
                        HOST_CHECK_ALWAYS_ALLOWED, hostCheckSettings, discoveryPortSetting, settingsSaveError,
                        wifiSsidKey, wifiSsidLabel, wifiApStateText, wifiJoinFailureText, wifiAdapterOptions, asiairDuplicateGpioError, asiairRepeatedGpioPort,
                        normalizeAlignmentMode, deviceStatus, linkStatus, STATUS_POLL_MS, STATUS_POLL_TIMEOUT_MS,
                        formatSiteCoordinate,
                        thermalCameraOptions, thermalCameraSelection, thermalCameraHint,
                        zwoCameraOptions, zwoCameraSelection, zwoCameraHint, configureWarning,
                        deviceSettingShown,
                       showsCalibrationControls, parseCalibrationStatus, isCalibrationRunning,
                       mayAbortCalibration, mayAbortFromStatus, keepPollingCalibration, calibrationStatusClass,
                       mayStartCalibration, calibrationStatusText, calibrationHint,
                        calibrationConfirmText, calibrationActionBody, zwoUsbBandwidth,
                        HOST_CHECK_LOCKOUT_NOTE, CLIENT_REQUEST_FRESH_MS, WEB_UI_CLIENT_HEADER, headerClockText,
                        nextTabIndex, CGX_SKYPORTAL_DEFAULT_HOST, cgxConnectionType, skyPortalAdapterOptions,
                        THEME_STORAGE_KEY, setNightTheme };
}
