// Links of the web GUI: user manuals (doc/UserManual, files and chapters have to exist) and pages of the devices, see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import fs from 'node:fs';
import './browser-stubs.mjs';

const FOLDER = new URL('../../doc/UserManual/', import.meta.url);
await import('../../webgui/js_new/lquery.js');
await import('../../webgui/js_new/constantsATCommands.js');
await import('../../webgui/js_new/constantsGeneric.js');
const {helpUtil} = await import('../../webgui/js_new/util/helpUtil.js');

/** @return title of the chapter the address leads to (anchors like GitHub) */
function findChapter(url) {
    assert.ok(url.startsWith(C.MANUAL_FOLDER_URL), url);
    let [file, hash] = url.substring(C.MANUAL_FOLDER_URL.length).split('#');
    let titles = [...fs.readFileSync(new URL(file, FOLDER), 'utf8').matchAll(/^#+ (.+)$/gm)].map(match => match[1].trim());
    return hash === undefined ? titles[0] : titles.find(title => title.toLowerCase().replace(/[^\p{L}\p{N}_\- ]/gu, '').replaceAll(' ', '-') === hash);
}

test('F1 opens the chapter of the current tab', () => {
    let opened;
    window.open = url => opened = url;
    for (window.lang of ['en', 'de']) {
        for (C.CURRENT_DEVICE of [C.AT_DEVICE_FLIPMOUSE, C.AT_DEVICE_FABI]) {
            for (let view of C.VIEWS) {
                helpUtil.setHash(view.helpHash);
                helpUtil.openHelp();
                let chapter = findChapter(opened);
                assert.ok(chapter && chapter.includes(L.translate(view.label)), `${opened}: ${chapter}`);
            }
            helpUtil.setHash(undefined);  // start page, tabs of unknown sensors
            helpUtil.openHelp();
            assert.ok(findChapter(opened).startsWith(C.CURRENT_DEVICE), opened);
        }
    }
});

test('link to the user manual', () => {
    let link = C.ADDITIONAL_LINKS.find(link => link.label.startsWith('User manual'));
    window.lang = 'de';
    C.CURRENT_DEVICE = C.AT_DEVICE_FABI;
    assert.strictEqual(findChapter(L.translate(link.url)), 'FABI – Anwendungsanleitung');
    C.CURRENT_DEVICE = C.AT_DEVICE_FLIPMOUSE;
    assert.strictEqual(findChapter(L.translate(link.url)), 'FLipMouse – Anwendungsanleitung');
    for (C.CURRENT_DEVICE of [null, C.AT_DEVICE_FLIPPAD]) {
        helpUtil.setHash('#tab-actions // #tab-aktionen');
        assert.strictEqual(findChapter(L.translate(link.url)), 'User manuals');
        assert.strictEqual(C.getManualUrl('#tab-actions'), link.url);
    }
});

test('links and logo of the start page fit to the device', () => {
    window.lang = 'en';
    for (C.CURRENT_DEVICE of [C.AT_DEVICE_FLIPMOUSE, C.AT_DEVICE_FABI, C.AT_DEVICE_FLIPPAD]) {
        let links = C.ADDITIONAL_LINKS.map(link => L.translate(link.label) + ' ' + L.translate(link.url));
        assert.ok(links[0].includes(C.CURRENT_DEVICE) && links[0].includes('projects/'), links[0]);
        assert.ok(links[2].endsWith(`github.com/asterics/${C.CURRENT_DEVICE}/blob/HEAD/LICENSE`), links[2]);
        let {logo, icon} = C.getDevicePages();
        assert.ok(logo.startsWith(C.CURRENT_DEVICE) && fs.existsSync(new URL('../../webgui/img/' + logo, import.meta.url)), logo);
        assert.ok(fs.existsSync(new URL('../../webgui/' + icon, import.meta.url)), icon);
    }
    for (C.CURRENT_DEVICE of [null, 'something else']) {
        assert.ok(C.ADDITIONAL_LINKS.every(link => !/FABI|FLipMouse|FLipPad|null/.test(L.translate(link.label) + link.url)));
    }
});
