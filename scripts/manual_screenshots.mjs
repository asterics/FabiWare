/*
  FabiWare - AsTeRICS Foundation

  Takes all screenshots of the web GUI for the user manuals, in English and German, using the simulated devices of the GUI:

      node scripts/manual_screenshots.mjs [filter]          e.g. "fm/en" or "actions", default: all

  The images are written to doc/UserManual/images/<fm|fabi>/<en|de>/. Needs node (v22 or higher) and Chromium or Chrome
  (environment variable CHROMIUM: path of the program). No device and no internet connection is necessary:
  requests to other servers are answered by this script, so that the images do not depend on current releases.
*/
import { spawn, execFileSync } from 'node:child_process';
import { createServer } from 'node:http';
import { mkdirSync, readFileSync, writeFileSync, rmSync, existsSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.join(path.dirname(fileURLToPath(import.meta.url)), '..');
const WEBGUI = path.join(ROOT, 'webgui');
const IMAGES = path.join(ROOT, 'doc/UserManual/images');
const FILTER = process.argv[2] || '';
const PARALLEL = 7; // pages for each language
const WIDTH = 1080, HEIGHT = 900, SCALE = 1.5;
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));

// --------------------------------------------------------------------------------------------------- simulated content

const TEXTS = {
    en: { mouse: 'Mouse', keys: 'Keyboard', tablet: 'Tablet', pc: 'Office PC', tab: 'Tablet', phone: 'Phone', hello: 'Hello!', test: 'Backup' },
    de: { mouse: 'Maus', keys: 'Tastatur', tablet: 'Tablet', pc: 'Büro-PC', tab: 'Tablet', phone: 'Handy', hello: 'Hallo!', test: 'Sicherung' }
};
const setting = (lines, changes) => lines.map(line => changes.find(change => change.startsWith(line.substring(0, 6))) || line);
const BASE = ['AT SC 0x00c8ff', 'AT SB 2', 'AT AX 140', 'AT AY 140', 'AT DX 40', 'AT DY 40', 'AT MS 40', 'AT AC 10', 'AT TS 480', 'AT TP 545', 'AT WS 3', 'AT SP 700', 'AT SS 300',
    'AT MM 1', 'AT RO 0', 'AT FX 0', 'AT FY 0', 'AT BT 1', 'AT AV 100', 'AT AB 1', 'AT AS 1', 'AT AD 0', 'AT LP 1000', 'AT MP 400', 'AT TO 750', 'AT KL en_US'];

function getProfiles(device, lang) {
    const t = TEXTS[lang];
    const base = setting(BASE, ['AT KL ' + (lang === 'de' ? 'de_DE' : 'en_US')]);
    const green = ['AT SC 0x30c030', 'AT MM 0'], violet = ['AT SC 0xa040ff', 'AT BT 2'];
    if (device === 'fm') return [
        { name: t.mouse, lines: base.concat(['AT TR press(b1) : NE', 'AT TR press(b2) : CD', 'AT TR long(b2) : KP KEY_ESC', 'AT TR press(sip) : HL', 'AT TR press(puff) : CR',
            'AT TR press(strongsip) > press(up) : KP KEY_PAGE_UP', 'AT TR press(strongsip) > press(down) : KP KEY_PAGE_DOWN', 'AT TR press(strongpuff) : CA']) },
        { name: t.keys, lines: setting(base, green).concat(['AT TR press(b1) : NE', 'AT TR press(up) : KH KEY_UP', 'AT TR press(down) : KH KEY_DOWN', 'AT TR press(left) : KH KEY_LEFT', 'AT TR press(right) : KH KEY_RIGHT', 'AT TR press(sip) : KP KEY_ENTER', 'AT TR press(puff) : KP KEY_SPACE']) },
        { name: t.tablet, lines: setting(base, violet).concat(['AT TR press(b1) : LO ' + t.mouse, 'AT TR press(sip) : HL', 'AT TR press(puff) : BN']) }];
    return [
        { name: t.mouse, lines: base.concat(['AT TR press(b1) : HL', 'AT TR press(b2) : CR', 'AT TR press(b2,2) : CD', 'AT TR press(b3) : WD', 'AT TR long(b3) : WU', 'AT TR press(b1) > press(b2) : KP KEY_ESC',
            'AT TR press(b5) : NE', 'AT TR long(b5,3000) : WF']) },
        { name: t.keys, lines: setting(base, green).concat(['AT TR press(b1) : KH KEY_UP', 'AT TR press(b2) : KH KEY_DOWN', 'AT TR press(b3) : KP KEY_ENTER', 'AT TR press(b4) : KW ' + t.hello, 'AT TR press(b5) : NE']) },
        { name: t.tablet, lines: setting(base, violet).concat(['AT TR press(b1) : KH KEY_SPACE', 'AT TR press(b2) : KH KEY_ENTER', 'AT TR press(b5) : LO ' + t.mouse]) }];
}

function getPairings(device, lang) {
    const t = TEXTS[lang], entry = (address, name, rule, connected) => ({ address, name, rule, connected, stored: true });
    return [entry('0-A1B2C3D4E5F6', t.pc, 'allow', true), entry('1-C0FFEE123456', t.tab, device === 'fm' ? 'prefer' : 'allow', device === 'fm'), entry('1-D00000000001', t.phone, 'block', false)];
}

/** replaces the content of the simulated device */
function adaptMock(source, device, lang) {
    const replace = (text, pattern, value) => {
        if (!pattern.test(text)) throw new Error('adapter/mockcomm.js has changed, please adapt this script: ' + pattern);
        return text.replace(pattern, () => value);
    };
    source = replace(source, /this\.profiles = \[\{ name: 'mouse'.*\];/, `this.profiles = ${JSON.stringify(getProfiles(device, lang))};`);
    source = replace(source, /this\.pairings = \[[^]*?\n        \];/, `this.pairings = ${JSON.stringify(getPairings(device, lang))};`);
    source = replace(source, /'bt-addon', /, `'bt-addon', 'bt-update', `);
    source = replace(source, /case 'AT CA': return;/, `case 'AT CA': return;\n            case 'AT BC': if (param === '$ID') return 'ESP32miniBT_v0.5.0'; break;`);
    return replace(source, /name: 'FABI-ABCD'/, `name: '${device === 'fm' ? 'FM3' : 'FABI'}-1A2B'`);
}

const DEMOS = { fm: ['default.set', 'minecraft_with_2buttons.set', 'mouse_usb+keys_usb+mouse_bt.set'], fabi: ['1switch-Mouse (USB).set', '2switch-Mouse (USB+BT).set', '5switch-Mouse (USB).set'] };
function answerApi(url, device) {
    const asset = name => ({ name: name, browser_download_url: 'https://example.org/' + name });
    if (url.includes('/contents/Settings')) return DEMOS[device].flatMap(name => [name, name.replace('.set', '.md')]).map(name => ({ name: name, download_url: 'https://example.org/' + name, path: 'Settings/' + name, type: 'file' }));
    if (url.includes('esp32_mouse_keyboard')) return { tag_name: 'v0.5.0', html_url: '', assets: [asset('esp32_mouse_keyboard.fm3')] };
    if (url.includes('FabiWare/releases')) return { tag_name: 'v4.0.0', html_url: '', assets: ['FLIPMOUSE.uf2', 'FABI_RP2040.uf2', 'FABI_RP2350.uf2'].map(asset) };
    return null;
}

// --------------------------------------------------------------------------------------------------- browser

const MIME = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.svg': 'image/svg+xml', '.png': 'image/png', '.ico': 'image/x-icon' };
function startServer() {
    return new Promise(resolve => {
        const server = createServer((request, response) => {
            const [, device, lang, file] = request.url.split('?')[0].match(/^\/(fm|fabi)\/(en|de)\/(.*)$/) || [];
            const full = path.join(WEBGUI, decodeURIComponent(file || ''));
            // API keys are never used for the images
            if (!file || !full.startsWith(WEBGUI) || path.basename(file) === 'secrets.txt' || !existsSync(full)) return response.writeHead(404).end();
            let content = readFileSync(full);
            if (file.endsWith('mockcomm.js')) content = adaptMock(content.toString(), device, lang);
            if (file.endsWith('constantsGeneric.js')) content = content.toString().replace("C.GUI_VERSION = 'development'", "C.GUI_VERSION = '2026-12-30 1a2b3c4d'");
            response.writeHead(200, { 'Content-Type': (MIME[path.extname(file)] || 'application/octet-stream') + '; charset=utf-8', 'Cache-Control': 'no-store' }).end(content);
        });
        server.listen(0, 'localhost', () => resolve(server));
    });
}

function findChromium() {
    const candidates = [process.env.CHROMIUM, 'chromium', 'chromium-browser', 'google-chrome'].filter(name => name);
    for (const name of candidates) {
        try { return execFileSync('which', [name]).toString().trim(); } catch (e) { /* next one */ }
    }
    throw new Error('Chromium not found, please set the environment variable CHROMIUM');
}

class Browser {
    static async start(lang) {
        const browser = new Browser();
        const program = findChromium();
        // Chromium of a snap package can only write to its own folder
        const base = existsSync(path.join(homedir(), 'snap/chromium/common')) ? path.join(homedir(), 'snap/chromium/common') : path.join(ROOT, '.pio');
        browser.folder = path.join(base, `manual-screenshots-${process.pid}-${lang}`);
        mkdirSync(browser.folder, { recursive: true });
        browser.process = spawn(program, ['--headless=new', '--remote-debugging-port=0', `--user-data-dir=${browser.folder}`, `--lang=${lang}`, `--accept-lang=${lang}`, '--hide-scrollbars', '--disable-gpu',
            '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows', 'about:blank'], { stdio: ['ignore', 'ignore', 'pipe'] });
        const address = await new Promise((resolve, reject) => {
            let output = '';
            browser.process.stderr.on('data', data => {
                output += data;
                const match = output.match(/DevTools listening on (ws:\S+)/);
                if (match) resolve(match[1]);
            });
            browser.process.on('exit', () => reject(new Error('Chromium was not started: ' + output)));
            setTimeout(() => reject(new Error('Chromium does not answer: ' + output)), 20000).unref();
        });
        browser.socket = new WebSocket(address);
        await new Promise(resolve => browser.socket.onopen = resolve);
        browser.id = 0;
        browser.pending = {};
        browser.sessions = {};
        browser.socket.onmessage = message => {
            const data = JSON.parse(message.data);
            if (data.id) {
                const { resolve, reject, method } = browser.pending[data.id];
                delete browser.pending[data.id];
                return data.error ? reject(new Error(`${method}: ${data.error.message}`)) : resolve(data.result);
            }
            const page = browser.sessions[data.sessionId];
            if (page) page.onEvent(data.method, data.params);
        };
        return browser;
    }

    send(method, params, sessionId) {
        return new Promise((resolve, reject) => {
            const id = ++this.id;
            this.pending[id] = { resolve, reject, method };
            this.socket.send(JSON.stringify({ id, method, params: params || {}, sessionId }));
        });
    }

    async stop() {
        const exited = new Promise(resolve => this.process.on('exit', resolve));
        await this.send('Browser.close').catch(() => {});
        await Promise.race([exited, sleep(5000)]);
        rmSync(this.folder, { recursive: true, force: true, maxRetries: 5, retryDelay: 200 });
    }
}

class Page {
    constructor(browser, device, lang) {
        Object.assign(this, { browser, device, lang });
    }

    static async open(browser, base, device, lang, options) {
        const page = new Page(browser, device, lang);
        options = Object.assign({ query: device === 'fm' ? '?mock=flipmouse' : '?mock=buttons', width: WIDTH, height: HEIGHT, mobile: false }, options);
        page.options = options;
        const { targetId } = await browser.send('Target.createTarget', { url: 'about:blank' });
        page.targetId = targetId;
        page.sessionId = (await browser.send('Target.attachToTarget', { targetId, flatten: true })).sessionId;
        browser.sessions[page.sessionId] = page;
        await page.send('Page.enable');
        await page.send('Emulation.setLocaleOverride', { locale: lang === 'de' ? 'de-DE' : 'en-GB' });
        await page.send('Runtime.enable');
        await page.resize(options.height);
        await page.send('Fetch.enable', { patterns: [{ urlPattern: 'https://*' }] });
        await page.send('Page.addScriptToEvaluateOnNewDocument', { source: 'window.confirm = () => true;' + (options.init || '') });
        await page.send('Page.navigate', { url: `${base}/${device}/${lang}/index.html${options.query}${options.hash || ''}` });
        await page.wait(options.ready || `document.querySelector('.menubutton, #tabContent, nav, h1')`);
        await sleep(600);
        return page;
    }

    send(method, params) {
        return this.browser.send(method, params, this.sessionId);
    }

    onEvent(method, params) {
        if (method === 'Runtime.exceptionThrown') console.error('error in page:', params.exceptionDetails.exception?.description || params.exceptionDetails.text);
        if (method !== 'Fetch.requestPaused') return;
        const answer = answerApi(params.request.url, this.device);
        this.send('Fetch.fulfillRequest', {
            requestId: params.requestId, responseCode: answer ? 200 : 404,
            responseHeaders: [{ name: 'Access-Control-Allow-Origin', value: '*' }, { name: 'Content-Type', value: 'application/json' }],
            body: Buffer.from(JSON.stringify(answer || {})).toString('base64')
        }).catch(() => {});
    }

    resize(height) {
        const { width, mobile } = this.options;
        return this.send('Emulation.setDeviceMetricsOverride', { width, height: Math.round(height), deviceScaleFactor: mobile ? 2 : SCALE, mobile });
    }

    async eval(expression) {
        const result = await this.send('Runtime.evaluate', { expression: `(async () => { ${expression.includes('return ') ? expression : 'return ' + expression} })()`, awaitPromise: true, returnByValue: true });
        if (result.exceptionDetails) throw new Error(`${this.device}/${this.lang}: ${expression.substring(0, 200)}\n${result.exceptionDetails.exception?.description}`);
        return result.result.value;
    }

    async wait(condition, timeout = 5000) {
        for (const end = Date.now() + timeout; Date.now() < end; await sleep(50)) {
            if (await this.eval(`!!(${condition})`).catch(() => false)) return;
        }
        throw new Error(`${this.device}/${this.lang}: timeout while waiting for ${condition}`);
    }

    /** shows a tab, e.g. "#tabActions" */
    async tab(hash) {
        await this.wait(`document.querySelector('.menubutton.selected') && window.C && window.L`);
        const label = `L.translate(C.VIEWS.find(view => view.hash === '${hash}').label).trim()`;
        await this.eval(`[...document.querySelectorAll('.menubutton')].find(button => button.textContent.trim() === ${label}).click(); return 0`);
        await this.wait(`document.querySelector('.menubutton.selected').textContent.trim() === ${label}`);
        await sleep(400);
    }

    /** clicks the first visible element which contains this text ("english|german") */
    async click(text, selector = 'button, a, label, summary') {
        const [en, de] = text.split('|');
        const wanted = this.lang === 'de' && de !== undefined ? de : en;
        await this.eval(`const normal = s => (s || '').replace(/[\\u2011]/g, '-').replace(/\\s+/g, ' ').trim();
            const all = [...document.querySelectorAll(${JSON.stringify(selector)})].filter(e => e.offsetParent && !e.closest('#hiddenByScreenshots'));
            const label = e => [normal(e.textContent), normal(e.title), normal(e.getAttribute('aria-label'))];
            const element = all.find(e => label(e).includes(${JSON.stringify(wanted)})) || all.find(e => label(e).some(l => l.includes(${JSON.stringify(wanted)})));
            if (!element) throw new Error('not found: ${wanted.replace(/'/g, '')}, available: ' + all.map(e => label(e)[0]).join(' | '));
            element.click(); await new Promise(r => setTimeout(r, 300)); return 0;`);
    }

    /** sets the value of an input element or a selection */
    async set(selector, value, index = 0) {
        await this.eval(`const element = [...document.querySelectorAll(${JSON.stringify(selector)})].filter(e => e.offsetParent)[${index}];
            if (!element) throw new Error('not found: ' + ${JSON.stringify(selector)});
            const option = [...(element.options || [])].find(o => o.value === ${JSON.stringify(value)} || o.textContent.trim() === ${JSON.stringify(value)});
            element.value = option ? option.value : ${JSON.stringify(value)};
            element.dispatchEvent(new Event('input', { bubbles: true })); element.dispatchEvent(new Event('change', { bubbles: true }));
            await new Promise(r => setTimeout(r, 300)); return 0;`);
    }

    async input(id, duration = 200, pause = 200) {
        await this.eval(`mock.device.setInput('${id}', true)`);
        await sleep(duration);
        await this.eval(`mock.device.setInput('${id}', false)`);
        await sleep(pause);
    }

    /**
     * @param area css selector, or an expression which returns a list of elements. The image contains all of them.
     * @param options.pad: border in pixels, options.full: also shows what is outside of the current window
     */
    async shot(name, area, { pad = area === MODAL ? 0 : 12, maxHeight = 0, right = 0 } = {}) {
        const file = path.join(IMAGES, this.device, this.lang, name + '.png');
        // the control panel of the simulated device is not part of the real GUI
        await this.eval(`document.querySelectorAll('.virtual-device').forEach(e => e.style.display = 'none'); document.activeElement && document.activeElement.blur(); return 0`);
        const rect = !area ? null : await this.eval(`const found = ${/^[\[(]|=>/.test(area) ? area : `[...document.querySelectorAll(${JSON.stringify(area)})]`};
            const rects = found.filter(e => e && e.getBoundingClientRect).map(e => e.getBoundingClientRect()).filter(r => r.width && r.height);
            if (!rects.length) throw new Error('nothing to show for ${name}');
            const left = Math.min(...rects.map(r => r.left)), top = Math.min(...rects.map(r => r.top));
            return { left: left + scrollX, top: top + scrollY, right: Math.max(...rects.map(r => r.right)) + scrollX, bottom: Math.max(...rects.map(r => r.bottom)) + scrollY };`);
        let clip;
        if (rect) {
            const x = Math.max(0, rect.left - pad), y = Math.max(0, rect.top - pad);
            clip = { x, y, width: Math.min(this.options.width, (right || rect.right) + pad) - x, height: rect.bottom + pad - y, scale: 1 };
            if (maxHeight) clip.height = Math.min(clip.height, maxHeight);
        }
        const { data } = await this.send('Page.captureScreenshot', { format: 'png', clip, captureBeyondViewport: !!clip });
        mkdirSync(path.dirname(file), { recursive: true });
        writeFileSync(file, Buffer.from(data, 'base64'));
        console.log(path.relative(IMAGES, file));
    }

    /** image of the part of a tab which starts with the first heading (or label) and ends before the second one ("english|german") */
    async part(name, from, to, options) {
        const find = text => {
            const [en, de] = text.split('|');
            return `[...document.querySelectorAll('#viewContainer h2, #viewContainer h3, #viewContainer label, #viewContainer legend')].find(e => e.offsetParent && e.textContent.trim().startsWith(${JSON.stringify(this.lang === 'de' && de ? de : en)}))`;
        };
        await this.eval(`const start = ${from ? find(from) : `document.querySelector('#viewContainer')`}, end = ${to ? find(to) : 'null'};
            if (!start || (${!!to} && !end)) throw new Error('headings not found: ${(from + ' ' + to).replace(/'/g, '')}');
            const container = document.querySelector('#viewContainer'), top = start.getBoundingClientRect().top;
            const bottom = end ? end.getBoundingClientRect().top - 24 : Math.max(...[...container.querySelectorAll('*')].map(e => e.getBoundingClientRect()).filter(r => r.width && r.height).map(r => r.bottom));
            const c = container.getBoundingClientRect(), marker = document.getElementById('imageMarker') || document.body.appendChild(document.createElement('div'));
            marker.id = 'imageMarker';
            marker.style.cssText = 'position:absolute;pointer-events:none;left:' + (c.left + scrollX) + 'px;width:' + c.width + 'px;top:' + (top + scrollY) + 'px;height:' + (bottom - top) + 'px';
            return 0;`);
        await this.shot(name, '#imageMarker', options);
    }

    async close() {
        delete this.browser.sessions[this.sessionId];
        await this.browser.send('Target.closeTarget', { targetId: this.targetId });
    }
}

// --------------------------------------------------------------------------------------------------- images
const start = device => ({ query: '', ready: `[...document.querySelectorAll('button')].some(b => b.textContent.includes('USB'))`, height: 700, init: `window.C = { CURRENT_DEVICE: '${device === 'fm' ? 'FLipMouse' : 'FABI'}' };` });
const withSensors = device => ({ query: device === 'fm' ? '?mock=flipmouse' : '?mock=fabi' });
const MODAL = '.modal-container, .modal-wrapper .modal-content, [role=dialog]';

/** measures the first steps of the setup wizard with simulated inputs */
async function wizardInputs(page) {
    const stepIs = text => page.wait(`document.querySelector('.learn-title') && document.querySelector('.learn-title').textContent.includes('${text.split('|')[page.lang === 'de' ? 1 : 0]}')`, 20000);
    const repeat = async (input, count) => { for (let i = 0; i < count; i++) await page.input(input, 450, 500); };
    return { stepIs, repeat };
}

const SHOTS = {
    wizard: { page: withSensors, run: async page => {
        await page.tab('#tabStick');
        await page.click('Setup wizard: find|Assistent: passende');
        for (const input of await page.eval(`[...document.querySelectorAll('[id^=wizard-]')].filter(e => !e.checked).map(e => e.id)`)) await page.eval(`document.getElementById('${input}').click(); return 0`);
        await sleep(200);
        await page.click('Start|Starten');
        const { stepIs, repeat } = await wizardInputs(page);
        await stepIs('Sip gently|Leicht ansaugen');
        await sleep(1500);
        await repeat('sip', 2);
        await page.shot('wizard_step', MODAL);
        await repeat('sip', 1);
        await stepIs('Sip strongly|Stark ansaugen');
        await sleep(1500);
        await repeat('strongsip', 3);
        await stepIs('Puff gently|Leicht pusten');
        await sleep(1500);
        await repeat('puff', 3);
        await stepIs('Puff strongly|Stark pusten');
        await sleep(1500);
        await repeat('strongpuff', 3);
        await stepIs('Move the stick|Stick bewegen');
        await sleep(1500);
        for (const direction of ['up', 'right', 'down', 'left', 'up', 'right']) await repeat(direction, 1);
        for (const direction of ['down', 'left', 'up', 'right', 'down', 'left']) await repeat(direction, 1);
        await stepIs('Press normally|Normal');
        await sleep(1500);
        for (let i = 0; i < 6; i++) await page.input('b1', 250, 700);
        await stepIs('Press twice|Zweimal');
        await sleep(1500);
        for (let i = 0; i < 4; i++) { await page.input('b1', 150, 200); await page.input('b1', 150, 1100); }
        await page.wait(`document.querySelector('[role=dialog] table, .modal-container table')`, 20000);
        await sleep(300);
        await page.shot('wizard_result', MODAL);
    } },
    start: { page: start, run: page => page.shot('start', '[...document.querySelectorAll("#content img, #content svg, #content button")]', { pad: 40 }) },
    titlebar: { run: page => page.shot('titlebar', 'header .page-header, #tabMenu', { pad: 8 }) },
    stick: { page: withSensors, run: async page => {
        await page.tab('#tabStick');
        await page.eval(`mock.device.setInput('right', true)`);
        await sleep(400);
        await page.part('stick', '', '');
    } },
    stickMore: { page: withSensors, run: async page => {
        await page.tab('#tabStick');
        await page.click('Show more settings|Weitere Einstellungen anzeigen');
        await page.part('stick_more', 'Sensitivity|Sensitivität', '');
    } },
    sippuff: { page: device => Object.assign(withSensors(device), { width: 1300 }), run: async page => {
        await page.tab('#tabPuff');
        await page.eval(`mock.device.setInput('puff', true)`);
        await sleep(500);
        await page.part('sippuff', '', '');
    } },
    actions: { run: async page => {
        await page.tab('#tabActions');
        await page.part('actions', '', '');
    } },
    action: { run: async (page, device) => {
        await page.tab('#tabActions');
        await page.click('Add Action|Aktion hinzufügen');
        await page.shot('action_detect', MODAL);
        const inputs = device === 'fm' ? ['strongsip', 'left'] : ['b1', 'b3'];
        for (const input of inputs) await page.input(input, 150, 150);
        await sleep(1800);
        await page.click('Learn action|Aktion lernen');
        await page.click('Stop Auto-Learn|Auto-Lernmodus beenden');
        await page.click('1. When|1. Wenn');
        await page.shot('action_when', MODAL);
    } },
    actionTypes: { run: async (page, device) => {
        const unused = device === 'fm' ? '+ Button 3|+ Taster 3' : '+ Button 4|+ Taster 4';
        const select = '.action-select, [role=dialog] select, .modal-container select';
        await page.tab('#tabActions');
        await page.click(unused);
        await page.click('Keyboard|Tastatur');
        await page.set(select, 'AT KP');
        for (const key of ['KEY_CTRL', 'KEY_C']) {
            await page.set('#selectKeys', key);
            await page.click('Add|Hinzufügen');
        }
        await page.shot('action_keyboard', MODAL);
        await page.click('Infrared|Infrarot');
        await page.set(select, 'AT IP');
        await page.eval(`document.querySelectorAll('details').forEach(d => d.open = true); return 0`);
        await sleep(300);
        await page.shot('action_infrared', MODAL);
        await page.click('Macro|Makro');
        await sleep(300);
        await page.set('#InputMacro', 'CL;WA 500;KW ' + TEXTS[page.lang].hello + ';KP KEY_ENTER');
        await page.shot('action_macro', MODAL);
    } },
    profiles: { run: async page => {
        await page.tab('#tabProfiles');
        await page.part('profiles', '', 'Profile backups|Sicherung der Profile');
        await page.part('profiles_backup', 'Profile backups|Sicherung der Profile', 'Profile test mode|Profil-Testmodus');
    } },
    testmode: { run: async page => {
        await page.tab('#tabProfiles');
        await page.eval(`[...document.querySelectorAll('input[type=checkbox]')].find(e => e.offsetParent).click(); return 0`);
        await sleep(400);
        await page.part('testmode', 'Profile test mode|Profil-Testmodus', '');
        await page.tab('#tabTimings');
        await page.set('input[type=range]', '1500');
        await page.shot('testmode_bar', '.safe-mode-dialog', { pad: 4 });
    } },
    timings: { run: async page => {
        await page.tab('#tabTimings');
        await page.part('timings', '', '');
    } },
    general: { run: async page => {
        await page.tab('#tabGeneral');
        await page.part('general', '', 'Bluetooth devices|Bluetooth-Geräte');
        await page.part('bluetooth', 'Bluetooth devices|Bluetooth-Geräte', 'Wi-Fi access|WLAN-Zugang');
        await page.part('updates', 'Device features|Gerätefunktionen', '');
        await page.click('Switch on Wi-Fi|WLAN einschalten');
        await sleep(1500);
        await page.part('wifi', 'Wi-Fi access|WLAN-Zugang', 'Device features|Gerätefunktionen');
    } },
    moduleUpdate: { device: 'fm', run: async page => {
        await page.tab('#tabGeneral');
        await sleep(500);
        await page.click('Update Bluetooth firmware|Bluetooth-Firmware aktualisieren');
        await sleep(500);
        await page.shot('module_update', MODAL);
    } },
    visualization: { run: async (page, device) => {
        await page.tab('#tabVis');
        for (const input of device === 'fm' ? ['puff', 'sip', 'b2'] : ['b3', 'b2', 'b1']) await page.input(input, 200, 1300);
        await page.eval(`mock.device.setInput('${device === 'fm' ? 'sip' : 'b2'}', true)`);
        await sleep(700);
        await page.part('visualization', '', '');
    } },
    phone: { page: device => ({ width: 390, height: 760, mobile: true }), run: async page => {
        await page.tab('#tabActions');
        await page.shot('phone_actions');
        await page.click('Menu|Menü');
        await page.shot('phone_menu');
    } }
};

// --------------------------------------------------------------------------------------------------- main

const server = await startServer();
const base = `http://localhost:${server.address().port}`;
let errors = 0;
try {
    await Promise.all(['en', 'de'].map(async lang => {
        const browser = await Browser.start(lang);
        try {
            const tasks = Object.entries(SHOTS).flatMap(([name, shot]) => ['fm', 'fabi'].map(device => ({ name, shot, device })))
                .filter(({ name, shot, device }) => `${device}/${lang}/${name}`.includes(FILTER) && (!shot.device || shot.device === device));
            const work = async () => {
                for (let task = tasks.shift(); task; task = tasks.shift()) {
                    const { name, shot, device } = task;
                    let page;
                    try {
                        page = await Page.open(browser, base, device, lang, typeof shot.page === 'function' ? shot.page(device) : shot.page);
                        await shot.run(page, device);
                    } catch (error) {
                        errors++;
                        console.error(`FAILED ${device}/${lang}/${name}: ${error.message}`);
                    } finally {
                        if (page) await page.close();
                    }
                }
            };
            await Promise.all(Array.from({ length: PARALLEL }, work));
        } finally {
            await browser.stop();
        }
    }));
} finally {
    server.close();
}
// colors are reduced, this makes the files much smaller
execFileSync('python3', ['-c', `
import sys, pathlib
from PIL import Image
for f in pathlib.Path(sys.argv[1]).glob('f*/??/*.png'):
    image = Image.open(f)
    if image.mode != 'P': image.convert('RGB').quantize(200, dither=Image.Dither.NONE).save(f, optimize=True)
`, IMAGES], { stdio: 'inherit' });
process.exit(errors ? 1 : 0);
