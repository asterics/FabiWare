// Wi-Fi access point and web server of the device, tested with the firmware simulator (test/host/simulator.cpp) and real network connections, see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import fs from 'node:fs';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import zlib from 'node:zlib';
import {spawn, spawnSync} from 'node:child_process';

const options = {skip: !process.env.SIMULATOR && 'no simulator', timeout: 30000};
const WEBGUI = new URL('../../webgui/', import.meta.url);
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
let nextPort = 20000 + process.pid % 20000;

/** performs a script, @return all lines of the output */
function run(...script) {
    let result = spawnSync(process.env.SIMULATOR, {input: script.flat(Infinity).join('\n') + '\n', encoding: 'utf8'});
    assert.strictEqual(result.status, 0, result.stderr);
    return result.stdout.split('\r\n');
}
const states = lines => lines.filter(line => line.startsWith('{"wifi"')).map(line => JSON.parse(line));
const wifi = lines => lines.filter(line => line.startsWith('WIFI ')).map(line => line.replace(/ at .*/, ''));

test('access point is switched on and off', options, () => {
    let lines = run('AT WF state', 'AT WF on', 'AT WF on', 'AT WF state', 'AT WF off', 'AT WF off', 'AT WF', 'AT WF', 'AT WF state', 'AT WF nonsense');
    let [before, active, after] = states(lines);
    assert.deepStrictEqual(before, {wifi: false, name: 'FABI-ABCD', address: 'http://10.1.1.1', connected: false, timeout: 0});
    assert.strictEqual(active.wifi, true);
    assert.ok(active.timeout > 595 && active.timeout <= 600);
    assert.strictEqual(after.wifi, false);
    assert.deepStrictEqual(wifi(lines), ['WIFI on FABI-ABCD', 'WIFI off', 'WIFI on FABI-ABCD', 'WIFI off']);
    assert.strictEqual(lines.filter(line => line === 'OK').length, 6);
    assert.strictEqual(lines.at(-2), '?');
});

test('access point is switched off after 10 minutes and is not active after a restart', options, () => {
    assert.deepStrictEqual(wifi(run('AT WF on', '!wait 599000', 'AT WF state')).length, 1);
    let lines = run('AT WF on', '!wait 601000', 'AT WF state');
    assert.strictEqual(wifi(lines).at(-1), 'WIFI off');
    assert.strictEqual(states(lines)[0].wifi, false);
});

test('access point is started if button 1 is pressed while switching on', options, () => {
    let start = ['!press b1', '!reboot', '!ready'] // default actions: space and enter;
    let hid = lines => lines.filter(line => line.startsWith('HID'));
    let lines = run('!ready', '!wait 100', start, '!wait 5000');
    assert.deepStrictEqual(wifi(lines), ['WIFI on FABI-ABCD']);
    assert.deepStrictEqual(hid(lines), []); // the action of the button is not performed

    // afterwards the button works as usual, the other ones already before
    lines = run('!ready', '!wait 100', start, '!wait 2000', '!press b2', '!wait 100', '!release b1', '!wait 200', '!press b1', '!wait 100');
    assert.deepStrictEqual(hid(lines), ['HID key hold KEY_ENTER', 'HID key hold KEY_SPACE']);
    assert.deepStrictEqual(wifi(lines), ['WIFI on FABI-ABCD']);

    // bouncing contact while releasing
    lines = run('!ready', '!wait 100', start, '!wait 2000', '!release b1', '!wait 20', '!press b1', '!wait 20', '!release b1', '!wait 500');
    assert.deepStrictEqual(hid(lines), []);
});

test('access point is not started by other buttons, without button, or if a button ends the sleep mode', options, () => {
    assert.deepStrictEqual(wifi(run('!reboot', '!ready', '!wait 5000')), []);
    assert.deepStrictEqual(wifi(run('!press b2', '!reboot', '!ready', '!wait 5000')), []);
    assert.deepStrictEqual(wifi(run('!press b1', '!wakeup', '!ready', '!wait 5000')), []);
});

test('every name leads to the device', options, () => {
    let request = (name, type, flags = '0100', additional = '0000') => '12ab' + flags + '000100000000' + additional +
        name.split('.').map(part => part.length.toString(16).padStart(2, '0') + Buffer.from(part).toString('hex')).join('') + '00' + type.toString(16).padStart(4, '0') + '0001';
    let ask = hex => run('!dns ' + hex).filter(line => line.startsWith('DNS '))[0].substring(4);
    let question = request('captive.apple.com', 1).substring(24);
    let address = 'c00c000100010000000a000404030201';
    assert.strictEqual(ask(request('captive.apple.com', 1)), '12ab8580' + '0001000100000000' + question + address);
    assert.strictEqual(ask(request('captive.apple.com', 1, '0000')), '12ab8480' + '0001000100000000' + question + address);
    // additional record of newer systems (EDNS)
    assert.strictEqual(ask(request('captive.apple.com', 1, '0100', '0001') + '0000291000000000000000'), '12ab8580' + '0001000100000000' + question + address);
    for (let type of [28, 65]) { // IPv6, HTTPS: no error, but no address
        assert.strictEqual(ask(request('www.google.com', type)), '12ab8580' + '0001000000000000' + request('www.google.com', type).substring(24));
    }
    // invalid requests, answers, incomplete requests
    for (let invalid of ['12ab', request('a.b', 1, '8180'), request('a.b', 1, '2800'), request('a.b', 1).slice(0, -2), request('a.b', 1).slice(0, -12), '12ab01000001000000000000' + 'c00c00010001', '12ab01000001000000000000' + '3f61']) {
        assert.strictEqual(ask(invalid), '', invalid);
    }
});

test('access point can be switched by a button', options, () => {
    let lines = run('!ready', '!wait 100', 'AT TR press(b1) : WF', '!press b1', '!wait 100', '!release b1', '!wait 1000', '!press b1', '!wait 100', '!release b1', '!wait 1000');
    assert.deepStrictEqual(wifi(lines).map(line => line.substring(0, 8)), ['WIFI on ', 'WIFI off']);
});

/** @return the web GUI as it is part of the firmware */
function packedPage() {
    let folder = fs.mkdtempSync(os.tmpdir() + '/fabiware-');
    let packed = spawnSync('python3', [new URL('../../scripts/pack_webgui.py', import.meta.url).pathname, folder], {encoding: 'utf8'});
    assert.strictEqual(packed.status, 0, packed.stderr);
    let header = fs.readFileSync(folder + '/webgui_files.h', 'utf8');
    fs.rmSync(folder, {recursive: true});
    return zlib.gunzipSync(Buffer.from(header.match(/\{([\d,]+)\}/)[1].split(','))).toString();
}

/** starts the simulator with web server, stops it after the test */
async function serve(t, ...script) {
    let port = nextPort++;
    let simulator = spawn(process.env.SIMULATOR);
    let device = {port, url: `http://127.0.0.1:${port}`, output: '', errors: '', send: line => simulator.stdin.write(line + '\n')};
    simulator.stdout.on('data', data => device.output += data);
    simulator.stderr.on('data', data => device.errors += data); // e.g. messages of the sanitizers
    let exit = new Promise(resolve => simulator.on('exit', resolve));
    t.after(async () => {
        simulator.stdin.end();
        assert.strictEqual(await exit, 0, device.errors);
    });
    ['!ready', '!wait 100', ...script, `!serve ${port}`].forEach(device.send);
    for (let i = 0; ; i++) {
        let ok = await request(device, '/nothing').catch(() => null);
        if (ok) return device;
        if (i > 50) throw new Error('web server not started: ' + device.errors);
        await wait(50);
    }
}

function request(device, path, options = {}) {
    return new Promise((resolve, reject) => {
        let r = http.request({host: '127.0.0.1', port: device.port, path, ...options}, response => {
            let data = [];
            response.on('data', part => data.push(part));
            response.on('end', () => resolve({status: response.statusCode, headers: response.headers, data: Buffer.concat(data)}));
        });
        r.on('upgrade', (response, socket) => { socket.destroy(); resolve({status: response.statusCode, headers: response.headers}); });
        r.on('error', reject);
        r.end(options.body);
    });
}

/** @return connection like the one of the web GUI, received text in .text */
async function connect(t, device) {
    let socket = new WebSocket(`ws://127.0.0.1:${device.port}/ws`);
    socket.binaryType = 'arraybuffer';
    let decoder = new TextDecoder('utf-8', {fatal: true});
    socket.text = '';
    socket.addEventListener('message', event => socket.text += decoder.decode(event.data, {stream: true}));
    socket.closed = new Promise(resolve => socket.addEventListener('close', event => resolve(event.code)));
    await new Promise((resolve, reject) => { socket.addEventListener('open', resolve); socket.addEventListener('error', reject); });
    t.after(() => socket.close());
    socket.command = async (command, end = 'OK\r\n') => {
        socket.text = '';
        socket.send(command + '\r\n');
        for (let i = 0; i < 300 && !socket.text.endsWith(end); i++) await wait(10);
        assert.ok(socket.text.endsWith(end), `${command}: ${socket.text.slice(-200)}`);
        return socket.text;
    };
    return socket;
}

test('web server delivers the web GUI as a single page', options, async t => {
    let device = await serve(t);
    let expected = packedPage();
    let response = await fetch(device.url + '/');
    assert.strictEqual(response.status, 200);
    assert.match(response.headers.get('content-type'), /text\/html/);
    assert.strictEqual(await response.text(), expected);

    // not sent again as long as it is up to date
    let tag = response.headers.get('etag');
    assert.strictEqual((await request(device, '/', {headers: {'If-None-Match': tag}})).status, 304);
    assert.strictEqual((await request(device, '/', {headers: {'If-None-Match': '"0123456789"'}})).status, 200);

    // several browsers at once
    let pages = await Promise.all(Array.from({length: 12}, async () => (await fetch(device.url + '/')).text()));
    assert.ok(pages.every(page => page === expected));

    for (let path of ['/secrets.txt', '/index.htm', '/favicon.ico', '/../src/main.cpp', '/' + 'x'.repeat(3000)]) {
        assert.strictEqual((await request(device, path)).status, 404, path);
    }
    assert.strictEqual((await request(device, '/', {method: 'POST'})).status, 405);
    assert.strictEqual((await request(device, '/')).status, 200); // still running
});

test('requests for other servers are redirected to the web GUI (captive portal)', options, async t => {
    let device = await serve(t);
    let checks = [
        ['captive.apple.com', '/hotspot-detect.html'], // iOS, macOS
        ['connectivitycheck.gstatic.com', '/generate_204'], // Android, ChromeOS
        ['www.msftconnecttest.com', '/connecttest.txt'], ['www.msftconnecttest.com', '/redirect'], // Windows
        ['connectivity-check.ubuntu.com', '/'], ['nmcheck.gnome.org', '/check_network_status.txt'], // Linux
        ['detectportal.firefox.com', '/canonical.html']
    ];
    await Promise.all(checks.map(async ([host, path]) => {
        let response = await request(device, path, {headers: {Host: host}});
        assert.strictEqual(response.status, 302, host);
        assert.strictEqual(response.headers.location, device.url + '/start');
        assert.match(response.headers['cache-control'], /no-store/);
        assert.ok(response.data.length > 0);
    }));
    // small page which is only followed by browsers, programs in the background don't load the whole web GUI
    let start = await request(device, '/start');
    assert.strictEqual(start.status, 200);
    assert.match(start.data.toString(), /<meta http-equiv="refresh" content="0;url=\/">/);
    assert.ok(start.data.length < 200);
    assert.strictEqual((await request(device, '/x', {method: 'POST', headers: {Host: 'example.com'}, body: 'a=1'})).status, 404);
    device.output = '';
    device.send('AT WF log');
    await wait(100);
    assert.match(device.output, /GET captive\.apple\.com\/hotspot-detect\.html: redirected[^]*OK\r\n$/);
});

test('packed web GUI is complete and does not contain API keys', options, () => {
    let page = packedPage();
    assert.ok(!/<link rel="stylesheet"|<script[^>]* src=|^\s*import .* from /m.test(page));
    assert.ok(page.includes('// js_new/util/secretsUtil.js') && page.includes('"lib/fa-svgs/far/eye.svg": "data:image/svg+xml;base64,'));
    let secrets = new URL('secrets.txt', WEBGUI);
    if (!fs.existsSync(secrets)) return;
    let values = fs.readFileSync(secrets, 'utf8').split('\n').filter(line => !line.trim().startsWith('#')).map(line => line.split(/[=:]/).at(-1).trim()).filter(value => value.length > 5);
    assert.ok(values.every(value => !page.includes(value)), 'contains an API key'); // (the key itself must not be printed)
});

test('AT commands via WebSocket', options, async t => {
    let device = await serve(t, ...[1, 2, 3, 4, 5, 6].map(i => `AT SA größe ${i}`));
    let gui = await connect(t, device);
    device.output = '';
    assert.strictEqual(await gui.command('AT'), 'OK\r\n');
    let info = JSON.parse(await gui.command('AT ID', '}\r\n'));
    assert.ok(info.features.includes('wifi'));
    assert.strictEqual(JSON.parse(await gui.command('AT WF state', '}\r\n')).connected, true);
    let profiles = await gui.command('AT LA', 'END\r\n'); // several network packets
    assert.strictEqual(device.output, ''); // answers are only sent to the connection which has sent the command
    assert.ok(profiles.length > 2000 && /größe 1[^]*größe 6/.test(profiles), profiles);
    device.send('AT LA');
    await wait(200);
    assert.strictEqual(device.output, profiles); // same answer as via USB
    device.output = '';

    // two connections at the same time, also with incomplete commands
    gui.text = '';
    gui.send('AT KW ');
    device.send('AT LI');
    await wait(100);
    gui.send('hello\r\n');
    await wait(100);
    assert.match(device.output, /Profile0:default\r\nProfile1:größe 1/);
    assert.match(device.output, /HID.*hello/);
    assert.strictEqual(gui.text, '');
});

test('live reports are only sent to the connections which have requested them', options, async t => {
    let device = await serve(t);
    let gui = await connect(t, device);
    device.output = '';
    gui.send('AT SR\r\n');
    await wait(700);
    device.send('!press b1');
    await wait(200);
    assert.match(gui.text, /^LIVE \{.*\}\}\r\n/);
    assert.match(gui.text, /EVENT \{.*"in":"b1","s":1\}/);
    assert.ok(!/LIVE|EVENT/.test(device.output));
    device.send('AT SR');
    gui.send('AT ER\r\n');
    await wait(200);
    gui.text = '';
    await wait(700);
    assert.strictEqual(gui.text, '');
    assert.match(device.output, /LIVE/);

    // reports are not continued for the next connection
    gui.send('AT SR\r\n');
    await wait(100);
    gui.close();
    await gui.closed;
    let next = await connect(t, device);
    await wait(700);
    assert.strictEqual(next.text, '');
});

test('unused connections, which browsers open in advance, do not block the web GUI', options, async t => {
    let device = await serve(t);
    let unused = Array.from({length: 6}, () => net.connect(device.port, '127.0.0.1').on('error', () => {}));
    t.after(() => unused.forEach(socket => socket.destroy()));
    await wait(100);
    let start = Date.now();
    let gui = await connect(t, device);
    assert.strictEqual(await gui.command('AT'), 'OK\r\n');
    assert.ok(Date.now() - start < 3000, `${Date.now() - start} ms`);
});

test('AT commands without WebSocket', options, async t => {
    let device = await serve(t, 'AT SA größe 1');
    let open = async id => {
        let connection = {text: '', id};
        let response = await fetch(`${device.url}/stream?${id}`);
        assert.strictEqual(response.status, 200);
        connection.closed = (async () => { for await (let part of response.body.pipeThrough(new TextDecoderStream())) connection.text += part; })();
        connection.send = async text => (await fetch(`${device.url}/send?${id}`, {method: 'POST', body: text})).status;
        return connection;
    };
    let gui = await open('abc');
    assert.strictEqual(await gui.send('AT LI\r\n'), 204);
    await wait(100);
    assert.strictEqual(gui.text, 'Profile0:default\r\nProfile1:größe 1\r\nOK\r\n');
    assert.strictEqual(await gui.send(''), 204);
    gui.text = '';
    assert.strictEqual(await gui.send('AT\r\n'.repeat(400)), 204); // exceeds the buffer
    await wait(1000);
    assert.strictEqual(gui.text, 'OK\r\n'.repeat(400));

    assert.strictEqual((await request(device, '/stream?x', {headers: {Origin: 'http://example.com'}})).status, 403);
    assert.strictEqual((await request(device, '/send?abc', {method: 'POST', headers: {Origin: 'http://example.com'}, body: 'AT\r\n'})).status, 405);
    assert.strictEqual(await (await fetch(`${device.url}/send?other`, {method: 'POST', body: 'AT\r\n'})).status, 410);

    gui.text = '';
    let next = await open('def');
    await gui.closed;
    assert.strictEqual(gui.text, '\x04'); // replaced
    assert.strictEqual(await gui.send('AT\r\n'), 410);
    assert.strictEqual(await next.send('AT\r\n'), 204);
    await wait(100);
    assert.strictEqual(next.text, 'OK\r\n');
    await connect(t, device);
    await next.closed;
});

test('a new connection replaces the former one', options, async t => {
    let device = await serve(t);
    let first = await connect(t, device);
    await first.command('AT');
    let second = await connect(t, device);
    assert.strictEqual(await first.closed, 4000);
    assert.strictEqual(await second.command('AT'), 'OK\r\n');
});

test('log contains the reason why a connection was closed', options, async t => {
    let device = await serve(t);
    let reason = async () => {
        await wait(100);
        device.output = '';
        device.send('AT WF log');
        await wait(100);
        return device.output.split('\r\n').filter(line => line.includes('web GUI disconnected')).at(-1)?.replace(/^\d+ /, '');
    };
    let open = () => new Promise(resolve => {
        let socket = net.connect(device.port, '127.0.0.1', () => socket.write(`GET /ws HTTP/1.1\r\nHost: 127.0.0.1:${device.port}\r\nUpgrade: websocket\r\n` +
            'Connection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n'));
        socket.once('data', () => resolve(socket));
        socket.on('error', () => {});
    });
    (await connect(t, device)).close();
    assert.strictEqual(await reason(), 'web GUI disconnected: closed by the browser');
    (await open()).end();
    assert.strictEqual(await reason(), 'web GUI disconnected: connection ended by the other side');
    (await open()).resetAndDestroy();
    assert.strictEqual(await reason(), 'web GUI disconnected: connection aborted');
    (await open()).write(Buffer.from([0x81, 1, 65])); // without mask
    assert.strictEqual(await reason(), 'web GUI disconnected: invalid data');
});

test('web pages of other servers can not use the connection', options, async t => {
    let device = await serve(t);
    let own = `127.0.0.1:${device.port}`;
    let handshake = headers => request(device, '/ws', {headers: {
        Connection: 'Upgrade', Upgrade: 'websocket', 'Sec-WebSocket-Version': '13', 'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==', Host: own, ...headers
    }});
    let ok = await handshake({Origin: 'http://' + own});
    assert.strictEqual(ok.status, 101);
    assert.strictEqual(ok.headers['sec-websocket-accept'], 's3pPLMBiTxaQ9kYGzzhZRbK+xOo='); // example of RFC 6455
    assert.strictEqual((await handshake({Origin: 'http://example.com'})).status, 403);
    assert.strictEqual((await handshake({Origin: 'null'})).status, 403);
    assert.strictEqual((await handshake({Host: 'example.com', Origin: 'http://example.com'})).status, 302); // DNS rebinding
    assert.strictEqual((await request(device, '/ws')).status, 400);
});

test('access point remains active as long as the web GUI is connected', options, async t => {
    let device = await serve(t, 'AT WF on');
    let gui = await connect(t, device);
    device.send('!wait 500000');
    await wait(500);
    assert.ok(!device.output.includes('WIFI off'));
    assert.ok(JSON.parse(await gui.command('AT WF state', '}\r\n')).timeout >= 599);
});
