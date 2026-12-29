// Firmware update of the Bluetooth module (ESP32) of the FLipMouse: file checks, esptool-js <-> simulated boot loader, and the complete chain
// ATDevice <-> firmware simulator (test/host/simulator.cpp) <-> simulated module, see test/run.sh
import './browser-stubs.mjs';
import test from 'node:test';
import assert from 'node:assert';
import net from 'node:net';
import {spawn} from 'node:child_process';
import {createImage, FakeEsp32, PARTITIONS} from './fake-esp32.mjs';

await import('../../webgui/js_new/constantsATCommands.js');
await import('../../webgui/js_new/constantsGeneric.js');
await import('../../webgui/js_new/lquery.js');
const {moduleFirmware} = await import('../../webgui/js_new/util/moduleFirmware.js');

test('only complete firmware files for this module are accepted', async () => {
    let rejected = async (data, text) => {
        let error = await moduleFirmware.check(data).then(() => null, error => error);
        assert.ok(error);
        assert.match(moduleFirmware.getErrorText(error), text);
    };
    assert.strictEqual(await moduleFirmware.check(createImage()), '0.6.0');
    assert.strictEqual(await moduleFirmware.check(createImage({version: '1.2'})), '1.2.0');

    let image = createImage();
    await rejected(image.slice(0, -5000), /incomplete/);
    let damaged = image.slice();
    damaged[30000] ^= 1;
    await rejected(damaged, /damaged/);
    await rejected(createImage({text: 'received: %d, no HID action'}), /\.fm3/); // firmware of the miniBT module
    await rejected(createImage({project: 'esp32_addon_bootloader'}), /no firmware/); // the updater
    await rejected(createImage({project: 'esp32_mouse_keyboard_x'}), /no firmware/);
    await rejected(new TextEncoder().encode('<html>404 not found</html>'.repeat(100)), /no firmware/);
    await rejected(new Uint8Array(0), /no firmware/);
    let otherChip = createImage();
    otherChip[12] = 9; // ESP32-S3
    await rejected(otherChip, /no firmware/);
});

/** serial port of the browser which is connected with something else */
function createPort(send) {
    let controller = null;
    let port = {
        opened: 0, isOpen: false, dtr: false, readable: null, writable: null,
        getInfo: () => ({usbVendorId: 0x2341, usbProductId: 0x005E}),
        async open() {
            assert.ok(!port.isOpen, 'port is already open');
            port.isOpen = true;
            port.opened++;
            port.readable = new ReadableStream({start(c) { controller = c; }, cancel() { controller = null; }});
            port.writable = new WritableStream({write: chunk => send(chunk)});
        },
        async close() {
            assert.ok(port.isOpen, 'port is not open');
            port.isOpen = port.dtr = false;
            controller = null;
            if (port.onclose) port.onclose();
        },
        async setSignals(signals) {
            if ('dataTerminalReady' in signals) port.dtr = signals.dataTerminalReady;
            if (port.dtr && port.onopen) port.onopen();
        },
        addEventListener() {}, removeEventListener() {},
        receive(data) { if (controller && port.dtr) controller.enqueue(new Uint8Array(data)); } // the device sends nothing without DTR
    };
    return port;
}

function createModule(partitions) {
    let module = new FakeEsp32(data => setTimeout(() => port.receive(data)), partitions);
    let port = createPort(data => module.receive(data));
    module.install(createImage({version: '0.5.0', size: 90000}));
    module.reset(true);
    return {module, port};
}

test('writing with the boot loader of the module', {timeout: 60000}, async () => {
    let {module, port} = createModule();
    let before = Buffer.from(module.flash);
    let progress = [];
    await moduleFirmware.write(port, createImage(), value => progress.push(value));
    assert.strictEqual(module.version, '0.6.0');
    assert.ok(module.flash.subarray(0, 0xd000).equals(before.subarray(0, 0xd000))); // boot loader, partition table, pairings
    assert.ok(module.flash.subarray(0xf000, 0x50000).equals(before.subarray(0xf000, 0x50000))); // updater
    assert.ok(!port.isOpen);
    assert.strictEqual(progress[0], 0);
    assert.strictEqual(progress.at(-1), 100);
    assert.deepStrictEqual(progress, progress.toSorted((a, b) => a - b));

    // the updater was selected before (AT UG was interrupted)
    ({module, port} = createModule());
    module.flash.fill(0xff, 0xd000, 0xf000);
    assert.strictEqual(module.version, null);
    await moduleFirmware.write(port, createImage(), () => {});
    assert.strictEqual(module.version, '0.6.0');
});

test('errors while writing', {timeout: 60000}, async () => {
    let write = async (partitions, prepare, image = createImage()) => {
        let {module, port} = createModule(partitions);
        if (prepare) prepare(module);
        let before = Buffer.from(module.flash);
        let error = await moduleFirmware.write(port, image, () => {}).then(() => null, error => error);
        assert.ok(error);
        assert.ok(!port.isOpen);
        return {text: moduleFirmware.getErrorText(error), changed: !before.equals(module.flash), module};
    };
    let results = await Promise.all([
        write(PARTITIONS.filter(partition => partition[0] !== 'ota_0')),
        write([]),
        write(PARTITIONS.map(partition => partition[0] === 'ota_0' ? [...partition.slice(0, 4), 0x8000] : partition)),
        write(PARTITIONS, module => module.fail = command => command === 0x11),
        write(PARTITIONS, module => { // written, but not stored correctly
            module.flash.fill(0xff, 0xd000, 0xf000);
            let command = module.command;
            module.command = function (...args) { if (args[0] === 0x13) this.flash[0x50000 + 2000] ^= 1; command.apply(this, args); };
        })
    ]);
    assert.deepStrictEqual(results.map(result => result.changed), [false, false, false, true, true]);
    [/unknown way/, /unknown way/, /too large/, /interrupted/, /interrupted/].forEach((text, i) => assert.match(results[i].text, text));
    assert.strictEqual(results[4].module.flash[0xd000], 0xff); // an incorrect program is not selected
});

test('complete update: interrupted, then repeated', {skip: !process.env.SIMULATOR_FLIPMOUSE && 'no simulator', timeout: 90000}, async t => {
    let socket = null;
    let module = new FakeEsp32(data => socket && socket.write(data));
    module.install(createImage({version: '0.5.0'}));
    let server = net.createServer(connection => {
        socket = connection;
        connection.setNoDelay(true);
        connection.on('data', data => module.receive(data));
        connection.on('error', () => {});
    });
    await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));

    let simulator = spawn(process.env.SIMULATOR_FLIPMOUSE);
    simulator.stdin.on('error', () => {});
    simulator.stderr.on('data', data => process.stderr.write(data));
    t.after(() => { simulator.kill(); server.close(); if (socket) socket.destroy(); });
    let resets = [];
    simulator.stdout.on('data', data => {
        for (let [, mode] of data.toString('latin1').matchAll(/HID reset module (\d)/g)) {
            resets.push(mode);
            module.reset(mode !== '0');
        }
        port.receive(data);
    });
    let port = createPort(async chunk => {
        if (resets.at(-1) !== '2') return simulator.stdin.write(Buffer.from(chunk));
        for (let i = 0; i < chunk.length; i += 400) simulator.stdin.write(`!usb ${Buffer.from(chunk.slice(i, i + 400)).toString('hex')}\n`);
    });
    port.onopen = () => simulator.stdin.write('!usb open\n');
    port.onclose = () => simulator.stdin.write('!usb close\n');
    simulator.stdin.write(`!connect ${server.address().port}\n!ready\n`);
    Object.defineProperty(globalThis, 'navigator', {value: {language: 'en', languages: ['en'], serial: {getPorts: async () => [port], requestPort: async () => port, addEventListener() {}}}, configurable: true});

    let {ATDevice} = await import('../../webgui/js_new/communication/ATDevice.js');
    await ATDevice.init();
    assert.ok(ATDevice.hasFeature('bt-update'));
    assert.strictEqual(await ATDevice.getBTVersion(), '0.5.0');
    let image = createImage();

    // interrupted: the device can still be used, the module does not work any more
    module.fail = (command, block) => command === 0x11 && block >= 20;
    ATDevice.setConfig(C.AT_CMD_BUZZER_MODE, 1);
    let update = ATDevice.updateBTModule(image, () => {});
    await assert.rejects(update, error => !error.connectionLost);
    assert.deepStrictEqual(resets, ['2', '0']);
    assert.strictEqual(module.version, null);
    assert.match(await ATDevice.sendAtCmdWithResultForce('AT'), /OK/);
    assert.strictEqual(await ATDevice.getBTVersion(), '');
    setTimeout(() => socket.write('rst:0x3 (SW_RESET),boot:0x12 v5.1\r\nabort() was called\r\n'), 200); // e.g. a faulty firmware
    assert.strictEqual(await ATDevice.getBTVersion(), '');

    // repeated. The user tries to close the page several times, but decides to stay
    module.fail = null;
    let asked = [];
    let closePage = () => {
        let event = new Event('beforeunload', {cancelable: true});
        window.dispatchEvent(event);
        asked.push(event.defaultPrevented);
    };
    update = ATDevice.updateBTModule(image, progress => { if (progress === 100 || asked.length === 1) closePage(); });
    closePage();
    assert.strictEqual(await update, '0.6.0');
    assert.ok(asked.length >= 3);
    assert.ok(asked.every(value => value));
    assert.deepStrictEqual(resets, ['2', '0', '2', '0']);
    assert.match(await ATDevice.sendAtCmdWithResultForce('AT'), /OK/);
    await ATDevice.refreshConfig();
    assert.strictEqual(ATDevice.getConfig(C.AT_CMD_BUZZER_MODE), 1);

    closePage(); // possible again, the profile is saved
    assert.strictEqual(asked.at(-1), false);
});
