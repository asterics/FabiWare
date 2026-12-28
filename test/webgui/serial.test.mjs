// Complete chain: ATDevice + serial communication of the WebGUI <-> firmware simulator (test/host/simulator.cpp), see test/run.sh
import './browser-stubs.mjs';
import test from 'node:test';
import assert from 'node:assert';
import {spawn} from 'node:child_process';

const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

test('WebGUI communicates with firmware', {skip: !process.env.SIMULATOR && 'no simulator', timeout: 60000}, async () => {
    let simulator = spawn(process.env.SIMULATOR);
    let finished = false;
    let dtr = false; // not all browsers activate DTR when opening a port
    simulator.stdin.on('error', error => { if (!finished) throw error; }); // the WebGUI can still send commands after the end of the test
    simulator.stderr.on('data', data => process.stderr.write(data)); // messages of the sanitizers
    simulator.on('exit', code => { if (!finished) throw new Error('simulator stopped, code ' + code); });
    let last = Date.now();
    let timer = setInterval(() => { // simulated time = real time
        let now = Date.now();
        simulator.stdin.write(`!wait ${now - last}\n`);
        last = now;
    }, 10);
    setTimeout(() => simulator.stdin.write('!ready\n'), 500); // sensor detection takes some time
    let port = {
        open: async () => {}, close: async () => {}, getInfo: () => ({usbVendorId: 0x2E8A, usbProductId: 0xF10F}),
        setSignals: async signals => { if ('dataTerminalReady' in signals) dtr = signals.dataTerminalReady; }, addEventListener() {},
        writable: new WritableStream({write(chunk) { let text = Buffer.from(chunk).toString(); simulator.stdin.write(text); }}),
        readable: new ReadableStream({start(controller) {
            controller.enqueue(Buffer.from('"stick":[0,0]}}\r\n')); // rest of a report which was sent before connecting
            simulator.stdout.on('data', data => dtr && controller.enqueue(data)); // the USB stack of the device discards all data without DTR
        }})
    };
    Object.defineProperty(globalThis, 'navigator', {value: {language: 'en', languages: ['en'], serial: {getPorts: async () => [port], requestPort: async () => port, addEventListener() {}}}, configurable: true});

    try {
        let {ATDevice} = await import('../../webgui/js_new/communication/ATDevice.js');
        await import('../../webgui/js_new/constantsATCommands.js');
        await import('../../webgui/js_new/constantsGeneric.js');
        await import('../../webgui/js_new/lquery.js');

        await ATDevice.init();
        assert.strictEqual(C.CURRENT_DEVICE, 'FABI');
        assert.deepStrictEqual(ATDevice.getSources().map(s => s.id), ['buttons', 'pressure', 'stick']);
        assert.strictEqual(ATDevice.getInputLabel('strongsip'), 'Strong sip');
        assert.deepStrictEqual(ATDevice.getProfiles(), ['default']);
        assert.deepStrictEqual(ATDevice.getTriggers().map(t => t.conditions), ['press(b1)', 'press(b2)', 'press(b3)']);

        // new trigger, changed conditions, not accepted action
        assert.strictEqual(await ATDevice.setTrigger('press(b1,2) > press(strongsip)', 'AT KW hello Profile: x'), '');
        assert.strictEqual(await ATDevice.setTrigger('long(b3)', 'AT CL', 'press(b3)'), '');
        assert.notStrictEqual(await ATDevice.setTrigger('press(b4)', 'AT XX'), '');
        await wait(1500); // automatic saving
        let expected = ATDevice.getTriggers().map(t => t.key + t.action.trim()).sort();
        assert.strictEqual(expected.length, 4);
        await ATDevice.refreshConfig(); // read again from device
        assert.deepStrictEqual(ATDevice.getTriggers().map(t => t.key + t.action.trim()).sort(), expected);

        // profiles
        await ATDevice.uploadProfiles(ATDevice.parseConfig('Slot:old\nAT DX 33\nAT BM 01\nAT KP KEY_A\nAT BM 14\nAT CR\n'));
        await ATDevice.refreshConfig();
        assert.deepStrictEqual(ATDevice.getProfiles(), ['default', 'old']);
        assert.strictEqual(ATDevice.getConfig('AT DX', 'old'), 33);
        assert.deepStrictEqual(ATDevice.getTriggers('old').map(t => t.key + ' ' + t.action), ['AT TR press(b1) AT KP KEY_A', 'AT TR press(strongsip) > press(up) AT CR']);
        await ATDevice.copyConfigToAllProfiles([ATDevice.getTriggerKey('press(b1)')], 'old');
        await ATDevice.refreshConfig();
        assert.strictEqual(ATDevice.getTriggerAction('press(b1)', 'default'), 'AT KP KEY_A');
        assert.strictEqual(ATDevice.getTriggers('default').length, 4);

        // replace all profiles
        ATDevice.deleteAllProfiles();
        await ATDevice.uploadProfiles(ATDevice.parseConfig('Profile:first\nAT TR press(b1) : KP KEY_A\nProfile:second\nAT TR long(b2) > press(up) : KW hi\n'));
        await ATDevice.refreshConfig();
        assert.deepStrictEqual(ATDevice.getProfiles(), ['first', 'second']);
        assert.strictEqual(ATDevice.getTriggerAction('long(b2) > press(up)', 'second'), 'AT KW hi');

        // move and rename profiles
        assert.strictEqual(await ATDevice.setTrigger('press(b5)', 'AT LO second'), '');
        assert.strictEqual(await ATDevice.moveProfile('second', -1), '');
        assert.deepStrictEqual(ATDevice.getProfiles(), ['second', 'first']);
        assert.strictEqual(ATDevice.getCurrentProfile(), 'first');
        assert.notStrictEqual(await ATDevice.renameProfile('second', 'first'), '');
        assert.strictEqual(await ATDevice.renameProfile('second', 'Größe 2'), '');
        assert.strictEqual(await ATDevice.renameProfile('first', '1st'), '');
        assert.strictEqual(ATDevice.getCurrentProfile(), '1st');
        assert.strictEqual(ATDevice.getTriggerAction('press(b5)'), 'AT LO Größe 2');
        assert.deepStrictEqual(ATDevice.getProfiles(), ['Größe 2', '1st']);
        await ATDevice.save();
        await ATDevice.refreshConfig();
        assert.deepStrictEqual(ATDevice.getProfiles(), ['Größe 2', '1st']);
        await Promise.all([ATDevice.moveProfile('1st', -1), ATDevice.moveProfile('1st', -1), ATDevice.moveProfile('1st', 1)]);
        await ATDevice.refreshConfig();
        assert.deepStrictEqual(ATDevice.getProfiles(), ['Größe 2', '1st']);

        // names and limits
        assert.strictEqual(ATDevice.getFreeProfileName('a very long name', ['a very long']), 'a very (1)');
        assert.strictEqual(ATDevice.getFreeProfileName('ääääääääää', []), 'ääääää');
        assert.strictEqual(ATDevice.getFreeProfileName('ääääääääää', ['ääääää']), 'ääää (1)');
        let config = L.deepCopy(ATDevice.getProfileConfig('1st'));
        assert.notStrictEqual(await ATDevice.uploadProfiles(Array.from({length: 9}, () => ({name: 'x', config: config}))), '');
        assert.strictEqual(ATDevice.getProfiles().length, 10);
        assert.strictEqual(new Set(ATDevice.getProfiles()).size, 10);
        assert.strictEqual(ATDevice.getCurrentProfile(), 'x');
        assert.notStrictEqual(await ATDevice.createProfile('eleven'), '');
        assert.strictEqual(await ATDevice.deleteProfile('x'), '');
        assert.strictEqual(ATDevice.getCurrentProfile(), 'x (1)');
        assert.strictEqual(await ATDevice.createProfile('new'), '');
        assert.strictEqual(ATDevice.getCurrentProfile(), 'new');
        await ATDevice.refreshConfig();
        assert.deepStrictEqual(ATDevice.getProfiles().slice(0, 3), ['Größe 2', '1st', 'x (1)']);
        assert.strictEqual(ATDevice.getProfiles()[9], 'new');

        // live data and learn mode
        let events = [];
        ATDevice.addEventListener(event => events.push(event.in || event.tr));
        await wait(300); // live reports are paused while the configuration is read
        simulator.stdin.write('!press b1\n');
        await wait(150);
        assert.deepStrictEqual(ATDevice.getLiveData().inputs, ['b1']);
        simulator.stdin.write('!release b1\n');
        await wait(1500);
        assert.ok(events.includes('press(b1)'));
        ATDevice.startLearnMode();
        await wait(100);
        events = [];
        simulator.stdin.write('!press b1\n');
        await wait(200);
        simulator.stdin.write('!release b1\n');
        await wait(1500);
        assert.deepStrictEqual(events, ['b1', 'b1']);
        ATDevice.stopLearnMode();
        assert.ok(ATDevice.getLiveData('LIVE_PRESSURE') > 0);
    } finally {
        finished = true;
        clearInterval(timer);
        simulator.kill();
    }
});
