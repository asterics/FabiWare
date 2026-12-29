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

        // settings for all profiles, the current one remains active
        let current = ATDevice.getCurrentProfile();
        await ATDevice.setConfigOfAllProfiles(C.AT_CMD_SENSORBOARD, '2');
        await ATDevice.setConfigOfAllProfiles(C.AT_CMD_KEYBOARD_LAYOUT, 'de_DE');
        assert.strictEqual(ATDevice.getCurrentProfile(), current);
        await ATDevice.refreshConfig(); // read again from device
        assert.deepStrictEqual(ATDevice.getProfiles().map(profile => ATDevice.getConfig(C.AT_CMD_SENSORBOARD, profile)), [2, 2]);
        assert.deepStrictEqual(ATDevice.getProfiles().map(profile => ATDevice.getConfig(C.AT_CMD_KEYBOARD_LAYOUT, profile)), ['de_DE', 'de_DE']);
        assert.strictEqual(ATDevice.getTriggerAction('press(b1)', 'first'), 'AT KP KEY_A');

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

        // paired Bluetooth devices
        assert.ok(ATDevice.hasFeature('bt-pairings'));
        assert.deepStrictEqual(await ATDevice.getBluetoothDevices(), {devices: [], max: 16, pairing: false, oldKey: ''});
        assert.strictEqual(await ATDevice.setBluetoothPairingMode(true), '');
        assert.strictEqual((await ATDevice.getBluetoothDevices()).pairing, true);
        simulator.stdin.write('!bt name Büro-PC\n!bt pair 0-A1B2C3D4E5F6\n');
        await wait(3500);
        let device = {address: '0-A1B2C3D4E5F6', name: 'Büro-PC', rule: 'allow', connected: true, stored: true};
        assert.deepStrictEqual((await ATDevice.getBluetoothDevices()).devices, [device]);
        assert.deepStrictEqual(await ATDevice.getBluetoothDeviceOptions(), [{value: 'Büro-PC', label: 'Büro-PC', disabled: false}]);
        assert.ok(C.getActions().some(action => action.cmd === 'AT BA') && C.getActions().some(action => action.cmd === 'AT BN'));
        assert.strictEqual(await ATDevice.setBluetoothDeviceRule(device.address, 'prefer'), '');
        assert.deepStrictEqual((await ATDevice.getBluetoothDevices()).devices, [{...device, rule: 'prefer'}]);
        assert.strictEqual(await ATDevice.setBluetoothDeviceRule(device.address, 'block'), '');
        assert.strictEqual((await ATDevice.getBluetoothDevices()).pairing, false);
        assert.deepStrictEqual((await ATDevice.getBluetoothDevices()).devices, [{...device, rule: 'block', connected: false}]);
        assert.deepStrictEqual(await ATDevice.getBluetoothDeviceOptions(), [{value: 'Büro-PC', label: 'Büro-PC (blocked)', disabled: true}]);
        assert.strictEqual(await ATDevice.removeBluetoothDevice(device.address), '');
        assert.notStrictEqual(await ATDevice.removeBluetoothDevice(device.address), '');
        assert.deepStrictEqual((await ATDevice.getBluetoothDevices()).devices, []);

        // joystick via Bluetooth
        assert.ok(ATDevice.hasFeature('bt-joystick'));
        assert.deepStrictEqual(await ATDevice.getBluetoothJoystick(), {joystick: false, applied: true});
        assert.strictEqual(await ATDevice.setBluetoothJoystick(true), '');
        assert.deepStrictEqual(await ATDevice.getBluetoothJoystick(), {joystick: true, applied: true});
        assert.strictEqual(await ATDevice.setBluetoothJoystick(false), '');

        // names and limits
        let special = 'Größe: 1.5 (TV) & more! 2*3+4-5 $& "x"';
        let long = 'ä'.repeat(40);
        assert.strictEqual(ATDevice.getMaxProfileNameLength(), 40);
        assert.strictEqual(ATDevice.getFreeProfileName('a name', ['a name', 'a name (1)']), 'a name (2)');
        assert.strictEqual(ATDevice.getFreeProfileName(long + 'x', []), long);
        assert.strictEqual(ATDevice.getFreeProfileName(long, [long]), 'ä'.repeat(36) + ' (1)');
        assert.strictEqual(ATDevice.getFreeProfileName('a;b\\c//d', []), 'a b c d');
        assert.strictEqual(ATDevice.getFreeProfileName(' ; ', ['profile']), 'profile (1)');
        assert.strictEqual(ATDevice.checkProfileName('ab\u0001'), 'Not allowed in names: control characters');
        assert.strictEqual(ATDevice.checkProfileName('a;b;c\\d // e'), 'Not allowed in names: ;  \\  //');
        assert.strictEqual(ATDevice.checkProfileName('a;b', 'a;b'), ''); // name of a former version
        assert.strictEqual(ATDevice.checkProfileName(long), '');
        for (let name of ['', ' ', long + 'x', '1st']) assert.notStrictEqual(ATDevice.checkProfileName(name), '', name);
        for (let name of [special, long]) {
            assert.strictEqual(ATDevice.checkProfileName(name), '');
            assert.strictEqual(await ATDevice.renameProfile('1st', name), '');
            await ATDevice.refreshConfig();
            assert.deepStrictEqual(ATDevice.getProfiles(), ['Größe 2', name]);
            assert.ok(L.translate('"{?}" and {?} // x', name, 'y').startsWith(`"${name}" and y`));
            assert.strictEqual(ATDevice.parseConfig(ATDevice.getProfileConfigText(name))[0].name, name);
            assert.strictEqual(await ATDevice.renameProfile(name, '1st'), '');
        }
        // former firmware version, does not report the maximum length
        let info = ATDevice.getDeviceInfo();
        let limits = info.profiles;
        delete info.profiles;
        assert.notStrictEqual(ATDevice.checkProfileName('12345678901234'), '');
        assert.notStrictEqual(ATDevice.checkProfileName('ääääääää'), '');
        assert.strictEqual(ATDevice.getFreeProfileName('ääääääääää', ['ääääää']), 'ääää (1)');
        info.profiles = limits;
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
