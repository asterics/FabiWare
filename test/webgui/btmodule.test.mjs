// FLipMouse: messages of the ESP32 Bluetooth module (paired devices, web GUI via Wi-Fi), tested with the firmware simulator (test/host/simulator.cpp)
import test from 'node:test';
import assert from 'node:assert';
import {spawnSync} from 'node:child_process';

const options = {skip: !process.env.SIMULATOR_FLIPMOUSE && 'no simulator', timeout: 30000};
const LIST = '{"devices":[{"address":"0-A1B2C3D4E5F6","name":"PC","rule":"allow","connected":true,"stored":true,"active":true}],"max":15,"pairing":false,"oldKey":""}';
const STATE = (wifi, connected) => `{"wifi":${wifi},"name":"FLipMouse-A1B2","address":"http://10.1.1.1","connected":${connected},"timeout":600}`;
const WEB = '$WT ';

/** performs a script, @return all lines of the output. Starts when the version of the module is known. */
function run(...script) {
    let input = ['!ready', '!wait 700', script].flat(Infinity).join('\n') + '\n';
    let result = spawnSync(process.env.SIMULATOR_FLIPMOUSE, {input, encoding: 'utf8'});
    assert.strictEqual(result.status, 0, result.stderr);
    return result.stdout.split('\r\n').slice(0, -1);
}
const module = lines => lines.filter(line => line.startsWith('ESP ')).map(line => line.substring(4)); // received by the module
const web = lines => module(lines).filter(line => line.startsWith(WEB)).map(line => line.substring(WEB.length));
const usb = lines => lines.filter(line => !/^(ESP|HID|TONE) |^Initializing flash/.test(line));
const info = lines => JSON.parse(lines.find(line => line.startsWith('{"device"')));
const connectGui = ['!esp WIFI:on', `!esp ${STATE(true, false)}`, '!esp WIFI:connected'];

test('features depend on the version of the module', options, () => {
    let features = info(run('AT ID')).features;
    ['bt', 'bt-addon', 'bt-pairings', 'bt-select', 'bt-joystick', 'wifi'].forEach(feature => assert.ok(features.includes(feature), feature));
    assert.strictEqual(info(run('AT ID')).ready, true);
    assert.deepStrictEqual(usb(run('!wait 5000')), []); // $ID was not requested by the user

    for (let version of ['0.4.0', 'none']) {
        let lines = run(`!espversion ${version}`, '!reboot', '!wait 1000', 'AT ID', '!wait 6000', 'AT ID', 'AT WF on', 'AT BP list', 'AT WF');
        assert.ok(!info(lines).features.some(feature => ['bt-pairings', 'bt-select', 'bt-joystick', 'wifi'].includes(feature)));
        assert.ok(info(lines).features.includes('bt-addon'));
        assert.strictEqual(info(lines.reverse()).ready, true); // does not wait forever
        assert.deepStrictEqual(module(lines), []);
        let expected = version === 'none' ? 'E: Bluetooth module is not ready' : 'E: firmware of the Bluetooth module is too old';
        assert.deepStrictEqual(usb(lines).slice(0, 3), [expected, expected, expected]);
    }
    let lines = run('!espversion none', '!reboot', '!wait 1000', 'AT ID', '!espversion 1.0.3', '!wait 1000', 'AT ID');
    assert.strictEqual(info(lines).ready, false);
    assert.ok(info(lines.reverse()).features.includes('wifi'));
});

test('commands are forwarded, answers are sent to the connection which has requested them', options, () => {
    let lines = run('AT BP list', `!esp ${LIST}`, 'AT BP prefer 0-A1B2C3D4E5F6', '!esp OK', 'AT BP remove 1-000000000000', '!esp E: not found', 'AT BP pair stop', '!esp OK',
        'AT WF state', `!esp ${STATE(false, false)}`, 'AT WF on nobt', '!esp OK');
    assert.deepStrictEqual(module(lines), ['$BP list', '$BP prefer 0-A1B2C3D4E5F6', '$BP remove 1-000000000000', '$BP pair stop', '$WF state', '$WF on nobt']);
    assert.deepStrictEqual(usb(lines), [LIST, 'OK', 'E: not found', 'OK', STATE(false, false), 'OK']);

    lines = run(connectGui, '!esp WEB:AT BP list', `!esp ${LIST}`, 'AT BP log', '!esp WEB:AT WF state', '!esp 123 connected', `!esp ${STATE(true, true)}`, '!esp 456 paired', '!esp OK');
    assert.deepStrictEqual(web(lines), [LIST, STATE(true, true)]);
    assert.deepStrictEqual(usb(lines), ['123 connected', '456 paired', 'OK']);
});

test('devices are activated by the FLipMouse, using the list of the module', options, () => {
    const PC = '0-A1B2C3D4E5F6', PHONE = '1-C0FFEE123456', TABLET = '1-D00000000001', OLD = '0-000000000001';
    let device = (address, name, connected, active, rule = 'allow') => ({address, name, rule, connected, stored: true, active});
    let list = (...devices) => '!esp ' + JSON.stringify({devices, max: 15, pairing: false, oldKey: ''});
    let selected = (command, devices) => {
        let lines = run(command, list(...devices), '!esp OK');
        assert.strictEqual(module(lines)[0], '$BP list');
        assert.ok(module(lines).length === 1 || usb(lines).join() === 'OK', usb(lines).join()); // the list is not printed
        return module(lines)[1] ? module(lines)[1].replace('$BP prefer ', '') : usb(lines)[0];
    };
    // next device: only connected ones
    let all = [device(OLD, 'old', false, false), device(PC, 'PC', true, true), device(PHONE, '', true, true), device(TABLET, 'Tablet', true, true)];
    let only = (address) => all.map(d => ({...d, active: d.address === address, rule: d.address === address ? 'prefer' : 'allow'}));
    assert.strictEqual(selected('AT BN', all), PC); // all of them are active
    assert.strictEqual(selected('AT BN', only(PC)), PHONE);
    assert.strictEqual(selected('AT BN', only(PHONE)), TABLET);
    assert.strictEqual(selected('AT BN', only(TABLET)), PC);
    assert.strictEqual(selected('AT BN', [device(PC, 'PC', true, true)]), PC);
    assert.strictEqual(selected('AT BN', [device(OLD, 'old', false, false, 'prefer'), device(PC, 'PC', true, true)]), PC);
    assert.strictEqual(selected('AT BN', [device(OLD, 'old', false, false)]), 'E: not connected');
    assert.strictEqual(selected('AT BN', []), 'E: not connected');
    // by name or address
    let others = [device(PHONE, 'Büro "active":true, [PC]'.replace(/"/g, "'"), true, false), device(OLD, 'Tablet', false, false), device(TABLET, 'Tablet', true, false)];
    assert.strictEqual(selected("AT BA Büro 'active':true, [PC]", others), PHONE);
    assert.strictEqual(selected('AT BA Tablet', others), TABLET); // the connected one
    assert.strictEqual(selected(`AT BA ${PHONE}`, others), PHONE);
    assert.strictEqual(selected(`AT BA ${OLD}`, others), 'E: not connected');
    ['Tab', 'Tablet 2', '1-000000000000'].forEach(name => assert.strictEqual(selected(`AT BA ${name}`, others), 'E: not found', name));
    // maximum length of the list and of the names
    let many = Array.from({length: 15}, (_, i) => device('1-0000000000' + (10 + i), 'ä'.repeat(19) + (10 + i), i > 11, false));
    assert.strictEqual(selected('AT BA ' + 'ä'.repeat(19) + 24, many), '1-000000000024');

    assert.deepStrictEqual(usb(run('AT BA', 'AT BA ' + 'x'.repeat(100))), ['E: not found', 'E: not found']);
    assert.deepStrictEqual(usb(run('AT BN', '!esp E: x')), ['E: x']);
    assert.deepStrictEqual(usb(run('AT BN', '!wait 3000')), ['E: no answer of the Bluetooth module']);
    assert.deepStrictEqual(usb(run('AT BN', 'AT BN', list(...all), '!esp OK')), ['E: Bluetooth module is busy', 'OK']);
    assert.deepStrictEqual(usb(run('!espversion 0.4.0', '!reboot', '!wait 1000', 'AT BN')), ['E: firmware of the Bluetooth module is too old']);

    // requests of the web GUI via Wi-Fi at the same time, action of a button
    let lines = run(connectGui, 'AT BN', '!esp WEB:AT BP list', list(...only(PC)), `!esp ${LIST}`, '!esp OK');
    assert.deepStrictEqual(web(lines), [LIST]);
    assert.deepStrictEqual(usb(lines), ['OK']);
    lines = run('AT TR clear', 'AT TR press(b1) : BA Tablet', '!press b1', '!wait 100', '!release b1', '!wait 300', list(...others), '!esp OK');
    assert.deepStrictEqual(module(lines).filter(line => line.startsWith('$BP')), ['$BP list', `$BP prefer ${TABLET}`]);
});

test('answers of the module can be missing', options, () => {
    let lines = run('AT BP list', '!wait 2600', '# still waiting', '!wait 200', 'AT BP pair', '!esp OK');
    assert.deepStrictEqual(usb(lines), ['E: no answer of the Bluetooth module', 'OK']);
    // the first answer got lost
    lines = run('AT BP list', 'AT WF state', `!esp ${STATE(false, false)}`, '!wait 3000');
    assert.deepStrictEqual(usb(lines), [STATE(false, false), 'E: no answer of the Bluetooth module']);
    // a log can take longer
    lines = run('AT WF log', '!wait 2000', '!esp 1 a', '!wait 2000', '!esp 2 b', '!wait 2000', '!esp OK');
    assert.deepStrictEqual(usb(lines), ['1 a', '2 b', 'OK']);
    // too many at the same time
    lines = run(Array(9).fill('AT BP list'));
    assert.deepStrictEqual(usb(lines), ['E: Bluetooth module is busy']);
    assert.strictEqual(module(lines).length, 8);
});

test('other messages of the module are printed via USB', options, () => {
    let long = 'x'.repeat(9000);
    let lines = run('AT BC $GP', '!esp PAIRING:01 02 03 04 05 06 PC', '!esp END', '!esp I (123) BLUETOOTH: event', '!esp CONNECTED:01 02 03 04 05 06');
    assert.deepStrictEqual(module(lines), ['$GP']);
    assert.deepStrictEqual(usb(lines), ['PAIRING:01 02 03 04 05 06 PC', 'END', 'I (123) BLUETOOTH: event', 'CONNECTED:01 02 03 04 05 06']);
    assert.deepStrictEqual(usb(run('AT BC $ID', '!wait 100', '!esp ESP32miniBT_v0.5.0')), ['ESP32miniBT_v0.5.0', 'ESP32miniBT_v0.5.0']);
    assert.strictEqual(usb(run(long.match(/.{1,900}/g).map(part => `!esp ${part}`))).join(''), long);
});

test('web GUI: commands, answers and reports', options, () => {
    let lines = run(connectGui, '!esp WEB:AT ID', '!esp WEB:AT', '!esp WEB:AT LI', 'AT ID');
    let [answer, ok] = web(lines);
    assert.strictEqual(JSON.parse(answer).device, 'Flipmouse');
    assert.strictEqual(ok, 'OK');
    assert.strictEqual(usb(lines).filter(line => line.startsWith('{"device"')).length, 1); // only the own answer

    // live reports are only sent to the connection which has requested them
    lines = run(connectGui, '!esp WEB:AT SR', '!wait 1000', '!esp WEB:AT ER', '!wait 600');
    let reports = web(lines).filter(line => line.startsWith('LIVE '));
    assert.ok(reports.length >= 2 && reports.length < 25, String(reports.length));
    assert.ok(!usb(lines).some(line => line.startsWith('LIVE ')));
    assert.ok(web(run(connectGui, 'AT SR', '!wait 600')).length === 0);

    // end of the connection
    lines = run(connectGui, '!esp WEB:AT SR', '!wait 100', '!esp WIFI:disconnected', '# x', 'AT BC marker', '!wait 2000', '!esp WIFI:connected', '!wait 1000', '!esp WEB:AT');
    let after = module(lines).slice(module(lines).indexOf('marker') + 1).filter(line => line.startsWith(WEB));
    assert.deepStrictEqual(after, [WEB + 'OK']);
    assert.deepStrictEqual(web(run('!esp WEB:AT', '!wait 100')), []); // not connected
});

test('web GUI: many commands at the same time', options, () => {
    let names = Array.from({length: 40}, (_, i) => `profile ${i} ` + 'ä'.repeat(100)); // too long, therefore only the answers are important
    let lines = run(connectGui, names.map(name => `!esp WEB:AT RN 0 ${name}`), '!wait 100');
    assert.deepStrictEqual(web(lines), names.map(() => 'E: invalid name'));
    let tooLong = 'AT AX 11' + ' '.repeat(600);
    assert.deepStrictEqual(web(run(connectGui, `!esp WEB:${tooLong}`, '!esp WEB:AT')), ['OK']);
});

test('update of the module is not possible via Wi-Fi', options, () => {
    let lines = run(connectGui, '!esp WEB:AT UG', '!wait 100');
    assert.deepStrictEqual(web(lines), ['E: only possible via USB']);
    assert.ok(!module(lines).includes('$UG'));
    assert.ok(module(run('AT UG')).includes('$UG'));
});

test('direct connection with the boot loader of the module', options, () => {
    let lines = run(connectGui, '!esp WEB:AT BR 2', '!wait 100');
    assert.deepStrictEqual(web(lines), ['E: only possible via USB']);
    assert.ok(!lines.some(line => line.startsWith('HID reset')));

    /** @return true if the module was started again */
    let ended = (...script) => run('AT BR 2', script).includes('HID reset module 0');
    assert.deepStrictEqual(run('AT BR 2').slice(-2), ['HID reset module 2', 'ESP32 boot loader ready']);
    assert.ok(!ended('!wait 59000'));
    assert.ok(ended('!wait 61000')); // no data
    assert.ok(!ended('!usb 55', '!wait 50000', '!esp x', '!wait 50000'));
    assert.ok(!ended('!usb close', '!wait 19000', '!usb open', '!wait 19000')); // the program on the PC is started
    assert.ok(ended('!usb close', '!wait 21000'));
    assert.ok(!ended('!usb 55', '!usb close', '!wait 2500', '!usb open', '!wait 2500')); // opened again
    assert.ok(ended('!usb 55', '!usb close', '!wait 3500'));
    assert.deepStrictEqual(usb(run('AT BR 2', '!usb 55', '!usb close', '!wait 3500', '!usb open', 'AT')).slice(-1), ['OK']); // commands are processed again
});

test('Wi-Fi: tones, name of the network, switching off', options, () => {
    let on = ['!tones', 'AT WF', '!esp WIFI:on', '!esp OK', `!esp ${STATE(true, false)}`, '!wait 1000'];
    let tones = lines => lines.filter(line => line.startsWith('TONE')).map(line => parseInt(line.substring(5)));
    let lines = run(on);
    assert.deepStrictEqual(module(lines).slice(0, 2), ['$WF on', '$WF state']);
    assert.deepStrictEqual(usb(lines), ['OK']);
    assert.ok(lines.includes('HID display FLipMouse-A1B2'));
    assert.strictEqual(tones(lines).length, 2);
    assert.ok(tones(lines)[0] < tones(lines)[1]); // rising

    // the same command switches it off, the answer is sent before the connection ends
    lines = run(on, '!esp WIFI:connected', '!esp WEB:AT WF', '# x', '!esp OK', '!esp WIFI:off', '!wait 1000');
    let received = module(lines);
    assert.ok(received.indexOf(WEB + 'OK') >= 0 && received.indexOf(WEB + 'OK') < received.indexOf('$WF off'));
    assert.ok(tones(lines)[2] > tones(lines)[3]); // falling
    assert.deepStrictEqual(usb(lines), ['OK']);

    // the module was restarted without a message
    lines = run(on, '!esp WIFI:connected', '!wait 2000', `!esp ${STATE(false, false)}`, '!wait 1000', '!esp WEB:AT');
    assert.strictEqual(tones(lines).length, 4);
    assert.deepStrictEqual(web(lines), []);
    assert.deepStrictEqual(module(run('!wait 10000')), []); // nothing is requested if it is not active
});

test('button 1 while switching on starts Wi-Fi and does not remove the pairings', options, () => {
    let lines = run('!press b1', '!reboot', '!ready', '!wait 3000', '!esp WIFI:on', '!esp OK', '!wait 7000', '!release b1', '!wait 500');
    assert.deepStrictEqual(module(lines).filter(line => line.startsWith('$WF on')), ['$WF on']);
    assert.ok(!module(lines).includes('$DP'));

    // afterwards the button works as usual
    lines = run('!press b1', '!reboot', '!ready', '!wait 3000', '!release b1', '!wait 100', '!press b1', '!wait 3900');
    assert.ok(!module(lines).includes('$DP'));
    lines = run('!press b1', '!reboot', '!ready', '!wait 3000', '!release b1', '!wait 100', '!press b1', '!wait 4100');
    assert.deepStrictEqual(module(lines), ['$WF on', '$DP']);

    // restart without switching off
    assert.deepStrictEqual(module(run('!press b1', '!wakeup', '!ready', '!wait 3000')), []);
    // the module needs more time, or its version is too old
    lines = run('!espversion none', '!press b1', '!reboot', '!ready', '!wait 3000', '!espversion 0.5.0', '!wait 1000');
    assert.deepStrictEqual(module(lines), ['$WF on']);
    assert.deepStrictEqual(module(run('!espversion 0.4.0', '!press b1', '!reboot', '!ready', '!wait 3000')), []);
});

test('joystick via Bluetooth: the module stores the setting and is restarted', options, () => {
    let states = lines => usb(lines).filter(line => line.startsWith('{"joystick"')).map(line => JSON.parse(line)).map(state => [state.joystick, state.applied]);
    let restarts = lines => lines.filter(line => line === 'HID restart module').length;

    let lines = run('AT BJ state', 'AT BJ on', '!wait 1000', 'AT BJ', '!esp JS:1', 'AT BJ', '!wait 200', '# still running', '!wait 1000', 'AT BJ state', '!reboot', '!wait 700', 'AT BJ state');
    assert.deepStrictEqual(module(lines), ['$JP1']);
    assert.deepStrictEqual(states(lines), [[false, true], [false, true], [true, false], [true, true], [true, true]]);
    assert.strictEqual(restarts(lines), 1);
    assert.ok(usb(lines).indexOf('OK') > 0 && lines.indexOf('OK') < lines.indexOf('HID restart module'));
    assert.deepStrictEqual(states(run('AT BJ on', '!esp JS:1', '!wait 1500', 'AT BJ off', '!esp JS:0', '!wait 1500', 'AT BJ')), [[false, true]]);

    // the web GUI is connected via Wi-Fi: restarted when Wi-Fi is switched off
    lines = run(connectGui, `!esp ${STATE(true, true)}`, '!esp WEB:AT BJ on', '!esp JS:1', '!wait 1500', '!esp WEB:AT BJ');
    assert.strictEqual(restarts(lines), 0);
    assert.deepStrictEqual(web(lines), ['OK', '{"joystick":true,"applied":false}']);
    lines = run(connectGui, `!esp ${STATE(true, true)}`, '!esp WEB:AT BJ on', '!esp JS:1', '!esp WIFI:off', '!wait 5000', 'AT BJ');
    assert.strictEqual(restarts(lines), 1);
    assert.deepStrictEqual(states(lines), [[true, true]]);

    // the module does not know the command or does not answer: nothing is changed
    lines = run('AT BJ on', '!esp ?', 'AT BJ on', '!wait 4000', 'AT BJ', 'AT BJ x');
    assert.deepStrictEqual(usb(lines), ['?', 'E: no answer of the Bluetooth module', '{"joystick":false,"applied":true}', 'E: unknown parameter']);
    assert.strictEqual(restarts(lines), 0);

    // changed with the command of the module
    assert.deepStrictEqual(usb(run('AT BC $JP1', '!esp JS:1', 'AT BJ')).slice(-2), ['JS:1', '{"joystick":true,"applied":false}']);
    assert.deepStrictEqual(usb(run('!espversion 0.4.0', '!reboot', '!wait 1000', 'AT BJ on')), ['E: firmware of the Bluetooth module is too old']);
});
