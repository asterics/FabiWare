// Web GUI which is hosted by the device: ATDevice + Wi-Fi communication of the web GUI <-> firmware simulator, see test/run.sh
import './browser-stubs.mjs';
import test from 'node:test';
import assert from 'node:assert';
import {spawn} from 'node:child_process';

const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

test('web GUI is connected via Wi-Fi and switches it off', {skip: !process.env.SIMULATOR && 'no simulator', timeout: 30000}, async t => {
    let port = 41000 + process.pid % 19000;
    let simulator = spawn(process.env.SIMULATOR);
    let output = '';
    simulator.stdout.on('data', data => output += data);
    simulator.stderr.on('data', data => process.stderr.write(data)); // messages of the sanitizers
    t.after(() => simulator.stdin.end());
    simulator.stdin.write(`!ready\n!wait 100\nAT WF on\n!serve ${port}\n`);
    for (let i = 0; i < 100 && !await fetch(`http://127.0.0.1:${port}/`).catch(() => null); i++) await wait(50);

    let {ATDevice} = await import('../../webgui/js_new/communication/ATDevice.js');
    await import('../../webgui/js_new/constantsATCommands.js');
    await import('../../webgui/js_new/constantsGeneric.js');
    await import('../../webgui/js_new/lquery.js');
    C.GUI_IS_HOSTED = false;
    C.GUI_IS_ON_DEVICE = true;
    location.host = `127.0.0.1:${port}`;

    // the end of a former report is received instead of the first answer
    let requests = 0;
    let WebSocketOriginal = globalThis.WebSocket;
    globalThis.WebSocket = class extends WebSocketOriginal {
        send(text) {
            if (text.startsWith('AT ID') && ++requests === 1) {
                this.onmessage({data: new TextEncoder().encode('"stick":[0,0]}}\r\n')});
            } else super.send(text);
        }
    };
    await ATDevice.init();
    assert.strictEqual(requests, 2);
    assert.strictEqual(C.CURRENT_DEVICE, 'FABI');

    // the last change is saved, although this is usually done later
    assert.ok(!output.includes('WIFI off'));
    await ATDevice.setTrigger('press(b1)', 'AT KW last change');
    let start = Date.now();
    assert.strictEqual(await ATDevice.switchOffOwnWifi(), '');
    assert.ok(Date.now() - start < 1200, 'answer was received before the connection has ended');
    await wait(300);
    assert.ok(output.includes('WIFI off'));
    output = '';
    simulator.stdin.write('AT WF state\nAT LA\n');
    await wait(300);
    assert.ok(output.includes('{"wifi":false'));
    assert.ok(output.includes('AT KW last change') || output.includes(': KW last change'), output);

    assert.match(await ATDevice.switchOffOwnWifi(), /no connection/); // not possible without connection
});
