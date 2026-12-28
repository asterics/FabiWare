// Tests how the WebGUI reads and remembers API keys
import './browser-stubs.mjs';
import test from 'node:test';
import assert from 'node:assert';
import {readFileSync} from 'node:fs';

globalThis.Storage = class {};
let {secretsUtil} = await import('../../webgui/js_new/util/secretsUtil.js');

test('keys are read from the format of the template', () => {
    let template = readFileSync(new URL('../../webgui/secrets.template.txt', import.meta.url), 'utf8');
    assert.deepStrictEqual(secretsUtil.parse(template), {}); // must never contain a key
    assert.deepStrictEqual(secretsUtil.parse(template.replace(/^RESPONSIVEVOICE_KEY=/m, '$&abc123')), {RESPONSIVEVOICE_KEY: 'abc123'});
    assert.deepStrictEqual(secretsUtil.parse('# A=1\r\n B = x=y \r\n'), {B: 'x=y'});
    assert.deepStrictEqual(secretsUtil.parse('<!DOCTYPE html>\n<html lang="en">'), {});
});

test('an entered key is remembered and has priority over secrets.txt', async () => {
    globalThis.fetch = async () => new Response('KEY=file');
    assert.strictEqual(await secretsUtil.get('KEY'), 'file');
    secretsUtil.set('KEY', ' entered ');
    assert.ok(secretsUtil.isStored('KEY'));
    assert.strictEqual(await secretsUtil.get('KEY'), 'entered');
    secretsUtil.set('KEY', '');
    assert.strictEqual(await secretsUtil.get('KEY'), 'file');
    globalThis.fetch = async () => new Response('', {status: 404});
    assert.strictEqual(await secretsUtil.get('KEY'), '');
});
