// Tests how the WebGUI reads API keys (webgui/secrets.txt)
import test from 'node:test';
import assert from 'node:assert';
import {readFileSync} from 'node:fs';
import {secretsUtil} from '../../webgui/js_new/util/secretsUtil.js';

test('keys are read from the format of the template', () => {
    let template = readFileSync(new URL('../../webgui/secrets.template.txt', import.meta.url), 'utf8');
    assert.deepStrictEqual(secretsUtil.parse(template), {}); // must never contain a key
    assert.deepStrictEqual(secretsUtil.parse(template.replace(/^RESPONSIVEVOICE_KEY=/m, '$&abc123')), {RESPONSIVEVOICE_KEY: 'abc123'});
    assert.deepStrictEqual(secretsUtil.parse('# A=1\r\n B = x=y \r\n'), {B: 'x=y'});
    assert.deepStrictEqual(secretsUtil.parse('<!DOCTYPE html>\n<html lang="en">'), {});
});
