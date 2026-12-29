// Version of the web GUI and the script which compares and updates its copies in other repositories (scripts/webgui_copies.py), see test/run.sh
import test from 'node:test';
import assert from 'node:assert';
import fs from 'node:fs';
import os from 'node:os';
import zlib from 'node:zlib';
import {spawnSync} from 'node:child_process';

const PROJECT = new URL('../../', import.meta.url).pathname;
const VERSION_FILE = 'webgui/js_new/constantsGeneric.js';
const available = !spawnSync('git', ['-C', PROJECT, 'rev-parse']).status && !spawnSync('python3', ['--version']).status;

test('copies of the web GUI are compared and updated', {skip: !available && 'git or python3 not available', timeout: 60000}, t => {
    let folder = fs.mkdtempSync(os.tmpdir() + '/fabiware-');
    t.after(() => fs.rmSync(folder, {recursive: true}));
    let [esp32, website] = [folder + '/esp32', folder + '/website'];
    let git = (...args) => {
        let result = spawnSync('git', ['-C', website, '-c', 'user.name=test', '-c', 'user.email=test@localhost', '-c', 'core.autocrlf=false', ...args], {encoding: 'utf8'});
        assert.strictEqual(result.status, 0, result.stderr);
        return result.stdout;
    };
    let run = (...args) => {
        let result = spawnSync('python3', [PROJECT + 'scripts/webgui_copies.py', '--esp32', esp32, '--website', website, ...args], {encoding: 'utf8'});
        let part = name => (result.stdout.split('\n').find(line => line.startsWith(name)) || '').replace(/^.*?: /, '');
        return {status: result.status, error: result.stderr, output: result.stdout, source: part('Source'), esp32: part('ESP32'), website: part('Website')};
    };
    fs.mkdirSync(esp32 + '/main', {recursive: true});
    fs.writeFileSync(esp32 + '/main/webgui.html.gz', zlib.gzipSync('<html></html>'));
    fs.mkdirSync(website + '/webgui/js', {recursive: true});
    fs.writeFileSync(website + '/webgui/index.html', 'old');
    fs.writeFileSync(website + '/webgui/js/old.js', 'old');
    git('init', '-q');
    git('add', '-A');
    git('commit', '-q', '-m', 'old');

    let state = run(); // changes nothing
    let [, date, code] = state.source.match(/^(\d{4}-\d\d-\d\d) ([0-9a-f]{8})\b/);
    assert.strictEqual(state.status, 1);
    assert.match(state.esp32, /^OUTDATED, without version/);
    assert.match(state.website, /^OUTDATED, \d+ files/);
    assert.match(state.output, /1 additional files .*webgui\/js\/\.\.\./);
    assert.strictEqual(git('status', '--porcelain'), '');

    state = run('update', 'esp32'); // only this one
    assert.strictEqual(state.esp32, `up to date, ${date} ${code}`);
    assert.match(state.website, /^OUTDATED/);
    let page = zlib.gunzipSync(fs.readFileSync(esp32 + '/main/webgui.html.gz')).toString();
    assert.strictEqual(page.split(`C.GUI_VERSION = '${date} ${code}';`).length, 2);

    fs.writeFileSync(website + '/webgui/index.html', 'changed by somebody'); // must not be overwritten
    state = run('update', 'website');
    assert.strictEqual(state.status, 1);
    assert.match(state.error, /not committed/);
    assert.strictEqual(fs.readFileSync(website + '/webgui/index.html', 'utf8'), 'changed by somebody');
    git('checkout', '-q', '--', '.');

    state = run('update', 'website');
    assert.strictEqual(state.status, 0, state.output + state.error);
    assert.match(state.website, new RegExp(`up to date, ${date} ${code}$`));
    assert.ok(fs.readFileSync(`${website}/${VERSION_FILE}`, 'utf8').includes(`C.GUI_VERSION = '${date} ${code}';`));
    assert.ok(fs.existsSync(website + '/webgui/legacy/index.html') && fs.existsSync(website + '/webgui/js/old.js'));
    assert.ok(!fs.existsSync(website + '/webgui/secrets.txt') && fs.existsSync(website + '/webgui/secrets.template.txt'));
    assert.strictEqual(git('log', '--oneline').trim().split('\n').length, 1); // nothing is committed

    // date and line endings don't matter, all other differences do
    let change = (file, from, to) => {
        let text = fs.readFileSync(`${website}/${file}`, 'utf8');
        assert.ok(text.match(from));
        fs.writeFileSync(`${website}/${file}`, text.replace(from, to));
    };
    change(VERSION_FILE, date, '2020-01-01');
    change('webgui/css/custom.css', /\n/g, '\r\n');
    assert.strictEqual(run().status, 0);
    change('webgui/js_new/lquery.js', /\n/, '\n\n');
    assert.match(run().website, /^OUTDATED, 1 files/);
});
