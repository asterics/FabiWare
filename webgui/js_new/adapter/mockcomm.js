import { triggerUtil } from "../util/triggerUtil.js";
import { LearnDetector } from "../util/learnDetector.js";

/**
 * Simulated device for testing the GUI without hardware. It is controlled by the user with the component "VirtualDevice".
 * The variant can be selected in the URL, e.g. index.html?mock=flipmouse
 *   fabi (default):  5 buttons, stick, pressure sensor
 *   flipmouse:       3 buttons, stick (force sensor), pressure sensor
 *   buttons:         FABI without any sensors
 *   custom:          FABI with an additional sensor which is not known by the GUI (example for the generic sensor tab)
 */
window.mock = {};

const BUTTONS = (count) => ({
    id: 'buttons', type: 'buttons', label: 'Buttons // Taster', hw: 'GPIO', channels: [], params: [],
    inputs: Array.from({ length: count }, (_, i) => ({ id: 'b' + (i + 1), label: `Button ${i + 1} // Taster ${i + 1}` }))
});
const PRESSURE = {
    id: 'pressure', type: 'pressure', label: 'Sip and puff // Saug-Puste-Steuerung', hw: 'DPS310',
    inputs: [{ id: 'sip', label: 'Sip // Ansaugen' }, { id: 'puff', label: 'Puff // Pusten' },
        { id: 'strongsip', label: 'Strong sip // Starkes Ansaugen', supersedes: 'sip' }, { id: 'strongpuff', label: 'Strong puff // Starkes Pusten', supersedes: 'puff' }],
    channels: [{ id: 'p', label: 'Pressure // Druck', min: 0, max: 1023 }],
    params: [{ cmd: 'TS', label: 'Sip threshold // Schwellenwert Saugen', min: 0, max: 512 }, { cmd: 'SS', label: 'Strong sip threshold // Schwellenwert Saugen stark', min: 0, max: 512 },
        { cmd: 'TP', label: 'Puff threshold // Schwellenwert Pusten', min: 512, max: 1023 }, { cmd: 'SP', label: 'Strong puff threshold // Schwellenwert Pusten stark', min: 512, max: 1023 }]
};
const STICK = (hw) => ({
    id: 'stick', type: 'stick', label: 'Stick', hw: hw,
    inputs: [{ id: 'up', label: 'Stick up // Stick rauf' }, { id: 'down', label: 'Stick down // Stick runter' },
        { id: 'left', label: 'Stick left // Stick links' }, { id: 'right', label: 'Stick right // Stick rechts' }],
    channels: [{ id: 'x', label: 'horizontal', min: -1024, max: 1024 }, { id: 'y', label: 'vertical // vertikal', min: -1024, max: 1024 }],
    params: ['MM', 'AX', 'AY', 'DX', 'DY', 'MS', 'AC', 'RO', 'FX', 'FY', 'SB'].map(cmd => ({ cmd: cmd, label: cmd, min: 0, max: 255 }))
});
const CUSTOM = {
    id: 'proximity', type: 'proximity', label: 'Proximity sensor // Näherungssensor', hw: 'VCNL4040',
    inputs: [{ id: 'near', label: 'Hand near // Hand in der Nähe' }],
    channels: [{ id: 'd', label: 'Distance // Abstand', min: 0, max: 200 }],
    params: [{ cmd: 'PX', label: 'Distance threshold // Schwellenwert Abstand', min: 0, max: 200 }]
};

const VARIANTS = {
    fabi: { device: 'FABI', board: 'Raspberry_Pi_Pico_2W', buttons: 5, features: ['usb', 'ir', 'buzzer', 'longpress-tones', 'bt', 'bt-pairings', 'bt-select', 'bt-joystick', 'wifi', 'audio'], sources: [BUTTONS(5), PRESSURE, STICK('InternalADC')] },
    flipmouse: { device: 'Flipmouse', board: 'ARDUINO_NANO_RP2040_CONNECT', buttons: 3, features: ['usb', 'ir', 'buzzer', 'longpress-tones', 'bt', 'bt-addon', 'bt-pairings', 'bt-select', 'bt-joystick', 'wifi'], sources: [BUTTONS(3), PRESSURE, STICK('NAU7802')] },
    buttons: { device: 'FABI', board: 'Raspberry_Pi_Pico_W', buttons: 5, features: ['usb', 'ir', 'buzzer', 'longpress-tones', 'bt', 'bt-pairings', 'bt-select', 'bt-joystick', 'wifi', 'audio'], sources: [BUTTONS(5)] },
    custom: { device: 'FABI', board: 'Raspberry_Pi_Pico_2W', buttons: 5, features: ['usb', 'ir', 'buzzer', 'longpress-tones', 'bt', 'bt-pairings', 'bt-select', 'bt-joystick', 'wifi', 'audio'], sources: [BUTTONS(5), PRESSURE, CUSTOM] }
};

const DEFAULT_SETTINGS = ['AT SC 0x00ffff', 'AT SB 2', 'AT AX 140', 'AT AY 140', 'AT DX 20', 'AT DY 20', 'AT MS 40', 'AT AC 10', 'AT TS 500', 'AT TP 525', 'AT WS 3', 'AT SP 700', 'AT SS 300', 'AT MM 1',
    'AT RO 0', 'AT FX 0', 'AT FY 0', 'AT BT 1', 'AT AV 50', 'AT AB 2', 'AT AS 1', 'AT AD 0', 'AT LP 1000', 'AT MP 400', 'AT TO 750', 'AT KL en_US'];
const PROFILE_MOUSE = DEFAULT_SETTINGS.concat(['AT TR press(b1) : NE', 'AT TR press(b2) : KP KEY_ESC', 'AT TR press(sip) : HL', 'AT TR press(puff) : CR',
    'AT TR press(strongsip) > press(up) : KP KEY_PAGE_UP', 'AT TR press(strongsip) > press(down) : KP KEY_PAGE_DOWN', 'AT TR press(strongpuff) : CA']);
// profile of an old firmware version
const PROFILE_LEGACY = DEFAULT_SETTINGS.map(cmd => cmd === 'AT MM 1' ? 'AT MM 0' : cmd).concat(['AT BM 01', 'AT NE', 'AT BM 02', 'AT KP KEY_ESC', 'AT BM 03', 'AT NC', 'AT BM 04', 'AT KH KEY_UP', 'AT BM 05', 'AT KH KEY_DOWN']);

class MockCommunicator {

    constructor() {
        let match = window.location.href.match(/mock=(\w+)/);
        let variant = VARIANTS[match ? match[1] : ''] || (C.CURRENT_DEVICE === C.AT_DEVICE_FLIPMOUSE ? VARIANTS.flipmouse : VARIANTS.fabi);
        this.info = {
            device: variant.device, version: 'v4.0.0', protocol: 3, board: variant.board, vid: '0x2E8A', pid: '0xF10F', ready: true,
            storage: { total: 1048576, used: 24576 }, profiles: { max: 10, maxNameLength: 40 }, features: variant.features,
            trigger: { maxSteps: 5, maxTriggers: 48, maxCount: 5, bmButtons: variant.buttons, gestures: ['press', 'long', 'release'] },
            sources: variant.sources
        };
        this.profiles = [{ name: 'mouse', lines: PROFILE_MOUSE.slice() }, { name: 'test', lines: PROFILE_LEGACY.slice() }];
        this.pairings = [
            { address: '0-A1B2C3D4E5F6', name: 'Office PC', rule: 'allow', connected: true, stored: true },
            { address: '1-C0FFEE123456', name: 'Tablet', rule: 'prefer', connected: false, stored: true },
            { address: '1-D00000000001', name: '', rule: 'block', connected: false, stored: true }
        ];
        this.multipleHosts = variant.features.includes('bt-addon'); // several connections at the same time
        this.wifi = { wifi: false, name: 'FABI-ABCD', address: 'http://10.1.1.1', connected: false, timeout: 0 };
        this.profileNr = 0;
        this.triggers = {}; // conditions -> action, of the current profile
        this.active = [];
        this.learnUntil = 0;
        this.detector = new LearnDetector({ supersedes: { strongsip: 'sip', strongpuff: 'puff' } });
        this.loadTriggers();
        setInterval(() => this.loop(), 50);
        mock.device = this;
    }

    setValueHandler(handler) {
        this.valueHandler = handler;
    }

    /** like the devices: a FLipMouse restarts its Bluetooth module, but not while Wi-Fi is active */
    joystickCommand(param) {
        if (param === 'on' || param === 'off') {
            this.joystick = param === 'on';
            this.joystickWaits = this.wifi.wifi && this.info.features.includes('bt-addon');
            return 'OK';
        }
        this.joystickWaits = this.joystickWaits && this.wifi.wifi;
        return JSON.stringify({ joystick: !!this.joystick, applied: !this.joystickWaits });
    }

    wifiCommand(param) {
        if (param === 'state') return JSON.stringify(this.wifi);
        this.wifi.wifi = param === 'on' || (!param && !this.wifi.wifi);
        this.wifi.timeout = this.wifi.wifi ? 600 : 0;
        return 'OK';
    }

    /** user interaction, called by VirtualDevice */
    setInput(id, active) {
        if (this.active.includes(id) === active) return;
        this.active = active ? this.active.concat(id) : this.active.filter(a => a !== id);
        let now = performance.now();
        let learning = this.isLearning();
        let stickInput = ['up', 'down', 'left', 'right'].includes(id);
        let used = learning || !stickInput || this.getSetting('AT MM') === '0' || this.detector.presses.length > 0;
        if (!used) return;
        this.event({ t: Math.round(now), in: id, s: active ? 1 : 0 });
        if (learning) return;
        this.detector.addEvent(id, active, now);
        this.checkTriggers(now);
    }

    isLearning() {
        return performance.now() < this.learnUntil;
    }

    event(object) {
        if (this.reporting && this.valueHandler) this.valueHandler('EVENT ' + JSON.stringify(object));
    }

    /** simplified version of the trigger detection in src/input/triggers.cpp */
    checkTriggers(now) {
        let steps = this.detector.getSteps(now);
        if (steps.length === 0) return;
        let all = Object.keys(this.triggers).map(triggerUtil.parse);
        let conditions = triggerUtil.format(steps);
        let finished = this.detector.isFinished(now);
        let known = this.triggers[conditions];
        if (known && (finished || !triggerUtil.getDelayReason(steps, all))) {
            this.event({ t: Math.round(now), tr: conditions });
            this.detector.reset();
            if (known.startsWith('NE')) this.load((this.profileNr + 1) % this.profiles.length);
            if (/^B[NA]\b/.test(known)) this.command('AT ' + known);
        } else if (finished) {
            this.detector.reset();
        }
    }

    loop() {
        let now = performance.now();
        if (this.isLearning()) {
            this.detector.reset();
        } else {
            this.checkTriggers(now);
        }
        if (!this.reporting || !this.valueHandler) return;
        let is = (id) => this.active.includes(id);
        let noise = Math.round(Math.random() * 4 - 2);
        let values = {
            pressure: [(is('strongsip') ? 200 : is('sip') ? 450 : is('strongpuff') ? 800 : is('puff') ? 600 : 512) + noise],
            stick: [(is('right') ? 300 : is('left') ? -300 : 0) + noise, (is('down') ? 300 : is('up') ? -300 : 0) - noise],
            proximity: [is('near') ? 20 : 150 + noise]
        };
        if (!this.profiles[this.profileNr]) return;
        let report = { t: Math.round(now), profile: this.profileNr, in: this.active, v: {} };
        this.info.sources.filter(source => source.channels.length > 0).forEach(source => report.v[source.id] = values[source.id]);
        this.valueHandler('LIVE ' + JSON.stringify(report));
    }

    getSetting(cmd) {
        let line = this.profiles[this.profileNr].lines.filter(l => l.startsWith(cmd + ' '))[0] || '';
        return line.substring(cmd.length + 1);
    }

    loadTriggers() {
        this.triggers = {};
        this.profiles[this.profileNr].lines.filter(line => line.startsWith('AT TR ')).forEach(line => {
            let index = line.indexOf(':');
            this.triggers[triggerUtil.canonical(line.substring(6, index))] = line.substring(index + 1).trim();
        });
    }

    load(nr) {
        this.profileNr = nr;
        this.loadTriggers();
    }

    trigger(param) {
        if (param === 'clear') {
            this.triggers = {};
            return 'OK';
        }
        if (param.startsWith('delete ')) {
            let conditions = triggerUtil.canonical(param.substring(7));
            if (!this.triggers[conditions]) return 'E: not found';
            delete this.triggers[conditions];
            return 'OK';
        }
        let index = param.indexOf(':');
        let conditions = index > 0 && triggerUtil.canonical(param.substring(0, index));
        if (!conditions) return 'E: invalid trigger condition';
        this.triggers[conditions] = param.substring(index + 1).trim();
        return 'OK';
    }

    /** simplified version of src/pairings.cpp */
    getPairings() {
        if (!this.multipleHosts) return this.pairings;
        let preferred = this.pairings.find(d => d.connected && d.rule === 'prefer');
        return this.pairings.map(d => Object.assign({ active: d.connected && (!preferred || d === preferred) }, d));
    }

    pairing(param) {
        if (!param || param === 'list') return JSON.stringify({ devices: this.getPairings(), max: this.multipleHosts ? 15 : 16, pairing: !!this.pairingMode, oldKey: this.oldKey || '' });
        if (param === 'pair' || param === 'pair stop') {
            this.pairingMode = param === 'pair';
            if (this.pairingMode && !this.multipleHosts) this.pairings.forEach(d => d.connected = false);
            return 'OK';
        }
        let [action, address] = param.split(' ');
        let device = this.pairings.find(d => d.address === address);
        if (!device) return 'E: not found';
        if (action === 'remove') {
            this.pairings = this.pairings.filter(d => d !== device);
            return 'OK';
        }
        if (action === 'prefer') {
            this.pairings.filter(d => d.rule === 'prefer').forEach(d => d.rule = 'allow');
            if (!this.multipleHosts) this.pairings.filter(d => d !== device).forEach(d => d.connected = false);
        }
        if (action === 'block') device.connected = false;
        device.rule = action;
        return 'OK';
    }

    /** AT BN, AT BA: @param name  name or address, empty: next device */
    activateDevice(name) {
        let usable = this.pairings.filter(d => d.rule !== 'block' && (d.connected || !this.multipleHosts));
        let device = this.pairings.find(d => name && (d.address === name || d.name === name));
        if (!name) {
            let active = this.getPairings().filter(d => this.multipleHosts ? d.active : d.connected || d.rule === 'prefer');
            let last = active.length === 1 || !this.multipleHosts ? usable.findIndex(d => active.some(a => a.address === d.address)) : -1;
            device = usable[(last + 1) % usable.length];
        }
        if (!device) return 'E: not found';
        if (!usable.includes(device)) return device.rule === 'block' ? 'E: blocked' : 'E: not connected';
        return this.pairing('prefer ' + device.address);
    }

    sendData(value, timeout) {
        let answer = undefined;
        for (let line of (value || '').split('\n')) answer = this.command(line.trim()) || answer;
        return new Promise(resolve => setTimeout(() => resolve(answer), answer ? 10 : timeout));
    }

    command(line) {
        let cmd = line.substring(0, 5);
        let param = line.substring(6).trim();
        let profile = this.profiles[this.profileNr];
        switch (cmd) {
            case 'AT SR': this.reporting = true; return;
            case 'AT ER': this.reporting = false; return;
            case 'AT ID': return JSON.stringify(this.info);
            case 'AT LA': return this.profiles.map((s, i) => `Profile${i}:${s.name}\n${s.lines.join('\n')}\n`).join('') + 'END';
            case 'AT TR': return this.trigger(param);
            case 'AT BP': return this.pairing(param);
            case 'AT BN': return this.activateDevice();
            case 'AT BA': return this.activateDevice(param);
            case 'AT BJ': return this.joystickCommand(param);
            case 'AT WF': return this.wifiCommand(param);
            case 'AT LM':
                this.learnUntil = performance.now() + parseInt(param) * 1000;
                this.detector.reset();
                return;
            case 'AT LO': {
                let index = this.profiles.findIndex(s => s.name === param);
                if (index < 0) return 'E: not found';
                this.load(index);
                return 'OK';
            }
            case 'AT SA': {
                let triggers = Object.keys(this.triggers).map(conditions => `AT TR ${conditions} : ${this.triggers[conditions]}`);
                if (this.profiles.length >= C.MAX_NUMBER_PROFILES && !this.profiles.some(s => s.name === param)) return 'E: storage full';
                let lines = (profile ? profile.lines : DEFAULT_SETTINGS).filter(l => !l.startsWith('AT TR') && !l.startsWith('AT BM') && !l.startsWith('AT NC')).concat(triggers);
                let existing = this.profiles.findIndex(s => s.name === param);
                if (existing >= 0) this.profiles[existing].lines = lines;
                else this.profiles.push({ name: param, lines: lines });
                return 'OK';
            }
            case 'AT DE': {
                let index = this.profiles.findIndex(s => s.name === param);
                if (!param) this.profiles = [];
                else if (index < 0) return 'E: not found';
                else this.profiles.splice(index, 1);
                if (index < this.profileNr) this.profileNr = Math.max(this.profileNr - 1, 0);
                else if (index === this.profileNr && this.profiles.length > 0) this.load(Math.min(index, this.profiles.length - 1));
                return 'OK';
            }
            case 'AT MV': {
                let [from, to] = param.split(' ').map(n => parseInt(n));
                if (!profile || !this.profiles[from] || !this.profiles[to]) return 'E: not found';
                this.profiles.splice(to, 0, this.profiles.splice(from, 1)[0]);
                this.profileNr = this.profiles.indexOf(profile);
                return 'OK';
            }
            case 'AT RN': {
                let index = parseInt(param);
                let name = param.substring(param.indexOf(' ') + 1);
                if (!this.profiles[index]) return 'E: not found';
                if (this.profiles.some((s, i) => i !== index && s.name === name)) return 'E: name already exists';
                let adapt = action => action === 'LO ' + this.profiles[index].name ? 'LO ' + name : action;
                this.profiles.forEach(s => s.lines = s.lines.map(line => line.startsWith('AT TR ') ? line.replace(/ : (.*)$/, (m, action) => ' : ' + adapt(action)) : line));
                Object.keys(this.triggers).forEach(conditions => this.triggers[conditions] = adapt(this.triggers[conditions]));
                this.profiles[index].name = name;
                return 'OK';
            }
            case 'AT RS':
                this.profiles = [{ name: 'mouse', lines: PROFILE_MOUSE.slice() }];
                this.load(0);
                return 'OK';
            case 'AT IL': return 'IRCommand0:play\nIRCommand1:pause\nIRCommand2:stop';
            case 'AT CA': return;
        }
        let index = profile ? profile.lines.findIndex(l => l.startsWith(cmd + ' ')) : -1;
        if (index >= 0) profile.lines[index] = line;
    }
}

export { MockCommunicator };
