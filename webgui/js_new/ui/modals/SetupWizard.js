import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { calibrationUtil, EffortDetector, DirectionDetector, PressDetector } from "../../util/calibrationUtil.js";
import { ActionButton } from "../components/ActionButton.js";
import { FaIcon } from "../components/FaIcon.js";

const html = htm.bind(h);

const SCREEN_START = 'START';
const SCREEN_MEASURE = 'MEASURE';
const SCREEN_RESULT = 'RESULT';

const INTERVAL = 25; // ms, values are read from the live data in this interval
const PAUSE_BEFORE_STEP = 1000; // ms, time for reading and for getting back to the relaxed position
const PAUSE_AFTER_STEP = 1200;
const CALIBRATION_TIME = 1500; // ms, duration of AT CA
const REST_TIME = 3000;
const IDLE_TIMEOUT = 30000; // a step without any input is skipped, because users who depend on the device can't click meanwhile
const TRY_TIME = 60000; // unsaved settings are reverted after this time (they could make it impossible to use the device)

const PARTS = {
    pressure: {label: 'Sip and puff // Saugen und Pusten', isAvailable: () => ATDevice.getSources('pressure').length > 0},
    stick: {label: 'Stick', isAvailable: () => ATDevice.getSources('stick').length > 0},
    press: {label: 'Duration of pressing // Dauer des Drückens', isAvailable: () => ATDevice.getInputs().length > 0}
};

const effortStep = (id, part, sign, title, text, basedOn) => ({id: id, part: part, type: 'effort', sign: sign, title: title, text: text, count: 3, basedOn: basedOn});
const STEPS = [
    {id: 'pressureRest', part: 'pressure', type: 'rest', title: 'Relax // Entspannen',
        text: 'Put your mouth on the mouthpiece as usual, but don\'t sip or puff. // Das Mundstück wie gewohnt in den Mund nehmen, aber nicht saugen oder pusten.'},
    effortStep('sip', 'pressure', -1, 'Sip gently // Leicht ansaugen', 'Sip gently, as it is comfortable for you. Relax in between. // Leicht ansaugen, so wie es angenehm ist. Dazwischen entspannen.'),
    effortStep('strongsip', 'pressure', -1, 'Sip strongly // Stark ansaugen', 'Now sip clearly stronger. Relax in between. // Jetzt deutlich stärker ansaugen. Dazwischen entspannen.', 'sip'),
    effortStep('puff', 'pressure', 1, 'Puff gently // Leicht pusten', 'Puff gently, as it is comfortable for you. Relax in between. // Leicht pusten, so wie es angenehm ist. Dazwischen entspannen.'),
    effortStep('strongpuff', 'pressure', 1, 'Puff strongly // Stark pusten', 'Now puff clearly stronger. Relax in between. // Jetzt deutlich stärker pusten. Dazwischen entspannen.', 'puff'),
    {id: 'stickRest', part: 'stick', type: 'rest', title: 'Hold the stick relaxed // Stick entspannt halten',
        text: 'Hold or touch the stick as usual, but don\'t move it on purpose. // Den Stick wie gewohnt halten oder berühren, aber nicht absichtlich bewegen.'},
    {id: 'stickMove', part: 'stick', type: 'move', count: 3, title: 'Move the stick // Stick bewegen',
        text: 'Move the stick several times in each of the 4 directions, as far as it is comfortable. Release it in between. The order doesn\'t matter. // Den Stick mehrmals in jede der 4 Richtungen bewegen, so weit es angenehm ist. Dazwischen loslassen. Die Reihenfolge ist egal.'},
    {id: 'single', part: 'press', type: 'press', count: 4, title: 'Press normally // Normal drücken',
        text: 'Press a button several times, as you normally do. You can also use a gentle sip or puff instead. // Mehrmals einen Taster drücken, so wie Sie es normalerweise tun. Auch leichtes Ansaugen oder Pusten ist möglich.'},
    {id: 'double', part: 'press', type: 'press', double: true, count: 3, title: 'Press twice // Zweimal drücken',
        text: 'Press twice quickly, then wait a moment. If this is difficult for you, skip this step. // Zweimal schnell hintereinander drücken, dann kurz warten. Falls das schwierig ist, diesen Schritt überspringen.'}
];

const RESULT_LABELS = () => ({
    [C.AT_CMD_SIP_THRESHOLD]: 'Threshold for sip // Schwellenwert Ansaugen',
    [C.AT_CMD_SIP_STRONG_THRESHOLD]: 'Threshold for strong sip // Schwellenwert starkes Ansaugen',
    [C.AT_CMD_PUFF_THRESHOLD]: 'Threshold for puff // Schwellenwert Pusten',
    [C.AT_CMD_PUFF_STRONG_THRESHOLD]: 'Threshold for strong puff // Schwellenwert starkes Pusten',
    [C.AT_CMD_DEADZONE_X]: 'Deadzone horizontal',
    [C.AT_CMD_DEADZONE_Y]: 'Deadzone vertical // Deadzone vertikal',
    [C.AT_CMD_SENSITIVITY_X]: 'Sensitivity horizontal // Sensitivität horizontal',
    [C.AT_CMD_SENSITIVITY_Y]: 'Sensitivity vertical // Sensitivität vertikal',
    [C.AT_CMD_MAX_SPEED]: 'Maximum speed // Maximale Geschwindigkeit',
    [C.AT_CMD_ACCELERATION]: 'Acceleration // Beschleunigung',
    [C.AT_CMD_THRESHOLD_LONGPRESS]: 'Time for long press [ms] // Zeit für langes Drücken [ms]',
    [C.AT_CMD_THRESHOLD_MULTIPRESS]: 'Time for multiple presses [ms] // Zeit für mehrfaches Drücken [ms]'
});

/**
 * Finds suitable settings by observing what the user is able to do.
 * While measuring, the device doesn't perform any actions (learn mode). Afterwards the new settings can be tried out.
 * They are only stored if the user confirms them.
 *
 * props.parts: array of parts which are preselected, see PARTS
 * props.closeHandler: function called on closing
 */
class SetupWizard extends Component {

    constructor(props) {
        super();
        this.parts = Object.keys(PARTS).filter(part => PARTS[part].isAvailable());
        this.state = {
            screen: SCREEN_START,
            selected: this.parts.filter(part => !props.parts || props.parts.includes(part)),
            allProfiles: false
        };
        this.profile = ATDevice.getCurrentProfile();
        this.tried = {}; // settings which are currently active on the device, but not saved: AT command -> value
        this.onEvent = (event) => {
            if (this.pressDetector && this.isMeasuring() && event.in) this.pressDetector.addEvent(event.in, !!event.s, event.t);
        };
    }

    componentDidMount() {
        L.addClass('body', 'modal-open');
        ATDevice.addEventListener(this.onEvent);
        this.intervalHandler = setInterval(() => this.update(), INTERVAL);
    }

    componentWillUnmount() {
        L.removeClass('body', 'modal-open');
        clearInterval(this.intervalHandler);
        ATDevice.removeEventListener(this.onEvent);
        ATDevice.stopLearnMode();
        this.revert();
    }

    async start() {
        this.revert();
        await ATDevice.save(); // changes which are not stored yet, afterwards nothing is stored until the user confirms
        this.measured = {};
        this.steps = STEPS.filter(step => this.state.selected.includes(step.part));
        ATDevice.startLearnMode();
        this.startStep(0);
    }

    startStep(index) {
        let step = this.steps[index];
        if (step && step.basedOn && !this.measured[step.basedOn]) { // e.g. no strong sip without sip
            return this.startStep(index + 1);
        }
        let previous = this.steps[index - 1];
        if (previous && (!step || step.part !== previous.part)) {
            this.tryOut(this.getSettings([previous.part]).values); // e.g. sips can be used for the next part
        }
        if (!step) {
            return this.showResult();
        }
        this.step = step;
        this.samples = [];
        this.detector = null;
        this.pressDetector = null;
        this.finishedAt = null;
        this.startedAt = performance.now() + PAUSE_BEFORE_STEP;
        if (step.type === 'rest') {
            ATDevice.calibrate();
            this.startedAt = performance.now() + PAUSE_BEFORE_STEP + CALIBRATION_TIME;
        } else if (step.type === 'effort') {
            this.detector = new EffortDetector({
                sign: step.sign, rest: this.measured.pressureRest,
                minPeak: step.basedOn ? Math.max(...this.measured[step.basedOn]) * calibrationUtil.STRONG_FACTOR : 0
            });
        } else if (step.type === 'move') {
            this.detector = new DirectionDetector(this.measured.stickRest, step.count);
        } else {
            this.pressDetector = new PressDetector({double: step.double, ignored: ATDevice.getInputs().filter(input => input.supersedes).map(input => input.id)});
        }
        this.lastProgress = '';
        this.lastActivity = this.startedAt;
        this.setState({screen: SCREEN_MEASURE, index: index, done: 0, hint: '', level: 0, finished: false, skipIn: null, counts: {}});
    }

    isMeasuring() {
        return this.state.screen === SCREEN_MEASURE && !this.finishedAt && performance.now() >= this.startedAt;
    }

    /** called periodically */
    update() {
        let now = performance.now();
        if (this.state.screen === SCREEN_RESULT) {
            this.updateResult(now);
            return;
        }
        if (this.state.screen !== SCREEN_MEASURE) return;
        if (this.finishedAt) {
            if (now - this.finishedAt > PAUSE_AFTER_STEP) this.startStep(this.state.index + 1);
            return;
        }
        if (now < this.startedAt) return;

        let values = ATDevice.getLiveData().values || {};
        let newState = {};
        let active = false;
        let total = this.step.count;
        if (this.step.type === 'rest') {
            total = 1;
            active = true;
            this.samples.push(this.step.part === 'stick' ? {x: values.stick[0], y: values.stick[1]} : values.pressure[0]);
            newState.level = (now - this.startedAt) / REST_TIME;
            newState.done = newState.level >= 1 ? 1 : 0;
        } else if (this.step.type === 'effort') {
            let detector = this.detector;
            detector.add(values.pressure[0], now);
            active = detector.isActive();
            newState.done = detector.peaks.length;
            newState.level = Math.max(0, detector.level) / Math.max(detector.options.minPeak * 1.5, detector.start * 4, ...detector.peaks);
            newState.hint = detector.wrongDirection ? (this.step.sign < 0 ? 'That was a puff, please sip. // Das war Pusten, bitte ansaugen.' : 'That was a sip, please puff. // Das war Ansaugen, bitte pusten.')
                : detector.tooWeak ? 'Stronger, please! If this is not possible, just skip this step. // Bitte stärker! Falls das nicht möglich ist, diesen Schritt einfach überspringen.' : '';
        } else if (this.step.type === 'move') {
            this.detector.add(values.stick[0], values.stick[1]);
            active = !!this.detector.current;
            newState.counts = this.detector.getCounts();
            total = Object.keys(newState.counts).length * this.step.count;
            newState.done = Object.values(newState.counts).reduce((sum, count) => sum + count, 0);
            newState.current = this.detector.current;
        } else {
            active = this.pressDetector.down !== null;
            newState.done = this.pressDetector.presses.length;
            newState.level = active ? 1 : 0;
            newState.half = !!this.pressDetector.previous;
        }

        if (active || newState.done !== this.state.done) this.lastActivity = now;
        let idle = now - this.lastActivity;
        newState.skipIn = idle > IDLE_TIMEOUT - 10000 ? Math.ceil((IDLE_TIMEOUT - idle) / 1000) : null;
        if (newState.done >= total && !(active && this.step.type !== 'rest')) {
            this.finishStep();
            newState.finished = true;
            newState.skipIn = null;
        } else if (idle > IDLE_TIMEOUT) {
            return this.skip();
        }
        this.setState(newState);
    }

    finishStep() {
        let measured = this.measured;
        switch (this.step.type) {
            case 'rest':
                measured[this.step.id] = this.step.part === 'stick' ? calibrationUtil.getStickRest(this.samples) : calibrationUtil.getRest(this.samples);
                break;
            case 'effort': measured[this.step.id] = this.detector.peaks; break;
            case 'move': measured[this.step.id] = this.detector.getPeaks(); break;
            case 'press': measured[this.step.id] = this.pressDetector.presses; break;
        }
        this.finishedAt = performance.now();
    }

    skip() {
        if (this.step.type === 'rest') return; // needed for all other steps, ends automatically
        if (this.step.type === 'move') this.measured[this.step.id] = this.detector.getPeaks(); // directions which were possible
        else delete this.measured[this.step.id];
        this.startStep(this.state.index + 1);
    }

    /** @return what the stick is used for in the given profile, see calibrationUtil.getStickSettings() */
    getStickPurpose(profile) {
        let mode = ATDevice.getConfig(C.AT_CMD_STICK_MODE, profile);
        if (mode === C.STICK_MODE_ALT.value) return calibrationUtil.STICK_FOR_ACTIONS;
        return mode === C.STICK_MODE_MOUSE.value ? calibrationUtil.STICK_FOR_MOUSE : calibrationUtil.STICK_FOR_JOYSTICK;
    }

    /**
     * @param parts see PARTS
     * @param profile (optional) the settings also depend on how the stick is used in a profile, default: current one
     * @return {values, warnings}: values is an object AT command -> new value, only for settings which could be measured
     */
    getSettings(parts, profile) {
        profile = profile || this.profile;
        let measured = this.measured;
        let values = {};
        let warnings = [];
        if (parts.includes('pressure')) {
            let rest = measured.pressureRest;
            [['sip', -1, C.AT_CMD_SIP_THRESHOLD, C.AT_CMD_SIP_STRONG_THRESHOLD], ['puff', 1, C.AT_CMD_PUFF_THRESHOLD, C.AT_CMD_PUFF_STRONG_THRESHOLD]].forEach(([id, sign, normalCmd, strongCmd]) => {
                if (!measured[id]) return;
                let result = calibrationUtil.getPressureThresholds(sign, rest, measured[id], measured['strong' + id], ATDevice.getConfig(strongCmd, profile));
                values[normalCmd] = result.normal;
                values[strongCmd] = result.strong;
                if (result.warning) {
                    warnings.push(id === 'sip' ? 'Your sips were hardly stronger than the values without any effort. Detection could be unreliable. // Das Ansaugen war kaum stärker als die Werte im entspannten Zustand. Die Erkennung könnte unzuverlässig sein.'
                        : 'Your puffs were hardly stronger than the values without any effort. Detection could be unreliable. // Das Pusten war kaum stärker als die Werte im entspannten Zustand. Die Erkennung könnte unzuverlässig sein.');
                }
            });
        }
        if (parts.includes('stick') && measured.stickRest) {
            let result = calibrationUtil.getStickSettings(this.getStickPurpose(profile), measured.stickRest, measured.stickMove);
            values[C.AT_CMD_DEADZONE_X] = result.deadzoneX;
            values[C.AT_CMD_DEADZONE_Y] = result.deadzoneY;
            let ownScaling = ATDevice.getSources('stick').some(source => source.hw === 'FABI I2C Addon'); // see acceleratedMouseMove() in src/modes.cpp
            if (result.sensitivityX && !ownScaling) {
                values[C.AT_CMD_SENSITIVITY_X] = result.sensitivityX;
                values[C.AT_CMD_SENSITIVITY_Y] = result.sensitivityY;
            }
            if (result.acceleration && !ownScaling) {
                values[C.AT_CMD_MAX_SPEED] = result.maxSpeed;
                values[C.AT_CMD_ACCELERATION] = result.acceleration;
            }
            if (result.warning === 'weak') {
                warnings.push('Your movements of the stick were hardly stronger than the unintended ones. A different position of the device or another sensor gain setting could help. // Die Bewegungen des Sticks waren kaum stärker als die unbeabsichtigten. Eine andere Position des Geräts oder eine andere Sensor-Verstärkung könnte helfen.');
            } else if (result.warning === 'sequence') {
                warnings.push('Combinations like "Strong sip, then stick up" need stronger movements if the stick controls the mouse cursor. // Kombinationen wie "Starkes Ansaugen, dann Stick rauf" benötigen stärkere Bewegungen, wenn der Stick den Mauszeiger steuert.');
            }
        }
        if (parts.includes('press')) {
            if (measured.single) values[C.AT_CMD_THRESHOLD_LONGPRESS] = calibrationUtil.getLongPressTime(measured.single);
            if (measured.double) values[C.AT_CMD_THRESHOLD_MULTIPRESS] = calibrationUtil.getMultiPressTime(measured.double);
        }
        return {values: values, warnings: warnings};
    }

    /** sends settings to the device without storing them */
    tryOut(values) {
        Object.keys(values).forEach(cmd => {
            ATDevice.sendAtCmdForce(cmd, values[cmd]);
            this.tried[cmd] = values[cmd];
        });
    }

    revert() {
        let sameProfile = ATDevice.getCurrentProfile() === this.profile;
        Object.keys(this.tried).filter(cmd => sameProfile || C.AT_CMDS_GLOBAL.includes(cmd)).forEach(cmd => {
            let value = ATDevice.getConfig(cmd, this.profile);
            if (value !== '') ATDevice.sendAtCmdForce(cmd, value);
        });
        this.tried = {};
    }

    showResult() {
        ATDevice.stopLearnMode();
        let settings = this.getSettings(this.state.selected);
        this.tryUntil = performance.now() + TRY_TIME;
        this.setState({screen: SCREEN_RESULT, values: settings.values, warnings: settings.warnings, reverted: false, inputs: []});
    }

    updateResult(now) {
        let secondsLeft = Math.max(0, Math.ceil((this.tryUntil - now) / 1000));
        let inputs = ATDevice.getLiveData().inputs || [];
        if (!this.state.reverted && !this.state.saving && secondsLeft === 0) {
            this.revert();
            this.setState({reverted: true});
        }
        if (secondsLeft !== this.state.secondsLeft || inputs.join() !== (this.state.inputs || []).join()) {
            this.setState({secondsLeft: secondsLeft, inputs: inputs});
        }
    }

    tryAgain() {
        this.tryOut(this.state.values);
        this.tryUntil = performance.now() + TRY_TIME;
        this.setState({reverted: false});
    }

    async save() {
        this.setState({saving: true});
        let values = this.state.values;
        this.tried = {}; // must not be reverted any more
        for (let cmd of Object.keys(values)) {
            await ATDevice.setConfig(cmd, values[cmd], 0, this.profile);
        }
        await ATDevice.save(this.profile);
        if (this.state.allProfiles) {
            await ATDevice.setConfigOfOtherProfiles(profile => { // suitable values depend on how the stick is used there
                let profileValues = this.getSettings(this.state.selected, profile).values;
                return Object.fromEntries(Object.keys(profileValues).filter(cmd => !C.AT_CMDS_GLOBAL.includes(cmd)).map(cmd => [cmd, profileValues[cmd] + '']));
            }, this.profile, true);
        }
        this.props.closeHandler();
        window.dispatchEvent(new CustomEvent(C.EVENT_REFRESH_MAIN));
    }

    toggle(part) {
        this.setState(state => ({selected: this.parts.filter(p => state.selected.includes(p) !== (p === part))}));
    }

    renderStart() {
        let state = this.state;
        return html`
            <p>${L.translate('Show what is comfortable for you, and suitable settings are calculated. Meanwhile, the device performs no actions. Nothing is saved until you confirm it. // Zeigen Sie, was für Sie angenehm ist, und passende Einstellungen werden berechnet. Währenddessen führt das Gerät keine Aktionen aus. Gespeichert wird erst nach Ihrer Bestätigung.')}</p>
            <fieldset class="mb-4">
                <legend>${L.translate('What do you want to set up? // Was möchten Sie einrichten?')}</legend>
                ${this.parts.map(part => html`
                    <div>
                        <input type="checkbox" id="${'wizard-' + part}" checked="${state.selected.includes(part)}" onchange="${() => this.toggle(part)}"/>
                        <label for="${'wizard-' + part}" class="wizard-checkbox-label">${L.translate(PARTS[part].label)}</label>
                    </div>`)}
            </fieldset>
            ${this.renderFooter(html`
                <button class="button-magic" onclick="${() => this.start()}" disabled="${state.selected.length === 0}">
                    <${FaIcon} icon="fas magic"/>${L.translate('Start // Starten')}
                </button>`)}`;
    }

    renderMeasure() {
        let state = this.state;
        let step = this.step;
        let arrows = {up: '↑', left: '←', right: '→', down: '↓'};
        let percent = Math.round(Math.min(1, state.level || 0) * 100);
        return html`
            <div class="learn-panel setup-wizard-step">
                <div role="status" aria-live="polite">
                    <div>${L.translate('Step {?} of {?} // Schritt {?} von {?}', state.index + 1, this.steps.length)}</div>
                    <div class="learn-title">${L.translate(step.title)}</div>
                    <p>${L.translate(step.text)}</p>
                </div>
                ${step.type === 'move' ? html`
                    <div class="wizard-directions" aria-hidden="true">
                        ${Object.keys(arrows).map(d => {
                            let count = state.counts[d] || 0;
                            return html`<span class="${d + (count >= step.count ? ' done' : '') + (state.current === d ? ' active' : '')}">${arrows[d]}<small>${count >= step.count ? '✓' : `${count}/${step.count}`}</small></span>`;
                        })}
                    </div>` : html`
                    <div class="learn-progress ${step.type === 'rest' ? '' : 'wizard-level'}"><div style="width: ${percent}%"></div></div>`}
                ${step.type === 'effort' || step.type === 'press' ? html`
                    <div class="wizard-count" aria-hidden="true">
                        ${Array.from({length: step.count}, (_, i) => html`<span class="${i < state.done ? 'done' : (i === state.done && state.half ? 'half' : '')}">${i < state.done ? '✓' : i + 1}</span>`)}
                    </div>` : ''}
                <div class="wizard-hint" role="status" aria-live="polite">
                    ${state.finished ? html`<strong>${L.translate('Okay!')}</strong>` : L.translate(state.hint)}
                    ${state.skipIn !== null && !state.finished ? L.translate('No input detected, continuing in {?} seconds. // Keine Eingabe erkannt, weiter in {?} Sekunden.', state.skipIn) : ''}
                </div>
            </div>
            ${this.renderFooter(html`
                <button onclick="${() => this.skip()}" disabled="${step.type === 'rest' || state.finished}">
                    <${FaIcon} icon="fas forward"/>${L.translate('Skip this step // Schritt überspringen')}
                </button>`)}`;
    }

    renderResult() {
        let state = this.state;
        let labels = RESULT_LABELS();
        let cmds = Object.keys(state.values);
        let profileSettings = cmds.filter(cmd => !C.AT_CMDS_GLOBAL.includes(cmd));
        if (cmds.length === 0) {
            return html`
                <p>${L.translate('No input was detected, so the settings are not changed. // Es wurden keine Eingaben erkannt, daher bleiben die Einstellungen unverändert.')}</p>
                ${this.renderFooter(html`<button class="button-primary" onclick="${() => this.start()}">${L.translate('Measure again // Nochmals messen')}</button>`)}`;
        }
        return html`
            <div class="wizard-columns"><div>
            <h2>${L.translate('Suitable settings // Passende Einstellungen')}</h2>
            ${!state.selected.includes('stick') || !this.measured.stickRest ? '' : html`
                <p>${L.translate('The settings of the stick are suitable for its current use: // Die Einstellungen des Sticks passen zu seiner derzeitigen Verwendung:')} <strong>${L.translate(ATDevice.getStickMode(this.profile).label)}</strong></p>`}
            <table class="wizard-result">
                <thead><tr><th>${L.translate('Setting // Einstellung')}</th><th>${L.translate('before // bisher')}</th><th>${L.translate('new // neu')}</th></tr></thead>
                <tbody>${cmds.map(cmd => html`<tr><td>${L.translate(labels[cmd])}</td><td>${ATDevice.getConfig(cmd, this.profile)}</td><td><strong>${state.values[cmd]}</strong></td></tr>`)}</tbody>
            </table>
            ${state.warnings.map(warning => html`<div class="hint"><${FaIcon} icon="fas exclamation-triangle"/>${L.translate(warning)}</div>`)}
            </div><div>
            <h2>${L.translate('Try it // Ausprobieren')}</h2>
            ${state.reverted ? html`
                <p role="alert">
                    ${L.translate('The former settings are active again, because the new ones were not saved. // Die bisherigen Einstellungen sind wieder aktiv, da die neuen nicht gespeichert wurden.')}
                    ${' '}<a href="javascript:;" onclick="${() => this.tryAgain()}">${L.translate('Try the new settings again // Neue Einstellungen nochmals ausprobieren')}</a>
                </p>` : html`
                <p>${L.translate('The new settings are already active and the device performs its actions as usual. If you don\'t save, the former settings are restored in {?} seconds. // Die neuen Einstellungen sind bereits aktiv und das Gerät führt seine Aktionen wie gewohnt aus. Ohne Speichern werden die bisherigen Einstellungen in {?} Sekunden wiederhergestellt.', state.secondsLeft)}</p>`}
            <div class="mb-3" aria-hidden="true">
                ${ATDevice.getInputs().map(input => html`<span class="input-chip ${(state.inputs || []).includes(input.id) ? 'input-active' : ''}">${L.translate(input.label)}</span>`)}
            </div>
            ${profileSettings.length > 0 && ATDevice.getProfiles().length > 1 ? html`
                <div class="mb-3">
                    <input type="checkbox" id="wizard-all-profiles" checked="${state.allProfiles}" onchange="${() => this.setState({allProfiles: !state.allProfiles})}"/>
                    <label for="wizard-all-profiles" class="wizard-checkbox-label">${L.translate('Also use for all other profiles // Auch für alle anderen Profile verwenden')}</label>
                </div>` : ''}
            </div></div>
            ${this.renderFooter(html`
                <${ActionButton} onclick="${() => this.save()}" label="Save // Speichern" progressLabel="Saving... // Speichern..." faIcon="fas save"/>`, html`
                <button onclick="${() => this.start()}" disabled="${state.saving}"><${FaIcon} icon="fas redo"/>${L.translate('Measure again // Nochmals messen')}</button>`)}`;
    }

    renderFooter(mainButton, secondButton) {
        return html`
            <div class="row wizard-footer">
                <div class="col-12 col-md">
                    <button onclick="${() => this.props.closeHandler()}" disabled="${this.state.saving}"><${FaIcon} icon="fas times"/>${L.translate('Cancel // Abbrechen')}</button>
                </div>
                ${secondButton ? html`<div class="col-12 col-md">${secondButton}</div>` : ''}
                <div class="col-12 col-md">${mainButton}</div>
            </div>`;
    }

    render() {
        let screen = this.state.screen;
        return html`
            <div class="modal-mask setup-wizard">
                <div class="modal-wrapper">
                    <div class="modal-container" role="dialog" aria-modal="true" aria-labelledby="wizardHeader">
                        <div class="modal-header">
                            <h1 id="wizardHeader">${L.translate('Setup wizard // Einrichtungs-Assistent')}</h1>
                            <a class="close-button" href="javascript:void(0);" title="${L.translate('Close // Schließen')}" onclick="${() => this.props.closeHandler()}">X</a>
                        </div>
                        <div class="modal-body container-fluid p-0">
                            ${screen === SCREEN_START ? this.renderStart() : screen === SCREEN_MEASURE ? this.renderMeasure() : this.renderResult()}
                        </div>
                    </div>
                </div>
            </div>`;
    }
}

/** Button which opens the wizard. props.parts: see SetupWizard */
class SetupWizardButton extends Component {

    constructor() {
        super();
        this.state = {open: false};
    }

    render(props) {
        let testMode = ATDevice.isProfileTestMode(); // settings are not sent to the device
        return html`
            <button class="button-magic wizard-button" onclick="${() => this.setState({open: true})}" disabled="${testMode}"
                    title="${testMode ? L.translate('Deactivated in profile test mode // Deaktiviert im Profil-Testmodus') : ''}">
                <${FaIcon} icon="fas magic"/>${L.translate('Setup wizard: find suitable settings // Assistent: passende Einstellungen finden')}
            </button>
            ${this.state.open ? html`<${SetupWizard} parts="${props.parts}" closeHandler="${() => this.setState({open: false})}"/>` : ''}`;
    }
}

export { SetupWizard, SetupWizardButton };
