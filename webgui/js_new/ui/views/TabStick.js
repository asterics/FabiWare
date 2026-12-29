import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { PositionVisualization } from "../components/PositionVisualization.js";
import { preactUtil } from "../../util/preactUtil.js";
import { Slider } from "../components/Slider.js";
import { ATDevice } from "../../communication/ATDevice.js";
import { ActionButton } from "../components/ActionButton.js";
import { SetupWizardButton } from "../modals/SetupWizard.js";
import { FaIcon } from "../components/FaIcon.js";
import { localStorageService } from "../../localStorageService.js";


const html = htm.bind(h);

const KEY_TAB_STICK_SHOW_ADVANCED = 'KEY_TAB_STICK_SHOW_ADVANCED';
const KEY_TAB_STICK_SHOW_BARS = 'KEY_TAB_STICK_SHOW_BARS';

class TabStick extends Component {

    constructor() {
        super();

        TabStick.instance = this;
        this.state = {};
        this.atCmds = [C.AT_CMD_SENSITIVITY_X, C.AT_CMD_SENSITIVITY_Y, C.AT_CMD_DEADZONE_X, C.AT_CMD_DEADZONE_Y, C.AT_CMD_MAX_SPEED, C.AT_CMD_ACCELERATION];
        this.initValues();
    }

    componentWillUnmount() {
        TabStick.instance = null;
    }

    initValues() {
        this.setState({
            splitSensitivity: ATDevice.getConfig(C.AT_CMD_SENSITIVITY_X) !== ATDevice.getConfig(C.AT_CMD_SENSITIVITY_Y), // splitSensitivity: is the key and the rest is the value.
            splitDeadzone: ATDevice.getConfig(C.AT_CMD_DEADZONE_X) !== ATDevice.getConfig(C.AT_CMD_DEADZONE_Y),
            showAdvanced: localStorageService.hasKey(KEY_TAB_STICK_SHOW_ADVANCED) ? localStorageService.get(KEY_TAB_STICK_SHOW_ADVANCED) : false,
            showAnalogBars: localStorageService.hasKey(KEY_TAB_STICK_SHOW_BARS) ? localStorageService.get(KEY_TAB_STICK_SHOW_BARS) : false
        });
        let additionalState = {};
        this.atCmds.forEach(atCmd => {
            additionalState[atCmd] = ATDevice.getConfig(atCmd);
        });
        this.setState(additionalState);
        ATDevice.resetMinMaxLiveValues();
    }

    valueChanged(value, constants) {
        let state = {};
        constants.forEach(constant => {
            state[constant] = value;
            ATDevice.setConfig(constant, value);
        });
        this.setState(state);
    }

    getPresetValues(preset) {
        return {
            [C.AT_CMD_SENSITIVITY_X]: preset.sensitivity, [C.AT_CMD_SENSITIVITY_Y]: preset.sensitivity,
            [C.AT_CMD_MAX_SPEED]: preset.maxSpeed, [C.AT_CMD_ACCELERATION]: preset.acceleration
        };
    }

    applyPreset(preset) {
        let values = this.getPresetValues(preset);
        Object.keys(values).forEach(atCmd => this.valueChanged(values[atCmd], [atCmd]));
        this.setState({splitSensitivity: false});
    }

    /** the directions are different now, so former maximum values are not valid any more */
    changeMounting(changeFn) {
        changeFn();
        if (PositionVisualization.instance) PositionVisualization.instance.reset();
        this.setState({});
    }

    toggleState(toggleName, updateConstants) {
        preactUtil.toggleState(this, toggleName);
        this.valueChanged(this.state[updateConstants[0]], updateConstants);
    }

    toggleShowBars() {
        localStorageService.save(KEY_TAB_STICK_SHOW_BARS, !this.state.showAnalogBars);
        this.setState({
            showAnalogBars: !this.state.showAnalogBars
        });
    }

    toggleShowAdvanced() {
        localStorageService.save(KEY_TAB_STICK_SHOW_ADVANCED, !this.state.showAdvanced);
        this.setState({showAdvanced: !this.state.showAdvanced});
    }

    /**
     * One slider for both axes, or two sliders if the user wants to have different values
     * @param splitName name of the state which tells if there are separate values
     * @param labels {both, x, y}
     */
    renderAxisSliders(splitName, atCmdX, atCmdY, labels, max) {
        let state = this.state;
        let isSplit = state[splitName];
        let toggle = {
            active: isSplit, icons: ['fas arrows-alt-h', 'fas arrows-alt-v'], label: 'Separate values for horizontal and vertical // Getrennte Werte für horizontal und vertikal',
            onclick: () => this.toggleState(splitName, isSplit ? [atCmdX, atCmdY] : [])
        };
        let slider = (label, atCmd, atCmds, toggle) => html`
            <${Slider} label="${label}" oninput="${(value, constants) => this.valueChanged(value, constants)}" value="${state[atCmd]}" min="0" max="${max}" updateConstants="${atCmds}" toggle="${toggle}"/>`;
        if (!isSplit) return slider(labels.both, atCmdX, [atCmdX, atCmdY], toggle);
        return html`
            ${slider(labels.x, atCmdX, [atCmdX], toggle)}
            ${slider(labels.y, atCmdY, [atCmdY])}`;
    }

    render() {
        let state = this.state;
        let mode = ATDevice.getConfig(C.AT_CMD_STICK_MODE);
        let usedForActions = mode === C.STICK_MODE_ALT.value;

        return html`
            <h2 class="sr-only">${L.translate('Stick configuration (profile "{?}") // Stick-Konfiguration (Profil "{?}")', ATDevice.getCurrentProfile())}</h2>
            <span id="posLiveA11yLabel" class="sr-only">${L.translate('Current stick position // Aktuelle Position des Sticks')}</span>
            <span id="posLiveA11y" aria-describedby="posLiveA11yLabel" class="onlyscreenreader" role="status" aria-live="off" accesskey="q" tabindex="-1"></span>

            <div class="row mb-3">
                <div class="col-12 col-md-6">
                    <div class="mb-3">
                        <label for="selectStickMode">${L.translate('Use stick for: // Verwende Stick für:')}</label>
                        <select id="selectStickMode" class="col-12" value="${mode}" onchange="${(event) => { ATDevice.setStickMode(event.target.value); this.setState({}); /* available settings depend on the mode */ }}">
                            ${C.STICK_MODES.map(stickMode => html`<option value="${stickMode.value}">${L.translate(stickMode.label)}</option>`)}
                        </select>
                    </div>
                    <div class="mb-3 py-3">
                        ${this.renderAxisSliders('splitDeadzone', C.AT_CMD_DEADZONE_X, C.AT_CMD_DEADZONE_Y, {
                            both: '<span lang="en">Deadzone:</span>',
                            x: 'Horizontal Deadzone: // <span lang="en">Deadzone</span> horizontal:',
                            y: 'Vertical Deadzone: // <span lang="en">Deadzone</span> vertikal:'
                        }, C.MAX_DEADZONE)}
                    </div>
                    <fieldset class="mb-3">
                        <legend>${L.translate('Mounting position: // Montageposition:')}</legend>
                        <div class="button-row">
                            <button onclick="${() => this.changeMounting(ATDevice.rotate)}">
                                <${FaIcon} icon="fas redo"/>${L.translate('Rotate right // Nach rechts drehen')}
                            </button>
                            ${!ATDevice.canFlipStick() ? '' : [[C.AT_CMD_FLIP_X, 'fas arrows-alt-h', 'Flip X // X spiegeln', 'Swap left and right // Links und rechts vertauschen'],
                                [C.AT_CMD_FLIP_Y, 'fas arrows-alt-v', 'Flip Y // Y spiegeln', 'Swap up and down // Oben und unten vertauschen']].map(([atCmd, icon, label, title]) => html`
                                <button class="${ATDevice.getConfig(atCmd) === 1 ? 'selected' : ''}" aria-pressed="${ATDevice.getConfig(atCmd) === 1}" title="${L.translate(title)}" onclick="${() => this.changeMounting(() => ATDevice.toggleFlip(atCmd))}">
                                    <${FaIcon} icon="${icon}"/>${L.translate(label)}
                                </button>`)}
                        </div>
                    </fieldset>
                    ${usedForActions ? '' : html`
                        <fieldset class="mb-3">
                            <legend>${L.translate('Speed presets: // Geschwindigkeits-Voreinstellungen:')}</legend>
                            <div class="button-row">
                                ${C.STICK_SPEED_PRESETS.map(preset => {
                                    let values = this.getPresetValues(preset);
                                    let isSelected = Object.keys(values).every(atCmd => parseInt(state[atCmd]) === values[atCmd]);
                                    return html`<button class="${isSelected ? 'selected' : ''}" aria-pressed="${isSelected}" onclick="${() => this.applyPreset(preset)}">${L.translate(preset.label)}</button>`;
                                })}
                            </div>
                        </fieldset>`}
                </div>
                <div class="col-12 col-md-6 mt-3 mt-md-0">
                    <div class="wizard-above-display"><${SetupWizardButton} parts="${['stick']}"/></div>
                    <${PositionVisualization} showAnalogBars="${state.showAnalogBars}"/>
                </div>
            </div>
            ${usedForActions ? '' : html`
                <div class="my-4 d-flex justify-content-end">
                    <a href="javascript:;" aria-expanded="${state.showAdvanced}" onclick="${() => this.toggleShowAdvanced()}">
                        <${FaIcon} icon="${state.showAdvanced ? 'far eye-slash' : 'far eye'}"/>${state.showAdvanced ? L.translate('Hide more settings // Weitere Einstellungen ausblenden') : L.translate('Show more settings // Weitere Einstellungen anzeigen')}
                    </a>
                </div>`}
            ${usedForActions || !state.showAdvanced ? '' : html`
                <div>
                    ${this.renderAxisSliders('splitSensitivity', C.AT_CMD_SENSITIVITY_X, C.AT_CMD_SENSITIVITY_Y, {
                        both: 'Sensitivity: // Sensitivität:', x: 'Horizontal Sensitivity: // Sensitivität horizontal:', y: 'Vertical Sensitivity: // Sensitivität vertikal:'
                    }, 255)}
                    <div class="mt-4">
                        <${Slider} label="Maximum speed: // Maximale Geschwindigkeit:" oninput="${(value, constants) => this.valueChanged(value, constants)}" value="${state[C.AT_CMD_MAX_SPEED]}"
                            min="0" max="100" updateConstants="${[C.AT_CMD_MAX_SPEED]}"/>
                    </div>
                    <div class="mt-4">
                        <${Slider} label="Acceleration: // Beschleunigung:" oninput="${(value, constants) => this.valueChanged(value, constants)}" value="${state[C.AT_CMD_ACCELERATION]}"
                            min="0" max="100" updateConstants="${[C.AT_CMD_ACCELERATION]}"/>
                    </div>
                </div>`}
            <div class="button-row copy-buttons">
                ${html`<${ActionButton} onclick="${() => ATDevice.copyConfigToAllProfiles(this.atCmds)}"
                                        label="Copy speed and deadzone to all profiles // Geschwindigkeit und Deadzone auf alle Profile anwenden"
                                        progressLabel="Applying to all profiles... // Anwenden auf alle Profile..." faIcon="far clone"/>`}
                ${html`<${ActionButton} onclick="${() => ATDevice.copyConfigToAllProfiles([C.AT_CMD_STICK_MODE])}"
                                        label="Copy stick usage to all profiles // Stick-Verwendung auf alle Profile anwenden"
                                        progressLabel="Applying to all profiles... // Anwenden auf alle Profile..." faIcon="far clone"/>`}
                ${html`<${ActionButton} onclick="${() => ATDevice.copyConfigToAllProfiles([C.AT_CMD_ORIENTATION_ANGLE, C.AT_CMD_FLIP_X, C.AT_CMD_FLIP_Y])}"
                                        label="Copy mounting position to all profiles // Montageposition auf alle Profile anwenden"
                                        progressLabel="Applying to all profiles... // Anwenden auf alle Profile..." faIcon="far clone"/>`}
            </div>
            `;
    }

}

TabStick.valueHandler = function (data) {
    if (PositionVisualization.instance) {
        PositionVisualization.instance.updateData(data);
    }
};

TabStick.profileChangeHandler = function (data) {
    if (TabStick.instance) {
        TabStick.instance.initValues();
    }
};

export { TabStick };