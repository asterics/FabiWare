import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { Slider } from "../components/Slider.js";
import { ATDevice } from "../../communication/ATDevice.js";
import { ActionButton } from "../components/ActionButton.js";
import { SetupWizardButton } from "../modals/SetupWizard.js";

const html = htm.bind(h);

/** Times for the detection of triggers, valid for all profiles */
class TabTimings extends Component {
    constructor() {
        super();

        TabTimings.instance = this;
        this.sliders = [{
            constant: C.AT_CMD_THRESHOLD_LONGPRESS,
            label: 'Long press [ms]: // Langes Drücken [ms]:',
            help: 'Minimum duration of a press for being detected as "long". // So lange muss mindestens gedrückt werden, damit "lang" erkannt wird.',
            min: 300, max: 5000, step: 100
        }, {
            constant: C.AT_CMD_THRESHOLD_MULTIPRESS,
            label: 'Multiple presses [ms]: // Mehrfaches Drücken [ms]:',
            help: 'Maximum pause between the presses of a double or triple press. Higher values make it easier, but actions for single presses of the same button become slower. // Maximale Pause zwischen zweimaligem oder dreimaligem Drücken. Höhere Werte erleichtern die Eingabe, aber Aktionen für einmaliges Drücken derselben Taste werden langsamer.',
            min: 100, max: 2000, step: 50
        }, {
            constant: C.AT_CMD_THRESHOLD_SEQUENCE,
            label: 'Combinations [ms]: // Kombinationen [ms]:',
            help: 'Time to continue a combination, e.g. "Strong sip, then stick up". // Zeit zum Fortsetzen einer Kombination, z.B. "Starkes Ansaugen, dann Stick rauf".',
            min: 200, max: 5000, step: 50
        }];
        this.state = {};
        this.updateState();
    }

    componentWillUnmount() {
        TabTimings.instance = null;
    }

    updateState() {
        let state = {};
        [C.AT_CMD_THRESHOLD_AUTODWELL].concat(this.sliders.map(slider => slider.constant)).forEach(atCmd => {
            state[atCmd] = ATDevice.getConfig(atCmd) || C.DEFAULT_TIMES[atCmd] || 0;
        });
        this.setState(state);
    }

    valueChanged(value, constants) {
        let state = {};
        constants.forEach(constant => {
            state[constant] = value;
            ATDevice.setConfig(constant, value);
        });
        this.setState(state);
    }

    resetSlidersTiming() {
        this.sliders.forEach(slider => this.valueChanged(C.DEFAULT_TIMES[slider.constant], [slider.constant]));
        this.valueChanged(0, [C.AT_CMD_THRESHOLD_AUTODWELL]);
    }

    render() {
        let state = this.state;
        return html`
            <h2>${L.translate('Timings // Zeiteinstellungen')}</h2>
            <p>${L.translate('These settings are valid for all profiles. // Diese Einstellungen gelten für alle Profile.')}</p>
            <${SetupWizardButton} parts="${['press']}"/>
            ${this.sliders.map(slider => html`
                <div class="mb-5">
                    <${Slider} label="${slider.label}" value="${state[slider.constant]}" min="${slider.min}" max="${slider.max}" step="${slider.step}"
                        oninput="${(value, constants) => this.valueChanged(value, constants)}" updateConstants="${[slider.constant]}"/>
                    <small>${L.translate(slider.help)}</small>
                </div>`)}
            <div class="mb-5">
                <${Slider} label="Automatic click after mouse movement [ms], 0 = off: // Automatischer Klick nach Mausbewegung [ms], 0 = aus:"
                    value="${state[C.AT_CMD_THRESHOLD_AUTODWELL]}" min="0" max="5000" step="100"
                    oninput="${(value, constants) => this.valueChanged(value, constants)}" updateConstants="${[C.AT_CMD_THRESHOLD_AUTODWELL]}"/>
            </div>
            <div class="row">
                <div class="col col-lg-6">
                    <${ActionButton} onclick="${() => this.resetSlidersTiming()}" label="Reset to default values // Auf Standardwerte zurücksetzen" faIcon="fas undo"/>
                </div>
            </div>
         `;
    }
}

TabTimings.profileChangeHandler = function () {
    if (TabTimings.instance) {
        TabTimings.instance.updateState();
    }
};

export { TabTimings };
