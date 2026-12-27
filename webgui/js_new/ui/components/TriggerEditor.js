import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { triggerUtil } from "../../util/triggerUtil.js";
import { FaIcon } from "./FaIcon.js";

const html = htm.bind(h);

const GESTURES = [
    {value: 'press,1', label: 'press // drücken'},
    {value: 'press,2', label: 'press twice // zweimal drücken'},
    {value: 'press,3', label: 'press 3 times // 3 mal drücken'},
    {value: 'press,4', label: 'press 4 times // 4 mal drücken'},
    {value: 'press,5', label: 'press 5 times // 5 mal drücken'},
    {value: 'long', label: 'press long // lang drücken'},
    {value: 'release', label: 'release // loslassen'}
];

/**
 * Editor for the conditions of a trigger
 * props.steps: array of steps, see triggerUtil.js
 * props.onchange: function called with the changed steps
 */
class TriggerEditor extends Component {

    changeStep(index, values) {
        this.props.onchange(this.props.steps.map((step, i) => i === index ? Object.assign({}, step, values) : step));
    }

    setGesture(index, value) {
        let [gesture, count] = value.split(',');
        this.changeStep(index, {gesture: gesture, count: parseInt(count) || 1, ms: 0});
    }

    addStep() {
        let lastStep = this.props.steps[this.props.steps.length - 1];
        let input = lastStep ? lastStep.input : ATDevice.getInputs()[0].id;
        this.props.onchange(this.props.steps.concat([{gesture: 'press', input: input, count: 1, ms: 0}]));
    }

    render(props) {
        let info = ATDevice.getDeviceInfo().trigger || {};
        let gestures = GESTURES.filter(g => !info.gestures || info.gestures.includes(g.value.split(',')[0]));
        let sources = ATDevice.getSources().filter(source => source.inputs.length > 0);
        let available = ATDevice.getInputs().map(input => input.id);
        return html`<div class="trigger-editor">
            ${props.steps.map((step, index) => html`
                <div class="trigger-step">
                    <span class="trigger-step-label">${index === 0 ? '' : L.translate('then // dann')}</span>
                    <select aria-label="${L.translate('Input // Eingabe')} ${index + 1}" value="${step.input}" onchange="${(event) => this.changeStep(index, {input: event.target.value})}">
                        ${available.includes(step.input) ? '' : html`<option value="${step.input}">${ATDevice.getInputLabel(step.input)} ${L.translate('(not connected) // (nicht verbunden)')}</option>`}
                        ${sources.map(source => html`
                            <optgroup label="${L.translate(source.label)}">
                                ${source.inputs.map(input => html`<option value="${input.id}">${L.translate(input.label)}</option>`)}
                            </optgroup>`)}
                    </select>
                    <select aria-label="${L.translate('Kind of input // Art der Eingabe')} ${index + 1}" value="${step.gesture === 'press' ? 'press,' + step.count : step.gesture}"
                            onchange="${(event) => this.setGesture(index, event.target.value)}">
                        ${gestures.map(gesture => html`<option value="${gesture.value}">${L.translate(gesture.label)}</option>`)}
                    </select>
                    ${step.gesture !== 'long' ? '' : html`
                        <input type="number" min="100" max="${triggerUtil.MAX_MS}" step="100" style="width: 8em" value="${step.ms || ''}"
                            aria-label="${L.translate('Duration in milliseconds // Dauer in Millisekunden')}"
                            placeholder="${ATDevice.getConfig(C.AT_CMD_THRESHOLD_LONGPRESS)} ms"
                            oninput="${(event) => this.changeStep(index, {ms: L.limitValue(parseInt(event.target.value) || 0, 0, triggerUtil.MAX_MS)})}"/>`}
                    ${props.steps.length < 2 ? '' : html`
                        <button class="small-button" title="${L.translate('Remove this step // Diesen Schritt entfernen')}" onclick="${() => props.onchange(props.steps.filter((s, i) => i !== index))}">
                            <${FaIcon} icon="fas times"/>
                        </button>`}
                </div>`)}
            ${props.steps.length >= (info.maxSteps || triggerUtil.MAX_STEPS) ? '' : html`
                <button class="small-button" onclick="${() => this.addStep()}">
                    <${FaIcon} icon="fas plus"/>${props.steps.length === 0
                        ? L.translate('Select input // Eingabe auswählen')
                        : L.translate('Then another input (combination) // Danach weitere Eingabe (Kombination)')}
                </button>`}
        </div>`;
    }
}

export { TriggerEditor };
