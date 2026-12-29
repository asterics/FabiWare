import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { Slider } from "../components/Slider.js";
import { ActionButton } from "../components/ActionButton.js";
import { ATDevice } from "../../communication/ATDevice.js";

const html = htm.bind(h);

/**
 * Generic view for sensors which don't have a specific tab: it is created only from the information of the device (AT ID).
 * So new sensors can be used without changing this GUI.
 */
class TabSensor extends Component {
    constructor() {
        super();
        TabSensor.instance = this;
        this.state = { liveData: {} };
    }

    componentWillUnmount() {
        TabSensor.instance = null;
    }

    valueChanged(value, constants) {
        constants.forEach(constant => ATDevice.setConfig(constant, value));
        this.setState({});
    }

    render(props) {
        let source = props.source;
        let values = (this.state.liveData.values || {})[source.id] || [];
        let active = this.state.liveData.inputs || [];
        return html`
            <h2 class="sr-only">${L.translate(source.label)} (Profile "${ATDevice.getCurrentProfile()}")</h2>
            <p>${L.translate('Sensor: // Sensor:')} ${source.hw}</p>
            ${source.channels.map((channel, i) => {
                let value = values[i] || 0;
                let percent = L.limitValue((value - channel.min) / (channel.max - channel.min) * 100, 0, 100);
                return html`
                    <div class="mb-4">
                        <span>${L.translate(channel.label)}: <strong>${value}</strong></span>
                        <div class="relative" style="height: 2em; border: thin solid">
                            <div style="width: ${percent}%; height: 100%; background-color: #9be7ff"></div>
                        </div>
                    </div>`;
            })}
            ${source.inputs.length === 0 ? '' : html`
                <div class="mb-4">
                    ${source.inputs.map(input => html`<span class="input-chip ${active.includes(input.id) ? 'input-active' : ''}">${L.translate(input.label)}</span>`)}
                </div>`}
            ${source.params.map(param => html`
                <div class="mb-3">
                    <${Slider} label="${param.label}" value="${ATDevice.getConfig('AT ' + param.cmd)}" min="${param.min}" max="${param.max}"
                        oninput="${(value, constants) => this.valueChanged(value, constants)}" updateConstants="${['AT ' + param.cmd]}"/>
                </div>`)}
            ${source.params.length === 0 ? '' : html`
                <${ActionButton} onclick="${() => ATDevice.copyConfigToAllProfiles(source.params.map(param => 'AT ' + param.cmd))}"
                    label="Copy config to all profiles // Konfiguration auf alle Profile anwenden"
                    progressLabel="Applying to all profiles... // Anwenden auf alle Profile..." faIcon="far clone"/>`}
        `;
    }
}

TabSensor.valueHandler = function (data) {
    if (TabSensor.instance) {
        TabSensor.instance.setState({ liveData: data });
    }
};

TabSensor.profileChangeHandler = function () {
    if (TabSensor.instance) {
        TabSensor.instance.setState({});
    }
};

export { TabSensor };
