import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { triggerUtil } from "../../util/triggerUtil.js";
import { MouseAndKeyboardVisualization } from "../components/MouseAndKeyboardVisualization.js";

const html = htm.bind(h);
const MAX_EVENTS = 8;

/** shows live values of all sensors of the device and the last performed actions */
class TabVisualization extends Component {
    constructor(props) {
        super(props);

        TabVisualization.instance = this;
        this.state = {
            liveData: {},
            events: []
        };
        this.onEvent = (event) => {
            if (!event.tr) return;
            let conditions = event.tr;
            this.setState({
                events: [{
                    time: new Date().toLocaleTimeString(),
                    conditions: conditions,
                    action: ATDevice.getTriggerAction(conditions)
                }].concat(this.state.events).slice(0, MAX_EVENTS)
            });
        };
        ATDevice.addEventListener(this.onEvent);
    }

    componentWillUnmount() { // When changing the visualisation tab (GUI) it resets.
        ATDevice.removeEventListener(this.onEvent);
        TabVisualization.instance = null;
    }

    render() {
        let data = this.state.liveData;
        let active = data.inputs || [];
        let values = data.values || {};
        return html`
            <h2 id="tabVisHeader">${L.translate('Visualization of current state // Visualisierung des aktuellen Status')}</h2>
            <div class="row" aria-hidden="true">
                ${ATDevice.getSources().map(source => html`
                    <div class="col-12 col-md-6 col-xl-4 mb-4">
                        <h3>${L.translate(source.label)}</h3>
                        <div>${source.inputs.map(input => html`
                            <span class="input-chip ${active.includes(input.id) ? 'input-active' : ''}">${L.translate(input.label)}</span>`)}
                        </div>
                        ${source.channels.map((channel, i) => html`
                            <div>${L.translate(channel.label)}: <strong>${(values[source.id] || [])[i]}</strong></div>`)}
                    </div>`)}
            </div>
            <h3 class="mt-4">${L.translate('Last performed actions // Zuletzt ausgeführte Aktionen')}</h3>
            <div aria-live="polite">
                ${this.state.events.length === 0 ? html`<span>${L.translate('(no action since opening this page) // (keine Aktion seit dem Öffnen dieser Seite)')}</span>` : ''}
                ${this.state.events.map(event => html`
                    <div>
                        ${event.time}: <strong>${triggerUtil.describe(triggerUtil.parse(event.conditions) || [], ATDevice.getInputLabel, L.translate)}</strong>
                        ${' \u2192 '}${L.getReadableATCMD(event.action)} ${(event.action || '').substring(C.LENGTH_AT_CMD_PREFIX)}
                    </div>`)}
            </div>
            <h3 class="mt-5">${L.translate('Currently pressed buttons of mouse and keyboard // Aktuell gedrückte Tasten von Maus und Tastatur')}</h3>
            <div>
                <${MouseAndKeyboardVisualization}/>
            </div>
            `;
    }
}

TabVisualization.valueHandler = function (data) {
    if (TabVisualization.instance) {
        TabVisualization.instance.setState({
            liveData: data
        });
    }
};

export { TabVisualization };
