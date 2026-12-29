import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { FaIcon } from "./FaIcon.js";
import { HelpButton } from "./HelpButton.js";
const html = htm.bind(h);

/**
 * props.label: if there is none, a label for props.id has to be defined elsewhere
 * props.help: (optional) explanation, see HelpButton
 * props.toggle: (optional) {active, label, icons, onclick} button for an additional option
 */
class Slider extends Component {
    render(props) {
        props.label = props.label || '';
        props.lang = props.lang || '';
        props.oninput = props.oninput || (() => { });
        props.value = props.value !== undefined ? props.value : null;
        props.min = props.min !== undefined ? props.min : 0;
        props.max = props.max !== undefined ? props.max : 255;
        props.step = props.step !== undefined ? props.step : '';
        props.updateConstants = props.updateConstants || [];
        props.viewFactor = props.viewFactor || 1;
        let id = props.id || props.updateConstants[0];

        return html`
            ${!props.label ? '' : html`<div class="d-flex justify-content-between">
                <span>
                    <label for="${id}" lang="${props.lang}" dangerouslySetInnerHTML="${{ __html: L.translate(props.label) }}"></label>
                    ${props.help ? html`<${HelpButton} text="${props.help}" topic="${props.label}"/>` : ''}
                </span>
                ${!props.toggle ? '' : html`
                    <button class="slider-toggle ${props.toggle.active ? 'selected' : ''}" aria-pressed="${!!props.toggle.active}" aria-label="${L.translate(props.toggle.label)}" title="${L.translate(props.toggle.label)}" onclick="${() => props.toggle.onclick()}">
                        ${props.toggle.icons.map(icon => html`<${FaIcon} icon="${icon}"/>`)}
                    </button>`}
            </div>`}
            <div class="row">
                <span aria-hidden="true" class="col-sm-1">${props.value * props.viewFactor}</span>
                <input type="range" value="${props.value}" oninput="${(event) => props.oninput(event.target.value, props.updateConstants)}"
                       id="${id}" min="${props.min}" max="${props.max}" step="${props.step}" class="col-sm-11"/>
            </div>
            ${Slider.style}`;
    }
}

Slider.style = html`<style>

</style>`

export { Slider };