import { h } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { HelpButton } from "./HelpButton.js";
import { L } from "../../lquery.js";

const html = htm.bind(h);

/**
 * One line: name of the setting on the left, the element for changing it on the right
 * @param id of the element which changes the setting, empty if it is only shown
 * @param help (optional) see HelpButton
 */
function renderSettingsRow(id, label, content, help) {
    return html`
        <div class="settings-row">
            <div>
                ${id ? html`<label for="${id}">${L.translate(label)}</label>` : html`<span>${L.translate(label)}</span>`}
                ${help ? html`<${HelpButton} text="${help}" topic="${label}"/>` : ''}
            </div>
            <div>${content}</div>
        </div>`;
}

export { renderSettingsRow };
