import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ActionEditModal } from "../modals/ActionEditModal.js";
import { RadioFieldset } from "../components/RadioFieldset.js";
import { FaIcon } from "../components/FaIcon.js";
import { ATDevice } from "../../communication/ATDevice.js";
import { localStorageService } from "../../localStorageService.js";
import { triggerUtil } from "../../util/triggerUtil.js";

const html = htm.bind(h);

const KEY_TAB_ACTIONS_VIEW_MODE = 'KEY_TAB_ACTIONS_VIEW_MODE';
const VIEW_MODE_SINGLE_PROFILE = 'VIEW_MODE_SINGLE_PROFILE';
const VIEW_MODE_ALL_PROFILES = 'VIEW_MODE_ALL_PROFILES';
const HIGHLIGHT_TIME = 800; // ms

const DELAY_TEXTS = {
    sequence: 'Performed after a short delay, because a longer combination starts the same way. // Wird mit kurzer Verzögerung ausgeführt, weil eine längere Kombination gleich beginnt.',
    multi: 'Performed after a short delay, because this input can also be pressed several times. // Wird mit kurzer Verzögerung ausgeführt, weil diese Eingabe auch mehrmals gedrückt werden kann.',
    long: 'Performed when released, because there is also an action for a long press. // Wird beim Loslassen ausgeführt, weil es auch eine Aktion für langes Drücken gibt.'
};

/** List of all actions of a profile: "when ..." -> "do ..." */
class TabActions extends Component {

    constructor() {
        super();

        TabActions.instance = this;
        this.state = {
            viewMode: localStorageService.get(KEY_TAB_ACTIONS_VIEW_MODE) === VIEW_MODE_ALL_PROFILES ? VIEW_MODE_ALL_PROFILES : VIEW_MODE_SINGLE_PROFILE,
            modal: null, // properties for ActionEditModal
            highlighted: null
        };
        this.onEvent = (event) => {
            if (!event.tr) return;
            this.setState({ highlighted: event.tr });
            clearTimeout(this.highlightTimeout);
            this.highlightTimeout = setTimeout(() => this.setState({ highlighted: null }), HIGHLIGHT_TIME);
        };
        this.onConfigChange = () => this.setState({});
        ATDevice.addEventListener(this.onEvent);
        window.addEventListener(C.EVENT_CONFIG_CHANGED, this.onConfigChange);
    }

    componentWillUnmount() {
        L.removeClass('body', 'modal-open');
        clearTimeout(this.highlightTimeout);
        ATDevice.removeEventListener(this.onEvent);
        window.removeEventListener(C.EVENT_CONFIG_CHANGED, this.onConfigChange);
        TabActions.instance = null;
    }

    setViewMode(value) {
        this.setState({ viewMode: value });
        localStorageService.save(KEY_TAB_ACTIONS_VIEW_MODE, value);
    }

    openModal(props) {
        this.setState({ modal: Object.assign({ profile: ATDevice.getCurrentProfile() }, props) });
    }

    async deleteTrigger(trigger, profile) {
        await ATDevice.setProfile(profile);
        await ATDevice.deleteTrigger(trigger.conditions);
        this.setState({});
    }

    renderTrigger(trigger, allSteps, profile) {
        let inputs = ATDevice.getInputs();
        let firstInput = inputs.filter(input => input.id === trigger.steps[0].input)[0];
        let missing = trigger.steps.map(step => step.input).filter((id, i, list) => !inputs.some(input => input.id === id) && list.indexOf(id) === i);
        let blockedByStick = firstInput && firstInput.source.type === 'stick' && ATDevice.getConfig(C.AT_CMD_STICK_MODE, profile) !== C.STICK_MODE_ALT.value;
        let delay = triggerUtil.getDelayReason(trigger.steps, allSteps);
        let title = triggerUtil.describe(trigger.steps, ATDevice.getInputLabel, L.translate);
        let action = L.getReadableATCMD(trigger.action);
        let param = trigger.action.substring(C.LENGTH_AT_CMD_PREFIX);
        let isHighlighted = this.state.highlighted === trigger.conditions && profile === ATDevice.getCurrentProfile();
        let icon = missing.length > 0 ? 'fas unlink' : (C.SOURCE_TYPE_ICONS[firstInput.source.type] || 'fas microchip');
        return html`
            <li key="${trigger.key}" class="trigger-card ${isHighlighted ? 'highlighted' : ''} ${missing.length > 0 || blockedByStick ? 'inactive' : ''}" style="margin-left: ${trigger.depth * 1.5}em">
                <button class="trigger-main" onclick="${() => this.openModal({ trigger: trigger, profile: profile })}" title="${L.translate('Edit // Bearbeiten')}">
                    <span class="trigger-when"><${FaIcon} icon="${icon}"/><strong>${title}</strong></span>
                    <span class="trigger-then"><span aria-hidden="true">${'\u2192'} </span>${action}${param ? html` <span class="trigger-param">${param}</span>` : ''}</span>
                </button>
                <button class="trigger-delete" onclick="${() => this.deleteTrigger(trigger, profile)}" title="${L.translate('Delete "{?}" // "{?}" löschen', title)}"><${FaIcon} icon="far trash-alt"/></button>
                ${missing.length > 0 ? html`<small><${FaIcon} icon="fas exclamation-triangle" height="1em"/>${L.translate('Not connected: // Nicht verbunden:')} ${missing.map(ATDevice.getInputLabel).join(', ')}</small>` : ''}
                ${blockedByStick ? html`<small><${FaIcon} icon="fas exclamation-triangle" height="1em"/>${L.translate('Not active, because the stick is used for mouse or joystick movement (see tab "Stick-Config"). // Nicht aktiv, weil der Stick für Maus- oder Joystick-Bewegung verwendet wird (siehe Tab "Stick-Config").')}</small>` : ''}
                ${delay && !blockedByStick && missing.length === 0 ? html`<small><${FaIcon} icon="far clock" height="1em"/>${L.translate(DELAY_TEXTS[delay])}</small>` : ''}
            </li>`;
    }

    renderProfile(profile) {
        let triggers = ATDevice.getTriggers(profile).filter(trigger => trigger.steps.length > 0);
        let allSteps = triggers.map(trigger => trigger.steps);
        let tree = triggerUtil.toTree(triggers, ATDevice.getInputs().map(input => input.id));
        let stickUsedForMovement = ATDevice.getConfig(C.AT_CMD_STICK_MODE, profile) !== C.STICK_MODE_ALT.value;
        let unused = ATDevice.getInputs().filter(input => !triggers.some(trigger => trigger.steps[0].input === input.id))
            .filter(input => !(stickUsedForMovement && input.source.type === 'stick'));
        return html`
            <section class="profile-actions" key="${profile}">
                <h3 class="${this.state.viewMode === VIEW_MODE_ALL_PROFILES ? '' : 'sr-only'}">${L.translate('Profile "{?}" // Profil "{?}"', profile)} ${profile === ATDevice.getCurrentProfile() ? L.translate('(active) // (aktiv)') : ''}</h3>
                ${tree.length === 0 ? html`<p>${L.translate('There are no actions yet. // Es gibt noch keine Aktionen.')}</p>` : ''}
                <ul>${tree.map(trigger => this.renderTrigger(trigger, allSteps, profile))}</ul>
                ${unused.length === 0 ? '' : html`
                    <div class="unused-inputs">
                        <span>${L.translate('Not used yet: // Noch nicht verwendet:')}</span>
                        ${unused.map(input => html`
                            <button class="input-chip" title="${L.translate('Add action for "{?}" // Aktion für "{?}" hinzufügen', L.translate(input.label))}"
                                onclick="${() => this.openModal({ steps: [{ gesture: 'press', input: input.id, count: 1, ms: 0 }], profile: profile })}">
                                + ${L.translate(input.label)}
                            </button>`)}
                    </div>`}
            </section>`;
    }

    render() {
        let state = this.state;
        let allProfiles = state.viewMode === VIEW_MODE_ALL_PROFILES;
        let profiles = allProfiles ? ATDevice.getProfiles() : [ATDevice.getCurrentProfile()];
        L[state.modal ? 'addClass' : 'removeClass']('body', 'modal-open');

        let profileElements = [{ value: VIEW_MODE_SINGLE_PROFILE, label: 'Current profile // Aktuelles Profil' }, { value: VIEW_MODE_ALL_PROFILES, label: 'All profiles // Alle Profile' }];
        return html`<div id="tabActions">
            <h2>${allProfiles ? L.translate('Actions // Aktionen') : L.translate('Actions (profile "{?}") // Aktionen (Profil "{?}")', ATDevice.getCurrentProfile())}</h2>
            <div class="row mb-4">
                <div class="col-12 col-md-6">
                    <button class="button-primary learn-button" onclick="${() => this.openModal({ learn: true })}">
                        <${FaIcon} icon="fas magic" invert="true"/>${L.translate('New action: do it on the device // Neue Aktion: am Gerät vormachen')}
                    </button>
                </div>
                <div class="col-12 col-md-6">
                    <button class="learn-button" onclick="${() => this.openModal({})}">
                        <${FaIcon} icon="fas plus-circle"/>${L.translate('New action: select from list // Neue Aktion: aus Liste wählen')}
                    </button>
                </div>
            </div>
            ${ATDevice.getProfiles().length < 2 ? '' : html`
                <div class="mb-3">
                    <${RadioFieldset} legend="Show: // Anzeigen:" onchange="${(value) => this.setViewMode(value)}" elements="${profileElements}" value="${state.viewMode}"/>
                </div>`}
            <div class="${allProfiles ? 'all-profiles' : ''}">${profiles.map(profile => this.renderProfile(profile))}</div>
            ${state.modal ? html`<${ActionEditModal} ...${state.modal} closeHandler="${() => this.setState({ modal: null })}"/>` : ''}
        </div>`;
    }
}

export { TabActions };
