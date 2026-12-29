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
const KEY_TAB_ACTIONS_COLLAPSED = 'KEY_TAB_ACTIONS_COLLAPSED';
const HIGHLIGHT_TIME = 800; // ms
const GROUP_NOT_CONNECTED = 'not-connected';

const DELAY_TEXTS = {
    sequence: 'Performed after a short delay, because a longer combination starts the same way. // Wird mit kurzer Verzögerung ausgeführt, weil eine längere Kombination gleich beginnt.',
    multi: 'Performed after a short delay, because this input can also be pressed several times. // Wird mit kurzer Verzögerung ausgeführt, weil diese Eingabe auch mehrmals gedrückt werden kann.',
    long: 'Performed when released, because there is also an action for a long press. // Wird beim Loslassen ausgeführt, weil es auch eine Aktion für langes Drücken gibt.'
};

/** List of all actions of a profile: "when ..." -> "do ...", grouped by the sensors of the device */
class TabActions extends Component {

    constructor() {
        super();

        TabActions.instance = this;
        this.state = {
            viewMode: localStorageService.get(KEY_TAB_ACTIONS_VIEW_MODE) === VIEW_MODE_ALL_PROFILES ? VIEW_MODE_ALL_PROFILES : VIEW_MODE_SINGLE_PROFILE,
            collapsed: localStorageService.get(KEY_TAB_ACTIONS_COLLAPSED) || [], // ids of groups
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

    toggleGroup(id) {
        let collapsed = this.state.collapsed.includes(id) ? this.state.collapsed.filter(c => c !== id) : this.state.collapsed.concat([id]);
        this.setState({ collapsed: collapsed });
        localStorageService.save(KEY_TAB_ACTIONS_COLLAPSED, collapsed);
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
        let missing = trigger.steps.map(step => step.input).filter((id, i, list) => !inputs.some(input => input.id === id) && list.indexOf(id) === i);
        let delay = triggerUtil.getDelayReason(trigger.steps, allSteps);
        let title = triggerUtil.describe(trigger.steps, ATDevice.getInputLabel, L.translate);
        let action = L.getReadableATCMD(trigger.action);
        let param = trigger.action.substring(C.LENGTH_AT_CMD_PREFIX);
        let isHighlighted = this.state.highlighted === trigger.conditions && profile === ATDevice.getCurrentProfile();
        return html`
            <li key="${trigger.key}" class="trigger-card ${isHighlighted ? 'highlighted' : ''} ${missing.length > 0 ? 'inactive' : ''}" style="margin-left: ${trigger.depth * 2}em">
                <button class="trigger-main" onclick="${() => this.openModal({ trigger: trigger, profile: profile })}" title="${L.translate('Edit // Bearbeiten')}">
                    <span class="trigger-when">${missing.length > 0 ? html`<${FaIcon} icon="fas unlink"/>` : ''}<strong>${title}</strong></span>
                    <span class="trigger-then"><span aria-hidden="true">${'\u2192'} </span>${action}${param ? html` <span class="trigger-param">${param}</span>` : ''}</span>
                </button>
                <button class="trigger-delete" onclick="${() => this.deleteTrigger(trigger, profile)}" title="${L.translate('Delete "{?}" // "{?}" löschen', title)}"><${FaIcon} icon="far trash-alt"/></button>
                ${missing.length > 0 ? html`<small><${FaIcon} icon="fas exclamation-triangle" height="1em"/>${L.translate('Not connected: // Nicht verbunden:')} ${missing.map(ATDevice.getInputLabel).join(', ')}</small>` : ''}
                ${delay && missing.length === 0 ? html`<small><${FaIcon} icon="far clock" height="1em"/>${L.translate(DELAY_TEXTS[delay])}</small>` : ''}
            </li>`;
    }

    /**
     * @param group {id, type, label, inputs}
     * @param triggers all triggers of the profile which start with an input of this group, see triggerUtil.toTree().
     *                 They are not shown if they can't be performed, because the stick is used for mouse or joystick movement.
     */
    renderGroup(group, triggers, allSteps, profile) {
        let collapsed = this.state.collapsed.includes(group.id);
        let isHighlighted = collapsed && profile === ATDevice.getCurrentProfile() && triggers.some(trigger => trigger.conditions === this.state.highlighted);
        let stickMode = ATDevice.getStickMode(profile);
        let movementLabel = group.type === 'stick' && stickMode !== C.STICK_MODE_ALT ? L.translate(stickMode.label) : '';
        let unused = group.inputs.filter(input => !triggers.some(trigger => trigger.steps[0].input === input.id));
        let icon = group.id === GROUP_NOT_CONNECTED ? 'fas unlink' : C.SOURCE_TYPE_ICONS[group.type] || 'fas microchip';
        let contentId = `group-${profile}-${group.id}`;
        return html`
            <div key="${group.id}" class="trigger-group trigger-group-${group.type}">
                <h4>
                    <button class="trigger-group-header ${isHighlighted ? 'highlighted' : ''}" aria-expanded="${!collapsed}" aria-controls="${contentId}" onclick="${() => this.toggleGroup(group.id)}">
                        <${FaIcon} icon="${collapsed ? 'fas chevron-right' : 'fas chevron-down'}\" height="0.9em"/>
                        <${FaIcon} icon="${icon}"/>
                        <span>${L.translate(group.label)}</span>
                        <span class="trigger-count">${movementLabel || (triggers.length === 1 ? L.translate('1 action // 1 Aktion') : L.translate('{?} actions // {?} Aktionen', triggers.length))}</span>
                    </button>
                </h4>
                <div id="${contentId}" class="trigger-group-content ${collapsed ? 'd-none' : ''}">
                    ${movementLabel ? html`<p>${L.translate('The stick is used for: // Der Stick wird verwendet für:')} <strong>${movementLabel}</strong> ${L.translate('(see tab "Stick-Config") // (siehe Tab "Stick-Config")')}</p>` : html`
                        <ul>${triggers.map(trigger => this.renderTrigger(trigger, allSteps, profile))}</ul>
                        ${unused.length === 0 ? '' : html`
                            <div class="unused-inputs">
                                <span>${L.translate('Not used yet: // Noch nicht verwendet:')}</span>
                                ${unused.map(input => html`
                                    <button class="input-chip" title="${L.translate('Add action for "{?}" // Aktion für "{?}" hinzufügen', L.translate(input.label))}"
                                        onclick="${() => this.openModal({ steps: [{ gesture: 'press', input: input.id, count: 1, ms: 0 }], profile: profile })}">
                                        + ${L.translate(input.label)}
                                    </button>`)}
                            </div>`}`}
                </div>
            </div>`;
    }

    renderProfile(profile) {
        let triggers = ATDevice.getTriggers(profile).filter(trigger => trigger.steps.length > 0);
        let allSteps = triggers.map(trigger => trigger.steps);
        let inputIds = ATDevice.getInputs().map(input => input.id);
        let tree = triggerUtil.toTree(triggers, inputIds);
        let groups = ATDevice.getSources().filter(source => source.inputs.length > 0);
        if (triggers.some(trigger => !inputIds.includes(trigger.steps[0].input))) {
            groups = groups.concat([{ id: GROUP_NOT_CONNECTED, type: GROUP_NOT_CONNECTED, label: 'Not connected // Nicht verbunden', inputs: [] }]);
        }
        let isInGroup = (trigger, group) => {
            let input = trigger.steps[0].input;
            return group.id === GROUP_NOT_CONNECTED ? !inputIds.includes(input) : group.inputs.some(i => i.id === input);
        };
        return html`
            <section class="profile-actions" key="${profile}">
                <h3 class="${this.state.viewMode === VIEW_MODE_ALL_PROFILES ? '' : 'sr-only'}">${L.translate('Profile "{?}" // Profil "{?}"', profile)} ${profile === ATDevice.getCurrentProfile() ? L.translate('(active) // (aktiv)') : ''}</h3>
                ${tree.length === 0 ? html`<p>${L.translate('There are no actions yet. // Es gibt noch keine Aktionen.')}</p>` : ''}
                ${groups.map(group => this.renderGroup(group, tree.filter(trigger => isInGroup(trigger, group)), allSteps, profile))}
            </section>`;
    }

    render() {
        let state = this.state;
        let allProfiles = state.viewMode === VIEW_MODE_ALL_PROFILES;
        let profiles = allProfiles ? ATDevice.getProfiles() : [ATDevice.getCurrentProfile()];
        L[state.modal ? 'addClass' : 'removeClass']('body', 'modal-open');

        let profileElements = [{ value: VIEW_MODE_SINGLE_PROFILE, label: 'Current profile // Aktuelles Profil' }, { value: VIEW_MODE_ALL_PROFILES, label: 'All profiles // Alle Profile' }];
        return html`<div id="tabActions">
            <h2 class="sr-only">${allProfiles ? L.translate('Actions // Aktionen') : L.translate('Actions (profile "{?}") // Aktionen (Profil "{?}")', ATDevice.getCurrentProfile())}</h2>
            <div class="tab-header">
                ${ATDevice.getProfiles().length < 2 ? '' : html`
                    <div>
                        <${RadioFieldset} legend="Show: // Anzeigen:" onchange="${(value) => this.setViewMode(value)}" elements="${profileElements}" value="${state.viewMode}"/>
                    </div>`}
                <button class="button-magic learn-button" onclick="${() => this.openModal({ learn: true })}">
                    <${FaIcon} icon="fas magic"/>${L.translate('Add Action // Aktion hinzufügen')}
                </button>
            </div>
            <div class="${allProfiles ? 'all-profiles' : ''}">${profiles.map(profile => this.renderProfile(profile))}</div>
            ${state.modal ? html`<${ActionEditModal} ...${state.modal} closeHandler="${() => this.setState({ modal: null })}"/>` : ''}
        </div>`;
    }
}

export { TabActions };
