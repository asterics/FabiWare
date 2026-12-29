import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import {InputKeyboard} from "../components/InputKeyboard.js";
import {ManageIR} from "../components/ManageIR.js";
import {RadioFieldset} from "../components/RadioFieldset.js";
import {ATDevice} from "../../communication/ATDevice.js";
import {InputMacro} from "../components/InputMacro.js";
import {ActionButton} from "../components/ActionButton.js";
import {FaIcon} from "../components/FaIcon.js";
import {ActionLearnPanel} from "../components/ActionLearnPanel.js";
import {LearnPanel} from "../components/LearnPanel.js";
import {TriggerEditor} from "../components/TriggerEditor.js";
import {triggerUtil} from "../../util/triggerUtil.js";

const html = htm.bind(h);

const SECTION_WHEN = 'WHEN';
const SECTION_THEN = 'THEN';

/**
 * Dialog for creating or changing a trigger. It has two sections: "When" (conditions) and "Then" (action)
 * props.profile: name of the profile
 * props.trigger: existing trigger to edit, see ATDevice.getTriggers() (optional)
 * props.steps: preselected conditions for a new trigger (optional)
 * props.learn: true if the detection of user activities should be started immediately (optional)
 * props.closeHandler: function called for closing the dialog
 */
class ActionEditModal extends Component {

    constructor(props) {
        super();

        ActionEditModal.instance = this;
        ActionEditModal.ALL_CATEGORIES = 'ALL_CATEGORIES';

        this.props = props;
        let steps = props.trigger ? props.trigger.steps : (props.steps || []);
        this.state = {
            steps: steps,
            trigger: props.trigger, // existing trigger which is edited
            section: steps.length > 0 ? SECTION_THEN : SECTION_WHEN,
            learning: !!props.learn, // detection of the input at the device
            recording: false, // detection of the action with keyboard, mouse or gamepad
            recordCount: 0,
            shouldChangeMode: false,
            errorMessage: ''
        }
        this.initAction(props.trigger ? props.trigger.action : '');
    }

    /** shows the given action, e.g. "AT KP KEY_A" */
    initAction(action) {
        let currentAtCmdString = (action || C.AT_CMD_NO_CMD).substring(0, C.LENGTH_AT_CMD_PREFIX - 1).trim();
        let currentAtCmdObject = C.AT_CMDS_ACTIONS.filter(atCmd => currentAtCmdString === atCmd.cmd)[0] || C.AT_CMDS_ACTIONS[0];
        currentAtCmdString = currentAtCmdObject.cmd;
        let showCategory = currentAtCmdString && currentAtCmdString !== C.AT_CMD_NO_CMD ? C.AT_CMDS_ACTIONS.filter(atCmd => atCmd.cmd === currentAtCmdString)[0].category: ActionEditModal.ALL_CATEGORIES;
        let possibleAtCmds = C.getActions().filter(atCmd => showCategory === ActionEditModal.ALL_CATEGORIES || atCmd.category === showCategory);
        Object.assign(this.state, {
            showCategory: showCategory,
            atCmd: currentAtCmdObject,
            atCmdSuffix: (action || '').substring(C.LENGTH_AT_CMD_PREFIX),
            atCmdSelectedByUser: false,
            possibleAtCmds: possibleAtCmds,
            selectOptions: [], // [{value, label, disabled}]
            optionsLoaded: false,
            hasChanges: false // true if the action was changed
        });
        this.state.originalState = JSON.parse(JSON.stringify({atCmd: this.state.atCmd, atCmdSuffix: this.state.atCmdSuffix}));
        this.updateSelect(currentAtCmdObject);
    }

    selectActionCategory(category, dontChangeAtCmd) {
        let possible = C.getActions().filter(atCmd => category === ActionEditModal.ALL_CATEGORIES || atCmd.category === category);
        this.setState({
            showCategory: category,
            possibleAtCmds: possible
        });
        if (!dontChangeAtCmd) {
            let atCmd = possible.includes(this.state.atCmd) ? this.state.atCmd : possible[0];
            atCmd = !this.state.atCmdSelectedByUser && possible.map(atCmd => atCmd.cmd).includes(this.state.originalState.atCmd.cmd) ? this.state.originalState.atCmd : atCmd;
            this.setAtCmd(atCmd.cmd);
        }
    }

    setAtCmd(atCmdString) {
        let atCmdObject = C.AT_CMDS_ACTIONS.filter(atCmd => atCmdString === atCmd.cmd)[0];
        let isAndWasKeyboard = atCmdObject.input === C.INPUTFIELD_TYPE_KEYBOARD && this.state.atCmd.input === C.INPUTFIELD_TYPE_KEYBOARD;
        let atCmdSuffix = isAndWasKeyboard ? this.state.atCmdSuffix : '';
        if (!this.state.atCmdSelectedByUser && atCmdObject.cmd === this.state.originalState.atCmd.cmd) {
            atCmdSuffix = this.state.originalState.atCmdSuffix;
        }
        this.setState({
            atCmdSuffix: atCmdSuffix,
            atCmd: atCmdObject,
            selectOptions: [],
            optionsLoaded: false,
            hasChanges: true
        });
        this.updateSelect(atCmdObject);
    }

    updateIrSelect(newName) {
        if (newName) {
            this.setAtCmdSuffix(newName);
        }
        this.updateSelect();
    }

    updateSelect(atCmdObject) {
        atCmdObject = atCmdObject || this.state.atCmd;
        if (atCmdObject.optionsFn) {
            Promise.resolve(atCmdObject.optionsFn()).then(result => {
                let options = (result || []).map(option => option.value ? option : {value: option, label: option});
                let first = options.filter(option => !option.disabled)[0];
                this.setState(state => {
                    if (state.atCmd !== atCmdObject) return null; // another action was selected in the meantime
                    let keep = options.some(option => option.value === state.atCmdSuffix) || (atCmdObject.keepMissing && state.atCmdSuffix);
                    return {
                        selectOptions: options,
                        optionsLoaded: !!result,
                        atCmdSuffix: keep ? state.atCmdSuffix : first && first.value
                    };
                });
            })
        }
    }

    setAtCmdSuffix(suffix) {
        this.setState({
            atCmdSelectedByUser: true,
            atCmdSuffix: suffix,
            hasChanges: true
        })
    }

    /** the detected activity either belongs to an existing trigger, which is edited then, or is used for the current one */
    learned(steps) {
        let conditions = triggerUtil.format(steps);
        let existing = ATDevice.getTriggers(this.props.profile).filter(trigger => trigger.conditions === conditions)[0];
        if (existing && !this.state.trigger) {
            this.state.trigger = existing;
            this.initAction(existing.action);
        }
        this.setState({steps: steps, learning: false, errorMessage: '', section: SECTION_THEN});
    }

    /** @param action AT command which was detected by ActionLearnPanel */
    recorded(action) {
        let atCmd = C.AT_CMDS_ACTIONS.filter(atCmd => atCmd.cmd === action.substring(0, C.LENGTH_AT_CMD_PREFIX - 1))[0];
        this.selectActionCategory(atCmd.category, true);
        this.setState({
            atCmd: atCmd,
            atCmdSuffix: action.substring(C.LENGTH_AT_CMD_PREFIX),
            atCmdSelectedByUser: true,
            selectOptions: [],
            hasChanges: true,
            recording: false,
            recordCount: this.state.recordCount + 1 // input fields have to show the new value
        });
    }

    selectSection(section) {
        this.setState({section: section, learning: false, recording: false});
    }

    /** @return true if the stick has to be used for actions (instead of mouse movement) for this trigger, but is not */
    isBlockedByStick() {
        let first = this.state.steps[0];
        let stickUsedForMovement = ATDevice.getConfig(C.AT_CMD_STICK_MODE, this.props.profile) !== C.STICK_MODE_ALT.value && !this.state.shouldChangeMode;
        return !!first && stickUsedForMovement && this.getStickInputs().includes(first.input);
    }

    getStickInputs() {
        return ATDevice.getSources('stick').flatMap(source => source.inputs.map(input => input.id));
    }

    async save(forAllProfiles) {
        let profile = this.props.profile;
        let trigger = this.state.trigger;
        let conditions = triggerUtil.format(this.state.steps);
        let atCmd = this.state.atCmdSuffix ? this.state.atCmd.cmd + ' ' + this.state.atCmdSuffix : this.state.atCmd.cmd;
        if (trigger && !this.state.hasChanges) {
            atCmd = trigger.action;
        }
        await ATDevice.setProfile(profile);
        if (this.state.shouldChangeMode) {
            await ATDevice.setStickMode(C.DEVICE_IS_FLIPPAD ? C.FLIPPAD_MODE_PAD_ALTERNATIVE.value : C.STICK_MODE_ALT.value)
        }
        let errorMessage = await ATDevice.setTrigger(conditions, atCmd, trigger ? trigger.conditions : undefined);
        if (errorMessage) {
            this.setState({errorMessage: errorMessage});
            return;
        }
        if (forAllProfiles) {
            let constants = [ATDevice.getTriggerKey(conditions)];
            if (this.getStickInputs().includes(this.state.steps[0].input)) {
                constants.push(C.AT_CMD_STICK_MODE)
            }
            await ATDevice.copyConfigToAllProfiles(constants, profile, true);
        }
        this.props.closeHandler();
    }

    async delete() {
        await ATDevice.setProfile(this.props.profile);
        await ATDevice.deleteTrigger(this.state.trigger.conditions);
        this.props.closeHandler();
    }

    saveButtonsDisabled() {
        if (this.state.learning || this.state.recording || this.state.steps.length === 0 || this.isBlockedByStick()) {
            return true;
        }
        if (this.state.trigger && !this.state.hasChanges) { // only conditions were changed
            return false;
        }
        if (this.state.atCmd.cmd === C.AT_CMD_NO_CMD) {
            return true;
        }
        if (this.state.atCmd.minValue !== undefined && this.state.atCmdSuffix < this.state.atCmd.minValue) {
            return true;
        }
        if (this.state.atCmd.maxValue !== undefined && this.state.atCmdSuffix > this.state.atCmd.maxValue) {
            return true;
        }
        return this.state.atCmd.input && !this.state.atCmdSuffix;
    }

    renderWhen(props) {
        let state = this.state;
        if (state.learning) {
            return html`<${LearnPanel} key="${'learn' + state.shouldChangeMode}" ignoredFirst="${ATDevice.getConfig(C.AT_CMD_STICK_MODE, props.profile) !== C.STICK_MODE_ALT.value && !state.shouldChangeMode ? this.getStickInputs() : []}"
                onresult="${(steps) => this.learned(steps)}" oncancel="${() => this.setState({learning: false})}" onusestick="${() => this.setState({shouldChangeMode: true})}"/>`;
        }
        return html`
            <${TriggerEditor} steps="${state.steps}" onchange="${(steps) => this.setState({steps: steps, errorMessage: ''})}"/>
            <button class="small-button button-magic" onclick="${() => this.setState({learning: true})}"><${FaIcon} icon="fas magic"/>${L.translate('Detect: do it on the device // Erkennen: am Gerät vormachen')}</button>`;
    }

    /** hints regarding the conditions, visible in both sections */
    renderHints(props) {
        let state = this.state;
        if (state.learning || state.steps.length === 0) return '';
        let conditions = triggerUtil.format(state.steps);
        let others = ATDevice.getTriggers(props.profile).filter(trigger => !state.trigger || trigger.conditions !== state.trigger.conditions);
        let existing = others.filter(trigger => trigger.conditions === conditions)[0];
        let describe = (trigger) => triggerUtil.describe(trigger.steps, ATDevice.getInputLabel, L.translate);
        let shorter = others.filter(trigger => triggerUtil.isPrefix(trigger.steps, state.steps))[0];
        return html`
            ${!existing ? '' : html`<div class="hint"><${FaIcon} icon="fas exclamation-triangle"/>${L.translate('Already used for "{?}", will be replaced. // Bereits verwendet für "{?}", wird ersetzt.', L.getReadableATCMD(existing.action))}</div>`}
            ${!shorter ? '' : html`<div class="hint"><${FaIcon} icon="far clock"/>${L.translate('"{?}" also has an action. It will be performed only if this combination is not continued in time. // "{?}" hat ebenfalls eine Aktion. Diese wird nur ausgeführt, wenn die Kombination nicht rechtzeitig fortgesetzt wird.', describe(shorter))}</div>`}
            ${!this.isBlockedByStick() ? '' : html`
                <div class="hint"><${FaIcon} icon="fas exclamation-triangle"/>
                    ${L.translate('Stick is currently used for: // Stick wird derzeit verwendet für:')} <strong>${L.translate(ATDevice.getStickMode(props.profile).label)}</strong>.${' '}
                    <a href="javascript:;" onclick="${() => this.setState({shouldChangeMode: true})}">${L.translate('Use stick for actions instead // Stick stattdessen für Aktionen verwenden')}</a>
                </div>`}`;
    }

    renderActionOptions() {
        let state = this.state;
        let toOption = atCmd => html`<option value="${atCmd.cmd}">${L.translate(atCmd.label)}</option>`;
        if (state.showCategory !== ActionEditModal.ALL_CATEGORIES) return state.possibleAtCmds.map(toOption);
        return C.AT_CMD_CATEGORIES.map(category => html`
            <optgroup label="${L.translate(category.label)}">${state.possibleAtCmds.filter(atCmd => atCmd.category === category.constant).map(toOption)}</optgroup>`);
    }

    /** input field for the parameter of the selected action */
    renderParameter() {
        let state = this.state;
        let atCmd = state.atCmd;
        let row = (field) => html`
            <div class="row">
                <label for="inputParam" class="col-md-4">${L.translate(atCmd.shortLabel || atCmd.label)}</label>
                <div class="col-md-8">${field}</div>
            </div>`;
        switch (atCmd.input) {
            case C.INPUTFIELD_TYPE_TEXT:
                return row(html`<input id="inputParam" value="${state.atCmdSuffix}" oninput="${(event) => this.setAtCmdSuffix(event.target.value)}" type="text" class="col-12" placeholder="${L.translate('Input text // Text eingeben')}"/>`);
            case C.INPUTFIELD_TYPE_NUMBER:
                return row(html`<input id="inputParam" value="${state.atCmdSuffix}" type="number" oninput="${(event) => this.setAtCmdSuffix(event.target.value)}" class="col-12"
                    placeholder="${L.translate('Input number // Zahl eingeben') + (atCmd.minValue !== undefined ? ` [${atCmd.minValue}-${atCmd.maxValue}]` : '')}" min="${atCmd.minValue}" max="${atCmd.maxValue}"/>`);
            case C.INPUTFIELD_TYPE_SELECT: {
                let options = state.selectOptions;
                if (atCmd.keepMissing && state.atCmdSuffix && !options.some(option => option.value === state.atCmdSuffix)) {
                    let label = state.optionsLoaded ? L.translate('{?} (not paired) // {?} (nicht gekoppelt)', state.atCmdSuffix) : state.atCmdSuffix;
                    options = options.concat({value: state.atCmdSuffix, label: label});
                }
                return html`
                    ${row(html`
                        <select id="inputParam" class="col-12" value="${state.atCmdSuffix || ''}" onchange="${(event) => this.setAtCmdSuffix(event.target.value)}" disabled="${options.length === 0}">
                            ${!state.atCmdSuffix ? html`<option value="" disabled selected>${L.translate('(empty) // (leer)')}</option>` : ''}
                            ${options.map(option => html`<option value="${option.value}" disabled="${!!option.disabled}">${option.label}</option>`)}
                        </select>`)}
                    ${this.renderBluetoothHint()}
                    ${atCmd.category !== C.AT_CMD_CAT_IR ? '' : html`
                        <details open="${state.selectOptions.length === 0}">
                            <summary>${L.translate('Record or delete IR commands // IR-Kommandos aufnehmen oder löschen')}</summary>
                            <${ManageIR} irCmds="${state.selectOptions.map(option => option.value)}" onchange="${(newName) => this.updateIrSelect(newName)}"/>
                        </details>`}`;
            }
            case C.INPUTFIELD_TYPE_KEYBOARD:
                return html`<${InputKeyboard} key="${'keyboard' + state.recordCount}" value="${state.atCmdSuffix}" onchange="${(value) => this.setAtCmdSuffix(value)}"/>`;
            case C.INPUTFIELD_TYPE_MACRO:
                return html`<${InputMacro} value="${state.atCmdSuffix}" onchange="${(value) => this.setAtCmdSuffix(value)}"/>`;
        }
        return this.renderBluetoothHint();
    }

    /** explains what happens to the other Bluetooth devices */
    renderBluetoothHint() {
        let state = this.state;
        if (![C.AT_CMD_NEXT_BLUETOOTH, C.AT_CMD_SELECT_BLUETOOTH].includes(state.atCmd.cmd)) return '';
        let text = ATDevice.hasFeature('bt-addon') ? 'Mouse and keyboard actions are only sent to the activated device then. It has to be connected already. // Maus- und Tastaturaktionen werden dann nur an das aktivierte Gerät gesendet. Es muss bereits verbunden sein.'
            : 'The current device is disconnected, so that the activated one can connect. Bluetooth has to be switched on there. // Das aktuelle Gerät wird getrennt, damit sich das aktivierte verbinden kann. Bluetooth muss dort eingeschaltet sein.';
        if (state.atCmd.input && state.optionsLoaded && state.selectOptions.length === 0) {
            text = 'There are no paired devices yet. You can pair them in the tab "General". // Es gibt noch keine gekoppelten Geräte. Sie können diese im Tab "Allgemein" koppeln.';
        }
        return html`<p class="mt-3"><small>${L.translate(text)}</small></p>`;
    }

    renderThen() {
        let state = this.state;
        if (state.recording) {
            return html`<${ActionLearnPanel} onresult="${(action) => this.recorded(action)}" oncancel="${() => this.setState({recording: false})}"/>`;
        }
        let categoryElements = [{value: ActionEditModal.ALL_CATEGORIES, label: 'All // Alle'}].concat(C.AT_CMD_CATEGORIES.map(cat => ({value: cat.constant, label: cat.label})));
        return html`
            <button class="learn-button button-magic" onclick="${() => this.setState({recording: true})}">
                <${FaIcon} icon="fas magic"/>${L.translate('Learn action: do it with keyboard, mouse or gamepad // Aktion lernen: mit Tastatur, Maus oder Gamepad vormachen')}
            </button>
            <${RadioFieldset} legend="Or select an action: // Oder eine Aktion auswählen:" onchange="${(value) => this.selectActionCategory(value)}" elements="${categoryElements}" value="${state.showCategory}"/>
            <div class="row">
                <label for="actionSelect" class="col-md-4">${L.translate('Action // Aktion')}</label>
                <div class="col-md-8">
                    <select id="actionSelect" class="col-12" value="${state.atCmd.cmd}" onchange="${(event) => {this.setState({atCmdSelectedByUser: true}); this.setAtCmd(event.target.value)}}">
                        ${this.renderActionOptions()}
                    </select>
                </div>
            </div>
            ${this.renderParameter()}`;
    }

    renderSectionTab(section, title, summary, placeholder) {
        let selected = this.state.section === section;
        return html`
            <button role="tab" id="${'dialogTab' + section}" aria-selected="${selected}" aria-controls="dialogSection" class="dialog-tab ${selected ? 'selected' : ''}" onclick="${() => this.selectSection(section)}">
                <span>${title}</span>
                <strong class="${summary ? '' : 'dialog-tab-empty'}">${summary || placeholder}</strong>
            </button>`;
    }

    render(props) {
        let state = this.state;
        let isWhen = state.section === SECTION_WHEN;
        let when = triggerUtil.describe(state.steps, ATDevice.getInputLabel, L.translate);
        let hasAction = state.atCmd.cmd !== C.AT_CMD_NO_CMD;
        let then = hasAction ? L.getReadableATCMD(state.atCmd.cmd) + (state.atCmd.input && state.atCmdSuffix ? ' ' + state.atCmdSuffix : '') : '';

        return html`
            <div class="modal-mask">
                <div class="modal-wrapper">
                    <div class="modal-container" role="dialog" aria-modal="true" aria-labelledby="actionHeader">
                        <div class="modal-header">
                            <h1 id="actionHeader">
                                ${state.trigger ? L.translate('Edit action // Aktion bearbeiten') : L.translate('New action // Neue Aktion')}
                                <small> ${L.translate('Profile "{?}" // Profil "{?}"', props.profile)}</small>
                            </h1>
                            <a class="close-button" href="javascript:void(0);" title="${L.translate('Close // Schließen')}" onclick="${() => props.closeHandler()}">X</a>
                        </div>
                        <div class="dialog-tabs" role="tablist">
                            ${this.renderSectionTab(SECTION_WHEN, L.translate('1. When ... // 1. Wenn ...'), when, L.translate('(select input) // (Eingabe auswählen)'))}
                            ${this.renderSectionTab(SECTION_THEN, L.translate('2. ... do this // 2. ... mache das'), then, L.translate('(select action) // (Aktion auswählen)'))}
                        </div>
                        <div class="modal-body" id="dialogSection" role="tabpanel" aria-labelledby="${'dialogTab' + state.section}">
                            ${isWhen ? this.renderWhen(props) : this.renderThen()}
                            ${this.renderHints(props)}
                        </div>
                        <div class="modal-footer">
                            ${state.errorMessage ? html`<div class="hint" role="alert"><${FaIcon} icon="fas exclamation-triangle"/>${state.errorMessage}</div>` : ''}
                            <div class="dialog-buttons">
                                ${state.trigger ? html`
                                    <button onclick="${() => this.delete()}" disabled="${state.learning || state.recording}">
                                        <${FaIcon} icon="far trash-alt"/>${L.translate('Delete // Löschen')}
                                    </button>` : ''}
                                <button onclick="${() => props.closeHandler()}"><${FaIcon} icon="fas times"/>${L.translate('Cancel // Abbrechen')}</button>
                                ${isWhen && !hasAction ? html`
                                    <button class="button-primary" onclick="${() => this.selectSection(SECTION_THEN)}" disabled="${state.learning || state.steps.length === 0}">
                                        ${L.translate('Next: select action // Weiter: Aktion auswählen')}
                                    </button>` : html`
                                    ${ATDevice.getProfiles().length < 2 ? '' : html`
                                        <${ActionButton} onclick="${() => this.save(true)}" label="Save for all profiles // Für alle Profile speichern"
                                            progressLabel="Saving to all profiles... // Speichern für alle Profile..." disabled="${this.saveButtonsDisabled()}" faIcon="far clone"/>`}
                                    <button onclick="${() => this.save()}" disabled="${this.saveButtonsDisabled()}" class="button-primary">
                                        <${FaIcon} icon="fas save" invert="true"/>${L.translate('Save // Speichern')}
                                    </button>`}
                            </div>
                        </div>
                    </div>
                </div>
            </div>`;
    }
}

export {ActionEditModal};