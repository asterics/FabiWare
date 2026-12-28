import { h, Component, render } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import {InputKeyboard} from "../components/InputKeyboard.js";
import {ManageIR} from "../components/ManageIR.js";
import {RadioFieldset} from "../components/RadioFieldset.js";
import {ATDevice} from "../../communication/ATDevice.js";
import {InputMacro} from "../components/InputMacro.js";
import {ActionButton} from "../components/ActionButton.js";
import {FaIcon} from "../components/FaIcon.js";
import {LearnPanel} from "../components/LearnPanel.js";
import {TriggerEditor} from "../components/TriggerEditor.js";
import {triggerUtil} from "../../util/triggerUtil.js";

const html = htm.bind(h);

/**
 * Dialog for creating or changing a trigger: "When" (conditions) and "Then" (action)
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
            learning: !!props.learn,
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
        let possibleAtCmds = C.AT_CMDS_ACTIONS.filter(atCmd => showCategory === ActionEditModal.ALL_CATEGORIES || atCmd.category === showCategory);
        Object.assign(this.state, {
            showCategory: showCategory,
            atCmd: currentAtCmdObject,
            atCmdSuffix: (action || '').substring(C.LENGTH_AT_CMD_PREFIX),
            atCmdSelectedByUser: false,
            possibleAtCmds: possibleAtCmds,
            selectOptions: [],
            hasChanges: false // true if the action was changed
        });
        this.state.originalState = JSON.parse(JSON.stringify({atCmd: this.state.atCmd, atCmdSuffix: this.state.atCmdSuffix}));
        this.updateSelect(currentAtCmdObject);
    }

    selectActionCategory(category, dontChangeAtCmd) {
        let possible = C.AT_CMDS_ACTIONS.filter(atCmd => category === ActionEditModal.ALL_CATEGORIES || atCmd.category === category);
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
                result = result || [];
                this.setState({
                    selectOptions: result,
                    atCmdSuffix: result.includes(this.state.atCmdSuffix) ? this.state.atCmdSuffix : result[0]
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
        this.setState({steps: steps, learning: false, errorMessage: ''});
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
        if (this.state.learning || this.state.steps.length === 0 || this.isBlockedByStick()) {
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
        let conditions = triggerUtil.format(state.steps);
        let others = ATDevice.getTriggers(props.profile).filter(trigger => !state.trigger || trigger.conditions !== state.trigger.conditions);
        let existing = others.filter(trigger => trigger.conditions === conditions)[0];
        let describe = (trigger) => triggerUtil.describe(trigger.steps, ATDevice.getInputLabel, L.translate);
        let shorter = others.filter(trigger => triggerUtil.isPrefix(trigger.steps, state.steps))[0];
        let mode = C.STICK_MODES.filter(mode => mode.value === ATDevice.getConfig(C.AT_CMD_STICK_MODE, props.profile))[0] || C.STICK_MODE_MOUSE;
        return html`
            <${TriggerEditor} steps="${state.steps}" onchange="${(steps) => this.setState({steps: steps, errorMessage: ''})}"/>
            <button class="small-button" onclick="${() => this.setState({learning: true})}"><${FaIcon} icon="fas magic"/>${L.translate('Detect: do it on the device // Erkennen: am Gerät vormachen')}</button>
            ${!existing ? '' : html`<div class="hint"><${FaIcon} icon="fas exclamation-triangle"/>${L.translate('Already used for "{?}", will be replaced. // Bereits verwendet für "{?}", wird ersetzt.', L.getReadableATCMD(existing.action))}</div>`}
            ${!shorter ? '' : html`<div class="hint"><${FaIcon} icon="far clock"/>${L.translate('"{?}" also has an action. It will be performed only if this combination is not continued in time. // "{?}" hat ebenfalls eine Aktion. Diese wird nur ausgeführt, wenn die Kombination nicht rechtzeitig fortgesetzt wird.', describe(shorter))}</div>`}
            ${!this.isBlockedByStick() ? '' : html`
                <div class="hint"><${FaIcon} icon="fas exclamation-triangle"/>
                    ${L.translate('Stick is currently used for: // Stick wird derzeit verwendet für:')} <strong>${L.translate(mode.label)}</strong>.${' '}
                    <a href="javascript:;" onclick="${() => this.setState({shouldChangeMode: true})}">${L.translate('Use stick for actions instead // Stick stattdessen für Aktionen verwenden')}</a>
                </div>`}`;
    }

    render(props) {
        let state = this.state;
        let categoryElements = C.AT_CMD_CATEGORIES.map(cat => {return {value: cat.constant, label: cat.label}});
        categoryElements = [{value: ActionEditModal.ALL_CATEGORIES, label: 'All categories // Alle Kategorien'}].concat(categoryElements);

        return html`
            <div class="modal-mask">
                <div class="modal-wrapper">
                    <div class="modal-container" role="dialog" aria-modal="true">
                        <a class="close-button" href="javascript:void(0);" title="${L.translate('Close // Schließen')}" onclick="${() => props.closeHandler()}">X</a>
                        <div class="modal-header">
                            <h1 name="header">
                                <span>${state.trigger ? L.translate('Edit action // Aktion bearbeiten') : L.translate('New action // Neue Aktion')}</span>
                                <span> (Profile: ${props.profile})</span>
                            </h1>
                        </div>
    
                        <div class="modal-body container-fluid p-0">
                            <h2>${L.translate('1. When ... // 1. Wenn ...')}</h2>
                            <div class="mb-5">${this.renderWhen(props)}</div>
                            <div class="${state.learning ? 'd-none' : ''}">
                                <h2>${L.translate('2. ... do this // 2. ... mache das')}</h2>
                                <div class="filter-buttons mb-4">
                                    ${html`<${RadioFieldset} legend="Show action categories: // Zeige Aktions-Kategorien:" onchange="${(value) => this.selectActionCategory(value)}" elements="${categoryElements}" value="${state.showCategory}"/>`}
                                </div>
                                <div class="row">
                                    <label for="actionSelect" class="col-md-4">${L.translate('Select action // Aktion auswählen')}</label>
                                    <div class="col-md-8">
                                        <select id="actionSelect" class="col-12" value="${state.atCmd.cmd}" onchange="${(event) => {this.setState({atCmdSelectedByUser: true}); this.setAtCmd(event.target.value)}}">
                                            ${state.possibleAtCmds.map(atCmd => html`<option value="${atCmd.cmd}">${L.translate(atCmd.label)}</option>`)}
                                        </select>
                                    </div>
                                </div>
                                ${(() => {
                                    switch (state.atCmd.input) {
                                        case C.INPUTFIELD_TYPE_TEXT:
                                            return html`
                                                <div class="row">
                                                    <label for="inputText" class="col-md-4">${L.translate(state.atCmd.shortLabel || state.atCmd.label)}</label>
                                                    <div class="col-md-8">
                                                        <input id="inputText" value="${state.atCmdSuffix}" oninput="${(event) => this.setAtCmdSuffix(event.target.value)}" type="text" class="col-12" placeholder="${L.translate('Input text // Text eingeben')}"/>
                                                    </div>
                                                </div>`;
                                        case C.INPUTFIELD_TYPE_NUMBER:
                                            return html`
                                                <div class="row">
                                                    <label for="inputText" class="col-md-4">${L.translate(state.atCmd.shortLabel || state.atCmd.label)}</label>
                                                    <div class="col-md-8">
                                                        <input id="inputText" value="${state.atCmdSuffix}" type="number" oninput="${(event) => this.setAtCmdSuffix(event.target.value)}" class="col-12"
                                                               placeholder="${L.translate('Input number // Zahl eingeben') + (state.atCmd.minValue !== undefined ? ` [${state.atCmd.minValue}-${this.state.atCmd.maxValue}]` : '')}"
                                                               min="${state.atCmd.minValue}" max="${state.atCmd.maxValue}"/>
                                                    </div>
                                                </div>`;
                                        case C.INPUTFIELD_TYPE_SELECT:
                                            return html`
                                                <div class="row">
                                                    <label for="inputText" class="col-md-4">${L.translate(state.atCmd.shortLabel || state.atCmd.label)}</label>
                                                    <div class="col-md-8">
                                                        <select class="col-12" value="${state.atCmdSuffix || state.selectOptions[0]}" onchange="${(event) => this.setAtCmdSuffix(event.target.value)}" disabled="${state.selectOptions.length === 0}">
                                                            ${state.selectOptions.length === 0 ? html`<option value="" disabled selected>${L.translate('(empty) // (leer)')}</option>` : ''}
                                                            ${state.selectOptions.map(option => html`<option value="${option}">${option}</option>`)}
                                                        </select>
                                                    </div>
                                                </div>`;
                                        case C.INPUTFIELD_TYPE_KEYBOARD:
                                            return html`<${InputKeyboard} value="${state.atCmdSuffix}"  onchange="${(value) => this.setAtCmdSuffix(value)}"/>`;
                                        case C.INPUTFIELD_TYPE_MACRO:
                                            return html`<${InputMacro} value="${state.atCmdSuffix}"  onchange="${(value) => this.setAtCmdSuffix(value)}"/>`;
                                    }
                                })()}
                                ${(() => {
                                    if (state.atCmd.category === C.AT_CMD_CAT_IR && state.atCmd.input === C.INPUTFIELD_TYPE_SELECT) {
                                            return html`<${ManageIR} irCmds="${state.selectOptions}" onchange="${(newName) => this.updateIrSelect(newName)}"/>`;
                                    }
                                })()}
                            </div>
                        </div>
    
                        <div class="modal-footer mt-5">
                            ${state.errorMessage ? html`<div class="hint" role="alert"><${FaIcon} icon="fas exclamation-triangle"/>${state.errorMessage}</div>` : ''}
                            <div class="row">
                                <div class="col">
                                    <button onclick="${() => props.closeHandler()}">
                                        ${html`<${FaIcon} icon="fas times"/>`}
                                        ${L.translate('Cancel // Abbrechen')}
                                    </button>
                                </div>
                                <div class="col">
                                    <button onclick="${() => this.save()}" disabled="${this.saveButtonsDisabled()}" class="button-primary">
                                        ${html`<${FaIcon} icon="fas save" invert="true"/>`}
                                        ${L.translate('Save // Speichern')}
                                    </button>
                                </div>
                            </div>
                            <div class="row">
                                <div class="col-6">
                                    ${state.trigger ? html`
                                        <button onclick="${() => this.delete()}" disabled="${state.learning}">
                                            <${FaIcon} icon="far trash-alt"/>${L.translate('Delete action // Aktion löschen')}
                                        </button>` : ''}
                                </div>
                                <div class="col-6">
                                    ${html`<${ActionButton} onclick="${() => this.save(true)}"
                                        label="Save for all profiles // Für alle Profile speichern"
                                        progressLabel="Saving to all profiles... // Speichern für alle Profile..." 
                                        disabled="${this.saveButtonsDisabled()}"
                                        faIcon="far clone"/>`}
                                </div>
                            </div>
                        </div>
                    </div>
                </div>
            </div>
            `
    }
}

export {ActionEditModal};