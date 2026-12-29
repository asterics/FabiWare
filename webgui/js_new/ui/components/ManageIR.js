import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import {ATDevice} from "../../communication/ATDevice.js";
import { dialogUtil } from "../../util/dialogUtil.js";
import {FaIcon} from "./FaIcon.js";

const html = htm.bind(h);

class ManageIR extends Component {

    constructor(props) {
        super();

        this.props = props;
        this.state = {
            deleteIrName: null,
            irCmdName: '',
            isRecording: false,
            showAdvancedOptions: false
        };
    }

    recordIrCmd() {
        this.setState({isRecording: true});
        ATDevice.recordIrCommand(this.state.irCmdName).then(success => {
            if (success) {
                this.props.onchange(this.state.irCmdName);
                this.setState({irCmdName: '', deleteIrName: this.state.irCmdName});
            }
            this.setState({isRecording: false});
        })
    }

    async deleteIrCmd() {
        let deleteName = this.state.deleteIrName || this.props.irCmds[0];
        if (!await dialogUtil.confirm(L.translate('Do you really want to delete IR command "{?}"? // Möchten Sie das IR Kommando "{?}" wirklich löschen?', deleteName))) {
            return;
        }
        ATDevice.sendATCmd(C.AT_CMD_IR_DELETE, deleteName);
        let remainingCmds = this.props.irCmds.filter(cmd => cmd !== deleteName);
        this.setState({
            deleteIrName: remainingCmds.length > 0 ? remainingCmds[0] : ''
        })
        this.props.onchange();
    }

    async deleteAllIrCmds() {
        if (!await dialogUtil.confirm(L.translate('Do you really want to delete all IR commands? // Möchten Sie wirklich alle IR Kommandos löschen?'))) {
            return;
        }
        ATDevice.sendATCmd(C.AT_CMD_IR_WIPE);
        this.props.onchange();
    }

    render(props) {
        let state = this.state;
        props.irCmds = props.irCmds || [];

        return html`
            <div class="row">
                <label for="inputIRName" class="col-12 col-md-4">${L.translate('New IR Command // Neues IR Kommando')}</label>
                <div class="col-md-8">
                    <div class="row">
                        <div class="col-md-6">
                            <input type="text" class="col-12 my-0" id="inputIRName" value="${state.irCmdName}" oninput="${(event) => this.setState({irCmdName: event.target.value})}" placeholder="Name"/>
                        </div>
                        <div class="col-md-6">
                            <button class="col-12 my-0" disabled="${!state.irCmdName}" onclick="${() => this.recordIrCmd()}">
                                <span class="${state.isRecording ? 'd-none' : ''}">${L.translate('Record // Aufnahme')}</span>
                                <span class="${!state.isRecording ? 'd-none' : ''}">${L.translate('Recording ... // Aufnahme ...')}</span>
                            </button>
                        </div>
                    </div>
                </div>
            </div>
            <div class="row">
                <div class="offset-md-4 col-md-8 col-12 mt-2">
                    <a href="javascript:;" onclick="${() => this.setState({showAdvancedOptions: !state.showAdvancedOptions})}">
                        <${FaIcon} icon="${state.showAdvancedOptions ? 'far eye-slash' : 'far eye'}"/>
                        ${state.showAdvancedOptions ? L.translate('Hide more settings // Weitere Einstellungen ausblenden') : L.translate('Show more settings // Weitere Einstellungen anzeigen')}
                    </a>
                </div>
            </div>
            <div class="row ${state.showAdvancedOptions ? '' : 'd-none'}">
                <div class="offset-md-4 col-md-8 col-12">
                    <label class="mr-2" for="inputTimeout">${L.translate('IR recording timeout (ms) // IR Aufnahme-Timeout (ms)')}</label>
                    <input id="inputTimeout" type="number" min="0" max="100" value="${ManageIR.irTimeout}" onchange="${(event) => {ATDevice.sendATCmd(C.AT_CMD_IR_TIMEOUT, event.target.value); ManageIR.irTimeout = event.target.value;}}"/>
                </div>
            </div>
            <div class="row mt-2">
                <label for="selectIRDelete" class="col-12 col-md-4">${L.translate('Delete IR command // IR Kommando löschen')}</label>
                <div class="col-md-8">
                    <div class="row">
                        <div class="col-md-6">
                            <select class="col-12" id="selectIRDelete" value="${state.deleteIrName || props.irCmds[0]}" onchange="${(event) => this.setState({deleteIrName: event.target.value})}" disabled="${props.irCmds.length === 0}">
                                ${props.irCmds.length === 0 ? html`<option value="" disabled selected>${L.translate('(empty) // (leer)')}</option>` : ''}
                                ${props.irCmds.map(option => html`<option value="${option}">${option}</option>`)}
                            </select>
                        </div>
                        <div class="col-6 col-md-3">
                            <button class="col-12" onclick="${() => this.deleteIrCmd()}" disabled="${props.irCmds.length === 0}">${L.translate('Delete // Löschen')}</button>
                        </div>
                        <div class="col-6 col-md-3">
                            <button class="col-12 px-1" onclick="${() => this.deleteAllIrCmds()}" disabled="${props.irCmds.length === 0}">${L.translate('Delete all // Alle löschen')}</button>
                        </div>
                    </div>
                </div>
            </div>
            `;
    }
}

ManageIR.irTimeout = 10;

export {ManageIR};