import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { FaIcon } from "./FaIcon.js";
const html = htm.bind(h);

class ActionButton extends Component { // ActionButton is a react component which is basically a button.

    constructor(props) {
        super();
        this.state = {
            actionPerforming: false
        }
        this.props = props;
    }

    doAction() {
        let props = this.props; // this.props can be replaced while the action is performed

        this.setState({
            actionPerforming: true
        });
        Promise.resolve(props.onclick ? props.onclick() : null).then(() => {
            if (props.resetSlidersTiming) props.resetSlidersTiming();
            if (props.resetSlidersPuffSip) props.resetSlidersPuffSip();
            
        }).finally(() => {
            this.setState({
                actionPerforming: false
            });
        });
    }


    render(props) {
        props.label = props.label || '';
        props.progressLabel = props.progressLabel || this.props.label;
        props.disabled = props.disabled || false;
        props.faIcon = props.faIcon || '';
        props.title = props.title || '';
        return html`
            <button onclick="${() => this.doAction()}" disabled="${this.state.actionPerforming || props.disabled}" title="${props.title}">
                ${html`<${FaIcon} icon="${this.props.faIcon}"/>`}
                ${L.translate(this.state.actionPerforming ? props.progressLabel : props.label)}
            </button>`;
    }

}

export { ActionButton };