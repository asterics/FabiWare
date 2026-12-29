import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { FaIcon } from "./FaIcon.js";
const html = htm.bind(h);

const MAX_WIDTH = 380; // px
const MARGIN = 16; // px, minimum distance to the border of the page

/**
 * Small button with a question mark, shows an explanation next to it.
 * The text disappears on clicking anywhere else, clicking the button again or pressing Escape.
 *
 * props.text: explanation
 * props.topic: name of the setting which is explained (for screenreaders)
 */
class HelpButton extends Component {

    constructor() {
        super();
        this.state = { open: false };
        this.onPointerDown = (event) => {
            if (!this.element.contains(event.target)) this.close();
        };
        this.onKeyDown = (event) => {
            if (event.key === 'Escape') this.close();
        };
    }

    componentWillUnmount() {
        this.close();
    }

    open() {
        let left = this.element.getBoundingClientRect().left;
        let pageWidth = document.documentElement.clientWidth;
        let width = Math.min(MAX_WIDTH, pageWidth - 2 * MARGIN);
        document.addEventListener('pointerdown', this.onPointerDown);
        document.addEventListener('keydown', this.onKeyDown);
        this.setState({ open: true, width: width, offset: Math.min(0, pageWidth - MARGIN - width - left) });
    }

    close() {
        document.removeEventListener('pointerdown', this.onPointerDown);
        document.removeEventListener('keydown', this.onKeyDown);
        this.setState({ open: false });
    }

    render(props) {
        let state = this.state;
        let title = L.translate('Help: {?} // Hilfe: {?}', L.translate(props.topic).replace(/:$/, ''));
        return html`
            <span class="help" ref="${(element) => { if (element) this.element = element; }}">
                <button type="button" class="help-button" aria-expanded="${state.open}" aria-label="${title}" title="${title}" onclick="${() => state.open ? this.close() : this.open()}">
                    <${FaIcon} icon="fas question"/>
                </button>
                <span role="status">
                    ${state.open ? html`<span class="help-text" style="${`width: ${state.width}px; left: ${state.offset}px`}">${L.translate(props.text)}</span>` : ''}
                </span>
            </span>`;
    }
}

export { HelpButton };
