let dialogUtil = {};

/**
 * Asks the user a question. The dialogs of the browser are used if possible, but they don't work in every window that phones open for a
 * captive portal, therefore this page shows them itself if it is hosted by the device.
 * @return {Promise<boolean>} true if the user agrees
 */
dialogUtil.confirm = async function (text) {
    return C.GUI_IS_ON_DEVICE ? showDialog(text, true) : window.confirm(text);
};

/** Shows a message, resolves when it was closed */
dialogUtil.alert = async function (text) {
    return C.GUI_IS_ON_DEVICE ? showDialog(text, false) : window.alert(text);
};

function showDialog(text, isQuestion) {
    return new Promise(resolve => {
        let focused = document.activeElement;
        let create = (parent, tag, properties) => parent.appendChild(Object.assign(document.createElement(tag), properties));
        let mask = create(document.body, 'div', { className: 'message-mask' });
        let dialog = create(mask, 'div', { className: 'message-dialog' });
        dialog.setAttribute('role', 'alertdialog');
        dialog.setAttribute('aria-modal', 'true');
        dialog.setAttribute('aria-labelledby', 'messageText');
        create(dialog, 'p', { id: 'messageText', textContent: text });
        let buttons = create(dialog, 'div', { className: 'message-buttons' });
        let close = result => {
            mask.remove();
            if (focused && focused.focus) focused.focus();
            resolve(result);
        };
        let first = create(buttons, 'button', { textContent: isQuestion ? L.translate('Cancel // Abbrechen') : 'OK', onclick: () => close(false) });
        let last = isQuestion ? create(buttons, 'button', { textContent: 'OK', onclick: () => close(true) }) : first;
        mask.addEventListener('keydown', event => {
            event.stopPropagation(); // no shortcuts of the page meanwhile
            if (event.key === 'Escape') close(false);
            if (event.key === 'Tab') { // the focus remains in the dialog
                event.preventDefault();
                (document.activeElement === first ? last : first).focus();
            }
        });
        first.focus();
    });
}

export { dialogUtil };
