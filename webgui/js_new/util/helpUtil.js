import { dialogUtil } from "./dialogUtil.js";

let helpUtil = {};

let currentHash = '';

helpUtil.openHelp = function () {
    if (C.GUI_IS_ON_DEVICE) {
        dialogUtil.alert(L.translate('The manual is only available online. // Das Benutzerhandbuch ist nur online verfügbar.'));
    } else if (C.HELP_BASE_URL) {
        window.open(L.translate(C.HELP_BASE_URL) + L.translate(currentHash), '_blank');
    }
}

helpUtil.setHash = function (hash) {
    currentHash = hash;
}

export {helpUtil};