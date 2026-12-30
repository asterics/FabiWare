import { dialogUtil } from "./dialogUtil.js";

let helpUtil = {};

let currentHash = '';

helpUtil.openHelp = function () {
    if (C.GUI_IS_ON_DEVICE) {
        dialogUtil.alert(L.translate('The manual is only available online. // Das Benutzerhandbuch ist nur online verfügbar.'));
    } else {
        window.open(C.getManualUrl(currentHash), '_blank');
    }
}

helpUtil.setHash = function (hash) {
    currentHash = hash;
}

export {helpUtil};