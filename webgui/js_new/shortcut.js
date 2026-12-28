import {ATDevice} from "./communication/ATDevice.js";
import {MainView} from "./ui/views/MainView.js";
import {TabStick} from "./ui/views/TabStick.js";
import {helpUtil} from "./util/helpUtil.js";

window.addEventListener('keydown', event => {
    if (event.key === 'c' && event.ctrlKey) {
        if (ATDevice.isInitialized()) {
            ATDevice.calibrate();
        }
    }
    if (event.key === 'b' && event.ctrlKey) {
        event.preventDefault();
        if (TabStick.instance) {
            TabStick.instance.toggleShowBars();
        }
    }
});

window.addEventListener('keydown', event => {
    if (event.key === ' ' && event.ctrlKey) {
        event.preventDefault();
        MainView.instance.toLastView();
    }
    if (event.key === 'F1') {
        event.preventDefault();
        helpUtil.openHelp();
    }
});

window.addEventListener('keydown', event => {
    let index = parseInt(event.key) - 1;
    if (event.ctrlKey && index >= 0 && ATDevice.isInitialized() && C.getViews()[index]) {
        event.preventDefault();
        MainView.instance.toView(C.getViews()[index].hash);
    }
});
