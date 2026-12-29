import { h, Component } from '../../../lib/preact.min.js';
import htm from '../../../lib/htm.min.js';
import { ATDevice } from "../../communication/ATDevice.js";
import { L } from "../../lquery.js";
import { renderSettingsRow } from "./SettingsRow.js";
import { Slider } from "./Slider.js";

const html = htm.bind(h);

const TEST_MODE_HELP = 'Useful if you operate this page with the device itself: changed settings are not applied immediately, so an unsuitable setting can\'t make the device unusable.\nA bar at the bottom of the page allows you to test the changed profile: the test starts after the countdown, and when the test duration is over, the former settings are active again. Changes are only kept if you save them there.'
    + ' // Nützlich, wenn Sie diese Seite mit dem Gerät selbst bedienen: geänderte Einstellungen werden nicht sofort übernommen, daher kann eine unpassende Einstellung das Gerät nicht unbenutzbar machen.\nIn einer Leiste am unteren Rand der Seite kann das geänderte Profil getestet werden: der Test startet nach dem Countdown, und nach Ablauf der Test-Dauer sind wieder die bisherigen Einstellungen aktiv. Änderungen bleiben nur erhalten, wenn Sie sie dort speichern.';

/** Settings of the profile test mode, see ProfileTestModeDialog */
class ProfileTestModeSettings extends Component {

    render() {
        return html`
            <h2 class="mt-5">${L.translate('Profile test mode // Profil-Testmodus')}</h2>
            ${renderSettingsRow('safeMode', 'Enable profile test mode: // Profil-Testmodus aktivieren:', html`
                <input id="safeMode" type="checkbox" onchange="${(event) => ATDevice.setProfileTestModeOptions({ enabled: event.target.checked })}" checked="${ATDevice.isProfileTestMode()}"/>`, TEST_MODE_HELP)}
            ${renderSettingsRow('testCountdown', 'Countdown before test [s]: // Countdown vor Test [s]:', html`
                <${Slider} id="testCountdown" oninput="${(value) => ATDevice.setProfileTestModeOptions({ countdownSeconds: parseInt(value) })}"
                    min="1" max="120" value="${ATDevice.getProfileTestModeOptions().countdownSeconds}"/>`)}
            ${renderSettingsRow('testDuration', 'Test duration [s]: // Test-Dauer [s]:', html`
                <${Slider} id="testDuration" oninput="${(value) => ATDevice.setProfileTestModeOptions({ testSeconds: parseInt(value) })}"
                    min="1" max="600" value="${ATDevice.getProfileTestModeOptions().testSeconds}"/>`)}`;
    }
}

export { ProfileTestModeSettings };
