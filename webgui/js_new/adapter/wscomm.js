import { MainView } from "../ui/views/MainView.js";
import { LineProtocol } from "./lineProtocol.js";

const CONNECT_TIMEOUT = 5000;
const RECONNECT_INTERVAL = 500;
const KEEP_ALIVE_INTERVAL = 4000; // the device closes a stream if it doesn't hear anything for 12 seconds
const CLOSE_REPLACED = 4000; // the device was connected by another browser, see src/webserver.cpp
const STREAM_REPLACED = '\x04';

/**
 * Connection to the device via Wi-Fi, if it hosts this page itself. Same text as via USB (see sercomm.js).
 * Phones open this page in a restricted window (captive portal). If WebSockets don't work there, normal requests are used instead.
 */
function WebSocketCommunicator() {
    let _protocol = new LineProtocol();
    let _connection = null; // {send(text), close()}
    let _closed = false; // by this page, or because it was replaced by a new communicator

    this.setValueHandler = _protocol.setValueHandler;
    this.waitForReceiving = _protocol.waitForReceiving;

    this.init = async function () {
        let decoder = new TextDecoder(); // characters can be split up into different messages
        let receive = data => _protocol.receive(decoder.decode(data, { stream: true }));
        _connection = await openSocket(receive, connectionLost).catch(() => openStream(receive, connectionLost));
    };

    this.isOpen = () => !!_connection;

    this.close = async function () {
        _closed = true;
        if (_connection) _connection.close();
        _connection = null;
    };

    this.sendData = async function (value, timeout, dontLog) {
        if (!value) return;
        if (!_connection) return ''; // like a device which does not answer
        let answer = timeout > 0 ? _protocol.waitForAnswer(value, timeout, dontLog) : undefined;
        _connection.send(value + '\r\n');
        return answer;
    };

    function connectionLost(replaced) {
        _connection = null;
        if (_closed) return;
        _closed = true;
        console.warn('connection to device lost' + (replaced ? ', replaced by another one' : ''));
        if (!MainView.instance) return;
        if (replaced) {
            MainView.instance.toConnectionScreen(C.ERROR_CONNECTION_REPLACED);
        } else { // e.g. after the tablet was in standby
            MainView.instance.connectionLost();
            setTimeout(() => MainView.instance.initATDevice(), RECONNECT_INTERVAL);
        }
    }
}

/** @param onclose called with true if another browser was connected instead */
function openSocket(receive, onclose) {
    return new Promise((resolve, reject) => {
        let socket = new WebSocket(`ws://${window.location.host}/ws`);
        let timer = setTimeout(() => {
            socket.onclose = null;
            socket.close();
            reject(C.ERROR_WIFI_CONNECT_FAILED);
        }, CONNECT_TIMEOUT);
        socket.binaryType = 'arraybuffer';
        socket.onmessage = event => receive(event.data);
        socket.onclose = () => {
            clearTimeout(timer);
            reject(C.ERROR_WIFI_CONNECT_FAILED);
        };
        socket.onopen = () => {
            clearTimeout(timer);
            socket.onclose = event => onclose(event.code === CLOSE_REPLACED);
            resolve({
                send: text => socket.send(text),
                close: () => { socket.onclose = null; socket.close(); }
            });
        };
    });
}

/** a request with an answer that never ends, commands are sent by further requests */
async function openStream(receive, onclose) {
    let id = Math.random().toString(36).substring(2, 12);
    let abort = new AbortController();
    let timer = setTimeout(() => abort.abort(), CONNECT_TIMEOUT);
    let response = await fetch('/stream?' + id, { signal: abort.signal, cache: 'no-store' }).catch(() => null);
    clearTimeout(timer);
    if (!response || !response.ok || !response.body) throw C.ERROR_WIFI_CONNECT_FAILED;

    let open = true;
    let queue = Promise.resolve(); // keeps the order of the commands
    let close = replaced => {
        if (!open) return;
        open = false;
        clearInterval(keepAlive);
        abort.abort();
        onclose(replaced);
    };
    let send = text => {
        queue = queue.then(() => open && fetch('/send?' + id, { method: 'POST', body: text }))
            .then(result => { if (result && !result.ok) close(false); })
            .catch(() => close(false));
    };
    let keepAlive = setInterval(() => send(''), KEEP_ALIVE_INTERVAL);
    (async () => {
        let reader = response.body.getReader();
        let replaced = false;
        try {
            for (let part = await reader.read(); !part.done; part = await reader.read()) {
                replaced = part.value.includes(STREAM_REPLACED.charCodeAt(0));
                receive(part.value);
            }
        } catch (e) {
            console.log('stream ended', e);
        }
        close(replaced);
    })();
    return { send: send, close: () => { onclose = () => {}; close(false); } };
}

export { WebSocketCommunicator };
