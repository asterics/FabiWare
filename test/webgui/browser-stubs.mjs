// Makes it possible to use the communication modules of the WebGUI in node
import {register} from 'node:module';

// no views and no modules from the internet
register('data:text/javascript,' + encodeURIComponent(`
export async function resolve(specifier, context, next) {
    if (specifier.startsWith('https:') || specifier.includes('/MainView.js')) return {url: 'data:text/javascript,export let MainView = {};', shortCircuit: true};
    return next(specifier, context);
}`));

let events = new EventTarget();
let storage = {};
let element = {classList: {add() {}, remove() {}}, style: {}};
globalThis.window = globalThis;
Object.assign(globalThis, {
    C: {},
    log: {info() {}, debug() {}, warn() {}, error: console.error, setLevel() {}},
    location: {href: 'http://localhost/', hostname: 'localhost', hash: ''},
    localStorage: {getItem: key => storage[key] === undefined ? null : storage[key], setItem: (key, value) => storage[key] = value + '', removeItem: key => delete storage[key]},
    document: {documentElement: {}, querySelector: () => element, querySelectorAll: () => [], addEventListener() {}, removeEventListener() {}},
    addEventListener: events.addEventListener.bind(events),
    removeEventListener: events.removeEventListener.bind(events),
    dispatchEvent: events.dispatchEvent.bind(events),
    alert() {}
});
console.log = () => {};

// periodic checks of the WebGUI must not prevent the test from ending
let setIntervalOriginal = globalThis.setInterval;
globalThis.setInterval = (...args) => { let timer = setIntervalOriginal(...args); timer.unref(); return timer; };
