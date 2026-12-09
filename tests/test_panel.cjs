const assert = require('node:assert/strict');
const vm = require('node:vm');
const nodes = {};
const node = id => nodes[id] ??= {value: '.25', naturalWidth: 320, handlers: {},
  dataset: {motion: '1,0'}, setPointerCapture() {},
  addEventListener(name, fn) { this.handlers[name] = fn; }};
const calls = [];
let fresh = true;
let drive;
const context = {AbortSignal, performance, clearTimeout() {},
  setTimeout(fn, ms) { if (ms < 200) drive = fn; },
  window: {addEventListener() {}},
  document: {hidden: false, getElementById: node, querySelectorAll: () => [node('forward')], addEventListener() {}},
  async fetch(path, options) {
    calls.push([path, options.body && JSON.parse(options.body)]);
    return {ok: true, json: async () => ({fresh, age_ms: 10, session_id: '0123456789abcdef'})};
  }
};
vm.runInNewContext(require('node:fs').readFileSync('scripts/panel.js', 'utf8'), context);
const flush = () => new Promise(setImmediate);
(async () => {
  await flush();
  assert.equal(node('arm').disabled, false);
  await node('arm').onclick();
  await flush();
  node('forward').onpointerdown({button: 0, pointerId: 1, preventDefault() {}});
  await drive();
  assert.equal(calls.at(-1)[1].linear, .25);
  node('forward').handlers.pointerup({pointerId: 1});
  await flush();
  assert.equal(calls.at(-1)[0], '/stop');
  assert.equal(node('forward').disabled, true);
  await node('arm').onclick();
  fresh = false;
  await vm.runInContext('checkVideo()', context);
  await flush();
  assert.equal(calls.at(-1)[0], '/stop');
  assert.equal(node('arm').disabled, true);
})().catch(error => { console.error(error); process.exitCode = 1; });
