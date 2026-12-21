import assert from "node:assert/strict";
globalThis.window = new EventTarget();
await import("../web/shells/input.js");
const input = window.DCT3ShellInput;
let cycles = 100;
const edges = [];
const matrix = input.keyMatrix(() => cycles, (id, down) => edges.push([id, down]));
const button = new EventTarget();
const captured = new Set();
button.setPointerCapture = id => captured.add(id);
button.hasPointerCapture = id => captured.has(id);
input.bindPointer(button, 2, matrix.change);
const send = (type, id = 1) =>
  button.dispatchEvent(Object.assign(new Event(type, {cancelable: true}), {pointerType: "touch", pointerId: id}));

// A finger slips beyond a tiny volume rocker. A second finger can hold it.
send("pointerdown");
send("pointerleave");
cycles += 900000;
matrix.advance();
send("pointerdown", 2);
send("pointerup");
assert.deepEqual(edges, [[2, 1]]);
send("pointercancel", 2);
send("lostpointercapture", 2);
assert.deepEqual(edges, [[2, 1], [2, 0]]);
assert.equal(send("selectstart"), false);
assert.equal(send("contextmenu"), false);

// An instant tap must survive a paused guest. Re-press cancels its release.
edges.length = 0;
send("pointerdown");
send("pointerup");
matrix.advance();
cycles += 844999;
matrix.advance();
assert.deepEqual(edges, [[2, 1]]);
send("pointerdown");
cycles++;
matrix.advance();
send("pointerup");
cycles += 845000;
matrix.advance();
assert.deepEqual(edges, [[2, 1], [2, 0]]);

send("pointerdown");
input.resetForBoot();
matrix.reset();
cycles += 900000;
matrix.advance();
assert.equal(matrix.held(2), false);
assert.equal(edges.length, 3);
console.log("Web touch passed, including drift, multi-touch, cancellation, guest scans and reset.");

// The NPM-5 artwork is shared by mouse, touch and the generated SDL layout.
// Each contact has one ID. Firmware reads Shift to choose the second legend.
const { default: macro } = await import("../web/macro-runner.js");
let shell;
globalThis.registerShell = (model, def) => { assert.equal(model, "5510"); shell = def; };
await import("../web/shells/5510/shell.js");
delete globalThis.registerShell;
const zones = new Map(shell.zones.map(zone => [zone.key, zone]));
assert.equal(zones.size, 54);
assert.ok(zones.get("plus").path.every(([x]) => x > shell.w / 2));
assert.ok(zones.get("*").path.every(([x]) => x < shell.w / 2));
assert.ok(!zones.has("slash") && !zones.has("#"));
const logical = (key, down) => matrix.change(macro.KEY_IDS[key], down);
function finger(key, id) {
  const button = new EventTarget();
  input.bindPointer(button, zones.get(key).key, logical);
  return type => button.dispatchEvent(Object.assign(new Event(type), {pointerType:"touch", pointerId:id}));
}
function scan() { cycles += 900000; matrix.advance(); }
const plus = finger("plus", 10), shift = finger("shift", 11), star = finger("*", 12);
edges.length = 0;
plus("pointerdown");
plus("pointerup");
scan();
assert.deepEqual(edges, [[56, 1], [56, 0]]);
for (const [contact, id] of [[plus, 56], [star, 11]]) {
  edges.length = 0;
  shift("pointerdown");
  contact("pointerdown");
  scan();
  shift("pointerup");
  contact("pointercancel");
  contact("lostpointercapture");
  assert.deepEqual(edges, [[52, 1], [id, 1], [52, 0], [id, 0]]);
}

// Host and touchscreen can hold the same button. Blur releases both once.
globalThis.document = new EventTarget();
input.bindKeyboard(event => input.modelKey(4, event.key, shell), logical);
function press(key, code) {
  window.dispatchEvent(Object.assign(new Event("keydown"), {key, code}));
}
edges.length = 0;
assert.equal(input.hostKey5510("#"), undefined);
assert.equal(input.hostKey5510("/"), undefined);
press("Shift", "ShiftLeft");
assert.equal(input.hostKey5510("#"), "plus");
assert.equal(input.hostKey5510("/"), "*");
press("+", "NumpadAdd");
plus("pointerdown");
scan();
window.dispatchEvent(new Event("blur"));
plus("pointerup");
assert.deepEqual(edges, [[52, 1], [56, 1], [52, 0], [56, 0]]);
assert.equal(input.modelKey(4, "=", shell), "plus");
assert.equal(input.modelKey(4, "PageUp", shell), "volup");
assert.equal(input.modelKey(0, "+", shell), undefined);
console.log("5510 plus/hash and star/slash contacts passed, including Shift release and cancellation.");
