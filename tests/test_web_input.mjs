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
