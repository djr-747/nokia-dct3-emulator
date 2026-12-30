import assert from "node:assert/strict";
globalThis.window = {};
await import("../web/shells/nvram.js");

const mod = {HEAPU8: new Uint8Array(64)};
const flash = [1, 0, 0xff, 4];
const serial = [5, 6];
mod.HEAPU8.set(flash, 12);
mod.HEAPU8.set(serial, 32);
let flashSize = 0, serialSize = 0, programs = 0, writes = 0;
const core = {
  ramPtr: () => 8, eepromOff: () => 4, eepromSize: () => flashSize,
  eepromGeneration: () => programs, i2cEepromPtr: () => 32,
  i2cEepromSize: () => serialSize, i2cEepromWrites: () => writes
};
const calls = [];
let persist = false, reset = false;
let write = () => true;
const nvram = window.DCT3Nvram.bind(mod, core, {
  enabled: force => !reset && (persist || force),
  flashKey: () => "flash", serialKey: () => "serial",
  store(key, view) {
    calls.push([key, Array.from(view)]);
    return write(key);
  }
});
const expectCalls = (...expected) => assert.deepEqual(calls.splice(0), expected);
const f = ["flash", flash], s = ["serial", serial];

assert.equal(nvram.save(true), "off");
serialSize = serial.length;
assert.equal(nvram.save(false), "off");
assert.equal(nvram.save(true), "saved");
expectCalls(s);
serialSize = 0;
flashSize = flash.length;
assert.equal(nvram.save(true), "saved");
expectCalls(f);
serialSize = serial.length;
assert.equal(nvram.save(true), "saved");
expectCalls(f, s);
reset = true;
assert.equal(nvram.save(true), "off");
reset = false;
persist = true;
nvram.remember();
assert.equal(nvram.save(false), "nochange");
nvram.poll();
expectCalls();
writes++;
nvram.poll();
nvram.poll();
expectCalls(s);
programs++;
nvram.poll();
expectCalls(f);

mod.HEAPU8.fill(0xff, 32, 34);
assert.equal(nvram.save(true), "partial");
expectCalls(f);
mod.HEAPU8.fill(0, 12, 16);
assert.equal(nvram.save(true), "blank");
expectCalls();
mod.HEAPU8.set(serial, 32);
mod.HEAPU8.set(flash, 12);
assert.equal(nvram.saveFlash(true), "saved");
expectCalls(f);

// A failed localStorage write must not acknowledge the changed generation.
const warn = console.warn;
const warnings = [];
try {
  console.warn = (_, error) => warnings.push(error.name);
  write = key => {
    if (key === "serial") throw new DOMException("Quota exceeded", "QuotaExceededError");
    return true;
  };
  assert.equal(nvram.save(true), "partial");
  expectCalls(f, s);
  flashSize = 0;
  writes++;
  assert.equal(nvram.save(true), "error");
  write = () => true;
  nvram.poll();
  nvram.poll();
  expectCalls(s, s);
  assert.deepEqual(warnings, ["QuotaExceededError", "QuotaExceededError"]);
} finally {
  console.warn = warn;
}

// IndexedDB updates the session cache before the transaction settles.
const confirm = {waitForStorage: true};
write = async () => false;
assert.equal(nvram.save(true), "saved"); // synchronous cache result
assert.equal(await nvram.save(true, confirm), "error");
expectCalls(s, s);
flashSize = flash.length;
write = async key => key !== "flash";
assert.equal(await nvram.save(true, confirm), "partial");
expectCalls(f, s);
write = async () => { throw new Error("Transaction aborted"); };
assert.equal(await nvram.save(true, confirm), "error");
expectCalls(f, s);
write = async () => true;
assert.equal(await nvram.save(true, confirm), "saved");
expectCalls(f, s);
// Poll retries only the region whose asynchronous write failed. No second
// firmware write or unload event should be needed to persist those bytes.
nvram.remember();
programs++;
writes++;
write = async key => key === "flash";
nvram.poll();
nvram.poll(); // both writes pending
expectCalls(f, s);
await Promise.resolve();
write = () => true;
nvram.poll();
nvram.poll();
expectCalls(s);

programs++;
write = async () => { throw new Error("Aborted without a waiter"); };
nvram.poll();
await Promise.resolve();
write = () => true;
nvram.poll();
nvram.poll();
expectCalls(f, f);

// A late failure must not dirty a successful replacement at the same
// generation or the next phone's settings after remember().
for (const switched of [false, true]) {
  let rejectOld;
  write = () => new Promise(resolve => { rejectOld = () => resolve(false); });
  programs++;
  nvram.poll();
  expectCalls(f);
  write = () => true;
  if (switched) nvram.remember();
  else {
    assert.equal(nvram.saveFlash(true), "saved");
    expectCalls(f);
  }
  rejectOld();
  await Promise.resolve();
  nvram.poll();
  expectCalls();
}

serialSize = 64; // never save a truncated view
assert.equal(await nvram.save(true, confirm), "partial");
expectCalls(f);
console.log("Web NVRAM flash, serial, combined saves and storage failures PASS");
