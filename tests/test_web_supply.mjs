import assert from 'node:assert/strict';
globalThis.window = {};
await import('../web/shells/supply.js');

function batteryFixture(pageDefault) {
  const input = new EventTarget();
  input.defaultValue = '704';
  input.valueAsNumber = 704;
  const out = {};
  const elements = { 'sl-battery': input, 'out-battery': out };
  globalThis.document = { getElementById: id => elements[id] };
  let adc;
  const writes = [];
  const core = {
    getBattery() { return adc; },
    setBattery(value) { writes.push(value); adc = value; },
  };
  const ui = window.DCT3Supply.battery(core, { pageDefault });
  return {
    boot(start, scripted) { adc = start; ui.boot(scripted); },
    move(value) { input.valueAsNumber = value; input.dispatchEvent(new Event('input')); },
    charge(value) { adc = value; ui.refresh(); },
    check(value, expectedWrites) {
      assert.equal(input.valueAsNumber, value);
      assert.equal(Number(out.textContent), value);
      assert.deepEqual(writes.splice(0), expectedWrites);
    },
  };
}

for (const mobile of [false, true]) {
  const battery = batteryFixture(mobile);
  battery.boot(580, true);
  battery.check(580, []);
  battery.charge(581);
  battery.charge(581);
  battery.check(581, []);
  battery.boot(575, true);
  battery.check(575, []);
  battery.boot(608, false);
  battery.check(mobile ? 704 : 608, mobile ? [704] : []);
  battery.move(555);
  battery.check(555, [555]);
  battery.boot(580, true);
  battery.check(555, [555]);
  const early = batteryFixture(mobile);
  early.move(588);
  early.check(588, []);
  early.boot(580, false);
  early.check(588, [588]);
}
console.log('PASS battery profile readings, charging, manual overrides and firmware reload');
