// A minimal NHM-5 v5.79 profile header and a big-endian ARM program.
// No handset code or EEPROM is required for these peripheral tests.
export function nhm5Program() {
  const image = Buffer.alloc(0x200000, 0xff);
  image.writeUInt32BE(0x20650f59, 0);
  image.writeUInt32BE(0x200300, 0x3c);
  image.writeUInt32BE(0x200320, 0x300);
  image.write('V 05.79\n30-09-03\nNHM-5\n\0', 0x320);
  let words = 0;
  const emit = op => image.writeUInt32BE(op >>> 0, 0x40 + 4 * words++);
  function ccont(reg, value) {
    for (const b of [reg << 3, value]) {
      emit(0xe3a01000 | b); // MOV r1, #byte
      emit(0xe5c0102c);     // STRB r1, [r0, #IO_GENSIO_CCONT_W]
    }
  }
  emit(0xe3a00802);         // MOV r0, #0x20000
  return { image, emit, ccont, get words() { return words; } };
}

// Only two successive software starts with retained SRAM can reach
// the final watchdog command. Native tests also cross several frame
// boundaries before the first request, then wait for the next frame.
export function softwareRestartProgram({ waitForFrame = false } = {}) {
  const { image, emit, ccont } = nhm5Program();
  emit(0xe5d02001);          // LDRB r2, [r0, #1]   reset cause
  emit(0xe3a03601);          // MOV r3, #0x100000   SRAM
  emit(0xe5d31400);          // LDRB r1, [r3, #0x400]
  emit(0xe3520004);          // CMP r2, #4
  emit(0x0a000002 + (waitForFrame ? 3 : 0)); // BEQ check count
  emit(0xe3520001);          // CMP r2, #1
  emit(0x1afffffe);          // BNE .
  emit(0xe3a01000);          // MOV r1, #0          cold start
  if (waitForFrame) {
    emit(0xe3a04802);        // MOV r4, #0x20000
    emit(0xe2544001);        // SUBS r4, r4, #1
    emit(0x1afffffd);        // BNE decrement
  }
  emit(0xe3510002);          // CMP r1, #2
  emit(0x0a000004);          // BEQ final command
  emit(0xe2811001);          // ADD r1, r1, #1
  emit(0xe5c31400);          // STRB r1, [r3, #0x400]
  emit(0xe3822004);          // ORR r2, r2, #4
  emit(0xe5c02001);          // STRB r2, [r0, #1]   reset request
  emit(0xeafffffe);          // B .
  ccont(5, waitForFrame ? 1 : 0);
  emit(0xeafffffe);          // B .
  return image;
}
