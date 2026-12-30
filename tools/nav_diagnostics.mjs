import { execFileSync } from 'node:child_process';
import { writeFileSync, mkdirSync } from 'node:fs';

export function parseSnapshotPc(value) {
  return value.split(',').map(s => parseInt(s, 16) >>> 0);
}

export function parseSnapshotMem(value) {
  return value.split(',').map(s => {
    const [addr, len] = s.split(':');
    const sp = addr.match(/^sp(?:\+([0-9a-f]+))?$/i);
    return { addr: sp ? (0x80000000 | parseInt(sp[1] || '0', 16)) >>> 0 : parseInt(addr, 16) >>> 0, len: parseInt(len, 16) >>> 0 };
  });
}

export function parseWriteWatchRange(value) {
  const [addr, len] = value.split(':');
  return { addr: parseInt(addr, 16) >>> 0, len: parseInt(len, 16) >>> 0 };
}

export const diagnosticOptions = { snapshotPcs: [], snapshotRanges: [], wrwatchRange: null };

export function parseDiagnosticOption(option, argv, index) {
  if (option === '--snapshot-pc') diagnosticOptions.snapshotPcs = parseSnapshotPc(argv[index + 1]);
  else if (option === '--snapshot-mem') diagnosticOptions.snapshotRanges = parseSnapshotMem(argv[index + 1]);
  else if (option === '--wrwatch-range') {
    diagnosticOptions.wrwatchRange = parseWriteWatchRange(argv[index + 1]);
    const { addr, len } = diagnosticOptions.wrwatchRange;
    if (!len || len > 64 || addr + len > 0x1000000) {
      console.error('--wrwatch-range requires a RAM interval within 0x000000..0xFFFFFF, length 1..64 bytes');
      process.exit(2);
    }
  } else return false;
  return true;
}

export function diagnosticApi(M) {
  const C = {
    // Instrument 2: typed branch-trace ring (Phase 6). branchOn arms it (resets the
    // ring); branchArm sets the heavy-decode arm-step; per-field accessors mirror the
    // trace accessors. irq/fiq mask+pending feed the freeze-trigger wedge snapshot.
    branchOn:      M.cwrap('dct3_web_branch_on', null, ['number']),
    branchArm:     M.cwrap('dct3_web_branch_arm', null, ['number']),
    branchCount:   M.cwrap('dct3_web_branch_count', 'number', []),
    branchPc:      M.cwrap('dct3_web_branch_pc', 'number', ['number']),
    branchTarget:  M.cwrap('dct3_web_branch_target', 'number', ['number']),
    branchLr:      M.cwrap('dct3_web_branch_lr', 'number', ['number']),
    branchSp:      M.cwrap('dct3_web_branch_sp', 'number', ['number']),
    branchStep:    M.cwrap('dct3_web_branch_step', 'number', ['number']),
    branchType:    M.cwrap('dct3_web_branch_type', 'number', ['number']),
    branchDepth:   M.cwrap('dct3_web_branch_depth', 'number', ['number']),
    branchCpsrMode:M.cwrap('dct3_web_branch_cpsr_mode', 'number', ['number']),
    branchR0:      M.cwrap('dct3_web_branch_r0', 'number', ['number']),
    branchR1:      M.cwrap('dct3_web_branch_r1', 'number', ['number']),
    branchR4:      M.cwrap('dct3_web_branch_r4', 'number', ['number']),
    branchR9:      M.cwrap('dct3_web_branch_r9', 'number', ['number']),
    irqMask:       M.cwrap('dct3_web_irq_mask', 'number', []),
    fiqMask:       M.cwrap('dct3_web_fiq_mask', 'number', []),
    irqPending:    M.cwrap('dct3_web_irq_pending', 'number', []),
    fiqPending:    M.cwrap('dct3_web_fiq_pending', 'number', []),
    snapClear: M.cwrap('dct3_web_snap_clear', null, []),
    snapWatch: M.cwrap('dct3_web_snap_watch', null, ['number','number']),
    snapRange: M.cwrap('dct3_web_snap_range', null, ['number','number','number']),
    snapCount: M.cwrap('dct3_web_snap_count', 'number', []),
    snapPc: M.cwrap('dct3_web_snap_pc', 'number', ['number']),
    snapStep: M.cwrap('dct3_web_snap_step', 'number', ['number']),
    snapReg: M.cwrap('dct3_web_snap_reg', 'number', ['number','number']),
    snapCpsr: M.cwrap('dct3_web_snap_cpsr', 'number', ['number']),
    snapStringAddr: M.cwrap('dct3_web_snap_string_addr', 'number', ['number']),
    snapStringByte: M.cwrap('dct3_web_snap_string_byte', 'number', ['number','number']),
    snapRangeAddr: M.cwrap('dct3_web_snap_range_addr', 'number', ['number','number']),
    snapRangeLen: M.cwrap('dct3_web_snap_range_len', 'number', ['number','number']),
    snapRangeByte: M.cwrap('dct3_web_snap_range_byte', 'number', ['number','number','number']),
    wrRangeOn: M.cwrap('dct3_web_wrrange_on', null, ['number','number']),
    wrRangeCount: M.cwrap('dct3_web_wrrange_count', 'number', []),
    wrRangeDrop: M.cwrap('dct3_web_wrrange_dropped', 'number', []),
    wrRangeAddr: M.cwrap('dct3_web_wrrange_addr', 'number', ['number']),
    wrRangeSize: M.cwrap('dct3_web_wrrange_size', 'number', ['number']),
    wrRangePc: M.cwrap('dct3_web_wrrange_pc', 'number', ['number']),
    wrRangeStep: M.cwrap('dct3_web_wrrange_step', 'number', ['number']),
    wrRangeOld: M.cwrap('dct3_web_wrrange_old', 'number', ['number']),
    wrRangeNew: M.cwrap('dct3_web_wrrange_new', 'number', ['number']),
  };
  return C;
}

export function armSnapshots(C, options) {
  C.snapClear();
  options.snapshotPcs.slice(0, 6).forEach((pc, i) => C.snapWatch(i, pc));
  options.snapshotRanges.slice(0, 4).forEach((r, i) => C.snapRange(i, r.addr, Math.min(r.len, 64)));
}

export function armWriteWatchRange(C, range) {
  if (!range || !C.wrRangeOn) return;
  C.wrRangeOn(range.addr, range.len);
  console.log(`WRWATCH-RANGE armed — exact RAM stores intersecting 0x${range.addr.toString(16)}..0x${(range.addr + range.len).toString(16)} (max 64 B, 4096-event ring)`);
}

export function writeDiagnosticReports({ C, snapshotPcs, snapshotRanges, wrwatchRange, outDir, hx }) {
  if (snapshotPcs.length) {
    const n = Math.min(C.snapCount() >>> 0, 32), records = [];
    for (let i = 0; i < n; i++) {
      const regs = Array.from({ length: 16 }, (_, r) => C.snapReg(i, r) >>> 0);
      let str = '';
      for (let b = 0; b < 96; b++) { const v = C.snapStringByte(i, b) & 0xff; if (!v) break; str += String.fromCharCode(v); }
      const ranges = [];
      for (let r = 0; r < Math.min(snapshotRanges.length, 4); r++) {
        const len = C.snapRangeLen(i, r) >>> 0, addr = C.snapRangeAddr(i, r) >>> 0;
        ranges.push({ addr: hx(addr), hex: Array.from({ length: len }, (_, b) => (C.snapRangeByte(i, r, b) & 0xff).toString(16).padStart(2, '0')).join('') });
      }
      records.push({ pc: hx(C.snapPc(i) >>> 0), step: C.snapStep(i), regs: regs.map((v, r) => [`r${r}`, hx(v)]).reduce((o, [k, v]) => (o[k] = v, o), {}), cpsr: hx(C.snapCpsr(i) >>> 0), r0_string_addr: hx(C.snapStringAddr(i) >>> 0), r0_string: str, ranges });
    }
    mkdirSync(outDir, { recursive: true });
    writeFileSync(`${outDir}/watch-snapshots.json`, JSON.stringify(records, null, 2) + '\n');
    console.log(`WATCH-SNAPSHOTS: ${records.length} exact-PC records -> ${outDir}/watch-snapshots.json`);
  }
  if (wrwatchRange && C.wrRangeCount) {
    const n = C.wrRangeCount() >>> 0;
    const events = [];
    for (let i = 0; i < n; i++) {
      const size = C.wrRangeSize(i) >>> 0;
      const digits = Math.max(2, size * 2);
      events.push({
        step: C.wrRangeStep(i) >>> 0,
        pc: hx(C.wrRangePc(i) >>> 0),
        addr: hx(C.wrRangeAddr(i) >>> 0),
        size,
        old: '0x' + (C.wrRangeOld(i) >>> 0).toString(16).padStart(digits, '0'),
        new: '0x' + (C.wrRangeNew(i) >>> 0).toString(16).padStart(digits, '0'),
      });
    }
    const dropped = C.wrRangeDrop() >>> 0;
    mkdirSync(outDir, { recursive: true });
    writeFileSync(`${outDir}/write-watch.json`, JSON.stringify({
      range: { addr: hx(wrwatchRange.addr), len: wrwatchRange.len },
      capacity: 4096, dropped, events,
    }, null, 2) + '\n');
    console.log(`WRWATCH-RANGE: ${events.length} events${dropped ? `, ${dropped} overwritten` : ''} -> ${outDir}/write-watch.json`);
  }
}

export function writeEndOfRunReports(args, dumpWedge) {
  writeDiagnosticReports(args);
  dumpWedge('end-of-run');
}

export function writeWatchSequence(C, watch) {
  // Per-slot counts give frequency, not order, so emit the step-stamped ring too.
  if (watch.length && C.dbgevW) {
    const total = C.dbgevW() >>> 0, cap = C.dbgevSize() >>> 0;
    if (total) {
      const from = total > cap ? total - cap : 0;
      if (total > cap) console.log(`WATCH-SEQ: ${total} hits, ring holds ${cap} — showing the last ${cap}`);
      else console.log(`WATCH-SEQ: ${total} hits, in order`);
      const rows = [];
      for (let i = from; i < total; i++)
        rows.push(`  step ${(C.dbgevStep(i) / 1e6).toFixed(2).padStart(9)}M  0x${(watch[C.dbgevSlot(i)] >>> 0).toString(16)}`);
      console.log(rows.join('\n'));
    } else console.log('WATCH-SEQ: no watched PC was reached');
  }
}

export function displayProbe(M, C, outDir) {
  const W = C.lcdW() || 84, H = C.lcdH() || 48;
  function render(name) {
    const fbp = C.fb(); const px = new Uint8Array(W * H);
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      const byte = M.HEAPU8[fbp + (y >> 3) * W + x]; px[y * W + x] = ((byte >> (y & 7)) & 1) ? 0 : 255;
    }
    const pgm = `${outDir}/${name}.pgm`;
    writeFileSync(pgm, Buffer.concat([Buffer.from(`P5\n${W} ${H}\n255\n`, 'ascii'), Buffer.from(px)]));
    // Keep wall-clock timestamps out of replay artefacts. PGM is still
    // available on hosts without ImageMagick.
    try {
      execFileSync('convert', [pgm, '-scale', '400%', '-strip', `${outDir}/${name}.png`],
                   { stdio: 'ignore' });
    } catch {}
  }

  // Compare the packed LCD before and after a key press.
  function fbHash() {
    const fbp = C.fb();
    let h = 0x811c9dc5 >>> 0;
    const nbytes = (W * H / 8) | 0;
    for (let i = 0; i < nbytes; i++) { h ^= M.HEAPU8[fbp + i]; h = Math.imul(h, 0x01000193) >>> 0; }
    return h >>> 0;
  }
  return { render, fbHash };
}
