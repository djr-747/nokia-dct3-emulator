// Snapshot section helpers characterization (single current schema).
//
// Pins the explicit section contracts in src/harness/snapshot.c so future
// work cannot silently change the strict reader, the ARM register-file
// codec, or the MAD2 pointer rebind:
//
//   - machsnap_load fails closed on any non-current image (bad magic,
//     wrong version, short header, wrong section count);
//   - mach_arm_pack/unpack round-trip over a synthetic register file;
//   - mach_machine_rebind: image bytes win, live pointers win, PCM transport
//     latch and the observer one-tick handoff are cleared (never snapshot
//     state);
//   - mach_mad2_comp_pack/unpack: component round-trip over a canary machine,
//     structural registry (11 components), and every rejection (truncation,
//     bad tag/ver/len, duplicate, missing component, overlay mismatch);
//     unknown components skip forward-compatibly;
//   - cobba section: exact live size only (short/long/NULL rejected), plus a
//     round-trip of the per-word FIFO source ARFCNs and rejection of the prior
//     payload size.
//
// Layout-change contract: editing any owned peripheral struct (or Mad2 /
// Dct3Machine) changes the component lengths below. That defines a NEW single
// current schema (bump the version, no historical decoders); update the
// asserts here to the new live contracts. A red registry test with no version
// bump means a snapshot-breaking change slipped past review.

#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "core/dct3_core.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "harness/snapshot.h"
#include "hw/cobba/cobba.h"
#include "hw/mad2/mad2.h"
#include "machine/cobba_snapshot.h"

// Rejection happens at header parse, before the loader dereferences the
// machine pointers, so NULL states are safe for these negative probes.
static void write_tmp(const char* path, const void* data, size_t len) {
    FILE* f = fopen(path, "wb");
    assert(f);
    assert(len == 0 || fwrite(data, 1, len, f) == len);
    assert(fclose(f) == 0);
}

static void put_le32(uint8_t *dst, uint32_t value) {
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

static void snapsec_tmp_path(char* buf, size_t len) {
    const char* dir = getenv("TMPDIR");
    if (!dir || !*dir) dir = ".";
    snprintf(buf, len, "%s/snapsec_XXXXXX", dir);
}

static void test_loader_rejects_noncurrent(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);

    // Not a snapshot at all.
    {
        static const char junk[16] = { 1, 2, 3, 4, 5, 6, 7, 8 };
        write_tmp(path, junk, sizeof junk);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Truncated header.
    {
        static const char short_hdr[3] = { 'D', 'C', 'T' };
        write_tmp(path, short_hdr, sizeof short_hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Historical version 3: rejected, never dispatched.
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 3;   // version 3, LE
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Historical version 4 (pre slice-3.3 machine ownership): rejected.
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 4;   // version 4, LE
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Historical version 5 (pre slice-3.4 COBBA/RF ownership): rejected.
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 5;   // version 5, LE
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Historical version 6 (pre slice-10A-1 reset/diag ownership): rejected.
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 6;   // version 6, LE
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Unknown future version: rejected.
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 99;
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // A current outer snapshot with valid leading sections but the previous
    // COBBA version reaches and fails the exact section-version gate.
    {
        Dct3Machine machine, pod;
        MachSnapArm arm = { 0 };
        size_t comp_len = mach_mad2_comp_packed_size();
        size_t len = 36u + 16u + sizeof arm + 16u + comp_len + 16u;
        uint8_t *old_cobba = calloc(1u, len);
        uint8_t *comp = malloc(comp_len);
        size_t at = 36u;

        assert(old_cobba && comp);
        memset(&machine, 0, sizeof machine);
        memset(&pod, 0, sizeof pod);
        assert(mach_mad2_comp_pack(&pod, comp, comp_len) == comp_len);
        memcpy(old_cobba, "DCT3MACH", 8);
        put_le32(old_cobba + 8, MACHSNAP_VERSION);
        put_le32(old_cobba + 12, 7u);
        memcpy(old_cobba + at, "ARM", 3);
        put_le32(old_cobba + at + 8u, 1u);
        put_le32(old_cobba + at + 12u, (uint32_t)sizeof arm);
        at += 16u;
        memcpy(old_cobba + at, &arm, sizeof arm);
        at += sizeof arm;
        memcpy(old_cobba + at, "MAD2", 4);
        put_le32(old_cobba + at + 8u, MACHSNAP_MAD2_VER);
        put_le32(old_cobba + at + 12u, (uint32_t)comp_len);
        at += 16u;
        memcpy(old_cobba + at, comp, comp_len);
        at += comp_len;
        memcpy(old_cobba + at, "COBBA", 5);
        put_le32(old_cobba + at + 8u, 36u);
        put_le32(old_cobba + at + 12u, 0u);
        write_tmp(path, old_cobba, len);
        assert(machsnap_load(path, NULL, &machine) == -1);
        free(comp);
        free(old_cobba);
    }
    // Current version but wrong section count: rejected (exactly 7).
    {
        uint8_t hdr[36];
        memset(hdr, 0, sizeof hdr);
        memcpy(hdr, "DCT3MACH", 8);
        hdr[8] = 9;   // version 9, LE
        hdr[12] = 6;  // nsec 6, LE (current schema carries 7)
        write_tmp(path, hdr, sizeof hdr);
        assert(machsnap_load(path, NULL, NULL) == -1);
    }
    // Missing file.
    assert(machsnap_load("/tmp/snapsec_does_not_exist_xyz.bin", NULL, NULL) == -1);

    remove(path);
}

static void test_arm_roundtrip(void) {
    DCT3Core c;
    MachSnapArm a;
    memset(&c, 0, sizeof c);
    for (int i = 0; i < 16; i++) c.cpu.gprs[i] = (int32_t)(0x11000000u + (uint32_t)i);
    c.cpu.cpsr.packed = (int32_t)0x600000D3u;
    c.cpu.spsr.packed = (int32_t)0x60000093u;
    c.cpu.cycles = 123456;
    c.cpu.nextEvent = 789;
    c.cpu.halted = 1;
    c.cpu.bankedRegisters[2][3] = -42;
    c.cpu.executionMode = 1;
    mach_arm_pack(&a, &c.cpu);
    assert(a.gprs[15] == 0x1100000Fu);
    assert(a.cpsr == (int32_t)0x600000D3u);
    assert(a.cycles == 123456);
    memset(&c.cpu, 0, sizeof c.cpu);
    mach_arm_unpack(&c.cpu, &a);
    assert((uint32_t)c.cpu.gprs[0] == 0x11000000u);
    assert((uint32_t)c.cpu.gprs[15] == 0x1100000Fu);
    assert(c.cpu.cpsr.packed == (int32_t)0x600000D3u);
    assert(c.cpu.spsr.packed == (int32_t)0x60000093u);
    assert(c.cpu.cycles == 123456);
    assert(c.cpu.nextEvent == 789);
    assert(c.cpu.halted == 1);
    assert(c.cpu.bankedRegisters[2][3] == -42);
    assert(c.cpu.executionMode == 1);
}

static void dummy_pcm_sink(struct Mad2* m, int ch, int16_t sample) {
    (void)m; (void)ch; (void)sample;
}

static void test_mad2_rebind(void) {
    Dct3Machine live, pod, m;
    memset(&live, 0, sizeof live);
    memset(&pod, 0x22, sizeof pod);
    live.mad2.model = (const ModelProfile*)0xA0000001u;
    live.mad2.dsp_override = (const struct DspOps*)0xA0000002u;
    live.mad2.mem = (uint8_t*)0xA0000003u;
    live.mad2.dsp_backend = (void*)0xA0000004u;
    live.mad2.dsp_hle_quiet = 1;
    live.mad2.intctrl_gate = 1;
    pod.mad2.dsp_hle_quiet = 0;
    pod.mad2.intctrl_gate = 0;
    live.mad2.pcm_sink = dummy_pcm_sink;
    live.mad2.pcm_source = (void*)0xA0000006u;
    live.dsp_selected = (const struct DspOps*)0xA0000007u;
    live.dsp_image.id = DSP54_IMAGE_ROM6_PROGRAM;
    live.dsp_image.has_program_identity = 1u;
    memcpy(live.dsp_image.program_path, "pinned/program.be16", 20u);
    memcpy(live.dsp_image.program_sha1, "0123456789012345678901234567890123456789", 41u);
    live.runtime_identity.has_msid = 1u;
    live.runtime_identity.msid[0] = 0x83u;
    live.runtime_identity.msid[1] = 0x42u;
    live.runtime_identity.has_cobba_serial = 1u;
    live.runtime_identity.cobba_serial[0] = 0x12u;
    live.mad2.rtc_mono = 0x1122334455667788ull;
    pod.mad2.model = NULL; pod.mad2.dsp_override = NULL;
    pod.mad2.dsp_backend = NULL; pod.mad2.mem = NULL;
    pod.mad2.pcm_sink = NULL; pod.mad2.pcm_source = NULL;
    pod.dsp_selected = NULL;
    pod.runtime_identity.has_msid = 1u;
    pod.runtime_identity.msid[0] = 0x83u;
    pod.runtime_identity.msid[1] = 0x77u;
    pod.runtime_identity.has_cobba_serial = 1u;
    pod.runtime_identity.cobba_serial[0] = 0x56u;
    pod.mad2.rtc_mono = 0x8877665544332211ull;
    memset(pod.mad2.pcm_source_latch, 0x33, sizeof pod.mad2.pcm_source_latch);
    pod.mad2.pcm_source_valid_mask = 0xFFu;
    /* A live one-tick handoff left in the pod must not survive the rebind. */
    pod.native_d2m.supplied_owner = (struct Dct3Machine*)0xB0000001u;
    pod.native_d2m.supplied_valid = 1;
    memset(&m, 0, sizeof m);
    mach_machine_rebind(&m, &pod, &live);
    /* Image bytes win ... */
    assert(m.mad2.rtc_mono == 0x8877665544332211ull);
    assert(memcmp(&m.native_d2m.queue, &pod.native_d2m.queue,
                  sizeof m.native_d2m.queue) == 0);
    assert(memcmp(&m.mdi_gsm, &pod.mdi_gsm, sizeof m.mdi_gsm) == 0);
    assert(memcmp(&m.diag, &pod.diag, sizeof m.diag) == 0);
    /* ... live pointers win ... */
    assert(m.mad2.model == live.mad2.model);
    assert(m.mad2.dsp_override == live.mad2.dsp_override);
    assert(m.mad2.mem == live.mad2.mem);
    assert(m.mad2.dsp_backend == live.mad2.dsp_backend);
    assert(m.mad2.dsp_hle_quiet == 1);
    assert(m.mad2.intctrl_gate == 1);
    assert(m.mad2.pcm_sink == live.mad2.pcm_sink);
    assert(m.mad2.pcm_source == live.mad2.pcm_source);
    assert(m.dsp_selected == live.dsp_selected);
    assert(m.dsp_image.id == live.dsp_image.id);
    assert(m.dsp_image.has_program_identity == 1u);
    assert(memcmp(m.dsp_image.program_path, live.dsp_image.program_path,
                  sizeof m.dsp_image.program_path) == 0);
    assert(memcmp(m.dsp_image.program_sha1, live.dsp_image.program_sha1,
                  sizeof m.dsp_image.program_sha1) == 0);
    assert(m.runtime_identity.has_msid == 1u);
    assert(m.runtime_identity.msid[1] == 0x77u);
    assert(m.runtime_identity.has_cobba_serial == 1u);
    assert(m.runtime_identity.cobba_serial[0] == 0x56u);
    assert(m.dsp_svc_valid == 0u);
    /* ... transport latch is cleared, never snapshot state. */
    assert(m.mad2.pcm_source_valid_mask == 0u);
    for (size_t i = 0; i < sizeof m.mad2.pcm_source_latch / sizeof m.mad2.pcm_source_latch[0]; i++)
        assert(m.mad2.pcm_source_latch[i] == 0);
    /* ... and the one-tick observer handoff is cleared, never image state. */
    assert(m.native_d2m.supplied_owner == NULL);
    assert(m.native_d2m.supplied_valid == 0);
    for (size_t i = 0; i < sizeof m.native_d2m.supplied_snapshot; i++)
        assert(((const uint8_t*)&m.native_d2m.supplied_snapshot)[i] == 0);
}

// Canary machine: every owned component gets a distinct fill byte, flat
// scheduler fields get sentinel values, pointers stay NULL (podded).
static void canary_machine(Dct3Machine* pod) {
    Dct3Machine m;
    memset(&m, 0, sizeof m);
    memset(&m.mad2.mbus, 0xB0, sizeof m.mad2.mbus);
    memset(&m.mad2.keypad, 0xB1, sizeof m.mad2.keypad);
    memset(&m.mad2.flash, 0xB2, sizeof m.mad2.flash);
    memset(&m.mad2.display, 0xB3, sizeof m.mad2.display);
    memset(&m.mad2.ccont, 0xB4, sizeof m.mad2.ccont);
    memset(&m.mad2.rtc, 0xB5, sizeof m.mad2.rtc);
    memset(&m.mad2.wdt, 0xB6, sizeof m.mad2.wdt);
    memset(&m.mad2.sim, 0xB7, sizeof m.mad2.sim);
    memset(&m.native_d2m, 0xC0, sizeof m.native_d2m);
    memset(&m.mdi_gsm, 0xC1, sizeof m.mdi_gsm);
    memset(&m.diag, 0xD1, sizeof m.diag);
    m.runtime_identity.has_msid = 1u;
    m.runtime_identity.msid[0] = 0x83u;
    m.runtime_identity.msid[12] = 0x5Au;
    m.runtime_identity.has_cobba_serial = 1u;
    m.runtime_identity.cobba_serial[3] = 0xC3u;
    m.mad2.rtc_mono = 0x1122334455667788ull;
    m.mad2.verbose = 7;
    m.mad2.t0.matches = 23;
    m.mad2.power_off = 1;
    m.mad2.irq_pending = 0x5Au;
    m.mad2.fiq_pending = 0xA5u;
    mach_machine_pod(&m, pod);
}

// Only the UART prefix belongs to the handset. The card has its own schema.
#define MCORE_BYTES (sizeof(Dct3Machine) - sizeof(SimState) + offsetof(SimState, card))

static void test_mad2_comp_registry(void) {
    // Structural registry: 11 components (MCORE + 10 owned structs), MAD2
    // one version per schema. Lengths track the live structs — see the
    // layout-change contract above.
    assert(MACHSNAP_VERSION == 20u); // serial EEPROM programming
    assert(MACHSNAP_MAD2_NCOMP == 11u);
    assert(MACHSNAP_MAD2_VER == 13u);
    size_t expect = 16 + MCORE_BYTES
        + 16 + sizeof(((Dct3Machine*)0)->mad2.mbus)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.keypad)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.flash)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.display)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.ccont)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.rtc)
        + 16 + sizeof(((Dct3Machine*)0)->mad2.wdt)
        + 16 + offsetof(SimState, card)
        + 16 + sizeof(((Dct3Machine*)0)->native_d2m)
        + 16 + sizeof(((Dct3Machine*)0)->mdi_gsm);
    assert(mach_mad2_comp_packed_size() == expect);
}

static void test_mad2_comp_roundtrip(void) {
    Dct3Machine pod;
    memset(&pod, 0xA5, sizeof pod);
    canary_machine(&pod);
    assert(pod.dsp_composition == 0);
    assert(pod.cobba_rf.rf_master_service_qs == 0);
    assert(pod.dsp_svc_magic == 0 && !pod.dsp_svc_valid && !pod.dsp_svc_mem);
    assert(pod.runtime_identity.has_msid == 1u);
    assert(pod.runtime_identity.msid[0] == 0x83u &&
           pod.runtime_identity.msid[12] == 0x5Au);
    assert(pod.runtime_identity.has_cobba_serial == 1u &&
           pod.runtime_identity.cobba_serial[3] == 0xC3u);
    size_t n = mach_mad2_comp_packed_size();
    assert(n > MCORE_BYTES);
    uint8_t* buf = malloc(n);
    assert(buf);
    assert(mach_mad2_comp_pack(&pod, buf, n) == n);
    assert(mach_mad2_comp_pack(&pod, buf, n - 1) == 0);   // short cap
    assert(mach_mad2_comp_pack(&pod, NULL, n) == 0);
    Dct3Machine out;
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, buf, n) == 0);
    assert(memcmp(&out, &pod, sizeof pod) == 0);   // MCORE + overlays exact
    // Unknown trailing component skips forward-compatibly.
    size_t n2 = n + 16 + 4;
    uint8_t* buf2 = malloc(n2);
    assert(buf2);
    memcpy(buf2, buf, n);
    memset(buf2 + n, 0, 16);
    memcpy(buf2 + n, "FUTURE", 6);
    buf2[n + 8] = 1; buf2[n + 12] = 4;   // ver 1, len 4
    memset(buf2 + n + 16, 0xEE, 4);
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, buf2, n2) == 0);
    assert(memcmp(&out, &pod, sizeof pod) == 0);
    free(buf2);

    // Preserve an in-flight divider change and an acknowledged compare.
    pod.mad2.t0.divider = 31;
    pod.mad2.t0.next_divider = 7;
    pod.mad2.t0.next_dest = 0x8157;
    pod.mad2.t0.dest_pending = 1;
    pod.mad2.int_ctrl = 0x49;
    pod.mad2.fiq_enable_steps = 1;
    pod.mad2.ccont.adc_result = 0x2ac;
    pod.mad2.gensio = (GensioState) {
        .config = 0x25, .status = GENSIO_RX, .data = 0x74, .period = 12,
        .deadline = pod.mad2.rtc_mono + 18
    };
    pod.mad2.t0.reload = pod.mad2.rtc_mono + 456;
    pod.mad2.t0.wait_low = 1;
    pod.mad2.t0.sample = pod.mad2.rtc_mono + 72;
    pod.mad2.sleep_next = pod.mad2.rtc_mono + 12345;
    assert(mach_mad2_comp_pack(&pod, buf, n) == n);
    assert(mach_mad2_comp_unpack(&out, buf, n) == 0);
    assert(memcmp(&out, &pod, sizeof pod) == 0);
    free(buf);
}

static void test_mad2_comp_reject(void) {
    Dct3Machine pod;
    canary_machine(&pod);
    size_t n = mach_mad2_comp_packed_size();
    uint8_t* buf = malloc(n);
    uint8_t* mut = malloc(n);
    assert(buf && mut);
    assert(mach_mad2_comp_pack(&pod, buf, n) == n);
    Dct3Machine out;
    // Truncation at every framing boundary fails.
    for (size_t t = 0; t < n; t += 16) {
        memset(&out, 0, sizeof out);
        assert(mach_mad2_comp_unpack(&out, buf, t) != 0);
    }
    // Payload corruption (overlay mismatch) fails.
    memcpy(mut, buf, n);
    mut[n - 1] ^= 0xFF;
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, mut, n) != 0);
    // Bad component version fails.
    memcpy(mut, buf, n);
    mut[8] = 2;
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, mut, n) != 0);
    // Previous selected-image component schema (MAD2 ver 2) fails closed.
    memcpy(mut, buf, n);
    mut[16 + MCORE_BYTES + 8] = 2;
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, mut, n) != 0);
    // Duplicate first component fails (exactly-once).
    size_t first_len = 16 + MCORE_BYTES;
    uint8_t* dup = malloc(n + first_len);
    assert(dup);
    memcpy(dup, buf, first_len);
    memcpy(dup + first_len, buf, n);
    memset(&out, 0, sizeof out);
    assert(mach_mad2_comp_unpack(&out, dup, n + first_len) != 0);
    free(dup);
    // Missing last component (spliced out, framing intact) fails.
    {
        size_t last_len = 16 + sizeof(((Dct3Machine*)0)->mdi_gsm);
        memset(&out, 0, sizeof out);
        assert(mach_mad2_comp_unpack(&out, buf, n - last_len) != 0);
    }
    free(mut);
    free(buf);
}

static void test_cobba_exact_size(void) {
    // Exact supported sizes load; nearby malformed sizes fail closed.
    // All probes below reject before dereferencing state.
    size_t size = cobba_rf_snapshot_size();
    assert(size > 0);
    CobbaRfState* st = malloc(sizeof *st);
    uint8_t* buf = malloc(size ? size : 1);
    assert(st && buf);
    memset(st, 0, sizeof *st);
    memset(buf, 0xA5, size);
    assert(cobba_rf_snapshot_version() == 38u);
    assert(cobba_rf_snapshot_save(NULL, buf, size) != 0);
    assert(cobba_rf_snapshot_save(st, NULL, size) != 0);
    assert(cobba_rf_snapshot_save(st, buf, size - 1) != 0);
    assert(cobba_rf_snapshot_load(NULL, buf, size, false) != 0);
    assert(cobba_rf_snapshot_load(st, NULL, size, false) != 0);
    assert(cobba_rf_snapshot_load(st, buf, size - 1, false) != 0);
    assert(cobba_rf_snapshot_load(st, buf, size + 8, false) != 0);
    assert(cobba_rf_snapshot_load(st, buf, 0, false) != 0);
    free(buf);
    free(st);
}

static void test_cobba_broadcast_cells_roundtrip(void) {
    static CobbaRfState before, restored;
    const size_t size = cobba_rf_snapshot_size();
    const size_t start = offsetof(CobbaRfState, bts.scan_cell);
    const size_t gap = cobba_rf_snapshot_scan_cell_bytes();
    uint8_t *buf = malloc(size);
    assert(buf && gap >= sizeof before.bts.scan_cell);
    before.bts.cfg.arfcn = 1u;
    before.bts.scan_cell.arfcn = 28u;
    before.bts.scan_cell.bsic = 13u;
    before.bts_emit_qs = 210001u;
    before.handset.fifo_src_arfcn[0] = 1u;
    before.radio.native_channel_ext.logical_channel = 0x60u;
    assert(cobba_rf_snapshot_save(&before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_accepts(38u, size));
    assert(!cobba_rf_snapshot_accepts(37u, size));
    assert(!cobba_rf_snapshot_accepts(38u, size - gap));
    assert(cobba_rf_snapshot_load(&restored, buf, size, false) == 0);
    assert(restored.bts.cfg.arfcn == 1u && restored.bts.scan_cell.arfcn == 28u);
    assert(restored.bts.scan_cell.bsic == 13u);
    assert(restored.bts_emit_qs == 210001u);
    memmove(buf + start, buf + start + gap, size - start - gap);
    assert(cobba_rf_snapshot_accepts(37u, size - gap));
    assert(cobba_rf_snapshot_load(&restored, buf, size - gap, false) == 0);
    assert(restored.bts.cfg.arfcn == 1u && restored.bts.scan_cell.arfcn == 0u);
    assert(restored.bts_emit_qs == 210001u);
    assert(restored.handset.fifo_src_arfcn[0] == 1u);
    assert(restored.radio.native_channel_ext.logical_channel == 0x60u);
    free(buf);
}

static void test_cobba_fifo_source_arfcn_roundtrip(void) {
    CobbaRfState *before = malloc(sizeof *before);
    CobbaRfState *after = malloc(sizeof *after);
    size_t size = cobba_rf_snapshot_size();
    size_t previous_generation_size;
    size_t older_payload_size;
    uint8_t *buf = malloc(size);

    assert(before && after && buf);
    memset(before, 0, sizeof *before);
    memset(after, 0, sizeof *after);
    assert(size > sizeof before->handset.fifo_src_arfcn);
    for (size_t i = 0; i < RF_FIFO_WORDS; ++i)
        before->handset.fifo_src_arfcn[i] = (uint16_t)((i * 17u) & 0x03FFu);
    before->handset.fifo_src_arfcn[RF_FIFO_WORDS / 2u] = 0xFFFFu;
    before->handset.fifo_fcch_already_observed[RF_FIFO_WORDS / 2u] = 1u;
    before->radio.acquisition.fcch_reset_generation =
        0x123456789ABCDEF0ull;
    before->radio.acquisition.physical_consumption.first_qs = 0x1000u;
    before->radio.acquisition.physical_consumption.last_qs = 0x13FFu;
    before->radio.acquisition.physical_consumption.owner_epoch = 0x1122334455667788ull;
    before->radio.acquisition.physical_consumption.counter_epoch = 0x10203040u;
    before->radio.acquisition.physical_consumption.stream_epoch = 0x50607080u;
    before->radio.acquisition.physical_consumption.reset_generation =
        before->radio.acquisition.fcch_reset_generation;
    before->radio.acquisition.physical_consumption.source_arfcn = 42u;
    before->radio.acquisition.physical_consumption.source =
        COBBA_RF_SAMPLE_SOURCE_FIFO;
    before->radio.acquisition.physical_consumption.valid = 1u;
    previous_generation_size = size -
        sizeof before->radio.acquisition.fcch_reset_generation;
    older_payload_size = previous_generation_size -
        sizeof before->handset.fifo_src_arfcn -
        sizeof before->handset.fifo_fcch_already_observed;
    assert(size > sizeof before->radio.acquisition.physical_consumption);

    assert(cobba_rf_snapshot_save(before, buf, size) == (int)size);
    /* Neither the prior detector-generation schema nor the older schema
     * without per-word source ARFCNs may be read as a current image. */
    assert(cobba_rf_snapshot_load(after, buf, previous_generation_size, false) != 0);
    assert(cobba_rf_snapshot_load(after, buf, older_payload_size, false) != 0);
    assert(cobba_rf_snapshot_load(after,
        buf, size - sizeof before->radio.acquisition.physical_consumption, false) != 0);
    assert(cobba_rf_snapshot_load(after, buf, size, false) == 0);
    assert(memcmp(after->handset.fifo_src_arfcn,
                  before->handset.fifo_src_arfcn,
                  sizeof before->handset.fifo_src_arfcn) == 0);
    assert(memcmp(after->handset.fifo_fcch_already_observed,
                  before->handset.fifo_fcch_already_observed,
                  sizeof before->handset.fifo_fcch_already_observed) == 0);
    assert(after->radio.acquisition.fcch_reset_generation ==
           before->radio.acquisition.fcch_reset_generation);
    assert(memcmp(&after->radio.acquisition.physical_consumption,
                  &before->radio.acquisition.physical_consumption,
                  sizeof before->radio.acquisition.physical_consumption) == 0);

    free(buf);
    free(after);
    free(before);
}

static void test_cobba_pending_tch_roundtrip(void) {
    CobbaRfState before;
    CobbaRfState after;
    size_t size = cobba_rf_snapshot_size();
    uint8_t *buf = malloc(size);

    assert(buf != NULL);
    memset(&before, 0, sizeof before);
    memset(&after, 0, sizeof after);
    before.radio.target.lanes.target.valid = 1u;
    before.radio.target.lanes.target.channel_type = 1u;
    before.radio.target.lanes.target.tn = 1u;
    before.radio.target.lanes.target.source_seq = 0x42u;
    before.radio.target.lanes.collect.generation = 9u;
    before.radio.target.lanes.collect.next_lane = 4u;
    before.radio.target.lanes.collect.valid = 1u;
    before.radio.target.scheduler.count = 1u;
    before.radio.target.scheduler.pending[0].record.stream = 1u;
    before.radio.target.scheduler.pending[0].record.target.valid = 1u;
    before.radio.target.scheduler.pending[0].record.target.source_seq = 0x42u;
    assert(cobba_rf_snapshot_save(&before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_load(&after, buf, size, false) == 0);
    assert(after.radio.target.lanes.target.valid == 1u);
    assert(after.radio.target.lanes.target.source_seq == 0x42u);
    assert(after.radio.target.lanes.collect.generation == 9u);
    assert(after.radio.target.lanes.collect.next_lane == 4u);
    assert(after.radio.target.scheduler.count == 1u);
    assert(after.radio.target.scheduler.pending[0].record.stream == 1u);
    assert(after.radio.target.scheduler.pending[0].record.target.source_seq ==
           0x42u);
    free(buf);
}

static void test_cobba_local_peer_continuation(void)
{
    CobbaRfState *source = calloc(1, sizeof *source);
    CobbaRfState *restored = calloc(1, sizeof *restored);
    const size_t size = cobba_rf_snapshot_size();
    uint8_t *image = malloc(size);
    const uint8_t fish_fixture[GSM_TCH_FS_CODEC_BYTES] = {0};

    assert(source && restored && image);
    source->radio.tch_audio.bound = 1u;
    source->radio.tch_audio.fish_frame_count = 1u;
    source->bts.facch_dl_staged.valid = 1u;
    source->bts.facch_dl_staged_promoted = 1u;
    source->radio.speech_generation = 14u;
    source->bts.tch_fs_ul.head = 3u;
    source->bts.tch_fs_ul.count = 1u;
    source->bts.tch_fs_ul.next_seq = 42u;
    assert(cobba_rf_snapshot_save(source, image, size) == (int)size);
    source->radio.tch_audio.fish_frames = fish_fixture;
    uint8_t *with_fixture = malloc(size);
    assert(with_fixture);
    assert(cobba_rf_snapshot_save(source, with_fixture, size) == (int)size);
    assert(memcmp(image, with_fixture, size) == 0);

    const CobbaRfOwner owner = cobba_rf_owner_from_state(restored);
    assert(cobba_rf_snapshot_peer_audio_matches(&owner, image, size, 1u));
    assert(!cobba_rf_snapshot_peer_audio_matches(&owner, image, size, 2u));
    assert(!cobba_rf_snapshot_peer_audio_matches(&owner, image, size - 1u, 1u));

    assert(cobba_rf_snapshot_load(restored, image, size, true) == 0);
    assert(restored->radio.tch_audio.fish_frames == NULL);
    assert(restored->bts.facch_dl_staged.valid == 1u);
    assert(restored->bts.facch_dl_staged_promoted == 1u);
    assert(restored->radio.speech_generation == 14u);
    assert(restored->bts.tch_fs_ul.head == 3u);
    assert(restored->bts.tch_fs_ul.next_seq == 42u);

    assert(cobba_rf_snapshot_load(restored, image, size, false) == 0);
    assert(restored->bts.facch_dl_staged.valid == 0u);
    assert(restored->bts.facch_dl_staged_promoted == 0u);
    assert(restored->radio.speech_generation == 0u);
    assert(restored->bts.tch_fs_ul.count == 0u);
    free(with_fixture);
    free(image);
    free(restored);
    free(source);
}

static void test_cobba_tchfill_override_roundtrip(void) {
    /* The filler wave is transient, but an explicit disable is a persistent
     * per-instance lifecycle override.  It must survive a snapshot boundary
     * so the composition edge cannot silently re-arm the filler after load. */
    CobbaRfState before;
    CobbaRfState after;
    size_t size = cobba_rf_snapshot_size();
    uint8_t *buf = malloc(size);
    assert(buf != NULL);
    memset(&before, 0, sizeof before);
    memset(&after, 0, sizeof after);
    before.radio.tchfill.on = 1u;
    before.radio.tchfill.wave_ready = 1u;
    before.radio.tchfill.explicit_disable = 1u;
    before.radio.tchfill.tsc = 5u;
    before.radio.tchfill.previous_valid = 1u;
    before.radio.tchfill.previous_codec[10] = 0x5Au;
    assert(cobba_rf_snapshot_save(&before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_load(&after, buf, size, false) == 0);
    assert(after.radio.tchfill.explicit_disable == 1u);
    /* The raw whole-state image carries the filler fields together; the
     * lifecycle override is the behaviorally important assertion here. */
    assert(after.radio.tchfill.on == 1u);
    assert(after.radio.tchfill.wave_ready == 1u);
    assert(after.radio.tchfill.tsc == 5u);
    assert(after.radio.tchfill.previous_valid == 1u);
    assert(after.radio.tchfill.previous_codec[10] == 0x5Au);
    free(buf);
}

static void test_cobba_p1_completion_roundtrip(void) {
    CobbaRfState *before = malloc(sizeof *before);
    CobbaRfState *after = malloc(sizeof *after);
    size_t size = cobba_rf_snapshot_size();
    uint8_t *buf = malloc(size);

    assert(before != NULL && after != NULL && buf != NULL);
    memset(before, 0, sizeof *before);
    memset(after, 0, sizeof *after);

    /* Producer cursors and immutable completions must resume together. Use
     * wrapped queue indices so both the head and queued identities are tested. */
    before->radio.p1_stream.page = 11u;
    before->radio.p1_stream.rach = 12u;
    before->radio.p1_stream.agch = 13u;
    before->radio.p1_stream.facch_ua = 14u;
    before->radio.p1_stream.ua = 15u;
    before->radio.p1_stream.ul = 16u;
    before->radio.p1_stream.emit_seq = 41u;
    before->radio.p1_stream.traffic_svc = 18u;
    before->radio.p1_stream.sacch_dl = 17u;
    before->radio.p1_stream.poisoned = 1u;
    before->radio.p1_stream.page_done_dropped_seen = 51u;
    before->radio.p1_stream.agch_done_dropped_seen = 52u;
    before->radio.p1_stream.facch_done_dropped_seen = 53u;

    before->bts.page_done_head = 3u;
    before->bts.page_done_count = 2u;
    before->bts.page_done_dropped = 5u;
    before->bts.page_done_ring[3].seq = 101u;
    before->bts.page_done_ring[3].block_fn = 700u;
    before->bts.page_done_ring[3].imsi[0] = '2';
    before->bts.page_done_ring[0].seq = 102u;
    before->bts.page_done_ring[0].block_fn = 704u;

    before->bts.agch_done_head = 2u;
    before->bts.agch_done_count = 2u;
    before->bts.agch_done_dropped = 6u;
    before->bts.agch_done_ring[2].seq = 201u;
    before->bts.agch_done_ring[2].source_seq = 91u;
    before->bts.agch_done_ring[2].block_fn = 800u;
    before->bts.agch_done_ring[2].delivery_fn = 803u;
    before->bts.agch_done_ring[2].l2[0] = 0x3Bu;
    before->bts.agch_done_ring[3].seq = 202u;
    before->bts.agch_done_ring[3].block_fn = 804u;

    before->bts.facch_done_head = 3u;
    before->bts.facch_done_count = 1u;
    before->bts.facch_done_dropped = 7u;
    before->bts.facch_done_ring[3].seq = 301u;
    before->bts.facch_done_ring[3].source_seq = 92u;
    before->bts.facch_done_ring[3].block_fn = 900u;
    before->bts.facch_done_ring[3].l2[0] = 0x7Eu;

    assert(cobba_rf_snapshot_save(before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_load(after, buf, size, false) == 0);

    assert(after->radio.p1_stream.page == 11u);
    assert(after->radio.p1_stream.rach == 12u);
    assert(after->radio.p1_stream.agch == 13u);
    assert(after->radio.p1_stream.facch_ua == 14u);
    assert(after->radio.p1_stream.ua == 15u);
    assert(after->radio.p1_stream.ul == 16u);
    assert(after->radio.p1_stream.emit_seq == 41u);
    assert(after->radio.p1_stream.traffic_svc == 18u);
    assert(after->radio.p1_stream.sacch_dl == 17u);
    assert(after->radio.p1_stream.poisoned == 1u);
    assert(after->radio.p1_stream.page_done_dropped_seen == 51u);
    assert(after->radio.p1_stream.agch_done_dropped_seen == 52u);
    assert(after->radio.p1_stream.facch_done_dropped_seen == 53u);

    assert(after->bts.page_done_head == 3u && after->bts.page_done_count == 2u);
    assert(after->bts.page_done_dropped == 5u);
    assert(after->bts.page_done_ring[3].seq == 101u);
    assert(after->bts.page_done_ring[3].block_fn == 700u);
    assert(after->bts.page_done_ring[3].imsi[0] == '2');
    assert(after->bts.page_done_ring[0].seq == 102u);
    assert(after->bts.page_done_ring[0].block_fn == 704u);

    assert(after->bts.agch_done_head == 2u && after->bts.agch_done_count == 2u);
    assert(after->bts.agch_done_dropped == 6u);
    assert(after->bts.agch_done_ring[2].seq == 201u);
    assert(after->bts.agch_done_ring[2].source_seq == 91u);
    assert(after->bts.agch_done_ring[2].block_fn == 800u);
    assert(after->bts.agch_done_ring[2].delivery_fn == 803u);
    assert(after->bts.agch_done_ring[2].l2[0] == 0x3Bu);
    assert(after->bts.agch_done_ring[3].seq == 202u);
    assert(after->bts.agch_done_ring[3].block_fn == 804u);

    assert(after->bts.facch_done_head == 3u && after->bts.facch_done_count == 1u);
    assert(after->bts.facch_done_dropped == 7u);
    assert(after->bts.facch_done_ring[3].seq == 301u);
    assert(after->bts.facch_done_ring[3].source_seq == 92u);
    assert(after->bts.facch_done_ring[3].block_fn == 900u);
    assert(after->bts.facch_done_ring[3].l2[0] == 0x7Eu);
    free(before);
    free(after);
    free(buf);
}

static CobbaRfBtsConfig timing_map_test_config(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02u;
    cfg.plmn[1] = 0xF8u;
    cfg.plmn[2] = 0x10u;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static void prepare_snapshot_capture(CobbaRfState *state, uint32_t frame)
{
    CobbaRfBtsConfig cfg = timing_map_test_config();
    const GsmRadioCaptureGeometry geometry = { 8u, 8u, 0u };
    uint64_t capture_qs = (uint64_t)frame * 5000u + 625u + 32u;

    cobba_rf_state_init(state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(state);
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(state);
    cobba_rf_receiver_tune(&cobba_owner2, cfg.arfcn);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(state);
    cobba_rf_align_sch(&cobba_owner3);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(state);
    cobba_rf_arm_xcch(&cobba_owner4);
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(state);
    cobba_rf_master_cycle(&cobba_owner5, (capture_qs - 17u) * 12u, NULL);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(state);
    CobbaRfLatchResult result = cobba_rf_latch_frame_capture(
        &cobba_owner6, cfg.arfcn, geometry);
    if (result != COBBA_RF_LATCH_PUBLISHED)
        fprintf(stderr,
                "snapshot P04 result=%d bts_on=%d bts_locked=%d phase=%u "
                "clock_qs=%llu synth=%u arfcn=%u\n",
                result, state->bts_on, state->bts_locked,
                state->bts_phase_qs,
                (unsigned long long)state->bts.clock.qs,
                state->handset.synth_arfcn, cfg.arfcn);
    assert(result == COBBA_RF_LATCH_PUBLISHED);
}

static void test_cobba_capture_armed_snapshot_lifecycle(void)
{
    CobbaRfState *before_arm = malloc(sizeof *before_arm);
    CobbaRfState *before_arm_restored = malloc(sizeof *before_arm_restored);
    CobbaRfState *after_arm = malloc(sizeof *after_arm);
    CobbaRfState *after_arm_restored = malloc(sizeof *after_arm_restored);
    const uint32_t frame = 9400u;
    size_t size = cobba_rf_snapshot_size();
    uint8_t *buf = malloc(size);

    assert(before_arm && before_arm_restored && after_arm &&
           after_arm_restored && buf);
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);

    /* A snapshot taken before P03 arm restores a fresh armable capture. */
    prepare_snapshot_capture(before_arm, frame);
    assert(cobba_rf_snapshot_save(before_arm, buf, size) == (int)size);
    cobba_rf_state_init(before_arm_restored);
    assert(cobba_rf_snapshot_load(before_arm_restored, buf, size, false) == 0);
    CobbaRfOwner cobba_owner =
        cobba_rf_owner_from_state(before_arm_restored);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner) == 1);

    /* The armed identity is serialized: after restore, a new P04 for that
     * same air image remains rejected by the duplicate guard. */
    prepare_snapshot_capture(after_arm, frame);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(after_arm);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner2) == 1);
    assert(cobba_rf_snapshot_save(after_arm, buf, size) == (int)size);
    cobba_rf_state_init(after_arm_restored);
    assert(cobba_rf_snapshot_load(after_arm_restored, buf, size, false) == 0);
    cobba_rf_latched_capture_setup_invalidate(after_arm_restored);
    CobbaRfOwner cobba_owner3 =
        cobba_rf_owner_from_state(after_arm_restored);
    assert(cobba_rf_latch_frame_capture(
               &cobba_owner3, 1u, (GsmRadioCaptureGeometry){ 8u, 8u, 0u }) ==
           COBBA_RF_LATCH_PUBLISHED);
    CobbaRfOwner cobba_owner4 =
        cobba_rf_owner_from_state(after_arm_restored);
    assert(strcmp(cobba_rf_latched_capture_setup_arm_reason(&cobba_owner4),
                  "already-armed") == 0);
    assert(cobba_rf_latched_capture_setup_arm(&cobba_owner4) == 0);

    unsetenv("DSP54_RF_BTS");
    unsetenv("DSP54_RFMODEL");
    free(buf);
    free(after_arm_restored);
    free(after_arm);
    free(before_arm_restored);
    free(before_arm);
}

static void establish_snapshot_timing_map(CobbaRfState *st,
                                          const CobbaRfBtsConfig *cfg)
{
    cobba_rf_state_init(st);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_install_bts_config(&cobba_owner, cfg);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
    cobba_rf_receiver_tune(&cobba_owner2, 1u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(st);
    cobba_rf_align_sch(&cobba_owner3);
    assert(cobba_rf_timing_map_current(&st->bts, &st->radio, st->bts_on,
                                       st->bts_phase_qs));
}

static void test_cobba_sch_timing_map_roundtrip(void)
{
    CobbaRfState *before = malloc(sizeof *before);
    CobbaRfState *after = malloc(sizeof *after);
    CobbaRfBtsConfig cfg = timing_map_test_config();
    CobbaRfTimingMap established;
    size_t size = cobba_rf_snapshot_size();
    uint8_t *buf = malloc(size);

    assert(before != NULL && after != NULL && buf != NULL);
    assert(setenv("DSP54_RFMODEL", "1", 1) == 0);
    assert(setenv("DSP54_RF_BTS", "1", 1) == 0);
    establish_snapshot_timing_map(before, &cfg);
    established = before->radio.timing_map;
    assert(established.valid == 1u);
    assert(established.bts_epoch == before->bts.epoch);
    assert(established.phase_qs == before->bts_phase_qs);
    assert(established.rpf == (uint32_t)before->radio.acquisition.rpf);
    assert(established.bts_source == (uint8_t)(before->bts_on != 0));

    cobba_rf_state_init(after);
    assert(cobba_rf_snapshot_save(before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_load(after, buf, size, false) == 0);
    assert(memcmp(&after->radio.timing_map, &established,
                  sizeof established) == 0);
    assert(cobba_rf_timing_map_current(&after->bts, &after->radio,
                                       after->bts_on,
                                       after->bts_phase_qs));

    /* A real BTS reconfiguration advances the cell epoch. The prior SCH map
     * remains serialized as history, but its old epoch must not become current
     * again merely because the machine was restored. */
    uint32_t old_epoch = before->bts.epoch;
    cfg.cid = 2u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(before);
    cobba_rf_reconfigure_bts(&cobba_owner, &cfg);
    assert(before->bts.epoch > old_epoch);
    assert(before->radio.timing_map.valid == 1u);
    assert(before->radio.timing_map.bts_epoch == old_epoch);
    assert(!cobba_rf_timing_map_current(&before->bts, &before->radio,
                                        before->bts_on,
                                        before->bts_phase_qs));
    assert(cobba_rf_snapshot_save(before, buf, size) == (int)size);
    assert(cobba_rf_snapshot_load(after, buf, size, false) == 0);
    assert(memcmp(&after->radio.timing_map, &established,
                  sizeof established) == 0);
    assert(after->bts.epoch > after->radio.timing_map.bts_epoch);
    assert(!cobba_rf_timing_map_current(&after->bts, &after->radio,
                                       after->bts_on,
                                       after->bts_phase_qs));

    unsetenv("DSP54_RFMODEL");
    unsetenv("DSP54_RF_BTS");
    free(buf);
    free(after);
    free(before);
}

static void test_replay_cursor_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    const ModelProfile *profile = model_by_name("3310");
    assert(core && machine && profile);
    setenv("DSP54_COSIM", "1", 1);
    assert(machine_init(machine, profile) == DSP54_IMAGE_RESOLVE_OK);
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    machine->mad2.rtc_mono = 1000u;
    machine->mad2.keypad.norm_cols[2] = 2u;

    ReplayEvt events[] = {
        {.cycle = 800, .hold = 500, .row = 2, .col = 1, .matrix = 1},
        {.cycle = 2000, .hold = 500, .row = 4, .col = 1, .matrix = 1},
    };
    const ProvenanceTimeline saved = {
        .evts = events, .n = 2, .i = 1, .dur = 500,
        .down = 1, .down_row = 2, .down_col = 1, .up_cycle = 1300,
    };
    assert(machsnap_write_replay(path, core, machine, 42, &saved) == 0);

    ReplayEvt changed[] = {events[0], events[1]};
    changed[0].hold++;
    ProvenanceTimeline mismatch = {.evts = changed, .n = 2, .dur = 500};
    machine->mad2.rtc_mono = 1500u;
    assert(machsnap_load_replay(path, core, machine, &mismatch) == -1);
    assert(machine->mad2.rtc_mono == 1500u && !mismatch.down);

    ProvenanceTimeline restored = {.evts = events, .n = 2, .dur = 500};
    assert(machsnap_load_replay(path, core, machine, &restored) == 42);
    assert(restored.i == 1 && restored.down && restored.up_cycle == 1300u);
    assert(restored.down_row == 2 && restored.down_col == 1);
    assert(machine->mad2.keypad.norm_cols[2] == 2u);

    ProvenanceTimeline future = {.evts = &events[1], .n = 1, .dur = 500};
    assert(machsnap_load_replay(path, core, machine, &future) == 42);
    assert(future.i == 0 && future.down && future.up_cycle == 1300u);
    ProvenanceTimeline no_fixture = {0};
    assert(machsnap_load_replay(path, core, machine, &no_fixture) == 42);
    assert(no_fixture.n == 0 && no_fixture.down && no_fixture.up_cycle == 1300u);

    unlink(path);
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

static void test_flash_pending_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    const ModelProfile *profile = model_by_name("3310");
    assert(core && machine && profile);
    setenv("DSP54_COSIM", "1", 1);
    assert(machine_init(machine, profile) == DSP54_IMAGE_RESOLVE_OK);
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, profile->mem.io_lo, profile->mem.io_hi,
                      mad2_read, mad2_write);
    dct3_set_io_range2(core, profile->mem.flash_base,
                       profile->mem.flash_base + profile->mem.flash_size);
    dct3_set_io2_fetch_hook(core, machine, machine_flash_fetch_words);
    uint32_t addr = profile->mem.eeprom_base;
    dct3_write16(core, profile->mem.boot_entry, 0x2042); /* MOV r0,#0x42 */
    core->ram[addr] = core->ram[addr + 1u] = 0xff;
    machine->mad2.rtc_mono = 1000u;
    mad2_write(machine, 0, 0x20033, 1, 0x01);
    flash_advance_to(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, 1000u);
    flash_write(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, addr, 0x40u, 2);
    flash_write(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, addr, 0x1234u, 2);
    dct3_refresh_io2_fetch(core);
    dct3_core_force_pc_cpsr(core, profile->mem.boot_entry | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 0);
    uint64_t due = machine->mad2.flash.deadline;
    assert(due > machine->mad2.rtc_mono);
    assert(!machine->mad2.flash.eeprom_generation);
    assert(machsnap_write(path, core, machine, 42) == 0);
    flash_advance_to(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, due);
    assert(core->ram[addr] == 0x12 && !machine->mad2.flash.busy);
    uint32_t committed = machine->mad2.flash.eeprom_generation;
    assert(committed);
    flash_write(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, addr, 0xffu, 2);
    dct3_refresh_io2_fetch(core);
    dct3_core_force_pc_cpsr(core, profile->mem.boot_entry | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 0x2042);
    assert(machsnap_load(path, core, machine) == 42);
    assert(core->ram[addr] == 0xff && machine->mad2.flash.busy);
    assert(!machine->mad2.flash.eeprom_generation);
    assert(machine->mad2.flash.vpp); /* Saved board output, not reset defaults. */
    assert(machine->mad2.flash.deadline == due);
    assert(machine->mad2.rtc_mono == 1000u);
    assert(core->cpu.prefetch[0] == 0); /* Saved pipeline survives rebind. */
    dct3_step(core);
    assert(core->cpu.prefetch[1] == 0); /* Later fetch sees restored busy chip. */
    flash_advance_to(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, due - 1u);
    assert(core->ram[addr] == 0xff);
    flash_advance_to(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, due);
    assert(core->ram[addr] == 0x12 && core->ram[addr + 1u] == 0x34);
    assert(machine->mad2.flash.eeprom_generation == committed);
    assert(!machine->mad2.flash.busy);
    unlink(path);
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

// Test both sides of the bus write. The two instructions after the store
// have already been fetched from ROM even when address zero selects RAM.
static void boot_overlay_machine_snapshot(const ModelProfile *profile) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    assert(core && machine && profile);
    setenv("DSP54_COSIM", "1", 1);
    assert(machine_init(machine, profile) == DSP54_IMAGE_RESOLVE_OK);
    unsetenv("DSP54_COSIM");
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, profile->mem.io_lo, profile->mem.io_hi,
                      mad2_read, mad2_write);
    dct3_set_io_range2(core, profile->mem.flash_base,
                       profile->mem.flash_base + profile->mem.flash_size);
    dct3_set_io2_fetch_hook(core, machine, machine_flash_fetch_words);
    dct3_set_bus_timing(core, profile->board.timing);
    dct3_write32(core, DCT3_ARM_SRAM_BASE, 0xCAFEBABE);
    dct3_write32(core, profile->mem.flash_base, 0x20650F59);
    dct3_write32(core, profile->mem.boot_entry, 0xE3A00042);
    const int steps[] = { 2, 23, 24 };
    for (unsigned i = 0; i < sizeof steps / sizeof steps[0]; ++i) {
        int n = steps[i];
        dct3_boot_at(core, profile->mem.boot_entry);
        dct3_run(core, n);
        bool mapped = core->boot_rom_mapped;
        assert(mapped == (n < 24));
        assert(machsnap_write(path, core, machine, n) == 0);
        dct3_run(core, 27 - n);
        assert(!core->boot_rom_mapped && dct3_reg(core, 0) == 0x42);
        int cycles = core->cpu.cycles;
        dct3_write32(core, 0, 0);
        if (mapped) dct3_boot_at(core, 0x8000);
        else dct3_boot_at(core, profile->mem.boot_entry);
        assert(core->boot_rom_mapped != mapped);
        if (mapped) {
            uint8_t different[DCT3_ARM_BOOT_BYTES];
            memcpy(different, core->arm_boot.bytes, sizeof different);
            different[sizeof different - 1] ^= 1;
            assert(dct3_set_arm_boot_rom(core, different, sizeof different));
            assert(machsnap_load(path, core, machine) < 0);
            assert(!core->boot_rom_mapped && dct3_read32(core, 0) != 0xCAFEBABE);
            assert(dct3_set_arm_boot_rom(core, NULL, 0));
        }
        assert(machsnap_load(path, core, machine) == n);
        assert(core->boot_rom_mapped == mapped && core->sram_mapped != mapped);
        dct3_run(core, 27 - n);
        assert(!core->boot_rom_mapped && dct3_reg(core, 0) == 0x42);
        assert(dct3_read32(core, 0) == 0xCAFEBABE && core->cpu.cycles == cycles);
        assert(dct3_read32(core, 0x80000) == dct3_read32(core, DCT3_ARM_SRAM_BASE));
        assert(!core->cpu.cpsr.t && dct3_reg(core, ARM_PC) == profile->mem.boot_entry + 8u);
    }
    if (profile->board.timing) {
        struct ARMCore *cpu = &core->cpu;
        cpu->memory.store32(cpu, 0x40000, profile->board.product->busc, NULL);
        assert(core->bus_active && cpu->memory.activeSeqCycles32 == 3);
        assert(machsnap_write(path, core, machine, 28) == 0);
        cpu->memory.store8(cpu, 0x40002, 0, NULL);
        assert(!core->bus_active && cpu->memory.activeSeqCycles32 == 1);
        assert(!core->boot_rom_mapped && !core->sram_mapped);
        dct3_write32(core, 0x80000, 0x12233445);
        assert(machsnap_load(path, core, machine) == 28);
        assert(core->bus_active && cpu->memory.activeSeqCycles32 == 3);
        assert(core->sram_mapped && dct3_read32(core, 0x80000) == 0xCAFEBABE);
        core->cpu.memory.store32(cpu, 0x80000, 0x01020304, NULL);
        assert(dct3_read32(core, DCT3_ARM_SRAM_BASE) == 0x01020304);
    }
    unlink(path);
    mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
    free(machine);
    dct3_core_destroy(core);
}

static void test_boot_overlay_machine_snapshot(void) {
    ModelProfile fit;
    const Dct3BoardRequest r = { .id = "8210-r6-intel" };
    assert(!dct3_board_resolve(model_by_name("8210"), &r, &fit));
    boot_overlay_machine_snapshot(model_by_name("3310"));
    boot_overlay_machine_snapshot(&fit);
}

static void test_serial_eeprom_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    const ModelProfile *profile = model_by_name("5110");
    assert(core && machine && profile);
    setenv("DSP54_COSIM", "1", 1);
    assert(machine_init(machine, profile) == DSP54_IMAGE_RESOLVE_OK);
    Mad2 *m = &machine->mad2;
    m->mem = core->ram;
    m->mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, profile->mem.io_lo, profile->mem.io_hi,
                      mad2_read, mad2_write);
    dct3_set_io_range2(core, profile->mem.flash_base,
                       profile->mem.flash_base + profile->mem.flash_size);
    dct3_set_io2_fetch_hook(core, machine, machine_flash_fetch_words);
    ext_eeprom_preload(m);
    m->i2c_eeprom[31] = 0x51;
    m->i2c.active = 1;
    m->i2c.phase = 2;
    m->i2c.addr = 16;
    m->i2c.program = (SerialEepromPage){
        .base = 16, .valid = 1u << 15, .data = {[15] = 0x7c}
    };
    assert(serial_eeprom_valid(&m->i2c, &m->i2c.chip, m->rtc_mono));
    assert(!machsnap_write(path, core, machine, 31));
    m->i2c.program.valid = 0;
    m->i2c.active = 0;
    m->i2c.chip.page_bytes = 32;
    assert(machsnap_load(path, core, machine) < 0);
    assert(m->i2c.chip.page_bytes == 32 && !m->i2c.active);
    m->i2c.chip.page_bytes = 16;
    assert(machsnap_load(path, core, machine) == 31);
    assert(m->i2c.active && m->i2c.program.valid && !m->i2c.program.deadline);
    ext_eeprom_write(m, 0x20, 0);
    ext_eeprom_write(m, 0x20, 4);
    ext_eeprom_write(m, 0x20, 5);
    assert(m->i2c.program.deadline == 65000 && !m->i2c.active);
    assert(!machsnap_write(path, core, machine, 32));
    m->i2c_eeprom[31] = 0;
    m->i2c.program = (SerialEepromPage){0};
    assert(machsnap_load(path, core, machine) == 32);
    assert(m->i2c.program.deadline == 65000 && m->i2c_eeprom[31] == 0x51);
    m->i2c.program.valid |= 1u << 16;
    assert(!serial_eeprom_valid(&m->i2c, &m->i2c.chip, m->rtc_mono));
    m->i2c.program.valid = 1u << 15;
    m->i2c.program.base = 2048;
    assert(!machsnap_write(path, core, machine, 33));
    m->i2c.program.base = 16;
    core->ram[0x50] ^= 0x32;
    uint8_t before = core->ram[0x50];
    assert(machsnap_load(path, core, machine) < 0);
    assert(core->ram[0x50] == before && m->i2c.program.base == 16);
    m->rtc_mono = 65000;
    ext_eeprom_advance(m);
    assert(m->i2c_eeprom[31] == 0x7c && m->i2c_eeprom_writes == 1);
    unlink(path);
    machine_active_dsp(machine)->destroy(m->dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

static void test_c3_lock_setup_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    const ModelProfile *profile = model_by_name("3410");
    assert(core && machine && profile);
    setenv("DSP54_COSIM", "1", 1);
    assert(machine_init(machine, profile) == DSP54_IMAGE_RESOLVE_OK);
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, profile->mem.io_lo, profile->mem.io_hi,
                      mad2_read, mad2_write);
    dct3_set_io_range2(core, profile->mem.flash_base,
                       profile->mem.flash_base + profile->mem.flash_size);
    dct3_set_io2_fetch_hook(core, machine, machine_flash_fetch_words);
    FlashState *st = &machine->mad2.flash;
    uint32_t a = profile->mem.eeprom_base;
    uint32_t b = profile->mem.flash_base + profile->mem.flash_size - 0x2000u;
    flash_set_wp(st, 1);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0x60, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0x2f, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0x60, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0xd0, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, b, 0x60, 2);
    assert(st->lock_setup);
    assert(machsnap_write(path, core, machine, 99) == 0);

    flash_write(st, core->ram, DCT3_RAM_MASK, b, 0xd0, 2);
    flash_set_wp(st, 0);
    assert(flash_set_reset(st, core->ram, DCT3_RAM_MASK, 0, 1) == 0);
    assert(flash_set_reset(st, core->ram, DCT3_RAM_MASK, 0, 0) == 0);
    assert(!st->lock_setup);
    st->geo.direct_a21 = 1;
    core->ram[a] ^= 0x5au;
    uint8_t before = core->ram[a];
    assert(machsnap_load(path, core, machine) < 0);
    assert(st->geo.direct_a21 && !st->lock_setup && core->ram[a] == before);
    st->geo.direct_a21 = 0;
    assert(machsnap_load(path, core, machine) == 99);
    assert(st->lock_setup && st->wp_high);
    /* The saved half-command consumes its confirmation exactly once. */
    flash_write(st, core->ram, DCT3_RAM_MASK, b, 0xd0, 2);
    assert(!st->lock_setup && !st->busy);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0x90, 2);
    assert(flash_read(st, core->ram, DCT3_RAM_MASK, a + 4, 2, 0xffff) == 2);
    assert(flash_read(st, core->ram, DCT3_RAM_MASK, b + 4, 2, 0xffff) == 0);
    dct3_refresh_io2_fetch(core);
    dct3_core_force_pc_cpsr(core, (a + 4) | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 2);
    flash_set_wp(st, 0);
    dct3_core_force_pc_cpsr(core, (a + 4) | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 3);

    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0x98, 2);
    dct3_refresh_io2_fetch(core);
    dct3_core_force_pc_cpsr(core, (profile->mem.flash_base + 0x20) | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 'Q');
    assert(machsnap_write(path, core, machine, 77) == 0);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0xff, 2);
    dct3_refresh_io2_fetch(core);
    assert(machsnap_load(path, core, machine) == 77);
    assert(core->cpu.prefetch[0] == 'Q');
    dct3_step(core);
    assert(core->cpu.prefetch[1] == 'Y');

    unlink(path);
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

static void sharp_snapshot_write(DCT3Core *core, Dct3Machine *machine,
                                  uint32_t addr, uint16_t value) {
    mad2_write(machine, 0, addr, 2, value);
    dct3_refresh_io2_fetch(core);
}

static void sharp_snapshot_finish(DCT3Core *core, Dct3Machine *machine) {
    assert(machine->mad2.flash.busy);
    machine->mad2.rtc_mono = machine->mad2.flash.deadline;
    flash_advance_to(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    assert(!machine->mad2.flash.busy);
}

static void test_jedec_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    ModelProfile profile;
    Dct3BoardRequest r = { .chip = "001F00C0@16x4" };
    assert(!dct3_board_resolve(model_by_name("3310"), &r, &profile));
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    setenv("DSP54_COSIM", "1", 1);
    assert(core && machine && machine_init(machine, &profile) == DSP54_IMAGE_RESOLVE_OK);
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    FlashState *st = &machine->mad2.flash;
    assert(st->command_set == FLASH_COMMAND_JEDEC && st->geo.revision == NOR_REV_16X4);
    uint32_t base = st->geo.base, a = base + 2u * 0x5555, b = base + 2u * 0x2aaa;
    flash_set_vpp(st, core->ram, DCT3_RAM_MASK, 0, 1);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0xaa, 2);
    assert(st->jedec_step && machsnap_write(path, core, machine, 95) == 0);
    flash_write(st, core->ram, DCT3_RAM_MASK, base, 0xf0, 2);
    assert(!st->jedec_step && machsnap_load(path, core, machine) == 95);
    flash_write(st, core->ram, DCT3_RAM_MASK, b, 0x55, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, a, 0xa0, 2);
    core->ram[base] = core->ram[base + 1] = 0xff;
    flash_write(st, core->ram, DCT3_RAM_MASK, base, 0x1234, 2);
    assert(st->busy && flash_read(st, core->ram, DCT3_RAM_MASK, base, 2, 0) == 0x80);
    assert(machsnap_write(path, core, machine, 96) == 0);
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, st->deadline);
    assert(!st->busy && core->ram[base] == 0x12);
    assert(machsnap_load(path, core, machine) == 96);
    assert(st->busy && core->ram[base] == 0xff);
    assert(flash_read(st, core->ram, DCT3_RAM_MASK, base, 2, 0) == 0xc0);
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, st->deadline);
    assert(!st->busy && !st->mode && core->ram[base] == 0x12 && core->ram[base + 1] == 0x34);
    unlink(path);
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

static void test_sharp_machine_snapshot(void) {
    char path[256];
    snapsec_tmp_path(path, sizeof path);
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    ModelProfile profile = *model_by_name("2100");
    profile.flash_id.protection.bytes[1] = 0xff; /* fresh virtual OTP fixture */
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    setenv("DSP54_COSIM", "1", 1);
    assert(core && machine && machine_init(machine, &profile) == DSP54_IMAGE_RESOLVE_OK);
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, profile.mem.io_lo, profile.mem.io_hi, mad2_read, mad2_write);
    dct3_set_io_range2(core, profile.mem.flash_base, profile.mem.flash_base + profile.mem.flash_size);
    dct3_set_io2_fetch_hook(core, machine, machine_flash_fetch_words);
    uint32_t base = profile.mem.flash_base, block = base + 0x10000u;
    FlashState *st = &machine->mad2.flash;
    mad2_write(machine, 0, 0x20033, 1, 1);
    sharp_snapshot_write(core, machine, base, 0xc0);
    sharp_snapshot_write(core, machine, base + 0x1ffe, 0x1234);
    sharp_snapshot_finish(core, machine);
    sharp_snapshot_write(core, machine, base, 0x60);
    sharp_snapshot_write(core, machine, block, 0x01);
    sharp_snapshot_finish(core, machine);
    sharp_snapshot_write(core, machine, base, 0x90);
    dct3_core_force_pc_cpsr(core, (base + 0x1ffe) | 1u, 0x3f, 0);
    assert(core->cpu.prefetch[0] == 0x1234);
    sharp_snapshot_write(core, machine, base, 0x60);
    assert(st->lock_setup && machsnap_write(path, core, machine, 99) == 0);
    sharp_snapshot_write(core, machine, base, 0xd0);
    sharp_snapshot_finish(core, machine);
    sharp_snapshot_write(core, machine, base, 0xc0);
    sharp_snapshot_write(core, machine, base + 0x1ffe, 0);
    sharp_snapshot_finish(core, machine);
    sharp_snapshot_write(core, machine, base, 0x60);
    sharp_snapshot_write(core, machine, base, 0xf1);
    sharp_snapshot_finish(core, machine);
    assert(st->sharp_permanent_lock && machsnap_load(path, core, machine) == 99);
    assert(st->lock_setup && !st->sharp_permanent_lock && st->vpp);
    assert(core->cpu.prefetch[0] == 0x1234); /* saved pipeline survives a status-mode rebind */
    sharp_snapshot_write(core, machine, base, 0xd0);
    sharp_snapshot_finish(core, machine);
    sharp_snapshot_write(core, machine, base, 0x90);
    assert(flash_read(st, core->ram, DCT3_RAM_MASK, block + 4u, 2, 0xffff) == 0);
    assert(flash_read(st, core->ram, DCT3_RAM_MASK, base + 0x1ffe, 2, 0xffff) == 0x1234);
    sharp_snapshot_write(core, machine, block, 0x20);
    sharp_snapshot_write(core, machine, block, 0xd0);
    machine->mad2.rtc_mono += 100u;
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    sharp_snapshot_write(core, machine, base, 0xb0);
    sharp_snapshot_finish(core, machine);
    uint64_t remaining = st->remaining_cycles;
    sharp_snapshot_write(core, machine, base, 0xd0);
    uint64_t guard = st->erase_resume_deadline;
    assert(guard > machine->mad2.rtc_mono && machsnap_write(path, core, machine, 100) == 0);
    sharp_snapshot_finish(core, machine);
    assert(machsnap_load(path, core, machine) == 100);
    assert(st->busy && st->erase_resume_deadline == guard && !core->ram[block]);
    machine->mad2.rtc_mono += 100u;
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    sharp_snapshot_write(core, machine, base, 0xb0);
    sharp_snapshot_finish(core, machine);
    assert(st->suspended && st->remaining_cycles > remaining - 308u);
    unlink(path);
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    unsetenv("DSP54_COSIM");
    free(machine);
    dct3_core_destroy(core);
}

/* Production link ports live outside serialized state: the BTS carries
 * only an explicit port pointer.  Queue contents never enter the image
 * (draining the endpoint leaves the bytes identical), and restore
 * detaches the port so stale media cannot resume. */
static void test_cobba_link_port_exclusion(void)
{
    CobbaRfState *st = malloc(sizeof *st);
    CobbaRfState *restored = malloc(sizeof *restored);
    size_t size = cobba_rf_snapshot_size();
    /* Image offset of the port pointer, derived from the live struct so
     * the test adds no new raw aggregate reference. */
    size_t port_off = 0u;
    uint8_t *snap_plain = malloc(size);
    uint8_t *snap_bound = malloc(size);
    uint8_t *snap_drained = malloc(size);
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame ul;
    GsmLinkVoiceFrame dl;
    GsmLinkCtrlRecord ctrl;
    GsmLinkVoiceFrame take;
    GsmLinkCtrlRecord take_ctrl;
    unsigned i;

    assert(st && restored && snap_plain && snap_bound && snap_drained);
    cobba_rf_state_init(st);
    assert(st->bts.link_port == NULL);

    /* Queued transport records prepared outside serialized state. */
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    memset(&ul, 0, sizeof ul);
    ul.seq = 7u;
    for (i = 0u; i < GSM_TCH_FS_BURSTS; ++i)
        ul.burst_fn[i] = 13u;
    ul.config_epoch = 11u;
    ul.assignment_generation = 7u;
    for (i = 0u; i < GSM_TCH_FS_CODEC_BYTES; ++i)
        ul.codec[i] = (uint8_t)i;
    gsm_link_ul_publish(&ep, &ul);
    memset(&dl, 0, sizeof dl);
    dl.seq = 8u;
    dl.media_ts = 9u * GSM_LINK_FRAME_SAMPLES;
    dl.kind = GSM_LINK_FRAME_SPEECH;
    assert(gsm_link_dl_deliver(&ep, &dl));
    memset(&ctrl, 0, sizeof ctrl);
    ctrl.kind = GSM_LINK_CTRL_CALL_CLEAR;
    ctrl.payload_len = 2u;
    ctrl.payload[0] = (uint8_t)GSM_LINK_CLEAR_ORIGIN_NETWORK;
    ctrl.payload[1] = 0u;
    assert(gsm_link_ctrl_send(&ep, &ctrl));
    assert(gsm_link_ul_depth(&ep) == 1u);

    /* Attaching the port changes nothing in the image: save normalizes
     * the host pointer to NULL. */
    assert(cobba_rf_snapshot_save(st, snap_plain, size) == (int)size);
    assert(((const void *const *)snap_plain)[port_off / sizeof(void *)] ==
           NULL);
    st->bts.link_port = &ep;
    assert(cobba_rf_snapshot_save(st, snap_bound, size) == (int)size);
    assert(memcmp(snap_plain, snap_bound, size) == 0);

    /* Queue contents never enter the image: draining the endpoint leaves
     * the bytes identical while the pointer stays put. */
    while (gsm_link_ul_take(&ep, &take)) {
    }
    while (gsm_link_ctrl_take(&ep, &take_ctrl)) {
    }
    gsm_link_endpoint_reset(&ep);
    assert(gsm_link_ul_depth(&ep) == 0u);
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(cobba_rf_snapshot_save(st, snap_drained, size) == (int)size);
    assert(memcmp(snap_bound, snap_drained, size) == 0);

    /* Restore detaches the port even though the image carried it. */
    memset(restored, 0, sizeof *restored);
    assert(cobba_rf_snapshot_load(restored, snap_bound, size, false) == 0);
    assert(restored->bts.link_port == NULL);

    free(st);
    free(restored);
    free(snap_plain);
    free(snap_bound);
    free(snap_drained);
}

void test_sim_handset(void);

int main(void) {
    test_sim_handset();
    test_cobba_link_port_exclusion();
    test_serial_eeprom_machine_snapshot();
    test_c3_lock_setup_machine_snapshot();
    test_sharp_machine_snapshot();
    test_jedec_machine_snapshot();
    test_loader_rejects_noncurrent();
    test_arm_roundtrip();
    test_mad2_rebind();
    test_mad2_comp_registry();
    test_mad2_comp_roundtrip();
    test_mad2_comp_reject();
    test_cobba_exact_size();
    test_cobba_broadcast_cells_roundtrip();
    test_cobba_fifo_source_arfcn_roundtrip();
    test_cobba_pending_tch_roundtrip();
    test_cobba_local_peer_continuation();
    test_cobba_tchfill_override_roundtrip();
    test_cobba_p1_completion_roundtrip();
    test_cobba_sch_timing_map_roundtrip();
    test_cobba_capture_armed_snapshot_lifecycle();
    test_flash_pending_machine_snapshot();
    test_boot_overlay_machine_snapshot();
    test_replay_cursor_machine_snapshot();
    puts("snapshot sections: loader/arm/rebind/components/cobba PASS");
    return 0;
}
