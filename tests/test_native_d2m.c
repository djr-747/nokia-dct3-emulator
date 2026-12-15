// Native D2M observer characterization (ownership slice 3.3: the observer
// instance lives in Dct3Machine; entry points take the machine).
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "harness/d2m_observe.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "mad2/cobba.h"
#include "dsp/mdi/mdi.h"

static GsmBtsRxAssignment g_assignment;

static unsigned g_fake_reads;
static uint32_t g_fake_tail;
static uint32_t g_fake_head;
static uint32_t g_fake_ram_tail;
static uint32_t g_fake_ram_head;

static int fake_dsp_read(void *ctx, const DspHostServices *svc, uint32_t addr,
                         int size, uint32_t ram_value, uint32_t *out)
{
    (void)ctx; (void)svc;
    assert(size == 2);
    assert(g_fake_reads < 2);
    if (addr == 0x101C8u) {
        assert(ram_value == g_fake_ram_tail);
        *out = g_fake_tail;
    } else if (addr == 0x101CAu) {
        assert(ram_value == g_fake_ram_head);
        *out = g_fake_head;
    } else {
        assert(!"unexpected HPI read");
    }
    g_fake_reads++;
    return 1;
}

static const DspOps g_fake_dsp = {
    .name = "native-d2m-test",
    .read = fake_dsp_read,
};

static const ModelProfile g_fake_model = { 0 };

/* The focused observer test has no MAD2 bus/model.  Production builds route
 * this call to the C54x HPI backend; this stub preserves the direct shadow
 * fixture used here. */
uint32_t mad2_read(void *ctx, uint32_t pc, uint32_t addr, int size,
                   uint32_t ram_value)
{
    (void)ctx; (void)pc; (void)addr; (void)size;
    return ram_value;
}

/* The focused observer test has no machine. The observer under test calls the
 * dispatch projector; stub it to return empty services (the fake backend
 * above ignores both arguments, as production backends ignore the parts they
 * don't need). The real projector is covered by the boot_trace guard runs. */
void *machine_dsp_ctx(Mad2 *m, const DspOps *dsp)
{
    (void)m; (void)dsp;
    return NULL;
}

DspHostServices machine_dsp_services(Dct3Machine *mach)
{
    DspHostServices svc;
    (void)mach;
    memset(&svc, 0, sizeof svc);
    return svc;
}

int cobba_rf_bts_rx_assignment_state(CobbaRfOwner *o, GsmBtsRxAssignment *out)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    (void)bts; (void)radio; (void)handset; (void)obs; (void)bts_on; (void)bts_phase_qs; (void)ctsi_oracle; (void)ctsi_bcch_sch; (void)log_on; (void)lcg; if (!out) return 0;
    *out = g_assignment;
    return g_assignment.valid != 0;
}

static CobbaRfState g_test_rf_state;

static void init_machine(Dct3Machine *mach, uint8_t *mem)
{
    Mad2 *m = &mach->mad2;
    memset(mach, 0, sizeof *mach);
    memset(mem, 0, 0x20000);
    m->mem = mem;
    m->mem_mask = 0x1FFFFu;
    m->fw.mdircv_q = 0x10100u;
    m->fw.mdircv_head = 0x101CAu;
    m->fw.mdircv_tail = 0x101C8u;
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0x80u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x80u);
    memset(&g_assignment, 0, sizeof g_assignment);
    g_assignment.valid = g_assignment.locked = g_assignment.config_frozen = 1;
    g_assignment.generation = 7;
    g_assignment.config_epoch = 11;
    g_assignment.native_config_epoch = 13;
    g_assignment.arfcn = 1;
    g_assignment.bsic = 5;
    g_assignment.channel_type = 8;
    g_assignment.tn = 1;
    g_assignment.subslot = 0;
    g_assignment.tsc = 5;
}

static void append(uint8_t *mem, uint32_t mask, uint16_t *tail,
                   uint8_t op, const uint8_t *body, unsigned len)
{
    unsigned words = 1u + (len + 1u) / 2u;
    uint16_t p = *tail;
    mdi_w16be(mem, mask, 0x10100u + (uint32_t)(p - 0x80u) * 2u,
              (uint16_t)(((uint16_t)len << 8) | op));
    for (unsigned i = 0; i < len; ++i) {
        uint16_t q = p;
        for (unsigned k = 0; k < 1u + i / 2u; ++k)
            q = mdi_d2m_index_next(q);
        uint32_t a = 0x10100u + (uint32_t)(q - 0x80u) * 2u;
        mem[a & mask] = (i & 1u) ? mem[a & mask] : body[i];
        if (i & 1u) mem[(a + 1u) & mask] = body[i];
    }
    for (unsigned k = 0; k < words; ++k) p = mdi_d2m_index_next(p);
    *tail = p;
    mdi_w16be(mem, mask, 0x101C8u, p);
}

static void test_tail_head_and_wrap(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000]; uint8_t body[33]; NativeD2mReport r;
    uint16_t tail;
    memset(body, 0x2B, sizeof body);
    body[0] = 0x80; body[1] = 5; body[3] = 0; body[4] = 0x1E; body[5] = 0x4B;
    body[6] = 0; body[7] = 1; body[10] = 1; body[11] = 0x73; body[12] = 1;
    init_machine(&mach, mem);
    /* Live ROM6 PROM contents occupy the cursor cells before the firmware
     * initializes MDIRCV. No ring exists yet and no report may be credited. */
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0x8081u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x0060u);
    native_d2m_observer_poll(&mach);
    assert(!mach.native_d2m.initialized && !mach.native_d2m.poisoned);
    assert(native_d2m_observer_pop(&mach, &r) == 0);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0x80u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x80u);
    native_d2m_observer_poll(&mach); /* prime; no pre-existing record is observed */
    tail = 0x80u; append(mem, m->mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 0); /* no MCU drain yet */
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 1);
    assert(r.head_advanced && r.op == 0x80 && r.len == 33 && r.body[11] == 0x73);
    assert(r.assignment_valid && r.config_valid && r.native_config_valid);
    assert(r.channel_type == 8u && r.channel_type_valid);
    assert(r.tn == 1u && r.tn_valid && r.subslot == 0u &&
           r.subslot_valid);
    assert(native_d2m_observer_pop(&mach, &r) == 0); /* duplicate head is ignored */

    /* FACCH D2M records retain the frozen TCH/F receiver identity.  Type 1
     * is a real GSM channel type, not an invalid gap below SDCCH/4. */
    init_machine(&mach, mem);
    g_assignment.channel_type = 1u;
    g_assignment.subslot = 0u;
    native_d2m_observer_poll(&mach);
    tail = 0x80u;
    append(mem, m->mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 1);
    assert(r.assignment_valid && r.config_valid && r.native_config_valid);
    assert(r.channel_type == 1u && r.channel_type_valid);
    assert(r.tn == 1u && r.tn_valid && r.subslot == 0u &&
           r.subslot_valid);

    /* A record straddling E3->80 is copied and published exactly once. */
    init_machine(&mach, mem);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0xE2u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0xE2u);
    native_d2m_observer_poll(&mach);
    tail = 0xE2u; append(mem, m->mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 0);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 1 && r.body[0] == 0x80);
}

static void test_stale_and_overflow_fail_closed(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000]; uint8_t body[1] = { 0xAA };
    uint16_t tail; NativeD2mReport r;
    init_machine(&mach, mem);
    native_d2m_observer_poll(&mach);
    tail = 0x80;
    append(mem, m->mem_mask, &tail, 0x90, body, 1);
    /* Move the consumer past an unobserved producer descriptor: ambiguity is
     * rejected rather than exposing stale bytes. */
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 0);
    assert(mach.native_d2m.poisoned);
    /* Poison remains latched and cannot be cleared by a later duplicate. */
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x80);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 0);
}

static void test_aligned_cursor_reads_once(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000];

    init_machine(&mach, mem);
    /* Make the shadow values intentionally differ from the live HPI values so
     * the test checks both the callback's ram_value and the returned cursors. */
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x1234u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0x5678u);
    g_fake_ram_tail = 0x1234u;
    g_fake_ram_head = 0x5678u;
    g_fake_tail = 0x82u;
    g_fake_head = 0x84u;
    g_fake_reads = 0;
    m->model = &g_fake_model;
    m->dsp_override = &g_fake_dsp;
    mach.dsp_selected = &g_fake_dsp; // observer dispatch reads the machine selection (10A-14)

    native_d2m_observer_poll(&mach);
    assert(g_fake_reads == 2); /* one backend read per aligned cursor word */
    assert(mach.native_d2m.initialized);
    assert(mach.native_d2m.scan_cursor == 0x82u);
    assert(mach.native_d2m.last_head == 0x84u);
    assert(!mach.native_d2m.poisoned);
}

static void test_supplied_snapshot_avoids_backend_reads(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000];
    MdiCursorSnapshot sample;

    init_machine(&mach, mem);
    m->model = &g_fake_model;
    m->dsp_override = &g_fake_dsp;
    mach.dsp_selected = &g_fake_dsp; // observer dispatch reads the machine selection (10A-14)
    memset(&sample, 0, sizeof sample);
    sample.valid = 1u;
    sample.rcv_tail = 0x82u;
    sample.rcv_head = 0x84u;
    g_fake_reads = 0;
    native_d2m_observer_supply_snapshot(&mach, &sample);
    native_d2m_observer_poll(&mach);
    assert(g_fake_reads == 0);
    assert(mach.native_d2m.initialized);
    assert(mach.native_d2m.scan_cursor == 0x82u);
    assert(mach.native_d2m.last_head == 0x84u);
}

static void test_mcu_snapshot_cannot_replace_backend(void)
{
    Dct3Machine mach;
    uint8_t mem[0x20000];
    MdiCursorSnapshot sample = { .rcv_tail = 0x80u, .rcv_head = 0x80u,
                                 .valid = 1u };

    init_machine(&mach, mem);
    mach.mad2.model = &g_fake_model;
    mach.dsp_selected = &g_fake_dsp;
    g_fake_ram_tail = g_fake_ram_head = 0x80u;
    g_fake_tail = g_fake_head = 0xC8u;
    for (unsigned i = 0; i < 2u; ++i) {
        g_fake_reads = 0;
        native_d2m_observer_poll_snapshot(&mach, &sample);
        assert(g_fake_reads == 2u);
        assert(mach.native_d2m.scan_cursor == 0xC8u);
        assert(mach.native_d2m.last_head == 0xC8u);
        assert(!mach.native_d2m.poisoned);
        assert(mach.native_d2m.next_sequence == 0u);
    }

    /* A supplied live sample still wins over both the stale RAM sample and
     * backend reads. No record can be credited merely by changing views. */
    sample.rcv_tail = sample.rcv_head = 0xC8u;
    native_d2m_observer_supply_snapshot(&mach, &sample);
    sample.rcv_tail = sample.rcv_head = 0x80u;
    g_fake_reads = 0;
    native_d2m_observer_poll_snapshot(&mach, &sample);
    assert(g_fake_reads == 0u && !mach.native_d2m.poisoned);
    assert(!mach.native_d2m.supplied_valid);

    /* RAM-owned rings retain the shared scheduler sample optimization. */
    init_machine(&mach, mem);
    sample.rcv_tail = sample.rcv_head = 0xC8u;
    native_d2m_observer_poll_snapshot(&mach, &sample);
    assert(mach.native_d2m.scan_cursor == 0xC8u);
    assert(mach.native_d2m.last_head == 0xC8u);
    assert(g_fake_reads == 0u);
}

static void test_supplied_snapshot_consumed_once(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000];
    MdiCursorSnapshot sample;

    init_machine(&mach, mem);
    m->model = &g_fake_model;
    m->dsp_override = &g_fake_dsp;
    mach.dsp_selected = &g_fake_dsp; // observer dispatch reads the machine selection (10A-14)
    memset(&sample, 0, sizeof sample);
    sample.valid = 1u;
    sample.rcv_tail = 0x82u;
    sample.rcv_head = 0x84u;
    native_d2m_observer_supply_snapshot(&mach, &sample);
    assert(mach.native_d2m.supplied_valid == 1);
    assert(mach.native_d2m.supplied_owner == &mach);
    native_d2m_observer_poll(&mach);
    assert(mach.native_d2m.supplied_valid == 0);   // consumed exactly once
}

static void test_supplied_snapshot_invalidate(void)
{
    Dct3Machine mach;
    uint8_t mem[0x20000];
    MdiCursorSnapshot sample;

    init_machine(&mach, mem);
    memset(&sample, 0, sizeof sample);
    sample.valid = 1u;
    native_d2m_observer_supply_snapshot(&mach, &sample);
    assert(mach.native_d2m.supplied_valid == 1);
    native_d2m_observer_invalidate_snapshot(&mach);
    assert(mach.native_d2m.supplied_valid == 0);
}

static void test_two_machine_handoff_isolation(void)
{
    Dct3Machine a, b;
    uint8_t mema[0x20000], memb[0x20000];
    MdiCursorSnapshot sample;

    /* Two machines share no handoff state: supplying to A leaves B clean,
     * and each consumes only its own sample (slice 3.3 isolation: the owner
     * identity is the machine itself). */
    init_machine(&a, mema);
    init_machine(&b, memb);
    a.mad2.model = &g_fake_model;
    a.mad2.dsp_override = &g_fake_dsp;
    a.dsp_selected = &g_fake_dsp; // observer dispatch reads the machine selection (10A-14)
    b.mad2.model = &g_fake_model;
    b.mad2.dsp_override = &g_fake_dsp;
    memset(&sample, 0, sizeof sample);
    sample.valid = 1u;
    sample.rcv_tail = 0x82u;
    sample.rcv_head = 0x84u;
    native_d2m_observer_supply_snapshot(&a, &sample);
    assert(a.native_d2m.supplied_valid == 1);
    assert(b.native_d2m.supplied_valid == 0);
    assert(b.native_d2m.supplied_owner == NULL);
    /* B's own poll path works (backend fixture) without touching A's sample. */
    mdi_w16be(memb, b.mad2.mem_mask, b.mad2.fw.mdircv_tail, 0x1234u);
    mdi_w16be(memb, b.mad2.mem_mask, b.mad2.fw.mdircv_head, 0x5678u);
    g_fake_ram_tail = 0x1234u;
    g_fake_ram_head = 0x5678u;
    g_fake_tail = 0x83u;
    g_fake_head = 0x85u;
    g_fake_reads = 0;
    native_d2m_observer_poll(&b);   // B falls through to its own path
    assert(b.native_d2m.supplied_valid == 0);
    assert(a.native_d2m.supplied_valid == 1);   // A untouched by B's poll
    native_d2m_observer_poll(&a);
    assert(a.native_d2m.supplied_valid == 0);
    assert(a.native_d2m.scan_cursor == 0x82u);
    /* B can hold its own sample afterwards, independent of A. */
    sample.rcv_tail = 0x90u;
    native_d2m_observer_supply_snapshot(&b, &sample);
    assert(b.native_d2m.supplied_valid == 1);
    assert(b.native_d2m.supplied_owner == &b);
    assert(a.native_d2m.supplied_valid == 0);
}

static uint8_t passive_hpi[0x20000];

static bool fake_observe_d2m_word(const void *ctx, uint32_t addr, uint16_t *out)
{
    (void)ctx;
    assert(addr >= 0x10100u && addr <= 0x101CAu);
    *out = mdi_r16be(passive_hpi, 0x1FFFFu, addr);
    return true;
}

static void test_passive_backend_ring(void)
{
    static const DspOps ops = {
        .read = fake_dsp_read,
        .observe_d2m_word = fake_observe_d2m_word,
    };
    Dct3Machine mach;
    uint8_t mem[0x20000];
    const uint8_t body[] = {0x13, 0x42, 0x87};
    NativeD2mReport report;
    uint16_t tail = 0xE3u;

    init_machine(&mach, mem);
    mach.mad2.model = &g_fake_model;
    mach.dsp_selected = &ops;
    memset(passive_hpi, 0, sizeof passive_hpi);
    mdi_w16be(passive_hpi, mach.mad2.mem_mask, mach.mad2.fw.mdircv_head, tail);
    mdi_w16be(passive_hpi, mach.mad2.mem_mask, mach.mad2.fw.mdircv_tail, tail);
    g_fake_reads = 0;
    native_d2m_observer_poll(&mach);
    append(passive_hpi, mach.mad2.mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &report) == 0);
    mdi_w16be(passive_hpi, mach.mad2.mem_mask, mach.mad2.fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &report) == 1);
    assert(report.op == 0x80u && report.len == sizeof body);
    assert(memcmp(report.body, body, sizeof body) == 0);
    assert(g_fake_reads == 0);
}

static void stage_tch_ledger(Dct3Machine *mach)
{
    GsmBtsTrafficAssignmentState *ledger =
        &mach->cobba_rf.bts.traffic_assignment;

    ledger->pub.pending = 1u;
    ledger->pub.physically_delivered = 1u;
    ledger->pub.serving_assignment_generation = 7u;
    ledger->pub.cfg_epoch = 11u;
    ledger->target.valid = ledger->target.locked =
        ledger->target.config_frozen = 1u;
    ledger->target.channel_type = 1u;
    ledger->target.subslot = 0u;
    ledger->target.tn = 1u;
    ledger->target.tsc = 5u;
    ledger->target.arfcn = 1u;
    ledger->target.bsic = 5u;
    ledger->target.native_config_epoch = 17u;
}

static void test_tch_burst_snapshots_target_ledger(void)
{
    Dct3Machine mach; Mad2 *m = &mach.mad2;
    uint8_t mem[0x20000]; uint8_t body[33]; NativeD2mReport r;
    uint16_t tail;
    memset(body, 0x2B, sizeof body);
    body[0] = 0xB0; body[1] = 5; body[3] = 0; body[4] = 0x1E; body[5] = 0x4B;
    body[6] = 0; body[7] = 1; body[10] = 1; body[11] = 0x73; body[12] = 1;
    /* Serving stays SDCCH (pre-promote); the ledger holds the TCH target.
     * A TCH-tagged burst must snapshot its own plane, not serving. */
    init_machine(&mach, mem);
    stage_tch_ledger(&mach);
    native_d2m_observer_poll(&mach);
    tail = 0x80u;
    append(mem, m->mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 1);
    assert(r.body[0] == 0xB0);
    assert(r.assignment_generation == 7u && r.config_epoch == 11u);
    assert(r.native_config_epoch == 17u && r.native_config_valid);
    assert(r.channel_type == 1u && r.channel_type_valid);
    assert(r.tn == 1u && r.subslot == 0u && r.tsc == 5u);
    assert(r.arfcn == 1u && r.bsic == 5u);
    /* An SDCCH-tagged burst under the same ledger still sees serving. */
    init_machine(&mach, mem);
    stage_tch_ledger(&mach);
    body[0] = 0x80;
    native_d2m_observer_poll(&mach);
    tail = 0x80u;
    append(mem, m->mem_mask, &tail, 0x80u, body, sizeof body);
    native_d2m_observer_poll(&mach);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, tail);
    native_d2m_observer_poll(&mach);
    assert(native_d2m_observer_pop(&mach, &r) == 1);
    assert(r.channel_type == 8u && r.native_config_epoch == 13u);
}

int main(void)
{
    test_tch_burst_snapshots_target_ledger();
    test_tail_head_and_wrap();
    test_stale_and_overflow_fail_closed();
    test_aligned_cursor_reads_once();
    test_passive_backend_ring();
    test_supplied_snapshot_avoids_backend_reads();
    test_mcu_snapshot_cannot_replace_backend();
    test_supplied_snapshot_consumed_once();
    test_supplied_snapshot_invalidate();
    test_two_machine_handoff_isolation();
    puts("native_d2m: tail/pending/head, wrap, no-drain, stale/poison, aligned/supplied-read, consume-once, invalidate, two-machine PASS");
    return 0;
}
