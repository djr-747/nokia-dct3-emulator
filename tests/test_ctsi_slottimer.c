/* CTSI contracts: ROM4 relative timer and ROM5/6 fine counter.
 *
 * Port 0x0E is the frame-period surface (4999 -> 5000 qs); a write arms the
 * shared one-shot compare when idle, and the expiry re-arms from the live
 * latch iff no port-0x0F write intervened (generation-guarded).  Port 0x0F
 * keeps its exact historical one-shot behavior.
 *
 * Drives the REAL production paths: c54x_port_write for arming and the
 * slottimer expiry service (via the DSP54_TEST_HOOKS seam) for delivery,
 * against a bare DSP core (IMR=0: INT2 edges latch IFR bit2 without
 * vectoring, so no firmware image is needed).
 *
 * Negative control (reverted bridge: no periodic edges) runs as a SEPARATE
 * process — bridge env lookups memoize per process — via
 * CTSI_SLOTTIMER_KNOBOFF=1 + DSP54_CTSI_P0E_PERIODIC=0 (see Makefile).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "models/model.h"
#include "mad2/cobba.h"
#include "dsp54_test_device.h"
#include "dsp54_bridge_internal.h"

extern const ModelProfile model_5110;

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

struct slot_fixture {
    Dct3Machine mach;
    Mad2 *m;
    Dsp54BridgeCtx *ctx;
    CobbaRfState rf;
};

static void fixture_init(struct slot_fixture *f, uint64_t rtc,
                         uint64_t dsp_steps)
{
    memset(f, 0, sizeof *f);
    machine_init(&f->mach, &model_5110);
    f->m = &f->mach.mad2;
    f->ctx = (Dsp54BridgeCtx *)f->m->dsp_backend;
    dsp54_bridge_activate_ctx(f->ctx);
    f->ctx->dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM4_PROGRAM);
    f->ctx->dsp_run = 1;
    f->ctx->slottimer_knob = 1;
    f->ctx->slottimer_scale = 12;
    f->ctx->cmdlevel_knob = 1;
    f->ctx->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    f->ctx->selected_image_protocol_valid = 1u;
    f->ctx->tick_svc.clock.rtc_mono = rtc;
    f->ctx->tick_svc.clock.dsp_steps = dsp_steps;
    dsp54_hpi_write(f->ctx->dsp, f->ctx->sem.port1_addr, 0x9623u);
    dsp54_hpi_write(f->ctx->dsp, f->ctx->sem.port2_addr, 0x51B7u);
    c54x_port_write(f->ctx, 0x02u, 0u); /* Test firmware initializes its mask. */
    /* The mailbox source starts idle, so the first bit3 assertion must
     * establish the request-line edge. */
    cmdlevel_eval(dsp_steps);
    CHECK(f->ctx->cmdlevel_state == 0);
    CHECK(f->ctx->cmdlevel_edges == 0);
}

static void fixture_done(struct slot_fixture *f)
{
    if (dsp54_bridge_request_ports_independent(f->ctx)) {
        CHECK(dsp54_hpi_read(f->ctx->dsp, f->ctx->sem.port1_addr) == 0x9623u);
        CHECK(dsp54_hpi_read(f->ctx->dsp, f->ctx->sem.port2_addr) == 0x51B7u);
    }
    mad2_dsp_backend_destroy(f->m, mad2_active_dsp(f->m));
}

static void fixture_select_protocol(struct slot_fixture *f,
                                    Dsp54RfProtocol protocol)
{
    f->ctx->selected_image_protocol = (uint8_t)protocol;
    f->ctx->selected_image_protocol_valid = 1u;
}

/* Test-bench ack standing in for the ISR's mask-ack + event drain: clear
 * the bit3 request and let the level comparator deassert. */
static void ack_bit3(struct slot_fixture *f)
{
    if (dsp54_bridge_request_ports_independent(f->ctx)) {
        /* Acknowledge the physical request latch, independently of API payload. */
        c54x_port_write(f->ctx, 0x01u, 0x0008u);
        cmdlevel_eval(f->ctx->tick_svc.clock.dsp_steps);
        return;
    }
    uint16_t p1 = dsp54_hpi_read(f->ctx->dsp, f->ctx->sem.port1_addr);
    dsp54_hpi_write(f->ctx->dsp, f->ctx->sem.port1_addr,
                    (uint16_t)(p1 & ~0x08u));
    cmdlevel_eval(f->ctx->tick_svc.clock.dsp_steps);
}

static void unmask_timer_source(struct slot_fixture *f)
{
    /* PA2 bit 3 = 0 unmasks the timer source. Writing PA2 also establishes
     * the real low-line baseline needed for a definite later rising edge. */
    c54x_port_write(f->ctx, 0x02u, (uint16_t)~0x0008u);
    CHECK(dsp54_bridge_requests_read_pa1(f->ctx) == 0u);
}

static uint16_t core_ifr(struct slot_fixture *f)
{
    /* dsp54_status, not the PRIVATE_OBS-gated diag seam (which reads zero
     * unless explicitly unlocked): the test bench owns this core. */
    Dsp54Status st;
    memset(&st, 0, sizeof st);
    dsp54_status(f->ctx->dsp, &st);
    return st.ifr;
}

/* P0E write -> periodic INT2 bit3 edges at the configured period. */
static void test_p0e_arms_periodic_bit3(void)
{
    struct slot_fixture f;
    const uint64_t rtc0 = 1000000u;
    const uint64_t period = 5000u * 12u; /* (4999+1) qs * scale */
    uint64_t deadline;
    unsigned k;

    fixture_init(&f, rtc0, 500000u);
    CHECK(c54x_port_read(f.ctx, 0x01u) == 0);

    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    CHECK(f.ctx->slottimer_framelen == 4999u);
    CHECK(f.ctx->slottimer_qs == 5000u);
    CHECK(f.ctx->slottimer_deadline == rtc0 + period);
    CHECK(f.ctx->slottimer_p0e_armed == 1);
    deadline = f.ctx->slottimer_deadline;

    for (k = 1; k <= 3; k++) {
        Dsp54MachineStamp now = { deadline, 500000u + k };
        unsigned long long fires_before = f.ctx->slottimer_fires;
        unsigned long long edges_before = f.ctx->cmdlevel_edges;
        uint16_t p1, p2;

        dsp54_ctsi_test_service_slottimer(now, &f.rf);
        /* Delivery: p1 bit3 set, bit12 clear, p2 mask untouched, INT2. */
        p1 = c54x_port_read(f.ctx, 0x01u);
        p2 = c54x_port_read(f.ctx, 0x02u);
        CHECK(p1 & 0x08u);
        CHECK((p1 & 0x1000u) == 0);
        CHECK((p2 & 0x08u) == 0);
        CHECK(f.ctx->cmdlevel_edges == edges_before + 1);
        CHECK(core_ifr(&f) & 0x04u);
        CHECK(f.ctx->slottimer_fires == fires_before + 1);
        /* Periodic re-arm at the configured period. */
        CHECK(f.ctx->slottimer_deadline == deadline + period);
        CHECK(f.ctx->slottimer_qs == 5000u);
        CHECK(f.ctx->slottimer_p0e_armed == 1);
        deadline = f.ctx->slottimer_deadline;
        ack_bit3(&f);
        CHECK(f.ctx->cmdlevel_state == 0);
    }
    fixture_done(&f);
}

static void test_pending_timer_does_not_repulse(void)
{
    struct slot_fixture f;
    fixture_init(&f, 1000000u, 500000u);
    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    Dsp54MachineStamp now = { f.ctx->slottimer_deadline, 500001u };
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(core_ifr(&f) & 0x0004u);
    CHECK(f.ctx->cmdlevel_state == 1);
    unsigned long long edges = f.ctx->cmdlevel_edges;

    /* CPU IFR acknowledgement does not clear the peripheral request.
     * Another expiry on the already-high line cannot create a new edge. */
    dsp54_interrupt_clear(f.ctx->dsp, 18);
    CHECK(!(core_ifr(&f) & 0x0004u));
    now.mono_cycles = f.ctx->slottimer_deadline;
    ++now.dsp_steps;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->cmdlevel_state == 1);
    CHECK(f.ctx->cmdlevel_edges == edges);
    CHECK(c54x_port_read(f.ctx, 0x01u) & 0x0008u);
    CHECK(!(core_ifr(&f) & 0x0004u));

    ack_bit3(&f);
    CHECK(f.ctx->cmdlevel_state == 0);
    now.mono_cycles = f.ctx->slottimer_deadline;
    ++now.dsp_steps;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->cmdlevel_edges == edges + 1u);
    CHECK(core_ifr(&f) & 0x0004u);
    fixture_done(&f);
}

/* P0F keeps its exact historical one-shot behavior: single edge, no re-arm. */
static void test_p0f_one_shot_unchanged(void)
{
    struct slot_fixture f;
    const uint64_t rtc0 = 2000000u;
    Dsp54MachineStamp now;
    uint16_t p1;

    fixture_init(&f, rtc0, 600000u);
    c54x_port_write(f.ctx, 0x0Fu, 15000u);
    CHECK(f.ctx->slottimer_qs == 15000u);
    CHECK(f.ctx->slottimer_deadline == rtc0 + 15000u * 12u);
    CHECK(f.ctx->slottimer_p0e_armed == 0);

    now.mono_cycles = f.ctx->slottimer_deadline;
    now.dsp_steps = 600001u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    p1 = c54x_port_read(f.ctx, 0x01u);
    CHECK(p1 & 0x08u);
    CHECK(f.ctx->cmdlevel_edges == 1);
    CHECK(f.ctx->slottimer_deadline == 0);
    CHECK(f.ctx->slottimer_p0e_armed == 0);

    /* One-shot: silence after the single edge. */
    ack_bit3(&f);
    now.mono_cycles = rtc0 + 15000u * 12u + 100000u;
    now.dsp_steps = 600002u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    p1 = c54x_port_read(f.ctx, 0x01u);
    CHECK((p1 & 0x08u) == 0);
    CHECK(f.ctx->cmdlevel_edges == 1);
    CHECK(f.ctx->slottimer_deadline == 0);
    fixture_done(&f);
}

/* A P0F write after a P0E arm overrides the compare: single edge, and the
 * P0E cadence retires (no periodic follow-up). */
static void test_p0e_then_p0f_override(void)
{
    struct slot_fixture f;
    const uint64_t rtc0 = 3000000u;
    Dsp54MachineStamp now;
    uint16_t p1;

    fixture_init(&f, rtc0, 700000u);
    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    CHECK(f.ctx->slottimer_p0e_armed == 1);
    CHECK(f.ctx->slottimer_deadline == rtc0 + 5000u * 12u);

    c54x_port_write(f.ctx, 0x0Fu, 100u);
    CHECK(f.ctx->slottimer_deadline == rtc0 + 100u * 12u);

    now.mono_cycles = f.ctx->slottimer_deadline;
    now.dsp_steps = 700001u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    p1 = c54x_port_read(f.ctx, 0x01u);
    CHECK(p1 & 0x08u);
    CHECK(f.ctx->cmdlevel_edges == 1);
    CHECK(f.ctx->slottimer_deadline == 0);
    CHECK(f.ctx->slottimer_p0e_armed == 0);

    /* Overridden P0E cadence stays retired: no periodic follow-up. */
    ack_bit3(&f);
    now.mono_cycles = rtc0 + 200000u;
    now.dsp_steps = 700002u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    p1 = c54x_port_read(f.ctx, 0x01u);
    CHECK((p1 & 0x08u) == 0);
    CHECK(f.ctx->cmdlevel_edges == 1);
    CHECK(f.ctx->slottimer_deadline == 0);
    fixture_done(&f);
}

/* P0E=0 means unprogrammed: latch only, never arm. */
static void test_p0e_zero_no_arm(void)
{
    struct slot_fixture f;
    Dsp54MachineStamp now;

    fixture_init(&f, 4000000u, 800000u);
    c54x_port_write(f.ctx, 0x0Eu, 0u);
    CHECK(f.ctx->slottimer_framelen == 0);
    CHECK(f.ctx->slottimer_deadline == 0);
    CHECK(f.ctx->slottimer_p0e_armed == 0);

    now.mono_cycles = 4000000u + 60000u;
    now.dsp_steps = 800001u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->cmdlevel_edges == 0);
    CHECK(c54x_port_read(f.ctx, 0x01u) == 0);
    fixture_done(&f);
}

/* Negative control (separate process, knob off): the reverted bridge latches
 * the P0E frame length for inspection only and arms nothing. */
static void test_knob_off_no_arm(void)
{
    struct slot_fixture f;
    Dsp54MachineStamp now;

    fixture_init(&f, 5000000u, 900000u);
    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    CHECK(f.ctx->slottimer_framelen == 4999u);
    CHECK(f.ctx->slottimer_deadline == 0);
    CHECK(f.ctx->slottimer_qs == 0);
    CHECK(f.ctx->slottimer_p0e_armed == 0);

    now.mono_cycles = 5000000u + 60000u;
    now.dsp_steps = 900001u;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->cmdlevel_edges == 0);
    CHECK(c54x_port_read(f.ctx, 0x01u) == 0);
    fixture_done(&f);
}

/* ROM5 and ROM6 bind P0D/P0E/P0F to one handset-local counter: P0E stores
 * the inclusive top, P0D loads/reads count, and P0F is an absolute compare. */
static void test_local_counter(Dsp54RfProtocol protocol)
{
    struct slot_fixture f;
    const uint64_t rtc0 = 1200000u; /* exact quarter-symbol boundary */
    Dsp54MachineStamp now;
    uint64_t first_deadline = rtc0 + 3800u * 12u;
    unsigned long long fires;
    unsigned long long edges;

    fixture_init(&f, rtc0, 1000000u);
    fixture_select_protocol(&f, protocol);
    CHECK(dsp54_bridge_requests_selected(f.ctx));
    CHECK(dsp54_bridge_request_ports_independent(f.ctx));
    CHECK(dsp54_bridge_timed_output_selected(f.ctx));
    CHECK(dsp54_bridge_tx_lane_base(protocol) == 0x2A84u);
    f.ctx->ctsi_port0f_active_phasebank = 1u;
    unmask_timer_source(&f);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u); /* held reset */

    /* Firmware may program the absolute compare before counter top/load.
     * Preserve it while unloaded, then arm only after both phase inputs exist. */
    c54x_port_write(f.ctx, 0x0Fu, 3800u);
    CHECK(f.ctx->rf_frame_counter.compare == 3800u);
    CHECK(f.ctx->rf_frame_counter.compare_valid == 1u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 0u);
    CHECK(f.ctx->ctsi_port0f_active_phasebank == 1u);
    CHECK(f.ctx->slottimer_deadline == 0u);

    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    CHECK(f.ctx->rf_frame_counter.counter.configured == 1u);
    CHECK(f.ctx->rf_frame_counter.counter.valid == 0u);
    CHECK(f.ctx->rf_frame_counter.compare == 3800u);
    CHECK(f.ctx->slottimer_deadline == 0u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);

    c54x_port_write(f.ctx, 0x0Du, 0u);
    CHECK(f.ctx->rf_frame_counter.counter.valid == 1u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 1u);
    CHECK(f.ctx->slottimer_deadline == first_deadline);

    f.ctx->tick_svc.clock.rtc_mono = rtc0 + 3700u * 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 3700u);
    now.mono_cycles = first_deadline;
    now.dsp_steps = 1000001u;
    fires = f.ctx->slottimer_fires;
    edges = f.ctx->cmdlevel_edges;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->slottimer_fires == fires + 1u);
    CHECK(f.ctx->cmdlevel_edges == edges + 1u);
    CHECK(dsp54_bridge_requests_read_pa1(f.ctx) == 0x0008u);
    CHECK(core_ifr(&f) & 0x02u); /* ROM6 CTSI comparator is INT1. */
    CHECK(f.ctx->slottimer_deadline ==
          first_deadline + 5000u * 12u);
    /* Service at the same timestamp cannot repeat a match after strict-future
     * re-arm; the latched request acknowledges through native PA1 W1C. */
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->slottimer_fires == fires + 1u);
    f.ctx->tick_svc.clock.rtc_mono = first_deadline;
    ack_bit3(&f);
    CHECK(dsp54_bridge_requests_read_pa1(f.ctx) == 0u);
    CHECK(f.ctx->cmdlevel_state == 0);

    /* Silicon accepts a top below the live fine count: restart at zero,
     * increment coarse once and retire the now-unreachable pending target. */
    f.ctx->tick_svc.clock.rtc_mono = first_deadline;
    c54x_port_write(f.ctx, 0x0Du, 3700u);
    CHECK(f.ctx->slottimer_deadline == first_deadline + 100u * 12u);
    c54x_port_write(f.ctx, 0x0Eu, 1999u);
    CHECK(f.ctx->rf_frame_counter.counter.top == 1999u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    CHECK(f.ctx->slottimer_deadline == 0u);
    c54x_port_write(f.ctx, 0x0Fu, 1000u);
    CHECK(f.ctx->slottimer_deadline == first_deadline + 1000u * 12u);
    /* B08: an above-top load is visible until the next quarter-symbol.
     * The correction edge restarts fine at zero and holds coarse. */
    c54x_port_write(f.ctx, 0x0Du, 3700u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 3700u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    f.ctx->tick_svc.clock.rtc_mono += 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    c54x_port_write(f.ctx, 0x0Fu, 2000u);
    CHECK(f.ctx->slottimer_deadline == 0u);
    c54x_port_write(f.ctx, 0x0Fu, 15000u);
    CHECK(f.ctx->rf_frame_counter.compare == 15000u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 0u);
    CHECK(f.ctx->slottimer_deadline == 0u);
    now.mono_cycles = first_deadline + 5000u * 12u;
    now.dsp_steps++;
    dsp54_ctsi_test_service_slottimer(now, &f.rf);
    CHECK(f.ctx->slottimer_fires == fires + 1u);
    fixture_done(&f);
}

/* Silicon: with inclusive top31, targets30/31 deliver INT1 while FFFF
 * never matches. Raw out-of-range words must not become signed aliases. */
static void test_rom6_unsigned_compare(void)
{
    const uint16_t targets[] = { 30u, 31u, 0xFFFFu };
    for (unsigned i = 0; i < sizeof targets / sizeof targets[0]; ++i) {
        struct slot_fixture f;
        const uint64_t rtc0 = 3300000u;
        const int matches = targets[i] <= 31u;
        Dsp54MachineStamp now = { rtc0 + 32u * 12u, 1800001u };
        unsigned long long fires, edges;

        fixture_init(&f, rtc0, 1800000u);
        fixture_select_protocol(&f, DSP54_RF_PROTOCOL_ROM6);
        f.ctx->ctsi_port0f_active_phasebank = 1u;
        unmask_timer_source(&f);
        c54x_port_write(f.ctx, 0x0Eu, 31u);
        c54x_port_write(f.ctx, 0x0Du, 0u);
        c54x_port_write(f.ctx, 0x0Fu, targets[i]);
        CHECK(f.ctx->rf_frame_counter.compare == targets[i]);
        CHECK(f.ctx->rf_frame_counter.compare_armed == matches);
        CHECK(f.ctx->slottimer_deadline ==
              (matches ? rtc0 + targets[i] * 12u : 0u));
        fires = f.ctx->slottimer_fires;
        edges = f.ctx->cmdlevel_edges;
        dsp54_ctsi_test_service_slottimer(now, &f.rf);
        CHECK(f.ctx->slottimer_fires == fires + matches);
        CHECK(f.ctx->cmdlevel_edges == edges + matches);
        CHECK(!!(core_ifr(&f) & 0x02u) == matches);
        CHECK(dsp54_bridge_requests_read_pa1(f.ctx) ==
              (matches ? 0x0008u : 0u));
        /* A second service at the same instant cannot duplicate delivery.
         * An unmatched target stays inactive across later counter wraps. */
        if (!matches)
            now.mono_cycles += 64u * 12u;
        now.dsp_steps++;
        dsp54_ctsi_test_service_slottimer(now, &f.rf);
        CHECK(f.ctx->slottimer_fires == fires + matches);
        fixture_done(&f);
    }
}

static void test_unsupported_profiles_fail_closed(void)
{
    static const Dsp54RfProtocol protocols[] = {
        DSP54_RF_PROTOCOL_UNKNOWN,
        DSP54_RF_PROTOCOL_ROM3,
    };
    unsigned i;

    for (i = 0; i < sizeof protocols / sizeof protocols[0]; ++i) {
        struct slot_fixture f;
        const uint64_t rtc0 = 2000000u + (uint64_t)i * 100000u;
        fixture_init(&f, rtc0, 1200000u + i);
        fixture_select_protocol(&f, protocols[i]);
        f.ctx->cobba_par.init = 1;
        f.ctx->cobba_par.on = 1;
        f.ctx->cobba_par.agc = 0x0160u;
        c54x_port_write(f.ctx, 0x0Eu, 4999u);
        c54x_port_write(f.ctx, 0x0Fu, 100u);
        CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
        CHECK(f.ctx->rf_frame_counter.counter.configured == 0u);
        CHECK(f.ctx->rf_frame_counter.compare_valid == 0u);
        CHECK(f.ctx->rf_frame_counter.unbound_read_n == 1u);
        CHECK(f.ctx->slottimer_deadline == 0u);
        CHECK(f.ctx->slottimer_p0e_armed == 0u);
        fixture_done(&f);
    }

    /* Explicit ROM4 keeps its existing relative P0F timer and nominal AGC
     * read; those behaviors must not depend on an implicit fallback. */
    {
        struct slot_fixture f;
        const uint64_t rtc0 = 2500000u;
        fixture_init(&f, rtc0, 1450000u);
        f.ctx->cobba_par.init = 1;
        f.ctx->cobba_par.on = 1;
        f.ctx->cobba_par.agc = 0x0160u;
        c54x_port_write(f.ctx, 0x0Eu, 4999u);
        c54x_port_write(f.ctx, 0x0Fu, 100u);
        CHECK(c54x_port_read(f.ctx, 0x0Du) == 0x0160u);
        CHECK(f.ctx->slottimer_deadline == rtc0 + 100u * 12u);
        CHECK(f.ctx->rf_frame_counter.counter.configured == 0u);
        fixture_done(&f);
    }

    /* An unvalidated protocol is also unsupported, even if its stale byte
     * happens to carry the ROM4 value. */
    {
        struct slot_fixture f;
        fixture_init(&f, 2600000u, 1500000u);
        f.ctx->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
        f.ctx->selected_image_protocol_valid = 0u;
        f.ctx->cobba_par.init = 1;
        f.ctx->cobba_par.on = 1;
        f.ctx->cobba_par.agc = 0x0160u;
        c54x_port_write(f.ctx, 0x0Eu, 4999u);
        c54x_port_write(f.ctx, 0x0Fu, 100u);
        CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
        CHECK(f.ctx->slottimer_deadline == 0u);
        CHECK(f.ctx->rf_frame_counter.unbound_read_n == 1u);
        fixture_done(&f);
    }
}

static void test_p0e_programming_latch_readback(void)
{
    const Dsp54RfProtocol protocols[] = {
        DSP54_RF_PROTOCOL_ROM6, DSP54_RF_PROTOCOL_ROM5, DSP54_RF_PROTOCOL_ROM4
    };
    for (unsigned i = 0; i < sizeof protocols / sizeof protocols[0]; ++i) {
        struct slot_fixture f;
        const int latch = protocols[i] != DSP54_RF_PROTOCOL_ROM4;
        fixture_init(&f, 3000000u, 1600000u);
        fixture_select_protocol(&f, protocols[i]);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0u);
        c54x_port_write(f.ctx, 0x0Eu, 0x1387u);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == (latch ? 0x1387u : 0u));
        f.ctx->tick_svc.clock.rtc_mono += 120000u;
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == (latch ? 0x1387u : 0u));
        c54x_port_write(f.ctx, 0x0Eu, 0x07CFu);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == (latch ? 0x07CFu : 0u));
        c54x_port_write(f.ctx, 0x0Eu, 0u);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0u);
        fixture_done(&f);
    }
}

static void test_rom6_rollover_readback(void)
{
    struct slot_fixture f;
    fixture_init(&f, 3000000u, 1600000u);
    fixture_select_protocol(&f, DSP54_RF_PROTOCOL_ROM6);
    c54x_port_write(f.ctx, 0x0Eu, 15u);
    c54x_port_write(f.ctx, 0x0Du, 0u);
    f.ctx->tick_svc.clock.rtc_mono += 1368u * 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 8u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 85u);
    f.ctx->tick_svc.clock.rtc_mono += 7u * 12u;
    CHECK(c54x_port_read(f.ctx, 0x10u) == 85u);
    f.ctx->tick_svc.clock.rtc_mono += 12u;
    CHECK(c54x_port_read(f.ctx, 0x10u) == 86u);
    /* Loading the fine counter does not reset its rollover count. */
    c54x_port_write(f.ctx, 0x0Du, 7u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 86u);
    fixture_done(&f);

    fixture_init(&f, 3000000u, 1600000u);
    fixture_select_protocol(&f, DSP54_RF_PROTOCOL_ROM6);
    c54x_port_write(f.ctx, 0x0Eu, 1u);
    c54x_port_write(f.ctx, 0x0Du, 0u);
    f.ctx->tick_svc.clock.rtc_mono += 1368u * 12u;
    CHECK(c54x_port_read(f.ctx, 0x10u) == 172u); /* 684 wraps modulo512 */
    fixture_done(&f);
}

int main(void)
{
    setenv("DSP54_COSIM", "1", 1);
    if (getenv("CTSI_SLOTTIMER_KNOBOFF")) {
        test_knob_off_no_arm();
    } else {
        test_p0e_programming_latch_readback();
        test_rom6_rollover_readback();
        test_p0e_arms_periodic_bit3();
        test_pending_timer_does_not_repulse();
        test_p0f_one_shot_unchanged();
        test_p0e_then_p0f_override();
        test_p0e_zero_no_arm();
        test_local_counter(DSP54_RF_PROTOCOL_ROM5);
        test_local_counter(DSP54_RF_PROTOCOL_ROM6);
        test_rom6_unsigned_compare();
        test_unsupported_profiles_fail_closed();
    }
    if (failures == 0)
        fprintf(stderr, "ctsi_slottimer PASS\n");
    return failures != 0;
}
