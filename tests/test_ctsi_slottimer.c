/* Exercise the production P0D/P0E/P0F ports and expiry path with a
 * bare C54x. IMR=0 leaves requests in IFR without invoking firmware. */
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
    dsp54_bridge_rf_counter_init(&f->ctx->rf_frame_counter);
    f->ctx->dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM4_PROGRAM);
    f->ctx->dsp_run = 1;
    f->ctx->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;
    f->ctx->selected_image_protocol_valid = 1u;
    f->ctx->tick_svc.clock.rtc_mono = rtc;
    f->ctx->tick_svc.clock.dsp_steps = dsp_steps;
    dsp54_hpi_write(f->ctx->dsp, DSP54_HPI_PA1, 0x9623u);
    dsp54_hpi_write(f->ctx->dsp, DSP54_HPI_PA2, 0x51B7u);
    c54x_port_write(f->ctx, 0x02u, 0u); /* Test firmware initializes its mask. */
    /* The mailbox source starts idle, so the first bit3 assertion must
     * establish the request-line edge. */
    cmdlevel_eval();
    CHECK(f->ctx->requests.line == DSP54_REQUEST_LINE_LOW);
    CHECK(f->ctx->trace.cmdlevel_edges == 0);
}

static void fixture_done(struct slot_fixture *f)
{
    if (dsp54_bridge_request_ports_independent(f->ctx)) {
        CHECK(dsp54_hpi_read(f->ctx->dsp, DSP54_HPI_PA1) == 0x9623u);
        CHECK(dsp54_hpi_read(f->ctx->dsp, DSP54_HPI_PA2) == 0x51B7u);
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
        cmdlevel_eval();
        return;
    }
    uint16_t p1 = dsp54_hpi_read(f->ctx->dsp, DSP54_HPI_PA1);
    dsp54_hpi_write(f->ctx->dsp, DSP54_HPI_PA1,
                    (uint16_t)(p1 & ~0x08u));
    cmdlevel_eval();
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

/* The same absolute compare works from either side of the terminal.
 * ARM-DSP message and receiver inputs remain quiet. */
static void test_programmed_counter(Dsp54RfProtocol protocol)
{
    static const struct {
        uint16_t top, load, target, delta;
    } cases[] = {
        {4999u, 500u, 3800u, 3300u}, {4999u, 1500u, 3800u, 2300u},
        {4999u, 4950u, 100u, 150u}, {31u, 0u, 30u, 30u},
        {31u, 0u, 31u, 31u}, {31u, 27u, 27u, 0u},
        {31u, 27u, 26u, 31u}, {0u, 0u, 0u, 0u},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        struct slot_fixture f;
        const uint64_t rtc = 1200000u;
        const uint64_t deadline = rtc + cases[i].delta * 12u;
        const uint64_t period = (cases[i].top + 1u) * 12u;
        fixture_init(&f, rtc, 1000000u);
        fixture_select_protocol(&f, protocol);
        c54x_port_write(f.ctx, 2u, 0xffffu);
        c54x_port_write(f.ctx, 0x0eu, cases[i].top);
        c54x_port_write(f.ctx, 0x0du, cases[i].load);
        CHECK(c54x_port_read(f.ctx, 0x0du) == cases[i].load);
        CHECK(!f.ctx->rf_frame_counter.fine_deadline);
        c54x_port_write(f.ctx, 0x0fu, 0xffffu);
        CHECK(!f.ctx->rf_frame_counter.fine_deadline);
        c54x_port_write(f.ctx, 0x0fu, cases[i].target);
        CHECK(f.ctx->rf_frame_counter.fine_deadline == deadline);
        if (cases[i].delta) {
            dsp54_bridge_slottimer_service(f.ctx,
                (Dsp54MachineStamp){deadline - 1u, 1000001u});
            CHECK(!c54x_port_read(f.ctx, 1u));
        }
        for (unsigned j = 0; j < 3; ++j) {
            Dsp54MachineStamp now = { deadline + j * period, 1000002u + j };
            f.ctx->tick_svc.clock.rtc_mono = now.mono_cycles;
            dsp54_bridge_slottimer_service(f.ctx, now);
            CHECK(c54x_port_read(f.ctx, 0x0du) == cases[i].target);
            CHECK(c54x_port_read(f.ctx, 0x10u) ==
                  j + (cases[i].target < cases[i].load));
            CHECK(f.ctx->rf_frame_counter.fine_deadline == now.mono_cycles + period);
            CHECK(c54x_port_read(f.ctx, 1u) == 8u);
            if (!j) {
                CHECK(!core_ifr(&f));
                c54x_port_write(f.ctx, 2u, 0xfff7u);
            }
            CHECK(core_ifr(&f) == 2u);
            dsp54_interrupt_clear(f.ctx->dsp, 17);
            ack_bit3(&f);
            dsp54_bridge_slottimer_service(f.ctx, now);
            CHECK(!core_ifr(&f) && !c54x_port_read(f.ctx, 1u));
        }
        fixture_done(&f);
    }
}

static void test_pending_timer_does_not_repulse(void)
{
    struct slot_fixture f;
    fixture_init(&f, 1000000u, 500000u);
    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    c54x_port_write(f.ctx, 0x0Du, 0u);
    c54x_port_write(f.ctx, 0x0Fu, 3800u);
    Dsp54MachineStamp now = { f.ctx->rf_frame_counter.fine_deadline, 500001u };
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK((core_ifr(&f) & 0x0006u) == 0x0002u);
    CHECK(f.ctx->requests.line == DSP54_REQUEST_LINE_HIGH);
    unsigned long long edges = f.ctx->trace.cmdlevel_edges;

    /* CPU IFR acknowledgement does not clear the peripheral request.
     * Another expiry on the already-high line cannot create a new edge. */
    dsp54_interrupt_clear(f.ctx->dsp, 17);
    CHECK(!(core_ifr(&f) & 0x0006u));
    now.mono_cycles = f.ctx->rf_frame_counter.fine_deadline;
    ++now.dsp_steps;
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK(f.ctx->requests.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(f.ctx->trace.cmdlevel_edges == edges);
    CHECK(c54x_port_read(f.ctx, 0x01u) & 0x0008u);
    CHECK(!(core_ifr(&f) & 0x0006u));

    ack_bit3(&f);
    CHECK(f.ctx->requests.line == DSP54_REQUEST_LINE_LOW);
    now.mono_cycles = f.ctx->rf_frame_counter.fine_deadline;
    ++now.dsp_steps;
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK(f.ctx->trace.cmdlevel_edges == edges + 1u);
    CHECK((core_ifr(&f) & 0x0006u) == 0x0002u);
    fixture_done(&f);
}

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
    CHECK(dsp54_bridge_request_ports_independent(f.ctx));
    if (protocol != DSP54_RF_PROTOCOL_ROM4) {
        CHECK(dsp54_bridge_requests_selected(f.ctx));
        CHECK(dsp54_bridge_timed_output_selected(f.ctx));
        CHECK(dsp54_bridge_tx_lane_base(protocol) == 0x2A84u);
    }
    unmask_timer_source(&f);
    dsp54_bridge_counter_power_on(f.ctx, rtc0);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == rtc0 + 0x3fffu * 12u);
    f.ctx->tick_svc.clock.rtc_mono += 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 1u);

    /* The compare runs before any explicit load. A smaller top preserves
     * the running phase while the programmed target remains reachable. */
    c54x_port_write(f.ctx, 0x0Fu, 3800u);
    CHECK(f.ctx->rf_frame_counter.compare == 3800u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 1u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == first_deadline);
    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    CHECK(f.ctx->rf_frame_counter.counter.valid == 1u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == first_deadline);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 1u);
    first_deadline += 12u;

    c54x_port_write(f.ctx, 0x0Du, 0u);
    CHECK(f.ctx->rf_frame_counter.counter.valid == 1u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 1u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == first_deadline);

    f.ctx->tick_svc.clock.rtc_mono = first_deadline - 100u * 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 3700u);
    now.mono_cycles = first_deadline;
    now.dsp_steps = 1000001u;
    fires = f.ctx->rf_frame_counter.fine_matches;
    edges = f.ctx->trace.cmdlevel_edges;
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK(f.ctx->rf_frame_counter.fine_matches == fires + 1u);
    CHECK(f.ctx->trace.cmdlevel_edges == edges + 1u);
    CHECK(dsp54_bridge_requests_read_pa1(f.ctx) == 0x0008u);
    CHECK(core_ifr(&f) & 0x02u); /* ROM6 CTSI comparator is INT1. */
    CHECK(f.ctx->rf_frame_counter.fine_deadline ==
          first_deadline + 5000u * 12u);
    /* Service at the same timestamp cannot repeat a match after strict-future
     * re-arm; the latched request acknowledges through native PA1 W1C. */
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK(f.ctx->rf_frame_counter.fine_matches == fires + 1u);
    f.ctx->tick_svc.clock.rtc_mono = first_deadline;
    ack_bit3(&f);
    CHECK(dsp54_bridge_requests_read_pa1(f.ctx) == 0u);
    CHECK(f.ctx->requests.line == DSP54_REQUEST_LINE_LOW);

    /* Silicon accepts a top below the live fine count: restart at zero,
     * increment coarse once and retire the now-unreachable pending target. */
    f.ctx->tick_svc.clock.rtc_mono = first_deadline;
    c54x_port_write(f.ctx, 0x0Du, 3700u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == first_deadline + 100u * 12u);
    c54x_port_write(f.ctx, 0x0Eu, 1999u);
    CHECK(f.ctx->rf_frame_counter.counter.top == 1999u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == 0u);
    c54x_port_write(f.ctx, 0x0Fu, 1000u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == first_deadline + 1000u * 12u);
    /* B08: an above-top load is visible until the next quarter-symbol.
     * The correction edge restarts fine at zero and holds coarse. */
    c54x_port_write(f.ctx, 0x0Du, 3700u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 3700u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    f.ctx->tick_svc.clock.rtc_mono += 12u;
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(c54x_port_read(f.ctx, 0x10u) == 1u);
    c54x_port_write(f.ctx, 0x0Fu, 2000u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == 0u);
    c54x_port_write(f.ctx, 0x0Fu, 15000u);
    CHECK(f.ctx->rf_frame_counter.compare == 15000u);
    CHECK(f.ctx->rf_frame_counter.compare_armed == 0u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == 0u);
    now.mono_cycles = first_deadline + 5000u * 12u;
    now.dsp_steps++;
    dsp54_bridge_slottimer_service(f.ctx, now);
    CHECK(f.ctx->rf_frame_counter.fine_matches == fires + 1u);
    fixture_done(&f);
}

/* Match the register and deadline separately for both bits and their
 * combination. The hardware width sweep used the ROM5 8210. */
static void test_register_width(Dsp54RfProtocol protocol)
{
    const uint64_t rtc = 1200000u;
    struct slot_fixture f;
    fixture_init(&f, rtc, 1800000u);
    fixture_select_protocol(&f, protocol);
    for (unsigned hi = 0u; hi < 0x10000u; hi += 0x4000u) {
        c54x_port_write(f.ctx, 0x0Eu, (uint16_t)(hi | 31u));
        c54x_port_write(f.ctx, 0x0Du, 0u);
        c54x_port_write(f.ctx, 0x0Fu, (uint16_t)(hi | 30u));
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 31u);
        CHECK(f.ctx->rf_frame_counter.compare == 30u);
        CHECK(f.ctx->rf_frame_counter.fine_deadline == rtc + 30u * 12u);
        c54x_port_write(f.ctx, 0x0Fu, 0xFFFFu);
        CHECK(!f.ctx->rf_frame_counter.compare_armed);
        CHECK(!f.ctx->rf_frame_counter.fine_deadline);
    }
    c54x_port_write(f.ctx, 0x0Eu, 0x3fffu);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == rtc + 0x3fffu * 12u);
    c54x_port_write(f.ctx, 0x0Fu, 0x4000u);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == rtc);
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
        f.ctx->rx.compare_selected = 1u;
        unmask_timer_source(&f);
        c54x_port_write(f.ctx, 0x0Eu, 31u);
        c54x_port_write(f.ctx, 0x0Du, 0u);
        c54x_port_write(f.ctx, 0x0Fu, targets[i]);
        CHECK(f.ctx->rf_frame_counter.compare == (targets[i] & 0x3fffu));
        CHECK(f.ctx->rf_frame_counter.compare_armed == matches);
        CHECK(f.ctx->rf_frame_counter.fine_deadline ==
              (matches ? rtc0 + targets[i] * 12u : 0u));
        fires = f.ctx->rf_frame_counter.fine_matches;
        edges = f.ctx->trace.cmdlevel_edges;
        dsp54_bridge_slottimer_service(f.ctx, now);
        CHECK(f.ctx->rf_frame_counter.fine_matches == fires + matches);
        CHECK(f.ctx->trace.cmdlevel_edges == edges + matches);
        CHECK(!!(core_ifr(&f) & 0x02u) == matches);
        CHECK(dsp54_bridge_requests_read_pa1(f.ctx) ==
              (matches ? 0x0008u : 0u));
        /* A second service at the same instant cannot duplicate delivery.
         * An unmatched target stays inactive across later counter wraps. */
        if (!matches)
            now.mono_cycles += 64u * 12u;
        now.dsp_steps++;
        dsp54_bridge_slottimer_service(f.ctx, now);
        CHECK(f.ctx->rf_frame_counter.fine_matches == fires + matches);
        fixture_done(&f);
    }
}

static void test_unbound_ports(Dsp54RfProtocol protocol, bool validated,
                               Dsp54RfTopology topology)
{
    struct slot_fixture f;
    fixture_init(&f, 2000000u, 1200000u);
    fixture_select_protocol(&f, protocol);
    f.ctx->selected_image_protocol_valid = validated;
    f.ctx->tick_svc.radio.rf_topology = topology;
    f.ctx->cobba_par.init = 1;
    f.ctx->cobba_par.on = 1;
    f.ctx->cobba_par.agc = 0x0160u;
    const Dsp54RfCounter *counter = &f.ctx->rf_frame_counter.counter;
    const uint32_t epoch = counter->epoch_generation;

    c54x_port_write(f.ctx, 0x0Eu, 4999u);
    c54x_port_write(f.ctx, 0x0Du, 17u);
    c54x_port_write(f.ctx, 0x0Fu, 100u);
    CHECK(c54x_port_read(f.ctx, 0x0Du) == 0u);
    CHECK(!counter->configured && !counter->valid);
    CHECK(counter->epoch_generation == epoch);
    CHECK(!f.ctx->rf_frame_counter.compare_valid);
    CHECK(f.ctx->rf_frame_counter.fine_deadline == 0u);
    CHECK(f.ctx->rf_frame_counter.unbound_read_n == 1u);
    fixture_done(&f);
}

static void test_unsupported_profiles_fail_closed(void)
{
    /* The board may physically have P09 even when the loaded image
     * does not supply a usable RF counter protocol. */
    static const Dsp54RfTopology boards[] = {
        DSP54_RF_TOPOLOGY_PLUSSA_CRFU, DSP54_RF_TOPOLOGY_HAGAR,
        DSP54_RF_TOPOLOGY_SUMMA_CRFU3, DSP54_RF_TOPOLOGY_SUMMA_ROM4,
        DSP54_RF_TOPOLOGY_UNKNOWN
    };
    for (unsigned i = 0; i < sizeof boards / sizeof boards[0]; ++i) {
        test_unbound_ports(DSP54_RF_PROTOCOL_UNKNOWN, true, boards[i]);
        test_unbound_ports(DSP54_RF_PROTOCOL_ROM3, true, boards[i]);
        /* A stale ROM4 byte without a validated image is also unsupported. */
        test_unbound_ports(DSP54_RF_PROTOCOL_ROM4, false, boards[i]);
    }
}

static void test_acquisition_cadence(void)
{
    /* The saved v33 fields occupy 8 + 4 + 4 bytes before the flag. */
    CHECK(offsetof(Dsp54BridgeCtx, acquisition_committed) ==
          offsetof(Dsp54BridgeCtx, acquisition) + 16u);
    const uint64_t frame = GSM_MCU_CYCLES_PER_FRAME;
    for (int sign = -1; sign <= 1; sign += 2) {
        Dsp54AcquisitionCadence cadence = {0};
        uint64_t t = 2 * frame - sign * 50;
        CHECK(!dsp54_acquisition_frame(&cadence, t));
        for (unsigned i = 1; i <= 5; ++i) {
            t += frame + sign * 120;
            CHECK(!dsp54_acquisition_frame(&cadence, t));
            CHECK(cadence.count == i + 1u);
        }
        Dsp54AcquisitionCadence over = cadence;
        CHECK(!dsp54_acquisition_frame(&over, t + frame + sign));
        CHECK(over.count == 1u); /* one cycle beyond the phase limit */
        CHECK(!dsp54_acquisition_frame(&cadence, t + frame));
        CHECK(dsp54_acquisition_frame(&cadence, t + 2 * frame));
        CHECK(dsp54_acquisition_frame(&cadence, t + 3 * frame));
        CHECK(cadence.count == 8u);
        CHECK(!dsp54_acquisition_frame(&cadence, t + 4 * frame - sign * 121));
        CHECK(cadence.count == 1u); /* outside the period limit */
    }
}

static void test_p0e_programming_latch_readback(void)
{
    const Dsp54RfProtocol protocols[] = {
        DSP54_RF_PROTOCOL_ROM6, DSP54_RF_PROTOCOL_ROM5, DSP54_RF_PROTOCOL_ROM4
    };
    for (unsigned i = 0; i < sizeof protocols / sizeof protocols[0]; ++i) {
        struct slot_fixture f;
        fixture_init(&f, 3000000u, 1600000u);
        fixture_select_protocol(&f, protocols[i]);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0u);
        c54x_port_write(f.ctx, 0x0Eu, 0x1387u);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0x1387u);
        f.ctx->tick_svc.clock.rtc_mono += 120000u;
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0x1387u);
        c54x_port_write(f.ctx, 0x0Eu, 0x07CFu);
        CHECK(c54x_port_read(f.ctx, 0x0Eu) == 0x07cfu);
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

/* P11 and P12 retain their reset values. A parked fine comparator
 * never asserts PA1.4 or advances TX, even at the last coarse count. */
static void test_reset_target(void)
{
    struct slot_fixture f;
    const uint64_t base = 1200000u;
    fixture_init(&f, base, 1000000u);
    fixture_select_protocol(&f, DSP54_RF_PROTOCOL_ROM6);
    dsp54_bridge_counter_power_on(f.ctx, base);
    CHECK(c54x_port_read(f.ctx, 14) == 0x3fffu);
    c54x_port_write(f.ctx, 14, 63u);
    c54x_port_write(f.ctx, 15, 0xffffu);
    c54x_port_write(f.ctx, 16, 508u);
    for (unsigned i = 1; i <= 4; ++i) {
        Dsp54MachineStamp now = { base + i * 64u * 12u, 1000000u + i };
        f.ctx->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_slottimer_service(f.ctx, now);
        CHECK(c54x_port_read(f.ctx, 16) == ((508u + i) & 511u));
        CHECK(c54x_port_read(f.ctx, 1) == (i == 3u ? 4u : 0u));
        CHECK(core_ifr(&f) == (i == 3u ? 2u : 0u));
        c54x_port_write(f.ctx, 1, 4u);
        dsp54_interrupt_clear(f.ctx->dsp, 17);
    }
    fixture_done(&f);
}

/* Sample the two comparators at different edges. Only the fine
 * request can complete a transmit. Either comparator can raise INT1. */
static void test_two_stage_timer(Dsp54RfProtocol protocol)
{
    struct slot_fixture f;
    const uint64_t base = 1200000u;
    fixture_init(&f, base, 1000000u);
    fixture_select_protocol(&f, protocol);
    c54x_port_write(f.ctx, 2, 0xffefu);
    c54x_port_write(f.ctx, 14, 63u);
    c54x_port_write(f.ctx, 13, 32u);
    c54x_port_write(f.ctx, 17, 0xfe05u);
    c54x_port_write(f.ctx, 18, 0xfe03u);
    c54x_port_write(f.ctx, 16, 0xfe02u);
    c54x_port_write(f.ctx, 15, 16u);
    CHECK(c54x_port_read(f.ctx, 16) == 2u);
    CHECK(c54x_port_read(f.ctx, 13) == 32u);
    CHECK(c54x_port_read(f.ctx, 1) == 0u);

    Dsp54MachineStamp t = { base + 32u * 12u, 1000001u };
    f.ctx->tick_svc.clock.rtc_mono = t.mono_cycles;
    dsp54_bridge_slottimer_service(f.ctx, t);
    CHECK(c54x_port_read(f.ctx, 16) == 3u);
    CHECK(c54x_port_read(f.ctx, 1) == 4u);
    CHECK(f.ctx->rf_frame_counter.fine_matches == 0u && !core_ifr(&f));
    c54x_port_write(f.ctx, 1, 4u);
    t.mono_cycles += 16u * 12u;
    f.ctx->tick_svc.clock.rtc_mono = t.mono_cycles;
    dsp54_bridge_slottimer_service(f.ctx, t);
    CHECK(c54x_port_read(f.ctx, 1) == 0x18u);
    CHECK(core_ifr(&f) == 2u);
    dsp54_interrupt_clear(f.ctx->dsp, 17);
    c54x_port_write(f.ctx, 1, 0x1cu);
    c54x_port_write(f.ctx, 15, 0xffffu);
    c54x_port_write(f.ctx, 2, 0xfffbu);
    /* W1C while already equal, same value and replacement. */
    c54x_port_write(f.ctx, 16, 3u);
    c54x_port_write(f.ctx, 18, 3u);
    CHECK(!core_ifr(&f) && !c54x_port_read(f.ctx, 1));
    c54x_port_write(f.ctx, 18, 4u);
    c54x_port_write(f.ctx, 16, 4u);
    CHECK(core_ifr(&f) == 2u && c54x_port_read(f.ctx, 1) == 4u);
    dsp54_interrupt_clear(f.ctx->dsp, 17);
    c54x_port_write(f.ctx, 1, 4u);
    c54x_port_write(f.ctx, 16, 5u);
    c54x_port_write(f.ctx, 18, 5u);
    CHECK(core_ifr(&f) == 2u && c54x_port_read(f.ctx, 1) == 4u);
    dsp54_interrupt_clear(f.ctx->dsp, 17);
    c54x_port_write(f.ctx, 1, 4u);
    c54x_port_write(f.ctx, 18, 0u);
    c54x_port_write(f.ctx, 16, 8u);
    CHECK(c54x_port_read(f.ctx, 16) == 8u);
    CHECK(c54x_port_read(f.ctx, 13) == 16u);
    CHECK(!core_ifr(&f) && !c54x_port_read(f.ctx, 1));
    t.mono_cycles += 48u * 12u;
    f.ctx->tick_svc.clock.rtc_mono = t.mono_cycles;
    dsp54_bridge_slottimer_service(f.ctx, t);
    CHECK(c54x_port_read(f.ctx, 16) == 0u);
    CHECK(core_ifr(&f) == 2u && c54x_port_read(f.ctx, 1) == 4u);
    CHECK(f.ctx->rf_frame_counter.fine_matches == 1u);
    fixture_done(&f);
}

/* At P12 with P0F=0 the two matches coincide. PA2 gates each
 * request independently. W1C leaves the other requests and IFR alone. */
static void test_timer_sources(Dsp54RfProtocol protocol)
{
    const uint64_t base = 1200000u;
    for (unsigned select = 4; select <= 16; select <<= 1) {
        struct slot_fixture f;
        fixture_init(&f, base, 1000000u);
        fixture_select_protocol(&f, protocol);
        c54x_port_write(f.ctx, 2, 0xffffu);
        c54x_port_write(f.ctx, 14, 63u);
        c54x_port_write(f.ctx, 13, 61u);
        c54x_port_write(f.ctx, 17, 5u);
        c54x_port_write(f.ctx, 18, 3u);
        c54x_port_write(f.ctx, 16, 2u);
        c54x_port_write(f.ctx, 15, 0u);
        Dsp54MachineStamp now = { base + 35u, 1000001u };
        f.ctx->tick_svc.clock.rtc_mono = now.mono_cycles;
        dsp54_bridge_slottimer_service(f.ctx, now);
        CHECK(c54x_port_read(f.ctx, 13) == 63u);
        CHECK(!c54x_port_read(f.ctx, 1) && !core_ifr(&f));
        f.ctx->tick_svc.clock.rtc_mono = ++now.mono_cycles;
        dsp54_bridge_slottimer_service(f.ctx, now);
        CHECK(c54x_port_read(f.ctx, 13) == 0u);
        CHECK(c54x_port_read(f.ctx, 16) == 3u);
        CHECK(c54x_port_read(f.ctx, 1) == 0x1cu && !core_ifr(&f));
        /* Only P0E and P10 expose the programmed top and running
         * coarse count. Reading a compare port samples pending PA1. */
        CHECK(c54x_port_read(f.ctx, 15) == 0x1cu);
        CHECK(c54x_port_read(f.ctx, 17) == 0x1cu);
        CHECK(c54x_port_read(f.ctx, 18) == 0x1cu);
        CHECK(c54x_port_read(f.ctx, 14) == 63u);
        c54x_port_write(f.ctx, 2, (uint16_t)~select);
        CHECK(core_ifr(&f) == 2u);
        c54x_port_write(f.ctx, 1, select);
        CHECK(c54x_port_read(f.ctx, 15) == (0x1cu ^ select));
        CHECK(c54x_port_read(f.ctx, 17) == (0x1cu ^ select));
        CHECK(c54x_port_read(f.ctx, 18) == (0x1cu ^ select));
        CHECK(c54x_port_read(f.ctx, 1) == (0x1cu ^ select));
        CHECK(core_ifr(&f) == 2u);
        dsp54_interrupt_clear(f.ctx->dsp, 17);
        cmdlevel_eval();
        CHECK(!core_ifr(&f));
        c54x_port_write(f.ctx, 2, 0u);
        CHECK(core_ifr(&f) == 2u);
        fixture_done(&f);
    }
}

int main(void)
{
    setenv("DSP54_COSIM", "1", 1);
    test_reset_target();
    test_timer_sources(DSP54_RF_PROTOCOL_ROM4);
    test_timer_sources(DSP54_RF_PROTOCOL_ROM5);
    test_timer_sources(DSP54_RF_PROTOCOL_ROM6);
    test_two_stage_timer(DSP54_RF_PROTOCOL_ROM4);
    test_two_stage_timer(DSP54_RF_PROTOCOL_ROM5);
    test_two_stage_timer(DSP54_RF_PROTOCOL_ROM6);
    test_acquisition_cadence();
    test_p0e_programming_latch_readback();
    test_rom6_rollover_readback();
    test_pending_timer_does_not_repulse();
    test_programmed_counter(DSP54_RF_PROTOCOL_ROM4);
    test_programmed_counter(DSP54_RF_PROTOCOL_ROM5);
    test_programmed_counter(DSP54_RF_PROTOCOL_ROM6);
    test_local_counter(DSP54_RF_PROTOCOL_ROM4);
    test_local_counter(DSP54_RF_PROTOCOL_ROM5);
    test_local_counter(DSP54_RF_PROTOCOL_ROM6);
    test_register_width(DSP54_RF_PROTOCOL_ROM4);
    test_register_width(DSP54_RF_PROTOCOL_ROM5);
    test_register_width(DSP54_RF_PROTOCOL_ROM6);
    test_rom6_unsigned_compare();
    test_unsupported_profiles_fail_closed();
    if (failures == 0)
        fprintf(stderr, "ctsi_slottimer PASS\n");
    return failures != 0;
}
