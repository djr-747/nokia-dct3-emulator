/* Snapshot fidelity for the caller-owned TX IQ observer sidecar. */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp54_bridge_internal.h"
#include "dsp54_device.h"
#include "dsp/c54x/dsp54_bridge_tx_monitor.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "dsp54_bridge_test_common.h"

extern int mad2_dsp_c54x_test_snapshot_context_matches(
    const Dsp54BridgeCtx *live, const void *saved_context, size_t context_len);
extern int mad2_dsp_c54x_test_snapshot_clear_tx_iq_observer(
    Dsp54BridgeCtx *bridge);

static void ring_test_fiq(void *opaque, unsigned line)
{
    unsigned *edges = opaque;
    if (line < 2u) edges[line]++;
}

static void ring_test_irq(void *opaque, unsigned line)
{
    (void)opaque;
    (void)line;
}

int dsp54_ring_snapshot_contract_test(int replacement)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    const MdiCursorSnapshot *sample;
    unsigned edges[2] = {0};
    int failures = 0;
#define RING_CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "ring snapshot FAIL line %d: %s\n", __LINE__, #x); \
    failures++; } } while (0)
    setenv("DSP54_COSIM", "1", 1);
    setenv("MDILOG", "2", 1);
    if (replacement) setenv("MDIREPLACE", "74/35:2:0100", 1);
    else unsetenv("MDIREPLACE");
    machine_init(&mach, &model_3310);
    mach.mad2.mem = calloc(0x100000u, 1);
    mach.mad2.mem_mask = 0xFFFFFu;
    RING_CHECK(mach.mad2.mem != NULL);
    c = mach.mad2.dsp_backend;
    RING_CHECK(c != NULL);
    if (!c) return failures;
    c->dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
    RING_CHECK(c->dsp != NULL);
    if (!c->dsp) goto done;
    c->state = c->dsp_run = 1;
    c->selected_image_protocol_valid = 1;
    c->selected_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    dsp54_bridge_snapshot_set_active_ctx(c);
    dsp54_hpi_write(c->dsp, 0x100A4u, 0x80u);
    dsp54_hpi_write(c->dsp, 0x100A6u, 0x88u);
    dsp54_hpi_write(c->dsp, 0x101C8u, 0x90u);
    dsp54_hpi_write(c->dsp, 0x101CAu, 0x98u);
    mach.native_d2m.poll_enabled = 0;
    /* Explicit callers still get all four cursors with observation off. */
    RING_CHECK(dsp54_hpi_sample_rings(c, true));
    sample = dsp54_ring_snapshot_current(c);
    RING_CHECK(sample && sample->snd_tail == 0x80u &&
        sample->snd_head == 0x88u && sample->rcv_tail == 0x90u &&
        sample->rcv_head == 0x98u);
    RING_CHECK(mach.native_d2m.supplied_valid);
    /* A second handset at the same host stamp must not replace the
     * first handset's sample or supply it to the wrong D2M observer. */
    Dct3Machine other;
    machine_init(&other, &model_3310);
    Dsp54BridgeCtx *peer = other.mad2.dsp_backend;
    RING_CHECK(peer != NULL);
    if (peer) {
        peer->dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
        RING_CHECK(peer->dsp != NULL);
        if (peer->dsp) {
            peer->state = peer->dsp_run = 1;
            dsp54_bridge_snapshot_set_active_ctx(c);
            dsp54_hpi_write(peer->dsp, 0x101C8u, 0x9Cu);
            RING_CHECK(dsp54_hpi_sample_rings(peer, true));
            sample = dsp54_ring_snapshot_current(peer);
            RING_CHECK(sample && sample->rcv_tail == 0x9Cu);
            RING_CHECK(other.native_d2m.supplied_snapshot.rcv_tail == 0x9Cu);
            RING_CHECK(mach.native_d2m.supplied_snapshot.rcv_tail == 0x90u);
            dsp54_bridge_snapshot_set_active_ctx(peer);
            sample = dsp54_ring_snapshot_current(c);
            RING_CHECK(sample && sample->rcv_tail == 0x90u);
            dsp54_hpi_write(peer->dsp, 0x101C8u, 0x9Du);
            RING_CHECK(dsp54_ring_snapshot_current(peer) == NULL);
        }
        /* Interleaving two scheduler ticks must not join unrelated
         * MCU cursor histories, even while both DSPs are parked. */
        if (mach.mad2.mem) {
            const DspOps idle = { .name = "idle" };
            uint8_t ram[512] = {0};
            other.mad2.mem = ram;
            other.mad2.mem_mask = sizeof ram - 1u;
            other.native_d2m.poll_enabled = 0;
            mach.mad2.mem[mach.mad2.fw.mdisnd_tail + 3u] = 2;
            ram[(other.mad2.fw.mdisnd_tail + 3u) & other.mad2.mem_mask] = 7;
            mad2_timers_tick(&mach.mad2, &idle, 0);
            mad2_timers_tick(&other.mad2, &idle, 0);
            RING_CHECK(mach.mcu_mdi_trace.valid && mach.mcu_mdi_trace.snd_head == 2);
            RING_CHECK(other.mcu_mdi_trace.valid && other.mcu_mdi_trace.snd_head == 7);
            other.mad2.mem = NULL;
        }
        mad2_dsp_backend_destroy(&other.mad2, mad2_active_dsp(&other.mad2));
    }
    dsp54_bridge_snapshot_set_active_ctx(c);
    sample = dsp54_ring_snapshot_current(c);
    RING_CHECK(sample && sample->rcv_tail == 0x90u);
    ++c->sem.host_cycle;
    RING_CHECK(dsp54_ring_snapshot_current(c) == NULL);
    RING_CHECK(dsp54_hpi_sample_rings(c, true));
    dsp54_hpi_after_grant(c);
    RING_CHECK(!!dsp54_ring_snapshot_current(c) == !!replacement);
    RING_CHECK(!!mach.native_d2m.supplied_valid == !!replacement);
    /* Resubscribe at a parked boundary; never revive the old sample. */
    dsp54_hpi_write(c->dsp, 0x101C8u, 0x92u);
    mach.native_d2m.poll_enabled = 1;
    dsp54_hpi_after_grant(c);
    sample = dsp54_ring_snapshot_current(c);
    RING_CHECK(sample && sample->rcv_tail == 0x92u);
    RING_CHECK(mach.native_d2m.supplied_snapshot.rcv_tail == 0x92u);
    mach.native_d2m.poll_enabled = 0;
    c->selected_image_protocol_valid = 0;
    dsp54_hpi_after_grant(c);
    RING_CHECK(dsp54_ring_snapshot_current(c) != NULL); /* legacy CMDLEVEL */
    c->selected_image_protocol_valid = 1;
    /* A skipped post-slice boundary discards even an explicit mid-slice
     * sample, including its separately supplied observer copy. */
    RING_CHECK(!dsp54_hpi_sample_rings(c, false));
    RING_CHECK(dsp54_ring_snapshot_current(c) == NULL);
    RING_CHECK(!mach.native_d2m.supplied_valid);
    c->sem.ring_fiq_rcv = 0x92u;
    c->sem.ring_fiq_snd = 0x88u;
    DspTickServices svc = machine_dsp_tick_services(&mach);
    svc.irq.raise_fiq = ring_test_fiq;
    svc.irq.raise_irq = ring_test_irq;
    svc.irq.ctx = edges;
    for (unsigned tick = 0; tick < 3u; ++tick) {
        if (tick != 1u)
            dsp54_hpi_write(c->dsp, 0x101C8u, (uint16_t)(0x94u + tick));
        svc.clock.rtc_mono = tick + 1u;
        c54x_native_tick_fast(c, &svc);
        RING_CHECK(edges[0] == 0u && edges[1] == 0u);
    }
    c54x_port_write(c, 1u, 1u);
    RING_CHECK(edges[0] == 1u && edges[1] == 0u);
    c54x_port_write(c, 1u, 3u);
    RING_CHECK(edges[0] == 2u && edges[1] == 1u);

    /* Feed the diagnostic observer one matching response followed by a
     * different subcommand. Neither the producer nor its cursor moves. */
    const uint32_t q = mach.mad2.fw.mdircv_q;
    const uint32_t tail = mach.mad2.fw.mdircv_tail;
    dsp54_hpi_write(c->dsp, tail, 0x80u);
    RING_CHECK(dsp54_hpi_sample_rings(c, true));
    dsp54_hpi_trace(c);
    for (unsigned i = 0; i < 2u; ++i) {
        dsp54_hpi_write(c->dsp, q + i * 6u, 0x0474u);
        dsp54_hpi_write(c->dsp, q + i * 6u + 2u, i ? 0x3432u : 0x3532u);
        dsp54_hpi_write(c->dsp, q + i * 6u + 4u, 0x5555u);
    }
    dsp54_hpi_write(c->dsp, tail, 0x86u);
    RING_CHECK(dsp54_hpi_sample_rings(c, true));
    dsp54_hpi_trace(c);
    RING_CHECK(dsp54_hpi_read(c->dsp, q + 4u) == (replacement ? 0x0100u : 0x5555u));
    RING_CHECK(dsp54_hpi_read(c->dsp, q + 10u) == 0x5555u);
    RING_CHECK(dsp54_hpi_read(c->dsp, tail) == 0x86u);
done:
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    free(mach.mad2.mem);
#undef RING_CHECK
    return failures;
}

int dsp54_snapshot_observer_contract_test(void)
{
    static Dsp54BridgeCtx live, saved;
    static GsmRadioTxIqObserver observer_a, observer_b;

    memset(&live, 0, sizeof live);
    live.sem.host_cycle = UINT64_C(0x123456789);
    live.rach_service.tx_iq_observer = &observer_a;
    saved = live;
    saved.rach_service.tx_iq_observer = &observer_b;
    if (mad2_dsp_c54x_test_snapshot_context_matches(
            &live, &saved, DSP54_BRIDGE_SNAPSHOT_BYTES) != 1)
        return 1;
    saved.sem.host_cycle++;
    if (mad2_dsp_c54x_test_snapshot_context_matches(
            &live, &saved, DSP54_BRIDGE_SNAPSHOT_BYTES) != 0 ||
        mad2_dsp_c54x_test_snapshot_context_matches(
            &live, &saved, DSP54_BRIDGE_SNAPSHOT_BYTES - 1u) != -1)
        return 2;
    if (mad2_dsp_c54x_test_snapshot_clear_tx_iq_observer(&live) != 1 ||
        live.rach_service.tx_iq_observer != NULL)
        return 3;
    dsp54_bridge_tx_iq_observer_bind(&live, &observer_a);
    return live.rach_service.tx_iq_observer == &observer_a ? 0 : 4;
}

/* Changing the receiving trace policy and partially using a quota
 * cannot change the image, cause a mismatch or be undone by a load. */
static int trace_fidelity_contract(Dsp54BridgeCtx *c, const void *snapshot,
                                   size_t len, const DspHostServices *svc)
{
    const Dsp54BridgeTrace original = c->trace;
    DspSnapshotRestore plan = {0};
    uint8_t *copy = malloc(len);
    int result = 1;
    if (!copy)
        return result;
    c->trace.policy.ports.rflog = !original.policy.ports.rflog;
    if (original.policy.ports.cobbalog != (getenv("DSP54_COBBALOG") != NULL))
        goto done;
    const bool logging = !original.policy.ports.cobbalog;
    c->trace.policy.ports.cobbalog = logging;
    c->trace.ctsi.p0f_writes = 347u;
    c->trace.cmdlevel_edges = 19u;
    /* Stack contents in the former radio port padding must never reach
     * the saved context, even if two host builds fill it differently. */
    const size_t offset = 16u + offsetof(Dsp54BridgeCtx, tick_svc.radio.reserved);
    const uint8_t zero[sizeof c->tick_svc.radio.reserved] = {0};
    memset(c->tick_svc.radio.reserved, 0xa5, sizeof zero);
    if (mad2_dsp_c54x.snapshot_save(c, copy, len) ||
        memcmp(copy + offset, zero, sizeof zero) ||
        memcmp(snapshot, copy, len) || c54x_snapshot_compare(c, snapshot, len))
        goto done;
    /* Equal length with an invalid context boundary must also fail. */
    uint32_t bytes;
    memcpy(&bytes, copy + 12u, sizeof bytes);
    if (bytes != offsetof(Dsp54BridgeCtx, trace))
        goto done;
    ++bytes;
    memcpy(copy + 12u, &bytes, sizeof bytes);
    if (!mad2_dsp_c54x.snapshot_load(c, copy, len, svc) ||
        !c54x_snapshot_compare(c, copy, len) ||
        c->trace.ctsi.p0f_writes != 347u ||
        c->trace.policy.ports.rflog != !original.policy.ports.rflog)
        goto done;
    /* A malformed collector must not discard a live partial transfer or
     * install an impossible write cursor. No restore plan may escape. */
    const size_t bad_fields[] = {
        offsetof(Dsp54CodedXcchTxState, enabled),
        offsetof(Dsp54CodedXcchTxState, word_count),
        offsetof(Dsp54CodedXcchTxState, collecting),
    };
    for (size_t i = 0; i < sizeof bad_fields / sizeof bad_fields[0]; ++i) {
        memcpy(copy, snapshot, len);
        copy[16u + DSP54_BRIDGE_SNAPSHOT_BYTES + bad_fields[i]] = 0xff;
        if (!mad2_dsp_c54x.snapshot_prepare(c, copy, len, svc, &plan) ||
            plan.data || plan.install || c54x_snapshot_compare(c, snapshot, len))
            goto done;
    }
    /* A legacy save could precede the first access to either bank.
     * The untouched one needs power-on defaults. Existing register
     * contents must survive, including firmware changes to defaults. */
    for (unsigned mask = 0; mask < 4; ++mask) {
        Dsp54CobbaRegs serial = {0};
        Dsp54CobbaPar parallel = {0};
        if (mask & 1u) {
            serial.init = 1;
            serial.reg[5] = 0x00b3u;
            serial.reg[13] = 5u;
            serial.addr = 5u;
            serial.rw = 1;
        }
        if (mask & 2u) {
            parallel.init = 1;
            parallel.agc = 0x029au;
            parallel.status = 0x0020u;
            parallel.meas_latched = 1;
        }
        memcpy(copy, snapshot, len);
        memcpy(copy + 16u + offsetof(Dsp54BridgeCtx, cobba_regs), &serial, sizeof serial);
        memcpy(copy + 16u + offsetof(Dsp54BridgeCtx, cobba_par), &parallel, sizeof parallel);
        if (mad2_dsp_c54x.snapshot_load(c, copy, len, svc) ||
            !c->cobba_regs.init || !c->cobba_par.init ||
            ((mask & 1u) && memcmp(&c->cobba_regs, &serial, sizeof serial)) ||
            ((mask & 2u) && memcmp(&c->cobba_par, &parallel, sizeof parallel)))
            goto done;
        (void)c54x_port_read(c, 0x2du);
        (void)c54x_port_read(c, 0x38u);
        if (c->trace.policy.ports.cobbalog != logging)
            goto done;
    }
    if (mad2_dsp_c54x.snapshot_prepare(c, snapshot, len, svc, &plan))
        goto done;
    ++c->trace.ctsi.p0f_writes;
    dsp_snapshot_install(&plan, c, svc);
    if (c->trace.policy.ports.cobbalog == logging &&
        c->trace.ctsi.p0f_writes == 348u && c->trace.cmdlevel_edges == 19u &&
        c->trace.policy.ports.rflog == !original.policy.ports.rflog)
        result = 0;
done:
    dsp_snapshot_discard(&plan);
    memset(c->tick_svc.radio.reserved, 0, sizeof c->tick_svc.radio.reserved);
    c->trace = original;
    free(copy);
    return result;
}

/* A cross-process envelope must not install the saving process's host ports,
 * even before the first scheduler tick or MCU HPI access can refresh them. */
int dsp54_snapshot_bindings_contract_test(Dsp54BridgeCtx *bridge,
    const void *snapshot, size_t len, const DspHostServices *services)
{
    const size_t context = 16u;
    const size_t ports = context + offsetof(Dsp54BridgeCtx, tick_svc);
    uint8_t *copy;
    DspTickServices stale = {0};
    const DspTickServices *bound;
    uint64_t expected_host_cycle;
    int result;

    if (!bridge || !snapshot || !services ||
        len < context + DSP54_BRIDGE_SNAPSHOT_BYTES)
        return 1;
    if (trace_fidelity_contract(bridge, snapshot, len, services))
        return 6;
    copy = malloc(len);
    if (!copy)
        return 2;
    memcpy(copy, snapshot, len);
    memcpy(&expected_host_cycle,
           copy + context + offsetof(Dsp54BridgeCtx, sem) +
               offsetof(Dsp54Sem, host_cycle), sizeof expected_host_cycle);
    stale.clock = (DspClock){ UINT64_MAX, UINT64_MAX };
    stale.irq.ctx = copy;
    stale.radio.rf_synth_model = UINT8_MAX;
    stale.radio.dsp_image_id = UINT8_MAX;
    stale.radio.dsp_image_error = UINT8_MAX;
    stale.radio.dsp_image_protocol = UINT8_MAX;
    stale.radio.rf_topology = UINT8_MAX;
    memcpy(copy + ports, &stale, sizeof stale);
    result = mad2_dsp_c54x.snapshot_load(bridge, copy, len, services);
    free(copy);
    if (result != 0)
        return 3;
    bound = &bridge->tick_svc;
    if (bound->clock.rtc_mono != services->clock.rtc_mono ||
        bound->clock.dsp_steps != services->clock.dsp_steps ||
        bound->irq.raise_irq != services->irq.raise_irq ||
        bound->irq.raise_fiq != services->irq.raise_fiq ||
        bound->irq.ctx != services->irq.ctx ||
        !dsp_radio_same_binding(&bound->radio, &services->radio) ||
        bound->radio.rf_synth_model != services->radio.rf_synth_model ||
        bound->radio.dsp_image_id != services->radio.dsp_image_id ||
        bound->radio.dsp_image_error != services->radio.dsp_image_error ||
        bound->radio.dsp_image_protocol != services->radio.dsp_image_protocol ||
        bound->radio.rf_topology != services->radio.rf_topology) {
        (void)mad2_dsp_c54x.snapshot_load(bridge, snapshot, len, services);
        return 4;
    }
    return bridge->sem.host_cycle == expected_host_cycle ? 0 : 5;
}

/* The bridge uses the same flat core format at an arbitrary byte offset.
 * A truncated restore must preserve the receiving mailbox. */
int dsp54_core_buffer_contract_test(Dsp54 *dsp)
{
    size_t n = dsp54_device_state_size();
    if (!n) return 1;
    uint8_t *data = malloc(2 * n + 2);
    if (!data) return 2;
    uint8_t *snapshot = data + 1;
    uint8_t *after = snapshot + n;
    const uint32_t word = 0x100A4u;
    int rc = 0;
    uint16_t saved = dsp54_hpi_read(dsp, word);
    if (!dsp54_device_save(dsp, snapshot, n - 1) ||
        dsp54_device_save(dsp, snapshot, n))
        rc = 3;
    if (!rc) {
        uint16_t changed = saved ^ 0x55AA;
        dsp54_hpi_write(dsp, word, changed);
        if (!dsp54_device_restore(dsp, snapshot, n - 1) ||
            !dsp54_device_restore(dsp, snapshot, n + 1) ||
            dsp54_hpi_read(dsp, word) != changed)
            rc = 4;
        if (dsp54_device_restore(dsp, snapshot, n) ||
            dsp54_device_save(dsp, after, n) ||
            memcmp(snapshot, after, n) || dsp54_hpi_read(dsp, word) != saved)
            rc = 5;
    }
    free(data);
    return rc;
}
