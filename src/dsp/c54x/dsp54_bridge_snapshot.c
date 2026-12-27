/* The native snapshot envelope lives outside backend lifecycle. The core handle
 * remains process-local: restore loads into the live Dsp54 and rebinds bridge
 * context pointers, preserving observer hooks attached to that handle. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_txlanes.h"
#include "harness/d2m_observe.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>


/* Version 76 identifies the selected clock even for an explicit 7/2. */
#define DSP54_SNAP_MAGIC "D54SNAP\0"
#define DSP54_SNAP_VERSION 76u
#define DSP54_SNAP_HDR 16u

static int dsp54_snapshot_protocol_matches_machine(
    const uint8_t *saved_context, uint8_t live_protocol,
    uint8_t live_error,
    uint8_t *saved_protocol_out, uint8_t *saved_valid_out)
{
    uint8_t saved_protocol = 0u;
    uint8_t saved_valid = 0u;

    if (!saved_context)
        return 0;
    /* The envelope's raw context may not be naturally aligned. Copy these
     * scalar identity bytes rather than dereferencing a cast struct view. */
    memcpy(&saved_protocol,
           saved_context + offsetof(Dsp54BridgeCtx, selected_image_protocol),
           sizeof saved_protocol);
    memcpy(&saved_valid,
           saved_context + offsetof(Dsp54BridgeCtx,
                                    selected_image_protocol_valid),
           sizeof saved_valid);
    if (saved_protocol_out)
        *saved_protocol_out = saved_protocol;
    if (saved_valid_out)
        *saved_valid_out = saved_valid;
    return live_error == (uint8_t)DSP54_IMAGE_RESOLVE_OK &&
           live_protocol != (uint8_t)DSP54_RF_PROTOCOL_UNKNOWN &&
           saved_valid == 1u &&
           saved_protocol == live_protocol;
}

/* The device image and bridge context must contain no host bindings.
 * The RACH service is exclusively borrowed pointers. The next tick binds it
 * to the receiving radio. Never assume the buffer has struct alignment. */
static void dsp54_snapshot_clear_host_fields(uint8_t *dst)
{
#define CLEAR_HOST(member) do { \
    const size_t bytes = sizeof(((Dsp54BridgeCtx *)0)->member); \
    memset(dst + offsetof(Dsp54BridgeCtx, member), 0, bytes); \
} while (0)
    CLEAR_HOST(owner);
    CLEAR_HOST(dsp);
    CLEAR_HOST(p39.block_commit_cb);
    CLEAR_HOST(p39.block_commit_opaque);
    CLEAR_HOST(tick_svc.mem.base);
    CLEAR_HOST(tick_svc.irq.raise_irq);
    CLEAR_HOST(tick_svc.irq.raise_fiq);
    CLEAR_HOST(tick_svc.irq.ctx);
    CLEAR_HOST(tick_svc.radio.rf);
    CLEAR_HOST(rach_service);
    CLEAR_HOST(sem.rf_runtime);
#undef CLEAR_HOST
}

/* Fidelity probe only. Compare all emulated bytes with the same host
 * fields removed from the live context and the supplied image. */
static int dsp54_snapshot_context_matches(const void *saved_context,
                                          const Dsp54BridgeCtx *live)
{
    if (!saved_context || !live) return 0;
    size_t n = sizeof *live;
    uint8_t *pair = malloc(n * 2);
    if (!pair) return 0;
    memcpy(pair, saved_context, n);
    memcpy(pair + n, live, n);
    dsp54_snapshot_clear_host_fields(pair);
    dsp54_snapshot_clear_host_fields(pair + n);
    int same = !memcmp(pair, pair + n, n);
    free(pair);
    return same;
}

static void dsp54_snapshot_clear_tx_iq_observer(Dsp54BridgeCtx *bridge)
{
    bridge->rach_service.tx_iq_observer = NULL;
}

static int dsp54_snapshot_diagnostic_active(const Dsp54BridgeCtx *c)
{
    /* The native PA09 cadence is part of the saved bridge context.
     * Independent diagnostic probes and the descriptor oracle are outside it. */
    return dsp54_descriptor_oracle_active(c) ||
           (c && (c->accessory.controller.board || c->accessory.external)) ||
           dsp54_diag_pa09_probe_mode() != DSP54_PA09_PROBE_DISABLED ||
           (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED &&
            (c->pa09_compare.mode != DSP54_PA09_PROBE_CADENCE ||
             !dsp54_rf_topology_has_pa09(c->tick_svc.radio.rf_topology)));
}

static size_t snapshot_size(void)
{
    return DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx) +
           sizeof(Dsp54CodedXcchTxRuntime) + dsp54_device_state_size();
}

size_t c54x_snapshot_size_impl(struct Mad2 *m)
{
    Dsp54BridgeCtx *c = m ? m->dsp_backend : NULL;
    if (!c || c->state != 1 || !c->dsp || dsp54_snapshot_diagnostic_active(c))
        return 0;
    return snapshot_size();
}

bool c54x_snapshot_accepts_size_impl(const Dsp54BridgeCtx *c, size_t size)
{
    return c && c->state == 1 && c->dsp && !dsp54_snapshot_diagnostic_active(c) &&
           size == snapshot_size();
}

int c54x_snapshot_save_impl(struct Mad2* m, void* buf, size_t len)
{
    Dsp54BridgeCtx* c = m ? (Dsp54BridgeCtx*)m->dsp_backend : 0;
    const size_t tx_off = DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx);
    if (!buf || !c54x_snapshot_accepts_size_impl(c, len))
        return -1;
    c->sem.bscr_hint_edges = dsp54_hint_edges(c->dsp);
    memset(buf, 0, len);
    memcpy(buf, DSP54_SNAP_MAGIC, 8);
    uint32_t ver = DSP54_SNAP_VERSION, cb = (uint32_t)sizeof(Dsp54BridgeCtx);
    memcpy((uint8_t*)buf + 8, &ver, 4);
    memcpy((uint8_t*)buf + 12, &cb, 4);
    memcpy((uint8_t*)buf + DSP54_SNAP_HDR, c, sizeof(Dsp54BridgeCtx));
    ((uint8_t*)buf)[DSP54_SNAP_HDR + offsetof(Dsp54BridgeCtx, cmdlevel_sample_current)] = 0;
    dsp54_snapshot_clear_host_fields((uint8_t *)buf + DSP54_SNAP_HDR);
    /* The next-due bound is transient test-shim state, never a
     * scheduling input; serialize it as zero in both fields. */
    memset((uint8_t*)buf + DSP54_SNAP_HDR +
               offsetof(Dsp54BridgeCtx, next_due_mono),
           0, sizeof c->next_due_mono + sizeof c->next_due_generation);
    if (c->sem.rf_runtime)
        memcpy((uint8_t*)buf + tx_off, &c->sem.rf_runtime->coded_xcch_tx,
               sizeof(Dsp54CodedXcchTxRuntime));
    return dsp54_device_save(c->dsp, (uint8_t *)buf + tx_off + sizeof(Dsp54CodedXcchTxRuntime),
                             dsp54_device_state_size());
}

int c54x_snapshot_load_impl(Dsp54BridgeCtx* c, const void* buf, size_t len,
                           const struct Dct3Machine* mach,
                           const DspRadioPort* live_radio)
{
    struct Mad2* live_owner;
    uint8_t saved_protocol = 0u, saved_protocol_valid = 0u;
    uint8_t live_image_protocol = 0u, live_image_error = 0u;
    if (dsp54_snapshot_diagnostic_active(c))
        return -1;
    if (!buf || !c54x_snapshot_accepts_size_impl(c, len) || memcmp(buf, DSP54_SNAP_MAGIC, 8) != 0)
        return -1;
    uint32_t ver, cb;
    memcpy(&ver, (const uint8_t*)buf + 8, 4);
    memcpy(&cb, (const uint8_t*)buf + 12, 4);
    if (ver != DSP54_SNAP_VERSION || cb != sizeof(Dsp54BridgeCtx))
        return -1;                      /* incompatible schema: reject cleanly */
    size_t tx_off = DSP54_SNAP_HDR + cb;
    Dsp54CodedXcchTxRuntime saved_tx;
    const size_t core_off = tx_off + sizeof saved_tx;
    const uint8_t *context = (const uint8_t *)buf + DSP54_SNAP_HDR;
    /* The live board owns the clock. Compare both parts of a fixed
     * grant before touching the device, even for equivalent fractions. */
    if (context[offsetof(Dsp54BridgeCtx, sem.clock_source)] != c->sem.clock_source ||
        memcmp(context + offsetof(Dsp54BridgeCtx, sem.ratio_num),
               &c->sem.ratio_num, sizeof c->sem.ratio_num) ||
        memcmp(context + offsetof(Dsp54BridgeCtx, sem.ratio_den),
               &c->sem.ratio_den, sizeof c->sem.ratio_den))
        return -1;
    /* A bound music board or external FBUS cannot be saved. Both live
     * bindings were checked for NULL above. Reject foreign pointer bytes
     * before restoring any device state. */
    if (memcmp(context + offsetof(Dsp54BridgeCtx, accessory.controller.board),
               &c->accessory.controller.board, sizeof c->accessory.controller.board) ||
        memcmp(context + offsetof(Dsp54BridgeCtx, accessory.external),
               &c->accessory.external, sizeof c->accessory.external))
        return -1;
    Dsp54Mu4Link link;
    memcpy(&link, context + offsetof(Dsp54BridgeCtx, accessory.link), sizeof link);
    if (link.reply_end > MU4_FBUS_ACK_WORDS || link.reply_next > link.reply_end ||
        link.startup_phase > MU4_STARTUP_REGISTRATION ||
        link.powerup_next >= (link.startup_phase == MU4_STARTUP_REGISTRATION
            ? MU4_FBUS_REGISTRATION_WORDS : MU4_FBUS_POWERUP_WORDS) ||
        !mu4_fbus_keys_valid(&link.keys))
        return -1;
    memcpy(&saved_tx, (const uint8_t *)buf + tx_off, sizeof saved_tx);
    /* Read only the authoritative live scalar projection. The serialized
     * tick_svc inside the candidate context is untrusted until this check. */
    if (live_radio) {
        live_image_protocol = live_radio->dsp_image_protocol;
        live_image_error = live_radio->dsp_image_error;
    }
    if (!dsp54_snapshot_protocol_matches_machine(
            (const uint8_t *)buf + DSP54_SNAP_HDR,
            live_image_protocol, live_image_error,
            &saved_protocol, &saved_protocol_valid)) {
        return -1;
    }
    /* Keep the live device handle and rebind host pointers after restore. */
    Dsp54* live_dsp = c->dsp;
    if (!live_dsp) return -1;
    Dsp54RfRuntime *runtime = NULL;
    if (saved_tx.collector.enabled) {
        runtime = calloc(1u, sizeof *runtime);
        if (!runtime)
            return -1;
        runtime->coded_xcch_tx = saved_tx;
        runtime->tx_lane_base = dsp54_bridge_tx_lane_base(live_image_protocol);
    }
    /* Restore the core before migrating bridge deadlines to its clock. */
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESTORE, DSP54_RF_SCHEDULE_REASON_RESTORE);
    if (dsp54_device_restore(live_dsp, (const uint8_t *)buf + core_off,
                              len - core_off) != 0) {
        free(runtime);
        return -1;
    }
    /* Rebuild the native address interest before freeing the old bitmap. */
    mad2_dsp_data_write_observers_init(live_dsp, runtime);
    live_owner = c->owner;
    free(c->sem.rf_runtime);
    memcpy(c, (const uint8_t*)buf + DSP54_SNAP_HDR, cb);
    /* Do not accept process addresses from an earlier v63 writer either.
     * Tick services and RACH are bound by the receiving machine. */
    dsp54_snapshot_clear_host_fields((uint8_t *)c);
    c->accessory.external = NULL;
    c->accessory.controller = (Dsp54Mu4Controller){0};
    c->cmdlevel_sample_current = 0;
    /* rebind instance identity and host-side callbacks */
    c->dsp = live_dsp;
    c->sem.rf_runtime = runtime;
    c->owner = live_owner;
    /* The optional borrowed IQ observer belongs to the caller's sidecar, not
     * to a cross-process bridge snapshot. The owner reattaches it after load. */
    dsp54_snapshot_clear_tx_iq_observer(c);
    /* Rebind the code pointer rather than restoring its serialized value. */
    c->p39.block_commit_cb = cobba_p39_block_commit;
    c->p39.block_commit_opaque = mach ? (void *)&mach->cobba_rf : NULL;
    dsp54_bridge_snapshot_set_active_ctx(c);
    dsp54_ring_snapshot_invalidate();
    native_d2m_observer_invalidate_snapshot(mach);
    return 0;
}


/* Unit 10 fidelity probe: after a save+load round trip on the live
 * instance, emulated bridge state must equal the envelope's context section.
 * Caller-owned observer pointers are excluded and rebound by their owner;
 * the restored core must equal a fresh capture of the live core image. */
int mad2_dsp_c54x_test_snapshot_fidelity(struct Mad2* m,
                                         const void* env, size_t elen)
{
    Dsp54BridgeCtx* c = m ? (Dsp54BridgeCtx*)m->dsp_backend : 0;
    if (!c || !env || elen < DSP54_SNAP_HDR) return -1;
    if (memcmp(env, DSP54_SNAP_MAGIC, 8) != 0) return -1;
    uint32_t ver = 0, cb = 0;
    memcpy(&ver, (const char*)env + 8, 4);
    memcpy(&cb, (const char*)env + 12, 4);
    if (ver != DSP54_SNAP_VERSION || cb != sizeof(Dsp54BridgeCtx)) return -2;
    size_t tx_off = DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx);
    Dsp54CodedXcchTxRuntime empty_tx = {0};
    size_t core_off = tx_off + sizeof empty_tx;
    const Dsp54CodedXcchTxRuntime *live_tx = c->sem.rf_runtime
        ? &c->sem.rf_runtime->coded_xcch_tx : &empty_tx;
    if (elen <= core_off || memcmp((const uint8_t *)env + tx_off,
                                  live_tx, sizeof *live_tx))
        return -3;
    /* Compare all emulated bytes independently of host bindings. */
    if (!dsp54_snapshot_context_matches(
            (const char*)env + DSP54_SNAP_HDR, c))
        return -4;
    if (elen - core_off != dsp54_device_state_size())
        return -5;
    void *state = malloc(elen - core_off);
    if (!state)
        return -6;
    int mismatch = dsp54_device_save(c->dsp, state, elen - core_off) ||
        memcmp(state, (const uint8_t *)env + core_off, elen - core_off);
    free(state);
    return mismatch ? -7 : 0;
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_snapshot_context_matches(
    const Dsp54BridgeCtx *live, const void *saved_context, size_t context_len)
{
    if (!live || !saved_context || context_len != sizeof *live)
        return -1;
    return dsp54_snapshot_context_matches(saved_context, live);
}

int mad2_dsp_c54x_test_snapshot_clear_tx_iq_observer(Dsp54BridgeCtx *bridge)
{
    if (!bridge)
        return -1;
    dsp54_snapshot_clear_tx_iq_observer(bridge);
    return bridge->rach_service.tx_iq_observer == NULL;
}
#endif
