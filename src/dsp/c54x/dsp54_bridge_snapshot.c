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


/* v79 separates the P09 match from the first readable block. */
#define DSP54_SNAP_MAGIC "D54SNAP\0"
#define DSP54_SNAP_VERSION 79u
#define DSP54_SNAP_HDR 16u

_Static_assert(DSP54_BRIDGE_SNAPSHOT_BYTES + sizeof(Dsp54BridgeTrace) ==
               sizeof(Dsp54BridgeCtx), "trace must terminate the bridge");

static int dsp54_snapshot_protocol_matches_machine(
    const uint8_t *saved_context, uint8_t live_protocol,
    uint8_t live_error)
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
    CLEAR_HOST(tick_svc.irq.raise_irq);
    CLEAR_HOST(tick_svc.irq.raise_fiq);
    CLEAR_HOST(tick_svc.irq.ctx);
    CLEAR_HOST(tick_svc.radio.rf_endpoint);
    CLEAR_HOST(tick_svc.radio.reserved);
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
    size_t n = DSP54_BRIDGE_SNAPSHOT_BYTES;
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
    /* PA09 cadence is guest state. Its live trace cannot veto a save. */
    return dsp54_descriptor_oracle_active(c) ||
           (c && (c->accessory.controller.board || c->accessory.external || c->accessory.infrared)) ||
           (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED &&
            (c->pa09_compare.mode != DSP54_PA09_PROBE_CADENCE ||
             !dsp54_rf_topology_has_pa09(c->tick_svc.radio.rf_topology)));
}

/* v77 stores just the two contiguous runs of TX collector fields.
 * Copying the native stamp as a struct also copies two bytes of stack
 * padding after valid. The image is byte-aligned, like the input buffer. */
#define FIELD_END(type, field) (offsetof(type, field) + sizeof(((type *)0)->field))
typedef struct {
    uint8_t collector[FIELD_END(Dsp54CodedXcchTxState, rejected)];
    uint8_t stamp[FIELD_END(Dsp54CodedXcchTxStamp, valid)];
} TxImage;
#undef FIELD_END
_Static_assert(sizeof(TxImage) == 101u, "review the v77 coded TX layout");

static TxImage snapshot_tx(const Dsp54RfRuntime *runtime)
{
    TxImage image = {0};
    if (runtime) {
        const Dsp54CodedXcchTxState *tx = &runtime->coded_xcch_tx;
        memcpy(image.collector, tx, sizeof image.collector);
        memcpy(image.stamp, &tx->stamp, sizeof image.stamp);
    }
    return image;
}

/* Decode before allocating a replacement core. A missing runtime has
 * one representation, so clearing enabled cannot silently lose a block. */
static bool decode_tx(Dsp54CodedXcchTxState *tx, const uint8_t *data)
{
    static const TxImage empty;
    TxImage image;
    memcpy(&image, data, sizeof image);
    memcpy(tx, image.collector, sizeof image.collector);
    memcpy(&tx->stamp, image.stamp, sizeof image.stamp);
    if (!tx->enabled)
        return memcmp(&image, &empty, sizeof image) == 0;
    return tx->enabled == 1u && tx->word_count <= DSP54_CODED_XCCH_TX_WORDS &&
           tx->collecting <= 1u && tx->ready <= 1u && tx->rejected <= 1u &&
           tx->stamp.air_origin_valid <= 1u && tx->stamp.valid <= 1u;
}

size_t c54x_snapshot_size(void *ctx)
{
    const Dsp54BridgeCtx *c = ctx;
    if (!c || c->state != 1 || !c->dsp || dsp54_snapshot_diagnostic_active(c))
        return 0;
    return DSP54_SNAP_HDR + DSP54_BRIDGE_SNAPSHOT_BYTES +
           sizeof(TxImage) + dsp54_device_state_size();
}

bool c54x_snapshot_accepts_size(void *ctx, size_t size)
{
    return size && size == c54x_snapshot_size(ctx);
}

int c54x_snapshot_save(void *ctx, void *buf, size_t len)
{
    Dsp54BridgeCtx *c = ctx;
    const size_t tx_off = DSP54_SNAP_HDR + DSP54_BRIDGE_SNAPSHOT_BYTES;
    if (!buf || !c54x_snapshot_accepts_size(c, len))
        return -1;
    c->sem.bscr_hint_edges = dsp54_hint_edges(c->dsp);
    memset(buf, 0, len);
    memcpy(buf, DSP54_SNAP_MAGIC, 8);
    uint32_t ver = DSP54_SNAP_VERSION, cb = (uint32_t)DSP54_BRIDGE_SNAPSHOT_BYTES;
    memcpy((uint8_t*)buf + 8, &ver, 4);
    memcpy((uint8_t*)buf + 12, &cb, 4);
    memcpy((uint8_t*)buf + DSP54_SNAP_HDR, c, DSP54_BRIDGE_SNAPSHOT_BYTES);
    ((uint8_t*)buf)[DSP54_SNAP_HDR + offsetof(Dsp54BridgeCtx, cmdlevel_sample_current)] = 0;
    dsp54_snapshot_clear_host_fields((uint8_t *)buf + DSP54_SNAP_HDR);
    const TxImage tx = snapshot_tx(c->sem.rf_runtime);
    memcpy((uint8_t *)buf + tx_off, &tx, sizeof tx);
    return dsp54_device_save(c->dsp, (uint8_t *)buf + tx_off + sizeof tx,
                             dsp54_device_state_size());
}

typedef struct {
    const uint8_t *context;  /* Borrowed until install or discard. */
    Dsp54DeviceRestore *device;
    Dsp54RfRuntime *runtime;
} BridgeRestore;

static void release_restore(void *data)
{
    BridgeRestore *restore = data;
    free(restore->device);
    free(restore->runtime);
    free(restore);
}

static void install_restore(void *ctx, void *data, const DspHostServices *svc);

int c54x_snapshot_prepare(void *ctx, const void *buf, size_t len,
                          const DspHostServices *svc, DspSnapshotRestore *out)
{
    Dsp54BridgeCtx *c = ctx;
    if (!svc || !buf || !c54x_snapshot_accepts_size(c, len) ||
        memcmp(buf, DSP54_SNAP_MAGIC, 8) != 0)
        return -1;
    uint32_t ver, cb;
    memcpy(&ver, (const uint8_t*)buf + 8, 4);
    memcpy(&cb, (const uint8_t*)buf + 12, 4);
    if (ver != DSP54_SNAP_VERSION || cb != DSP54_BRIDGE_SNAPSHOT_BYTES)
        return -1;                      /* incompatible schema: reject cleanly */
    size_t tx_off = DSP54_SNAP_HDR + cb;
    Dsp54CodedXcchTxState saved_tx = {0};
    const size_t core_off = tx_off + sizeof(TxImage);
    if (!decode_tx(&saved_tx, (const uint8_t *)buf + tx_off))
        return -1;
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
        memcmp(context + offsetof(Dsp54BridgeCtx, accessory.infrared),
               &c->accessory.infrared, sizeof c->accessory.infrared) ||
        memcmp(context + offsetof(Dsp54BridgeCtx, accessory.external),
               &c->accessory.external, sizeof c->accessory.external))
        return -1;
    uint16_t mode;
    uint64_t low_due;
    memcpy(&low_due, context + offsetof(Dsp54BridgeCtx, accessory.tx_low_due), sizeof low_due);
    memcpy(&mode, context + offsetof(Dsp54BridgeCtx, accessory.control), sizeof mode);
    const bool paired = (mode & DSP54_ACCIF_SIR) ||
                        (c->accessory.rs232_fitted && dsp54_accif_x80_mode(mode));
    if (memcmp(context + offsetof(Dsp54BridgeCtx, accessory.ir_fitted),
               &c->accessory.ir_fitted, sizeof c->accessory.ir_fitted) ||
        memcmp(context + offsetof(Dsp54BridgeCtx, accessory.rs232_fitted),
               &c->accessory.rs232_fitted, sizeof c->accessory.rs232_fitted) ||
        context[offsetof(Dsp54BridgeCtx, accessory.ir_shutdown)] > 1 ||
        (mode & ~DSP54_ACCIF_MODE_MASK) || (mode && !c->accessory.ir_fitted && !c->accessory.rs232_fitted) ||
        (low_due && (!paired || low_due == UINT64_MAX)))
        return -1;
    Dsp54Mu4Link link;
    memcpy(&link, context + offsetof(Dsp54BridgeCtx, accessory.link), sizeof link);
    if (link.reply_end > MU4_FBUS_ACK_WORDS || link.reply_next > link.reply_end ||
        link.startup_phase > MU4_STARTUP_REGISTRATION ||
        link.powerup_next >= (link.startup_phase == MU4_STARTUP_REGISTRATION
            ? MU4_FBUS_REGISTRATION_WORDS : MU4_FBUS_POWERUP_WORDS) ||
        !mu4_fbus_keys_valid(&link.keys))
        return -1;
    /* The saved service pointers belong to the writer. Use the receiving
     * machine's protocol and reserve all resources before changing state. */
    if (!dsp54_snapshot_protocol_matches_machine(context, svc->radio.dsp_image_protocol,
                                                  svc->radio.dsp_image_error))
        return -1;
    BridgeRestore *restore = calloc(1, sizeof *restore);
    if (!restore)
        return -1;
    restore->context = context;
    restore->device = dsp54_device_prepare_restore(c->dsp,
        (const uint8_t *)buf + core_off, len - core_off);
    if (!restore->device) {
        release_restore(restore);
        return -1;
    }
    if (saved_tx.enabled) {
        restore->runtime = calloc(1, sizeof *restore->runtime);
        if (!restore->runtime) {
            release_restore(restore);
            return -1;
        }
        restore->runtime->coded_xcch_tx = saved_tx;
        restore->runtime->tx_lane_base = dsp54_bridge_tx_lane_base(svc->radio.dsp_image_protocol);
    }
    *out = (DspSnapshotRestore){restore, install_restore, release_restore};
    return 0;
}

static void install_restore(void *ctx, void *data, const DspHostServices *svc)
{
    Dsp54BridgeCtx *c = ctx;
    BridgeRestore *restore = data;
    const struct Dct3Machine *mach = svc->observer.mach;
    Dsp54 *live_dsp = c->dsp;
    struct Mad2 *live_owner = c->owner;
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESTORE,
                                      DSP54_RF_SCHEDULE_REASON_RESTORE);
    dsp54_device_install_restore(live_dsp, restore->device);
    /* Rebuild the native address interest before freeing the old bitmap. */
    mad2_dsp_data_write_observers_init(live_dsp, restore->runtime);
    /* Keep the live output budget. A restored generation number cannot
     * continue a target selection made on the previous timeline. */
    if (restore->runtime && c->sem.rf_runtime) {
        restore->runtime->pa09_trace = c->sem.rf_runtime->pa09_trace;
        if (restore->runtime->pa09_trace.selected)
            restore->runtime->pa09_trace.retired = 1u;
    }
    free(c->sem.rf_runtime);
    memcpy(c, restore->context, DSP54_BRIDGE_SNAPSHOT_BYTES);
    /* Tick services and RACH are bound by the receiving machine. */
    dsp54_snapshot_clear_host_fields((uint8_t *)c);
    c->accessory.external = NULL;
    c->accessory.infrared = NULL;
    c->accessory.controller = (Dsp54Mu4Controller){0};
    c->cmdlevel_sample_current = 0;
    /* rebind instance identity and host-side callbacks */
    c->dsp = live_dsp;
    c->sem.rf_runtime = restore->runtime;
    restore->runtime = NULL;
    c->owner = live_owner;
    dsp54_bridge_cobba_start(c);
    /* The optional borrowed IQ observer belongs to the caller's sidecar, not
     * to a cross-process bridge snapshot. The owner reattaches it after load. */
    dsp54_snapshot_clear_tx_iq_observer(c);
    /* Rebind the code pointer rather than restoring its serialized value. */
    c->p39.block_commit_cb = cobba_p39_block_commit;
    c->p39.block_commit_opaque = &c->tick_svc.radio;
    dsp54_bridge_snapshot_set_active_ctx(c);
    native_d2m_observer_invalidate_snapshot(mach);
    c54x_snapshot_rebind(c, svc);
}


/* Compare the restored guest state without following saved host pointers.
 * The observer bindings belong to the receiving bridge. */
int c54x_snapshot_compare(const Dsp54BridgeCtx *c, const void *env, size_t elen)
{
    if (!c || !c->dsp || !env || elen < DSP54_SNAP_HDR) return -1;
    if (memcmp(env, DSP54_SNAP_MAGIC, 8) != 0) return -1;
    uint32_t ver = 0, cb = 0;
    memcpy(&ver, (const char*)env + 8, 4);
    memcpy(&cb, (const char*)env + 12, 4);
    if (ver != DSP54_SNAP_VERSION || cb != DSP54_BRIDGE_SNAPSHOT_BYTES) return -2;
    size_t tx_off = DSP54_SNAP_HDR + DSP54_BRIDGE_SNAPSHOT_BYTES;
    const TxImage tx = snapshot_tx(c->sem.rf_runtime);
    size_t core_off = tx_off + sizeof tx;
    if (elen <= core_off || memcmp((const uint8_t *)env + tx_off, &tx, sizeof tx))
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
    if (!live || !saved_context || context_len != DSP54_BRIDGE_SNAPSHOT_BYTES)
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
