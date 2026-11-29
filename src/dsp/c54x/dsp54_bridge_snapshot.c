/* Snapshot envelope and staging live outside backend lifecycle. The core handle
 * remains process-local: restore loads into the live Dsp54 and rebinds bridge
 * context pointers, preserving observer hooks attached to that handle. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_descriptor_oracle.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_backend_internal.h"
#include "dsp54_bridge_txlanes.h"
#include "harness/d2m_observe.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern unsigned long long g_c54x_bscr_hint_edges;

/* ---- Versioned backend snapshot envelope (Unit 10 slice 1) ------------- */
/* Layout: magic "D54SNAP\0" | u32 version | u32 ctx_bytes | Dsp54BridgeCtx
 * raw copy | C54x core blob (c54x_snapshot_save image).  Pointer members of
 * the context are excluded from the contract and rebound on load; the core
 * blob travels through a private temp file because the interpreter's
 * snapshot codec is file-based. */
#define DSP54_SNAP_MAGIC "D54SNAP\0"
/* v48 retains the ROM4 receive IRQ owner and pending TS0 capture after the
 * v47 P39 cipher transfer state. Older bridge layouts cannot load. */
#define DSP54_SNAP_VERSION 48u
#define DSP54_SNAP_HDR 16u
/* Private staging file for the file-based C54x core snapshot codec. The
 * staging directory is supplied per snapshot by src/harness/snapshot.c
 * (next to the machine image) via dsp54_core_snap_stage_dir(); unset means
 * the /tmp default. No env parsing lives here (DEBT-DIAG-001). Only the
 * staging location moves; the snapshot bytes and the fail-closed save/load
 * contract are unchanged. */
#define DSP54_CORE_TMP_DEFAULT "/tmp/.dsp54_core_snap.bin"
static char DSP54_CORE_TMP_DIR[4096];
static int DSP54_CORE_TMP_DIR_INVALID;
void dsp54_core_snap_stage_dir(const char *dir)
{
    size_t n;
    if (!dir || !*dir) {
        DSP54_CORE_TMP_DIR[0] = 0;
        DSP54_CORE_TMP_DIR_INVALID = 0;
        return;
    }
    n = strlen(dir);
    if (n >= sizeof DSP54_CORE_TMP_DIR) {
        DSP54_CORE_TMP_DIR[0] = 0;
        DSP54_CORE_TMP_DIR_INVALID = 1;
        return;
    }
    memcpy(DSP54_CORE_TMP_DIR, dir, n + 1u);
    DSP54_CORE_TMP_DIR_INVALID = 0;
}
const char *dsp54_core_tmp_path(void)
{
    static const char suffix[] = "/.dsp54_core_snap.bin";
    static char buf[4096];
    size_t dir_len;
    if (DSP54_CORE_TMP_DIR_INVALID) return NULL;
    if (!DSP54_CORE_TMP_DIR[0]) return DSP54_CORE_TMP_DEFAULT;
    dir_len = strlen(DSP54_CORE_TMP_DIR);
    if (dir_len + sizeof suffix > sizeof buf) return NULL;
    memcpy(buf, DSP54_CORE_TMP_DIR, dir_len);
    memcpy(buf + dir_len, suffix, sizeof suffix);
    return buf;
}

// Single current schema: exact version and exact context size. Historical
// envelopes do not load (snapshot backward compatibility unsupported).
static int dsp54_snapshot_schema_supported(uint32_t ver, uint32_t cb)
{
    return ver == DSP54_SNAP_VERSION && cb == sizeof(Dsp54BridgeCtx);
}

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

static int dsp54_snapshot_context_matches(const void *saved_context,
                                          const Dsp54BridgeCtx *live)
{
    const size_t observer_start = offsetof(Dsp54BridgeCtx, rach_service) + offsetof(GsmRfRachServiceContext, tx_iq_observer);
    const size_t observer_end = observer_start + sizeof live->rach_service.tx_iq_observer;
    const size_t transient_start = offsetof(Dsp54BridgeCtx, snap_cache);
    const size_t transient_end = offsetof(Dsp54BridgeCtx, snap_len) +
                                 sizeof live->snap_len;
    const uint8_t *saved = (const uint8_t *)saved_context;
    const uint8_t *current = (const uint8_t *)live;

    /* snap_cache/snap_len are save-side staging state. They are deliberately
     * dropped by load, so neither their pointer nor their cached byte count is
     * part of the restored-context fidelity contract. */
    return saved && live && observer_end <= transient_start &&
           transient_end <= sizeof *live &&
           !memcmp(saved, current, observer_start) &&
           !memcmp(saved + observer_end, current + observer_end,
                   transient_start - observer_end) &&
           !memcmp(saved + transient_end, current + transient_end,
                   sizeof *live - transient_end);
}

static void dsp54_snapshot_clear_tx_iq_observer(Dsp54BridgeCtx *bridge)
{
    bridge->rach_service.tx_iq_observer = NULL;
}

static void dsp54_snapshot_drop_core_cache(Dsp54BridgeCtx *c)
{
    if (!c)
        return;
    free(c->snap_cache);
    c->snap_cache = NULL;
    c->snap_len = 0;
}

/* Capture one complete core image into the temporary cache.  The cache is a
 * staging buffer for a single save operation; retaining it across emulation
 * steps would pair a new context with an old core image. */
static int dsp54_snapshot_refresh_core_cache(Dsp54BridgeCtx *c)
{
    FILE *f = NULL;
    void *fresh = NULL;
    long n;
    size_t bytes;
    const char *core_path;

    /* UNFAITHFULL probe state has no replay contract. Refuse active-mode
     * snapshots even before lazy core installation or with a valid cache. */
    if (dsp54_descriptor_oracle_active(c) ||
        (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED) ||
        dsp54_diag_pa09_probe_mode() != DSP54_PA09_PROBE_DISABLED)
        return -1;
    if (!c || c->state != 1 || !c->dsp)
        return -1;
    core_path = dsp54_core_tmp_path();
    if (!core_path)
        return -1;
    dsp54_snapshot_drop_core_cache(c);
    if (dsp54_core_snapshot_save(c->dsp, core_path) != 0)
        return -1;
    f = fopen(core_path, "rb");
    if (!f)
        return -1;
    if (fseek(f, 0, SEEK_END) != 0)
        goto fail;
    n = ftell(f);
    if (n <= 0 || fseek(f, 0, SEEK_SET) != 0)
        goto fail;
    bytes = (size_t)n;
    if ((long)bytes != n)
        goto fail;
    fresh = malloc(bytes);
    if (!fresh || fread(fresh, 1, bytes, f) != bytes)
        goto fail;
    if (fclose(f) != 0) {
        f = NULL;
        goto fail;
    }
    f = NULL;
    c->snap_cache = fresh;
    c->snap_len = bytes;
    return 0;

fail:
    if (f)
        fclose(f);
    free(fresh);
    return -1;
}

size_t c54x_snapshot_size_impl(struct Mad2* m)
{
    Dsp54BridgeCtx* c = m ? (Dsp54BridgeCtx*)m->dsp_backend : 0;
    /* UNFAITHFULL probe state has no replay contract. Refuse active-mode
     * snapshots even before lazy core installation or with a valid cache. */
    if (dsp54_descriptor_oracle_active(c) ||
        (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED) ||
        dsp54_diag_pa09_probe_mode() != DSP54_PA09_PROBE_DISABLED)
        return 0; /* Refuse even when a previous core cache already exists. */
    if (!c || c->state != 1 || !c->dsp)
        return 0;                       /* unsupported until the core exists */
    if (!c->snap_cache && dsp54_snapshot_refresh_core_cache(c) != 0)
        return 0;
    return DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx) + c->snap_len;
}


int c54x_snapshot_save_impl(struct Mad2* m, void* buf, size_t len)
{
    Dsp54BridgeCtx* c = m ? (Dsp54BridgeCtx*)m->dsp_backend : 0;
    size_t need;
    /* UNFAITHFULL probe state has no replay contract. Refuse active-mode
     * snapshots even before lazy core installation or with a valid cache. */
    if (dsp54_descriptor_oracle_active(c) ||
        (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED) ||
        dsp54_diag_pa09_probe_mode() != DSP54_PA09_PROBE_DISABLED)
        return -1;
    if (!c || !buf || dsp54_snapshot_refresh_core_cache(c) != 0)
        return -1;
    need = DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx) + c->snap_len;
    if (len < need || !c->snap_cache) {
        dsp54_snapshot_drop_core_cache(c);
        return -1;
    }
    /* Keep the core-owned absolute BSCR edge count in the context envelope;
     * it is not part of the file-based C54x image and must survive a fresh
     * process restore. */
    c->sem.bscr_hint_edges = (uint64_t)g_c54x_bscr_hint_edges;
    memset(buf, 0, len);
    memcpy(buf, DSP54_SNAP_MAGIC, 8);
    uint32_t ver = DSP54_SNAP_VERSION, cb = (uint32_t)sizeof(Dsp54BridgeCtx);
    memcpy((uint8_t*)buf + 8, &ver, 4);
    memcpy((uint8_t*)buf + 12, &cb, 4);
    memcpy((uint8_t*)buf + DSP54_SNAP_HDR, c, sizeof(Dsp54BridgeCtx));
    /* RF runtime is process-local transient work, never snapshot payload.
     * Scrub the reserved pointer slot in the copied context without changing
     * the physical schema size or version. */
    memset((uint8_t*)buf + DSP54_SNAP_HDR +
               offsetof(Dsp54BridgeCtx, sem) +
               offsetof(Dsp54Sem, rf_runtime),
           0, sizeof c->sem.rf_runtime);
    /* The next-due bound is transient test-shim state, never a
     * scheduling input; serialize it as zero in both fields. */
    memset((uint8_t*)buf + DSP54_SNAP_HDR +
               offsetof(Dsp54BridgeCtx, next_due_mono),
           0, sizeof c->next_due_mono + sizeof c->next_due_generation);
    /* The core cache is also process-local staging state. Keep the physical
     * context size stable, but serialize its fields as the post-load state
     * (NULL/zero) so cross-process consumers never see stale heap metadata. */
    {
        const size_t transient_start = offsetof(Dsp54BridgeCtx, snap_cache);
        const size_t transient_end = offsetof(Dsp54BridgeCtx, snap_len) +
                                     sizeof c->snap_len;
        memset((uint8_t*)buf + DSP54_SNAP_HDR + transient_start, 0,
               transient_end - transient_start);
    }
    memcpy((uint8_t*)buf + DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx),
           c->snap_cache, c->snap_len);
    return 0;
}

int c54x_snapshot_load_impl(Dsp54BridgeCtx* c, const void* buf, size_t len,
                           const struct Dct3Machine* mach,
                           const DspRadioPort* live_radio)
{
    /* A restore replaces the CMDLEVEL sampler history wholesale; no
     * pre-restore input signature may authorize skipping the first
     * post-restore evaluation. */
    dsp54_cmdlevel_cache_invalidate();
    void *old_snap_cache;
    struct Mad2* live_owner;
    uint8_t saved_protocol = 0u, saved_protocol_valid = 0u;
    uint8_t live_image_protocol = 0u, live_image_error = 0u;
    /* UNFAITHFULL probe state has no replay contract. Refuse active-mode
     * snapshots even before lazy core installation or with a valid cache. */
    if (dsp54_descriptor_oracle_active(c) ||
        (c && c->pa09_compare.mode != DSP54_PA09_PROBE_DISABLED) ||
        dsp54_diag_pa09_probe_mode() != DSP54_PA09_PROBE_DISABLED)
        return -1;
    if (!c || len < DSP54_SNAP_HDR || memcmp(buf, DSP54_SNAP_MAGIC, 8) != 0)
        return -1;
    uint32_t ver, cb;
    memcpy(&ver, (const uint8_t*)buf + 8, 4);
    memcpy(&cb, (const uint8_t*)buf + 12, 4);
    if (!dsp54_snapshot_schema_supported(ver, cb))
        return -1;                      /* incompatible schema: reject cleanly */
    if (len < DSP54_SNAP_HDR + cb + 1u)
        return -1;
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
    const char *core_path = dsp54_core_tmp_path();
    if (!core_path) return -1;
    /* restore the core first so pointer fixups can reference live objects */
    size_t core_len = len - DSP54_SNAP_HDR - cb;
    FILE* f = fopen(core_path, "wb");
    if (!f) return -1;
    fwrite((const uint8_t*)buf + DSP54_SNAP_HDR + cb, 1, core_len, f);
    fclose(f);
    /* Cross-process resume: the envelope carries raw ctx bytes whose `dsp`
     * (and snap_cache) are heap pointers from the SAVING process. Restore the
     * core image into THIS process's live handle and rebind it after the ctx
     * overwrite, exactly like the other excluded pointer members. The stale
     * save-side core-image cache is dropped so the next size/save re-captures
     * from the restored core. */
    Dsp54* live_dsp = c->dsp;
    if (!live_dsp) return -1;
    /* Single current schema (gated above): the core blob loads through its
     * one current path and the context copies over exactly. */
    dsp54_bridge_rf_schedule_boundary(c, DSP54_RF_SCHEDULE_EVENT_RESTORE, DSP54_RF_SCHEDULE_REASON_RESTORE);
    if (dsp54_core_snapshot_load(live_dsp, core_path) != 0)
        return -1;
    /* The core loader preserves its current borrowed observer pointer. Rebind
     * the baseline before releasing the live oracle sidecar; snapshots never
     * restore process-local collector state. */
    mad2_dsp_data_write_observers_init(live_dsp, NULL);
    old_snap_cache = c->snap_cache;
    live_owner = c->owner;
    /* Do not let a snapshot restore retain a captured coded block.  The
     * serialized slot is scrubbed on save and is never treated as a pointer. */
    free(c->sem.rf_runtime);
    c->sem.rf_runtime = NULL;
    memcpy(c, (const uint8_t*)buf + DSP54_SNAP_HDR, cb);
    /* This slot belonged to a process-local diagnostic latch before the
     * cleanup pass. It never influenced emulated hardware and must not be
     * revived from any snapshot. */
    c->sem.reserved_rf_prov_mode2_armed = 0;
    g_c54x_bscr_hint_edges = (unsigned long long)c->sem.bscr_hint_edges;
    /* rebind instance identity and host-side callbacks */
    c->dsp = live_dsp;
    c->sem.reserved_rach_dsp = NULL;
    c->sem.rf_runtime = NULL;
    c->sem.reserved_rach_w1838 = 0;
    c->sem.reserved_rach_write_mask = 0;
    c->sem.reserved_rach_epoch = 0;
    c->sem.reserved_rach_pending_epoch = 0;
    c->sem.reserved_rach_pending = 0;
    c->owner = live_owner;
    /* The optional borrowed IQ observer belongs to the caller's sidecar, not
     * to a cross-process bridge snapshot. The owner reattaches it after load. */
    dsp54_snapshot_clear_tx_iq_observer(c);
    c->snap_cache = NULL;
    c->snap_len = 0;
    /* The raw context section carries only the save-side pointer value.  Drop
     * this process's previous cache after the copy (so an aliased input buffer
     * remains readable during memcpy), then force a fresh capture on demand. */
    free(old_snap_cache);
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
    const char *core_path;
    if (!c || !env || elen < DSP54_SNAP_HDR) return -1;
    if (memcmp(env, DSP54_SNAP_MAGIC, 8) != 0) return -1;
    uint32_t ver = 0, cb = 0;
    memcpy(&ver, (const char*)env + 8, 4);
    memcpy(&cb, (const char*)env + 12, 4);
    if (ver != DSP54_SNAP_VERSION || cb != sizeof(Dsp54BridgeCtx)) return -2;
    size_t core_off = DSP54_SNAP_HDR + sizeof(Dsp54BridgeCtx);
    /* Compare the whole context except the borrowed observer pointer. All
     * other serialized fields, including the ordinary bridge identity and
     * emulated state, retain the existing same-process fidelity contract. */
    if (!dsp54_snapshot_context_matches(
            (const char*)env + DSP54_SNAP_HDR, c))
        return -4;
    core_path = dsp54_core_tmp_path();
    if (!core_path) return -5;
    /* fresh capture of the restored live core */
    if (!c->dsp || dsp54_core_snapshot_save(c->dsp, core_path) != 0)
        return -5;
    FILE* f = fopen(core_path, "rb");
    if (!f) return -5;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    int mismatch = 0;
    if ((size_t)n != elen - core_off) { fclose(f); return -6; }
    for (long k = 0; k < n && !mismatch; k++) {
        uint8_t a = fgetc(f);
        uint8_t b = *(const uint8_t*)(const void*)((const char*)env + core_off + (size_t)k);
        if (a != b) mismatch = 1;
    }
    fclose(f);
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
