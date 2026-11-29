// swSIM backend (opt-in via SWSIM=1): route the assembled GSM SIM APDU through the
// vendored swICC/swSIM software card (third_party/swicc + third_party/swsim) instead of
// the hand-rolled synthetic EF table in mad2_sim.c. In-process + synchronous (the 3310
// firmware is the T=0 reader; swICC is the card; this file is the wire), so it stays
// deterministic. Card filesystem/identity comes from third_party/swsim/gsm.json (override
// with SWSIM_FS=<path>). Compiled with -std=gnu11 (swICC needs C11 static_assert).
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "swsim.h"
#include "sim_swsim.h"
#include "gsm.h"
#include <swicc/swicc.h>

static swsim_st g_sw;
static swicc_st g_icc;
static uint8_t  g_rx[512], g_tx[512];
static int      g_ready = 0;
static uint8_t  g_gsm_ki[16];
static int      g_gsm_ki_provisioned;
static unsigned g_writes = 0;       // successful card-mutating APDUs (host auto-save trigger)
static unsigned g_update_serial = 0;
static uint16_t g_selected_fid = 0;
static uint16_t g_last_update_fid = 0;
static uint8_t g_last_update_record = 0;
static uint16_t g_last_update_len = 0;
static uint8_t g_last_update_data[256];
static uint8_t g_last_update_cla = 0, g_last_update_ins = 0;
static uint8_t g_last_update_p1 = 0, g_last_update_p2 = 0;

/* Observer state belongs to one firmware run, not to the persistent card.
 * Keep this reset separate from card teardown so maintenance writes (such as
 * the registration workaround's EF_LOCI wipe) can be discarded after they
 * have completed without touching any EF data. */
static void swsim_observer_reset(void)
{
    g_writes = 0;
    g_update_serial = 0;
    g_selected_fid = 0;
    g_last_update_fid = 0;
    g_last_update_record = 0;
    g_last_update_len = 0;
    memset(g_last_update_data, 0, sizeof g_last_update_data);
    g_last_update_cla = 0;
    g_last_update_ins = 0;
    g_last_update_p1 = 0;
    g_last_update_p2 = 0;
}

/* GSM SELECT succeeds with one of these SW1 classes.  9F/61 mean that the
 * response data is available through GET RESPONSE; 90 is the terminal
 * success class used by cards that return it directly.  Keep this observer
 * aligned with the bridge's APDU handling and reject all error classes. */
static int swsim_select_succeeded(uint8_t sw1)
{
    return sw1 == 0x90 || sw1 == 0x9F || sw1 == 0x61;
}

// Default location where swsim_init serialises the parsed gsm.json and where
// snapshot/restore stage the swICC FS image. MEMFS-writable under emscripten.
#define SWSIM_FS_DEFAULT "/tmp/dct3_swsim.swiccfs"
#define SWSIM_FS_FALLBACK "tmp/dct3_swsim.swiccfs"

static char g_fs_path[256];
static int g_fs_path_done;
static int g_fs_path_explicit;

const char *swsim_pick_fs_path(const char *env, int tmp_writable)
{
    if (env && *env)
        return env;
    return tmp_writable ? SWSIM_FS_DEFAULT : SWSIM_FS_FALLBACK;
}

static int swsim_tmp_probe(void)
{
    FILE *p = fopen("/tmp/dct3_swsim.probe", "wb");
    int ok;

    if (!p)
        return 0;
    ok = fputc(0, p) == 0 && fclose(p) == 0;
    remove("/tmp/dct3_swsim.probe");
    return ok;
}

const char *swsim_fs_path(void)
{
    if (!g_fs_path_done) {
        const char *env = getenv("SWSIM_FS_OUT");
        if (!env || !*env)
            env = getenv("SWSIM_FS_PATH");
        const char *pick = swsim_pick_fs_path(env, swsim_tmp_probe());

        g_fs_path_explicit = env && *env;
        if (!strcmp(pick, SWSIM_FS_FALLBACK))
            mkdir("tmp", 0755);              /* best effort */
        snprintf(g_fs_path, sizeof g_fs_path, "%s", pick);
        g_fs_path_done = 1;
        fprintf(stderr, "[swsim] staging fs=%s\n", g_fs_path);
    }
    return g_fs_path;
}

void swsim_fs_path_reset(void)
{
    g_fs_path_done = 0;
    g_fs_path_explicit = 0;
    g_fs_path[0] = '\0';
}

static const char *swsim_fs_demote(void)
{
    mkdir("tmp", 0755);                      /* best effort */
    snprintf(g_fs_path, sizeof g_fs_path, "%s", SWSIM_FS_FALLBACK);
    g_fs_path_done = 1;
    fprintf(stderr, "[swsim] staging demoted to fs=%s\n", g_fs_path);
    return g_fs_path;
}

static int swsim_fs_is_default(void)
{
    return !g_fs_path_explicit && !strcmp(g_fs_path, SWSIM_FS_DEFAULT);
}

void swsim_backend_provision_gsm_ki(const uint8_t ki[16])
{
    memcpy(g_gsm_ki, ki, sizeof g_gsm_ki);
    memcpy(g_sw.milenage.k, ki, sizeof g_gsm_ki);
    g_gsm_ki_provisioned = 1;
}

void swsim_gsm_auth_vector(const uint8_t ki[16], const uint8_t rand[16],
                           uint8_t sres_kc[12])
{
    gsm_algo(ki, rand, sres_kc);
}

static int swsim_ensure(void) {
    if (g_ready) return g_ready > 0 ? 1 : 0;
    const char *fs = getenv("SWSIM_FS");
    if (!fs || !*fs) fs = "third_party/swsim/gsm.json";
    if (swsim_init(&g_sw, &g_icc, fs, swsim_fs_path()) != 0 &&
        (!swsim_fs_is_default() ||
         swsim_init(&g_sw, &g_icc, fs, swsim_fs_demote()) != 0)) {
        fprintf(stderr, "[swsim] init FAILED (fs=%s)\n", fs);
        g_ready = -1; return 0;
    }
    if (g_gsm_ki_provisioned)
        memcpy(g_sw.milenage.k, g_gsm_ki, sizeof g_gsm_ki);
    // Leave SAT/proactive OFF: the 3310 sends TERMINAL PROFILE (now handled via the CLA-gate
    // patch in apduh.c → 9000) but does not need proactive commands. Enabling the default
    // proactive app makes swSIM push a command the phone answers with TERMINAL RESPONSE
    // (A0 14), which hits the same GSM-CLA gap and loops. app_default_enable stays 0 (memset).
    g_sw.proactive.app_default_enable = false;
    g_icc.buf_rx = g_rx; g_icc.buf_rx_len = 0;
    g_icc.buf_tx = g_tx; g_icc.buf_tx_len = sizeof(g_tx);
    if (swicc_mock_reset_cold(&g_icc, true) != SWICC_RET_SUCCESS) {
        fprintf(stderr, "[swsim] reset_cold FAILED\n");
        g_ready = -1; return 0;
    }
    fprintf(stderr, "[swsim] card ready (fs=%s)\n", fs);
    g_ready = 1;
    return 1;
}

// Drive one command APDU (header[5] + optional data) through swICC's T=0 io FSM and
// return response data length, filling out[]/sw1/sw2. The response (data + SW) is the
// LAST non-empty card->reader burst; procedure bytes (INS-echo ACK) arrive earlier.
int swsim_backend_apdu(const uint8_t *apdu, int apdu_len,
                       uint8_t *out, int out_cap, uint8_t *sw1, uint8_t *sw2) {
    if (!swsim_ensure()) { *sw1 = 0x6F; *sw2 = 0x00; return 0; }
    int sent = 0;
    uint8_t last[512]; int last_len = 0;
    for (int guard = 0; guard < 128; guard++) {
        uint16_t want = g_icc.buf_rx_len;
        int give = (int)want;
        if (give > apdu_len - sent) give = apdu_len - sent;
        if (give < 0) give = 0;
        if (give == 0 && sent < 5 && apdu_len >= 5) give = 5 - sent; // prime the 5-byte header
        if (give) { memcpy(g_rx, apdu + sent, (size_t)give); sent += give; }
        g_icc.buf_rx = g_rx; g_icc.buf_rx_len = (uint16_t)give;
        g_icc.buf_tx = g_tx; g_icc.buf_tx_len = sizeof(g_tx);
        swicc_io(&g_icc);
        if (g_icc.buf_tx_len) { memcpy(last, g_tx, g_icc.buf_tx_len); last_len = (int)g_icc.buf_tx_len; }
        swicc_fsm_state_et st; swicc_fsm_state(&g_icc, &st);
        if (st == SWICC_FSM_STATE_CMD_WAIT && sent >= apdu_len) break;
        if (give == 0 && g_icc.buf_tx_len == 0) break; // no progress
    }
    if (last_len < 2) { *sw1 = 0x6F; *sw2 = 0x00; return 0; }
    *sw1 = last[last_len - 2];
    *sw2 = last[last_len - 1];
    int dlen = last_len - 2;
    if (dlen > out_cap) dlen = out_cap;
    if (dlen > 0) memcpy(out, last, (size_t)dlen);
    /* Track SELECTed EF and the exact successful UPDATE payload for the
     * read-only mixed-flow persistence observer. */
    if (swsim_select_succeeded(*sw1) && apdu_len >= 7 && apdu[1] == 0xA4 &&
        apdu[4] == 0x02)
        g_selected_fid = (uint16_t)(((uint16_t)apdu[5] << 8) | apdu[6]);
    if (*sw1 == 0x90 && *sw2 == 0x00 && apdu_len >= 5 &&
        (apdu[1] == 0xDC || apdu[1] == 0xD6)) {
        const int n = apdu_len - 5;
        if (n > 0 && n <= (int)sizeof g_last_update_data) {
            g_last_update_fid = g_selected_fid;
            g_last_update_record = apdu[2];
            g_last_update_len = (uint16_t)n;
            g_last_update_cla = apdu[0];
            g_last_update_ins = apdu[1];
            g_last_update_p1 = apdu[2];
            g_last_update_p2 = apdu[3];
            memcpy(g_last_update_data, apdu + 5, (size_t)n);
            ++g_update_serial;
        }
    }
    // Card-state mutation counter. Same contract as dct3_web_eeprom_writes(): the host's
    // auto-save only fires when the card ACTUALLY changed this run, so a broken boot can
    // never overwrite a good save. INCREASE (0x32) counts too — it rewrites EF_ACM.
    if (*sw1 == 0x90 && *sw2 == 0x00 && apdu_len >= 2 &&
        (apdu[1] == 0xDC || apdu[1] == 0xD6 || apdu[1] == 0x32))
        g_writes++;
    return dlen;
}

unsigned swsim_backend_writes(void) { return g_writes; }
unsigned swsim_backend_update_serial(void) { return g_update_serial; }

int swsim_backend_last_update(uint16_t *fid, uint8_t *record,
                               const uint8_t **data, uint16_t *len) {
    if (!g_last_update_fid || !g_last_update_len) return 0;
    if (fid) *fid = g_last_update_fid;
    if (record) *record = g_last_update_record;
    if (data) *data = g_last_update_data;
    if (len) *len = g_last_update_len;
    return 1;
}

int swsim_backend_last_update_apdu(uint8_t *cla, uint8_t *ins,
                                   uint8_t *p1, uint8_t *p2) {
    if (!g_last_update_fid || !g_last_update_len) return 0;
    if (cla) *cla = g_last_update_cla;
    if (ins) *ins = g_last_update_ins;
    if (p1) *p1 = g_last_update_p1;
    if (p2) *p2 = g_last_update_p2;
    return 1;
}

// ---- Persistence ------------------------------------------------------------------
// The card FS is snapshotted in swICC's OWN on-disk format (swicc_disk_save), not a
// hand-rolled diff: it round-trips through the same loader swsim_init uses when handed
// a .swiccfs instead of the JSON, and it carries a 16-byte magic that encodes both the
// format and the machine endianness — so a stale or foreign blob is rejected by the
// library rather than silently mounted. The staging file is MEMFS on the web, so the
// bytes only ever leave via the pointer returned here.
//
// g_snap is retained until the next snapshot: the caller (JS) copies it out of the wasm
// heap synchronously, so a single reusable buffer is enough and nothing is leaked.
static uint8_t *g_snap = NULL;
static int      g_snap_len = 0;

/* Whole-machine snapshots carry the disk image plus this pointer-free swICC
 * execution state.  Keeping this envelope separate from swICC's on-disk FS
 * format preserves compatibility with older browser SIM saves. */
#define SWSIM_STATE_MAGIC "D3SWSIM\0"
#define SWSIM_STATE_VERSION 1u
typedef struct {
    char magic[8]; uint32_t version, disk_len, state_len;
} swsim_snap_hdr_st;
typedef struct {
    bool shutdown; uint32_t cont_rx, cont_tx; uint16_t rx_len, tx_len;
    uint8_t rx[sizeof(g_rx)], tx[sizeof(g_tx)];
    swicc_apdu_rc_st apdu_rc;
    swicc_tpdu_cmd_st tpdu_cur;
    uint8_t tpdu_hdr[sizeof(g_icc.internal.tpdu_hdr)]; uint8_t tpdu_hdr_len;
    bool tpdu_processed; uint8_t pps[SWICC_PPS_LEN_MAX], pps_len;
    uint32_t procedure_count; swicc_fsm_state_et fsm_state; swicc_tp_st tp;
    uint16_t adf_id, df_id, ef_id, file_id; uint8_t adf_aid[SWICC_FS_ADF_AID_LEN];
    uint8_t adf_valid, df_valid, ef_valid, file_valid, rec_idx;
    uint32_t file_data_off;
} swsim_runtime_st;

static void swsim_runtime_save(swsim_runtime_st *s) {
    memset(s, 0, sizeof(*s));
    s->shutdown = g_icc.shutdown;
    s->cont_rx = g_icc.cont_state_rx; s->cont_tx = g_icc.cont_state_tx;
    s->rx_len = g_icc.buf_rx_len; s->tx_len = g_icc.buf_tx_len;
    memcpy(s->rx, g_rx, sizeof g_rx); memcpy(s->tx, g_tx, sizeof g_tx);
    s->apdu_rc = g_icc.apdu_rc; s->tpdu_cur = g_icc.internal.tpdu_cur;
    memcpy(s->tpdu_hdr, g_icc.internal.tpdu_hdr, sizeof s->tpdu_hdr);
    s->tpdu_hdr_len = g_icc.internal.tpdu_hdr_len; s->tpdu_processed = g_icc.internal.tpdu_processed;
    memcpy(s->pps, g_icc.internal.pps, sizeof s->pps); s->pps_len = g_icc.internal.pps_len;
    s->procedure_count = g_icc.internal.procedure_count; s->fsm_state = g_icc.internal.fsm_state; s->tp = g_icc.internal.tp;
    swicc_va_st *v = &g_icc.fs.va;
    if (v->cur_adf.hdr_item.type == SWICC_FS_ITEM_TYPE_FILE_ADF) {
        s->adf_valid = 1; s->adf_id = v->cur_adf.hdr_file.id;
        memcpy(s->adf_aid, v->cur_adf.hdr_spec.adf.aid.rid, sizeof s->adf_aid);
    }
    if (v->cur_df.hdr_item.type == SWICC_FS_ITEM_TYPE_FILE_DF || v->cur_df.hdr_item.type == SWICC_FS_ITEM_TYPE_FILE_MF)
        s->df_valid = 1, s->df_id = v->cur_df.hdr_file.id;
    if (v->cur_ef.hdr_item.type != SWICC_FS_ITEM_TYPE_INVALID) s->ef_valid = 1, s->ef_id = v->cur_ef.hdr_file.id;
    if (v->cur_file.hdr_item.type != SWICC_FS_ITEM_TYPE_INVALID) {
        s->file_valid = 1; s->file_id = v->cur_file.hdr_file.id; s->rec_idx = v->cur_rcrd.idx;
        if (v->cur_file.data && v->cur_ef.data && v->cur_file.data >= v->cur_ef.data)
            s->file_data_off = (uint32_t)(v->cur_file.data - v->cur_ef.data);
    }
}

static void swsim_runtime_restore(const swsim_runtime_st *s) {
    g_icc.shutdown = s->shutdown; g_icc.cont_state_rx = s->cont_rx; g_icc.cont_state_tx = s->cont_tx;
    memcpy(g_rx, s->rx, sizeof g_rx); memcpy(g_tx, s->tx, sizeof g_tx);
    g_icc.buf_rx = g_rx; g_icc.buf_rx_len = s->rx_len; g_icc.buf_tx = g_tx; g_icc.buf_tx_len = s->tx_len;
    g_icc.apdu_rc = s->apdu_rc; g_icc.internal.tpdu_cur = s->tpdu_cur;
    memcpy(g_icc.internal.tpdu_hdr, s->tpdu_hdr, sizeof s->tpdu_hdr); g_icc.internal.tpdu_hdr_len = s->tpdu_hdr_len;
    g_icc.internal.tpdu_processed = s->tpdu_processed; memcpy(g_icc.internal.pps, s->pps, sizeof s->pps);
    g_icc.internal.pps_len = s->pps_len; g_icc.internal.procedure_count = s->procedure_count;
    g_icc.internal.fsm_state = s->fsm_state; g_icc.internal.tp = s->tp;
    g_icc.internal.apdu_cur.hdr = &g_icc.internal.tpdu_cur.hdr;
    g_icc.internal.apdu_cur.p3 = &g_icc.internal.tpdu_cur.p3;
    g_icc.internal.apdu_cur.data = &g_icc.internal.tpdu_cur.data;
    (void)swicc_va_reset(&g_icc.fs);
    if (s->adf_valid) (void)swicc_va_select_adf(&g_icc.fs, s->adf_aid, SWICC_FS_ADF_AID_PIX_LEN);
    if (s->df_valid && s->df_id != g_icc.fs.va.cur_df.hdr_file.id) (void)swicc_va_select_file_id(&g_icc.fs, s->df_id);
    if (s->ef_valid) (void)swicc_va_select_file_id(&g_icc.fs, s->ef_id);
    if (s->file_valid && s->file_data_off) (void)swicc_va_select_data_offset(&g_icc.fs, s->file_data_off);
    if (s->ef_valid) (void)swicc_va_select_record_idx(&g_icc.fs, s->rec_idx);
}

// Serialise the LIVE card FS. Returns the byte count (0 on failure) and hands back the
// buffer via *buf. Pure read of the mounted disk — safe to call at any point in a run,
// including mid-APDU, because it never touches the T=0 FSM or the current selection.
int swsim_backend_snapshot(uint8_t **buf, int *len) {
    *buf = NULL; *len = 0;
    if (g_ready != 1) return 0;                  // card never came up -> nothing to save
    const char *fs_out = swsim_fs_path();
    if (swicc_disk_save(&g_icc.fs.disk, fs_out) != SWICC_RET_SUCCESS &&
        (!swsim_fs_is_default() ||
         swicc_disk_save(&g_icc.fs.disk, (fs_out = swsim_fs_demote())) !=
             SWICC_RET_SUCCESS)) {
        fprintf(stderr, "[swsim] snapshot: disk_save FAILED\n");
        return 0;
    }
    FILE *f = fopen(fs_out, "rb");
    if (!f) return 0;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return 0; }
    long n = ftell(f);
    if (n <= 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return 0; }
    uint8_t *p = realloc(g_snap, (size_t)n);
    if (!p) { fclose(f); return 0; }
    g_snap = p;
    size_t rd = fread(g_snap, 1, (size_t)n, f);
    fclose(f);
    if (rd != (size_t)n) return 0;
    swsim_runtime_st rt; swsim_runtime_save(&rt);
    size_t total = sizeof(swsim_snap_hdr_st) + (size_t)n + sizeof(rt);
    uint8_t *q = realloc(g_snap, total); if (!q) return 0; g_snap = q;
    swsim_snap_hdr_st h; memcpy(h.magic, SWSIM_STATE_MAGIC, 8); h.version = SWSIM_STATE_VERSION;
    h.disk_len = (uint32_t)n; h.state_len = (uint32_t)sizeof(rt);
    memmove(g_snap + sizeof h, g_snap, (size_t)n); memcpy(g_snap, &h, sizeof h);
    memcpy(g_snap + sizeof h + n, &rt, sizeof rt);
    g_snap_len = (int)total;
    *buf = g_snap; *len = g_snap_len;
    return g_snap_len;
}

// INTERIM (2026-07-26, re-targeted 2026-09-11) — reset EF_LOCI (6F7E) to the
// fixture value on every mount.
//
// A real SIM keeps its location info across power cycles, and that is exactly
// what makes re-registration fast. A full-fidelity keep would need dsp_rom4.c to
// handle an already-registered SIM (IMSI attach / no-LU path), which it does not:
// our ROM-4 engine implements registration ONLY as the full Location Updating
// transaction (SABM-with-info -> contention resolution -> LU Accept). A card
// carrying this cell's LAI/LAC with location-update-status "updated" — which any
// rom6 session writes — makes the firmware skip the LU on the very cell it then
// finds, so a ROM-4 model camps but never registers and shows no operator name.
//
// The reset value is the FIXTURE from gsm.json, not virgin-FF: TMSI invalid,
// LAI = fixture HPLMN (Telstra 505-01) / LAC FFFE, status "not updated". That is
// what a real fresh SIM carries, and the 3310's post-release re-camp
// bookkeeping needs a valid cached LAI (virgin-FF leaves camp-status stuck at
// 0x10 with no signal bars after an otherwise successful LU). Status "not
// updated" plus an LAC that never equals a real cell's keeps the ROM-4 full-LU
// behavior identical to the old virgin wipe.
//
// Before card persistence existed the bug was self-clearing: swSIM builds the card once
// per PROCESS (the g_ready latch), so any page reload rebuilt it from gsm.json. Persisting
// the card would have made it permanent for a returning visitor. Resetting LOCI on mount
// keeps registration behaving exactly as it does with a non-persistent card while the
// contacts and messages on the card still survive.
//
// REMOVE THIS once dsp_rom4.c handles an already-registered SIM (IMSI attach / no-LU
// path). SWSIM_KEEP_LOCI=1 opts out now, for A/B-ing that work.
int swsim_backend_write_ef(uint16_t df, uint16_t fid, const uint8_t *data, int len);
static void swsim_clear_loci(void) {
    if (getenv("SWSIM_KEEP_LOCI")) return;
    // Fixture EF_LOCI per gsm.json: TMSI(4)=invalid, LAI(5)=05F510/FFFE,
    // TMSI-time(1)=00, status(1)=01 "not updated" — LU always proceeds, and a
    // valid cached LAI is present for post-release re-camp.
    static const uint8_t FIXTURE[11] = {0xFF,0xFF,0xFF,0xFF,0x05,0xF5,0x10,0xFF,0xFE,0x00,0x01};
    // gsm.json carries an EF_LOCI under each of the three application DFs; which one the
    // firmware selects is model-dependent, so reset all three.
    static const uint16_t DFS[3] = {0x7F20, 0x7F21, 0x7F40};
    for (int i = 0; i < 3; ++i)
        (void)swsim_backend_write_ef(DFS[i], 0x6F7E, FIXTURE, (int)sizeof FIXTURE);
}

// Call at the top of every (re)boot. swSIM builds the card ONCE per process, so a card
// that registered during the previous boot still holds that boot's location info — the
// firmware then skips the Location Update and a ROM-4 model camps without registering.
// (This is why "reboot" never fixed it but a page reload did: only a reload rebuilt the
// card.) No-op until the card exists: a first boot builds it from gsm.json, whose LOCI
// is already virgin, and this must never force the card up early.
void swsim_backend_new_boot(void) {
    /* Clear stale state even when a previous card init failed. */
    swsim_observer_reset();
    if (g_ready != 1) return;
    swsim_clear_loci();
    /* EF_LOCI maintenance is host policy, not a firmware-owned update. */
    swsim_observer_reset();
}

// Mount a previously snapshotted card FS in place of the one gsm.json would build.
// Must be called BEFORE the firmware's first APDU (the host calls it right after boot):
// an already-running card is torn down first, which would strand any in-flight command.
// On any failure the card is left un-inited so swsim_ensure() rebuilds it from the JSON —
// a corrupt or stale snapshot degrades to a factory-fresh SIM, never to a dead one.
//
// restore_ex(keep_state=1) is the whole-machine-snapshot path: it mounts the card
// EXACTLY as saved and skips the EF_LOCI wipe, because the phone RAM restored from the
// same machine image expects precisely that card content (wipe would only be correct
// for a page-reload-style fresh boot, which keep_state=0 models).
static int swsim_backend_restore_mode(const uint8_t *buf, int len,
                                      int keep_state, int clear_loci) {
    if (!buf || len < 16) return 0;              // shorter than the swICC FS magic
    const uint8_t *disk_buf = buf; int disk_len = len; const swsim_runtime_st *rt = NULL;
    if (len >= (int)sizeof(swsim_snap_hdr_st) && !memcmp(buf, SWSIM_STATE_MAGIC, 8)) {
        const swsim_snap_hdr_st *h = (const swsim_snap_hdr_st *)buf;
        if (h->version != SWSIM_STATE_VERSION || h->state_len != sizeof(swsim_runtime_st) ||
            h->disk_len < 16 || (uint64_t)sizeof(*h) + h->disk_len + h->state_len != (uint32_t)len) {
            fprintf(stderr, "[swsim] snapshot envelope rejected (v=%u disk=%u state=%u len=%d expect=%zu)\n",
                    h->version, h->disk_len, h->state_len, len,
                    sizeof(*h) + (size_t)h->disk_len + sizeof(swsim_runtime_st));
            return 0;
        }
        disk_buf = buf + sizeof(*h); disk_len = (int)h->disk_len;
        rt = (const swsim_runtime_st *)(disk_buf + disk_len);
    }
    const char *fs_out = swsim_fs_path();
    FILE *f = fopen(fs_out, "wb");
    if (!f && swsim_fs_is_default()) {
        fs_out = swsim_fs_demote();
        f = fopen(fs_out, "wb");
    }
    if (!f) return 0;
    size_t wr = fwrite(disk_buf, 1, (size_t)disk_len, f);
    fclose(f);
    if (wr != (size_t)disk_len) return 0;
    if (g_ready == 1) { swicc_terminate(&g_icc); }
    g_ready = 0;
    // path_json = NULL makes swsim_init LOAD the .swiccfs instead of parsing the JSON.
    if (swsim_init(&g_sw, &g_icc, NULL, fs_out) != 0) {
        fprintf(stderr, "[swsim] restore FAILED — falling back to a factory card\n");
        swsim_observer_reset();
        return 0;                                // g_ready stays 0 -> rebuilt from JSON
    }
    if (g_gsm_ki_provisioned)
        memcpy(g_sw.milenage.k, g_gsm_ki, sizeof g_gsm_ki);
    g_sw.proactive.app_default_enable = false;
    g_icc.buf_rx = g_rx; g_icc.buf_rx_len = 0;
    g_icc.buf_tx = g_tx; g_icc.buf_tx_len = sizeof(g_tx);
    if (swicc_mock_reset_cold(&g_icc, true) != SWICC_RET_SUCCESS) {
        fprintf(stderr, "[swsim] restore: reset_cold FAILED\n");
        swicc_terminate(&g_icc);
        swsim_observer_reset();
        return 0;
    }
    g_ready = 1;
    g_writes = 0;                                // restored state is the new baseline
    if (keep_state && rt) swsim_runtime_restore(rt);
    if (clear_loci)
        swsim_clear_loci();
    /* A restore starts a fresh observer epoch.  Do this after optional LOCI
     * maintenance so those host writes cannot masquerade as firmware APDUs. */
    swsim_observer_reset();
    fprintf(stderr, "[swsim] card restored from snapshot (%d bytes%s)\n",
            disk_len, keep_state && rt ? ", state kept" : "");
    return 1;
}

int swsim_backend_restore_ex(const uint8_t *buf, int len, int keep_state) {
    /* Preserve the historical browser/whole-machine semantics: a fresh
     * process-style restore clears LOCI, while keep_state restores the exact
     * card/runtime pair carried by a machine snapshot. */
    return swsim_backend_restore_mode(buf, len, keep_state, !keep_state);
}

int swsim_backend_card_restore(const uint8_t *buf, int len) {
    /* A card is persistent media, not a RAM verdict.  Mount the saved D3SWSIM
     * disk and let swicc_mock_reset_cold() establish clean APDU/selection
     * runtime.  Unlike the legacy process restore, retain all EFs including
     * EF_LOCI and EF_SMS. */
    return swsim_backend_restore_mode(buf, len, 0, 0);
}

int swsim_backend_restore(const uint8_t *buf, int len) {
    return swsim_backend_restore_ex(buf, len, 0);
}

// Overwrite a transparent EF from offset 0, addressed as DF/EF under the MF. Used by the
// host to re-apply settings that belong to the CONFIGURATION rather than to the card's
// saved user data — EF_SPN (6F46), whose value comes from the page's operator-name knob
// and must therefore win over whatever the restored snapshot happens to carry.
int swsim_backend_write_ef(uint16_t df, uint16_t fid, const uint8_t *data, int len) {
    if (!swsim_ensure() || !data || len <= 0 || len > 255) return 0;
    uint8_t out[512], sw1, sw2;
    uint8_t sel[7] = { 0xA0, 0xA4, 0x00, 0x00, 0x02, 0, 0 };
    const uint16_t path[3] = { 0x3F00, df, fid };
    for (int i = 0; i < 3; ++i) {
        if (!path[i] || (i == 1 && df == 0x3F00)) continue;
        sel[5] = (uint8_t)(path[i] >> 8); sel[6] = (uint8_t)path[i];
        swsim_backend_apdu(sel, 7, out, (int)sizeof out, &sw1, &sw2);
        if (sw1 != 0x9F && sw1 != 0x90) return 0;      // 9F xx = FCP waiting, 90 00 = done
    }
    uint8_t upd[5 + 255];
    upd[0] = 0xA0; upd[1] = 0xD6; upd[2] = 0x00; upd[3] = 0x00; upd[4] = (uint8_t)len;
    memcpy(upd + 5, data, (size_t)len);
    swsim_backend_apdu(upd, 5 + len, out, (int)sizeof out, &sw1, &sw2);
    return (sw1 == 0x90 && sw2 == 0x00) ? 1 : 0;
}
