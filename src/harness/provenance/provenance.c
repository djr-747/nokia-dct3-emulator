// Provenance engine implementation.  Mechanically relocated from
// tools/boot_trace.c: timeline + checkpoint-replay +
// servewatch + verdict emission, byte-identical behaviour.
#include "harness/provenance/provenance.h"

#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "core/dct3_core.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "harness/diagnostics/contract.h"
#include "hw/display/display.h"
#include "hw/extui/extui.h"
#include "hw/keypad/keypad.h"

// Provenance is env-free: the frontend injects every REPLAY-family knob via
// ProvenanceConfig (its own DCT3_RELEASE whitelist still applies there).
// No getenv/dct3_release_getenv shim lives here.

static int gsm_mixed_replay_leg_parse(const char *name, GsmMixedLeg *out)
{
    /* Replay names are owned by the mixed-chain leg table; the parse
     * result is the descriptor's enum value. */
    return gsm_mixed_leg_parse(name, out);
}

static int gsm_mixed_parse_u64(const char *p, const char *end, uint64_t *out)
{
    char *q = NULL;
    if (!p || !end || !out) return 0;
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' ||
                       *p == '\r')) ++p;
    if (p >= end || *p == '-') return 0;
    errno = 0;
    unsigned long long v = strtoull(p, &q, 0);
    if (q == p || errno == ERANGE || q > end) return 0;
    while (q < end && (*q == ' ' || *q == '\t' || *q == '\n' ||
                       *q == '\r')) ++q;
    if (q < end && *q != ',' && *q != '}') return 0;
    *out = (uint64_t)v;
    return 1;
}

/* Chain-gate key aliases: the 5110 exits screens with "c" (right softkey)
 * and enters the composer with "menu" (left softkey); NSM Family-A phones
 * exit with "end" (red key) and enter with "soft1" (left softkey).  The
 * aliases are universal: "end" has no 5110 matrix cell (chain-parse rejects
 * it there), and 5110 "menu"/"soft1" resolve to the same physical key — so
 * no proven 5110 run changes meaning. */
static int gsm_mixed_is_exit_key(const char *name)
{
    return name && (!strcmp(name, "c") || !strcmp(name, "end"));
}

static int gsm_mixed_is_composer_key(const char *name)
{
    return name && (!strcmp(name, "menu") || !strcmp(name, "soft1"));
}

typedef struct { const char* name; int row; int col; int matrix; } ReplayKey;
static const ReplayKey KEYS[] = {
    {"0",0,2,1},{"1",1,2,1},{"2",1,3,1},{"3",4,1,1},{"4",2,4,1},{"5",2,3,1},
    {"6",2,2,1},{"7",3,4,1},{"8",3,3,1},{"9",3,2,1},
    {"*",4,4,1},{"#",4,2,1},{"menu",4,3,1},{"up",0,1,1},{"down",1,1,1},{"c",0,4,1},
    {"pwr",0,0,0},{"off",0,0,0},{"wait",0,0,0},
};

int provenance_timeline_parse(ProvenanceTimeline *tl,
                              const ModelProfile *model,
                              int chain_enabled,
                              uint64_t default_dur,
                              const KeyLine *(*keyline)(const ModelProfile *model,
                                                        int key_id),
                              const ProvenanceConfig *cfg)
{
    // --- REPLAY=<json|file>: nav-style hardware-cycle event replay ---------------------
    // Accepts the minimal canonical form nav.mjs uses (tools/nav.mjs:127-188): a
    // ARRAY [{"key":"c","cycle":9692410261},...]. Legacy "step" fields are accepted
    // as aliases but interpreted on the monotonic hardware-cycle clock.
    // Each record drives paired edges on the resolved handset key line.
    // Daughterboard seats on the 5510 travel through ExtUI.
    //
    // KEYS[] vocabulary mirrors nav.mjs's 3310 keypad matrix EXACTLY (the [row,col] pairs
    // from web/index.html data-row/data-col), so a macro recorded against nav reproduces
    // byte-for-byte here. Unmapped names ("pwr"/"off"/"wait") are accepted but no-op the
    // matrix inject (pwr/off are power events the CLI models via KEYRELEASE / the powered
    // -off latch; "wait" is a pure delay) — they advance the cursor without a keypad edge.
    tl->evts = NULL; tl->n = 0; tl->i = 0;
    memset(tl->anchor, 0, sizeof tl->anchor);
    tl->invalid = 0;
    tl->down = 0; tl->up_cycle = 0; tl->down_row = 0; tl->down_col = 0;
    tl->shot_enabled = cfg->replay_shot;
    const char* dur_env = cfg->replay_dur;
    tl->dur = dur_env
        ? strtoull(dur_env, 0, 0)
        : default_dur;
    if (cfg->replay_spec) {
        const char* spec = cfg->replay_spec;
        char* buf = NULL;
        // If the spec names a readable file, slurp it; else treat it as inline JSON.
        FILE* rf = fopen(spec, "rb");
        if (rf) {
            fseek(rf, 0, SEEK_END); long rl = ftell(rf); fseek(rf, 0, SEEK_SET);
            buf = (char*)malloc((size_t)rl + 1);
            if (buf && rl > 0) { size_t got = fread(buf, 1, (size_t)rl, rf); buf[got] = 0; }
            else if (buf) buf[0] = 0;
            fclose(rf);
        }
        const char* json = buf ? buf : spec;
        // Minimal hand-rolled scan for the array-of-{key,step} form — no JSON lib. Walk the
        // string finding each "key":"<name>" and the nearest "step":<int> in the same record
        // (either order). Robust to whitespace; ignores any extra fields (cyc, etc.).
        int cap = 8; tl->evts = (ReplayEvt*)malloc((size_t)cap * sizeof(ReplayEvt));
        const char* p = json;
        if (chain_enabled) {
            const char *ob = json;
            while ((ob = strchr(ob, '{')) != NULL) {
                const char *oe = strchr(ob, '}');
                if (!oe) { fprintf(stderr, "[replay] malformed object without closing brace\n");
                    free(buf); free(tl->evts); return 2; }
                const char *kp = strstr(ob, "\"key\"");
                if (!kp || kp >= oe) { fprintf(stderr,
                    "[replay] GSM_MIXED_CHAIN object missing key\n");
                    free(buf); free(tl->evts); return 2; }
                ob = oe + 1;
            }
        }
        while ((p = strstr(p, "\"key\"")) != NULL) {
            const char* q = strchr(p, ':'); if (!q) break;
            while (*q && (*q == ':' || *q == ' ' || *q == '\t')) q++;
            char kname[8] = {0};
            if (*q == '"') {
                q++; int kn = 0;
                while (*q && *q != '"' && kn < 7) kname[kn++] = *q++;
                kname[kn] = 0;
            }
            // Find the deadline in this record: prefer "cycle"/"cyc", then accept
            // legacy "step" as a hardware-cycle alias.
            // before the next "key" (records are objects; nav emits key then step or vice
            // versa — scan a bounded window from the enclosing '{').
            const char* rec_start = p; while (rec_start > json && *rec_start != '{') rec_start--;
            const char* rec_end = strchr(p, '}'); if (!rec_end) rec_end = json + strlen(json);
            uint64_t cyclev = UINT64_MAX;
            uint64_t offsetv = 0u, holdv = 0u;
            int relative = 0, has_leg = 0, has_cycle_field = 0;
            int has_leg_field = 0, has_after_field = 0, malformed_record = 0;
            GsmMixedLeg event_leg = GSM_MIXED_LEG_FAILED;
            const char* sp = strstr(rec_start, "\"cycle\"");
            if (!sp || sp >= rec_end) sp = strstr(rec_start, "\"cyc\"");
            if (!sp || sp >= rec_end) sp = strstr(rec_start, "\"step\"");
            if (sp && sp < rec_end) {
                has_cycle_field = 1;
                const char* sq = strchr(sp, ':');
                    if (sq) { sq++; if (!gsm_mixed_parse_u64(sq, rec_end, &cyclev))
                        malformed_record = 1; }
            }
            {
                const char *lp = strstr(rec_start, "\"leg\"");
                const char *ap = strstr(rec_start, "\"after\"");
                if (!ap || ap >= rec_end)
                    ap = strstr(rec_start, "\"offset\"");
                const char *hp = strstr(rec_start, "\"hold\"");
                if (lp && lp < rec_end) {
                    has_leg_field = 1;
                    const char *lq = strchr(lp, ':');
                    char lname[24] = {0};
                    if (lq) {
                        while (*lq && (*lq == ':' || *lq == ' ' || *lq == '\t')) lq++;
                        if (*lq == '"') {
                            unsigned n = 0u; lq++;
                            while (*lq && *lq != '"' && n + 1u < sizeof lname)
                                lname[n++] = *lq++;
                            lname[n] = 0;
                            has_leg = gsm_mixed_replay_leg_parse(lname, &event_leg);
                        }
                    }
                }
                if (ap && ap < rec_end) {
                    has_after_field = 1;
                    const char *aq = strchr(ap, ':');
                    if (aq) {
                        aq++;
                        if (!gsm_mixed_parse_u64(aq, rec_end, &offsetv))
                            malformed_record = 1;
                        relative = has_leg && has_after_field && !malformed_record;
                    }
                }
                if (hp && hp < rec_end) {
                    const char *hq = strchr(hp, ':');
                    if (hq) { hq++; if (!gsm_mixed_parse_u64(hq, rec_end, &holdv))
                        malformed_record = 1; }
                }
            }
            if (chain_enabled && kname[0] &&
                (malformed_record || !relative || !has_leg || !has_leg_field ||
                 !has_after_field || holdv == 0u || cyclev != UINT64_MAX)) {
                fprintf(stderr,
                        "[replay] GSM_MIXED_CHAIN requires valid {leg,after,key,hold} for '%s'\n",
                        kname);
                free(buf);
                free(tl->evts);
                return 2;
            }
            if (holdv != 0u &&
                ((relative && offsetv > UINT64_MAX - holdv) ||
                 (has_cycle_field &&
                  (cyclev == UINT64_MAX ||
                   cyclev > UINT64_MAX - holdv)))) {
                fprintf(stderr,
                        "[replay] key '%s' deadline plus hold overflows uint64\n",
                        kname[0] ? kname : "(unnamed)");
                free(buf);
                free(tl->evts);
                return 2;
            }
            if ((cyclev != UINT64_MAX || relative) && kname[0]) {
                int row = 0, col = 0, matrix = 0, known = 0;
                // Model-aware logical resolve FIRST: map the canonical key name -> KeyId,
                // then ask the ACTIVE profile for its (row,col). The KEYS[] table below is
                // the 3310 matrix and is WRONG for other models' nav/soft keys (e.g. 3410
                // relocates up/down/soft1/soft2), so the shared emu_keyline resolver wins.
                static const struct { const char* n; int id; } KIDMAP[] = {
                    {"0",KK_0},{"1",KK_1},{"2",KK_2},{"3",KK_3},{"4",KK_4},{"5",KK_5},
                    {"6",KK_6},{"7",KK_7},{"8",KK_8},{"9",KK_9},{"*",KK_STAR},{"#",KK_HASH},
                    {"up",KK_UP},{"down",KK_DOWN},{"soft1",KK_SOFT1},{"soft2",KK_SOFT2},
                    {"menu",KK_SOFT1},{"c",KK_SOFT2},{"names",KK_SOFT2},{"send",KK_SEND},{"end",KK_END},
                };
                if (model) {
                    for (size_t ki = 0; ki < sizeof(KIDMAP)/sizeof(KIDMAP[0]); ++ki)
                        if (strcmp(KIDMAP[ki].n, kname) == 0) {
                            const KeyLine* kl = keyline(model, KIDMAP[ki].id);
                            if (kl && !kl->special) { row = kl->row; col = kl->col; matrix = 1; known = 1; }
                            break;
                        }
                }
                if (!known)
                    for (size_t ki = 0; ki < sizeof(KEYS)/sizeof(KEYS[0]); ++ki)
                        if (strcmp(KEYS[ki].name, kname) == 0) {
                            row = KEYS[ki].row; col = KEYS[ki].col; matrix = KEYS[ki].matrix; known = 1; break;
                        }
                // Explicit row/col in the record override the name table (lets a GUIKEYLOG
                // capture replay any model's matrix verbatim — e.g. 3410 SL/DN/UP nav keys).
                const char *rp = strstr(rec_start, "\"row\"");
                const char *cp = strstr(rec_start, "\"col\"");
                if (rp && rp < rec_end && cp && cp < rec_end) {
                    const char *rq = strchr(rp, ':');
                    const char *cq = strchr(cp, ':');
                    uint64_t explicit_row, explicit_col;
                    if (!rq || rq >= rec_end || !cq || cq >= rec_end ||
                        !gsm_mixed_parse_u64(rq + 1, rec_end, &explicit_row) ||
                        !gsm_mixed_parse_u64(cq + 1, rec_end, &explicit_col) ||
                        explicit_row >= 8u || explicit_col >= 8u) {
                        fprintf(stderr, "[replay] invalid key coordinates for '%s'\n", kname);
                        free(buf);
                        free(tl->evts);
                        return 2;
                    }
                    row = (int)explicit_row;
                    col = (int)explicit_col;
                    matrix = 1;
                    known = 1;
                }
                if (!known) fprintf(stderr, "[replay] WARN unknown key '%s' @cycle %llu — cursor-advance only\n",
                                    kname, (unsigned long long)cyclev);
                if (chain_enabled && (!known || !matrix)) {
                    fprintf(stderr,
                            "[replay] GSM_MIXED_CHAIN rejects non-matrix/unknown key '%s'\n",
                            kname);
                    free(buf);
                    free(tl->evts);
                    return 2;
                }
                if (tl->n >= cap) { cap *= 2; tl->evts = (ReplayEvt*)realloc(tl->evts, (size_t)cap * sizeof(ReplayEvt)); }
                tl->evts[tl->n].cycle = cyclev;
                tl->evts[tl->n].offset = offsetv;
                tl->evts[tl->n].hold = holdv;
                tl->evts[tl->n].relative = relative;
                tl->evts[tl->n].activated = 0;
                tl->evts[tl->n].leg = event_leg;
                tl->evts[tl->n].has_leg = has_leg;
                tl->evts[tl->n].row = row; tl->evts[tl->n].col = col;
                tl->evts[tl->n].matrix = matrix;
                snprintf(tl->evts[tl->n].name, sizeof(tl->evts[tl->n].name), "%s", kname);
                tl->n++;
            }
            p = rec_end;
        }
        free(buf);
        if (chain_enabled && tl->n == 0) {
            fprintf(stderr, "[gsm-mixed] GSM_MIXED_CHAIN requires a non-empty relative REPLAY\n");
            free(tl->evts);
            return 2;
        }
        if (chain_enabled) {
            uint64_t last_after[10] = {0}, last_end[10] = {0};
            uint8_t seen_leg[10] = {0};
            for (int ei = 0; ei < tl->n; ++ei) {
                ReplayEvt *ev = &tl->evts[ei];
                const unsigned li = (unsigned)ev->leg;
                if (li >= 10u || (seen_leg[li] &&
                    (ev->offset < last_after[li] ||
                     last_end[li] > ev->offset))) {
                    fprintf(stderr,
                            "[replay] GSM_MIXED_CHAIN offsets overlap/out of order at event %d\n",
                            ei);
                    free(tl->evts);
                    return 2;
                }
                seen_leg[li] = 1u;
                last_after[li] = ev->offset;
                last_end[li] = ev->hold > UINT64_MAX - ev->offset
                    ? UINT64_MAX : ev->offset + ev->hold;
            }
        }
        printf("REPLAY: %d hardware-cycle event(s) parsed (duration=%llu cycles); "
               "keys resolved via active model's profile (emu_keyline)\n",
               tl->n, (unsigned long long)tl->dur);
        for (int e = 0; e < tl->n; ++e)
            if (tl->evts[e].relative)
                printf("  [replay] +%llu from %s  key=%s hold=%llu (row %d,col %d)%s\n",
                       (unsigned long long)tl->evts[e].offset,
                       gsm_mixed_chain_leg_name(tl->evts[e].leg),
                       tl->evts[e].name,
                       (unsigned long long)tl->evts[e].hold,
                       tl->evts[e].row, tl->evts[e].col,
                       tl->evts[e].matrix ? "" : "  [non-matrix: cursor-advance]");
            else
                printf("  [replay] @cycle %llu  key=%s  (row %d,col %d)%s\n",
                       (unsigned long long)tl->evts[e].cycle, tl->evts[e].name,
                       tl->evts[e].row, tl->evts[e].col,
                       tl->evts[e].matrix ? "" : "  [non-matrix: cursor-advance]");
    }
    return 0;
}

/* The 5510 daughterboard produces framed key events. Its PWR button
 * still uses the MCU matrix, as do ordinary matrix keys on other handsets. */
static const char *replay_key_edge(Dct3Machine *mach, int row, int col, int down)
{
    Mad2 *mad2 = &mach->mad2;
    const int raw = mad2->model && mad2->model->bus == &extui_bus_ops
        ? extui_5510_rawkey_by_line(row, col) : -1;
    if (raw >= 0) {
        machine_extui_key_event(mach, (uint8_t)raw, down);
        return "ExtUI";
    }

    const uint8_t mask = (uint8_t)(1u << col);
    if (down)
        mad2->keypad.norm_cols[row] |= mask;
    else
        mad2->keypad.norm_cols[row] &= (uint8_t)~mask;
    mad2_keypad_irq(&mad2->keypad, mad2->mem, mad2->mem_mask,
                    mad2->model ? mad2->model->mem.mmio_base : 0, &mad2->irq_pending);
    return "keypad IRQ0";
}

const char *provenance_timeline_step(ProvenanceTimeline *tl,
                                     Dct3Machine *mach,
                                     long steps,
                                     GsmMixedChain *chain,
                                     int chain_enabled,
                                     const ProvenanceTimelineGates *gates,
                                     DCT3Core *core,
                                     uint8_t (*serving_read)(DCT3Core *core),
                                     uint8_t serving_expected,
                                     int (*lcd_envelope)(const Mad2 *mad2),
                                     int (*lcd_home_menu)(const Mad2 *mad2))
{
    Mad2 *mad2 = &mach->mad2;
    // Replay input is a pair of asynchronous host edges on rtc_mono.
    if (tl->down && mad2->rtc_mono >= tl->up_cycle) {
        const char *route = replay_key_edge(mach, tl->down_row, tl->down_col, 0);
        tl->down = 0;
        printf("REPLAY: key UP (row %d,col %d) + %s at cycle %llu\n",
               tl->down_row, tl->down_col, route, (unsigned long long)mad2->rtc_mono);
    }
    if (!tl->down && tl->i < tl->n &&
        chain_enabled && tl->evts[tl->i].relative) {
        ReplayEvt *pending = &tl->evts[tl->i];
        const GsmMixedLeg now_leg = gsm_mixed_chain_leg(chain);
        if ((unsigned)now_leg > (unsigned)pending->leg) {
            fprintf(stderr,
                    "[replay] mixed event '%s' for %s was not consumed before leg %s\n",
                    pending->name, gsm_mixed_chain_leg_name(pending->leg),
                    gsm_mixed_chain_leg_name(now_leg));
            tl->invalid = 1;
            gsm_mixed_chain_fail(chain,
                                 GSM_MIXED_REASON_LEG_ORDER);
            return "mixed replay event leg passed";
        }
        if (now_leg == pending->leg && chain->armed) {
            const unsigned idx = (unsigned)now_leg;
            if (idx >= sizeof tl->anchor /
                       sizeof tl->anchor[0]) {
                tl->invalid = 1;
                gsm_mixed_chain_fail(chain,
                                     GSM_MIXED_REASON_LEG_ORDER);
                return "mixed replay leg out of range";
            }
            if (!tl->anchor[idx])
                tl->anchor[idx] = mad2->rtc_mono;
            if (!pending->activated) {
                const uint64_t base = tl->anchor[idx];
                if (pending->offset > UINT64_MAX - base) {
                    fprintf(stderr,
                            "[replay] mixed event '%s' deadline overflow on leg %s\n",
                            pending->name, gsm_mixed_chain_leg_name(now_leg));
                    tl->invalid = 1;
                    gsm_mixed_chain_fail(chain,
                                         GSM_MIXED_REASON_BAD_ARGUMENT);
                    return "mixed replay deadline overflow";
                }
                pending->cycle = base + pending->offset;
                pending->activated = 1;
                printf("[replay] mixed anchor leg=%s cycle=%llu event=%s\n",
                       gsm_mixed_chain_leg_name(now_leg),
                       (unsigned long long)pending->cycle, pending->name);
            }
        }
    }
    if (!tl->down && tl->i < tl->n &&
        (!tl->evts[tl->i].relative || tl->evts[tl->i].activated) &&
        mad2->rtc_mono >= tl->evts[tl->i].cycle) {
        ReplayEvt* ev = &tl->evts[tl->i];
        if (chain_enabled &&
            mad2->rtc_mono - ev->cycle > 1000u) {
            fprintf(stderr,
                    "[replay] mixed event '%s' missed deadline by %llu cycles\n",
                    ev->name,
                    (unsigned long long)(mad2->rtc_mono - ev->cycle));
            tl->invalid = 1;
            gsm_mixed_chain_fail(chain,
                                 GSM_MIXED_REASON_BAD_ARGUMENT);
            return "mixed replay event missed deadline";
        }
        const GsmMixedLeg gate_leg = gsm_mixed_chain_leg(chain);
        if (chain_enabled &&
            gate_leg == GSM_MIXED_LEG_MO_SMS_1 &&
            !*gates->mo_sms_home_origin_seen) {
            if (gsm_mixed_is_exit_key(ev->name)) {
                /* Clean start has no notification to prove: the exit C
                 * leaves whatever the previous leg left (post-call
                 * screen, idle) and the composer Menu proof below
                 * validates the outcome. */
                if (!lcd_envelope(mad2) && !*gates->mo_sms_clean_start) {
                    fprintf(stderr,
                            "[replay] MO SMS notification-exit C arrived without the unread envelope proof\n");
                    tl->invalid = 1;
                    gsm_mixed_chain_fail(chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                    return "mixed MT-SMS notification gate missing";
                }
                ++*gates->mo_sms_c_exit_count;
            } else {
                /* At least one notification-exit C, unless MO-SMS runs
                 * on the clean phone (no prior MT SMS): then there is no
                 * notification to exit and serving + Menu proof alone
                 * opens the composer. */
                if (!gsm_mixed_is_composer_key(ev->name) ||
                    (*gates->mo_sms_c_exit_count < 1 &&
                     !*gates->mo_sms_clean_start) ||
                    serving_read(core) != serving_expected ||
                    !lcd_home_menu(mad2)) {
                    fprintf(stderr,
                            "[replay] MO SMS first composer key '%s' arrived without one C and registered-home proof (composer=%d exits=%d serving=%02X/%02X menu=%d)\n",
                            ev->name, gsm_mixed_is_composer_key(ev->name),
                            *gates->mo_sms_c_exit_count,
                            serving_read(core), serving_expected,
                            !!lcd_home_menu(mad2));
                    tl->invalid = 1;
                    gsm_mixed_chain_fail(chain,
                                         GSM_MIXED_REASON_LEG_ORDER);
                    return "mixed MO-SMS home-origin gate missing";
                }
                *gates->mo_sms_home_origin_seen = 1;
            }
        }
        // REPLAYSHOT=1 (testing): render the LCD (ASCII + build/lcd_ks<NN>.pgm)
        // just before each key so the on-screen state the key acts on is
        // observable as a filmstrip in one run. Inert unless REPLAYSHOT set.
        if (tl->shot_enabled) {
            printf("REPLAY-LCD: state BEFORE key #%d '%s' @step %ld:\n",
                   tl->i, ev->name, steps);
            mad2_render_ascii(&mad2->display);
            char pth[64]; snprintf(pth, sizeof pth, "build/lcd_ks%02d.pgm", tl->i);
            mad2_save_pgm(&mad2->display, pth);
        }
        if (ev->matrix) {
            const uint64_t hold = ev->hold ? ev->hold : tl->dur;
            if (hold > UINT64_MAX - mad2->rtc_mono) {
                fprintf(stderr,
                        "[replay] key '%s' hold deadline overflows uint64 at runtime\n",
                        ev->name);
                tl->invalid = 1;
                if (chain_enabled)
                    gsm_mixed_chain_fail(chain,
                                         GSM_MIXED_REASON_BAD_ARGUMENT);
                return "replay hold deadline overflow";
            }
            const char *route = replay_key_edge(mach, ev->row, ev->col, 1);
            tl->down = 1;
            tl->up_cycle = mad2->rtc_mono + hold;
            tl->down_row = ev->row; tl->down_col = ev->col;
            printf("REPLAY: key DOWN %s (row %d,col %d) + %s at cycle %llu\n",
                   ev->name, ev->row, ev->col, route, (unsigned long long)mad2->rtc_mono);
        } else {
            printf("REPLAY: non-matrix event %s at cycle %llu (cursor-advance only)\n",
                   ev->name, (unsigned long long)mad2->rtc_mono);
        }
        tl->i++;
    }
    return NULL;
}

void provenance_timeline_warm_reset(ProvenanceTimeline *tl)
{
    memset(tl->anchor, 0, sizeof tl->anchor);
    tl->invalid = 0;
    tl->i = 0;
    tl->down = 0;
    tl->up_cycle = 0;
    for (int ri = 0; ri < tl->n; ++ri) {
        /* Relative mixed events are anchored to the new coordinator leg;
         * absolute replay deadlines already use the restarted rtc origin and
         * must retain their parsed cycle value. */
        if (tl->evts[ri].relative) {
            tl->evts[ri].activated = 0;
            tl->evts[ri].cycle = 0;
        }
    }
}

// REPLAY=1 — deterministic full-system checkpoint/replay.
//
// A POSIX fork is the least lossy checkpoint available here: copy-on-write preserves the ARM
// core, all 16 MiB of memory, Mad2, the C54x bridge's file-scope state, C54x core/API memories,
// COBBA/RF phase, timer deadlines, pending interrupts, port latches, and diagnostic counters.
// It therefore avoids teaching a second serializer about every newly added hardware latch.
// Each child advances from the same post-step boundary. End-state hashes validate
// that the continuations are deterministic.
static uint64_t replay_hash_bytes(uint64_t h, const void* vp, size_t n)
{
    const uint8_t* p = (const uint8_t*)vp;
    for (size_t i = 0; i < n; ++i) { h ^= p[i]; h *= UINT64_C(1099511628211); }
    return h;
}

static uint64_t replay_state_hash(const DCT3Core* c, const Dct3Machine* mach)
{
    uint64_t v = UINT64_C(1469598103934665603);
    // RAM contains firmware, MCU state, HPI/MDI windows, and all externally visible DSP RAM.
    v = replay_hash_bytes(v, c->ram, DCT3_RAM_SIZE);
    // ARMCore and Mad2 are inherited byte-for-byte from one fork boundary. Pointer values are
    // stable across fork and therefore legitimate determinism sentinels within one replay set.
    v = replay_hash_bytes(v, &c->cpu, sizeof c->cpu);
    v = replay_hash_bytes(v, &mach->mad2, sizeof mach->mad2);
    return v;
}

void provenance_checkpoint_parse(ProvenanceCheckpoint *ck,
                                 const ProvenanceConfig *cfg)
{
    // REPLAY=1 forks identical continuations to verify a deterministic checkpoint.
    ck->enabled = cfg->replay_spec ? atoi(cfg->replay_spec) : 0;
    ck->at      = cfg->replay_at ? atol(cfg->replay_at) : 0;
    ck->after   = cfg->replay_after ? atol(cfg->replay_after) : 100000;
    ck->runs    = cfg->replay_runs ? atoi(cfg->replay_runs) : 2;
    ck->outdir  = cfg->replay_outdir ? cfg->replay_outdir : "/tmp/dct3_replay";
    if (ck->enabled && ck->at == 0) ck->at = 1000000;
    ck->done = 0;
}

void provenance_checkpoint_run(const ProvenanceCheckpoint *ck,
                               DCT3Core* c, Dct3Machine* mach,
                               void (*child_run)(DCT3Core *c, Dct3Machine *mach,
                                                 long max_steps))
{
    int runs = ck->runs;
    long replay_after = ck->after;
    const char* outdir = ck->outdir;
    if (runs < 1) runs = 1;
    mkdir(outdir, 0755);
    fflush(NULL); // never duplicate buffered pre-checkpoint output into children
    fprintf(stderr, "REPLAY: checkpoint PC=0x%08X cycles=%lld runs=%d after=%ld outdir=%s\n",
            (uint32_t)c->cpu.gprs[15], (long long)c->cpu.cycles,
            runs, replay_after, outdir);

    for (int run = 0; run < runs; ++run) {
        pid_t pid = fork();
        if (pid < 0) { perror("fork"); break; }
        if (pid == 0) {
            child_run(c, mach, replay_after);
            uint64_t hash = replay_state_hash(c, mach);
            char path[512];
            snprintf(path, sizeof path, "%s/run_%03d.txt", outdir, run);
            FILE* f = fopen(path, "w");
            if (f) {
                fprintf(f, "run=%d hash=%016llx final_pc=%08x cycles=%lld "
                           "irq=%llu fiq=%llu reset=%llu\n",
                        run, (unsigned long long)hash, (uint32_t)c->cpu.gprs[15],
                        (long long)c->cpu.cycles,
                        (unsigned long long)mach->mad2.irqs_raised,
                        (unsigned long long)mach->mad2.fiqs_raised,
                        (unsigned long long)mach->diag.reset_total);
                fclose(f);
            }
            _exit(0);
        }
    }
    for (int n = 0; n < runs; ++n) {
        int st;
        if (wait(&st) < 0) break;
    }

    char first[512] = {0}; int mismatch = 0, seen = 0;
    for (int run = 0; run < runs; ++run) {
        char path[512], line[512] = {0};
        snprintf(path, sizeof path, "%s/run_%03d.txt", outdir, run);
        FILE* f = fopen(path, "r");
        if (!f) { mismatch = 1; continue; }
        if (!fgets(line, sizeof line, f)) mismatch = 1;
        fclose(f);
        char* p = strstr(line, "hash=");
        if (!p) { mismatch = 1; continue; }
        char hash[17] = {0}; memcpy(hash, p + 5, 16);
        if (!seen) { memcpy(first, hash, sizeof hash); seen = 1; }
        else if (strcmp(first, hash) != 0) mismatch = 1;
        fputs(line, stderr);
    }
    fprintf(stderr, "REPLAY: %s (%d identical full-visible-state hashes)\n",
            (!mismatch && seen == 1) ? "DETERMINISTIC" : "DIVERGED", runs);
}

void provenance_servewatch_transition(uint8_t previous,
                                      uint8_t current,
                                      long steps,
                                      unsigned long long rtc_mono,
                                      const char *mo_state,
                                      unsigned mo_cycle,
                                      int mt_stage,
                                      unsigned p1_cycle)
{
    printf("[servewatch] %02X -> %02X @step %ld rtc=%llu mo=%s/%u "
           "mt_stage=%d/%u\n",
           previous, current, steps, rtc_mono, mo_state, mo_cycle,
           mt_stage, p1_cycle);
}

int provenance_emit_final_verdicts(const ProvenanceVerdictArgs *a)
{
    int exit_status = 0;
    if (a->chain_enabled) {
        const int replay_complete = !a->tl->invalid &&
            a->tl->n > 0 && a->tl->i == a->tl->n;
        const int chain_complete = gsm_mixed_chain_done(a->chain) &&
            !gsm_mixed_chain_failed(a->chain) &&
            a->chain->transitions ==
                gsm_mixed_leg_expected_transitions() &&
            a->chain->baseline_count ==
                gsm_mixed_leg_expected_baselines() &&
            !a->runtime_fault;
        if (chain_complete && replay_complete) {
            printf("[gsm-mixed] FINAL VERDICT=PASS transitions=%u replay=%d/%d\n",
                   a->chain->transitions, a->tl->i, a->tl->n);
        } else {
            const char *mixed_reason = a->runtime_fault
                ? "runtime-fault"
                : a->tl->invalid
                ? "replay-invalid"
                : gsm_mixed_chain_reason_name(a->chain->reason);
            if (!strcmp(mixed_reason, "none"))
                mixed_reason = "incomplete";
            printf("[gsm-mixed] FINAL VERDICT=FAIL reason=%s leg=%s "
                   "transitions=%u replay=%d/%d\n",
                   mixed_reason,
                   gsm_mixed_chain_leg_name(a->cur_leg),
                   a->chain->transitions, a->tl->i, a->tl->n);
            /* FAIL-path artifact: on-screen state at chain failure. */
            printf("[gsm-mixed] final-LCD:\n");
            mad2_render_ascii(&a->mach->mad2.display);
            /* TX-misalignment tripwire: right-shaped uplink, wrong frame.
             * Names the grid offset outright; no P1 audit needed. */
            if (a->mo_sms && a->mo_sms->ul_fn_mismatch_count)
                printf("[gsm-mixed] UL fn mismatch MO-SMS SAPI3: expected %u "
                       "(phase %u), observed %u (phase %u) seq=%llu x%u\n",
                       a->mo_sms->ul_fn_mismatch_expected,
                       a->mo_sms->ul_fn_mismatch_expected % 51u,
                       a->mo_sms->ul_fn_mismatch_observed,
                       a->mo_sms->ul_fn_mismatch_observed % 51u,
                       (unsigned long long)a->mo_sms->ul_fn_mismatch_seq,
                       a->mo_sms->ul_fn_mismatch_count);
            if (a->mt_sms && a->mt_sms->ul_fn_mismatch_count)
                printf("[gsm-mixed] UL fn mismatch MT-SMS SAPI3: expected %u "
                       "(phase %u), observed %u (phase %u) seq=%llu x%u\n",
                       a->mt_sms->ul_fn_mismatch_expected,
                       a->mt_sms->ul_fn_mismatch_expected % 51u,
                       a->mt_sms->ul_fn_mismatch_observed,
                       a->mt_sms->ul_fn_mismatch_observed % 51u,
                       (unsigned long long)a->mt_sms->ul_fn_mismatch_seq,
                       a->mt_sms->ul_fn_mismatch_count);
            if (a->cur_leg_is_mo_sms) {
                CobbaRfContractState cs;
                CobbaRfNativeChannelState native;
                GsmBtsRxAssignment assignment;
                GsmBtsSdcchDl sdcch;
                const int protocol = a->mo_sms->state == GSM_MO_SMS_ADAPTER_COMPLETE &&
                    a->mo_sms->protocol_complete;
                const int physical = gsm_mo_sms_adapter_physical_complete(a->mo_sms);
                memset(&cs, 0, sizeof cs);
                memset(&native, 0, sizeof native);
                memset(&assignment, 0, sizeof assignment);
                memset(&sdcch, 0, sizeof sdcch);
                CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&a->mach->cobba_rf);
                cobba_rf_contract_peek_state(&cobba_owner, &cs);
                cobba_rf_native_channel_state(&a->mach->cobba_rf.radio, &native);
                CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(a->mach->cobba_rf));
                (void)cobba_rf_bts_rx_assignment_state(&cobba_owner2, &assignment);
                CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(a->mach->cobba_rf));
                cobba_rf_sdcch_dl_ledger(&cobba_owner3, &sdcch);
                printf("[gsm-mixed] MO-SMS pending-proof state=%s "
                       "protocol=%d physical=%d verdict=%d payload=%d/%d "
                       "ef_smss=%d ui=%d serving=%02X native=%u/%u "
                       "assignment=%u/%u/%u ledger=%u/%u/%u/%u/%u\n",
                       gsm_mo_sms_adapter_state_name(a->mo_sms->state),
                       protocol, physical, a->mo_sms_pass,
                       a->mo_sms_payload_checked, a->mo_sms_payload_ok,
                       a->mo_ef_smss_seen, a->mo_ui_result_seen,
                       a->serving_read(a->core), native.valid, native.generation,
                       assignment.valid, assignment.generation,
                       assignment.native_config_epoch, sdcch.pending,
                       sdcch.air_pending, sdcch.delivered, sdcch.missed,
                       sdcch.invalidated);
            }
            exit_status = 2;
        }
    }
    if (!a->chain_enabled && a->loopback_enabled && !a->loopback_done)
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=budget-or-loopback-complete-missing failed=%d state=%s "
               "mo_pass=%d mt_pass=%d\n",
               a->loopback_failed,
               gsm_sms_loopback_state_name(a->loopback->state),
               a->mo_sms_pass, a->mt_sms_pass);
    if (!a->chain_enabled && a->mo_sms_enabled && !a->mo_sms_done)
        {
            CobbaRfContractState cs;
            GsmBtsSdcchDl sdcch;
            memset(&cs, 0, sizeof cs);
            memset(&sdcch, 0, sizeof sdcch);
            CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&a->mach->cobba_rf);
            cobba_rf_contract_state(&cobba_owner4, &cs);
            CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(&(a->mach->cobba_rf));
            cobba_rf_sdcch_dl_ledger(&cobba_owner5, &sdcch);
            printf("[gsm-mo-sms] FINAL VERDICT=FAIL "
                   "reason=budget-or-physical-complete-missing armed=%d state=%s "
                   "payload=%d/%d tuple=%u/%u/%u",
                   a->mo_sms_armed,
                   gsm_mo_sms_adapter_state_name(a->mo_sms->state),
                   a->mo_sms_payload_checked, a->mo_sms_payload_ok,
                   a->mo_sms->assignment_generation,
                   a->mo_sms->config_epoch,
                   a->mo_sms->native_config_epoch);
            a->mo_sms_diag(a->mo_sms);
            putchar('\n');
            printf("[gsm-mo-sms] final-sdcch master_qs=%llu pending=%u "
                   "air=%u delivered=%u missed=%u rejected=%u invalidated=%u "
                   "history=%u source=%llu block_fn=%u start_qs=%llu "
                   "end_qs=%llu provenance=%02X\n",
                   (unsigned long long)cs.master_qs,
                   sdcch.pending, sdcch.air_pending, sdcch.delivered,
                   sdcch.missed, sdcch.rejected, sdcch.invalidated,
                   sdcch.history_valid,
                   (unsigned long long)sdcch.source_seq, sdcch.block_fn,
                   (unsigned long long)sdcch.block_start_qs,
                   (unsigned long long)sdcch.block_end_qs,
                   sdcch.provenance);
        }
    if (!a->chain_enabled && a->mt_sms_enabled && !a->mt_sms_done)
        {
            printf("[gsm-sms] FINAL VERDICT=FAIL reason=budget-or-sms-complete-missing "
                   "armed=%d state=%s tuple=%u/%u/%u",
                   a->mt_sms_armed,
                   gsm_mt_sms_adapter_state_name(a->mt_sms->state),
                   a->mt_sms->assignment_generation,
                   a->mt_sms->config_epoch,
                   a->mt_sms->native_config_epoch);
            a->mt_sms_diag(a->mt_sms);
            putchar('\n');
        }
    if (!a->chain_enabled && a->p1_enabled && !a->p1_done)
        printf("[gsm-call] FINAL VERDICT=FAIL cycles=%u/%u reason=budget-or-serving-checkpoint-missing\n",
               a->p1_cycle, a->p1_target);
    return exit_status;
}

void provenance_verdict_report(const ProvenanceVerdictEvent *ev)
{
    if (!ev)
        return;
    switch (ev->kind) {
    case PROVENANCE_VERDICT_MIXED_MO_SMS_ARM_OWNER_REJECTED:
        printf("[gsm-mixed] FINAL VERDICT=FAIL reason=mo-sms-arm-owner-rejected\n");
        break;
    case PROVENANCE_VERDICT_MO_SMS_ARM_REJECTED:
        printf("[gsm-mo-sms] FINAL VERDICT=FAIL reason=arm-rejected state=%s",
               ev->state_name);
        ev->mo_sms_diag(ev->mo_sms);
        putchar('\n');
        if (ev->arm_failed) *ev->arm_failed = 1;
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_ARM_REJECTED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mo-adapter-arm-rejected\n");
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MO_SMS_ADAPTER_FAILED:
        printf("[gsm-mo-sms] FINAL VERDICT=FAIL reason=adapter-failed state=%s",
               ev->state_name);
        ev->mo_sms_diag(ev->mo_sms);
        putchar('\n');
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MO_ADAPTER_FAILED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL reason=mo-adapter-failed\n");
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MO_SMS_AUTO_FAIL:
        printf("[gsm-mo-sms] FINAL VERDICT=FAIL reason=%s%s state=%s (auto)\n",
               ev->reason1, ev->reason2, ev->state_name);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_SMS_AUTO_REARM_REJECTED:
        printf("[gsm-mo-sms] FINAL VERDICT=FAIL reason=auto-rearm-rejected\n");
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_SMS_PASS:
        if (ev->pass) *ev->pass = 1;
        printf("[gsm-mo-sms] FINAL VERDICT=PASS stock submit, physical "
               "CP/RP, network %s, channel release, and registered idle "
               "complete state=%s tuple=%u/%u/%u source_seq=%llu provenance=%02X\n",
               ev->network,
               ev->state_name,
               ev->gen,
               ev->epoch,
               ev->native,
               ev->seq,
               ev->prov);
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MO_SMS_FAIL:
        printf("[gsm-mo-sms] FINAL VERDICT=FAIL reason=%s%s state=%s\n",
               ev->reason1, ev->reason2, ev->state_name);
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MO_IDLE_COMMIT_REJECTED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mo-idle-commit-rejected state=%s\n",
               ev->loop_state);
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MO_LEG_VERDICT_FAILED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mo-leg-verdict-failed\n");
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_DWELL_LEFT_IDLE:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=dwell-left-registered-idle master_qs=%llu "
               "due_qs=%llu mask=%d\n",
               ev->master_qs,
               ev->due_qs,
               ev->mask);
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MT_ARM_BOUNDARY_REJECTED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mt-arm-boundary-rejected state=%s\n",
               ev->loop_state);
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MIXED_MT_SMS_ARM_OWNER_REJECTED:
        printf("[gsm-mixed] FINAL VERDICT=FAIL reason=mt-sms-arm-owner-rejected\n");
        if (ev->arm_failed) *ev->arm_failed = 1;
        break;
    case PROVENANCE_VERDICT_MT_SMS_ARM_REJECTED:
        printf("[gsm-sms] FINAL VERDICT=FAIL reason=arm-rejected state=%s",
               ev->state_name);
        ev->mt_sms_diag(ev->mt_sms);
        putchar('\n');
        if (ev->arm_failed) *ev->arm_failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_ARM_REJECTED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mt-adapter-arm-rejected\n");
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MT_ASSIGNMENT_NOT_NEW:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mt-assignment-not-new seq=%llu "
               "mo_seq=%llu tuple=%u/%u/%u mo_tuple=%u/%u/%u\n",
               ev->seq,
               ev->seq2,
               ev->gen,
               ev->epoch,
               ev->native,
               ev->mo_gen,
               ev->mo_epoch,
               ev->mo_native);
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        if (ev->armed_flag) *ev->armed_flag = 0;
        break;
    case PROVENANCE_VERDICT_MT_SMS_ADAPTER_FAILED:
        printf("[gsm-sms] FINAL VERDICT=FAIL reason=adapter-failed state=%s "
               "armed=%d tuple=%u/%u/%u",
               ev->state_name,
               ev->armed,
               ev->gen,
               ev->epoch,
               ev->native);
        ev->mt_sms_diag(ev->mt_sms);
        putchar('\n');
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MT_ADAPTER_FAILED:
        printf("[gsm-loopback] FINAL VERDICT=FAIL reason=mt-adapter-failed\n");
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MT_SMS_PASS:
        printf("[gsm-sms] FINAL VERDICT=PASS physical CP/RP, channel "
               "release, and registered idle complete state=%s "
               "tuple=%u/%u/%u source_seq=%llu provenance=%02X\n",
               ev->state_name,
               ev->gen,
               ev->epoch,
               ev->native,
               ev->seq,
               ev->prov);
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_MT_IDLE_OR_SOURCE_MISMATCH:
        printf("[gsm-loopback] FINAL VERDICT=FAIL "
               "reason=mt-idle-or-source-mismatch "
               "source=%llu mo_source=%llu state=%s\n",
               ev->seq,
               ev->seq2,
               ev->loop_state);
        if (ev->failed) *ev->failed = 1;
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_LOOPBACK_PASS:
        printf("[gsm-loopback] FINAL VERDICT=PASS stock MO "
               "RP-ACK, %llu-frame registered dwell, newer "
               "self MT delivery, two physical releases, and "
               "registered idle complete mo_tuple=%u/%u/%u "
               "mt_tuple=%u/%u/%u source=%llu->%llu state=%s\n",
               ev->delay_frames,
               ev->mo_gen,
               ev->mo_epoch,
               ev->mo_native,
               ev->mt_gen,
               ev->mt_epoch,
               ev->mt_native,
               ev->seq,
               ev->seq2,
               ev->loop_state);
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MIXED_MO_CALL_ARM_OWNER_REJECTED:
        printf("[gsm-mixed] FINAL VERDICT=FAIL reason=mo-call-arm-owner-rejected\n");
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_AUTO_FAIL:
        printf("[gsm-mo] FINAL VERDICT=FAIL cycle=%u reason=cycle-active-evidence (auto)\n",
               ev->cycle);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_ACTIVE:
        printf("[gsm-mo] FINAL VERDICT=%s called=%s dwell=%u/%u "
               "ring_samples=%llu ring_nonzero=%llu ring_peak=%d "
               "pcm_codec_seen=%u tuple=%u/%u/%u "
               "source_seq=%llu provenance=%02X\n",
               ev->pass_str, ev->called,
               ev->dwell, ev->alert,
               ev->samples,
               ev->nonzero,
               ev->peak, ev->pcm_seen,
               ev->gen, ev->epoch,
               ev->native,
               ev->seq,
               ev->prov);
        break;
    case PROVENANCE_VERDICT_MO_CYCLES_FAIL:
        printf("[gsm-mo] FINAL VERDICT=FAIL cycles=%u/%u reason=cycle-active-evidence\n",
               ev->cycle, ev->target);
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_NON_MONOTONIC:
        printf("[gsm-mo] FINAL VERDICT=FAIL cycles=%u/%u "
               "reason=non-monotonic-or-missing-provenance\n",
               ev->cycle, ev->target);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_MO_PASS:
        printf("[gsm-mo] FINAL VERDICT=PASS cycles=%u/%u "
               "idle_dwell=%llu\n",
               ev->cycle, ev->target,
               ev->idle_dwell);
        if (ev->done) *ev->done = 1;
        break;
    case PROVENANCE_VERDICT_MIXED_MT_CALL_ARM_OWNER_REJECTED:
        printf("[gsm-mixed] FINAL VERDICT=FAIL reason=mt-call-arm-owner-rejected\n");
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_P1_FAIL:
        printf("[gsm-call] FINAL VERDICT=FAIL cycles=%u/%u "
               "reason=%s prev_tuple=%u/%u current_tuple=%u/%u "
               "source_seq=%llu previous=%llu provenance=%02X\n",
               ev->cycle, ev->target,
               ev->reason,
               ev->prev_gen,
               ev->prev_native,
               ev->gen,
               ev->native,
               ev->seq,
               ev->seq2,
               ev->prov);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_P1_PASS:
        printf("[gsm-call] FINAL VERDICT=PASS cycles=%u/%u\n",
               ev->cycle, ev->target);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    case PROVENANCE_VERDICT_P1_REARM_PROVISION_REJECTED:
        printf("[gsm-call] FINAL VERDICT=FAIL cycles=%u/%u reason=rearm-provision-rejected\n",
               ev->cycle, ev->target);
        if (ev->done) *ev->done = 1;
        if (ev->enabled) *ev->enabled = 0;
        break;
    }
}

void provenance_out(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
}

void provenance_err(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
}

void provenance_err_write(const char *s)
{
    fputs(s, stderr);
}

void provenance_perror(const char *s)
{
    perror(s);
}
