// ROM6 identity refresh/provisioning helpers. Kept separate from the core
// decode/search flow so each service translation unit remains reviewable and
// below the repository's source-size closure limit.
#include "services/rom6_identity.h"
#include "services/dct3_calcul.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static int valid_algo(uint8_t algo) {
    return algo == 0x81 || algo == 0x82 || algo == 0x83;
}

static void say(const Rom6IdentityConfig* cfg, const char* fmt, ...) {
    if (!cfg || !cfg->emit) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    cfg->emit(cfg->emit_ctx, buf);
}


// reached their screens without one.
#define ROM6_ID_FAID_NSM_STORED 0x56Eu
#define ROM6_ID_FAID_NSM_SKEL 0x570u
#define ROM6_ID_FAID_NSM_TAIL 0x58Cu
#define ROM6_ID_FAID_NSM_ADDEND 0x58Fu
// Repacked NSM variant (8250 v6.02 J): the stored cell sits at the same
// +0x56E under the same `00 00` context (+0x56C, after the 4B record ID),
// but the record body is
// repacked — classic skeleton/tail gates fail while this 8B body shape at
// +0x570 holds. RAM-confirmed the firmware's cell (8250 faid_expected RAM
// == image +0x56E == 0x0319); POKE-proven the check computes with addend
// 0x11 (cell 0x030B advances Security-code → Time) while the image addend
// slots (+0x58F reads 0x01, +0x691/+0x699 erased) carry nothing usable.
#define ROM6_ID_FAID_NSMR_SKEL 0x570u
// Shifted NSM variant (8890 v12.16 A): the whole record sits +4 later —
// stored cell @+0x572 under a `00 00` context (+0x570, after the 4B record
// ID @+0x56C), gated by the shifted 8B body shape @+0x574. RAM-confirmed
// the firmware's cell (8890 faid_expected RAM == image +0x572 == 0x0301);
// POKE-proven the check computes with the 0x11 default (cell 0x0318
// advances Security-code → Time) while the image addend slots (+0x58F 0x00,
// +0x691 erased, +0x699 0x3F decoy) carry nothing usable.
#define ROM6_ID_FAID_NSMS_CELL_OFF 4u
#define ROM6_ID_FAID_NSMS_SKEL 0x574u
// Firmware default addend: 0x11 reads back from the check's RAM addend slot
// on builds whose image carries no usable addend (5210, 8250 virgin RAM
// 0x11), and 0x11 is the image-carried value wherever provisioned (8210
// +0x58F, 3330/3350/5510 +0x699). Used ONLY by rules whose layout proves
// the image slots invalid (NSMR); image-carried addends always win.
#define ROM6_ID_FAID_DEFAULT_ADDEND 0x11u
#define ROM6_ID_FAID_3310_STORED 0x672u
#define ROM6_ID_FAID_3310_GAP 0x670u
#define ROM6_ID_FAID_3310_ADDEND 0x691u
#define ROM6_ID_FAID_33X0_ADDEND 0x699u
#define ROM6_ID_FAID_SCAN_CAP 0x40000u
static const uint8_t faid_nsm_skel[8] =
    { 0x00,0x00,0x01,0x00,0x00,0x01,0x18,0x00 };
static const uint8_t faid_nsm_tail[3] = { 0x01,0x01,0x00 };
static const uint8_t faid_nsmr_skel[8] =
    { 0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00 };
static const uint8_t faid_nsms_skel[8] =
    { 0x01,0x00,0x01,0x00,0x00,0x01,0x18,0x01 };
// FFS cell record (3350 v5.22): 8B prefix + BE16 stored-expected + `b0`
// suffix. The stored halfword is the firmware's cell (RAM-traced 0x03B7 ==
// both image copies); the addend rides the usual +0x699 slot (0x11 here).
// Every match (bounded) is completed: two identical-grammar copies exist
// and the loader reads one of them.
#define ROM6_ID_FAID_CELL_MAX 8u
static const uint8_t faid_cell_rec[8] =
    { 0x00,0x3C,0x00,0x00,0x08,0x3A,0x06,0x7A };
// Direct-cell offsets (CELL67A): the stored halfword, its `00 00` context
// and the 33X0 addend slot, all payload-logical from the scan-located base.
#define ROM6_ID_FAID_67A_CELL 0x67Au
#define ROM6_ID_FAID_67A_CTX 0x678u
static const uint8_t faid_hdr_rec[6] = { 0xD8,0x3B,0x30,0xD8,0x00,0x00 };
// Virgin fixed-offset slot (NSM9DA): the stored halfword, its 8B erased
// body and the populated same-grammar anchor record, all payload-logical.
#define ROM6_ID_FAID_9DA_CELL 0x9DAu
#define ROM6_ID_FAID_9DA_BODY 0x9D4u
#define ROM6_ID_FAID_9DA_ANCHOR 0x500u
#define ROM6_ID_FAID_9DA_ANCHOR_TAIL 0x51Du
static const uint8_t faid_9da_anchor[8] =
    { 0x01,0x00,0x01,0x00,0x00,0x01,0x18,0x01 };
static const uint8_t faid_9da_anchor_tail[4] = { 0x01,0x01,0x00,0x11 };

// Block side of the firmware's compare: the 16-byte FFS 0x6405 content the
// boot builds from the baked identity (ASCII full IMEI + NUL), summed
// 16-bit additive (the 0x2D9900 semantics). The 15th digit is the standard
// IMEI Luhn check over the 14 (matches the live block bytes on 8210, 3330
// and v6.39). Returns 0 (skip) on non-digit input.
int rom6_identity_block_sum(const char* d14, uint32_t* sum) {
    unsigned s = 0, t = 0;
    int i;
    char full[15];
    if (!d14 || !sum) return 0;
    for (i = 0; i < 14; ++i) {
        unsigned dd;
        if (d14[i] < '0' || d14[i] > '9') return 0;
        full[i] = d14[i];
        s += (unsigned)(uint8_t)d14[i];
        dd = (unsigned)(d14[i] - '0');
        if (i & 1) dd *= 2;
        if (dd > 9) dd -= 9;
        t += dd;
    }
    full[14] = (char)('0' + (10 - t % 10) % 10);
    s += (unsigned)(uint8_t)full[14];
    *sum = s & 0xFFFFu;
    return 1;
}

int rom6_identity_faid_complete(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                 size_t avail, const char* digits14) {
    uint32_t bsum, computed, stored;
    unsigned addend;
    uint8_t* cell = NULL;
    const char* rule = NULL;
    size_t i;
    if (!blk_base || !digits14) return 0;
    if (!rom6_identity_block_sum(digits14, &bsum)) {
        say(cfg, "[identity] FAID: no usable digits — expected left as is\n");
        return 0;
    }
    if (avail >= ROM6_ID_FAID_NSM_ADDEND + 1 &&
        !memcmp(blk_base + ROM6_ID_FAID_NSM_SKEL, faid_nsm_skel,
                sizeof faid_nsm_skel) &&
        !memcmp(blk_base + ROM6_ID_FAID_NSM_TAIL, faid_nsm_tail,
                sizeof faid_nsm_tail)) {
        cell = blk_base + ROM6_ID_FAID_NSM_STORED;
        addend = blk_base[ROM6_ID_FAID_NSM_ADDEND];
        rule = "NSM";
    } else if (avail >= ROM6_ID_FAID_3310_ADDEND + 1 &&
               (blk_base[ROM6_ID_FAID_3310_STORED - 6] |
                blk_base[ROM6_ID_FAID_3310_STORED - 5] |
                blk_base[ROM6_ID_FAID_3310_STORED - 4] |
                blk_base[ROM6_ID_FAID_3310_STORED - 3]) != 0x00 &&
               blk_base[ROM6_ID_FAID_3310_GAP] == 0x00 &&
               blk_base[ROM6_ID_FAID_3310_GAP + 1] == 0x00) {
        cell = blk_base + ROM6_ID_FAID_3310_STORED;
        addend = blk_base[ROM6_ID_FAID_3310_ADDEND];
        rule = "FAID3310";
    } else if (avail >= ROM6_ID_FAID_NSMR_SKEL + 8 &&
               blk_base[ROM6_ID_FAID_NSM_STORED - 2] == 0x00 &&
               blk_base[ROM6_ID_FAID_NSM_STORED - 1] == 0x00 &&
               !memcmp(blk_base + ROM6_ID_FAID_NSMR_SKEL, faid_nsmr_skel,
                       sizeof faid_nsmr_skel)) {
        cell = blk_base + ROM6_ID_FAID_NSM_STORED;
        addend = ROM6_ID_FAID_DEFAULT_ADDEND;
        rule = "NSMR";
    } else if (avail >= ROM6_ID_FAID_NSMS_SKEL + 8 &&
               blk_base[ROM6_ID_FAID_NSM_STORED + 2] == 0x00 &&
               blk_base[ROM6_ID_FAID_NSM_STORED + 3] == 0x00 &&
               !memcmp(blk_base + ROM6_ID_FAID_NSMS_SKEL, faid_nsms_skel,
                       sizeof faid_nsms_skel)) {
        cell = blk_base + ROM6_ID_FAID_NSM_STORED + ROM6_ID_FAID_NSMS_CELL_OFF;
        addend = ROM6_ID_FAID_DEFAULT_ADDEND;
        rule = "NSMS";
    } else {
        size_t cap = avail < ROM6_ID_FAID_SCAN_CAP ? avail : ROM6_ID_FAID_SCAN_CAP;
        for (i = 0; i + 9 <= cap; ++i) {
            if (!memcmp(blk_base + i, faid_hdr_rec, sizeof faid_hdr_rec) &&
                blk_base[i + 8] == 0x20) {
                cell = blk_base + i + 6;
                rule = "FAIDHDR";
                break;
            }
        }
        if (cell) {
            // FAIDHDR only here (FFSCELL returns early, CELL67A sits in the
            // else). Virgin 5210/8855-class stores erase the +0x699 image
            // slot while the firmware computes with its 0x11 default
            // (5210 virgin-RAM-measured; POKE-proven the default-derived
            // expected advances Security-code → SEARCH). Substitute the
            // default so the validated rule still completes; image-carried
            // addends always win.
            if (avail < ROM6_ID_FAID_33X0_ADDEND + 1) return 0;
            addend = blk_base[ROM6_ID_FAID_33X0_ADDEND];
            if (addend == 0x00u || addend == 0xFFu) {
                addend = ROM6_ID_FAID_DEFAULT_ADDEND;
                rule = "FAIDHDR+dflt";
            }
        } else {
            size_t offs[ROM6_ID_FAID_CELL_MAX];
            size_t nm = 0, k;
            int nw = 0;
            for (i = 0; i + 11 <= cap && nm < ROM6_ID_FAID_CELL_MAX; ++i) {
                if (!memcmp(blk_base + i, faid_cell_rec,
                            sizeof faid_cell_rec) &&
                    blk_base[i + 10] == 0xB0)
                    offs[nm++] = i + 8;
            }
            if (nm) {
                if (avail < ROM6_ID_FAID_33X0_ADDEND + 1) return 0;
                addend = blk_base[ROM6_ID_FAID_33X0_ADDEND];
                if (addend == 0x00u || addend == 0xFFu) {
                    say(cfg, "[identity] FAID: addend slot erased (FFSCELL) "
                             "— expected left as is\n");
                    return 0;
                }
                computed = (bsum + addend) & 0xFFFFu;
                for (k = 0; k < nm; ++k) {
                    uint8_t* c = blk_base + offs[k];
                    stored = ((uint32_t)c[0] << 8) | c[1];
                    if (stored == computed) {
                        say(cfg, "[identity] FAID already complete "
                                 "(FFSCELL): stored == computed 0x%04X, "
                                 "untouched\n", computed);
                        continue;
                    }
                    c[0] = (uint8_t)(computed >> 8);
                    c[1] = (uint8_t)computed;
                    say(cfg, "[identity] FAID complete (FFSCELL): "
                             "stored 0x%04X -> 0x%04X "
                             "(block sum 0x%04X + addend 0x%02X)\n",
                        stored, computed, bsum, addend);
                    ++nw;
                }
                return nw;
            }
            // else: no FFS-cell match — try the direct +0x67A cell below.
            if (avail >= ROM6_ID_FAID_33X0_ADDEND + 1 &&
                avail >= ROM6_ID_FAID_67A_CELL + 2 &&
                blk_base[ROM6_ID_FAID_33X0_ADDEND] != 0x00u &&
                blk_base[ROM6_ID_FAID_33X0_ADDEND] != 0xFFu &&
                blk_base[ROM6_ID_FAID_67A_CTX] == 0x00u &&
                blk_base[ROM6_ID_FAID_67A_CTX + 1] == 0x00u &&
                (blk_base[ROM6_ID_FAID_67A_CELL] |
                 blk_base[ROM6_ID_FAID_67A_CELL + 1]) != 0x00u &&
                (blk_base[ROM6_ID_FAID_67A_CELL] &
                 blk_base[ROM6_ID_FAID_67A_CELL + 1]) != 0xFFu) {
                cell = blk_base + ROM6_ID_FAID_67A_CELL;
                addend = blk_base[ROM6_ID_FAID_33X0_ADDEND];
                rule = "CELL67A";
            }
            // else: no FFS/direct match — try the virgin fixed-offset slot.
            // All three must hold: the family anchor record, its tail with
            // the 0x11 addend, and a FULLY ERASED 8B body. A populated body
            // has no validated meaning (the runtime template is RAM-built),
            // so only the virgin precondition writes — never an overwrite.
            if (!cell &&
                avail >= ROM6_ID_FAID_9DA_CELL + 2 &&
                avail >= ROM6_ID_FAID_9DA_ANCHOR_TAIL + 4 &&
                !memcmp(blk_base + ROM6_ID_FAID_9DA_ANCHOR,
                        faid_9da_anchor, sizeof faid_9da_anchor) &&
                !memcmp(blk_base + ROM6_ID_FAID_9DA_ANCHOR_TAIL,
                        faid_9da_anchor_tail,
                        sizeof faid_9da_anchor_tail) &&
                blk_base[ROM6_ID_FAID_9DA_BODY] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 1] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 2] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 3] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 4] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 5] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 6] == 0xFFu &&
                blk_base[ROM6_ID_FAID_9DA_BODY + 7] == 0xFFu) {
                cell = blk_base + ROM6_ID_FAID_9DA_CELL;
                addend = ROM6_ID_FAID_DEFAULT_ADDEND;
                rule = "NSM9DA";
            }
            // else: no match — falls to the no-rule message below
        }
    }
    if (!cell) {
        say(cfg, "[identity] FAID: no validated source rule fires — "
                 "expected left as is\n");
        return 0;
    }
    if (addend == 0x00u || addend == 0xFFu) {
        say(cfg, "[identity] FAID: addend slot erased (%s) — "
                 "expected left as is\n", rule);
        return 0;
    }
    computed = (bsum + addend) & 0xFFFFu;
    stored = ((uint32_t)cell[0] << 8) | cell[1];
    if (stored == computed) {
        say(cfg, "[identity] FAID already complete (%s): "
                 "stored == computed 0x%04X, untouched\n", rule, computed);
        return 0;
    }
    cell[0] = (uint8_t)(computed >> 8);
    cell[1] = (uint8_t)computed;
    say(cfg, "[identity] FAID complete (%s): stored 0x%04X -> 0x%04X "
             "(block sum 0x%04X + addend 0x%02X)\n",
        rule, stored, computed, bsum, addend);
    return 1;
}

// Checksum-directory refresh (bake branch only): the 4 MB NSM-5/NSM-4
// calibration store (5210/8855) keeps an 8-byte (record, offset, BE32)
// checksum directory; record 0x10B's entry `10 b0 01 1c` covers the PMM
// payload window the bake just rewrote, and the firmware's boot gate
// (5210 0x2B6210, 8855 0x2B3628: 16-bit additive sum over payload
// [0..283] vs the directory value) compares the LIVE mirror — baked
// identity bytes against the virgin-installed 0x187D — and posts CONTACT
// SERVICE on mismatch (WATCH-proven 5210 computed 0xFBAE vs stored 0x187D,
// 8855 computed 0xFCF4 vs stored 0x187D; POKE-proven on both that the
// directory value completed to the computed sum advances CS to the
// unbaked SIM-not-valid screen). The live mirror is byte-identical to the
// post-bake image over the summed range (the boot's seccode defaulting
// only heals virgin slots, and the bake always installs 12345), so the
// directory value is simply the image sum over [0..283]. No reseal
// interaction: the entry sits ~33 KB past the security checksum range.
// Fires only on the validated header with a BE32-shaped value; the value
// itself is always recomputed, never assumed.
#define ROM6_ID_CKDIR_SUM_LEN 284u
#define ROM6_ID_CKDIR_SCAN_CAP 0x40000u
static const uint8_t ckdir_hdr[4] = { 0x10,0xB0,0x01,0x1C };

int rom6_identity_ckdir_refresh(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                size_t avail) {
    uint32_t sum = 0, stored, computed;
    size_t i, cap;
    uint8_t* cell = NULL;
    if (!blk_base || avail < ROM6_ID_CKDIR_SUM_LEN) return 0;
    cap = avail < ROM6_ID_CKDIR_SCAN_CAP ? avail : ROM6_ID_CKDIR_SCAN_CAP;
    for (i = 0; i + 8 <= cap; ++i) {
        if (!memcmp(blk_base + i, ckdir_hdr, sizeof ckdir_hdr)) {
            cell = blk_base + i + 4;
            break;
        }
    }
    if (!cell) {
        say(cfg, "[identity] CKDIR: no record-0x10B directory entry — "
                 "checksum left as is\n");
        return 0;
    }
    if (cell[0] != 0x00u || cell[1] != 0x00u) {
        say(cfg, "[identity] CKDIR: directory value not BE32-shaped — "
                 "checksum left as is\n");
        return 0;
    }
    for (i = 0; i < ROM6_ID_CKDIR_SUM_LEN; ++i) sum += blk_base[i];
    computed = sum & 0xFFFFu;
    stored = ((uint32_t)cell[2] << 8) | (uint32_t)cell[3];
    if (stored == computed) {
        say(cfg, "[identity] CKDIR already complete: "
                 "stored == computed 0x%04X, untouched\n", computed);
        return 0;
    }
    cell[2] = (uint8_t)(computed >> 8);
    cell[3] = (uint8_t)computed;
    say(cfg, "[identity] CKDIR complete: stored 0x%04X -> 0x%04X "
             "(payload [0..283] sum 0x%04X)\n",
        stored, computed, computed);
    return 1;
}

// In-store simlock pair slots: past the 0x38 identity block, logical
// [0x38, 0x110) holds 24-byte lock-pair records (stride 24, up to 9 slots;
// the security-code slot at 0x110 bounds the range). The firmware uploads one
// of these AFTER the primary pair (MDI m2d op=70/sub=16, MDI-verified on 8210
// vs 3310), and the DSP decode of that upload is what the record store keeps —
// so a bake/unlock that refreshes only the primary leaves a stale donor pair
// on the wire and the SIM gate rejects. Verified populated-and-identical on
// 8210 v5.31, FuBu 3310 v6.39 (stale donor bytes) and My 3310 v5.79 (mirrors
// the primary pair). Erased slots (all-00/all-FF) are left alone by the
// stale refresh; a fully-erased (virgin) range is instead provisioned whole
// by the bake (5210 MDI-proven: the second upload rides 24 x 0xFF and the
// EVAL walks that copy).
#define ROM6_ID_PAIRSLOTS_OFF 0x38u
#define ROM6_ID_PAIRSLOTS_END 0x110u
#define ROM6_ID_PAIR_LEN 24u

// FFS pair-file entry: 4B header [60 ii 00 oo] + 24B pair, with ii/oo
// stepping +0x18 per entry. Two strides observed: 28 (header + pair
// exactly) and 36 (header + pair + an 8B per-entry trailer the refresh
// never touches — FuBu8850 v5.31 keeps 20 stale pair entries in two
// stride-36 files that a stride-28-only walk misses). A run of >=2
// consecutive stepping entries at ONE stride
// confirms the file (single headers occur by chance; stepped runs do not).
#define ROM6_ID_FFSREC_LEN 28u
#define ROM6_ID_FFSREC_LEN36 36u
#define ROM6_ID_FFSREC_MINRUN 2

static int ffs_header_at(const uint8_t* p, size_t avail) {
    return avail >= 4 && p[0] == 0x60 && p[2] == 0x00;
}

static int ffs_steps(const uint8_t* part, size_t a, size_t b) {
    return (uint8_t)(part[a + 1] + 0x18u) == part[b + 1] &&
           (uint8_t)(part[a + 3] + 0x18u) == part[b + 3];
}

static int slot_erased(const uint8_t* s) {
    int all00 = 1, allff = 1;
    for (int i = 0; i < (int)ROM6_ID_PAIR_LEN; ++i) {
        if (s[i] != 0x00) all00 = 0;
        if (s[i] != 0xFF) allff = 0;
    }
    return all00 || allff;
}

int rom6_identity_ffs_refresh(uint8_t* part, size_t part_len, uint8_t algo,
                              const uint8_t key[4],
                              Rom6IdentityEmit emit, void* emit_ctx) {
    uint8_t p1[12], p2[12];
    size_t i, n = 0;
    (void)emit; (void)emit_ctx;
    if (!part || !key || !valid_algo(algo) || part_len < ROM6_ID_FFSREC_LEN * 2)
        return 0;
    if (!calcul_encode(ROM6_ID_LOCK1_DEF, algo, CALCUL_MODE_SIMLOCK, key, p1))
        return 0;
    if (!calcul_encode(ROM6_ID_LOCK2_DEF, algo, CALCUL_MODE_SIMLOCK, key, p2))
        return 0;
    i = 0;
    while (i + ROM6_ID_FFSREC_LEN * 2 <= part_len) {
        size_t j, st = 0;
        // Confirm a run: this header plus the next one stepping +0x18, at
        // stride 28 or 36 (stride-28 tried first; a 36-run never aliases a
        // 28-run since stepping must hold at the tried stride).
        if (ffs_header_at(part + i, part_len - i)) {
            if (ffs_header_at(part + i + ROM6_ID_FFSREC_LEN,
                              part_len - i - ROM6_ID_FFSREC_LEN) &&
                ffs_steps(part, i, i + ROM6_ID_FFSREC_LEN))
                st = ROM6_ID_FFSREC_LEN;
            else if (i + ROM6_ID_FFSREC_LEN36 + 4 <= part_len &&
                     ffs_header_at(part + i + ROM6_ID_FFSREC_LEN36,
                                   part_len - i - ROM6_ID_FFSREC_LEN36) &&
                     ffs_steps(part, i, i + ROM6_ID_FFSREC_LEN36))
                st = ROM6_ID_FFSREC_LEN36;
        }
        if (!st) {
            ++i;
            continue;
        }
        // Confirmed: walk while headers + stepping hold at this stride,
        // refreshing stale non-erased 24B payloads (headers, erased slots
        // and stride-36 trailers are never touched).
        for (j = i; j + 4 + ROM6_ID_PAIR_LEN <= part_len; j += st) {
            uint8_t* pay;
            if (!ffs_header_at(part + j, part_len - j)) break;
            if (j > i && !ffs_steps(part, j - st, j)) break;
            pay = part + j + 4;
            if (!slot_erased(pay) &&
                (memcmp(pay, p1, 12) || memcmp(pay + 12, p2, 12))) {
                memcpy(pay, p1, 12);
                memcpy(pay + 12, p2, 12);
                ++n;
            }
        }
        i = j;   // resume past the consumed run
    }
    return (int)n;
}
// First payload of the first confirmed FFS pair-file run in partition
// order (the same header + ii/oo-stepping confirmation ffs_refresh uses,
// stride 28 tried before 36). The firmware uploads the first populated
// pair and tiles it over the live pair area, so this is the pair whose
// replacement moves the record checksum.
static int bcd7_valid(const uint8_t* p) {
    int i;
    for (i = 0; i < 7; ++i)
        if ((p[i] >> 4) > 9 || (p[i] & 0x0F) > 9) return 0;
    return 1;
}

static int ffs_first_payload(const uint8_t* part, size_t part_len,
                             uint8_t out24[24]) {
    size_t i;
    if (!part || !out24 || part_len < ROM6_ID_FFSREC_LEN * 2) return 0;
    for (i = 0; i + ROM6_ID_FFSREC_LEN * 2 <= part_len; ++i) {
        int run = 0;
        if (!ffs_header_at(part + i, part_len - i)) continue;
        if (ffs_header_at(part + i + ROM6_ID_FFSREC_LEN,
                          part_len - i - ROM6_ID_FFSREC_LEN) &&
            ffs_steps(part, i, i + ROM6_ID_FFSREC_LEN))
            run = 1;
        else if (i + ROM6_ID_FFSREC_LEN36 + 4 <= part_len &&
                 ffs_header_at(part + i + ROM6_ID_FFSREC_LEN36,
                               part_len - i - ROM6_ID_FFSREC_LEN36) &&
                 ffs_steps(part, i, i + ROM6_ID_FFSREC_LEN36))
            run = 1;
        if (!run) continue;
        memcpy(out24, part + i + 4, ROM6_ID_PAIR_LEN);
        return 1;
    }
    return 0;
}

// Checksum-directory refresh, second shape (bake branch only): the 2 MB
// NSM-2 FuBu store (FuBu8850 v5.31) keeps 10-byte (tag, record, offset,
// BE32) directory entries `pp pp 10 37 01 1c`; the same boot gate as
// CKDIR (16-bit additive sum over the live 288-byte record vs the
// directory value, FuBu8850 0x285AC8) posts CONTACT SERVICE on mismatch
// (WATCH-proven computed 0xA269 vs stored 0x9D7D). Unlike CKDIR the live
// record is NOT byte-identical to the post-bake image: the firmware
// installs flash defaults over payload [0..19] and tiles the uploaded
// pair over the pair area [0x20..0x10F] (WATCH-measured uniform 24-byte
// tiling on virgin and baked boots alike). The defaults include a BCD
// table the FAID check's block is built from, so the table is synced to
// the baked digits first (which also heals the FAID block source), and
// the entry update carries both deltas: newdir = olddir + NPAIR *
// (sum(new pair) - sum(old pair)) + tabledelta, with tabledelta the
// first validated table's (new BCD - old BCD) sum. With the ROM6 unlocked
// pair oracle, the synthetic contract is 0x9D7D + 10 x 77 - 150 = 0x9FE9.
// The new pair is the bake's own unlocked encoding under (algo, key)
// (byte-identical to the live tile, verified); the old pair is the first
// confirmed FFS-run payload as found (the uploaded slot). Every validated
// entry is updated (they agree with each other); entries with a
// non-BE32-shaped value and images without a confirmed run skip fail-safe.
// Tried after CKDIR (whose exact header never occurs here); the header
// occurs nowhere else in the 17-image library, so no other model is
// touched.
#define ROM6_ID_CKDIR2_NPAIR \
    ((ROM6_ID_PAIRSLOTS_END - ROM6_ID_OFF_LOCK1) / ROM6_ID_PAIR_LEN)
static const uint8_t ckdir2_mid[4] = { 0x10,0x37,0x01,0x1C };

int rom6_identity_ckdir2_refresh(const Rom6IdentityConfig* cfg, uint8_t* blk_base,
                                 size_t avail, uint8_t algo,
                                 const uint8_t key[4], const char* digits14) {
    uint8_t p1[12], p2[12], pold[24], bcd[7];
    uint32_t sq = 0, sp = 0, dummy;
    size_t i, cap, n = 0, seen = 0, ntbl = 0;
    int32_t bcd_delta = 0;
    int have_bcd, k;
    if (!blk_base || !key || !valid_algo(algo)) return 0;
    cap = avail < ROM6_ID_CKDIR_SCAN_CAP ? avail : ROM6_ID_CKDIR_SCAN_CAP;
    if (!ffs_first_payload(blk_base, cap, pold)) {
        say(cfg, "[identity] CKDIR2: no confirmed pair run — "
                 "checksum left as is\n");
        return 0;
    }
    if (!calcul_encode(ROM6_ID_LOCK1_DEF, algo, CALCUL_MODE_SIMLOCK, key, p1))
        return 0;
    if (!calcul_encode(ROM6_ID_LOCK2_DEF, algo, CALCUL_MODE_SIMLOCK, key, p2))
        return 0;
    for (k = 0; k < 12; ++k) {
        sq += p1[k] + p2[k];
        sp += pold[k] + pold[k + 12];
    }
    have_bcd = digits14 && rom6_identity_block_sum(digits14, &dummy);
    if (have_bcd) {
        for (k = 0; k < 7; ++k)
            bcd[k] = (uint8_t)(((uint8_t)(digits14[2 * k] - '0') << 4) |
                               (uint8_t)(digits14[2 * k + 1] - '0'));
        for (i = 8; i + 4 <= cap; ++i) {
            uint8_t* tab;
            uint32_t t_old = 0, t_new = 0;
            int t;
            if (memcmp(blk_base + i, ckdir2_mid, sizeof ckdir2_mid))
                continue;
            tab = blk_base + i - 8;
            if (!bcd7_valid(tab) || tab[7] != 0xFFu)
                continue;
            for (t = 0; t < 7; ++t) {
                t_old += tab[t];
                t_new += bcd[t];
            }
            if (!ntbl)
                bcd_delta = (int32_t)t_new - (int32_t)t_old;
            if (!memcmp(tab, bcd, sizeof bcd))
                continue;
            memcpy(tab, bcd, sizeof bcd);
            say(cfg, "[identity] CKDIR2 table: defaults-table BCD synced "
                     "to baked digits\n");
            ++ntbl;
        }
    } else {
        say(cfg, "[identity] CKDIR2: no usable digits — tables left as is\n");
    }
    for (i = 0; i + 10 <= cap; ++i) {
        uint8_t* cell;
        uint32_t stored, updated;
        if (memcmp(blk_base + i + 2, ckdir2_mid, sizeof ckdir2_mid))
            continue;
        ++seen;
        cell = blk_base + i + 6;
        if (cell[0] != 0x00u || cell[1] != 0x00u) {
            say(cfg, "[identity] CKDIR2: directory value not BE32-shaped — "
                     "entry left as is\n");
            continue;
        }
        stored = ((uint32_t)cell[2] << 8) | (uint32_t)cell[3];
        updated = (uint32_t)(((int32_t)stored +
                   (int32_t)(ROM6_ID_CKDIR2_NPAIR * sq) -
                   (int32_t)(ROM6_ID_CKDIR2_NPAIR * sp) +
                   bcd_delta) & 0xFFFFu);
        if (stored == updated) {
            say(cfg, "[identity] CKDIR2 already complete: "
                     "stored == computed 0x%04X, untouched\n", updated);
            continue;
        }
        cell[2] = (uint8_t)(updated >> 8);
        cell[3] = (uint8_t)updated;
        say(cfg, "[identity] CKDIR2 complete: stored 0x%04X -> 0x%04X (pair delta %d x %d, bcd delta %d)\n",
            stored, updated, (int)ROM6_ID_CKDIR2_NPAIR,
            (int)sq - (int)sp, (int)bcd_delta);
        ++n;
    }
    if (!seen && !ntbl)
        say(cfg, "[identity] CKDIR2: no record-0x1037 directory entry — "
                 "checksum left as is\n");
    return (int)n;
}
