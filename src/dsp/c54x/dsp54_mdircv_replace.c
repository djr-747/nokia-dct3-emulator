/* Optional receive-side MDI substitution for diagnostic builds. */
#include "dsp54_mdi_diag.h"

#if C54X_DIAGNOSTIC_BUILD
#include <stdlib.h>
#include <string.h>

/* MDIREPLACE — default-off diagnostic d2m response substitution (DEBT-DIAG-001).
 * Causality probe: shows whether DSP response BYTES (as opposed to DSP timing or
 * MCU/EEPROM state) steer an MCU-side flow. When unset this poll is untouched.
 * When set, newly arrived d2m records matching a rule are patched in DSP API RAM
 * before the shared tracer logs them, so MDILOG shows exactly the bytes
 * the firmware will consume.
 *
 * Format: MDIREPLACE=<op>[/<sub>]:<off>:<hex>[;<op>[/<sub>]:<off>:<hex>...]
 *   op   d2m op byte, hex            (e.g. 74)
 *   sub  optional required payload[0], hex (e.g. /35 matches the 0x3532 report)
 *   off  payload byte offset, decimal (payload excludes the {len,op} word0)
 *   hex  replacement bytes, hex, even length
 * Example: MDIREPLACE=74/35:2:0100 — every 0x3532 report's status word -> 01 00
 * (the HLE-minted value; the recovered ROM4 image hardwires 00 00).
 * Fail-closed: malformed rules are skipped; a rule whose span exceeds the
 * record length is skipped. Co-sim d2m only; at most 8 rules, 64 bytes each. */
#define MDIREPLACE_MAX_RULES 8u
#define MDIREPLACE_MAX_BYTES 64u
typedef struct {
    uint8_t op;
    uint8_t sub;
    int has_sub;
    unsigned off;
    uint8_t bytes[MDIREPLACE_MAX_BYTES];
    unsigned nbytes;
} MdiReplaceRule;
static int mdireplace_parsed = 0;
static unsigned mdireplace_nrules = 0;
static MdiReplaceRule mdireplace_rules[MDIREPLACE_MAX_RULES];
static uint16_t mdireplace_last_tail = 0;
static int mdireplace_primed = 0;

static int mdireplace_hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Parse one "op[/sub]:off:hex" rule; returns 1 on success. Strict: any
 * malformed field rejects the whole rule (skipped, never half-applied). */
static int mdireplace_parse_rule(const char *s, const char *e, MdiReplaceRule *r) {
    const char *p = s;
    unsigned v = 0;
    int d;
    if (p >= e) return 0;
    d = mdireplace_hexval(*p++);                       /* op hi */
    if (d < 0) return 0;
    v = (unsigned)d;
    if (p < e && *p != '/' && *p != ':') {             /* op lo (optional) */
        d = mdireplace_hexval(*p++);
        if (d < 0) return 0;
        v = v * 16u + (unsigned)d;
    }
    if (v > 0xFFu) return 0;
    r->op = (uint8_t)v;
    r->has_sub = 0;
    if (p < e && *p == '/') {                          /* /sub */
        ++p;
        d = (p < e) ? mdireplace_hexval(*p++) : -1;
        if (d < 0) return 0;
        v = (unsigned)d;
        if (p < e && *p != ':') {
            d = mdireplace_hexval(*p++);
            if (d < 0) return 0;
            v = v * 16u + (unsigned)d;
        }
        if (v > 0xFFu) return 0;
        r->sub = (uint8_t)v;
        r->has_sub = 1;
    }
    if (p >= e || *p++ != ':') return 0;
    v = 0;                                             /* off, decimal */
    if (p >= e || *p < '0' || *p > '9') return 0;
    while (p < e && *p >= '0' && *p <= '9') { v = v * 10u + (unsigned)(*p++ - '0'); if (v > 512u) return 0; }
    r->off = v;
    if (p >= e || *p++ != ':') return 0;
    r->nbytes = 0;                                     /* hex payload */
    while (p < e) {
        int hi, lo;
        if (r->nbytes >= MDIREPLACE_MAX_BYTES) return 0;
        hi = mdireplace_hexval(*p++);
        if (p >= e) return 0;                          /* odd length */
        lo = mdireplace_hexval(*p++);
        if (hi < 0 || lo < 0) return 0;
        r->bytes[r->nbytes++] = (uint8_t)(hi * 16 + lo);
    }
    return r->nbytes > 0;
}

static void mdireplace_parse_all(void) {
    const char *env = getenv("MDIREPLACE");
    const char *p, *e;
    mdireplace_parsed = 1;
    mdireplace_nrules = 0;
    if (!env || !*env) return;
    p = env;
    while (*p && mdireplace_nrules < MDIREPLACE_MAX_RULES) {
        e = p;
        while (*e && *e != ';') ++e;
        if (mdireplace_parse_rule(p, e, &mdireplace_rules[mdireplace_nrules]))
            ++mdireplace_nrules;
        p = (*e) ? e + 1 : e;
    }
}

int dsp54_mdircv_replace_enabled(void)
{
    if (!mdireplace_parsed) mdireplace_parse_all();
    return mdireplace_nrules != 0u;
}

/* Patch newly arrived d2m records per the parsed rules. Walk mirrors the
 * shared tracer's absolute-domain ring walk (see dump_range in mdi_trace.c):
 * word0 is {len,op}, payload follows, records are word-aligned. Patched via
 * HPI word writes (read-modify-write for odd spans). Narrow-port form: the
 * caller projects the two ring bounds so this TU gains no owner reference. */
static void mdireplace_patch_new(Dsp54 *dsp, uint32_t base, uint32_t ring_bytes,
                                 uint16_t from, uint16_t to) {
    uint32_t ring_words, first_word, span;
    uint16_t w;
    unsigned guard;
    if (!mdireplace_nrules || !dsp || !base || !ring_bytes) return;
    ring_words = ring_bytes / 2u;
    if (!ring_words) return;
    /* Torn-cursor guard: the snapshot races the DSP producer. A window
     * larger than half the ring cannot be one poll's worth of records —
     * resync instead of walking garbage (a garbage walk once rewrote an
     * MSID reply's payload via a coincidental sub match). */
    span = ((uint32_t)to + ring_words - (uint32_t)from) % ring_words;
    if (span == 0 || span > ring_words / 2u) return;
    first_word = (uint16_t)((base & 0x0FFFu) / 2u);
    w = from;
    for (guard = 0; guard < ring_words && w != to; ++guard) {
        uint32_t rel = ((uint32_t)w + ring_words - (uint32_t)first_word) % ring_words;
        uint32_t off = rel * 2u;
        uint16_t header = dsp54_hpi_read(dsp, base + off);
        uint8_t len = (uint8_t)(header >> 8);
        uint8_t op = (uint8_t)header;
        uint32_t step, avail;
        unsigned i;
        if (!op && !len) { w = (uint16_t)((w + 1u) % ring_words); continue; }
        /* Sanity: a zero length or a record running past the observed tail
         * is a torn read (DSP mid-write) or garbage — stop and retry next
         * poll rather than matching bytes at a wrong alignment. */
        step = 1u + ((uint32_t)len + 1u) / 2u;
        if (!len || len > ring_bytes) break;
        avail = ((uint32_t)to + ring_words - (uint32_t)w) % ring_words;
        if (avail < step || step < 1u) break;
        for (i = 0; i < mdireplace_nrules; ++i) {
            const MdiReplaceRule *r = &mdireplace_rules[i];
            unsigned k;
            if (op != r->op) continue;
            if (r->off + r->nbytes > len) continue;         /* span check: fail-closed */
            if (r->has_sub) {
                uint8_t sub = (uint8_t)(dsp54_hpi_read(
                    dsp, base + ((off + 2u) % ring_bytes)) >> 8);
                if (sub != r->sub) continue;
            }
            for (k = 0; k < r->nbytes; ++k) {
                uint32_t addr = base + ((off + 2u + r->off + k) % ring_bytes);
                uint32_t wa = addr & ~1u;
                uint16_t cur = dsp54_hpi_read(dsp, wa);
                if (addr & 1u) cur = (uint16_t)((cur & 0xFF00u) | r->bytes[k]);
                else cur = (uint16_t)(((uint16_t)r->bytes[k] << 8) | (cur & 0x00FFu));
                dsp54_hpi_write(dsp, wa, cur);
            }
        }
        w = (uint16_t)(first_word + (((uint32_t)w - first_word + step) % ring_words));
    }
}

void dsp54_mdircv_replace(Dsp54 *dsp, uint32_t base, uint32_t end, uint16_t tail)
{
    if (!dsp54_mdircv_replace_enabled() || end <= base) return;
    if (mdireplace_primed && tail != mdireplace_last_tail)
        mdireplace_patch_new(dsp, base, end - base, mdireplace_last_tail, tail);
    mdireplace_last_tail = tail;
    mdireplace_primed = 1;
}
#endif
