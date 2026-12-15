/* Host-side parser and replay seam for captured MDISND records. */
#include "dsp54_mdi_diag.h"

#if C54X_DIAGNOSTIC_BUILD
#include "dsp/host/dsp54_reset_trace.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#define MDISND_INJECT_MAX_PAYLOAD 160u
#define MDISND_INJECT_MAX_WORDS ((MDISND_INJECT_MAX_PAYLOAD + 1u) / 2u)
#define MDISND_INJECT_MAXREC 32u
#define MDISND_INJECT_REC_TEXT_MAX 512u

static int mdisnd_inject_uint(const char *begin, const char *end, int base,
                              unsigned long long max,
                              unsigned long long *out)
{
    char *parsed;
    unsigned long long value;

    if (!begin || !end || begin >= end || !out ||
        !(base == 16 ? isxdigit((unsigned char)*begin) :
                       isdigit((unsigned char)*begin)))
        return -1;
    errno = 0;
    value = strtoull(begin, &parsed, base);
    if (parsed != end || errno == ERANGE || value > max)
        return -1;
    *out = value;
    return 0;
}

static int mdisnd_inject_parse(const char *spec, unsigned long long *step,
                               unsigned *op, unsigned *len,
                               unsigned char *pay)
{
    const char *c1, *c2, *c3, *hex;
    unsigned long long st, o64, l64;
    unsigned o, l, i;
    if (!spec || !step || !op || !len || !pay)
        return -1;
    c1 = strchr(spec, ':');
    c2 = c1 ? strchr(c1 + 1, ':') : NULL;
    c3 = c2 ? strchr(c2 + 1, ':') : NULL;
    if (!c1 || !c2 || !c3 || strchr(c3 + 1, ':'))
        return -1;
    if (mdisnd_inject_uint(spec, c1, 0, ULLONG_MAX, &st) != 0)
        return -1;
    if (mdisnd_inject_uint(c1 + 1, c2, 16, 0xFFu, &o64) != 0)
        return -1;
    if (mdisnd_inject_uint(c2 + 1, c3, 10,
                           MDISND_INJECT_MAX_PAYLOAD, &l64) != 0)
        return -1;
    o = (unsigned)o64;
    l = (unsigned)l64;
    if (l == 0u)
        return -1;
    hex = c3 + 1;
    for (i = 0; i < 2u * l; i++)
        if (!isxdigit((unsigned char)hex[i]))
            return -1;
    if (hex[2u * l] != '\0')
        return -1;
    for (i = 0; i < l; i++) {
        unsigned hi = (unsigned)(hex[2u * i] <= '9' ? hex[2u * i] - '0' :
            (hex[2u * i] | 0x20) - 'a' + 10);
        unsigned lo = (unsigned)(hex[2u * i + 1u] <= '9' ? hex[2u * i + 1u] - '0' :
            (hex[2u * i + 1u] | 0x20) - 'a' + 10);
        pay[i] = (unsigned char)((hi << 4) | lo);
    }
    *step = st;
    *op = o;
    *len = l;
    return 0;
}

static unsigned mdisnd_inject_pack(const unsigned char *pay, unsigned len,
                                   uint16_t *words)
{
    unsigned nw = (len + 1u) / 2u, i;
    if (!pay || !words || len > MDISND_INJECT_MAX_PAYLOAD)
        return 0;
    for (i = 0; i < nw; i++) {
        unsigned hi = pay[2u * i];
        unsigned lo = (2u * i + 1u < len) ? pay[2u * i + 1u] : 0u;
        words[i] = (uint16_t)((hi << 8) | lo);
    }
    return nw;
}

static uint16_t mdisnd_inject_new_tail(uint16_t old_tail, unsigned len,
                                       unsigned ring_words)
{
    if (!ring_words || len > MDISND_INJECT_MAX_PAYLOAD)
        return old_tail;
    return (uint16_t)(((unsigned)old_tail % ring_words + 1u +
                       (len + 1u) / 2u) % ring_words);
}

typedef struct {
    unsigned long long step;
    unsigned op, len;
    unsigned char pay[MDISND_INJECT_MAX_PAYLOAD];
    int fired;
    int rejected;
} MdisndInjectRec;

static int g_mdisnd_inject_busy;
static int g_mdisnd_native_pending;

static unsigned mdisnd_inject_ring_words(const DspHostServices *svc)
{
    uint32_t q, tail;
    if (!svc)
        return 0;
    q = svc->fw.mdisnd_q;
    tail = svc->fw.mdisnd_tail;
    if (!q || !tail || tail <= q || ((tail - q) & 1u))
        return 0;
    return (unsigned)((tail - q) / 2u);
}

static int mdisnd_inject_channel_write(const DspHostServices *svc,
                                       uint32_t addr, int size)
{
    uint32_t q, tail, end, width;
    if (!svc)
        return 1;
    q = svc->fw.mdisnd_q;
    tail = svc->fw.mdisnd_tail;
    if (!q || !tail || tail <= q || tail > UINT32_MAX - 4u)
        return 1;
    width = size >= 4 ? 4u : size >= 2 ? 2u : 1u;
    end = addr > UINT32_MAX - width ? UINT32_MAX : addr + width;
    return addr < tail + 4u && end > q;
}

static unsigned mdisnd_inject_parse_multi(const char *spec,
                                          MdisndInjectRec *recs, unsigned nmax)
{
    unsigned n = 0;
    const char *p = spec;
    unsigned long long last_step = 0;
    int have_last_step = 0;
    if (!spec || !recs || !nmax || nmax > MDISND_INJECT_MAXREC)
        return 0;
    while (p && *p && n < nmax) {
        const char *sep = strchr(p, ';');
        size_t rlen = sep ? (size_t)(sep - p) : strlen(p);
        char rec[MDISND_INJECT_REC_TEXT_MAX];
        if (rlen == 0u || rlen >= sizeof rec)
            return 0;
        memcpy(rec, p, rlen);
        rec[rlen] = '\0';
        if (mdisnd_inject_parse(rec, &recs[n].step, &recs[n].op,
                                &recs[n].len, recs[n].pay) != 0)
            return 0;
        if (have_last_step && recs[n].step < last_step)
            return 0;
        last_step = recs[n].step;
        have_last_step = 1;
        recs[n].fired = 0;
        recs[n].rejected = 0;
        n++;
        if (sep && !sep[1])
            return 0;
        p = sep ? sep + 1 : NULL;
    }
    if (p && *p)
        return 0;
    return n;
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_mdisnd_inject_parse(const char *spec,
                                           unsigned long long *step,
                                           unsigned *op, unsigned *len,
                                           unsigned char *pay)
{
    return mdisnd_inject_parse(spec, step, op, len, pay);
}

unsigned mad2_dsp_c54x_test_mdisnd_inject_parse_multi(const char *spec,
                                                     unsigned long long *steps,
                                                     unsigned *ops,
                                                     unsigned *lens,
                                                     unsigned char *pays,
                                                     unsigned nmax)
{
    MdisndInjectRec recs[MDISND_INJECT_MAXREC];
    unsigned n, i, cap = nmax < MDISND_INJECT_MAXREC ? nmax : MDISND_INJECT_MAXREC;
    if (!steps || !ops || !lens || !pays)
        return 0;
    n = mdisnd_inject_parse_multi(spec, recs, cap);
    for (i = 0; i < n; i++) {
        steps[i] = recs[i].step;
        ops[i] = recs[i].op;
        lens[i] = recs[i].len;
        memcpy(pays + MDISND_INJECT_MAX_PAYLOAD * i, recs[i].pay,
               recs[i].len);
    }
    return n;
}

unsigned mad2_dsp_c54x_test_mdisnd_inject_pack(const unsigned char *pay,
                                              unsigned len, uint16_t *words)
{
    return mdisnd_inject_pack(pay, len, words);
}

uint16_t mad2_dsp_c54x_test_mdisnd_inject_new_tail(uint16_t old_tail,
                                                  unsigned len,
                                                  unsigned ring_words)
{
    return mdisnd_inject_new_tail(old_tail, len, ring_words);
}
#endif

void dsp54_mdisnd_inject_native_write(const DspHostServices *svc,
                                      uint32_t addr)
{
    if (!g_mdisnd_inject_busy) {
        if (addr >= svc->fw.mdisnd_q && addr < svc->fw.mdisnd_tail)
            g_mdisnd_native_pending = 1;
        if (addr == svc->fw.mdisnd_tail)
            g_mdisnd_native_pending = 0;
    }
}

void dsp54_mdisnd_inject_hpi_write(
    Dsp54 *dsp, unsigned long long host_cycle, int dsp_run,
    void *ctx, const DspHostServices *svc, uint32_t addr, int size,
    Dsp54MdisndWrite write_cb)
{
    static int ij_init, ij_log;
    static unsigned ij_nrec;
    static MdisndInjectRec ij_recs[MDISND_INJECT_MAXREC];

    if (!ij_init) {
        const char *spec;
        ij_init = 1;
        spec = getenv("DSP54_MDISND_INJECT");
        ij_log = spec && *spec;
        if (ij_log)
            ij_nrec = mdisnd_inject_parse_multi(spec, ij_recs,
                                                MDISND_INJECT_MAXREC);
        if (ij_log && !ij_nrec) {
            Dsp54ResetTraceEvent event = {0};
            event.kind = DSP54_RESET_TRACE_INJECT_INVALID;
            dsp54_reset_trace_emit(&event);
        }
    }
    if (ij_nrec && !g_mdisnd_inject_busy && !g_mdisnd_native_pending &&
        !mdisnd_inject_channel_write(svc, addr, size) && dsp && dsp_run) {
        unsigned ri = 0;
        unsigned ring_words = mdisnd_inject_ring_words(svc);
        uint32_t q = svc->fw.mdisnd_q;
        uint16_t t = 0, head = 0;
        while (ri < ij_nrec && ij_recs[ri].fired)
            ++ri;
        if (ri < ij_nrec && !ij_recs[ri].rejected &&
            host_cycle >= ij_recs[ri].step) {
            unsigned payload_words = (ij_recs[ri].len + 1u) / 2u;
            unsigned record_words = 1u + payload_words;
            t = dsp54_hpi_read(dsp, svc->fw.mdisnd_tail);
            head = dsp54_hpi_read(dsp, svc->fw.mdisnd_tail + 2u);
            if (ring_words < 2u || t >= ring_words || head >= ring_words ||
                record_words >= ring_words) {
                ij_recs[ri].rejected = 1;
                if (ij_log) {
                    Dsp54ResetTraceEvent event = {0};
                    event.kind = DSP54_RESET_TRACE_INJECT_REJECT_FULL;
                    event.record_index = ri;
                    event.tail = t;
                    event.head = head;
                    event.ring_words = ring_words;
                    event.record_words = record_words;
                    dsp54_reset_trace_emit(&event);
                }
            } else if (t == head) {
                uint16_t words[MDISND_INJECT_MAX_WORDS];
                unsigned nw, j;
                uint16_t new_tail;
                nw = mdisnd_inject_pack(ij_recs[ri].pay,
                                        ij_recs[ri].len, words);
                if (!nw || nw != payload_words) {
                    ij_recs[ri].rejected = 1;
                    if (ij_log) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_INJECT_REJECT_PAYLOAD;
                        event.record_index = ri;
                        event.payload_length = ij_recs[ri].len;
                        dsp54_reset_trace_emit(&event);
                    }
                } else {
                    g_mdisnd_inject_busy = 1;
                    ij_recs[ri].fired = 1;
                    dsp54_hpi_write(dsp, q + 2u * (uint32_t)t,
                        (uint16_t)(((ij_recs[ri].len & 0xFFu) << 8) |
                                   (ij_recs[ri].op & 0xFFu)));
                    for (j = 0; j < nw; j++)
                        dsp54_hpi_write(dsp,
                            q + 2u * (uint32_t)((t + 1u + j) % ring_words),
                            words[j]);
                    new_tail = mdisnd_inject_new_tail(
                        t, ij_recs[ri].len, ring_words);
                    if (ij_log) {
                        Dsp54ResetTraceEvent event = {0};
                        event.kind = DSP54_RESET_TRACE_INJECT_ORIGIN;
                        event.record_index = ri;
                        event.op = ij_recs[ri].op;
                        event.payload_length = ij_recs[ri].len;
                        event.tail = t;
                        event.new_tail = new_tail;
                        event.ring_words = ring_words;
                        event.host_cycle = host_cycle;
                        dsp54_reset_trace_emit(&event);
                    }
                    write_cb(ctx, svc, svc->fw.mdisnd_tail, 2,
                             (uint32_t)new_tail);
                    g_mdisnd_inject_busy = 0;
                }
            }
        }
    }
}
#endif
