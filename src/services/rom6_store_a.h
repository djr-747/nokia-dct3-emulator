#ifndef DCT3_ROM6_STORE_A_H
#define DCT3_ROM6_STORE_A_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Private Store A reader for pre-boot services. A field is its flat value
// followed by every valid overlapping delta, in the order the phone wrote it.
enum { STORE_A_HEADER = 0x26, STORE_A_ALIGN = 0x800, STORE_A_MAX = 0x10000 };
typedef struct {
    uint8_t *flat, *next;
    size_t remaining;
    int bad_checksum, bad_window;
    unsigned window_writes;
} Rom6StoreA;

static inline uint16_t store_a_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

static inline uint8_t store_a_check(size_t off, const uint8_t *p, size_t len) {
    unsigned sum = (unsigned)(off >> 8) + (unsigned)(off & 255);
    for (size_t i = 0; i < len; ++i) sum += p[i];
    return (uint8_t)sum;
}

// frame points at the selected live block. Limit the walk by the partition,
// the next physical block and the NOR sector size. shadow marks each byte
// whose effective value comes from the journal, even if it equals the flat byte.
// A flat-only mirror (NSM-5 OrigIMEI) does not interpret the record journal.
static inline int store_a_window(Rom6StoreA *s, uint8_t *frame, size_t available,
                                  size_t off, size_t len, uint8_t *view, uint8_t *shadow,
                                  int replay) {
    size_t end = available < STORE_A_MAX ? available : STORE_A_MAX;
    if (end < STORE_A_HEADER || store_a_u16(frame) != 0xf0f0 ||
        store_a_u16(frame+2) != 0xfff8 || store_a_u16(frame+4) != 1 ||
        memcmp(frame+6, "EEPROM", 6)) return 0;
    for (size_t p = STORE_A_ALIGN; p+3 <= end; p += STORE_A_ALIGN) {
        if (store_a_u16(frame+p) == 0xf0f0 && frame[p+2] == 0xff) {
            end = p;
            break;
        }
    }
    size_t size = store_a_u16(frame+0x22);
    if (size > end-STORE_A_HEADER || off > size || len > size-off) return 0;
    s->flat = frame + STORE_A_HEADER;
    s->bad_checksum = 0;
    s->bad_window = 0;
    s->window_writes = 0;
    memcpy(view, s->flat+off, len);
    if (shadow) memset(shadow, 0, len);
    size_t p = STORE_A_HEADER+size;
    if (!replay) end = p; // read-only flat view, no append capacity
    while (p < end && frame[p] != 0xff) {
        size_t hdr = frame[p] ? 4 : 6;
        if (hdr > end-p) return 0;
        size_t n = hdr == 6 ? store_a_u16(frame+p+2) : frame[p] >> 2;
        size_t start = store_a_u16(frame+p+hdr-2);
        if (!n || n > end-p-hdr || start > size || n > size-start) return 0;
        const uint8_t *data = frame+p+hdr;
        size_t lo = start > off ? start : off;
        size_t hi = start+n < off+len ? start+n : off+len;
        if (frame[p+1] == store_a_check(start, data, n)) {
            if (lo < hi) {
                ++s->window_writes;
                memcpy(view+(lo-off), data+(lo-start), hi-lo);
                if (shadow) memset(shadow+(lo-off), 1, hi-lo);
            }
        } else {
            s->bad_checksum = 1;
            if (lo < hi) s->bad_window = 1;
        }
        p += hdr+n;
        p += p & 1u;
    }
    if (p > end) return 0;
    s->next = frame+p;
    s->remaining = end-p;
    return 1;
}

static inline int store_a_has_space(const Rom6StoreA *s, size_t need) {
    if (need > s->remaining) return 0;
    for (size_t i = 0; i < need; ++i) if (s->next[i] != 0xff) return 0;
    return 1;
}

static inline size_t store_a_span(size_t n) {
    return (n > 63 ? 6u : 4u) + n + (n & 1u);
}

// The caller checks the complete batch with store_a_has_space before writing.
static inline void store_a_append(Rom6StoreA *s, size_t off, const uint8_t *data, size_t n) {
    size_t hdr = n > 63 ? 6u : 4u;
    uint8_t *p = s->next;
    p[0] = hdr == 6 ? 0 : (uint8_t)(n << 2);
    p[1] = store_a_check(off, data, n);
    if (hdr == 6) {
        p[2] = (uint8_t)(n >> 8);
        p[3] = (uint8_t)n;
    }
    p[hdr-2] = (uint8_t)(off >> 8);
    p[hdr-1] = (uint8_t)off;
    memcpy(p+hdr, data, n);
    s->next += store_a_span(n);
    s->remaining -= store_a_span(n);
}

#endif
