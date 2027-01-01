#include "host/fax_bcs.h"
#include "host/hdlc.h"

#include <string.h>

static void put(FaxBcs *burst, unsigned bit)
{
    unsigned index = burst->length++;
    burst->data[index / 8u] |= (uint8_t)((bit & 1u) << (7u - index % 8u));
}

void fax_bcs_encode(FaxBcs *burst, uint8_t fcf, const uint8_t *info, unsigned length)
{
    uint8_t frame[3 + sizeof ((FaxCommand *)0)->info + 2] = {0xff, 0x13, fcf};
    *burst = (FaxBcs){0};
    if (length > sizeof frame - 5u)
        return;
    if (length)
        memcpy(frame + 3, info, length);
    uint16_t fcs = hdlc_fcs16(frame, length + 3u);
    frame[3u + length] = (uint8_t)fcs;
    frame[4u + length] = (uint8_t)(fcs >> 8);

    /* T.30 binary coded signalling on V.21, 300 bit/s. One second
     * of flags, then a stuffed final frame, closing flags and mark. */
    memset(burst->data, 0x7e, 38);
    burst->length = 38u * 8u;
    unsigned ones = 0;
    for (unsigned i = 0; i < length + 5u; ++i) {
        for (unsigned j = 0; j < 8u; ++j) {
            unsigned bit = (frame[i] >> j) & 1u;
            put(burst, bit);
            ones = bit ? ones + 1u : 0;
            if (ones == 5u) {
                put(burst, 0);
                ones = 0;
            }
        }
    }
    for (unsigned i = 0; i < 24u; ++i)
        put(burst, 0x7eu >> (i % 8u));
    while (burst->length % 8u)
        put(burst, 1);
    burst->length /= 8u;
}

static unsigned get(const FaxBcs *burst, unsigned n)
{
    return (burst->data[n / 8u] >> (7u - n % 8u)) & 1u;
}

static bool decode_frame(const FaxBcs *burst, unsigned start, unsigned end, FaxCommand *out)
{
    uint8_t frame[3 + sizeof out->info + 2] = {0};
    unsigned ones = 0, count = 0;
    for (unsigned i = start; i < end; ++i) {
        unsigned bit = get(burst, i);
        if (ones == 5u) {
            if (bit)
                return false;
            ones = 0;
            continue;
        }
        if (count >= sizeof frame * 8u)
            return false;
        frame[count / 8u] |= (uint8_t)(bit << (count % 8u));
        ++count;
        ones = bit ? ones + 1u : 0;
    }
    unsigned bytes = count / 8u;
    if (count % 8u || bytes < 5u || frame[0] != 0xff || frame[1] != 0x13 ||
        hdlc_fcs16(frame, bytes) != (uint16_t)~0xf0b8u)
        return false;
    out->type = frame[2];
    out->length = bytes - 5u;
    memcpy(out->info, frame + 3, out->length);
    return true;
}

bool fax_bcs_decode(const FaxBcs *burst, FaxCommand *out)
{
    if (burst->length > sizeof burst->data)
        return false;
    unsigned start = 0;
    uint8_t history = 0;
    for (unsigned i = 0; i < burst->length * 8u; ++i) {
        history = (uint8_t)((history << 1) | get(burst, i));
        if (history == 0x7eu && i >= 7u) {
            /* Skip preamble flags and any optional identification
             * frames. Only the final command can advance the call. */
            if (start && i - 7u > start && decode_frame(burst, start, i - 7u, out))
                return true;
            start = i + 1u;
        }
    }
    return false;
}
