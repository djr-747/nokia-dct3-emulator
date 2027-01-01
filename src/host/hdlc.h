#ifndef DCT3_HOST_HDLC_H
#define DCT3_HOST_HDLC_H

#include <stdint.h>

/* HDLC FCS shared by the PPP octet stream and the T.30 binary
 * signalling channel. Send the complemented low byte first. */
static inline uint16_t hdlc_fcs16(const uint8_t *p, unsigned n)
{
    uint16_t f = 0xffffu;
    for (unsigned i = 0; i < n; ++i) {
        f ^= p[i];
        for (unsigned b = 0; b < 8u; ++b)
            f = (uint16_t)((f >> 1) ^ ((f & 1u) ? 0x8408u : 0u));
    }
    return (uint16_t)~f;
}

#endif
