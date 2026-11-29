// GSM MM network-originated encoders (refactor Phase 8.6a).
//
// Pins the MM INFORMATION wire layout against hand-computed NITZ vectors:
// swapped BCD (units high, tens low) per 04.08 10.5.3.9. NULL-safe.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gsm/l3/gsm_mm.h"

static void check_authentication(void)
{
    const uint8_t rand[GSM_MM_RAND_BYTES] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f,
    };
    uint8_t request[GSM_MM_AUTH_REQUEST_BYTES];
    uint8_t response[] = {0x05, 0x14, 0x11, 0x22, 0x33, 0x44};
    uint8_t sres[GSM_MM_SRES_BYTES];

    assert(gsm_mm_build_auth_request(request, 6, rand));
    assert(request[0] == 0x05 && request[1] == 0x12 && request[2] == 6);
    assert(memcmp(request + 3, rand, sizeof rand) == 0);
    assert(!gsm_mm_build_auth_request(request, 7, rand));
    assert(gsm_mm_parse_auth_response(response, sizeof response, sres));
    assert(memcmp(sres, response + 2, sizeof sres) == 0);
    response[1] |= 0x40u;
    assert(gsm_mm_parse_auth_response(response, sizeof response, sres));
    assert(!gsm_mm_parse_auth_response(response, sizeof response - 1, sres));
    response[1] |= 0x80u;
    assert(!gsm_mm_parse_auth_response(response, sizeof response, sres));
    response[1] = 0x19u;
    assert(!gsm_mm_parse_auth_response(response, sizeof response, sres));
}

int main(void) {
    GsmMmNetworkTime t = { 26u, 9u, 4u, 12u, 34u, 56u };
    uint8_t out[GSM_MM_INFORMATION_BYTES];
    static const uint8_t expect[GSM_MM_INFORMATION_BYTES] = {
        0x05u, 0x32u, 0x47u,
        0x62u, 0x90u, 0x40u, 0x21u, 0x43u, 0x65u,
        0x00u
    };

    gsm_mm_build_information(out, &t);
    assert(memcmp(out, expect, sizeof out) == 0);

    /* Single-digit fields pad the tens nibble with zero. */
    t.year2 = 5u;
    t.month = 1u;
    t.day = 2u;
    t.hour = 3u;
    t.min = 4u;
    t.sec = 5u;
    gsm_mm_build_information(out, &t);
    assert(out[3] == 0x50u && out[4] == 0x10u && out[5] == 0x20u);
    assert(out[6] == 0x30u && out[7] == 0x40u && out[8] == 0x50u);

    /* NULL-safe: NULL time encodes zero, NULL out is a no-op. */
    gsm_mm_build_information(out, 0);
    assert(out[3] == 0x00u && out[8] == 0x00u);
    gsm_mm_build_information(0, &t);

    /* SCTS shares the swapped-BCD layout with an explicit timezone. */
    {
        uint8_t scts[GSM_MM_SCTS_BYTES];
        static const uint8_t expect_scts[GSM_MM_SCTS_BYTES] = {
            0x62u, 0x90u, 0x40u, 0x21u, 0x43u, 0x65u, 0x00u
        };
        t.year2 = 26u;
        t.month = 9u;
        t.day = 4u;
        t.hour = 12u;
        t.min = 34u;
        t.sec = 56u;
        gsm_mm_scts_encode(scts, &t, 0x00u);
        assert(memcmp(scts, expect_scts, sizeof scts) == 0);
        gsm_mm_scts_encode(scts, &t, 0x08u);
        assert(scts[6] == 0x08u);
        gsm_mm_scts_encode(scts, 0, 0x00u);
        assert(scts[0] == 0x00u && scts[6] == 0x00u);
        gsm_mm_scts_encode(0, &t, 0x00u);
    }

    check_authentication();
    printf("gsm_mm: OK\n");
    return 0;
}
