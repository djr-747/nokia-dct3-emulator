#include "host/fax_bcs.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    /* NME-3 5.13 A, BCS-REC information octets from the DCS burst.
     * Stuffing shifts the FCS and closing flag off the octet boundary. */
    FaxBcs bcs = {
        .data = {0x7e, 0xfb, 0xe2, 0x30, 0x40, 0x18, 0x03, 0xae, 0xcc, 0x5f, 0x9f},
        .length = 11,
    };
    FaxCommand out;
    assert(fax_bcs_decode(&bcs, &out));
    assert(out.type == 0x83 && out.length == 3);
    assert(!memcmp(out.info, (uint8_t[]){0, 6, 0x70}, 3));
    bcs.data[6] ^= 1;
    assert(!fax_bcs_decode(&bcs, &out));
    bcs.data[6] ^= 1;
    bcs.length = 10;
    assert(!fax_bcs_decode(&bcs, &out));
    uint8_t ones[32];
    memset(ones, 0xff, sizeof ones);
    fax_bcs_encode(&bcs, 0x80, ones, sizeof ones);
    assert(fax_bcs_decode(&bcs, &out));
    assert(out.type == 0x80 && out.length == sizeof ones && !memcmp(out.info, ones, sizeof ones));
    fax_bcs_encode(&bcs, 0x80, ones, sizeof ones + 1);
    assert(!bcs.length && !fax_bcs_decode(&bcs, &out));
    fax_bcs_encode(&bcs, 0x8c, NULL, 0);
    assert(fax_bcs_decode(&bcs, &out));
    assert(out.type == 0x8c && !out.length);
    puts("Fax binary signalling, stuffing, bounds and frame checks passed");
    return 0;
}
