#ifndef DCT3_HOST_FAX_BCS_H
#define DCT3_HOST_FAX_BCS_H

#include <stdbool.h>
#include <stdint.h>

/* Packed in transmission order, first serial bit in the high bit of
 * each octet. The HDLC fields themselves travel low bit first. */
typedef struct FaxBcs {
    uint8_t data[256];
    unsigned length;
} FaxBcs;

typedef struct FaxCommand {
    uint8_t type;
    uint8_t info[32];
    unsigned length;
} FaxCommand;

void fax_bcs_encode(FaxBcs *burst, uint8_t fcf, const uint8_t *info, unsigned length);
bool fax_bcs_decode(const FaxBcs *burst, FaxCommand *out);

#endif
