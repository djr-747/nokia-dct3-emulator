/* Optional music board. The keypad contact index is the link's raw key.
 * Symbols and handset matrix positions are independent of this wiring. */
#ifndef DCT3_MU4_PROFILE_H
#define DCT3_MU4_PROFILE_H

#include <stdint.h>

enum { MU4_KEY_CONTACTS = 56 };

typedef struct Mu4Profile {
    uint32_t mclk_hz, crystal_hz;
    struct { uint8_t column, row_mask; } key[MU4_KEY_CONTACTS + 1];
} Mu4Profile;

#endif
