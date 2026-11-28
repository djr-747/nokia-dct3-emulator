/* Common record and lookup for generated firmware symbol tables. */
#ifndef DCT3_SYMBOL_TABLE_H
#define DCT3_SYMBOL_TABLE_H

#include <stdint.h>

typedef struct {
    uint32_t addr;     /* Flash address with Thumb bit stripped. */
    const char *name;
} Dct3Symbol;

/* Return the largest address <= target, or -1 below the first entry.
 * Tables are sorted by address and contain count entries. */
static inline int dct3_symbols_nearest(const Dct3Symbol *table, int count,
                                       uint32_t target)
{
    int lo = 0, hi = count - 1, best = -1;
    while (lo <= hi) {
        int mid = (lo + hi) >> 1;
        if (table[mid].addr <= target) {
            best = mid;
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return best;
}

#endif /* DCT3_SYMBOL_TABLE_H */
