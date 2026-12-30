#ifndef DCT3_ROM6_IDENTITY_INTERNAL_H
#define DCT3_ROM6_IDENTITY_INTERNAL_H

#include "services/rom6_identity.h"

#include <stdarg.h>
#include <stdio.h>

#define ROM6_ID_PAIRSLOTS_OFF 0x38u
#define ROM6_ID_PAIRSLOTS_END 0x110u
#define ROM6_ID_PAIR_LEN 24u

// A mixed slot is occupied, even when every byte is either 00 or FF.
static inline int slot_erased(const uint8_t* s) {
    int all00 = 1, allff = 1;
    for (int i = 0; i < (int)ROM6_ID_PAIR_LEN; ++i) {
        if (s[i] != 0x00) all00 = 0;
        if (s[i] != 0xFF) allff = 0;
    }
    return all00 || allff;
}

// One bounded status line per callback. The sink is optional.
static inline void say(const Rom6IdentityConfig* cfg, const char* fmt, ...) {
    if (!cfg || !cfg->emit) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    cfg->emit(cfg->emit_ctx, buf);
}

#endif
