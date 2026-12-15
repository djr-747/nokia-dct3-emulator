#include "services/rom6_audio_provision.h"
#include "services/rom6_store_a.h"

enum { AUDIO301_LEN = 132, AUDIO302_LEN = 8, AUDIO_LEN = 140 };

static uint32_t be32(const uint8_t* p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}
static int erased(const uint8_t* p, size_t len) {
    for (size_t i = 0; i < len; ++i) if (p[i] != 0xff) return 0;
    return 1;
}
// Store-A directory entries are {BE32 id, BE16 logical offset, BE16 length}.
// Require one unique adjacent, correctly-sized audio pair in MCU/PPM space.
static int locate_fields(const uint8_t* image, size_t end, size_t* logical) {
    int found = 0;
    for (size_t i = 0; i + 16 <= end; i += 4) {
        const uint8_t* p = image + i;
        if (be32(p) != 0x301 || store_a_u16(p+6) != AUDIO301_LEN ||
            be32(p+8) != 0x302 || store_a_u16(p+14) != AUDIO302_LEN ||
            (size_t)store_a_u16(p+4) + AUDIO301_LEN != store_a_u16(p+12)) continue;
        if (found) return 0;
        *logical = store_a_u16(p+4);
        found = 1;
    }
    return found;
}

// Choose the unique highest live generation, then replay just the requested
// window. The block reader also bounds appends by the next block.
static int load_window(Rom6StoreA *store, uint8_t *part, size_t size,
                       size_t logical, size_t length, uint8_t *view, uint8_t *delta) {
    uint8_t *active = NULL;
    uint32_t sequence = 0;
    int tied = 0;
    for (size_t i = 0; i + STORE_A_HEADER <= size; i += STORE_A_ALIGN) {
        uint8_t *p = part+i;
        if (store_a_u16(p) != 0xf0f0 || store_a_u16(p+2) != 0xfff8 ||
            store_a_u16(p+4) != 1 || memcmp(p+6, "EEPROM", 6)) continue;
        size_t n = store_a_u16(p+0x22);
        if (!n || n > STORE_A_MAX-STORE_A_HEADER || n > size-i-STORE_A_HEADER) return 0;
        uint32_t seq = be32(p+0x0c);
        if (!active || seq > sequence) {
            active = p;
            sequence = seq;
            tied = 0;
        } else if (seq == sequence) tied = 1;
    }
    return active && !tied && store_a_window(store, active, size-(size_t)(active-part),
                                             logical, length, view, delta, 1);
}

int rom6_audio_provision(uint8_t* image, size_t image_len,
                         size_t eeprom_off, size_t eeprom_len,
                         const EepromAudioDefaults* defaults,
                         void (*emit)(void*, const char*), void* emit_ctx) {
    if (!defaults) return 0;
    size_t logical = 0;
    uint8_t current[AUDIO_LEN], delta[AUDIO_LEN];
    Rom6StoreA store;
    if (erased(defaults->record301, AUDIO301_LEN) ||
        erased(defaults->record302, AUDIO302_LEN)) return -1;
    if (!image || eeprom_off > image_len || eeprom_len > image_len-eeprom_off ||
        !locate_fields(image, eeprom_off, &logical) ||
        !load_window(&store, image+eeprom_off, eeprom_len, logical, AUDIO_LEN, current, delta))
        return -1;
    const size_t lengths[2] = {AUDIO301_LEN, AUDIO302_LEN};
    const int shadow[] = {memchr(delta, 1, AUDIO301_LEN) != NULL,
                          memchr(delta+AUDIO301_LEN, 1, AUDIO302_LEN) != NULL};
    const size_t starts[2] = {0, AUDIO301_LEN};
    const uint8_t* values[2] = {defaults->record301, defaults->record302};
    int needed[2], count = 0;
    size_t append_size = 0;
    for (unsigned i = 0; i < 2; ++i) {
        needed[i] = erased(current+starts[i], lengths[i]);
        if (!needed[i]) continue;
        ++count;
        if (shadow[i]) append_size += store_a_span(lengths[i]);
    }
    if (!count) return 0;
    // Validate every append before any flat write, so a full or damaged store
    // cannot leave only half of a required repair initialized.
    if (!store_a_has_space(&store, append_size)) return -1;
    for (unsigned i = 0; i < 2; ++i) {
        if (!needed[i]) continue;
        if (!shadow[i]) {
            // No valid journal shadows it: a logically erased record is also
            // flat FF, so writing its defaults only clears NOR bits.
            memcpy(store.flat+logical+starts[i], values[i], lengths[i]);
        } else {
            store_a_append(&store, logical+starts[i], values[i], lengths[i]);
        }
        if (emit) emit(emit_ctx, i == 0 ?
            "[audio-provision] erased store-A 0301 initialized from model defaults\n" :
            "[audio-provision] erased store-A 0302 initialized from model defaults\n");
    }
    return count;
}

enum { PROFILE_COUNT = 6, PROFILE_BYTES = 12, PROFILE_BANK = PROFILE_COUNT * PROFILE_BYTES };

// The factory writer indexes field 0755 with ordinals 0 through 5. Look up
// its offset from the surrounding directory entries. The six MCU defaults
// have consecutive name IDs 11 through 16. Verify the directory (including
// the destination offset) and the source together before touching the save.
static const uint8_t *locate_profiles(const uint8_t *image, size_t end,
                                      uint32_t signature, size_t *logical) {
    const uint8_t *profiles = NULL;
    const uint8_t *directory = NULL;
    for (size_t i = 0; i + 24 <= end; i += 4) {
        const uint8_t *p = image+i;
        if (be32(p) == 0x754 && store_a_u16(p+6) == 304 &&
            be32(p+8) == 0x755 && store_a_u16(p+14) == PROFILE_BYTES &&
            be32(p+16) == 0x756 && store_a_u16(p+22) == 20) {
            if (directory) return NULL;
            directory = p;
        }
        if (end-i < PROFILE_BANK || p[10] != 11) continue;
        size_t j = 0;
        while (j < PROFILE_COUNT && p[j*PROFILE_BYTES+10] == 11+j) ++j;
        if (j != PROFILE_COUNT) continue;
        if (profiles) return NULL;
        profiles = p;
    }
    if (!directory || !profiles) return NULL;
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < 24; ++i) hash = (hash ^ directory[i]) * 16777619u;
    for (size_t i = 0; i < PROFILE_BANK; ++i) hash = (hash ^ profiles[i]) * 16777619u;
    if (hash != signature) return NULL;
    *logical = store_a_u16(directory+12);
    return profiles;
}

int rom6_ringing_provision(uint8_t *image, size_t image_len,
                           size_t eeprom_off, size_t eeprom_len, uint32_t fnv1a,
                           void (*emit)(void*, const char*), void *emit_ctx) {
    if (!fnv1a) return 0;
    if (!image || eeprom_off > image_len || eeprom_len > image_len-eeprom_off) return -1;
    size_t logical = 0;
    const uint8_t *defaults = locate_profiles(image, eeprom_off, fnv1a, &logical);
    uint8_t current[PROFILE_BANK];
    Rom6StoreA store;
    if (!defaults || !load_window(&store, image+eeprom_off, eeprom_len,
                                   logical, PROFILE_BANK, current, NULL) ||
        store.bad_checksum) return -1;
    // NSM-3D virgin partitions contain zeroes here. A user-selected silent
    // profile has populated fields. Preserve even partially configured banks.
    for (size_t i = 0; i < PROFILE_BANK; ++i)
        if (current[i] || store.flat[logical+i]) return 0;
    if (!store_a_has_space(&store, PROFILE_COUNT * store_a_span(PROFILE_BYTES))) return -1;
    for (size_t i = 0; i < PROFILE_BANK; i += PROFILE_BYTES)
        store_a_append(&store, logical+i, defaults+i, PROFILE_BYTES);
    if (emit) emit(emit_ctx, "[audio-provision] blank ringing profiles initialized from MCU defaults\n");
    return PROFILE_COUNT;
}
