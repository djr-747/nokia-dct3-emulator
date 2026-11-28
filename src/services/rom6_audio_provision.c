#include "services/rom6_audio_provision.h"
#include <string.h>

enum { HEADER_LEN = 0x26, BLOCK_ALIGN = 0x800, BLOCK_MAX = 0x10000,
       AUDIO301_LEN = 132, AUDIO302_LEN = 8, AUDIO_LEN = 140 };

static uint16_t be16(const uint8_t* p) {
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}
static uint32_t be32(const uint8_t* p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}
static void put16(uint8_t* p, size_t value) {
    p[0] = (uint8_t)(value >> 8); p[1] = (uint8_t)value;
}
static int erased(const uint8_t* p, size_t len) {
    for (size_t i = 0; i < len; ++i) if (p[i] != 0xff) return 0;
    return 1;
}
static uint8_t check8(size_t logical, const uint8_t* p, size_t len) {
    unsigned sum = (unsigned)(logical >> 8) + (unsigned)(logical & 255);
    for (size_t i = 0; i < len; ++i) sum += p[i];
    return (uint8_t)sum;
}

// Store-A directory entries are {BE32 id, BE16 logical offset, BE16 length}.
// Require one unique adjacent, correctly-sized audio pair in MCU/PPM space.
static int locate_fields(const uint8_t* image, size_t end, size_t* logical) {
    int found = 0;
    for (size_t i = 0; i + 16 <= end; i += 4) {
        const uint8_t* p = image + i;
        if (be32(p) != 0x301 || be16(p+6) != AUDIO301_LEN ||
            be32(p+8) != 0x302 || be16(p+14) != AUDIO302_LEN ||
            (size_t)be16(p+4) + AUDIO301_LEN != be16(p+12)) continue;
        if (found) return 0;
        *logical = be16(p+4);
        found = 1;
    }
    return found;
}

int rom6_audio_provision(uint8_t* image, size_t image_len,
                         size_t eeprom_off, size_t eeprom_len,
                         const EepromAudioDefaults* defaults,
                         void (*emit)(void*, const char*), void* emit_ctx) {
    size_t logical = 0, active = 0, end, flat_len = 0;
    uint32_t sequence = 0;
    int found = 0, tied = 0;
    if (!defaults) return 0;
    if (erased(defaults->record301, AUDIO301_LEN) ||
        erased(defaults->record302, AUDIO302_LEN)) return -1;
    if (!image || eeprom_off > image_len || eeprom_len > image_len-eeprom_off ||
        !locate_fields(image, eeprom_off, &logical)) return -1;
    end = eeprom_off+eeprom_len;
    for (size_t p = eeprom_off; p + HEADER_LEN <= end; p += BLOCK_ALIGN) {
        if (be16(image+p) != 0xf0f0 || be16(image+p+2) != 0xfff8 ||
            be16(image+p+4) != 1 || memcmp(image+p+6, "EEPROM", 6)) continue;
        size_t len = be16(image+p+0x22);
        if (!len || len > BLOCK_MAX-HEADER_LEN || p+HEADER_LEN+len > end) return -1;
        uint32_t seq = be32(image+p+0x0c);
        if (!found || seq > sequence) {
            active = p; sequence = seq; flat_len = len; found = 1; tied = 0;
        } else if (seq == sequence) tied = 1;
    }
    if (!found || tied || logical+AUDIO_LEN > flat_len) return -1;
    size_t block_end = active + BLOCK_MAX;
    if (block_end > end) block_end = end;
    for (size_t p = active+BLOCK_ALIGN; p+HEADER_LEN <= block_end; p += BLOCK_ALIGN) {
        if (be16(image+p) == 0xf0f0 && (image[p+2] == 0xff)) {
            block_end = p;
            break;
        }
    }
    size_t flat = active+HEADER_LEN;
    if (flat+flat_len > block_end) return -1;
    uint8_t current[AUDIO_LEN];
    int shadow[2] = {0, 0};
    memcpy(current, image+flat+logical, sizeof current);
    size_t cursor = flat+flat_len;
    while (cursor < block_end && image[cursor] != 0xff) {
        size_t header = image[cursor] == 0 ? 6 : 4;
        if (header > block_end-cursor) return -1;
        size_t len = header == 6 ? be16(image+cursor+2) : image[cursor] >> 2;
        size_t off = be16(image+cursor+header-2);
        if (!len || len > block_end-cursor-header || off+len > flat_len) return -1;
        const uint8_t* payload = image+cursor+header;
        if (image[cursor+1] == check8(off, payload, len)) {
            size_t lo = off > logical ? off : logical;
            size_t hi = off+len < logical+AUDIO_LEN ? off+len : logical+AUDIO_LEN;
            if (lo < hi) {
                memcpy(current+lo-logical, payload+lo-off, hi-lo);
                if (lo < logical+AUDIO301_LEN) shadow[0] = 1;
                if (hi > logical+AUDIO301_LEN) shadow[1] = 1;
            }
        }
        cursor += header+len;
        if (cursor & 1u) ++cursor;
    }
    const size_t lengths[2] = {AUDIO301_LEN, AUDIO302_LEN};
    const size_t starts[2] = {0, AUDIO301_LEN};
    const uint8_t* values[2] = {defaults->record301, defaults->record302};
    int needed[2], count = 0;
    size_t append_size = 0;
    for (unsigned i = 0; i < 2; ++i) {
        needed[i] = erased(current+starts[i], lengths[i]);
        if (!needed[i]) continue;
        ++count;
        if (shadow[i]) append_size += lengths[i]+(lengths[i] > 63 ? 6 : 4);
    }
    if (!count) return 0;
    // Validate every append before any flat write, so a full or damaged store
    // cannot leave only half of a required repair initialized.
    if (cursor > block_end || append_size > block_end-cursor ||
        !erased(image+cursor, append_size)) return -1;
    for (unsigned i = 0; i < 2; ++i) {
        if (!needed[i]) continue;
        if (!shadow[i]) {
            // No valid journal shadows it: a logically erased record is also
            // flat FF, so writing its defaults only clears NOR bits.
            memcpy(image+flat+logical+starts[i], values[i], lengths[i]);
        } else {
            size_t header = lengths[i] > 63 ? 6 : 4;
            image[cursor] = header == 6 ? 0 : (uint8_t)(lengths[i] << 2);
            image[cursor+1] = check8(logical+starts[i], values[i], lengths[i]);
            if (header == 6) put16(image+cursor+2, lengths[i]);
            put16(image+cursor+header-2, logical+starts[i]);
            memcpy(image+cursor+header, values[i], lengths[i]);
            cursor += header+lengths[i];
        }
        if (emit) emit(emit_ctx, i == 0 ?
            "[audio-provision] erased store-A 0301 initialized from model defaults\n" :
            "[audio-provision] erased store-A 0302 initialized from model defaults\n");
    }
    return count;
}
