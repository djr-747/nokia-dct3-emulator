/* The CPU window and the saved array are both linear. Only the chip
 * sees the order of address pins and of its physical erase regions. */
#include "hw/flash/flash.h"
#include <stddef.h>

#define MAIN_BYTES 65536u

typedef struct {
    uint32_t count, bytes;
} Region;

int flash_same_device(const FlashState *a, const FlashState *b) {
    const FlashGeometry *x = &a->geo, *y = &b->geo;
    /* One reported ID can cover dies with different erase regions.
     * Check configured timing as well, since it governs pending commands. */
    return a->command_set == b->command_set &&
           x->id_manufacturer == y->id_manufacturer &&
           x->id_device == y->id_device && x->revision == y->revision &&
           x->base == y->base && x->size == y->size &&
           x->direct_a21 == y->direct_a21 && x->eeprom_base == y->eeprom_base &&
           x->param_base == y->param_base && x->param_block == y->param_block &&
           x->protection.enabled == y->protection.enabled &&
           x->program_cycles == y->program_cycles &&
           x->param_program_cycles == y->param_program_cycles &&
           x->param_erase_cycles == y->param_erase_cycles &&
           x->main_erase_cycles == y->main_erase_cycles &&
           x->suspend_cycles == y->suspend_cycles &&
           x->erase_suspend_cycles == y->erase_suspend_cycles;
}

static uint32_t part_id(const FlashGeometry *g) {
    return DCT3_NOR_ID(g->id_manufacturer, g->id_device);
}

/* Additional manufacturer maps and shared IDs.
 * Preserve both identifier words on the bus even for an explicitly
 * requested 28F320B3 with the reported alternate manufacturer word. */
const Dct3FlashPart *flash_guest_part(uint32_t id, unsigned revision) {
    if (!dct3_flash_revision_matches(id, revision)) return NULL;
    static const Dct3FlashPart bve =
        {0x00b0004a, 1u<<20, "Sharp LH28F800BVE-TTL10", NOR_SHARP, NOR_MAP_PARAM, 0, 0, 2, {{15,64}, {8,8}}};
    static const Dct3FlashPart lrs1319 =
        {0x00b00060, 1u<<20, "Sharp LRS1319 top", NOR_SHARP, NOR_MAP_PARAM, 0, 0, 2, {{15,64}, {8,8}}};
    static const Dct3FlashPart lrs1321 =
        {0x00b00060, 1u<<20, "Sharp LRS1321 bottom", NOR_SHARP, NOR_MAP_PARAM, 1, 0, 2, {{8,8}, {15,64}}};
    /* Explicit legacy loader experiment. No 0061 manufacturer map is
     * known. The plain ID must remain an array-only service entry. */
    static const Dct3FlashPart legacy_8893 =
        {0x00b00061, 1u<<20, "Legacy 8893 alias", NOR_B3, NOR_MAP_PARAM, 1, 0, 2, {{8,8}, {15,64}}};
    static const Dct3FlashPart bg =
        {0x00b00068, 2u<<20, "Sharp LH28F160BG-TL", NOR_SHARP, NOR_MAP_PARAM, 0, 0, 2, {{31,64}, {8,8}}};
    static const Dct3FlashPart lrs13071 =
        {0x00b000d0, 2u<<20, "Sharp LRS13071", NOR_SHARP, NOR_MAP_INTELUNIFORM, 0, 0, 1, {{32,64}}};
    static const Dct3FlashPart lrs1360c =
        {0x00b000e8, 2u<<20, "Sharp LRS1360C", NOR_SHARP, NOR_MAP_PARAM, 0, 0, 2, {{31,64}, {8,8}}};
    static const Dct3FlashPart lrs13a1 =
        {0x00b000ea, 2u<<20, "Sharp LRS13A1", NOR_SHARP, NOR_MAP_PARAM, 0, 0, 2, {{31,64}, {8,8}}};
    static const Dct3FlashPart alt_b3 =
        {0x80898896, 4u<<20, "Intel 28F320B3-T (reported)", NOR_B3, NOR_MAP_PARAM, 0, 0, 2, {{63,64}, {8,8}}};
    switch (id) {
        case 0x00b0004a: return &bve;
        case 0x00b00060:
            if (revision == NOR_REV_LRS1319) return &lrs1319;
            if (revision == NOR_REV_LRS1321) return &lrs1321;
            break;
        case 0x00b00061:
            if (revision == NOR_REV_ALIAS_8893) return &legacy_8893;
            break;
        case 0x00b00068: return &bg;
        case 0x00b000d0: return &lrs13071;
        case 0x00b000e8: return &lrs1360c;
        case 0x00b000ea: return &lrs13a1;
        case 0x80898896:
            if (revision == NOR_REV_28F320B3) return &alt_b3;
            break;
    }
    return dct3_flash_part(id);
}

/* A declared capacity mismatch never supplies an erase map. The two
 * reduced 128 KiB devices are longstanding peripheral test fixtures. */
enum Dct3NorFamily flash_geometry_family(const FlashGeometry *g) {
    uint32_t id = part_id(g);
    if (!dct3_flash_revision_matches(id, g->revision)) return NOR_ARRAY;
    if (!id || (id == 0x00898890u && (g->size == 0x20000u || !g->size))) return NOR_B3;
    if (id == 0x00b000eau && g->size == 0x20000u) return NOR_SHARP;
    if (id == 0x00898898u && g->size == 0x800000u) return NOR_B3;
    if (id == 0x008988ccu && g->size == 0x800000u) return NOR_C3;
    const Dct3FlashPart *part = flash_guest_part(id, g->revision);
    return part && part->size == g->size ? part->family : NOR_ARRAY;
}

static unsigned regions(const FlashGeometry *g, Region out[4], int *bottom) {
    *bottom = 0;
    const Dct3FlashPart *part = flash_guest_part(part_id(g), g->revision);
    if (part && part->size == g->size && part->regions && !g->param_base && !g->param_block) {
        *bottom = part->bottom;
        /* Atmel 0925H and 8192A sector tables differ from the service
         * defaults despite sharing the same manufacturer/device words. */
        if (g->revision == NOR_REV_16X4 || g->revision == NOR_REV_8192A) {
            int original16 = g->revision == NOR_REV_16X4;
            out[*bottom ? 0 : 2] = original16 ? (Region){8, 8192} : (Region){1, 16384};
            out[1] = (Region){2, original16 ? 32768u : 8192u};
            out[*bottom ? 2 : 0] = original16 ? (Region){30, MAIN_BYTES} : (Region){1, 992u << 10};
            return 3;
        }
        for (unsigned i = 0; i < part->regions; ++i)
            out[i] = (Region){part->region[i].count, (uint32_t)part->region[i].kib << 10};
        return part->regions;
    }
    if (flash_geometry_family(g) == NOR_ARRAY) return 0;
    if (g->size < MAIN_BYTES) return 0;
    uint32_t split = g->param_base ? g->param_base - g->base : g->size - MAIN_BYTES;
    uint32_t small = g->param_block ? g->param_block : 8192u;
    if (split > g->size || split % MAIN_BYTES || (g->size - split) % small ||
        split / MAIN_BYTES + (g->size - split) / small > FLASH_MAX_BLOCKS)
        return 0;
    unsigned n = 0;
    if (split) out[n++] = (Region){split / MAIN_BYTES, MAIN_BYTES};
    if (split != g->size) out[n++] = (Region){(g->size - split) / small, small};
    return n;
}

int flash_sector(const FlashGeometry *g, uint32_t addr, FlashSector *out) {
    if (!g || !out || addr < g->base) return 0;
    uint32_t offset = addr - g->base;
    if (!g->size) { /* historical unbound uniform test device */
        if (flash_geometry_family(g) == NOR_ARRAY || g->direct_a21) return 0;
        unsigned index = offset / MAIN_BYTES;
        if (index >= FLASH_MAX_BLOCKS) return 0;
        uint32_t first = index * MAIN_BYTES;
        *out = (FlashSector){g->base + first, MAIN_BYTES, first, (uint16_t)index, 0, 0, 0};
        return 1;
    }
    if (offset >= g->size || g->size - 1u > UINT32_MAX - g->base) return 0;
    uint32_t swap = 0;
    if (g->direct_a21) {
        const uint32_t a21 = 1u << 21;
        if (g->size != 2u * a21 || (g->base & (a21 - 1u))) return 0;
        swap = g->base & a21;
        offset ^= swap;
    }

    Region map[4];
    int bottom;
    unsigned count = regions(g, map, &bottom);
    uint32_t first = 0;
    unsigned index = 0;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t bytes = map[i].bytes;
        uint32_t length = map[i].count * bytes;
        if (offset - first < length) {
            unsigned block = (offset - first) / bytes;
            first += block * bytes;
            index += block;
            uint32_t cpu = first ^ swap;
            if (index >= FLASH_MAX_BLOCKS || bytes > g->size - cpu ||
                (swap && ((first ^ (first + bytes - 1u)) & swap))) return 0;
            /* B3 and LRS13A1 use WP# on the two outer parameter blocks.
             * C3 instead uses the physical index for its lock bits. */
            unsigned wp = bytes == 8192u &&
                (bottom ? first < 2u * bytes : first >= g->size - 2u * bytes);
            *out = (FlashSector){g->base + cpu, bytes, first, (uint16_t)index,
                                 (uint8_t)i, bytes < MAIN_BYTES, (uint8_t)wp};
            return 1;
        }
        first += length;
        index += map[i].count;
    }
    return 0;
}

uint16_t flash_query_word(const FlashState *st, uint32_t offset) {
    /* Intel C3 290645-014 appendix C. The command-set, x16 interface
     * and geometry fields are also used by the M28W service driver. */
    static const uint8_t cfi[0x48] = {
        [0x10] = 'Q', 'R', 'Y', 3, 0, 0x35,
        [0x1b] = 0x27, 0x36, 0xb4, 0xc6, 5, 0, 0x0a, 0, 4, 0, 3,
        [0x28] = 1,
        [0x35] = 'P', 'R', 'I', '1', '0', 0x66,
        [0x3e] = 1, 3, 0, 0x33, 0xc0, 1, 0x80, 0, 3, 3
    };
    unsigned word = offset / 2u;
    if (st->command_set == FLASH_COMMAND_SHARP_LRS13071) {
        /* LRS13071 tables 7–11. Reserved query bytes read zero. */
        static const uint8_t s3[0x40] = {
            [0x10] = 'Q', 'R', 'Y', 1, 0, 0x31,
            [0x1b] = 0x27, 0, 0x27, 0, 3, 6, 0x0a, 0x0f, 4, 4, 4, 4,
            [0x27] = 21, 2, 0, 5, 0, 1, 31, 0, 0, 1,
            [0x31] = 'P', 'R', 'I', '1', '0', 0x0f, 0, 0, 0, 1, 3
        };
        if ((offset & 0xffffu) == 4u && offset < st->geo.size) {
            unsigned i = offset >> 16;
            return st->block_lock[i] | (st->s3.invalid[i] << 1);
        }
        return word < sizeof s3 ? s3[word] : 0;
    }
    if ((st->command_set != FLASH_COMMAND_C3 && st->command_set != FLASH_COMMAND_ST) ||
        word < 0x10u || word >= sizeof cfi) return 0xffffu;
    if (word == 0x27u) {
        uint32_t capacity = st->geo.size;
        unsigned exponent = 0;
        while (capacity > 1u) { ++exponent; capacity >>= 1; }
        return (uint16_t)exponent;
    }
    if (word >= 0x2cu && word < 0x35u) {
        Region map[4];
        int bottom;
        unsigned count = regions(&st->geo, map, &bottom);
        if (word == 0x2cu) return (uint16_t)count;
        unsigned i = (word - 0x2du) / 4u, byte = (word - 0x2du) % 4u;
        if (i >= count) return 0;
        unsigned v = byte < 2u ? map[i].count - 1u : map[i].bytes >> 8;
        return (uint16_t)((v >> (8u * (byte & 1u))) & 0xffu);
    }
    if (st->command_set == FLASH_COMMAND_ST && word > 0x14u) {
        if (word >= 0x35u) return 0xffffu;
        if (word != 0x28u) return 0; /* omit unverified Intel-specific fields */
    }
    return cfi[word];
}
