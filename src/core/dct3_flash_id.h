/* Full x16 manufacturer/device words identify one fitted NOR part.
 * Geometry is in physical chip order. The board maps it into CPU space.
 * The bootstrap bridge also uses the stateless Intel identifier helpers. */
#ifndef DCT3_FLASH_ID_H
#define DCT3_FLASH_ID_H

#include <stdint.h>

/* One identifier per x16 bus read. Keep both halves unsigned when
 * forming the catalogue key, including manufacturer words above 7fff. */
#define DCT3_NOR_ID(manufacturer, device) \
    (((uint32_t)(uint16_t)(manufacturer) << 16) | (uint16_t)(device))

#define DCT3_NOR_CATALOGUE_VERSION 1u
enum Dct3NorFamily {
    NOR_ARRAY, NOR_B3, NOR_C3, NOR_ST, NOR_SHARP, NOR_I28F008, NOR_AMD, NOR_ATMEL
};
/* Different die revisions may return exactly the same two ID words.
 * The unsuffixed selection preserves the service catalogue's erase map. */
enum Dct3NorRevision {
    NOR_REV_SERVICE, NOR_REV_8192, NOR_REV_8192A, NOR_REV_16X4, NOR_REV_16X4A,
    NOR_REV_LRS1319, NOR_REV_LRS1321, NOR_REV_28F320B3, NOR_REV_ALIAS_8893,
    NOR_REV_COUNT
};
static inline const char *dct3_flash_revision_name(unsigned rev) {
    static const char *const names[NOR_REV_COUNT] = {
        "service", "8192", "8192a", "16x4", "16x4a", "lrs1319", "lrs1321", "28f320b3",
        "alias8893"
    };
    return rev < NOR_REV_COUNT ? names[rev] : (const char *)0;
}
static inline int dct3_flash_revision_matches(uint32_t id, unsigned rev) {
    switch (rev) {
        case NOR_REV_SERVICE: return 1;
        case NOR_REV_8192: case NOR_REV_8192A:
            return id == DCT3_NOR_ID(0x001fu, 0x00a0u) || id == DCT3_NOR_ID(0x001fu, 0x00a3u);
        case NOR_REV_16X4: case NOR_REV_16X4A:
            return id == DCT3_NOR_ID(0x001fu, 0x00c0u) || id == DCT3_NOR_ID(0x001fu, 0x00c2u);
        case NOR_REV_LRS1319: case NOR_REV_LRS1321:
            return id == DCT3_NOR_ID(0x00b0u, 0x0060u);
        case NOR_REV_ALIAS_8893:
            return id == DCT3_NOR_ID(0x00b0u, 0x0061u);
        case NOR_REV_28F320B3:
            return id == DCT3_NOR_ID(0x8089u, 0x8896u);
        default: return 0;
    }
}
enum Dct3NorShape {
    NOR_MAP_UNKNOWN, NOR_MAP_PARAM, NOR_MAP_AMDBOOT, NOR_MAP_INTELBOOT,
    NOR_MAP_INTELBOOT128, NOR_MAP_INTELUNIFORM, NOR_MAP_ATMEL8192
};
typedef struct Dct3NorRegion {
    uint16_t count, kib;
} Dct3NorRegion;
typedef struct Dct3FlashPart {
    uint32_t id, size;
    const char *name;
    uint8_t family, shape, bottom, d3fp1_writer;
    uint8_t regions; /* zero for service array-only parts */
    Dct3NorRegion region[4];
} Dct3FlashPart;
#include "dct3_flash_catalogue.h"

static inline const Dct3FlashPart *dct3_flash_part(uint32_t id) {
    unsigned lo = 0, hi = DCT3_NOR_COUNT;
    while (lo < hi) {
        unsigned i = lo + (hi - lo) / 2u;
        const Dct3FlashPart *p = dct3_flash_part_at(i);
        if (id == p->id) return p;
        if (id < p->id) hi = i;
        else lo = i + 1u;
    }
    return (const Dct3FlashPart *)0;
}

#define DCT3_FLASH_MFR_INTEL  0x0089u   // JEDEC manufacturer: Intel
#define DCT3_FLASH_DEV_TYPE1  0x8890u   // device id (type-1 Intel CFI part)

/* Intel 290580-016, table 5: x16 B3 top-boot device IDs. byte_size is
 * the mapped capacity. Partial unit fixtures retain the unknown-size fallback. */
static inline uint16_t dct3_flash_b3_top_device(uint32_t byte_size) {
    switch (byte_size) {
        case 0x100000u: return 0x8892u; /* 28F800B3 */
        case 0x200000u: return 0x8890u; /* 28F160B3 */
        case 0x400000u: return 0x8896u; /* 28F320B3 */
        case 0x800000u: return 0x8898u; /* 28F640B3 */
        default: return DCT3_FLASH_DEV_TYPE1;
    }
}

/* Compatibility helper for callers restricted to top-boot Intel-style
 * commands. Other callers select by full ID and exact mapped capacity. */
static inline int dct3_flash_top_boot_id_matches(uint32_t byte_size, uint32_t id) {
    const Dct3FlashPart *part = dct3_flash_part(id);
    return part && part->size == byte_size && !part->bottom &&
           (part->family == NOR_B3 || part->family == NOR_C3 || part->family == NOR_SHARP);
}

// Optional 18-byte x16 protection-register image, addressed at byte offsets
// 0x100..0x111: lock word, four factory words, then four user OTP words.
// A zero `enabled` leaves the profile on the ordinary shared-ID behavior.
typedef struct Dct3FlashProtection {
    uint8_t enabled;
    uint8_t bytes[18];
} Dct3FlashProtection;

// Returns the autoselect/read-id word for `addr` when the chip is in read-id mode
// (flash_mode == 2). For any other offset (or non-id reads) the caller's array value
// (`ram_value`) is returned unchanged. `size` is the access width in bytes (>=2 => 16-bit).
static inline uint32_t dct3_flash_id_read(int flash_mode, uint32_t addr, int size,
                                          uint32_t ram_value, uint16_t manufacturer,
                                          uint16_t device,
                                          const Dct3FlashProtection *protection) {
    if (flash_mode != 2) return ram_value;          // read-array / read-status: caller's data
    if (!manufacturer) manufacturer = DCT3_FLASH_MFR_INTEL;
    if (!device) device = DCT3_FLASH_DEV_TYPE1;
    if (protection && protection->enabled && addr >= 0x100u && addr <= 0x111u) {
        uint32_t i = addr - 0x100u;
        if (size >= 2) {
            uint32_t even = i & ~1u;
            return ((uint32_t)protection->bytes[even] << 8) |
                   protection->bytes[even + 1u];
        }
        return protection->bytes[i];
    }
    // Autoselect identifiers occupy full byte offsets 0 and 2. Do not alias
    // higher addresses with addr&6: C3-compatible parts expose PR at 0x100+.
    switch (addr) {
        // The device exposes byte reads in big-endian word order, matching the
        // original shared 0089/8890 contract: high byte at the even offset.
        case 0x0: return size >= 2 ? manufacturer : (manufacturer >> 8);
        case 0x1: return size >= 2 ? manufacturer : (manufacturer & 0xFFu);
        case 0x2: return size >= 2 ? device : (device >> 8);
        case 0x3: return size >= 2 ? device : (device & 0xFFu);
        case 0x4: case 0x5: return size >= 2 ? 0xFFFFu : 0xFFu; // block-lock/ext
        default:  return ram_value;
    }
}

// Applies a command byte written to the flash region to the read-mode FSM, for the
// command subset that selects what subsequent reads return. Returns 1 if the write was
// a recognised read-mode command (so the caller can skip writing it into the array).
// Program/erase/status commands are left to the caller's fuller FSM (they need Vpp +
// array mutation); this helper only tracks read-array (0xFF/0xF0) vs read-id (0x90).
static inline int dct3_flash_id_cmd(int* flash_mode, uint32_t value) {
    switch (value & 0xFFu) {
        case 0xFFu: case 0xF0u: *flash_mode = 0; return 1;   // read-array reset
        case 0x90u:             *flash_mode = 2; return 1;   // autoselect / read-id
        default:                return 0;                    // not a read-mode command
    }
}

#endif // DCT3_FLASH_ID_H
