// dct3_flash_id.h — shared DCT3 flash-chip read-ID / autoselect model (Intel/Sharp CFI).
//
// The DCT3 MAD2 flash is a top-boot Intel/Sharp CFI NOR part. After an autoselect
// command (0x90) the device returns its JEDEC identifiers — manufacturer ID at word
// offset 0, device ID at offset 2, block-lock/ext at offset 4 — until a read-array
// reset (0xFF/0xF0). This is real silicon behaviour that BOTH the platform flash model
// (src/mad2/mad2_flash.c) and the bootstrap-capture bridge (tools/archive/lpt_realphone.c) must
// honour, so it lives here as the single source of truth (header-only, no state owned).
//
// Modes match mad2_flash.c's flash_mode: 0 = read-array, 1 = read-status, 2 = read-id.
// Unspecified mapped parts select an emulated Intel B3 for their capacity;
// this is not a claim about every manufactured board. Explicit profiles can
// select another fitted part. Unknown geometry retains the type-1 fallback.
#ifndef DCT3_FLASH_ID_H
#define DCT3_FLASH_ID_H

#include <stdint.h>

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

/* Explicit top-boot choices for a raw backup. Sharp LH28F160BVE-TTL90
 * (00B0/0048) uses the B3-style array commands, 31 main blocks and eight
 * small top blocks. Its bottom-boot counterpart (0049) has a different map. */
static inline int dct3_flash_top_boot_id_matches(uint32_t byte_size, uint32_t id) {
    if (id == 0x00b00048u)
        return byte_size == 0x200000u;
    if ((id >> 16) != DCT3_FLASH_MFR_INTEL)
        return 0;
    uint16_t c3;
    switch (byte_size) {
        case 0x100000u: c3 = 0x88c0u; break;
        case 0x200000u: c3 = 0x88c2u; break;
        case 0x400000u: c3 = 0x88c4u; break;
        default: return 0;
    }
    return (uint16_t)id == dct3_flash_b3_top_device(byte_size) || (uint16_t)id == c3;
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
