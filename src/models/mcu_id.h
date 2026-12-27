/* Read the MCU identification record from a CPU-order DCT3 flash image.
 * The bootstrap directory at +0x3c points to a word containing the address
 * of the version record. Both are big-endian CPU byte addresses. A language
 * pack may contain a different, equally well-formed version record. */
#ifndef DCT3_MCU_ID_H
#define DCT3_MCU_ID_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Exact MCU product types accepted by a profile. The size distinguishes
 * NHM-5 on a 2 MiB handset from NHM-5 derivatives on a 4 MiB NHM-6. */
typedef struct {
    const char *match, *match2;
    uint32_t flash_size;  /* zero accepts any flat image span */
} FwIdent;

enum { DCT3_MCU_BASE = 0x200000, DCT3_MCU_TAG_SIZE = 32 };

typedef struct {
    uint32_t offset;
    char version[6];  /* preserve leading zeroes in the MCU text */
    char date[10];    /* DD-MM-YY or DD-Mmm-YY */
    char type[11];
} Dct3McuId;

static inline uint32_t dct3_mcu_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static inline int dct3_mcu_digit(uint8_t c) { return c >= '0' && c <= '9'; }
static inline int dct3_mcu_letter(uint8_t c)
{
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

/* The fixed prefix and tag sizes bound every load below. Never wrap an
 * invalid address through the machine's bus mask or search for a substitute. */
static inline int dct3_mcu_id(const uint8_t *flash, size_t len, Dct3McuId *id)
{
    if (!flash || !id || len < 0x40) return 0;
    uint32_t word = dct3_mcu_be32(flash + 0x3c);
    if (word < DCT3_MCU_BASE + 0x40 || (word & 3u) ||
        word - DCT3_MCU_BASE > len - 4) return 0;
    uint32_t address = dct3_mcu_be32(flash + (word - DCT3_MCU_BASE));
    if (address < DCT3_MCU_BASE + 0x40 ||
        address - DCT3_MCU_BASE > len - DCT3_MCU_TAG_SIZE) return 0;

    const uint8_t *tag = flash + (address - DCT3_MCU_BASE);
    if (tag[0] != 'V' || tag[1] != ' ') return 0;
    const uint8_t *version = tag + (tag[2] == ' ' ? 3 : 2);
    size_t major = version[1] == '.' ? 1 : 2;
    if (!dct3_mcu_digit(version[0]) || (major == 2 && !dct3_mcu_digit(version[1])) ||
        version[major] != '.' || !dct3_mcu_digit(version[major + 1]) ||
        !dct3_mcu_digit(version[major + 2]) || version[major + 3] != '\n') return 0;

    const uint8_t *date = version + major + 4;
    size_t month = date[5] == '-' ? 2 : 3;
    if (!dct3_mcu_digit(date[0]) || !dct3_mcu_digit(date[1]) || date[2] != '-' ||
        date[3 + month] != '-' || !dct3_mcu_digit(date[4 + month]) ||
        !dct3_mcu_digit(date[5 + month]) || date[6 + month] != '\n') return 0;
    for (size_t i = 0; i < month; ++i)
        if (!(month == 2 ? dct3_mcu_digit(date[3 + i]) : dct3_mcu_letter(date[3 + i])))
            return 0;

    const uint8_t *type = date + month + 7;
    size_t n = 0;
    while (n < sizeof id->type && type[n] != '\n') {
        if (!(type[n] >= 'A' && type[n] <= 'Z') && !dct3_mcu_digit(type[n]) &&
            type[n] != '-') return 0;
        ++n;
    }
    if (n < 3 || n >= sizeof id->type) return 0;
    memset(id, 0, sizeof *id);
    id->offset = address - DCT3_MCU_BASE;
    memcpy(id->version, version, major + 3);
    memcpy(id->date, date, month + 6);
    memcpy(id->type, type, n);
    return 1;
}

static inline const char *dct3_mcu_release(const Dct3McuId *id)
{
    return id->version + (id->version[0] == '0' && id->version[1] != '.');
}

/* Keep the symbol store's FNV-1a over the exact 32 bytes, including padding.
 * Zero means no valid record. Never identify a build from mutable settings. */
static inline uint32_t dct3_mcu_build_id(const uint8_t *flash, size_t len)
{
    Dct3McuId id;
    if (!dct3_mcu_id(flash, len, &id)) return 0;
    uint32_t hash = UINT32_C(2166136261);
    for (size_t i = 0; i < DCT3_MCU_TAG_SIZE; ++i)
        hash = (hash ^ flash[id.offset + i]) * UINT32_C(16777619);
    return hash ? hash : 1;
}

#endif
