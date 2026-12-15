#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    MU4_NAND_PAGE_DATA = 512,
    MU4_NAND_PAGE_SPARE = 16,
    MU4_NAND_PAGE_SIZE = MU4_NAND_PAGE_DATA + MU4_NAND_PAGE_SPARE,
    MU4_NAND_PAGE_COUNT = 131072,
    MU4_NAND_RECORD_SIZE = 4 + MU4_NAND_PAGE_SIZE,
    MU4_NAND_CLE_ALE = 3,
};

static inline bool mu4_nand_selected(uint16_t address, uint16_t direction, uint16_t data)
{
    const unsigned nce = 4;
    return (address & 0xc000u) == 0x4000u && (direction & nce) && !(data & nce);
}

typedef struct Mu4Nand {
    uint8_t **pages;
    uint8_t staging[MU4_NAND_PAGE_SIZE];
    uint8_t address[4];
    uint8_t command, area;
    unsigned address_count, column, row, programmed;
    bool dirty, failed;
} Mu4Nand;

/* Reads, programs and erases complete synchronously. The ready/busy
 * pin is released even on a completed program with a failure status. */
static inline bool mu4_nand_ready(const Mu4Nand *nand)
{
    return nand->pages != NULL;
}

bool mu4_nand_init_erased(Mu4Nand *nand);
bool mu4_nand_load(Mu4Nand *nand, const uint8_t *image, size_t length);
void mu4_nand_destroy(Mu4Nand *nand);
size_t mu4_nand_image_size(const Mu4Nand *nand);
bool mu4_nand_save(const Mu4Nand *nand, uint8_t *image, size_t length);
void mu4_nand_write(Mu4Nand *nand, unsigned latch, uint8_t value);
uint8_t mu4_nand_read(Mu4Nand *nand);
