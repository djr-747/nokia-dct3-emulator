#include "nand.h"

#include <stdlib.h>
#include <string.h>

enum { CLE = 1, ALE = 2, PAGES_PER_BLOCK = 32 };

void mu4_nand_destroy(Mu4Nand *nand)
{
    if (!nand->pages)
        return;
    for (unsigned i = 0; i < MU4_NAND_PAGE_COUNT; ++i)
        free(nand->pages[i]);
    free(nand->pages);
    nand->pages = NULL;
}

bool mu4_nand_init_erased(Mu4Nand *nand)
{
    if (nand->pages)
        return false;
    nand->pages = calloc(MU4_NAND_PAGE_COUNT, sizeof *nand->pages);
    return nand->pages != NULL;
}

bool mu4_nand_load(Mu4Nand *nand, const uint8_t *image, size_t length)
{
    if (!image || !length || length % MU4_NAND_RECORD_SIZE ||
        length / MU4_NAND_RECORD_SIZE > MU4_NAND_PAGE_COUNT || !mu4_nand_init_erased(nand))
        return false;
    for (size_t at = 0; at < length; at += MU4_NAND_RECORD_SIZE) {
        const uint8_t *record = image + at;
        const uint32_t row = record[0] | ((uint32_t)record[1] << 8) |
                             ((uint32_t)record[2] << 16) | ((uint32_t)record[3] << 24);
        if (row >= MU4_NAND_PAGE_COUNT || nand->pages[row])
            goto invalid;
        nand->pages[row] = malloc(MU4_NAND_PAGE_SIZE);
        if (!nand->pages[row])
            goto invalid;
        memcpy(nand->pages[row], record + 4, MU4_NAND_PAGE_SIZE);
    }
    return true;

invalid:
    mu4_nand_destroy(nand);
    return false;
}

size_t mu4_nand_image_size(const Mu4Nand *nand)
{
    size_t length = 0;
    for (unsigned row = 0; row < MU4_NAND_PAGE_COUNT; ++row)
        if (nand->pages[row])
            length += MU4_NAND_RECORD_SIZE;
    return length;
}

bool mu4_nand_save(const Mu4Nand *nand, uint8_t *image, size_t length)
{
    if (nand->failed || length != mu4_nand_image_size(nand))
        return false;
    for (uint32_t row = 0; row < MU4_NAND_PAGE_COUNT; ++row) {
        if (!nand->pages[row])
            continue;
        image[0] = (uint8_t)row;
        image[1] = (uint8_t)(row >> 8);
        image[2] = (uint8_t)(row >> 16);
        image[3] = 0;
        memcpy(image + 4, nand->pages[row], MU4_NAND_PAGE_SIZE);
        image += MU4_NAND_RECORD_SIZE;
    }
    return true;
}

static void nand_program(Mu4Nand *nand)
{
    if (nand->command != 0x80 || nand->address_count != 4 || !nand->programmed) {
        nand->failed = true;
        return;
    }
    uint8_t *page = nand->pages[nand->row];
    if (!page) {
        page = malloc(MU4_NAND_PAGE_SIZE);
        if (!page) {
            nand->failed = true;
            return;
        }
        memset(page, 0xff, MU4_NAND_PAGE_SIZE);
        nand->pages[nand->row] = page;
    }
    for (unsigned i = 0; i < MU4_NAND_PAGE_SIZE; ++i)
        page[i] &= nand->staging[i];
    nand->programmed = 0;
    nand->dirty = true;
}

static void nand_erase(Mu4Nand *nand)
{
    if (nand->command != 0x60 || nand->address_count != 3) {
        nand->failed = true;
        return;
    }
    const uint8_t *a = nand->address;
    const unsigned block = (a[0] | ((unsigned)a[1] << 8) | ((unsigned)(a[2] & 1u) << 16)) &
                           ~(PAGES_PER_BLOCK - 1u);
    for (unsigned row = block; row < block + PAGES_PER_BLOCK; ++row) {
        free(nand->pages[row]);
        nand->pages[row] = NULL;
    }
    nand->dirty = true;
}

static void nand_command(Mu4Nand *nand, uint8_t value)
{
    if (value == 0x10)
        nand_program(nand);
    if (value == 0xd0)
        nand_erase(nand);
    nand->command = value;
    if (value != 0x70)
        nand->address_count = 0;
    switch (value) {
    case 0x00: case 0x01: case 0x50:
        nand->area = value;
        break;
    case 0x80:
        memset(nand->staging, 0xff, sizeof nand->staging);
        nand->programmed = 0;
        break;
    case 0x10: case 0x60: case 0x70: case 0x90: case 0xd0: case 0xff:
        break;
    default:
        nand->failed = true;
    }
}

void mu4_nand_write(Mu4Nand *nand, unsigned latch, uint8_t value)
{
    if (latch == CLE) {
        nand_command(nand, value);
        return;
    }
    if (!latch && nand->command == 0x80 && nand->address_count == 4 &&
        nand->column < MU4_NAND_PAGE_SIZE) {
        nand->staging[nand->column++] = value;
        ++nand->programmed;
        return;
    }
    if (latch != ALE || nand->address_count == sizeof nand->address) {
        nand->failed = true;
        return;
    }
    nand->address[nand->address_count++] = value;
    if (nand->command == 0x90 && nand->address_count == 1)
        nand->column = 0;
    if (nand->address_count == 4) {
        const uint8_t *a = nand->address;
        nand->column = a[0] + (nand->area == 0x50 ? MU4_NAND_PAGE_DATA : nand->area == 0x01 ? 256 : 0);
        nand->row = a[1] | ((unsigned)a[2] << 8) | ((unsigned)(a[3] & 1u) << 16);
    }
}

uint8_t mu4_nand_read(Mu4Nand *nand)
{
    if (nand->command == 0x70)
        return (uint8_t)(0x80u | (mu4_nand_ready(nand) ? 0x40u : 0) | nand->failed);
    if (nand->command == 0x90 && nand->address_count == 1 && !nand->address[0]) {
        static const uint8_t id[] = {0xec, 0x76};
        return id[nand->column++ & 1u];
    }
    /* K9F1208U0M sequential read. After the spare area the next page
     * in this erase block is delivered from column zero. Cross-block
     * reads require another address cycle, as in the MU4 boot loader. */
    if (nand->command == 0 && nand->address_count == 4 &&
        nand->column == MU4_NAND_PAGE_SIZE && (nand->row + 1u) % PAGES_PER_BLOCK) {
        ++nand->row;
        nand->column = 0;
    }
    if (nand->address_count == 4 && nand->column < MU4_NAND_PAGE_SIZE) {
        const uint8_t *page = nand->pages[nand->row];
        const unsigned column = nand->column++;
        return page ? page[column] : 0xff;
    }
    return 0xff;
}
