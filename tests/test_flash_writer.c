/* Run the independent service ARM payload at its documented SRAM entry.
 * Only the hardware bus and initial byte arrays are provided by the test.
 * The guest identifies the device, checks the batch, issues commands, polls
 * the chip and verifies the result. No stock handset images are required. */
#include "core/dct3_core.h"
#include "hw/flash/flash.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>

enum { BASE = 0x200000, PAGE = 4096, JOB = PAGE + 32,
       CTRL3 = 0x20033, MUX = 0x20073, PUP = 0x20019 };
enum Check { SUCCESS, BAD_LENGTH, BAD_DEVICE, STALE = 4 };

typedef struct {
    DCT3Core *cpu;
    FlashState flash;
    int started, finished;
} Bench;

static uint32_t read32(const uint8_t *p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | p[2] << 8 | p[3];
}

static void write32(uint8_t *p, uint32_t value) {
    for (int i = 0; i < 4; i++) p[i] = value >> (24 - i * 8);
}

static uint32_t read_io(void *ctx, uint32_t pc, uint32_t address, int size, uint32_t data) {
    (void)pc;
    Bench *b = ctx;
    if (address < BASE) return data;
    return flash_read_at(&b->flash, b->cpu->ram, DCT3_RAM_MASK,
                         b->cpu->cpu.cycles, address, size);
}

static void write_io(void *ctx, uint32_t pc, uint32_t address, int size, uint32_t value) {
    (void)pc;
    Bench *b = ctx;
    uint32_t clock = b->cpu->cpu.cycles;
    if (address == CTRL3)
        flash_set_vpp(&b->flash, b->cpu->ram, DCT3_RAM_MASK, clock, value & 1);
    if (address == PUP) {
        if (value == 0x80) b->started = 1;
        if (b->started && value == 0) b->finished = 1;
    }
    if (address < BASE) return;
    assert(address - BASE < b->flash.geo.size);
    flash_advance_to(&b->flash, b->cpu->ram, DCT3_RAM_MASK, clock);
    flash_write(&b->flash, b->cpu->ram, DCT3_RAM_MASK, address, value, size);
}

static void job(uint8_t *p, uint32_t op, uint32_t addr, unsigned length,
                const uint8_t *before, const uint8_t *after, enum Check check) {
    unsigned data = op == 1 ? 0 : PAGE;
    write32(p, 0x43334a31);
    write32(p + 4, op);
    write32(p + 8, addr);
    write32(p + 12, length);
    write32(p + 16, crc32(0, before, length) ^ (check == STALE));
    write32(p + 20, crc32(0, after, length));
    write32(p + 24, data);
    if (data) memcpy(p + 32, after, data);
    write32(p + 28, crc32(crc32(0, p, 28), p + 32, data));
}

static void exercise(const Dct3FlashPart *part, const char *code, const FlashGeometry *fit,
                     const FlashSector *block, enum Check check) {
    Bench b = { .cpu = dct3_core_create() };
    assert(b.cpu);
    uint8_t *ram = b.cpu->ram, *before = ram + BASE;
    /* An unrecognised manufacturer keeps the requested capacity and the
     * chip's other ID word. A writer checking only the device must fail. */
    FlashGeometry g = *fit;
    if (check == BAD_DEVICE) g.id_manufacturer = 0x4242u;
    flash_init(&b.flash, &g);
    flash_set_vpp(&b.flash, ram, DCT3_RAM_MASK, 0, 0);
    dct3_set_io_hooks(b.cpu, &b, 0x20000, 0x20100, read_io, write_io);
    dct3_set_io_range2(b.cpu, BASE, BASE + part->size);
    /* Install code, jobs and reply in physical SRAM. The guest uses
     * the low window after the station's BusC byte write. */
    dct3_map_arm_boot_rom(b.cpu, true);
    b.cpu->cpu.memory.store8(&b.cpu->cpu, DCT3_BUSC + 2, 0x60, NULL);
    uint8_t *sram = ram + DCT3_ARM_SRAM_BASE;
    ram[MUX] = 0x2f;
    FILE *file = fopen(code, "rb");
    assert(file && fread(sram, 1, PAGE, file) > 32 && fgetc(file) == EOF);
    fclose(file);
    assert(!memcmp(sram + 4, "C3OP", 4) && dct3_read32(b.cpu, 0) == 0x20);
    memset(before, 0x6b, part->size);
    before[-1] = 0xac;
    before[part->size] = 0xdf;
    uint8_t *expected = malloc(part->size);
    assert(expected);
    memcpy(expected, before, part->size);
    uint32_t addr = block->start, start = addr - BASE, size = block->size;
    uint8_t *batch = sram + 0x1000;
    unsigned n = check == SUCCESS ? 3 : 1;
    memset(batch, 0, 16 + JOB * n);
    write32(batch, 0x43334231);
    write32(batch + 4, n);
    write32(batch + 8, n * JOB);
    memset(expected + start, 0xff, size);
    job(batch + 16, 1, addr, check == BAD_LENGTH ? size / 2 : size,
        before + start, expected + start, check);
    if (check == SUCCESS) {
        unsigned last = start + size - PAGE;
        uint8_t page[PAGE];
        memset(page, 0xff, sizeof page);
        page[0] = 0x13; page[1] = 0xa0;
        page[PAGE - 2] = 0x00; page[PAGE - 1] = 0x30;
        job(batch + 16 + JOB, 2, BASE + last, PAGE, expected + last, page, check);
        job(batch + 16 + 2 * JOB, 3, BASE + last, PAGE, page, page, check);
        memcpy(expected + last, page, PAGE);
    } else memcpy(expected, before, part->size);
    write32(batch + 12, crc32(crc32(0, batch, 12), batch + 16, n * JOB));
    dct3_core_force_pc_cpsr(b.cpu, dct3_read32(b.cpu, 0), 0xd3, 0);
    for (unsigned i = 0; !b.finished && i < 150000; ++i) dct3_run(b.cpu, 1024);
    const uint8_t *r = sram + 0xe000;
    assert(dct3_read32(b.cpu, 0x8e000) == read32(r));
    if (!b.finished || read32(r + 12) != (unsigned)check)
        fprintf(stderr, "id=%08x dir=%d block=%06x want=%u got=%08x done=%d pc=%x\n",
                part->id, g.direct_a21, addr, check, read32(r + 12), b.finished, dct3_reg(b.cpu, 15));
    assert(b.finished && !b.cpu->illegal_count && !b.cpu->stub_count && !b.cpu->swi_count);
    assert(read32(r) == 0x43335231 && read32(r + 4) == read32(batch + 12));
    assert(read32(r + 12) == (unsigned)check && read32(r + 20) == crc32(0, r, 20));
    assert(!b.flash.busy && !b.flash.vpp && !b.flash.mode && ram[MUX] == 0x2f);
    assert(b.flash.erases == (check == SUCCESS) && b.flash.programs == (check == SUCCESS ? 2 : 0));
    assert(!memcmp(before, expected, part->size) && before[-1] == 0xac && before[part->size] == 0xdf);
    if (part->family == NOR_C3 && check != BAD_DEVICE) assert(b.flash.block_lock[block->index] == 1);
    free(expected);
    dct3_core_destroy(b.cpu);
}

int main(int argc, char **argv) {
    assert(argc == 4);
    char *suffix;
    uint32_t id = strtoul(argv[1], &suffix, 16);
    unsigned rev = NOR_REV_SERVICE;
    if (*suffix) {
        assert(*suffix == '@');
        for (rev = 1; rev < NOR_REV_COUNT; ++rev)
            if (!strcmp(suffix + 1, dct3_flash_revision_name(rev))) break;
        assert(rev < NOR_REV_COUNT);
    }
    const Dct3FlashPart *p = flash_guest_part(id, rev);
    assert(p && p->regions);
    unsigned direct = atoi(argv[3]);
    FlashGeometry g = { .base = BASE, .size = p->size, .direct_a21 = direct,
        .id_manufacturer = p->id >> 16, .id_device = (uint16_t)p->id, .revision = rev };
    /* Aim at the boot end, the larger irregular main sector and both
     * sides of A21. A separate unit suite covers every individual sector. */
    uint32_t edge = p->bottom ? 0 : p->size - 1u;
    if (direct) edge ^= BASE;
    FlashSector block;
    assert(flash_sector(&g, BASE + edge, &block));
    exercise(p, argv[2], &g, &block, BAD_LENGTH);
    exercise(p, argv[2], &g, &block, BAD_DEVICE);
    exercise(p, argv[2], &g, &block, STALE);
    exercise(p, argv[2], &g, &block, SUCCESS);
    assert(flash_sector(&g, BASE + (direct ? (edge ^ BASE) : p->size / 2), &block));
    exercise(p, argv[2], &g, &block, SUCCESS);
    printf("%s %s write, verify and 3 rejections PASS\n", argv[1], direct ? "direct" : "linear");
    return 0;
}
