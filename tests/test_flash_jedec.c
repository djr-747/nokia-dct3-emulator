/* X16 command streams use word addresses, operating on a CPU-order dump. */
#include "hw/flash/flash.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define BASE 0x200000u
#define MASK 0x7fffffu
static uint8_t bytes[MASK + 1];
static FlashState st;
static uint32_t a, b, sectors, chips;

static void put(uint32_t addr, uint16_t data) {
    flash_write(&st, bytes, MASK, addr, data, 2);
}
static uint32_t get(uint32_t addr) {
    unsigned word = ((unsigned)bytes[addr] << 8) | bytes[addr + 1];
    return flash_read(&st, bytes, MASK, addr, 2, word);
}
static void unlock(void) {
    put(a, 0xaa);
    put(b, 0x55);
}
static void enter(uint8_t cmd) {
    unlock();
    put(a, cmd);
}
static void erase(uint32_t address) {
    enter(0x80);
    unlock();
    put(address, 0x30);
}
static void program(uint32_t address, uint16_t word) {
    enter(0xa0);
    put(address, word);
}
static void tick(uint64_t cycle) {
    flash_advance_to(&st, bytes, MASK, cycle);
}

static void setup(uint32_t id, unsigned revision, unsigned direct) {
    const Dct3FlashPart *p = dct3_flash_part(id);
    assert(p && (p->family == NOR_AMD || p->family == NOR_ATMEL));
    FlashGeometry g = {
        .base = BASE, .size = p->size, .eeprom_base = BASE + p->size - 0x10000,
        .id_manufacturer = id >> 16, .id_device = (uint16_t)id,
        .direct_a21 = direct, .revision = revision,
        .main_erase_cycles = 900, .param_erase_cycles = 80, .program_cycles = 20
    };
    flash_init(&st, &g);
    assert(st.command_set == FLASH_COMMAND_JEDEC);
    int wide = p->shape == NOR_MAP_ATMEL8192 || revision == NOR_REV_16X4;
    a = BASE + 2 * (wide ? 0x5555 : 0x555);
    b = BASE + 2 * (wide ? 0x2aaa : 0x2aa);
}

static void finish(uint32_t addr, unsigned expected) {
    uint64_t deadline = st.deadline;
    assert(st.busy && deadline > st.cycle);
    for (int i = 0; i < 4; i++) {
        uint32_t v = get(addr);
        assert(((v ^ expected) & 0x80) && !(v & 0x20));
        assert((v ^ get(addr)) == 0x40);
    }
    uint32_t pair = flash_read(&st, bytes, MASK, addr, 4, 0);
    assert(((pair >> 16) ^ (pair & 0xffff)) == 0x40);
    assert(flash_read(&st, bytes, MASK, addr, 1, 0xff) == 0);
    assert((flash_read(&st, bytes, MASK, addr + 1, 1, 0) ^ expected) & 0x80);
    put(BASE, 0xf0); /* software reset cannot complete or abort a busy device */
    assert(st.deadline == deadline && st.busy);
    tick(deadline - 1);
    assert(st.busy);
    assert(flash_read_at(&st, bytes, MASK, deadline, addr, 2) == expected);
    assert(!st.busy && !st.mode && get(addr) == expected);
}

static void invalid_sequences(void) {
    bytes[BASE] = 0x12;
    bytes[BASE + 1] = 0x34;
    put(BASE, 0x90);
    assert(get(BASE) == 0x1234); /* no bare Intel probe */
    put(BASE, 0x20);
    put(BASE, 0xd0);
    put(BASE, 0x40);
    put(BASE, 0);
    put(a, 0xaa);
    put(b + 2, 0x55);
    put(a, 0x90);
    put(a, 0xaa);
    flash_write(&st, bytes, MASK, b, 0x55, 1);
    put(a, 0x90);
    unlock();
    put(a + 2, 0x90);
    enter(0x80);
    put(BASE, 0x30);
    enter(0x80);
    unlock();
    put(BASE, 0x10);
    program(BASE + 1, 0x1234);
    program(BASE + st.geo.size, 0);
    put(BASE + 0xaaa, 0xaa);
    put(BASE + 0x554, 0x55);
    put(BASE + 0xaaa, 0x90);
    if (a != BASE + 0xaaa) assert(get(BASE) == 0x1234);
    put(BASE, 0xf0);
    assert(!st.busy && !st.mode && !st.jedec_step && !st.programs && !st.erases);
    assert(get(BASE) == 0x1234);
}

static void test_part(uint32_t id, unsigned revision, unsigned direct, unsigned expected) {
    setup(id, revision, direct);
    invalid_sequences();
    enter(0x90);
    assert(get(BASE) == (id >> 16) && get(BASE + 2) == (id & 0xffff));
    assert(flash_read(&st, bytes, MASK, BASE, 4, 0x9876) == id);
    for (int i = 0; i < 4; i++)
        assert(flash_read(&st, bytes, MASK, BASE + i, 1, 0) == ((id >> (8 * (3 - i))) & 0xff));
    uint32_t mask;
    assert(flash_fetch_words(&st, &mask) && mask == 511);
    put(BASE, 0xf0);
    assert(!flash_fetch_words(&st, &mask));
    assert(get(BASE) == 0x1234);
    unsigned index = 0;
    for (uint32_t offset = 0; offset < st.geo.size; index++) {
        FlashSector s;
        uint32_t lo = BASE + offset;
        assert(flash_sector(&st.geo, lo, &s) && s.start == lo && s.size);
        uint32_t hi = lo + s.size;
        memset(bytes + lo, 0, s.size);
        bytes[lo - 1] = 0x5a;
        bytes[hi] = 0xa5;
        uint32_t saved = st.eeprom_generation;
        erase(hi - 2);
        assert(st.pending_addr == lo && st.pending_size == s.size);
        assert(st.deadline - st.cycle == (s.parameter ? 80u : 900u));
        assert(bytes[lo] == 0 && bytes[hi - 1] == 0 && st.eeprom_generation == saved);
        finish(lo, 0xffff);
        /* Persistence uses CPU order even on a direct A21 board. */
        assert((st.eeprom_generation != saved) == (hi > st.geo.eeprom_base));
        saved = st.eeprom_generation;
        assert(bytes[hi - 1] == 0xff && bytes[lo + s.size / 2] == 0xff);
        assert(bytes[lo - 1] == 0x5a && bytes[hi] == 0xa5);
        program(hi - 2, 0x00f0); /* reset byte is data in this cycle */
        assert(st.eeprom_generation == saved);
        assert(st.deadline - st.cycle == 20 && bytes[hi - 1] == 0xff);
        finish(hi - 2, 0x00f0);
        assert((st.eeprom_generation != saved) == (hi - 2 >= st.geo.eeprom_base));
        saved = st.eeprom_generation;
        program(lo, 0x5a01);
        finish(lo, 0x5a01);
        assert((st.eeprom_generation != saved) == (lo >= st.geo.eeprom_base));
        assert(bytes[lo - 1] == 0x5a && bytes[hi] == 0xa5);
        offset += s.size;
    }
    if (expected) assert(index == expected);
    assert(st.erases == index && st.programs == 2 * index);
    sectors += index;
    chips++;
}

static void reset_and_faults(void) {
    setup(0x0001225b, 0, 0);
    memset(bytes + BASE, 0xff, st.geo.size);
    flash_set_vpp(&st, bytes, MASK, st.cycle, 0);
    program(BASE, 0x0000);
    assert(!st.busy && (get(BASE) & 0xa0) == 0xa0);
    flash_set_vpp(&st, bytes, MASK, st.cycle, 1);
    /* Latched DQ5 prevents accepting an unrelated command until F0. */
    erase(BASE);
    assert(!st.busy && get(BASE) == 0xa0);
    put(BASE, 0xf0);
    assert(get(BASE) == 0xffff);
    program(BASE, 0x1200);
    finish(BASE, 0x1200);
    program(BASE, 0xffff);
    tick(st.deadline);
    assert(!st.busy && (get(BASE) & 0xa0) == 0x20);
    put(BASE, 0xf0);
    assert(get(BASE) == 0x1200);
    st.block_lock[0] = 1;
    enter(0x90);
    assert(get(BASE + 4) == 1);
    put(BASE, 0xf0);
    erase(BASE);
    assert(!st.busy && get(BASE) == 0x20);
    put(BASE, 0xf0);
    bytes[BASE - 1] = bytes[BASE + st.geo.size] = 0x78;
    bytes[BASE + 0x4000] = bytes[BASE + st.geo.size - 1] = 0;
    uint32_t saved = st.eeprom_generation;
    enter(0x80);
    unlock();
    put(a, 0x10);
    assert(st.busy && st.eeprom_generation == saved);
    tick(st.deadline);
    assert(st.eeprom_generation != saved);
    assert(get(BASE) == 0x1200 && bytes[BASE + 0x4000] == 0xff);
    assert(bytes[BASE + st.geo.size - 1] == 0xff);
    assert(bytes[BASE - 1] == 0x78 && bytes[BASE + st.geo.size] == 0x78);
    put(a, 0xaa);
    assert(!flash_set_reset(&st, bytes, MASK, st.cycle, 1));
    assert(!flash_set_reset(&st, bytes, MASK, st.cycle, 0));
    put(b, 0x55);
    put(a, 0x90);
    assert(!st.mode && get(BASE) == 0x1200 && st.block_lock[0]);
    program(BASE + 0x4000, 0xabcd);
    assert(!flash_set_reset(&st, bytes, MASK, st.deadline - 1, 1));
    assert(!flash_set_reset(&st, bytes, MASK, st.cycle, 0));
    assert(!st.busy && !st.mode && get(BASE + 0x4000) == 0);
    assert(st.interrupted_operations == 1 && get(BASE + 0x4002) == 0xffff);
    erase(BASE + 0x4000);
    flash_set_vpp(&st, bytes, MASK, st.deadline - 1, 0);
    tick(st.deadline);
    assert((get(BASE + 0x4000) & 0xa0) == 0x20);
    assert(st.interrupted_operations == 2);
    put(BASE, 0xf0);
    assert(get(BASE + 0x4000) == 0 && get(BASE + 0x6000) == 0xffff);
}

static void atmel_revisions(void) {
    for (unsigned top = 0; top <= 1; ++top) {
        unsigned id = top ? 0x001f00c2 : 0x001f00c0;
        uint32_t split = BASE + (top ? 0x1e8000 : 0x18000);
        FlashSector s;
        test_part(id, NOR_REV_16X4, 0, 40);
        assert(flash_sector(&st.geo, split, &s) && s.start == split && s.size == 32768);
        test_part(id, NOR_REV_16X4A, 0, 39);
        assert(flash_sector(&st.geo, split, &s) && s.start == split - 32768 && s.size == 65536);

        id = top ? 0x001f00a3 : 0x001f00a0;
        test_part(id, NOR_REV_8192A, 0, 4);
        uint32_t boot = BASE + (top ? 0xfc000 : 0);
        uint32_t main = BASE + (top ? 0 : 0xc000);
        uint32_t param = BASE + (top ? 0xfa000 : 0x4000);
        assert(flash_sector(&st.geo, main, &s) && s.size == 992u * 1024);
        assert(flash_sector(&st.geo, param, &s) && s.size == 8192);
        setup(id, NOR_REV_8192, 0);
        assert(flash_sector(&st.geo, main, &s) && s.size == 976u * 1024);
        assert(flash_sector(&st.geo, param, &s) && s.size == 16384);
        /* Isolate the top boot range, including a coupled main erase. */
        st.geo.eeprom_base = BASE + 0xfc000;
        memset(bytes + BASE, 0, st.geo.size);
        erase(main);
        finish(main, 0xffff);
        assert(st.eeprom_generation);
        assert(get(boot) == 0xffff && get(param) == 0);
        memset(bytes + BASE, 0, st.geo.size);
        erase(boot);
        finish(boot, 0xffff);
        assert(get(main) == 0xffff && get(param) == 0);
        assert(flash_sector(&st.geo, boot, &s));
        st.block_lock[s.index] = 1;
        memset(bytes + BASE, 0, st.geo.size);
        uint32_t prior = st.eeprom_generation;
        erase(main);
        finish(main, 0xffff);
        assert((st.eeprom_generation == prior) == top);
        assert(get(boot) == 0 && get(param) == 0);
    }
}

int main(void) {
    unsigned count = 0;
    for (unsigned i = 0; i < DCT3_NOR_COUNT; ++i) {
        const Dct3FlashPart *p = dct3_flash_part_at(i);
        if (p->family != NOR_AMD && p->family != NOR_ATMEL) continue;
        test_part(p->id, 0, 0, 0);
        if (p->size == 0x400000) test_part(p->id, 0, 1, 0);
        count++;
    }
    assert(count == 13);
    atmel_revisions();
    reset_and_faults();
    printf("JEDEC NOR: %u parts, %u chip and map cases, %u sectors PASS\n", count, chips, sectors);
    return 0;
}
