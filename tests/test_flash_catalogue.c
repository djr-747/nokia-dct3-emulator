/* Service part coverage without proprietary firmware or a second checkout. */
#include "hw/flash/flash.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define BASE 0x200000u
#define MASK 0x7fffffu
static uint8_t mem[MASK + 1u];

static void put(FlashState *st, uint32_t addr, uint16_t data) {
    flash_write(st, mem, MASK, addr, data, 2);
}

static unsigned get(FlashState *st, uint32_t addr) {
    unsigned word = ((unsigned)mem[addr] << 8) | mem[addr + 1u];
    return flash_read(st, mem, MASK, addr, 2, word);
}

static void finish(FlashState *st) {
    assert(st->busy && st->deadline > st->cycle);
    uint64_t end = st->deadline;
    for (unsigned i = 0; i < 7; ++i) assert(!(get(st, BASE) & 0x80));
    assert(st->deadline == end);
    flash_advance_to(st, mem, MASK, end - 1);
    assert(st->busy);
    flash_advance_to(st, mem, MASK, end);
    assert(!st->busy && get(st, BASE) == 0x80);
}

static FlashGeometry geometry(const Dct3FlashPart *p, int direct) {
    return (FlashGeometry){
        .base = BASE, .size = p->size, .eeprom_base = BASE + p->size - 0x10000,
        .id_manufacturer = p->id >> 16, .id_device = (uint16_t)p->id,
        .direct_a21 = direct, .program_cycles = 10, .main_erase_cycles = 200,
        .param_program_cycles = 9, .param_erase_cycles = 100
    };
}

static void check_cfi(FlashState *st, const Dct3FlashPart *p) {
    put(st, BASE + 0xaa, 0x98);
    int s3 = p->id == 0x00b000d0;
    if (p->family != NOR_C3 && p->family != NOR_ST && !s3) {
        assert(st->mode == 0);
        return;
    }
    assert(st->mode == 3);
    assert(get(st, BASE + 0x20) == 'Q' && get(st, BASE + 0x22) == 'R' &&
           get(st, BASE + 0x24) == 'Y' && get(st, BASE + 0x26) == (s3 ? 1 : 3));
    assert((1u << get(st, BASE + 0x4e)) == p->size);
    assert(get(st, BASE + 0x50) == (s3 ? 2 : 1) && get(st, BASE + 0x58) == p->regions);
    for (unsigned i = 0; i < p->regions; ++i) {
        uint32_t off = BASE + 0x5a + i * 8;
        assert(1 + get(st, off) + 256 * get(st, off + 2) == p->region[i].count);
        assert(get(st, off + 4) + 256 * get(st, off + 6) == 4u * p->region[i].kib);
    }
    put(st, BASE, 0xff);
}

static void intel_sector(FlashState *st, const FlashSector *s) {
    uint32_t lo = s->start, hi = lo + s->size;
    uint32_t addr = hi - 2;
    if (st->command_set == FLASH_COMMAND_C3) {
        put(st, lo, 0x90);
        assert(get(st, lo + 4) == 1);
        put(st, lo, 0x60);
        put(st, lo, 0xd0);
        put(st, lo, 0x90);
        assert(!get(st, lo + 4) && !st->block_lock[s->index]);
    }
    put(st, BASE, 0xff);
    memset(mem + lo, 0, s->size);
    mem[lo - 1] = 0x11;
    mem[hi] = 0x22;
    put(st, addr, 0x20);
    put(st, addr, 0xd0);
    assert(st->pending_addr == lo && st->pending_size == s->size);
    assert(st->deadline - st->cycle == (s->parameter ? 100u : 200u));
    assert(!mem[lo] && !mem[hi - 1]);
    finish(st);
    assert(mem[lo - 1] == 0x11 && mem[hi] == 0x22);
    assert(mem[lo] == 0xff && mem[lo + s->size / 2] == 0xff && mem[hi - 1] == 0xff);
    put(st, addr, 0x40);
    put(st, addr, 0x1ac5);
    assert(st->deadline - st->cycle == (s->parameter ? 9u : 10u));
    assert(mem[addr] == 0xff && mem[addr + 1] == 0xff);
    finish(st);
    put(st, BASE, 0xff);
    assert(get(st, addr) == 0x1ac5 && mem[hi] == 0x22);
    /* An attempt to set programmed bits never changes a zero back to one. */
    put(st, addr, 0x40);
    put(st, addr, 0xffff);
    flash_advance_to(st, mem, MASK, st->deadline);
    put(st, BASE, 0x50);
    put(st, BASE, 0xff);
    assert(get(st, addr) == 0x1ac5 && mem[lo - 1] == 0x11 && mem[hi] == 0x22);
    if (st->command_set == FLASH_COMMAND_B3) {
        flash_set_wp(st, 0);
        put(st, addr, 0x20);
        put(st, addr, 0xd0);
        if (s->wp) {
            assert(!st->busy && (get(st, addr) & 0x22) == 0x22);
            put(st, BASE, 0x50);
        } else finish(st);
        flash_set_wp(st, 1);
    }
}

static void readonly(FlashState *st) {
    assert(st->command_set == FLASH_COMMAND_ARRAY);
    mem[BASE] = 0x31;
    put(st, BASE, 0x40);
    put(st, BASE, 0);
    put(st, BASE, 0x20);
    put(st, BASE, 0xd0);
    put(st, BASE, 0x60);
    put(st, BASE, 0xd0);
    flash_advance_to(st, mem, MASK, 10000000);
    assert(!st->programs && !st->erases && !st->busy && mem[BASE] == 0x31);
}

static unsigned exercise(const Dct3FlashPart *p, unsigned revision, int direct) {
    FlashGeometry g = geometry(p, direct);
    g.revision = revision;
    FlashState st;
    flash_init(&st, &g);
    FlashSector s;
    assert(!flash_sector(&g, BASE - 1u, &s));
    assert(!flash_sector(&g, BASE + p->size, &s));
    int jedec = p->family == NOR_AMD || p->family == NOR_ATMEL;
    if (!jedec) {
        put(&st, BASE, 0x90);
        assert(flash_read(&st, mem, MASK, BASE, 4, 0) == p->id);
        assert(get(&st, BASE) == p->id >> 16 && get(&st, BASE + 2) == (uint16_t)p->id);
        for (unsigned i = 0; i < 4; ++i)
            assert(flash_read(&st, mem, MASK, BASE + i, 1, 0) ==
                   ((p->id >> (8 * (3 - i))) & 0xffu));
        put(&st, BASE, 0xff);
        check_cfi(&st, p);
    }
    if (!p->regions) {
        assert(!flash_sector(&g, BASE, &s));
        readonly(&st);
        return 0;
    }
    if (!jedec) {
        assert(st.command_set != FLASH_COMMAND_ARRAY);
        put(&st, BASE, 0x20);
        put(&st, BASE, 0x99);
        assert(!st.busy && (get(&st, BASE) & 0x30) == 0x30);
        put(&st, BASE, 0x50);
        flash_set_vpp(&st, mem, MASK, 0, 0);
        put(&st, BASE, 0x40);
        put(&st, BASE, 0);
        assert(!st.busy && (get(&st, BASE) & 0x18) == 0x18);
        put(&st, BASE, 0x50);
        flash_set_vpp(&st, mem, MASK, 0, 1);
    }
    unsigned index = 0;
    uint32_t off = 0;
    for (unsigned r = 0; r < p->regions; ++r) {
        unsigned bytes = p->region[r].kib * 1024u;
        for (unsigned n = 0; n < p->region[r].count; ++n, ++index, off += bytes) {
            uint32_t first = BASE + (direct ? off ^ BASE : off);
            assert(flash_sector(&g, first + bytes - 1, &s));
            assert(s.start == first && s.size == bytes && s.index == index &&
                   s.offset == off && s.region == r);
            assert(flash_sector(&g, first, &s) && s.start == first && s.index == index);
            if (p->shape == NOR_MAP_PARAM)
                assert(s.wp == (p->bottom ? off < 0x4000 : off >= p->size - 0x4000));
            if (!jedec) intel_sector(&st, &s);
        }
    }
    assert(off == p->size);
    return index;
}

static void sharp_lrs1360c(void) {
    FlashState st;
    const Dct3FlashPart *p = flash_guest_part(0x00b000e8, 0);
    FlashGeometry g = geometry(p, 0);
    g.program_cycles = g.param_program_cycles = g.main_erase_cycles = g.param_erase_cycles = 0;
    g.protection.enabled = 1; /* a stale OTP image must never add C0h */
    flash_init(&st, &g);
    assert(st.command_set == FLASH_COMMAND_SHARP_LRS1360C);
    assert(st.geo.program_cycles == 429 && st.geo.param_program_cycles == 468);
    assert(st.geo.main_erase_cycles == 15600000 && st.geo.param_erase_cycles == 7800000);
    assert(!st.geo.protection.enabled);
    put(&st, BASE, 0x90);
    assert(get(&st, BASE + 6) == 0 && get(&st, BASE + 0x100) == 0xffff);
    put(&st, BASE, 0xc0);
    assert(!st.pr_prog && !st.busy);
    put(&st, BASE, 0x60);
    put(&st, BASE, 1);
    assert(st.deadline - st.cycle == 728);
    finish(&st);
    put(&st, BASE, 0x60);
    put(&st, BASE + 65536, 1);
    finish(&st);
    assert(flash_set_reset(&st, mem, MASK, st.cycle, 1) == 0);
    assert(flash_set_reset(&st, mem, MASK, st.cycle, 0) == 0);
    put(&st, BASE, 0x90);
    assert(get(&st, BASE + 4) == 1 && get(&st, BASE + 65540) == 1);
    put(&st, BASE, 0x60);
    put(&st, BASE, 0xd0); /* all lock bits */
    assert(st.deadline - st.cycle == 13000000);
    finish(&st);
    assert(!st.block_lock[0] && !st.block_lock[1]);
    put(&st, BASE, 0x20);
    put(&st, BASE, 0xd0);
    put(&st, BASE, 0xb0);
    flash_advance_to(&st, mem, MASK, st.deadline);
    assert(st.suspended);
    put(&st, BASE, 0xd0);
    assert(st.erase_resume_deadline - st.cycle == 195000); /* 15 ms */
    put(&st, BASE, 0xb0);
    flash_advance_to(&st, mem, MASK, st.deadline);
    assert(st.suspended);
    put(&st, BASE, 0xd0);
    finish(&st);

    put(&st, BASE, 0x60);
    put(&st, BASE, 1);
    finish(&st);
    put(&st, BASE, 0x60);
    put(&st, BASE, 0xf1);
    finish(&st);
    put(&st, BASE, 0x90);
    assert(get(&st, BASE + 6) == 1);
    put(&st, BASE, 0x60);
    put(&st, BASE, 0xd0);
    assert(!st.busy && (get(&st, BASE) & 0x22) == 0x22);
    put(&st, BASE, 0x50);
    flash_set_wp(&st, 0);
    memset(mem + BASE, 0, g.size);
    put(&st, BASE, 0x30);
    put(&st, BASE, 0xd0);
    assert(st.deadline - st.cycle == 546000000);
    finish(&st);
    assert(!mem[BASE] && mem[BASE + 65536] == 0xff);
    assert(!mem[BASE + g.size - 1] && mem[BASE + g.size - 0x4001] == 0xff);
}

static void extended_parts(void) {
    /* An explicit package resolves competing published maps. A bare
     * service ID only permits identification when the map is ambiguous. */
    assert(!flash_guest_part(0x00b00060, 0)->regions);
    assert(!flash_guest_part(0x80898896, 0)->regions);
    assert(!flash_guest_part(0x00b00061, 0)->regions);
    const Dct3FlashPart *legacy = flash_guest_part(0x00b00061, NOR_REV_ALIAS_8893);
    assert(legacy->bottom && exercise(legacy, NOR_REV_ALIAS_8893, 0) == 23);
    assert(!flash_guest_part(0x00b00068, NOR_REV_LRS1321));
    assert(!flash_guest_part(0x00b00060, NOR_REV_28F320B3));
    for (unsigned rev = NOR_REV_LRS1319; rev <= NOR_REV_LRS1321; ++rev) {
        const Dct3FlashPart *p = flash_guest_part(0x00b00060, rev);
        assert(p->bottom == (rev == NOR_REV_LRS1321));
        assert(exercise(p, rev, 0) == 23);
    }
    const Dct3FlashPart *alt = flash_guest_part(0x80898896, NOR_REV_28F320B3);
    assert(exercise(alt, NOR_REV_28F320B3, 0) == 71);
    assert(exercise(alt, NOR_REV_28F320B3, 1) == 71);
    assert(flash_guest_part(0x00b0004a, 0)->region[0].count == 15);
    assert(flash_guest_part(0x00b00068, 0)->region[0].count == 31);
    assert(flash_guest_part(0x00b000e8, 0)->region[0].count == 31);
    const uint32_t sharp_ids[] = {0x00b0004a, 0x00b00060, 0x00b00060, 0x00b00068};
    const unsigned revs[] = {0, NOR_REV_LRS1319, NOR_REV_LRS1321, 0};
    for (size_t i = 0; i < sizeof(sharp_ids) / sizeof(sharp_ids[0]); i++) {
        const Dct3FlashPart *p = flash_guest_part(sharp_ids[i], revs[i]);
        FlashGeometry g = {.base = BASE, .size = p->size, .revision = revs[i],
                           .id_manufacturer = 0xb0, .id_device = (uint16_t)p->id};
        FlashState st;
        flash_init(&st, &g);
        assert(st.command_set == FLASH_COMMAND_B3);
        int large = g.id_device == 0x68;
        assert(st.geo.program_cycles == (large ? 715u : 580u));
        assert(st.geo.param_program_cycles == (large ? 780u : 597u));
        assert(st.geo.main_erase_cycles == (large ? 15600000u : 14820000u));
        assert(st.geo.param_erase_cycles == (large ? 6500000u : 4940000u));
        assert(st.geo.suspend_cycles == (large ? 98u : 91u));
        assert(st.geo.erase_suspend_cycles == (large ? 251u : 234u));
        put(&st, BASE, 0x60);
        put(&st, BASE, 0x30);
        assert(!st.lock_setup && !st.erase && !st.busy);
    }
    sharp_lrs1360c();
}

static void check_device_pairing(const Dct3FlashPart *part) {
    FlashGeometry geo = geometry(part, 0);
    FlashState a, b;
    flash_init(&a, &geo);
    flash_init(&b, &geo);
    b.block_lock[0] ^= 1;
    b.geo.protection.bytes[10] ^= 1;
    b.wp_high ^= 1;
    b.busy = 1;
    assert(flash_same_device(&a, &b));

    for (unsigned i = 0; i < DCT3_NOR_COUNT; ++i) {
        const Dct3FlashPart *other = dct3_flash_part_at(i);
        FlashGeometry other_geo = geometry(other, 0);
        flash_init(&b, &other_geo);
        assert(flash_same_device(&a, &b) == (other->id == part->id));
    }
    b = a;
    b.geo.eeprom_base += 2;
    assert(!flash_same_device(&a, &b));
    b = a;
    ++b.geo.param_program_cycles;
    assert(!flash_same_device(&a, &b));
    b = a;
    b.command_set ^= 1;
    assert(!flash_same_device(&a, &b));
}

int main(void) {
    assert(DCT3_NOR_ID(0x8089, 0x8896) == 0x80898896u);
    assert(DCT3_NOR_ID(0x001f, 0x00a3) == 0x001f00a3u);
    unsigned writable = 0, sectors = 0, legacy = 0, intel = 0;
    for (unsigned i = 0; i < DCT3_NOR_COUNT; ++i) {
        const Dct3FlashPart *p = dct3_flash_part_at(i);
        assert(p && dct3_flash_part(p->id) == p);
        if (i) assert(dct3_flash_part_at(i - 1u)->id < p->id);
        writable += !!p->regions;
        legacy += p->d3fp1_writer;
        intel += p->regions && p->family != NOR_AMD && p->family != NOR_ATMEL;
        const Dct3FlashPart *guest = flash_guest_part(p->id, 0);
        assert(guest && p->size == guest->size && guest->id == p->id);
        if (!p->regions) assert(!guest->d3fp1_writer);
        check_device_pairing(guest);
        sectors += exercise(guest, 0, 0);
        if (p->size == 0x400000u) sectors += exercise(guest, 0, 1);
    }
    assert(!dct3_flash_part_at(DCT3_NOR_COUNT) && !dct3_flash_part(0x000088c4));
    assert(DCT3_NOR_COUNT == 58 && writable == 50 && legacy == 8 && intel == 37);
    extended_parts();
    FlashState unknown;
    FlashGeometry mismatch = {.size = 0x200000, .base = BASE, .id_manufacturer = 0x89,
                              .id_device = 0x88c4};
    flash_init(&unknown, &mismatch);
    readonly(&unknown);
    FlashSector sector;
    assert(!flash_sector(&mismatch, BASE, &sector));
    mismatch.id_device = 0xffff;
    flash_init(&unknown, &mismatch);
    readonly(&unknown);
    assert(!flash_sector(&mismatch, BASE, &sector));
    mismatch.id_device = 0x8890;
    mismatch.direct_a21 = 1;
    assert(!flash_sector(&mismatch, BASE, &sector));
    mismatch.direct_a21 = 0;
    mismatch.base = UINT32_MAX - 0x1000;
    assert(!flash_sector(&mismatch, mismatch.base, &sector));
    mismatch.base = BASE;
    flash_init(&unknown, &mismatch);
    mem[BASE + mismatch.size] = 0xa5;
    mem[BASE + mismatch.size - 1] = 0xee;
    put(&unknown, BASE, 0x40);
    put(&unknown, BASE + mismatch.size - 1u, 0);
    assert(!unknown.busy && (get(&unknown, BASE) & 0x10));
    put(&unknown, BASE, 0x50);
    put(&unknown, BASE, 0x20);
    put(&unknown, BASE + mismatch.size, 0xd0);
    assert(!unknown.busy && (get(&unknown, BASE) & 0x20));
    assert(mem[BASE + mismatch.size] == 0xa5 && mem[BASE + mismatch.size - 1] == 0xee);
    printf("NOR catalogue: %u IDs, %u guest sectors, %u Intel-style service parts PASS\n",
           DCT3_NOR_COUNT, sectors, intel);
    return 0;
}
