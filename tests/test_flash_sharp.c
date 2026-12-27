#include "hw/flash/flash.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t mem[0x200000];
static const uint32_t mask = sizeof mem - 1u;

static void configure(FlashState *st) {
    FlashGeometry geo = { .size = sizeof mem, .id_manufacturer = 0x00b0,
        .id_device = 0x00ea, .protection.enabled = 1 };
    memset(geo.protection.bytes, 0xff, sizeof geo.protection.bytes);
    memset(mem, 0xff, sizeof mem);
    flash_init(st, &geo);
}

static void command(FlashState *st, uint32_t addr, uint16_t value) {
    flash_write(st, mem, mask, addr, value, 2);
}

static uint16_t identifier(FlashState *st, uint32_t addr) {
    command(st, 0, 0x90);
    return (uint16_t)flash_read(st, mem, mask, addr, 2, 0xffff);
}

static void lock_command(FlashState *st, uint32_t addr, uint16_t value) {
    command(st, 0, 0x60);
    command(st, addr, value);
}

static void finish(FlashState *st) {
    assert(st->busy && st->deadline > st->cycle);
    flash_advance_to(st, mem, mask, st->deadline);
    assert(!st->busy);
}

static void test_lh28f160bve_top(void) {
    FlashState st;
    FlashGeometry geo = { .size = sizeof mem, .id_manufacturer = 0x00b0,
                          .id_device = 0x0048 };
    assert(dct3_flash_top_boot_id_matches(sizeof mem, 0x00b00048));
    assert(!dct3_flash_top_boot_id_matches(sizeof mem, 0x00b00049));
    assert(!dct3_flash_top_boot_id_matches(0x100000, 0x00b00048));
    assert(!dct3_flash_top_boot_id_matches(0x400000, 0x00b00048));
    assert(!dct3_flash_top_boot_id_matches(sizeof mem, 0x00890048));
    assert(dct3_flash_top_boot_id_matches(sizeof mem, 0x00898890));
    assert(dct3_flash_top_boot_id_matches(sizeof mem, 0x008988c2));
    assert(!dct3_flash_top_boot_id_matches(sizeof mem, 0x008988c4));
    flash_init(&st, &geo);
    assert(identifier(&st, 0) == 0x00b0 && identifier(&st, 2) == 0x0048);
    command(&st, 0, 0xff);
    /* The last 64 KiB main block borders eight separate 8 KiB blocks. */
    memset(mem, 0, sizeof mem);
    command(&st, 0x1efffe, 0x20);
    command(&st, 0x1efffe, 0xd0);
    finish(&st);
    assert(mem[0x1dffff] == 0 && mem[0x1e0000] == 0xff &&
           mem[0x1effff] == 0xff && mem[0x1f0000] == 0);
    command(&st, 0x1f0000, 0x20);
    command(&st, 0x1f0000, 0xd0);
    finish(&st);
    assert(mem[0x1f0000] == 0xff && mem[0x1f1fff] == 0xff && mem[0x1f2000] == 0);
}

static void test_locks(void) {
    FlashState st;
    configure(&st);
    const uint32_t a = 0x10000, b = 0x1fa000;
    lock_command(&st, a, 0x01);
    assert(st.busy); /* 60/01 is a timed NV operation, unlike Intel C3. */
    assert(st.deadline == 56u * 13u);
    command(&st, b, 0xb0); /* lock configuration cannot be suspended */
    assert(st.busy && !st.suspend_cycle);
    flash_advance_to(&st, mem, mask, 56u * 13u - 1u);
    assert(st.busy);
    finish(&st);
    assert((identifier(&st, a + 4u) & 1u) && !(identifier(&st, b + 4u) & 1u));
    command(&st, 0, 0x50);
    command(&st, a, 0x40);
    command(&st, a, 0x1234);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u && !st.programs);
    command(&st, 0, 0x50);
    lock_command(&st, b, 0x01);
    finish(&st);
    lock_command(&st, a, 0xd0); /* Sharp clears ALL locks, not just block a. */
    assert(st.busy && st.deadline - st.cycle == 13000000u);
    finish(&st);
    assert(!(identifier(&st, a + 4u) & 1u) && !(identifier(&st, b + 4u) & 1u));
    lock_command(&st, b, 0x01);
    finish(&st);
    lock_command(&st, 0, 0xf1);
    assert(st.busy && st.deadline - st.cycle == 56u * 13u);
    finish(&st);
    assert(identifier(&st, 6) & 1u);
    lock_command(&st, b, 0xd0);
    assert(!st.busy && (st.sr & 0x22u) == 0x22u);
    command(&st, 0, 0x50);
    lock_command(&st, a, 0x01);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u);
    assert(flash_set_reset(&st, mem, mask, st.cycle, 1) == 0);
    assert(flash_set_reset(&st, mem, mask, st.cycle, 0) == 0);
    assert((identifier(&st, 6) & 1u) && (identifier(&st, b + 4u) & 1u));
    assert(!(identifier(&st, a + 4u) & 1u));
}

static void test_otp(void) {
    FlashState st;
    configure(&st);
    command(&st, 0, 0xc0);
    command(&st, 0x1ffe, 0x1234);
    assert(st.busy); /* customer OTP extends through word FFFh */
    finish(&st);
    assert(identifier(&st, 0x1ffe) == 0x1234);
    assert(flash_read(&st, mem, mask, 0x1ffe, 4, 0xffffffff) == 0x1234ffff);
    assert(flash_read(&st, mem, mask, 0x1ffe, 1, 0xff) == 0x12);
    assert(flash_read(&st, mem, mask, 0x1fff, 1, 0xff) == 0x34);
    assert(identifier(&st, 0x2000) == 0xffff);
    command(&st, 0, 0xc0);
    command(&st, 0x112, 0xabcd); /* first word beyond the old 18-byte fixture */
    finish(&st);
    command(&st, 0, 0xc0);
    command(&st, 0x100, 0xfffd); /* lock the entire customer area */
    finish(&st);
    command(&st, 0, 0xc0);
    command(&st, 0x112, 0x0000);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u);
    assert(identifier(&st, 0x112) == 0xabcd);
    command(&st, 0, 0x50);
    command(&st, 0, 0xc0);
    command(&st, 0x1ffe, 0x0000);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u);
    command(&st, 0, 0x50);
    command(&st, 0, 0xc0);
    command(&st, 0x102, 0x5678); /* independent factory-area lock bit */
    finish(&st);
    command(&st, 0, 0xc0);
    command(&st, 0x100, 0xfffc);
    finish(&st);
    assert(identifier(&st, 0x102) == 0x5678 && identifier(&st, 0x100) == 0xfffc);
    command(&st, 0, 0xc0);
    command(&st, 0x102, 0x0000);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u);
    assert(flash_set_reset(&st, mem, mask, st.cycle, 1) == 0);
    assert(flash_set_reset(&st, mem, mask, st.cycle, 0) == 0);
    assert(identifier(&st, 0x1ffe) == 0x1234 && identifier(&st, 0x100) == 0xfffc);
    command(&st, 0, 0xc0);
    command(&st, 0x2000, 0x0000);
    assert(!st.busy && (st.sr & 0x10u));
}

static void test_chip_erase(void) {
    FlashState st;
    configure(&st);
    st.geo.eeprom_base = 0x1fc000;
    memset(mem, 0, sizeof mem);
    command(&st, 0, 0xc0);
    command(&st, 0x10a, 0x1234);
    finish(&st);
    flash_set_wp(&st, 0);
    command(&st, 0, 0x30);
    command(&st, 0, 0xd0);
    assert(st.busy && st.deadline - st.cycle == 42u * 13000000u);
    uint64_t due = st.deadline;
    command(&st, 0, 0xb0); /* full-chip erase cannot be suspended */
    assert(!st.suspend_cycle);
    flash_advance_to(&st, mem, mask, due - 1u);
    assert(st.busy && mem[0] == 0);
    finish(&st);
    assert(mem[0] == 0xff && mem[0x10000] == 0xff && mem[0x1f8000] == 0xff);
    assert(mem[0x1fc000] == 0 && mem[sizeof mem - 1u] == 0);
    assert(!st.eeprom_generation); /* OTP and protected boot blocks */
    assert(identifier(&st, 0x10a) == 0x1234); /* full erase never touches OTP */
    lock_command(&st, 0x10000, 0x01);
    finish(&st);
    mem[0x10000] = 0;
    flash_set_wp(&st, 1);
    command(&st, 0, 0x30);
    command(&st, 0, 0xd0);
    finish(&st);
    assert(mem[0x10000] == 0 && mem[0x1fc000] == 0xff && mem[sizeof mem - 1u] == 0xff);
    uint32_t prior = st.eeprom_generation;
    assert(prior);
    memset(mem, 0xa5, sizeof mem);
    command(&st, 0, 0x30);
    command(&st, 0, 0xd0);
    assert(flash_set_reset(&st, mem, mask, st.cycle + 100u, 1) == 0);
    assert(st.eeprom_generation != prior); /* RP# invalidated settings */
    assert(mem[0] == 0 && mem[0x10000] == 0xa5);
    assert(flash_set_reset(&st, mem, mask, st.cycle, 0) == 0);
    flash_advance_to(&st, mem, mask, st.cycle + 42u * 13000000u);
    assert(mem[0] == 0 && mem[0x10000] == 0xa5 && !st.busy);
}

static void test_wp(void) {
    FlashState st;
    configure(&st);
    flash_set_wp(&st, 0);
    command(&st, 0x1fc000, 0x40);
    command(&st, 0x1fc000, 0x1234);
    assert(!st.busy && (st.sr & 0x12u) == 0x12u);
    command(&st, 0, 0x50);
    command(&st, 0x1fa000, 0x40);
    command(&st, 0x1fa000, 0x1234);
    finish(&st);
    assert(mem[0x1fa000] == 0x12 && mem[0x1fc000] == 0xff);
}

static void test_early_resuspend(void) {
    FlashState st;
    configure(&st);
    command(&st, 0, 0x20);
    command(&st, 0, 0xd0);
    flash_advance_to(&st, mem, mask, 100);
    command(&st, 0, 0xb0);
    flash_advance_to(&st, mem, mask, 308);
    assert(st.suspended);
    uint64_t remaining = st.remaining_cycles;
    for (unsigned n = 0; n < 3u; ++n) {
        uint64_t now = st.cycle;
        command(&st, 0, 0xd0);
        flash_advance_to(&st, mem, mask, now + 100u);
        command(&st, 0, 0xb0);
        flash_advance_to(&st, mem, mask, now + 308u);
        assert(st.suspended);
    }
    /* Section 12.5: repeated resume-to-suspend intervals below 600 us
     * cannot claim the normal erase duration. No pulse timing is inferred. */
    assert(st.remaining_cycles > remaining - 3u * 308u);
    command(&st, 0, 0xd0);
    finish(&st);
    assert(mem[0] == 0xff);
}

static uint16_t read_s3(FlashState *st, uint32_t address) {
    return (uint16_t)flash_read_at(st, mem, mask, st->cycle, address, 2);
}

static void configure_s3(FlashState *st) {
    FlashGeometry geo = { .size = sizeof mem, .id_manufacturer = 0xb0,
                          .id_device = 0xd0, .eeprom_base = 0x1f0000 };
    memset(mem, 0xff, sizeof mem);
    flash_init(st, &geo);
    assert(st->command_set == FLASH_COMMAND_SHARP_LRS13071 && !st->geo.protection.enabled);
}

static void buffer(FlashState *st, uint32_t addr, unsigned count, uint16_t first) {
    command(st, addr, 0xe8);
    assert(read_s3(st, addr) == 0x80);
    command(st, addr, count - 1);
    for (unsigned i = 0; i < count; ++i) command(st, addr + 2 * i, first + i);
    command(st, 0, 0xd0);
}

static void test_s3_buffers(void) {
    FlashState s;
    configure_s3(&s);
    command(&s, 0, 0x98);
    assert(read_s3(&s, 0x2a) == 0x31 && read_s3(&s, 0x54) == 5);
    assert(read_s3(&s, 0x62) == 'P' && read_s3(&s, 0x6c) == 15 &&
           read_s3(&s, 0x74) == 1 && read_s3(&s, 0x76) == 3);
    command(&s, 0, 0xb8);
    command(&s, 0, 2);
    buffer(&s, 0x1f0010, 16, 0x40);
    assert(s.busy && s.deadline == 2396 && s.eeprom_programs == 16);
    assert(!s.eeprom_generation);
    buffer(&s, 0x108, 2, 0x70);
    assert(s.s3.queued && s.programs == 16 && read_s3(&s, 0) == 0);
    command(&s, 0x110, 0xe8);
    assert(!read_s3(&s, 0) && !read_s3(&s, 1));
    FlashState coarse = s;
    flash_advance_to(&s, mem, mask, 2395);
    assert(!s.eeprom_generation);
    assert(mem[0x1f0010] == 0xff && mem[0x108] == 0xff);
    flash_advance_to(&s, mem, mask, 2396);
    uint32_t saved = s.eeprom_generation;
    assert(saved);
    assert(s.busy && s.deadline == 2696 && s.s3.sts_pulses == 1 && s.programs == 18);
    assert(mem[0x1f002f] == 0x4f && mem[0x108] == 0xff && !read_s3(&s, 0));
    command(&s, 0x110, 0xe8);
    assert(read_s3(&s, 0) == 0x80);
    command(&s, 0x110, 2);
    command(&s, 0x110, 0x1122);
    finish(&s); /* previous WSM completion between data cycles */
    assert(mem[0x109] == 0x70 && mem[0x10b] == 0x71);
    command(&s, 0x114, 0x5566);
    command(&s, 0x112, 0x3344);
    command(&s, 0, 0xd0);
    finish(&s);
    assert(!memcmp(mem + 0x110, "\x11\x22\x33\x44\x55\x66", 6));
    assert(s.s3.sts_pulses == 3 && s.eeprom_programs == 16);
    assert(s.eeprom_generation == saved); /* both subsequent buffers were code */
    memset(mem, 0xff, sizeof mem);
    flash_advance_to(&coarse, mem, mask, 4000);
    assert(!coarse.busy && !coarse.s3.queued && coarse.s3.sts_pulses == 2);
    assert(coarse.eeprom_generation == saved);
    assert(mem[0x1f002f] == 0x4f && mem[0x10b] == 0x71);

    /* Only the prefix up to the block edge is written. The queue is
     * discarded on failure and SR.4/SR.5 block E8 until clear status. */
    buffer(&s, 0xfffc, 3, 0x1234);
    buffer(&s, 0x120, 3, 0x5678);
    finish(&s);
    assert(!memcmp(mem + 0xfffc, "\x12\x34\x12\x35\xff\xff", 6));
    assert(mem[0x120] == 0xff && !s.s3.queued && read_s3(&s, 0) == 0xb0);
    command(&s, 0x120, 0xe8);
    assert(!read_s3(&s, 0));
    command(&s, 0, 0x50);
    command(&s, 0, 0xe8);
    command(&s, 0, 16);
    assert(read_s3(&s, 0) == 0xb0 && !s.busy);
    command(&s, 0, 0x50);
    command(&s, 0, 0xe8);
    command(&s, 0, 1);
    command(&s, 0, 0x1234);
    command(&s, 4, 0x5678);
    assert(read_s3(&s, 0) == 0xb0 && !s.busy && mem[0] == 0xff);
    command(&s, 0, 0x50);
    buffer(&s, 0, 4, 0x55);
    buffer(&s, 8, 4, 0x77);
    flash_set_vpp(&s, mem, mask, s.cycle, 0);
    finish(&s);
    assert(read_s3(&s, 0) == 0x98 && !s.s3.queued && !mem[7] && mem[8] == 0xff);
}

static void test_s3_protection(void) {
    FlashState s;
    configure_s3(&s);
    lock_command(&s, 0x10000, 0x01);
    assert(s.deadline == 288);
    finish(&s);
    assert(identifier(&s, 0x10004) == 1 && !identifier(&s, 4));
    buffer(&s, 0x10000, 1, 0x1234); /* WP# high overrides the lock */
    finish(&s);
    flash_set_wp(&s, 0);
    buffer(&s, 0x10000, 1, 0);
    assert(read_s3(&s, 0) == 0x92 && mem[0x10000] == 0x12);
    command(&s, 0, 0x50);
    lock_command(&s, 0, 0xd0);
    assert(read_s3(&s, 0) == 0xa2 && !s.busy && s.block_lock[1]);
    command(&s, 0, 0x50);
    command(&s, 0, 0x30);
    command(&s, 0, 0xd0);
    assert(s.deadline - s.cycle == 232700000);
    assert(!flash_set_reset(&s, mem, mask, s.cycle + 1, 1));
    assert(!flash_set_reset(&s, mem, mask, s.cycle, 0));
    assert(identifier(&s, 0x10004) == 1 && identifier(&s, 4) == 2);
    command(&s, 0, 0x98);
    assert(read_s3(&s, 0x1f0004) == 2 && !mem[0] && mem[0x10000] == 0x12);
    command(&s, 0, 0xb8);
    command(&s, 0, 1);
    command(&s, 0, 0x30);
    command(&s, 0, 0xd0);
    finish(&s);
    assert(identifier(&s, 4) == 0 && mem[0] == 0xff && mem[0x10000] == 0x12);
    flash_set_wp(&s, 1);
    command(&s, 0, 0x30);
    command(&s, 0, 0xd0);
    finish(&s);
    assert(mem[0x10000] == 0xff && s.block_lock[1]);
    lock_command(&s, 0, 1);
    finish(&s);
    lock_command(&s, 0, 0xd0);
    assert(s.deadline - s.cycle == 7280000);
    finish(&s);
    assert(!s.block_lock[0] && !s.block_lock[1] && s.s3.sts_pulses == 3);
    lock_command(&s, 0, 0xf1);
    assert(!s.busy && !s.sharp_permanent_lock && read_s3(&s, 0) == 0xb0);
}

static void test_s3_suspend(void) {
    FlashState s;
    configure_s3(&s);
    command(&s, 0, 0x20);
    command(&s, 0, 0xd0);
    assert(s.deadline == 7280000);
    command(&s, 0, 0xb0);
    assert(s.deadline == 202);
    finish(&s);
    assert(s.suspended && read_s3(&s, 0) == 0xc0);
    buffer(&s, 2, 1, 0);
    assert(!s.busy && s.suspended && read_s3(&s, 0) == 0xd0);
    command(&s, 0, 0x50);
    buffer(&s, 0x10000, 4, 0x80);
    command(&s, 0, 0xb0);
    assert(s.deadline - s.cycle == 94);
    finish(&s);
    assert(s.suspended && read_s3(&s, 0) == 0xc4 && mem[0x10000] == 0xff);
    command(&s, 0, 0xd0);
    finish(&s);
    assert(s.suspended && read_s3(&s, 0) == 0xc0 && mem[0x10001] == 0x80);
    buffer(&s, 0x20000, 2, 0x99);
    assert(!flash_set_reset(&s, mem, mask, s.cycle + 1, 1));
    assert(!flash_set_reset(&s, mem, mask, s.cycle, 0));
    assert(identifier(&s, 4) == 2 && identifier(&s, 0x20004) == 0);
    assert(mem[0x10001] == 0x80 && !mem[0x20000] && !mem[0x20003] && mem[0x20004] == 0xff);
    command(&s, 0, 0x20);
    command(&s, 0, 0xd0);
    finish(&s);
    assert(!identifier(&s, 4) && mem[0] == 0xff);
}

int main(int argc, char **argv) {
    if (argc == 1 || !strcmp(argv[1], "s3")) {
        test_s3_buffers();
        test_s3_protection();
        test_s3_suspend();
    }
    if (argc == 1 || !strcmp(argv[1], "top")) test_lh28f160bve_top();
    if (argc == 1 || !strcmp(argv[1], "lock")) test_locks();
    if (argc == 1 || !strcmp(argv[1], "otp")) test_otp();
    if (argc == 1 || !strcmp(argv[1], "erase")) test_chip_erase();
    if (argc == 1 || !strcmp(argv[1], "wp")) test_wp();
    if (argc == 1 || !strcmp(argv[1], "resume")) test_early_resuspend();
    puts("Sharp flash contracts PASS");
    return 0;
}
