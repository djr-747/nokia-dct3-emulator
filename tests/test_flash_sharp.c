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
    assert(identifier(&st, 0x10a) == 0x1234); /* full erase never touches OTP */
    lock_command(&st, 0x10000, 0x01);
    finish(&st);
    mem[0x10000] = 0;
    flash_set_wp(&st, 1);
    command(&st, 0, 0x30);
    command(&st, 0, 0xd0);
    finish(&st);
    assert(mem[0x10000] == 0 && mem[0x1fc000] == 0xff && mem[sizeof mem - 1u] == 0xff);
    memset(mem, 0xa5, sizeof mem);
    command(&st, 0, 0x30);
    command(&st, 0, 0xd0);
    assert(flash_set_reset(&st, mem, mask, st.cycle + 100u, 1) == 0);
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

int main(int argc, char **argv) {
    if (argc == 1 || !strcmp(argv[1], "top")) test_lh28f160bve_top();
    if (argc == 1 || !strcmp(argv[1], "lock")) test_locks();
    if (argc == 1 || !strcmp(argv[1], "otp")) test_otp();
    if (argc == 1 || !strcmp(argv[1], "erase")) test_chip_erase();
    if (argc == 1 || !strcmp(argv[1], "wp")) test_wp();
    if (argc == 1 || !strcmp(argv[1], "resume")) test_early_resuspend();
    puts("Sharp flash contracts PASS");
    return 0;
}
