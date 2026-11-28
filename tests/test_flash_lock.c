#include "hw/flash/flash.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t mem[0x400000];
static const uint32_t mask = sizeof mem - 1u;

static void configure(FlashState *st) {
    FlashGeometry geo = {
        .size = sizeof mem, .eeprom_base = 0x370000,
        .id_manufacturer = 0x0089, .id_device = 0x88c4,
        .program_cycles = 100, .main_erase_cycles = 1000,
        .param_erase_cycles = 500, .suspend_cycles = 7
    };
    memset(mem, 0xff, sizeof mem);
    flash_init(st, &geo);
}

static void lock_command(FlashState *st, uint32_t addr, uint16_t cmd) {
    flash_write(st, mem, mask, 0x1fff00, 0x60, 2);
    flash_write(st, mem, mask, addr, cmd, 2);
}

static uint16_t lock_status(FlashState *st, uint32_t block) {
    flash_write(st, mem, mask, 0, 0x90, 2);
    return (uint16_t)flash_read(st, mem, mask, block + 4u, 2, 0xffff);
}

static void test_unlock_during_suspended_erase(void) {
    FlashState st;
    const uint32_t parent = 0x10000, child = 0x3fe000;
    configure(&st);
    lock_command(&st, parent, 0xd0);
    mem[parent] = 0;
    flash_write(&st, mem, mask, parent, 0x20, 2);
    flash_write(&st, mem, mask, parent, 0xd0, 2);
    assert(st.busy && st.deadline == 1000);
    flash_advance_to(&st, mem, mask, 100);
    flash_write(&st, mem, mask, 0x1fff00, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 107);
    assert(st.suspended && !st.busy && st.remaining_cycles == 893);

    /* The actual MCU sequence locks the erased block, then unlocks and
     * programs a different block while the parent erase is suspended.
     * 60/D0 is an unlock confirmation, not an erase-resume request. */
    lock_command(&st, parent, 0x01);
    lock_command(&st, child, 0xd0);
    assert(st.suspended && !st.busy && !st.deadline);
    assert(st.remaining_cycles == 893 && st.pending_addr == parent);
    flash_write(&st, mem, mask, 0x1fff00, 0x50, 2);
    assert(flash_read(&st, mem, mask, 0, 2, 0) == 0xc0);
    flash_write(&st, mem, mask, child, 0x40, 2);
    flash_write(&st, mem, mask, child, 0x1234, 2);
    assert(st.busy && st.suspended_erase.valid);
    flash_advance_to(&st, mem, mask, 207);
    assert(mem[child] == 0x12 && mem[child + 1] == 0x34);
    assert(st.suspended && st.pending_addr == parent && !st.deadline);
    assert(st.remaining_cycles == 893 && mem[parent] == 0);

    /* Locking the parent during suspend does not cancel an already
     * admitted erase. Only a later bare D0 resumes that operation. */
    flash_write(&st, mem, mask, 0x1fff00, 0xd0, 2);
    assert(st.busy && st.deadline == 1100);
    flash_advance_to(&st, mem, mask, 1100);
    assert(mem[parent] == 0xff && !st.pending_kind);
    assert(mem[child] == 0x12 && lock_status(&st, parent) == 1);
    assert(lock_status(&st, child) == 0);
}

static void test_lock_lifecycle_and_wp(void) {
    FlashState st;
    const uint32_t a = 0x10000, b = 0x3fe000;
    configure(&st);
    assert(lock_status(&st, a) == 1 && lock_status(&st, b) == 1);
    flash_write(&st, mem, mask, a, 0x40, 2);
    flash_write(&st, mem, mask, a, 0x1234, 2);
    assert(!st.busy && !st.programs && mem[a] == 0xff);
    assert(flash_read(&st, mem, mask, a, 2, 0) == 0x92);
    flash_write(&st, mem, mask, a, 0x50, 2);
    flash_write(&st, mem, mask, b, 0x20, 2);
    flash_write(&st, mem, mask, b, 0xd0, 2);
    assert(!st.busy && !st.erases);
    assert(flash_read(&st, mem, mask, b, 2, 0) == 0xa2);
    flash_write(&st, mem, mask, b, 0x50, 2);
    lock_command(&st, a, 0xd0);
    assert(lock_status(&st, a) == 0 && lock_status(&st, b) == 1);
    assert(lock_status(&st, a + 0x10000) == 1);
    assert(lock_status(&st, b - 0x2000) == 1);

    lock_command(&st, a, 0x2f);
    assert(lock_status(&st, a) == 3);
    lock_command(&st, a, 0xd0); /* WP# low keeps lock-down effective. */
    assert(lock_status(&st, a) == 3);
    flash_set_wp(&st, 1);
    lock_command(&st, a, 0xd0);
    assert(lock_status(&st, a) == 2);
    flash_set_wp(&st, 0);
    assert(lock_status(&st, a) == 3);
    flash_set_wp(&st, 1);
    assert(lock_status(&st, a) == 2);
    assert(flash_set_reset(&st, mem, mask, 0, 1) == 0);
    assert(flash_set_reset(&st, mem, mask, 0, 0) == 0);
    assert(st.wp_high && lock_status(&st, a) == 1);
    lock_command(&st, a, 0xd0);
    assert(lock_status(&st, a) == 0); /* reset cleared lock-down */

    flash_write(&st, mem, mask, a, 0x60, 2);
    flash_write(&st, mem, mask, a, 0xff, 2); /* invalid confirmation */
    assert(flash_read(&st, mem, mask, a, 2, 0) == 0xb0);
    assert(lock_status(&st, a) == 0);
    flash_write(&st, mem, mask, a, 0x50, 2);
    flash_write(&st, mem, mask, a, 0x20, 2);
    flash_write(&st, mem, mask, a, 0x40, 2); /* invalid erase confirmation */
    flash_write(&st, mem, mask, a, 0x1234, 2);
    assert(!st.busy && !st.programs && !st.erases);
    assert(flash_read(&st, mem, mask, a, 2, 0) == 0xb0);
    flash_write(&st, mem, mask, a, 0x50, 2);
    flash_write(&st, mem, mask, a, 0xd0, 2);
    assert(!st.busy && !st.erases); /* no stale erase setup survives */
}

static void test_program_suspend_and_b3_commands(void) {
    FlashState st;
    const uint32_t a = 0x10000;
    configure(&st);
    lock_command(&st, a, 0xd0);
    flash_write(&st, mem, mask, a, 0x40, 2);
    flash_write(&st, mem, mask, a, 0x1234, 2);
    flash_advance_to(&st, mem, mask, 10);
    flash_write(&st, mem, mask, 0, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 17);
    assert(st.suspended && st.pending_kind == 1);
    flash_write(&st, mem, mask, 0, 0x60, 2); /* locking unavailable here */
    assert(!st.lock_setup);
    flash_write(&st, mem, mask, 0, 0xd0, 2);
    assert(st.busy && st.deadline == 100);
    flash_advance_to(&st, mem, mask, 100);
    assert(mem[a] == 0x12 && mem[a + 1] == 0x34);

    FlashGeometry b3 = { .size = sizeof mem, .id_manufacturer = 0x0089,
        .id_device = 0x8896, .main_erase_cycles = 1000, .suspend_cycles = 7 };
    flash_init(&st, &b3);
    flash_write(&st, mem, mask, a, 0x20, 2);
    flash_write(&st, mem, mask, a, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 10);
    flash_write(&st, mem, mask, 0, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 17);
    assert(st.suspended);
    flash_write(&st, mem, mask, 0, 0x60, 2);
    assert(!st.lock_setup); /* B3 does not acquire C3's lock command set. */
    flash_write(&st, mem, mask, 0, 0xd0, 2);
    assert(st.busy && st.deadline == 1000);
}

static void test_c3_query(void) {
    FlashState st;
    configure(&st);
    flash_write(&st, mem, mask, 0, 0x98, 2);
    assert(flash_read(&st, mem, mask, 0x20, 2, 0xffff) == 'Q');
    assert(flash_read(&st, mem, mask, 0x20, 4, 0xffffffff) == 0x00510052);
    assert(flash_read(&st, mem, mask, 0x20, 1, 0xff) == 0);
    assert(flash_read(&st, mem, mask, 0x21, 1, 0xff) == 'Q');
    assert(flash_read(&st, mem, mask, 0x26, 2, 0xffff) == 3);
    assert(flash_read(&st, mem, mask, 0x4e, 2, 0xffff) == 22);
    assert(flash_read(&st, mem, mask, 0x5a, 2, 0xffff) == 0x3e);
    assert(flash_read(&st, mem, mask, 0x60, 2, 0xffff) == 1);
    assert(flash_read(&st, mem, mask, 0x62, 2, 0xffff) == 7);
    assert(flash_read(&st, mem, mask, 0x66, 2, 0xffff) == 0x20);
    assert(flash_read(&st, mem, mask, 0x74, 2, 0xffff) == 0x66);
    assert(flash_read(&st, mem, mask, 0x86, 2, 0xffff) == 1);
    assert(flash_read(&st, mem, mask, 0x88, 2, 0xffff) == 0x80);
    assert(flash_read(&st, mem, mask, 0x200, 2, 0x1234) == 0xffff);

    lock_command(&st, 0x10000, 0xd0);
    flash_write(&st, mem, mask, 0x10000, 0x40, 2);
    flash_write(&st, mem, mask, 0x10000, 0x1234, 2);
    flash_write(&st, mem, mask, 0, 0x98, 2); /* busy WSM ignores query */
    assert(flash_read(&st, mem, mask, 0x20, 2, 0xffff) != 'Q');
    flash_advance_to(&st, mem, mask, 10);
    flash_write(&st, mem, mask, 0, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 17);
    flash_write(&st, mem, mask, 0, 0x98, 2); /* query while program suspended */
    assert(st.suspended && !st.busy);
    assert(flash_read(&st, mem, mask, 0x20, 2, 0xffff) == 'Q');
    flash_write(&st, mem, mask, 0, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 100);
    assert(mem[0x10000] == 0x12);
}

static void test_b3_hardware_write_protection(void) {
    /* Intel 290580-016 3.3/table 8: only the top TWO parameter blocks
     * follow WP#. B3 has no C3 software lock/unlock command. */
    FlashState st;
    FlashGeometry geo = { .size = sizeof mem, .id_manufacturer = 0x0089,
        .id_device = 0x8896, .program_cycles = 100, .param_erase_cycles = 500 };
    memset(mem, 0xff, sizeof mem);
    flash_init(&st, &geo);
    flash_set_wp(&st, 0);
    for (uint32_t a = sizeof mem - 0x4000u; a < sizeof mem; a += 0x2000u) {
        flash_write(&st, mem, mask, 0, 0x50, 2);
        flash_write(&st, mem, mask, a, 0x40, 2);
        flash_write(&st, mem, mask, a, 0x1234, 2);
        assert(!st.busy && !st.programs && (st.sr & 0x12u) == 0x12u);
        assert(mem[a] == 0xff && mem[a + 1u] == 0xff);
        flash_write(&st, mem, mask, 0, 0x50, 2);
        flash_write(&st, mem, mask, a, 0x20, 2);
        flash_write(&st, mem, mask, a, 0xd0, 2);
        assert(!st.busy && !st.erases && (st.sr & 0x22u) == 0x22u);
    }
    flash_write(&st, mem, mask, 0, 0x50, 2);
    flash_write(&st, mem, mask, 0, 0x60, 2);
    flash_write(&st, mem, mask, sizeof mem - 0x4000u, 0xd0, 2);
    assert(!st.lock_setup && !st.busy); /* D0 cannot unlock B3. */
    assert(flash_set_reset(&st, mem, mask, 0, 1) == 0);
    assert(flash_set_reset(&st, mem, mask, 0, 0) == 0);
    assert(!st.wp_high); /* RP# cannot override external WP#. */
    const uint32_t lower = sizeof mem - 0x6000u;
    flash_write(&st, mem, mask, lower, 0x40, 2);
    flash_write(&st, mem, mask, lower, 0x1234, 2);
    assert(st.busy && st.programs == 1u && !st.sr);
    flash_advance_to(&st, mem, mask, 100);
    assert(mem[lower] == 0x12 && mem[lower + 1u] == 0x34);
    flash_set_wp(&st, 1);
    const uint32_t upper = sizeof mem - 2u;
    flash_write(&st, mem, mask, upper, 0x40, 2);
    flash_write(&st, mem, mask, upper, 0x1234, 2);
    assert(st.busy && st.programs == 2u && !st.sr);
    flash_advance_to(&st, mem, mask, 200);
    assert(mem[upper] == 0x12 && mem[upper + 1u] == 0x34);
    flash_write(&st, mem, mask, upper, 0x20, 2);
    flash_write(&st, mem, mask, upper, 0xd0, 2);
    assert(st.busy && st.erases == 1u && !st.sr);
    flash_advance_to(&st, mem, mask, 700);
    assert(mem[upper] == 0xff && mem[upper + 1u] == 0xff);
}

int main(void) {
    test_b3_hardware_write_protection();
    test_c3_query();
    test_unlock_during_suspended_erase();
    test_lock_lifecycle_and_wp();
    test_program_suspend_and_b3_commands();
    puts("flash lock contracts PASS");
    return 0;
}
