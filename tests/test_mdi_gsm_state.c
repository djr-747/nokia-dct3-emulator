// Legacy GSM-bridge cell-state reset (refactor Phase 6, remainder Phase 8.9a,
// ownership slice 3.3).
//
// Pins that mdi_gsm runtime state is per-machine (Dct3Machine::mdi_gsm,
// reset by mdi_gsm_reset/machine_init) instead of process-global. The
// tick-driven tests were retired with the broadcast path (no production
// callers); only the live reset behaviour is pinned here.

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "dsp/mdi/mdi_gsm.h"
#include "dsp/mdi/mdi.h"

static void init_machine(Dct3Machine* mach, uint8_t* mem) {
    Mad2* m;
    memset(mach, 0, sizeof *mach);
    memset(mem, 0, 0x20000);
    m = &mach->mad2;
    m->mem = mem;
    m->mem_mask = 0x1FFFFu;
    m->fw.mdircv_q = 0x10100u;
    m->fw.mdircv_head = 0x101CAu;
    m->fw.mdircv_tail = 0x101C8u;
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_head, 0x80u);
    mdi_w16be(mem, m->mem_mask, m->fw.mdircv_tail, 0x80u);
    m->rom4.drv.running = 1;
    mdi_gsm_reset(&mach->mdi_gsm);
}

static void test_reset_defaults(void) {
    Dct3Machine mach;
    uint8_t mem[0x20000];
    init_machine(&mach, mem);
    assert(mach.mdi_gsm.en == -1);
    assert(mach.mdi_gsm.rssi == -1);
    assert(mach.mdi_gsm.si_stov == -1);
    assert(mach.mdi_gsm.si == 1);
    assert(mach.mdi_gsm.cnf == 1);
    assert(mach.mdi_gsm.stage == 0);
    assert(mach.mdi_gsm.plmn[0] == 0x05u && mach.mdi_gsm.plmn[1] == 0xF5u &&
            mach.mdi_gsm.plmn[2] == 0x10u);
    assert(mach.mdi_gsm.dsp_radio_en == -1);
    assert(mach.mdi_gsm.dsp_radio_t51 == -1);
    assert(mach.mdi_gsm.dsp_radio_t51_done == 0);
}

/* Two machines in one process each post their own type-51 block
 * (refactor Phase 9.6a): the one-shot lives in the owned instance,
 * not a function static. Fails on the old global (machine B posts
 * nothing after machine A). */
static void test_two_machine_t51(void) {
    Dct3Machine a, b;
    uint8_t mem_a[0x20000], mem_b[0x20000];
    uint16_t tail_a, tail_b;
    setenv("GSMBRIDGE", "1", 1);
    init_machine(&a, mem_a);
    init_machine(&b, mem_b);
    a.mad2.rom4.drv.selftest_replied = 1;
    b.mad2.rom4.drv.selftest_replied = 1;
    mdi_gsm_dsp_radio_tick(&a, &a.mad2.rom4.drv);
    assert(a.mdi_gsm.dsp_radio_en == 1);
    assert(a.mdi_gsm.dsp_radio_t51_done == 1);
    tail_a = mdi_r16be(mem_a, a.mad2.mem_mask, a.mad2.fw.mdircv_tail);
    assert(tail_a != 0x80u);
    mdi_gsm_dsp_radio_tick(&b, &b.mad2.rom4.drv);
    assert(b.mdi_gsm.dsp_radio_t51_done == 1);
    tail_b = mdi_r16be(mem_b, b.mad2.mem_mask, b.mad2.fw.mdircv_tail);
    assert(tail_b != 0x80u);
    /* Re-ticking A does not repost (instance one-shot holds). */
    mdi_gsm_dsp_radio_tick(&a, &a.mad2.rom4.drv);
    assert(mdi_r16be(mem_a, a.mad2.mem_mask, a.mad2.fw.mdircv_tail) == tail_a);
}

int main(void) {
    test_reset_defaults();
    test_two_machine_t51();
    puts("mdi_gsm state: reset defaults PASS");
    return 0;
}
