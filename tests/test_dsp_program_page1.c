/* Two-page program-address mechanics. Synthetic words deliberately differ
 * between pages: these tests do not supply or certify captured ROM content.
 * Owns fetch/READA separation, repeat PAR width, ROM protection and reset.
 * Higher address bits and Nokia-specific low-window geometry remain outside
 * this fixture's hardware claims. TI SPRU172C4-136; SPRU131G3.2.5. */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "calypso_c54x.h"

static unsigned passed, failed;
#define CHECK(label, condition) do { if (condition) ++passed; else { \
    ++failed; printf("FAIL %s\n", label); } } while (0)

static C54xState *fresh(int extended)
{
    C54xState *s = c54x_init();
    if (!s) exit(2);
    c54x_set_no_xpc(s, 1);
    c54x_set_c542(s, 1);
    c54x_set_ovly_end(s, 0x2000);
    c54x_set_program_page1(s, extended);
    c54x_reset(s);
    s->sp = 0x400;
    return s;
}

static void read_at(C54xState *s, uint32_t address)
{
    s->data[0x1000] = 0x7E82; /* READA *AR2, executable common DARAM */
    s->ar[2] = 0x4000;
    s->a = address;
    c54x_set_initial_pc(s, 0x1000);
    c54x_run(s, 1);
}

static void immediate_page_address(void)
{
    /* SPRU172C4-67: SXM affects immediate accumulator loads too. Bench
     * F020 A776 / F065 0001 constructs 0001A776 with SXM clear. */
    const uint16_t forms[] = { 0xF020, 0xF120, 0xF021, 0xF121,
                               0xF02F, 0xF12F, 0xF062, 0xF162 };
    for (unsigned sxm = 0; sxm < 2; ++sxm) {
        for (unsigned i = 0; i < sizeof forms / sizeof forms[0]; ++i) {
            C54xState *s = fresh(1);
            uint16_t op = forms[i];
            unsigned shift = (op & 0xFFu) == 0x62u ? 16u : op & 15u;
            int64_t value = sxm ? (int16_t)0xA776 : (uint16_t)0xA776;
            int64_t expected = value * ((int64_t)1 << shift);
            s->st1 = (s->st1 & ~ST1_SXM) | (sxm ? ST1_SXM : 0);
            s->a = s->b = 0x12345678;
            s->data[0x1000] = op; s->data[0x1001] = 0xA776;
            c54x_set_initial_pc(s, 0x1000); c54x_run(s, 1);
            CHECK("immediate LD obeys SXM for either accumulator and shift",
                  ((op & 0x100u) ? s->b : s->a) == expected &&
                  ((op & 0x100u) ? s->a : s->b) == 0x12345678);
            free(s);
        }
    }
    C54xState *s = fresh(1);
    s->st1 &= ~ST1_SXM;
    s->data[0x1000] = 0xF020; s->data[0x1001] = 0xA776;
    s->data[0x1002] = 0xF065; s->data[0x1003] = 1;
    s->data[0x1004] = 0x7E82; s->ar[2] = 0x4000;
    s->prog[0xA776] = 0x8A54; s->prog[0x1A776] = 0xED00;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 3);
    CHECK("bench LD/XOR construction reads the intended page-one word",
          s->a == 0x1A776 && s->data[0x4000] == 0xED00);
    free(s);
}

static void register_page_address(void)
{
    /* SPRU172C4-73: LDM zero-fills bits39..16 regardless of SXM. The real
     * ROM6 AD85 LDM AR5,A feeds AD87 READA with a page-zero table pointer. */
    for (unsigned sxm = 0; sxm < 2; ++sxm) {
        for (unsigned dst = 0; dst < 2; ++dst) {
            C54xState *s = fresh(1);
            s->st1 = (s->st1 & ~ST1_SXM) | (sxm ? ST1_SXM : 0);
            s->st0 = (s->st0 & ~ST0_DP_MASK) | 0x1Fu;
            s->ar[5] = 0xAEE5; s->a = s->b = -1;
            s->data[0x1000] = 0x4815u | (dst << 8);
            c54x_set_initial_pc(s, 0x1000); c54x_run(s, 1);
            CHECK("LDM zero-extends either destination independently of SXM/DP",
                  (dst ? s->b : s->a) == 0xAEE5 &&
                  (dst ? s->a : s->b) == -1);
            free(s);
        }
    }
    C54xState *s = fresh(1);
    s->ar[5] = 0xAEE5; s->ar[2] = 0x4000;
    s->data[0x1000] = 0x4815; s->data[0x1001] = 0x7E82;
    s->prog[0xAEE5] = 0x1357; s->prog[0x1AEE5] = 0x2468;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 2);
    CHECK("ROM6 LDM/READA sequence preserves the page-zero table address",
          s->a == 0xAEE5 && s->data[0x4000] == 0x1357);
    free(s);
}

static void accumulator_reads(void)
{
    C54xState *s = fresh(1);
    s->prog[0xA100] = 0x1357;
    s->prog[0x1A100] = 0x2468;
    for (unsigned page = 0; page < 2; ++page) {
        s->xpc = (uint8_t)(1u - page);
        read_at(s, (page << 16) | 0xA100u);
        CHECK("READA selects A's page independently of opposite XPC",
              s->data[0x4000] == (page ? 0x2468 : 0x1357));
        CHECK("READA preserves the full accumulator",
              s->a == ((page << 16) | 0xA100u));
    }
    s->data[0x1FFF] = 0x5678;
    s->prog[0x11FFF] = 0xABCD;
    read_at(s, 0x11FFF);
    CHECK("OVLY DARAM remains a shared cell", s->data[0x4000] == 0x5678);
    s->prog[0x3000] = 0x1357; s->prog[0x13000] = 0x2468;
    read_at(s, 0x13000);
    CHECK("program ROM outside DARAM is not implicitly mirrored",
          s->data[0x4000] == 0x2468);
    s->data[0x1000] = 0x7C82; s->data[0x1001] = 0xA100; /* MVPD */
    s->xpc = 1; s->ar[2] = 0x4000;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 1);
    CHECK("MVPD uses current page rather than accumulator page",
          s->data[0x4000] == 0x2468);
    free(s);
}

static void call_and_return(void)
{
    C54xState *s = fresh(1);
    s->data[0x1000] = 0xFB81; s->data[0x1001] = 0xA100;
    s->data[0x1002] = 0x7712; s->data[0x1003] = 0x3456;
    s->prog[0xA100] = 0x7712; s->prog[0xA101] = 0xBAD0;
    s->prog[0x1A100] = 0x7714; s->prog[0x1A101] = 0x7654;
    s->prog[0x1A102] = 0xF4E4; /* FRET */
    c54x_set_initial_pc(s, 0x1000);
    c54x_run(s, 1);
    CHECK("far call pushes PC and caller page",
          s->sp == 0x3FE && s->data[0x3FE] == 0 && s->data[0x3FF] == 0x1004);
    c54x_run(s, 1);
    CHECK("two-word delay instruction executes before page-one entry",
          s->pc == 0xA100 && s->ar[2] == 0x3456);
    c54x_run(s, 1);
    CHECK("page-one opcode and operand fetched, not page-zero shadow",
          s->ar[4] == 0x7654 && s->ar[2] == 0x3456);
    c54x_run(s, 1);
    CHECK("far return restores the original page, PC and SP",
          s->pc == 0x1004 && s->xpc == 0 && s->sp == 0x400);
    /* Upper program addresses must not retain ROM4's fixed E000 window. */
    s->xpc = 1;
    s->prog[0xE100] = 0x7714; s->prog[0xE101] = 0xBAD0;
    s->prog[0x1E100] = 0x7714; s->prog[0x1E101] = 0x4321;
    c54x_set_initial_pc(s, 0xE100); c54x_run(s, 1);
    CHECK("extended upper-window fetch uses its selected page", s->ar[4] == 0x4321);
    free(s);
}

static void repeat_and_write(void)
{
    C54xState *s = fresh(1);
    s->data[0x1000] = 0xEC01; /* RPT #1 */
    s->data[0x1001] = 0x7E92; /* READA *AR2+ */
    s->prog[0xFFFF] = 0xABCD;
    s->prog[0x10000] = 0xDEAD;
    s->prog[0] = 0x2468;
    s->ar[2] = 0x4000; s->a = 0xFFFF;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 3);
    CHECK("RPT advances PAR across bit16 without changing A",
          s->data[0x4000] == 0xABCD && s->data[0x4001] == 0xDEAD &&
          s->mvpd_src == 0x10001 && s->a == 0xFFFF);
    /* A second repeat wholly within page one also distinguishes pages. */
    s->prog[0x1A100] = 0x1357; s->prog[0x1A101] = 0x2468;
    s->ar[2] = 0x4000; s->a = 0x1A100;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 3);
    CHECK("RPT retains A's upper address bit", s->data[0x4000] == 0x1357 &&
          s->data[0x4001] == 0x2468 && s->mvpd_src == 0x1A102);
    s->data[0x1000] = 0x7F82; /* WRITA *AR2 */
    s->data[0x4000] = 0xEEEE; s->a = 0x1A100;
    c54x_set_initial_pc(s, 0x1000); c54x_run(s, 1);
    CHECK("WRITA cannot corrupt either ROM page", s->prog[0x1A100] == 0x1357);
    CHECK("WRITA retains full PAR", s->mvpd_src == 0x1A101);
    free(s);
}

static void delay_fetch_page(void)
{
    C54xState *s = fresh(1);
    char path[] = "/tmp/dct3-page1-delay-XXXXXX";
    int fd = mkstemp(path);
    if (fd < 0) exit(2);
    close(fd);
    s->prog[0x9000] = 0xFB81; s->prog[0x9001] = 0xA100;
    s->prog[0x9002] = 0x7712; s->prog[0x9003] = 0x1357;
    s->prog[0x19002] = 0x7712; s->prog[0x19003] = 0xBAD0;
    s->prog[0x1A100] = 0xF6E4; /* delayed far return */
    s->prog[0x1A101] = 0x7714; s->prog[0x1A102] = 0x2468;
    s->prog[0xA101] = 0x7714; s->prog[0xA102] = 0xBAD0;
    c54x_set_initial_pc(s, 0x9000);
    c54x_run(s, 1);
    CHECK("pending far-call snapshot saves", c54x_snapshot_save(s, NULL, path) == 0);
    s->delay_xpc = 1;
    CHECK("pending far-call snapshot restores", c54x_snapshot_load(s, NULL, path) == 0);
    unlink(path);
    c54x_run(s, 1);
    CHECK("far-call delay fetch stays on caller page", s->ar[2] == 0x1357 && s->pc == 0xA100);
    c54x_run(s, 2);
    CHECK("far-return delay fetch stays on callee page", s->ar[4] == 0x2468 && s->pc == 0x9004 && s->xpc == 0);
    free(s);
}

static void lifecycle_and_legacy(void)
{
    C54xState *s = fresh(1);
    char path[] = "/tmp/dct3-page1-XXXXXX";
    int fd = mkstemp(path);
    if (fd < 0) exit(2);
    close(fd);
    s->mvpd_src = 0x1A123; s->prog[0x1A100] = 0x1234;
    CHECK("wide state snapshot saves", c54x_snapshot_save(s, NULL, path) == 0);
    s->program_page1 = false; s->mvpd_src = 0;
    CHECK("wide state snapshot restores", c54x_snapshot_load(s, NULL, path) == 0 &&
          s->program_page1 && s->mvpd_src == 0x1A123);
    FILE *file = fopen(path, "r+b");
    uint32_t old_version = 2;
    if (!file || fseek(file, sizeof(uint32_t), SEEK_SET) ||
        fwrite(&old_version, sizeof old_version, 1, file) != 1 || fclose(file)) exit(2);
    CHECK("old core schema rejected without changing live state",
          c54x_snapshot_load(s, NULL, path) != 0 && s->program_page1 && s->mvpd_src == 0x1A123);
    unlink(path);
    s->delay_slots = 2; s->delay_xpc = 1;
    c54x_reset(s);
    CHECK("reset preserves selected program geometry and ROM bytes",
          s->program_page1 && s->prog[0x1A100] == 0x1234);
    CHECK("reset discards pending transfer", !s->delay_slots && !s->delay_xpc);
    free(s);
    s = fresh(0);
    s->xpc = 1;
    s->prog[0xA100] = 0x1357; s->prog[0x1A100] = 0x2468;
    read_at(s, 0x1A100);
    CHECK("existing one-page ROM6 mapping remains selected", s->data[0x4000] == 0x1357);
    free(s);
}

int main(void)
{
    immediate_page_address(); register_page_address(); accumulator_reads(); call_and_return(); repeat_and_write(); delay_fetch_page(); lifecycle_and_legacy();
    printf("program-page1: %u passed, %u failed\n", passed, failed);
    return failed ? 1 : 0;
}
