// Post-mortem rendering characterization (refactor Phase 2).
//
// Pins the CURRENT mad2_render_postmortem() text contract so later moves of
// reset recovery / assert narrative / post-mortem rendering out of hardware
// (harness/diagnostics) cannot silently change the diagnostic surface:
//
//   - header line: reason decimal + hex, source tag, cycle rendering;
//   - caller-site / resume-PC lines present iff their inputs are nonzero;
//   - reason-5 fatal block (mode label, faulting LR, interrupted SPSR);
//   - staged-resets ring: newest-first, reason bytes, fire-gap math;
//   - assertion tail: newest-first, consecutive (code, lr) runs collapse to
//     xN with mean gap, up to 4 distinct events;
//   - heap section only when failures were recorded, with the >=8
//     HEAP EXHAUSTION marker.
//
// Substring assertions (strstr), not byte-exact: symbol-table "[NAME+0xN]"
// decorations vary with the table, but the structure is the contract.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "hw/mad2/mad2.h"
#include "machine/machine.h"

static int has(const char* hay, const char* needle) {
    return strstr(hay, needle) != NULL;
}

static void test_header_and_empty_sections(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    m->rtc_mono = 13000000u;   // @cyc 13.000 M
    mad2_render_postmortem(&mach, 12u, 0u, 0u, 0u, "unit");
    assert(has(mach.diag.postmortem, "=== POST-MORTEM"));
    assert(has(mach.diag.postmortem, "reason 12 (0x0C)"));
    assert(has(mach.diag.postmortem, "source=unit"));
    assert(has(mach.diag.postmortem, "@cyc 13.000 M ==="));
    assert(!has(mach.diag.postmortem, "caller-site"));
    assert(!has(mach.diag.postmortem, "resume-PC"));
    assert(!has(mach.diag.postmortem, "fatal-mode"));
    assert(!has(mach.diag.postmortem, "staged resets"));
    assert(!has(mach.diag.postmortem, "heap:"));
    assert(has(mach.diag.postmortem,
               "assertion log (deduped tail of 0 in ring; 0 total):"));
    assert(mach.diag.postmortem_len == (uint16_t)strlen(mach.diag.postmortem));
    assert(mach.diag.postmortem_at_cyc == m->rtc_mono);
}

static void test_caller_and_resume_lines(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    mad2_render_postmortem(&mach, 104u, 0x2EEBAEu, 0x600000D3u, 0x2E0ED9u,
                           "late-catch");
    assert(has(mach.diag.postmortem, "reason 104 (0x68)"));
    assert(has(mach.diag.postmortem, "caller-site:  LR=0x2E0ED9"));
    assert(has(mach.diag.postmortem, "resume-PC:    0x2EEBAE  cpsr=0x600000D3"));
}

static void test_caller_symbol_fallback(void) {
    // The hand-coded v5.79 return-address table is gone: caller labels come
    // from the generated symbol table. 0x2444CC (old "task-2 broker" entry)
    // must resolve via TASK2_REBOOT_REISSUE_SITE + 0x4, never the legacy string.
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    (void)m;
    mad2_render_postmortem(&mach, 12u, 0u, 0u, 0x2444CCu, "unit");
    assert(has(mach.diag.postmortem, "caller-site:  LR=0x2444CC"));
    assert(has(mach.diag.postmortem, "near TASK2_REBOOT_REISSUE_SITE + 0x4"));
    assert(!has(mach.diag.postmortem, "task-2 broker"));
    assert(!has(mach.diag.postmortem, "fatal handler 0x2F0BA4"));
}

static void test_fatal_reason5_block(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    mach.diag.fatal_mode = 0x17u;
    mach.diag.fatal_lr = 0x00300008u;
    mach.diag.fatal_spsr = 0x60000093u;
    mad2_render_postmortem(&mach, 5u, 0u, 0u, 0u, "fatal");
    assert(has(mach.diag.postmortem, "fatal-mode:   0x17"));
    assert(has(mach.diag.postmortem, "Abort (data abort"));
    assert(has(mach.diag.postmortem, "fatal-LR:     0x300008"));
    assert(has(mach.diag.postmortem, "fatal-SPSR:   0x60000093"));
}

static void test_staged_ring_newest_first(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    m->rtc_mono = 130000000u;
    mach.diag.stage_w = 2u;
    mach.diag.stage_ring[0].cyc = 100000000u;
    mach.diag.stage_ring[0].lr = 0x00210000u;
    mach.diag.stage_ring[0].reason = 0x68u;
    mach.diag.stage_ring[1].cyc = 120000000u;
    mach.diag.stage_ring[1].lr = 0x00220000u;
    mach.diag.stage_ring[1].reason = 0x12u;
    mad2_render_postmortem(&mach, 0x12u, 0u, 0u, 0u, "staged");
    assert(has(mach.diag.postmortem, "staged resets (last 2 of 2 total):"));
    const char* newer = strstr(mach.diag.postmortem, "reason=0x12");
    const char* older = strstr(mach.diag.postmortem, "reason=0x68");
    assert(newer != NULL && older != NULL && newer < older);
    assert(has(mach.diag.postmortem, "from LR=0x220000"));
    assert(has(mach.diag.postmortem, "from LR=0x210000"));
}

static void test_assert_tail_dedup(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    // Oldest two share (code, lr): collapse to one x2 line.
    mach.diag.assert_ring[0].cyc = 1000000u;
    mach.diag.assert_ring[0].lr = 0x00280000u;
    mach.diag.assert_ring[0].code = 0x5B0Fu;
    mach.diag.assert_ring[0].data = 0x0001u;
    mach.diag.assert_ring[1].cyc = 2000000u;
    mach.diag.assert_ring[1].lr = 0x00280000u;
    mach.diag.assert_ring[1].code = 0x5B0Fu;
    mach.diag.assert_ring[1].data = 0x0001u;
    // Newest is distinct: its own line, shown first.
    mach.diag.assert_ring[2].cyc = 3000000u;
    mach.diag.assert_ring[2].lr = 0x00290000u;
    mach.diag.assert_ring[2].code = 0x5B06u;
    mach.diag.assert_ring[2].data = 0x0002u;
    mach.diag.assert_w = 3u;
    mad2_render_postmortem(&mach, 12u, 0u, 0u, 0u, "asserts");
    assert(has(mach.diag.postmortem,
               "assertion log (deduped tail of 3 in ring; 3 total):"));
    const char* fresh = strstr(mach.diag.postmortem, "code=0x5B06");
    const char* collapsed = strstr(mach.diag.postmortem, "code=0x5B0F");
    assert(fresh != NULL && collapsed != NULL && fresh < collapsed);
    assert(has(mach.diag.postmortem, "(x2,"));
    assert(has(mach.diag.postmortem, "from LR=0x290000"));
    assert(has(mach.diag.postmortem, "from LR=0x280000"));
}

static void test_heap_section_gating(void) {
    static Dct3Machine mach;
    memset(&mach, 0, sizeof mach);
    Mad2* m = &mach.mad2;
    mach.diag.heap_fail_count = 3u;
    mach.diag.heap_fail_lr = 0x002A0000u;
    mach.diag.heap_fail_cyc = 5000000u;
    mach.diag.heap_fail_first_cyc = 1000000u;
    mad2_render_postmortem(&mach, 12u, 0u, 0u, 0u, "heap");
    assert(has(mach.diag.postmortem, "heap: 3 alloc-failure(s)"));
    assert(has(mach.diag.postmortem, "from LR=0x2A0000"));
    assert(!has(mach.diag.postmortem, "HEAP EXHAUSTION"));
    mach.diag.heap_fail_count = 8u;
    mad2_render_postmortem(&mach, 12u, 0u, 0u, 0u, "heap");
    assert(has(mach.diag.postmortem, "heap: 8 alloc-failure(s)"));
    assert(has(mach.diag.postmortem, "HEAP EXHAUSTION"));
}

int main(void) {
    test_header_and_empty_sections();
    test_caller_and_resume_lines();
    test_caller_symbol_fallback();
    test_fatal_reason5_block();
    test_staged_ring_newest_first();
    test_assert_tail_dedup();
    test_heap_section_gating();
    puts("postmortem: header/caller/fatal/stages/asserts/heap PASS");
    return 0;
}
