// Typed-clock conversion characterization (refactor Phase 6).
//
// Pins the exact time arithmetic the radio uses today (13 MHz master,
// cycle/12 quarter-symbols, 5000 qs frames, 625 qs slots, FN modulus
// 2715648) through the new domain types, so the coming radio components
// and the single BTS clock mapping cannot silently rephase it.

#include <assert.h>
#include <stdio.h>

#include "gsm/radio/clocks.h"

static void test_frame_order(void)
{
    const uint32_t end = 2715647u, half = 1357824u;
    assert(gsm_fn_strictly_after(0, end));
    assert(!gsm_fn_strictly_after(end, 0));
    assert(!gsm_fn_strictly_after(0, 0));
    assert(!gsm_fn_strictly_after(end, end));
    assert(gsm_fn_strictly_after(half - 1u, 0));
    assert(!gsm_fn_strictly_after(half, 0));
    assert(!gsm_fn_strictly_after(0, half));
    assert(!gsm_fn_strictly_after(half + 1u, 0));
    assert(gsm_fn_strictly_after(0, half + 1u));
    assert(!gsm_fn_strictly_after(end + 1u, end));
    assert(!gsm_fn_strictly_after(1, end + 1u));
    assert(!gsm_fn_strictly_after(UINT32_MAX, 0));
    assert(!gsm_fn_strictly_after(0, UINT32_MAX));
}

static void test_next_slot_sacch(void)
{
    /* Sample the physical slot and its preceding tick for the whole
     * calendar, including the 104-frame period across hyperframe wrap. */
    for (unsigned tn = 0; tn < GSM_SLOTS_PER_FRAME; ++tn) {
        for (unsigned delayed = 0; delayed < 2; ++delayed) {
            unsigned offset = delayed ? GSM_UL_OFFSET_QS : 0u;
            for (uint32_t fn = GSM_FN_MODULUS - 52u; fn < GSM_FN_MODULUS + 52u; ++fn) {
                uint64_t slot = (uint64_t)fn * GSM_QS_PER_FRAME +
                                tn * GSM_QS_PER_SLOT + offset;
                for (unsigned at = 0; at <= 1; ++at) {
                    uint64_t cursor = slot - 1u + at;
                    unsigned pos = cursor % GSM_QS_PER_FRAME;
                    uint32_t frame = cursor / GSM_QS_PER_FRAME % GSM_FN_MODULUS;
                    assert(gsm_tchf_next_sacch_lane(frame, pos, tn, offset) ==
                           gsm_tchf_sacch_lane((fn + at) % GSM_FN_MODULUS, tn));
                }
            }
        }
    }
}

int main(void) {
    test_frame_order();
    test_next_slot_sacch();
    McuCycles m0 = { 0u };
    assert(mcu_to_air_qs(m0).qs == 0u);
    McuCycles m11 = { 11u };
    assert(mcu_to_air_qs(m11).qs == 0u);
    McuCycles m12 = { 12u };
    assert(mcu_to_air_qs(m12).qs == 1u);
    GsmQs q1 = { 1u };
    assert(air_qs_to_mcu_floor(q1).cyc == 12u);

    GsmQs q0 = { 0u };
    assert(air_qs_to_fn(q0).fn == 0u);
    assert(air_qs_to_tn(q0).tn == 0u);
    GsmQs q4999 = { 4999u };
    assert(air_qs_to_fn(q4999).fn == 0u);
    assert(air_qs_to_tn(q4999).tn == 7u);
    GsmQs q5000 = { 5000u };
    assert(air_qs_to_fn(q5000).fn == 1u);
    assert(air_qs_to_tn(q5000).tn == 0u);
    GsmQs q625 = { 625u };
    assert(air_qs_to_tn(q625).tn == 1u);

    GsmFn fmax = { GSM_FN_MODULUS - 1u };
    assert(gsm_fn_add(fmax, 1u).fn == 0u);
    GsmFn f0 = { 0u };
    assert(gsm_fn_add(f0, GSM_FN_MODULUS).fn == 0u);
    assert(gsm_fn_add(f0, 51u).fn == 51u);

    static const unsigned sacch_first[] = {12, 25, 38, 51, 64, 77, 90, 103};
    for (unsigned tn = 0; tn < 8; ++tn) {
        unsigned lanes = 0;
        for (unsigned phase = 0; phase < 104; ++phase) {
            const uint32_t frame = GSM_FN_MODULUS - 104u + phase;
            const int lane = gsm_tchf_sacch_lane(frame, tn);
            if (lane < 0)
                continue;
            assert(lane < 4 && !(lanes & (1u << lane)));
            lanes |= 1u << lane;
            assert(phase == (sacch_first[tn] + (unsigned)lane * 26u) % 104u);
            assert(gsm_tchf_burst_index(frame) < 0);
        }
        assert(lanes == 0x0Fu);
        assert(gsm_tchf_sacch_block_gap(0, tn) == sacch_first[tn]);
        assert(gsm_tchf_sacch_block_gap(fmax.fn, tn) == (sacch_first[tn] + 1u) % 104u);
    }

    puts("gsm clocks: domains, conversions and SACCH/F calendar PASS");
    return 0;
}
