// Exercise the ROM6 high-level engine through the MDI ring and timer port.
// Share the installed DCS cell and test executable with the ROM4 receiver.
#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "dsp/hle/rom6.h"
#include "dsp/mdi/mdi.h"
#include "gsm/bts/gsm_bts_hle.h"
#include "gsm/l1/gsm_pch.h"
#include "mad2/cobba.h"

#define FRAME_CYCLES 60000ull
#define HYPERFRAME 2715648u
#define BROADCAST_PERIOD (FRAME_CYCLES * 217u / 4u)

static uint32_t frame_of(const MdiRec *rec)
{
    return (uint32_t)rec->bytes[3] << 16 |
           (uint32_t)rec->bytes[4] << 8 | rec->bytes[5];
}

static void check_si(const MdiRec *rec, const GsmBtsState *bts,
                     unsigned tc, uint32_t fn)
{
    uint8_t expected[23];
    assert(gsm_bts_hle_si(bts, tc, expected));
    // The first RACH octet differs only in ROM6's SI2 reports.
    if (tc == 1 || tc == 4 || tc == 5) expected[20] = 0x40;
    assert(rec->op == 0x80 && rec->len == 33);
    assert(rec->bytes[0] == 0x50 && frame_of(rec) == fn);
    assert(rec->bytes[6] == 0x02 && rec->bytes[7] == 0x58);
    assert(!memcmp(rec->bytes + 10, expected, sizeof expected));
}

static void search(Rom6Dsp *r, DspHostServices *svc, uint32_t fn)
{
    const DspOps *ops = &mad2_dsp_rom6;
    ops->reset(r, svc);
    svc->clock.rtc_mono = fn * FRAME_CYCLES;
    ops->sync_cycle(r, svc, svc->clock.rtc_mono);
    // One 0x56 search request in an empty send ring, ARFCN 600.
    const uint8_t request[] = {2, 0x56, 0x02, 0x58};
    memcpy(svc->mem.base + svc->fw.mdisnd_q, request, sizeof request);
    assert(ops->write(r, svc, svc->fw.mdisnd_tail, 2, 2));
}

// Walk the calendar backwards as an independent check on frame arithmetic.
static uint32_t previous_slot(uint32_t fn, unsigned period, unsigned offset)
{
    assert(offset < period);
    while (fn % period != offset)
        fn = fn ? fn - 1u : HYPERFRAME - 1u;
    return fn;
}

static void check_rollover(Rom6Dsp *r, DspHostServices *svc, const GsmBtsState *bts)
{
    // Cover a complete TC rotation on both sides of frame zero.
    for (uint32_t absolute = HYPERFRAME - 408u; absolute < HYPERFRAME + 408u; ++absolute) {
        uint32_t fn = absolute % HYPERFRAME;
        search(r, svc, absolute);
        assert(r->q.p_head == 0 && r->q.p_tail == 5);
        const MdiRec *sch = &r->q.pending[0];
        uint32_t last = fn;
        while (last % 51u % 10u != 1u)
            last = last ? last - 1u : HYPERFRAME - 1u;
        assert(sch->bytes[0] == 0x40 && frame_of(sch) == last);
        const uint8_t *sync = sch->bytes + 10;
        uint32_t t1 = (sync[0] & 3u) << 9 | sync[1] << 1 | sync[2] >> 7;
        uint32_t t2 = (sync[2] >> 2) & 31u;
        uint32_t t3p = (sync[2] & 3u) << 1 | sync[3] >> 7;
        assert(t1 == last / 1326u && t2 == last % 26u);
        assert(t3p * 10u + 1u == last % 51u);
        for (unsigned tc = 0; tc < 4; ++tc)
            check_si(&r->q.pending[1 + tc], bts, tc,
                     previous_slot(fn, 408u, tc * 51u + 2u));

        memset(&r->q, 0, sizeof r->q);
        r->ccchConfigured = 1;
        r->nextBcchBroadcastCycle = svc->clock.rtc_mono;
        mad2_dsp_rom6.advance_to(r, svc, svc->clock.rtc_mono);
        assert(r->q.p_head == 0 && r->q.p_tail == 1 + GSM_PCH_CCCH_BLOCKS);
        unsigned tc = (fn / 51u) % 8u;
        check_si(&r->q.pending[0], bts, tc, previous_slot(fn, 408u, tc * 51u + 2u));
        for (unsigned i = 0; i < GSM_PCH_CCCH_BLOCKS; ++i) {
            const MdiRec *page = &r->q.pending[1 + i];
            assert(page->bytes[0] == 0x60);
            assert(frame_of(page) == previous_slot(fn, 51u, GSM_PCH_CCCH_BLOCK_STARTS[i]));
        }
    }
}

void test_rom6_bcch(DspHostServices svc, const GsmBtsState *bts)
{
    const DspOps *ops = &mad2_dsp_rom6;
    void *ctx = NULL;
    assert(ops->init(&ctx) == 0);
    Rom6Dsp *r = ctx;
    assert(bts && bts->frozen);
    uint8_t mem[1024] = {0};
    svc.mem = (DspMem){ .base = mem, .mask = sizeof mem - 1 };
    svc.fw.mdisnd_q = 0x200;
    svc.fw.mdisnd_tail = 0x300;
    svc.fw.mdircv_tail = 0x100;
    svc.fw.mdircv_head = 0x102;
    // Block MCU consumption so all DSP messages remain in the pending FIFO.
    mdi_w16be(mem, svc.mem.mask, svc.fw.mdircv_tail, MDI_D2M_LAST_IDX);
    mdi_w16be(mem, svc.mem.mask, svc.fw.mdircv_head, MDI_D2M_FIRST_IDX);
    memset(svc.sim.plmn, 0xee, sizeof svc.sim.plmn);

    search(r, &svc, 600);
    assert(r->q.p_head == 0 && r->q.p_tail == 5);
    assert(r->q.pending[0].bytes[0] == 0x40 && frame_of(&r->q.pending[0]) == 592);
    for (unsigned tc = 0; tc < 4; ++tc)
        check_si(&r->q.pending[1 + tc], bts, tc, (8u + tc) * 51u + 2u);
    assert(r->nextBcchBroadcastCycle == svc.clock.rtc_mono + BROADCAST_PERIOD);

    // The time of the scheduled event selects TC, even on a late dispatch.
    for (unsigned tc = 0; tc < 8; ++tc) {
        uint32_t fn = (16u + tc) * 51u + 2u;
        uint64_t due = fn * FRAME_CYCLES;
        ops->reset(r, &svc);
        r->servingArfcn = 600;
        r->nextBcchBroadcastCycle = due;
        svc.clock.rtc_mono = due + 51u * FRAME_CYCLES;
        ops->advance_to(r, &svc, svc.clock.rtc_mono);
        assert(r->q.p_head == 0 && r->q.p_tail == 1);
        check_si(&r->q.pending[0], bts, tc, fn);
        assert(r->nextBcchBroadcastCycle == due + BROADCAST_PERIOD);
    }

    check_rollover(r, &svc, bts);

    // An absent port cannot manufacture a system information block.
    ops->reset(r, &svc);
    r->servingArfcn = 600;
    r->nextBcchBroadcastCycle = svc.clock.rtc_mono;
    cobba_rf_bind_radio(&svc.radio, NULL);
    ops->advance_to(r, &svc, svc.clock.rtc_mono);
    assert(!mdi_queue_peek(&r->q));
    assert(r->nextBcchBroadcastCycle == svc.clock.rtc_mono + BROADCAST_PERIOD);
    ops->destroy(ctx);
}
