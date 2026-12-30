// ROM4 0x8B ALL_RSSI_RESULTS contract — regression pin for the Sep-2026
// 3210/6150/8810/7110 HLE registration loss.
//
// One property of the serving record (record 0) is load-bearing: rising
// level across rounds (0x93, 0x93, then the rom4_serving_rssi pattern
// starting at 0xC4). A flat cosim level makes the NSM-1/NSE-6 class
// firmware abandon the scan after three rounds, so 3210/6150/8810/7110
// never camp. Byte 4 stays 0x00: the 0xFF flag kills newer-family signal
// meters (operator with no bars, cell later dropped) even on the slow
// multi-round path, and dual-band models camp without it.
//
// Neighbours stay empty ({0xFF, 0xFF, ?, 0x81}), the length stays 166, the
// cold SEARCH_LIST opens measured (INITIAL_SEARCH: seven 8Bs with ARFCN 1
// on top, then SCH, so the firmware builds measurement history in one
// scan), the SYNC pair still opens with an 8B, and sync still needs
// three measurement rounds first. The 0x0C IDLE_RA form discriminator (byte 1, not byte 2 —
// RA=0x00 is a valid channel request) is pinned here too: it is what lets
// 5110's attach survive its zero RA draw.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

#include "dsp/hle/rom4.c"   // static radio-peer machine under test
#include "mad2/cobba.h"        // installed cell for the BCCH port

void test_hle_incoming(void);
void test_rom6_bcch(DspHostServices svc, const GsmBtsState *bts);

static uint8_t ring_mem[1u << 16];

static void noop_fiq(void *ctx, unsigned line) { (void)ctx; (void)line; }

// Serving level per measurement round: two 0x93 baselines, then the rising
// rom4_serving_rssi pattern (-60, -61, -59, -60 as unsigned).
static uint8_t serving_level(unsigned round) {
    if (round < 2) return 0x93;
    static const uint8_t pattern[4] = { 0xC4, 0xC3, 0xC5, 0xC4 };
    return pattern[(round - 2u) & 3u];
}

static void check_8b(const MdiRec *rec, unsigned round) {
    assert(rec != NULL);
    assert(rec->op == 0x8b);
    assert(rec->len == 166);
    assert(rec->bytes[0] == 0x00 && rec->bytes[1] == 0x10);
    // Serving record: legacy carrier on top (ARFCN 1 at reset default),
    // rising level. Byte 4 stays 0x00: the 0xFF flag kills newer-family
    // (dual-band) signal meters even on the slow multi-round path, and
    // dual-band models camp without it.
    assert(rec->bytes[2] == 0x00 && rec->bytes[3] == 0x01);
    assert(rec->bytes[4] == 0x00 && rec->bytes[5] == serving_level(round));
    // Neighbours: empty. (Byte 2 of each record is never written by the
    // emitter, so only the driven bytes are pinned.)
    for (unsigned i = 1; i < 40; ++i) {
        const uint8_t *f = rec->bytes + 2 + i * 4;
        assert(f[0] == 0xff && f[1] == 0xff);
        assert(f[3] == 0x81);
    }
}

static void check_broadcasts(DspHostServices svc, CobbaRfState *rf)
{
    static const uint8_t type[8] = {0x19, 0x1a, 0x1b, 0x1c, 0x1a, 0x1a, 0x1b, 0x1c};
    Rom4Dsp r;
    uint8_t expected[23];
    assert(rf && rf->bts.frozen);
    memset(svc.sim.plmn, 0xee, sizeof svc.sim.plmn);

    // BCCH reports carry the installed cell's identity and a ROM4 pad.
    for (unsigned tc = 0; tc < 8; ++tc) {
        rom4_reset(&r, &svc);
        r.radioPhase = ROM4_RP_SERVING_BCCH;
        r.reportsRemaining = 2;
        svc.clock.rtc_mono = tc * 51u * ROM4_CYCLES_PER_FRAME;
        rom4_rp_pump(&r, &svc);
        const MdiRec *rec = mdi_queue_peek(&r.q);
        assert(rec && rec->op == 0x80 && rec->len == 34);
        assert(rec->bytes[0] == 0x50 && rec->bytes[12] == type[tc]);
        assert(rec->bytes[3] == 0 && rec->bytes[4] == (tc * 51u >> 8));
        assert(rec->bytes[5] == (uint8_t)(tc * 51u));
        assert(gsm_bts_hle_si(&rf->bts, tc, expected));
        assert(!memcmp(rec->bytes + 10, expected, sizeof expected));
        assert(rec->bytes[33] == (type[tc] <= 0x1a ? 0 : 0x2b));
    }

    // Failed reads leave the destination untouched. A missing cell
    // cannot consume a pending report or advance the multiframe cursor.
    memset(expected, 0x5a, sizeof expected);
    assert(!dsp_radio_read_bcch(NULL, 0, expected));
    assert(!dsp_radio_read_bcch(&svc.radio, 8, expected));
    assert(!dsp_radio_read_bcch(&svc.radio, 0, NULL));
    cobba_rf_bind_radio(&svc.radio, NULL);
    assert(!dsp_radio_read_bcch(&svc.radio, 0, expected));
    for (unsigned i = 0; i < sizeof expected; ++i) assert(expected[i] == 0x5a);
    rom4_reset(&r, &svc);
    r.radioPhase = ROM4_RP_SERVING_BCCH;
    r.pagePchActive = 1;
    r.reportsRemaining = 3;
    r.bcchFrameValid = 1;
    r.bcchFrameNumber = ROM4_HYPERFRAME - 51u;
    rom4_rp_pump(&r, &svc);
    assert(!mdi_queue_peek(&r.q) && r.reportsRemaining == 3);
    assert(r.bcchFrameNumber == ROM4_HYPERFRAME - 51u);
    assert(r.nextReportCycle == svc.clock.rtc_mono + ROM4_CYCLES_PER_FRAME);
    cobba_rf_bind_radio(&svc.radio, rf);
    svc.clock.rtc_mono = r.nextReportCycle;
    rom4_rp_pump(&r, &svc);
    const MdiRec *rec = mdi_queue_peek(&r.q);
    assert(rec && rec->bytes[0] == 0x50 && rec->bytes[12] == 0x19);
    assert(r.bcchFrameNumber == 0 && r.reportsRemaining == 2);
}

int main(void) {
    test_hle_incoming();
    Rom4Dsp r;
    DspHostServices svc;

    memset(&svc, 0, sizeof svc);
    memset(ring_mem, 0, sizeof ring_mem);
    svc.mem.base = ring_mem;
    svc.mem.mask = 0xFFFFu;
    svc.irq.raise_fiq = noop_fiq;
    // Install the DCS1800 cell before asking the radio for BCCH data.
    static CobbaRfState rf_state;
    cobba_rf_state_init(&rf_state);
    {
        CobbaRfBtsConfig inst;
        memset(&inst, 0, sizeof inst);
        inst.lac = 1; inst.cid = 1; inst.arfcn = 600; inst.bsic = 5;
        inst.agch_assignment_valid = 1;
        inst.agch_tn = 1; inst.agch_subslot = 0; inst.agch_tsc = 5;
        inst.agch_arfcn = 600;
        inst.lab_carrier_override = 600;
        CobbaRfOwner owner = cobba_rf_owner_from_state(&rf_state);
        cobba_rf_install_bts_config(&owner, &inst);
    }
    cobba_rf_bind_radio(&svc.radio, &rf_state);
    // Fake MDIRCV ring reads FULL (producer parked at the last slot, consumer at
    // the first), so the emitted 8B stays at the FIFO head for inspection.
    svc.fw.mdircv_tail = 0x100u;
    svc.fw.mdircv_head = 0x102u;
    ring_mem[0x100] = 0x00; ring_mem[0x101] = 0xE3;
    ring_mem[0x102] = 0x00; ring_mem[0x103] = 0x80;

    check_broadcasts(svc, &rf_state);
    test_rom6_bcch(svc, &rf_state.bts);

    // --- Serving level rises across rounds, flag always set ------------------
    for (unsigned round = 0; round < 3; ++round) {
        memset(&r.q, 0, sizeof r.q);
        r.radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
        r.reportsRemaining = 1;
        r.searchRound = (uint8_t)round;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        check_8b(mdi_queue_peek(&r.q), round);
    }

    // --- Sync still needs three measurement rounds first ---------------------
    // (a single 8B must NOT advance: the firmware budgets rounds of history).
    r.radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
    r.reportsRemaining = 0;
    r.searchRound = 2;
    rom4_handle_mdi(&r, &svc, 0x1a, NULL, 0);
    assert(r.radioPhase == ROM4_RP_CANDIDATE_MEASUREMENT);
    assert(r.reportsRemaining == 1);
    r.radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
    r.reportsRemaining = 0;
    r.searchRound = 3;
    rom4_handle_mdi(&r, &svc, 0x1a, NULL, 0);
    assert(r.radioPhase == ROM4_RP_CANDIDATE_SYNC);
    assert(r.reportsRemaining == 2);

    // --- Sync pair opens with an 8B, then SCH blocks --------------------------
    // (the acquisition report precedes the sync blocks; the sync never
    // re-emits 8B after its first report).
    r.radioPhase = ROM4_RP_CANDIDATE_SYNC;
    r.reportsRemaining = 2;
    assert(rom4_next_report_type(&r) == 0x8b);
    r.reportsRemaining = 1;
    assert(rom4_next_report_type(&r) == 0x80);

    // --- A cold band search opens measured: 8B, then SCH ----------------------
    // (the COSIM oracle answers the first SEARCH_LIST with candidates,
    // serving carrier on top — 87/87 empties derail the firmware into
    // DEACTIVATE and cost ~26M steps per registration).
    {
        uint8_t search[68];
        memset(search, 0, sizeof search);
        rom4_reset(&r, &svc);
        rom4_handle_mdi(&r, &svc, 0x1a, search, sizeof search);
        assert(r.radioPhase == ROM4_RP_INITIAL_SEARCH);
        assert(r.reportsRemaining == 8);
        assert(rom4_next_report_type(&r) == 0x8b);
        r.reportsRemaining = 3;
        assert(rom4_next_report_type(&r) == 0x8b);
        r.reportsRemaining = 2;
        assert(rom4_next_report_type(&r) == 0x8b);
        r.reportsRemaining = 1;
        assert(rom4_next_report_type(&r) == 0x80);
    }

    // --- Dual-band paces the initial train slow; single-band camps fast ----
    // (700 vs 1 frame first-train defer; seven ALL_RSSI rounds either way).
    {
        uint8_t search[68];
        memset(search, 0, sizeof search);
        rom4_reset(&r, &svc);
        assert(r.dual_band == 0);
        rom4_handle_mdi(&r, &svc, 0x1a, search, sizeof search);
        assert(r.reportsRemaining == 8);
        assert(r.nextReportCycle == 1u * 60000u);
        rom4_reset(&r, &svc);
        r.dual_band = 1;
        rom4_handle_mdi(&r, &svc, 0x1a, search, sizeof search);
        assert(r.reportsRemaining == 8);
        assert(r.nextReportCycle == 700u * 60000u);
        assert(rom4_next_report_type(&r) == 0x8b);
    }

    // --- Peer reports name the seeded serving carrier ----------------------
    // (legacy ARFCN 1 default; a DCS1800 seed puts 600 = 0x0258 on top of
    // the 8B and in the 0x80 ReceivedBlock/IA carrier fields).
    {
        memset(&r.q, 0, sizeof r.q);
        rom4_reset(&r, &svc);
        r.radioPhase = ROM4_RP_CANDIDATE_MEASUREMENT;
        r.reportsRemaining = 1;
        r.searchRound = 0;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *rec0 = mdi_queue_peek(&r.q);
        assert(rec0 != NULL && rec0->op == 0x8b);
        assert(rec0->bytes[2] == 0x00 && rec0->bytes[3] == 0x01);
        memset(&r.q, 0, sizeof r.q);
        r.servingArfcn = 600;
        r.reportsRemaining = 1;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *rec600 = mdi_queue_peek(&r.q);
        assert(rec600 != NULL && rec600->op == 0x8b);
        assert(rec600->bytes[2] == 0x02 && rec600->bytes[3] == 0x58);
        memset(&r.q, 0, sizeof r.q);
        r.radioPhase = ROM4_RP_CANDIDATE_SYNC;
        r.reportsRemaining = 1;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *blk600 = mdi_queue_peek(&r.q);
        assert(blk600 != NULL && blk600->op == 0x80);
        assert(blk600->bytes[6] == 0x02 && blk600->bytes[7] == 0x58);
        uint8_t filler[23];
        gsm_bts_si3_l2(&rf_state.bts.cfg, filler);
        assert(blk600->bytes[0] == 0x40 && blk600->bytes[33] == 0x2b);
        assert(!memcmp(blk600->bytes + 10, filler, sizeof filler));
    }

    // --- 0x83 is live: ramps B2 up with syncs, C7/0001 once served -------
    // (102M COSIM bars oracle: B2 early, BB mid-sync, C1-C7 served with the
    // 0001 prefix; flat B2 drops NSE-6 at its revalidation timer).
    {
        memset(&r.q, 0, sizeof r.q);
        rom4_reset(&r, &svc);
        r.radioPhase = ROM4_RP_SERVING_BCCH;
        r.reportsRemaining = 1;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *s0 = mdi_queue_peek(&r.q);
        assert(s0 != NULL && s0->op == 0x83);
        assert(s0->bytes[0] == 0x00 && s0->bytes[1] == 0x00);
        assert(s0->bytes[2] == 0xb2 && s0->bytes[3] == 0xb2 && s0->bytes[5] == 0x04);
        memset(&r.q, 0, sizeof r.q);
        r.schStreak = 9;
        r.reportsRemaining = 1;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *s9 = mdi_queue_peek(&r.q);
        assert(s9 != NULL && s9->op == 0x83);
        assert(s9->bytes[1] == 0x00);
        assert(s9->bytes[2] == 0xbb && s9->bytes[3] == 0xbb && s9->bytes[5] == 0x04);
        memset(&r.q, 0, sizeof r.q);
        r.servingSeen = 1;
        r.schStreak = 21;
        r.reportsRemaining = 1;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *ss = mdi_queue_peek(&r.q);
        assert(ss != NULL && ss->op == 0x83);
        assert(ss->bytes[0] == 0x00 && ss->bytes[1] == 0x01);
        assert(ss->bytes[2] == 0xc7 && ss->bytes[3] == 0xc7 && ss->bytes[5] == 0x04);
    }

    // --- serveDefer overrides only the 51-frame serving cycle ---------------
    {
        memset(&r.q, 0, sizeof r.q);
        rom4_reset(&r, &svc);
        r.serveDefer = 5;
        rom4_rp_defer(&r, 1000u, 51u);
        assert(r.nextReportCycle == 1000u + 5u * ROM4_CYCLES_PER_FRAME);
        rom4_rp_defer(&r, 1000u, 1u);
        assert(r.nextReportCycle == 1000u + ROM4_CYCLES_PER_FRAME);
        rom4_rp_defer(&r, 1000u, 700u);
        assert(r.nextReportCycle == 1000u + 700u * ROM4_CYCLES_PER_FRAME);
    }

    // --- 0x83 serving scalar matches the oracle: 6 bytes ---------------------
    // ([00,00,B2,B2,00,04]). The old 8-byte C4 form left newer-family
    // meters dark: 3210 showed the operator with no signal, then dropped.
    {
        memset(&r.q, 0, sizeof r.q);
        rom4_reset(&r, &svc);
        r.radioPhase = ROM4_RP_SERVING_BCCH;
        r.reportsRemaining = 1;
        r.registered = 0; r.pagePchActive = 0;
        r.nextReportCycle = 0;
        rom4_rp_pump(&r, &svc);
        const MdiRec *rec83 = mdi_queue_peek(&r.q);
        assert(rec83 != NULL);
        assert(rec83->op == 0x83);
        assert(rec83->len == 6);
        assert(rec83->bytes[0] == 0x00 && rec83->bytes[1] == 0x00);
        assert(rec83->bytes[2] == 0xb2 && rec83->bytes[3] == 0xb2);
        assert(rec83->bytes[4] == 0x00 && rec83->bytes[5] == 0x04);
    }

    // --- 0C form byte discriminates; RA=0x00 is a valid request ----------------
    {
        uint8_t cfg[8] = { 0x00, 0x01, 0x00, 0x02, 0x00, 0x37, 0x00, 0x00 };
        uint8_t rach[8] = { 0x00, 0x00, 0x00, 0x6A, 0x00, 0x10, 0x2C, 0xAC };
        rom4_reset(&r, &svc);
        r.radioPhase = ROM4_RP_SERVING_BCCH;
        r.reportsRemaining = 0;
        rom4_handle_mdi(&r, &svc, 0x0c, cfg, sizeof cfg);
        assert(r.radioPhase == ROM4_RP_SERVING_IDLE_RA);
        r.radioPhase = ROM4_RP_SERVING_BCCH;
        r.reportsRemaining = 0;
        rom4_handle_mdi(&r, &svc, 0x0c, rach, sizeof rach);
        assert(r.radioPhase == ROM4_RP_RANDOM_ACCESS);
        assert(r.reportsRemaining == 2);
        assert(r.accessRa == 0x00);
    }

    printf("rom4_allrssi: OK (measured+rising serving, 166B, measured cold search, 6B 83 oracle, 0C form byte)\n");
    return 0;
}
