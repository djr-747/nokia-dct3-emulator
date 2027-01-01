#include "dsp54_bridge_test_common.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static char scan_clock_last_burst(Dsp54BridgeCtx *c, uint16_t arfcn)
{
    char tag;
    int peak;
    CHECK(bridge_test_read_window(c, arfcn, &tag, &peak));
    return tag;
}

/* NSE-1 v5.30 writes the low divider word at P31 and the 0030 tag at
 * P32. The legacy IF offset is 5030. Exercise the decoder that actually
 * drives the receiver, including both edges of its 10-bit channel range. */
static void test_legacy_synth_pair(void)
{
    uint16_t channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2A04u, 0x0006u, &channel));
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2727u, 0x0020u, &channel));
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2725u, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2726u, 0x0030u, &channel));
    CHECK(channel == 0u);
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2727u, 0x0030u, &channel));
    CHECK(channel == 1u);
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2728u, 0x0030u, &channel));
    CHECK(channel == 2u);
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2F25u, 0x0030u, &channel));
    CHECK(channel == 1023u);
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0, 0x2F26u, 0x0030u, &channel));
    CHECK(channel == 1023u);
}

/* Exercise the NME-3 wiring on the common single-band ROM4 fixture.
 * The reference phone must continue to use the direct divider. */
static void test_plussa_timed_divider(void)
{
    Dct3Machine mach;
    const uint16_t done = DSP54_REQUEST_OUTPUT_COMPLETE_BIT;
    const uint64_t start = 1200u;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_6110);
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c && c->dsp);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c->selected_image_protocol_valid = 1u;
    CobbaRfState *rf = &mach.cobba_rf;
    rf->radio.on = 1;
    CHECK(dsp54_bridge_plussa_output_selected(c));
    c->tick_svc.radio.rf_timed_divider = 0;
    CHECK(!dsp54_bridge_plussa_output_selected(c));
    c->tick_svc.radio.rf_timed_divider = 1;
    CHECK(dsp54_bridge_plussa_output_selected(c));
    CHECK(!dsp54_bridge_timed_output_selected(c));
    dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
    dsp54_bridge_timed_output_init(&c->timed_output);
    CHECK(dsp54_bridge_rf_counter_write_top(&c->rf_frame_counter, 4999u, start) ==
          DSP54_RF_COUNTER_OK);
    CHECK(dsp54_bridge_rf_counter_write_load(&c->rf_frame_counter, 0u, start) ==
          DSP54_RF_COUNTER_OK);
    timed_output_test_clock(c, start);

    /* Direct acquisition sweep, followed by a timed neighbour measurement. */
    c54x_port_write(c, 0x02u, done);
    c54x_port_write(c, 0x30u, 0u);
    c54x_port_write(c, 0x31u, 0x2727u);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(rf->handset.synth_arfcn == 1u);
    c54x_port_write(c, 0x02u, 0u);
    c54x_port_write(c, 0x31u, 0x278Eu);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(rf->handset.synth_arfcn == 1u);
    c54x_port_write(c, 0x04u, 0x09ECu);
    CHECK(c->port4_latch == 0x09ECu);
    CHECK(c->timed_output.pending && c->timed_output.deadline_valid);
    uint64_t due = c->timed_output.deadline_rtc_mono;
    CHECK(due > start);
    timed_output_test_clock(c, due - 1u);
    c54x_port_write(c, 0x31u, 0x2727u);
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(!(c->requests.pending & done));
    timed_output_test_clock(c, due);
    c54x_port_write(c, 0x32u, 0x0030u);
    CHECK(rf->handset.synth_arfcn == 40u);
    CHECK(c->requests.pending & done);
    CHECK(!c->timed_output.pending);
    c54x_port_write(c, 0x01u, done);
    CHECK(!(c->requests.pending & done));

    /* P04 can be reused for capture after the return has been scheduled. */
    c54x_port_write(c, 0x04u, 0x0FB4u);
    const uint64_t back = c->timed_output.deadline_rtc_mono;
    CHECK(back > due);
    c54x_port_write(c, 0x02u, done);
    c54x_port_write(c, 0x04u, 0x3A98u);
    CHECK(c->port4_latch == 0x3A98u);
    CHECK(c->timed_output.target == 0x0FB4u);
    CHECK(c->timed_output.deadline_rtc_mono == back);
    timed_output_test_clock(c, back);
    dsp54_bridge_timed_output_service(c, (Dsp54MachineStamp){back, back}, back);
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(c->requests.pending & done);
    c54x_port_write(c, 0x01u, done);
    c54x_port_write(c, 0x02u, 0u);
    c54x_port_write(c, 0x04u, 0x3A98u);
    CHECK(!c->timed_output.deadline_valid);
    CHECK(!(c->requests.pending & done));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_port3_readback_latch(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    uint16_t value;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110); m = &mach.mad2;
    Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)m->dsp_backend;
    CHECK(c != NULL);
    /* 9A-11: port callbacks take the bridge ctx; host services arrive via
     * the dispatch-fresh cache, seeded here as dispatch would project it. */
    c->tick_svc = machine_dsp_tick_services(&mach);

    /* Normal receive setup: the resident PORTR/OR/PORTW sequence must retain
     * bit 8 while bit 0 opens and closes the FIFO readout. */
    c54x_port_write(c, 0x03u, 0x0100u);
    value = c54x_port_read(c, 0x03u);
    CHECK(value == 0x0100u);
    c54x_port_write(c, 0x03u, (uint16_t)(value | 0x0005u));
    value = c54x_port_read(c, 0x03u);
    CHECK(value == 0x0105u);
    c54x_port_write(c, 0x03u, (uint16_t)(value & 0xFFFEu));
    CHECK(c54x_port_read(c, 0x03u) == 0x0104u);

    /* Traffic setup uses a different hardware profile but the same latch
     * semantics; no descriptor or DSP-private memory participates. */
    c54x_port_write(c, 0x03u, 0x0050u);
    value = c54x_port_read(c, 0x03u);
    c54x_port_write(c, 0x03u, (uint16_t)(value | 0x0005u));
    CHECK(c54x_port_read(c, 0x03u) == 0x0055u);
    value = c54x_port_read(c, 0x03u);
    c54x_port_write(c, 0x03u, (uint16_t)(value & 0xFFFEu));
    CHECK(c54x_port_read(c, 0x03u) == 0x0054u);

    /* P04=0032 selects the power-scan producer: clocked blocks carry the
     * synthetic scan tag. The selection is the live latch, never sticky:
     * P03-close edge below zeroes the latch with no replacing P04 write, and
     * scan production must end on that same edge. A sticky selection keeps
     * serving timing-less scan blocks into the hunt (observed: 'P' words
     * under p04=0000, no F/S reads, park at 02). */
    c54x_port_write(c, 0x04u, 0x0032u);
    CHECK(c->port4_latch == 0x0032u);
    CHECK(ctsi_rx_scan_block_profile_active());
    CHECK(scan_clock_last_burst(c, 1u) == 'P');
    c54x_port_write(c, 0x03u, 0x0001u);
    CHECK(c->port4_latch == 0x0032u);
    CHECK(ctsi_rx_scan_block_profile_active());
    c54x_port_write(c, 0x03u, 0x0000u);
    CHECK(c->port4_latch == 0u);
    CHECK(!ctsi_rx_scan_block_profile_active());
    CHECK(scan_clock_last_burst(c, 1u) != 'P');
    c54x_port_write(c, 0x03u, 0x0001u);
    c54x_port_write(c, 0x03u, 0x0000u);
    CHECK(!ctsi_rx_scan_block_profile_active());
    CHECK(scan_clock_last_burst(c, 1u) != 'P');
    c54x_port_write(c, 0x04u, 0x0834u);
    CHECK(c->port4_latch == 0x0834u);
    CHECK(!ctsi_rx_scan_block_profile_active());
    c54x_port_write(c, 0x03u, 0x0001u);
    c54x_port_write(c, 0x03u, 0x0000u);
    CHECK(c->port4_latch == 0u);

    machine_dsp_backend_reset(&mach, mad2_active_dsp(m));
    /* Reset zeroes the ctx envelope including the services cache; dispatch
     * re-projects before the next tick, mirrored here. */
    c->tick_svc = machine_dsp_tick_services(&mach);
    CHECK(c54x_port_read(c, 0x03u) == 0u);
    CHECK(c->port4_latch == 0u);
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* The dual-band ROMs use the external P0C bit as the band discriminator;
 * the same packed PLL word therefore has different meanings on either side
 * of that latch.  Keep these cases at the pure decoder seam so they remain
 * independent of the bridge's port ordering while the wiring is exercised
 * by the runtime traces. */
static void test_dualband_synth_decode(void)
{
    uint16_t channel = UINT16_MAX;

    /* 7110/3210 GSM-side N=10062 (even, decoded as N/2=5031). */
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF71_187, 0x0010u,
                                0x4E8Eu, 0x0030u, &channel));
    CHECK(channel == 1u);

    /* 6150 NSM-1 v5.23 real trace vectors: IF73/193 GSM uses the physical
     * direct-N divider (N=5040+ARFCN), not IF71/187's N/2 scale. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF73_193, 0x0010u,
                                0x2731u, 0x0030u, &channel));
    CHECK(channel == 1u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF73_193, 0x0010u,
                                0x282Cu, 0x0030u, &channel));
    CHECK(channel == 124u);
    /* N=10082 (0x4EA2) is the doubled old-scale encoding of ARFCN 1;
     * accepting it would select the wrong physical divider. */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF73_193, 0x0010u,
                                 0x4EA2u, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);

    /* The same profiles' DCS-side N=9961 is selected by P0C low. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF71_187, 0x0000u,
                                0x4DA9u, 0x0030u, &channel));
    CHECK(channel == 512u);

    /* 6150's DCS receive offset is distinct; N=9993 is ARFCN 514. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF73_193, 0x0000u,
                                0x4E09u, 0x0030u, &channel));
    CHECK(channel == 514u);
    /* A DCS transmit-side N=4877 must not be accepted as an RX tune. */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF73_193, 0x0000u,
                                 0x260Du, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);

    /* Invalid tags and odd GSM-side N values are rejected. */
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF71_187, 0x0010u,
                                 0x4E8Eu, 0x0020u, &channel));
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF71_187, 0x0010u,
                                 0x4EAFu, 0x0030u, &channel));

    /* The legacy 5110 contract remains unchanged. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0x0000u,
                                0x2727u, 0x0030u, &channel));
    CHECK(channel == 1u);
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_LEGACY, 0x0000u,
                                 0x2727u, 0x0020u, &channel));
}

/* Exercise the bridge-owned ordering state: P31 stages a PLL word, P32
 * completes it, and a later P0C edge must re-evaluate that retained word.
 * Invalid setup words must not erase a valid completed pair. */
static void test_dualband_synth_port_ordering(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_7110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    rf->bts.assignment_generation = 17u;
    rf->radio.rx_assignment.valid = 1u;
    rf->radio.rx_assignment.generation = 17u;

    /* Select the GSM-side band before an odd N: the completed pair is invalid. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x4DA9u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    /* The P0C transition must re-evaluate the retained PLL pair as DCS 512. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    CHECK(rf->handset.synth_arfcn == 512u);

    /* A non-0030 setup word cannot replace the completed PLL pair. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x1234u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0040u));
    CHECK(rf->handset.synth_arfcn == 512u);

    /* A completed but invalid dual-band pair untunes RX and preserves BTS. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x0000u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(rf->bts.assignment_generation == 17u);
    CHECK(rf->radio.rx_assignment.generation == 17u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* ROM TX/RX builder mirror (mask-ROM fns 3FFB/4006, selected at A261):
 * a queued P31/P32 pair satisfying the TX-builder arithmetic against the
 * live words (N == [0x1931] + [0x216C]) with both A261 flag bits clear is
 * TX-built and must never retune RX; anything else keeps the historical RX
 * decode, including the <5041 reject rule. The legacy 5110 section below
 * pins the formula-tie case (single offset: formula always ties, RX wins);
 * the camped-TX outcome has its own test. */
static void test_synth_tx_selector_pair_skips_rx_retune(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    uint16_t save1931, save194a, save194b, save216c;
    Dsp54 *savedsp;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_6150);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 5050u));

    /* TX builder: N=5051 == ch1 + TX offset, flags clear -> no RX retune
     * (legacy blanket-decodes this as RX ch11). */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* RX selector: flag bit set -> same pair tunes RX ch11. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0200u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 11u);

    /* RX scan pair: N=5041 is not TX-consistent (5041-5050 underflows) ->
     * tunes RX ch1 even with the TX channel programmed and flags clear. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2731u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);

    /* Channel-0 runt: N=5050 == 0 + TX offset, flags clear -> no RX retune
     * (legacy blanket-decodes this as RX ch10). */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Au));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* Fail-safe: unreadable selector (no core) keeps the legacy RX tune. */
    savedsp = c->dsp;
    c->dsp = NULL;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 11u);
    c->dsp = savedsp;

    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* Legacy 5110 tie case: TX residue present but the formula ties on the
     * single offset, so RX wins and the pair still tunes. */
    machine_init(&mach, &model_5110);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner2.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner2));
    rf->radio.on = 1;
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* LEGACY camped-TX (6110 MO RACH-TX 27A2/0030, N=5090): the single-band
 * ROM ties both offsets at 5030, so the pair RX-decodes VALID (ch60)
 * while TX-built for the camped carrier.  Camped (channel word on-camp,
 * TX-branch flags, formula-miss) it must be consumed latched: no retune,
 * and a later P0C edge must never resurrect it as RX ch60.  Off-camp
 * (scan probe) or under the RX selector (flag bit set) it keeps the
 * historical tune; the formula-tie pair (2727/0030, N=5031) always tunes. */
static void test_legacy_synth_camped_tx_swallow(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    uint16_t save1931, save194a, save194b, save216c;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_6110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    /* Measured live words at the 6110 send-time pair. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 5030u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0400u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0401u));

    /* Camped on ch1: TX-built pair consumed, carrier and lock untouched. */
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x27A2u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 1);
    /* Consumed latched: a P0C band-bit edge cannot resurrect it as ch60. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    CHECK(rf->handset.synth_arfcn == 1u);

    /* NME-3/PLUSSA, same serving selector. A receive profile in the
     * phase bank owns its queued divider before the next gate opens. */
    c->rx.compare_selected = 1u;
    c->port3_latch = 0x0154u;
    c->port4_latch = 0x0299u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x278Eu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 40u && !rf->bts_locked);
    c->rx.compare_selected = c->port3_latch = c->port4_latch = 0u;

    /* Scan probe (channel word off-camp): historical tune to ch60. */
    rf->handset.synth_arfcn = 59u;
    rf->bts_locked = 0;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x27A2u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 60u);

    /* RX selector (flag bit set): fail-safe to the RX tune. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0200u));
    rf->handset.synth_arfcn = 1u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x27A2u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 60u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0400u));

    /* Formula tie (2727/0030, N=5031 == ch1 + offset): RX wins, tunes. */
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);

    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* Dual-band TX pair that fails the RX decode (6150 TCH per-UL-burst
 * N=5051/P0C=0x0000): TX-built, so it must be swallowed — the camped RX
 * carrier and fresh lock survive — and consumed, so a later P0C edge can
 * never re-decode it as RX ch11.  The same pair under the RX selector is
 * non-TX invalid and keeps the REJECT contract (untunes). */
static void test_dualband_synth_tx_pair_swallow_on_invalid_decode(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    uint16_t save1931, save194a, save194b, save216c;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_6150);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    /* TCH band state: P0C bit4 clear while TX pairs program. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 5050u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));

    /* Camped TCH receiver: TX pair swallowed, carrier and fresh lock kept
     * (pre-fix: REJECT untunes to dead air). */
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = rf->radio.fn;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 1);

    /* Consumed: a later P0C edge must not re-decode the TX pair as RX ch11
     * (pre-fix: the fresh pair tunes 11). */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    CHECK(rf->handset.synth_arfcn == 1u);

    /* Same pair under the RX selector: non-TX invalid, still REJECTs. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0200u));
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* Dedicated/TCH: even a camping-era-stale lock survives the TX swallow
     * (pure no-op consume — receiver stays tuned, lock untouched). */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    rf->radio.rx_assignment.valid = 1u;
    rf->radio.rx_assignment.channel_type = 1u;
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 1);

    /* Acquisition/scan: a P0C-gated formula hit on a stale lock still
     * releases (scan-time TX probing swallows with stale-lock release;
     * P0C-clear pairs on the camped carrier take the camped consume above
     * instead and keep the lock). */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    rf->radio.rx_assignment.valid = 0u;
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 0);

    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* NSK (5130/6130, DCS1800) / NSB (5190/6190, PCS1900) divider decode.
 * Live-ROM vectors (30M-step SYNTHTRACE captures, P0C bit4 clear throughout;
 * no bit4-set pair on any of the four builds):
 *   NSK scan N=6591 (lo 0x333F) -> DCS 512; lab cell N=6679 (0x3417) -> 600;
 *   NSB scan N=7216 (lo 0x3830) -> PCS 512; lab cell N=7304 (0x3908) -> 600.
 * The GSM side keeps the historical blanket decode (no ROM evidence there),
 * as does a band-side N outside the DCS/PCS window (e.g. the TX-builder
 * channel-0 runts N=6039/6739, which the port-level test below swallows). */
static void test_nsk_nsb_synth_decode(void)
{
    uint16_t channel = UINT16_MAX;

    /* Profile binding: the four models opt into the new decoders. */
    CHECK(model_5130.rf_synth_model == RF_SYNTH_NSK);
    CHECK(model_6130.rf_synth_model == RF_SYNTH_NSK);
    CHECK(model_5190.rf_synth_model == RF_SYNTH_NSB);
    CHECK(model_6190.rf_synth_model == RF_SYNTH_NSB);

    /* NSK DCS leg: N = 6079 + ARFCN over [512,885]. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0021u,
                                0x333Fu, 0x0030u, &channel));
    CHECK(channel == 512u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0021u,
                                0x3417u, 0x0030u, &channel));
    CHECK(channel == 600u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0000u,
                                0x3634u, 0x0030u, &channel));
    CHECK(channel == 885u);
    /* Just past the window: neither DCS nor blanket admits N=6965. */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0021u,
                                 0x3635u, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);

    /* NSK out-of-window N falls back to the historical blanket decode:
     * the ch0 runt N=6039 reads as RX ch1009 at decode level (the bridge
     * TX classifier swallows the TX-built instance before it can tune). */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0021u,
                                0x2F17u, 0x0030u, &channel));
    CHECK(channel == 1009u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0021u,
                                0x2ABCu, 0x0030u, &channel));
    CHECK(channel == 470u);

    /* NSK GSM side (P0C bit4 set): historical blanket, no ROM evidence. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0031u,
                                0x2727u, 0x0030u, &channel));
    CHECK(channel == 1u);
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_NSK, 0x0031u,
                                 0x2727u, 0x0020u, &channel));

    /* NSB PCS leg: N = 6704 + ARFCN over [512,810]. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0021u,
                                0x3830u, 0x0030u, &channel));
    CHECK(channel == 512u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0021u,
                                0x3908u, 0x0030u, &channel));
    CHECK(channel == 600u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0000u,
                                0x3A9Au, 0x0030u, &channel));
    CHECK(channel == 810u);
    /* Just past the window: N=7515 is admitted by neither leg. */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0021u,
                                 0x3A9Bu, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);

    /* NSB ch0 runt N=6739: outside both windows -> no decode (the bridge
     * TX classifier swallows the TX-built instance; cf. 6150's N=5050). */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0021u,
                                 0x3493u, 0x0030u, &channel));
    CHECK(channel == UINT16_MAX);

    /* NSB GSM side and out-of-window fallback mirror the NSK contract. */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0031u,
                                0x2727u, 0x0030u, &channel));
    CHECK(channel == 1u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode(RF_SYNTH_NSB, 0x0021u,
                                0x2ABCu, 0x0030u, &channel));
    CHECK(channel == 470u);
}

/* NSK/NSB TX-builder arming: the channel-0 runts (NSK N=6039 = 0 + [0x216C],
 * NSB N=6739) arrive with P0C bit4 CLEAR (DCS/PCS side), so the classifier's
 * GSM-only gate must not apply to these models. A TX-consistent pair is
 * latched consumed with no RX retune; anything else keeps the decode-level
 * contract above (RX tune, or the historical RX read when the selector
 * words are unreadable). */
static void test_nsk_nsb_synth_tx_swallow(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    uint16_t save1931, save194a, save194b, save216c;
    Dsp54 *savedsp;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5130);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    /* Capture P0C as the ROM holds it during the DCS scan (bit4 clear). */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0021u));
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 6039u));

    /* Channel-0 runt N=6039 == 0 + TX offset, flags clear -> swallowed
     * (pre-fix LEGACY blanket-decodes this as RX ch1009). */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 0u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2F17u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* Join-as-lock-only: a stale lock mapping is released by the TX pair
     * with no RX retune (fresh locks are preserved — see the 6150 test). */
    rf->handset.synth_arfcn = 600u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2F17u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 600u);
    CHECK(rf->bts_locked == 0);

    /* RX scan pair N=6679 is not TX-consistent (640 != 0) -> tunes DCS 600. */
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x3417u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 600u);

    /* RX selector: flag bit set -> the same runt pair tunes RX ch1009. */
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0200u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2F17u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1009u);

    /* Fail-safe: unreadable selector (no core) keeps the legacy RX tune. */
    savedsp = c->dsp;
    c->dsp = NULL;
    CHECK(dsp54_fixture_guest_store(savedsp, 0x194Au, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2F17u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1009u);
    c->dsp = savedsp;

    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));

    /* NSB twin: runt N=6739 == 0 + 6739 swallowed; N=7304 tunes PCS 600. */
    machine_init(&mach, &model_5190);
    m = &mach.mad2;
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner2.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner2));
    rf->radio.on = 1;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0021u));
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 6739u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 0u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x3493u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    /* Join-as-lock-only on the channel-less runt: stale lock released,
     * camped carrier kept. */
    rf->handset.synth_arfcn = 600u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x3493u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 600u);
    CHECK(rf->bts_locked == 0);
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x3908u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 600u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* Join-as-lock-only (6150 original-table TX pairs, N=5051): a TX-builder pair
 * must never retune RX, but it must release a STALE synth-lock mapping so
 * the ROM's next SCH commit takes a fresh mapping lock (epoch 3->4,
 * word187 reference form).  A fresh lock is preserved; meas/AGC/status/
 * serial/0x195D state is untouched.  Pre-fix code clears nothing (this test
 * fails on the stale-clear CHECKs); post-fix it passes. */
static void test_synth_tx_lock_only_releases_stale_lock(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    uint16_t save1931, save194a, save194b, save216c;
    uint16_t meas_a, meas_b, agc, status, reg5, reg6, done195d;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_6150);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    mad2_dsp_c54x_ensure_init(m);
    CHECK(c != NULL && c->dsp != NULL);
    if (!c || !c->dsp)
        return;
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    save1931 = dsp54_data_peek(c->dsp, 0x1931u);
    save194a = dsp54_data_peek(c->dsp, 0x194Au);
    save194b = dsp54_data_peek(c->dsp, 0x194Bu);
    save216c = dsp54_data_peek(c->dsp, 0x216Cu);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, 5050u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, 1u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, 0x0000u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, 0x0000u));

    /* Stale lock (lock2 mapping fn=1207, air now fn=1627): the TX pair
     * releases the flag without retuning RX or touching meas state. */
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    meas_a = c->cobba_par.meas_a; meas_b = c->cobba_par.meas_b;
    agc = c->cobba_par.agc; status = c->cobba_par.status;
    reg5 = c->cobba_regs.reg[5]; reg6 = c->cobba_regs.reg[6];
    done195d = dsp54_data_peek(c->dsp, 0x195Du);
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 0);
    CHECK(c->cobba_par.meas_a == meas_a);
    CHECK(c->cobba_par.meas_b == meas_b);
    CHECK(c->cobba_par.agc == agc);
    CHECK(c->cobba_par.status == status);
    CHECK(c->cobba_regs.reg[5] == reg5);
    CHECK(c->cobba_regs.reg[6] == reg6);
    CHECK(dsp54_data_peek(c->dsp, 0x195Du) == done195d);

    /* Fresh lock (mapping fn=1620, air fn=1627): preserved. */
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1620u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 1);

    /* Boundary: exactly one multiframe old stays; one more qs clears. */
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1627u - 51u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->bts_locked == 1);
    rf->bts_lock_fn = 1627u - 52u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->bts_locked == 0);

    /* Already unlocked: stays unlocked, still no retune. */
    rf->bts_locked = 0;
    rf->handset.synth_arfcn = 1u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 0);

    /* Post-release TX tail: the phone has accessed the network (RACH
     * served), so the camping-era lock is proven sync and must survive
     * the tail — post-release idle keeps the cycle-2 re-provision state
     * (locked, unassigned, camped) instead of stranding deaf. */
    rf->bts.rach.request_count = 2u;
    rf->radio.rx_assignment.valid = 0u;
    rf->handset.synth_arfcn = 1u;
    rf->bts_locked = 1;
    rf->bts_lock_fn = 1207u;
    rf->radio.fn = 1627u;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x273Bu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(rf->bts_locked == 1);
    CHECK(rf->radio.rx_assignment.valid == 0u);
    rf->bts.rach.request_count = 0u;

    CHECK(dsp54_fixture_guest_store(c->dsp, 0x1931u, save1931));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Au, save194a));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x194Bu, save194b));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x216Cu, save216c));
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* Shared scan: find two distinct valid carriers (lo_a/ch_a, lo_b/ch_b). */
static int dwell_scan_carriers(RfSynthModel model, uint16_t *lo_a,
                               uint16_t *lo_b, uint16_t *ch_a, uint16_t *ch_b)
{
    uint32_t lo;
    uint16_t ch = 0u;

    *lo_a = *lo_b = *ch_a = *ch_b = 0u;
    for (lo = 1u; lo <= 0xFFFFu && !*lo_b; ++lo) {
        if (!dsp54_rf_synth_decode(model, 0x0000u, (uint16_t)lo, 0x0030u, &ch))
            continue;
        if (!*lo_a) {
            *lo_a = (uint16_t)lo;
            *ch_a = ch;
        } else if (ch != *ch_a) {
            *lo_b = (uint16_t)lo;
            *ch_b = ch;
        }
    }
    return *lo_a && *lo_b;
}

/* A genuine unassigned retune into a closed stream re-seeds the dwell one
 * period ahead — but only with a lock mapping behind it (a previous
 * acquisition, written once by the SCH handoff and preserved across
 * retune resets). */
static void test_synth_tune_reseeds_with_mapping(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    RfSynthModel model;
    uint16_t lo_a, lo_b, ch_a, ch_b;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_7110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    rf->radio.rx_assignment.valid = 0u;
    model = (RfSynthModel)c->tick_svc.radio.rf_synth_model;
    CHECK(dwell_scan_carriers(model, &lo_a, &lo_b, &ch_a, &ch_b));

    /* DISARM-cleared dwell, stream closed, settled on ch_a, with a lock
     * mapping from an earlier acquisition. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    rf->handset.synth_arfcn = ch_a;
    rf->bts_lock_fn = 4242u;
    c->rf_block_next = 0u;
    c->tick_svc.clock.rtc_mono = 1000000u;

    CHECK(dsp54_rf_synth_port_write(c, 0x31u, lo_b));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == ch_b);
    CHECK(c->rf_block_next == 1000000u + 32u * 12u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* A retune with no lock mapping behind it (synth probing during the DSP
 * firmware download, as the 6150 does) installs nothing: the spurious
 * stream wedged the boot handshake. */
static void test_synth_tune_skips_install_without_mapping(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    CobbaRfState *rf;
    RfSynthModel model;
    uint16_t lo_a, lo_b, ch_a, ch_b;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_7110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    dsp54_bridge_bind_synthetic_rom4_contract(&mach, c);
    c->tick_svc = machine_dsp_tick_services(&mach);
    rf = &mach.cobba_rf;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_radio(&c->tick_svc.radio);
    CHECK(cobba_owner.state == rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    rf->radio.rx_assignment.valid = 0u;
    model = (RfSynthModel)c->tick_svc.radio.rf_synth_model;
    CHECK(dwell_scan_carriers(model, &lo_a, &lo_b, &ch_a, &ch_b));

    /* Same gap tune, but no acquisition ever ran: mapping stays zero. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    rf->handset.synth_arfcn = ch_a;
    rf->bts_lock_fn = 0u;
    rf->bts_lock_read = 0u;
    c->rf_block_next = 0u;
    c->tick_svc.clock.rtc_mono = 1000000u;

    CHECK(dsp54_rf_synth_port_write(c, 0x31u, lo_b));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == ch_b);
    CHECK(c->rf_block_next == 0u);

    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}


int dsp54_bridge_synth_decode_contract_tests(void)
{
    test_legacy_synth_pair();
    test_plussa_timed_divider();
    test_port3_readback_latch();
    test_dualband_synth_decode();
    test_dualband_synth_port_ordering();
    test_synth_tx_selector_pair_skips_rx_retune();
    test_legacy_synth_camped_tx_swallow();
    test_dualband_synth_tx_pair_swallow_on_invalid_decode();
    test_nsk_nsb_synth_decode();
    test_nsk_nsb_synth_tx_swallow();
    test_synth_tx_lock_only_releases_stale_lock();
    test_synth_tune_reseeds_with_mapping();
    test_synth_tune_skips_install_without_mapping();
    return failures;
}
