/* Focused typed DSP protocol/topology fixtures used by the bridge contracts.
 *
 * These checks stay in a separate TU so the long historical bridge contract
 * characterization file does not grow while keeping the assertions in the
 * same binary and execution order.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "mad2/cobba.h"
#include "hw/cobba/cobba.h"
#include "models/model.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_rf_synth.h"

extern bool dsp_boot_rom4_sdcch_report_contract_test(void);
extern const ModelProfile model_5110;
extern const DspOps mad2_dsp_rom6;
extern const DspOps mad2_dsp_rom4;

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

/* These older handset profiles intentionally have no verified A1 image or RF
 * topology binding.  Synth bridge contracts exercise the ROM4 legacy route,
 * so bind that route explicitly in the fixture without changing production
 * profiles or claiming a handset topology fact. */
void dsp54_bridge_bind_synthetic_rom4_contract(Dct3Machine *mach,
                                         Dsp54BridgeCtx *bridge)
{
    Dsp54ImageSelection selection;

    if (!mach || !bridge)
        return;
    /* Pin the profile's catalog-known bytes explicitly.  The previous
     * protocol-only synthetic selection discarded both exact loader paths
     * and program/DROM digests, so the lazy backend correctly refused it. */
    selection = machine_select_dsp_image(mach->mad2.model, NULL);
    if (selection.error != DSP54_IMAGE_RESOLVE_OK ||
        selection.load_error != DSP54_IMAGE_RESOLVE_OK ||
        selection.protocol != DSP54_RF_PROTOCOL_ROM4 ||
        !selection.has_program_identity || !selection.has_drom_identity) {
        fprintf(stderr, "FAIL %s: expected pinned catalog ROM4 fixture\n",
                __func__);
        failures++;
        return;
    }
    mach->dsp_image = selection;
    mach->dsp_svc_valid = 0;
    bridge->tick_svc = machine_dsp_tick_services(mach);
    bridge->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
}

/* ROM6/HAGAR synth-profile separation (profile seam piece 1): a HAGAR-bound
 * profile latches P31/P32 raw with no divider unpack, no N-offset decode
 * and no tune/untune (the HAGAR word format has no recovered divider
 * formula); handled-codes match the legacy path. ROM4 and NULL profiles
 * keep the legacy unpack/decode (2727/0030 -> N=5031 -> ch1). */
static void test_hagar_synth_profile_separation(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    DspHostServices svc;
    CobbaRfState *rf;
    ModelProfile hagar_prof, rom4_prof;
    const ModelProfile *save_model;
    uint32_t n = 0;

    /* Check each accepted command protocol independently of the backend. */
    CHECK(!dsp54_rf_synth_profile_is_hagar(NULL));
    CHECK(!dsp54_rf_synth_profile_is_hagar(model_by_name("3210")));
    memset(&rom4_prof, 0, sizeof rom4_prof);
    rom4_prof.dsp = &mad2_dsp_rom4;
    rom4_prof.dsp_rf_protocol_mask =
        DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4);
    rom4_prof.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    CHECK(!dsp54_rf_synth_profile_is_hagar(&rom4_prof));
    memset(&hagar_prof, 0, sizeof hagar_prof);
    hagar_prof.dsp = &mad2_dsp_rom6;
    hagar_prof.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    hagar_prof.dsp_rf_protocol_mask =
        DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM5);
    CHECK(dsp54_rf_synth_profile_is_hagar(&hagar_prof));
    hagar_prof.dsp_rf_protocol_mask =
        DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6);
    CHECK(dsp54_rf_synth_profile_is_hagar(&hagar_prof));

    /* The legacy divider vector the dispatch must preserve. */
    CHECK(dsp54_rf_synth_unpack(0x2727u, 0x0030u, &n));
    CHECK(n == 5031u);

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    c->tick_svc = machine_dsp_tick_services(&mach);
    svc = machine_dsp_services(&mach);
    rf = svc.radio.rf;
    CHECK(c != NULL && rf != NULL);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    save_model = m->model;

    /* HAGAR: the legacy ch1 pair latches raw and never touches the tuner.
     * Start tuned off-channel so both a tune (to ch1) and an untune (to
     * the sentinel) would be visible. */
    m->model = &hagar_prof;
    c->tick_svc.radio.dsp_image_error = DSP54_IMAGE_RESOLVE_OK;
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    rf->handset.synth_arfcn = 59u;
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    CHECK(c->sem.synth.band_control == 0x0010u);
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(c->sem.synth.pll_lo == 0x2727u);
    CHECK(c->sem.synth.pll_hi == 0x0030u);
    CHECK(c->sem.synth.pll_valid == 2u);
    CHECK(c->sem.synth.staged_lo == 0x2727u);
    CHECK(rf->handset.synth_arfcn == 59u);
    /* A junk hi word latches raw too: no 0030-tag meaning on this path. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x1234u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0040u));
    CHECK(c->sem.synth.pll_lo == 0x1234u);
    CHECK(c->sem.synth.pll_hi == 0x0040u);
    CHECK(rf->handset.synth_arfcn == 59u);
    /* A P0C band-bit edge re-decodes nothing. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    CHECK(rf->handset.synth_arfcn == 59u);

    /* ROM4: the same pair reaches the legacy decode and tunes ch1. */
    m->model = &rom4_prof;
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    memset(&c->sem.synth, 0, sizeof c->sem.synth);
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    CHECK(c->sem.synth.pll_valid == 1u);

    /* NULL model keeps the legacy path (no crash, still tunes ch1). */
    m->model = NULL;
    memset(&c->sem.synth, 0, sizeof c->sem.synth);
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);

    m->model = save_model;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

/* ROM6/HAGAR RT-class inverse: only unique current arithmetic candidates
 * decode; overlaps and other tags stay opaque. 48C6/48C8/4926 are known
 * GSM/DCS collisions. Unique vectors include GSM 25/38/124 and DCS
 * 512/586/700/885. */
static void test_hagar_rt_decode_tunes(void)
{
    Dct3Machine mach;
    Mad2 *m = &mach.mad2;
    Dsp54BridgeCtx *c;
    DspHostServices svc;
    CobbaRfState *rf;
    ModelProfile hagar_prof, rom4_prof;
    const ModelProfile *save_model;
    uint16_t channel = UINT16_MAX;

    /* Ambiguous GSM/DCS overlap words are not resolved by range priority. */
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C6u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(channel == UINT16_MAX);
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(channel == UINT16_MAX);
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x4926u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(channel == UINT16_MAX);
    /* Unique small-A candidates, including the band-edge after the overlap. */
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x4938u, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 25u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x4952u, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 38u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x4ABEu, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 124u);

    /* Large-A vectors (XD4=0x2142). */
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x4642u, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 512u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x46CCu, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 586u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x47BEu, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 700u);
    channel = UINT16_MAX;
    CHECK(dsp54_rf_synth_decode_hagar_rt(0x4937u, 0x4400u,
                                         DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                         &channel));
    CHECK(channel == 885u);

    /* Gates: bit6-set R, unknown tags, constant mismatch, NULL, tiny lo. */
    channel = UINT16_MAX;
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48E8u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(channel == UINT16_MAX);
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4680u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4000u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4100u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4A80u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x0030u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));
    CHECK(channel == UINT16_MAX);
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4400u,
                                          0x1300u, 0x2300u, &channel));
    CHECK(channel == UINT16_MAX);
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x48C8u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          NULL));
    CHECK(!dsp54_rf_synth_decode_hagar_rt(0x0010u, 0x4400u,
                                          DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
                                          &channel));

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_5110);
    c = (Dsp54BridgeCtx *)m->dsp_backend;
    c->tick_svc = machine_dsp_tick_services(&mach);
    svc = machine_dsp_services(&mach);
    rf = svc.radio.rf;
    CHECK(c != NULL && rf != NULL);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    CHECK(cobba_rf_enabled(&cobba_owner));
    rf->radio.on = 1;
    save_model = m->model;
    memset(&hagar_prof, 0, sizeof hagar_prof);
    hagar_prof.dsp = &mad2_dsp_rom6;
    hagar_prof.dsp_rf_protocol_mask =
        DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6);
    hagar_prof.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    memset(&rom4_prof, 0, sizeof rom4_prof);
    rom4_prof.dsp = &mad2_dsp_rom4;
    rom4_prof.dsp_rf_protocol_mask =
        DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4);
    rom4_prof.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;

    /* HAGAR P32 retains raw commands but cannot tune before a P04 delivery. */
    m->model = &hagar_prof;
    c->tick_svc.radio.dsp_image_error = DSP54_IMAGE_RESOLVE_OK;
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_HAGAR;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x4952u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x4400u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    CHECK(c->sem.synth.pll_lo == 0x4952u);
    CHECK(c->sem.synth.pll_hi == 0x4400u);
    CHECK(c->sem.synth.pll_valid == 2u);
    CHECK(c->sem.synth.staged_lo == 0x4952u);
    /* Retained ambiguous +66-jump pair also waits for delivery. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x4926u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x4400u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    /* Large-A retained command also waits for the timed delivery path. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x46CCu));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x4400u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* Unknown tag: latched raw, carrier untouched. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x4952u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x4680u));
    CHECK(c->sem.synth.pll_lo == 0x4952u);
    CHECK(c->sem.synth.pll_hi == 0x4680u);
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    /* Bit6-set pair: same opaque outcome. */
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x48E8u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x4400u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);
    /* A P0C band-bit edge re-decodes nothing. */
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0010u));
    CHECK(!dsp54_rf_synth_port_write(c, 0x0Cu, 0x0000u));
    CHECK(rf->handset.synth_arfcn == COBBA_RF_ARFCN_UNTUNED);

    /* ROM4 and NULL profiles keep the legacy decode (2727/0030 -> ch1). */
    m->model = &rom4_prof;
    c->tick_svc.radio.dsp_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    c->tick_svc.radio.rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    memset(&c->sem.synth, 0, sizeof c->sem.synth);
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);
    m->model = NULL;
    memset(&c->sem.synth, 0, sizeof c->sem.synth);
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    CHECK(dsp54_rf_synth_port_write(c, 0x31u, 0x2727u));
    CHECK(dsp54_rf_synth_port_write(c, 0x32u, 0x0030u));
    CHECK(rf->handset.synth_arfcn == 1u);

    m->model = save_model;
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

int dsp54_bridge_typed_fixture_test(void)
{
    CHECK(dsp_boot_rom4_sdcch_report_contract_test());
    test_hagar_synth_profile_separation();
    test_hagar_rt_decode_tunes();
    return failures;
}
