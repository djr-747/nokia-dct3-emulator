/* Dct3Machine composition root (refactor Phase 10.5a). */
#include "machine/machine.h"

#include "machine/warm_reset_internal.h"
#include "dsp/c54x/mad2_dsp_c54x.h"
#include "models/dsp_image_catalog.h"
#include "services/cobba_serial.h"
#include "gsm/bts/gsm_bts_hle.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Shared device-construction body (selection already resolved by the caller). */
static void mad2_init_body(Mad2 *m, const ModelProfile *prof, const DspOps *dsp_sel,
                           Dsp54RfProtocol protocol, int warm, void *existing_backend);

/* machine_from_mad2() recovers the owner by container cast: Mad2 must sit
 * at offset zero in Dct3Machine. */
_Static_assert(offsetof(Dct3Machine, mad2) == 0,
               "machine_from_mad2 needs Mad2 first in Dct3Machine");

/* Apply COBBA defaults before installing the cell. The cell needs the
 * SIM network identity seeded by the handset initialiser. */
static void machine_cobba_init(Dct3Machine *m, const ModelProfile *prof) {
    cobba_rf_state_init(&m->cobba_rf);   // owned RF/BTS runtime defaults
    cobba_rf_apply_model_profile(&m->cobba_rf, prof);
}

/* Effective lab-cell carrier, single source for the BTS install and the
 * HLE ROM serving-cell fields: BTS_ARFCN env wins, then the profile's
 * default carrier (single-band 1800 handsets), then legacy ARFCN 1. */
static int machine_lab_carrier(const ModelProfile *prof) {
    int carrier = gsm_bts_parse_carrier_override(getenv("BTS_ARFCN"));
    if (carrier <= 0 && prof && prof->default_arfcn >= 1u &&
        prof->default_arfcn <= 1023u)
        carrier = (int)prof->default_arfcn;
    return carrier > 0 ? carrier : 1;
}

static void machine_cobba_install(Dct3Machine *m, const CobbaRfBtsConfig *running) {
    /* Native RF and ROM6 must advertise one network snapshot.  PLMN comes
     * from the shared active-SIM selector above (Telstra 505-01 by default);
     * the remaining values are the existing 5110 laboratory-cell contract.
     * Install it before any DSP receive/read path can touch the COBBA,
     * then freeze it for this cell. */
    CobbaRfBtsConfig bts = {
        .lac = 0x0001,
        .cid = 0x0001,
        .arfcn = 1,
        .bsic = 5,
        .ccch_conf = 0,
        .bs_ag_blks_res = 1,
        .bs_pa_mfrms = 2,
        .t3212 = 0,
        .att = 1,
        .cell_options = 0,
        .cell_sel_par = { 0x00, 0x00 },
        .ncc_permitted = 0xFF,
        .rach = { 0x00, 0x00, 0x00 },
    };
    /* The effective lab carrier (env override, else the profile default,
     * else ARFCN 1) moves the cell AND the assignment together; unset keeps
     * ARFCN 1.  The env read lives here at the adapter edge (never in
     * gsm-bts); the blessed carrier travels stamped in the install config. */
    {
        int carrier = machine_lab_carrier(m->mad2.model);
        bts.lab_carrier_override = carrier;
        if (carrier != 1) {
            bts.arfcn = (uint16_t)carrier;
            bts.agch_assignment_valid = 1;
            bts.agch_tn = GSM_AGCH_FIXED_TN;
            bts.agch_subslot = GSM_AGCH_FIXED_SUBSLOT;
            bts.agch_tsc = GSM_AGCH_FIXED_TSC;
            bts.agch_arfcn = (uint16_t)carrier;
        }
    }
    Mad2 *d = &m->mad2;
#ifdef DCT3_NME3
    /* At power-on, seed the local cell from the first occupied reader
     * in the saved order. The radio itself still selects and powers the
     * card. Subsequent APDUs track that choice without moving the cell. */
    if (model_has_rte2hj(d->model)) {
        Rte2hjReader *r = &d->mbus.handset.reader;
        if (sim_image_size(&r->card))
            r->mnc_digits = simi_card_identity(&r->card, r->imsi);
        if (r->present) {
            unsigned order = d->model->sim_reader_order;
            r->selected = !d->sim.present || (order && d->i2c_loaded &&
                order < d->model->i2c_eeprom_size && d->i2c_eeprom[order] == 1);
        }
    }
#endif
    mad2_sim_current_plmn(d, bts.plmn);
    /* Phase 7.7: the BTS cell identity is configured independently of
     * SIM subscriber identity. BTS_PLMN="MCC-MNC" overrides the PLMN the
     * cell advertises; unset keeps the SIM-derived value (compat). */
    {
        const char *bts_plmn = getenv("BTS_PLMN");
        if (bts_plmn && *bts_plmn)
            mad2_plmn_parse(bts_plmn, bts.plmn);
    }
    /* A software restart can change the active SIM without changing
     * the over-the-air network. Keep the original cell configuration,
     * while discarding the old handset's channels and protocol state. */
    if (running)
        bts = *running;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(m->cobba_rf));
    /* A cold host selection can arrive after the default network was
     * installed. Use the explicit configuration boundary before the first
     * guest step. Never move an on-air cell during a live card change. */
    if (m->cobba_rf.bts.frozen &&
        memcmp(m->cobba_rf.bts.cfg.plmn, bts.plmn, sizeof bts.plmn))
        cobba_rf_reconfigure_bts(&cobba_owner, &bts);
    else
        cobba_rf_install_bts_config(&cobba_owner, &bts);
    /* The audible lab cell follows the installed carrier (explicit
     * DSP54_RF_CELLS always wins): without this the level table keeps the
     * legacy {1:-60} while the cell transmits on the profile carrier, and a
     * single-band 1800/1900 handset hears nothing. Seeded here because the
     * install entry runs its lazy init before the config copy lands. */
    /* Loading a card at cold start can update the primary PLMN after
     * the second carrier has already been installed. The RF level table
     * still describes the same two transmitters. */
    if (!m->cobba_rf.bts.scan_cell.arfcn)
        cobba_rf_seed_lab_cells(&m->cobba_rf.radio, m->cobba_rf.bts.cfg.arfcn);
}

int machine_mount_sim(Dct3Machine *m, const SimCard *card, int live)
{
    if (!simi_mount(&m->mad2, card, live))
        return 0;
    m->dsp_svc_valid = 0;
    // Seed the laboratory cell on cold start. A live tray change must
    // leave the running cell and the radio protocol state alone.
    if (!live)
        machine_cobba_install(m, NULL);
    return 1;
}

#ifdef DCT3_NME3
bool machine_handset_sim_present(Dct3Machine *m, bool present)
{
    MbusState *bus = &m->mad2.mbus;
    if (!m->mad2.model || !m->mad2.model->sim_reader_order ||
        !rte2hj_card_present(bus, m->mad2.rtc_mono, present))
        return false;
    peripheral_schedule(&m->mad2.peripherals, mbus_next_wake(bus));
    m->dsp_svc_valid = 0;
    return true;
}

void machine_settle_parked_trays(Dct3Machine *m)
{
    if (!m->mad2.model || !m->mad2.model->sim_reader_order ||
        (m->mad2.rtc_mono && !m->mad2.power_off))
        return;
    /* A card fitted with the supply off is in place at power-on.
     * Only a running reader needs the open interval between cards. */
    if (m->mad2.sim.insert_cyc)
        mad2_sim_set_present(&m->mad2, 1);
    if (m->mad2.mbus.handset.reader.insert_cyc)
        machine_handset_sim_present(m, true);
    /* GUIPWROFF parks an already built radio before the first step.
     * Later power cycles rebuild it with the saved trays instead. */
    if (!m->mad2.rtc_mono)
        machine_cobba_install(m, NULL);
}

int machine_mount_handset_sim(Dct3Machine *m, const SimCard *card, int live)
{
    MbusState *bus = &m->mad2.mbus;
    if (!m->mad2.model || !m->mad2.model->sim_reader_order || (!live && m->mad2.rtc_mono) ||
        !sim_image_size(card))
        return 0;
    Rte2hjReader *r = &bus->handset.reader;
    const bool swap = live && (r->present || r->insert_cyc);
    if (live)
        machine_handset_sim_present(m, false);
    r->card = *card;
    sim_reset(&r->card);
    sim_begin_epoch(&r->card);
    r->mnc_digits = simi_card_identity(&r->card, r->imsi);
    if (swap) {
        /* Same 300 ms open contact as the radio tray. Do not move the
         * simulated cell or interrupt a pending byte on the shared bus. */
        r->insert_cyc = m->mad2.rtc_mono + 3900000u;
        peripheral_schedule(&m->mad2.peripherals, r->insert_cyc);
    } else {
        machine_handset_sim_present(m, true);
    }
    if (!live)
        machine_cobba_install(m, NULL);
    return 1;
}
#endif

void machine_save_sim_tray(const Dct3Machine *m, SimState *tray)
{
    *tray = m->mad2.sim;
    const uint64_t now = m->mad2.rtc_mono;
    if (tray->insert_cyc)
        tray->insert_cyc = tray->insert_cyc > now ? tray->insert_cyc - now : 1;
    sim_warm_reset(tray);
}

static void restore_tray_on_cell(Dct3Machine *m, const SimState *tray,
                                 const CobbaRfBtsConfig *cell)
{
    m->mad2.sim = *tray;
    m->mad2.peripherals.next = 0;
    m->dsp_svc_valid = 0;
    machine_cobba_install(m, cell);
}

void machine_restore_sim_tray(Dct3Machine *m, const SimState *tray)
{
    restore_tray_on_cell(m, tray, NULL);
}

static CobbaRfBtsConfig machine_cell_config(const GsmBtsConfig *config)
{
    CobbaRfBtsConfig cell;
    _Static_assert(sizeof cell == sizeof *config, "lab cell configuration layout");
    memcpy(&cell, config, sizeof cell);
    return cell;
}

int machine_install_scan_cell(Dct3Machine *m, const char *carrier,
                              const char *plmn)
{
    const int arfcn = gsm_bts_parse_carrier_override(carrier);
    if (arfcn <= 0)
        return 0;

    CobbaRfBtsConfig scan = machine_cell_config(&m->cobba_rf.bts.cfg);
    if (plmn && !mad2_plmn_parse(plmn, scan.plmn))
        return 0;

    scan.arfcn = scan.agch_arfcn = (uint16_t)arfcn;
    scan.lab_carrier_override = arfcn;
    scan.agch_assignment_valid = 1;
    scan.agch_tn = GSM_AGCH_FIXED_TN;
    scan.agch_subslot = GSM_AGCH_FIXED_SUBSLOT;
    scan.agch_tsc = GSM_AGCH_FIXED_TSC;
    scan.bsic ^= 8u;
    scan.cid++;
    scan.lac++;
    CobbaRfOwner owner = cobba_rf_owner_from_state(&m->cobba_rf);
    return cobba_rf_install_scan_cell(&owner, &scan, -66);
}

static Dsp54RfProtocol default_board_protocol(const ModelProfile *prof)
{
    const Dsp54ImageSpec *image = prof ? dsp54_image_spec(prof->dsp_image_default) : NULL;
    return image ? image->protocol : DSP54_RF_PROTOCOL_UNKNOWN;
}

Dsp54ImageResolveError machine_check_dsp_image(const ModelProfile *prof,
                                               Dsp54ImageSelection *image, int cosim)
{
    if (image->error && (cosim || image->has_override || image->has_protocol_override))
        return image->error;
    if (cosim) return image->load_error;
    if ((prof && prof->board.cosim_only) ||
        (!image->error && image->protocol == DSP54_RF_PROTOCOL_ROM5))
        return image->error = DSP54_IMAGE_RESOLVE_COSIM_REQUIRED;
    for (const ModelDspBoard *v = prof ? prof->dsp_variants : NULL; v && v->protocol; ++v)
        if (image->protocol == v->protocol)
            return image->error = DSP54_IMAGE_RESOLVE_COSIM_REQUIRED;
    return DSP54_IMAGE_RESOLVE_OK;
}

Dsp54ImageResolveError machine_init_with_image_request(
    Dct3Machine *m, const ModelProfile *prof,
    const Dsp54ImageRequest *request) {
    int is_cosim = 0;
#if DCT3_HAS_C54X
    is_cosim = getenv("DSP54_COSIM") != NULL;
#endif
    memset(m, 0, sizeof(*m));
    /* Arm the DSP-services cache (see the member comment): legacy mad2_init()
     * fixtures never come through here, so they keep rebuild-every-call. */
    m->dsp_svc_magic = DCT3_DSP_SVC_MAGIC;
    /* Resolve image identity before device construction; a lazy native
     * backend must observe this same value through the projected services. */
    m->dsp_image = machine_select_dsp_image(prof, request);
    Dsp54ImageResolveError error = machine_check_dsp_image(prof, &m->dsp_image, is_cosim);
    if (error != DSP54_IMAGE_RESOLVE_OK) return error;
    /* The machine owns DSP backend selection: resolve once here ... */
    m->dsp_selected = machine_select_dsp(prof);
    /* DSP54_COSIM is the existing composition edge for the heap-owned native
     * C54x backend.  Keep this capability independent of image protocol and
     * RF topology so shared ROM6 images remain shared across phone profiles. */
    m->dsp_composition = is_cosim
        ? DSP_COMPOSITION_C54X : DSP_COMPOSITION_HLE;
    machine_cobba_init(m, prof);
    mad2_init_body(&m->mad2, prof, m->dsp_selected, m->dsp_image.protocol, 0, NULL);
    machine_cobba_install(m, NULL);
    (void)machine_dsp_services_ref(m);
    /* ... and mirror it into mad2.dsp_override TRANSITIONALLY. Mad2-field
     * readers in scheduler/bus/snapshot/mdi still read the mirror and migrate
     * in later slices; this mirror write is the only writer. */
    m->mad2.dsp_override = m->dsp_selected;
#if DCT3_HAS_C54X
    /* The composition root has the Dct3Machine directly; project the
     * value-only hot view here after owner/backend attachment.  Direct
     * post-reset callers refresh it at their own boundary (scheduler,
     * snapshot or direct HPI) rather than recovering the owner through Mad2. */
    if (m->dsp_composition == DSP_COMPOSITION_C54X)
        machine_project_dsp_tick_services(m);
#endif
    /* The machine owns the MDI observer + GSM-bridge cell state (slice 3.3):
     * construct/reset them here. The whole-machine memset above already
     * zeroed the observer (zero is its reset state); the GSM cell needs its
     * -1 unread sentinels, and both get an explicit construction point. */
    native_d2m_observer_reset(&m->native_d2m);
    mdi_gsm_reset(&m->mdi_gsm);
    return DSP54_IMAGE_RESOLVE_OK;
}

#if DCT3_HAS_C54X
void machine_bind_cobba_serial(Dct3Machine *mach)
{
    if (mach->dsp_composition != DSP_COMPOSITION_C54X)
        return;
    const MachineRuntimeIdentity *id = &mach->runtime_identity;
    mad2_dsp_c54x_bind_cobba_serial(mach->mad2.dsp_backend,
                                    id->has_cobba_serial ? id->cobba_serial : NULL);
}
#endif

void machine_set_runtime_identity(Dct3Machine *mach, const uint8_t msid[13],
                                  int has_msid, const uint8_t cobba[4],
                                  int has_cobba) {
    if (!mach) return;
#if DCT3_HAS_C54X
    const int had_serial = mach->runtime_identity.has_cobba_serial;
#endif
    memset(&mach->runtime_identity, 0, sizeof mach->runtime_identity);
    if (has_msid && msid) {
        memcpy(mach->runtime_identity.msid, msid,
               sizeof mach->runtime_identity.msid);
        mach->runtime_identity.has_msid = 1;
    }
    if (has_cobba && cobba) {
        memcpy(mach->runtime_identity.cobba_serial, cobba,
               sizeof mach->runtime_identity.cobba_serial);
        mach->runtime_identity.has_cobba_serial = 1;
    }
#if DCT3_HAS_C54X
    /* Web storage overlays arrive after attachment and before first use. */
    if (had_serial || mach->runtime_identity.has_cobba_serial)
        machine_bind_cobba_serial(mach);
#endif
    /* machine_dsp_services_ref caches the stable projection; invalidate it
     * because identity is installed after machine_init by design. */
    mach->dsp_svc_valid = 0;
}

Dsp54ImageResolveError machine_init(Dct3Machine *m,
                                    const ModelProfile *prof) {
    return machine_init_with_image_request(m, prof, NULL);
}

Dsp54ImageSelection machine_dsp_image_selection(const void *machine) {
    const Dct3Machine *owner = machine;
    return owner ? owner->dsp_image
             : (Dsp54ImageSelection){ 0 };
}

void machine_tick(Dct3Machine *m, uint32_t cycles) {
    mad2_timers_tick(&m->mad2, machine_active_dsp(m), cycles);
}

uint64_t machine_next_event_cycle(Dct3Machine *m) {
    return mad2_next_event_cycle(&m->mad2, machine_active_dsp(m));
}

static uint32_t machine_flash_id_fetch(void *ctx, uint32_t address, int size) {
    Dct3Machine *mach = ctx;
    return flash_read(&mach->mad2.flash, mach->mad2.mem, mach->mad2.mem_mask,
                       address, size, UINT32_MAX);
}

const uint32_t *machine_flash_fetch_words(void *ctx, uint32_t *mask,
                                         dct3_io2_fetch_read_fn *read) {
    const Dct3Machine *mach = ctx;
    *read = mach->mad2.flash.mode >= 2 ? machine_flash_id_fetch : NULL;
    return flash_fetch_words(&mach->mad2.flash, mask);
}

void machine_restore_flash_after_reset(Dct3Machine *mach, const FlashState *saved) {
    mach->mad2.flash = *saved;
    mach->mad2.peripherals.next = 0;
    if (mach->mad2.model->flash_pins.vpp_mask) mach->mad2.flash.vpp = 0;
    (void)flash_set_reset(&mach->mad2.flash, NULL, 0, 0, 0);
}

#include "hw/mad2/mmio.h"
#include "hw/sim/sim.h"
#include "hw/eeprom/eeprom.h"
#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_agch.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>



/* DSP backend SELECTION policy, owned by Dct3Machine (slice 3.2; remote
 * bridge deleted in Phase 9C — local backends only). The image catalog and
 * lifecycle own image validation. Explicit co-simulation has priority
 * over the factory board's high-level engine. */
const DspOps *machine_select_dsp(const ModelProfile *prof) {
    bool select_rom4 = prof && !prof->dsp && prof->dsp_image_default == DSP54_IMAGE_ROM4_PROGRAM;
#if DCT3_HAS_C54X
    if (getenv("DSP54_COSIM") != NULL) {
        fprintf(stderr, "[dspb] DSP backend = C54x; typed image binding "
                        "is validated before core creation\n");
        /* 5110 already owns the native C54x as its profile backend. Keep the
         * existing NULL override shape while using the typed capability bit,
         * so selection no longer compares DspOps pointers. */
        return (prof && prof->dsp_c54x_capable) ? NULL : &mad2_dsp_c54x;
    }
    /* The 5110 profile is the verified native composition edge. Without
     * cosim it keeps the established ROM4 network engine. */
    if (prof && prof->dsp_c54x_capable) {
        fprintf(stderr, "[dspb] DSP backend = ROM-4 network engine "
                        "(cosim off; set DSP54_COSIM=1 for the real C54x)\n");
        select_rom4 = true;
    }
#endif
    if (select_rom4)
        return &mad2_dsp_rom4;
    if (model_defaults_to_rom6(prof) && !prof->dsp)
        return &mad2_dsp_rom6;
    return NULL;
}

static bool embedded_dsp(const DspOps *d) {
    return d == &mad2_dsp_rom4 || d == &mad2_dsp_rom6;
}

FlashGeometry machine_flash_geometry(const ModelProfile *board)
{
    if (!board) return (FlashGeometry){0};
    return (FlashGeometry){
        .base = board->mem.flash_base, .size = board->mem.flash_size,
        .eeprom_base = board->mem.eeprom_base,
        .param_base = board->mem.param_base, .param_block = board->mem.param_block_size,
        .id_manufacturer = board->flash_id.manufacturer ? board->flash_id.manufacturer :
                           DCT3_FLASH_MFR_INTEL,
        .id_device = board->flash_id.device ? board->flash_id.device :
                     dct3_flash_b3_top_device(board->mem.flash_size),
        .direct_a21 = dct3_board_a21(&board->board) == BOARD_A21_DIRECT,
        .protection = board->flash_id.protection,
        .revision = board->flash_id.revision
    };
}

void mad2_init(Mad2* m, const ModelProfile* prof) {
    // Legacy direct-Mad2 entry (tests, older shells): backend selection still
    // uses the shared policy, but this bare-Mad2 API has no image-selection
    // result channel. Production shells use machine_init() for DSP54_IMAGE
    // override rejection before constructing any HLE/backend state.
    mad2_init_body(m, prof, machine_select_dsp(prof), default_board_protocol(prof), 0, NULL);
}

void machine_seed_rtc(RtcState *clock, uint32_t seconds)
{
    clock->base_sec = seconds % 86400u;
    // RTC-MIN is the seconds counter carry at the next minute boundary.
    clock->min_next = (uint64_t)(60u - clock->base_sec % 60u) * DCT3_ARM_HZ;
}

static void mad2_init_body(Mad2* m, const ModelProfile* prof, const DspOps *dsp_sel,
                           Dsp54RfProtocol protocol, int warm, void *existing_backend) {
    memset(m, 0, sizeof(*m));
    m->model = prof;
    m->ccont_serial = &machine_ccont_serial;
    m->ports = mad2_register_ports();
    m->board_protocol = protocol;
    m->dsp_override = dsp_sel;
    // Active backend (override else model default): the resolution
    // mad2_active_dsp() would compute — init consumers take this (10A-11).
    const DspOps *dsp_active = dsp_sel ? dsp_sel : (prof ? prof->dsp : 0);
    /* The ARM owns the initial FIQ1 pending bit. The paired DSP port
     * starts with PA1.0 set, even before the DSP is released. */
    if (dsp_active && dsp_active->fiq_ack)
        mad2_raise_fiq(m, 1);
    rom6_reset(m);      // explicit per-boot build of the rom6 engine state (memset already zeroed it)
    // The embedded ROM-4 reset uses only its own state. The legacy entry
    // point can initialize a bare Mad2 without machine-owned DSP services.
    rom4_reset(&m->rom4, NULL);
    m->rom4.dual_band = (prof && prof->dual_band) ? 1u : 0u;
    m->rom4.servingArfcn = (uint16_t)machine_lab_carrier(prof);
    m->rom4.serveDefer = (prof && prof->serve_defer) ? prof->serve_defer : 0u;
    // Slices 3.3/3.4: the MDI observer, GSM-bridge cell state, and COBBA
    // RF/BTS runtime are machine-owned, not device state — machine_init()
    // constructs them after this body (see machine_cobba_init below). The
    // legacy direct-Mad2 mad2_init() path below leaves them unowned (a bare
    // Mad2 has no machine); fixtures needing them use machine_init().
    m->fw    = prof->fw;   // constant fallbacks; the shell overlays signature hits via model_resolve()
    // Healthy power readings so the firmware doesn't abort boot on a flat battery.
    // Sourced from the model profile's CCONT A/D reset defaults (per-model pack).
    // For the 3310: BSI = Battery Size Indicator (a fixed resistor in the pack); 0x26
    // (=38) models a genuine NiMH BMC-3 pack — the firmware classifies BSI<100 as NiMH
    // (cf. MADos apps/charger.c, BMC-3 at 38/62/66) and takes the normal battery-type/
    // charge path. The old 0x100 (=256) fell in the firmware's narrow "service battery"
    // band [218,270] used by the early power-on check (0x2E19A0): a service-band BSI +
    // a cold BTEMP diverted boot to a path that left battery-type=0 and never drew the
    // idle UI, AND the charge state machine refused a room-temperature battery, showing
    // "Not charging" (PPM id 0x0562). A real NiMH BSI satisfies BOTH boot and charge.
    // Accessory-detect is an open resistor-divider input: no plug leaves it at
    // full scale.  The old zero-filled default described the pulled-low headset
    // signature, so accessory-aware firmware booted directly into the Headset
    // profile.  Keep the electrical input available on every model even when a
    // particular firmware does not expose a headset UI.
    // Seed the opaque CCONT (ADC defaults + cascade reset, Phase 10).
    m->gensio.status = GENSIO_IDLE;
    ccont_init(&m->ccont, prof->battery.vbatt, prof->battery.bsi,
               prof->battery.temp, prof->battery.charger, prof->ccont_poweron_int);
    if (prof->battery.charger_circuit == DCT3_CHARGER_PSCC_NSE8)
        ccont_pscc_init(&m->ccont);
    // Open headset detector. The GM8B instead pulls BACKL high
    // through R713, so V704 holds EAD low at full brightness.
    m->ccont.adc[0] = prof->asic.ignition_mask ? 0 : 0x03FF;
    // Analog RSSI (CCONT ADC channel 1): jmacato (github.com/jmacato) §5.3 known-good boot value 0x220 — the CCONT-side
    // analog received-level sample the firmware radio task reads (separate from the DSP MDI RSSI).
    // We previously left ch1 = 0 (no phone reads 0 here); 0x220 is the faithful no-signal baseline.
    m->ccont.adc[1] = 0x220;
    m->fiq_mask = 0xFF;  // all interrupts masked at reset; firmware enables as needed
    m->irq_mask = 0xFF;
    m->reset_ctrl = MAD2_RESET_COLD;
    {   // Seed the opaque flash geometry from the profile (Phase 10).
        FlashGeometry fgeo = machine_flash_geometry(prof);
        flash_init(&m->flash, &fgeo);
        if (prof && prof->flash_pins.vpp_mask)
            flash_set_vpp(&m->flash, NULL, 0, 0, 0); // reset GPIO latch is low
    }
    wdt_init(&m->wdt, m->rtc_mono, getenv("WDTSERVICE") != NULL);
    ctsi_t0_init(&m->t0);
    m->sleep_next = mad2_sleep_period(prof) + MAD2_SLEEP_STEP;
    m->fiq8_ctrl = 4u;
    // The diagnostic marker is optional. Runners always observe power_off.
    m->power_off_armed = getenv("POWEROFF") ? 1 : 0;
    m->audio_accessory = DCT3_ACCESSORY_NONE;
    // Cold boot holds the board's power contact through debounce.
    // Keypad wiring selects the special scan phase and column.
    {   // Seed the opaque keypad from the profile (Phase 10).
        _Static_assert((int)KP_SCAN_PLAIN == (int)KEYPAD_SCAN_PLAIN, "keypad scan mirror");
        _Static_assert((int)KP_SCAN_DIR_AWARE == (int)KEYPAD_SCAN_DIR_AWARE, "keypad scan mirror");
        _Static_assert((int)KP_SCAN_SERIAL == (int)KEYPAD_SCAN_SERIAL, "keypad scan mirror");
        _Static_assert((int)KP_SCAN_DIRECT_HIGH == (int)KEYPAD_SCAN_DIRECT_HIGH, "keypad scan mirror");
        _Static_assert((int)KP_SCAN_DIR_AWARE_ROW0 == (int)KEYPAD_SCAN_DIR_AWARE_ROW0, "keypad scan mirror");
        _Static_assert((int)KP_SLIDE_IRQ0 == (int)KEYPAD_SLIDE_IRQ0, "keypad slide mirror");
        _Static_assert((int)KP_SLIDE_IRQ7 == (int)KEYPAD_SLIDE_IRQ7, "keypad slide mirror");
        _Static_assert((int)KP_SLIDE_SERIAL_IRQ0 == (int)KEYPAD_SLIDE_SERIAL_IRQ0, "keypad slide mirror");
        KeypadConfig kcfg;
        kcfg.scan = prof ? (int)prof->keypad.scan : KEYPAD_SCAN_PLAIN;
        kcfg.power_special_cols = prof ? prof->keypad.power_special_cols : 0;
        kcfg.reg33_im_c = prof ? prof->keypad.reg33_im_c : 0;
        kcfg.uif_irq = prof ? prof->keypad.uif_irq : 0;
        kcfg.irq_src34 = prof ? prof->keypad.irq_src34 : 0;
        kcfg.has_slide = prof ? prof->keypad.has_slide : 0;
        keypad_init(&m->keypad, &kcfg);
    }
    // RTC host-time initialization is deliberately opt-in. Native launchers can set
    // RTC_SYSTEM_TIME=1; browser runners additionally pass RTC_SYSTEM_TIME_SECONDS so
    // the browser's own local timezone wins over libc/wasm timezone differences.
    // With neither variable present the deterministic hardware reset value remains 00:00:00.
    {
        uint32_t seconds = 0;
        const char* host = getenv("RTC_SYSTEM_TIME");
        if (host && *host && atoi(host) != 0) {
            const char* exact = getenv("RTC_SYSTEM_TIME_SECONDS");
            if (exact && *exact) {
                seconds = (uint32_t)(strtoul(exact, NULL, 0) % 86400u);
            } else {
                time_t stamp = time(NULL);
                struct tm local = {0};
#if defined(_WIN32)
                localtime_s(&local, &stamp);
#else
                { struct tm* value = localtime(&stamp); if (value) local = *value; }
#endif
                seconds = (uint32_t)(local.tm_hour * 3600 + local.tm_min * 60 + local.tm_sec);
            }
        }
        machine_seed_rtc(&m->rtc, seconds);
        m->rtc_sec_next = ccont_rtc_next_second(&m->rtc, m->rtc_mono);
    }
    // FAITHFUL DEFAULT (on): honor the 0x2000C master interrupt-disable in FIQ delivery. The
    // firmware's DISABLE_IRQ (0x2E4116) + inline heap-free guard (0x299A36) write 0x2000C=0x0A
    // (bit1=FIQ-off, bit3=IRQ-off) to enter a critical section — purely via this register, NOT
    // CPSR.F. mad2's delivery historically IGNORED 0x2000C, so FIQ8 (which also bypasses the
    // per-source mask 0x2000A) preempted guarded heap frees -> reentrant free-list corruption ->
    // the long-chased wild-PC UAF (0xAAAAAAA8/0xFFFFFFFE), reproducible fast via the running
    // stopwatch (tools/crash-repro/stopwatch-native.sh). Honoring it defers the FIQ until the
    // critical section ends.
    m->intctrl_gate = 1;
    {   // Seed the opaque display geometry from the profile (Phase 10).
        _Static_assert((int)LCD_PCD8544 == (int)DISPLAY_CTRL_PCD8544, "display ctrl mirror");
        _Static_assert((int)LCD_CANDYBAR == (int)DISPLAY_CTRL_CANDYBAR, "display ctrl mirror");
        _Static_assert((int)LCD_NAVI == (int)DISPLAY_CTRL_NAVI, "display ctrl mirror");
        _Static_assert((int)LCD_RTE2HJ == (int)DISPLAY_CTRL_RTE2HJ, "display ctrl mirror");
        _Static_assert(LCD_MAX_W == DISPLAY_FB_COLS, "display fb mirror");
        _Static_assert(LCD_MAX_BANKS == DISPLAY_FB_BANKS, "display fb mirror");
        DisplayGeometry dgeo;
        dgeo.controller = prof ? (int)prof->lcd.controller : DISPLAY_CTRL_PCD8544;
        dgeo.width = prof ? prof->lcd.width : 84;
        dgeo.height = prof ? prof->lcd.height : 48;
        dgeo.banks = prof ? prof->lcd.banks : 6;
        dgeo.col_offset = prof ? prof->lcd.col_offset : 0;
        dgeo.x_mirror = prof ? prof->lcd.x_mirror : 0;
        display_init(&m->display, &dgeo);   // mode=2: PCD8544 powers up normal by the fw init
    }
    // Create the built-in GSM subscription before installing the serving cell.
    // the firmware's SIM driver detects it via ATR + EF reads over T=0, clearing
    // the disp49 SIM gate faithfully. Toggle off (SIMABSENT) to model "no SIM".
    // CHV1 (PIN): default = active SIM with CHV1 DISABLED (no PIN prompt) — a convenience
    // for the test subscription. Runtime configuration follows.
    // SIMPINON=1 enables CHV1 (PIN "1234", PUK "12345678", 3/10 tries) to exercise the PIN
    // path. SIMPIN and SIMPUK set the codes.
    // SIMWWT: periodic raise of SIMI_UART_INT bit 5 (= ISO-7816 T=0 Work Waiting Time
    // timeout → status 6 to task 19 → retry-counter bumper at 0x29D750). Without this,
    // our instant-responding SIM never makes the firmware's SIM Server see the WWT
    // heartbeat, and the SIM driver's hard 7s timeout reboots the phone at ~110M cyc.
    // SIMWWT=1: default 125 000 cyc (~9.6 ms at 13 MHz = exactly the ISO-7816 WWT @
    // standard rate). SIMWWT=<N>: explicit cycle count. Unset/0: disabled (baseline).
    {
        const char* w = getenv("SIMWWT");
        uint64_t wwt = 0;
        if (w && *w) {
            uint64_t n = (uint64_t)strtoull(w, NULL, 0);
            wwt = (n == 1) ? 125000ull : n;
        }
        const char *pin_enabled = getenv("SIMPINON");
        simi_init(&m->sim, getenv("SIMABSENT") ? 0 : 1,
                 getenv("SIMPIN"), getenv("SIMPUK"),
                 pin_enabled && atoi(pin_enabled) != 0, wwt);
    }
    // Faithful-path default: the real C54x co-sim (DSP54_COSIM) supplies the DSP behaviour, so the
    // HLE self-test responder must be OFF. Explicit DSPNOSELFTEST=0/1 still wins; else default ON
    // under cosim (mirrors dsp54_faithful() in the c54x glue — kept inline to avoid a core->c54x dep).
    { const char *e = getenv("DSPNOSELFTEST");
      m->dsp_selftest_off = (e && *e) ? (atoi(e) != 0) : (getenv("DSP54_COSIM") ? 1 : 0); }
    // (The DSP model drives every decision from DSP-visible signals only — see the
    // dsp_st_req / dsp_running fields in mad2.h. It never reads MCU-private RAM; the
    // verdict / dsp_uploaded FwAddrs remain for harness telemetry + post-mortem labels.)
    // Only the C54x emits DSP signals during co-simulation.
    m->dsp_hle_quiet = getenv("DSP54_COSIM") != NULL;
    // Eager-load the external I2C EEPROM (baked NokiX blob) for serial-bus models so its
    // calibration is in place before boot AND the web persistence layer can overlay a saved
    // image right after init (a lazy first-access load would race that overlay). No-op for
    // in-flash-EEPROM models (i2c_eeprom_default == NULL), keeping them byte-identical.
    if (prof->i2c_eeprom_default) {
        Dct3SerialMemory socket = dct3_board_serial(prof);
        ext_eeprom_init(m, &socket, warm);
    }
    // Owned-backend lifecycle (dsp54 refactor Unit 2): give the selected DSP
    // backend the chance to allocate its per-instance context.  All current
    // backends leave the hooks NULL, so this is a no-op today; the C54x
    // backend grows real init/reset/destroy in Unit 3.
    { const DspOps* d = dsp_active;
      /* Heap-owned backends only: rom4/rom6 contexts are embedded in Mad2
       * (machine_dsp_ctx) and reset via rom4_reset/rom6_reset in this body —
       * heap-allocating for them here would leak the pointer (never stored)
       * and freeing it later would abort (not a malloc address). */
      if (warm) {
          m->dsp_backend = existing_backend;
      } else if (d && d->init && !embedded_dsp(d)) {
          // Flipped init (10C): the backend allocates its instance; store it
          // via the ownership root — embedded rom4/rom6 ctx is fixed, the
          // generic slot is m->dsp_backend.
          void *ctx = NULL;
          d->init(&ctx);
          m->dsp_backend = ctx;
#if DCT3_HAS_C54X
          // The c54x context's transitional forwards resolve Mad2* through the
          // stored owner link: bind it at attach (init allocates ownerless).
          if (d == &mad2_dsp_c54x) {
              mad2_dsp_c54x_bind_owner(ctx, m);
          }
#endif
      } }
}

/* The 7110 optical roller drives three one-hot GenIO lines. Phase belongs
 * to the input producer, while the firmware sees the lines and IRQ only. */
static void machine_roller_write(Dct3Machine *mach, uint8_t phase)
{
    const uint32_t base = mach->mad2.model->mem.mmio_base;
    uint32_t mask = mach->mad2.mem_mask;
    uint8_t *mem = mach->mad2.mem;
    uint8_t *a = &mem[(base + 0xf1u) & mask];
    uint8_t *b = &mem[(base + 0xf2u) & mask];
    uint8_t *c = &mem[(base + 0xf3u) & mask];
    *a = (uint8_t)((*a & ~0x02u) | (phase == 1u ? 0x02u : 0u));
    *b = (uint8_t)((*b & ~0x01u) | (phase == 2u ? 0x01u : 0u));
    *c = (uint8_t)((*c & ~0x20u) | (phase == 3u ? 0x20u : 0u));
}

void machine_roller_reset(Dct3Machine *mach, uint8_t *phase)
{
    if (!mach->mad2.mem || !mach->mad2.model ||
        mach->mad2.model->keypad.family != KP_FAMILY_7110)
        return;
    *phase = 1u;
    machine_roller_write(mach, *phase);
}

void machine_slide_set(Dct3Machine *mach, int open)
{
    const ModelProfile *model = mach->mad2.model;
    mad2_slide_set(&mach->mad2.keypad, mach->mad2.mem, mach->mad2.mem_mask,
                   model ? model->mem.mmio_base : 0, &mach->mad2.irq_pending, open);
}

int machine_roller_step(Dct3Machine *mach, uint8_t *phase, int up)
{
    if (!mach->mad2.mem || !mach->mad2.model ||
        mach->mad2.model->keypad.family != KP_FAMILY_7110)
        return 0;
    unsigned offset = *phase >= 1u && *phase <= 3u ? *phase - 1u : 0u;
    *phase = (uint8_t)((offset + (up ? 2u : 1u)) % 3u + 1u);
    machine_roller_write(mach, *phase);
    mad2_raise_irq(&mach->mad2, 7);
    return 1;
}

void machine_save_external_eeprom(Dct3Machine *mach, MachineExternalEepromState *saved) {
    /* Complete due operations at the old clock, then preserve the
     * address counter and any programming already launched by STOP.
     * An unfinished bus transfer must never program the array. */
    ext_eeprom_advance(&mach->mad2);
    saved->current_address = mach->mad2.i2c.addr;
    saved->programming = mach->mad2.i2c.program;
    if (saved->programming.deadline)
        saved->programming.deadline -= mach->mad2.rtc_mono;
    else
        saved->programming = (SerialEepromPage){0};
    memcpy(saved->contents, mach->mad2.i2c_eeprom, sizeof saved->contents);
    saved->loaded = mach->mad2.i2c_loaded;
    saved->source_file = mach->mad2.i2c_src_file;
    saved->family_pending = mach->mad2.i2c_family_pending;
    saved->writes = mach->mad2.i2c_eeprom_writes;
}

void machine_restore_external_eeprom(Dct3Machine *mach, const MachineExternalEepromState *saved) {
    memcpy(mach->mad2.i2c_eeprom, saved->contents, sizeof saved->contents);
    mach->mad2.i2c_loaded = saved->loaded;
    mach->mad2.i2c_src_file = saved->source_file;
    mach->mad2.i2c_family_pending = saved->family_pending;
    mach->mad2.i2c_eeprom_writes = saved->writes;
    mach->mad2.i2c.addr = saved->current_address;
    mach->mad2.i2c.program = saved->programming;
    if (mach->mad2.i2c.program.deadline)
        mach->mad2.i2c.program.deadline += mach->mad2.rtc_mono;
    peripheral_schedule(&mach->mad2.peripherals, mach->mad2.i2c.program.deadline);
}

void machine_warm_reset_rebuild(Dct3Machine *mach, void *backend,
                                const MachineWarmResetCapsule *capsule) {
    const ModelProfile *profile = mach->mad2.model;
    const MachinePowerInputs power_inputs = machine_save_power_inputs(mach);
    const CcontSerialOps *serial = mach->mad2.ccont_serial;
    const RegisterPorts ports = mach->mad2.ports;
    mad2_init_body(&mach->mad2, profile, mach->dsp_selected, mach->dsp_image.protocol, 1, backend);
    mach->mad2.ccont_serial = serial;
    mach->mad2.ports = ports;
    machine_restore_power_inputs(mach, power_inputs);
    machine_restore_external_eeprom(mach, &capsule->eeprom);
    machine_restore_flash_after_reset(mach, &capsule->flash);
    mach->mad2.fw = capsule->fw;
    mach->diag = capsule->diag;
    mach->runtime_identity = capsule->runtime_identity;
    const CobbaRfBtsConfig *cell = NULL;
#ifdef DCT3_NME3
    CobbaRfBtsConfig saved;
    if (profile && profile->sim_reader_order && capsule->retain_cell && mach->cobba_rf.bts.frozen) {
        /* A successful RACH on the other carrier swaps the two BTS
         * configurations. Rebuild in installation order so the host can
         * add the second transmitter again after the MCU reset. */
        const GsmBtsState *bts = &mach->cobba_rf.bts;
        saved = machine_cell_config(bts->scan_cell.arfcn == machine_lab_carrier(profile)
                                    ? &bts->scan_cell : &bts->cfg);
        cell = &saved;
    }
#endif
    machine_cobba_init(mach, profile);
#ifdef DCT3_NME3
    if (model_has_rte2hj(profile))
        rte2hj_restore(&mach->mad2.mbus, &capsule->handset);
#endif
    restore_tray_on_cell(mach, &capsule->sim, cell);
}

void machine_dsp_backend_reset(Dct3Machine *mach, const DspOps *dsp) {
    Mad2 *m = mach ? &mach->mad2 : NULL;
    const DspOps* d = m ? dsp : 0;
    if (!d || !d->reset) return;
    DspHostServices svc = machine_dsp_services(mach);
    d->reset(machine_dsp_ctx(m, d), &svc);
#if DCT3_HAS_C54X
    if (mach->runtime_identity.has_cobba_serial)
        machine_bind_cobba_serial(mach);
    /* The backend reset clears its execution envelope, including the copied
     * tick view. Re-project through the machine-owned typed edge before a
     * direct HPI or ensure-init caller can recreate the C54x core. */
    machine_project_dsp_tick_services(mach);
#endif
    // Keep the ROM-4 engine's RF capability in step on non-init resets
    // (init seeds it post-memset in mad2_init_body above). The engine is
    // identified by its reset entry point so no new facade reference is
    // introduced here.
    if (d->reset == rom4_reset) {
        ((Rom4Dsp*)machine_dsp_ctx(m, d))->dual_band =
            (m->model && m->model->dual_band) ? 1u : 0u;
        ((Rom4Dsp*)machine_dsp_ctx(m, d))->servingArfcn =
            (uint16_t)machine_lab_carrier(m->model);
        ((Rom4Dsp*)machine_dsp_ctx(m, d))->serveDefer =
            (m->model && m->model->serve_defer) ? m->model->serve_defer : 0u;
    }
}

void mad2_dsp_backend_destroy(Mad2* m, const DspOps *dsp) {
    const DspOps* d = m ? dsp : 0;
    if (!d || !d->destroy) return;
    /* Embedded contexts (rom4/rom6) live inside Mad2: nothing heap-owned to
     * free (mirrors the init guard; free()ing them aborts). c54x owns its
     * m->dsp_backend slot and destroys it here. */
    if (embedded_dsp(d)) return;
    d->destroy(machine_dsp_ctx(m, d));
    m->dsp_backend = NULL;
}

/* Flipped-DspOps edge helpers (10C flip, F-B2): no users yet — the wiring
 * slice connects dispatch. Private Mad2 projector: the IRQ closures below
 * are the only place a Mad2* crosses into services, and they never leave
 * this TU. */
static void dsp_svc_raise_irq(void *tok, unsigned line) {
    Mad2 *m = (Mad2 *)tok;
    if (m) mad2_raise_irq(m, (int)line);
}
static void dsp_svc_raise_fiq(void *tok, unsigned line) {
    Mad2 *m = (Mad2 *)tok;
    if (m) mad2_raise_fiq(m, (int)line);
}
void *machine_dsp_ctx(Mad2 *m, const DspOps *dsp) {
    if (!m) return NULL;
    if (dsp == &mad2_dsp_rom6) return &m->rom6;
    if (dsp == &mad2_dsp_rom4) return &m->rom4;
    return m->dsp_backend;
}

bool dsp_radio_read_bcch(const DspRadioPort *radio, unsigned tc, uint8_t out[23])
{
    CobbaRfOwner owner = cobba_rf_owner_from_radio(radio);
    return owner.bts && tc < 8u && gsm_bts_hle_si(owner.bts, tc, out);
}

/* A host dispatch and a worker tick must see the same physical receiver
 * and board facts. This projection never reads the live scheduler clock. */
static DspRadioPort machine_dsp_radio_port(Dct3Machine *mach)
{
    const ModelProfile *model = mach->mad2.model;
    DspRadioPort port = {
        .rf_synth_model = model ? model->rf_synth_model : 0u,
        .rf_timed_divider = model ? model->rf_timed_divider : 0u,
        .dsp_image_id = (uint8_t)mach->dsp_image.id,
        .dsp_image_error = (uint8_t)mach->dsp_image.error,
        .dsp_image_protocol = (uint8_t)mach->dsp_image.protocol,
        .rf_topology = (uint8_t)model_dsp_board(model, mach->dsp_image.protocol).rf_topology,
    };
    cobba_rf_bind_radio(&port, &mach->cobba_rf);
    return port;
}

/* Hot-branch services view: pointer to the machine-owned DspHostServices
 * snapshot with ONLY the clock refreshed in place (P69-for-HLE).  The
 * fw/cfg/sim/IRQ/radio projection is boot-stable — it is (re)built only when
 * the validated inputs change (mem/mask/IMSI/MNC) — so the per-ARM-step HLE
 * dispatch in the scheduler pays ~10 instructions (validations + two clock
 * stores) instead of copying the full 248-byte view every step.  Backends
 * already receive this as `const DspHostServices*` and never retain it past
 * the hook call, so the shared machine-owned cache is safe under the
 * single-threaded tick.  Returns NULL for a NULL machine (the by-value
 * wrapper below preserves the legacy all-zero result for that case).
 * Callers must not mutate the pointed-to view. */
DspHostServices *machine_dsp_services_ref(Dct3Machine *mach) {
    Mad2 *m = mach ? &mach->mad2 : NULL;
    if (!m) return NULL;
    const SimSubscription sub = sim_subscription(&m->sim, &m->mbus);
    if (!(mach->dsp_svc_magic == DCT3_DSP_SVC_MAGIC && mach->dsp_svc_valid &&
          mach->dsp_svc_mem == m->mem && mach->dsp_svc_mem_mask == m->mem_mask &&
          mach->dsp_svc_mnc == sub.mnc_digits &&
          memcmp(mach->dsp_svc_imsi, sub.imsi, sizeof mach->dsp_svc_imsi) == 0)) {
        DspHostServices s;
        memset(&s, 0, sizeof s);
        s.mem.base = m->mem;
        s.mem.mask = m->mem_mask;
        s.fw.dsp_mbox0 = m->fw.dsp_mbox0;
        s.fw.dsp_mbox1 = m->fw.dsp_mbox1;
        s.fw.dsp_boot_status = m->fw.dsp_boot_status;
        s.fw.dsp_boot_status2 = m->fw.dsp_boot_status2;
        s.fw.dsp_boot_ready = m->fw.dsp_boot_ready;
        s.fw.mdircv_head = m->fw.mdircv_head;
        s.fw.mdircv_q = m->fw.mdircv_q;
        s.fw.mdircv_tail = m->fw.mdircv_tail;
        s.fw.mdisnd_q = m->fw.mdisnd_q;
        s.fw.mdisnd_tail = m->fw.mdisnd_tail;
        s.fw.dsp_cb_req = m->fw.dsp_cb_req;
        s.fw.dsp_cb_reply = m->fw.dsp_cb_reply;
        s.fw.cobba = m->fw.cobba;
        s.clock.rtc_mono = m->rtc_mono;
        s.clock.dsp_steps = m->dsp_steps;
        s.cfg.selftest_off = m->dsp_selftest_off;
        s.cfg.hle_quiet = m->dsp_hle_quiet;
        s.fw.flash_base = (m->model ? m->model->mem.flash_base : 0x400000u);
        s.fw.flash_size = (m->model ? m->model->mem.flash_size : 0u);
        mad2_sim_current_imsi(m, s.sim.imsi);
        mad2_sim_current_plmn(m, s.sim.plmn);
        if (mach->runtime_identity.has_msid) {
            memcpy(s.sim.msid_override, mach->runtime_identity.msid,
                   sizeof s.sim.msid_override);
            s.sim.has_msid_override = 1;
            s.sim.msid_runtime_identity = 1;
        } else {
            s.sim.has_msid_override =
                (uint8_t)(dsp_msid_override(m, s.sim.msid_override) != 0);
        }
        // ROM4's event worker uses the serial register bank shared with stock
        // co-simulation and external EEPROM provisioning. Other projections
        // retain their profile identity when no runtime identity was set.
        {
            if (mach->runtime_identity.has_cobba_serial)
                memcpy(s.sim.cobba_serial, mach->runtime_identity.cobba_serial,
                       sizeof s.sim.cobba_serial);
            else if (mach->dsp_image.protocol == DSP54_RF_PROTOCOL_ROM4 &&
                     mach->dsp_selected && mach->dsp_selected->inspect_event)
                cobba_serial_resolve_msid(model_board_cobba_msid(m->model),
                                          s.sim.cobba_serial);
            else
                cobba_serial_resolve_msid(m->model ? m->model->identity.msid : NULL,
                                          s.sim.cobba_serial);
        }
        s.irq.raise_irq = dsp_svc_raise_irq;
        s.irq.raise_fiq = dsp_svc_raise_fiq;
        s.irq.ctx = (void *)m;
        s.radio = machine_dsp_radio_port(mach);
        s.observer.mach = mach;
        s.observer.mcu_pc = m->cur_io_pc;
        /* Publish the snapshot for the ref/fast path (machine-owned
         * composition state; travels in MCORE like the rest). */
        mach->dsp_svc_cache = s;
        mach->dsp_svc_mem = m->mem;
        mach->dsp_svc_mem_mask = m->mem_mask;
        memcpy(mach->dsp_svc_imsi, sub.imsi, sizeof mach->dsp_svc_imsi);
        mach->dsp_svc_mnc = sub.mnc_digits;
        mach->dsp_svc_valid = 1;
    }
    /* Refresh the clocks. A subscribed bus observer supplies the issuing PC. */
    mach->dsp_svc_cache.clock.rtc_mono = m->rtc_mono;
    mach->dsp_svc_cache.clock.dsp_steps = m->dsp_steps;
    return &mach->dsp_svc_cache;
}

DspHostServices machine_dsp_services(Dct3Machine *mach) {
    DspHostServices *s = machine_dsp_services_ref(mach);
    if (!s) {
        DspHostServices z;
        memset(&z, 0, sizeof z);
        return z;
    }
    return *s;
}

static DspTickServices machine_dsp_tick_services_clocked(Dct3Machine *mach,
                                                          uint64_t rtc_mono,
                                                          uint64_t dsp_steps)
{
    if (!mach)
        return (DspTickServices){0};
    return (DspTickServices){
        .clock = {
            .rtc_mono = rtc_mono,
            .dsp_steps = dsp_steps,
        },
        .irq = {
            .raise_irq = dsp_svc_raise_irq,
            .raise_fiq = dsp_svc_raise_fiq,
            .ctx = &mach->mad2,
        },
        .radio = machine_dsp_radio_port(mach),
    };
}

DspTickServices machine_dsp_tick_services(Dct3Machine *mach)
{
    if (!mach)
        return (DspTickServices){0};
    return machine_dsp_tick_services_clocked(mach, mach->mad2.rtc_mono,
                                             mach->mad2.dsp_steps);
}

/* Worker-thread variant: the caller supplies the tick's captured
 * emulated clock and step count, so building the services view never
 * samples the owner thread's live clock fields. All other fields are
 * lifecycle-stable pointers/facts. */
DspTickServices machine_dsp_tick_services_captured(Dct3Machine *mach,
                                                     uint64_t rtc_mono,
                                                     uint64_t dsp_steps) {
    return machine_dsp_tick_services_clocked(mach, rtc_mono, dsp_steps);
}

void machine_project_dsp_tick_services(Dct3Machine *mach) {
#if DCT3_HAS_C54X
    /* Only the typed composition result may authorize the C54x installer.
     * A future heap-owned backend must not be cast through this API merely
     * because it happens to occupy Mad2.dsp_backend. */
    if (!mach || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        !mach->mad2.dsp_backend)
        return;
    DspTickServices tick = machine_dsp_tick_services(mach);
    dsp54_install_tick_services(mach->mad2.dsp_backend, &tick);
#else
    (void)mach;
#endif
}
