// Nokia 8290 model profile — PARTIAL (bring-up triage 2026-06-06). NSB-7, 2 MB MAD2
// candybar — the US-band (1900 MHz) sibling of the 8210 (NSM-3); same NSM Family-A class
// (shared keypad matrix + BLB-2 battery + 84x48 PCD8544). Autodetects, boots clean into
// the MMI, rests at CONTACT SERVICE. verdict + dsp_uploaded RE'd and VERIFIED below.
// REMAINING BARRIER: the DSP-code upload handshake does NOT complete under mad2 (DSP acks
// stay ~4, dsp_uploaded never reaches 1) so the verdict gate skips the self-test and clears
// bit6. Unlike the 8210/8850 the launcher parks [0x10004] but polls a RAM ready slot
// [0x12DF08]==6 (a different mechanism); neither dsp_boot_status=0x10004 nor 0x12DF08 drives
// it. The 8290's DSP-boot upload sequence needs dedicated RE. Firmware: Nokia 8290 NSB-7
// v5.22 A.fls. Without an ident match it would fall through to the 3310 default.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared MAD2 RTOS firmware-address signatures
#define NSM_A_POWER_MASK 0x10  // The fifth special-table entry decodes POWER in this build.
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (shared with the 8210/8850)

const ModelProfile model_8290 = {
    .name = "8290",
    .description = "Nokia 8290 (NSB-7, MAD2, PCD8544 84x48) — SCAFFOLD",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00200000u,   // 2 MB
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0x003D0000u,   // 2 MB layout (same as 8210/8850 — verify per build)
        .eeprom_size = 0x00030000u,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 0.773f,  // NSB-7 uses the family UX7 LCD.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = NSM_A_POWER_MASK,
        .family  = KP_FAMILY_8210,
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00829042, IMEI 490154208290017.
    .identity = {
        .msid   = { 0x83, 0xA6, 0x8F, 0xD9, 0xE7, 0xF5, 0xEE, 0x57, 0x7F, 0x86, 0x27, 0x55, 0xC8 },
        .imei14 = "49015420829001",
    },
    .rom6_identity = 1,
    .battery = {
        // BLB-2, nominal 68 kΩ BSI. ADC codes include the board calibration.
        .vbatt = 0x244, .bsi = 0x2F9, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENIO,
        .pack = DCT3_BATTERY_PACK_BLB2_650,
    },
    .ccont_poweron_int = 0x02, // Power key on CCONT PWRONX.
    .audio_connector = DCT3_AUDIO_CONNECTOR_RB9_JANETTE,
    .asic = {
        .irq_sources = 16,
    },
    .fw = {
        .cobba        = 0x000100E0u,
        .dsp_cb_req   = 0x000100E2u,
        .dsp_cb_reply = 0x000100E4u,
        .dsp_mbox0    = 0x000100FEu,
        .dsp_mbox1    = 0x00010100u,
        .mdircv_q     = 0x00010100u,
        .mdircv_head  = 0x000101CAu,
        .mdircv_tail  = 0x000101C8u,
        .mdisnd_q     = 0x00010000u,    // MCU->DSP request queue (HPI layout-invariant; see 3310)
        .mdisnd_tail  = 0x000100A4u,    // layout default — UNVERIFIED (boot does not reach DSP init, 2026-07-15 sweep)
        // Per-build DSP scratch — RE'd from 8290 v5.22 (ported from 8850 v5.31 sigs).
        // verdict = 0x13FDE1 (MMI_READY base 0x13FD78 + 0x69; the base is stable across the
        // family). Bit2-writer 0x2488F6 (prologue r5=ldr=0x13FD78, r6=#0x69, write [r6,r5]).
        // dsp_uploaded = 0x12DF00: DSP-block-done flag the IRQ4 ISR 0x2CB990 (exact sig match
        // of 8850 0x2CB418) sets to 1 (at 0x2CB9C8, when reply reg [0x100E4]==0).
        .verdict = 0x0013FDE1u, .sim_gate = 0, .dsp_uploaded = 0x0012DF00u,
        // Resolved from the exact NSB-7 MMI28 serving lattice; zero address
        // fallback keeps an unrecognised image fail-closed.
        .mmi_serving_value = 0x80u,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,  // DSP-boot upload handshake differs from 8210/8850 — RE pending
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI8290,
    .n_sigs2 = MAD2_N_SIGS_MMI8290,
    .boot = {
        },
    .ident = {
        .match = "NSB-7",            // 8290 product code (0x1FC header) — unique to the 8290.
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // NSB-7 service documentation identifies the HAGAR RF path and serial bus.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    .default_arfcn = 586,           // NSB-7 single-band PCS1900 lab carrier.
    // Input-referred scale for the NSB-7 receive chain in co-simulation.
    // Qualified with live HAGAR gain commands and the PCS lab carrier.
    .rf_adc_full_scale_dbm = -16,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
};
