// Nokia 8855 model profile — BOOTS TO STANDBY (2026-06-06, EEPROM image). NSM-4, 4 MB MAD2
// SLIDE phone — the updated 8850; same NSM Family-A class (shared keypad matrix + BLB-2
// battery) and a slide cover, but a 4 MB image (8850/8210/8250 are 2 MB). verdict/dsp_uploaded
// are RE'd below and the DSP upload completes natively (acks ~3589) so the self-test RUNS.
// The stock image ships a BLANK EEPROM partition (0x580000-0x5FFFFF all 0xFF) → the calibration
// self-test fails → CONTACT SERVICE. This is the 5210 case: generate a default EEPROM via the
// firmware's own init — `tools/eeprom_reset 8855 --full --capture` (the 8855 is in the case
// table: RESET_FN 0x2613F4 / EWB 0x3DC2F8 / VERDICT 0x17FDE7 / PART_RT 0x580000 / CKFIX
// 10b0011c:0000187d — the same calib checksum as the 5210). Boot the generated image
// `firmware/Nokia 8855 NSM-4 v5.13 P (EEPROM).fls`. +
//. Firmware on hand: firmware/Nokia 8855 NSM-4 v5.13 P.fls.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared MAD2 RTOS firmware-address signatures
#define NSM_A_POWER_MASK 0x10  // The fifth special-table entry decodes POWER in this build.
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (shared with the 8850)

const ModelProfile model_8855 = {
    .name = "8855",
    .description = "Nokia 8855 (NSM-4, MAD2, PCD8544 84x48) — boots to standby (EEPROM image)",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00400000u,   // 4 MB (8855 is 4 MB, unlike the 2 MB 8850/8210/8250)
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0x00580000u,   // 4 MB layout (same as the 5210 — verify per build)
        .eeprom_size = 0x00080000u,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 0.784f,  // NSM-4 startup bitmap registered against a powered handset.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .led = { .lcd_rgb = 0xFFFFFF, .kbd_rgb = 0xFFFFFF },
    .keypad = {
        // NSM Family-A keypad, shared with the 8850. 8855 is a slide (like the 8850).
        .power_special_cols = NSM_A_POWER_MASK,
        .family  = KP_FAMILY_8210,
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
        .has_slide = 1,               // NSM-4 slide cover (reed switch), like the 8850
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00885542, IMEI 490154208855017.
    .identity = {
        .msid   = { 0x83, 0xD9, 0xEB, 0x7C, 0x8F, 0x4E, 0x0E, 0x69, 0x29, 0x30, 0xA2, 0x2C, 0x87 },
        .imei14 = "49015420885501",
    },
    .rom6_identity = 1,
    .battery = {
        // BLB-3. Equivalent BSI from the firmware capacity curve.
        .vbatt = 0x244, .bsi = 0x366, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENIO,
        .pack = DCT3_BATTERY_PACK_BLB3,
    },
    .ccont_poweron_int = 0x02, // Power key on CCONT PWRONX.
    .audio_connector = DCT3_AUDIO_CONNECTOR_GENIO_JANETTE,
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
        .mdisnd_tail  = 0x000100A4u,    // verified by the 2026-07-15 per-model RAMWATCH sweep
        // Per-build DSP scratch — RE'd from 8855 v5.13 (ported from 8850 v5.31 sigs).
        // verdict = 0x17FDE5 (MMI_READY base 0x17FD7C + 0x69 — the 4 MB builds use 0x17FD7C
        // like the 5210, vs the 2 MB 0x13FD78). Bit2-writer 0x25F420 (prologue r5=ldr=0x17FD7C,
        // r6=#0x69, write [r6,r5]). dsp_uploaded = 0x13A210: DSP-block-done flag the IRQ4 ISR
        // 0x33D578 (98% fuzzy of 8850 0x2CB418) sets to 1 (at 0x33D5B0, when [0x100E4]==0).
        // The 8855's DSP upload completes natively (DSP acks ~3589) so no dsp_boot_status override.
        .verdict = 0x0017FDE5u, .sim_gate = 0, .dsp_uploaded = 0x0013A210u,
        // Resolved from the exact NSM-4 MMI50 serving lattice; zero address
        // fallback keeps an unrecognised image fail-closed.
        .mmi_serving_value = 0x80u,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI8855,
    .n_sigs2 = MAD2_N_SIGS_MMI8855,
    .boot = {
        },
    .ident = {
        .match = "NSM-4",            // 8855 product code (0x1FC header)
        .flash_size = 0x00400000u,   // 4 MB
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // Project hardware authority confirms all ROM6 devices, including 8855, use HAGAR.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
};
