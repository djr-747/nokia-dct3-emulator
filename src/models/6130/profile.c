// Nokia 6130 model profile — NSK-3, a band variant of the 6110 (NSE-3). Same board family:
// 1 MB flash (MCU+PPM only, NO in-flash EEPROM), external serial-bus EEPROM + CCONT on the
// bit-banged serial bus, PCD8544 84x48, NSM Family-A key layout. Clone of
// src/models/6110/profile.c with per-build differences:
//
//   1. Ident "NSK-3" (header not at flash 0x1FC; whole-image string match, like the 6110).
//      NOTE: the NSK-3 image embeds a stray "NSE-3" string, so this profile MUST be
//      registered BEFORE the 6110 in model.c (first-match-wins).
//   2. External EEPROM = the 6110's NokiX virgin nse-3 blob (EE_NSE3, 8 KB 24C64) — NokiX
//      ships no nsk-3 image; the NSE-3 layout is the analogue.
//
// Per-build RAM/code addresses below were gen_sig-ported from 6110 v5.48 to NSK-3 v5.61
// (firmware/Nokia 6130 NSK-3 v5.61 A.fls) and literal-confirmed in disfw — see .fw comments.
//
// STATE (2026-07-14 first boot): detects, self-test passes organically (verdict
// 40->C0->C4->C0, bit6 kept), boots to the "Security code" (FAID) lock like the 6110.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared DCT3 RTOS firmware-address signatures
#include "models/eeprom_blobs.h" // baked NokiX virgin external-I2C-EEPROM images
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (== 6110/8210/8850)

const ModelProfile model_6130 = {
    .name = "6130",
    .description = "Nokia 6130 (NSK-3, early MAD2) — external 24C64 EEPROM / serial bus",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00100000u,   // 1 MB (MCU+PPM only — external EEPROM, no in-flash partition)
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0,             // external EEPROM (serial bus); no in-flash partition
        .eeprom_size = 0,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = LCD_GD40_PIXEL_ASPECT,
        .io_data = 0x2B, .io_cmd = 0x2C,
    },
    .keypad = {
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_8210,   // Family-A layout on the serial-bus scan HW (== 6110)
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_SERIAL,
        .reg33_im_c = 1,
        .hold_insns = 400000,
        .col_port = 0x30, .row_port = 0x31, .dir_port = 0x2F,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00613042, IMEI 490154206130017.
    .identity = {
        .msid   = { 0x82, 0xE5, 0x18, 0x1A, 0x48, 0x3D, 0x70, 0x6B, 0x84, 0xE9, 0x88, 0x05, 0x9E },
        .imei14 = "49015420613001",
    },
    .led = {
        .lcd_rgb = 0x55C955, .lcd_mask = 0x40, .single_backlight = 1,
    },
    .battery = {
        .vbatt = 0x260, .bsi = 0x208, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENOUT,
        .pack = DCT3_BATTERY_PACK_BLS2_900,
    },
    .ccont_poweron_int = 0x02, // Power key on CCONT PWRONX.
    .audio_connector = DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM,
    .gensio = { .ccont_w = 0x2A, .ccont_r = 0x2D, .start = 0 },
    .bus = &mad2_bus_serial,
    .asic = {
        .hookdet_mask = 0x02,
        .irq_sources = 8,
    },
    .fw = {
        // verdict 0x10FDC9 — gen_sig of the 6110 v5.48 MMI-ready gate (0x239CCA `ldr =0x10FDE1;
        // ldrb; lsr #7`) → NSK-3 v5.61 0x23CEDA (97%), same 3-insn gate, `ldr r5,=0x10FDC9`.
        // dsp_uploaded 0x10B838 — gen_sig of the 5110 setter 0x271D1C → EXACT match 0x28D09C
        // (`ldr r0,=0x10B838; strb r4,[r0]`).
        .verdict = 0x0010FDC9u, .sim_gate = 0, .dsp_uploaded = 0x0010B838u,
        // HW-fixed HPI-window cells — identical across DCT3.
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
        // get_string 0x294ADA (96% fuzzy) / w_get_string 0x294872 (EXACT) — gen_sig-ported
        // from the 5110's 0x277B98/0x27790E.
        .get_string = 0x00294ADAu, .w_get_string = 0x00294872u,
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 4,       // ROM-4 DSP reports version 4
        .dsp_boot_status2 = 0x00010006u,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // MMI serving byte 0x10ADF9 (base 0x10ADE0 +25, sig-located @0x21B4A6):
        // gen_sig of the 6110 v5.48 publish head (0x218A1E) → 87% fuzzy, unique
        // hit, same bl-twin + mov #128 / strb tail. Compares use #72 (not #76):
        // the NSK MMI struct packs four tighter, hence +25 not +28. State cell
        // unlocated (0) — same gap as the 6110 NSE-3 line.
        .mmi_serving_state = 0x0010ADF9u, .mmi_state = 0, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI_NSK,   // NSK serving lattice (serving +25)
    .n_sigs2 = MAD2_N_SIGS_MMI_NSK,
    .boot = {
        },
    .ident = {
        .match = "NSK-3",
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom4,            // ROM-4 HLE on native + web
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_UNKNOWN,
    // NSK-3 is single-band (GSM1800): fast initial scan like its 6110 cousin.
    .default_arfcn = 600,           // DCS1800 lab carrier (never tunes GSM 900).
    .rf_synth_model = RF_SYNTH_NSK, // DCS leg N-6079 over [512,885] under C54x cosim.
    .serve_defer = 5,               // strict revalidator like the 8810.
    // External 24C64 (8 KB) I2C EEPROM — the 6110's NokiX virgin nse-3 blob (no nsk-3 image).
    .i2c_eeprom_default = EE_NSE3,
    .i2c_eeprom_size    = EE_NSE3_LEN,
    // Security-settings provisioning. The NokiX virgin blob carries a real factory identity
    // (EEPROM 0x000C) but a stored security-settings checksum baked for a DIFFERENT handset,
    // so the boot validator rejects it and the phone demands the security code at power-up.
    // Re-deriving that checksum from the blob's own identity — and clearing the security-level
    // setting to the erased factory default — lands the boot on standby. Offsets are record
    // 0x0701 (secstate) and settings record 0x0702 +0x1F, from the NSK-3 v5.61 record directory;
    // the level offset was pinned by an EEPROM sweep against the boot screen.
    .eeprom_faid = &(const EepromFaid){
        .identity_off = 0x000C, .secstate_off = 0x03B0, .seclevel_off = 0x03D7,
    },
    // NSK-3 v5.61 ships {70 16} masked with the IMEI-derived pad (measured).
    .eeprom_lowrec = &(const EepromLowRec){ .verbatim_simlock = 0 },
};
