// Nokia 6110 model profile — NSE-3, an EARLY MAD2 DCT3 (1998), same HW family as the 5110
// (NSE-1): 1 MB flash (MCU+PPM, NO in-flash EEPROM), an EXTERNAL serial-bus EEPROM, and the
// CCONT power ASIC on the early GENSIO port. "same HW profile as the 5110, just a
// different keypad." So this is a near-clone of src/models/5110/profile.c with three changes:
//
//   1. The MCU directory identifies NSE-3.
//   2. ROM-4 HLE DSP by default on native and web. The recovered resident ROM-4 image is shared;
//      native `DSP54_COSIM=1` selects it and the 6110 supplies its own product overlays through
//      the ordinary demand-page upload path.
//   3. The NSE-3 factory chip is an 8 KiB 24C64 with two-byte addressing.
//
// The DCT3 RTOS/MMI core is shared with the 3310/5110, so MAD2_SIGS resolves the per-build
// firmware addresses over the 6110 flash. The build-specific .fw fallbacks below START as the
// 5110 v5.30 values (closest analog) and are corrected from the sig-resolution / boot post-mortem
// during bring-up; the HW-fixed HPI-window cells (cobba/mailbox/MDIRCV/boot-status) are identical
// across DCT3 and are correct as-is.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared DCT3 RTOS firmware-address signatures
#include "models/eeprom_blobs.h" // per-model factory chip images
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (== 8210/8850)

// 6110 keypad — shares the 5110's serial-bus scan HW LINES but the
// key LAYOUT is NSM Family-A, not the 5110's. PROVEN: the 6110's position->keycode keymap
// (@0x2BFB28) is BYTE-IDENTICAL to the 8210/8850 nsm_a keymap (soft1=(1,1)/0x19, up=(2,1)/0x17,
// down=(3,1)/0x18, soft2=(4,1)/0x1A, send=(2,0)/0x0E, end=(3,0)/0x0F, volup=(4,0)/0x10,
// voldown=(1,0)/0x11), so it uses the shared keylines_nsm_a verbatim. (The earlier 5110-cloned
// keylines had soft1/soft2/up mis-placed — soft2 at (1,1), up at (4,1).)

const ModelProfile model_6110 = {
    .name = "6110",
    .description = "Nokia 6110 (NSE-3, early MAD2) — external 24C64 EEPROM / serial bus",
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
        // Start with the 5110's PCD8544 84x48 + serial-bus LCD ports (same HW profile). If the
        // 6110 panel/controller differs, the boot logic is unaffected — fix rendering post-standby.
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = LCD_GD40_PIXEL_ASPECT,
        .io_data = 0x2B, .io_cmd = 0x2C,
    },
    .keypad = {
        .power_special_cols = NSM_A_POWER_MASK,
        .family  = KP_FAMILY_8210,   // Family-A: 2 soft keys, up/down, send/end, vol — keymap-confirmed
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_SERIAL,
        .reg33_im_c = 1,
        .hold_insns = 400000,
        .col_port = 0x30, .row_port = 0x31, .dir_port = 0x2F,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00611042, IMEI 490154206110019.
    .identity = {
        .msid   = { 0x82, 0xC3, 0x68, 0xB2, 0x50, 0x86, 0xB3, 0xEB, 0x49, 0x07, 0x50, 0x69, 0xD6 },
        .imei14 = "49015420611001",
    },
    .led = {
        // Vibrates via an accessory vibra BATTERY pack (not an internal motor), same
        // channel as the 3310 (I/O 0x15 bit4 -> vibra_on).
        .lcd_rgb = 0x55C955, .lcd_mask = 0x40, .single_backlight = 1,
    },
    .battery = {
        .vbatt = 0x260, .bsi = 0x208, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENOUT,
        .pack = DCT3_BATTERY_PACK_BLS2_900,
    },
    .ccont_poweron_int = CCONT_BOOT_READY | CCONT_BOOT_PWRONX,
    .gensio = GENSIO_EARLY,
    .bus = &mad2_bus_serial,
    /* NSE-3 v5.48 M4.lanes and M5.aliasC read back the same DSP
     * words through 10A20 and 11A20. Use the common HPI decoder. */
    .dsp_hpi_alias_base = 0x00011000u,
    .audio_connector = DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM,
    .asic = {
        .has_irda = 1,
        .hookdet_mask = 0x02,
        .irq_sources = 8,
    },
    .fw = {
        // Build-specific RAM/code cells — START as the 5110 v5.30 fallbacks; MAD2_SIGS resolves the
        // 6110 v5.48 addresses over its flash (post-mortem/sigdump shows what resolves vs falls back).
        // verdict 0x10FDE1 — located via gen_sig of the 5110 MMI-ready gate (5110 0x23115A
        // `ldr =0x10FDDD`) → 6110 0x239CCA `ldr =0x10FDE1` (93% sig match). RAMWATCH confirms the
        // 40→C0→C4→(timeout clears bit6)→CONTACT SERVICE evolution; the HLE self-test responder
        // must watch THIS cell to post its PASS before the ~8.5M timeout (PC 0x23A53E).
        .verdict = 0x0010FDE1u, .sim_gate = 0, .dsp_uploaded = 0x0010A9E4u,
        // HW-fixed HPI-window cells — identical across DCT3, correct as-is.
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
        .get_string = 0x00277B98u, .w_get_string = 0x0027790Eu,   // 5110 fallback; sig-resolve for 6110
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 4,       // ROM-4 DSP reports version 4
        .dsp_boot_status2 = 0x00010006u,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // MMI serving byte: 0x10AAD0 (base 0x10AAB4 +28, sig-located @0x218A1E;
        // RAM-confirmed 02->80 at MCU PC 0x218A50, step 43,434,032 — see
        // docs/research/rom4-provisioning-handoff-2026-09-14.md. State cell
        // unlocated (0) — the NSE-3 struct drifts by one vs NSE-1, no entry yet.
        .mmi_serving_state = 0x0010AAD0u, .mmi_state = 0, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI61,     // NSE-3 MMI latch overlay (serving +28)
    .n_sigs2 = MAD2_N_SIGS_MMI61,
    .boot = {
        },
    .ident = {
        .match = "NSE-3",
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom4,            // HLE default; native DSP54_COSIM selects shared ROM-4
    /* A1 image binding: 6110 can carry ROM3 or ROM4, with the recovered ROM4
     * program as its current default. The NSE-3 service manual identifies
     * PLUSSA PLL and CRFU_1a receiver on the UP8T RF module. */
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_irda_mcu_framing = 1,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3) |
                            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
    .rf_timed_divider = 1,
    // External 24C64 (8 KB) I2C EEPROM — the prepared NSE-3 chip.
    .i2c_eeprom_default = EE_NSE3,
    .i2c_eeprom_size    = EE_NSE3_LEN,
    // Security-settings provisioning. The original NokiX input carried a real factory identity
    // (EEPROM 0x000C) but a stored security-settings checksum baked for a DIFFERENT handset,
    // so the boot validator rejects it and the phone demands the security code at power-up.
    // Re-deriving that checksum from the blob's own identity — and clearing the security-level
    // setting to the erased factory default — lands the boot on standby. Offsets are record
    // 0x0701 (secstate) and settings record 0x0702 +0x1F, from the NSE-3 v5.48 record directory;
    // the level offset was pinned by an EEPROM sweep against the boot screen.
    .eeprom_faid = &(const EepromFaid){
        .identity_off = 0x000C, .secstate_off = 0x0380, .seclevel_off = 0x03A7,
    },
    // NSE-3 v5.48 ships {70 16} masked with the IMEI-derived pad (measured).
    .eeprom_lowrec = &(const EepromLowRec){ .verbatim_simlock = 0 },
};
