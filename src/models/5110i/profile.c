// Nokia 5110i model profile — NSE-2, the cost-reduced 5110 refresh. Same board family as the
// 5110 (NSE-1): external serial 24C32 EEPROM + CCONT on the bit-banged serial bus, PCD8544
// 84x48, 5110 keypad — but a 2 MB flash (vs the NSE-1's 1 MB). Clone of
// src/models/5110/profile.c with per-build differences:
//
//   1. Ident "NSE-2" (header not at flash 0x1FC; whole-image string match). NOTE: the NSE-2
//      image embeds a stray "NSE-1" string, so this profile MUST be registered BEFORE the
//      5110 in model.c (first-match-wins). A genuine 5110 image carries no "NSE-2".
//   2. flash_size 2 MB.
//   3. ROM-4 HLE DSP on BOTH native and web — the C54x co-sim backend loads the *5110's*
//      recovered DSP image, canonical only for the 5110 v5.30 build, so the 5110i uses
//      mad2_dsp_rom4.
//   4. NSE-2 uses a 4 KiB factory image. Records extend to 0x94c (exclusive).
//
// Per-build RAM/code addresses below were gen_sig-ported from 5110 v5.30 and literal-confirmed
// in disfw against BOTH library builds. The profile pins v5.53 (the newest, what `./run 5110i`
// resolves); v5.51 values noted inline where they differ:
//   verdict       — 0x10FDDD in BOTH builds (identical to the 5110 itself; gate v5.53
//                   0x2357FE 98% / v5.51 0x23573A 92%)
//   dsp_uploaded  — v5.53 0x10B9F4 (setter 0x278458 EXACT) / v5.51 0x10B9E8 (0x278314 EXACT)
//   get_string    — v5.53 0x27D996 / v5.51 0x27D852 (EXACT)
//   w_get_string  — v5.53 0x27D70C / v5.51 0x27D5C8 (EXACT)
//
// Two-byte addressing and record_cksum_5110i in eeprom_provision.c
// keep record 0x31E consistent across power cycles.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared DCT3 RTOS firmware-address signatures
#include "models/eeprom_blobs.h" // per-model I2C factory images
#include "models/keylines_5110.h"  // shared 5110-family matrix (5110/5110i/5130/5190)

const ModelProfile model_5110i = {
    .name = "5110i",
    .description = "Nokia 5110i (NSE-2, early MAD2, 2 MB, PCD8544 84x48) — external EEPROM / serial bus",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00200000u,   // 2 MB (MCU+PPM — still external EEPROM, no in-flash partition)
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0,             // external EEPROM (serial bus); no in-flash partition
        .eeprom_size = 0,
    },
    .lcd = {
        // 84x48 PCD8544 on the early-MAD2 serial-bus LCD ports (== 5110): data 0x2B, cmd 0x2C.
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = LCD_GD40_PIXEL_ASPECT,
        .io_data = 0x2B, .io_cmd = 0x2C,
    },
    .keypad = {
        // Serial-bus keypad ports + Family-B matrix, all == 5110 (same board family).
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_3310,
        .lines   = keylines_5110,
        .n_lines = (int)(sizeof(keylines_5110) / sizeof(keylines_5110[0])),
        .scan = KP_SCAN_SERIAL,
        .reg33_im_c = 1,
        .hold_insns = 400000,
        .col_port = 0x30, .row_port = 0x31, .dir_port = 0x2F,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00511043, IMEI 490154205110028.
    .identity = {
        .msid   = { 0x82, 0x0C, 0x46, 0x35, 0x8C, 0x84, 0xA9, 0xA2, 0x04, 0xDD, 0x98, 0x61, 0xAC },
        .imei14 = "49015420511002",
        .use_board_cobba = 1,
    },
    .led = {
        // 5110-family EL backlight: PUP_GENIO (I/O 0x20) bit6, latched in ext_eeprom_write.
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
        // v5.53 values — see the port table in the header (verdict is build-invariant).
        .verdict = 0x0010FDDDu, .sim_gate = 0, .dsp_uploaded = 0x0010B9F4u,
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
        .get_string = 0x0027D996u, .w_get_string = 0x0027D70Cu,
        // 5110-family DSP boot handshake: ROM-4 version reply on both HPI status words.
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 4,
        .dsp_boot_status2 = 0x00010006u,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // MMI registration latch pair (gen_sig-ported from 5110 v5.30 publisher
        // @0x21FF68: 16-byte head EXACT-UNIQUE @0x224624, base 0x10ABBC from the
        // ldr pool @0x224654; strb #128 [r4,#29] @0x22465E is the 0x80 publish).
        .mmi_serving_state = 0x0010ABD9u, .mmi_state = 0x0010ABE3u, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI_NSE,     // NSE MMI latch overlay (serving +29, state +39)
    .n_sigs2 = MAD2_N_SIGS_MMI_NSE,
    .boot = {
        },
    .ident = {
        .match = "NSE-2",
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom4,            // ROM-4 HLE on native + web (no 5110-image C54x cosim)
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU,  // NSE-2 = cost-reduced NSE-1, same CCONT/serial bus as 5110
    .i2c_eeprom_default = EE_NSE2,
    .i2c_eeprom_size    = EE_NSE2_LEN,
    .i2c_two_byte_addr  = 1,
    // NSE-2 places settings at 0x04A8. Keep the security checksum and
    // level tied to this model’s directory even when importing old saves.
    .eeprom_faid = &(const EepromFaid){
        .identity_off = 0x000C, .secstate_off = 0x04A0, .seclevel_off = 0x04C7,
    },
};
