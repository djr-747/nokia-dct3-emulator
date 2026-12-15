// Nokia 6190 model profile — NSB-3, the US 1900 MHz sibling of the 6110 (NSE-3). Same board
// family: 1 MB flash (MCU+PPM only, NO in-flash EEPROM), external serial-bus EEPROM + CCONT
// on the bit-banged serial bus, PCD8544 84x48, NSM Family-A key layout. Clone of
// src/models/6110/profile.c with per-build differences:
//
//   1. Ident "NSB-3" (header not at flash 0x1FC; whole-image string match, like the 6110).
//      NOTE: the NSB-3 image embeds a stray "NSE-3" string, so this profile MUST be
//      registered BEFORE the 6110 in model.c (first-match-wins).
//   2. External EEPROM = the 5110's NokiX virgin nse-1 blob (EE_NSE1, 2K analogue),
//      like the 5190 — NokiX ships no nsb-3 image, and the NSE-3 blob fails NSB-3's
//      boot validator with CONTACT SERVICE. NSB-3 drives a 2-byte word address,
//      so 2-byte addressing is forced on the 2K analogue (same as NSB-1).
//   3. Security + calibration provisioning ported verbatim from NSB-1 v6.71
//      (eeprom_faid + nsb_cksum_*): both NSB builds validate the same blob layout.
//
// Per-build RAM/code addresses below were gen_sig-ported from 6110 v5.48 / 5110 v5.30 to
// NSB-3 v6.13 (firmware/Nokia 6190 NSB-3 v6.13 A.fls) and literal-confirmed in disfw.
//
// STATE: boots clean into the MMI and camps (antenna) on the PCS1900 lab carrier —
// the NSB-1 provisioning port clears the CONTACT SERVICE self-test FAIL. Post-camp
// sync has not reached RACH yet at 80M (same residual class as 6130/8810).

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared DCT3 RTOS firmware-address signatures
#include "models/eeprom_blobs.h" // baked NokiX virgin external-I2C-EEPROM images
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (== 6110/8210/8850)

const ModelProfile model_6190 = {
    .name = "6190",
    .description = "Nokia 6190 (NSB-3, early MAD2) — external 24C64 EEPROM / serial bus",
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
    //. COBBA s/n 00619042, IMEI 490154206190011.
    .identity = {
        .msid   = { 0x82, 0xC1, 0x3E, 0xDD, 0x85, 0xA6, 0xEE, 0x0D, 0x32, 0x0D, 0x47, 0x4A, 0x7D },
        .imei14 = "49015420619001",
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
        // verdict 0x10FDE9 — gen_sig of the 6110 v5.48 MMI-ready gate (0x239CCA) → NSB-3 v6.13
        // 0x23F60E (94%), same 3-insn gate, `ldr r5,=0x10FDE9`.
        // dsp_uploaded 0x10AD08 — gen_sig of the 5110 setter 0x271D1C → 0x2946EA (96%); the
        // matched site writes through r8, loaded two insns up at 0x2946A0 `ldr r0,=0x10AD08;
        // mov r8,r0` (same register-allocated variant as the 5190 v6.71 build).
        .verdict = 0x0010FDE9u, .sim_gate = 0, .dsp_uploaded = 0x0010AD08u,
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
        // get_string 0x29DBD8 / w_get_string 0x29D982 — EXACT gen_sig matches from the 5110.
        .get_string = 0x0029DBD8u, .w_get_string = 0x0029D982u,
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 4,       // ROM-4 DSP reports version 4
        .dsp_boot_status2 = 0x00010006u,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // MMI serving byte 0x10AE26 (display-struct base 0x10AE0C +0x1A,
        // sig-located @0x21B880): the register latch is an ACTIVE
        // `ldr r0,=0x10AE26 ; mov r1,#0x80 ; strb r1,[r0]` store, read back
        // by three `ldrb ; cmp #0x80 ; bne` show-iff-!=0x80 sites. The old
        // base+28 cell 0x1089E0 (ORR-0x80 tail @0x210846) never fires live
        // headless (0x40 camped and searching). State cell unlocated (0) —
        // same gap as the 6110 NSE-3 and NSK lines.
        .mmi_serving_state = 0x0010AE26u, .mmi_state = 0, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI6190, // NSB serving latch (display-struct 0x10AE26)
    .n_sigs2 = MAD2_N_SIGS_MMI6190,
    .boot = {
        },
    .ident = {
        .match = "NSB-3",
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom4,            // ROM-4 HLE on native + web
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_UNKNOWN,
    .default_arfcn = 600,           // NSB-3 single-band PCS1900 lab carrier.
    .rf_synth_model = RF_SYNTH_NSB, // PCS leg N-6704 over [512,810] under C54x cosim.
    .serve_defer = 5,               // strict revalidator like the 8810.
    // External I2C EEPROM — the 5110's NokiX virgin nse-1 blob, like the 5190
    // (no nsb-3 image exists; the NSE-3 blob fails NSB-3's boot validator with
    // CONTACT SERVICE). NSB-3 drives a 2-byte word address, so force 2-byte
    // addressing on the 2K analogue, same as NSB-1.
    .i2c_eeprom_default = EE_NSE1,
    .i2c_eeprom_size    = EE_NSE1_LEN,
    .i2c_two_byte_addr  = 1,
    // NSB-3 v6.13 ships {70 16} verbatim (measured: transmit == stored, pad nonzero).
    .eeprom_lowrec = &(const EepromLowRec){ .verbatim_simlock = 1 },
    // Security-settings provisioning, ported verbatim from NSB-1 v6.71: both
    // NSB builds validate the same NSE-1-blob record layout (identity 0x000C,
    // secstate record 0x0701, seclevel inside 0x0702). Re-derives the checksum
    // from the blob's own identity and erases the security level to factory.
    .eeprom_faid = &(const EepromFaid){
        .identity_off = 0x000C, .secstate_off = 0x04A8, .seclevel_off = 0x04CF,
    },
    // NSB calibration-record checksums, same blob layout as NSB-1: two
    // self-test result items read external-EEPROM calibration checksums that
    // the analogue blob fails; finalize each so the array is all-pass.
    .nsb_cksum_off = 0x1FE, .nsb_cksum_beg = 0x120, .nsb_cksum_len = 0xDE, .nsb_cksum_adj = 0x154,
    .nsb_cksum2_off = 0x11C,
};
