// Nokia 3610 model profile — SCAFFOLD (registered 2026-10-30).
//
// Based on the 2100 profile (NAM-series sibling): 3610 is NAM-1, 2100 is NAM-2.
// Device flash is 4 MB (firmware's own 0x600000 end constant); the on-hand v5.11
// image is a PARTIAL 0x350000-byte dump (header @0x1FC: "V 05.11 / 08-10-02 /
// NAM-1"). Only the mem map + ident are
// 3610 facts; LCD/keypad/battery/ASIC/DSP are 2100-inherited and UNVERIFIED
// (including the panel mirror flag, the ROM-6 engine pick and the HAGAR RF
// topology — same-era 3410/3350 corroborate ROM-6/HAGAR, but nothing is RE'd
// on NAM-1 yet). No per-build FwAddrs are resolved: the shared MAD2_RTOS
// signatures (src/models/mad2_sigs.c) locate what they can at runtime; the
// boot-critical per-build addresses (verdict / dsp_uploaded / sim_gate) must
// be RE'd per-build before this clears the S5-class barriers.

#include "models/model.h"
#include "models/mad2_sigs.h"       // shared MAD2 RTOS firmware-address signatures
#include "models/keylines_nsm_a.h"  // shared NSM Family-A keypad matrix (== 2100; UNVERIFIED here)

const ModelProfile model_3610 = {
    .name = "3610",
    .description = "Nokia 3610 (NAM-1, MAD2, 4 MB) — SCAFFOLD (2100-based)",
    .mem = {
        .flash_base  = 0x00200000u,
        // 4 MB device: the firmware's own flash-end constant is 0x600000
        // (v5.11 @0x170A1C: cmp r0, =0x600000). The on-hand v5.11 dump is a
        // PARTIAL 3.5 MB read (first 0x350000 bytes); the top 0.5 MB is absent
        // and reads back erased.
        .flash_size  = 0x00400000u,   // 0x200000..0x600000
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        // 3610 EEPROM placement: 0x550000..0x600000, per the canonical flash
        // partition map (: 3610 row — same
        // MCU/PPM/EEPROM boundaries as the 3330). The on-hand dump ends exactly
        // at 0x550000 (MCU+PPM, no EEPROM), which corroborates the boundary.
        // The 2100 EEPROM sidecar overlays here via EEPROM=. param_base/
        // param_block_size left 0: the generic MAD2 top-boot default (top 64 KB
        // = 8x 8 KB parameter blocks at 0x5F0000..0x600000) applies.
        .eeprom_base = 0x00550000u,
        .eeprom_size = 0x000B0000u,   // 0x550000..0x600000
    },
    // flash_id left zero: no 3610 flash chip / OTP words RE'd yet. Zero fields use
    // the shared Intel default (see model.h); protection disabled.
    .flash_id = {
        .manufacturer = 0x0000u,
        .device = 0x0000u,
    },
    .lcd = {
        // 3610 glass is 96x65 monochrome (PCD8544-compatible family); geometry
        // copied from the 2100 scaffold, UNVERIFIED. x_mirror = 1: the
        // 2026-10-30 CONTACT SERVICE boot rendered segment-reversed
        // (readable only after a horizontal flip), so the 3610 panel is
        // wired reversed like the 5210, unlike the 3310/2100.
        .controller = LCD_PCD8544,
        .width = 96, .height = 65, .banks = 9,                 // visible
        .pixel_aspect = 0.921f, // Estimated from a working BSNL handset display.
        .io_data = 0x2E, .io_cmd = 0x6E,
        .ctrl_width = 102, .ctrl_height = 72, .ctrl_banks = 9, // controller RAM
        .x_mirror = 1,
    },
    .keypad = {
        // NSM Family-A keypad, SHARED with the 2100/5210/8850 (per base-on-2100;
        // 3610 matrix UNVERIFIED). Candybar -> has_slide stays 0.
        .power_special_cols = 0x02,   // PWR special-scan bit1
        .family  = KP_FAMILY_8210,    // Family A: soft keys, up/down, send/end, volume
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,                 // matrix IRQ-source decode (8850-class)
    },
    // NAM-1 v5.11 uses the same KBLIGHTS transitions as NAM-2 on boot,
    // keypress and timeout. The split display output stays low.
    .led = {
        .lcd_rgb = 0xFFFFFF, .kbd_rgb = 0xFFFFFF,
        .control_port = 0x33, .lcd_mask = 0x02, .single_backlight = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00361042, IMEI 490154203610011.
    .identity = {
        .msid   = { 0x83, 0x17, 0xD3, 0xE9, 0x16, 0x92, 0x48, 0xAF, 0x75, 0xAC, 0xDF, 0xA4, 0xF1 },
        .imei14 = "49015420361001",
    },
    // Provisioner ON: record IDs/offsets verified against NAM-1
    // v5.11 (FAID cells at faid_check 0x3D1002; frame-magic scan; unlocked
    // SIMLOCK pair baked at payload+0x20/+0x2C). OPEN: the provisioner serves
    // the FIRST frame locate finds (borrowed-2100 sidecar @0x55 before the
    // 5210-donor frame @0x5E) — whether the firmware's lock check reads that
    // same frame is what the bake boot below confirms or refutes. (FF-ing the
    // sidecar locks changed nothing: FF reads as missing/locked either way.)
    .rom6_identity = 1,
    .battery = {
        // BLB-2, nominal 68 kΩ BSI. ADC codes include the board calibration.
        .vbatt = 0x244, .bsi = 0x2F9, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENIO,
        .pack = DCT3_BATTERY_PACK_BLB2_650,
    },
    .audio_connector = DCT3_AUDIO_CONNECTOR_GENIO_JANETTE,
    .ccont_poweron_int = 0x02,      // DF8 power key drives CCONT PWRONX.
    .asic = {
        .irq_sources = 8,           // MAD2 default
        .asic_version = 0,          // unknown -> read falls through to RAM
        // DSP-release quirk UNKNOWN for NAM-1. Start at the MAD2 defaults (3310
        // bit0 release, 0x01); see the 2100 profile for the bring-up procedure
        // if the boot hangs in a tight pre-LCD spin polling [0x20002].
        .dsp_reset_running = 0,
        .dsp_release_mask  = 0,     // 0 -> mad2 default 0x01 (bit0)
    },
    .fw = {
        // DSP shared-RAM mailbox / MDIRCV queue: the MAD2 HPI layout is assumed
        // shared across MAD2 DCT3 (see 2100). NAM-1 v5.11 per-build addresses
        // (RE 2026-10-30, verdict fn via match_skel 100% vs 5210 0x25D24C):
        // verdict fn 0x269604 (struct base r5=0x17FD74, verdict offset r6=105);
        // verdict byte [0x17FDDD] (bit6 clear = CONTACT SERVICE);
        // DSP self-test result flag [0x142D88] (read by accessor 0x3B927C,
        // verdict keeps bit6 iff ==1; 2100 analogue [0x10EC50]). Remaining
        // per-build fields stay 0 until RE'd.
        .cobba        = 0x000100E0u,
        .dsp_cb_req   = 0x000100E2u,
        .dsp_cb_reply = 0x000100E4u,
        .dsp_mbox0    = 0x000100FEu,
        .dsp_mbox1    = 0x00010100u,
        .mdircv_q     = 0x00010100u,
        .mdircv_head  = 0x000101CAu,
        .mdircv_tail  = 0x000101C8u,
        .mdisnd_q     = 0x00010000u,
        .mdisnd_tail  = 0x000100A4u,
        .seccode_encrypt = 0, .seccode_verify = 0, .seccode_store = 0,
        .verdict = 0x0017FDDDu, .sim_gate = 0, .dsp_uploaded = 0x00142D88u,
    // Self-test chunk descriptors (slot-13 check2 0x3DA6E6 walks them;
    // stale stored sum = warm-reset reason 4). [0] = TEXT, RE'd 2026-10-30.
    // MCU slot pending (same shape, address TBD).
    .chunk_descs = { 0x004C4B34u, 0, 0, 0 },
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // NAM-1 v5.11 LOGGED_INTO_NETWORK (3610-v511 overlay).
        .mmi_serving_state = 0x0017FC51u, .mmi_state = 0, .mmi_serving_value = 1,
    },
    // Shared MAD2 RTOS signatures locate the per-build addresses over the 3610's
    // own flash region. NAM-2 2100's register-drifted FAID overlay is shared: it is
    // FAID-shape-specific (not build-anchored), so a same-shaped NAM-1 FAID check
    // resolves to 3610's own cells, and a miss leaves the fields 0.
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_2100,
    .n_sigs2 = MAD2_N_SIGS_2100,
    .boot = {
        // mirror 2100/3310/3410/5210 web default
    },
    .ident = {
        .match = "NAM-1",            // 3610 product code (0x1FC version header)
        // No size gate: the raw dump is 0x350000 bytes but padded/graft
        // derivatives are full 4 MB. NAM-1 is unique (registry-appended
        // last) and the 0x1FC-window check rules out stray matches, so any
        // length with a NAM-1 header is a 3610.
        .flash_size = 0,
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (2100-inherited; UNVERIFIED on NAM-1)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,   // 2100-inherited; UNVERIFIED on NAM-1
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    .dsp_c542 = 1,
};
