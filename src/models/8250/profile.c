// Nokia 8250 model profile — BOOTS TO STANDBY. NSM-3D, 2 MB MAD2 candybar —
// the 8210's twin (same NSM Family-A class: shared keypad matrix + BLB-2 battery). v6.02
// is a LATER build than the 8850/8210 v5.31, so the 8850 DSP sigs port only FUZZY (the
// addresses shift) — verdict/dsp_uploaded below were re-pinned against this image. Unlike
// the 8210, the stock 8250 EEPROM dump is self-consistent (no stale-checksum fix needed),
// so it boots straight to standby from the unmodified image. Firmware on hand:
// firmware/Nokia 8250 NSM-3D v6.02 J.fls.

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared MAD2 RTOS firmware-address signatures
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (shared with the 8850)

const ModelProfile model_8250 = {
    .name = "8250",
    .audio_connector = DCT3_AUDIO_CONNECTOR_GENIO_JANETTE, // RM7LD sheets 4 and 6
    .description = "Nokia 8250 (NSM-3D, MAD2, PCD8544 84x48) — boots to standby",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00200000u,   // 2 MB
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0x003D0000u,   // 2 MB layout (same as 8850 — verify per build)
        .eeprom_size = 0x00030000u,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 0.774f,  // Horizontal/vertical dot pitch measured in two working 8250 photos.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        // NSM Family-A keypad, shared with the 8850. 8250 is a candybar (no slide).
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_8210,
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00825042, IMEI 490154208250011.
    .identity = {
        .msid   = { 0x83, 0x8B, 0xB8, 0xDA, 0x8D, 0xFC, 0x83, 0xD3, 0x77, 0x87, 0x56, 0x22, 0x25 },
        .imei14 = "49015420825001",
    },
    .rom6_identity = 1,
    .origimei_journal = 1,
    // NSM-3D v6.02, directory 0754..0756 followed by six 0755 defaults.
    // The MCU defaults exactly match a stock FBUS UI settings restore.
    .ringing_profiles_fnv1a = 0x9710c125u,
    // Period-correct backlight: the blue glow. 0xRRGGBB,
    // consumed by the harness tints (web palette / gui_sdl LCD bg).
    .led = { .lcd_rgb = 0x6FA8FF, .kbd_rgb = 0x6FA8FF },
    .battery = {
        // BLB-2, nominal 68 kΩ BSI. ADC codes include the board calibration.
        .vbatt = 0x244, .bsi = 0x310, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENIO,
        .pack = DCT3_BATTERY_PACK_BLB2_650,
    },
    .ccont_poweron_int = 0x02, // RM7LD power key S330 signals CCONT PWRONX.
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
        // Per-build DSP scratch — RE'd from 8250 v6.02 (ported from the 8850 v5.31 sigs;
        // v6.02 shifts addresses vs v5.31 so these are fuzzy-matched, not exact).
        // dsp_uploaded = 0x12F33C: the DSP-code-block-done flag the IRQ4 ISR 0x2CBD30 sets
        // to 1 (at 0x2CBD68, when reply reg [0x100E4]==0) — ported from the 8850 ISR
        // 0x2CB418 (98% fuzzy). verdict = 0x13FDD9 (DSP self-test / MMI-ready byte =
        // MMI_READY base 0x13FD70 + 0x69; the v6.02 struct sits 8 bytes below the v5.31
        // 0x13FD78). Located via the bit2-writer 0x2449EC (96% fuzzy of 8850 0x240B60):
        // prologue r6=#0x69, r5=ldr=0x13FD70, write [r6,r5]=[0x69+0x13FD70]=0x13FDD9.
        // bit2(0x04)="DSP self-test pending"; the shared mad2 responder posts the group-0x74
        // reply + FIQ0 only while [verdict]&0x04. (8250 v6.02 uploads the DSP code via the
        // mad2-default 0x10002 boot slot — DSP acks already fire — so no dsp_boot_status
        // override is needed, unlike the 8210/8850 v5.31 which park 0x10004.)
        .verdict = 0x0013FDD9u, .sim_gate = 0, .dsp_uploaded = 0x0012F33Cu,
        // OrigIMEI FFS mirror slot (MBUS 0x40 record 0x1CC service offset;
        // live-tool + poke ground truth 0x13C). 0 = leave the record alone.
        .origimei_slot = 0x13Cu,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // mmi_serving_state: NSM-3D serving lattice (base 0x12F46C +28 —
        // third offset variant: readers +26/+28, clear +26, publish +28).
        // SIM dump @60M: +28=02/+26=01 (unregistered). Live camp UNOBSERVED —
        // registration is identity-blocked (see 8850 note); 0x80 value by
        // sibling homology + entry-gate cmp#128. Fail-safe wiring (reads 02).
        // MMI8250 sig re-derives per build (single-hit v6.02 @0x22288C).
        .mmi_serving_state = 0x0012F488u, .mmi_state = 0x0012F486u,
        .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI8250,   // NSM-3D serving lattice (base +28/+26)
    .n_sigs2 = MAD2_N_SIGS_MMI8250,
    .boot = {
        },
    .ident = {
        .match = "NSM-3D",           // 8250 product code (0x1FC header) — more specific
        .flash_size = 0,             // than 8210's "NSM-3"; MUST be registered first.
                                     // String-only match (like 8850).
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // NSM-3D technical documentation identifies the HAGAR RF-IC.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
};
