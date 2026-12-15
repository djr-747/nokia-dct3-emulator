// Nokia 6250 model profile — NHM-3, the ruggedized sibling of the 6210 (NPE-3): a 4 MB MAD2
// DCT3 (2000) with an in-flash EEPROM partition, 96x60 graphic display, ROM-6 DSP. Clone of
// src/models/6210/profile.c (closest analogue) with per-build differences:
//
//   1. Ident "NHM-3" (no canonical 0x1FC header in the image; whole-image string match).
//   2. verdict re-located for v5.00 (the 6210 v5.56 gate sig doesn't match this older build;
//      found by a raw scan for the gate SHAPE — see .fw comment).
//
// DSP self-test = LIKE-FOR-LIKE with the 6210: dsp_uploaded=0x16E474 + the shared
// DSP engine drive it identically (block-ack pump sets the flag → verdict bit6
// survives gate-1; the group-0x74 sub-13 ack clears verdict bit2 → gate-2 passes). Both verified
// firing (bit2 clears @1.915M). But the 6250 does NOT yet reach standby: it has ONE EXTRA gate
// the 6210 passes — a CALIBRATION-RECORD CHECKSUM at 0x304520 (the 6210 has the byte-identical
// gate at 0x30282C and passes it). It recomputes a calib checksum (r6 = 0x3042B4(), = 0x6D57 in
// our model) and compares it to stored EEPROM record 0x254 (= 0x7095); the mismatch clears verdict
// bit6 @0x30454A (~1.911M, BEFORE the DSP bit2-ack lands and independent of it). So this v5.00
// image's stored calibration checksum is inconsistent with its own calib data (cf. the 5110's tune
// checksum, but here in the IN-FLASH EEPROM partition). Resolving it (recompute record 0x254, or
// fix whatever calib input our model feeds 0x3042B4) is the 6250's remaining barrier — the DSP
// self-test transfer itself is complete and correct. Rests at CONTACT SERVICE until then.
//
// Flash layout scan: f0f0 param headers at 0x5FA000/0x5FC000 (the generic
// top-64K parameter blocks, same as the 6210) + one at 0x534000. The canonical partition map
// places the 6250 EEPROM/PMM at 0x5A0000..0x5FFFFF, containing those top parameter blocks.
//
// STATE (2026-07-14 first boot): detects and boots into the MMI to CONTACT SERVICE (the
// 6210-class resting state). Two barriers cleared on the way:
//   * a re-reset poll (0x4E7DC2: clear [0x20002] bits3+2, wait bit4-low) spun on a stale
//     synthesized status latched into RAM — fixed generically in mad2_bus.c (bit4 masked
//     low while the release bit is clear);
//   * with reg 0x0E = 0 the v5.00 boot classifies "no power-on cause" and powers straight
//     off (WDT=0 @1.4M) — unlike the 6210, which never reads the cause back. Fixed by
//     ccont_poweron_int below (3210-style).

#include "models/model.h"
#include "models/mad2_sigs.h"
#include "models/keylines_nsm_a.h"

const ModelProfile model_6250 = {
    .name = "6250",
    .description = "Nokia 6250 (NHM-3, MAD2, 4 MB, 96x60) — in-flash EEPROM",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00400000u,   // 4 MB
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        // Canonical 4 MB layout: EEPROM/PMM is 0x5A0000..0x5FFFFF.
        .eeprom_base = 0x005A0000u,
        .eeprom_size = 0x00060000u,
    },
    .lcd = {
        // 96x60 visible display (Nokia NHM-3 system module, page 20), PCD8544-compatible decode over the
        // MAD2 GENSIO offsets — carried from the 6210; verify controller/wiring at bring-up.
        .controller = LCD_PCD8544,
        .width = 96, .height = 60, .banks = 8,
        .pixel_aspect = 0.775f, // Estimated from two working NHM-3 displays.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        // 6210 keypad model carried over (shared MAD2 matrix keymap + DIR-aware scan +
        // IM_C source-decode). The 6250's own keymap table should be verified at bring-up.
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_8210,    // GUI visual layout (2 soft keys + send/end + vol)
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00625042, IMEI 490154206250013.
    .identity = {
        .msid   = { 0x83, 0x4E, 0xF9, 0xD1, 0xE5, 0xC9, 0xFC, 0x60, 0x26, 0x34, 0x2C, 0x94, 0xB0 },
        .imei14 = "49015420625001",
    },
    .rom6_identity = 1,
    // Split controls, independently observed in an organic v5.00 boot trace:
    // I/O 0x20 bit3 and UIF_CTRL3_LED2 (I/O 0x33 bit5).
    .led = { .lcd_rgb = 0x55C955, .kbd_rgb = 0x55C955,
             .lcd_mask = 0x08, .kbd_mask = 0x20 },
    .battery = {
        // SM4v15 A-2, direct CHAPS sense and CHARLIM on PCMIO.
        .vbatt = 0x260, .bsi = 0x1EE, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_PCMIO,
        .pack = DCT3_BATTERY_PACK_BLL2,
    },
    .audio_connector = DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM,
    .asic = {
        .irq_sources = 8,
        .hookdet_mask = 0x02,
        .headdet_mask = 0x04,
        // DSP release/ready model carried from the 6210 v5.56 RE (release bit2, poll bit4,
        // status read-back 0x53). Same NPE-3/NHM-3 board family — verify if the v5.00 boot
        // spins at the DSP-release poll.
        .dsp_reset_running = 0x53,
        .dsp_release_mask  = 0x04,
    },
    // Power-on cause: UNLIKE the 6210 (which reads CCONT reg 0x0E once and never uses it),
    // the 6250 v5.00 boot classifies the power-on reason and does a CLEAN POWER-OFF (WDT=0
    // @1.4M) when reg 0x0E reads 0 — the 3210-style "no valid power-on cause" path. Latch
    // bit1 ("powered on by PWR key") at cold reset, as on the 3210 (a cold boot = the user
    // holding PWR).
    .ccont_poweron_int = 0x02,
    .fw = {
        // HW-fixed MAD2 HPI mailbox / MDIRCV (shared across MAD2 DCT3).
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
        // verdict 0x17FD15 — the 6210 v5.56 gate sig does NOT match v5.00, so the gate was
        // re-located by scanning for its exact SHAPE (`ldr rX,=LIT; ldrb r0,[rX]; lsr r0,#7;
        // bcs`, literal in RAM): unique MMI-ready-class hit at 0x306CF2 `ldr r4,=0x17FD15`,
        // with the identical strb-[r5,#10..] tail as the 6210's gate 0x30501A (verdict
        // 0x17FD99 there).
        // dsp_uploaded = 0x16E474 — the self-test result flag, LIKE-FOR-LIKE with the 6210's
        // 0x16FFE4 (RE'd 2026-07-14; gen_sig of the 6210's self-test-pass leaf 0x4AFFB4 → 6250
        // 0x4C0F28 `ldr =0x16E474; ldrb; bx lr`, and setter 0x42A054 `ldr =0x16E474`). The shared
        // ROM-6 self-test responder drives it exactly as on the 6210: the block-
        // ack pump raises IRQ4 → firmware sets [0x16E474]=1 (gate-1) → responder posts the
        // group-0x74 sub-13 ack → handler clears verdict bit2 (gate-2) → standby.
        .verdict = 0x0017FD15u, .sim_gate = 0, .dsp_uploaded = 0x0016E474u,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        // Reset/reboot path: unlike the 6210 (v5.56-pinned constants), no v5.00 values are
        // RE'd yet — leave 0 and let the shared MAD2_SIGS resolve them (sigdump shows misses).
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0,
        .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // mmi_serving_state: NHM-3 serving lattice (base 0x16E17C +29 —
        // same 0x80 convention as the 5210/6210, drifted by one). SIM-vs-noSIM
        // differential @60M: +29 reads 0x80 with SIM (0x02 without), +27 reads
        // 00/01. Writer @0x2E415E (mov#128; strb +29) fires camp-grade @37.1M
        // + @45.5M behind the PLMN-carrying op=0x80 MDI receive. MMI6250 sig
        // re-derives per build (single-hit v5.00 @0x2E4130).
        .mmi_serving_state = 0x0016E199u, .mmi_state = 0x0016E197u,
        .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI6250,   // NHM-3 serving lattice (base +29/+27)
    .n_sigs2 = MAD2_N_SIGS_MMI6250,
    .boot = {
        },
    .ident = {
        .match = "NHM-3",
        .flash_size = 0x00400000u,
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // NHM-3 service/troubleshooting material identifies the HAGAR RF can.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
    // Repair this v5.00 library image's inconsistent RF-calibration checksum: the self-test at
    // 0x304520 recomputes sum(EEPROM calib 0x120..0x133) = 0x6D57 and compares it to the stored
    // checksum record (EEPROM offset 0x254) = 0x7095 — mismatch clears verdict bit6. The FFS entry
    // {0x0254, 0x7095} lives at flash 0x5FAAEC; write the correct sum into its value halfword
    // (flash 0x5FAAEE) so a factory-consistent calibration passes. See model.h calib_cksum_*.
    .calib_cksum_off = 0x005FAAEEu,
    .calib_cksum_val = 0x6D57u,
};
