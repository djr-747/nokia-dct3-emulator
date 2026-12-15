// Nokia 8210 model profile — BOOTS TO STANDBY. NSM-3, 2 MB MAD2 candybar
// of the same NSM Family-A class as the 8850 (shared keypad matrix + BLB-2 battery
// window). 8210 v5.31 is the SAME build version as the 8850 v5.31, so the 8850 DSP
// sigs port exactly (verdict/dsp_uploaded/dsp_boot_status below). Firmware on hand:
// firmware/Nokia 8210 NSM-3 v5.31 A.fls (v5.11–v5.30 variants also present).
//
// EEPROM CAVEAT: the stock dump's DSP-calibration record carries a STALE stored checksum
// (logical 0x0254 = 0x7B26) that mismatches the firmware-computed checksum (0x77E2) -> the
// DSP self-test fails -> CONTACT SERVICE. This is NOT a blank EEPROM (the partition is
// populated) — only one checksum is stale. Boot the pre-fixed image
// `firmware/Nokia 8210 NSM-3 v5.31 A (EEPROM).fls` (signature-located CKFIX: framed journal
// header `08 f7 02 54`, stored BE u16 -> 0x77E2).

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared MAD2 RTOS firmware-address signatures
#define NSM_A_POWER_MASK 0x10  // The fifth special-table entry decodes POWER in this build.
#include "models/keylines_nsm_a.h" // NSM Family-A keypad matrix (shared with the 8850)

const ModelProfile model_8210 = {
    .name = "8210",
    .audio_connector = DCT3_AUDIO_CONNECTOR_RM7L_JANETTE, // RM7L sheets A-6/A-28.
    .description = "Nokia 8210 (NSM-3, MAD2, PCD8544 84x48) — boots to standby",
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
        // 84x48 PCD8544 — the de-facto DCT3 panel. (No x_mirror: only the 5210's
        // panel has reversed segment order among this family.)
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 0.773f, // Shared 9490366 LCD module, Nokia NSM-2/3 & NSB-6 repair guide.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        // NSM Family-A keypad, shared with the 8850. 8210 is a candybar (no slide).
        .power_special_cols = NSM_A_POWER_MASK,
        .family  = KP_FAMILY_8210,
        .lines   = keylines_nsm_a,
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00821042, IMEI 490154208210015.
    .identity = {
        .msid   = { 0x83, 0xAA, 0xE4, 0xBC, 0x2A, 0xB1, 0x35, 0xC7, 0xCE, 0x2B, 0x60, 0xF3, 0xB6 },
        .imei14 = "49015420821001",
    },
    .rom6_identity = 1,
    .battery = {
        // BLB-2, nominal 68 kΩ BSI. ADC codes include the board calibration.
        .vbatt = 0x244, .bsi = 0x2F9, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENIO,
        .pack = DCT3_BATTERY_PACK_BLB2_650,
    },
    .ccont_poweron_int = 0x02, // The RM7L physical power key drives CCONT PWRONX.
    .asic = {
        .irq_sources = 16,   // NSM Family-A 16-source IRQ model (like the 8850)
        .asic_version = 0xA2,    // MAD2 rev 2 (DSP PROM + blocksets CMPM *(0x8F1),#0xA2)
    },
    .fw = {
        // Shared MAD2 HPI mailbox / MDIRCV queue layout (verify per build).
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
        // Per-build DSP scratch — RE'd from 8210 v5.31 (same build version as the 8850,
        // so the 8850 sigs port exactly). dsp_uploaded = 0x135774: the DSP-code-block-done
        // flag the IRQ4 ISR 0x2CB338 sets to 1 (at 0x2CB370, when reply reg [0x100E4]==0)
        // once the upload completes — ported from the 8850 ISR 0x2CB418 (exact sig match;
        // 8850 flag 0x135664). The shared mad2 DSP pump raises the block-ack IRQ4 only
        // while [dsp_uploaded]==0. verdict = 0x13FDE1 (DSP self-test / MMI-ready byte =
        // MMI_READY base 0x13FD78 + 0x69) — IDENTICAL address to the 8850 (the bit2-writer
        // 0x240B54 ported exactly from 8850 0x240B60; prologue r4=ldr=0x13FD78, r5=#0x69).
        // bit2(0x04)="DSP self-test pending"; the shared mad2 responder posts the group-0x74
        // reply + FIQ0 only while [verdict]&0x04 — without this it read m->mem[0], never
        // replied -> bit2 stayed pending -> CONTACT SERVICE.
        .verdict = 0x0013FDE1u, .sim_gate = 0, .dsp_uploaded = 0x00135774u,
        .get_string = 0, .w_get_string = 0, // DSP boot handshake (ported from 8850 v5.31 — same build): the startup launcher
        // 0x2CAC80 parks HPI mailbox slot [0x10004] at 0xFFFF and polls it (fn 0x2CAD46)
        // for a DSP ready/version reply of 5 or 6. Returning dsp_boot_ready lets the boot
        // upload the DSP code blocks (handshaked via dsp_mbox0/1), which writes dsp_cb_reply
        // -> the mad2 pump raises the block-ack IRQ4 -> ISR 0x2CB338 sets [dsp_uploaded]=1.
        // Without it the poll times out, no upload, dsp_uploaded stays 0 -> the verdict gate
        // 0x2F69A4 (reads [dsp_uploaded]) skips the DSP self-test -> CONTACT SERVICE.
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 6,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // mmi_serving_state: NSM-family serving lattice (base 0x136AEC +29 —
        // same writer shape as the 6250/8850, same prologue address @0x22524C).
        // SIM dump @60M: +29=02/+27=01 (unregistered). Live camp UNOBSERVED —
        // registration is identity-blocked (see 8850 note); 0x80 value by
        // sibling homology + entry-gate cmp#128. Fail-safe wiring (reads 02).
        // MMI6250 sig re-derives per build (single-hit v5.31-EEPROM @0x22524C).
        .mmi_serving_state = 0x00136B09u, .mmi_state = 0x00136B07u,
        .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI6250,   // NSM-family serving lattice (base +29/+27)
    .n_sigs2 = MAD2_N_SIGS_MMI6250,
    .boot = {
        },
    .ident = {
        .match = "NSM-3",            // 8210 product code (0x1FC header). NOTE: prefix of
        .flash_size = 0,             // "NSM-3D" (8250) — register 8250 BEFORE 8210. String-
                                     // only match (like 8850); NSM-3 is unique to 8210/8250.
    },
    // Provision the stale DSP-calibration checksum on load (the in-flash analog of the 5110
    // tune-checksum finalize; see model.h calib_cksum_*). The stock dump's framed journal
    // record `08 f7 02 54` (flash device addr 0x3E866C = file 0x1E866C) stores 0x7B26, but the
    // DSP self-test recomputes 0x77E2 over the calibration data and rejects the mismatch ->
    // CONTACT SERVICE. Writing the firmware-computed checksum makes the EEPROM factory-
    // consistent so the self-test passes ORGANICALLY (no fake verdict, no firmware-patch shim);
    // idempotent, and retires the need for the pre-fixed `(EEPROM)` image.
    .calib_cksum_off = 0x003E866Cu,
    .calib_cksum_val = 0x77E2u,
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    /* A1 image binding: the 8210 default is shared ROM6, while its verified
     * dual-ROM compatibility keeps a future ROM5 selection explicit. The
     * NSM-3 system-module manual locates its PLL in the HAGAR RF IC. */
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM5) |
                            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
    // 8210 DSP bulk-upload window is aliased +0x1000 like the 3210 (bisect-proven
    // load-bearing): the launcher computes loader1 dst as 0x10000+word*2, i.e. DSP
    // word 0xF00 -> MCU 0x11E00, while control/mailbox cells stay at 0x100xx. Without
    // this the upload strands in MCU RAM, the DSP never boots, and the version poll
    // 0x2CAD1E-38 times out -> dsp_uploaded stays 0. (NATIVE cosim only; see model.h.)
    .dsp_hpi_alias_base = 0x00011000u,
};
