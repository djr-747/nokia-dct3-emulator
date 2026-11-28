// Nokia 6210 model profile — NPE-3, a 4 MB MAD2 DCT3 (2000). NOT an NSM/Family-A phone: the 6210
// is its own design that STRADDLES the 5110 and the 3310. From the 3310 side it
// is ROM-6 DSP (in-flash generation — confirmed by DSP-block F073-target finger-
// print) with an in-flash EEPROM partition (NOT the 5110/6110 external serial EEPROM). From the
// 5110 side it shares the SAME battery A/D window {0x2C0,0x150,0x140,0x000}. The 96x65 graphic
// display is the larger screen (3410/7110 class). MAD2_SIGS resolves the per-build v5.56 addresses
// over the 6210 flash. (The 4 MB memory-map skeleton was seeded from the 5210 bring-up template,
// but the 6210 is a distinct phone — do not treat shared tables below as an NSM-family designation.)
//
// STATE: first bring-up. verdict 0x17FD99 located by gen_sig of the 5110 MMI-ready gate
// (0x231150 → 6210 0x305010, 90% fuzzy; gate 0x30501A `ldr =0x17FD99`). The 5210/6210 self-test
// gates verdict bit6 on an EEPROM-RECORD comparison (not the HPI mailbox), so the in-flash EEPROM
// partition (eeprom_base) + the self-test record reads matter — expect a 5210-style CONTACT SERVICE
// pass needing the right partition + dsp_uploaded. The canonical flash map places EEPROM at 0x5A0000.

#include "models/model.h"
#include "models/mad2_sigs.h"
#include "models/keylines_nsm_a.h"

const ModelProfile model_6210 = {
    .name = "6210",
    .description = "Nokia 6210 (NPE-3, MAD2, 4 MB, 96x65) — in-flash EEPROM",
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
        // 96x65 graphic display (same larger screen class as the 3410/7110). PCD8544-
        // compatible decode (as the 3410) over the MAD2 GENSIO offsets. Verify controller/wiring.
        .controller = LCD_PCD8544,
        .width = 96, .height = 65, .banks = 9,
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        // Keypad (row,col) decode is firmware-VERIFIED v5.56, NOT an NSM-family
        // assumption: the 6210 KEYMAP_NORM table @0x2869B8 (decode fn 0x4FACFA, raw=row*5+col) is
        // byte-identical in content to the shared MAD2 matrix keymap, so the 6210 reuses that
        // (row,col) table — this is shared MAD2 keypad silicon decode, not a product-family tag.
        // Scan = DIR_AWARE: RAW_READ 0x4F84C8 writes DIR 0xE0 to I/O 0xA8, reads col 0x2A, isolates
        // the active row. uif_irq=1: the ISR saves/acks IM_C (I/O 0x6B) — the source-decode hallmark.
        // The Navi-roller is a separate rotary encoder (not in the matrix) — KK_WHEEL_* unmapped.
        // power_special_cols: the firmware SPEC table @0x2869D4 decodes POWER (0x0D) at special-scan
        // bit4 (raw 0x84 → mask 0x10). Kept at 0x02 (the 5110/3310 neighbour value) because cold
        // power-on is driven by the reason chain, NOT this special-scan, so 0x02 is not load-bearing;
        // 0x10 is the strictly-faithful mask if the held-power special-scan path is ever exercised.
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_8210,    // GUI visual layout only (2 soft keys + send/end + vol present)
        .lines   = keylines_nsm_a,    // shared MAD2 (row,col) table — content == 6210 KEYMAP_NORM
        .n_lines = (int)(sizeof(keylines_nsm_a) / sizeof(keylines_nsm_a[0])),
        .scan = KP_SCAN_DIR_AWARE,
        .uif_irq = 1,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00621042, IMEI 490154206210017.
    .identity = {
        .msid   = { 0x83, 0xCF, 0xA2, 0xAB, 0x53, 0xB3, 0x48, 0x19, 0x6A, 0xDE, 0x07, 0x66, 0x10 },
        .imei14 = "49015420621001",
    },
    .rom6_identity = 1,
    // Split controls, observed in an organic v5.56 boot trace: I/O 0x20 bit3
    // and UIF_CTRL3_LED2 (I/O 0x33 bit5) are written independently.
    .led = { .lcd_rgb = 0x55C955, .kbd_rgb = 0x55C955,
             .lcd_mask = 0x08, .kbd_mask = 0x20 },
    .battery = {
        // CCONT A/D — STANDARD MAD2 wiring (VERIFIED v5.56, 2026-06-20): the per-quantity
        // channel-map table at flash 0x2869DC = {00 04 05 06 07 03 01 02} is byte-identical to
        // the 3310's (0x32E73C) → VBATT=ch2, BSI=ch3, BTEMP=ch4, VCHAR=ch5; m->adc[] indexed by
        // that convention. NOT the 3210 oddball, so adc_route stays all-zero (identity). A/D
        // dispatcher 0x4F3962, channel reader 0x504100 (builds reg-0 select (ch<<4)|8). Values
        // sit cleanly inside every v5.56 accept window (60M clean boot, no batt/charge/temp assert):
        //   VBATT 0x2C0 — scaler 0x4B0094; scaled-value validity window [0x708..0x157C] @0x3D72A8
        //   BSI   0x150 — battery-type window [0x13E..0x172] @0x4DD296/0x4DD2A4 (classifier 0x4DD24A)
        //   BTEMP 0x140 — accept (<50 || [0x134..0x15D)) @0x4DD2AE/0x4DD2BC/0x4DD2CA; 0x140 in range
        //   VCHAR 0x000 — charger-present gate 0x4F26F2 (cmp #100; bgt) → 0<100 = no charger
        .vbatt = 0x2C0, .bsi = 0x150, .temp = 0x140, .charger = 0x000,
    },
    .asic = {
        .irq_sources = 8,
        // I/O 0x20002 (DSP reset ctrl): v5.56 boot releases the DSP at 0x4DC0E8 by writing
        // 0x40 then 0x44 (bit6, then bit2) and then polls bit4 for DSP-ready (lsr #5; bcc).
        // Same MAD2 ASIC family as the 3310 -> real-HW status read-back 0x53 (bit4 set). The
        // release bit here is bit2 (0x04 — the last bit set before the poll), NOT the 3310's
        // bit0. Without this the boot spins forever reading 0x44 at 0x4DC0FA. asic_version
        // left 0 (RAM fallthrough) pending a real-HW 0x20000 capture.
        .dsp_reset_running = 0x53,
        .dsp_release_mask  = 0x04,
    },
    // Power-on reason: ccont_poweron_int stays UNSET (0). The 6210 is 5210-class (keypad-driven
    // power-on reason), NOT a 3210-style CCONT-PWRONX oddball. VERIFIED v5.56: over a
    // full boot, CCONT reg 0x0E is read exactly once (-> 0x00) at 0x4EC7C4, and only as part of the
    // generic register-snapshot loop (stores into [0x1742EC+reg]); the result [0x1742FA] is never
    // read back, so there is no PWRONX power-off classifier (contrast 3210 0x2AF0AE). Boots cleanly
    // with reg0E=0 — no power-straight-off risk.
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
        // verdict 0x17FD99 — gen_sig of the 5110 MMI-ready gate → 6210 0x30501A `ldr =0x17FD99`
        // (90% fuzzy). dsp_uploaded = 0x16FFE4 — RE'd 2026-07-14 via the 7110/sibling pattern
        // (7110 [0x167030], 2100 [0x10EC50], 3410 [0x12BA10], 5210 [0x13B528]): the self-test
        // result byte the first verdict gate reads. Gate-1 0x4AFFB4 returns [0x16FFE4]; verdict
        // bit6 is KEPT iff it is 1 (0x3027F2). The shared dsp_default IRQ4 block-ack pump sets it,
        // so wiring it here advances the verdict 40→C0→C4 (bit6 survives gate-1, was C0→80 before).
        // REMAINING = gate-2 (self-test-complete): 0x3058DE does `lsr #3` -> carry = verdict BIT2,
        // and a SET bit2 FAILs (clears bit6, C4→84 @9.26M) — the IDENTICAL bit2 sequencer the 7110
        // has at 0x310D5A. On the 7110 the DSP clears bit2 by posting a group-0x74 sub-13
        // self-test-complete ack (src/models/7110/dsp_7110.c handler 0x30E0EA `and #0xFB`). The
        // 6210 (ROM-6) needs the DSP engine to post the equivalent
        // bit2-clearing ack — its cmd-13/self-test-complete handler is the open RE item. Until
        // then the 6210 still rests at CONTACT SERVICE, one gate further along than before.
        .verdict = 0x0017FD99u, .sim_gate = 0, .dsp_uploaded = 0x0016FFE4u,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        // Reset/reboot path — all six resolve via the shared MAD2_SIGS for v5.56 (VERIFIED
        // 2026-06-20: sig-resolved AND disasm-confirmed). Pinned here as documented fallbacks
        // (matching the 3310 profile) so the values are explicit if a future build shifts a sig.
        //   reboot_fn 0x50096A   — universal reboot entry; at 0x500996 strb reason -> [0x17FE48],
        //                          then [0x20001]|=4 (MCU reset edge); b .
        //   fatal_handler 0x5076D4 (ARM) — ldr =0x17FE3C; stmia {LR,SPSR,CPSR} (the 3-word save)
        //   reason_setter 0x4B0424 — canonical 3-insn staged-reason setter (strb r0,[=0x17FE48])
        .reboot_fn = 0x0050096Au, .reboot_reason = 0x0017FE48u, .reboot_save = 0x0017FE3Cu,
        .fatal_handler = 0x005076D4u, .assert_log = 0x004FB12Eu, .reason_setter = 0x004B0424u,
        .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // mmi_serving_state: NSM/NPE serving lattice (base 0x16FE18 +30 —
        // same 0x80 convention as the 5210). SIM-vs-noSIM differential @60M:
        // +30 reads 0x80 with SIM (0x02 without), +28 reads 00/01. Writer
        // @0x2E2E0E (mov#128; strb +30) fires camp-grade @36.0M + @45.4M,
        // gated behind the PLMN-carrying op=0x80 DSP->MCU MDI receive
        // (34.9M/35.0M/36.0M). MMI5210 sig re-derives per build (single-hit
        // v5.56 @0x2E2DE0). The 0x30EE50 [r4+45] BIT7 publisher stays a
        // secondary lead (r4 is a runtime arg).
        .mmi_serving_state = 0x0016FE36u, .mmi_state = 0x0016FE34u,
        .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI5210,   // NSM/NPE serving lattice (base +30/+28)
    .n_sigs2 = MAD2_N_SIGS_MMI5210,
    .boot = {
        },
    .ident = {
        .match = "NPE-3",
        .flash_size = 0x00400000u,
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // NPE-3 RF troubleshooting names Hagar N500 and its serial interface.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
};
