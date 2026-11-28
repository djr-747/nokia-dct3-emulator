// Nokia 5510 model profile — SCAFFOLD (bring-up in progress).
//
// Built "4 MB 3310-based": the boot/platform scaffold reuses the 3310 HW base
// (84x48 PCD8544 LCD) with the 5510's own 4 MB memory map. NB the real
// 5510 hardware is physically unusual for a DCT3 — a landscape "music" phone with a full
// QWERTY keyboard and a wide display — so the LCD geometry is the 3310 scaffold, NOT the
// 5510's true panel; it does not gate boot (refine the LCD wiring once it renders).
// The KEYMAP is done (keymap.c): MAD2 matrix proven PWR-only, all 54 other physical
// keys delivered via the EXT-UI daughterboard bridge (KP_FAMILY_5510).
//
// Firmware on hand: firmware/Nokia 5510 NPM-5 v3.50 A.fls and v3.53 A.fls (both flat
// 4 MB .fls). Header @0x1FC: "V 03.50 / NPM-5" (and v3.53). The "NPM-5" + 4 MB ident
// serves both builds; the sigs resolve each build's own addresses.
//
// Memory map:, 5510 row (4 MB) — CONFIRMED against the
// WinTesla FIASCO block addresses (npm5nx03.500 MCU 0x200000..0x44BC00; npm5nx03.50a PPM
// 0x490000..0x550000) AND the assembled image (PPM\0 header @0x490000; 0x550000 = 0xFF):
//   MCU 0x200000-0x48FFFF   PPM 0x490000-0x54FFFF   EEPROM 0x550000-0x5FFFFF
// (Same partition layout as the 3330.)

#include "models/model.h"
#include "models/mad2_sigs.h"   // shared MAD2 RTOS firmware-address signatures
#include "hw/extui/extui.h"  // EXT-UI daughterboard MBUS peer (bus glue)

// 5510 keymap (matrix lines + daughterboard rawkey table) lives in
// src/models/5510/keymap.c (same fwpurity home, separately linkable so the
// regression test pins the real tables). Matrix: PWR-only (col 1); every
// other line is a bridge placeholder decoding 62/none — see keymap.c.
#include "models/5510/keymap.h"

// Authorized EXT-UI [0]=30 shim — CMT firmware address candidates (see
// src/hw/extui/extui.h for the layout). This profile is the fwpurity-
// sanctioned home for these literals; src/hw/extui/extui.c reaches them via
// extern. Index 0 = v3.53, 1 = v3.50.
const uint32_t extui_shim_state[EXTUI_SHIM_NCAND] = { 0x11CDD8u, 0x11CACCu };
const uint32_t extui_shim_framebuf[EXTUI_SHIM_NCAND] = { 0x11CDE4u, 0x11CAD8u };
const uint32_t extui_shim_st1flag[EXTUI_SHIM_NCAND] = { 0x125C2Au, 0x1257AEu };
// MCU version header ("V 03.5X") base; shim_build selects the v3.50 flag.
const uint32_t extui_mcu_version_base = 0x2001FCu;

const ModelProfile model_5510 = {
    .name = "5510",
    .description = "Nokia 5510 (NPM-5, MAD2, 4 MB) — 3310-based scaffold (LCD/keypad TBD)",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00400000u,   // 4 MB
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        // 5510 (4 MB): EEPROM 0x550000-0x5FFFFF (CONFIRMED — PPM ends 0x550000; same as 3330).
        .eeprom_base = 0x00550000u,
        .eeprom_size = 0x000B0000u,   // 0x550000..0x600000
        // param_base/param_block_size left 0: generic MAD2 top-boot default
        // (top 64 KB = 8x 8 KB parameter blocks) at 0x5F0000..0x600000.
    },
    .lcd = {
        // 3310 scaffold geometry (84x48 PCD8544). The real 5510 panel is wider/landscape
        // — UNVERIFIED; refine once it renders. ctrl_* stay 0 (controller == visible here).
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = 0x02,   // PWR special bit1 (3310 mechanism, assumed)
        .family  = KP_FAMILY_5510,    // full-QWERTY board (see keymap.c)
        .lines   = keylines_5510,
        .n_lines = KEYLINES_5510_N,
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00551042, IMEI 490154205510011.
    .identity = {
        .msid   = { 0x83, 0x90, 0x7A, 0xEA, 0xCC, 0xAE, 0xFD, 0xDA, 0xCD, 0xD3, 0x87, 0xDE, 0x51 },
        .imei14 = "49015420551001",
    },
    .rom6_identity = 1,
    .battery = {
        // BLB-2 Li-ion pack (NOT the 3310 NiMH BMC-3). BSI 0x100 sits in the 5510's
        // window [218,270] (deciders 0x335B74/0x39175C) — keep. Temp MUST read <348:
        // with the 3310 scaffold 0x200=512 the MMI aux decider 0x335B74 returns 0 @
        // ~54.9M, posting RTOS (task 1, msg 7) -> task-B INIT -> 2nd-loop barrier
        // drain -> msg 116 -> WDT=0 power-off @55.57M. 0x140 is the BLB-2-family
        // mid-window temp (5210/8210/8850 precedent) and lands centered in the
        // 5510's own temp window [307,348) (decider 0x39175C); real 5510s (which
        // don't power off ~11s after boot) necessarily read in-window.
        .vbatt = 0x220, .bsi = 0x100, .temp = 0x140, .charger = 0x000,
    },
    .asic = {
        .irq_sources = 8,           // MAD2 default
        .asic_version = 0,          // -> read falls through to RAM (verify for 5510)
        // DSP-release quirk UNKNOWN. Start at the 3310 defaults (bit0 release). If boot
        // hangs in a pre-LCD spin polling [0x20002] (like the 3410's bit4 wait), RE the
        // release RMW and set the mask — see the 3410 bring-up §5 method.
        .dsp_reset_running = 0,
        .dsp_release_mask  = 0,     // 0 -> mad2 default 0x01 (bit0), like the 3310
    },
    // Power-on cause: the v3.5x boot power classifier (case-10 @0x391716) reads CCONT
    // reg 0x0E after the ADC/keypad gates and does a CLEAN POWER-OFF (WDT=0 @3.0M,
    // [0x1267E0]=0 -> REBOOT_FN(0)) when it reads 0 — the 3210/6250-style "no valid
    // power-on cause" path. Latch bit1 ("powered on by PWR key") at cold reset; a
    // Cold boot starts with the power key held.
    .ccont_poweron_int = 0x02,
    .fw = {
        // DSP shared-RAM mailbox / MDIRCV queue (MAD2 HPI layout, shared across DCT3).
        .cobba        = 0x000100E0u,
        .dsp_cb_req   = 0x000100E2u,
        .dsp_cb_reply = 0x000100E4u,
        .dsp_mbox0    = 0x000100FEu,
        .dsp_mbox1    = 0x00010100u,
        .mdircv_q     = 0x00010100u,
        .mdircv_head  = 0x000101CAu,
        .mdircv_tail  = 0x000101C8u,
        .mdisnd_q     = 0x00010000u,    // MCU->DSP request queue (HPI layout-invariant; see 3310)
        .mdisnd_tail  = 0x000100A4u,    // base/tail verified (init + group-0x05 records decode); the
        // 0x70 self-test stream is never reached — 5510 bring-up stalls earlier (verdict/dsp_uploaded also un-RE'd)
        // Per-build scratch/reset addresses UNKNOWN for v3.50/v3.53. 0 = unresolved; the
        // shared MAD2 sigs locate what they can over the 5510's own flash region. The
        // boot-critical ones (dsp_uploaded, verdict) must be RE'd per-build (3310 values
        // do NOT transfer — the early RAM-init clobbers them; see 3410 bring-up §8.3).
        .verdict = 0, .sim_gate = 0, .dsp_uploaded = 0,
        .get_string = 0, .w_get_string = 0, .dsp_boot_status = 0, .dsp_boot_ready = 0,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // v3.50/v3.53 use the exact MMI52 serving lattice: state = base+0x1C,
        // serving = base+0x1E, and 0x80 means registered.  Keep zero RAM
        // addresses here; the passive signature resolver fills them per image.
        .mmi_serving_state = 0, .mmi_state = 0, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,
    .n_sigs = MAD2_N_SIGS,
    // The existing MMI52 table has the exact v3.50/v3.53 semantics and addends
    // (+0x1E serving / +0x1C state); resolution still fails closed on a miss.
    .sigs2 = MAD2_SIGS_MMI5210,
    .n_sigs2 = MAD2_N_SIGS_MMI5210,
    .boot = {
        // mirror 3310 web default
    },
    .ident = {
        .match = "NPM-5",            // 5510 product code (0x1FC version header)
        .flash_size = 0x00400000u,   // 4 MB — with NPM-5, unambiguous (serves v3.50 + v3.53)
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    // NPM-5 technical/troubleshooting evidence names HAGAR and its serial bus.
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
    .bus = &extui_bus_ops,          // EXT-UI daughterboard MBUS peer (snoop+pump only)
};
