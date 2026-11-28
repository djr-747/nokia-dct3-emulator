// Nokia 3310 model profile. Captures the constants the platform + shells used to
// hardcode (see git history of src/mad2/mad2.c, src/web/main.c, tools/boot_trace.c).
// This is the reference profile; behaviour must stay identical to pre-refactor.

#include "models/model.h"
#include "models/mad2_sigs.h"   // shared MAD2 RTOS firmware-address signatures

// 3310 keypad matrix (Family B). (row,col) verified against the firmware keymap table
// 0x32E718 + the long-standing GUI/web mapping; PWR is special-scan col 1. The 3310
// has Menu (left) + Names/C (right) rather than two soft keys + send/end.
static const KeyLine keylines_3310[] = {
    {KK_1,1,2,0}, {KK_2,1,3,0}, {KK_3,4,1,0},
    {KK_4,2,4,0}, {KK_5,2,3,0}, {KK_6,2,2,0},
    {KK_7,3,4,0}, {KK_8,3,3,0}, {KK_9,3,2,0},
    {KK_STAR,4,4,0}, {KK_0,0,2,0}, {KK_HASH,4,2,0},
    {KK_SOFT1,4,3,0},   // "Menu"
    {KK_SOFT2,0,4,0},   // "Names" / C (clear)
    {KK_UP,0,1,0}, {KK_DOWN,1,1,0},
    {KK_PWR,0,0,0x02},  // special-scan
};

const ModelProfile model_3310 = {
    .name = "3310",
    .description = "Nokia 3310 (NHM-5, MAD2, PCD8544 84x48)",
    .flash_pins = { .vpp_port = 0x33, .vpp_mask = 0x01 }, // MADos flashvpp=0
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00200000u,   // 2 MB
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        .eeprom_base = 0x003D0000u,   // NVRAM/EEPROM partition (MCU+PPM below)
        .eeprom_size = 0x00030000u,   // 0x3D0000..0x400000
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = 0x02,   // power key = special-scan column 1
        .family  = KP_FAMILY_3310,    // Family B: Menu/Names(C), up/down, digits
        .lines   = keylines_3310,
        .n_lines = (int)(sizeof(keylines_3310) / sizeof(keylines_3310[0])),
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00331042, IMEI 490154203310018.
    .identity = {
        .msid   = { 0x83, 0xFE, 0x93, 0xA2, 0x8E, 0x7F, 0x04, 0x0B, 0xE2, 0x4A, 0x9B, 0xD4, 0xA5 },
        .imei14 = "49015420331001",
    },
    .rom6_identity = 1,
    .battery = {
        // Must sit in a narrow wedge-clean window: <=0x210 enters the firmware's
        // low-battery path which corrupts the soft-timer queue (head [0x11182C])
        // ~570M steps in and wedges the CPU at a garbage PC; >=0x228 scales (coeff
        // ~1.008, offset ~0 — vbatt scaler 0x2D727C) above the "battery full"
        // threshold (>556) where TASK_17_CHARGE asserts 0x5C0A. 0x220 is below
        // "full" (charger animates the bars) yet clear of the low-battery wedge.
        // The wide-open root fix is real EEPROM vbatt calibration (Tune 0x0205).
        //
        // vbatt stays at the wedge-clean 0x220: A/B'd on a long native run, 0x2C0
        // scales to ~0x2C5 (>556) and trips the charge/broker-fault assert chain
        // (BROKER_FAULT_NOTIFIER 0x2D724C → code 0x5B06 → reason-5 reset ~28M cyc),
        // even with no charger. 0x220 runs clean. BSI restored to the original 0x100
        // (recognised-pack battery-type path) — the combination that gave the early
        // emu its healthy full-battery boot without the assert.
        .vbatt = 0x220,
        .bsi   = 0x100,   // recognised pack (<=284 passes the battery-type check)
        .temp  = 0x200,   // room temp (in the charge window)
        .charger = 0x000, // no charger connected
    },
    .asic = {
        .irq_sources = 8,
        .asic_version = 0xA1,   // MAD2 ASIC version @0x20000 — real-HW confirmed
        .dsp_reset_running = 0x53,  // I/O 0x20002 read-back after DSP release — real-HW
    },
    .fw = {
        // Boot/self-test scratch (per-build; signatures may override).
        .verdict      = 0x0011FF15u,
        .sim_gate     = 0x0011FD1Bu,
        .dsp_uploaded = 0x0011038Cu,
        // DSP shared-RAM mailbox / MDIRCV queue (HPI layout).
        .cobba        = 0x000100E0u,
        .dsp_cb_req   = 0x000100E2u,
        .dsp_cb_reply = 0x000100E4u,
        .dsp_mbox0    = 0x000100FEu,
        .dsp_mbox1    = 0x00010100u,
        .mdircv_q     = 0x00010100u,
        .mdircv_head  = 0x000101CAu,
        .mdircv_tail  = 0x000101C8u,
        .mdisnd_q     = 0x00010000u,    // MCU->DSP request queue (memlog-pinned 2026-07-15)
        .mdisnd_tail  = 0x000100A4u,    // write ptr the MDISND enqueue (0x2BAC04) bumps
        // Shell-side helpers.
        .get_string    = 0x002BBFACu,   // v6.39
        .w_get_string  = 0x002BBCB8u,   // v6.39
        // FuBu v6.39
        // FuBu v6.39
        // Reset/reboot path — sig-first; fallbacks pinned to 3310 v5.79.
        // and the REBOOT_PAT signature (mad2_sigs.c).
        .reboot_fn     = 0x002EEBAEu,
        .reboot_reason = 0x0011FF94u,
        .reboot_save   = 0x0011FF88u,
        .fatal_handler = 0x002F0BA4u,
        .assert_log    = 0x002EDD4Au,
        .reason_setter = 0x002E0ED8u,
        .malloc_fail   = 0x00299B26u,   // blocking-allocator NULL-return / block-retry PC
        // Task-14 cancel state (READ-ONLY by the DSP keep-alive; sig-first via STATE_FANOUT).
        .task14_state  = 0x0010AE61u,   // task-14 state byte ([0x10AE58]+9)
        .task14_status = 0x0010B1FCu,   // per-state status table base
        // Serving cell = GU2_LOGGED_INTO_NETWORK (tools/symbols/3310-v579 overlay):
        // the CALL_STATUS publisher sets it to 1 at camp (RAMWATCH 00->01
        // @~29.5M HLE on v5.79 + both v6.39 files incl. run's FuBu3310 (PPM B);
        // value table is flash-resident constants,
        // and 17 firmware call-path sites read-guard on it). The MMCAMP sig
        // (sigs3) re-derives the CALL_STATUS base per build +0x51; both known
        // builds share base 0x11FCB8. The stricter LU-complete flag
        // GU2_MM_REGISTERED_FLAG [0x11FF1F] (MMFLAG sig) is NOT observed set
        // in-emu through 250M (LU doesn't complete) — it stays the cosim-grade
        // signal; the gate uses the camp-grade one.
        .mmi_serving_state = 0x0011FD09u, .mmi_state = 0, .mmi_serving_value = 1,
    },
    .sigs = MAD2_SIGS,            // shared MAD2 RTOS signatures (src/models/mad2_sigs.c)
    .n_sigs = MAD2_N_SIGS,
    // Table ORDER matters here (first-hit-wins per field): sigs2 MMCAMP resolves
    // mmi_serving_state to the camp-grade cell; sigs3's MMFLAG entry for the same
    // field is then skipped, keeping the dormant LU flag out of the gate while its
    // verdict/dsp_uploaded entries still resolve.
    .sigs2 = MAD2_SIGS_MMCAMP,      // camp-publisher serving cell (per-build CALL_STATUS base +0x0B)
    .n_sigs2 = MAD2_N_SIGS_MMCAMP,
    .sigs3 = MAD2_SIGS_3310,      // NHM-5 verdict + dsp_uploaded + MM-flag self-heal (per-build RAM cells)
    .n_sigs3 = MAD2_N_SIGS_3310,
    .boot = {
        // web default ("FAID Pass" on)
    },
    .ident = {
        .match = "NHM-5",            // 3310 product code (present in the dump)
        // Pin to 2 MB: the 3310 is always a 2 MB dump, and the string alone already
        // disambiguates from the 2 MB 8850. The size guard stops a 4 MB image that also
        // carries the NHM-5 code (cooked 3330-class builds, e.g. the "10.01n" ToolKit
        // image) from matching the 2 MB 3310 here — those fall through to the 3330.
        .flash_size = 0x00200000u,   // 2 MB
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    /* A1 image binding: ROM6 is shared across compatible handsets; the
     * acquisition provenance in the catalog is 8210, not a handset lock. */
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // ROM6 DSP: OVLY DARAM window ends at 0x2000 (bench razor edge
    // 0x1FFF->0x2000=F074; [0x2000,0x2800) is mask ROM — see model.h).
    .dsp_ovly_end = 0x2000u,
    // Bulk-upload window is aliased 0x1000 high like the 3210/8210 (measured:
    // loader1 lands at MCU 0x11E00; folded back by c54x_hpi_norm).
    .dsp_hpi_alias_base = 0x00011000u,
    // ROM6 DSP is C542-class single-page (fetch ignores XPC; far CALLs push
    // PC-only — see model.h).
    .dsp_c542 = 1,
    // Pre-boot identity block: the 0x38-byte record set at EEPROM + 0x26
    // (file 0x1D0026 on the 2 MB image). Measured off the Factory Reset dump.
    .rom6_identity_off = 0x26u,
};
