// Nokia 3315 model profile. A 3310 variant (NHM-5, MAD2, PCD8544 84x48):
// same MCU firmware as the 3310 v5.79, told apart by programmed EEPROM content
// (firmware/3315/NHM-5/nvram/, loaded via the EEPROM= knob over the shared
// 3310 image — the 3310's own virgin blob is blank 0xFF while the 3315 blob
// carries the programmed identity/calibration records). Every other constant
// is the 3310's; keep the two profiles in lockstep except .name/.description,
// .identity and .ident below.

#include "models/model.h"
#include "models/mad2_sigs.h"   // shared MAD2 RTOS firmware-address signatures

// 3315 keypad matrix — same Family B part as the 3310 (Menu/Names(C), up/down,
// digits; PWR is special-scan col 1).
static const KeyLine keylines_3315[] = {
    {KK_1,1,2,0}, {KK_2,1,3,0}, {KK_3,4,1,0},
    {KK_4,2,4,0}, {KK_5,2,3,0}, {KK_6,2,2,0},
    {KK_7,3,4,0}, {KK_8,3,3,0}, {KK_9,3,2,0},
    {KK_STAR,4,4,0}, {KK_0,0,2,0}, {KK_HASH,4,2,0},
    {KK_SOFT1,4,3,0},   // "Menu"
    {KK_SOFT2,0,4,0},   // "Names" / C (clear)
    {KK_UP,0,1,0}, {KK_DOWN,1,1,0},
    {KK_PWR,0,0,0x02},  // special-scan
};

const ModelProfile model_3315 = {
    .name = "3315",
    .audio_connector = DCT3_AUDIO_CONNECTOR_NHM5_JANETTE, // Nokia UB4v12, A5-3/A5-4
    .description = "Nokia 3315 (NHM-5, MAD2, PCD8544 84x48) — 3310 variant, programmed EEPROM",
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
        .pixel_aspect = 13.0f / 16.0f,  // NHM-5 display estimate from the shared 84 x 48 3310 panel.
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = 0x02,   // power key = special-scan column 1
        .family  = KP_FAMILY_3310,    // Family B: Menu/Names(C), up/down, digits
        .lines   = keylines_3315,
        .n_lines = (int)(sizeof(keylines_3315) / sizeof(keylines_3315[0])),
    },
    // Factory identity — MINTED, pinned; see tools/dct3_identity.py and
    //. COBBA s/n 00331542, IMEI 490154203315017.
    .identity = {
        .msid   = { 0x83, 0x58, 0xAB, 0x15, 0x05, 0x2F, 0xC4, 0xBD, 0x9B, 0x77, 0x8D, 0x07, 0x63 },
        .imei14 = "49015420331501",
    },
    .rom6_identity = 1,
    .battery = {
        // BMC-3 NiMH. The calibrated BSI selects approximately 900 mAh.
        .vbatt = 0x244, .bsi = 0x045, .temp = 0x200, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_NHM5,
        .pack = DCT3_BATTERY_PACK_BMC3,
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
        // Reset/reboot path — sig-first; fallbacks pinned to 3310 v5.79, the exact
        // firmware the 3315 runs (shared image; see firmware/3315/NHM-5/v5.79/NOTE.md).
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
        // same firmware, same cell as the 3310.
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
        // The 3315 runs the 3310's firmware, so a whole-image detect sees the
        // same NHM-5 code and 2 MB size and first-matches the 3310 profile.
        // The 3315 profile is selected explicitly (MODEL=3315, wired by ./run);
        // auto-detect of a 3315-programmed image stays 3310 — behaviourally
        // identical except the provisioned identity below.
        .match = "NHM-5",
        .flash_size = 0x00200000u,   // 2 MB
    },
    .dsp = &mad2_dsp_rom6,           // ROM-6 faithful engine (src/mad2/dsp/dsp_rom6.c)
    /* A1 image binding: ROM6 is shared across compatible handsets; the
     * acquisition provenance in the catalog is 8210, not a handset lock. */
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    // Same NHM-5 receiver and power measurement routine as the 3310.
    .rf_offchannel_noise = 1,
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
