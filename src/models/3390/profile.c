// Nokia 3390, NPB-1. The 2 MiB PCS handset has the 3310 front layout.
// NPB-1RB and NPB-1BB are separate products.
#include "models/model.h"
#include "models/mad2_sigs.h"

// NPB-1 v7.13, v7.14 and v7.16 decode 1 at row 1, column 4.
// The other position used by NHM-5 (1,2) is unassigned.
static const KeyLine keylines_3390[] = {
    {KK_1,1,4,0}, {KK_2,1,3,0}, {KK_3,4,1,0},
    {KK_4,2,4,0}, {KK_5,2,3,0}, {KK_6,2,2,0},
    {KK_7,3,4,0}, {KK_8,3,3,0}, {KK_9,3,2,0},
    {KK_STAR,4,4,0}, {KK_0,0,2,0}, {KK_HASH,4,2,0},
    {KK_SOFT1,4,3,0}, {KK_SOFT2,0,4,0},
    {KK_UP,0,1,0}, {KK_DOWN,1,1,0}, {KK_PWR,0,0,0x02},
};

const ModelProfile model_3390 = {
    .name = "3390",
    .description = "Nokia 3390 (NPB-1, PCS1900, 84x48)",
    .audio_connector = DCT3_AUDIO_CONNECTOR_NHM5_JANETTE,
    .flash_pins = { .vpp_port = 0x33, .vpp_mask = 0x01 },
    .mem = {
        .flash_base = 0x00200000u, .flash_size = 0x00200000u,
        .boot_entry = 0x00200040u,
        .io_lo = 0x00010000u, .io_hi = 0x00100000u,
        .mmio_base = 0x00020000u, .mmio_size = 0x00000100u,
        .eeprom_base = 0x003D0000u, .eeprom_size = 0x00030000u,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 13.0f / 16.0f,
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = 0x02, .family = KP_FAMILY_3310,
        .lines = keylines_3390,
        .n_lines = sizeof(keylines_3390) / sizeof(keylines_3390[0]),
    },
    // Synthetic factory identity for the blank NPB-1 EEPROM.
    .identity = {
        .msid   = { 0x83, 0xB5, 0xE0, 0x36, 0x11, 0xE0, 0x02, 0xA2, 0x60, 0xA9, 0x06, 0xF8, 0x5C },
        .imei14 = "49015420339001",
    },
    .rom6_identity = 1, .rom6_identity_off = 0x26u,
    .battery = {
        .vbatt = 0x244, .bsi = 0x2A1, .temp = 0x140,
        .charger_circuit = DCT3_CHARGER_CHAPS_NHM5,
        .pack = DCT3_BATTERY_PACK_BLC2_850,
    },
    .ccont_poweron_int = CCONT_BOOT_READY, // Power comes through the keypad.
    .asic = {
        .irq_sources = 8, .asic_version = 0xA1, .dsp_reset_running = 0x53,
    },
    .fw = {
        // Shared HPI mailbox layout. Resolve firmware addresses by signature.
        .cobba = 0x000100E0u,
        .dsp_cb_req = 0x000100E2u, .dsp_cb_reply = 0x000100E4u,
        .dsp_mbox0 = 0x000100FEu, .dsp_mbox1 = 0x00010100u,
        .mdircv_q = 0x00010100u, .mdircv_head = 0x000101CAu,
        .mdircv_tail = 0x000101C8u,
        .mdisnd_q = 0x00010000u, .mdisnd_tail = 0x000100A4u,
        .mmi_serving_value = 1,
    },
    .sigs = MAD2_SIGS, .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_3390, .n_sigs2 = MAD2_N_SIGS_3390,
    .ident = { .match = "NPB-1", .flash_size = 0x00200000u },
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM5) |
                            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    .default_arfcn = 586,
    .rf_adc_full_scale_dbm = -16,
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    .dsp_c542 = 1,
};
