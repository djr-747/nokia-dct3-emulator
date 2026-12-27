// Nokia 3395, NPB-1BB. Single-band PCS with a 4 MiB flash and Navi keypad.
#include "models/model.h"
#include "models/mad2_sigs.h"

extern const ModelProfile model_3330;

static const KeyLine keylines_3395[] = {
    {KK_1,1,4,0}, {KK_2,1,3,0}, {KK_3,4,1,0},
    {KK_4,2,4,0}, {KK_5,2,3,0}, {KK_6,2,2,0},
    {KK_7,3,4,0}, {KK_8,3,3,0}, {KK_9,3,2,0},
    {KK_STAR,4,4,0}, {KK_0,0,2,0}, {KK_HASH,4,2,0},
    {KK_SOFT1,4,3,0}, {KK_SOFT2,0,4,0},
    {KK_UP,0,1,0}, {KK_DOWN,1,1,0}, {KK_PWR,0,0,0x02},
};

const ModelProfile model_3395 = {
    .name = "3395",
    .description = "Nokia 3395 (NPB-1BB, PCS1900, 84x48)",
    .audio_connector = DCT3_AUDIO_CONNECTOR_NHM5_JANETTE,
    .flash_pins = { .vpp_port = 0x33, .vpp_mask = 0x01 },
    .mem = {
        .flash_base = 0x00200000u, .flash_size = 0x00400000u,
        .boot_entry = 0x00200040u,
        .io_lo = 0x00010000u, .io_hi = 0x00100000u,
        .mmio_base = 0x00020000u, .mmio_size = 0x00000100u,
        .eeprom_base = 0x00550000u, .eeprom_size = 0x000B0000u,
    },
    .lcd = {
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = 13.0f / 16.0f,
        .io_data = 0x2E, .io_cmd = 0x6E,
    },
    .keypad = {
        .power_special_cols = 0x02, .family = KP_FAMILY_3310,
        .lines = keylines_3395,
        .n_lines = sizeof(keylines_3395) / sizeof(keylines_3395[0]),
    },
    // Synthetic factory identity for the blank NPB-1BB EEPROM.
    .identity = {
        .msid   = { 0x83, 0x93, 0x8C, 0xFE, 0x0A, 0x3B, 0x6C, 0x37, 0xAC, 0x54, 0x79, 0x09, 0xC2 },
        .imei14 = "49015420339501",
    },
    // The v4.03 reset save was made on the prototype's synthetic NHM-6
    // board. Its logical settings and record layout belong to NPB-1BB.
    .factory_board = &model_3330.identity,
    .factory_eeprom_fnv1a = UINT64_C(0xfd0874ae7baefedd),
    .rom6_identity = 1,
    .battery = {
        .vbatt = 0x244, .bsi = 0x2A1, .temp = 0x140,
        .charger_circuit = DCT3_CHARGER_CHAPS_NHM5,
        .pack = DCT3_BATTERY_PACK_BLC2_850,
    },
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
    .sigs2 = MAD2_SIGS_3395, .n_sigs2 = MAD2_N_SIGS_3395,
    .ident = { .match = "NPB-1BB", .flash_size = 0x00400000u },
    .dsp_image_default = DSP54_IMAGE_ROM6_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM6),
    .rf_topology = DSP54_RF_TOPOLOGY_HAGAR,
    .default_arfcn = 586,
    .rf_adc_full_scale_dbm = -16,
    .rf_offchannel_noise = 1,
    .dsp_ovly_end = 0x2000u,
    .dsp_hpi_alias_base = 0x00011000u,
    .dsp_c542 = 1,
};
