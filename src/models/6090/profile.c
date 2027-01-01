/* Nokia 6090, NME-3 radio (GM8B_06/07).
 * The AH89 handset owns the glass and the keyboard. The radio has its
 * own card reader and an AT24C64N at D601. See docs/6090.md. */
#include "models/model.h"
#include "models/mad2_sigs.h"

/* A bare board has an erased chip. ext_eeprom_init fills the remainder
 * with FF. A supplied EE5110 image takes precedence, including on reboot. */
static const uint8_t erased[] = { 0xff };

/* AH89 S400–S415. The handset scans these contacts locally. Only
 * the power switch has its own conductor back to the radio. */
static const KeyLine keys[] = {
    { KK_UP,   0, 3, 0 }, { KK_SOFT1, 0, 2, 0 }, { KK_SOFT2, 0, 1, 0 }, { KK_DOWN, 0, 0, 0 },
    { KK_1,    1, 3, 0 }, { KK_2,     1, 2, 0 }, { KK_3,     1, 1, 0 }, { KK_4,    1, 0, 0 },
    { KK_5,    2, 3, 0 }, { KK_6,     2, 2, 0 }, { KK_7,     2, 1, 0 }, { KK_8,    2, 0, 0 },
    { KK_9,    3, 3, 0 }, { KK_STAR,  3, 2, 0 }, { KK_0,     3, 1, 0 }, { KK_HASH, 3, 0, 0 },
    /* V602 drives D600 pin 23 (Row0, input bit zero) high while pressed. */
    { KK_PWR,  0, 0, 0x01 },
};

const ModelProfile model_6090 = {
    .name = "6090",
    .description = "Nokia 6090 (NME-3, GM8B, GSM 900, RTE-2HJ)",
    .mem = {
        .flash_base = DCT3_MCU_BASE, .flash_size = 2u << 20,
        .boot_entry = DCT3_MCU_BASE + 0x40,
        .io_lo = 0x10000, .io_hi = 0x100000,
        .mmio_base = 0x20000, .mmio_size = 0x100,
    },
    .ident = { .match = "NME-3", .flash_size = 2u << 20 },
    .lcd = { .controller = LCD_RTE2HJ, .width = 84, .height = 48, .banks = 6 },
    .keypad = {
        .family = KP_FAMILY_3310, .scan = KP_SCAN_DIRECT_HIGH,
        .power_special_cols = 0x01, .lines = keys,
        .n_lines = sizeof keys / sizeof keys[0], .hold_insns = 400000,
        .reg33_im_c = 1, .col_port = 0x30, .row_port = 0x31, .dir_port = 0x2f,
    },
    /* Two separately driven yellow-green LED banks in the AH89. */
    .led = { .lcd_rgb = 0xbad966, .no_vibra = 1 },
    /* GM8B_07 N700 has VCHAR and ICHAR tied to ground. VBAT, BSI
     * and BTEMP remain provisional bench readings. */
    .battery = { .vbatt = 0x2c0, .bsi = 0x150, .temp = 0x140, .charger = 0 },
    .ccont_poweron_int = CCONT_BOOT_READY | CCONT_BOOT_PWRONX,
    .audio_connector = DCT3_AUDIO_CONNECTOR_GM8B,
    .gensio = GENSIO_EARLY,
    .bus = &mad2_bus_serial,
    /* Provisional awake interval. 5.13 A accounts 125 timer ticks per
     * 1024 sleep counts and checks deferred timers 125 ticks ahead.
     * Centre that window over two nominal seconds. See docs/6090.md. */
    .asic = {
        .hookdet_mask = 0x02, .irq_sources = 8, .ignition_mask = 0x40,
        .has_rs232 = 1, .sleep_top = 2047,
    },
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
    .rf_synth_model = RF_SYNTH_LEGACY,
    .rf_timed_divider = 1,
    .rf_shared_burst_gain = 1,
    .i2c_eeprom_default = erased, .i2c_eeprom_seed_size = sizeof erased,
    .i2c_eeprom_size = 8u << 10,
    /* 5.13 A D601 record 0702, bytes 23 and 24. Menu 4-2-7 writes
     * 01 00 for handset first or 00 01 for radio first. */
    .sim_reader_order = 0x0330 + 23,
    /* GM8B has its own COBBA. Wire its serial bank to the same virtual
     * part used for the factory chip, including on C54x and the cold loader. */
    .identity = {
        /* Stock NME-3 5.13 A, read back from the ROM4 development board. */
        .msid = { 0x82, 0xa6, 0xe4, 0xb8, 0x56, 0x5e, 0x78,
                  0xa1, 0x34, 0x81, 0x0d, 0x34, 0xaa },
        .imei14 = "49015420609001",
        .use_board_cobba = 1,
    },
    /* Only fixed MAD2 host-port registers and the ROM4 queue layout.
     * Firmware-specific locations come from the signature tables below. */
    .fw = {
        .cobba = 0x100e0, .dsp_cb_req = 0x100e2, .dsp_cb_reply = 0x100e4,
        .dsp_mbox0 = 0x100fe, .dsp_mbox1 = 0x10100,
        .mdircv_q = 0x10100, .mdircv_head = 0x101ca, .mdircv_tail = 0x101c8,
        .mdisnd_q = 0x10000, .mdisnd_tail = 0x100a4,
        .dsp_boot_status = 0x10004, .dsp_boot_status2 = 0x10006, .dsp_boot_ready = 4,
        .mmi_serving_value = 0x80,
    },
    .sigs = MAD2_SIGS, .n_sigs = MAD2_N_SIGS,
    .sigs2 = MAD2_SIGS_MMI_NME, .n_sigs2 = MAD2_N_SIGS_MMI_NME,
};
