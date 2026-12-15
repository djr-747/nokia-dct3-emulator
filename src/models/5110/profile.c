// Nokia 5110 model profile — NSE-1, an EARLY MAD2 DCT3 (1998). It is all MAD2; the early
// models just differ in how peripherals attach. Two hard differences from the 2 MB family:
//
//   1. 1 MB flash (MCU+PPM only) — NO in-flash EEPROM partition. The EEPROM is an EXTERNAL
//      24C16 serial chip, and the CCONT power ASIC is ALSO reached over a bit-banged serial
//      bus rather than the later memory-mapped GENSIO. Modelled by the serial BusOps
//      (mad2_bus_serial) + the gensio/keypad/lcd port DATA below — no platform fork.
//   2. The MCU version header is NOT at the canonical flash 0x1FC (it sits at file
//      0x94070 / addr 0x294070). flash[0x1FC] is code, so model_detect falls back to a
//      whole-image search for the ident string — 1 MB + "NSE-1" is unambiguous.
//
// The DCT3 RTOS/MMI core is shared with the 3310 (the sigs resolve), so our ARM core runs
// it; RAM is shifted ~0x10000 down vs the 3310 (sim_gate 0x10FD22 vs ~0x11Fxxx). Boots to
// "Security code" under DSP54_COSIM=1 (tools/guards/cosim_boot.sh;).

#include "models/model.h"
#include "models/mad2_sigs.h"      // shared DCT3 RTOS firmware-address signatures
#include "models/eeprom_blobs.h" // baked NokiX virgin external-I2C-EEPROM images
#include "models/keylines_5110.h"  // shared 5110-family matrix (5110/5130/5190)

// Family B (3310-style) keypad matrix — the RE'd lines live in keylines_5110.h (shared
// with the 5130/5190 siblings). The 5110 ALSO has dedicated screen-side volume buttons
// (up/down on the left edge) that the candybar 3310 lacks — they sit on their own
// I/O lines (TBD: not in the scan matrix); modelled later once the bus barrier is cleared.

const ModelProfile model_5110 = {
    .name = "5110",
    .description = "Nokia 5110 (NSE-1, early MAD2, PCD8544 84x48) — external EEPROM / serial bus",
    .mem = {
        .flash_base  = 0x00200000u,
        .flash_size  = 0x00100000u,   // 1 MB (MCU+PPM only — no in-flash EEPROM partition)
        .boot_entry  = 0x00200040u,
        .io_lo       = 0x00010000u,
        .io_hi       = 0x00100000u,
        .mmio_base   = 0x00020000u,
        .mmio_size   = 0x00000100u,
        // EXTERNAL EEPROM (serial chip) — there is no flash EEPROM region. eeprom_base 0
        // signals "no in-flash partition"; the EEPROM lives on the I/O 0x28-0x2D serial bus.
        .eeprom_base = 0,
        .eeprom_size = 0,
    },
    .lcd = {
        // 84x48 PCD8544. The early-MAD2 5110 LCD ports DIFFER (MADos ioports.h PHONE_5110):
        // GENSIO_LCD_DATA 0x2B, GENSIO_LCD_CMD 0x2C (vs the later 0x2E/0x6E). io_data/io_cmd
        // are LOAD-BEARING: mad2_bus routes LCD writes by these per-model ports..
        .controller = LCD_PCD8544,
        .width = 84, .height = 48, .banks = 6,
        .pixel_aspect = LCD_GD40_PIXEL_ASPECT,
        .io_data = 0x2B, .io_cmd = 0x2C,
    },
    .keypad = {
        // serial-bus keypad ports differ from MAD2 (MADos PHONE_5110): KPD_C 0x30, KPD_R 0x31,
        // DIR_R 0x2F (vs MAD2 0x2A/0x28/0xA8 — which on serial-bus are GENSIO CC_WR/CFG!). These
        // are now profile DATA (col/row/dir_port) routed by mad2_bus, not hardcoded cases.
        // The matrix decode below is the Family-B layout. + screen-side volume buttons.
        .power_special_cols = 0x02,
        .family  = KP_FAMILY_3310,
        .lines   = keylines_5110,
        .n_lines = (int)(sizeof(keylines_5110) / sizeof(keylines_5110[0])),
        .scan = KP_SCAN_SERIAL,   // dir-aware; 0xE0 is an upper-row scan phase, not special-scan
        .reg33_im_c = 1,          // I/O 0x33 is IM_C (keypad int-mask), not the keypad-LED line
        .hold_insns = 400000,     // serial debounce FSM decodes 197-293k after the down-edge
        .col_port = 0x30, .row_port = 0x31, .dir_port = 0x2F,
    },
    // Factory identity — MEASURED off the C54x mask ROM (not synthesized like the other
    // models), pinned; see tools/dct3_identity.py (MEASURED) and
    //. COBBA s/n 00160010, IMEI 490544109019871.
    // Decodes to flash CRC 054b7d89 | COBBA 00160010 | sig A8A9AA + free 60 — byte-for-byte
    // what the co-sim emits on {74 34} for `firmware/Nokia 5110 NSE-1 v5.30 A.fls`, so the
    // HLE responder and DSP54_COSIM=1 now report the SAME phone. Binds to that image (the
    // flash CRC is the real one); a different 5110 .fls needs its own measurement.
    .identity = {
        .msid   = { 0x82, 0x64, 0xB0, 0x00, 0xEB, 0x8F, 0x45, 0x7E, 0x16, 0x8B, 0xD2, 0xD3, 0x2A },
        .imei14 = "49054410901987",
    },
    .led = {
        // Iconic 5110 green EL backlight = PUP_GENIO (I/O 0x20) BIT6 (0x40 = PUP_GENIO_LED),
        // per MADos led scheme 2 (apps/main.c led=2; hw/led.c case 2; ioports.h PHONE_5110).
        // NOT bit3 (MAD2) and NOT bit5 (0x20 = PUP_GENIO_DISP, the LCD-module power line — the
        // earlier bit5 mapping was wrong). I/O 0x20 is muxed with the I2C bit-bang, so led_lcd
        // is latched in ext_eeprom_write (the serial 0x20 handler), not mad2_bus case 0x20
        // (which never runs for the serial family). Off at idle, lit on user activity.
        // The serial-keypad 5110 has no separate keypad control: this one EL supply lights
        // both the display and keypad. It DOES vibrate — via an
        // accessory vibra BATTERY pack (not an internal motor), on the same channel as the
        // 3310 (I/O 0x15 bit4 -> vibra_on); the firmware drives it, so model it (no no_vibra).
        .lcd_rgb = 0x55C955, .lcd_mask = 0x40, .single_backlight = 1,
    },
    .battery = {
        .vbatt = 0x260, .bsi = 0x208, .temp = 0x140, .charger = 0,
        .charger_circuit = DCT3_CHARGER_CHAPS_GENOUT,
        .pack = DCT3_BATTERY_PACK_BLS2_900,
    },
    .ccont_poweron_int = 0x02, // Power key on CCONT PWRONX.
    // Bit-banged serial CCONT ports (vs the later memory-mapped GENSIO 0x2C/0x6C/0x2D).
    // CC_RD 0x2D is a READ; it does not collide with the later START 0x2D (a write)
    // — ccont_r matches on reads only. The serial bus self-frames via CFG 0x28 (no START).
    .gensio = { .ccont_w = 0x2A, .ccont_r = 0x2D, .start = 0 },
    // Early-MAD2 serial-attached transport: external 24C16 EEPROM I2C + GENSIO bus
    // status (BusOps, not a flag —). The CCONT/keypad/LCD PORTS are
    // the gensio/keypad/lcd spec data above; this owns the EEPROM lines + status.
    .bus = &mad2_bus_serial,
    .audio_connector = DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM,
    .asic = {
        .hookdet_mask = 0x02,
        .irq_sources = 8,
    },
    .fw = {
        // DSP self-test verdict / DSP-upload-done flag — gen_sig-ported from 3310 v5.79
        // (5110 is NSE-1, same NSM/MMI+RTOS core). CONTACT SERVICE here is the DSP verdict
        // gate, identical in shape to 3310/8210/8250/8850 — NOT the external EEPROM (the
        // 24C16 I2C bus is never driven before standby).
        //
        // verdict = 0x0010FDDD (analog of 3310 0x11FF15): the MMI-ready / self-test verdict
        // byte. 3310 site 0x24389A `ldr =0x11FF15; ldrb; lsr #7` (read bit7 = MMI ready)
        // gen_sig-ports 89% to 5110 0x23115A `ldr =0x10FDDD; ldrb; lsr #7` — same bit7 gate.
        // dsp_uploaded = 0x0010A9E4 (analog of 3310 0x11038C): the DSP-code-block-done flag
        // the IRQ4 block-ack ISR sets to 1. 3310 setter 0x2BB050 ports 96% to 5110 0x271D1C
        // (`ldr =0x10A9E4; strb`); two more sites (0x272144/0x286462) agree on 0x10A9E4.
        // The shared mad2 DSP responder/pump drives both organically (no pokes/trampolines).
        .verdict = 0x0010FDDDu, .sim_gate = 0, .dsp_uploaded = 0x0010A9E4u,
        // DSP shared-RAM mailbox / MDIRCV queue (HPI layout) — hardware-fixed at 0x100E0,
        // shared across DCT3 (identical to 3310/8850).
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
        // get_string (PPM nokstr resolver) — gen_sig-ported from 3310 0x2BBFAC (96%) /
        // 0x2BBCB8 (wide). Enables the GETSTR tracer (maps on-screen strings -> caller).
        .get_string = 0x00277B98u, .w_get_string = 0x0027790Eu,
        // DSP boot handshake: firmware's DSP-readiness step parks the HPI status word
        // 0x10004 at 0xFFFF and polls it for the DSP's ready/version reply; the ROM-4 HLE
        // responder (mad2_dsp_rom4) returns dsp_boot_ready so the firmware proceeds to
        // upload the DSP code blocks (block-ack IRQ4 sets dsp_uploaded). 0x10004 is the
        // hardware-fixed HPI status slot, shared with 8210/8850.
        // VERSION = 4 is COSIM-GROUNDED: the real C54x DSP writes VERSION_A/B = 0x0004 at boot
        // (docs/research/5110-cosim-vs-hle-conversation.md). The old shared path faked 6 (a ROM-6
        // value); the loader (0x271AF4) only cross-checks [0x10004]==[0x10006], so 4 boots faithfully.
        .dsp_boot_status = 0x00010004u, .dsp_boot_ready = 4,
        // serial-bus loader (0x271AF4) cross-checks [0x10004]==[0x10006] before accepting the DSP
        // version reply; return dsp_boot_ready for the second word too so the branch table
        // validates and the firmware sets dsp_uploaded itself (clears MISMATCH). See §7e/§8e.
        .dsp_boot_status2 = 0x00010006u,
        .reboot_fn = 0, .reboot_reason = 0, .reboot_save = 0,
        .fatal_handler = 0, .assert_log = 0, .reason_setter = 0, .malloc_fail = 0,
        .task14_state = 0, .task14_status = 0,
        // MMI registration latch pair (RAMWATCH-confirmed on v5.30): serving 02->80 @0x21FFA0,
        // state 28->2D @0x22205A. The sigs re-derive both per build (base+29/+39).
        .mmi_serving_state = 0x00109B7Du, .mmi_state = 0x00109B87u, .mmi_serving_value = 0x80u,
    },
    .sigs = MAD2_SIGS,            // shared DCT3 RTOS sigs still resolve over the 5110 flash
    .n_sigs = MAD2_N_SIGS,        // (enables the post-mortem labelling)
    .sigs2 = MAD2_SIGS_MMI_NSE,     // NSE-1 MMI latch overlay (serving +29, state +39)
    .n_sigs2 = MAD2_N_SIGS_MMI_NSE,
    .boot = {
        },
    .ident = {
        // String-only match: the harness calls model_detect with a fixed 0x400000 length
        // (boot_trace.c), so a 1 MB flash_size would never equal it. "NSE-1" is unique to
        // the 5110 (header isn't at 0x1FC -> whole-image search finds it in the first 1 MB).
        .match = "NSE-1",
        .flash_size = 0,
    },
    // Native and co-sim Wasm builds include the C54x backend. The ordinary
    // browser build uses the ROM4 responder.
#if DCT3_HAS_C54X
    .dsp = &mad2_dsp_c54x,
#else
    .dsp = &mad2_dsp_rom4,
#endif
    /* A1 image binding: the 5110 default is the shared ROM4 program. Its
     * verified dual compatibility keeps an explicit ROM3 image visible as
     * unsupported instead of silently selecting ROM4. */
    .dsp_image_default = DSP54_IMAGE_ROM4_PROGRAM,
    .dsp_rf_protocol_mask = DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM3) |
                            DSP54_RF_PROTOCOL_MASK(DSP54_RF_PROTOCOL_ROM4),
    .rf_topology = DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
    .dsp_c54x_capable = 1,
    // External 24C16 I2C EEPROM — the NokiX virgin nse-1 image, baked in (auto-selected here).
    // ext_eeprom.c loads this into m->i2c_eeprom (or an EE5110= file override); the web build has
    // no MEMFS file, so the baked blob is what makes the web 5110 boot past CONTACT SERVICE.
    .i2c_eeprom_default = EE_NSE1,
    .i2c_eeprom_size    = EE_NSE1_LEN,
    // The 5110's FAID identity is provisioned by the bespoke record-derive path in
    // eeprom_provision.c (records 0x704-0x707), not by the 3210's IMEI-BCD descriptor —
    // so only the shared security-level field is declared here. The NokiX nse-1 blob is a
    // repair template dumped from a phone with "security code at power-up" ON (EEPROM
    // 0x02C7 = 0x00), which is why a provisioned boot stopped on "Security code" even
    // once the FAID records matched. Erasing it back to the factory default lands the
    // boot on standby. Offset pinned by a single-byte EEPROM sweep vs the boot screen
    // (rec 0x0702 @0x02A8 +0x1F); see EepromFaid.seclevel_off.
    .eeprom_faid = &(const EepromFaid){ .seclevel_off = 0x02C7 },
};
