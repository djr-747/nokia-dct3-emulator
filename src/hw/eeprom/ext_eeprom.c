// External 24Cxx I2C EEPROM, bit-banged by the EARLY-MAD2 firmware
// (5110/6110/3210/…) on the GENIO ports, NOT the MBUS. (It is all MAD2 — these
// early models just hang an external EEPROM off a serial bus instead of the
// later in-flash EEPROM partition.) RE'd from the 5110 v5.30 reader 0x28C308
// (device addr 0xA0 | page) and its bit primitives 0x28E04C / 0x28E1DC, whose
// port base is r3 = (0x80<<10)+0x20 = 0x20020:
//   port 0x20  bit0 = SDA data,  bit2 = SCL
//   port 0x24  bit0 = SDA direction (1 = MCU drives SDA out, 0 = released/input so the
//                                    EEPROM can drive it for ACK + read data)
// We track START/STOP + clocked bits and present the EEPROM data on SDA when the MCU has
// the line as input, backed by the model's own factory image. Reached via the model's
// BusOps (mad2_bus_serial, at the bottom of this file). I2CLOG=1 traces transactions.
#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/eeprom/eeprom.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "services/eeprom_provision.h"

static void i2c_log(const char *format, ...)
{
    if (!getenv("I2CLOG")) return;
    va_list args;
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
}

static void i2c_load(Mad2* m) {
    if (m->i2c_loaded) return;
    m->i2c_loaded = 1;
    m->i2c.drive = 1;                    // power-on: MCU drives SDA (idle high)
    memset(m->i2c_eeprom, 0xFF, sizeof m->i2c_eeprom);
    // A native EE5110 file takes priority. The baked image also supports
    // browser boots before the host overlays a persisted chip.
    const char* env = getenv("EE5110");
    FILE* f = env ? fopen(env, "rb") : NULL;
    m->i2c_src_file = (f != NULL);
    if (f) {
        size_t n = fread(m->i2c_eeprom, 1, sizeof m->i2c_eeprom, f); fclose(f);
        i2c_log("[i2c] loaded %zu bytes from %s\n", n, env);
    } else if (env) {
        i2c_log("[i2c] WARN EE5110 file not found (%s) -> falling back to baked blob\n", env);
    }
    if (!m->i2c_src_file && m->model && m->model->i2c_eeprom_default) {
        size_t n = m->model->i2c_eeprom_size;
        size_t seed = m->model->i2c_eeprom_seed_size;
        if (seed && seed < n) n = seed; // unrecorded bytes stay erased
        if (n > sizeof m->i2c_eeprom) n = sizeof m->i2c_eeprom;
        memcpy(m->i2c_eeprom, m->model->i2c_eeprom_default, n);
        i2c_log("[i2c] loaded %zu bytes from baked blob (%s)\n", n, m->model->name);
    } else if (!m->i2c_src_file) {
        i2c_log("[i2c] WARN no EE5110 file and no baked blob for this model\n");
    }

    // All factory provisioning (per-revision checksums, DSP-fault latch, FAID
    // identity) is owned by the eeprom_provision service, not the MAD2 platform.
    // A user-supplied file may be live saved state rather than a factory template,
    // so the service treats it accordingly (no identity invention, no stored-state
    // resets); the baked blob always gets full template provisioning.
    // The footer-seeded family may defer (flash maps after init); the source flag
    // is kept on the instance so the preload completion honors it.
    eeprom_provision(m, m->i2c_src_file);
}

/* Part selection and host persistence have different lifetimes. A warm
 * reset rebinds the same chip and restores the array from the capsule. */
void ext_eeprom_init(Mad2 *m, const Dct3SerialMemory *socket, int warm)
{
    const Dct3SerialPart *chip = socket->part;
    if (chip) {
        m->i2c.chip = (SerialEepromGeometry){
            .size = (uint16_t)(chip->kib * 1024u),
            .address_bytes = chip->address_bytes,
            .page_bytes = chip->page_bytes,
            .sda_bit = m->model->i2c_sda_bit,
            .scl_bit = socket->scl,
            .control = (uint8_t)chip->control,
            .control_mask = socket->control_bit ? (uint8_t)(1u << socket->control_bit) : 0
        };
        const Dct3Assembly *a = m->model->board.assembly;
        i2c_log("[i2c] fit=%s part=%s position=%s order=%s KiB=%u page=%u SCL=%u control=%u\n",
                a && a->serial_part ? a->record : *chip->order ? "product" : "provisional",
                chip->family, *socket->component ? socket->component : "-", *chip->order ? chip->order : "-",
                chip->kib, chip->page_bytes, socket->scl, socket->control_bit);
    }
    if (!warm) i2c_load(m);
}

// EE5110SAVE exports the physical chip, matching the browser and nav.
// EE5110 continues to accept older snapshots padded to the host capacity.
void ext_eeprom_save(Mad2* m, const char* path) {
    if (!path || !*path || !m->i2c_loaded || !m->model) return;
    ext_eeprom_advance(m); /* A host save never completes an early write. */
    size_t size = m->model->i2c_eeprom_size;
    if (!size || size > sizeof m->i2c_eeprom) return;
    FILE* f = fopen(path, "wb");
    if (!f) { fprintf(stderr, "[i2c] SAVE failed to open %s\n", path); return; }
    size_t n = fwrite(m->i2c_eeprom, 1, size, f);
    const int failed = fclose(f) || n != size;
    fprintf(stderr, "[i2c] %s %zu/%zu bytes (%s ext EEPROM) -> %s\n",
            failed ? "SAVE failed" : "saved", n, size, m->model->name, path);
}

// Loader seam for the hw/eeprom engine: the FSM self-ensures a loaded image
// before the first transaction (idempotent via i2c_loaded). The footer-seeded
// low-record family needs the mapped flash, which is bound after init — so a
// load-time deferral completes here, before the first transaction is serviced
// (a second full run is a fixed point everywhere else).
void ext_eeprom_preload(Mad2* m) {
    i2c_load(m);
    if (m->i2c_family_pending && m->mem)
        eeprom_provision(m, m->i2c_src_file);
}

void ext_eeprom_advance(Mad2 *m)
{
    uint64_t due = m->i2c.program.deadline;
    if (!due || m->rtc_mono < due) return;
    unsigned page = m->i2c.program.base;
    m->i2c_eeprom_writes += serial_eeprom_advance(&m->i2c, m->i2c_eeprom, m->rtc_mono);
    i2c_log("[i2c] commit page=%04X cycle=%llu\n", page, (unsigned long long)due);
}

void ext_eeprom_write(Mad2 *m, uint8_t off, uint8_t v)
{
    ext_eeprom_preload(m);
    SerialEeprom *s = &m->i2c;
    if (s->program.deadline) ext_eeprom_advance(m);
    /* This adapter claims GENIO before the generic LED decoder.
     * Preserve the EL backlight during SDA/SCL read-modify-write. */
    if (off == 0x20 && (!m->model || (!m->model->led.cobba_lcd_mask &&
                                      m->model->lcd.controller != LCD_RTE2HJ))) {
        uint8_t lmask = m->model && m->model->led.lcd_mask ? m->model->led.lcd_mask : 0x40;
        m->led_lcd = !!(v & lmask);
        if (m->model && m->model->led.single_backlight) m->led_kbd = m->led_lcd;
    }
    switch (serial_eeprom_write(s, m->i2c_eeprom, m->rtc_mono, off, v)) {
    case EE_NONE: break;
    case EE_START: i2c_log("[i2c] START\n"); break;
    case EE_STOP: i2c_log("[i2c] STOP\n"); break;
    case EE_SELECTED:
        i2c_log("[i2c] devaddr %02X page=%d %s\n", s->shift, s->page,
                s->reading ? "READ" : "WRITE");
        break;
    case EE_ADDRESS: {
        /* Retain evidence of address aliases on provisional chip sizes.
         * At this edge page and shift still hold the two address fields. */
        unsigned requested = ((unsigned)s->page << 8) | s->shift;
        if (requested != s->addr)
            i2c_log("[i2c] address alias 0x%04X -> 0x%04X\n", requested, s->addr);
        i2c_log("[i2c] wordaddr -> 0x%04X\n", s->addr);
        break;
    }
    case EE_NACK:
        i2c_log("[i2c] NACK %02X %s\n", s->shift, s->program.deadline ? "busy" : "address");
        break;
    case EE_PROTECTED: i2c_log("[i2c] NACK data WC\n"); break;
    case EE_DISCARD: i2c_log("[i2c] STOP page discarded\n"); break;
    case EE_PROGRAM:
        peripheral_schedule(&m->peripherals, s->program.deadline);
        i2c_log("[i2c] STOP\n[i2c] program page=%04X mask=%016llX cycle=%llu\n",
                s->program.base, (unsigned long long)s->program.valid, (unsigned long long)m->rtc_mono);
        break;
    }
}

// --- BusOps: the early-MAD2 serial-attached bus -----------
// The EEPROM uses GENIO. CCONT and the display have a separate serial
// controller, with the register layout selected by the profile.
static int bus_serial_read(Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out) {
    (void)size;
    if (addr < MMIO_BASE || addr >= MMIO_END) return 0;
    uint32_t off = addr - MMIO_BASE;
    if (off == 0x20) {                          // GENIO port 0: external-EEPROM I2C
        // SDA/SCL pin positions are per-model (early-MAD2 serial-bus SDA=bit0/SCL=bit2;
        // 3210 SCL=bit3).
        ext_eeprom_preload(m);
        uint8_t sda_sh = m->i2c.chip.sda_bit;
        uint8_t scl_sh = m->i2c.chip.scl_bit;
        uint32_t mask = (1u << sda_sh) | (1u << scl_sh);
#ifdef DCT3_NME3
        // GM8B_07 CPU sheet. IGN reaches D600 pin 34 through R600.
        // Input pins sample the vehicle level even after a port RMW.
        const uint8_t ignition = m->model ? m->model->asic.ignition_mask & ~m->i2c.drive : 0;
        ram_value = (ram_value & ~ignition) | (m->ignition_off ? 0 : ignition);
#endif
        *out = (uint8_t)((ram_value & ~mask)    // present SDA (EEPROM level) + SCL echo at model bits
                         | (serial_eeprom_sda(&m->i2c) ? (1u << sda_sh) : 0u)
                         | (m->i2c.scl ? (1u << scl_sh) : 0u));
        return 1;
    }
    return 0;
}
static int bus_serial_write(Mad2* m, uint32_t addr, int size, uint32_t value) {
    (void)size;
    if (addr < MMIO_BASE || addr >= MMIO_END) return 0;
    uint32_t off = addr - MMIO_BASE;
    if (off == 0x20 || off == 0x24) {           // 24Cxx I2C bit-bang (SDA/SCL + direction)
        ext_eeprom_write(m, (uint8_t)off, (uint8_t)value);
        return 1;
    }
    return 0;
}
const BusOps mad2_bus_serial = { "serial-ext-eeprom", bus_serial_read, bus_serial_write };
