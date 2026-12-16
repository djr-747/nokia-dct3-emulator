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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "services/eeprom_provision.h"

static void i2c_load(Mad2* m) {
    if (m->i2c_loaded) return;
    m->i2c_loaded = 1;
    m->i2c_drive = 1;                    // power-on: MCU drives SDA (idle high)
    memset(m->i2c_eeprom, 0xFF, sizeof m->i2c_eeprom);
    // A native EE5110 file takes priority. The baked image also supports
    // browser boots before the host overlays a persisted chip.
    const char* env = getenv("EE5110");
    FILE* f = env ? fopen(env, "rb") : NULL;
    m->i2c_src_file = (f != NULL);
    if (f) {
        size_t n = fread(m->i2c_eeprom, 1, sizeof m->i2c_eeprom, f); fclose(f);
        if (getenv("I2CLOG")) printf("[i2c] loaded %zu bytes from %s\n", n, env);
    } else if (env && getenv("I2CLOG")) {
        printf("[i2c] WARN EE5110 file not found (%s) -> falling back to baked blob\n", env);
    }
    if (!m->i2c_src_file && m->model && m->model->i2c_eeprom_default) {
        size_t n = m->model->i2c_eeprom_size;
        if (n > sizeof m->i2c_eeprom) n = sizeof m->i2c_eeprom;
        memcpy(m->i2c_eeprom, m->model->i2c_eeprom_default, n);
        if (getenv("I2CLOG")) printf("[i2c] loaded %zu bytes from baked blob (%s)\n", n, m->model->name);
    } else if (!m->i2c_src_file && getenv("I2CLOG")) {
        printf("[i2c] WARN no EE5110 file and no baked blob for this model\n");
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

// Eager init entry (called from mad2_init for external-EEPROM models): populate m->i2c_eeprom
// with the baked blob / EE5110 file NOW, so (a) calibration is in place before boot and (b) the
// web persistence layer can overlay a saved image immediately after init — a lazy first-access
// load would race that overlay. Idempotent (i2c_load guards on m->i2c_loaded).
void ext_eeprom_init(Mad2* m) { i2c_load(m); }

// EE5110SAVE exports the physical chip, matching the browser and nav.
// EE5110 continues to accept older snapshots padded to the host capacity.
void ext_eeprom_save(Mad2* m, const char* path) {
    if (!path || !*path || !m->i2c_loaded || !m->model) return;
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

// --- BusOps: the early-MAD2 serial-attached bus -----------
// On these models CCONT + an external 24C16 EEPROM hang off a bit-banged serial
// bus rather than the memory-mapped GENSIO. This is a model BUS IMPLEMENTATION,
// not a flag the shared dispatcher branches on: mad2_read/mad2_write give it
// first crack at an MMIO access. It owns the GENSIO status port (always-ready)
// and the external-EEPROM I2C lines; CCONT reg-select/readback + the keypad/LCD
// ports are profile DATA (gensio/keypad/lcd specs) handled by the shared path.
static int bus_serial_read(Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out) {
    (void)size;
    if (addr < MMIO_BASE || addr >= MMIO_END) return 0;
    uint32_t off = addr - MMIO_BASE;
    if (off == 0x29) {                          // GENSIO STATUS: wr/txn/rd ready
        *out = (ram_value & ~0x07u) | 0x07u;
        return 1;
    }
    if (off == 0x20) {                          // GENIO port 0: external-EEPROM I2C
        // SDA/SCL pin positions are per-model (early-MAD2 serial-bus SDA=bit0/SCL=bit2;
        // 3210 SCL=bit3).
        uint8_t sda_sh = m->model ? m->model->i2c_sda_bit : 0;
        uint8_t scl_sh = (m->model && m->model->i2c_scl_bit) ? m->model->i2c_scl_bit : 2;
        uint32_t mask = (1u << sda_sh) | (1u << scl_sh);
        *out = (uint8_t)((ram_value & ~mask)    // present SDA (EEPROM level) + SCL echo at model bits
                         | (ext_eeprom_sda(m) ? (1u << sda_sh) : 0u)
                         | (m->i2c_scl ? (1u << scl_sh) : 0u));
        return 1;
    }
    return 0;
}
static int bus_serial_write(Mad2* m, uint32_t addr, int size, uint32_t value) {
    (void)size;
    if (addr < MMIO_BASE || addr >= MMIO_END) return 0;
    uint32_t off = addr - MMIO_BASE;
    if (off == 0x20 || off == 0x24) {           // 24C16 I2C bit-bang (SDA/SCL + direction)
        ext_eeprom_write(m, (uint8_t)off, (uint8_t)value);
        return 1;
    }
    return 0;
}
const BusOps mad2_bus_serial = { "serial-ext-eeprom", bus_serial_read, bus_serial_write };
