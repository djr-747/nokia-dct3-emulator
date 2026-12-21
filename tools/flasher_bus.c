/* Reuse the machine's ARM and NOR implementations, with PUP clock and serial
 * data supplied by a local cable. A host sends the ROM length, BT2 and
 * algorithm over the serial register. No direct PC changes or RAM injection. */
#include "flasher_bus.h"
#include "core/dct3_core.h"
#include "harness/arm_boot_image.h"
#include <stdlib.h>
#include <string.h>

enum { PUP_CTRL = 0x20018, PUP_STATUS = 0x20019, PUP_DATA = 0x2001a,
       MAD2_ID = 0x20000, UIF_CTRL3 = 0x20033, MUX = 0x20073 };
enum Phase { ROM_IN, TURN, INFO_OUT, LOADER_IN, ALGO_OUT };

struct FlasherBus {
    DCT3Core *cpu;
    DisplayState *display;
    FlashState flash;
    FlasherReport *report;
    enum Phase phase;
    const uint8_t *in;
    uint8_t *out;
    size_t rx, length, tx, limit;
    unsigned clocks, levels, bits;
    uint8_t shift, high, asic, external_vpp;
    int invalid, lcd_reader, busy;
};

static uint32_t cycles(FlasherBus *b) {
    return (uint32_t)b->cpu->cpu.cycles;
}

/* The power-on diagnosis on NSM-3 can see a mirror before DR33 changes
 * the PUP multiplexer. Wire it at the bus instead of changing NOR data. */
static uint32_t flash_address(FlasherBus *b, uint32_t a) {
    uint8_t io = b->cpu->ram[MUX];
    if (b->flash.geo.size > 0x100000 && (io & 4)) a &= ~0x100000u;
    if (b->flash.geo.size > 0x200000 && (io & 8)) a -= (a - b->flash.geo.base) & 0x200000u;
    return a;
}

static uint32_t serial_read(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    (void)pc;
    FlasherBus *b = ctx;
    if (addr >= b->flash.geo.base) {
        if (addr - b->flash.geo.base >= b->flash.geo.size) return 0; /* no second chip */
        uint32_t a = flash_address(b, addr);
        flash_advance_to(&b->flash, b->cpu->ram, DCT3_RAM_MASK, cycles(b));
        if (a != addr) {
            value = 0;
            for (int i = 0; i < size; ++i) value = (value << 8) | b->cpu->ram[a + i];
        }
        return flash_read(&b->flash, b->cpu->ram, DCT3_RAM_MASK, a, size, value);
    }
    if (addr == MAD2_ID) return b->asic;
    if (addr == 0x2006d) return 7; /* MAD2 GENSIO ready, as on the normal machine */
    if (addr == PUP_STATUS) {
        if (size != 1) b->invalid = 1;
        if (b->phase == ROM_IN && b->clocks < 4) return (b->clocks++ & 1) ? 0x40 : 0;
        if (b->phase == INFO_OUT || b->phase == ALGO_OUT) {
            b->high ^= 1;
            return b->high ? 0x40 : 0;
        }
        if (b->phase == TURN) return 0x20;
        return b->rx < b->length ? 0x20 : 0;
    }
    if (addr == PUP_DATA) {
        if (size != 1) b->invalid = 1;
        if (b->phase == TURN) return 0; /* three dummy clocks, TX 00 FF 00 */
        if (b->phase == ROM_IN || b->phase == LOADER_IN) {
            if (b->rx >= b->length) { b->invalid = 1; return 0; }
            uint8_t c = b->in[b->rx++];
            if (b->rx == b->length && b->phase == LOADER_IN) {
                b->phase = ALGO_OUT;
                b->report->sent = cycles(b);
                b->high = 1;
            }
            return c;
        }
        if (!b->high || b->bits != 8 || b->tx >= b->limit) {
            b->invalid = 1;
            return 0;
        }
        b->out[b->tx++] = b->shift;
        b->shift = 0;
        b->bits = 0;
        b->report->finished = cycles(b);
        return 0;
    }
    return value;
}

static void serial_write(void *ctx, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    (void)pc;
    FlasherBus *b = ctx;
    if (addr >= b->flash.geo.base) {
        if (addr - b->flash.geo.base >= b->flash.geo.size) return;
        flash_advance_to(&b->flash, b->cpu->ram, DCT3_RAM_MASK, cycles(b));
        flash_write(&b->flash, b->cpu->ram, DCT3_RAM_MASK, flash_address(b, addr), value, size);
        return;
    }
    if (addr == UIF_CTRL3 && !b->external_vpp)
        flash_set_vpp(&b->flash, b->cpu->ram, DCT3_RAM_MASK, cycles(b), value & 1);
    if (b->display && size == 1) {
        if (addr == 0x2006e) lcd_command(b->display, (uint8_t)value);
        if (addr == 0x2002e) lcd_data(b->display, (uint8_t)value);
    }
    if (addr == PUP_CTRL && (value & 255) != 3) b->invalid = 1;
    if (addr != PUP_STATUS) return;
    if (size != 1) b->invalid = 1;
    uint8_t byte = (uint8_t)value;
    if (b->phase == ROM_IN || b->phase == TURN) {
        const uint8_t expected[] = { 0x40, 0x80, 0, 0x80, 0, 0x80 };
        if (b->levels >= sizeof expected || byte != expected[b->levels]) {
            b->invalid = 1;
            return;
        }
        switch (++b->levels) {
        case 1: b->report->ack = cycles(b); break;
        case 2: b->report->accepted = cycles(b); break;
        case 3:
            if (b->rx != b->length) b->invalid = 1;
            b->report->received = cycles(b);
            b->phase = TURN;
            break;
        case 6:
            b->report->ready = cycles(b);
            b->phase = INFO_OUT;
            b->high = 1;
            break;
        }
        return;
    }
    if (b->phase == INFO_OUT && b->high && byte == 0xc7 && b->bits == 0) {
        b->report->id_size = b->tx;
        b->phase = LOADER_IN;
        b->rx = b->length = 0;
        return;
    }
    if (b->phase == ALGO_OUT && b->high && !b->bits &&
        (!b->tx || (b->lcd_reader && b->tx % 4104 == 0))) {
        /* Writers signal busy/ready once. A display-capable reader can
         * also hold TX while FCLK is high immediately before each CRC. */
        if (byte != (b->busy ? 0 : 0x80)) b->invalid = 1;
        b->busy = !b->busy;
        return;
    }
    if (b->busy || b->high || b->bits >= 8) { b->invalid = 1; return; }
    b->shift |= ((value >> 7) & 1u) << b->bits++;
}

FlasherBus *flasher_bus_open(const FlashState *device, const uint8_t *image,
                             uint8_t asic, int external_vpp, DisplayState *display) {
    if (!device || !image || !asic ||
        device->geo.base != 0x200000 || !device->geo.size ||
        device->geo.size > 0x400000 || device->busy || device->suspended) return NULL;
    FlasherBus *b = calloc(1, sizeof *b);
    if (!b) return NULL;
    b->cpu = dct3_core_create();
    if (!b->cpu) { free(b); return NULL; }
    dct3_load_arm_boot_rom(b->cpu, DCT3_ARM_BOOT_PATH);
    b->asic = asic;
    b->display = display;
    b->external_vpp = external_vpp != 0;
    b->flash = *device;
    if (flash_set_reset(&b->flash, NULL, 0, b->flash.cycle, 1) != 0 ||
        flash_rebase_time(&b->flash, 0) != 0 ||
        flash_set_reset(&b->flash, NULL, 0, 0, 0) != 0) {
        flasher_bus_close(b);
        return NULL;
    }
    b->flash.programs = b->flash.erases = 0;
    flash_set_vpp(&b->flash, NULL, 0, 0, 0);
    memcpy(b->cpu->ram + device->geo.base, image, device->geo.size);
    b->cpu->ram[MUX] = 0x2f;
    dct3_set_io_hooks(b->cpu, b, MAD2_ID, 0x20100, serial_read, serial_write);
    dct3_set_io_range2(b->cpu, device->geo.base, 0x810000);
    dct3_boot_at(b->cpu, device->geo.base + 0x40);
    return b;
}
void flasher_bus_close(FlasherBus *b) {
    if (!b) return;
    dct3_core_destroy(b->cpu);
    free(b);
}
static int valid(FlasherBus *b) {
    b->report->pc = dct3_reg(b->cpu, 15) - (b->cpu->cpu.cpsr.t ? 2 : 4);
    return !b->invalid && !b->cpu->illegal_count && !b->cpu->stub_count &&
           !b->cpu->swi_count && cycles(b) < 26000000u * 13u;
}
int flasher_bus_boot(FlasherBus *b, const uint8_t *wire, size_t bytes, FlasherReport *r) {
    if (!b || b->report || !r || !wire || bytes < 4 || bytes > 4098 || (bytes & 1) ||
        ((wire[0] << 8) | wire[1]) != (int)bytes - 2) return 0;
    memset(r, 0, sizeof *r);
    b->report = r;
    b->in = wire;
    b->length = bytes;
    b->out = r->id;
    b->limit = sizeof r->id;
    for (int n = 0; n < 512 && b->phase != LOADER_IN; ++n) {
        dct3_run(b->cpu, 1024);
        if (!valid(b)) return 0;
    }
    return b->phase == LOADER_IN && r->id_size >= 46 && !b->cpu->boot_rom_mapped &&
           !b->flash.programs && !b->flash.erases;
}
int flasher_bus_load(FlasherBus *b, const uint8_t *wire, size_t bytes,
                     uint8_t *reply, size_t count, FlasherReport *r) {
    if (!b || !r || b->report != r || b->phase != LOADER_IN || !wire || !reply ||
        !count || count > 4 + 32 * 4104 || bytes < 12 || bytes > 32768 || (bytes & 1) ||
        ((wire[0] << 8) | wire[1]) != (int)bytes - 2) return 0;
    b->in = wire;
    b->rx = b->tx = 0;
    b->lcd_reader = bytes >= 18 && !memcmp(wire + 14, "DR34", 4);
    b->length = bytes;
    b->out = reply;
    b->limit = count;
    while (b->tx < count) {
        dct3_run(b->cpu, 8192);
        if (!valid(b)) return 0;
    }
    r->program_words = (uint32_t)b->flash.programs;
    r->erases = (uint32_t)b->flash.erases;
    return b->phase == ALGO_OUT && b->rx == bytes && b->tx == count &&
        !b->flash.busy && !b->flash.mode;
}
const uint8_t *flasher_bus_array(const FlasherBus *b) {
    return b->cpu->ram + b->flash.geo.base;
}
