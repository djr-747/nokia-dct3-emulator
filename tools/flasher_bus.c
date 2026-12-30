/* Reuse the machine's ARM and NOR implementations, with PUP clock and serial
 * data supplied by a local cable. A host sends the ROM length, BT2 and
 * algorithm over the serial register. No direct PC changes or RAM injection. */
#include "flasher_bus.h"
#include "core/dct3_core.h"
#include "core/dct3_clock.h"
#include "hw/ccont/ccont.h"
#include "harness/arm_boot_image.h"
#include "hw/mad2/mmio.h"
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
    WdtState watchdog;
    CcontState ccont;
    RtcState rtc;
    GensioSpec serial;
    const uint8_t *adc_route;
    uint8_t irq, power_off, reset_ctrl;
    uint32_t epoch, wait_start;
    const char *error;
};

/* The service core uses the same rebasing ARM counter as the handset.
 * D3FP/1 reports 32-bit cycle stamps. Bound a live exchange below wrap,
 * allowing even the longest single MAD interval to complete. */
#define CABLE_CYCLE_LIMIT (300u * DCT3_ARM_HZ)

static uint32_t cycles(const FlasherBus *b) {
    return b->epoch + (uint32_t)b->cpu->cpu.cycles;
}

static void power_init(FlasherBus *b, const ModelProfile *profile) {
    const GensioSpec *g = &profile->gensio;
    b->serial = *g;
    if (!g->start) b->serial.start = IO_GENSIO_START;
    if (!g->ccont_w) b->serial.ccont_w = IO_GENSIO_CCONT_W;
    if (!g->ccont_r) b->serial.ccont_r = IO_GENSIO_CCONT_R;
    b->adc_route = profile->adc_route;
    ccont_init(&b->ccont, profile->battery.vbatt, profile->battery.bsi,
               profile->battery.temp, profile->battery.charger, profile->ccont_poweron_int);
    b->reset_ctrl = MAD2_RESET_COLD;
    wdt_init(&b->watchdog, 0, false);
}

static void power_write(FlasherBus *b, uint32_t pc, uint32_t offset, uint8_t value) {
    if (offset == IO_CTSI_WDT) {
        wdt_write_mad(&b->watchdog, cycles(b), value);
    } else if (offset == b->serial.start) {
        b->ccont.have_addr = 0;
    } else if (offset == b->serial.ccont_w) {
        const CcontPorts ports = {
            .irq_pending = &b->irq, .power_off = &b->power_off,
            .io_pc = pc, .adc_route = b->adc_route,
        };
        ccont_byte(&b->ccont, &b->rtc, &b->watchdog, cycles(b), &ports, value);
    }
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
        return flash_read_at(&b->flash, b->cpu->ram, DCT3_RAM_MASK, cycles(b), a, size);
    }
    if (addr == MAD2_ID) return b->asic;
    if (addr == MAD2_ID + 1) return b->reset_ctrl;
    if (addr == MAD2_ID + IO_CTSI_WDT) return wdt_read_mad(&b->watchdog, cycles(b));
    if (addr == MAD2_ID + b->serial.ccont_r)
        return ccont_read(&b->ccont, &b->rtc, cycles(b));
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
    FlasherBus *b = ctx;
    if (addr >= b->flash.geo.base) {
        if (addr - b->flash.geo.base >= b->flash.geo.size) return;
        flash_advance_to(&b->flash, b->cpu->ram, DCT3_RAM_MASK, cycles(b));
        flash_write(&b->flash, b->cpu->ram, DCT3_RAM_MASK, flash_address(b, addr), value, size);
        return;
    }
    if (size == 1) power_write(b, pc, addr - MAD2_ID, (uint8_t)value);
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
const char *flasher_bus_error(const FlasherBus *b) {
    return b ? b->error : NULL;
}

/* A reset loses the serial exchange and the volatile processor state.
 * The caller retains only batches that completed before this exchange. */
static void watchdog_restart(FlasherBus *b, uint32_t now, WatchdogSource source) {
    DCT3Core *cpu = b->cpu;
    b->error = source == WDT_CCONT ? "CCONT watchdog reset" : "MAD watchdog reset";
    b->report->stopped = now;
    if (flash_set_reset(&b->flash, cpu->ram, DCT3_RAM_MASK, now, 1) ||
        flash_rebase_time(&b->flash, 0) ||
        flash_set_reset(&b->flash, cpu->ram, DCT3_RAM_MASK, 0, 0)) {
        b->error = "NOR reset failed";
        return;
    }
    flash_set_vpp(&b->flash, cpu->ram, DCT3_RAM_MASK, 0, 0);
    memset(cpu->ram, 0, b->flash.geo.base);
    cpu->ram[MUX] = 0x2f;
    b->phase = ROM_IN;
    b->report->watchdog_reset = 1;
    b->epoch = 0;
    b->reset_ctrl = MAD2_RESET_WATCHDOG;
    wdt_init(&b->watchdog, 0, false);
    dct3_boot_at(cpu, b->flash.geo.base + 0x40);
}

/* Check the edge after every retired instruction, including self-branches.
 * A guest is free to reload or disable either counter during the wait. */
static int service_step(FlasherBus *b) {
    DCT3Core *cpu = b->cpu;
    uint32_t before = (uint32_t)cpu->cpu.cycles;
    dct3_step(cpu);
    if ((uint32_t)cpu->cpu.cycles < before) b->epoch += DCT3_EVENT_SLICE;
    const uint32_t now = cycles(b);
    if (b->power_off) {
        b->error = "CCONT power-off";
    } else if (b->watchdog.tripped ||
               (b->watchdog.deadline_cyc && now >= b->watchdog.deadline_cyc)) {
        watchdog_restart(b, now, wdt_advance(&b->watchdog, now));
        return 0;
    } else if (now >= CABLE_CYCLE_LIMIT) {
        b->error = "Cable cycle limit";
    } else if (!b->invalid && !cpu->illegal_count && !cpu->stub_count && !cpu->swi_count) {
        return 1;
    } else {
        b->error = "Invalid service instruction or serial exchange";
    }
    b->report->stopped = now;
    return 0;
}

static void sample_pc(FlasherBus *b) {
    b->report->pc = dct3_reg(b->cpu, 15) - (b->cpu->cpu.cpsr.t ? 2 : 4);
}

int flasher_bus_boot(FlasherBus *b, const ModelProfile *profile,
                     const uint8_t *wire, size_t bytes, FlasherReport *r) {
    if (!b || !profile || b->report || !r || !wire || bytes < 4 || bytes > 4098 || (bytes & 1) ||
        ((wire[0] << 8) | wire[1]) != (int)bytes - 2) return 0;
    power_init(b, profile);
    memset(r, 0, sizeof *r);
    b->report = r;
    b->in = wire;
    b->length = bytes;
    b->out = r->id;
    b->limit = sizeof r->id;
    while (b->phase != LOADER_IN)
        if (!service_step(b)) return 0;
    b->wait_start = cycles(b);
    sample_pc(b);
    return b->phase == LOADER_IN && r->id_size >= 46 && !b->cpu->boot_rom_mapped &&
           !b->flash.programs && !b->flash.erases;
}

int flasher_bus_wait(FlasherBus *b, uint64_t elapsed) {
    if (!b || b->error || b->phase != LOADER_IN) return 0;
    while (cycles(b) - b->wait_start < elapsed)
        if (!service_step(b)) return 0;
    sample_pc(b);
    return 1;
}

int flasher_bus_load(FlasherBus *b, const uint8_t *wire, size_t bytes,
                     uint8_t *reply, size_t count, FlasherReport *r) {
    if (!b || b->error || !r || b->report != r || b->phase != LOADER_IN || !wire || !reply ||
        !count || count > 4 + 32 * 4104 || bytes < 12 || bytes > 32768 || (bytes & 1) ||
        ((wire[0] << 8) | wire[1]) != (int)bytes - 2) return 0;
    b->in = wire;
    b->rx = b->tx = 0;
    b->lcd_reader = bytes >= 18 && !memcmp(wire + 14, "DR34", 4);
    b->length = bytes;
    b->out = reply;
    b->limit = count;
    while (b->tx < count)
        if (!service_step(b)) return 0;
    sample_pc(b);
    r->program_words = (uint32_t)b->flash.programs;
    r->erases = (uint32_t)b->flash.erases;
    return b->phase == ALGO_OUT && b->rx == bytes && b->tx == count &&
        !b->flash.busy && !b->flash.mode;
}
const uint8_t *flasher_bus_array(const FlasherBus *b) {
    return b->cpu->ram + b->flash.geo.base;
}
