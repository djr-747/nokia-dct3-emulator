#include <assert.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"

enum { START = 0x1000 };
static Mad2Dsp chip, restored;
static uint16_t rom[65536];

typedef struct {
    Mad2Dsp *owner;
    unsigned reads, writes, port, pc, value;
    uint64_t clock, deadline, schedule;
} Device;

static void output(void *context, uint16_t port, uint16_t value, uint16_t pc)
{
    Device *d = context;
    d->port = port;
    d->pc = pc;
    d->value = value;
    d->clock = d->owner->cpu.cycles;
    d->deadline = d->schedule;
    d->writes++;
}

static uint16_t input(void *context, uint16_t port, uint16_t pc)
{
    Device *d = context;
    d->port = port;
    d->pc = pc;
    d->clock = d->owner->cpu.cycles;
    d->deadline = d->schedule;
    d->reads++;
    return 0x4567;
}

static void setup(Device *device, Mad2DspDie die)
{
    Mad2DspImage image = { .program = rom, .program_words = 65536,
                           .overlay_end = 0x2000, .die = die };
    assert(mad2_dsp_init(&chip, &image));
    *device = (Device){ .owner = &chip };
    chip.ports = (Mad2DspPorts){ input, output, device };
    chip.port_deadline = &device->deadline;
    chip.cpu.pc = START;
    chip.cpu.sp = 0x2000;
    chip.cpu.pmst = C54_OVLY;
    chip.cpu.ar[2] = 0x300;
    chip.cpu.ar[3] = 0x301;
    chip.data[0x300] = 0x1234;
    chip.data[START] = 0x7582; /* PORTW *AR2, FF0E */
    chip.data[START + 1] = 0xff0e;
    chip.data[START + 2] = 0x7493; /* PORTR 010E, *AR3+ */
    chip.data[START + 3] = 0x010e;
}

static void interlock(Mad2DspDie die)
{
    Device d;
    setup(&d, die);
    unsigned output_port = die == MAD2_DSP_ROM4 ? 0xff0e : 14;
    unsigned input_port = die == MAD2_DSP_ROM4 ? 0x010e : 14;
    assert(mad2_dsp_run_until(&chip, 3) == C54_STOP_DEADLINE);
    assert(d.writes == 1 && d.value == 0x1234 && d.port == output_port && d.pc == START && !d.clock);
    assert(chip.bus.io_write_at == 9 && chip.cpu.retired == 1);
    assert(mad2_dsp_run_until(&chip, 7) == C54_STOP_DEADLINE);
    assert(chip.cpu.io_wait && chip.cpu.pc == START + 2 && !d.reads);
    c54_nmi(&chip.cpu);
    assert(chip.cpu.nmi && chip.cpu.sp == 0x2000);
    restored = chip;
    mad2_dsp_rebind(&restored);
    d.owner = &restored;
    assert(mad2_dsp_run_until(&restored, 10) == C54_STOP_DEADLINE);
    assert(restored.cpu.ar[3] == 0x301 && !d.reads);
    assert(mad2_dsp_run_until(&restored, 11) == C54_STOP_DEADLINE);
    assert(d.reads == 1 && d.port == input_port && d.pc == START + 2 && d.clock == 10);
    assert(restored.cpu.remaining == 9 && restored.data[0x301] == 0x4567);
    assert(mad2_dsp_run_until(&restored, 21) == C54_STOP_DEADLINE);
    assert(restored.cpu.pc == 4 && restored.data[0x1fff] == START + 4);
    assert(d.reads == 1 && d.writes == 1 && restored.cpu.ar[3] == 0x302);
}

static void timing(Mad2DspDie die)
{
    Device d;
    setup(&d, die);
    d.schedule = 1;
    assert(mad2_dsp_run_until(&chip, 8) == C54_STOP_EVENT);
    assert(chip.cpu.cycles == 1 && chip.cpu.remaining == 2 && d.writes == 1);
    d.deadline = 0;
    d.schedule = 2;
    assert(mad2_dsp_run_until(&chip, 12) == C54_STOP_EVENT);
    assert(chip.cpu.cycles == 11 && chip.cpu.remaining == 9);
    assert(d.reads == 1 && d.writes == 1 && d.clock == 10);

    /* 6110 rx_wait, subtracting the empty timer bracket. */
    static const unsigned clocks32[] = { 290, 130, 194, 66 };
    static const uint16_t waits[] = { 0x7fff, 0x2fff, 0x4fff, 0x0fff };
    for (unsigned i = 0; i < sizeof waits / sizeof waits[0]; ++i) {
        setup(&d, die);
        chip.data[0x28] = waits[i];
        chip.data[START] = 0xec1f;  /* RPT #31 */
        chip.data[START + 1] = 0x7482;
        chip.data[START + 2] = 0x27;
        assert(mad2_dsp_run_until(&chip, clocks32[i]) == C54_STOP_DEADLINE);
        assert(d.reads == 32 && chip.cpu.retired == 33 && !chip.cpu.remaining);
    }

    for (unsigned high = 0; high < 2; high++) {
        for (unsigned write = 0; write < 2; write++) {
            setup(&d, die);
            chip.data[0x28] = high ? 0x7fff : 0x2000;
            chip.data[START] = 0xec07; /* RPT #7 */
            chip.data[START + 1] = write ? 0x7582 : 0x7482;
            chip.data[START + 2] = 14;
            unsigned clocks = write ? (high ? 67 : 32) : (high ? 74 : 34);
            assert(mad2_dsp_run_until(&chip, clocks) == C54_STOP_DEADLINE);
            assert(d.reads + d.writes == 8 && chip.cpu.retired == 9);
            assert(chip.cpu.pc == START + 3 && !chip.cpu.remaining);
        }
    }
}

static void setup_registers(void)
{
    Device d;
    setup(&d, MAD2_DSP_ROM4);
    /* NSE-3 rx_rate, rx_wait, rx_post, rx_ramp and rx_load. Record
     * each access separately so a time offset cannot cancel. */
    chip.data[START] = 0x7328; /* MVMD SWWSR, 0302h */
    chip.data[START + 1] = 0x302;
    chip.data[START + 2] = 0x7228; /* MVDM 0300h, SWWSR */
    chip.data[START + 3] = 0x300;
    chip.data[START + 4] = 0x7358; /* MVMD CLKMD, 0303h */
    chip.data[START + 5] = 0x303;
    for (unsigned n = 1; n <= 3; ++n) {
        assert(mad2_dsp_run_until(&chip, 3*n - 1) == C54_STOP_DEADLINE);
        assert(chip.cpu.remaining == 1);
        assert(mad2_dsp_run_until(&chip, 3*n) == C54_STOP_DEADLINE);
        assert(!chip.cpu.remaining && chip.cpu.retired == n);
    }
    assert(chip.data[0x302] == 0x7fff && chip.data[0x28] == 0x1234);
    assert(chip.data[0x303] == 0);
}

static void doorbell(void)
{
    Device d;
    setup(&d, MAD2_DSP_ROM4);
    for (unsigned i = 0; i < 4; i++) {
        chip.data[START + 2*i] = 0x7729; /* STM #value, BSCR */
        chip.data[START + 2*i + 1] = i == 2 ? 0 : 8;
    }
    assert(mad2_dsp_run_until(&chip, 1) == C54_STOP_DEADLINE && chip.hint_edges == 1);
    assert(mad2_dsp_run_until(&chip, 6) == C54_STOP_DEADLINE && chip.hint_edges == 1);
    assert(mad2_dsp_run_until(&chip, 8) == C54_STOP_DEADLINE && chip.hint_edges == 2);
}

static void serial(void)
{
    Device device;
    setup(&device, MAD2_DSP_ROM6);
    Mad2Serial *sp = &chip.serial[0];
    chip.data[START] = 0x7722;  /* STM #control,SPC0 */
    chip.data[START + 1] = 0xc008;
    chip.data[START + 2] = 0x7722;
    chip.data[START + 3] = 0xc0c8;
    chip.data[START + 4] = 0x4820; /* LDM DRR0,A */
    chip.data[START + 5] = 0x8821; /* STLM A,DXR0 */
    assert(mad2_dsp_run_until(&chip, 2) == C54_STOP_DEADLINE);
    assert(sp->control == 0xc008 && !mad2_serial_frame(sp, 0x1234));
    assert(mad2_dsp_run_until(&chip, 4) == C54_STOP_DEADLINE);
    assert(sp->control == 0xc0c8 && mad2_serial_frame(sp, 0x9876));
    assert(!mad2_serial_frame(sp, 0xabcd) && (sp->status & MAD2_RSRFULL));
    assert(mad2_dsp_run_until(&chip, 6) == C54_STOP_DEADLINE);
    assert(sp->tx == 0x9876 && !(sp->status & (MAD2_RRDY | MAD2_RSRFULL | MAD2_XRDY)));
    assert(mad2_serial_frame(sp, 0x2468) && (sp->status & MAD2_XRDY));
    Mad2Serial *other = &chip.serial[1];
    chip.bus.write_data(&chip, &chip.cpu, MAD2_SP1 + MAD2_SPC, 0xc0ce);
    chip.bus.write_data(&chip, &chip.cpu, MAD2_SP1 + MAD2_DXR, 0x34fe);
    assert(mad2_serial_frame(other, 0) && other->rx == 0xfe && sp->rx == 0x2468);
    chip.bus.write_data(&chip, &chip.cpu, MAD2_SP1 + MAD2_BSPCE, MAD2_FE);
    assert(!mad2_serial_byte(other));
    mad2_dsp_reset(&chip);
    assert(!sp->control && !other->control && sp->status == MAD2_XRDY);
}

int main(void)
{
    interlock(MAD2_DSP_ROM4);
    interlock(MAD2_DSP_ROM6);
    timing(MAD2_DSP_ROM4);
    timing(MAD2_DSP_ROM6);
    setup_registers();
    doorbell();
    serial();
    return 0;
}
