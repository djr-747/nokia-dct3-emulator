#include <assert.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"
#include "dsp/host/dsp_hpi.h"

static Mad2Dsp chip;
static uint16_t rom[65536];

static void run(unsigned clocks)
{
    assert(mad2_dsp_run_until(&chip, chip.cpu.cycles + clocks) == C54_STOP_DEADLINE);
    mad2_hpi_resolve(&chip.hpi, chip.cpu.cycles);
}

static void host_stores(unsigned count)
{
    for (unsigned i = 0; i < count; i++)
        mad2_dsp_host_write(&chip, DSP_HPI_HOST_BASE, 0x1234 + i, true);
}

static void placement(void)
{
    const Mad2DspImage image = { .die = MAD2_DSP_ROM6, .program = rom,
        .program_words = 65536, .overlay_end = 0x2000 };
    assert(mad2_dsp_init(&chip, &image));
    /* 8210 scalar matrices, 24 families and both aperture edges. */
    const uint16_t addresses[] = { 0x7ff, 0x800, 0xfff, 0x1000 };
    for (unsigned i = 0; i < 4; i++) {
        unsigned extra = i == 1 || i == 2;
        for (unsigned op = 0; op < 0x3000; op += 0x200) {
            mad2_dsp_reset(&chip);
            chip.cpu.pc = 0x1100;
            chip.cpu.ar[2] = addresses[i];
            chip.data[0x1100] = 0xec07;
            chip.data[0x1101] = op | 0x82;
            chip.data[0x1102] = op | 0xf8;
            chip.data[0x1103] = addresses[i];
            run(9 + extra);
            assert(chip.cpu.retired == 9 && chip.cpu.pc == 0x1102 && !chip.cpu.remaining);
            run(2 + extra);
            assert(chip.cpu.retired == 10 && chip.cpu.pc == 0x1104 && !chip.cpu.remaining);
        }
    }
    mad2_dsp_reset(&chip);
    chip.cpu.pc = 0x1100;
    chip.cpu.ar[2] = 0x7ff;
    chip.data[0x800] = 4;
    chip.data[0x1100] = 0xec01;
    chip.data[0x1101] = 0x2692; /* SQUR *AR2+,A */
    chip.data[0x1102] = 0xec07;
    chip.data[0x1103] = 0x7692; /* ST #lk,*AR2+ */
    chip.data[0x1104] = 0x2468;
    chip.data[0x1105] = 0x6082; /* CMPM *AR2,#0 */
    chip.data[0x1106] = 0;
    run(3);
    assert(chip.cpu.remaining == 1 && chip.cpu.acc[0] == 16 && chip.cpu.t == 4);
    run(11);
    assert(!chip.cpu.remaining && chip.cpu.pc == 0x1105 && chip.cpu.ar[2] == 0x809);
    assert(chip.data[0x801] == 0x2468 && chip.data[0x808] == 0x2468);
    run(2);
    assert(chip.cpu.remaining == 1);
    run(1);
    assert(!chip.cpu.remaining && chip.cpu.pc == 0x1107);
}

int main(void)
{
    const Mad2DspImage image = { .die = MAD2_DSP_ROM4, .program = rom,
        .program_words = 65536, .overlay_end = 0x2800 };
    assert(mad2_dsp_init(&chip, &image));
    /* Code in the window exercises the separate program bus. */
    chip.cpu.pc = 0x810;
    chip.cpu.ar[2] = DSP_HPI_DATA_BASE;
    chip.cpu.ar[3] = DSP_HPI_DATA_BASE + DSP_HPI_WORD_COUNT - 1;
    chip.data[0x810] = 0x1282; /* LDU *AR2,A */
    chip.data[0x811] = 0x8083; /* STL A,*AR3 */
    chip.data[0x812] = 0xf495;
    chip.data[0x813] = 0xf495;
    chip.data[0x814] = 0xf4e1;
    mad2_dsp_stall(&chip, UINT32_MAX);
    host_stores(10);
    assert(!chip.hpi.waits);
    run(0);
    assert(chip.hpi.stores == 10);
    run(1);
    assert(chip.cpu.acc[0] == 0x123d && !chip.hpi.stores);
    assert(mad2_hpi_take(&chip.hpi, 4) == 4);
    assert(mad2_hpi_take(&chip.hpi, 4) == 4);
    assert(mad2_hpi_take(&chip.hpi, 4) == 2);

    /* Access on both sides of one boundary still costs one wait. */
    host_stores(1);
    mad2_dsp_host_write(&chip, DSP_HPI_HOST_BASE, 0xa55a, false);
    mad2_dsp_host_write(&chip, DSP_HPI_HOST_LAST + 1, 0, true);
    run(1);
    assert(mad2_dsp_host_read(&chip, DSP_HPI_HOST_LAST - 1) == 0x123d);
    assert(mad2_dsp_host_read(&chip, DSP_HPI_HOST_BASE) == 0xa55a);
    assert(mad2_hpi_take(&chip.hpi, 10) == 1);
    host_stores(3); /* Only the preceding instruction accesses HPI. */
    run(1);
    assert(mad2_hpi_take(&chip.hpi, 10) == 3);
    host_stores(2); /* Only fetches in the aperture. */
    run(5);
    assert(chip.cpu.idle == 1 && !chip.hpi.waits);
    host_stores(1);
    assert(!chip.hpi.stores && !chip.hpi.waits);
    assert(mad2_dsp_host_read(&chip, DSP_HPI_HOST_BASE) == 0x1234);
    placement();
    return 0;
}
