#include <assert.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"

static uint16_t rom[65536];
static Mad2Dsp phone, split;

static uint16_t clock_read(Mad2Dsp *chip)
{
    return chip->bus.read_data(chip, &chip->cpu, 0x58);
}

static void load(Mad2Dsp *chip, uint16_t mode)
{
    const Mad2DspImage image = {
        .program = rom, .program_words = 65536, .die = MAD2_DSP_ROM6, .overlay_end = 0x2000
    };
    assert(mad2_dsp_init(chip, &image));
    uint16_t *code = mad2_dsp_host_window(chip);
    chip->cpu.pc = 0x800;
    code[0] = 0x7758;
    code[1] = mode;
    code[2] = 0x4858; /* LDM CLKMD, A */
    for (unsigned i = 3; i < 600; ++i)
        code[i] = 0xf495;
}

static void profile(uint16_t mode, uint16_t other, uint16_t divider, unsigned delay)
{
    const uint16_t selected = mode & ~DSP_PLL_COUNT;
    const uint16_t retained = selected & ~DSP_PLL_SELECT;
    const unsigned rate = (mode >> 12) + 1;
    load(&phone, mode);
    assert(mad2_dsp_run_until(&phone, 18) == C54_STOP_DEADLINE);
    assert(!mad2_dsp_pll_rate(&phone) && phone.pll.lock_at == delay);
    assert(clock_read(&phone) == mode - 16);
    phone.bus.write_data(&phone, &phone.cpu, 0x58, other);
    assert(phone.pll.lock_at == delay && clock_read(&phone) == mode - 16);
    split = phone;
    mad2_dsp_rebind(&split);
    split.bus.write_data(&split, &split.cpu, 0x58, divider);
    assert(!split.pll.lock_at && clock_read(&split) == retained + (mode & DSP_PLL_COUNT) - 16);
    mad2_dsp_stall(&split, delay);
    assert(!mad2_dsp_pll_rate(&split) && clock_read(&split) == mode - 18);
    assert(mad2_dsp_run_until(&phone, delay - 1) == C54_STOP_DEADLINE);
    assert(!mad2_dsp_pll_rate(&phone) && clock_read(&phone) == selected);
    assert(mad2_dsp_run_until(&phone, delay + 30) == C54_STOP_EVENT);
    assert(phone.cpu.cycles == delay && mad2_dsp_pll_rate(&phone) == rate);
    assert(clock_read(&phone) == (selected | DSP_PLL_STATUS));
    phone.bus.write_data(&phone, &phone.cpu, 0x58, other);
    assert(clock_read(&phone) == (selected | DSP_PLL_STATUS));

    /* A CLKMD write can schedule a divider edge in the same grant
     * as deep sleep. The scheduler has to price the rest at the new rate. */
    split = phone;
    mad2_dsp_rebind(&split);
    split.data[split.cpu.pc] = 0x7758;
    split.data[split.cpu.pc + 1] = divider;
    split.data[split.cpu.pc + 2] = 0xf6e1; /* IDLE 2 */
    assert(mad2_dsp_run_until(&split, delay + 16 * rate) == C54_STOP_EVENT);
    assert(split.cpu.cycles == delay + rate && split.cpu.idle == 2);
    assert(!mad2_dsp_pll_rate(&split) && split.timer.clock == split.cpu.cycles);
    assert(mad2_dsp_run_until(&split, delay + rate + 8) == C54_STOP_DEADLINE);

    /* Issue one clock before the end of the MCU clock. Pay the remainder
     * of STM at divider rate. The read-only status pin lags by four. */
    assert(mad2_dsp_run_until(&phone, delay + rate - 1) == C54_STOP_DEADLINE);
    unsigned pc = phone.cpu.pc;
    phone.data[pc] = 0x7758;
    phone.data[pc + 1] = divider;
    uint64_t start = phone.cpu.cycles;
    assert(mad2_dsp_run_until(&phone, start + 10) == C54_STOP_EVENT);
    assert(phone.cpu.cycles == start + 1 && phone.cpu.remaining == 1);
    assert(!mad2_dsp_pll_rate(&phone) && clock_read(&phone) == retained + 1);
    split = phone;
    mad2_dsp_rebind(&split);
    assert(mad2_dsp_run_until(&split, start + 3) == C54_STOP_DEADLINE);
    assert(clock_read(&split) == retained + 1);
    assert(mad2_dsp_run_until(&split, start + 4) == C54_STOP_DEADLINE);
    assert(clock_read(&split) == retained);
    split.bus.write_data(&split, &split.cpu, 0x58, 0);
    assert(!clock_read(&split));
    split.bus.write_data(&split, &split.cpu, 0x58, other);
    assert(split.pll.lock_at > split.cpu.cycles && clock_read(&split) == other);
}

int main(void)
{
    assert(dsp_pll_quarters(0xf006) == 4);
    assert(dsp_pll_quarters(0x2806) == 6);
    assert(dsp_pll_quarters(0x7806) == 7);
    profile(0x3146, 0x51ee, 0xfffd, 324);
    profile(0x51ee, 0x3146, 0x0000, 492);
    return 0;
}
