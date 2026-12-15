#include <assert.h>
#include <stddef.h>
#include "dsp/c54x/chips/baseband/mad2_dsp.h"
#include "dsp/c54x/chips/vc5416/vc5416.h"

static uint16_t rom[65536];
static Mad2Dsp phone;
static Vc5416 music;

int main(void)
{
    const Mad2DspImage image = { .die = MAD2_DSP_ROM6, .program = rom,
                                  .program_words = 65536, .overlay_end = 0x2000 };
    assert(mad2_dsp_init(&phone, &image));
    vc5416_init(&music, NULL, (Vc5416Pins){ 0 });
    vc5416_set_mode(&music, C54_OVLY | C54_DROM);
    /* Both chips execute ST #value, *(a007h) followed by LDU *(a007h), A. */
    const uint16_t code[] = { 0x76f8, 0xa007, 0x1234, 0x12f8, 0xa007 };
    uint16_t *host = mad2_dsp_host_window(&phone);
    for (unsigned i = 0; i < 5; ++i) {
        host[i] = code[i];
        assert(vc5416_program_store(&music, 0x800u + i, code[i]));
    }
    phone.cpu.pc = music.cpu.pc = 0x800;
    for (unsigned i = 1; i <= 5; ++i) {
        assert(c54_run_until(&phone.cpu, i) == C54_STOP_DEADLINE);
        assert(c54_run_until(&music.cpu, i) == C54_STOP_DEADLINE);
        assert(phone.cpu.pc == music.cpu.pc && phone.cpu.retired == music.cpu.retired);
    }
    assert(phone.cpu.acc[0] == 0 && music.cpu.acc[0] == 0x1234);
    mad2_dsp_reset(&phone);
    assert(music.cpu.pc == 0x805 && music.cpu.cycles == 5 && music.cpu.retired == 2);
    assert(vc5416_data_read(&music, 0xa007) == 0x1234);
    return 0;
}
