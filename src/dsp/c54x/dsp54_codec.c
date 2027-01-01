/* COBBA sample timing and the two directions of a single McBSP0 frame. */
#include "dsp54_codec.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_diag.h"
#include "host/audio.h"
#include "hw/cobba/cobba_audio.h"
#include "mu4/board.h"

/* NSE-1 v5.30 polls the receiver for a transmitted test word at boot.
 * Keep the host-cycle window separate from the sample clock. */
bool dsp54_codec_boot_echo(Dsp54 *core, uint64_t host_cycle, uint64_t *first_echo)
{
    const uint16_t tx = dsp54_serial_tx_word(core, 0u);
    if (tx != dsp54_serial_rx_word(core, 0u)) {
        dsp54_serial_receive_word(core, 0u, tx);
        if (tx == 0x0aaau && !*first_echo)
            *first_echo = host_cycle ? host_cycle : 1u;
    }
    return *first_echo && host_cycle > *first_echo + 2000000u;
}

static bool alaw_selected(Dsp54CodecPort port)
{
    return !port.rom56 && dsp54_bsp0_8bit(port.core);
}

/* Every serial clock edge transfers a word, even with the microphone
 * disconnected. Encode silence in the currently selected wire format. */
uint16_t dsp54_codec_input(bool alaw, bool present, int16_t sample)
{
    int16_t input = present ? sample : 0;
    return alaw ? cobba_audio_alaw_word(input) : cobba_audio_adc_word(input);
}

void dsp54_codec_output(Dsp54CodecPort port, uint16_t word, uint64_t cycle)
{
    if (!port.handset)
        return;
    /* ROM6 negates the earpiece samples at DXR (bench-c67f, 0xC6B2).
     * Correct polarity for presentation only. DXR and its trace stay raw. */
    const uint16_t *reg = port.regs->reg;
    int16_t sample = alaw_selected(port)
        ? cobba_audio_ear_sample(cobba_audio_alaw_sample(word), reg[9])
        : cobba_audio_present_sample(word, reg[9], port.rom56);
    if (port.mu4 && (reg[8] & COBBA_AUDIO_HF))
        mu4_board_xear(port.mu4, cycle, sample);
    int16_t routed = emu_audio_cobba_output(port.handset, reg[8], reg[9], reg[7], sample);
    emu_audio_deliver_codec_frame(port.handset, cycle, routed);
    dsp54_diag_pcm_sample(routed);
}

uint16_t dsp54_codec_transfer(Dsp54CodecPort port, uint64_t cycle)
{
    const uint16_t *reg = port.regs->reg;
    int16_t mic = 0;
    bool present = port.handset &&
        emu_audio_cobba_mic_connected(port.handset, reg[8], reg[9], reg[7]) &&
        emu_audio_codec_sample_input(port.handset, cycle, &mic);
    uint16_t input = dsp54_codec_input(alaw_selected(port), present, mic);
    dsp54_serial_receive_word(port.core, 0u, input);

    /* DXR holds the previous output. Capture it on every frame, including
     * repeats, before RINT0 lets the DSP replace it. */
    uint16_t output = dsp54_serial_tx_word(port.core, 0u);
    dsp54_codec_output(port, output, cycle);
    return output;
}
