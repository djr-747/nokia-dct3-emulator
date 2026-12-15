#include <SDL.h>
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "gui_mic.h"
#include "host/pcm_input.h"

static SDL_AudioSpec capture;
static unsigned rate, quantum;
const char *SDL_GetError(void) { return "test capture device"; }
void SDL_AtomicLock(SDL_SpinLock *lock) { assert(!*lock); *lock = 1; }
void SDL_AtomicUnlock(SDL_SpinLock *lock) { assert(*lock); *lock = 0; }
int SDL_InitSubSystem(Uint32 flags) { (void)flags; return 0; }
SDL_AudioDeviceID SDL_OpenAudioDevice(const char *device, int input,
    const SDL_AudioSpec *want, SDL_AudioSpec *have, int allowed)
{
    (void)device; (void)allowed; assert(input);
    *have = *want; have->freq = (int)rate; have->samples = (Uint16)quantum;
    capture = *have; return 42;
}
void SDL_CloseAudioDevice(SDL_AudioDeviceID device) { assert(device == 42); }
void SDL_PauseAudioDevice(SDL_AudioDeviceID device, int pause)
{ assert(device == 42 && !pause); }
int gui_audio_prefer_pipewire(void) { return 0; }
void gui_audio_clear_pipewire_hint(void) {}

static void idle_then_speak(unsigned source_rate, unsigned callback, unsigned bound)
{
    rate = source_rate; quantum = callback;
    unsigned count = rate / 2;
    int16_t *source = malloc(count * sizeof *source);
    int16_t *storage = malloc(65536 * sizeof *storage);
    assert(source && storage);
    for (unsigned n = 0; n < count; ++n)
        source[n] = (int16_t)((int)(n * 2731u % 20001u) - 10000);
    PcmInputAdapter reference;
    assert(pcm_input_configure(&reference,storage,65536,rate,8000,bound));
    gui_mic_open(1,0,8000);
    assert(gui_pcm_source_active());
    /* Capture continues during idle, with no ADC demand. On the first real
     * consumption, speech must start from the bounded recent input. */
    for (unsigned at = 0; at < count;) {
        unsigned n = count - at < quantum ? count - at : quantum;
        pcm_input_push(&reference,source+at,n);
        capture.callback(capture.userdata,(Uint8 *)(source+at),(int)n*2);
        at += n;
    }
    for (unsigned n = 0; n < 200; ++n) {
        int16_t actual, expected;
        assert(pcm_input_next(&reference,&expected));
        assert(gui_pcm_source(NULL, 1, 0, &actual));
        assert(actual == expected);
    }
    assert(reference.metrics.latency_drops == count - bound);
    gui_mic_close(); assert(!gui_pcm_source_active());
    free(source); free(storage);
}
static void meter_requires_codec_input(void)
{
    rate = 8000; quantum = 64;
    int16_t samples[128];
    for (unsigned i = 0; i < 128; ++i)
        samples[i] = 5000;
    gui_mic_open(1, 1, 8000);
    capture.callback(capture.userdata, (Uint8 *)samples, sizeof samples);
    GuiHostStatus host = {0};
    gui_mic_status(&host, 0, 100);
    assert(host.mic_enabled && !host.mic_routed && !host.mic_peak);

    gui_mic_status(&host, 1, 120);
    assert(host.mic_routed && !host.mic_peak);
    capture.callback(capture.userdata, (Uint8 *)samples, sizeof samples);
    gui_mic_status(&host, 1, 140);
    assert(host.mic_routed && !host.mic_peak);
    int16_t delivered = 0;
    assert(gui_pcm_source(NULL, 1, 0, &delivered));
    gui_mic_status(&host, 1, 160);
    assert(delivered == 5000 && host.mic_peak == 5000u);
    gui_mic_status(&host, 0, 161);
    assert(host.mic_enabled && !host.mic_routed && !host.mic_peak);
    gui_mic_close();
}

int main(void)
{
    assert(!setenv("GUIMIC","1",1)); unsetenv("GUIMIC_RECORD");
    idle_then_speak(8000,64,480);
    idle_then_speak(44100,512,2646);
    idle_then_speak(48000,1024,2880);
    idle_then_speak(48000,4096,8192);
    idle_then_speak(96000,4096,8192);
    meter_requires_codec_input();
    puts("GUI live mic idle backlog: recent speech, quantum margin and FIR preservation PASS");
    return 0;
}
