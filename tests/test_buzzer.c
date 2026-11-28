/* Acoustic output checks, using measured reference bands rather than a copy
 * of the oscillator's divider/phase implementation. No firmware is needed. */
#include "host/buzzer.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum { COUNT = BUZZER_OUTPUT_HZ };
static int16_t samples[COUNT];

static double band(double frequency)
{
    double real = 0, imag = 0;
    for (unsigned i = 0; i < COUNT; ++i) {
        double phase = 6.283185307179586 * frequency * i / BUZZER_OUTPUT_HZ;
        real += samples[i] * cos(phase);
        imag += samples[i] * sin(phase);
    }
    return hypot(real, imag) / COUNT;
}

static void test_reference_pitch_and_upper_harmonics(void)
{
    BuzzerVoice voice;
    buzzer_voice_reset(&voice);
    for (unsigned i = 0; i < 4096; ++i)
        (void)buzzer_voice_sample(&voice, 9856, 1);
    unsigned clipped = 0;
    for (unsigned i = 0; i < COUNT; ++i) {
        samples[i] = buzzer_voice_sample(&voice, 9856, 1);
        clipped += samples[i] == 32767 || samples[i] == -32768;
    }
    /* LockChime's first stable period is about 1319 Hz; its strongest band
     * is the third harmonic, with a substantial fourth above 4 kHz. */
    double best = 0, strongest = 0;
    for (double hz = 1316; hz <= 1322; hz += .1) {
        double energy = band(3 * hz);
        if (energy > strongest) { strongest = energy; best = hz; }
    }
    double first = band(best), third = band(3*best), fourth = band(4*best);
    fprintf(stderr, "buzzer reference: fundamental=%.2f third/fundamental=%.2f dB fourth/fundamental=%.2f dB clipped=%u\n",
            best, 20*log10(third/first), 20*log10(fourth/first), clipped);
    assert(best > 1318 && best < 1320);
    assert(third > first * 5.62); /* >=15 dB; old filtered square fails. */
    assert(fourth > first * 2);
    assert(third > 100);
    assert(clipped == 0);
}

static void test_silence_enable_release_and_invalid_dividers(void)
{
    BuzzerVoice voice;
    buzzer_voice_reset(&voice);
    for (unsigned i = 0; i < COUNT/10; ++i)
        assert(buzzer_voice_sample(&voice, 9856, 0) == 0);
    int peak = 0;
    for (unsigned i = 0; i < COUNT/10; ++i) {
        int value = abs(buzzer_voice_sample(&voice, 9856, 1));
        if (value > peak) peak = value;
    }
    assert(peak > 1000);
    int ringdown = 0;
    for (unsigned i = 0; i < COUNT/5; ++i) {
        int value = buzzer_voice_sample(&voice, 0, 0);
        if (i < COUNT/100 && value) ringdown = 1;
        if (i >= COUNT/8) assert(value == 0);
    }
    assert(ringdown);
    for (unsigned divider = 0; divider < 542; ++divider)
        assert(buzzer_voice_sample(&voice, (uint16_t)divider, 1) == 0);
}

int main(void)
{
    test_reference_pitch_and_upper_harmonics();
    test_silence_enable_release_and_invalid_dividers();
    puts("buzzer PASS");
    return 0;
}
