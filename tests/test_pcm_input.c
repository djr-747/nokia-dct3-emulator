#include "host/pcm_input.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double pi = 3.14159265358979323846;

/* Direct definition of the original FIR, independent of the optimized
 * contiguous history spans. Exercise cold history and both ring wraps. */
static int32_t reference_filtered(const PcmInputAdapter *a, unsigned ahead)
{
    int64_t sum = 0;
    for (unsigned k = 0; k < a->filter_taps; ++k) {
        int16_t sample = 0;
        if (k <= ahead)
            sample = a->storage[(a->read_sequence + ahead-k) % a->capacity];
        else if (k-ahead <= a->history_count)
            sample = a->history[(a->history_head-(k-ahead)) & (PCM_INPUT_FILTER_CAPACITY-1u)];
        sum += (int64_t)sample * a->filter[k];
    }
    return (int32_t)(sum >= 0 ? (sum + (1ll<<29)) / (1ll<<30) :
                              -((-sum + (1ll<<29)) / (1ll<<30)));
}

static void test_fir_matches_scalar_definition(void)
{
    const unsigned rates[] = {8001,16000,44100,48000,96000,192000};
    uint32_t random = 0xc54f1a0u;
    for (unsigned r = 0; r < sizeof rates / sizeof *rates; ++r) {
        PcmInputAdapter a;
        int16_t storage[127], input[23], actual;
        assert(pcm_input_configure(&a,storage,127,rates[r],8000,0));
        for (unsigned part = 0; part < 2000; ++part) {
            unsigned count = 1u + part % 23u;
            for (unsigned i = 0; i < count; ++i) {
                random = random * 1664525u + 1013904223u;
                input[i] = (int16_t)(random >> 16);
            }
            assert(pcm_input_push(&a,input,count) == count);
            while (pcm_input_buffered(&a) >= 2u &&
                   pcm_input_buffered(&a) >= ((a.phase_q32+a.step_q32) >> 32)) {
                int32_t first = reference_filtered(&a,0);
                uint64_t fraction = a.phase_q32 & UINT32_MAX;
                int32_t second = fraction ? reference_filtered(&a,1) : first;
                int32_t value = first + (int32_t)(((int64_t)(second-first) * (int64_t)fraction) >> 32);
                if (value > INT16_MAX) value = INT16_MAX;
                if (value < INT16_MIN) value = INT16_MIN;
                assert(pcm_input_next(&a,&actual) && actual == value);
            }
        }
        assert(!a.metrics.overflow_drops && !a.metrics.latency_drops);
    }
}

static void test_direct_and_upsample(void)
{
    PcmInputAdapter a;
    int16_t storage[16], sample;
    const int16_t input[] = {-32768, -1000, 0, 1000, 32767};
    assert(pcm_input_configure(&a, storage, 16, 8000, 8000, 0));
    pcm_input_push(&a, input, 5);
    for (unsigned i = 0; i < 4; ++i) {
        assert(pcm_input_next(&a, &sample));
        assert(sample == input[i]);
    }
    assert(!a.filter_taps);
    assert(pcm_input_configure(&a, storage, 16, 8000, 16000, 0));
    const int16_t ramp[] = {0, 1000, 2000, 3000};
    pcm_input_push(&a, ramp, 4);
    for (unsigned i = 0; i < 6; ++i) {
        assert(pcm_input_next(&a, &sample));
        assert(sample == (int)(500*i));
    }
}

static double tone_gain(unsigned rate, double hz, double alias_hz)
{
    PcmInputAdapter a;
    int16_t *input = calloc(rate, sizeof *input);
    int16_t *storage = calloc(rate + 8u, sizeof *storage);
    assert(input && storage);
    for (unsigned i = 0; i < rate; ++i)
        input[i] = (int16_t)lrint(10000*sin(2*pi*hz*i/rate));
    assert(pcm_input_configure(&a, storage, rate+8u, rate, 8000, 0));
    assert(pcm_input_push(&a, input, rate) == rate);
    int16_t sample;
    unsigned count = 0, measured = 0;
    double re = 0, im = 0;
    while (pcm_input_next(&a, &sample)) {
        if (count >= 160u) {
            re += sample*cos(2*pi*alias_hz*count/8000);
            im += sample*sin(2*pi*alias_hz*count/8000);
            ++measured;
        }
        ++count;
    }
    assert(count == 8000u);
    double gain = 2*hypot(re,im)/measured/10000;
    free(storage); free(input);
    return gain;
}

static void test_band_limits(void)
{
    for (unsigned i = 0; i < 5; ++i) {
        unsigned rate = (unsigned[]){16000,44100,48000,96000,192000}[i];
        double pass = tone_gain(rate,1000,1000);
        double edge = tone_gain(rate,3400,3400);
        double stop = tone_gain(rate,6000,2000);
        double transition = tone_gain(rate,4600,3400);
        double nyquist = tone_gain(rate,4100,3900);
        printf("rate=%u pass=%g edge=%g alias6k=%g alias4.6k=%g alias4.1k=%g\n",
               rate,pass,edge,stop,transition,nyquist);
        assert(pass > 0.99 && pass < 1.01);
        assert(edge > 0.94 && edge < 1.02);
        assert(stop < 0.001);       /* at least60dB rejection */
        assert(transition < 0.002); /* at least54dB rejection */
        assert(nyquist < 0.002);
    }
}

static void test_streaming_matches_finite(void)
{
    const unsigned rate = 44100;
    int16_t *input = calloc(rate,sizeof *input);
    int16_t *storage = calloc(rate+8u,sizeof *storage);
    int16_t *expected = calloc(8001,sizeof *expected);
    PcmInputAdapter finite, stream;
    int16_t ring[64], sample;
    assert(input && storage && expected);
    for (unsigned i = 0; i < rate; ++i)
        input[i]=(int16_t)lrint(9000*sin(2*pi*997*i/rate)+3000*sin(2*pi*6100*i/rate));
    assert(pcm_input_configure(&finite,storage,rate+8u,rate,8000,0));
    pcm_input_push(&finite,input,rate);
    unsigned n = 0;
    while (pcm_input_next(&finite,&sample)) expected[n++]=sample;
    assert(n == 8000);
    assert(pcm_input_configure(&stream,ring,64,rate,8000,0));
    unsigned actual = 0;
    for (unsigned at = 0; at < rate;) {
        unsigned count = rate-at < 13 ? rate-at : 13;
        pcm_input_push(&stream,input+at,count);
        at+=count;
        while (pcm_input_next(&stream,&sample)) {
            assert(actual < n && sample == expected[actual]);
            ++actual;
        }
    }
    assert(actual == n && stream.metrics.hash == finite.metrics.hash);
    assert(stream.metrics.overflow_drops == 0 && stream.metrics.latency_drops == 0);
    free(expected); free(storage); free(input);
}

static void test_live_latency_and_overflow(void)
{
    PcmInputAdapter a;
    PcmInputMetrics m;
    int16_t storage[8],sample;
    const int16_t input[] = {0,1,2,3,4,5};
    assert(pcm_input_configure(&a,storage,8,8000,8000,4));
    pcm_input_push(&a,input,6);
    assert(pcm_input_next(&a,&sample) && sample == 2);
    pcm_input_metrics(&a,&m);
    assert(m.latency_drops == 2 && m.overflow_drops == 0);
    assert(pcm_input_configure(&a,storage,4,8000,8000,0));
    pcm_input_push(&a,input,6);
    assert(pcm_input_next(&a,&sample) && sample == 2);
    assert(a.metrics.overflow_drops == 2);
    int16_t large[4096],constant[3000];
    for (unsigned i=0;i<3000;++i) constant[i]=12345;
    assert(pcm_input_configure(&a,large,4096,48000,8000,2048));
    pcm_input_push(&a,constant,3000);
    assert(pcm_input_next(&a,&sample) && sample == 12345);
    assert(a.metrics.latency_drops == 952);
    int16_t small[16],old[6],new_input[40],silence[16]={0};
    for (unsigned i=0;i<6;++i) old[i]=20000;
    for (unsigned i=0;i<40;++i) new_input[i]=20000;
    assert(pcm_input_configure(&a,small,16,48000,8000,0));
    for (unsigned i=0;i<100;++i) {
        pcm_input_push(&a,old,6);
        assert(pcm_input_next(&a,&sample));
    }
    assert(sample == 20000);
    pcm_input_push(&a,new_input,40);
    assert(a.metrics.overflow_drops > 0);
    while (pcm_input_next(&a,&sample)) assert(sample == 20000);
    assert(pcm_input_configure(&a,small,16,8000,8000,0));
    pcm_input_push(&a,silence,16);
    assert(pcm_input_next(&a,&sample) && sample == 0);
}

static void test_invalid_configuration(void)
{
    PcmInputAdapter a;
    int16_t storage[4];
    memset(&a,0xff,sizeof a);
    assert(!pcm_input_configure(&a,NULL,4,48000,8000,0));
    assert(!pcm_input_configure(&a,storage,3,48000,8000,0));
    assert(!pcm_input_configure(&a,storage,4,0,8000,0));
    assert(!pcm_input_configure(&a,storage,4,48000,0,0));
}

static void test_recording_sample(void)
{
    PcmInputAdapter adapter;
    int16_t storage[4];
    const int16_t recording[] = { 0, 25, -100, INT16_MIN, 50 };
    int16_t sample;

    assert(pcm_input_configure(&adapter, storage, 4, 8000, 8000, 0));
    assert(pcm_input_push(&adapter, recording, 4) == 4);
    assert(pcm_input_recording_sample(&adapter, 0, &sample) && sample == 0);
    assert(pcm_input_recording_sample(&adapter, 3, &sample) && sample == INT16_MIN);
    assert(!pcm_input_recording_sample(&adapter, 4, &sample));
    assert(pcm_input_recording_sample(&adapter, 1, &sample) && sample == 25);
    assert(adapter.metrics.output_samples == 3 && adapter.metrics.nonzero_samples == 2);
    assert(adapter.metrics.peak == 32768 && adapter.metrics.underflows == 1);
    assert(pcm_input_next(&adapter, &sample) && sample == 0);

    assert(pcm_input_push(&adapter, recording + 4, 1) == 1);
    assert(!pcm_input_recording_sample(&adapter, 0, &sample));
    assert(pcm_input_configure(&adapter, storage, 4, 48000, 8000, 0));
    assert(pcm_input_push(&adapter, recording, 4) == 4);
    assert(!pcm_input_recording_sample(&adapter, 0, &sample));
}

int main(void)
{
    test_fir_matches_scalar_definition();
    test_direct_and_upsample();
    test_band_limits();
    test_streaming_matches_finite();
    test_live_latency_and_overflow();
    test_invalid_configuration();
    test_recording_sample();
    puts("pcm input adapter tests: ok");
    return 0;
}
