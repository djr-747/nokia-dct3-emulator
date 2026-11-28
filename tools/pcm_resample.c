/* Finite S16LE conversion through the same host adapter as GUIMIC.
 * Usage: dct3_pcm_resample SOURCE_HZ SAMPLE_COUNT < in.s16 > out.s16
 * Output is exactly floor(SAMPLE_COUNT*8000/SOURCE_HZ) samples. Remove
 * the causal filter delay and flush its tail for file conversion only. */
#include "host/pcm_input.h"
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

enum { TARGET_HZ = 8000, RING_SAMPLES = 4096, BLOCK_SAMPLES = 1024 };
typedef struct {
    PcmInputAdapter adapter;
    int16_t ring[RING_SAMPLES];
    uint64_t skip, written, limit;
    unsigned buffered;
    uint8_t bytes[BLOCK_SAMPLES*2];
} Conversion;

static int flush(Conversion *c)
{
    if (c->buffered && fwrite(c->bytes,2,c->buffered,stdout) != c->buffered)
        return 0;
    c->buffered=0;
    return 1;
}

static int drain(Conversion *c)
{
    int16_t sample;
    while (c->written < c->limit && pcm_input_next(&c->adapter,&sample)) {
        if (c->skip) { --c->skip; continue; }
        uint16_t word=(uint16_t)sample;
        c->bytes[c->buffered*2]=(uint8_t)word;
        c->bytes[c->buffered*2+1]=(uint8_t)(word>>8);
        ++c->buffered; ++c->written;
        if (c->buffered == BLOCK_SAMPLES && !flush(c)) return 0;
    }
    return 1;
}

static int number(const char *text,uint64_t maximum,uint64_t *value)
{
    char *end;
    if (!text || *text<'0' || *text>'9') return 0;
    errno=0;
    unsigned long long parsed=strtoull(text,&end,10);
    if (errno || *end || parsed>maximum) return 0;
    *value=(uint64_t)parsed;
    return 1;
}

int main(int argc,char **argv)
{
    uint64_t rate,count;
    if (argc!=3 || !number(argv[1],384000,&rate) || rate<1000 ||
        !number(argv[2],UINT64_MAX/TARGET_HZ,&count)) {
        fprintf(stderr,"usage: dct3_pcm_resample SOURCE_HZ(1000..384000) SAMPLE_COUNT\n");
        return 2;
    }
    Conversion c={0};
    c.limit=count*TARGET_HZ/rate;
    if (!pcm_input_configure(&c.adapter,c.ring,RING_SAMPLES,(uint32_t)rate,TARGET_HZ,0))
        return 2;
    c.skip=((uint64_t)(c.adapter.filter_taps/2u)*TARGET_HZ+rate/2u)/rate;
    uint8_t raw[BLOCK_SAMPLES*2];
    int16_t samples[BLOCK_SAMPLES],last=0;
    uint64_t received=0;
    size_t bytes;
    while ((bytes=fread(raw,1,sizeof raw,stdin))!=0) {
        if (bytes&1u) { fprintf(stderr,"partial S16LE input sample\n"); return 2; }
        size_t n=bytes/2u;
        if (n>count-received) { fprintf(stderr,"input exceeds sample count\n"); return 2; }
        for (size_t i=0;i<n;++i) {
            int32_t word=(int32_t)raw[2*i] + ((int32_t)raw[2*i+1]<<8);
            samples[i]=(int16_t)(word>=32768 ? word-65536 : word);
        }
        last=samples[n-1]; received+=n;
        if (pcm_input_push(&c.adapter,samples,n)!=n || !drain(&c)) return 2;
    }
    if (ferror(stdin) || received!=count) {
        fprintf(stderr,"input does not match sample count\n"); return 2;
    }
    if (c.written<c.limit) {
        int16_t padding[BLOCK_SAMPLES*2];
        for (unsigned i=0;i<BLOCK_SAMPLES*2;++i) padding[i]=rate>TARGET_HZ ? 0 : last;
        pcm_input_push(&c.adapter,padding,BLOCK_SAMPLES*2);
        if (!drain(&c)) return 2;
    }
    if (c.written!=c.limit || c.adapter.metrics.overflow_drops || !flush(&c) || fflush(stdout)) {
        fprintf(stderr,"resampling did not complete\n"); return 2;
    }
    return 0;
}
