#include "gui_audio_playback.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { INPUT_RATE = 8000, DEVICE_RATE = 48000, SECONDS = 24, CAPACITY = 65536 };
static int16_t ring[CAPACITY], *speech, *played;
static unsigned speech_count;
static const double pi = 3.14159265358979323846;
static unsigned le16(const unsigned char *p) { return p[0] | (unsigned)p[1]<<8; }
static unsigned le32(const unsigned char *p)
{ return le16(p) | le16(p+2)<<16; }
static void load_speech(void)
{
    FILE *file = fopen("tests/fixtures/gsm-fr-audio/fish_dec.wav","rb");
    unsigned char header[12]; assert(file);
    assert(fread(header,1,12,file)==12 && !memcmp(header,"RIFF",4) && !memcmp(header+8,"WAVE",4));
    int format = 0;
    while (!speech) {
        unsigned char chunk[8]; assert(fread(chunk,1,8,file)==8);
        unsigned bytes = le32(chunk+4); assert(bytes <= 4u*1024*1024);
        if (!memcmp(chunk,"fmt ",4)) {
            unsigned char fmt[16]; assert(bytes >= 16 && fread(fmt,1,16,file)==16);
            assert(le16(fmt)==1 && le16(fmt+2)==1 && le32(fmt+4)==INPUT_RATE && le16(fmt+14)==16);
            assert(!fseek(file,(long)(bytes-16+(bytes&1u)),SEEK_CUR)); format = 1;
        } else if (!memcmp(chunk,"data",4)) {
            assert(format && bytes && !(bytes&1u)); speech_count = bytes/2;
            speech = malloc(bytes); assert(speech);
            for (unsigned i=0;i<speech_count;++i) {
                unsigned char value[2]; assert(fread(value,1,2,file)==2);
                unsigned word = le16(value);
                speech[i]=(int16_t)(word < 32768 ? (int)word : (int)word-65536);
            }
        } else assert(!fseek(file,(long)(bytes+(bytes&1u)),SEEK_CUR));
    }
    fclose(file);
}
static int16_t source_at(unsigned n,int tone)
{ return tone ? (int16_t)lrint(9000*sin(2*pi*900*n/INPUT_RATE)) : speech[n%speech_count]; }
static double correlation(unsigned start, unsigned lag)
{
    double sx=0,sy=0,xx=0,yy=0,xy=0;
    unsigned count=0;
    for (unsigned i=0;i<2u*INPUT_RATE;i+=4) {
        double x=source_at(start+i,0), y=played[(start+i+lag)*6u];
        sx+=x; sy+=y; xx+=x*x; yy+=y*y; xy+=x*y; ++count;
    }
    double power=(xx-sx*sx/count)*(yy-sy*sy/count);
    return power > 0 ? (xy-sx*sy/count)/sqrt(power) : 0;
}
static void check_speech(unsigned samples)
{
    double best=-1; unsigned lag=0;
    /* Pick one alignment after startup, then require it across the entire
     * timeline. No per-window realignment or skipped content is allowed. */
    for (unsigned candidate=0;candidate<4000;++candidate) {
        double value=correlation(3u*INPUT_RATE,candidate);
        if (value>best) { best=value; lag=candidate; }
    }
    assert(best>.99);
    unsigned checked=0, good=0;
    for (unsigned start=0;(start+2u*INPUT_RATE+lag)*6u<=samples;start+=2u*INPUT_RATE) {
        ++checked;
        if (correlation(start,lag)>.9) ++good;
    }
    assert(checked>=8 && good*10>=checked*9);
}
static void timing_case(int tone,unsigned quantum,unsigned speed,unsigned burst_ms)
{
    GuiAudioPlayback playback;
    gui_audio_playback_reset(&playback,0);
    memset(ring,0xa5,sizeof ring);
    uint32_t head=0,tail=0;
    uint64_t missing=0,dropped=0;
    unsigned start_sample=UINT32_MAX, completed=0;
    for (unsigned at=0;at+quantum<=SECONDS*DEVICE_RATE;at+=quantum) {
        uint64_t arrival=at;
        if (burst_ms) {
            unsigned burst_samples=DEVICE_RATE*burst_ms/1000u;
            arrival=at/burst_samples*burst_samples;
        }
        unsigned wanted=(unsigned)(arrival*INPUT_RATE*speed/(DEVICE_RATE*100u));
        while (head<wanted) {
            if (head-tail>=CAPACITY-1u) { ++dropped; break; }
            ring[head&(CAPACITY-1u)]=source_at(head,tone); ++head;
        }
        GuiAudioPlaybackMetrics metrics;
        tail=gui_audio_playback_render(&playback,ring,CAPACITY,head,INPUT_RATE,DEVICE_RATE,
            played+at,quantum,&metrics);
        missing+=metrics.underrun_samples;
        if (start_sample==UINT32_MAX)
            for (unsigned k=0;k<quantum;++k)
                if (played[at+k]) { start_sample=at+k; break; }
        completed=at+quantum;
    }
    assert(!missing && !dropped && start_sample!=UINT32_MAX);
    if (speed==100 && !burst_ms) assert(start_sample<DEVICE_RATE*90u/1000u);
    if (!tone && speed==100) check_speech(completed);
    if (tone) {
        unsigned crossings=0;
        for (unsigned n=5u*DEVICE_RATE+1;n<19u*DEVICE_RATE;++n)
            crossings+=(played[n]<0)!=(played[n-1u]<0);
        double hz=(double)crossings/28.0;
        assert(fabs(hz-900)<1.0);
    }
}
int main(void)
{
    load_speech(); played=malloc(SECONDS*DEVICE_RATE*sizeof *played); assert(played);
    const unsigned quanta[]={256,512,1024},speeds[]={100,80,22},bursts[]={0,40,80};
    unsigned cases=0;
    for (int tone=0;tone<2;++tone)
      for (unsigned q=0;q<3;++q)
       for (unsigned s=0;s<3;++s)
        for (unsigned b=0;b<3;++b) {
            timing_case(tone,quanta[q],speeds[s],bursts[b]); ++cases;
        }
    free(played); free(speech);
    printf("host playback %u speech/pitch/timing cases: PASS\n",cases);
    return 0;
}
