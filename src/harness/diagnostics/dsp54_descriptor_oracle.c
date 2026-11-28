/* Native app edge for the explicitly UNFAITHFULL finite input experiment. */
#include "dsp/host/dsp54_descriptor_oracle.h"
#include <stdlib.h>

#if C54X_DIAGNOSTIC_BUILD && !defined(__EMSCRIPTEN__)
#include <stdio.h>
#include <string.h>

/* Local SHA256 keeps file/program identity verification at the app edge,
 * with no subprocess or new dependency in hardware/GSM/core code. */
static uint32_t ror(uint32_t x, unsigned n) { return (x >> n) | (x << (32u-n)); }
static void sha_block(uint32_t h[8], const uint8_t p[64])
{
    static const uint32_t k[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t w[64], a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],z=h[7];
    for (unsigned i=0;i<16;i++)
        w[i]=(uint32_t)p[4*i]<<24|(uint32_t)p[4*i+1]<<16|(uint32_t)p[4*i+2]<<8|p[4*i+3];
    for (unsigned i=16;i<64;i++) {
        uint32_t x=w[i-15],y=w[i-2];
        w[i]=w[i-16]+(ror(x,7)^ror(x,18)^(x>>3))+w[i-7]+(ror(y,17)^ror(y,19)^(y>>10));
    }
    for (unsigned i=0;i<64;i++) {
        uint32_t t=z+(ror(e,6)^ror(e,11)^ror(e,25))+((e&f)^(~e&g))+k[i]+w[i];
        uint32_t u=(ror(a,2)^ror(a,13)^ror(a,22))+((a&b)^(a&c)^(b&c));
        z=g;g=f;f=e;e=d+t;d=c;c=b;b=a;a=t+u;
    }
    h[0]+=a;h[1]+=b;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=z;
}
static void sha256_hex(const void *bytes, size_t length, char out[65])
{
    static const char hex[]="0123456789abcdef";
    uint32_t h[8]={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    const uint8_t *p=bytes;
    size_t remain=length;
    uint8_t tail[128]={0};
    while (remain>=64u) { sha_block(h,p);p+=64;remain-=64; }
    memcpy(tail,p,remain);tail[remain]=0x80;
    size_t padded=remain<56u?64u:128u;
    uint64_t bits=(uint64_t)length*8u;
    for(unsigned i=0;i<8;i++) tail[padded-1u-i]=(uint8_t)(bits>>(8u*i));
    sha_block(h,tail);if(padded==128u) sha_block(h,tail+64);
    for(unsigned i=0;i<32;i++) {
        unsigned byte=(h[i/4u]>>(24u-8u*(i%4u)))&255u;
        out[2*i]=hex[byte>>4];out[2*i+1]=hex[byte&15u];
    }
    out[64]=0;
}

static void reject(const char *reason)
{
    fprintf(stderr,"[dsp54] DESCRIPTOR-ORACLE UNFAITHFULL error=%s\n",reason);
    exit(1);
}

const Dsp54OracleFixture *dsp54_descriptor_oracle_host_fixture(
    const void *program, size_t program_bytes)
{
    static int checked, enabled, loaded;
    static Dsp54OracleFixture fixture;
    static int16_t words[592];
    static const char *path, *manifest;
    static Dsp54OracleConfig config={DSP54_ORACLE_SCENARIO_SINGLE};
    char digest[65];
    if (!checked) {
        const char *obs;
        const char *limit;
        const char *target;
        unsigned windows=1u;
        checked=1;
        path=getenv("DSP54_ROM6_DESCRIPTOR_ORACLE_FIXTURE");
        manifest=getenv("DSP54_ROM6_DESCRIPTOR_ORACLE_MANIFEST");
        limit=getenv("DSP54_ROM6_DESCRIPTOR_ORACLE_WINDOWS");
        if (limit) {
            if (!strcmp(limit,"1")) windows=1u;
            else if (!strcmp(limit,"2")) windows=2u;
            else if (!strcmp(limit,"8")) windows=8u;
            else reject("windows-must-be-1-2-or-8");
        }
        target=getenv("DSP54_ROM6_DESCRIPTOR_ORACLE_REQUEST");
        if (!target || !strcmp(target,"default")) {
            if (windows==1u) config.scenario=DSP54_ORACLE_SCENARIO_SINGLE;
            else if (windows==2u) config.scenario=DSP54_ORACLE_SCENARIO_KIND1_PAIR;
            else reject("default-request-requires-one-or-two-windows");
        } else if (!strcmp(target,"kind9-4")) {
            if (windows!=2u) reject("kind9-4-requires-two-windows");
            config.scenario=DSP54_ORACLE_SCENARIO_KIND9_PAIR;
        } else if (!strcmp(target,"kind9-rearm")) {
            if (windows!=8u) reject("kind9-rearm-requires-eight-windows");
            config.scenario=DSP54_ORACLE_SCENARIO_KIND9_REARM;
        } else if (!strcmp(target,"kindc-4")) {
            if (!limit || windows!=1u) reject("kindc-4-requires-explicit-one-window");
            config.scenario=DSP54_ORACLE_SCENARIO_KINDC_SINGLE;
        } else {
            reject("request-must-be-default-kind9-4-kind9-rearm-or-kindc-4");
        }
        if (!dsp54_oracle_config_valid(config)) reject("invalid-oracle-scenario");
        enabled=path && *path;
        if (!enabled && manifest && *manifest) reject("manifest-without-fixture");
        if (enabled) {
            obs=getenv("DSP54_PRIVATE_OBS");
            if (!obs || strcmp(obs,"1") || !manifest || !*manifest)
                reject("requires-private-obs-1-and-native-manifest");
        }
    }
    if (!enabled) return NULL;
    if (!program || !program_bytes) reject("missing-program-binding");
    sha256_hex(program,program_bytes,digest);
    if (strcmp(digest,"e6a6da69c466c815bcc99ad33f6479f6a70bf3e2f029229269de96ac608d3a3e"))
        reject("rom6-program-hash-mismatch");
    if (!loaded) {
        FILE *f=fopen(manifest,"rb");
        char magic[64],expected[65],digest_line[67],metadata[256],burst;
        unsigned long long count,provider,window,first,arfcn;
        int consumed=0;
        uint8_t raw[1184];
        if (!f) reject("manifest-open");
        int valid=fgets(magic,sizeof magic,f) && !strcmp(magic,"DCT3_IQ_FIXTURE_V1\n") &&
            fgets(digest_line,sizeof digest_line,f) && strlen(digest_line)==65u &&
            digest_line[64]=='\n' &&
            fgets(metadata,sizeof metadata,f) &&
            sscanf(metadata,"%llu %llu %llu %llu %llu %c%n",
                &count,&provider,&window,&first,&arfcn,&burst,&consumed)==6;
        if (valid) { memcpy(expected,digest_line,64u);expected[64]=0; }
        if (valid) {
            size_t n=strlen(metadata);
            valid=n && metadata[n-1]=='\n';
            for (size_t i=(size_t)consumed;i<n;i++)
                if (metadata[i]!=' ' && metadata[i]!='\t' &&
                    metadata[i]!='\r' && metadata[i]!='\n') valid=0;
        }
        valid=valid && fgetc(f)==EOF && !ferror(f);
        fclose(f);
        if (!valid || count!=592u || !provider || provider>UINT32_MAX ||
            !window || window>UINT32_MAX || (first&1u) || first>560u ||
            (arfcn>1023u && arfcn!=65535u) ||
            (burst!='F' && burst!='S' && burst!='Z')) reject("invalid-manifest");
        unsigned window_limit=dsp54_oracle_window_limit(config.scenario);
        if (first>592u-32u*window_limit ||
            window>UINT32_MAX-(window_limit-1u))
            reject("scenario-window-bounds-or-identity-overflow");
        f=fopen(path,"rb");
        if (!f) reject("fixture-open");
        valid=fread(raw,1,sizeof raw,f)==sizeof raw && fgetc(f)==EOF && !ferror(f);
        fclose(f);
        if (!valid) reject("fixture-size");
        sha256_hex(raw,sizeof raw,digest);
        if(strcmp(digest,expected)) reject("fixture-hash-mismatch");
        for(unsigned i=0;i<592u;i++) {
            uint16_t value=(uint16_t)raw[2*i]|(uint16_t)raw[2*i+1]<<8;
            words[i]=(int16_t)(value<32768u ? (int)value : (int)value-65536);
        }
        fixture=(Dsp54OracleFixture){words,592u,first,(uint32_t)provider,
            (uint32_t)window,(uint16_t)arfcn,burst,config};
        loaded=1;
    }
    return &fixture;
}

void dsp54_descriptor_oracle_host_event(Dsp54OracleState state, uint64_t cycle,
    const Dsp54Rom6RequestRow *row, uint64_t cursor, unsigned admission)
{
    fprintf(stderr,"[dsp54] DESCRIPTOR-ORACLE UNFAITHFULL state=%u cycle=%llu "
        "valid=%u raw_fill=%04x kind=%04x parameter=%04x work_opaque=%04x "
        "cursor=%llu admission=%u\n",(unsigned)state,(unsigned long long)cycle,
        row?row->valid:0u,row?row->raw_fill:0u,row?row->kind:0u,
        row?row->parameter:0u,row?row->opaque_work:0u,
        (unsigned long long)cursor,admission);
    if(state==DSP54_ORACLE_ERROR) exit(1);
}
#else
const Dsp54OracleFixture *dsp54_descriptor_oracle_host_fixture(
    const void *program, size_t program_bytes)
{ (void)program; (void)program_bytes; return NULL; }
void dsp54_descriptor_oracle_host_event(Dsp54OracleState state,uint64_t cycle,
    const Dsp54Rom6RequestRow *row,uint64_t cursor,unsigned admission)
{ (void)state;(void)cycle;(void)row;(void)cursor;(void)admission; }
#endif

void dsp54_descriptor_oracle_host_stop(uint64_t cycle,
    const Dsp54Rom6RequestRow *row, uint64_t cursor, unsigned admission)
{
    dsp54_descriptor_oracle_host_event(DSP54_ORACLE_ERROR, cycle, row,
                                      cursor, admission);
    /* Nonreturning even if a non-diagnostic host sink returns. */
    exit(1);
}
