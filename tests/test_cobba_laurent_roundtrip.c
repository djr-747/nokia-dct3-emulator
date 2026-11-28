/* Laurent air pin: the shared 2sps modulator MUST emit this exact wave.
 *
 * The resident DSP image derotates the free-running C0 carrier (-90
 * deg/symbol, same derotator as its FCCH hunt path) and slices residual
 * signs absolutely, so raw input signs decode to true bits.  Precoding the
 * input (XOR or XNOR) lands in the residual as data and the firmware reads
 * a wrong cell (observed: SCH BSIC 62 instead of 5, MCU abandons the cell,
 * all ROM4 cosim guards fail).  This matches osmo-trx modulateBurstLaurent
 * bit-for-bit: raw signs, free rotation, C1 from signed C0.
 *
 * The local gsm_gmsk 16-state demod implements the OPPOSITE (non-derotating,
 * exact-CPM) convention: it round-trips precoded waves with 0 errors and
 * calls raw waves garbage.  Its verdict does NOT transfer to the DSP image
 * and must never gate this modulator.  Decodability is proven by the ROM4
 * cosim guards (registration COMPLETE on this exact wave), not here.
 *
 * This test pins the DSP-proven wave bit-exactly (FNV-1a over all 336
 * complex samples plus explicit checkpoints) for the fixed SCH-ETS burst in
 * both decimation phases and both SCH-capture states.  Any convention change
 * alters essentially every sample and fails loudly with the new hash. */
#include "hw/cobba/cobba.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_gmsk.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define WAVE_SAMPLES 336u

/* GSM 05.02 section 5.2.5 SCH training sequence. */
static const uint8_t sch_ets[64] = {
    1,0,1,1,1,0,0,1,0,1,1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1,1,1,1,
    0,0,1,0,1,1,0,1,0,1,0,0,0,1,0,1,0,1,1,1,0,1,1,0,0,0,0,1,1,0,1,1
};

static uint32_t wave_hash(const int16_t wave[WAVE_SAMPLES][2])
{
    /* FNV-1a over raw sample bytes; exact pin, not similarity. */
    uint32_t h = 2166136261u;
    const uint8_t *p = (const uint8_t *)wave;
    for (size_t i = 0; i < sizeof(int16_t) * WAVE_SAMPLES * 2u; ++i) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static void check_case(const uint8_t bits[148], int armed, uint64_t start_qs,
                       uint32_t want_hash, int16_t want_early[2],
                       int16_t want_mid[2], int16_t want_late[2])
{
    static CobbaRadio radio;
    static CobbaHandset handset;
    int16_t wave[WAVE_SAMPLES][2];

    memset(&radio, 0, sizeof radio);
    memset(&handset, 0, sizeof handset);
    radio.acquisition.sch_capture_armed = armed ? 1u : 0u;
    rf_gmsk_laurent_2sps_at_qs(&radio, &handset, bits, start_qs, wave);
    uint32_t got = wave_hash(wave);
    printf("armed=%d qs=%llu hash=%08x early=(%d,%d) mid=(%d,%d) late=(%d,%d)\n",
           armed, (unsigned long long)start_qs, got, wave[1][0], wave[1][1],
           wave[168][0], wave[168][1], wave[334][0], wave[334][1]);
    fflush(stdout);
    assert(got == want_hash);
    assert(wave[1][0] == want_early[0] && wave[1][1] == want_early[1]);
    assert(wave[168][0] == want_mid[0] && wave[168][1] == want_mid[1]);
    assert(wave[334][0] == want_late[0] && wave[334][1] == want_late[1]);
}

int main(void)
{
    static uint8_t bits[148];
    memset(bits, 0, sizeof bits);
    memcpy(bits + 42u, sch_ets, sizeof sch_ets);

    /* Hashes recorded from the DSP-proven (raw-sign) modulator.  On a
     * mismatch the runner prints the fresh hash above; re-baseline only
     * together with a green ROM4 guard run, never from the local demod. */
    static const uint32_t hash_armed0_qs0 = 0x99521e81u;
    static const uint32_t hash_armed0_qs1 = 0x4e25d80du;
    static const uint32_t hash_armed1_qs0 = 0x99521e81u;
    static const uint32_t hash_armed1_qs1 = 0x4e25d80du;
    static int16_t ck00_early[2] = { -2535, 0 }, ck00_mid[2] = { -22688, 9371 },
                     ck00_late[2] = { 0, 0 };
    static int16_t ck01_early[2] = { -6292, 0 }, ck01_mid[2] = { -17349, 17349 },
                     ck01_late[2] = { 0, 0 };
    static int16_t ck10_early[2] = { -2535, 0 }, ck10_mid[2] = { -22688, 9371 },
                     ck10_late[2] = { 0, 0 };
    static int16_t ck11_early[2] = { -6292, 0 }, ck11_mid[2] = { -17349, 17349 },
                     ck11_late[2] = { 0, 0 };

    check_case(bits, 0, 0u, hash_armed0_qs0, ck00_early, ck00_mid, ck00_late);
    check_case(bits, 0, 1u, hash_armed0_qs1, ck01_early, ck01_mid, ck01_late);
    check_case(bits, 1, 0u, hash_armed1_qs0, ck10_early, ck10_mid, ck10_late);
    check_case(bits, 1, 1u, hash_armed1_qs1, ck11_early, ck11_mid, ck11_late);
    printf("PASS\n");
    return 0;
}
