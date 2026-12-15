#ifndef MU4_TUNER_H
#define MU4_TUNER_H

#include <stdbool.h>
#include <stdint.h>

enum {
    MU4_TUNER_WRITE = 0x20, MU4_TUNER_POWER = 0x40, MU4_TUNER_STEREO = 0x80,
    MU4_TUNER_RIOEN = 0x1000, MU4_TUNER_CLKRM = 0x0100, MU4_TUNER_FSRM = 0x0400,
    MU4_TUNER_CLOCK = 0x0001, MU4_TUNER_DATA = 0x0004,
    MU4_TUNER_SEARCH = 1u << 24, MU4_TUNER_SEARCH_UP = 1u << 23,
    MU4_TUNER_FORCE_MONO = 1u << 22, MU4_TUNER_BAND_MASK = 3u << 20,
    MU4_TUNER_PLL_MASK = 0x7fff, MU4_TUNER_IF_KHZ = 10700,
};

typedef struct Mu4FmStation {
    uint32_t frequency_khz;
    uint16_t signal_uv;
    bool stereo;
} Mu4FmStation;

/* Deterministic stations for offline tuning. Levels are model inputs.
 * The TEA5757HL uses high-side injection and a 12.5 kHz FM PLL step. */
static const Mu4FmStation mu4_fm_stations[] = {
    {87500, 200, true},
    {91500, 160, false},
    {95800, 240, true},
    {100100, 70, true},
    {103700, 180, false},
};

typedef struct Mu4Tuner {
    bool powered, writing, clock_high, data_out;
    uint32_t shift_in, shift_out, command;
    unsigned written_bits, read_bits;
    uint64_t lock_at;
    const Mu4FmStation *station;
} Mu4Tuner;

static inline unsigned mu4_tuner_pll(uint32_t frequency_khz)
{
    return (frequency_khz + MU4_TUNER_IF_KHZ) * 2u / 25u;
}

static inline const Mu4FmStation *mu4_tuner_find(uint32_t word)
{
    if (word & MU4_TUNER_BAND_MASK)
        return 0;
    /* TEA5757HL table 6 uses S1.16 then S0.17 for the RF threshold. */
    static const unsigned search_min_uv[] = {5, 30, 10, 150};
    const unsigned divider = word & MU4_TUNER_PLL_MASK;
    const unsigned threshold = search_min_uv[(word >> 16) & 3u];
    const bool searching = (word & MU4_TUNER_SEARCH) != 0;
    const bool up = (word & MU4_TUNER_SEARCH_UP) != 0;
    const Mu4FmStation *found = 0;
    for (unsigned i = 0; i < sizeof mu4_fm_stations / sizeof *mu4_fm_stations; ++i) {
        const Mu4FmStation *station = &mu4_fm_stations[i];
        const unsigned pll = mu4_tuner_pll(station->frequency_khz);
        if (!searching) {
            if (divider + 2u >= pll && divider <= pll + 2u)
                return station;
        } else if (station->signal_uv > threshold && (up ? pll > divider : pll < divider)) {
            found = station;
            if (up)
                break;
        }
    }
    return found;
}

static inline bool mu4_tuner_status_high(const Mu4Tuner *tuner, uint64_t now)
{
    /* MO/ST is active low for tune status with BUS-CLOCK high and for
     * stereo with BUS-CLOCK low. */
    if (!tuner->powered || tuner->writing || now < tuner->lock_at)
        return true;
    if (tuner->clock_high)
        return !tuner->station;
    return !tuner->station || !tuner->station->stereo ||
           (tuner->command & MU4_TUNER_FORCE_MONO) != 0;
}

static inline void mu4_tuner_gpio(Mu4Tuner *tuner, uint16_t outputs, uint64_t now)
{
    const bool powered = (outputs & MU4_TUNER_POWER) != 0;
    const bool writing = (outputs & MU4_TUNER_WRITE) != 0;
    if (powered && !tuner->powered) {
        tuner->lock_at = UINT64_MAX;
        tuner->data_out = false;
        tuner->station = 0;
    }
    if (powered && writing && !tuner->writing) {
        tuner->written_bits = 0;
        tuner->shift_in = 0;
    }
    if (powered && !writing && tuner->writing && tuner->written_bits == 25) {
        tuner->command = tuner->shift_in;
        tuner->shift_out = tuner->shift_in;
        tuner->station = mu4_tuner_find(tuner->command);
        if (tuner->command & MU4_TUNER_SEARCH) {
            tuner->shift_out &= ~(MU4_TUNER_SEARCH | MU4_TUNER_PLL_MASK);
            if (tuner->station)
                tuner->shift_out |= mu4_tuner_pll(tuner->station->frequency_khz);
        }
        tuner->read_bits = 0;
        tuner->data_out = false;
        tuner->lock_at = now + 128;
    }
    tuner->powered = powered;
    tuner->writing = writing;
}

static inline bool mu4_tuner_pin_is_input(uint16_t pcr)
{
    return (pcr & (MU4_TUNER_RIOEN | MU4_TUNER_FSRM)) == MU4_TUNER_RIOEN;
}

static inline uint16_t mu4_tuner_read(const Mu4Tuner *tuner, uint16_t pcr, uint64_t now)
{
    if (mu4_tuner_pin_is_input(pcr)) {
        const bool data = tuner->read_bits ? tuner->data_out :
            (tuner->shift_out & MU4_TUNER_SEARCH) != 0;
        const bool pin = !tuner->powered || tuner->writing || now < tuner->lock_at || data;
        return (pcr & ~MU4_TUNER_DATA) | (pin ? MU4_TUNER_DATA : 0);
    }
    return pcr;
}

static inline void mu4_tuner_clock(Mu4Tuner *tuner, uint16_t pcr, bool rrst, uint64_t now)
{
    const uint16_t clock_output = MU4_TUNER_RIOEN | MU4_TUNER_CLKRM | MU4_TUNER_CLOCK;
    const bool clock_high = !rrst && (pcr & clock_output) == clock_output;
    if (clock_high && !tuner->clock_high && tuner->powered) {
        if (tuner->writing && (pcr & MU4_TUNER_FSRM)) {
            tuner->shift_in = ((tuner->shift_in << 1) | !!(pcr & MU4_TUNER_DATA)) & 0x1ffffffu;
            ++tuner->written_bits;
        }
        if (!tuner->writing && mu4_tuner_pin_is_input(pcr) && now >= tuner->lock_at &&
            tuner->read_bits < 24) {
            tuner->data_out = !!(tuner->shift_out & (1u << (23 - tuner->read_bits)));
            ++tuner->read_bits;
        }
    }
    tuner->clock_high = clock_high;
}

#endif
