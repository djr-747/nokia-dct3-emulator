#include "machine/dsp_rom6_voice_template.h"

#include <string.h>

#include "dsp/mdi/mdi.h"
#include "machine/dsp_boot_mdi.h"

enum { VECTOR_SIZE = 2 * DSP_ROM6_VOICE_FEATURES, DELTA_RADIUS = 3 };

typedef struct Fixed {
    int32_t mantissa;
    int power;
} Fixed;

typedef struct Statistics {
    int32_t sum[VECTOR_SIZE], squares[VECTOR_SIZE];
} Statistics;

static Fixed normalize(int32_t value)
{
    const int count = dsp_rom6_voice_normalization(value);
    const int64_t rounded = (int64_t)value * (INT64_C(1) << count) + 32768;
    const int32_t mantissa = rounded > INT32_MAX ? INT16_MAX : (int32_t)(rounded >> 16);
    return (Fixed){mantissa, 31 - count};
}

static Fixed reciprocal(Fixed value)
{
    if (!value.mantissa)
        return (Fixed){0, 0};
    const uint32_t magnitude = (uint32_t)(value.mantissa < 0 ? -value.mantissa : value.mantissa);
    const int32_t q = (int32_t)((((UINT32_C(1) << 30) - 1) / magnitude + 1) >> 1);
    const int32_t mantissa = value.mantissa < 0 ? -q : q > INT16_MAX ? INT16_MAX : q;
    return (Fixed){mantissa, 1 - value.power};
}

static Fixed multiply(Fixed a, Fixed b)
{
    Fixed product = normalize(2 * a.mantissa * b.mantissa);
    product.power += a.power + b.power - 31;
    return product;
}

static int32_t rounded_integer(Fixed value)
{
    if (value.power < 0)
        return 0;
    if (value.power < 14)
        return ((value.mantissa >> (14 - value.power)) + 1) >> 1;
    return (int32_t)(((int64_t)value.mantissa * (INT64_C(1) << (value.power - 14)) + 1) >> 1);
}

static uint8_t normalized_byte(int32_t value, int32_t sum, int32_t squares, Fixed inverse_count)
{
    const Fixed total = normalize(sum);
    const Fixed mean = multiply(total, inverse_count);
    int32_t variance = squares - rounded_integer(multiply(total, mean));
    if (variance < 0)
        variance = -variance;
    const Fixed power = multiply(normalize(variance), inverse_count);
    const Fixed deviation = {
        dsp_rom6_voice_sqrt_mantissa(power.mantissa, power.power), (power.power + 1) >> 1,
    };
    Fixed inverse_deviation = reciprocal(normalize(deviation.mantissa));
    inverse_deviation.power += 15 - deviation.power;
    const Fixed scale = multiply((Fixed){16384, 6}, inverse_deviation);
    return dsp_rom6_voice_quantize(value - rounded_integer(mean), scale.mantissa, scale.power);
}

static void template_vector(const DspRom6VoiceCapture *capture, unsigned first, unsigned frame,
                            uint8_t vector[VECTOR_SIZE])
{
    static const int16_t taps[] = {-28087, -18725, -9362, 0, 9362, 18725, 28087};
    static const int16_t offsets[] = {5,-32,9,-19,45,-27,-1,3,-25,-7,-15,23};
    static const int16_t mantissas[] = {
        23296,25719,22897,24328,21959,22549,21202,23136,21636,20808,20450,20635,
    };
    const unsigned ring = DSP_ROM6_VOICE_FEATURE_RING;
    memcpy(vector, capture->features[(first + frame) % ring], DSP_ROM6_VOICE_FEATURES);
    for (unsigned c = 0; c < DSP_ROM6_VOICE_FEATURES; ++c) {
        int32_t sum = 0;
        for (unsigned i = 0; i < sizeof taps / sizeof taps[0]; ++i)
            sum += taps[i] * capture->features[(first + frame + i - DELTA_RADIUS) % ring][c];
        vector[DSP_ROM6_VOICE_FEATURES + c] =
            dsp_rom6_voice_quantize(((sum + 256) >> 9) - offsets[c], mantissas[c], -6);
    }
}

static void adjust_statistics(Statistics *statistics, const uint8_t vector[VECTOR_SIZE],
                              int direction)
{
    for (unsigned i = 0; i < VECTOR_SIZE; ++i) {
        const int32_t v = vector[i];
        statistics->sum[i] += direction * v;
        statistics->squares[i] += direction * v * v;
    }
}

/* Locate one edge of speech, then refine it using crossings and the lower
 * energy threshold. The second edge walks the same window in reverse. */
static int speech_edge(const int16_t *energy, unsigned count, bool reverse,
                       int midpoint, int quarter, int threshold)
{
    const int16_t *first = energy + (reverse ? count - 1 : 0);
    const int step = reverse ? -1 : 1;
    int anchor = 0;
    while (anchor < (int)count && (first[anchor * step] >> 7) < midpoint)
        ++anchor;
    if (anchor == (int)count)
        return -1;
    while (anchor > 0 && (first[anchor * step] >> 7) > quarter)
        --anchor;
    int boundary = anchor, consecutive = 0, previous_crossings = 0;
    for (int i = anchor; i > 0 && anchor - i < 50; --i) {
        const int16_t word = first[i * step];
        if ((word >> 7) > threshold) {
            const int crossings = word & 127;
            if (crossings > 30 || previous_crossings > 30) {
                if (++consecutive >= 2)
                    boundary = i - 1;
                previous_crossings = crossings;
                continue;
            }
            previous_crossings = crossings;
        } else if (anchor - i >= 20) {
            break;
        }
        consecutive = 0;
    }
    return boundary;
}

static bool speech_window(const DspRom6VoiceRecording *recording, unsigned first,
                          unsigned *start, unsigned *length)
{
    const unsigned count = recording->capture.feature_count;
    const int floor = recording->floor, peak = recording->peak;
    if (count < 36 || peak - floor <= 159)
        return false;
    int16_t energy[DSP_ROM6_VOICE_FEATURE_RING - 2 * DELTA_RADIUS];
    for (unsigned i = DELTA_RADIUS; i < count - DELTA_RADIUS; ++i) {
        const unsigned slot = first + i;
        int level = INT16_MAX;
        for (unsigned k = slot - 2; k <= slot + 2; ++k) {
            const int sample = (int16_t)recording->energy_word[k % DSP_ROM6_VOICE_FEATURE_RING] >> 7;
            if (sample < level)
                level = sample;
        }
        const int crossings = recording->energy_word[slot % DSP_ROM6_VOICE_FEATURE_RING] & 127;
        energy[i - DELTA_RADIUS] = (int16_t)(128 * level + crossings);
    }
    const unsigned valid = count - 2 * DELTA_RADIUS;
    const int midpoint = (floor + peak) >> 1;
    const int quarter = (3 * floor + peak) >> 2;
    const int threshold = (7 * floor + peak) >> 3;
    const int left = speech_edge(energy, valid, false, midpoint, quarter, threshold);
    const int right = speech_edge(energy, valid, true, midpoint, quarter, threshold);
    if (left < 0 || right < 0)
        return false;
    const int span = (int)valid + 4 - left - right;
    if (span < 30)
        return false;
    *start = (unsigned)(left > 2 ? left - 2 : 0) + DELTA_RADIUS;
    const unsigned available = count - DELTA_RADIUS - *start;
    const unsigned limit = available < 150 ? available : 150;
    *length = (unsigned)span < limit ? (unsigned)span : limit;
    return *length >= 30;
}

static void encode_words(const DspRom6VoiceCapture *capture, unsigned first,
                         unsigned start, unsigned length, DspRom6VoiceTemplate *result)
{
    const unsigned limit = capture->feature_count - DELTA_RADIUS;
    unsigned left = start > 53 ? start - 50 : DELTA_RADIUS;
    unsigned right = left + 100 < limit ? left + 100 : limit;
    Statistics statistics = {0};
    uint8_t vector[VECTOR_SIZE];
    for (unsigned frame = left; frame < right; ++frame) {
        template_vector(capture, first, frame, vector);
        adjust_statistics(&statistics, vector, 1);
    }
    const unsigned divisor = 128u + (unsigned)((2 * (int)(length - 30) * 17476 + 32768) >> 16);
    const unsigned groups = (32u * length) / divisor;
    result->groups = (uint8_t)groups;
    result->header = (uint16_t)(((groups - 2u) << 8) | (length + groups));
    unsigned end = 0;
    for (unsigned group = 1; group <= groups; ++group) {
        const unsigned begin = end;
        end = (group * length) / groups;
        const unsigned width = end - begin;
        uint32_t sum[VECTOR_SIZE] = {0};
        for (unsigned frame = start + begin; frame < start + end; ++frame) {
            template_vector(capture, first, frame, vector);
            const Fixed inv = reciprocal(normalize((int32_t)(right - left)));
            for (unsigned i = 0; i < VECTOR_SIZE; ++i)
                sum[i] += normalized_byte(vector[i], statistics.sum[i], statistics.squares[i], inv);
            if (frame >= left + 50 && left + 53 < capture->feature_count) {
                template_vector(capture, first, left++, vector);
                adjust_statistics(&statistics, vector, -1);
            }
            if (right < limit) {
                template_vector(capture, first, right++, vector);
                adjust_statistics(&statistics, vector, 1);
            }
        }
        uint16_t *out = result->words + (groups - group) * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS;
        for (unsigned i = 0; i < VECTOR_SIZE; i += 2) {
            const unsigned hi = ((2 * sum[i]) / width + 1) / 2;
            const unsigned lo = ((2 * sum[i + 1]) / width + 1) / 2;
            out[i / 2] = (uint16_t)((hi << 8) | lo);
        }
        out[12] = (uint16_t)(0x100u | (width - 3u));
        for (unsigned i = 0; i < DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS; ++i)
            result->checksum = (uint16_t)(result->checksum + out[i]);
    }
}

bool dsp_rom6_voice_prepare_template(const DspRom6VoiceRecording *recording,
    DspRom6VoiceTemplate *result, uint8_t reply[DSP_ROM6_VOICE_TEMPLATE_REPLY])
{
    const DspRom6VoiceCapture *capture = &recording->capture;
    if (!dsp_rom6_voice_recording_valid(recording))
        return false;
    const unsigned first = (capture->feature_head + DSP_ROM6_VOICE_FEATURE_RING -
                            (unsigned)capture->feature_count) % DSP_ROM6_VOICE_FEATURE_RING;
    unsigned start = 0, length = 0;
    *result = (DspRom6VoiceTemplate){0};
    const bool usable = speech_window(recording, first, &start, &length);
    if (usable)
        encode_words(capture, first, start, length, result);
    const unsigned absolute_start = start + recording->frames - capture->feature_count;
    const uint16_t report[] = {
        2u, usable ? 0u : 1u, (uint16_t)absolute_start,
        usable ? (uint16_t)length : UINT16_MAX,
        (uint16_t)recording->floor, (uint16_t)recording->peak, (uint16_t)absolute_start,
    };
    for (unsigned i = 0; i < sizeof report / sizeof report[0]; ++i) {
        reply[2 * i] = (uint8_t)(report[i] >> 8);
        reply[2 * i + 1] = (uint8_t)report[i];
    }
    return true;
}

bool dsp_rom6_voice_begin_template(DspRom6VoiceRecording *recording,
    DspRom6VoiceTemplate *result, uint16_t *shared, uint8_t reply[DSP_ROM6_VOICE_TEMPLATE_REPLY])
{
    const uint16_t head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    if (recording->phase != DSP_ROM6_VOICE_CAPTURED ||
        head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 2 ||
        shared[head] != mdi_frame_word(0x53, 2) ||
        shared[(head + 1u) % BOOT_MDI_SEND_TAIL] != 0x17 ||
        !dsp_rom6_voice_prepare_template(recording, result, reply))
        return false;
    recording->phase = DSP_ROM6_VOICE_TEMPLATE_PENDING;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 2u) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_rom6_voice_publish_group(DspRom6VoiceTemplate *result, uint16_t *shared)
{
    if (result->published >= result->groups)
        return false;
    const unsigned base = DSP_ROM6_VOICE_TEMPLATE_HPI + 2;
    const unsigned offset = (unsigned)(result->groups - ++result->published) *
                            DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS;
    for (unsigned i = DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS; i > 0; --i)
        shared[base + offset + i - 1] = result->words[offset + i - 1];
    if (result->published == result->groups) {
        shared[DSP_ROM6_VOICE_TEMPLATE_HPI] = result->header;
        shared[base + (unsigned)result->groups * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS] =
            result->checksum;
    }
    return true;
}

bool dsp_rom6_voice_recognition_valid(const DspRom6VoiceRecognition *recognition)
{
    const unsigned count = (unsigned)recognition->primary_count + recognition->secondary_count;
    return count <= DSP_ROM6_VOICE_RECOGNITION_SLOTS && recognition->transfer_count <= count;
}

bool dsp_rom6_voice_recognition_setup(DspRom6VoiceRecognition *recognition,
                                      DspRom6VoiceRecording *recording, uint16_t *shared)
{
    enum { METADATA_WORDS = 6 };
    const uint16_t head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    if (recording->phase != DSP_ROM6_VOICE_IDLE || head >= BOOT_MDI_SEND_TAIL ||
        tail >= BOOT_MDI_SEND_TAIL || head == tail)
        return false;

    const uint16_t header = shared[head];
    const unsigned length = mdi_frame_len(header);
    if (mdi_frame_opcode(header) != 0x53 || length < 2 * METADATA_WORDS ||
        (length & 1u) || length > 2 * (METADATA_WORDS + DSP_ROM6_VOICE_RECOGNITION_SLOTS) ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 1u + length / 2u ||
        shared[(head + 1u) % BOOT_MDI_SEND_TAIL] != 5u)
        return false;

    const DspRom6VoiceRecognition next = {
        .primary_count = shared[(head + 2u) % BOOT_MDI_SEND_TAIL],
        .secondary_count = shared[(head + 3u) % BOOT_MDI_SEND_TAIL],
        .parameters = { shared[(head + 4u) % BOOT_MDI_SEND_TAIL], shared[(head + 5u) % BOOT_MDI_SEND_TAIL] },
        .transfer_count = shared[(head + METADATA_WORDS) % BOOT_MDI_SEND_TAIL],
    };
    const unsigned count = (unsigned)next.primary_count + next.secondary_count;
    if (!count || !dsp_rom6_voice_recognition_valid(&next) || length != 2 * (METADATA_WORDS + count))
        return false;
    *recognition = next;
    for (unsigned i = 0; i < count; ++i)
        recognition->descriptors[i] = shared[(head + METADATA_WORDS + 1u + i) % BOOT_MDI_SEND_TAIL];
    recording->phase = DSP_ROM6_VOICE_RECOGNITION_SETUP_PENDING;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 1u + length / 2u) % BOOT_MDI_SEND_TAIL);
    return true;
}

enum {
    RECOGNITION_BANK_COUNT = 4,
    RECOGNITION_BANK_STRIDE = 0x14a,
    RECOGNITION_BANK_READY = 1
};

static unsigned recognition_bank(unsigned slot)
{
    return DSP_ROM6_VOICE_TEMPLATE_HPI + (slot % RECOGNITION_BANK_COUNT) * RECOGNITION_BANK_STRIDE;
}

void dsp_rom6_voice_banks_open(DspRom6VoiceBanks *banks, uint16_t *shared)
{
    banks->imported = 0;
    banks->next_import = 0;
    for (unsigned i = 0; i < RECOGNITION_BANK_COUNT; ++i)
        shared[recognition_bank(i)] &= (uint16_t)~RECOGNITION_BANK_READY;
}

bool dsp_rom6_voice_bank_ready(const DspRom6VoiceBanks *banks, const uint16_t *shared)
{
    return (shared[recognition_bank(banks->imported)] & RECOGNITION_BANK_READY) != 0;
}

void dsp_rom6_voice_banks_service(DspRom6VoiceBanks *banks, const DspRom6VoiceRecognition *setup,
                                  uint16_t *shared, bool microphone, uint64_t rtc)
{
    if (banks->imported >= setup->transfer_count || !microphone) {
        banks->next_import = 0;
        return;
    }
    if (!banks->next_import)
        banks->next_import = rtc + 30000u;
    if (banks->next_import > rtc || !dsp_rom6_voice_bank_ready(banks, shared))
        return;

    const unsigned slot = banks->imported;
    const unsigned bank = recognition_bank(slot);
    const uint16_t *data = shared + bank + 2;
    memcpy(banks->words[slot], data, sizeof banks->words[slot]);
    const unsigned groups = (setup->descriptors[slot] >> 8) + 2u;
    const unsigned count = groups * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS;
    const uint16_t bit = (uint16_t)(1u << slot);
    banks->checksum_ok &= (uint16_t)~bit;
    if (groups <= DSP_ROM6_VOICE_TEMPLATE_GROUPS) {
        uint16_t checksum = 0;
        for (unsigned i = 0; i < count; ++i)
            checksum = (uint16_t)(checksum + data[i]);
        if (checksum == data[count])
            banks->checksum_ok |= bit;
    }

    shared[bank] &= (uint16_t)~RECOGNITION_BANK_READY;
    ++banks->imported;
    if (banks->imported == setup->transfer_count)
        banks->next_import = 0;
    else
        banks->next_import = rtc + (banks->imported % RECOGNITION_BANK_COUNT ? 100u : 59700u);
}

enum {
    RECOGNITION_LOOKAHEAD = 50,
    RECOGNITION_STATS_FRAMES = 100,
    RECOGNITION_FIRST_FRAME = RECOGNITION_LOOKAHEAD + 2 * DELTA_RADIUS,
    RECOGNITION_RANKS = 3
};

static int16_t path_cost(int32_t cost)
{
    return cost > INT16_MAX ? INT16_MAX : cost < INT16_MIN ? INT16_MIN : (int16_t)cost;
}

static int16_t minimum_cost(int16_t first, int16_t second)
{
    return first < second ? first : second;
}

static bool path_exhausted(int32_t cost)
{
    return cost > INT16_MAX / 2 || cost < INT16_MIN / 2;
}

static int16_t rebase_cost(int16_t cost, int16_t minimum)
{
    if (path_exhausted(cost))
        return cost;
    const int32_t rebased = (int32_t)cost - minimum;
    return path_cost(path_exhausted(rebased) ? 2 * rebased : rebased);
}

static unsigned path_columns(const uint16_t *words, unsigned groups)
{
    unsigned columns = 1;
    for (unsigned g = 0; g < groups; ++g) {
        const uint16_t marker = words[g * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS + VECTOR_SIZE / 2];
        columns += (marker >> 8) + (marker & 255u) + 2;
    }
    return columns;
}

static int16_t vector_cost(const uint8_t vector[VECTOR_SIZE], const uint16_t *group)
{
    int32_t squares = 0;
    for (unsigned i = 0; i < VECTOR_SIZE / 2; ++i) {
        const int high = vector[2*i] - (group[i] >> 8);
        const int low = vector[2*i + 1] - (group[i] & 255);
        squares += high * high + low * low;
    }
    return (int16_t)(squares >> 10);
}

static int16_t step_path(int16_t *path, const uint16_t *words, unsigned groups,
                         const uint8_t speech[VECTOR_SIZE], int16_t background,
                         int16_t *nearest, int32_t *sum)
{
    int16_t best = INT16_MAX;
    int16_t previous = 0;
    unsigned column = 0;
    /* Each write advances a path from the cell to its right, which still
     * holds the previous frame's cost. Group boundaries admit a transition
     * from the preceding group as well. */
    for (unsigned g = 0; g < groups; ++g) {
        const uint16_t *group = words + g * DSP_ROM6_VOICE_TEMPLATE_GROUP_WORDS;
        const uint16_t marker = group[VECTOR_SIZE / 2];
        const unsigned boundary = column++;
        int16_t transition = path[column];
        if (!g)
            transition = minimum_cost(path[boundary], transition);
        const int16_t distance = vector_cost(speech, group);
        *sum = path_cost(*sum + distance);
        *nearest = minimum_cost(*nearest, distance);
        const unsigned stem = marker >> 8;
        const unsigned end = column + stem + (marker & 255u) + 1;
        for (unsigned i = 0; column < end; ++column, ++i) {
            const int16_t advance = path[column + 1u];
            if (i < stem)
                transition = minimum_cost(transition, advance);
            path[column] = path_cost((int32_t)advance + distance);
            best = minimum_cost(best, path[column]);
        }
        path[boundary] = path_cost((int32_t)transition + previous);
        if (g)
            best = minimum_cost(best, path[boundary]);
        previous = distance;
    }
    path[column] = path_cost((int32_t)background + previous);
    return minimum_cost(best, path[column]);
}

static void recognition_vector(const DspRom6VoiceCapture *capture,
                               unsigned frames, unsigned end, uint8_t speech[VECTOR_SIZE])
{
    const unsigned ring = DSP_ROM6_VOICE_FEATURE_RING;
    const unsigned offset = (capture->feature_head + ring - frames % ring) % ring;
    /* Three raw frames on either side of a vector supply its delta. The
     * winning path sees vectors delayed by another fifty frames. */
    const unsigned start = end > RECOGNITION_STATS_FRAMES + DELTA_RADIUS
        ? end - RECOGNITION_STATS_FRAMES : DELTA_RADIUS;
    Statistics statistics = {0};
    for (unsigned i = start; i < end; ++i) {
        uint8_t vector[VECTOR_SIZE];
        template_vector(capture, offset, i, vector);
        adjust_statistics(&statistics, vector, 1);
    }
    const Fixed inverse = reciprocal(normalize((int32_t)(end - start)));
    template_vector(capture, offset, end - RECOGNITION_LOOKAHEAD, speech);
    for (unsigned i = 0; i < VECTOR_SIZE; ++i)
        speech[i] = normalized_byte(speech[i], statistics.sum[i], statistics.squares[i], inverse);
}

void dsp_rom6_voice_score(DspRom6VoiceScoring *scoring, const DspRom6VoiceRecognition *setup,
                         const DspRom6VoiceBanks *banks, const DspRom6VoiceRecording *recording)
{
    const unsigned frame = RECOGNITION_FIRST_FRAME + scoring->frames;
    const unsigned count = setup->primary_count + setup->secondary_count;
    if (!count || count > DSP_ROM6_VOICE_RECOGNITION_SLOTS ||
        recording->frames < frame || banks->imported < setup->transfer_count ||
        recording->frames - frame >
            DSP_ROM6_VOICE_FEATURE_RING - RECOGNITION_STATS_FRAMES - 2 * DELTA_RADIUS)
        return;
    const unsigned mask = (1u << count) - 1u;
    if ((banks->checksum_ok & mask) != mask)
        return;
    int16_t nearest = INT16_MAX;
    int16_t best = INT16_MAX;
    int32_t sum = 0;
    unsigned distances = 0;
    uint8_t speech[VECTOR_SIZE];
    recognition_vector(&recording->capture, recording->frames, frame - DELTA_RADIUS, speech);
    int16_t background = rebase_cost(scoring->background, scoring->minimum);
    for (unsigned slot = 0; slot < count; ++slot) {
        const unsigned groups = (setup->descriptors[slot] >> 8) + 2u;
        const unsigned columns = (setup->descriptors[slot] & 255u) + 1u;
        const uint16_t *words = banks->words[slot];
        if (groups > DSP_ROM6_VOICE_TEMPLATE_GROUPS || columns > DSP_ROM6_VOICE_RECOGNITION_PATH ||
            path_columns(words, groups) > columns)
            return;
    }
    for (unsigned slot = 0; slot < count; ++slot) {
        const unsigned groups = (setup->descriptors[slot] >> 8) + 2u;
        const unsigned columns = (setup->descriptors[slot] & 255u) + 1u;
        int16_t *path = scoring->paths[slot];
        for (unsigned i = 0; i < columns; ++i)
            path[i] = scoring->frames ? rebase_cost(path[i], scoring->minimum) : INT16_MAX;
        best = minimum_cost(best, step_path(path, banks->words[slot], groups, speech,
                                            background, &nearest, &sum));
        distances += groups;
    }
    const int32_t mean = sum / (int32_t)distances;
    const int32_t correction = mean + ((2 * 19661 * (nearest - mean)) >> 16);
    scoring->background = path_cost((int32_t)background + correction);
    best = minimum_cost(best, scoring->background);
    for (unsigned slot = 0; slot < count; ++slot) {
        int16_t *first = scoring->paths[slot];
        *first = path_cost((int32_t)*first + correction);
        best = minimum_cost(best, *first);
    }
    scoring->minimum = best;
    ++scoring->frames;
}

bool dsp_rom6_voice_recognition_reply(const DspRom6VoiceScoring *scoring,
                                     const DspRom6VoiceRecognition *setup,
                                     const DspRom6VoiceRecording *recording,
                                     uint8_t reply[DSP_ROM6_VOICE_RECOGNITION_REPLY])
{
    if (!scoring->frames || scoring->frames + RECOGNITION_FIRST_FRAME - 1u != recording->frames)
        return false;
    unsigned slots[RECOGNITION_RANKS] = {0};
    int16_t scores[RECOGNITION_RANKS] = {0};
    unsigned length = 0;
    const unsigned candidates = setup->primary_count + setup->secondary_count;
    for (unsigned slot = 0; slot < candidates; ++slot) {
        const int16_t cost = scoring->paths[slot][0];
        if (path_exhausted(cost))
            continue;
        unsigned rank = 0;
        while (rank < length && scores[rank] <= cost)
            ++rank;
        if (rank == RECOGNITION_RANKS)
            continue;
        if (length < RECOGNITION_RANKS)
            ++length;
        for (unsigned i = length - 1u; i > rank; --i) {
            slots[i] = slots[i - 1u];
            scores[i] = scores[i - 1u];
        }
        slots[rank] = slot;
        scores[rank] = cost;
    }
    const uint16_t words[] = {
        7, (uint16_t)length,
        (uint16_t)slots[0], (uint16_t)slots[1], (uint16_t)slots[2],
        (uint16_t)scores[0], (uint16_t)scores[1], (uint16_t)scores[2],
        (uint16_t)recording->floor, (uint16_t)recording->peak, (uint16_t)scoring->background,
    };
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; ++i) {
        reply[2*i] = (uint8_t)(words[i] >> 8);
        reply[2*i + 1] = (uint8_t)words[i];
    }
    return true;
}
