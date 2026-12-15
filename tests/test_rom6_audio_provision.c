#include "services/rom6_audio_provision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { IMAGE_LEN = 0x24000, EE = 0x2000, FLAT = EE+0x26, LOGICAL = 0x410,
       JOURNAL = FLAT+0x1000, BLOCK_END = EE+0x10000 };
static uint8_t image[IMAGE_LEN], saved[IMAGE_LEN];
static EepromAudioDefaults defaults;

static void put16(size_t p, unsigned value) {
    image[p] = (uint8_t)(value >> 8); image[p+1] = (uint8_t)value;
}
static void put32(size_t p, unsigned value) {
    put16(p, value >> 16); put16(p+2, value);
}
static void block(size_t p, unsigned sequence) {
    put16(p, 0xf0f0); put16(p+2, 0xfff8); put16(p+4, 1);
    memcpy(image+p+6, "EEPROM", 6);
    put32(p+0x0c, sequence); put16(p+0x22, 0x1000);
}
static void setup(void) {
    memset(image, 0xff, sizeof image);
    put32(0x100, 0x301); put16(0x104, LOGICAL); put16(0x106, 132);
    put32(0x108, 0x302); put16(0x10c, LOGICAL+132); put16(0x10e, 8);
    block(EE, 1);
    for (unsigned i = 0; i < 132; ++i) defaults.record301[i] = (uint8_t)(1+3*i);
    memset(defaults.record302, 5, 4); memset(defaults.record302+4, 0, 4);
}
static int provision(void) {
    return rom6_audio_provision(image, sizeof image, EE, sizeof image-EE,
                               &defaults, NULL, NULL);
}
static size_t append(size_t at, unsigned logical, const uint8_t* bytes, size_t len) {
    size_t header = len > 63 ? 6 : 4;
    image[at] = len > 63 ? 0 : (uint8_t)(len << 2);
    unsigned sum = (logical >> 8)+(logical & 255);
    for (size_t i = 0; i < len; ++i) sum += bytes[i];
    image[at+1] = (uint8_t)sum;
    if (header == 6) put16(at+2, (unsigned)len);
    put16(at+header-2, logical);
    memcpy(image+at+header, bytes, len);
    return (at+header+len+1) & ~(size_t)1;
}

static void erased_and_fixed_point(void) {
    setup();
    memcpy(saved, image, sizeof image);
    assert(provision() == 2);
    memcpy(saved+FLAT+LOGICAL, defaults.record301, 132);
    memcpy(saved+FLAT+LOGICAL+132, defaults.record302, 8);
    assert(!memcmp(saved, image, sizeof image)); // only these persistent fields
    assert(provision() == 0);
    assert(!memcmp(saved, image, sizeof image));
}

static void preserve_populated_and_partial_record(void) {
    setup();
    image[FLAT+LOGICAL] = 0; // even partially programmed data is not virgin
    assert(provision() == 1);
    assert(image[FLAT+LOGICAL] == 0 && image[FLAT+LOGICAL+1] == 0xff);
    assert(!memcmp(image+FLAT+LOGICAL+132, defaults.record302, 8));
    memcpy(saved, image, sizeof image);
    assert(provision() == 0);
    assert(!memcmp(saved, image, sizeof image));
}

static void journal_visible_values_win_and_erased_overrides_append(void) {
    uint8_t ff[132]; memset(ff, 0xff, sizeof ff);
    setup();
    size_t next = append(JOURNAL, LOGICAL, defaults.record301, 132);
    append(next, LOGICAL+132, defaults.record302, 8);
    memcpy(saved, image, sizeof image);
    assert(provision() == 0);
    assert(!memcmp(saved, image, sizeof image));

    setup();
    // Old flat calibration is superseded by valid erasure deltas. Repair must
    // append a new logical value; overwriting the flat bytes would be invisible.
    memset(image+FLAT+LOGICAL, 0x24, 140);
    next = append(JOURNAL, LOGICAL, ff, 132);
    next = append(next, LOGICAL+132, ff, 8);
    memcpy(saved, image, sizeof image);
    assert(provision() == 2);
    assert(!memcmp(saved, image, next));
    assert(image[next] == 0 && image[next+2] == 0 && image[next+3] == 132);
    assert(!memcmp(image+next+6, defaults.record301, 132));
    assert(image[next+138] == 32);
    assert(!memcmp(image+next+142, defaults.record302, 8));
    memcpy(saved, image, sizeof image);
    assert(provision() == 0);
    assert(!memcmp(saved, image, sizeof image));
}

static void corrupt_checksums_do_not_shadow_flat_data(void) {
    setup();
    append(JOURNAL, LOGICAL, defaults.record301, 132);
    image[JOURNAL+1] ^= 1;
    assert(provision() == 2);
    assert(!memcmp(image+FLAT+LOGICAL, defaults.record301, 132));
    assert(provision() == 0);
}

static void capacity_and_malformed_store_are_atomic(void) {
    uint8_t ff[8], pad[60]; memset(ff, 0xff, sizeof ff); memset(pad, 0, sizeof pad);
    setup();
    size_t next = append(JOURNAL, LOGICAL+132, ff, 8);
    while (BLOCK_END-next > 64) next = append(next, 0x800, pad, sizeof pad);
    if (BLOCK_END-next > 6) next = append(next, 0x800, pad, BLOCK_END-next-6);
    assert(BLOCK_END-next < 12);
    memcpy(saved, image, sizeof image);
    assert(provision() == -1);
    assert(!memcmp(saved, image, sizeof image)); // 0301 must not be half-repaired

    setup();
    image[JOURNAL] = 0; put16(JOURNAL+2, 0xffff);
    memcpy(saved, image, sizeof image);
    assert(provision() == -1);
    assert(!memcmp(saved, image, sizeof image));
}

static void generation_signature_and_partition_bounds(void) {
    setup();
    block(EE+0x10000, 2);
    assert(provision() == 2);
    assert(image[FLAT+LOGICAL] == 0xff);
    assert(!memcmp(image+FLAT+0x10000+LOGICAL, defaults.record301, 132));
    setup();
    block(EE+0x10000, 1); // ambiguous live generation
    memcpy(saved, image, sizeof image);
    assert(provision() == -1 && !memcmp(saved, image, sizeof image));
    setup();
    memcpy(image+0x180, image+0x100, 16); // ambiguous directory signature
    memcpy(saved, image, sizeof image);
    assert(provision() == -1 && !memcmp(saved, image, sizeof image));
    setup();
    memcpy(saved, image, sizeof image);
    assert(rom6_audio_provision(image, sizeof image, EE, 0x400, &defaults, NULL, NULL) == -1);
    assert(!memcmp(saved, image, sizeof image));
    assert(rom6_audio_provision(image, sizeof image, EE, sizeof image-EE, NULL, NULL, NULL) == 0);
    assert(!memcmp(saved, image, sizeof image));
}

enum { RING_SRC = 0x200, RING_DIR = 0x80, RING_N = 6, RING_LEN = 12, RING_SIZE = 72 };

// Synthetic data, separate from both the hardware calibration and any MCU.
static uint32_t ringing_setup(void) {
    setup();
    put32(RING_DIR, 0x754); put16(RING_DIR+6, 304);
    put32(RING_DIR+8, 0x755); put16(RING_DIR+12, LOGICAL); put16(RING_DIR+14, RING_LEN);
    put32(RING_DIR+16, 0x756); put16(RING_DIR+22, 20);
    memset(image+FLAT+LOGICAL, 0, RING_SIZE);
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < 24; ++i) hash = (hash ^ image[RING_DIR+i]) * 16777619u;
    for (size_t i = 0; i < RING_SIZE; ++i) {
        uint8_t value = i % RING_LEN == 10 ? (uint8_t)(11+i/RING_LEN) : (uint8_t)(i*3);
        image[RING_SRC+i] = value;
        hash = (hash ^ value) * 16777619u;
    }
    return hash;
}

static int ringing(uint32_t sig) {
    return rom6_ringing_provision(image, sizeof image, EE, sizeof image-EE, sig, NULL, NULL);
}

static void unchanged(uint32_t sig, int expected) {
    memcpy(saved, image, sizeof image);
    assert(ringing(sig) == expected);
    assert(!memcmp(image, saved, sizeof image));
}

static void ringing_initializes_only_the_empty_bank(void) {
    uint32_t sig = ringing_setup();
    unchanged(0, 0);
    unchanged(sig ^ 1u, -1);
    memcpy(saved, image, sizeof image);
    assert(ringing(sig) == RING_N);
    static uint8_t result[sizeof image];
    memcpy(result, image, sizeof image);
    memcpy(image, saved, sizeof image);
    size_t p = JOURNAL;
    for (size_t off = 0; off < RING_SIZE; off += RING_LEN)
        p = append(p, LOGICAL+off, image+RING_SRC+off, RING_LEN);
    assert(!memcmp(image, result, sizeof image));
    unchanged(sig, 0);

    ringing_setup();
    image[FLAT+LOGICAL+RING_SIZE-1] = 1;
    unchanged(sig, 0);
    ringing_setup();
    uint8_t user[2] = {0x04,0};
    append(JOURNAL, LOGICAL+RING_LEN+2, user, sizeof user);
    unchanged(sig, 0);
    image[JOURNAL+1] ^= 1;
    unchanged(sig, -1);
    ringing_setup();
    size_t next = append(JOURNAL, LOGICAL, image+FLAT+LOGICAL, RING_LEN);
    assert(ringing(sig) == RING_N && image[next] == RING_LEN*4);
    unchanged(sig, 0);
}

static void ringing_rejects_ambiguous_or_unsafe_inputs(void) {
    uint32_t sig = ringing_setup();
    memcpy(image+RING_SRC+RING_SIZE, image+RING_SRC, RING_SIZE);
    unchanged(sig, -1);
    ringing_setup();
    memcpy(image+RING_DIR+24, image+RING_DIR, 24);
    unchanged(sig, -1);
    ringing_setup();
    memset(image+FLAT+0x300, 0, RING_SIZE);
    put16(RING_DIR+12, 0x300); // different zero-filled field, still in bounds
    unchanged(sig, -1);
    ringing_setup();
    image[RING_SRC] ^= 1; // correct name IDs, wrong settings
    unchanged(sig, -1);
    ringing_setup();
    put16(RING_DIR+12, 0xfff); // last record would run into the journal
    unchanged(sig, -1);
    ringing_setup();
    image[JOURNAL+RING_N*(RING_LEN+4)-1] = 0; // can't append the entire batch
    unchanged(sig, -1);
    ringing_setup();
    block(EE+0x10000, 2); // newer generation with existing user settings
    unchanged(sig, 0);
    memset(image+FLAT+0x10000+LOGICAL, 0, RING_SIZE);
    assert(ringing(sig) == RING_N && image[JOURNAL] == 0xff);
    assert(image[JOURNAL+0x10000] == 4*RING_LEN);
    unchanged(sig, 0);
}

int main(void) {
    erased_and_fixed_point();
    preserve_populated_and_partial_record();
    journal_visible_values_win_and_erased_overrides_append();
    corrupt_checksums_do_not_shadow_flat_data();
    capacity_and_malformed_store_are_atomic();
    generation_signature_and_partition_bounds();
    ringing_initializes_only_the_empty_bank();
    ringing_rejects_ambiguous_or_unsafe_inputs();
    puts("rom6 audio provisioning: erased-only, journal, NOR, capacity, generations and bounds PASS");
    return 0;
}
