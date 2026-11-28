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

int main(void) {
    erased_and_fixed_point();
    preserve_populated_and_partial_record();
    journal_visible_values_win_and_erased_overrides_append();
    corrupt_checksums_do_not_shadow_flat_data();
    capacity_and_malformed_store_are_atomic();
    generation_signature_and_partition_bounds();
    puts("rom6 audio provisioning: erased-only, journal, NOR, capacity, generations and bounds PASS");
    return 0;
}
