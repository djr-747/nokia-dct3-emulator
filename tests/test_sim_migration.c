/* Standalone migration of the emulator's two historical save types.
 * The fixtures are the offline test profile, before and after a 3310 boot. */
#include "gsm_sim.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t old[SIM_IMPORT_MAX], a[SIM_IMAGE_MAX], b[SIM_IMAGE_MAX];

static size_t fixture(const char *file)
{
    FILE *f = fopen(file, "rb");
    assert(f);
    size_t n = fread(old, 1, sizeof old, f);
    assert(n > 16 && feof(f) && !ferror(f));
    fclose(f);
    return n;
}

static void compare(const SimCard *expected, const SimCard *actual)
{
    assert(expected->media.count == actual->media.count);
    for (unsigned i = 0; i < expected->media.count; ++i) {
        const SimFile *f = &expected->media.files[i], *g = &actual->media.files[i];
        assert(f->df == g->df && f->fid == g->fid && f->size == g->size);
        assert(f->structure == g->structure && f->record_size == g->record_size);
        const uint8_t *x = expected->media.bytes + f->offset;
        const uint8_t *y = actual->media.bytes + g->offset;
        if (memcmp(x, y, f->size)) {
            unsigned pos = 0;
            while (pos < f->size && x[pos] == y[pos]) ++pos;
            fprintf(stderr, "profile mismatch %04X/%04X at %u (%02X vs %02X)\n",
                    f->df, f->fid, pos, x[pos], y[pos]);
            assert(0);
        }
    }
    size_t n = sim_save(expected, a, sizeof a);
    assert(n && sim_save(actual, b, sizeof b) == n && !memcmp(a,b,n));
}

static unsigned le32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((unsigned)p[3] << 24);
}

static void reverse(uint8_t *p, size_t n)
{
    for (unsigned i = 0; i < n/2; ++i) {
        uint8_t x = p[i];
        p[i] = p[n-1-i];
        p[n-1-i] = x;
    }
}

static unsigned endian_swap(uint8_t *p)
{
    unsigned n = le32(p);
    reverse(p, 4);
    reverse(p + 4, 4);
    reverse(p + 10, 2);
    if (p[8] == 1 || p[8] == 3)
        for (unsigned j = 29; j < n;)
            j += endian_swap(p + j);
    return n;
}

int main(void)
{
    SimCard standard, raw, saved, untouched;
    size_t n = fixture("tests/fixtures/sim/legacy-raw.fixture");
    assert(sim_init(&standard, SIM_PROFILE_DEFAULT));
    assert(sim_load(&raw, old, n));
    compare(&standard, &raw);
    assert(!sim_snapshot_restore(&raw, old, n));
    untouched = raw;
    for (unsigned i = 0; i < n; i += 17)
        assert(!sim_load(&raw, old, i));
    const unsigned bad_offsets[] = {0, 15, 16, 20, 24, 25, 26, 45, 49, 53, 54, 55, 72, 76, 110};
    for (unsigned i = 0; i < sizeof bad_offsets / sizeof bad_offsets[0]; ++i) {
        unsigned off = bad_offsets[i];
        old[off] ^= 0xFF;
        assert(!sim_load(&raw, old, n));
        old[off] ^= 0xFF;
    }
    assert(!memcmp(&untouched, &raw, sizeof raw));
    reverse(old + 14, 2);
    assert(endian_swap(old + 16) + 16 == n);
    assert(sim_load(&raw, old, n));
    compare(&standard, &raw);

    n = fixture("tests/fixtures/sim/legacy-boot.fixture");
    assert(sim_load(&saved, old, n));
    assert(!saved.update.serial && saved.session.df == 0x3F00 && !saved.session.ef);
    assert(sim_load(&raw, old + 20, le32(old + 12)));
    compare(&saved, &raw);
    const uint8_t *loci = sim_file_data(&saved, 0x7F20, 0x6F7E, NULL);
    assert(loci && !memcmp(loci + 4, (uint8_t[]){5,0xF5,0x10,0,1}, 5) && !(loci[10] & 7));
    assert(sim_load(&raw, b, sim_image_size(&saved)));
    compare(&saved, &raw);
    assert(!sim_load(&saved, old, n-1));
    old[8] = 2;
    assert(!sim_load(&saved, old, n));
    old[8] = 1;
    old[14] = 0xFF;
    assert(!sim_load(&saved, old, n));
    compare(&saved, &raw);
    printf("SIM migration passed (%u files, %zu-byte portable image)\n",
           saved.media.count, sim_image_size(&saved));
    return 0;
}
