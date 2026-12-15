/* Optional private-image test for NSE-1 v5.30 and NHM-5 v5.79.
 * Emulate the host end of a two-bank upload. No ARM or radio services.
 *, cold boot stages 0 through 3. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsp/c54x/dsp54_device.h"
#include "dsp/host/dsp_hpi.h"
#include "models/dsp_image_catalog.h"
#include "models/sha1.h"

static Dsp54 *dsp;
static uint8_t file_bytes[2097153];

static size_t read_image(const char *path, const char *sha1)
{
    FILE *file = fopen(path, "rb");
    assert(file);
    size_t n = fread(file_bytes, 1, sizeof file_bytes - 1, file);
    assert(n && !ferror(file) && fgetc(file) == EOF);
    fclose(file);
    file_bytes[n] = 0;
    char digest[41];
    dct3_sha1_hex(file_bytes, n, digest);
    assert(!strcmp(sha1, digest));
    return n;
}

static unsigned word(size_t offset)
{
    return 256u * file_bytes[offset] + file_bytes[offset + 1];
}

static void start(const Dsp54ImageSpec *spec)
{
    Dsp54StagedDrom staged;
    Dsp54DromGeometry geometry = { spec->drom_geometry.address_base,
                                   spec->drom_geometry.address_words };
    Dsp54DromLoadResult result = dsp54_stage_drom(spec->drom_path, geometry,
                                                  spec->drom_sha1_hex, &staged);
    assert(result.error == DSP54_DROM_LOAD_OK && result.loaded_words == geometry.address_words);
    size_t bytes = read_image(spec->program_path, spec->sha1_hex);
    assert(!dsp54_open_image(spec, file_bytes, bytes - 1, &staged));
    dsp = dsp54_open_image(spec, file_bytes, bytes, &staged);
    dsp54_staged_drom_free(&staged);
    assert(dsp);
    dsp54_enable_mad2_clock(dsp);
}

static void send_word(unsigned index, uint16_t value)
{
    dsp54_hpi_write(dsp, DSP_HPI_HOST_BASE + 2 * index, value);
}

static uint16_t receive_word(unsigned index)
{
    return dsp54_hpi_read(dsp, DSP_HPI_HOST_BASE + 2 * index);
}

/* Find the loader by its opening instruction sequence and six-word descriptor.
 * Its load location is relative to the HPI window, regardless of the flash layout. */
static void upload(size_t bytes)
{
    unsigned found = 0;
    for (size_t i = 12; i + 12 <= bytes; i += 2) {
        if (word(i) != 0xf7bb || word(i + 2) != 0x7718 ||
            word(i + 6) != 0x771d || word(i + 8) != 0xffa8 || word(i + 10) != 0x7728)
            continue;
        unsigned offset = word(i - 12) - DSP_HPI_DATA_BASE;
        unsigned count = word(i - 8);
        assert(offset < DSP_HPI_WORD_COUNT && count && count <= DSP_HPI_WORD_COUNT - offset);
        assert(i + 2u * count <= bytes);
        for (unsigned j = 0; j < count; j++)
            send_word(offset + j, word(i + 2 * j));
        found++;
    }
    assert(found == 1);
}

static Dsp54Status advance(void)
{
    uint64_t end = dsp54_elapsed_cycles(dsp) + 180000;
    while (dsp54_elapsed_cycles(dsp) < end) {
        uint64_t before = dsp54_elapsed_cycles(dsp);
        int grant = end - before > 64 ? 64 : (int)(end - before);
        int wait = dsp54_hpi_take_stall(dsp, grant);
        dsp54_stall_cycles(dsp, wait);
        dsp54_step_cycles(dsp, grant - wait);
        dsp54_hpi_resolve(dsp);
        assert(!dsp54_halted(dsp) && dsp54_elapsed_cycles(dsp) > before);
    }
    Dsp54Status status;
    dsp54_status(dsp, &status);
    return status;
}

static void resume_upload(void)
{
    size_t n = dsp54_device_state_size();
    uint8_t *from = malloc(n + 1), *expected = malloc(n), *resumed = malloc(n);
    assert(from && expected && resumed);
    /* The first clock is inside the two-word startup instruction.
     * Use an unaligned snapshot as in the native packed envelope. */
    dsp54_step_cycles(dsp, 1);
    assert(dsp54_device_save(dsp, from + 1, n) == 0);
    dsp54_step_cycles(dsp, 63);
    assert(dsp54_device_save(dsp, expected, n) == 0);
    assert(dsp54_device_restore(dsp, from + 1, n - 1) != 0);
    from[1] ^= 1;
    assert(dsp54_device_restore(dsp, from + 1, n) != 0);
    assert(dsp54_elapsed_cycles(dsp) == 64);
    from[1] ^= 1;
    assert(dsp54_device_restore(dsp, from + 1, n) == 0);
    dsp54_step_cycles(dsp, 63);
    assert(dsp54_device_save(dsp, resumed, n) == 0);
    assert(!memcmp(resumed, expected, n));
    free(resumed);
    free(expected);
    free(from);
}

static void check(Dsp54ImageId id, const char *flash, const char *digest)
{
    start(dsp54_image_spec(id));
    upload(read_image(flash, digest));
    enum { HEADER = 0x7b, LENGTH = 0x7e, MAIL = 0x7f, CHUNK = 0x200 };
    const uint16_t header[] = { 0x100, 0x300, 0, 2 * CHUNK, 1, 1, CHUNK };
    for (unsigned i = 0; i < sizeof header / sizeof header[0]; i++)
        send_word(HEADER + i, header[i]);
    dsp54_cold_release(dsp, 0xff80);
    resume_upload();
    Dsp54Status status = advance();
    assert(!status.idle && dsp54_clock_state(dsp).pll_rate);
    for (unsigned i = 0; i < sizeof header / sizeof header[0]; i++)
        assert(receive_word(HEADER + i) == header[i]);
    for (unsigned bank = 0; bank < 2; bank++) {
        for (unsigned j = 0; j < CHUNK; j++)
            send_word(header[bank] + j, word(64 + 2 * (bank * CHUNK + j)));
        send_word(MAIL + bank, 0);
        status = advance();
        assert(receive_word(MAIL) == 1 && receive_word(MAIL + 1) == 1);
        assert(receive_word(LENGTH) == (1 - bank) * CHUNK);
    }
    if (id == DSP54_IMAGE_ROM4_PROGRAM)
        assert(status.idle == 1);
    uint16_t saved = receive_word(header[0]);
    dsp54_warm_reset(dsp, 0xff80);
    assert(!dsp54_elapsed_cycles(dsp) && receive_word(header[0]) == saved);
    dsp54_destroy(dsp);
    printf("PASS %s reset and two loader acknowledgments\n", flash);
}

int main(void)
{
    check(DSP54_IMAGE_ROM4_PROGRAM, "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
          "5aa0692c57bb726187c6686dff5789b928f8a26a");
    check(DSP54_IMAGE_ROM6_PROGRAM, "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls",
          "4139d434f8934f292e2b6537ba8526017eccff66");
    return 0;
}
