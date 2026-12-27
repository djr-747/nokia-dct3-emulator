#include "web/cosim.h"
#ifdef DCT3_WEB_COSIM
#include "machine/dsp_domain.h"
#include "dsp/c54x/mu4/board.h"
#include "dsp/c54x/mu4/nand.h"
#include "gsm/radio/clocks.h"
#include "host/stereo_wave.h"
#include "models/sha1.h"
#include "models/5510/mu4.h"
#include <emscripten.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The optional 5510 board runs the user's U101 image even with GSM in
 * HLE. Keep the immutable seed separate from imported music. */
typedef struct {
    uint8_t resident[21578], factory[953344];
    uint8_t u301[MU4_U301_BYTES], maskrom[MU4_MASKROM_BYTES];
    size_t u301_size, maskrom_size;
} WebMu4Seed;
static WebMu4Seed *mu4_seed;
static Mu4Board *mu4_board;

/* Sparse, verified factory NAND. Only the visible FAT12 volume may be
 * populated. Matches tools/dsp/mu4_demo.py::seed_tracks, including packed
 * FAT entries that cross sector boundaries. The board owns a working copy,
 * so an incomplete import can be discarded while the old phone runs. */
enum {
    SECTOR = MU4_NAND_PAGE_DATA, RECORD = MU4_NAND_RECORD_SIZE,
    FAT = 34, FAT_SECTORS = 127, ROOT = 288, DATA = 320,
    PER_CLUSTER = 32, CLUSTERS = 3894, DIRECTORY_SIZE = 512,
    FAT_USED = ((CLUSTERS + 2) * 3 + 2 * SECTOR - 1) / (2 * SECTOR),
};
typedef struct {
    uint8_t *image;
    size_t bytes;
} Volume;
static Volume library;
/* An explicit import replaces the running board's volume at the next boot. */
static bool volume_replaced;
static struct {
    Volume volume;
    uint8_t *fat[2][FAT_USED], *root[DATA - ROOT], *next;
    unsigned remaining, cluster, files;
    bool open;
} batch;

static void put_le(uint8_t *p, unsigned value, unsigned n)
{
    for (unsigned i = 0; i < n; ++i)
        p[i] = (uint8_t)(value >> (8 * i));
}

EMSCRIPTEN_KEEPALIVE
void dct3_web_mu4_cancel(void)
{
    free(batch.volume.image);
    memset(&batch, 0, sizeof batch);
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_begin(unsigned pages)
{
    dct3_web_mu4_cancel();
    /* U101 writes its track list into the remaining cluster and directory slot. */
    if (!mu4_seed || pages > (CLUSTERS - 1) * PER_CLUSTER)
        return 0;
    if (pages) {
        batch.volume.bytes = sizeof mu4_seed->factory + pages * RECORD;
        batch.volume.image = malloc(batch.volume.bytes);
        if (!batch.volume.image)
            return 0;
        /* Factory records are sparse and sorted. Insert the new records
         * between the empty root directory and the reserved system area. */
        const uint8_t *seed = mu4_seed->factory;
        for (size_t i = 0; i < sizeof mu4_seed->factory; i += RECORD) {
            unsigned row = seed[i] | (seed[i+1] << 8) | (seed[i+2] << 16);
            uint8_t *record = batch.volume.image + i;
            if (row >= DATA) {
                if (!batch.next)
                    batch.next = record;
                record += pages * RECORD;
            } else if (row >= ROOT) {
                batch.root[row - ROOT] = record + 4;
            } else if (row >= FAT && (row - FAT) % FAT_SECTORS < FAT_USED) {
                batch.fat[(row - FAT) / FAT_SECTORS][(row - FAT) % FAT_SECTORS] = record + 4;
            }
            memcpy(record, seed + i, RECORD);
        }
        batch.remaining = pages;
        batch.cluster = 2;
    }
    batch.open = true;
    return 1;
}

static void set_link(unsigned cluster, unsigned next)
{
    const unsigned pos = cluster * 3 / 2, shift = (cluster & 1u) * 4;
    for (unsigned copy = 0; copy < 2; ++copy) {
        uint8_t **fat = batch.fat[copy];
        uint8_t *lo = fat[pos / SECTOR] + pos % SECTOR;
        uint8_t *hi = fat[(pos + 1) / SECTOR] + (pos + 1) % SECTOR;
        unsigned pair = (*lo | (*hi << 8)) | (next << shift);
        *lo = (uint8_t)pair;
        *hi = (uint8_t)(pair >> 8);
    }
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_add(const uint8_t *track, size_t size)
{
    if (!track || !batch.open || size <= 384 + SECTOR || size > batch.remaining * SECTOR ||
        batch.files + 1 >= DIRECTORY_SIZE || memcmp(track, "ID3", 3) ||
        memcmp(track + 384, "LockStream Embedded", 19))
        return 0;
    const unsigned pages = (size + SECTOR - 1) / SECTOR;
    const unsigned end = batch.cluster + (pages + PER_CLUSTER - 1) / PER_CLUSTER;
    if (end >= CLUSTERS + 2)
        return 0;
    const unsigned pos = batch.files * 32;
    uint8_t *entry = batch.root[pos / SECTOR] + pos % SECTOR;
    memcpy(entry, "SONG0000LSE ", 12);
    unsigned number = ++batch.files;
    for (int i = 7; i >= 4; --i, number /= 10)
        entry[i] = '0' + number % 10;
    put_le(entry + 24, 0x21, 2);
    put_le(entry + 26, batch.cluster, 2);
    put_le(entry + 28, size, 4);
    unsigned row = DATA + (batch.cluster - 2) * PER_CLUSTER;
    while (size) {
        uint8_t *record = batch.next;
        const size_t n = size < SECTOR ? size : SECTOR;
        put_le(record, row++, 4);
        memcpy(record + 4, track, n);
        memset(record + 4 + n, 0, SECTOR - n);
        memset(record + 4 + SECTOR, 0xff, MU4_NAND_PAGE_SPARE);
        track += n;
        size -= n;
        batch.next += RECORD;
        --batch.remaining;
    }
    for (; batch.cluster < end; ++batch.cluster)
        set_link(batch.cluster, batch.cluster + 1 == end ? 0xfff : batch.cluster + 1);
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_commit(void)
{
    if (!batch.open || batch.remaining)
        return 0;
    free(library.image);
    library = batch.volume;
    volume_replaced = true;
    memset(&batch, 0, sizeof batch);
    return 1;
}

/* The headphone jack has its own sample clock, independent of the
 * handset sounder. JS drains both channels after stepping the machine. */
static Dct3Machine *bound;
static bool headphones, line_plug;
static StereoWave line_wave;
static uint8_t *line_bytes;
static int16_t stereo[16384][2];
static unsigned frames;

static void headphone_sample(void *opaque, uint64_t cycle, int16_t left, int16_t right)
{
    (void)opaque;
    if (cycle && frames < sizeof stereo / sizeof stereo[0]) {
        stereo[frames][0] = left;
        stereo[frames++][1] = right;
    }
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_stereo(int inserted)
{
    if (!bound || !machine_set_mu4_stereo(bound, inserted != 0))
        return 0;
    headphones = inserted != 0;
    frames = 0;
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_line_in(int inserted)
{
    if (!bound || !machine_set_mu4_line_in(bound, inserted != 0))
        return 0;
    line_plug = inserted != 0;
    return 1;
}

/* Replace the external player independently of the jack contact. A bad
 * input leaves the old source playing. A null, zero-length input clears it. */
EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_line_wave(const uint8_t *data, size_t bytes)
{
    if (!bound || (!!data != !!bytes) || bytes > STEREO_WAVE_LIMIT)
        return 0;
    StereoWave next = {0};
    uint8_t *copy = NULL;
    if (data) {
        copy = malloc(bytes);
        if (!copy)
            return 0;
        memcpy(copy, data, bytes);
        if (!stereo_wave_open(&next, copy, bytes, MU4_AUDIO_SAMPLE_HZ)) {
            free(copy);
            return 0;
        }
    }
    if (dsp_domain_sync(bound)) {
        free(copy);
        return 0;
    }
    free(line_bytes);
    line_bytes = copy;
    line_wave = next;
    mu4_board_set_line_source(mu4_board, copy ? stereo_wave_next : NULL, &line_wave);
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_jacks(void)
{
    if (!bound)
        return -1;
    bool stereo_in, line_in;
    if (!machine_mu4_stereo(bound, &stereo_in) || !machine_mu4_line_in(bound, &line_in))
        return -1;
    return (machine_audio_accessory(bound) == DCT3_ACCESSORY_HEADSET ? 1 : 0) |
           (stereo_in ? 2 : 0) | (line_in ? 4 : 0);
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_pcm_rate(void) { return MU4_AUDIO_SAMPLE_HZ; }

EMSCRIPTEN_KEEPALIVE
const int16_t *dct3_web_mu4_pcm_ptr(void) { return &stereo[0][0]; }

EMSCRIPTEN_KEEPALIVE
unsigned dct3_web_mu4_pcm_read(void)
{
#ifdef __EMSCRIPTEN_PTHREADS__
    if (bound && dsp_domain_sync(bound))
        return 0;
#endif
    const unsigned available = frames;
    frames = 0;
    return available;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_install_images(const uint8_t *resident, size_t n, const uint8_t *factory, size_t m,
                               const uint8_t *u301, size_t u, const uint8_t *maskrom, size_t r)
{
    /* The browser verifies SHA-256 before crossing into WASM. Independently
     * check the stock SHA-1s here, including for direct module callers. */
    if (!resident || !factory || n != sizeof mu4_seed->resident || m != sizeof mu4_seed->factory)
        return 0;
    if ((u301 ? u != MU4_U301_BYTES : u != 0) ||
        (maskrom ? !u301 || r != MU4_MASKROM_BYTES : r != 0))
        return 0;
    char digest[41];
    if (u301) {
        dct3_sha1_hex(u301, u, digest);
        if (strcmp(digest, MU4_U301_SHA1))
            return 0;
    }
    if (maskrom) {
        dct3_sha1_hex(maskrom, r, digest);
        if (strcmp(digest, MU4_MASKROM_SHA1))
            return 0;
    }
    dct3_sha1_hex(resident, n, digest);
    if (strcmp(digest, "67be8568bcb3e46ed699eb9170607fa2032e942e"))
        return 0;
    dct3_sha1_hex(factory, m, digest);
    const int revision = !strcmp(digest, "ece1cd828dddb6e8e84c4e30c077934090b27de0") ? 61 :
                         !strcmp(digest, "117be1ebd587584ff785274069ab93ba3b711fc8") ? 60 : 0;
    if (!revision)
        return 0;
    if (!mu4_seed)
        mu4_seed = malloc(sizeof *mu4_seed);
    if (!mu4_seed)
        return 0;
    dct3_web_mu4_cancel();
    free(library.image);
    library = (Volume){0};
    volume_replaced = true;
    memcpy(mu4_seed->resident, resident, n);
    memcpy(mu4_seed->factory, factory, m);
    if (u301)
        memcpy(mu4_seed->u301, u301, u);
    if (maskrom)
        memcpy(mu4_seed->maskrom, maskrom, r);
    mu4_seed->u301_size = u;
    mu4_seed->maskrom_size = r;
    return revision;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_install(const uint8_t *resident, size_t n, const uint8_t *factory, size_t m)
{
    return dct3_web_mu4_install_images(resident, n, factory, m, NULL, 0, NULL, 0);
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_controller(void)
{
    return mu4_board_has_u301(mu4_board);
}

/* Inspect only a joined board. The returned buffer lasts until the
 * next call. Keep the same UART and McBSP counters as the native trace. */
EMSCRIPTEN_KEEPALIVE
const char *dct3_web_mu4_status(void)
{
    static char json[256];
    if (!bound || dsp_domain_sync(bound))
        return "null";
    Mu4U301Status s = {0};
    bool firmware = mu4_board_u301_status(mu4_board, &s);
    snprintf(json, sizeof json, "{\"firmware\":%d,\"jacks\":%d,\"input\":%d,\"tx\":%u,\"rx\":%u,"
             "\"toDSP\":%u,\"fromDSP\":%u,\"resets\":%u,\"overruns\":%u,"
             "\"lineFrames\":%" PRIu64 ",\"failed\":%d}",
             firmware, dct3_web_mu4_jacks(), (int)mu4_board_input(mu4_board),
             s.tx_bytes, s.rx_bytes, s.to_dsp, s.from_dsp, s.resets, s.overruns,
             line_wave.frames, mu4_board_next_service(mu4_board) == UINT64_MAX);
    return json;
}

/* Retain handset writes, including recordings, for the lifetime of this
 * module. Keep the existing image until the whole sparse copy succeeds. */
static bool keep_volume(void)
{
    if (volume_replaced || !mu4_board_nand_dirty(mu4_board))
        return true;
    const size_t bytes = mu4_board_nand_size(mu4_board);
    uint8_t *image = malloc(bytes);
    if (!image || !mu4_board_nand_save(mu4_board, image, bytes)) {
        free(image);
        return false;
    }
    free(library.image);
    library = (Volume){image, bytes};
    return true;
}

int web_bind_mu4(Dct3Machine *machine)
{
    /* A cold boot has discarded the previous backend. A warm reset has
     * joined it, so replace its binding before freeing the old board. */
    const bool attach = mu4_seed && machine->mad2.model && machine->mad2.model->mu4;
    if ((mu4_board || attach) && dsp_domain_sync(machine))
        return 0;
    if (!keep_volume())
        return 0;
    Mu4Board *next = NULL;
    if (attach) {
        const DspOps *ops = machine_active_dsp(machine);
        if (!ops || !ops->mu4_attach)
            return 0;
        const Mu4Firmware images = {
            .resident = mu4_seed->resident, .resident_size = sizeof mu4_seed->resident,
            .u301 = mu4_seed->u301_size ? mu4_seed->u301 : NULL,
            .u301_size = mu4_seed->u301_size,
            .maskrom = mu4_seed->maskrom_size ? mu4_seed->maskrom : NULL,
            .maskrom_size = mu4_seed->maskrom_size,
        };
        next = mu4_board_create_profile(machine->mad2.model->mu4, &images,
                                        library.image ? library.image : mu4_seed->factory,
                                        library.image ? library.bytes : sizeof mu4_seed->factory,
                                        GSM_MCU_HZ);
        if (!next || !ops->mu4_attach(machine_dsp_ctx(&machine->mad2, ops), next)) {
            mu4_board_destroy(next);
            return 0;
        }
    }
    /* Rebooting the same handset leaves its physical plugs in place. */
    const bool mono = mu4_board && mu4_board_mono_inserted(mu4_board);
    mu4_board_destroy(mu4_board);
    mu4_board = next;
    volume_replaced = false;
    bound = next ? machine : NULL;
    frames = 0;
    if (next) {
        mu4_board_set_audio_sink(next, headphone_sample, NULL);
        if (line_bytes)
            mu4_board_set_line_source(next, stereo_wave_next, &line_wave);
        if (headphones && !machine_set_mu4_stereo(machine, true))
            return 0;
        if (line_plug && !machine_set_mu4_line_in(machine, true))
            return 0;
        if (mono && !machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HEADSET))
            return 0;
        if (machine_audio_accessory(machine) == DCT3_ACCESSORY_HEADSET)
            mu4_board_set_mono(next, true);
    }
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_attached(void) { return mu4_board != NULL; }

#endif
