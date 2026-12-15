#include "web/cosim.h"
#ifdef DCT3_WEB_COSIM
#include "machine/dsp_domain.h"
#include "dsp/c54x/mu4/board.h"
#include "dsp/c54x/mu4/nand.h"
#include "gsm/radio/clocks.h"
#include "models/sha1.h"
#include <emscripten.h>
#include <stdlib.h>
#include <string.h>

/* The optional 5510 board runs the user's U101 image even with GSM in
 * HLE. Keep the immutable seed separate from imported music. */
typedef struct {
    uint8_t resident[21578], factory[953344];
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
    memset(&batch, 0, sizeof batch);
    return 1;
}

/* The headphone jack has its own sample clock, independent of the
 * handset sounder. JS drains both channels after stepping the machine. */
static Dct3Machine *bound;
static bool headphones;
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
int dct3_web_mu4_install(const uint8_t *resident, size_t n, const uint8_t *factory, size_t m)
{
    /* The browser verifies SHA-256 before crossing into WASM. Independently
     * check the stock SHA-1s here, including for direct module callers. */
    if (!resident || !factory || n != sizeof mu4_seed->resident || m != sizeof mu4_seed->factory)
        return 0;
    char digest[41];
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
    memcpy(mu4_seed->resident, resident, n);
    memcpy(mu4_seed->factory, factory, m);
    return revision;
}

int web_bind_mu4(Dct3Machine *machine)
{
    /* A cold boot has discarded the previous backend. A warm reset has
     * joined it, so replace its binding before freeing the old board. */
    Mu4Board *next = NULL;
    if (mu4_seed && machine->mad2.model == model_by_name("5510")) {
        const DspOps *ops = machine_active_dsp(machine);
        if (!ops || !ops->mu4_attach || dsp_domain_sync(machine))
            return 0;
        next = mu4_board_create(mu4_seed->resident, sizeof mu4_seed->resident,
                                library.image ? library.image : mu4_seed->factory,
                                library.image ? library.bytes : sizeof mu4_seed->factory,
                                GSM_MCU_HZ);
        if (!next || !ops->mu4_attach(machine_dsp_ctx(&machine->mad2, ops), next)) {
            mu4_board_destroy(next);
            return 0;
        }
    }
    mu4_board_destroy(mu4_board);
    mu4_board = next;
    bound = next ? machine : NULL;
    frames = 0;
    if (next) {
        mu4_board_set_audio_sink(next, headphone_sample, NULL);
        if (headphones && !machine_set_mu4_stereo(machine, true))
            return 0;
    }
    return 1;
}

EMSCRIPTEN_KEEPALIVE
int dct3_web_mu4_attached(void) { return mu4_board != NULL; }

#endif
