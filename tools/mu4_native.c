#include "mu4_native.h"

#include "dsp/c54x/mu4/board.h"
#include "gsm/radio/clocks.h"
#include "machine/dsp_domain.h"
#include "machine/machine.h"
#ifdef DCT3_SDL
#include "gui.h"
#endif

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

struct Mu4Native {
    struct Mu4Board *board;
    uint8_t *resident;
    size_t resident_size;
    const char *save_path;
    int lock;
};

static uint8_t *load_bytes(const char *path, size_t maximum, size_t *size)
{
    FILE *file = fopen(path, "rb");
    if (!file)
        return NULL;
    struct stat info;
    uint8_t *bytes = NULL;
    if (fstat(fileno(file), &info) == 0 && S_ISREG(info.st_mode) &&
        info.st_size > 0 && (uintmax_t)info.st_size <= maximum) {
        *size = (size_t)info.st_size;
        bytes = malloc(*size);
        if (bytes && (fread(bytes, 1, *size, file) != *size || fgetc(file) != EOF || ferror(file))) {
            free(bytes);
            bytes = NULL;
        }
    }
    fclose(file);
    return bytes;
}

static bool persist(Mu4Native *native)
{
    if (!native->save_path || !mu4_board_nand_dirty(native->board))
        return true;
    size_t size = mu4_board_nand_size(native->board);
    uint8_t *image = malloc(size);
    if (!image)
        return false;
    char staging[4096];
    int length = snprintf(staging, sizeof staging, "%s.XXXXXX", native->save_path);
    bool ok = length > 0 && (size_t)length < sizeof staging &&
              mu4_board_nand_save(native->board, image, size);
    if (ok) {
        const int fd = mkstemp(staging);
        FILE *file = fd >= 0 ? fdopen(fd, "wb") : NULL;
        if (file) {
            ok = fwrite(image, 1, size, file) == size && fflush(file) == 0 && fsync(fd) == 0;
            if (fclose(file) != 0)
                ok = false;
        } else {
            if (fd >= 0)
                close(fd);
            ok = false;
        }
        if (ok)
            ok = rename(staging, native->save_path) == 0;
        if (!ok && fd >= 0)
            unlink(staging);
    }
    free(image);
    return ok;
}

static Mu4Native *mu4_native_open(const char *firmware_dir, const char *save_path)
{
    char boot[4096], factory[4096];
    const int boot_len = snprintf(boot, sizeof boot, "%s/ResidentBoot.bin", firmware_dir);
    const int factory_len = snprintf(factory, sizeof factory, "%s/FactoryNAND.pages.bin", firmware_dir);
    if (boot_len < 0 || (size_t)boot_len >= sizeof boot || factory_len < 0 || (size_t)factory_len >= sizeof factory)
        return NULL;
    Mu4Native *native = calloc(1, sizeof *native);
    if (!native)
        return NULL;
    native->lock = -1;
    native->save_path = save_path && *save_path ? save_path : NULL;
    const char *input = factory;
    if (native->save_path) {
        char lock_path[4096];
        const int len = snprintf(lock_path, sizeof lock_path, "%s.lock", native->save_path);
        if (len < 0 || (size_t)len >= sizeof lock_path)
            goto failed;
        native->lock = open(lock_path, O_CREAT | O_RDWR | O_CLOEXEC, 0600);
        if (native->lock < 0 || flock(native->lock, LOCK_EX | LOCK_NB) != 0)
            goto failed;
        struct stat seed, save;
        if (stat(factory, &seed) != 0)
            goto failed;
        if (stat(native->save_path, &save) == 0) {
            if (save.st_dev == seed.st_dev && save.st_ino == seed.st_ino)
                goto failed;
            input = native->save_path;
        } else if (errno != ENOENT) {
            goto failed;
        }
    }
    size_t nand_size;
    native->resident = load_bytes(boot, 1024u * 1024u, &native->resident_size);
    uint8_t *nand = load_bytes(input, 70u * 1024u * 1024u, &nand_size);
    if (native->resident && nand)
        native->board = mu4_board_create(native->resident, native->resident_size, nand, nand_size, GSM_MCU_HZ);
    free(nand);
    if (native->board)
        return native;

failed:
    mu4_native_close(native);
    return NULL;
}

static void trace_serial(void *opaque, bool from_dsp, uint64_t rtc, uint64_t cycles,
                         uint16_t clkmd, const uint16_t *words, unsigned count)
{
    (void)opaque;
    char frame[MU4_MCBSP_FRAME_WORDS * 5 + 1];
    if (!count || count > MU4_MCBSP_FRAME_WORDS)
        return;
    for (unsigned i = 0; i < count; ++i)
        snprintf(frame + 5 * i, 6, " %04X", (unsigned)words[i]);
    fprintf(stderr, "[mu4-mcbsp2] rtc=%" PRIu64 " cycles=%" PRIu64
            " clkmd=%04X %s%s\n", rtc, cycles, (unsigned)clkmd,
            from_dsp ? "U101->U301" : "U301->U101", frame);
}

bool mu4_native_attach(Mu4Native **native, Dct3Machine *machine,
                       const char *firmware_dir, const char *save_path, bool gui, bool trace)
{
    if (!firmware_dir || !*firmware_dir)
        return true;
    const DspOps *dsp = machine_active_dsp(machine);
    if (machine->mad2.model != model_by_name("5510") || !dsp || !dsp->mu4_attach ||
        dsp_domain_sync(machine) != 0)
        return false;
    if (!*native)
        *native = mu4_native_open(firmware_dir, save_path);
    if (!*native || !dsp->mu4_attach(machine_dsp_ctx(&machine->mad2, dsp), (*native)->board))
        return false;
    mu4_board_set_serial_sink((*native)->board, trace ? trace_serial : NULL, NULL);
    if (mu4_board_mono_inserted((*native)->board) &&
        !machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HEADSET))
        return false;
#ifdef DCT3_SDL
    if (gui)
        mu4_board_set_audio_sink((*native)->board, gui_mu4_headphone_sample, NULL);
#ifdef DCT3_MU4_WORKER
    const char *thread = getenv("MU4_THREAD");
    if (gui && (!thread || strcmp(thread, "0"))) {
        if (mu4_board_start_worker((*native)->board))
            fprintf(stderr, "[mu4] music DSP worker active\n");
        else
            fprintf(stderr, "[mu4] worker unavailable, running music DSP inline\n");
    }
#endif
#else
    (void)gui;
#endif
    return true;
}

bool mu4_native_reset(Mu4Native *native)
{
    if (!native)
        return true;
#ifdef DCT3_MU4_WORKER
    mu4_board_stop_worker(native->board);
#endif
    size_t size = mu4_board_nand_size(native->board);
    uint8_t *image = malloc(size);
    if (!image)
        return false;
    struct Mu4Board *board = NULL;
    if (persist(native) && mu4_board_nand_save(native->board, image, size))
        board = mu4_board_create(native->resident, native->resident_size, image, size, GSM_MCU_HZ);
    free(image);
    if (!board)
        return false;
    mu4_board_set_stereo(board, mu4_board_stereo_inserted(native->board));
    mu4_board_set_mono(board, mu4_board_mono_inserted(native->board));
    mu4_board_destroy(native->board);
    native->board = board;
    return true;
}

bool mu4_native_close(Mu4Native *native)
{
    if (!native)
        return true;
#ifdef DCT3_MU4_WORKER
    mu4_board_stop_worker(native->board);
#endif
    const bool ok = persist(native);
    mu4_board_destroy(native->board);
    free(native->resident);
    if (native->lock >= 0)
        close(native->lock);
    free(native);
    return ok;
}
