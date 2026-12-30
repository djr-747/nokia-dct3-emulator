#include "mu4_native.h"
#include "boot_trace_config.h"
#include "models/sha1.h"
#include "models/5510/mu4.h"

#include "dsp/c54x/mu4/board.h"
#include "gsm/radio/clocks.h"
#include "host/stereo_wave.h"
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
    Mu4Firmware images;
    const Mu4Profile *profile;
    const char *save_path;
    StereoWave line;
    uint8_t *line_bytes;
    bool tracing;
    bool gui;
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

/* Search the revision directory, then the shared MU4 directory for
 * R060/R061. An explicit empty path selects the modeled counterpart.
 * A present but unrecognized image is an error, never a silent fallback. */
static bool optional_image(const char *dir, const char *path, const char *name,
                           const char *digest, size_t length, const uint8_t **image)
{
    char candidate[4096];
    if (path && !*path)
        return true;
    if (!path) {
        const char *end = dir + strlen(dir);
        while (end > dir && end[-1] == '/')
            --end;
        const char *base = end;
        while (base > dir && base[-1] != '/')
            --base;
        bool revision = end - base == 4 && (!memcmp(base, "R060", 4) || !memcmp(base, "R061", 4));
        for (unsigned parent = 0; parent <= (unsigned)revision; ++parent) {
            int n = snprintf(candidate, sizeof candidate, "%s/%s%s", dir, parent ? "../" : "", name);
            if (n < 0 || (size_t)n >= sizeof candidate)
                return false;
            struct stat st;
            if (!stat(candidate, &st)) {
                path = candidate;
                break;
            }
            if (errno != ENOENT)
                return false;
        }
        if (!path)
            return true;
    }
    size_t bytes = 0;
    uint8_t *data = load_bytes(path, length, &bytes);
    char hash[41];
    if (data && bytes == length) {
        dct3_sha1_hex(data, length, hash);
        if (!strcmp(hash, digest)) {
            *image = data;
            return true;
        }
    }
    fprintf(stderr, "[mu4] cannot read or verify %s (%zu bytes expected)\n", path, length);
    free(data);
    return false;
}

static Mu4Native *mu4_native_open(const BootTraceConfig *cfg, const Mu4Profile *profile)
{
    const char *firmware_dir = cfg->mu4_dir;
    const char *save_path = cfg->mu4_state;
    char boot[4096], factory[4096];
    const int boot_len = snprintf(boot, sizeof boot, "%s/ResidentBoot.bin", firmware_dir);
    const int factory_len = snprintf(factory, sizeof factory, "%s/FactoryNAND.pages.bin", firmware_dir);
    if (boot_len < 0 || (size_t)boot_len >= sizeof boot || factory_len < 0 || (size_t)factory_len >= sizeof factory)
        return NULL;
    Mu4Native *native = calloc(1, sizeof *native);
    if (!native)
        return NULL;
    native->lock = -1;
    native->profile = profile;
    if (cfg->mu4_line_wav && *cfg->mu4_line_wav) {
        size_t bytes = 0;
        native->line_bytes = load_bytes(cfg->mu4_line_wav, STEREO_WAVE_LIMIT, &bytes);
        if (!stereo_wave_open(&native->line, native->line_bytes, bytes, MU4_AUDIO_SAMPLE_HZ)) {
            fprintf(stderr, "[mu4] MU4_LINE_WAV requires a 44.1 kHz stereo 16-bit PCM WAV up to 32 MiB\n");
            goto failed;
        }
    }
    Mu4Firmware *images = &native->images;
    if (!optional_image(firmware_dir, cfg->mu4_msp430, "U301_MSP430.bin",
                        MU4_U301_SHA1, MU4_U301_BYTES, &images->u301))
        goto failed;
    if (images->u301) {
        images->u301_size = MU4_U301_BYTES;
        if (!optional_image(firmware_dir, cfg->mu4_maskrom, "maskrom.bin",
                            MU4_MASKROM_SHA1, MU4_MASKROM_BYTES, &images->maskrom))
            goto failed;
        if (images->maskrom)
            images->maskrom_size = MU4_MASKROM_BYTES;
    } else {
        if (cfg->mu4_maskrom && *cfg->mu4_maskrom) {
            fprintf(stderr, "[mu4] MU4_MASKROM requires the U301 program\n");
            goto failed;
        }
        images->resident = load_bytes(boot, 1024u * 1024u, &images->resident_size);
        if (!images->resident)
            goto failed;
    }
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
    uint8_t *nand = load_bytes(input, 70u * 1024u * 1024u, &nand_size);
    if (nand)
        native->board = mu4_board_create_profile(profile, images, nand, nand_size, GSM_MCU_HZ);
    free(nand);
    if (native->board) {
        fprintf(stderr, "[mu4] U301 %s, U101 %s\n", images->u301 ? "MSP430F135" : "HLE",
                images->maskrom ? "mask ROM" : images->u301 ? "serial loader" : "resident");
        return native;
    }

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

static bool bind_board(Mu4Native *native, Mu4Board *board, Dct3Machine *machine)
{
    const DspOps *dsp = machine_active_dsp(machine);
    if (!dsp || !dsp->mu4_attach ||
        !dsp->mu4_attach(machine_dsp_ctx(&machine->mad2, dsp), board))
        return false;
    if (native->line_bytes)
        mu4_board_set_line_source(board, stereo_wave_next, &native->line);
    mu4_board_set_serial_sink(board, native->tracing ? trace_serial : NULL, NULL);
    return true;
}

static bool attach_outputs(Mu4Native *native, Dct3Machine *machine)
{
    if (mu4_board_mono_inserted(native->board) &&
        !machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HEADSET))
        return false;
#ifdef DCT3_SDL
    if (native->gui)
        mu4_board_set_audio_sink(native->board, gui_mu4_headphone_sample, NULL);
#ifdef DCT3_MU4_WORKER
    const char *thread = getenv("MU4_THREAD");
    if (native->gui && (!thread || strcmp(thread, "0"))) {
        if (mu4_board_start_worker(native->board))
            fprintf(stderr, "[mu4] music DSP worker active\n");
        else
            fprintf(stderr, "[mu4] worker unavailable, running music DSP inline\n");
    }
#endif
#endif
    return true;
}

bool mu4_native_attach(Mu4Native **native, Dct3Machine *machine,
                       const BootTraceConfig *cfg, bool gui, bool trace)
{
    if (!cfg->mu4_dir || !*cfg->mu4_dir)
        return true;
    if (!machine->mad2.model || !machine->mad2.model->mu4 || dsp_domain_sync(machine) != 0)
        return false;
    if (!*native)
        *native = mu4_native_open(cfg, machine->mad2.model->mu4);
    if (!*native)
        return false;
    (*native)->tracing = trace;
    (*native)->gui = gui;
    if (!bind_board(*native, (*native)->board, machine))
        return false;
    return attach_outputs(*native, machine);
}

uint64_t mu4_native_replay_hold(const Mu4Native *native, uint64_t fallback)
{
    /* U301 scans the contacts and debounces them before sending FBUS
     * frames. A 31 ms tap can miss a scan. Allow 50 ms for scripted
     * taps when the controller program is running. */
    return native && mu4_board_has_u301(native->board) ? GSM_MCU_HZ / 20u : fallback;
}

bool mu4_native_reset(Mu4Native *native, Dct3Machine *machine)
{
    if (!native)
        return true;
    if (machine && dsp_domain_sync(machine) != 0)
        return false;
#ifdef DCT3_MU4_WORKER
    mu4_board_stop_worker(native->board);
#endif
    size_t size = mu4_board_nand_size(native->board);
    uint8_t *image = malloc(size);
    if (!image)
        return false;
    struct Mu4Board *board = NULL;
    if (persist(native) && mu4_board_nand_save(native->board, image, size))
        board = mu4_board_create_profile(native->profile, &native->images, image, size, GSM_MCU_HZ);
    free(image);
    if (!board)
        return false;
    mu4_board_set_stereo(board, mu4_board_stereo_inserted(native->board));
    mu4_board_set_mono(board, mu4_board_mono_inserted(native->board));
    mu4_board_set_jack(board, MU4_JACK_LINE, mu4_board_pins(native->board)->line_inserted);
    /* An in-place restart keeps the DSP backend. Move its controller
     * to the new board before dropping the previous clock domain. */
    if (machine && !bind_board(native, board, machine)) {
        mu4_board_destroy(board);
        return false;
    }
    mu4_board_destroy(native->board);
    native->board = board;
    return !machine || attach_outputs(native, machine);
}

bool mu4_native_close(Mu4Native *native)
{
    if (!native)
        return true;
#ifdef DCT3_MU4_WORKER
    mu4_board_stop_worker(native->board);
#endif
    if (native->tracing && native->line_bytes)
        fprintf(stderr, "[mu4-line] frames=%" PRIu64 "\n", native->line.frames);
    Mu4U301Status s;
    if (mu4_board_u301_status(native->board, &s) && (native->tracing || s.failed || s.overruns))
        fprintf(stderr, "[mu4-u301] instructions=%" PRIu64 " interrupts=%" PRIu64
                " resets=%u UART tx=%u rx=%u McBSP2 tx=%u rx=%u overruns=%u failed=%u\n",
                s.instructions, s.interrupts, s.resets, s.tx_bytes, s.rx_bytes,
                s.to_dsp, s.from_dsp, s.overruns, (unsigned)s.failed);
    const bool ok = persist(native);
    mu4_board_destroy(native->board);
    free(native->line_bytes);
    free((void *)native->images.resident);
    free((void *)native->images.u301);
    free((void *)native->images.maskrom);
    if (native->lock >= 0)
        close(native->lock);
    free(native);
    return ok;
}
