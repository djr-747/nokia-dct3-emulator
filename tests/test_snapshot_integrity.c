/* Check rejected images against a running machine, then load the good image. */
#include <assert.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include "core/dct3_core.h"
#include "harness/snapshot.h"
#include "harness/staged_file.h"
#include "machine/machine.h"

static void flip_byte(const char *path, long offset, int origin)
{
    FILE *f = fopen(path, "r+b");
    assert(f && fseek(f, offset, origin) == 0);
    int b = fgetc(f);
    assert(b != EOF && fseek(f, offset, origin) == 0);
    assert(fputc(b ^ 0x80, f) != EOF);
    assert(fclose(f) == 0);
}

/* Version 20 has a 36-byte file header, then tag[8], version and length. */
static long dsp_payload_offset(const char *path)
{
    FILE *f = fopen(path, "rb");
    assert(f && fseek(f, 36L, SEEK_SET) == 0);
    for (;;) {
        uint8_t h[16];
        assert(fread(h, 1, sizeof h, f) == sizeof h);
        if (!memcmp(h, "DSP", 4)) break;
        uint32_t length = (uint32_t)h[12] | (uint32_t)h[13] << 8 |
                          (uint32_t)h[14] << 16 | (uint32_t)h[15] << 24;
        assert(fseek(f, length, SEEK_CUR) == 0);
    }
    long offset = ftell(f);
    assert(offset > 0 && fclose(f) == 0);
    return offset;
}

static int validate_peer(const void *data, uint32_t size, void *expected, const char *active_imsi)
{
    (void)active_imsi;
    return size == 1 && memcmp(data, expected, size) == 0 ? 0 : -1;
}

static void test_failed_overwrite(const char *path, DCT3Core *core,
                                  Dct3Machine *machine)
{
    /* Limit this test process only. Keep the limit above the test log
     * size but below the RAM section so an overwrite fails part way. */
    struct stat before, after;
    struct rlimit limit;
    struct sigaction ignore = {.sa_handler = SIG_IGN}, previous;
    assert(stat(path, &before) == 0 && before.st_size > DCT3_RAM_SIZE);
    assert(getrlimit(RLIMIT_FSIZE, &limit) == 0);
    struct rlimit small = limit;
    small.rlim_cur = DCT3_RAM_SIZE / 2;
    assert(sigemptyset(&ignore.sa_mask) == 0);
    assert(sigaction(SIGXFSZ, &ignore, &previous) == 0);
    assert(setrlimit(RLIMIT_FSIZE, &small) == 0);
    int result = machsnap_write(path, core, machine, 100);
    assert(setrlimit(RLIMIT_FSIZE, &limit) == 0);
    assert(sigaction(SIGXFSZ, &previous, NULL) == 0);
    assert(result == -1 && stat(path, &after) == 0);
    assert(before.st_ino == after.st_ino && before.st_size == after.st_size);
    /* The caller also checks the checksum, step count and RAM on reload. */
}

static void test_failed_rename(const char *path)
{
    char other[300], temporary[300];
    assert(snprintf(other, sizeof other, "%s.other", path) < (int)sizeof other);
    StagedFile file;
    FILE *stream = staged_file_begin(&file, other);
    assert(stream && fputs("new data", stream) >= 0);
    assert(strlen(file.temporary) < sizeof temporary);
    strcpy(temporary, file.temporary);
    assert(mkdir(other, 0700) == 0);
    assert(staged_file_finish(&file, true) == -1);
    assert(access(temporary, F_OK) == -1 && errno == ENOENT);
    assert(rmdir(other) == 0);
    assert(symlink(path, other) == 0);
    assert(!staged_file_begin(&file, other));
    struct stat st;
    assert(lstat(other, &st) == 0 && S_ISLNK(st.st_mode));
    assert(unlink(other) == 0);
}

static void test_rom6_staged_restore(void)
{
    const DspOps *ops = &mad2_dsp_rom6;
    void *ctx = NULL;
    assert(ops->init(&ctx) == 0);
    Rom6Dsp *live = ctx, *saved = malloc(sizeof *saved);
    assert(saved && ops->snapshot_save(ctx, saved, sizeof *saved) == 0);
    live->servingArfcn = 123;
    saved->servingArfcn = 42;
    DspSnapshotRestore restore = {0};
    assert(ops->snapshot_prepare(ctx, saved, sizeof *saved, NULL, &restore) == 0);
    assert(live->servingArfcn == 123);
    dsp_snapshot_discard(&restore);
    assert(live->servingArfcn == 123);
    saved->q.p_head = MDI_PENDING_N;
    assert(ops->snapshot_load(ctx, saved, sizeof *saved, NULL) == -1);
    saved->q.p_head = 0;
    saved->q.delayed_mask = 1;
    assert(ops->snapshot_load(ctx, saved, sizeof *saved, NULL) == -1);
    saved->q.delayed_mask = 0;
    saved->q.pending[0].post_opaque = live;
    assert(ops->snapshot_load(ctx, saved, sizeof *saved, NULL) == -1);
    assert(live->servingArfcn == 123);
    saved->q.pending[0].post_opaque = NULL;
    assert(ops->snapshot_load(ctx, saved, sizeof *saved, NULL) == 0);
    assert(live->servingArfcn == 42);
    ops->destroy(ctx);
    free(saved);
}

/* The caller saved an in-flight write and has since committed it. */
void test_snapshot_integrity(const char *path, DCT3Core *core, Dct3Machine *machine)
{
    const uint32_t addr = machine->mad2.model->mem.eeprom_base;
    const uint32_t generation = machine->mad2.flash.eeprom_generation;
    const uint8_t tail = core->ram[DCT3_RAM_SIZE - 1];
    test_rom6_staged_restore();
    test_failed_overwrite(path, core, machine);
    test_failed_rename(path);
    core->cpu.gprs[0] = 99;
    /* RAM is the final section without REPLAY or PEER. Leave lengths intact. */
    flip_byte(path, -1L, SEEK_END);
    assert(machsnap_load(path, core, machine) == -1);
    assert(core->cpu.gprs[0] == 99 && core->ram[DCT3_RAM_SIZE - 1] == tail);
    assert(core->ram[addr] == 0x12 && !machine->mad2.flash.busy);
    assert(machine->mad2.flash.eeprom_generation == generation);
    flip_byte(path, -1L, SEEK_END);

    /* The header stores the step count as a little-endian u64 at byte 20.
     * Its top bit would turn a successful load into a negative return. */
    assert(machsnap_write(path, core, machine, -1) == -1);
    flip_byte(path, 27L, SEEK_SET);
    assert(machsnap_load(path, core, machine) == -1);
    assert(core->cpu.gprs[0] == 99 && !machine->mad2.flash.busy);
    flip_byte(path, 27L, SEEK_SET);

    /* Keep every section length valid. Only the backend can reject this. */
    long dsp_offset = dsp_payload_offset(path);
    machine->cobba_rf.radio.speech_generation = 123;
    flip_byte(path, dsp_offset, SEEK_SET);
    assert(machsnap_load(path, core, machine) == -1);
    assert(core->cpu.gprs[0] == 99 && core->ram[addr] == 0x12);
    assert(!machine->mad2.flash.busy && machine->mad2.flash.eeprom_generation == generation);
    assert(machine->cobba_rf.radio.speech_generation == 123);
    flip_byte(path, dsp_offset, SEEK_SET);
    assert(machsnap_load(path, core, machine) == 42);
    assert(machine->cobba_rf.radio.speech_generation == 0);
    assert(core->ram[addr] == 0xff && machine->mad2.flash.busy);

    uint8_t saved = 0x42, output = 0x99;
    machine->cobba_rf.radio.tch_audio.bound = 1;
    machine->cobba_rf.radio.tch_audio.fish_frame_count = 1;
    assert(machsnap_write_with_peer(path, core, machine, 43, NULL,
                                    &saved, sizeof saved) == 0);
    MachSnapPeerRead peer = {
        .data = &output, .size = sizeof output, .validate = validate_peer,
        .context = &saved, .audio_frame_count = 2, .restored = true,
    };
    /* The payload validates, but the subsequent audio check must fail. */
    assert(machsnap_load_with_peer(path, core, machine, NULL, &peer) == -1);
    assert(!peer.restored && output == 0x99);
    peer.audio_frame_count = 1;
    assert(machsnap_load_with_peer(path, core, machine, NULL, &peer) == 43);
    assert(peer.restored && output == saved);
}
