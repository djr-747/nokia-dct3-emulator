#define _POSIX_C_SOURCE 200809L
#include "harness/handset_dump.h"
#include "harness/staged_file.h"

#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

static uint8_t memory[65536 + 16];
static const MemMap map = {
    .flash_base = 16, .flash_size = 65536,
    .eeprom_base = 65000, .eeprom_size = 256,
};

static void check_file(const char *path, const uint8_t *bytes, size_t count)
{
    FILE *f = fopen(path, "rb");
    assert(f);
    for (size_t i = 0; i < count; ++i) assert(fgetc(f) == bytes[i]);
    assert(fgetc(f) == EOF && !ferror(f));
    assert(fclose(f) == 0);
}

/* The two old 256-byte buffers would have produced the same pathname. */
static void check_long_prefix(void)
{
    char parent[161], prefix[265], path[280];
    memset(parent, 'a', sizeof parent - 1);
    parent[sizeof parent - 1] = 0;
    assert(mkdir(parent, 0700) == 0);
    assert(snprintf(prefix, sizeof prefix, "%s/%0100d", parent, 1) == 261);
    assert(handset_dump(prefix, &map, memory, sizeof memory) == HANDSET_DUMP_FLASH_AND_NVRAM);
    snprintf(path, sizeof path, "%s.fls", prefix);
    check_file(path, memory + map.flash_base, map.flash_size);
    assert(unlink(path) == 0);
    snprintf(path, sizeof path, "%s-nvram.bin", prefix);
    check_file(path, memory + map.eeprom_base, map.eeprom_size);
    assert(unlink(path) == 0 && rmdir(parent) == 0);

    char huge[PATH_MAX + 1];
    memset(huge, 'b', PATH_MAX);
    huge[PATH_MAX] = 0;
    assert(handset_dump(huge, &map, memory, sizeof memory) == HANDSET_DUMP_FAILED);
    assert(errno == ENAMETOOLONG);
}

static void check_short_write(void)
{
    struct rlimit original;
    struct sigaction ignore = {.sa_handler = SIG_IGN}, previous;
    assert(getrlimit(RLIMIT_FSIZE, &original) == 0);
    struct rlimit small = original;
    small.rlim_cur = map.flash_size / 2;
    assert(sigemptyset(&ignore.sa_mask) == 0);
    assert(sigaction(SIGXFSZ, &ignore, &previous) == 0);
    assert(setrlimit(RLIMIT_FSIZE, &small) == 0);
    HandsetDumpResult result = handset_dump("phone", &map, memory, sizeof memory);
    /* The last stream still has buffered data at the file limit. Even
     * the fully written first stream must stay unpublished on failure. */
    StagedFile files[3] = {0};
    FILE *early = staged_file_begin(&files[0], "early");
    FILE *late = staged_file_begin(&files[2], "phone.fls");
    assert(early && late && fputs("ready", early) >= 0);
    assert(fwrite(memory, 1, small.rlim_cur, late) == small.rlim_cur);
    assert(fflush(late) == 0);
    assert(fputc(1, late) != EOF);
    assert(staged_file_finish_set(files, 3, true) == -1);
    assert(access("early", F_OK) == -1 && errno == ENOENT);
    assert(setrlimit(RLIMIT_FSIZE, &original) == 0);
    assert(sigaction(SIGXFSZ, &previous, NULL) == 0);
    assert(result == HANDSET_DUMP_FAILED);
}

int main(void)
{
    char dir[PATH_MAX];
    const char *tmp = getenv("TMPDIR");
    int n = snprintf(dir, sizeof dir, "%s/handset-dump-XXXXXX", tmp && *tmp ? tmp : "/tmp");
    assert(n > 0 && (size_t)n < sizeof dir && mkdtemp(dir));
    assert(chdir(dir) == 0);
    for (size_t i = 0; i < sizeof memory; ++i) memory[i] = (uint8_t)(i ^ (i >> 8));
    check_long_prefix();

    MemMap serial = map;
    serial.eeprom_base = serial.eeprom_size = 0;
    assert(handset_dump("phone", &serial, memory, sizeof memory) == HANDSET_DUMP_FLASH_ONLY);
    assert(access("phone-nvram.bin", F_OK) == -1 && errno == ENOENT);
    check_file("phone.fls", memory + map.flash_base, map.flash_size);

    memory[map.flash_base] ^= 1;
    MemMap bad = map;
    bad.eeprom_base = UINT32_MAX;
    assert(handset_dump("phone", &bad, memory, sizeof memory) == HANDSET_DUMP_FAILED);
    bad.eeprom_base = map.flash_base - 1;
    assert(handset_dump("phone", &bad, memory, sizeof memory) == HANDSET_DUMP_FAILED);
    bad.eeprom_base = 0;
    assert(handset_dump("phone", &bad, memory, sizeof memory) == HANDSET_DUMP_FAILED);
    assert(handset_dump("phone", &map, memory, sizeof memory - 1) == HANDSET_DUMP_FAILED);
    check_short_write();
    memory[map.flash_base] ^= 1;
    check_file("phone.fls", memory + map.flash_base, map.flash_size);

    /* A blocked second destination must not be followed or reported saved. */
    assert(symlink("phone.fls", "phone-nvram.bin") == 0);
    memory[map.flash_base] ^= 1;
    assert(handset_dump("phone", &map, memory, sizeof memory) == HANDSET_DUMP_NVRAM_FAILED);
    struct stat st;
    assert(lstat("phone-nvram.bin", &st) == 0 && S_ISLNK(st.st_mode));
    check_file("phone.fls", memory + map.flash_base, map.flash_size);
    assert(unlink("phone-nvram.bin") == 0 && unlink("phone.fls") == 0);
    assert(chdir("..") == 0 && rmdir(strrchr(dir, '/') + 1) == 0);
    puts("F9 flash and settings export PASS");
    return 0;
}
