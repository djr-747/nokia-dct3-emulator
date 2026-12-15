/* Standalone SIM command and snapshot benchmark. Run in a fresh process. */
#define _POSIX_C_SOURCE 200809L
#include "gsm_sim.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>

static uint64_t clock_ns(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        abort();
    return (uint64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

static void show_hex(const uint8_t *p, size_t n)
{
    while (n--)
        printf("%02X", *p++);
}

static SimCard card;
static uint8_t reply[SIM_RESPONSE_MAX];
static int exchange(const uint8_t *cmd, size_t n)
{
    int len = sim_transceive(&card, cmd, n, reply, sizeof reply);
    assert(len >= 2);
    return len;
}

static int do_command(const uint8_t *cmd, int n, int emit)
{
    int bytes = exchange(cmd, n);
    if (emit) {
        show_hex(cmd, n);
        putchar(' ');
        show_hex(reply, bytes);
        putchar('\n');
    }
    return bytes;
}

static void select_file(unsigned fid, int emit)
{
    uint8_t cmd[] = {0xA0,0xA4,0,0,2,fid >> 8,fid};
    int n = do_command(cmd, sizeof cmd, emit);
    if (reply[n-2] == 0x9F) {
        uint8_t get[] = {0xA0,0xC0,0,0,reply[n-1]};
        do_command(get, sizeof get, emit);
    } else if (!emit)
        abort();
}

static void vectors(void)
{
#define CMD(...) do { const uint8_t cmd_[] = {0xA0,__VA_ARGS__}; \
                      do_command(cmd_, sizeof cmd_, 1); } while (0)
    select_file(0x3F00, 1);
    select_file(0x2FE2, 1);
    CMD(0xB0,0,0,10);
    select_file(0x7F20, 1);
    CMD(0xF2,0,0,0x16);
    CMD(0x10,0,0,3,0xFF,0xFF,0xFF);
    select_file(0x6F07, 1);
    CMD(0xB0,0,0,9);
    select_file(0x6F39, 1);
    CMD(0xB2,0,4,3);
    select_file(0x6F7E, 1);
    CMD(0xB0,0,0,11);
    CMD(0xD6,0,7,2,0,1);
    CMD(0xB0,0,0,11);
    select_file(0x7F21, 1);
    select_file(0x6F7E, 1);
    CMD(0xB0,0,0,11);
    select_file(0x7F20, 1);
    CMD(0x88,0,0,16,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15);
    CMD(0xC0,0,0,12);
    select_file(0x7F10, 1);
    select_file(0x6F3A, 1);
    CMD(0xB2,1,4,30);
    uint8_t record[181] = {0xA0,0xDC,1,4,30};
    memset(record + 5, 0xFF, 30);
    memcpy(record + 5, "DCT3", 4);
    do_command(record, 35, 1);
    CMD(0xB2,1,4,30);
    select_file(0x6F3C, 1);
    record[4] = 176;
    for (int i = 0; i < 176; ++i)
        record[5+i] = (uint8_t)(i*37+1);
    do_command(record, sizeof record, 1);
    CMD(0xB2,1,4,176);
    CMD(0xB2,16,4,176);
    select_file(0x6FE0, 1);
#undef CMD
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--vectors")) {
        assert(sim_init(&card, SIM_PROFILE_DEFAULT));
        /* The reference was captured without the lab A5/1 provisioning
         * step. Use its original, explicitly synthetic test key. */
        uint8_t reference_key[16];
        memset(reference_key, 0xFF, 15);
        reference_key[15] = 7;
        sim_set_test_key(&card, reference_key);
        vectors();
        return 0;
    }
    const uint8_t read[] = {0xA0,0xB2,1,4,176};
    const unsigned cycles = 20000, copies = 300;
    uint64_t start = clock_ns();
    assert(sim_init(&card, SIM_PROFILE_DEFAULT));
    select_file(0x3F00, 0); /* Includes cold initialisation. */
    uint64_t init = clock_ns() - start;
    select_file(0x7F10, 0);
    start = clock_ns();
    unsigned check = 0;
    for (unsigned i = 0; i < cycles; ++i) {
        select_file(0x6F3C, 0);
        int n = exchange(read, sizeof read);
        if (n != 178 || reply[n-2] != 0x90 || reply[n-1] != 0)
            abort();
        check += reply[i % 176];
    }
    uint64_t apdu = clock_ns() - start;
    uint8_t image[SIM_IMAGE_MAX];
    size_t len = 0;
    start = clock_ns();
    for (unsigned i = 0; i < copies; ++i) {
        len = sim_snapshot_save(&card, image, sizeof image);
        if (!len)
            abort();
    }
    uint64_t save = clock_ns() - start;
    start = clock_ns();
    for (unsigned i = 0; i < copies; ++i) {
        if (!sim_snapshot_restore(&card, image, len))
            abort();
    }
    uint64_t restore = clock_ns() - start;
    if (exchange(read, sizeof read) != 178)
        abort();
    struct rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    printf("init_and_select_ns=%llu apdu_ns=%.2f apdu_s=%.0f save_ns=%.1f "
           "restore_ns=%.1f snapshot_bytes=%zu rss_kib=%ld check=%u\n",
           (unsigned long long)init, (double)apdu/(3*cycles), 3e9*cycles/apdu,
           (double)save/copies, (double)restore/copies, len, usage.ru_maxrss, check);
    return 0;
}
