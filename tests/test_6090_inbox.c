/* Inspect the actual portable card exports after delivery and Read. */
#include "gsm_sim.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t *inbox(const char *path, SimCard *card, size_t *size)
{
    uint8_t bytes[SIM_IMAGE_MAX + 1];
    FILE *file = fopen(path, "rb");
    assert(file);
    size_t n = fread(bytes, 1, sizeof bytes, file);
    assert(feof(file) && !ferror(file));
    fclose(file);
    assert(sim_load(card, bytes, n));
    const uint8_t *p = sim_file_data(card, 0x7f10, 0x6f3c, size);
    assert(p && *size >= 176 && *size % 176 == 0);
    return p;
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    SimCard before, after;
    size_t n, m;
    const uint8_t *unread = inbox(argv[1], &before, &n);
    const uint8_t *read = inbox(argv[2], &after, &m);
    assert(n == m && unread[0] == 3 && read[0] == 1);
    assert(!memcmp(unread + 1, read + 1, n - 1));
    puts("EF_SMS record 1 changed from unread to read. Message data and other records match.");
    return 0;
}
