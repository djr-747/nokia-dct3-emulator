/* Standalone POSIX command-line adapter. No emulator is linked. */
#include "sim_store.h"
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int help(void)
{
    fprintf(stderr, "sim_card new default|telstra|optus [--sms-records N] [--fdn] OUT.d3sim\n"
                    "sim_card info FILE\n"
                    "sim_card copy|migrate FILE OUT.d3sim\n"
                    "sim_card set-binary FILE DDDD/EEEE HEX OUT.d3sim\n"
                    "sim_card list\n");
    return 2;
}

static int set_binary(SimCard *card, const char *id, const char *hex)
{
    unsigned df, ef;
    int end = 0;
    if (strlen(id) != 9 || sscanf(id, "%4x/%4x%n", &df, &ef, &end) != 2 || end != 9)
        return 0;
    uint8_t data[SIM_STORAGE];
    size_t n = strlen(hex);
    if (n % 2 || n / 2 > sizeof data)
        return 0;
    for (size_t i = 0; i < n; i += 2) {
        unsigned v;
        if (!isxdigit((unsigned char)hex[i]) || !isxdigit((unsigned char)hex[i+1]) ||
            sscanf(hex + i, "%2x", &v) != 1)
            return 0;
        data[i/2] = (uint8_t)v;
    }
    return sim_set_binary(card, (uint16_t)df, (uint16_t)ef, data, n/2);
}

/* Service 3 in EF_SST advertises fixed dialling. Keep EF_ADN valid so
 * the fresh card starts unrestricted. The phone uses PIN2 to change it. */
static int offer_fdn(SimCard *card)
{
    const uint16_t dirs[] = {0x7F20, 0x7F21};  /* DF_GSM and DF_DCS1800 */
    for (unsigned i = 0; i < sizeof dirs / sizeof *dirs; ++i) {
        uint8_t table[SIM_STORAGE];
        size_t n;
        const uint8_t *src = sim_file_data(card, dirs[i], 0x6F38, &n);
        if (!src || !n || n > sizeof table)
            return 0;
        memcpy(table, src, n);
        table[0] |= 0x30;
        if (!sim_set_binary(card, dirs[i], 0x6F38, table, n))
            return 0;
    }
    return 1;
}

static int new_card(SimStore *store, SimCard *card, int argc, char **argv)
{
    unsigned records = 0;
    int fdn = 0;
    if (argc < 4 || !strncmp(argv[argc - 1], "--", 2))
        return 0;
    for (int i = 3; i < argc - 1; ++i) {
        if (!strcmp(argv[i], "--fdn") && !fdn) {
            fdn = 1;
        } else if (!strcmp(argv[i], "--sms-records") && !records && i + 1 < argc - 1) {
            char *end;
            unsigned long n = strtoul(argv[++i], &end, 10);
            if (*end || !n || n > SIM_SMS_RECORDS)
                return 0;
            records = (unsigned)n;
        } else {
            return 0;
        }
    }
    if (!sim_store_new(store, card, argv[2]))
        return 0;
    if (records && !sim_init_with_sms_records(card, (SimProfile)card->media.application, records))
        return 0;
    return !fdn || offer_fdn(card);
}

int main(int argc, char **argv)
{
    SimStore store;
    SimCard card;
    if (argc == 2 && !strcmp(argv[1], "list")) {
        SimFileList list;
        if (!sim_store_list(&list))
            goto error;
        for (unsigned i = 0; i < list.count; ++i)
            puts(list.name[i]);
        if (list.truncated)
            fprintf(stderr, "Some entries were too long or exceeded the listing limit.\n");
        return 0;
    }
    if (argc < 3)
        return help();
    if (!strcmp(argv[1], "new")) {
        if (!new_card(&store, &card, argc, argv))
            return help();
    } else {
        if (!sim_store_read(&store, &card, argv[2]))
            goto error;
        if (argc == 3 && !strcmp(argv[1], "info")) {
            const char *app[] = {"none", "Telstra", "Optus"};
            size_t sms = 0;
            sim_file_data(&card, 0x7F10, 0x6F3C, &sms);
            printf("format=%s files=%u data_bytes=%u toolkit=%s pin=%s retries=%u sms_records=%zu\n",
                   store.imported ? "legacy" : "d3sim-v1", card.media.count,
                   card.media.used, app[card.media.application],
                   card.media.codes[0].enabled ? "on" : "off", card.media.codes[0].tries, sms / 176);
            return 0;
        }
        if (argc == 6 && !strcmp(argv[1], "set-binary")) {
            if (!set_binary(&card, argv[3], argv[4])) {
                fprintf(stderr, "Expected DF/EF and exact contents of a transparent file.\n");
                return 2;
            }
        } else if (argc != 4 || (strcmp(argv[1], "copy") && strcmp(argv[1], "migrate")))
            return help();
    }
    if (!sim_store_write(&store, &card, argv[argc-1]))
        goto error;
    printf("Saved %s (%zu bytes)\n", store.path, sim_image_size(&card));
    sim_destroy(&card);
    return 0;
error:
    fprintf(stderr, "SIM card: %s\n", sim_store_error());
    return 1;
}
