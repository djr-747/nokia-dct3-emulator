// Factory chips have independent identities and physical address widths.
#include "services/factory_eeprom.h"

static void test_factory_chips(void)
{
    static const struct {
        const char *model;
        size_t length;
    } chips[] = {
        {"3210", 16384}, {"5110", 2048}, {"5110i", 4096}, {"5130", 2048},
        {"5190", 4096}, {"6110", 8192}, {"6130", 8192}, {"6150", 16384},
        {"6190", 8192}, {"8810", 32768}
    };
    unsetenv("EE5110");
    unsetenv("EE5110_RAW");
    for (size_t i = 0; i < sizeof chips / sizeof chips[0]; ++i) {
        const ModelProfile *p = model_by_name(chips[i].model);
        CHECK("chip profile exists", p && p->i2c_eeprom_default);
        if (!p || !p->i2c_eeprom_default) continue;
        CHECK_EQ("per-handset physical length", p->i2c_eeprom_size, chips[i].length);
        for (size_t j = 0; j < i; ++j) {
            const ModelProfile *prev = model_by_name(chips[j].model);
            CHECK("independent chip template", prev && p->i2c_eeprom_default != prev->i2c_eeprom_default);
        }
        mad2_init(&g_m, p);
        uint8_t *ee = g_m.i2c_eeprom;
        CHECK_EQ("clean template migration is a no-op",
                 factory_eeprom_upgrade_save(p->name, ee, p->i2c_eeprom_size, 1), 0);
        if (chips[i].length == 2048 || !p->i2c_two_byte_addr) continue;
        // Clock a real two-byte write above the former mask. Low address
        // 0x0c holds identity bytes and must not be an alias for 0x080c.
        uint8_t low = ee[12], test = (uint8_t)(low ^ 0x5a);
        ext_eeprom_write(&g_m, 0x24, 1);
        ext_eeprom_write(&g_m, 0x20, 5);
        ext_eeprom_write(&g_m, 0x20, 4);
        i2c_clock_byte(0xa0); i2c_ack_clock();
        i2c_clock_byte(8); i2c_ack_clock();
        i2c_clock_byte(12); i2c_ack_clock();
        i2c_clock_byte(test); i2c_ack_clock();
        CHECK_EQ("upper bank accepts write", ee[0x80c], test);
        CHECK_EQ("no wrap over identity", ee[12], low);
    }
    const ModelProfile *p = model_by_name("3210");
    mad2_init(&g_m, p);
    uint8_t *ee = g_m.i2c_eeprom;
    uint8_t zero[136] = {0};
    CHECK("empty welcome note", memcmp(ee + 0x7fc, zero, 37) == 0);
    CHECK("empty operator logo", memcmp(ee + 0xa6c, zero, sizeof zero) == 0);
    memcpy(ee + 0x7fc, "HELLO", 5);
    ee[0xa6c + 10] = 42;
    CHECK_EQ("customised image untouched",
             factory_eeprom_upgrade_save("3210", ee, p->i2c_eeprom_size, 1), 0);
    CHECK("custom note and logo preserved", !memcmp(ee + 0x7fc, "HELLO", 5) && ee[0xa6c + 10] == 42);
#ifndef __EMSCRIPTEN__
    char path[PATH_MAX];
    const char *tmp = getenv("TMPDIR");
    int n = snprintf(path, sizeof path, "%s/dct3-chip-XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (n <= 0 || (size_t)n >= sizeof path) { CHECK("capture path fits", 0); return; }
    int fd = mkstemp(path);
    CHECK("create export destination", fd >= 0);
    if (fd < 0) return;
    close(fd);
    ext_eeprom_save(&g_m, path);
    FILE *file = fopen(path, "rb");
    uint8_t copy[16384];
    CHECK("export has exact chip size and contents",
          file && fread(copy, 1, sizeof copy, file) == sizeof copy && fgetc(file) == EOF &&
          !memcmp(ee, copy, sizeof copy));
    if (file) fclose(file);
    unlink(path);
#endif
}
