// Factory chips have independent identities and physical address widths.
#include "services/factory_eeprom.h"

/* Bit-bang GENIO including the complete ninth clock. Set the control
 * pin separately from the SDA direction, as on the handsets. */
static uint8_t ee_outputs;
static void ee_line(int scl, int sda)
{
    unsigned bit = g_m.model->i2c_scl_bit ? g_m.model->i2c_scl_bit : 2;
    ext_eeprom_write(&g_m, 0x20, (uint8_t)(ee_outputs | (scl << bit) | sda));
}

static void ee_begin(void)
{
    ext_eeprom_write(&g_m, 0x24, 0xff);
    ee_line(0, 1); ee_line(1, 1); ee_line(1, 0);
    CHECK("START receives a new address", g_m.i2c.active && !g_m.i2c.bit);
}

static void ee_stop(void)
{
    ext_eeprom_write(&g_m, 0x24, 0xff);
    ee_line(0, 0); ee_line(1, 0); ee_line(1, 1);
    CHECK("STOP releases bus", !g_m.i2c.active);
}

static int ee_send(uint8_t byte)
{
    for (int i = 7; i >= 0; --i) {
        int bit = (byte >> i) & 1;
        ee_line(0, bit); ee_line(1, bit);
    }
    ee_line(0, 1);
    ext_eeprom_write(&g_m, 0x24, 0xfe);
    ee_line(1, 1);
    int ack = !serial_eeprom_sda(&g_m.i2c);
    ee_line(0, 1);
    ext_eeprom_write(&g_m, 0x24, 0xff);
    return ack;
}

static unsigned ee_read(int last)
{
    unsigned value = 0;
    ext_eeprom_write(&g_m, 0x24, 0xfe);
    for (int i = 0; i < 8; ++i) {
        ee_line(0, 1); ee_line(1, 1);
        value = (value << 1) | serial_eeprom_sda(&g_m.i2c);
    }
    ee_line(0, last);
    ext_eeprom_write(&g_m, 0x24, 0xff);
    ee_line(1, last); ee_line(0, last);
    return value;
}

static void ee_address(unsigned addr)
{
    int large = g_m.model->i2c_eeprom_size > 2048;
    ee_begin();
    CHECK("selected address ACK", ee_send(0xa0 | (large ? 0 : (addr >> 8) << 1)));
    if (large) CHECK("high word address ACK", ee_send(addr >> 8));
    CHECK("low word address ACK", ee_send(addr));
    CHECK_EQ("chip address", g_m.i2c.addr, addr);
}

static void ee_finish(void)
{
    uint64_t due = g_m.i2c.program.deadline;
    CHECK("STOP started programming", due > g_m.rtc_mono);
    if (!due) return;
    CHECK("serial write participates in idle deadline", mad2_next_event_cycle(&g_m, NULL) <= due);
    mad2_timers_tick(&g_m, NULL, (uint32_t)due);
    CHECK("chip idle at deadline", !g_m.i2c.program.deadline && !g_m.i2c.program.valid);
}

static void test_ext_eeprom_fsm(void)
{
    printf("[eeprom] serial population, page programming and polling\n");
    unsetenv("EE5110");
    for (size_t i = 0; i < (size_t)model_count(); ++i) {
        const ModelProfile *p = model_at(i);
        /* FlashState tracks settings as the tail of the CPU window.
         * A serial assembly must not also mark NOR writes as settings. */
        const MemMap *map = &p->mem;
        if (!p->i2c_eeprom_size) {
            CHECK("settings fill the NOR tail", map->eeprom_size &&
                  map->eeprom_size <= map->flash_size &&
                  map->eeprom_base == map->flash_base + (map->flash_size - map->eeprom_size));
            continue;
        }
        CHECK("serial chip owns the settings", !map->eeprom_base && !map->eeprom_size);
        mad2_init(&g_m, p);
        uint8_t *data = g_m.i2c_eeprom;
        unsigned len = p->i2c_eeprom_size;
        unsigned page = len == 2048 ? 16 : len < 16384 ? 32 : 64;
        memset(data, 0xea, len);
        mad2_timers_tick(&g_m, NULL, 0);
        ee_begin();
        CHECK("other slave does not respond", !ee_send(0x90));
        ee_stop();
        ee_begin();
        CHECK_EQ("block or chip select", ee_send(0xa2), len == 2048);
        ee_stop();

        ee_address(len - 1);
        CHECK("write byte ACK", ee_send(0xa5));
        CHECK("last address wraps to page start", g_m.i2c.addr == len - page);
        CHECK("wrapped byte ACK", ee_send(0x5a));
        CHECK("no commit during transfer", data[len - 1] == 0xea && !g_m.i2c_eeprom_writes);
        ee_begin();
        CHECK("repeated START drops write", !g_m.i2c.program.valid && ee_send(0xa1));
        CHECK_EQ("read still sees old array", ee_read(1), 0xea);
        ee_stop();
        CHECK("no busy time for abandoned write", !g_m.i2c.program.deadline);

        ee_address(len - 1);
        for (unsigned j = 0; j <= page; ++j) CHECK("page data ACK", ee_send(j));
        CHECK("valid staged page", serial_eeprom_valid(&g_m.i2c, &g_m.i2c.chip, g_m.rtc_mono));
        ee_stop();
        CHECK("page remains volatile while programming",
              data[len - 1] == 0xea && !g_m.i2c_eeprom_writes && serial_eeprom_valid(&g_m.i2c, &g_m.i2c.chip, g_m.rtc_mono));
        uint64_t deadline = g_m.i2c.program.deadline;
        CHECK_EQ("nominal tWR in reference cycles", deadline, 65000u);
        CHECK_EQ("EEPROM STOP advances the next wake", g_m.peripherals.next, deadline);
        ee_begin();
        CHECK("busy chip NACKs write poll", !ee_send(0xa0));
        ee_stop();
        mad2_timers_tick(&g_m, NULL, 64999);
        ee_begin();
        CHECK("busy chip NACKs read poll", !ee_send(0xa1));
        ee_stop();
        CHECK("polling does not restart write", g_m.i2c.program.deadline == deadline &&
              data[len - 1] == 0xea && !g_m.i2c_eeprom_writes);
        ee_finish();
        CHECK_EQ("last byte wins in wrapped page", data[len - 1], page);
        CHECK_EQ("first byte within page", data[len - page], 1);
        CHECK_EQ("untouched next page", data[0], 0xea);
        CHECK_EQ("only committed bytes counted", g_m.i2c_eeprom_writes, page);
        ee_address(len - 1);
        ee_begin();
        CHECK("read address ACK", ee_send(len == 2048 ? 0xaf : 0xa1));
        CHECK_EQ("read last byte", ee_read(0), page);
        CHECK_EQ("sequential read rolls across chip", ee_read(1), 0xea);
        ee_stop();
        CHECK_EQ("final NACK still advances counter", g_m.i2c.addr, 1);
        if (len > 2048) {
            ee_begin();
            CHECK("incomplete address", ee_send(0xa0) && ee_send(3));
            ee_stop();
            CHECK_EQ("partial word address keeps counter", g_m.i2c.addr, 1);
        }
        data[1] = 0x92;
        ee_begin();
        CHECK("current-address read ACK", ee_send(0xa1));
        CHECK_EQ("current-address read MSB first", ee_read(1), 0x92);
        ee_stop();
        ext_eeprom_advance(&g_m);
        CHECK_EQ("reads never start programming", g_m.i2c_eeprom_writes, page);
    }

    const char *const controlled[] = {"3210", "6150", "5190", "6110", "8810"};
    for (unsigned i = 0; i < sizeof controlled / sizeof *controlled; ++i) {
        mad2_init(&g_m, model_by_name(controlled[i]));
        uint8_t *data = g_m.i2c_eeprom;
        unsigned len = g_m.model->i2c_eeprom_size;
        unsigned cut = len == 8192 ? 0x1800 : 0;
        ee_outputs = i == 0 ? 0x10 : 8;
        data[cut] = 0x32;
        ee_address(cut);
        CHECK_EQ("WC refuses data, WP gates programming", ee_send(0x81), i >= 2);
        ee_stop();
        CHECK("protected page does not enter busy cycle", !g_m.i2c.program.deadline &&
              !g_m.i2c_eeprom_writes && data[cut] == 0x32);
        if (cut) {
            ee_address(cut - 1);
            CHECK("byte below protected quarter ACK", ee_send(0xc1));
            ee_stop(); ee_finish();
            CHECK_EQ("lower three quarters remain writable", data[cut - 1], 0xc1);
        }
        ee_outputs = 0;
        ee_address(cut);
        CHECK("protection released", ee_send(0x46));
        ee_stop(); ee_finish();
        CHECK_EQ("unprotected write", data[cut], 0x46);
        if (i < 2) {
            /* The ST part samples WC while addressing. Leave the pin
             * low during the data byte to distinguish it from WP. */
            ee_outputs = i == 0 ? 0x10 : 8;
            ee_address(cut);
            ee_outputs = 0;
            CHECK("WC retained from address", !ee_send(0x27));
            ee_stop();
            CHECK("inhibited transfer stays idle", !g_m.i2c.program.deadline);
        }
        if (i == 0) {
            /* R302 pulls WC low if IO4 is an input. A high GENIO latch
             * alone must not inhibit programming. */
            ext_eeprom_write(&g_m, 0x24, 0xef);
            ee_outputs = 0x10;
            ee_line(0, 1); ee_line(1, 1); ee_line(1, 0);
            ee_outputs = 0;
            CHECK("undriven WC falls low", ee_send(0xa0) && ee_send(0) &&
                  ee_send(0) && ee_send(0x93));
            ee_stop(); ee_finish();
            CHECK_EQ("WC pull-down permits write", data[0], 0x93);
        }
    }
}

static void test_nsb_records(const ModelProfile *p)
{
    CHECK("NSB has ten verbatim pairs", p->eeprom_lowrec &&
          p->eeprom_lowrec->simlock_pairs == 10 && p->eeprom_lowrec->verbatim_simlock);
    CHECK_EQ("NSB low-area checksum offset", p->nsb_cksum2_off, 0x11c);
    fixture();
    mad2_init(&g_m, p);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1;
    g_mem[p->mem.flash_base + p->mem.flash_size - 1] = 1;
    uint8_t *ee = g_m.i2c_eeprom;
    uint8_t saved[sizeof g_m.i2c_eeprom];
    if (!strcmp(p->name, "5190")) {
        CHECK_EQ("NSB-1 template length", p->i2c_eeprom_seed_size, 4096u);
        memset(saved, 0xff, sizeof saved);
        CHECK("unrecorded NSB-1 upper half is erased", !memcmp(ee + 4096, saved, 4096));
    }
    // Make stale template slots visible, even if a donor repeats the first pair.
    for (unsigned i = 0; i < 10; i++) memset(ee + 0x20 + i * 24, i, 24);
    memcpy(saved, ee, sizeof saved);
    ext_eeprom_preload(&g_m);
    for (unsigned i = 1; i < 10; i++)
        CHECK("every NSB factory slot including 0x3e is initialized",
              !memcmp(ee + 0x20, ee + 0x20 + i * 24, 24));
    CHECK("NSB gap preserved", !memcmp(ee + 0x110, saved + 0x110, 12));
    CHECK("NSB calibration preserved", !memcmp(ee + 0x120, saved + 0x120, 0xe0));
    unsigned sum = 0;
    for (unsigned i = 0; i < 0x11c; i++) sum += ee[i];
    CHECK_EQ("NSB sum over final records", (ee[0x11e] << 8) | ee[0x11f], sum & 0xffff);
    CHECK_EQ("NSB zero-extended sum", ee[0x11c] | ee[0x11d], 0);

#ifndef __EMSCRIPTEN__
    // A saved chip may have ten distinct service-written pairs.
    for (unsigned i = 0; i < 240; i++) ee[0x20 + i] = (uint8_t)(i + 1);
    ee[0xfff] = 0xc4;
    ee[0x1000] = 0x1b;
    ee[0x1fff] = 0x83;
    memcpy(saved, ee, sizeof saved);
    char path[PATH_MAX];
    const char *tmp = getenv("TMPDIR");
    int n = snprintf(path, sizeof path, "%s/dct3-nsb-XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (n <= 0 || (size_t)n >= sizeof path) { CHECK("NSB path fits", 0); return; }
    int fd = mkstemp(path);
    CHECK("create NSB export", fd >= 0);
    if (fd < 0) return;
    close(fd);
    ext_eeprom_save(&g_m, path);
    FILE *exported = fopen(path, "rb");
    CHECK("NSB export covers the whole chip", exported && !fseek(exported, 0, SEEK_END) &&
          ftell(exported) == 8192L);
    if (exported) fclose(exported);
    setenv("EE5110", path, 1);
    for (int raw = 0; raw < 2; raw++) {
        if (raw) setenv("EE5110_RAW", "1", 1);
        mad2_init(&g_m, p);
        g_m.mem = g_mem;
        g_m.mem_mask = TEST_RAM_SIZE - 1;
        ext_eeprom_preload(&g_m);
        CHECK("independent NSB slots survive reload", !memcmp(ee + 0x20, saved + 0x20, 240));
        CHECK("NSB upper bank and boundary survive reload", !memcmp(ee + 0xfff, saved + 0xfff, 4097));
        if (raw) CHECK("raw NSB bytes unchanged", !memcmp(ee, saved, p->i2c_eeprom_size));
        else {
            sum = 0;
            for (unsigned i = 0; i < 0x11c; i++) sum += ee[i];
            CHECK_EQ("NSB sum after load", (ee[0x11e] << 8) | ee[0x11f], sum & 0xffff);
        }
    }
    if (!strcmp(p->name, "5190")) {
        CHECK("trim legacy NSB-1 fixture", !truncate(path, 4096));
        mad2_init(&g_m, p);
        CHECK("legacy NSB-1 lower bank preserved", !memcmp(ee, saved, 4096));
        memset(saved + 4096, 0xff, 4096);
        CHECK("legacy NSB-1 upper bank erased", !memcmp(ee + 4096, saved + 4096, 4096));
    }
    unsetenv("EE5110");
    unsetenv("EE5110_RAW");
    unlink(path);
#endif
}

static void test_factory_chips(void)
{
    static const struct {
        const char *model;
        size_t length;
    } chips[] = {
        {"3210", 16384}, {"5110", 2048}, {"5110i", 4096}, {"5130", 2048},
        {"5190", 8192}, {"6110", 8192}, {"6130", 8192}, {"6150", 16384},
        {"6190", 8192}, {"8810", 32768}
    };
    unsetenv("EE5110");
    unsetenv("EE5110_RAW");
    for (size_t i = 0; i < sizeof chips / sizeof chips[0]; ++i) {
        const ModelProfile *p = model_by_name(chips[i].model);
        CHECK("chip profile exists", p && p->i2c_eeprom_default);
        if (!p || !p->i2c_eeprom_default) continue;
        CHECK_EQ("per-handset physical length", p->i2c_eeprom_size, chips[i].length);
        int legacy = !strcmp(p->name, "5110i") || !strcmp(p->name, "5190") || !strcmp(p->name, "6190");
        CHECK_EQ("legacy chip prefix", p->i2c_eeprom_legacy_size, legacy ? 2048u : 0u);
        if (!strcmp(p->name, "5190") || !strcmp(p->name, "6190")) test_nsb_records(p);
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
        ee_address(0x80c);
        CHECK("upper byte ACK", ee_send(test));
        ee_stop();
        ee_finish();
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
    uint8_t pending = ee[0x3fff] ^ 0x5a;
    ee_address(0x3fff);
    CHECK("last byte of exported array accepted", ee_send(pending));
    ee_stop();
    ext_eeprom_save(&g_m, path);
    FILE *file = fopen(path, "rb");
    uint8_t copy[16384];
    CHECK("export has exact chip size and contents",
          file && fread(copy, 1, sizeof copy, file) == sizeof copy && fgetc(file) == EOF &&
          !memcmp(ee, copy, sizeof copy));
    if (file) fclose(file);
    CHECK("export leaves page programming", ee[0x3fff] != pending && g_m.i2c.program.deadline);
    ee_finish();
    ext_eeprom_save(&g_m, path);
    file = fopen(path, "rb");
    CHECK("mature page in next export", file && fread(copy, 1, sizeof copy, file) == sizeof copy &&
          !memcmp(ee, copy, sizeof copy) && copy[0x3fff] == pending);
    if (file) fclose(file);
    unlink(path);
#endif
}
