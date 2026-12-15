#include "boot_trace_config.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Phase-2 piece J seam: the boot_trace frontend performs no environment
 * lookup of its own -- every knob resolves through the BootTraceConfig
 * table, populated once at startup. This test fails if an inline lookup
 * path is reintroduced in tools/boot_trace.c, if a table row is dropped,
 * or if a row's offset wiring is wrong. */

#define BOOT_TRACE_C "tools/boot_trace.c"
#define BOOT_TRACE_CONFIG_C "tools/boot_trace_config.c"

/* Count occurrences of needle in the file at path (raw bytes; the seam
 * files carry no needle in comments or strings by construction). When
 * report is set, each match is printed for an actionable failure. */
static int count_occurrences(const char *path, const char *needle, int report)
{
    FILE *f = fopen(path, "rb");
    static char buf[1 << 20];
    size_t n, nl = strlen(needle), i;
    int count = 0;
    assert(f != NULL);
    n = fread(buf, 1, sizeof buf, f);
    assert(!ferror(f) && n < sizeof buf);
    fclose(f);
    for (i = 0; i + nl <= n; i++)
        if (!memcmp(buf + i, needle, nl)) {
            count++;
            if (report) {
                size_t s = i, e = i;
                while (s > 0 && buf[s - 1] != '\n')
                    s--;
                while (e < n && buf[e] != '\n')
                    e++;
                fprintf(stderr, "seam violation %s: %.*s\n", path,
                        (int)(e - s), buf + s);
            }
        }
    return count;
}

int main(void)
{
    const BootTraceConfigEntry *table = boot_trace_config_table();
    int i;

    /* The frontend TU performs zero environment lookups. */
    assert(count_occurrences(BOOT_TRACE_C, "getenv(\"", 1) == 0);
    assert(count_occurrences(BOOT_TRACE_C, "getenv (\"", 1) == 0);
    /* The config TU keeps exactly one read point (the filtered lookup). */
    assert(count_occurrences(BOOT_TRACE_CONFIG_C, "getenv(", 0) == 1);

    /* One row per knob; bump BOOT_TRACE_CONFIG_KNOB_COUNT with any new row. */
    assert(BOOT_TRACE_CONFIG_KNOB_COUNT == 216);

    /* Every known knob resolves through the table, set and unset. */
    for (i = 0; i < BOOT_TRACE_CONFIG_KNOB_COUNT; i++) {
        const BootTraceConfigEntry *e = &table[i];
        assert(e->name != NULL && e->name[0] != '\0');
        assert(e->type == BOOT_TRACE_CONFIG_STR ||
               e->type == BOOT_TRACE_CONFIG_DSP_ADMISSION);
        assert(e->offset < sizeof(BootTraceConfig));
        assert(e->dflt == NULL);
        assert(boot_trace_config_find(e->name) == e);
        assert(setenv(e->name, "J1", 1) == 0);
        boot_trace_config_populate();
        assert(boot_trace_config_field(e) != NULL);
        assert(strcmp(boot_trace_config_field(e), "J1") == 0);
        assert(getenv(e->name) == boot_trace_config_field(e));
        if (e->type == BOOT_TRACE_CONFIG_DSP_ADMISSION) {
            assert(boot_trace_config_tick_diagnostics_requested());
            assert(setenv(e->name, "", 1) == 0);
            boot_trace_config_populate();
            assert(boot_trace_config_tick_diagnostics_requested());
        }
        assert(unsetenv(e->name) == 0);
        boot_trace_config_populate();
        assert(boot_trace_config_field(e) == NULL);
    }
    assert(!boot_trace_config_tick_diagnostics_requested());
    /* Unknown names resolve to no row. */
    assert(boot_trace_config_find("NO_SUCH_J_KNOB") == NULL);
    assert(boot_trace_config_find(NULL) == NULL);
    assert(boot_trace_config_field(NULL) == NULL);
    {
        uint64_t value = 77u;
        assert(boot_trace_config_parse_u64_decimal("0", &value));
        assert(value == 0u);
        assert(boot_trace_config_parse_u64_decimal("119200000", &value));
        assert(value == UINT64_C(119200000));
        assert(boot_trace_config_parse_u64_decimal("18446744073709551615", &value));
        assert(value == UINT64_MAX);
        assert(!boot_trace_config_parse_u64_decimal(NULL, &value));
        assert(!boot_trace_config_parse_u64_decimal("", &value));
        assert(!boot_trace_config_parse_u64_decimal("+1", &value));
        assert(!boot_trace_config_parse_u64_decimal("-1", &value));
        assert(!boot_trace_config_parse_u64_decimal(" 1", &value));
        assert(!boot_trace_config_parse_u64_decimal("1 ", &value));
        assert(!boot_trace_config_parse_u64_decimal("1x", &value));
        assert(!boot_trace_config_parse_u64_decimal("18446744073709551616", &value));
        assert(!boot_trace_config_parse_u64_decimal("1", NULL));
    }
    {
        uint64_t after = 0u, until = 99u;
        assert(boot_trace_config_parse_rx_conjugation_window(
            "119200000", NULL, &after, &until));
        assert(after == UINT64_C(119200000) && until == 0u);
        assert(boot_trace_config_parse_rx_conjugation_window(
            "119200000", "120000000", &after, &until));
        assert(after == UINT64_C(119200000) && until == UINT64_C(120000000));
        assert(boot_trace_config_parse_rx_conjugation_window(
            "119200000", "0", &after, &until) && until == 0u);
        assert(!boot_trace_config_parse_rx_conjugation_window(
            NULL, "120000000", &after, &until));
        assert(!boot_trace_config_parse_rx_conjugation_window(
            "119200000", "119200000", &after, &until));
        assert(!boot_trace_config_parse_rx_conjugation_window(
            "119200000", "119199999", &after, &until));
        assert(!boot_trace_config_parse_rx_conjugation_window(
            "119200000", "bad", &after, &until));
    }
    {
        unsigned bytes = 99u;
        assert(boot_trace_config_parse_sendlog_bytes("0", &bytes) && bytes == 0u);
        assert(boot_trace_config_parse_sendlog_bytes("32", &bytes) && bytes == 32u);
        assert(!boot_trace_config_parse_sendlog_bytes("33", &bytes));
        assert(!boot_trace_config_parse_sendlog_bytes("032x", &bytes));
        assert(!boot_trace_config_parse_sendlog_bytes("-1", &bytes));
        assert(!boot_trace_config_parse_sendlog_bytes(" 1", &bytes));
        assert(!boot_trace_config_parse_sendlog_bytes(NULL, &bytes));
        assert(!boot_trace_config_parse_sendlog_bytes("1", NULL));
    }
    {
        BootTraceRfCellDbmChange changes[2];
        char long_cycle_tuple[64];
        assert(boot_trace_config_parse_rf_cell_dbm_at(
            "119347000:1:-50", changes, 2) == 1);
        assert(changes[0].cycle == 119347000u && changes[0].arfcn == 1u &&
               changes[0].dbm == -50);
        memset(long_cycle_tuple, '0', 40u);
        strcpy(long_cycle_tuple + 40u, "119347000:1:-50");
        assert(boot_trace_config_parse_rf_cell_dbm_at(
            long_cycle_tuple, changes, 2) == 1);
        assert(changes[0].cycle == 119347000u && changes[0].arfcn == 1u &&
               changes[0].dbm == -50);
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "119347000:1:-50:extra", changes, 2));
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "119347000:1024:-50", changes, 2));
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "119347000:1:-121", changes, 2));
        assert(boot_trace_config_parse_rf_cell_dbm_at(
            "220000000:1:-120,600000000:1:-60", changes, 2) == 2);
        assert(changes[0].cycle == 220000000u && changes[0].dbm == -120);
        assert(changes[1].cycle == 600000000u && changes[1].arfcn == 1u &&
               changes[1].dbm == -60);
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "600000000:1:-60,220000000:1:-120", changes, 2));
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "220000000:1:-120,220000000:1:-60", changes, 2));
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "220000000:1:-120,600000000:1:-60", changes, 1));
        assert(!boot_trace_config_parse_rf_cell_dbm_at(
            "220000000:1:-120,", changes, 2));
    }
    {
        uint64_t cycle;
        uint32_t phase;
        assert(boot_trace_config_parse_rf_bts_phase_at("350000000:201250", &cycle, &phase));
        assert(cycle == 350000000u && phase == 201250u);
        assert(boot_trace_config_parse_rf_bts_phase_at("0:0", &cycle, &phase));
        assert(cycle == 0u && phase == 0u);
        assert(!boot_trace_config_parse_rf_bts_phase_at("+1:5", &cycle, &phase));
        assert(!boot_trace_config_parse_rf_bts_phase_at("1:-5", &cycle, &phase));
        assert(!boot_trace_config_parse_rf_bts_phase_at("1:4294967296", &cycle, &phase));
        assert(!boot_trace_config_parse_rf_bts_phase_at("1:2:3", &cycle, &phase));
    }
    {
        BootTraceExecToggle toggles[BOOT_TRACE_EXEC_TOGGLE_MAX];
        size_t toggle_count = 99u;
        assert(boot_trace_config_parse_exec_toggles(
            "0:threaded,12000:inline,24000:threaded",
            toggles, BOOT_TRACE_EXEC_TOGGLE_MAX, &toggle_count));
        assert(toggle_count == 3u);
        assert(toggles[0].completed_step == 0u && toggles[0].threaded);
        assert(toggles[1].completed_step == 12000u && !toggles[1].threaded);
        assert(toggles[2].completed_step == 24000u && toggles[2].threaded);
        assert(!boot_trace_config_parse_exec_toggles(
            "12000:inline,12000:threaded",
            toggles, BOOT_TRACE_EXEC_TOGGLE_MAX, &toggle_count));
        assert(!boot_trace_config_parse_exec_toggles(
            "12000:parallel", toggles, BOOT_TRACE_EXEC_TOGGLE_MAX,
            &toggle_count));
        assert(!boot_trace_config_parse_exec_toggles(
            "12000:inline,", toggles, BOOT_TRACE_EXEC_TOGGLE_MAX,
            &toggle_count));
        assert(!boot_trace_config_parse_exec_toggles(
            "", toggles, BOOT_TRACE_EXEC_TOGGLE_MAX, &toggle_count));
        assert(!boot_trace_config_parse_exec_toggles(
            "0:inline,1:threaded", toggles, 1u, &toggle_count));
    }
    {
        uint32_t pcs[3] = {1u, 2u, 3u};
        assert(boot_trace_config_parse_sendlog_pcs("0x100", pcs));
        assert(pcs[0] == 0x100u && pcs[1] == 2u && pcs[2] == 3u);
        assert(boot_trace_config_parse_sendlog_pcs("0x200, 0, 768", pcs));
        assert(pcs[0] == 0x200u && pcs[1] == 0u && pcs[2] == 768u);
        assert(!boot_trace_config_parse_sendlog_pcs("1,2,3,4", pcs));
        assert(!boot_trace_config_parse_sendlog_pcs("1,", pcs));
        assert(!boot_trace_config_parse_sendlog_pcs("1,-2", pcs));
        assert(!boot_trace_config_parse_sendlog_pcs("0x100000000", pcs));
        assert(!boot_trace_config_parse_sendlog_pcs("1,2x", pcs));
        assert(pcs[0] == 0x200u && pcs[1] == 0u && pcs[2] == 768u);
    }
    /* Empty-string values pass through (presence-vs-empty is parsed at use). */
    assert(setenv(table[0].name, "", 1) == 0);
    boot_trace_config_populate();
    assert(boot_trace_config_field(&table[0]) != NULL);
    assert(boot_trace_config_field(&table[0])[0] == '\0');
    assert(unsetenv(table[0].name) == 0);

    printf("boot_trace_config: %d knobs resolve, frontend lookup-free PASS\n",
           BOOT_TRACE_CONFIG_KNOB_COUNT);
    return 0;
}
