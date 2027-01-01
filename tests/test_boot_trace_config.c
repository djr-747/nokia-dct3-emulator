#include "boot_trace_config.h"

#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The headless and SDL runners share a single filtered read at startup. */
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

/* Independent of the implementation so a new row is private by default. */
static bool release_option(const char *name)
{
    static const char *const allowed[] = {
        "GUI", "GUIPWROFF", "GUIQUITAT", "AUDIO_ACCESSORY", "BOARD", "POWER_ON_AFTER_MS",
        "MU4_DIR", "MU4_STATE", "MU4_MSP430", "MU4_MASKROM", "MU4_LINE_WAV",
        "BTS_SECOND_ARFCN", "BTS_SECOND_PLMN", "GSM_BTS_CIPHER", "GSM_BTS_TIME",
        "DSP54_COBBA_REG5", "DSP54_COBBA_REG6", "DSP54_COSIM",
        "ROM6_IDENTITY", "ROM6_KEY_HI", "ROM6_KEY_LO", "ROM6_MANIFEST"
    };
    for (size_t i = 0; i < sizeof allowed / sizeof allowed[0]; ++i)
        if (!strcmp(name, allowed[i]))
            return true;
    return false;
}

static void test_dsp_admission(void)
{
    const char *names[] = { "DSP54_PCWHEN", "DSP54_PCTRACE" };
    const char *values[] = { "", "0", "1" };

    assert(unsetenv(names[0]) == 0);
    assert(unsetenv(names[1]) == 0);
    boot_trace_config_populate();
    assert(!boot_trace_config_tick_diagnostics_requested());
    for (size_t i = 0; i < sizeof names / sizeof names[0]; ++i) {
        assert(!boot_trace_config_find(names[i]));
        for (size_t j = 0; j < sizeof values / sizeof values[0]; ++j) {
            assert(setenv(names[i], values[j], 1) == 0);
            boot_trace_config_populate();
            assert(boot_trace_config_tick_diagnostics_requested());
            assert(unsetenv(names[i]) == 0);
            assert(boot_trace_config_tick_diagnostics_requested());
            boot_trace_config_populate();
            assert(!boot_trace_config_tick_diagnostics_requested());
        }
    }
    assert(!boot_trace_config_find("SIMLOG"));
}

static void test_input_deadlines(void)
{
    BootTraceConfig cfg = {0};
    BootTraceInputs keys = boot_trace_config_inputs(&cfg, false);
    assert(keys.hold == 400000 && keys.row == 1 && keys.col == 2);
    assert(keys.power_release == UINT64_MAX && keys.slide_open == UINT64_MAX);
    assert(keys.slide_close == UINT64_MAX && keys.key_down == UINT64_MAX);
    assert(keys.key_up == UINT64_MAX);
    assert(boot_trace_config_inputs(&cfg, true).hold == 1500000);

    cfg.keyrelease = "-1";
    cfg.slideopen = "0";
    cfg.slideclose = "0x100";
    cfg.keypress = "0";
    cfg.keypressdur = "0";
    cfg.keypressrc = "15,8";
    keys = boot_trace_config_inputs(&cfg, true);
    assert(keys.power_release == UINT64_MAX && keys.slide_open == 0);
    assert(keys.slide_close == 256 && keys.key_down == 0 && keys.key_up == 0);
    assert(!keys.hold && keys.row == 7 && keys.col == 0);

    cfg.keypress = "3000";
    cfg.keypressdur = "18446744073709551615";
    cfg.keypressrc = "4,bad";
    keys = boot_trace_config_inputs(&cfg, false);
    assert(keys.key_down == 3000 && keys.key_up == UINT64_MAX);
    assert(keys.row == 4 && keys.col == 2);
    cfg.keypressdur = "400";
    cfg.keypressrc = "bad";
    keys = boot_trace_config_inputs(&cfg, false);
    assert(keys.key_up == 3400 && keys.row == 1 && keys.col == 2);
}

static void test_key_sequence(void)
{
    BootTraceKeyEvent events[BOOT_TRACE_KEYSEQ_MAX];
    assert(!boot_trace_config_parse_keyseq(NULL, events));
    assert(!boot_trace_config_parse_keyseq("", events));
    assert(!boot_trace_config_parse_keyseq("1,2@3", NULL));

    /* Coincident and out-of-order keys keep their input order. */
    assert(boot_trace_config_parse_keyseq(
        "7,0@70;roll-up@70;0,7@10:0;roll-down@1;1,2@70:400", events) == 5);
    assert(events[0].action == BOOT_KEY_PRESS && events[0].row == 7 &&
           !events[0].col && events[0].cycle == 70 && events[0].release_cycle == 300070);
    assert(events[1].action == BOOT_ROLL_UP && events[1].cycle == 70);
    assert(events[2].cycle == 10 && events[2].release_cycle == 10 &&
           !events[2].row && events[2].col == 7);
    assert(events[3].action == BOOT_ROLL_DOWN && events[3].cycle == 1);
    assert(events[4].action == BOOT_KEY_PRESS && events[4].release_cycle == 470);

    assert(boot_trace_config_parse_keyseq(
        "pwr@0;pwr@9:;pwr@42:33583385;0,0@60;pwr@100;pwr@1:-2", events) == 3);
    assert(events[0].power && events[0].cycle == 42 && events[0].release_cycle == 33583427);
    assert(!events[1].power && events[1].cycle == 60);
    assert(events[2].power && events[2].release_cycle == 300100);

#ifdef DCT3_NME3
    assert(boot_trace_config_parse_keyseq(
        "ignition-on@1;lift@2;replace@3;ignition-off@4;replace@0;lift@6:3", events) == 4);
    assert(events[0].action == BOOT_IGNITION_ON && events[0].cycle == 1);
    assert(events[1].action == BOOT_CRADLE_LIFT && events[1].cycle == 2);
    assert(events[2].action == BOOT_CRADLE_REPLACE && events[2].cycle == 3);
    assert(events[3].action == BOOT_IGNITION_OFF && events[3].cycle == 4);
    assert(boot_trace_config_parse_keyseq(
        "dimmer-0@1;dimmer-101@2;dimmer-50@3;dimmer-100@4;dimmer-@5;dimmer-2@6:3", events) == 3);
    assert(events[0].action == BOOT_DIMMER && !events[0].duty);
    assert(events[1].action == BOOT_DIMMER && events[1].duty == 50 && events[1].cycle == 3);
    assert(events[2].action == BOOT_DIMMER && events[2].duty == 100 && events[2].cycle == 4);
#endif

    /* Invalid entries cannot consume a slot or truncate the next entry. */
    assert(boot_trace_config_parse_keyseq(
        ";;-1,2@1;8,2@1;1,8@1;1,0@0;0,0@3:-1;roll-up@0;0,1@5:;"
        "roll-down@-1;2,3@1:2bad;roll-up@3x;1,5@3000:9223372036854775807;"
        "2,1@18446744073709551615:1;roll-up@18446744073709551616;"
        "3,2@18446744073709551614:1;", events) == 2);
    assert(events[0].release_cycle == UINT64_C(9223372036854778807));
    assert(events[1].cycle == UINT64_MAX - 1 && events[1].release_cycle == UINT64_MAX);

    char many[1024] = "";
    for (unsigned i = 0; i < 70; ++i)
        strcat(many, "1,2@3:4;");
    assert(boot_trace_config_parse_keyseq(many, events) == 64);
    assert(events[63].release_cycle == 7);
}

static void test_mbus_frames(void)
{
    BootTraceMbusScript script;
    BootTraceConfig cfg = {0};
    assert(!boot_trace_config_mbus(&cfg, &script) && !script.count);
    cfg.mbusframe = ";, ;";
    assert(!boot_trace_config_mbus(&cfg, &script) && !script.count);
    cfg.mbusframe = "00fF, 0a; ;01;\tAb, CD;";
    cfg.mbusat = " -1, 4000 ";
    cfg.mbuslog = "0";
    cfg.mbusgap = "145";
    assert(!boot_trace_config_mbus(&cfg, &script));
    assert(script.count == 3 && script.log && script.gap == 145);
    assert(script.frames[0].step == -1 && script.frames[0].length == 3);
    assert(!memcmp(script.frames[0].bytes, "\x00\xff\x0a", 3));
    assert(script.frames[1].step == 4000 && script.frames[1].bytes[0] == 1);
    assert(script.frames[2].step == 4000 && script.frames[2].length == 2);
    assert(!memcmp(script.frames[2].bytes, "\xab\xcd", 2));
    cfg = (BootTraceConfig){ .mbusframe = "11;22;33;44;55;66;77;88" };
    assert(!boot_trace_config_mbus(&cfg, &script));
    assert(script.count == 8 && !script.log && !script.gap);
    assert(!script.frames[7].step && script.frames[7].bytes[0] == 0x88);

    char hex[515];
    memset(hex, 'a', sizeof(hex));
    hex[512] = hex[514] = 0;
    cfg.mbusframe = hex;
    assert(!boot_trace_config_mbus(&cfg, &script));
    assert(script.count == 1 && script.frames[0].length == 256);
    assert(script.frames[0].bytes[255] == 0xaa);
    hex[512] = 'A';
    const char *bad[] = { hex, "a", "zz", "01;02x", "1,2", "0x", "11;22;33;44;55;66;77;88;99" };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        cfg.mbusframe = bad[i];
        assert(!strcmp(boot_trace_config_mbus(&cfg, &script), "MBUSFRAME"));
        assert(!script.count);
    }
    cfg.mbusframe = "01;02";
    cfg.mbusat = "12,3x";
    assert(!strcmp(boot_trace_config_mbus(&cfg, &script), "MBUSAT") && !script.count);
    cfg.mbusat = "1,2,3";
    assert(!strcmp(boot_trace_config_mbus(&cfg, &script), "MBUSAT") && !script.count);
    cfg.mbusat = "0";
    cfg.mbusgap = "18446744073709551616";
    assert(!strcmp(boot_trace_config_mbus(&cfg, &script), "MBUSGAP") && !script.count);
    cfg.mbusgap = "0";
    assert(!boot_trace_config_mbus(&cfg, &script) && script.count == 2 && !script.gap);
}

static void test_sendlog_settings(void)
{
    BootTraceConfig cfg = {0};
    BootTraceSendLog initial = boot_trace_config_sendlog(&cfg, 0);
    assert(!initial.enabled && !initial.after && initial.remaining == 4000 && !initial.bytes);
    assert(initial.pc[0] == 0x29921c && initial.pc[1] == 0x2997b0 && initial.pc[2] == 0x299134);
    cfg.sendlog = "0";
    cfg.sendlog_pc = "0x104";
    cfg.sendlog_after = "50";
    cfg.sendlog_bytes = "32";
    cfg.sendlog_max = "1";
    BootTraceSendLog log = boot_trace_config_sendlog(&cfg, 0);
    assert(log.enabled && log.after == 50 && log.remaining == 1 && log.bytes == 32);
    assert(log.pc[0] == 0x104 && log.pc[1] == initial.pc[1] && log.pc[2] == initial.pc[2]);
    assert(!log.invalid_pc && !log.invalid_bytes);
    cfg.sendlog_pc = "0x104,x";
    cfg.sendlog_bytes = "33";
    cfg.sendlog_max = "0";
    log = boot_trace_config_sendlog(&cfg, 0x800);
    assert(log.enabled && !log.remaining && !log.bytes && log.invalid_bytes && log.invalid_pc);
    assert(log.pc[0] == 0x800 && !log.pc[1] && !log.pc[2]);
    cfg.sendlog_pc = "0,0x204";
    cfg.sendlog_bytes = "0";
    log = boot_trace_config_sendlog(&cfg, 0x800);
    assert(!log.pc[0] && log.pc[1] == 0x204 && !log.pc[2]);
    assert(!log.invalid_bytes && !log.invalid_pc);
}

static void test_fidelity_step(void)
{
    uint64_t step = 42;
    const char *bad[] = { NULL, "", ":label", "-1", "0x:", "3x:label", "bad:label",
                          "1.5", "18446744073709551616" };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        assert(!boot_trace_config_parse_fidelity(bad[i], &step));
        assert(step == 42);
    }
    assert(!boot_trace_config_parse_fidelity("1", NULL));
    assert(boot_trace_config_parse_fidelity("0", &step) && !step);
    assert(boot_trace_config_parse_fidelity("5000", &step) && step == 5000);
    assert(boot_trace_config_parse_fidelity("0x1388:unused", &step) && step == 5000);
    assert(boot_trace_config_parse_fidelity("18446744073709551615:", &step) && step == UINT64_MAX);
}

static void test_watches(void)
{
    BootTraceConfig cfg = {0};
    BootTraceWatch watch = boot_trace_config_watch(&cfg);
    BootTraceRamWatch ram = boot_trace_config_ram_watch(&cfg);
    assert(!watch.pc && !watch.filter_r0 && !watch.buffer && watch.bytes == 16);
    assert(watch.limit == 12 && watch.tail == 0);
    assert(!ram.address && ram.length == 1 && !ram.after && ram.limit == 60);

    cfg.watch = "0x204";
    cfg.watchval = "-2";
    cfg.watchmax = "0";
    cfg.watchtail = "3";
    cfg.watchbuf = "0";
    cfg.watchbuflen = "0x41";
    watch = boot_trace_config_watch(&cfg);
    assert(watch.pc == 0x204 && watch.filter_r0 && watch.r0 == UINT32_MAX - 1);
    assert(watch.limit == 0 && watch.tail == 3 && watch.buffer && watch.bytes == 64);
    cfg.watchval = "0";
    cfg.watchbuflen = "0";
    watch = boot_trace_config_watch(&cfg);
    assert(watch.filter_r0 && watch.r0 == 0 && watch.buffer && watch.bytes == 0);

    cfg.ramwatch = "0xffff";
    cfg.ramwatchfrom = "200";
    cfg.ramwatchlen = "257";
    cfg.ramwatchcap = "0";
    ram = boot_trace_config_ram_watch(&cfg);
    assert(ram.address == 0xffff && ram.length == 256 && ram.after == 200 && !ram.limit);
    cfg.ramwatchlen = "0";
    assert(!boot_trace_config_ram_watch(&cfg).length);
}

static void test_host_commands(void)
{
    BootTraceConfig cfg = {0};
    BootTraceHostCommands c = boot_trace_config_commands(&cfg);
    assert(c.provision == BOOT_PROVISION_OFF && c.provision_step == 40000000);
    assert(!c.page_pending && c.page_cycle == 35000000 && c.mbus_period == 4096);
    cfg.incoming_page = "";
    cfg.incoming_at = "0";
    cfg.mbuspoll_cyc = "0";
    cfg.reprovision = "verify";
    cfg.reprovision_at = "0";
    c = boot_trace_config_commands(&cfg);
    assert(c.page_pending && !c.page_nonempty && !c.page_cycle && !c.mbus_period);
    assert(c.provision == BOOT_PROVISION_VERIFY && !c.provision_step);
    cfg.incoming_page = "0";
    cfg.incoming_at = "0x100";
    cfg.reprovision = "2";
    c = boot_trace_config_commands(&cfg);
    assert(c.provision == BOOT_PROVISION_VERIFY && c.page_pending && c.page_nonempty);
    assert(c.page_cycle == 256);
    cfg.reprovision = "1";
    assert(boot_trace_config_commands(&cfg).provision == BOOT_PROVISION_WRITE);
    cfg.reprovision = "with-ui-reset";
    assert(boot_trace_config_commands(&cfg).provision == BOOT_PROVISION_UI_RESET);
    cfg.reprovision = "1x";
    assert(boot_trace_config_commands(&cfg).provision == BOOT_PROVISION_INVALID);
    cfg.reprovision = "1";
    cfg.reprovision_at = "-1";
    assert(boot_trace_config_commands(&cfg).provision == BOOT_PROVISION_OFF);
}

static void test_pc_probes(void)
{
    BootTraceConfig cfg = {0};
    BootTracePcProbes p = boot_trace_config_pc_probes(&cfg);
    assert(!p.from && !p.after && p.count == 200 && !p.irq2_count && !p.irq2_after);
    assert(!p.edge_capacity && !p.edge_first && p.edge_last == 0x7FFFFFFF);
    assert(!p.strings && p.string_limit == 120);
    cfg.edges = "0x1000";
    cfg.edge_from = "7";
    cfg.edge_to = "15";
    cfg.tracefrom = "0x1010";
    cfg.traceafter = "4";
    cfg.tracen = "0";
    cfg.irq2trace = "10";
    cfg.irq2trace_after = "50";
    cfg.getstr = "0";
    cfg.getstrn = "0";
    p = boot_trace_config_pc_probes(&cfg);
    assert(p.from == 0x1010 && p.after == 4 && !p.count);
    assert(p.irq2_count == 10 && p.irq2_after == 50);
    assert(p.edge_capacity == 4000 && p.edge_first == 7 && p.edge_last == 15);
    assert(p.strings && p.string_limit == 0);
    cfg.edges = "-1";
    assert(!boot_trace_config_pc_probes(&cfg).edge_capacity);
    cfg.edges = "18446744073709551616";
    assert(boot_trace_config_pc_probes(&cfg).edge_capacity == 4000);
}

static void test_control_flow(void)
{
    BootTraceConfig cfg = {0};
    BootTraceControlFlow c = boot_trace_config_control_flow(&cfg);
    assert(!c.flow.enabled && !c.interrupts.enabled);
    assert(!c.flow.after && !c.flow.until && c.flow.remaining == 500000);
    assert(!c.interrupts.after && !c.interrupts.until && c.interrupts.remaining == 4000000);
    cfg.cftrace = "0";
    cfg.intfire = "";
    cfg.cftrace_after = "25";
    cfg.cftrace_until = "30";
    cfg.cftrace_cap = "0";
    cfg.intfire_after = "5";
    cfg.intfire_cap = "3";
    c = boot_trace_config_control_flow(&cfg);
    assert(c.flow.enabled && c.interrupts.enabled);
    assert(c.flow.after == 25 && c.flow.until == 30 && c.flow.remaining == 0);
    assert(c.interrupts.after == 5 && !c.interrupts.until && c.interrupts.remaining == 3);
}

static void test_overrides(void)
{
    BootTraceConfig cfg = {0};
    BootTraceOverrides o;
    assert(!boot_trace_config_overrides(&cfg, &o));
    assert(!o.count && !o.after && !o.irq_mask && !o.irq_after);
    cfg.irqinject = "1,,0x100";
    cfg.poke = "0=0, 0x123 = 255";
    cfg.pokeafter = "400";
    assert(!boot_trace_config_overrides(&cfg, &o));
    assert(o.irq_mask == 1 && o.irq_period == 30000 && o.irq_after == 256);
    assert(o.count == 2 && o.after == 400 && o.address[1] == 0x123 && o.value[1] == 255);
    cfg.irqinject = "0,0,0";
    cfg.pokeafter = "0";
    assert(!boot_trace_config_overrides(&cfg, &o));
    assert(o.irq_period == 30000 && !o.irq_after && !o.after);
    cfg.irqinject = "2,0x20,3";
    assert(!boot_trace_config_overrides(&cfg, &o));
    assert(o.irq_mask == 2 && o.irq_period == 32 && o.irq_after == 3);

    const char *bad[] = {
        "1", "1=", "1=256", "1=2,", "1=3,x", "0x100000000=1", "1=2,3=4b",
        "-1=2", "1=-18446744073709551615"
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        cfg.poke = bad[i];
        assert(!strcmp(boot_trace_config_overrides(&cfg, &o), "POKE"));
        assert(o.count == 2 && o.value[1] == 255);
    }
    char list[4 * BOOT_TRACE_POKE_MAX + 4] = "1=1";
    cfg.poke = list;
    for (unsigned i = 1; i < BOOT_TRACE_POKE_MAX; ++i)
        strcat(list, ",1=1");
    assert(!boot_trace_config_overrides(&cfg, &o) && o.count == BOOT_TRACE_POKE_MAX);
    strcat(list, ",1=1");
    assert(!strcmp(boot_trace_config_overrides(&cfg, &o), "POKE"));
    cfg.poke = "1=1";
    cfg.pokeafter = "12x";
    assert(!strcmp(boot_trace_config_overrides(&cfg, &o), "POKEAFTER"));
    cfg.pokeafter = NULL;
    const char *bad_irq[] = { "1,xx", "256", "1,5,bad", "1,2,3,4", "1,99999999999999999999" };
    for (size_t i = 0; i < sizeof bad_irq / sizeof bad_irq[0]; ++i) {
        cfg.irqinject = bad_irq[i];
        assert(!strcmp(boot_trace_config_overrides(&cfg, &o), "IRQINJECT"));
    }
}

static void test_firmware_call(void)
{
    BootTraceConfig cfg = {0};
    BootTraceFirmwareCall c;
    assert(boot_trace_config_firmware_call(&cfg, &c));
    assert(!c.function && c.count == 1 && c.interval == 200000);
    assert(c.due == 6000000 && c.window == 3000000 && !c.r0_count && !c.function_count);
    cfg.callr0list = "0, -1, 0x7fffffff";
    cfg.callr1 = "12";
    cfg.calln = "0";
    cfg.callafter = "0";
    cfg.callsteps = "0";
    assert(boot_trace_config_firmware_call(&cfg, &c));
    assert(!c.function && !c.due && !c.window && c.interval == 3000 && c.count == 3);
    assert(c.r0_count == 3 && c.r0[0] == 0 && c.r0[1] == UINT32_MAX && c.r0[2] == INT32_MAX);
    assert(c.args[1] == 12);
    cfg.callfnlist = "0x100,0x200";
    assert(boot_trace_config_firmware_call(&cfg, &c));
    assert(c.function == 256 && c.function_count == 2 && c.functions[1] == 512);
    assert(c.count == 3 && c.interval == 50000);
    cfg.call = "0x300";
    cfg.calln = "4";
    cfg.callevery = "0";
    assert(boot_trace_config_firmware_call(&cfg, &c));
    assert(c.function == 768 && c.count == 4 && !c.interval);
    const char *invalid[] = { "1,", ",2", "1,z", "4x", "0x100000000", "-2147483649" };
    for (size_t i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        cfg.callfnlist = invalid[i];
        assert(!boot_trace_config_firmware_call(&cfg, &c));
        assert(c.function == 768 && c.count == 4);
    }
    char list[2 * BOOT_TRACE_CALL_LIST_MAX + 2] = "1";
    cfg.callfnlist = NULL;
    cfg.callr0list = list;
    for (unsigned i = 1; i < BOOT_TRACE_CALL_LIST_MAX; ++i)
        strcat(list, ",1");
    assert(boot_trace_config_firmware_call(&cfg, &c));
    assert(c.r0_count == BOOT_TRACE_CALL_LIST_MAX && c.count == BOOT_TRACE_CALL_LIST_MAX);
    strcat(list, ",1");
    assert(!boot_trace_config_firmware_call(&cfg, &c));
    assert(boot_trace_next_call(10, 3) == 13 && boot_trace_next_call(10, -3) == 7);
    assert(boot_trace_next_call(1, LONG_MAX) == LONG_MAX);
    assert(boot_trace_next_call(-1, LONG_MIN) == LONG_MIN);
    assert(boot_trace_next_call(LONG_MIN, LONG_MAX) == -1);
    assert(boot_trace_next_call(LONG_MAX, LONG_MIN) == -1);
}

static void test_call_schedule(void)
{
    BootTraceConfig cfg = {0};
    BootTraceCalls c = boot_trace_config_calls(&cfg, false, false);
    assert(!c.mixed && !c.p1.enabled && !c.mo.enabled && !c.mo_options);
    assert(!c.network_clear && c.alert_frames == 650 && c.peer_alert_frames == 650);
    assert(c.p1.count == 1 && c.mo.count == 1 && !c.p1.after && !c.mo.after);
    assert(!c.p1.rearm_steps && !c.mo.rearm_steps);

    cfg.gsm_call_mo = "";
    c = boot_trace_config_calls(&cfg, false, true);
    assert(c.mo_options && !c.mo.enabled && c.peer_alert_frames == 1);
    cfg.gsm_call_p1 = "1";
    cfg.gsm_call_p1_count = "0";
    cfg.gsm_call_mo_count = "0";
    cfg.gsm_call_mo_alert_frames = "0";
    c = boot_trace_config_calls(&cfg, false, true);
    assert(c.p1.enabled && !c.mo.enabled && c.p1.count == 1 && c.mo.count == 1);
    assert(!c.alert_frames && !c.peer_alert_frames);

    cfg.gsm_call_p1 = "0";
    cfg.gsm_call_mo = "1";
    cfg.gsm_call_p1_count = "2";
    cfg.gsm_call_mo_count = "0x3";
    cfg.gsm_call_p1_after = "0x100";
    cfg.gsm_call_mo_after = "777";
    cfg.gsm_call_mo_rearm_idle_steps = "";
    cfg.gsm_call_mo_alert_frames = "5";
    c = boot_trace_config_calls(&cfg, false, false);
    assert(!c.p1.enabled && c.mo.enabled && c.p1.count == 2 && c.mo.count == 3);
    assert(c.p1.after == 256 && c.mo.after == 777);
    assert(c.alert_frames == 5 && c.peer_alert_frames == 650);
    assert(c.p1.rearm_steps == 5000000 && c.mo.rearm_steps == 5000000);

    cfg.gsm_call_p1_rearm_idle_steps = "0";
    cfg.gsm_call_mo_rearm_idle_steps = "0";
    cfg.gsm_call_mo = "0";
    cfg.gsm_mixed_chain = "1";
    cfg.gsm_call_mo_network_clear = "1";
    c = boot_trace_config_calls(&cfg, false, false);
    assert(c.mixed && c.p1.enabled && c.mo.enabled && c.network_clear);
    assert(!c.p1.rearm_steps && !c.mo.rearm_steps);
    c = boot_trace_config_calls(&cfg, true, true);
    assert(!c.mixed && !c.p1.enabled && !c.mo.enabled && !c.network_clear);
    assert(c.peer_alert_frames == 5 && c.mo_options);

    cfg.gsm_call_p1_rearm_idle_steps = "18446744073709551616";
    cfg.gsm_call_mo_rearm_idle_steps = "1x";
    c = boot_trace_config_calls(&cfg, false, false);
    assert(c.p1.rearm_steps == UINT64_MAX && c.mo.rearm_steps == UINT64_MAX);
    assert(boot_trace_call_rearm_step(10, 0) == 10);
    assert(boot_trace_call_rearm_step(10, 5) == 15);
    assert(boot_trace_call_rearm_step(UINT64_MAX - 5, 4) == UINT64_MAX - 1);
    assert(boot_trace_call_rearm_step(UINT64_MAX - 5, 5) == UINT64_MAX);
    assert(boot_trace_call_rearm_step(10, UINT64_MAX) == UINT64_MAX);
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

#ifdef DCT3_NME3
    assert(BOOT_TRACE_CONFIG_KNOB_COUNT == 225);
    assert(boot_trace_config_find("MODEMPTY"));
    assert(boot_trace_config_find("MODEMPORT"));
    assert(boot_trace_config_find("HS_SIM_IN"));
    assert(boot_trace_config_find("HS_SIM_OUT"));
    assert(boot_trace_config_find("HS_SIM_PROFILE"));
    assert(boot_trace_config_find("HS_SIMPINON"));
    assert(boot_trace_config_find("HS_SIMPIN"));
    assert(boot_trace_config_find("HS_SIMPUK"));
#else
    assert(BOOT_TRACE_CONFIG_KNOB_COUNT == 217);
    assert(!boot_trace_config_find("MODEMPTY"));
    assert(!boot_trace_config_find("MODEMPORT"));
    assert(!boot_trace_config_find("HS_SIM_PROFILE"));
    assert(!boot_trace_config_find("HS_SIMPINON"));
    assert(!boot_trace_config_find("HS_SIMPIN"));
    assert(!boot_trace_config_find("HS_SIMPUK"));
#endif
    unsigned releases = 0;
    for (i = 0; i < BOOT_TRACE_CONFIG_KNOB_COUNT; i++) {
        const BootTraceConfigEntry *e = &table[i];
        assert(e->name && *e->name);
        assert(e->offset < offsetof(BootTraceConfig, tick_diagnostics));
        for (int j = 0; j < i; ++j)
            assert(table[j].offset != e->offset);
        assert(boot_trace_config_find(e->name) == e);
        assert(e->release == release_option(e->name));
        releases += e->release;
        const char *values[] = { "J1", "0", "" };
        for (size_t j = 0; j < sizeof values / sizeof values[0]; ++j) {
            assert(setenv(e->name, values[j], 1) == 0);
            boot_trace_config_populate();
#ifdef DCT3_RELEASE
            if (!release_option(e->name)) {
                assert(boot_trace_config_field(e) == NULL);
                continue;
            }
#endif
            assert(boot_trace_config_field(e) == getenv(e->name));
            assert(!strcmp(boot_trace_config_field(e), values[j]));
        }
        assert(unsetenv(e->name) == 0);
        boot_trace_config_populate();
        assert(boot_trace_config_field(e) == NULL);
    }
    assert(releases == 22);
    test_dsp_admission();
    test_input_deadlines();
    test_key_sequence();
    test_mbus_frames();
    test_sendlog_settings();
    test_fidelity_step();
    test_watches();
    test_host_commands();
    test_pc_probes();
    test_control_flow();
    test_overrides();
    test_firmware_call();
    test_call_schedule();
    /* Retired probes must leave the quiet service available. */
    assert(setenv("DSP54_HSHALT", "0", 1) == 0);
    assert(setenv("DSP54_WAITTRACE", "1", 1) == 0);
    boot_trace_config_populate();
    assert(!boot_trace_config_tick_diagnostics_requested());
    assert(unsetenv("DSP54_HSHALT") == 0);
    assert(unsetenv("DSP54_WAITTRACE") == 0);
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
    printf("boot_trace_config: %d frontend settings, %u release settings PASS\n",
           BOOT_TRACE_CONFIG_KNOB_COUNT, releases);
    return 0;
}
