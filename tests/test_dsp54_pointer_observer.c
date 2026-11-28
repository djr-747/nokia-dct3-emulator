#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "calypso_c54x.h"
#include "models/dsp54_model_contract.h"

/* The observer binder is an internal seam; this focused test exercises its
 * production protocol mapping without exporting the implementation header. */
void dsp54_core_pointer_observer_bind(C54xHostDiagOps *ops,
                                      Dsp54RfProtocol selected_protocol);

enum {
    CASE_BASELINE,
    CASE_REDACTED,
    CASE_MAPPED,
    CASE_UNMAPPED,
    CASE_UNKNOWN,
    CASE_CAP_NARROW,
    CASE_CAP_REDACTED,
    CASE_CAP_RSSI,
    CASE_ROM3_PROFILE,
    CASE_ROM4_PROFILE,
    CASE_ROM5_PROFILE,
    CASE_UNKNOWN_PROFILE,
    CASE_ROM4_REDACTED,
    CASE_ACQ,
    CASE_ACQ_REDACTED,
    CASE_ACQ_UNMAPPED,
    CASE_ACQ_INVALID,
    CASE_ACQ_MALFORMED,
};

static unsigned g_test_clock_calls;

static int supplied_clock_stamp(uint64_t *dsp_steps, uint64_t *host_cycle)
{
    ++g_test_clock_calls;
    *dsp_steps = UINT64_C(1234567890123);
    *host_cycle = UINT64_C(987654321);
    return 1;
}

static const uint16_t g_target_pc[] = {
    0xA23Au, 0xA23Eu, 0xA242u, 0x4020u, 0x4025u, 0x5000u,
    C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC,
    C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC + 1u,
};

static C54xCorePointerDecision unknown_observer(
    const struct C54xState *state, C54xCorePointerObservation *observation,
    int selected_rom6_profile)
{
    (void)state;
    (void)observation;
    (void)selected_rom6_profile;
    return (C54xCorePointerDecision)99;
}

static Dsp54RfProtocol profile_for_case(int mode)
{
    switch (mode) {
    case CASE_ROM3_PROFILE: return DSP54_RF_PROTOCOL_ROM3;
    case CASE_ROM4_PROFILE:
    case CASE_ROM4_REDACTED: return DSP54_RF_PROTOCOL_ROM4;
    case CASE_ROM5_PROFILE: return DSP54_RF_PROTOCOL_ROM5;
    case CASE_UNKNOWN_PROFILE: return DSP54_RF_PROTOCOL_UNKNOWN;
    default: return DSP54_RF_PROTOCOL_ROM6;
    }
}

static int private_obs_enabled_for_case(int mode)
{
    switch (mode) {
    case CASE_MAPPED:
    case CASE_UNMAPPED:
    case CASE_UNKNOWN:
    case CASE_CAP_NARROW:
    case CASE_CAP_RSSI:
    case CASE_ROM3_PROFILE:
    case CASE_ROM4_PROFILE:
    case CASE_ROM5_PROFILE:
    case CASE_UNKNOWN_PROFILE:
    case CASE_ACQ:
    case CASE_ACQ_UNMAPPED:
    case CASE_ACQ_INVALID:
    case CASE_ACQ_MALFORMED:
        return 1;
    default:
        return 0;
    }
}

static int child_run(int mode)
{
    static const char cap_pc_list[] = "0xA23A";
    static char cap_rssi_pc_list[16];
    static char corepcwhen_list[128];
    uint16_t api_ram[C54X_API_SIZE];
    C54xHostDiagOps ops;
    C54xState *s;

    unsetenv("DSP54_COREPCWHEN_DARAM");
    if (mode == CASE_BASELINE) {
        unsetenv("DSP54_COREPCWHEN");
    } else if (mode == CASE_CAP_RSSI) {
        snprintf(cap_rssi_pc_list, sizeof cap_rssi_pc_list, "0x%04x",
                 C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC);
        setenv("DSP54_COREPCWHEN", cap_rssi_pc_list, 1);
    } else if (mode == CASE_CAP_NARROW || mode == CASE_CAP_REDACTED) {
        setenv("DSP54_COREPCWHEN", cap_pc_list, 1);
    } else if (mode == CASE_ACQ || mode == CASE_ACQ_REDACTED ||
               mode == CASE_ACQ_UNMAPPED || mode == CASE_ACQ_INVALID ||
               mode == CASE_ACQ_MALFORMED) {
        setenv("DSP54_COREPCWHEN", "0x5000", 1);
    } else {
        snprintf(corepcwhen_list, sizeof corepcwhen_list,
                 "0xA23A,0xA23E,0xA242,0x4020,0x4025,0x%04x,0x%04x,0x5000",
                 C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC,
                 C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC + 1u);
        setenv("DSP54_COREPCWHEN", corepcwhen_list, 1);
    }
    if (mode == CASE_ACQ || mode == CASE_ACQ_REDACTED ||
        mode == CASE_ACQ_UNMAPPED)
        setenv("DSP54_COREPCWHEN_DARAM", "0x0060,0x0913,0x3000", 1);
    else if (mode == CASE_ACQ_INVALID)
        setenv("DSP54_COREPCWHEN_DARAM", "0x0010,0x0060", 1);
    else if (mode == CASE_ACQ_MALFORMED)
        setenv("DSP54_COREPCWHEN_DARAM", "0x0060,garbage", 1);
    setenv("DSP54_COREPCWHEN_AFTER", "0", 1);
    setenv("DSP54_PRIVATE_OBS_AUDIT", "1", 1);
    setenv("DSP54_PRIVATE_OBS",
           private_obs_enabled_for_case(mode) ? "1" : "0", 1);
    unsetenv("DSP54_DSPHALT_AFTER");

    memset(api_ram, 0, sizeof api_ram);
    api_ram[0x0913u - C54X_API_BASE] = 0x1234u;
    api_ram[0x0950u - C54X_API_BASE] = 0x5678u;
    api_ram[C54X_ROM6_RSSI_SELECTOR_FLAGS_ADDR - C54X_API_BASE] = 0x0080u;

    s = c54x_init();
    if (!s)
        return 2;
    g_test_clock_calls = 0u;
    if (mode == CASE_UNKNOWN) {
        memset(&ops, 0, sizeof ops);
        ops.core_rom6_profile = 1u;
        ops.core_pointer_observe = unknown_observer;
    } else {
        /* Exercise the core binding used by production installation without
         * pulling unrelated RF callback dependencies into this test link. */
        memset(&ops, 0, sizeof ops);
        dsp54_core_pointer_observer_bind(&ops, profile_for_case(mode));
    }
    ops.core_pointer_clock = supplied_clock_stamp;
    c54x_set_host_diag_ops(&ops);

    s->api_ram = (mode == CASE_UNMAPPED || mode == CASE_ACQ_UNMAPPED)
        ? NULL : api_ram;
    s->running = true;
    s->xpc = 0u;
    s->imr = 0u;
    s->ifr = 0u;
    s->st1 = ST1_INTM;
    s->ar[0] = 0x0011u;
    s->ar[2] = 0x0913u;
    s->ar[5] = 0x0950u;
    s->ar[7] = 0x0077u;
    s->a = INT64_C(0x00302727);
    s->data[0x0913u] = 0xDEADu; /* stale mirror must not win over API RAM */
    s->data[0x0950u] = 0xBEEFu;
    s->data[C54X_ROM6_RSSI_SELECTOR_FLAGS_ADDR] = 0xDEADu;
    s->data[C54X_ROM6_RSSI_STATISTIC_CANDIDATE_ADDR] = 0x1234u;
    s->data[C54X_ROM6_RSSI_THRESHOLD_CANDIDATE_ADDR] = 0x0574u;
    s->data[0x0060u] = 0x1111u;
    s->data[0x3000u] = 0xCAFEu;
    s->data[0x0061u] = 0x2222u;
    s->data[0x0008u] = 0u;
    s->data[0x0009u] = 0u;

    if (mode == CASE_CAP_NARROW || mode == CASE_CAP_REDACTED ||
        mode == CASE_CAP_RSSI) {
        const uint16_t pc = mode == CASE_CAP_RSSI
            ? C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC : 0xA23Au;
        s->prog[pc] = 0xF4E8u;
        for (unsigned i = 0; i < 300u; ++i) {
            s->pc = pc;
            s->running = true;
            c54x_run(s, 1);
        }
    } else {
        for (size_t i = 0; i < sizeof g_target_pc / sizeof g_target_pc[0]; ++i) {
            uint16_t pc = g_target_pc[i];
            if (pc == 0x5000u) {
                /* The non-A4 legacy row remains available when private observation
                 * is enabled, and its pointers address ordinary local data. */
                s->ar[2] = 0x0060u;
                s->ar[5] = 0x0061u;
            }
            s->prog[pc] = 0xF4E8u; /* NOP; observer runs before this instruction. */
            s->pc = pc;
            s->running = true;
            c54x_run(s, 1);
        }
    }

    printf("RESULT pc=%04x insn=%u a=%010llx b=%010llx "
           "st0=%04x st1=%04x sp=%04x ar0=%04x ar2=%04x ar5=%04x ar7=%04x "
           "data8=%04x data9=%04x\n",
           (unsigned)s->pc, (unsigned)s->insn_count,
           (unsigned long long)(s->a & UINT64_C(0xffffffffff)),
           (unsigned long long)(s->b & UINT64_C(0xffffffffff)),
           s->st0, s->st1, s->sp, s->ar[0], s->ar[2], s->ar[5], s->ar[7],
           s->data[0x0008u], s->data[0x0009u]);
    printf("CLOCK-CALLS count=%u\n", g_test_clock_calls);
    free(s);
    return 0;
}

static int run_case(int mode, char *output, size_t capacity)
{
    int fds[2];
    pid_t pid;
    size_t used = 0u;
    int status;

    if (pipe(fds) != 0)
        return -1;
    pid = fork();
    if (pid < 0) {
        close(fds[0]);
        close(fds[1]);
        return -1;
    }
    if (pid == 0) {
        int rc;
        close(fds[0]);
        if (dup2(fds[1], STDOUT_FILENO) < 0 ||
            dup2(fds[1], STDERR_FILENO) < 0)
            _exit(2);
        close(fds[1]);
        rc = child_run(mode);
        fflush(NULL);
        exit(rc); /* Let PRIVATE-OBS-AUDIT's atexit report reach the parent. */
    }

    close(fds[1]);
    while (used + 1u < capacity) {
        ssize_t n = read(fds[0], output + used, capacity - used - 1u);
        if (n < 0) {
            close(fds[0]);
            (void)waitpid(pid, &status, 0);
            return -1;
        }
        if (n == 0)
            break;
        used += (size_t)n;
    }
    output[used] = '\0';
    close(fds[0]);
    if (waitpid(pid, &status, 0) != pid || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0)
        return -1;
    return 0;
}

static unsigned count_text(const char *text, const char *needle)
{
    unsigned count = 0u;
    size_t len = strlen(needle);
    const char *p = text;
    while ((p = strstr(p, needle)) != NULL) {
        ++count;
        p += len;
    }
    return count;
}

static int result_line(const char *text, char *out, size_t capacity)
{
    const char *start = strstr(text, "RESULT ");
    const char *end;
    size_t len;
    if (!start)
        return 0;
    end = strchr(start, '\n');
    len = end ? (size_t)(end - start) : strlen(start);
    if (len + 1u > capacity)
        return 0;
    memcpy(out, start, len);
    out[len] = '\0';
    return 1;
}

static int contains_before_result(const char *text, const char *needle)
{
    const char *result = strstr(text, "RESULT ");
    const char *found = strstr(text, needle);
    return found && (!result || found < result);
}

static int check(int condition, const char *description)
{
    if (condition)
        return 0;
    fprintf(stderr, "FAIL %s\n", description);
    return 1;
}

int main(void)
{
    char baseline[65536], redacted[65536], mapped[65536], unmapped[65536];
    char unknown[65536], cap_narrow[65536], cap_redacted[65536];
    char cap_rssi[131072];
    char rom3[65536], rom4[65536], rom5[65536], unknown_profile[65536];
    char rom4_redacted[65536];
    char acq[65536], acq_redacted[65536], acq_unmapped[65536];
    char acq_invalid[65536], acq_malformed[65536];
    char result_base[256], result_off[256], result_on[256], result_unmapped[256];
    char result_unknown[256], result_acq[256], result_acq_redacted[256];
    char result_acq_unmapped[256], result_acq_invalid[256];
    char result_acq_malformed[256];
    int failures = 0;

    if (run_case(CASE_BASELINE, baseline, sizeof baseline) != 0 ||
        run_case(CASE_REDACTED, redacted, sizeof redacted) != 0 ||
        run_case(CASE_MAPPED, mapped, sizeof mapped) != 0 ||
        run_case(CASE_UNMAPPED, unmapped, sizeof unmapped) != 0 ||
        run_case(CASE_UNKNOWN, unknown, sizeof unknown) != 0 ||
        run_case(CASE_CAP_NARROW, cap_narrow, sizeof cap_narrow) != 0 ||
        run_case(CASE_CAP_REDACTED, cap_redacted, sizeof cap_redacted) != 0 ||
        run_case(CASE_CAP_RSSI, cap_rssi, sizeof cap_rssi) != 0 ||
        run_case(CASE_ROM3_PROFILE, rom3, sizeof rom3) != 0 ||
        run_case(CASE_ROM4_PROFILE, rom4, sizeof rom4) != 0 ||
        run_case(CASE_ROM5_PROFILE, rom5, sizeof rom5) != 0 ||
        run_case(CASE_UNKNOWN_PROFILE, unknown_profile,
                 sizeof unknown_profile) != 0 ||
        run_case(CASE_ROM4_REDACTED, rom4_redacted,
                 sizeof rom4_redacted) != 0 ||
        run_case(CASE_ACQ, acq, sizeof acq) != 0 ||
        run_case(CASE_ACQ_REDACTED, acq_redacted,
                 sizeof acq_redacted) != 0 ||
        run_case(CASE_ACQ_UNMAPPED, acq_unmapped,
                 sizeof acq_unmapped) != 0 ||
        run_case(CASE_ACQ_INVALID, acq_invalid,
                 sizeof acq_invalid) != 0 ||
        run_case(CASE_ACQ_MALFORMED, acq_malformed,
                 sizeof acq_malformed) != 0) {
        fprintf(stderr, "FAIL child scenario execution\n");
        return 2;
    }

    failures += check(count_text(redacted, "observation=redacted") == 8u,
                      "gate-off redacts all target and generic COREPCWHEN hits");
    failures += check(!contains_before_result(redacted, "ar2v=") &&
                      !contains_before_result(redacted, "ar5v=") &&
                      !contains_before_result(redacted, "selector_flags[") &&
                      !contains_before_result(redacted,
                                              "statistic_candidate[") &&
                      !contains_before_result(redacted,
                                              "threshold_candidate[") &&
                      !contains_before_result(redacted, "mmr_al[") &&
                      !contains_before_result(redacted, "mmr_ah["),
                      "gate-off output contains no pointer or RAM values");
    failures += check(strstr(redacted,
                      "PRIVATE-OBS-AUDIT count=8 allowed=0") != NULL,
                      "private observer audit records denied hits");
    failures += check(!contains_before_result(redacted, "dsp_steps=") &&
                      !contains_before_result(redacted, "host_cycle=") &&
                      strstr(redacted, "CLOCK-CALLS count=0") != NULL,
                      "private gate prevents clock-context observation");

    failures += check(count_text(mapped, "[corepcwhen-a4]") == 5u,
                      "mapped API-window case emits five narrow A4 rows");
    failures += check(count_text(
                          mapped,
                          "[corepcwhen-rom6-rssi-branch-input]") == 1u &&
                      strstr(mapped,
                          "selector_flags[2627]=0080 "
                          "selector_flags_valid=1 "
                          "selector_flags_map=api-ram") != NULL &&
                      strstr(mapped,
                          "statistic_candidate[3044]=1234 "
                          "statistic_candidate_valid=1 "
                          "statistic_candidate_map=data") != NULL &&
                      strstr(mapped,
                          "threshold_candidate[3eaf]=0574 "
                          "threshold_candidate_valid=1 "
                          "threshold_candidate_map=data") != NULL,
                      "ROM6 RSSI row reports live API/data values and validity");
    failures += check(strstr(mapped,
                      "[corepcwhen-rom6-rssi-branch-input] "
                      "pc=220b hit=1 insn=") != NULL &&
                      strstr(mapped,
                      "dsp_steps=1234567890123 dsp_steps_valid=1 "
                      "host_cycle=987654321 host_cycle_valid=1") != NULL &&
                      strstr(mapped, "CLOCK-CALLS count=1") != NULL,
                      "ROM6 row includes supplied bridge clocks beside insn_count");
    failures += check(strstr(mapped, "selector_flags[2627]=dead") == NULL,
                      "ROM6 branch cell does not use stale data[] mirror");
    failures += check(strstr(mapped,
                      "ar2=0913 ar2map=api-ram ar2v=1234") != NULL &&
                      strstr(mapped,
                      "ar5=0950 ar5map=api-ram ar5v=5678") != NULL,
                      "pointer values come from live API-RAM backing");
    failures += check(strstr(mapped, "ar2v=dead") == NULL &&
                      strstr(mapped, "ar5v=beef") == NULL,
                      "stale data[] mirror is not reported for mapped API RAM");
    failures += check(strstr(mapped,
                      "mmr_al[EA=0008]=2727 mmr_ah[EA=0009]=0030") != NULL &&
                      strstr(mapped, "mmr_al[EA=0008]=0000") == NULL,
                      "EA 0008/0009 report live A low/high aliases, not data[]");
    failures += check(strstr(mapped, "[corepcwhen] pc=a23a") == NULL &&
                      strstr(mapped, "[corepcwhen] pc=a23e") == NULL &&
                      strstr(mapped, "[corepcwhen] pc=a242") == NULL &&
                      strstr(mapped, "[corepcwhen] pc=4020") == NULL &&
                      strstr(mapped, "[corepcwhen] pc=4025") == NULL,
                      "A4 hits replace the broad legacy row");
    failures += check(strstr(mapped, "[corepcwhen] pc=5000") != NULL,
                      "legacy COREPCWHEN row remains when private gate is on");
    failures += check(strstr(mapped, "[corepcwhen] pc=220c") != NULL &&
                      count_text(
                          mapped,
                          "[corepcwhen-rom6-rssi-branch-input]") == 1u,
                      "neighboring unrelated PC keeps the legacy row");
    failures += check(strstr(rom4, "[corepcwhen] pc=220b") != NULL &&
                      count_text(
                          rom4,
                          "[corepcwhen-rom6-rssi-branch-input]") == 0u &&
                      strstr(rom4, "selector_flags[") == NULL &&
                      strstr(rom4, "dsp_steps=") == NULL &&
                      strstr(rom4, "CLOCK-CALLS count=0") != NULL,
                      "selected ROM4 keeps the same PC generic");
    failures += check(strstr(rom3, "[corepcwhen] pc=220b") != NULL &&
                      count_text(
                          rom3,
                          "[corepcwhen-rom6-rssi-branch-input]") == 0u,
                      "selected ROM3 fails closed for the ROM6 row");
    failures += check(strstr(rom5, "[corepcwhen] pc=220b") != NULL &&
                      count_text(
                          rom5,
                          "[corepcwhen-rom6-rssi-branch-input]") == 0u,
                      "selected ROM5 fails closed for the ROM6 row");
    failures += check(strstr(unknown_profile,
                      "[corepcwhen] pc=220b") != NULL &&
                      count_text(
                          unknown_profile,
                          "[corepcwhen-rom6-rssi-branch-input]") == 0u,
                      "unknown selected protocol fails closed for the ROM6 row");
    failures += check(count_text(rom4_redacted,
                          "observation=redacted") == 8u &&
                      count_text(rom4_redacted,
                          "[corepcwhen-rom6-rssi-branch-input]") == 0u &&
                      strstr(rom4_redacted, "selector_flags[") == NULL &&
                      strstr(rom4_redacted, "dsp_steps=") == NULL &&
                      strstr(rom4_redacted, "CLOCK-CALLS count=0") != NULL,
                      "selected ROM4 stays redacted when private observation is off");
    failures += check(strstr(mapped,
                      "PRIVATE-OBS-AUDIT count=8 allowed=8") != NULL,
                      "private observer audit records allowed hits");

    failures += check(count_text(unmapped, "[corepcwhen-a4]") == 5u &&
                      strstr(unmapped,
                      "ar2map=unmapped ar2v=unknown") != NULL &&
                      strstr(unmapped,
                      "ar5map=unmapped ar5v=unknown") != NULL,
                      "missing API backing is reported as unmapped and unknown");
    failures += check(strstr(unmapped, "ar2v=dead") == NULL &&
                      strstr(unmapped, "ar5v=beef") == NULL,
                      "unmapped API words never use stale data[] values");
    failures += check(strstr(unmapped,
                      "[corepcwhen-rom6-rssi-branch-input]") != NULL &&
                      strstr(unmapped,
                      "selector_flags[2627]=unknown "
                      "selector_flags_valid=0 "
                      "selector_flags_map=unmapped") != NULL &&
                      strstr(unmapped,
                      "statistic_candidate[3044]=1234 "
                      "statistic_candidate_valid=1") != NULL &&
                      strstr(unmapped,
                      "threshold_candidate[3eaf]=0574 "
                      "threshold_candidate_valid=1") != NULL,
                      "missing API backing marks only the branch cell invalid");

    failures += check(count_text(unknown, "observation=redacted") == 8u &&
                      count_text(unknown,
                          "reason=invalid-observer-decision") == 8u &&
                      !contains_before_result(unknown, "ar2v=") &&
                      !contains_before_result(unknown, "ar5v=") &&
                      !contains_before_result(unknown, "mmr_al[") &&
                      !contains_before_result(unknown, "mmr_ah["),
                      "unknown observer decisions fail closed without private fields");
    failures += check(count_text(cap_narrow, "[corepcwhen-a4]") == 256u &&
                      count_text(cap_redacted, "observation=redacted") == 256u,
                      "A4 narrow and redacted observer rows respect 256-row cap");
    failures += check(count_text(
                          cap_rssi,
                          "[corepcwhen-rom6-rssi-branch-input]") == 256u &&
                      strstr(cap_rssi, "CLOCK-CALLS count=256") != NULL,
                      "ROM6 RSSI observer rows respect the 256-row cap");

    failures += check(count_text(acq, "[corepcwhen-acq]") == 1u &&
                      strstr(acq,
                          "[corepcwhen-acq] pc=5000 hit=1 insn=") != NULL &&
                      strstr(acq, "ar0=0011 ar7=0077 word_count=3") != NULL &&
                      strstr(acq, "word[0060]=1111 map=data valid=1") != NULL &&
                      strstr(acq, "word[0913]=1234 map=api-ram valid=1") != NULL &&
                      strstr(acq, "word[3000]=cafe map=data valid=1") != NULL,
                      "authorized acquisition row reports AR0/AR7 and mapped DARAM");
    failures += check(count_text(acq_redacted, "[corepcwhen-acq]") == 0u &&
                      strstr(acq_redacted, "word[0060]") == NULL &&
                      count_text(acq_redacted, "observation=redacted") == 1u,
                      "private gate redacts acquisition rows before any read");
    failures += check(count_text(acq_unmapped, "[corepcwhen-acq]") == 1u &&
                      strstr(acq_unmapped,
                          "word[0913]=unknown map=unmapped valid=0") != NULL &&
                      strstr(acq_unmapped,
                          "word[0060]=1111 map=data valid=1") != NULL,
                      "missing API backing is reported as unmapped and unknown");
    failures += check(count_text(acq_invalid, "[corepcwhen-acq]") == 0u &&
                      strstr(acq_invalid, "word[0010]") == NULL &&
                      strstr(acq_invalid, "word[0060]") == NULL,
                      "MMR DARAM configuration fails closed");
    failures += check(count_text(acq_malformed, "[corepcwhen-acq]") == 0u &&
                      strstr(acq_malformed, "word[0060]") == NULL,
                      "malformed DARAM configuration fails closed");

    failures += check(result_line(baseline, result_base, sizeof result_base) &&
                      result_line(redacted, result_off, sizeof result_off) &&
                      result_line(mapped, result_on, sizeof result_on) &&
                      result_line(unmapped, result_unmapped,
                                  sizeof result_unmapped) &&
                      result_line(unknown, result_unknown,
                                  sizeof result_unknown) &&
                      result_line(acq, result_acq, sizeof result_acq) &&
                      result_line(acq_redacted, result_acq_redacted,
                                  sizeof result_acq_redacted) &&
                      result_line(acq_unmapped, result_acq_unmapped,
                                  sizeof result_acq_unmapped) &&
                      result_line(acq_invalid, result_acq_invalid,
                                  sizeof result_acq_invalid) &&
                      result_line(acq_malformed, result_acq_malformed,
                                  sizeof result_acq_malformed) &&
                      strcmp(result_base, result_off) == 0 &&
                      strcmp(result_base, result_on) == 0 &&
                      strcmp(result_base, result_unmapped) == 0 &&
                      strcmp(result_base, result_unknown) == 0 &&
                      strcmp(result_base, result_acq) == 0 &&
                      strcmp(result_base, result_acq_redacted) == 0 &&
                      strcmp(result_base, result_acq_unmapped) == 0 &&
                      strcmp(result_base, result_acq_invalid) == 0 &&
                      strcmp(result_base, result_acq_malformed) == 0,
                      "observer disabled, redacted, mapped, unmapped, invalid, and acquisition runs have identical core state");

    printf("dsp54 pointer observer: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
