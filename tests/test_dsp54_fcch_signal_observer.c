/* Focused private-observation FCCH signal observer contracts. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>

#include "harness/diagnostics/dsp54_fcch_signal_observer.h"
#include "mad2/cobba.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

static const int32_t fcch_signal_unit_q15[16][2] = {
    { 32767, 0}, { 30273, 12539}, { 23170, 23170},
    { 12539, 30273}, { 0, 32767}, {-12539, 30273},
    {-23170, 23170}, {-30273, 12539}, {-32767, 0},
    {-30273, -12539}, {-23170, -23170}, {-12539, -30273},
    { 0, -32767}, { 12539, -30273}, { 23170, -23170},
    { 30273, -12539}
};

static unsigned fcch_signal_text_count(const char *text, const char *needle)
{
    unsigned count = 0u;
    size_t length = strlen(needle);
    while ((text = strstr(text, needle)) != NULL) {
        ++count;
        text += length;
    }
    return count;
}

static void fcch_signal_component(uint64_t source_qs, char lane,
                                  int32_t value, uint64_t host,
                                  unsigned index)
{
    CobbaRfSampleResult sample;
    CobbaRfSampleResult before;

    memset(&sample, 0, sizeof sample);
    sample.source_qs = source_qs;
    sample.capture_epoch = 9u;
    sample.capture_index = index;
    sample.value = (uint16_t)(int16_t)value;
    sample.status = COBBA_RF_SAMPLE_STATUS_PROVENANCE;
    sample.lane = lane;
    before = sample;
    dsp54_fcch_signal_trace_observe(123u, 456u,
                                    &sample, host);
    assert(memcmp(&sample, &before, sizeof sample) == 0);
}

static void fcch_signal_sequence(uint64_t start_qs, uint64_t host,
                                 int swap_lanes, unsigned pairs)
{
    for (unsigned n = 0u; n < pairs; ++n) {
        unsigned phase = (2u * n) & 15u;
        int32_t i = fcch_signal_unit_q15[phase][0];
        int32_t q = fcch_signal_unit_q15[phase][1];
        unsigned index = 2u * n;
        if (swap_lanes) {
            fcch_signal_component(start_qs + index, 'Q', q, host, index);
            fcch_signal_component(start_qs + index + 1u, 'I', i,
                                  host, index + 1u);
        } else {
            fcch_signal_component(start_qs + index, 'I', i, host, index);
            fcch_signal_component(start_qs + index + 1u, 'Q', q,
                                  host, index + 1u);
        }
    }
}

static int fcch_signal_trace_child(unsigned mode)
{
    if (clearenv() != 0)
        return EXIT_FAILURE;
    setenv("DSP54_FCCH_SIGNAL_TRACE", "1", 1);
    if (mode != 0u)
        setenv("DSP54_PRIVATE_OBS", "1", 1);
    if (mode == 4u)
        setenv("DSP54_FCCH_SIGNAL_TRACE_MAX", "1", 1);
    if (mode == 1u) {
        setenv("DSP54_FCCH_SIGNAL_TRACE_AFTER", "1000", 1);
        fcch_signal_sequence(1000u, 999u, 0, 65u);
        fcch_signal_sequence(1000u, 1000u, 0, 65u);
    } else if (mode == 2u) {
        fcch_signal_sequence(1000u, 1000u, 1, 65u);
    } else if (mode == 3u) {
        fcch_signal_sequence(1000u, 1000u, 0, 8u);
        {
            CobbaRfSampleResult invalid;
            memset(&invalid, 0, sizeof invalid);
            invalid.source_qs = 1016u;
            invalid.status = COBBA_RF_SAMPLE_STATUS_RX_CLOSED;
            invalid.lane = 'I';
            dsp54_fcch_signal_trace_observe(123u, 456u, &invalid, 1000u);
        }
        fcch_signal_sequence(2000u, 1000u, 0, 65u);
    } else if (mode == 4u) {
        fcch_signal_sequence(1000u, 1000u, 0, 65u);
        fcch_signal_sequence(2000u, 1000u, 0, 65u);
    } else if (mode != 0u) {
        fcch_signal_sequence(1000u, 1000u, 0, 65u);
    }
    return EXIT_SUCCESS;
}

static void test_fcch_signal_trace_contract(void)
{
    for (unsigned mode = 0u; mode <= 4u; ++mode) {
        int pipefd[2] = {-1, -1};
        char output[4096] = {0};
        size_t used = 0u;
        int status = 0;
        pid_t pid;

        CHECK(pipe(pipefd) == 0);
        if (pipefd[0] < 0 || pipefd[1] < 0)
            continue;
        pid = fork();
        CHECK(pid >= 0);
        if (pid == 0) {
            char mode_arg[16];
            close(pipefd[0]);
            if (dup2(pipefd[1], STDERR_FILENO) < 0)
                _exit(127);
            close(pipefd[1]);
            snprintf(mode_arg, sizeof mode_arg, "%u", mode);
            execl("/proc/self/exe", "dct3_test_dsp54_fcch_signal_observer",
                  "--fcch-signal-child", mode_arg, (char *)NULL);
            _exit(127);
        }
        close(pipefd[1]);
        if (pid > 0) {
            ssize_t n;
            while (used + 1u < sizeof output &&
                   (n = read(pipefd[0], output + used,
                             sizeof output - used - 1u)) > 0)
                used += (size_t)n;
            CHECK(waitpid(pid, &status, 0) == pid);
            CHECK(WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS);
        }
        close(pipefd[0]);
        if (mode == 0u) {
            CHECK(fcch_signal_text_count(output, "FCCH-SIGNAL") == 0u);
        } else {
            CHECK(fcch_signal_text_count(output, "FCCH-SIGNAL") == 1u);
            CHECK(strstr(output, mode == 3u ? "first_air_qs=2000" :
                         mode == 2u ? "first_air_qs=1001" :
                         "first_air_qs=1000") != NULL);
            CHECK(strstr(output, "confidence=64") != NULL);
            CHECK(strstr(output, "now_mono=123 now_dsp=456") != NULL);
            CHECK(strstr(output, "capture_epoch=9 capture_index=129") != NULL);
            CHECK(strstr(output, "counter_epoch=0 counter_epoch_valid=0") != NULL);
        }
    }
}

int main(int argc, char **argv)
{
    if (argc == 3 && !strcmp(argv[1], "--fcch-signal-child"))
        return fcch_signal_trace_child((unsigned)strtoul(argv[2], NULL, 10));
    test_fcch_signal_trace_contract();
    if (failures)
        return EXIT_FAILURE;
    puts("dsp54 fcch signal observer tests: PASS");
    return EXIT_SUCCESS;
}
