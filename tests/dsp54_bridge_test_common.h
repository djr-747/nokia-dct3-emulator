#ifndef DSP54_BRIDGE_TEST_COMMON_H
#define DSP54_BRIDGE_TEST_COMMON_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include <ctype.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/wait.h>
#include <sys/resource.h>

#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "host/audio.h"
#include "machine/machine.h"
#include "mad2/cobba.h"
#include "dsp54_pay5110.h"
#include "hw/cobba/cobba.h"
#include "models/model.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_internal.h"
#include "dsp54_ctsi_p0f.h"
#include "dsp54_bridge_hpi.h"
#include "dsp/c54x/dsp54_bridge_tick.h"
#include "dsp/c54x/dsp54_descriptor_oracle.h"
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"
#include "dsp/host/dsp54_rx_conjugation_control.h"
#include "dsp54_rf_synth.h"
#include "dsp54_rf_edge_contract.h"
#include "dsp/host/dsp54_rf_edge_trace.h"

/* TMPDIR-aware anonymous/named temporary files for contract tests.
 *
 * Several suites capture stderr or stage snapshots through temp files.
 * Hardcoding /tmp (or tmpfile(), which pins /tmp in this libc) turns a
 * full /tmp (disk quota) into content-mismatch failures: writes fail with
 * EDQUOT, captures come back short/empty, and strstr checks fail even
 * though the implementation emits exactly the expected bytes.
 *
 * These helpers try $TMPDIR first, then the worktree-local ignored tmp/
 * scratch dir (the established repo default for staging; immune to /tmp
 * quota), then /tmp (legacy behavior), so the suites stay green regardless
 * of /tmp headroom.  tmp/ is preferred over /tmp because /tmp can accept
 * file creation yet fail data writes with EDQUOT under quota pressure, so
 * mkstemp success alone cannot gate the fallback.  No assertion or format
 * is changed; only where the scratch bytes land.
 */
static inline int dsp54_test_tmp_path(char *path, size_t size,
                                      const char *tag)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    unsigned i;

    if (tmpdir && *tmpdir) {
        if (snprintf(path, size, "%s/dsp54-test-%s-XXXXXX", tmpdir,
                     tag ? tag : "capture") < (int)size) {
            int fd = mkstemp(path);
            if (fd >= 0)
                return fd;
        }
    }
    for (i = 0u; i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, size, "%s/dsp54-test-%s-XXXXXX", fixed_dirs[i],
                     tag ? tag : "capture") < (int)size) {
            int fd = mkstemp(path);
            if (fd >= 0)
                return fd;
        }
    }
    return -1;
}

/* Anonymous scratch FILE* (tmpfile equivalent) that survives /tmp quota:
 * created via dsp54_test_tmp_path and unlinked immediately. */
static inline FILE *dsp54_test_tmpfile(const char *tag)
{
    char path[1024];
    int fd = dsp54_test_tmp_path(path, sizeof path, tag);
    FILE *f;

    if (fd < 0)
        return NULL;
    if (unlink(path) != 0) {
        close(fd);
        return NULL;
    }
    f = fdopen(fd, "w+");
    if (!f)
        close(fd);
    return f;
}

/* Scratch directory for fixture trees (mkdtemp equivalent).  Returns 0
 * with `path` holding the live dir (caller removes), -1 when all fail. */
static inline int dsp54_test_tmp_dir(char *path, size_t size,
                                     const char *tag)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    unsigned i;

    if (tmpdir && *tmpdir) {
        if (snprintf(path, size, "%s/dsp54-test-%s-XXXXXX", tmpdir,
                     tag ? tag : "fixture") < (int)size &&
            mkdtemp(path))
            return 0;
    }
    for (i = 0u; i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, size, "%s/dsp54-test-%s-XXXXXX", fixed_dirs[i],
                     tag ? tag : "fixture") < (int)size &&
            mkdtemp(path))
            return 0;
    }
    return -1;
}

/* Direct bridge snapshot tests bypass machine-image setup, so pin the C54x
 * staging file to the test runner's worktree-local temporary directory. */
static inline void dsp54_test_use_local_snapshot_stage(void)
{
    const char *dir = getenv("TMPDIR");
    dsp54_core_snap_stage_dir(dir && *dir ? dir : "tmp");
}

int dsp54_bridge_synth_decode_contract_tests(void);

/* Shared fixtures/helpers used by the split ROM6 and synth contract suites. */
extern unsigned pcm_contract_samples;
extern int16_t pcm_contract_last;
extern unsigned pcm_contract_rf_samples;
extern unsigned pcm_contract_rf_nonzero;
void pcm_contract_sink(struct Mad2 *m, int ch, int16_t sample);
int test_deliver_rom6_receiver(Dsp54BridgeCtx *c);
void timed_output_test_clock(Dsp54BridgeCtx *c, uint64_t rtc_mono);

extern const ModelProfile model_5110;
extern const ModelProfile model_6110;
extern const ModelProfile model_6150;

/* Tick-owned McBSP hold predicate (defined in dsp54_bridge_tick.c next to
 * its sole caller; declared here for the contract test only). */
extern int ctsi_frame_serial_hold(uint64_t period, int rx_enabled,
                                  uint64_t cycles_per_qs, int serial_rx);
extern const ModelProfile model_7110;
extern const ModelProfile model_5130;
extern const ModelProfile model_3210;
extern const ModelProfile model_3310;
extern const ModelProfile model_6130;
extern const ModelProfile model_5190;
extern const ModelProfile model_6190;
extern void dsp54_bridge_bind_synthetic_rom4_contract(
    Dct3Machine *mach, Dsp54BridgeCtx *bridge);
extern int dsp54_bridge_typed_fixture_test(void);
extern const DspOps mad2_dsp_c54x;
extern int dsp54_snapshot_observer_contract_test(void);
extern int dsp54_snapshot_bindings_contract_test(Dsp54BridgeCtx *bridge,
    const void *snapshot, size_t len, const DspHostServices *services);
extern int dsp54_core_tmp_path_contract_test(void);
extern int dsp54_rf_edge_faults_test(void);
extern int cobba_serial_contract_test(void);
extern int cobba_meas_join_contract_test(void);
extern int cobba_meas_engine_contract_test(void);
extern uint64_t mad2_dsp_c54x_test_frame_roll_strict(uint64_t deadline,
                                                      uint64_t now,
                                                      uint64_t period);
extern int ctsi_frame_terminal_deliverable(uint64_t period,
                                            int rx_enabled,
                                            uint64_t cycles_per_qs);
extern int ctsi_rx_frame_hold_begin(uint16_t port4_latch,
                                    uint16_t active_port0f_value,
                                    int active_phasebank);
extern int mad2_dsp_c54x_test_synth_pair_channel(uint16_t lo, uint16_t hi,
                                                 uint16_t *channel);
extern int mad2_dsp_c54x_test_tick_ratio_budget(uint64_t elapsed, uint64_t num,
                                                uint64_t den, uint64_t *rem);
extern uint16_t mad2_dsp_c54x_test_codec_adc_word(int16_t sample);
extern uint16_t mad2_dsp_c54x_test_codec_frame_rx_word(int have_pcm,
                                                       int16_t sample);
extern uint64_t mad2_dsp_c54x_test_cobba_arm_next(uint64_t rtc_now,
                                                  uint64_t period);
extern int mad2_dsp_c54x_test_native_tx_timing(Dsp54BridgeCtx *bridge,
                                               uint64_t mono_cycles,
                                               uint64_t dsp_steps,
                                               CobbaRfTxTiming *out);
extern uint64_t mad2_dsp_c54x_test_next_due_mono(Dsp54BridgeCtx *bridge,
                                                 uint64_t mono_cycles,
                                                 uint64_t dsp_steps);
extern int dsp54_ctsi_install_boundary_p0e(Dsp54BridgeCtx* c, Dsp54MachineStamp now,
                                            uint16_t value,
                                            int frame_anchor_commit,
                                            uint16_t port4_latch,
                                            uint16_t sampled_p10,
                                            uint64_t p0f_generation);
extern uint64_t dsp54_ctsi_install_boundary_adjust_p0f(
    Dsp54BridgeCtx* c, Dsp54MachineStamp now, uint16_t value,
    uint64_t p0f_generation, uint64_t ticks);
extern int dsp54_ctsi_p0f_traffic_mark_guard(
    const Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
extern int dsp54_ctsi_p0f_traffic_mark(
    Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
extern int dsp54_ctsi_p0f_serving_return_guard(
    const Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
extern int dsp54_ctsi_p0f_serving_return(
    Dsp54BridgeCtx *c, uint16_t p03_old, uint16_t p03_new,
    uint16_t p04_old);
extern int dsp54_ctsi_p0f_new_assignment(Dsp54BridgeCtx *c);
extern uint16_t mad2_dsp_c54x_test_p03_compare_completion(
    uint16_t port3_latch, uint16_t active_port0f_value,
    int active_phasebank);
extern int mad2_dsp_c54x_test_rx_block_async_contract(int clock_enabled,
                                                      int diagnostic_force,
                                                      int rx_enabled,
                                                      int rf_enabled,
                                                      int local_epoch_valid,
                                                      int short_block_profile);
extern int mad2_dsp_c54x_test_rx_short_block_profile(uint16_t port4_latch,
                                                     int p29_transaction_pending);
extern int mad2_dsp_c54x_test_rx_immediate_block_profile(
    uint16_t port4_latch, int p29_transaction_pending,
    uint16_t active_port0f_value, int active_phasebank);
extern int mad2_dsp_c54x_test_fcch_origin_stale(uint64_t origin_qs,
                                                uint64_t now_qs);
extern int mad2_dsp_c54x_test_fcch_sweep_origin(uint64_t close_qs,
                                                int sweep_complete,
                                                uint64_t *origin_qs);


#endif
