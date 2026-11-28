#include "calypso_c54x_inspect.h"
#include "dct3_dsp54.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_agch.h"
#include "gsm/radio/radio_ports.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static const GsmRadioCaptureGeometry legacy_capture_geometry = { 8u, 8u, 0u };

extern uint16_t (*nokia_port_read_hook)(uint16_t pa, uint16_t pc);
extern void (*g_c54x_spc_write_cb)(uint16_t mmr, uint16_t val);
extern void c54x_interrupt_ex(C54xState *s, int vec, int imr_bit);
extern int c54x_speech_arithmetic_test(void);
extern int c54x_intm_sequence_test(void), c54x_irq_return_trace_test(void), c54x_irq_filter_trace_test(void);
extern int c54x_idle_park_test(void);
extern int c54x_idle_wake_test(void);
extern int c54x_idle_nmi_wake_test(void);
extern int c54x_idle_reset_wake_test(void);
extern int c54x_tape_reset_test(void);
extern int c54x_timer_int_mark_test(void);
extern int test_c54x_fcch_lifecycle(void);
extern int test_c54x_p39_contract(void);

/* Exercise the linked production P39 transaction module and byte lanes. */
#include "dsp54_bridge_txlanes.h"
#include "dsp54_bridge_internal.h"

/* Test-owned RF fixture (refactor Phase 6 flip 3/3): replaces the
 * removed process-global g_rf. Initialized in main() exactly like the
 * legacy static initializer via cobba_rf_state_init(). */
static CobbaRfState g_test_rf_state;

extern Dsp54HotEnv g_hot_env;
extern void hot_env_lazy(void);
extern int dsp54_fcch_inject_due(const Dsp54HotEnv *env, uint64_t dsp_steps);
extern void dsp54_fcch_inject_fired(Dsp54HotEnv *env, uint64_t dsp_steps);

extern int mad2_dsp_c54x_test_rx_block_async_contract(
    int clock_enabled, int diagnostic_force, int rx_enabled,
    int rf_enabled, int local_epoch_valid, int short_block_profile);
extern int mad2_dsp_c54x_test_rx_short_block_profile(uint16_t port4_latch,
int p29_transaction_pending);
extern int mad2_dsp_c54x_test_rx_deferred_block_profile(
uint16_t port4_latch, uint16_t active_port0f_value,
int active_phasebank, int p29_transaction_pending);
extern int mad2_dsp_c54x_test_rx_immediate_block_profile(
    uint16_t port4_latch, int p29_transaction_pending,
    uint16_t active_port0f_value, int active_phasebank);
extern uint64_t mad2_dsp_c54x_test_fcch_sch_target_qs(uint64_t origin_qs);
extern int mad2_dsp_c54x_test_fcch_sweep_origin(uint64_t close_qs,
                                                int sweep_complete,
                                                uint64_t *origin_qs);
extern uint16_t mad2_dsp_c54x_test_fcch_close_stage(
    uint16_t current_stage, int detector_terminal);
extern int mad2_dsp_c54x_test_fcch_p29_sequence_advance(
    uint16_t *sequence_stage, uint16_t value, int p03_enabled,
    uint16_t port4_latch);
extern int mad2_dsp_c54x_test_capture_p29_sequence_advance(
uint16_t *sequence_stage, uint16_t value, int p03_enabled,
uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_sweep_advance(
    uint16_t *sequence_state, uint16_t value, int p03_enabled,
    uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_sweep_complete(
uint16_t sequence_state);
extern int mad2_dsp_c54x_test_measurement_p29_image_advance(
uint16_t *sequence_state, uint16_t value, int p03_enabled,
uint16_t port4_latch);
extern int mad2_dsp_c54x_test_measurement_p29_image_complete(
uint16_t sequence_state);
extern int mad2_dsp_c54x_p39_unit_transaction_with_cb(
    const uint16_t *words, unsigned count, uint16_t readback[3],
    uint8_t parity[5], int reset_before_read,
    void (*block_commit_cb)(void *opaque), void *block_commit_opaque);

static uint32_t source_seq;

typedef struct {
    uint16_t addr;
    uint16_t old_val;
    uint16_t new_val;
} DataWriteEvent;

typedef struct {
    unsigned count;
    uint16_t addr;
    uint16_t old_val;
    uint16_t new_val;
    DataWriteEvent events[32];
} DataWriteCapture;

static void capture_data_write(void *opaque, uint16_t addr,
                               uint16_t old_val, uint16_t new_val)
{
    DataWriteCapture *capture = opaque;

    capture->count++;
    capture->addr = addr;
    capture->old_val = old_val;
    capture->new_val = new_val;
    if (capture->count <= sizeof capture->events / sizeof capture->events[0]) {
        DataWriteEvent *event = &capture->events[capture->count - 1u];
        event->addr = addr;
        event->old_val = old_val;
        event->new_val = new_val;
    }
}

typedef struct {
    unsigned count;
    uint16_t last_woff;
    uint16_t last_val;
} ApiWriteCapture;

static void capture_api_write(void *opaque, uint16_t woff, uint16_t val)
{
    ApiWriteCapture *capture = opaque;
    capture->count++;
    capture->last_woff = woff;
    capture->last_val = val;
}

static unsigned mfi_write_count;
static uint16_t mfi_write_mmr;
static uint16_t mfi_write_val;

static int provenance_projection_test(void)
{
    uint16_t ar[8] = { 0x0100u, 0x0200u, 0x0300u, 0x0400u,
                       0x0500u, 0x0600u, 0x0700u, 0x0800u };
    C54xProvenance p;
    if (!c54x_test_provenance(0x0042u, 0, 0, 2, 0, ar, 0, 0x0900u, &p) ||
        p.mode != C54X_PROV_MODE_DIRECT_DP || !p.ea_known || p.ea != 0x0142u ||
        p.region != C54X_PROV_REGION_DARAM) { fprintf(stderr,"dp %u %u %04x %u\n",p.mode,p.ea_known,p.ea,p.region); return 1; }
    if (!c54x_test_provenance(0x0042u, 0, 0, 2, ST1_CPL, ar, 0, 0x0900u, &p) ||
        p.mode != C54X_PROV_MODE_DIRECT_SP || p.ea != 0x0942u ||
        p.region != C54X_PROV_REGION_EXTERNAL) { fprintf(stderr,"sp %u %u %04x %u\n",p.mode,p.ea_known,p.ea,p.region); return 1; }
    if (!c54x_test_provenance(0x0082u, 0, 0, 0, 0, ar, 0, 0, &p) ||
        p.mode != C54X_PROV_MODE_INDIRECT || p.ea != 0x0300u ||
        p.region != C54X_PROV_REGION_DARAM || p.mutation_required) { fprintf(stderr,"ind %u %u %04x %u %u\n",p.mode,p.ea_known,p.ea,p.region,p.mutation_required); return 1; }
    if (!c54x_test_provenance(0x00e2u, 0, 0, 0, 0, ar, 0, 0, &p) ||
        p.mode != C54X_PROV_MODE_LONG || p.ea_known || p.mutation_required) { fprintf(stderr,"long %u %u %04x %u %u\n",p.mode,p.ea_known,p.ea,p.region,p.mutation_required); return 1; }
    if (!c54x_test_provenance(0x00fau, 0x0050u, 1, 0, 0, ar, 0, 0, &p) ||
        !p.ea_known || p.ea != 0x0050u || p.region != C54X_PROV_REGION_MMR) { fprintf(stderr,"abs %u %u %04x %u\n",p.mode,p.ea_known,p.ea,p.region); return 1; }
    return 0;
}

static int cycle_ledger_family_test(void)
{
    static const uint16_t safe_min1_ops[] = {
        0x6dacu, /* MAR */
        0x0600u, /* ADDC */
        0x8e00u, /* CMPS */
        0x4400u, /* LD Smem,16 */
        0x5000u, /* DADD */
        0x5800u, /* DRSUB */
        0x5c00u, /* DSUBT */
        0xb098u, /* dual MAC */
        0x6ff8u, /* unresolved exact word: safe lower bound only */
        0x6f97u, /* unresolved exact word: safe lower bound only */
    };
    for (unsigned i = 0; i < sizeof safe_min1_ops / sizeof safe_min1_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(safe_min1_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "safe-min1") != 0 || min_cycles != 1u ||
            ambiguity != 1u) {
            fprintf(stderr, "safe-min1 family mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    safe_min1_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t class3a_ops[] = {
        0x4592u, /* corrected from class7 */
        0x9630u,
        0x4485u,
        0x4187u,
    };
    for (unsigned i = 0; i < sizeof class3a_ops / sizeof class3a_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(class3a_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "class3A") != 0 || min_cycles != 1u ||
            ambiguity != 0u) {
            fprintf(stderr, "class3A correction mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    class3a_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t class6a_ops[] = {
        0x6082u, 0x6085u,
    };
    for (unsigned i = 0; i < sizeof class6a_ops / sizeof class6a_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(class6a_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "class6A") != 0 || min_cycles != 2u || ambiguity != 0u) {
            fprintf(stderr, "class6A CMPM mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    class6a_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t equalizer_class9a_ops[] = {
        0x5a85u, 0x5b95u, 0x5bd5u, 0x5e85u, 0x5f95u,
    };
    for (unsigned i = 0; i < sizeof equalizer_class9a_ops / sizeof equalizer_class9a_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(equalizer_class9a_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "class9A") != 0 || min_cycles != 1u || ambiguity != 0u) {
            fprintf(stderr, "class9A loop mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    equalizer_class9a_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t equalizer_class10a_ops[] = {
        0x8e94u, 0x8f93u, 0x8edcu, 0x8fdbu,
    };
    for (unsigned i = 0; i < sizeof equalizer_class10a_ops / sizeof equalizer_class10a_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(equalizer_class10a_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "class10A") != 0 || min_cycles != 1u || ambiguity != 0u) {
            fprintf(stderr, "class10A loop mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    equalizer_class10a_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t class12a_ops[] = { 0x7711u, 0x771au };
    for (unsigned i = 0; i < sizeof class12a_ops / sizeof class12a_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(class12a_ops[i],
                                                   &min_cycles, &ambiguity);
        if (strcmp(label, "class12A") != 0 || min_cycles != 2u || ambiguity != 0u) {
            fprintf(stderr, "class12A STM mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    class12a_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    static const uint16_t repeat51_exact_ops[] = {
        0x4583u, 0xf76cu, 0xf768u, 0xf778u, 0xf775u,
        0xf600u, 0x31d4u, 0x8793u,
    };
    for (unsigned i = 0;
         i < sizeof repeat51_exact_ops / sizeof repeat51_exact_ops[0]; i++) {
        unsigned min_cycles = 0, ambiguity = 0;
        const char *label = c54x_test_cycle_label(repeat51_exact_ops[i],
                                                   &min_cycles, &ambiguity);
        if (min_cycles != 1u || ambiguity != 0u ||
            (strcmp(label, "class1") != 0 &&
             strcmp(label, "class3A") != 0 &&
             strcmp(label, "class7") != 0 &&
             strcmp(label, "class10A") != 0)) {
            fprintf(stderr,
                    "repeat51 exact timing mismatch op=%04x label=%s min=%u ambiguity=%u\n",
                    repeat51_exact_ops[i], label, min_cycles, ambiguity);
            return 1;
        }
    }
    {
        static const struct {
            uint16_t op;
            const char *label;
            unsigned cycles;
            unsigned words;
            unsigned flags;
        } timing_cases[] = {
            { 0x4583u, "class3A", 1u, 1u, 0u },
            { 0xf600u, "class1", 1u, 1u, 0u },
            { 0x31d4u, "class7", 1u, 1u, 0u },
            { 0x8793u, "class10A", 1u, 1u, 0u },
            { 0x7711u, "class12A", 2u, 2u, 0u },
            { 0x7712u, "class12A", 2u, 2u, 0u },
            { 0x7682u, "class12A", 2u, 2u, 0u },
            { 0x13e4u, "class3B", 2u, 2u, 0u },
            { 0x10e4u, "class3B", 2u, 2u, 0u },
            { 0x7183u, "class19A", 2u, 2u, 0u },
            { 0x7582u, "class28A", 2u, 2u,
              C54X_TIMING_ADDRESS_VARIANT | C54X_TIMING_WAIT_UNKNOWN },
            { 0x4807u, "class1", 1u, 1u, 0u },
            { 0x8807u, "class1", 1u, 1u, 0u },
            { 0x4bf8u, "class16A", 1u, 1u, 0u },
            { 0xe59cu, "class14", 1u, 1u, 0u },
            { 0x8a06u, "class17A", 1u, 1u, 0u },
            { 0x8a12u, "class17A", 1u, 1u, 0u },
            { 0x7482u, "class27A", 2u, 2u,
              C54X_TIMING_WAIT_UNKNOWN },
            { 0x7592u, "class28A", 2u, 2u,
              C54X_TIMING_WAIT_UNKNOWN },
            { 0xf074u, "class29B", 4u, 2u, 0u },
            { 0xfc00u, "class32", 5u, 1u, 0u },
            { 0xf272u, "branch29A", 2u, 0u,
              C54X_TIMING_BRANCH_VARIANT },
            { 0xfa30u, "branch31A", 3u, 0u,
              C54X_TIMING_BRANCH_VARIANT },
            { 0x6dacu, "safe-min1", 1u, 0u,
              C54X_TIMING_ADDRESS_VARIANT | C54X_TIMING_WAIT_UNKNOWN },
        };
        for (unsigned i = 0; i < sizeof timing_cases / sizeof timing_cases[0]; i++) {
            C54xTimingInfo info;
            if (!c54x_test_timing_info(timing_cases[i].op, &info) ||
                strcmp(info.class_name, timing_cases[i].label) != 0 ||
                info.min_cycles != timing_cases[i].cycles ||
                info.program_words != timing_cases[i].words ||
                info.flags != timing_cases[i].flags) {
                fprintf(stderr,
                        "timing-info mismatch op=%04x label=%s cycles=%u words=%u flags=%x\n",
                        timing_cases[i].op,
                        info.class_name ? info.class_name : "(null)",
                        info.min_cycles, info.program_words, info.flags);
                return 1;
            }
        }
    }
    return 0;
}

static void capture_mfi_write(uint16_t mmr, uint16_t val)
{
    mfi_write_count++;
    mfi_write_mmr = mmr;
    mfi_write_val = val;
}

/* Timer expiry must be independent of the host's c54x_run() batching.  The
 * old entry-tick model raised TINT before the first instruction of a batch,
 * while split calls raised it at the actual expiry boundary. */
static int timer_split_batch_test(void)
{
    for (int idle = 0; idle <= 1; idle++) {
        for (int masked = 0; masked <= 1; masked++) {
            C54xState batch, split;
            memset(&batch, 0, sizeof batch);
            memset(&split, 0, sizeof split);
            batch.prog[0x0100] = split.prog[0x0100] = 0x0000; /* NOP */
            batch.prog[0xffcc] = split.prog[0xffcc] = 0x0000; /* TINT vector */
            batch.pc = split.pc = 0x0100;
            batch.sp = split.sp = 0x2000;
            batch.pmst = split.pmst = (uint16_t)(0x1ffu << PMST_IPTR_SHIFT);
            batch.st1 = split.st1 = masked ? ST1_INTM : 0;
            batch.imr = split.imr = masked ? 0 : (uint16_t)(1u << 3);
            batch.timer_enabled = split.timer_enabled = true;
            batch.data[TCR_ADDR] = split.data[TCR_ADDR] = 0;
            batch.data[TIM_ADDR] = split.data[TIM_ADDR] = 2;
            batch.data[PRD_ADDR] = split.data[PRD_ADDR] = 0x1000;
            batch.timer_psc = split.timer_psc = 0;
            batch.idle = split.idle = idle != 0;
            batch.running = split.running = true;

            int batch_n = c54x_run(&batch, 4);
            int split_n = 0;
            for (int i = 0; i < 4; i++)
                split_n += c54x_run(&split, 1);
            if (batch_n != split_n || batch.pc != split.pc ||
                batch.sp != split.sp || batch.ifr != split.ifr ||
                batch.data[TIM_ADDR] != split.data[TIM_ADDR] ||
                batch.timer_psc != split.timer_psc ||
                batch.idle != split.idle ||
                batch.insn_count != split.insn_count) {
                fprintf(stderr,
                        "timer split/batch mismatch idle=%d masked=%d: "
                        "n=%d/%d pc=%04x/%04x sp=%04x/%04x ifr=%04x/%04x "
                        "tim=%04x/%04x psc=%u/%u idle=%d/%d insn=%llu/%llu\n",
                        idle, masked, batch_n, split_n,
                        (uint16_t)batch.pc, (uint16_t)split.pc,
                        batch.sp, split.sp, batch.ifr, split.ifr,
                        batch.data[TIM_ADDR], split.data[TIM_ADDR],
                        batch.timer_psc, split.timer_psc,
                        batch.idle, split.idle,
                        (unsigned long long)batch.insn_count,
                        (unsigned long long)split.insn_count);
                return 1;
            }
        }
    }

    /* The dispatcher fast-forward represents eight retired polling
     * instructions.  Timer peripherals must advance across that shortcut,
     * just as they do across eight ordinary NOPs. */
    {
        C54xState ff;
        memset(&ff, 0, sizeof ff);
        ff.pc = 0xe9acu;
        ff.running = true;
        ff.timer_enabled = true;
        ff.data[TCR_ADDR] = 0;
        ff.data[TIM_ADDR] = 1;
        ff.data[PRD_ADDR] = 0x1234u;
        ff.timer_psc = 0;
        if (c54x_run(&ff, 8) != 8 || ff.data[TIM_ADDR] != 0x122eu ||
            (ff.ifr & (1u << 3)) == 0) {
            fprintf(stderr,
                    "idle fast-forward did not clock timer: n=%d tim=%04x ifr=%04x insn=%llu\n",
                    8, ff.data[TIM_ADDR], ff.ifr,
                    (unsigned long long)ff.insn_count);
            return 1;
        }
    }
    return 0;
}

/* Idle-1 clocks consume the same run budget as retired instructions.  A timer
 * wake on the third idle clock of a four-clock run therefore leaves one
 * instruction slot; granting all four after the wake advances the DSP past
 * the requested boundary. */
static int timer_idle_budget_test(void)
{
    C54xState s;
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x0000u;
    s.pc = 0x0100u;
    s.sp = 0x2000u;
    s.pmst = (uint16_t)(0x1ffu << PMST_IPTR_SHIFT);
    s.st1 = ST1_INTM; /* wake but leave TINT pending, avoiding vector setup */
    s.imr = (uint16_t)(1u << 3);
    s.timer_enabled = true;
    s.data[TCR_ADDR] = 0;
    s.data[TIM_ADDR] = 2;
    s.data[PRD_ADDR] = 0x1000u;
    s.timer_psc = 0;
    s.idle = true;
    s.running = true;

    if (c54x_run(&s, 4) != 1 || s.insn_count != 1u || s.pc != 0x0102u) {
        fprintf(stderr, "idle timer budget mismatch n=4 insn=%llu pc=%04x idle=%d\n",
                (unsigned long long)s.insn_count, (uint16_t)s.pc, s.idle);
        return 1;
    }
    return 0;
}

/* RPTB is interruptible at an ordinary retired-instruction boundary.  The
 * co-sim's first assigned/control p0F divergence lands in such a block, so
 * keep both the run-splitting invariant and the preserved repeat context
 * explicit before a bridge diagnostic relies on them. */
static int rptb_interrupt_boundary_test(void)
{
    C54xState batch, split, irq;

    memset(&batch, 0, sizeof batch);
    memset(&split, 0, sizeof split);
    batch.prog[0x0100u] = split.prog[0x0100u] = 0x0000u; /* NOP */
    batch.prog[0x0101u] = split.prog[0x0101u] = 0x0000u; /* NOP */
    batch.pc = split.pc = 0x0100u;
    batch.rsa = split.rsa = 0x0100u;
    batch.rea = split.rea = 0x0101u;
    batch.brc = split.brc = 2u;
    batch.st1 = split.st1 = ST1_BRAF;
    batch.rptb_active = split.rptb_active = true;
    batch.blob_loaded = split.blob_loaded = true;
    batch.running = split.running = true;

    if (c54x_run(&batch, 6) != 6) {
        fprintf(stderr, "RPTB batch run did not retire six instructions\n");
        return 1;
    }
    for (unsigned i = 0; i < 6u; i++) {
        if (c54x_run(&split, 1) != 1) {
            fprintf(stderr, "RPTB split run stopped at iteration %u\n", i);
            return 1;
        }
    }
    if (batch.pc != split.pc || batch.brc != split.brc ||
        batch.rptb_active != split.rptb_active || batch.st1 != split.st1 ||
        batch.cycles != split.cycles || batch.insn_count != split.insn_count ||
        batch.pc != 0x0102u || batch.rptb_active ||
        (batch.st1 & ST1_BRAF)) {
        fprintf(stderr,
                "RPTB split/batch mismatch pc=%04x/%04x brc=%04x/%04x "
                "active=%d/%d st1=%04x/%04x cycles=%llu/%llu insn=%llu/%llu\n",
                (uint16_t)batch.pc, (uint16_t)split.pc, batch.brc, split.brc,
                batch.rptb_active, split.rptb_active, batch.st1, split.st1,
                (unsigned long long)batch.cycles,
                (unsigned long long)split.cycles,
                (unsigned long long)batch.insn_count,
                (unsigned long long)split.insn_count);
        return 1;
    }

    memset(&irq, 0, sizeof irq);
    irq.prog[0x0100u] = 0x0000u; /* NOP inside the block body */
    irq.prog[0x0101u] = 0x0000u;
    irq.pc = 0x0100u;
    irq.sp = 0x2000u;
    irq.rsa = 0x0100u;
    irq.rea = 0x0101u;
    irq.brc = 2u;
    irq.st1 = ST1_BRAF;
    irq.rptb_active = true;
    irq.imr = (uint16_t)(1u << 2);
    irq.no_xpc = true;
    irq.blob_loaded = true;
    irq.running = true;
    if (c54x_run(&irq, 1) != 1 || irq.pc != 0x0101u ||
        !irq.rptb_active || irq.brc != 2u) {
        fprintf(stderr, "RPTB pre-interrupt state mismatch pc=%04x brc=%04x active=%d\n",
                (uint16_t)irq.pc, irq.brc, irq.rptb_active);
        return 1;
    }
    c54x_interrupt_ex(&irq, 18, 2);
    if (irq.pc != 0x0048u || irq.sp != 0x1fffu ||
        irq.data[0x1fffu] != 0x0101u || !irq.rptb_active ||
        irq.rsa != 0x0100u || irq.rea != 0x0101u || irq.brc != 2u ||
        (irq.ifr & (1u << 2)) != 0u) {
        fprintf(stderr,
                "RPTB interrupt did not preserve context pc=%04x sp=%04x ret=%04x "
                "rsa=%04x rea=%04x brc=%04x active=%d ifr=%04x\n",
                (uint16_t)irq.pc, irq.sp, irq.data[0x1fffu], irq.rsa, irq.rea,
                irq.brc, irq.rptb_active, irq.ifr);
        return 1;
    }
    return 0;
}

#include "test_c54x_rf_transport_contracts.c"
/* SPRU172C defines the four-bit SHFT operand as unsigned (0..15), unlike the
 * signed five-bit SHIFT operand used by the one-word accumulator forms.  The
 * live 5110 traffic transition executes F348 at DSP PC 0x4aab to form the
 * local-response status word 0x0105 from B=5 and #1 SHFT 8. */
static int long_immediate_unsigned_shft_test(void)
{
    static const struct {
        uint16_t op;
        int64_t want_a;
        int64_t want_b;
        const char *name;
    } cases[] = {
        { 0xf248u, 0x0105, 0x0005, "OR #1,8,B,A" },
        { 0xf348u, 0x2222, 0x0105, "OR #1,8,B,B" },
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        C54xState s;

        memset(&s, 0, sizeof s);
        s.prog[0x0100u] = cases[i].op;
        s.prog[0x0101u] = 0x0001u;
        s.pc = 0x0100u;
        s.a = 0x2222;
        s.b = 0x0005;
        s.blob_loaded = true;
        s.running = true;

        if (c54x_run(&s, 1) != 1 || s.pc != 0x0102u ||
            s.a != cases[i].want_a || s.b != cases[i].want_b) {
            fprintf(stderr,
                    "%s unsigned-SHFT mismatch pc=%04x A=%010llx B=%010llx\n",
                    cases[i].name, (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL));
            return 1;
        }
    }
    return 0;
}


/* The 5110 vec20 helper saves MMR 0x0e..0x1c with AR0 as the walking
 * pointer, then restores them in reverse.  On the POPD which targets
 * MMR_AR0 itself, the *AR0- address-generation result must remain the walk
 * pointer; otherwise the popped AR0 value redirects the remaining restores
 * into arbitrary data memory and leaves AR1 corrupted. */
static int popd_self_alias_context_restore_test(void)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    s.pc = 0x0100u;
    s.sp = 0x3000u;
    s.ar[0] = 0x2345u;
    s.ar[1] = 0x3333u;
    s.ar[2] = 0x4444u;
    s.ar[3] = 0x5555u;
    s.ar[4] = 0x6666u;
    s.ar[5] = 0x7777u;
    s.ar[6] = 0x8888u;
    s.ar[7] = 0x9999u;
    s.t = 0x1111u;
    s.trn = 0x2222u;
    s.bk = 0xaaaau;
    s.brc = 0xbbbbu;
    s.rsa = 0xccccu;
    s.rea = 0xddddu;
    s.blob_loaded = true;
    s.running = true;

    s.prog[0x0100u] = 0x4a10u; /* PSHM AR0 */
    if (c54x_run(&s, 1) != 1 || s.sp != 0x2fffu) {
        fprintf(stderr, "context save did not preserve foreground AR0\n");
        return 1;
    }

    s.ar[0] = 0x000eu;
    s.pc = 0x0110u;
    s.prog[0x0110u] = 0xf070u; /* RPT #0x0e */
    s.prog[0x0111u] = 0x000eu;
    s.prog[0x0112u] = 0x4b90u; /* PSHD *AR0+ */
    if (c54x_run(&s, 16) != 16 || s.sp != 0x2ff0u ||
        s.ar[0] != 0x001du) {
        fprintf(stderr,
                "MMR context save walk mismatch pc=%04x sp=%04x ar0=%04x\n",
                (uint16_t)s.pc, s.sp, s.ar[0]);
        return 1;
    }

    s.t = s.trn = 0u;
    for (unsigned i = 1; i < 8u; i++)
        s.ar[i] = 0u;
    s.bk = s.brc = s.rsa = s.rea = 0u;
    s.ar[0] = 0x001cu;
    s.pc = 0x0120u;
    s.prog[0x0120u] = 0xf070u; /* RPT #0x0e */
    s.prog[0x0121u] = 0x000eu;
    s.prog[0x0122u] = 0x8b88u; /* POPD *AR0- */
    if (c54x_run(&s, 16) != 16 || s.sp != 0x2fffu ||
        s.ar[0] != 0x000du || s.t != 0x1111u || s.trn != 0x2222u ||
        s.ar[1] != 0x3333u || s.ar[2] != 0x4444u ||
        s.ar[3] != 0x5555u || s.ar[4] != 0x6666u ||
        s.ar[5] != 0x7777u || s.ar[6] != 0x8888u ||
        s.ar[7] != 0x9999u || s.bk != 0xaaaau ||
        s.brc != 0xbbbbu || s.rsa != 0xccccu || s.rea != 0xddddu) {
        fprintf(stderr,
                "MMR context restore mismatch pc=%04x sp=%04x "
                "ar0=%04x ar1=%04x ar2=%04x t=%04x trn=%04x "
                "bk=%04x brc=%04x rsa=%04x rea=%04x\n",
                (uint16_t)s.pc, s.sp, s.ar[0], s.ar[1], s.ar[2], s.t,
                s.trn, s.bk, s.brc, s.rsa, s.rea);
        return 1;
    }

    s.pc = 0x0130u;
    s.prog[0x0130u] = 0x8a10u; /* POPM AR0 */
    if (c54x_run(&s, 1) != 1 || s.sp != 0x3000u ||
        s.ar[0] != 0x2345u) {
        fprintf(stderr, "foreground AR0 restore mismatch sp=%04x ar0=%04x\n",
                s.sp, s.ar[0]);
        return 1;
    }
    return 0;
}

/* SPRU131G's 8-point FFT example starts at AR2=0x0060 with AR0=0x0008
 * and visits 60,68,64,6c,62,6a,66,6e.  Exercise the production Smem decoder
 * through MVKD for both +0B and -0B so a flat-add regression cannot pass. */
static int reverse_carry_addressing_test(void)
{
    static const uint16_t plus_addr[] = {
        0x0060u, 0x0068u, 0x0064u, 0x006cu,
        0x0062u, 0x006au, 0x0066u, 0x006eu,
    };
    static const uint16_t plus_after[] = {
        0x0068u, 0x0064u, 0x006cu, 0x0062u,
        0x006au, 0x0066u, 0x006eu, 0x0061u,
    };
    static const uint16_t minus_addr[] = {
        0x0061u, 0x006eu, 0x0066u, 0x006au,
        0x0062u, 0x006cu, 0x0064u, 0x0068u,
    };
    static const uint16_t minus_after[] = {
        0x006eu, 0x0066u, 0x006au, 0x0062u,
        0x006cu, 0x0064u, 0x0068u, 0x0060u,
    };
    C54xState *s = c54x_init();
    if (!s)
        return 1;

    s->ar[0] = 0x0008u;
    s->ar[2] = 0x0060u;
    s->data[0x0200] = 0x5aa5u;
    s->pc = 0x0100u;
    s->blob_loaded = true;
    s->running = true;
    for (unsigned i = 0; i < 8u; ++i) {
        s->prog[0x0100u + i * 2u] = 0x70bau; /* MVKD 0x0200,*AR2+0B */
        s->prog[0x0101u + i * 2u] = 0x0200u;
        if (c54x_run(s, 1) != 1 || s->ar[2] != plus_after[i] ||
            s->data[plus_addr[i]] != 0x5aa5u) {
            fprintf(stderr,
                    "reverse-carry +0B mismatch i=%u PC=%04x AR2=%04x data[%04x]=%04x\n",
                    i, (uint16_t)s->pc, s->ar[2], plus_addr[i],
                    s->data[plus_addr[i]]);
            free(s);
            return 1;
        }
    }

    s->data[0x0200] = 0xa55au;
    for (unsigned i = 0; i < 8u; ++i) {
        s->prog[0x0110u + i * 2u] = 0x70a2u; /* MVKD 0x0200,*AR2-0B */
        s->prog[0x0111u + i * 2u] = 0x0200u;
        if (c54x_run(s, 1) != 1 || s->ar[2] != minus_after[i] ||
            s->data[minus_addr[i]] != 0xa55au) {
            fprintf(stderr,
                    "reverse-carry -0B mismatch i=%u PC=%04x AR2=%04x data[%04x]=%04x\n",
                    i, (uint16_t)s->pc, s->ar[2], minus_addr[i],
                    s->data[minus_addr[i]]);
            free(s);
            return 1;
        }
    }
    free(s);
    return 0;
}

static int memory_access_contract_case(int observers)
{
    C54xState *s;
    uint16_t api[C54X_API_SIZE];
    DataWriteCapture capture = { 0 };
    ApiWriteCapture api_capture = { 0 };
    static const struct {
        uint16_t addr;
        uint16_t value;
        int api;
    } reads[] = {
        { 0x005Fu, 0x0000u, 0 }, /* MMR boundary: never a plain DARAM read. */
        { 0x0060u, 0x6060u, 0 },
        { 0x07FFu, 0x07FFu, 0 },
        { 0x0800u, 0xA800u, 1 }, /* API/DARAM window lower edge. */
        { 0x27FFu, 0xA7FFu, 1 }, /* API/DARAM window upper edge. */
        { 0x2800u, 0x2800u, 0 },
        { 0x3FB0u, 0x3FB0u, 0 },
        { 0x4000u, 0x4000u, 0 },
        { 0x585Fu, 0x585Fu, 0 },
        { 0x8A44u, 0x8A44u, 0 },
        { 0xE000u, 0xE000u, 0 },
    };

    if (clearenv() != 0)
        return 1;
    if (observers && setenv("DSP54_DIAG_MEMORY", "1", 1) != 0)
        return 1;

    memset(api, 0, sizeof api);
    s = c54x_init();
    if (!s)
        return 1;
    c54x_set_api_ram(s, api);
    c54x_set_data_write_cb(s, capture_data_write, &capture);
    s->api_write_cb = capture_api_write;
    s->api_write_cb_opaque = &api_capture;
    s->timer_enabled = 1;
    s->data[PRD_ADDR] = 0x1234u;
    s->data[TIM_ADDR] = 0x5678u;

    for (unsigned i = 0; i < sizeof reads / sizeof reads[0]; i++) {
        if (reads[i].api)
            api[reads[i].addr - C54X_API_BASE] = reads[i].value;
        else
            s->data[reads[i].addr] = reads[i].value;
        if (c54x_test_data_load(s, reads[i].addr) != reads[i].value) {
            fprintf(stderr, "memory read boundary mismatch observer=%d addr=%04x\n",
                    observers, reads[i].addr);
            free(s);
            return 1;
        }
    }

    /* Ordinary writes must preserve old-value ordering and notify exactly
     * once, including same-value stores. */
    s->data[0x0060u] = 0x1111u;
    c54x_test_data_store(s, 0x0060u, 0x2222u);
    c54x_test_data_store(s, 0x2800u, 0x3333u);
    c54x_test_data_store(s, 0x2800u, 0x3333u);
    c54x_test_data_store(s, 0x9008u, 0x4444u);
    if (capture.count != 4u ||
        capture.events[0].addr != 0x0060u ||
        capture.events[0].old_val != 0x1111u ||
        capture.events[0].new_val != 0x2222u ||
        capture.events[1].addr != 0x2800u ||
        capture.events[1].old_val != 0x2800u ||
        capture.events[1].new_val != 0x3333u ||
        capture.events[2].old_val != 0x3333u ||
        capture.events[2].new_val != 0x3333u ||
        capture.events[3].addr != 0x9008u ||
        capture.events[3].old_val != 0x0000u ||
        capture.events[3].new_val != 0x4444u) {
        fprintf(stderr, "ordinary write callback ordering mismatch observer=%d count=%u "
                "e0=%04x/%04x/%04x e1=%04x/%04x/%04x e2=%04x/%04x/%04x e3=%04x/%04x/%04x\n",
                observers, capture.count,
                capture.events[0].addr, capture.events[0].old_val, capture.events[0].new_val,
                capture.events[1].addr, capture.events[1].old_val, capture.events[1].new_val,
                capture.events[2].addr, capture.events[2].old_val, capture.events[2].new_val,
                capture.events[3].addr, capture.events[3].old_val, capture.events[3].new_val);
        free(s);
        return 1;
    }

    /* The DROM LUT column is a read-only hardware surface: the write is
     * swallowed before the callback, while a neighboring ordinary DROM word
     * remains writable. */
    s->data[0x9007u] = 0x5555u;
    c54x_test_data_store(s, 0x9007u, 0x6666u);
    if (s->data[0x9007u] != 0x5555u || capture.count != 5u ||
        capture.events[4].addr != 0x9007u ||
        capture.events[4].old_val != 0x5555u ||
        capture.events[4].new_val != 0x6666u) {
        fprintf(stderr, "DROM drop/callback contract mismatch observer=%d value=%04x count=%u\n",
                observers, s->data[0x9007u], capture.count);
        free(s);
        return 1;
    }

    /* API writes retain the shared-memory callbacks and never enter the plain
     * DARAM fast path. */
    c54x_test_data_store(s, 0x0800u, 0x7777u);
    if (api[0] != 0x7777u || api_capture.count != 1u ||
        api_capture.last_woff != 0x0000u || api_capture.last_val != 0x7777u ||
        capture.count != 6u || capture.events[5].addr != 0x0800u ||
        capture.events[5].old_val != 0xA800u ||
        capture.events[5].new_val != 0x7777u) {
        fprintf(stderr, "API callback contract mismatch observer=%d\n",
                observers);
        free(s);
        return 1;
    }

    /* MMR/peripheral dispatch remains on the slow path even when no memory
     * observer is active.  Check timer reload and SPC callback behavior. */
    s->data[TCR_ADDR] = 0;
    s->timer_psc = 0;
    c54x_test_data_store(s, TCR_ADDR, (uint16_t)(TCR_TRB | 3u));
    if (s->data[TIM_ADDR] != 0x1234u || s->timer_psc != 3u) {
        fprintf(stderr, "timer MMR dispatch mismatch observer=%d\n", observers);
        free(s);
        return 1;
    }
    mfi_write_count = 0;
    mfi_write_mmr = 0;
    mfi_write_val = 0;
    g_c54x_spc_write_cb = capture_mfi_write;
    c54x_test_data_store(s, 0x0022u, 0xC123u);
    g_c54x_spc_write_cb = NULL;
    if (mfi_write_count != 1u || mfi_write_mmr != 0x0022u ||
        mfi_write_val != 0xC123u || s->data[0x0022u] != 0xC123u) {
        fprintf(stderr, "SPC dispatch mismatch observer=%d\n", observers);
        free(s);
        return 1;
    }

    free(s);
    return 0;
}

static int memory_access_contract_test(void)
{
    pid_t pid;
    int status;

    /* Each child gets a fresh process-stable observer mask: first the quiet
     * direct path, then an explicitly enabled observer fallback. */
    for (int observers = 0; observers <= 1; observers++) {
        pid = fork();
        if (pid < 0)
            return 1;
        if (pid == 0)
            _exit(memory_access_contract_case(observers));
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "memory access contract child failed observer=%d\n",
                    observers);
            return 1;
        }
    }
    return 0;
}

static int data_write_interest_bitmap_case(void)
{
    C54xState *s;
    uint16_t api[C54X_API_SIZE];
    uint64_t bitmap[UINT16_MAX / 64u + 1u];
    DataWriteCapture capture = { 0 };

    memset(api, 0, sizeof api);
    memset(bitmap, 0, sizeof bitmap);
    /* Admit one ordinary DARAM cell, one API-window cell, and one MMR slow
     * path.  Every other address must update architecturally but skip the
     * indirect data observer and its old-value read. */
    bitmap[0x0060u >> 6] |= UINT64_C(1) << (0x0060u & 63u);
    bitmap[0x0800u >> 6] |= UINT64_C(1) << (0x0800u & 63u);
    bitmap[TCR_ADDR >> 6] |= UINT64_C(1) << (TCR_ADDR & 63u);

    s = c54x_init();
    if (!s)
        return 1;
    c54x_set_api_ram(s, api);
    c54x_set_data_write_cb(s, capture_data_write, &capture);
    c54x_set_data_write_interest(s, bitmap);

    s->data[0x0060u] = 0x1111u;
    c54x_test_data_store(s, 0x0061u, 0xAAAAu); /* filtered ordinary */
    c54x_test_data_store(s, 0x0060u, 0x2222u); /* admitted ordinary */
    api[0] = 0x3333u;
    c54x_test_data_store(s, 0x0801u, 0xBBBBu); /* filtered API */
    c54x_test_data_store(s, 0x0800u, 0x4444u); /* admitted API */
    c54x_test_data_store(s, TCR_ADDR, (uint16_t)(TCR_TRB | 3u)); /* admitted slow */
    if (capture.count != 3u ||
        capture.events[0].addr != 0x0060u ||
        capture.events[0].old_val != 0x1111u ||
        capture.events[0].new_val != 0x2222u ||
        capture.events[1].addr != 0x0800u ||
        capture.events[1].old_val != 0x3333u ||
        capture.events[1].new_val != 0x4444u ||
        capture.events[2].addr != TCR_ADDR ||
        capture.events[2].new_val != (uint16_t)(TCR_TRB | 3u) ||
        api[1] != 0xBBBBu || api[0] != 0x4444u) {
        fprintf(stderr, "data-write interest bitmap admission mismatch count=%u\n",
                capture.count);
        free(s);
        return 1;
    }

    /* c54x_reset() must retain the caller-owned admission pointer just as it
     * retains the callback seam.  A selected post-reset store still arrives. */
    c54x_reset(s);
    c54x_test_data_store(s, 0x0060u, 0x5555u);
    if (capture.count != 4u || capture.events[3].addr != 0x0060u ||
        capture.events[3].new_val != 0x5555u) {
        fprintf(stderr, "data-write interest pointer lost across reset\n");
        free(s);
        return 1;
    }

    /* NULL restores the generic callback-on-every-store contract. */
    c54x_set_data_write_interest(s, NULL);
    c54x_test_data_store(s, 0x0061u, 0x6666u);
    if (capture.count != 5u || capture.events[4].addr != 0x0061u) {
        fprintf(stderr, "NULL data-write interest did not restore all-store callback\n");
        free(s);
        return 1;
    }
    free(s);
    return 0;
}

static int data_write_interest_bitmap_test(void)
{
    pid_t pid = fork();
    int status;
    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(data_write_interest_bitmap_case());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "data-write interest bitmap child failed\n");
        return 1;
    }
    return 0;
}

static int serial_control_contract_test(void)
{
    static const uint8_t image[2] = { 0, 0 };
    Dsp54 *d = dsp54_create(image, sizeof image);

    if (!d)
        return 1;
    dsp54_test_data_store(d, SPC0_ADDR, 0xC008u);
    if (dsp54_serial_control(d, 0u) != 0xC008u ||
        dsp54_serial_rx_enabled(d, 0u)) {
        fprintf(stderr, "SPC0 reset-state contract mismatch\n");
        dsp54_destroy(d);
        return 1;
    }
    dsp54_test_data_store(d, SPC0_ADDR, 0xC0C8u);
    if (dsp54_serial_control(d, 0u) != 0xC0C8u ||
        !dsp54_serial_rx_enabled(d, 0u) ||
        dsp54_serial_control(d, 2u) != 0u) {
        fprintf(stderr, "SPC0 enabled-state contract mismatch\n");
        dsp54_destroy(d);
        return 1;
    }
    dsp54_destroy(d);
    return 0;
}


static int memory_trace_sched_child(void)
{
    C54xState *s;

    s = c54x_init();
    if (!s)
        return 5;
    s->insn_count = 240000001u;
    s->pc = 0x0100u;
    s->data[0x0910u] = 0x1111u;
    c54x_test_data_store(s, 0x0910u, 0x2222u);
    if (s->data[0x0910u] != 0x2222u)
        return 6;
    free(s);
    return 0;
}

static int memory_trace_control_test(void)
{
    for (int enabled = 0; enabled <= 1; enabled++) {
        int output[2];
        char log[512];
        ssize_t n;
        pid_t pid;
        int status;

        if (pipe(output) != 0)
            return 1;
        pid = fork();
        if (pid < 0) {
            close(output[0]);
            close(output[1]);
            return 1;
        }
        if (pid == 0) {
            close(output[0]);
            if (dup2(output[1], STDERR_FILENO) < 0)
                _exit(2);
            close(output[1]);
            if (clearenv() != 0)
                _exit(3);
            if (enabled && setenv("DSP54_SCHEDTABLE", "1", 1) != 0)
                _exit(4);
            execl("/proc/self/exe", "dct3_test_c54x_rf_transport",
                  "--memory-trace-child", (char *)NULL);
            _exit(7);
        }
        close(output[1]);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            close(output[0]);
            fprintf(stderr, "memory trace cache child failed enabled=%d\n",
                    enabled);
            return 1;
        }
        n = read(output[0], log, sizeof log - 1u);
        close(output[0]);
        if (n < 0)
            return 1;
        log[n] = '\0';
        if ((strstr(log, "SCHEDTABLE #") != NULL) != (enabled != 0)) {
            fprintf(stderr,
                    "memory trace cache marker mismatch enabled=%d log=%s\n",
                    enabled, log);
            return 1;
        }
    }
    return 0;
}

static int runloop_snapshot_child(int enabled, const char *path)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    unsetenv("C54X_SNAPSHOT");
    unsetenv("C54X_SNAPPC");
    unsetenv("C54X_SNAPAFTER");
    unsetenv("C54X_SNAPSTOP");
    if (enabled) {
        if (setenv("C54X_SNAPSHOT", path, 1) != 0 ||
            setenv("C54X_SNAPPC", "0x0100", 1) != 0 ||
            setenv("C54X_SNAPSTOP", "1", 1) != 0)
            _exit(2);
    }

    s.prog[0x0100u] = 0x0000u;
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0)
        _exit(3);
    _exit(!enabled && access(path, F_OK) != 0 ? 0 : 4);
}

static int runloop_debug_control_test(void)
{
    char path[512];
    const char *tmpdir = getenv("TMPDIR");

    if (!tmpdir || !*tmpdir)
        tmpdir = ".";
    snprintf(path, sizeof path, "%s/c54x-run-debug-snapshot-test.bin",
             tmpdir);

    for (int enabled = 0; enabled <= 1; enabled++) {
        pid_t pid;
        int status;

        unlink(path);
        pid = fork();
        if (pid < 0)
            return 1;
        if (pid == 0) {
            execl("/proc/self/exe", "dct3_test_c54x_rf_transport",
                  "--runloop-debug-child", enabled ? "1" : "0", path,
                  (char *)NULL);
            _exit(7);
        }
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "run-loop debug cache test failed enabled=%d\n",
                    enabled);
            unlink(path);
            return 1;
        }
        if (enabled && access(path, F_OK) != 0) {
            fprintf(stderr, "snapshot marker missing for enabled run-loop control\n");
            return 1;
        }
    }
    unlink(path);
    return 0;
}

static int exec_trace_bcch4_child(int enabled)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    unsetenv("DSP54_BCCH4");
    if (enabled && setenv("DSP54_BCCH4", "1", 1) != 0)
        _exit(2);

    /* BCCH4 observes this boundary and mutates only a diagnostic cell. */
    s.prog[0x63f3u] = 0x0000u;
    s.pc = 0x63f3u;
    s.data[0x0915u] = 4u;
    s.data[0x091fu] = 30u;
    s.data[0x1836u] = 0x0050u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0)
        _exit(3);
    _exit(s.data[0x091fu] == (enabled ? 5u : 30u) ? 0 : 4);
}

static int exec_trace_control_test(void)
{
    for (int enabled = 0; enabled <= 1; enabled++) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0) {
            execl("/proc/self/exe", "dct3_test_c54x_rf_transport",
                  "--exec-trace-child", enabled ? "1" : "0", (char *)NULL);
            _exit(7);
        }
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "execution trace cache test failed enabled=%d\n",
                    enabled);
            return 1;
        }
    }
    return 0;
}

/* Quiet vs enabled subprocess checks preserve process-cached AR/MOD output. */
static void mod_audit_child(int enabled)
{
    C54xState *s;

    if (clearenv() != 0)
        _exit(2);
    if (enabled && setenv("DSP54_MODAUDIT", "1", 1) != 0)
        _exit(3);

    s = c54x_init();
    if (!s)
        _exit(4);
    /* MVKD #0x0200,*AR2+0B exercises resolve_smem's real modifier path. */
    s->prog[0x0100u] = 0x70bau;
    s->prog[0x0101u] = 0x0200u;
    s->ar[0] = 0x0008u;
    s->ar[2] = 0x0060u;
    s->pc = 0x0100u;
    s->blob_loaded = true;
    s->running = true;
    if (c54x_run(s, 1) != 1 || s->ar[2] != 0x0068u)
        _exit(5);
    free(s);
    _exit(0);
}

static int mod_audit_control_test(void)
{
    for (int enabled = 0; enabled <= 1; enabled++) {
        int output[2];
        char log[4096];
        char drain[512];
        ssize_t n = 0;
        ssize_t got;
        pid_t pid;
        int status;

        if (pipe(output) != 0)
            return 1;
        pid = fork();
        if (pid < 0) {
            close(output[0]);
            close(output[1]);
            return 1;
        }
        if (pid == 0) {
            close(output[0]);
            if (dup2(output[1], STDERR_FILENO) < 0)
                _exit(2);
            close(output[1]);
            execl("/proc/self/exe", "dct3_test_c54x_rf_transport",
                  "--mod-audit-child", enabled ? "1" : "0", (char *)NULL);
            _exit(7);
        }
        close(output[1]);
        while ((got = read(output[0],
                           n < (ssize_t)sizeof log - 1 ? log + n : drain,
                           n < (ssize_t)sizeof log - 1
                               ? sizeof log - 1u - (size_t)n
                               : sizeof drain)) > 0) {
            if (n < (ssize_t)sizeof log - 1)
                n += got;
        }
        close(output[0]);
        if (got < 0)
            n = -1;
        if (n >= 0)
            log[(size_t)n] = '\0';
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0 || n < 0) {
            fprintf(stderr,
                    "MOD audit child failed enabled=%d status=%d exit=%d n=%zd log=%s\n",
                    enabled, status,
                    WIFEXITED(status) ? WEXITSTATUS(status) : -1,
                    n, n >= 0 ? log : "<read-error>");
            return 1;
        }
        if (!enabled && (strstr(log, "AR-FIRSTUSE") ||
                         strstr(log, "MOD-FIRSTHIT") ||
                         strstr(log, "MOD-MISMATCH") ||
                         strstr(log, "CIRCAUDIT"))) {
            fprintf(stderr, "quiet MOD audit emitted diagnostics: %s\n", log);
            return 1;
        }
        if (enabled && (!strstr(log, "AR-FIRSTUSE") ||
                        !strstr(log, "MOD-FIRSTHIT"))) {
            fprintf(stderr, "enabled MOD audit lost compatibility output: %s\n", log);
            return 1;
        }
    }
    return 0;
}

static uint16_t pattern_word(uint32_t n)
{
    uint16_t value = (uint16_t)(0x1357u + n * 0x9e37u);
    return (uint16_t)(value ^ ((n & 1u) ? 0x8000u : 0u));
}

static uint16_t pattern_port_read(uint16_t pa, uint16_t pc)
{
    if (pa != 0x0027u || pc != 0x0100u) {
        fprintf(stderr, "unexpected PORTR pa=%04x pc=%04x\n", pa, pc);
        return 0;
    }
    return pattern_word(source_seq++);
}

/* Independent reference for the native p3C/p39 block-code contract.  The
 * explicit oracle keeps the expected GSM bytes visible; the transaction
 * state machine is exercised separately below so this remains a genuine
 * cross-check rather than a helper tested only against itself. */
static void tx_lane_write(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                          uint16_t addr, uint16_t value)
{
    unsigned index = (unsigned)(addr - 0x0284u);
    cobba_rf_tx_lanes_data_write(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer, addr, current[index], value);
    current[index] = value;
}

/* Ordinary P39 arms are one lane of a four-frame SDCCH block.  Keep the
 * fixture's immutable first-write provenance on that same frame lattice so
 * the production collector can reject gaps/duplicates rather than silently
 * treating every arm as lane zero. */
static void tx_lane_set_origin(uint32_t frame)
{
    g_test_rf_state.radio.fn = frame % GSM_FN_MODULUS;
    g_test_rf_state.radio.last_sched_pos = 0u;
    g_test_rf_state.bts.clock.qs =
        (uint64_t)g_test_rf_state.radio.fn * GSM_QS_PER_FRAME;
    g_test_rf_state.bts.clock.cycle =
        g_test_rf_state.bts.clock.qs * GSM_QS_PER_MCU_CYCLE;
}

static const uint16_t tx_lane_pass_order[COBBA_RF_TX_LANE_WORDS] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t tx_lane_second_order[8] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u,
    0x0287u, 0x0286u, 0x0285u, 0x0284u
};

static const uint16_t tx_lane_repack_order[4] = {
    0x028Bu, 0x028Au, 0x0289u, 0x0288u
};

static void tx_lane_feed_pass1(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t values[COBBA_RF_TX_LANE_WORDS])
{
    for (unsigned i = 0; i < COBBA_RF_TX_LANE_WORDS; i++)
        tx_lane_write(current, tx_lane_pass_order[i], values[i]);
}

static void tx_lane_feed_valid(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t first_pass[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t lane[COBBA_RF_TX_LANE_WORDS],
                               const uint16_t repacked[COBBA_RF_TX_LANE_WORDS])
{
    tx_lane_feed_pass1(current, first_pass);
    for (unsigned i = 0; i < 8u; i++) {
        tx_lane_write(current, tx_lane_second_order[i], lane[7u - i]);
    }
    for (unsigned i = 0; i < 4u; i++) {
        unsigned index = (unsigned)(tx_lane_repack_order[i] - 0x0284u);
        tx_lane_write(current, tx_lane_repack_order[i], repacked[index]);
    }
    tx_lane_write(current, 0x0287u, repacked[3]);
    tx_lane_write(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
}

static void tx_lane_feed_invalid_second(uint16_t current[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t first_pass[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t lane[COBBA_RF_TX_LANE_WORDS],
                                        const uint16_t *order,
                                        unsigned count)
{
    tx_lane_feed_pass1(current, first_pass);
    for (unsigned i = 0; i < count; i++) {
        unsigned index = (unsigned)(order[i] - 0x0284u);
        tx_lane_write(current, order[i], lane[index]);
    }
}

static void p39_arm_cb(void *opaque)
{
    unsigned *count = opaque;

    (*count)++;
    cobba_rf_tx_lanes_p39_arm(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
}

static int tx_lane_collector_test(void)
{
    static const uint16_t sabm_first_pass[COBBA_RF_TX_LANES]
                                          [COBBA_RF_TX_LANE_WORDS] = {
        { 0x0001, 0x4014, 0x1450, 0x5141, 0x0500, 0x1004, 0x4045, 0x4141 },
        { 0x0001, 0x0544, 0x4450, 0x1444, 0x0041, 0x4541, 0x0410, 0x5445 },
        { 0x0001, 0x4015, 0x4100, 0x0005, 0x0440, 0x5101, 0x4401, 0x0404 },
        { 0x0000, 0x1400, 0x0105, 0x4104, 0x4004, 0x1010, 0x4051, 0x4100 }
    };
    static const uint16_t sabm_lanes[COBBA_RF_TX_LANES]
                                      [COBBA_RF_TX_LANE_WORDS] = {
        { 0xE141, 0x48CD, 0x1884, 0x0502, 0x516B, 0x1CD0, 0x4A1C, 0x0003 },
        { 0x5465, 0x0C92, 0xC541, 0x00CB, 0x34E4, 0x4450, 0x0FC4, 0x0001 },
        { 0x8C84, 0xC6A9, 0x7301, 0x84C2, 0x022D, 0x4100, 0x4037, 0x0001 },
        { 0xC3A8, 0xE271, 0x1890, 0x4A24, 0x4306, 0x0105, 0x3620, 0x0002 }
    };
    static const uint16_t sabm_repacked[COBBA_RF_TX_LANES]
                                          [COBBA_RF_TX_LANE_WORDS] = {
        { 0xE141, 0x48CD, 0x1884, 0x1102, 0x45AC, 0x7341, 0x2870, 0x000D },
        { 0x5465, 0x0C92, 0xC541, 0x00CB, 0xD390, 0x1140, 0x3F11, 0x0004 },
        { 0x8C84, 0xC6A9, 0x7301, 0x10C2, 0x08B6, 0x0C00, 0x00DF, 0x0005 },
        { 0xC3A8, 0xE271, 0x1890, 0x2824, 0x0C19, 0x8C9D, 0xD880, 0x0008 }
    };
    static const uint16_t p39_words[12] = {
        0x3F01, 0x0549, 0x0008, 0xF000, 0xFF00, 0x23FE,
        0x2908, 0x1080, 0x0000, 0x0000, 0x2B10, 0x0F2B
    };
    uint16_t current[COBBA_RF_TX_LANE_WORDS] = { 0 };
    uint16_t got[COBBA_RF_TX_LANE_WORDS];
    CobbaRfTxLaneRecord record;
    uint16_t readback[3] = { 0, 0, 0 };
    uint8_t parity[5] = { 0, 0, 0, 0, 0 };
    unsigned arm_count = 0;

    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, got) || cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "lane collector exposed an empty block\n");
        return 1;
    }

    /* Exercise the optional callback composition explicitly.  Production
     * leaves this hook unbound because P39 does not expose the private lane
     * payload; the fourteen-word RX shape must not invoke it either. */
    if (!mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 12u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 1u) {
        fprintf(stderr, "p39 callback did not arm the TX collector\n");
        return 1;
    }
    /* A complete 12-word p39 code transaction can be a non-TX use of the
     * shared accelerator.  It may arm an epoch without producing DARAM
     * lanes; the next complete transaction must replace that empty active
     * epoch without disturbing the address-level collector contract. */
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) ||
        !mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 12u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 2u || cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "empty p39 epoch was not cleanly replaced\n");
        return 1;
    }
    for (unsigned i = 0; i < COBBA_RF_TX_LANES; i++)
    {
        tx_lane_set_origin(100u + i);
        tx_lane_feed_valid(current, sabm_first_pass[i], sabm_lanes[i],
                           sabm_repacked[i]);
        if (!cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, got) ||
            memcmp(got, sabm_lanes[i], sizeof got) != 0 ||
            cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 ||
            record.generation != 2u || record.lane != i ||
            record.phase != i || record.p39_words != 12u ||
            memcmp(record.words, sabm_lanes[i], sizeof record.words) != 0 ||
            cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
            fprintf(stderr, "lane publication did not preserve ordered B0 lane %u\n", i);
            return 1;
        }
    }

    /* A duplicate ready edge is not a second lane: after publication the
     * collector requires a complete new pass. */
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 3u) {
        fprintf(stderr, "duplicate-ready setup did not publish lane 0\n");
        return 1;
    }
    tx_lane_write(current, 0x0287u, (uint16_t)(current[3] | 0x0600u));
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL) || cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "duplicate ready edge was accepted\n");
        return 1;
    }

    /* Sparse and reordered second passes are rejected before the repack
     * prefix, so a stale 0x0287 OR cannot manufacture a lane. */
    static const uint16_t sparse_order[6] = {
        0x028Au, 0x0289u, 0x0288u, 0x0287u, 0x0286u, 0x0285u
    };
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_invalid_second(current, sabm_first_pass[0], sabm_lanes[0],
                                sparse_order, 6u);
    tx_lane_write(current, 0x028Bu, sabm_repacked[0][7]);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "sparse second pass was accepted\n");
        return 1;
    }
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    static const uint16_t reordered_order[7] = {
        0x028A, 0x0288, 0x0289, 0x0287, 0x0286, 0x0285, 0x0284
    };
    tx_lane_feed_invalid_second(current, sabm_first_pass[0], sabm_lanes[0],
                                reordered_order, 7u);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "reordered second pass was accepted\n");
        return 1;
    }

    /* A fourteen-word RX p39 transfer does not invoke the arm callback and
     * therefore cannot make the following DARAM writes visible. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (mad2_dsp_c54x_p39_unit_transaction_with_cb(
            p39_words, 14u, readback, parity, 0, p39_arm_cb, &arm_count) ||
        arm_count != 2u) {
        fprintf(stderr, "fourteen-word RX p39 transfer armed TX collector\n");
        return 1;
    }
    tx_lane_write(current, 0x028Bu, sabm_lanes[0][7]);
    if (cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "RX-shaped traffic reached the lane queue\n");
        return 1;
    }

    /* A new p39 generation replaces only the active partial lane; already
     * published lanes retain their generation and remain FIFO-visible. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[1], sabm_lanes[1],
                       sabm_repacked[1]);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 1u ||
        record.lane != 0u || memcmp(record.words, sabm_lanes[0],
                                     sizeof record.words) != 0 ||
        cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 || record.generation != 2u ||
        record.lane != 0u || memcmp(record.words, sabm_lanes[1],
                                     sizeof record.words) != 0) {
        fprintf(stderr, "generation replacement discarded queued lanes\n");
        return 1;
    }
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 0 ||
        cobba_rf_tx_lanes_ready(&g_test_rf_state.radio, NULL)) {
        fprintf(stderr, "collector reset leaked a published lane\n");
        return 1;
    }

    /* Four complete generations fill the bounded lane queue.  The next
     * publication is dropped visibly without overwriting generation 1. */
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    memset(current, 0, sizeof current);
    for (unsigned generation = 0; generation < COBBA_RF_TX_RECORDS / COBBA_RF_TX_LANES;
         generation++) {
        cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
        for (unsigned lane = 0; lane < COBBA_RF_TX_LANES; lane++) {
            tx_lane_set_origin(200u + generation * COBBA_RF_TX_LANES + lane);
            tx_lane_feed_valid(current, sabm_first_pass[lane],
                               sabm_lanes[lane], sabm_repacked[lane]);
        }
    }
    if (cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "queue overflow occurred before capacity was filled\n");
        return 1;
    }
    cobba_rf_tx_lanes_begin_block(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    tx_lane_feed_valid(current, sabm_first_pass[0], sabm_lanes[0],
                       sabm_repacked[0]);
    if (!cobba_rf_tx_lanes_overflow(&g_test_rf_state.radio)) {
        fprintf(stderr, "lane queue overflow was not visible\n");
        return 1;
    }
    for (unsigned i = 0; i < COBBA_RF_TX_RECORDS; i++) {
        if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 1 ||
            record.generation != (uint64_t)(i / COBBA_RF_TX_LANES) + 1u ||
            record.lane != (uint8_t)(i % COBBA_RF_TX_LANES)) {
            fprintf(stderr, "lane FIFO was overwritten at entry %u\n", i);
            return 1;
        }
    }
    if (cobba_rf_tx_lanes_pop(&g_test_rf_state.radio, &g_test_rf_state.observer, &record) != 0) {
        fprintf(stderr, "lane FIFO retained an overflow publication\n");
        return 1;
    }
    cobba_rf_tx_lanes_reset(&g_test_rf_state.bts, &g_test_rf_state.radio, &g_test_rf_state.observer);
    return 0;
}

static int gain_amplitude_child(void)
{
    CobbaRfContractState state;
    int pre = 0, post, abs_pre, abs_post;
    unsigned pre_pos = 0;

    /* This child has a fresh RF singleton, so the transport-pattern setup used
     * by the parent cannot hide the real scheduled-burst amplitude path. */
    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    setenv("DSP54_RF_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "0", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_AMP", "32767", 1);

    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_contract_state(&rf_owner, &state);
    if (state.agc_settled) {
        fprintf(stderr, "AGC settled before validated SCH handoff\n");
        return 1;
    }
    cobba_rf_set_rx_enabled(&rf_owner, 1);

    /* Unarmed SCH at frame 1: find a non-zero waveform sample while retaining
     * its air position so the aligned case can compare the same wave_pos. */
    cobba_rf_sync_advance(&rf_owner, 5000u + 56u);
    for (unsigned pos = 56u; pos < 592u; pos++) {
        pre = (int16_t)cobba_rf_sample(&rf_owner, 1u);
        if (pre) {
            pre_pos = pos;
            break;
        }
    }
    if (!pre) {
        fprintf(stderr, "unarmed scheduled burst had no non-zero sample\n");
        return 1;
    }

    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_align_sch(&rf_owner);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled || !state.sch_capture_armed) {
        fprintf(stderr, "validated SCH handoff did not settle gain\n");
        return 1;
    }

    /* Aligned SCH begins at position 0 with a 56-word leading margin.  Read
     * through the matching position so wave_pos equals the unarmed sample. */
    for (unsigned n = 0; n < 56u + pre_pos; n++)
        (void)cobba_rf_sample(&rf_owner, 1u);
    post = (int16_t)cobba_rf_sample(&rf_owner, 1u);
    if (!post) {
        fprintf(stderr, "settled scheduled sample unexpectedly zero\n");
        return 1;
    }
    abs_pre = pre < 0 ? -pre : pre;
    abs_post = post < 0 ? -post : post;
    if (abs_pre < abs_post * 3 || abs_pre > abs_post * 5) {
        fprintf(stderr, "quarter-gain mismatch pre=%d post=%d\n", pre, post);
        return 1;
    }

    /* p03 closes a FIFO transaction, not the modelled settled analog gain
     * state (the exact PLUSSA/COBBA control register remains unresolved). */
    cobba_rf_set_rx_enabled(&rf_owner, 0);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled) {
        fprintf(stderr, "p03 close incorrectly cleared settled gain\n");
        return 1;
    }
    /* Retuning invalidates acquisition lock, not the settled analog gain or
     * an already armed capture. Pin both halves of that ownership contract. */
    int capture_armed_before = state.sch_capture_armed;
    g_test_rf_state.bts_locked = 1;
    g_test_rf_state.radio.acquisition.detector_synced = 1;
    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_contract_state(&rf_owner, &state);
    if (!state.agc_settled || state.sch_capture_armed != capture_armed_before) {
        fprintf(stderr, "acquisition reset discarded retained RF gain/capture state\n");
        return 1;
    }
    if (g_test_rf_state.bts_locked ||
        g_test_rf_state.radio.acquisition.detector_synced) {
        fprintf(stderr, "acquisition reset retained stale RF lock\n");
        return 1;
    }
    return 0;
}

static int run_gain_amplitude_test(void)
{
    pid_t pid = fork();
    int status;
    if (pid < 0) {
        perror("fork");
        return 1;
    }
    if (pid == 0)
        _exit(gain_amplitude_child());
    if (waitpid(pid, &status, 0) < 0) {
        perror("waitpid");
        return 1;
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0 ? 0 : 1;
}

static int rf_capture_setup_env_child(int cosim, const char *setup,
                                      const char *trace, int want_setup,
                                      int want_trace)
{
    if (clearenv() != 0)
        _exit(2);
    if (cosim && setenv("DSP54_COSIM", "1", 1) != 0)
        _exit(3);
    if (setup && setenv("DSP54_RF_CAPTURE_SETUP32", setup, 1) != 0)
        _exit(4);
    if (trace && setenv("DSP54_RF_CAPTURE_SETUP32_TRACE", trace, 1) != 0)
        _exit(5);
    _exit(rf_capture_setup32_resolve() == want_setup &&
          rf_capture_setup32_trace_enabled() == want_trace ? 0 : 6);
}

static int rf_capture_setup_env_test(void)
{
    static const struct {
        int cosim;
        const char *setup;
        const char *trace;
        int want_setup;
        int want_trace;
    } cases[] = {
        { 0, NULL, NULL, 0, 0 }, /* no COSIM: legacy offset-32 path */
        { 1, NULL, NULL, 1, 0 }, /* COSIM master promotes the setup */
        { 1, "0", NULL, 0, 0 }, /* explicit faithful-path opt-out */
        { 1, "1", NULL, 1, 0 },
        { 0, "1", NULL, 1, 0 }, /* explicit enable wins over the master */
        { 1, "1", "0", 1, 0 }, /* diagnostics remain quiet */
        { 1, "0", "1", 0, 1 }, /* trace is independent of behavior */
        { 1, "1", "1", 1, 1 },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            rf_capture_setup_env_child(cases[i].cosim, cases[i].setup,
                                        cases[i].trace, cases[i].want_setup,
                                        cases[i].want_trace);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "RF setup env contract failed case=%u\n", i);
            return 1;
        }
    }
    return 0;
}

/* The standard co-sim sub-knobs share one resolver and therefore one
 * contract: unset follows DSP54_COSIM presence, while an explicit non-empty
 * value wins even when COSIM is absent.  Exercise both the bridge cache and
 * the COBBA-facing resolver in fresh forked environments so no process-local
 * lazy-init state can mask a mismatch. */
static int cosim_subknob_env_child(int cosim, const char *freeframe,
                                   const char *pipeline, int want_freeframe,
                                   int want_pipeline)
{
    if (clearenv() != 0)
        _exit(2);
    if (cosim && setenv("DSP54_COSIM", "1", 1) != 0)
        _exit(3);
    if (freeframe && setenv("DSP54_CTSI_FREEFRAME", freeframe, 1) != 0)
        _exit(4);
    if (pipeline && setenv("DSP54_RF_CAPTURE_P03_PIPELINE", pipeline, 1) != 0)
        _exit(5);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    hot_env_lazy();
    if (dsp54_cosim_subknob_enabled("DSP54_CTSI_FREEFRAME") !=
            want_freeframe ||
        dsp54_cosim_subknob_enabled("DSP54_RF_CAPTURE_P03_PIPELINE") !=
            want_pipeline ||
        g_hot_env.ctsi_freeframe != want_freeframe ||
        g_hot_env.rf_capture_p03_pipeline != want_pipeline)
        _exit(6);
    _exit(0);
}

static int cosim_subknob_env_test(void)
{
    static const struct {
        int cosim;
        const char *freeframe;
        const char *pipeline;
        int want_freeframe;
        int want_pipeline;
    } cases[] = {
        { 0, NULL, NULL, 0, 0 }, /* no COSIM, both unset */
        { 1, NULL, NULL, 1, 1 }, /* COSIM promotes both defaults */
        { 1, "0", "0", 0, 0 }, /* explicit opt-out wins */
        { 1, "1", "1", 1, 1 }, /* explicit enable remains on */
        { 0, "0", "0", 0, 0 }, /* explicit disable without COSIM */
        { 0, "1", "1", 1, 1 }, /* explicit enable without COSIM */
        { 1, "0", "1", 0, 1 }, /* overrides remain independent */
        { 1, "1", "0", 1, 0 },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            cosim_subknob_env_child(cases[i].cosim, cases[i].freeframe,
                                    cases[i].pipeline,
                                    cases[i].want_freeframe,
                                    cases[i].want_pipeline);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "standard COSIM sub-knob contract failed case=%u\n", i);
            return 1;
        }
    }
    return 0;
}

/* DSP54_FCCH_INJECT=at[:qs[:every[:struct_at]]]: parse once in hot_env_lazy
 * (arm next=at); the due/fired transitions below are the production tick's
 * own helpers, so one-shot (next clears) and EVERY (next=steps+every)
 * re-arm stay pinned. Fresh forked environments per parse case. */
static void fcch_inject_env_child(const char *spec, uint64_t want_at,
                                  uint32_t want_qs, uint64_t want_every,
                                  uint32_t want_structured)
{
    if (clearenv() != 0)
        _exit(2);
    if (spec && setenv("DSP54_FCCH_INJECT", spec, 1) != 0)
        _exit(3);
    memset(&g_hot_env, 0, sizeof g_hot_env);
    hot_env_lazy();
    if (g_hot_env.fcch_inject_at != want_at ||
        g_hot_env.fcch_inject_qs != want_qs ||
        g_hot_env.fcch_inject_every != want_every ||
        g_hot_env.fcch_inject_next != want_at ||
        g_hot_env.fcch_inject_structured != want_structured)
        _exit(6);
    _exit(0);
}

static int fcch_inject_env_test(void)
{
    static const struct {
        const char *spec;
        uint64_t at;
        uint32_t qs;
        uint64_t every;
        uint32_t structured;
    } cases[] = {
        { NULL, 0u, 1024u, 0u, 0u },
        { "44000000", 44000000u, 1024u, 0u, 0u },
        { "44000000:60000", 44000000u, 60000u, 0u, 0u },
        { "44000000:60000:25000000", 44000000u, 60000u, 25000000u, 0u },
        { "44000000:60000:25000000:1", 44000000u, 60000u, 25000000u, 1u },
        { "44000000:60000:25000000:0", 44000000u, 60000u, 25000000u, 0u },
        { "44000000:420000:0:20000", 44000000u, 420000u, 0u, 20000u },
    };

    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        pid_t pid = fork();
        int status;
        if (pid < 0)
            return 1;
        if (pid == 0)
            fcch_inject_env_child(cases[i].spec, cases[i].at, cases[i].qs,
                                  cases[i].every, cases[i].structured);
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status) != 0) {
            fprintf(stderr, "FCCH inject env contract failed case=%u\n", i);
            return 1;
        }
    }
    /* Arm transitions on a local struct: due only when armed (at && next)
     * and reached; one-shot clears, EVERY re-arms from the fire step. */
    {
        Dsp54HotEnv env;
        memset(&env, 0, sizeof env);
        env.fcch_inject_at = 100u;
        env.fcch_inject_next = 100u;
        if (dsp54_fcch_inject_due(&env, 99u))
            return 1;
        if (!dsp54_fcch_inject_due(&env, 100u))
            return 1;
        dsp54_fcch_inject_fired(&env, 100u);
        if (env.fcch_inject_next != 0u)
            return 1;
        if (dsp54_fcch_inject_due(&env, 1000000u))
            return 1;
        env.fcch_inject_every = 50u;
        env.fcch_inject_next = 200u;
        if (!dsp54_fcch_inject_due(&env, 250u))
            return 1;
        dsp54_fcch_inject_fired(&env, 250u);
        if (env.fcch_inject_next != 300u)
            return 1;
    }
    return 0;
}

static CobbaRfBtsConfig rf_capture_test_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static int rf_capture_setup_generation_child(void)
{
    static const uint8_t air_ia[GSM_AGCH_L2_BYTES] = {
        0x2D, 0x06, 0x3F, 0x00, 0x41, 0xA0, 0x01, 0xA5,
        0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
    };
    CobbaRfBtsConfig cfg = rf_capture_test_bts();
    GsmBtsAgch *agch = &g_test_rf_state.bts.agch;
    GsmBtsRxAssignment *pending = &agch->staged_assignment;
    CobbaRfCaptureSetupState before, after;
    const uint64_t capture_qs = 9400u * 5000u + 625u + 32u;

    if (setenv("DSP54_RFMODEL", "1", 1) != 0 ||
        setenv("DSP54_RF_BTS", "1", 1) != 0 ||
        setenv("DSP54_RF_BTS_PHASE", "17", 1) != 0)
        return 1;

    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_tx_bridge_reset(&rf_owner);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_align_sch(&rf_owner);
    memset(agch, 0, sizeof *agch);
    agch->source_seq = 1u;
    agch->seq = 1u;
    agch->cfg_epoch = g_test_rf_state.bts.epoch;
    agch->block_fn = 9400u;
    agch->bsic = 5u;
    memcpy(agch->l2, air_ia, sizeof air_ia);
    if (!rf_bts_parse_ia(&g_test_rf_state.bts, agch->l2,
                         sizeof agch->l2, agch->bsic, pending))
        return 1;
    pending->source_seq = agch->source_seq;
    pending->transaction_seq = agch->seq;
    pending->block_fn = agch->block_fn;
    pending->delivery_fn = agch->block_fn + 3u;
    agch->staged_valid = 1u;
    if (!rf_agch_activate_pending_assignment(&g_test_rf_state.bts,
            &g_test_rf_state.radio, &g_test_rf_state.handset,
            &g_test_rf_state.observer)) {
        fprintf(stderr, "RF setup generation test could not activate BTS IA\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    g_test_rf_state.handset.synth_arfcn = cfg.arfcn;
    cobba_rf_arm_xcch(&rf_owner);
    cobba_rf_master_cycle(&rf_owner, (capture_qs - 17u) * 12u, NULL);
    cobba_rf_latch_frame_capture(&rf_owner, 1u, legacy_capture_geometry);
    cobba_rf_capture_setup_state(&rf_owner, &before);
    if (!cobba_rf_latched_capture_setup_arm(&rf_owner)) {
        fprintf(stderr, "RF setup generation test could not arm fresh capture\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_capture_setup_state(&rf_owner, &before);
    if (!before.capture_epoch || !before.setup_pending ||
        !before.capture_valid || before.capture_active) {
        fprintf(stderr, "RF setup generation test lost fresh P04 state\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }

    /* Intermediate producer generations are permitted while the exact P04
     * token remains owned; they do not relabel the capture source. */
    cobba_rf_fifo_flush_capture(&rf_owner);
    if (!cobba_rf_activate_latched_capture_offset(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup generation test could not activate capture\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    {
        uint32_t capture_epoch = 0u, capture_index = UINT32_MAX;

        (void)cobba_rf_sample(&rf_owner, 1u);
        if (!cobba_rf_last_sample_capture_source(&rf_owner, &capture_epoch,
                                                  &capture_index) ||
            capture_epoch != before.capture_epoch || capture_index != 32u) {
            fprintf(stderr,
                    "RF setup first P27 ownership mismatch: cap=%u "
                    "epoch=%u/%u index=%u\n",
                    cobba_rf_last_sample_capture_source(&rf_owner, NULL, NULL) ? 1u : 0u,
                    capture_epoch, before.capture_epoch, capture_index);
            cobba_rf_tx_bridge_reset(&rf_owner);
            return 1;
        }
    }
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    if (cobba_rf_latched_capture_setup_discard(&rf_owner, 32u) != 1) {
        fprintf(stderr, "RF setup generation token was not retained\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }

    /* A fresh P04 epoch can arm independently, while acquisition reset clears
     * both the published epoch and any pending setup marker. */
    cobba_rf_fifo_flush_capture(&rf_owner);
    /* Hold-in-flight conformance: retire the first readout so the fresh
     * P04 publishes directly onto an idle bank. */
    if (g_test_rf_state.radio.capture_active &&
        g_test_rf_state.radio.capture_cursor <
            g_test_rf_state.radio.capture_count)
        cobba_rf_clock_block(&rf_owner, 1u,
            g_test_rf_state.radio.capture_count -
                g_test_rf_state.radio.capture_cursor);
    cobba_rf_master_cycle(&rf_owner, (capture_qs + 5000u - 17u) * 12u, NULL);
    cobba_rf_latch_frame_capture(&rf_owner, 1u, legacy_capture_geometry);
    cobba_rf_capture_setup_state(&rf_owner, &after);
    if (after.capture_epoch == before.capture_epoch ||
        after.setup_pending || !after.capture_valid || after.capture_active ||
        !cobba_rf_latched_capture_setup_arm(&rf_owner)) {
        fprintf(stderr, "RF setup P04 epoch was not independently rearmed\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_fifo_flush_capture(&rf_owner);
    if (!cobba_rf_activate_latched_capture_offset(&rf_owner, 32u) ||
        !cobba_rf_latched_capture_setup_discard(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup clean generation did not discard setup block\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_reset_acquisition(&rf_owner);
    cobba_rf_capture_setup_state(&rf_owner, &after);
    if (after.capture_epoch || after.setup_pending || after.capture_valid ||
        cobba_rf_activate_latched_capture_offset(&rf_owner, 32u) ||
        cobba_rf_latched_capture_setup_discard(&rf_owner, 32u)) {
        fprintf(stderr, "RF setup acquisition reset leaked capture state\n");
        cobba_rf_tx_bridge_reset(&rf_owner);
        return 1;
    }
    cobba_rf_tx_bridge_reset(&rf_owner);
    return 0;
}

static int rf_capture_setup_generation_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(rf_capture_setup_generation_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "RF setup generation lifecycle child failed\n");
        return 1;
    }
    return 0;
}

/* Pre-lock lab-cell hold: a dormant-tune receiver (synth never programmed)
 * with an installed BTS hears live on-cell energy on idle air instead of
 * the exact-zero starvation that wedges the ROM6 hunt.  RX-closed reads
 * keep their exact-zero transport contract; tuning away or locking
 * restores the exact-zero idle baseline. */
static int prelock_hold_child(void)
{
    CobbaRfBtsConfig cfg = rf_capture_test_bts();

    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    unsetenv("DSP54_RF_NOISE");
    unsetenv("DSP54_RF_AMP");
    unsetenv("DSP54_FCCH_INJECT");
    unsetenv("DSP54_FCCH_INJECT_AT");
    /* Keep this legacy held-tone coverage independent from the configured
     * carrier path introduced by the continuous-carrier model. */
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_CONTINUOUS", "0", 1);
    setenv("DSP54_RF_FCCH", "1", 1);

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);

    /* RX-closed reads keep the exact-zero transport contract. */
    if (cobba_rf_sample(&rf_owner, 0xFFFFu) != 0u) {
        fprintf(stderr, "pre-lock hold: RX-closed read was not zero\n");
        return 1;
    }
    if (!cobba_rf_last_sample_empty(&rf_owner)) {
        fprintf(stderr, "pre-lock hold: RX-closed read was not marked empty\n");
        return 1;
    }
    /* Open RX on the pre-clock direct path: the live hunt source. */
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    int16_t first = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    if (first == 0) {
        fprintf(stderr, "pre-lock hold: first FCCH sample was zero\n");
        return 1;
    }
    if (cobba_rf_last_sample_empty(&rf_owner)) {
        fprintf(stderr, "pre-lock hold: first FCCH sample marked empty\n");
        return 1;
    }
    int abs_first = first < 0 ? -first : first;
    if (abs_first < 1000) {
        fprintf(stderr, "pre-lock hold: off-cell amplitude %d, want lab level\n",
                abs_first);
        return 1;
    }
    /* UNFAITHFULL legacy pre-lock fallback: FN0 pos 1000 is past the
     * 592-QS FCCH window with no scheduled burst, but this model intentionally
     * holds the diagnostic tone until lock. */
    int16_t idle = 0;
    for (unsigned i = 1; i <= 1000u; i++) {
        idle = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    }
    if (idle == 0) {
        fprintf(stderr, "pre-lock hold: idle air was exact zero\n");
        return 1;
    }
    /* Tuning away restores the exact-zero idle baseline. */
    cobba_rf_receiver_tune(&rf_owner, 30u);
    int16_t offcell = (int16_t)cobba_rf_sample(&rf_owner, 30u);
    if (offcell != 0) {
        fprintf(stderr, "pre-lock hold: tuned-away idle was %d, want exact zero\n",
                offcell);
        return 1;
    }
    /* Locking restores the exact-zero idle baseline (RX open, so the
     * zero comes from the lock predicate, not the RX-closed contract). */
    cobba_rf_state_init(&g_test_rf_state);
    cobba_rf_install_bts_config(&rf_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);
    cobba_rf_align_sch(&rf_owner);
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    int16_t locked_idle = 0;
    for (unsigned i = 0; i <= 1000u; i++) {
        locked_idle = (int16_t)cobba_rf_sample(&rf_owner, 0xFFFFu);
    }
    if (locked_idle != 0) {
        fprintf(stderr, "pre-lock hold: post-lock idle was %d, want exact zero\n",
                locked_idle);
        return 1;
    }
    return 0;
}

static int prelock_hold_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(prelock_hold_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "pre-lock lab-cell hold child failed\n");
        return 1;
    }
    return 0;
}

/* Structured acquisition hold emission: after struct_at tone reads, held
 * air switches to a dense repeating 6-frame [FCCH,SCH,BCCHx4] TS0 cycle
 * in held-sample terms (5000 qs/frame). Frame starts read F,S,B,B,B,B
 * then repeat; mid-frame S/B slots are tone-filled ('D') while FCCH
 * frames stay full-frame tone; entry latches forced_fn0 at air FN
 * %51==0; SCH codewords re-encode per cycle FN (live encodings, not a
 * canned tone). Without the tone-branch forced_reads count the
 * forced_reads >= forced_struct gate is unreachable and every frame
 * below reads scheduled air instead of the cycle. */
static int structured_hold_emission_child(void)
{
    CobbaRfBtsConfig cfg = rf_capture_test_bts();

    unsetenv("DSP54_RF_TRANSPORT_PATTERN");
    unsetenv("DSP54_RF_BURSTAMP");
    unsetenv("DSP54_RF_NOISE");
    unsetenv("DSP54_RF_AMP");
    unsetenv("DSP54_FCCH_INJECT");
    unsetenv("DSP54_FCCH_INJECT_AT");
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_FCCH", "1", 1);

    cobba_rf_state_init(&g_test_rf_state);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_install_bts_config(&cobba_owner, &cfg);
    cobba_rf_seed_lab_cells(&g_test_rf_state.radio, cfg.arfcn);
    CobbaRfOwner cobba_rx = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_set_rx_enabled(&cobba_rx, 1);

    enum { HELD_QS = 80000u, STRUCT_AT = 1000u, FRAME_QS = 5000u };
    CobbaRfOwner cobba_inj = cobba_rf_owner_from_state(&g_test_rf_state);
    cobba_rf_inject_fcch(&cobba_inj, HELD_QS, STRUCT_AT);

    /* Tone phase: every held read counts toward the struct threshold.
     * (I/Q tone components legitimately cross zero; pin energy as a
     * nonzero fraction instead of per-sample nonzero.) */
    unsigned tone_nz = 0;
    for (unsigned i = 0; i < STRUCT_AT; i++) {
        CobbaRfOwner o = cobba_rf_owner_from_state(&g_test_rf_state);
        if ((int16_t)cobba_rf_sample(&o, 0xFFFFu) != 0)
            tone_nz++;
    }
    if (tone_nz < STRUCT_AT / 2u) {
        fprintf(stderr, "structured hold: tone nonzero %u/%u\n",
                tone_nz, STRUCT_AT);
        return 1;
    }
    if (g_test_rf_state.radio.forced_reads != STRUCT_AT) {
        fprintf(stderr, "structured hold: forced_reads=%u want %u\n",
                g_test_rf_state.radio.forced_reads, STRUCT_AT);
        return 1;
    }

    /* First 12 frames of the 51-multiframe: F,S,B,B,B,B,C,C,C,C,F,S.
     * C frames render the scheduled baseline (no hold override), so only
     * their labels are pinned here; F/S/B keep the energy/shape pins. */
    static const char want[12] = { 'F', 'S', 'B', 'B', 'B', 'B',
                                   'C', 'C', 'C', 'C', 'F', 'S' };
    int16_t sch1[64], sch2[64];
    for (unsigned f = 0; f < 12; f++) {
        CobbaRfOwner o = cobba_rf_owner_from_state(&g_test_rf_state);
        int16_t first = (int16_t)cobba_rf_sample(&o, 0xFFFFu);
        /* NOTE: read the field directly; cobba_rf_last_burst() refreshes
         * the air cursor and overwrites the held provenance. */
        char bt = g_test_rf_state.radio.last_burst;
        if (bt != want[f]) {
            fprintf(stderr, "structured hold: frame %u burst %c want %c\n",
                    f, bt ? bt : '-', want[f]);
            return 1;
        }
        unsigned frame_nz = (first != 0) ? 1u : 0u;
        /* Capture an SCH codeword window of each S frame for the
         * live-encoding check below. Offset 128qs covers the coded bits
         * fed by the FN t2 field (past the 23-symbol leading margin and
         * the shared BSIC/t1 prefix); the two S frames (FN+10 apart)
         * must differ there. */
        int16_t *sch = (f == 1) ? sch1 : ((f == 11) ? sch2 : NULL);
        for (unsigned i = 1; i < 700u; i++) {
            CobbaRfOwner os = cobba_rf_owner_from_state(&g_test_rf_state);
            int16_t s = (int16_t)cobba_rf_sample(&os, 0xFFFFu);
            if (s != 0)
                frame_nz++;
            if (sch && i >= 128u && i < 192u)
                sch[i - 128u] = s;
        }
        if (want[f] != 'C' && frame_nz < 350u) {
            fprintf(stderr, "structured hold: frame %u nonzero %u/700\n",
                    f, frame_nz);
            return 1;
        }
        /* Mid-frame: S/B slots are tone-filled ('D'); FCCH frames stay
         * tone; C frames keep their scheduled label (no hold override). */
        char mid = g_test_rf_state.radio.last_burst;
        char want_mid = (want[f] == 'F') ? 'F'
                      : (want[f] == 'C') ? 'C' : 'D';
        for (unsigned i = 700u; i < FRAME_QS; i++) {
            CobbaRfOwner ox = cobba_rf_owner_from_state(&g_test_rf_state);
            (void)cobba_rf_sample(&ox, 0xFFFFu);
        }
        if (mid != want_mid) {
            fprintf(stderr, "structured hold: frame %u mid %c want %c\n",
                    f, mid ? mid : '-', want_mid);
            return 1;
        }
    }
    if (g_test_rf_state.radio.forced_fn0 % 51u != 0u) {
        fprintf(stderr, "structured hold: forced_fn0=%u not 51-aligned\n",
                g_test_rf_state.radio.forced_fn0);
        return 1;
    }
    if (g_test_rf_state.radio.forced_reads != STRUCT_AT + 12u * FRAME_QS) {
        fprintf(stderr, "structured hold: forced_reads=%u want %u\n",
                g_test_rf_state.radio.forced_reads, STRUCT_AT + 12u * FRAME_QS);
        return 1;
    }
    if (g_test_rf_state.radio.forced_fcch == 0u) {
        fprintf(stderr, "structured hold: hold exhausted mid-cycle\n");
        return 1;
    }
    /* Same-offset SCH codeword windows across the two S frames differ: the
     * burst re-encodes for the advanced FN instead of replaying a canned
     * tone. */
    if (memcmp(sch1, sch2, sizeof sch1) == 0) {
        fprintf(stderr, "structured hold: SCH codeword identical across cycles\n");
        return 1;
    }
    return 0;
}

static int structured_hold_emission_test(void)
{
    pid_t pid = fork();
    int status;

    if (pid < 0)
        return 1;
    if (pid == 0)
        _exit(structured_hold_emission_child());
    if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
        WEXITSTATUS(status) != 0) {
        fprintf(stderr, "structured hold emission child failed\n");
        return 1;
    }
    return 0;
}

typedef int (*p29_sequence_advance_fn)(uint16_t *sequence_stage,
                                       uint16_t value, int p03_enabled,
                                       uint16_t port4_latch);

/* The P29 words carry a calibration value in bits 0..9.  Those bits are not
 * part of the transaction discriminator: only bit 12, the P03 gate, and the
 * active P04 profile select the three externally visible stages.  Exercise
 * every calibration value at every stage so a future recognizer cannot
 * accidentally smuggle one of the observed constants back into policy. */
static int p29_calibration_invariance_test(const char *name,
                                           p29_sequence_advance_fn advance,
                                           uint16_t profile)
{
    for (unsigned low = 0u; low <= 0x03FFu; ++low) {
        uint16_t stage = 0u;
        uint16_t start = (uint16_t)(0x1000u | low);
        uint16_t middle = (uint16_t)(0x1000u |
                                     ((low + 0x0155u) & 0x03FFu));
        uint16_t terminal = (uint16_t)(0x1000u |
                                       ((low + 0x02AAu) & 0x03FFu));
        if (advance(&stage, start, 0, profile) || stage != 1u ||
            advance(&stage, middle, 1, profile) || stage != 2u ||
            !advance(&stage, terminal, 1, profile) || stage != 0u) {
            fprintf(stderr,
                    "%s P29 calibration value %03x changed transaction order "
                    "(stage=%u)\n", name, low, stage);
            return 1;
        }
    }
    return 0;
}

/* 6130 NSK-3 v5.61 COSIM hunt triplet (live trace, host ~55.6M qs): closed
 * 03af, open 034f (bit 12 clear: calibration-threshold outcome), open 136f.
 * Same closed,open,open shape as the 5130 03bd/13bd/1031 triplet; the bridge
 * must terminate it so the FCCH epoch commits and the hunt's P0F=09c4
 * terminal stays on a known profile instead of tripping UNKNOWN-PROFILE-HALT.
 * Fails (sticks at stage 3, no terminal) while open continuations require
 * bit 12. */
static int p29_6130_hunt_triplet_test(p29_sequence_advance_fn advance,
                                      uint16_t profile)
{
    uint16_t stage = 0u;

    if (advance(&stage, 0x03afu, 0, profile) || stage != 1u ||
        advance(&stage, 0x034fu, 1, profile) || stage != 2u ||
        !advance(&stage, 0x136fu, 1, profile) || stage != 0u) {
        fprintf(stderr, "6130 hunt triplet 03af/034f/136f did not terminate "
                "(stage=%u)\n", stage);
        return 1;
    }
    return 0;
}

/* Negative controls for the default-on P29 order recognizer.  A transaction
 * must start while P03 is closed, the terminal fires exactly once per
 * closed,open,open order, a closed-gate rewrite restarts setup, and any
 * non-profile P04 resets the transaction rather than allowing a later word
 * to complete it. */
static int p29_order_negative_test(const char *name,
                                   p29_sequence_advance_fn advance,
                                   uint16_t profile, uint16_t bad_profile)
{
    uint16_t stage;

    /* Missing closed-P03 start: open bit-12 words cannot create a transaction. */
    stage = 0u;
    if (advance(&stage, 0x1001u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1A55u, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 admitted a transaction without a closed-P03 start\n",
                name);
        return 1;
    }

    /* Order completes regardless of bit 12 (6130: 03af/034f/136f): a closed
     * setup plus two open updates terminates exactly once, and a further
     * open word after the terminal is idle rather than a second terminal. */
    stage = 0u;
    if (advance(&stage, 0x1002u, 0, profile) || stage != 1u ||
        advance(&stage, 0x0203u, 1, profile) || stage != 2u ||
        !advance(&stage, 0x1A04u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1A05u, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 order completion mismatch\n", name);
        return 1;
    }
    /* A fresh closed-gate setup recovers a rejected transaction. Closed-gate
     * rewrites must restart setup, never count as open-gate progress. */
    if (advance(&stage, 0x100Au, 0, profile) || stage != 1u ||
        advance(&stage, 0x100Bu, 0, profile) || stage != 1u ||
        advance(&stage, 0x100Cu, 1, profile) || stage != 2u ||
        !advance(&stage, 0x100Du, 1, profile) || stage != 0u ||
        advance(&stage, 0x100Eu, 1, profile) || stage != 0u) {
        fprintf(stderr, "%s P29 setup recovery or single-terminal mismatch\n", name);
        return 1;
    }

    /* Invalid P04 profile resets both an active and an idle transaction. */
    stage = 0u;
    if (advance(&stage, 0x1006u, 0, profile) || stage != 1u ||
        advance(&stage, 0x1A07u, 1, bad_profile) || stage != 0u ||
        advance(&stage, 0x1A08u, 1, profile) || stage != 0u ||
        advance(&stage, 0x1009u, 1, bad_profile) || stage != 0u) {
        fprintf(stderr, "%s P29 admitted an invalid P04 profile\n", name);
        return 1;
    }
    return 0;
}

static int physical_rx_block_clock_contract_test(void)
{
    uint64_t origin_qs = 0u;
    uint16_t p29_stage = 0u;

    /* After a physical SCH-derived local epoch, P03 alone admits the private
     * block producer. No software mode, descriptor, or PC is an input. */
    if (!mad2_dsp_c54x_test_rx_block_async_contract(
            1, 0, 1, 1, 1, 1) ||
        !mad2_dsp_c54x_test_rx_block_async_contract(
            1, 1, 1, 1, 0, 1)) {
        fprintf(stderr, "physical RX block-clock admission mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_rx_block_async_contract(0, 1, 1, 1, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 0, 1, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 0, 1, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 0, 1) ||
        mad2_dsp_c54x_test_rx_block_async_contract(1, 0, 1, 1, 1, 0)) {
        fprintf(stderr, "RX block-clock physical gate admitted invalid state\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_rx_short_block_profile(0x0032u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0834u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0299u, 0) ||
        !mad2_dsp_c54x_test_rx_short_block_profile(0x0000u, 0) ||
        mad2_dsp_c54x_test_rx_short_block_profile(0x0834u, 1) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 0, 0x01F4u, 1) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 0, 0x3A98u, 0) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0299u, 0, 0x3A98u, 0) ||
        !mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0000u, 0, 0x0000u, 0) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x3A98u, 0, 0x3A98u, 0) ||
        mad2_dsp_c54x_test_rx_immediate_block_profile(
            0x0834u, 1, 0x01F4u, 1)) {
        fprintf(stderr, "P04 RX clock-profile classification mismatch\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 1, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x01F4u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x3A98u, 0x3A98u, 0, 1) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x0032u, 0x3A98u, 0, 0) ||
        mad2_dsp_c54x_test_rx_deferred_block_profile(
            0x0834u, 0x3A98u, 0, 0)) {
        fprintf(stderr, "P04 deferred block-profile classification mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_sch_target_qs(33710000u) != 33970032u) {
        fprintf(stderr, "FCCH-relative local SCH target mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_close_stage(0u, 0) != 0u ||
        mad2_dsp_c54x_test_fcch_close_stage(1u, 0) != 1u ||
        mad2_dsp_c54x_test_fcch_close_stage(0u, 1) != 2u ||
        mad2_dsp_c54x_test_fcch_close_stage(1u, 1) != 2u) {
        fprintf(stderr, "FCCH refinement close-stage mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_sweep_origin(
            33710797u, 0, &origin_qs)) {
        fprintf(stderr, "incomplete P29 sweep admitted as FCCH\n");
        return 1;
    }
    if (!mad2_dsp_c54x_test_fcch_sweep_origin(
             33710797u, 1, &origin_qs) ||
        origin_qs != 33710000u) {
        fprintf(stderr, "P29 sweep FCCH origin mismatch\n");
        return 1;
    }
    if (mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x13ECu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "FCCH P29 terminal sequence mismatch\n");
        return 1;
    }
    /* Transaction order, not literal values: bit 12 selects nothing on any
     * word (6130 hunt: open 034f continues), so closed 0321, open 13EC and
     * open 0301 terminate; the wrong P04 profile then resets instead of
     * completing. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x0321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x13ECu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0834u) || p29_stage != 0u ||
        mad2_dsp_c54x_test_fcch_p29_sequence_advance(
            &p29_stage, 0x1321u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "FCCH P29 sequence admitted invalid transaction\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x13CCu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "0834/13CC capture P29 sequence mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x03DCu, 0, 0x0299u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x13DCu, 1, 0x0299u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1048u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "0299/13DC/1048 capture P29 sequence mismatch\n");
        return 1;
    }
    {
        static const uint16_t boundary_middle[] = { 0x138Du, 0x13FDu };
        unsigned i;
        for (i = 0; i < sizeof boundary_middle / sizeof boundary_middle[0];
             ++i) {
            p29_stage = 0u;
            if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
                mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, boundary_middle[i], 1, 0x0834u) ||
                    p29_stage != 2u ||
                !mad2_dsp_c54x_test_capture_p29_sequence_advance(
                    &p29_stage, 0x1031u, 1, 0x0834u) || p29_stage != 0u) {
                fprintf(stderr,
                        "capture P29 timing boundary %04x mismatch\n",
                        boundary_middle[i]);
                return 1;
            }
        }
    }
    /* Bit 12 selects nothing (6130 hunt: open 034f continues): a closed setup
     * plus an open continuation advances on order alone. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x038Cu, 1, 0x0834u) || p29_stage != 2u) {
        fprintf(stderr, "capture P29 order progress mismatch\n");
        return 1;
    }
    /* An open word without bit 12 still continues the image on order. */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x03FEu, 1, 0x0834u) || p29_stage != 2u) {
        fprintf(stderr, "capture P29 order progress mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0032u) || p29_stage != 0u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0299u) || p29_stage != 0u) {
        fprintf(stderr, "capture P29 sequence admitted invalid transaction\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x139Cu, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x101Fu, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "0834/101F capture P29 sequence mismatch\n");
        return 1;
    }
    /* Closed,open,open terminates on order alone even with bit 12 clear
     * throughout (same shape as the 6130 03af/034f/136f hunt). */
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x1321u, 0, 0x0834u) || p29_stage != 1u ||
        mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x037Du, 1, 0x0834u) || p29_stage != 2u ||
        !mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0331u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "low P29 order completion mismatch\n");
        return 1;
    }
    p29_stage = 0u;
    if (mad2_dsp_c54x_test_capture_p29_sequence_advance(
            &p29_stage, 0x0301u, 1, 0x0834u) || p29_stage != 0u) {
        fprintf(stderr, "isolated traffic P29 word admitted as SCH capture\n");
        return 1;
    }
    /* Calibration-invariance: low P29 bits never select the transaction. */
    if (p29_calibration_invariance_test(
            "FCCH", mad2_dsp_c54x_test_fcch_p29_sequence_advance,
            0x0834u) ||
        p29_calibration_invariance_test(
            "capture/0299",
            mad2_dsp_c54x_test_capture_p29_sequence_advance, 0x0299u) ||
        p29_calibration_invariance_test(
            "capture/0834",
            mad2_dsp_c54x_test_capture_p29_sequence_advance, 0x0834u)) {
        fprintf(stderr, "P29 calibration value changed transaction order\n");
        return 1;
    }
    /* 6130 hunt triplet: must terminate (fail-before for the bit-12 fix). */
    if (p29_6130_hunt_triplet_test(
            mad2_dsp_c54x_test_fcch_p29_sequence_advance, 0x0834u)) {
        fprintf(stderr, "P29 6130 hunt triplet mismatch\n");
        return 1;
    }
    /* Negative order controls plus the FCCH refinement completion contract. */
    if (p29_order_negative_test(
            "FCCH", mad2_dsp_c54x_test_fcch_p29_sequence_advance,
            0x0834u, 0x0299u) ||
        p29_order_negative_test(
            "capture", mad2_dsp_c54x_test_capture_p29_sequence_advance,
            0x0299u, 0x0032u)) {
        fprintf(stderr, "P29 order negative control mismatch\n");
        return 1;
    }
    if (test_c54x_fcch_lifecycle() != 0)
        return 1;
    {
        static const uint16_t truncated_sweep[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x138Du,
            0x13ADu, 0x13CCu, 0x13ECu
        };
        unsigned i;
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_sweep / sizeof truncated_sweep[0];
             ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                &p29_stage, truncated_sweep[i], 1, 0x0299u);
            if (terminal != (i + 1u == sizeof truncated_sweep /
                                      sizeof truncated_sweep[0])) {
                fprintf(stderr, "measurement P29 sweep terminal mismatch\n");
                return 1;
            }
        }
        if (!mad2_dsp_c54x_test_measurement_p29_sweep_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 sweep completion lost\n");
            return 1;
        }
        /* The cold FCCH hunt can run the same complete sweep before the first
         * P04 write; the transaction itself, not a profile label, owns it. */
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_sweep / sizeof truncated_sweep[0];
             ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                &p29_stage, truncated_sweep[i], 1, 0u);
            if (terminal != (i + 1u == sizeof truncated_sweep /
                                      sizeof truncated_sweep[0])) {
                fprintf(stderr, "pre-P04 FCCH sweep terminal mismatch\n");
                return 1;
            }
        }
        {
            static const uint16_t current_terminal[] = {
                0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
                0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu,
                0x13BDu, 0x13DDu, 0x13FDu
            };
            p29_stage = 0u;
            for (i = 0; i < sizeof current_terminal /
                            sizeof current_terminal[0]; ++i) {
                int terminal =
                    mad2_dsp_c54x_test_measurement_p29_sweep_advance(
                        &p29_stage, current_terminal[i], 1, 0x0032u);
                if (terminal != (i + 1u == sizeof current_terminal /
                                          sizeof current_terminal[0])) {
                    fprintf(stderr,
                            "current FCCH refinement terminal mismatch\n");
                    return 1;
                }
            }
        }
        /* A normal full sweep turns above 0x138D and continues through its
         * trailing 101F/1031 pair; completion is gone before P03 closes. */
        p29_stage = 0u;
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x101Fu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x100Du, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13FDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x139Cu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13BDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13DDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x13FDu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x101Fu, 1, 0x0299u);
        mad2_dsp_c54x_test_measurement_p29_sweep_advance(
            &p29_stage, 0x1031u, 1, 0x0299u);
        if (mad2_dsp_c54x_test_measurement_p29_sweep_complete(p29_stage)) {
            fprintf(stderr, "ordinary P29 sweep admitted as bank release\n");
            return 1;
        }
    }
    {
        static const uint16_t finite_image[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x13BDu,
            0x13DDu, 0x13FDu, 0x101Fu, 0x1031u
        };
        static const uint16_t truncated_image[] = {
            0x101Fu, 0x100Du, 0x13FDu, 0x13ECu, 0x13DDu,
            0x13CCu, 0x13BDu, 0x13ADu, 0x139Cu, 0x138Du,
            0x13ADu, 0x13CCu, 0x13ECu
        };
        unsigned i;
        p29_stage = 0u;
        for (i = 0; i < sizeof finite_image / sizeof finite_image[0]; ++i) {
            int terminal = mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, finite_image[i], 1, 0x0299u);
            if (terminal != (i + 1u == sizeof finite_image /
                                      sizeof finite_image[0])) {
                fprintf(stderr, "measurement P29 image terminal mismatch\n");
                return 1;
            }
        }
        if (!mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 image completion lost\n");
            return 1;
        }
        /* The next long-compare-owned 101F starts a fresh image. */
        if (mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, 0x101Fu, 1, 0x0299u) ||
            mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "measurement P29 image did not restart\n");
            return 1;
        }
        /* The accepted truncated 138D/13EC form is a bank transition, not a
         * completed ordinary image: it has no trailing 101F/1031 pair. */
        p29_stage = 0u;
        for (i = 0; i < sizeof truncated_image / sizeof truncated_image[0];
             ++i)
            (void)mad2_dsp_c54x_test_measurement_p29_image_advance(
                &p29_stage, truncated_image[i], 1, 0x0299u);
        if (mad2_dsp_c54x_test_measurement_p29_image_complete(p29_stage)) {
            fprintf(stderr, "truncated P29 sweep admitted as finite image\n");
            return 1;
        }
    }
    return 0;
}


int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--speech-arithmetic") == 0)
        return c54x_speech_arithmetic_test();
    if (argc == 2 && !strcmp(argv[1], "--memory-trace-child"))
        return memory_trace_sched_child();
    if (argc == 4 && !strcmp(argv[1], "--runloop-debug-child"))
        runloop_snapshot_child(atoi(argv[2]) != 0, argv[3]);
    if (argc == 3 && !strcmp(argv[1], "--exec-trace-child"))
        exec_trace_bcch4_child(atoi(argv[2]) != 0);
    if (argc == 3 && !strcmp(argv[1], "--mod-audit-child"))
        mod_audit_child(atoi(argv[2]) != 0);
    /* These accounting checks span the normal focused suite.  Install their
     * knobs before the first core initializes the process-wide cache. */
    setenv("DSP54_XC_AUDIT_CYCLES", "1", 1);
    setenv("DSP54_XC_SAMPLE2_7324_CYCLES", "1", 1);
    if (argc == 2 && !strcmp(argv[1], "--mar-regression"))
        return mar_arp_cycle_regression_test();
    if (argc == 2 && !strcmp(argv[1], "--arithmetic-status"))
        return arithmetic_status_regression_test();
    if (argc == 2 && !strcmp(argv[1], "--mvmd-alias"))
        return mvmd_mmr_raw_regression_test();
    if (argc > 1 && (argc != 2 || strcmp(argv[1], "--port-contracts"))) {
        fprintf(stderr, "usage: %s [--port-contracts]\n", argv[0]);
        return 2;
    }
    cobba_rf_state_init(&g_test_rf_state);
    C54xState s;
    memset(&s, 0, sizeof s);

    if (physical_rx_block_clock_contract_test() != 0)
        return 1;
    if (argc == 2) {
        puts("P29/FCCH port contracts: PASS");
        return 0;
    }

    if (cycle_ledger_family_test() != 0)
        return 1;
    if (mar_arp_cycle_regression_test() != 0)
        return 1;
    if (arithmetic_status_regression_test() != 0)
        return 1;
    if (mvmd_mmr_raw_regression_test() != 0)
        return 1;
    if (provenance_projection_test() != 0) {
        fprintf(stderr, "provenance projection test failed\n");
        return 1;
    }

    if (memory_trace_control_test() != 0)
        return 1;

    if (runloop_debug_control_test() != 0)
        return 1;

    if (exec_trace_control_test() != 0)
        return 1;

    if (mod_audit_control_test() != 0)
        return 1;

    if (memory_access_contract_test() != 0)
        return 1;

    if (data_write_interest_bitmap_test() != 0)
        return 1;

    /* The core and RF checks share one process, and C54x diagnostics may query
     * COBBA before the RF section below.  Set the one-shot RF configuration
     * before the first c54x_run so lazy initialization cannot cache it off. */
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_TRANSPORT_PATTERN", "1", 1);

    if (test_c54x_p39_contract() != 0)
        return 1;

    if (tx_lane_collector_test() != 0)
        return 1;

    if (run_gain_amplitude_test() != 0)
        return 1;

    if (rf_capture_setup_env_test() != 0 ||
        rf_capture_setup_generation_test() != 0)
        return 1;
    if (prelock_hold_test() != 0)
        return 1;
    if (structured_hold_emission_test() != 0)
        return 1;
    if (cosim_subknob_env_test() != 0)
        return 1;
    if (fcch_inject_env_test() != 0)
        return 1;

    /* Exact instruction pair at resident RX sites 0x3249, 0x330a and
     * 0x33c9 in the 5110 mask ROM: PORTR 0x27,*AR6+. */
    s.prog[0x0100] = 0x74d6u;
    s.prog[0x0101] = 0x0027u;
    s.ar[6] = 0x1200u;
    s.blob_loaded = true;
    s.running = true;
    nokia_port_read_hook = pattern_port_read;

    enum { WORDS = 672 };
    for (unsigned n = 0; n < WORDS; n++) {
        s.pc = 0x0100u;
        if (c54x_run(&s, 1) <= 0) {
            fprintf(stderr, "PORTR execution stopped at word %u\n", n);
            return 1;
        }
        uint16_t address = (uint16_t)(0x1200u + n);
        uint16_t expected = pattern_word(n);
        if (s.data[address] != expected) {
            fprintf(stderr,
                    "transport mismatch n=%u addr=%04x got=%04x expected=%04x\n",
                    n, address, s.data[address], expected);
            return 1;
        }
        if (s.ar[6] != (uint16_t)(address + 1u)) {
            fprintf(stderr, "destination pointer mismatch n=%u ar6=%04x\n",
                    n, s.ar[6]);
            return 1;
        }
    }

    if (source_seq != WORDS) {
        fprintf(stderr, "source count mismatch: %u\n", source_seq);
        return 1;
    }

    /* The production C54x bridge registers this address-level callback on
     * core creation.  Pin the callback's post-store contract independently:
     * one real STH store reports logical address and old/new words, with no
     * PC/opcode policy in the observer itself. */
    memset(&s, 0, sizeof s);
    {
        DataWriteCapture capture = { 0 };
        c54x_set_data_write_cb(&s, capture_data_write, &capture);
        s.prog[0x0100u] = 0x9a92u; /* STH A,2,*AR3+ */
        s.pc = 0x0100u;
        s.ar[3] = 0x0284u;
        s.data[0x0284u] = 0x1111u;
        s.a = 0x00123456LL;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) <= 0 || capture.count != 1u ||
            capture.addr != 0x0284u || capture.old_val != 0x1111u ||
            capture.new_val != 0x0048u) {
            fprintf(stderr,
                    "data-write callback mismatch count=%u addr=%04x old=%04x new=%04x\n",
                    capture.count, capture.addr, capture.old_val,
                    capture.new_val);
            return 1;
        }
    }

    /* SPRU172C class 31A/32: BC and RC both cost five cycles when their
     * condition is true and three when it is false.  c54x_exec_one() uses a
     * zero return to signal a taken transfer, so this guards the diagnostic
     * cycle accounting that feeds the XC two-cycle-condition audit. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf84du; /* BC 0104h,BEQ */
    s.prog[0x0101] = 0x0104u;
    s.b = 1;                   /* false */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0102u || s.xc_cycle_cursor != 3u) {
        fprintf(stderr, "BC false cycle mismatch PC=%04x cursor=%llu\n",
                s.pc, (unsigned long long)s.xc_cycle_cursor);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf84du; /* BC 0104h,BEQ */
    s.prog[0x0101] = 0x0104u;
    s.b = 0;                   /* true */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0104u || s.xc_cycle_cursor != 5u) {
        fprintf(stderr, "BC true cycle mismatch PC=%04x cursor=%llu\n",
                s.pc, (unsigned long long)s.xc_cycle_cursor);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xfc4du; /* RC BEQ */
    s.b = 1;                   /* false */
    s.sp = 0x0200u;
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.sp != 0x0200u ||
        s.xc_cycle_cursor != 3u) {
        fprintf(stderr, "RC false cycle mismatch PC=%04x SP=%04x cursor=%llu\n",
                s.pc, s.sp, (unsigned long long)s.xc_cycle_cursor);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xfc4du; /* RC BEQ */
    s.data[0x0200u] = 0x0104u;
    s.b = 0;                   /* true */
    s.sp = 0x0200u;
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0104u || s.sp != 0x0201u ||
        s.xc_cycle_cursor != 5u) {
        fprintf(stderr, "RC true cycle mismatch PC=%04x SP=%04x cursor=%llu\n",
                s.pc, s.sp, (unsigned long long)s.xc_cycle_cursor);
        return 1;
    }

    /* Resident SCH equalizer 0x72f2/0x72f6 uses this exact instruction:
     * SACCD B,*AR2+,ALT.  ALT tests accumulator A, independently of source B. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x9f83u;
    s.pc = 0x0100u;
    s.ar[2] = 0x1300u;
    s.a = -1;
    s.b = 0x12340000;
    s.data[0x1300] = 0xaaaau;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.data[0x1300] != 0x1234u || s.ar[2] != 0x1301u) {
        fprintf(stderr, "SACCD B,ALT taken mismatch data=%04x ar2=%04x\n",
                s.data[0x1300], s.ar[2]);
        return 1;
    }
    s.pc = 0x0100u;
    s.ar[2] = 0x1300u;
    s.a = 1;
    s.b = -1; /* must not make ALT true: ALT still tests A */
    s.data[0x1300] = 0xaaaau;
    if (c54x_run(&s, 1) <= 0 || s.data[0x1300] != 0xaaaau || s.ar[2] != 0x1301u) {
        fprintf(stderr, "SACCD B,ALT not-taken mismatch data=%04x ar2=%04x\n",
                s.data[0x1300], s.ar[2]);
        return 1;
    }

    /* Resident equalizer preprocessing uses 0x9a92/0x9b92: STH A/B,2,*AR3+.
     * The encoded SHFT is applied before selecting the accumulator high word. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x9a92u;
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.a = 0x01234567;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.data[0x1300] != 0x048du || s.ar[3] != 0x1301u) {
        fprintf(stderr, "STH A,2 mismatch data=%04x ar3=%04x\n",
                s.data[0x1300], s.ar[3]);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x9bb5u; /* STH B,5,*AR5+ */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.b = 0x00123456;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.data[0x1300] != 0x0246u || s.ar[5] != 0x1301u) {
        fprintf(stderr, "STH B,5 mismatch data=%04x ar5=%04x\n",
                s.data[0x1300], s.ar[5]);
        return 1;
    }

    /* C16 long-word arithmetic has two independent signed 16-bit lanes.  The
     * upper result is sign-extended through accumulator bits 39..32; carrying
     * it as unsigned magnitude breaks the resident 0x89fc MAX ordering. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5083u; /* DADD *AR3,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0xffffu;
    s.data[0x1301] = 0xffffu;
    s.a = 0x00010001;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != 0) {
        fprintf(stderr, "C16 DADD lane-wrap mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5983u; /* DRSUB *AR3,B */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x1534u;
    s.data[0x1301] = 0x3456u;
    s.b = 0x56783933;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.b != -0x414304ddLL) {
        fprintf(stderr, "C16 DRSUB TI-example mismatch B=%010llx\n",
                (unsigned long long)(s.b & 0xffffffffffLL));
        return 1;
    }

    /* C16 DADD keeps the signed 17-bit high-lane carry/borrow in the
     * accumulator's 24-bit upper field.  This negative result must not be
     * packed as a positive 16-bit magnitude; the low lane remains independent
     * and wraps modulo 16 bits. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5083u; /* DADD *AR3,A: 0x8000 + (-1) -> -0x8001 */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x8000u;
    s.data[0x1301] = 0x0001u;
    s.a = 0xffff0002LL;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != 0xff7fff0003ULL) {
        fprintf(stderr, "C16 DADD negative-guard mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    /* Exercise DADD's B destination and post-increment long-memory mode.  A
     * positive high-lane carry is represented as +0x8000 in the signed
     * 17-bit field, while the low lane deliberately wraps FFFF+2 to 1. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5193u; /* DADD *AR3+,B (source A) */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x7fffu;
    s.data[0x1301] = 0xffffu;
    s.a = 0x00010002LL;
    s.b = 0x123456789aLL;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0x0080000001ULL ||
        s.ar[3] != 0x1302u || s.a != 0x00010002LL) {
        fprintf(stderr, "C16 DADD B/++ mismatch A=%010llx B=%010llx AR3=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.ar[3]);
        return 1;
    }

    /* DSUB uses the same signed high-lane representation, with the source
     * accumulator as the left operand. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5483u; /* DSUB *AR3,A: 0x8000 - 1 -> -0x8001 */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x0001u;
    s.data[0x1301] = 0x0001u;
    s.a = 0x80000000LL;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != 0xff7fffffffULL) {
        fprintf(stderr, "C16 DSUB negative-guard mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    /* DRSUB's alternate destination and long-memory post-increment share the
     * same lane result as the TI example above. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5893u; /* DRSUB *AR3+,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x1534u;
    s.data[0x1301] = 0x3456u;
    s.a = 0x56783933LL;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != -0x414304ddLL ||
        s.ar[3] != 0x1302u) {
        fprintf(stderr, "C16 DRSUB A/++ mismatch A=%010llx AR3=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL), s.ar[3]);
        return 1;
    }

    /* In double-precision mode T is replicated into both halves (T:T), not
     * merely shifted into the high half (SPRU172C DADST example 2). */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5a83u; /* DADST *AR3,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x1534u;
    s.data[0x1301] = 0x3456u;
    s.t = 0x2345u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != 0x3879579bLL) {
        fprintf(stderr, "DADST T:T mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    /* In C16 mode the high lane is a signed 17-bit operation stored in the
     * accumulator's 24-bit [39:16] field.  A carry/borrow must therefore be
     * sign-extended through the guard bits; only the low lane wraps at 16
     * bits.  Set OVM as well: C16 results are never saturated. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5a83u; /* DADST *AR3,A: 0x7fff + 1 -> +0x8000 */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x7fffu;
    s.data[0x1301] = 0x0000u;
    s.t = 1;
    s.st1 = ST1_C16 | ST1_OVM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != 0x008000ffffULL) {
        fprintf(stderr, "DADST high-carry guard mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffULL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5b83u; /* DADST *AR3,B: 0x8000 + (-1) -> -0x8001 */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x8000u;
    s.data[0x1301] = 0xffffu;
    s.t = (uint16_t)-1;
    s.st1 = ST1_C16 | ST1_OVM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0xff7fff0000ULL) {
        fprintf(stderr, "DADST high-borrow guard mismatch B=%010llx\n",
                (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5e83u; /* DSADT *AR3,A: 0x8000 - 1 -> -0x8001 */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x8000u;
    s.data[0x1301] = 0x0000u;
    s.t = 1;
    s.st1 = ST1_C16 | ST1_OVM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != 0xff7fff0001ULL) {
        fprintf(stderr, "DSADT high-borrow guard mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffULL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5f83u; /* DSADT *AR3,B: 0x7fff - 1 -> +0x7ffe */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x7fffu;
    s.data[0x1301] = 0xffffu;
    s.t = 1;
    s.st1 = ST1_C16 | ST1_OVM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0x007ffe0000ULL) {
        fprintf(stderr, "DSADT high-lane compatibility mismatch B=%010llx\n",
                (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }

    /* Captured ROM6 8250 DSADT C16=1 polarity: Lmem=FFDA:000C,
     * T=0024 gives B=FFFF:B600:30.  The low lane has no carry, so TI sets
     * C even when incoming C is clear; the long operand advances AR5 by two. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5f95u; /* DSADT *AR5+,B */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.data[0x1300] = 0xffdau;
    s.data[0x1301] = 0x000cu;
    s.t = 0x0024u;
    s.st0 = 0;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0xffffb60030ULL ||
        (s.st0 & ST0_C) == 0 || s.ar[5] != 0x1302u) {
        fprintf(stderr, "DSADT captured 8250 C16 mismatch B=%010llx ST0=%04x AR5=%04x\n",
                (unsigned long long)(s.b & 0xffffffffffLL), s.st0, s.ar[5]);
        return 1;
    }

    /* Captured ROM6 8210 polarity: Lmem=001B:FFE3, T=FFEE gives
     * B=0000:2D:FFD1; the low lane carries, so C is cleared. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5f95u; /* DSADT *AR5+,B */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.data[0x1300] = 0x001bu;
    s.data[0x1301] = 0xffe3u;
    s.t = 0xffeeu;
    s.st0 = ST0_C;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0x002dffd1ULL ||
        (s.st0 & ST0_C) != 0 || s.ar[5] != 0x1302u) {
        fprintf(stderr, "DSADT captured 8210 C16 mismatch B=%010llx ST0=%04x AR5=%04x\n",
                (unsigned long long)(s.b & 0xffffffffffLL), s.st0, s.ar[5]);
        return 1;
    }

    /* Captured 8250 DSADT A form: Lmem=FE00:FE00, T=FFD6.  The unsigned
     * low-lane sum is 0x1FDD6, so C must clear even though T is negative
     * when viewed as a signed 16-bit operand. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x5e85u; /* DSADT *AR5,A */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.data[0x1300u] = 0xfe00u;
    s.data[0x1301u] = 0xfe00u;
    s.a = (int64_t)UINT64_C(0xffffd6fe2a);
    s.t = 0xffd6u;
    s.st0 = ST0_C;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != UINT64_C(0xfffe2afdd6) ||
        (s.st0 & ST0_C) != 0 || s.ar[5] != 0x1300u) {
        fprintf(stderr, "DSADT captured 8250 A negative-T mismatch A=%010llx ST0=%04x AR5=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL), s.st0, s.ar[5]);
        return 1;
    }

    /* Captured 8210 DSADT B form: Lmem=FE00:FE00, T=FFFF.  The unsigned
     * low-lane sum is 0x1FDFF, so C must clear and AR5 advances by two. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100u] = 0x5f95u; /* DSADT *AR5+,B */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.data[0x1300u] = 0xfe00u;
    s.data[0x1301u] = 0xfe00u;
    s.b = (int64_t)UINT64_C(0xfffe15fdeb);
    s.t = 0xffffu;
    s.st0 = ST0_C;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != UINT64_C(0xfffe01fdff) ||
        (s.st0 & ST0_C) != 0 || s.ar[5] != 0x1302u) {
        fprintf(stderr, "DSADT captured 8210 B negative-T mismatch B=%010llx ST0=%04x AR5=%04x\n",
                (unsigned long long)(s.b & 0xffffffffffLL), s.st0, s.ar[5]);
        return 1;
    }

    /* Manual non-overflow examples remain unchanged in dual-16 mode: the
     * high negative result is sign-extended to 24 bits, while the low result
     * stays a 16-bit lane.  These also cover the A/B destination encodings. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5a83u; /* DADST *AR3,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x1534u;
    s.data[0x1301] = 0x3456u;
    s.t = 0x2345u;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.a & 0xffffffffffULL) != 0x0038791111ULL) {
        fprintf(stderr, "DADST C16 example mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffULL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x5f83u; /* DSADT *AR3,B */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 0x1534u;
    s.data[0x1301] = 0x3456u;
    s.t = 0x2345u;
    s.st1 = ST1_C16;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 ||
        ((uint64_t)s.b & 0xffffffffffULL) != 0xfff1ef579bULL) {
        fprintf(stderr, "DSADT C16 example mismatch B=%010llx\n",
                (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }

    /* SPRU172C SUBC takes its quotient-one branch only for ALU output > 0.
     * Exact equality must shift the original dividend and append zero. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x1e83u; /* SUBC *AR3,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300] = 2u;
    s.a = 2LL << 15;          /* A - (Smem << 15) == 0 */
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != (2LL << 16) || (s.st0 & ST0_C)) {
        fprintf(stderr, "SUBC equality mismatch A=%010llx ST0=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL), s.st0);
        return 1;
    }

    /* BRAF is the architectural block-repeat active control.  RSBX BRAF
     * must cancel the emulator's execution latch as well as the visible bit. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf6bfu; /* RSBX BRAF */
    s.pc = 0x0100u;
    s.st1 = ST1_BRAF | ST1_SXM;
    s.rptb_active = true;
    s.blob_loaded = true;
    s.running = true;
    c54x_run(&s, 1);
    if (s.pc != 0x0101u || s.rptb_active || (s.st1 & ST1_BRAF)) {
        fprintf(stderr, "RSBX BRAF failed to cancel block repeat active=%d ST1=%04x PC=%04x\n",
                s.rptb_active, s.st1, s.pc);
        return 1;
    }

    /* POPM ST1 is the resident ISR's final repeat-context restore. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x8a07u; /* POPM ST1 */
    s.pc = 0x0100u;
    s.sp = 0x0200u;
    s.data[0x0200u] = ST1_BRAF | ST1_SXM;
    s.brc = 3u;
    s.rsa = 0x0101u;
    s.rea = 0x0103u;
    s.blob_loaded = true;
    s.running = true;
    c54x_run(&s, 1);
    if (s.pc != 0x0101u || s.sp != 0x0201u || !s.rptb_active ||
        !(s.st1 & ST1_BRAF)) {
        fprintf(stderr, "POPM ST1 failed to restore BRAF active=%d ST1=%04x PC=%04x\n",
                s.rptb_active, s.st1, s.pc);
        return 1;
    }

    /* SPRU131G direct addressing: CPL=0 uses DP:dma; CPL=1 uses SP+dma. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x1005u; /* LD direct dma=5,A */
    s.pc = 0x0100u;
    s.st0 = 2u;               /* DP base = 0x0100 */
    s.sp = 0x0300u;
    s.data[0x0105u] = 0x1111u;
    s.data[0x0305u] = 0x2222u;
    s.blob_loaded = true;
    s.running = true;
    c54x_run(&s, 1);
    if ((uint16_t)s.a != 0x1111u) {
        fprintf(stderr, "CPL=0 direct address mismatch A=%04x\n", (uint16_t)s.a);
        return 1;
    }
    s.pc = 0x0100u;
    s.st1 |= ST1_CPL;
    s.running = true;
    c54x_run(&s, 1);
    if ((uint16_t)s.a != 0x2222u) {
        fprintf(stderr, "CPL=1 direct address mismatch A=%04x\n", (uint16_t)s.a);
        return 1;
    }

    /* A power-of-two BK uses that power's own alignment, not the next larger
     * region.  With BK=32, address 0x1520 belongs to the 0x1520 buffer; the
     * old K calculation incorrectly treated it as index 32 of base 0x1500. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x6ddcu; /* MAR *AR4+0% */
    s.pc = 0x0100u;
    s.ar[0] = 1u;
    s.ar[4] = 0x1520u;
    s.bk = 32u;
    s.blob_loaded = true;
    s.running = true;
    c54x_run(&s, 1);
    if (s.ar[4] != 0x1521u) {
        fprintf(stderr, "power-of-two circular base mismatch AR4=%04x\n", s.ar[4]);
        return 1;
    }

    /* Binutils/SPRU172C: 90/91 are ADD Xmem,SHFT,A/B and 92/93 are SUB.
     * Resident 0x9211 is the conditional TSC correlator body; treating this
     * family as a dual MAC corrupts both its packed-bit B and address state. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x9211u; /* SUB *AR3,1,A */
    s.pc = 0x0100u;
    s.ar[3] = 0x1300u;
    s.data[0x1300u] = 0xfff9u; /* -7 */
    s.a = 10;
    s.b = 0x12345678;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != 24 || s.b != 0x12345678 ||
        s.ar[3] != 0x1300u || s.pc != 0x0101u) {
        fprintf(stderr,
                "SUB Xmem,SHFT,A mismatch A=%010llx B=%010llx AR3=%04x PC=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.ar[3], s.pc);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0x9132u; /* ADD *AR5,2,B */
    s.pc = 0x0100u;
    s.ar[5] = 0x1300u;
    s.data[0x1300u] = 3u;
    s.a = 0x55;
    s.b = 7;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != 0x55 || s.b != 19 ||
        s.ar[5] != 0x1300u || s.pc != 0x0101u) {
        fprintf(stderr,
                "ADD Xmem,SHFT,B mismatch A=%010llx B=%010llx AR5=%04x PC=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.ar[5], s.pc);
        return 1;
    }

    /* SPRU172C: dual-memory ADD/SUB place Xmem and Ymem in accumulator
     * bits 31..16 before operating.  NSE-1 executes the exact 0xA201 SUB in
     * its GSM-FR input high-pass; leaving the result in the low half makes
     * the later STH B,1 quantize every microphone sample to zero. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xa201u; /* SUB *AR2,*AR3,A */
    s.pc = 0x0100u;
    s.ar[2] = 0x1300u;
    s.ar[3] = 0x1301u;
    s.data[0x1300u] = 0xfffcu; /* -4 */
    s.data[0x1301u] = 1u;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != -0x50000LL || s.pc != 0x0101u) {
        fprintf(stderr, "SUB Xmem,Ymem,A placement mismatch A=%010llx PC=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL), s.pc);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xa102u; /* ADD *AR2,*AR4,B */
    s.pc = 0x0100u;
    s.ar[2] = 0x1300u;
    s.ar[4] = 0x1301u;
    s.data[0x1300u] = 0xffffu;
    s.data[0x1301u] = 2u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.b != 0x100010000LL || s.pc != 0x0101u) {
        fprintf(stderr, "ADD Xmem,Ymem,B SXM=0 placement mismatch B=%010llx PC=%04x\n",
                (unsigned long long)(s.b & 0xffffffffffLL), s.pc);
        return 1;
    }

    /* SPRU172C shifted Smem/Xmem operands use SXM for the fill above the
     * source word.  The live SCH prologue executes 0x4497 (LD *AR7+,16,A)
     * followed by 0x4187 (SUB *AR7,16,A,B); exercise both zero-fill and
     * sign-fill, plus the shared B/A destination encodings. */
    {
        struct shifted_load_case {
            uint16_t op;
            uint16_t st1;
            int64_t want_a;
            int64_t want_b;
            const char *name;
        } cases[] = {
            { 0x4497u, 0,         0x00fff00000LL, 0x2222, "LD A SXM=0" },
            { 0x4497u, ST1_SXM,   -0x00100000LL,   0x2222, "LD A SXM=1" },
            { 0x4597u, 0,         0x1111,           0x00fff00000LL, "LD B SXM=0" },
            { 0x4597u, ST1_SXM,   0x1111,          -0x00100000LL,   "LD B SXM=1" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.pc = 0x0100u;
            s.ar[7] = 0x1300u;
            s.data[0x1300u] = 0xfff0u;
            s.a = 0x1111;
            s.b = 0x2222;
            s.st1 = cases[i].st1;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.a != cases[i].want_a ||
                s.b != cases[i].want_b || s.ar[7] != 0x1301u) {
                fprintf(stderr,
                        "%s mismatch A=%010llx B=%010llx AR7=%04x\n",
                        cases[i].name,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL), s.ar[7]);
                return 1;
            }
        }

        struct shifted_sub_case {
            uint16_t op;
            uint16_t st1;
            int64_t want_a;
            int64_t want_b;
            const char *name;
        } sub_cases[] = {
            { 0x4187u, 0,       0, -(int64_t)0xfff00000LL, "SUB A->B SXM=0" },
            { 0x4187u, ST1_SXM, 0,  0x00100000LL,            "SUB A->B SXM=1" },
            { 0x4287u, 0,       -(int64_t)0xfff00000LL, 0,  "SUB B->A SXM=0" },
            { 0x4287u, ST1_SXM,  0x00100000LL,            0, "SUB B->A SXM=1" },
        };
        for (size_t i = 0; i < sizeof sub_cases / sizeof sub_cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = sub_cases[i].op;
            s.pc = 0x0100u;
            s.ar[7] = 0x1300u;
            s.data[0x1300u] = 0xfff0u;
            s.a = 0;
            s.b = 0;
            if (sub_cases[i].op == 0x4187u) s.b = 0x2222;
            else                            s.a = 0x1111;
            s.st1 = sub_cases[i].st1;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.a != sub_cases[i].want_a ||
                s.b != sub_cases[i].want_b || s.ar[7] != 0x1300u) {
                fprintf(stderr,
                        "%s mismatch A=%010llx B=%010llx AR7=%04x\n",
                        sub_cases[i].name,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL), s.ar[7]);
                return 1;
            }
        }

        /* The 3C-3F Smem ADD family shares the same shifted operand rule. */
        for (unsigned sxm = 0; sxm <= 1; sxm++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = 0x3c83u; /* ADD *AR3,16,A */
            s.pc = 0x0100u;
            s.ar[3] = 0x1300u;
            s.data[0x1300u] = 0xfff0u;
            s.st1 = sxm ? ST1_SXM : 0;
            s.blob_loaded = true;
            s.running = true;
            int64_t want = sxm ? -0x00100000LL : 0x00fff00000LL;
            if (c54x_run(&s, 1) <= 0 || s.a != want) {
                fprintf(stderr, "ADD Smem,16 SXM=%u mismatch A=%010llx\n",
                        sxm, (unsigned long long)(s.a & 0xffffffffffLL));
                return 1;
            }
        }
    }

    /* XC counts fetched program words, not decoded instructions (SPRU172C
     * 4-198/4-199).  XC 2 over a two-word instruction must skip exactly the
     * opcode plus its operand; the following one-word instruction remains the
     * next PC.  The old core decoded the skipped region and skipped one extra
     * instruction here. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xff4cu; /* XC 2, BNEQ */
    s.prog[0x0101] = 0xf020u; /* two-word LD #lk,A */
    s.prog[0x0102] = 0x1234u;
    s.prog[0x0103] = 0xe801u; /* following one-word A=#1 */
    s.a = 0x55;
    s.b = 0;                  /* BNEQ false */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0103u || s.a != 0x55 ||
        s.xc_guard != 0) {
        fprintf(stderr,
                "XC2 false/two-word mismatch PC=%04x A=%010llx guard=%u\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned)s.xc_guard);
        return 1;
    }

    /* XC 2 true over the same two-word instruction retires both controlled
     * words in one execution and releases the interrupt guard immediately. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xff4cu; /* XC 2, BNEQ */
    s.prog[0x0101] = 0xf020u; /* two-word LD #lk,A */
    s.prog[0x0102] = 0x1234u;
    s.b = 1;                  /* BNEQ true */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.xc_guard != 2u ||
        c54x_run(&s, 1) <= 0 || s.pc != 0x0103u || s.a != 0x1234 ||
        s.xc_guard != 0) {
        fprintf(stderr,
                "XC2 true/two-word mismatch PC=%04x A=%010llx guard=%u\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned)s.xc_guard);
        return 1;
    }

    /* The two one-word forms are the other legal XC 2 shape. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xff4cu; /* XC 2, BNEQ */
    s.prog[0x0101] = 0xe801u; /* A=#1 */
    s.prog[0x0102] = 0xe802u; /* A=#2 */
    s.a = 0x55;
    s.b = 0;                  /* false: skip both words */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0103u || s.a != 0x55) {
        fprintf(stderr, "XC2 false/two-one-word mismatch PC=%04x A=%010llx\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xff4cu; /* XC 2, BNEQ */
    s.prog[0x0101] = 0xe801u; /* A=#1 */
    s.prog[0x0102] = 0xe802u; /* A=#2 */
    s.b = 1;                  /* true: execute both words */
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.xc_guard != 2u ||
        c54x_run(&s, 2) != 2 || s.pc != 0x0103u || s.a != 2 ||
        s.xc_guard != 0) {
        fprintf(stderr,
                "XC2 true/two-one-word mismatch PC=%04x A=%010llx guard=%u\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned)s.xc_guard);
        return 1;
    }

    /* MAX/MIN tie semantics are not a no-op on C: SPRU172C's equal-operand
     * examples take the B-selected arm and set carry.  The SCH path newly
     * executes MIN A at 0x4308 with A == B, so guard both forms explicitly. */
    unsetenv("C54X_MAXMIN_LEGACY");
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf487u; /* MIN A */
    s.a = 0x123456u;
    s.b = 0x123456u;
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.a != 0x123456u ||
        (s.st0 & ST0_C) == 0) {
        fprintf(stderr, "MIN tie mismatch A=%010llx B=%010llx ST0=%04x PC=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.st0,
                (uint16_t)s.pc);
        return 1;
    }
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf486u; /* MAX A */
    s.a = 0x123456u;
    s.b = 0x123456u;
    s.pc = 0x0100u;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.a != 0x123456u ||
        (s.st0 & ST0_C) == 0) {
        fprintf(stderr, "MAX tie mismatch A=%010llx B=%010llx ST0=%04x PC=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.st0,
                (uint16_t)s.pc);
        return 1;
    }

    /* MAX/MIN's D bit selects the destination accumulator, not the source
     * selected by the comparison.  In particular, ROM 0x89aa is F586
     * (MAX B) after A=0: it must clamp B to zero while preserving A.  Cover
     * the manual's strict comparison/C rule, equality (B-selected), both
     * destinations, and the corresponding MIN B sibling. */
    {
        struct maxmin_case {
            uint16_t op;
            int64_t a;
            int64_t b;
            int64_t want_a;
            int64_t want_b;
            int want_c;
            const char *name;
        } cases[] = {
            { 0xf486u,  5,  3,  5,  3, 0, "MAX A selects A" },
            { 0xf486u,  3,  5,  5,  5, 1, "MAX A selects B" },
            { 0xf486u,  7,  7,  7,  7, 1, "MAX A tie" },
            { 0xf586u,  5,  3,  5,  5, 0, "MAX B selects A" },
            { 0xf586u,  3,  5,  3,  5, 1, "MAX B selects B" },
            { 0xf586u,  7,  7,  7,  7, 1, "MAX B tie" },
            { 0xf586u,  0, -7,  0,  0, 0, "MAX B clamp negative" },
            { 0xf586u,  0,  7,  0,  7, 1, "MAX B positive" },
            { 0xf487u,  3,  5,  3,  5, 0, "MIN A selects A" },
            { 0xf487u,  5,  3,  3,  3, 1, "MIN A selects B" },
            { 0xf487u,  7,  7,  7,  7, 1, "MIN A tie" },
            { 0xf587u,  3,  5,  3,  3, 0, "MIN B selects A" },
            { 0xf587u,  5,  3,  5,  3, 1, "MIN B selects B" },
            { 0xf587u,  7,  7,  7,  7, 1, "MIN B tie" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.a = cases[i].a;
            s.b = cases[i].b;
            s.st0 = ST0_C; /* exercise both carry outcomes */
            s.pc = 0x0100u;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
                s.a != cases[i].want_a || s.b != cases[i].want_b ||
                !!(s.st0 & ST0_C) != cases[i].want_c) {
                fprintf(stderr,
                        "%s mismatch A=%010llx B=%010llx C=%u PC=%04x\n",
                        cases[i].name,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL),
                        !!(s.st0 & ST0_C), (uint16_t)s.pc);
                return 1;
            }
        }
    }

    /* MACA[R]/MPYA use signed A(32-16), a 17-bit multiplier operand.  A
     * value with only guard bit 32 set is -65536 in that field; truncating to
     * A(31-16) incorrectly turns it into zero. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf689u; /* MACAR T,B,A */
    s.pc = 0x0100u;
    s.a = 1LL << 32;          /* A(32-16) = 0x10000 = -65536 (17-bit) */
    s.b = 0;
    s.t = 1;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != -65536LL) {
        fprintf(stderr, "MACAR A(32-16) guard-bit mismatch A=%010llx\n",
                (unsigned long long)(s.a & 0xffffffffffLL));
        return 1;
    }

    /* SPRU172C p.4-104: MPYA syntax 2 is `dst = T * A(32-16)`, not an
     * accumulate.  Exercise both encoded destinations with signed operands,
     * nonzero pre-existing destinations, and the 17-bit A high operand. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf48cu; /* MPYA A */
    s.pc = 0x0100u;
    s.a = ((int64_t)5 << 16) | 0x1234; /* A(32-16)=+5; low word is stale */
    s.b = 0x123456789LL;               /* must remain untouched */
    s.t = (uint16_t)-3;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != -15 || s.b != 0x123456789LL ||
        s.t != (uint16_t)-3) {
        fprintf(stderr,
                "MPYA A overwrite mismatch A=%010llx B=%010llx T=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.t);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf58cu; /* MPYA B */
    s.pc = 0x0100u;
    s.a = -((int64_t)4 << 16) + 0x5678; /* A(32-16)=-4 */
    int64_t mpya_a_before = s.a;
    s.b = 0x00000012345LL;              /* must be overwritten */
    s.t = (uint16_t)-3;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.b != 12 || s.a != mpya_a_before ||
        s.t != (uint16_t)-3) {
        fprintf(stderr,
                "MPYA B overwrite mismatch A=%010llx B=%010llx T=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.t);
        return 1;
    }

    /* FRCT doubles the product before the syntax-2 overwrite; it does not
     * turn the operation back into an accumulator.  F48C/F58C share the live
     * generic decode arm; the mirrored legacy arm is kept semantically equal. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf58cu; /* MPYA B, FRCT */
    s.pc = 0x0100u;
    s.a = -((int64_t)6 << 16) + 0x1111; /* A(32-16)=-6 */
    mpya_a_before = s.a;
    s.b = 0x777777777LL;
    s.t = 7;
    s.st1 = ST1_FRCT;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.b != -84 || s.a != mpya_a_before ||
        s.t != 7) {
        fprintf(stderr,
                "MPYA FRCT overwrite mismatch A=%010llx B=%010llx T=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned long long)(s.b & 0xffffffffffLL), s.t);
        return 1;
    }

    /* SPRU172C p.4-101/4-82: the two-word 0x62-0x67 forms are
     *   MPY Smem,#lk,dst       dst = Smem * #lk, T = Smem
     *   MAC Smem,#lk,src[,dst] dst = src + Smem * #lk, T = Smem.
     * Exercise both MPY destinations and all MAC source/destination pairs.
     * A signed Smem, a sentinel T, the optional FRCT product shift, and the
     * two-word PC advance make this catch a missing T write without changing
     * the already-correct arithmetic contract. */
    {
        struct immediate_mul_case {
            uint16_t op;
            int64_t a;
            int64_t b;
            int64_t want_a;
            int64_t want_b;
            uint16_t st1;
            const char *name;
        } cases[] = {
            { 0x6220u, 0x1111,       0x2222,       -6,          0x2222,       0,          "MPY A" },
            { 0x6320u, 0x1111,       0x2222,       0x1111,      -12,          ST1_FRCT,   "MPY B FRCT" },
            { 0x6420u, 100,          0x777777777LL, 94,         0x777777777LL, 0,          "MAC A->A" },
            { 0x6520u, 100,          200,          100,         94,            0,          "MAC A->B" },
            { 0x6620u, 200,          100,          94,          100,           0,          "MAC B->A" },
            { 0x6720u, 0x666666666LL, 100,          0x666666666LL, 94,         0,          "MAC B->B" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.prog[0x0101] = 3u;       /* #lk */
            s.data[0x0020] = 0xfffeu;  /* Smem = -2 */
            s.pc = 0x0100u;
            s.a = cases[i].a;
            s.b = cases[i].b;
            s.t = 0x1357u;             /* sentinel: must become Smem */
            s.st1 = cases[i].st1;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0102u ||
                s.a != cases[i].want_a || s.b != cases[i].want_b ||
                s.t != 0xfffeu) {
                fprintf(stderr,
                        "%s mismatch PC=%04x A=%010llx B=%010llx T=%04x\n",
                        cases[i].name, (uint16_t)s.pc,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL), s.t);
                return 1;
            }
        }
    }

    /* SPRU172C p.4-74/4-76: A8-AF are one-word parallel instructions:
     *   LD Xmem,dst || MAC[R]/MAS[R] Ymem,dst_
     * The load is SXM-aware Xmem<<16; the multiply uses the old T*Ymem and
     * leaves T unchanged. Rounding applies to the complete add/sub result,
     * then clears bits 15:0. Exercise every load/destination pairing, both
     * R families, signed Xmem under SXM=0/1, FRCT, and a differing Ymem. */
    {
        struct parallel_mul_case {
            uint16_t op;
            uint16_t xval;
            int64_t a;
            int64_t b;
            int64_t want_a;
            int64_t want_b;
            uint16_t st1;
            const char *name;
        } cases[] = {
            { 0xa823u, 0x1234u, 0x1111,          100,           0x12340000LL, 114,          0,        "LD A || MAC B" },
            { 0xa923u, 0x2345u, 100,              0x2222,       114,           0x23450000LL, 0,        "LD B || MAC A" },
            { 0xac23u, 0x3456u, 0x3333,          100,           0x34560000LL, 86,           0,        "LD A || MAS B" },
            { 0xad23u, 0x4567u, 100,              0x4444,       86,            0x45670000LL, 0,        "LD B || MAS A" },
            { 0xaa23u, 0x5678u, 0x5555,          0x9000,       0x56780000LL, 0x00010000LL, 0,        "LD A || MACR B" },
            { 0xab23u, 0x6789u, 0x9000,           0x6666,       0x00010000LL, 0x67890000LL, 0,        "LD B || MACR A" },
            { 0xae23u, 0x789au, 0x7777,          0x19000,      0x789a0000LL, 0x00020000LL, 0,        "LD A || MASR B" },
            { 0xaf23u, 0x89abu, 0x19000,         0x8888,       0x00020000LL, 0x89ab0000LL, 0,        "LD B || MASR A" },
            { 0xa823u, 0xFFFFu, 0x9999,          100,           0xFFFF0000LL, 114,          0,        "LD A unsigned SXM" },
            { 0xa823u, 0xFFFFu, 0x9999,          100,          -65536,         114,          ST1_SXM,  "LD A signed SXM" },
            { 0xa823u, 0x1111u, 0x9999,          100,           0x11110000LL, 128,          ST1_FRCT, "LD A FRCT" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.ar[4] = 0x0100u;
            s.ar[5] = 0x0200u;
            s.data[0x0100] = cases[i].xval;
            s.data[0x0200] = 2u;        /* Ymem differs from sentinel T=7 */
            s.pc = 0x0100u;
            s.a = cases[i].a;
            s.b = cases[i].b;
            s.t = 7u;                   /* old T is the multiplier */
            s.st1 = cases[i].st1;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
                s.a != cases[i].want_a || s.b != cases[i].want_b || s.t != 7u) {
                fprintf(stderr,
                        "%s mismatch PC=%04x A=%010llx B=%010llx T=%04x\n",
                        cases[i].name, (uint16_t)s.pc,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL), s.t);
                return 1;
            }
        }

        /* Xmem/Ymem are read before their post-increments. */
        memset(&s, 0, sizeof s);
        s.prog[0x0100] = 0xa8abu;       /* LD *AR4+,A || MAC *AR5+,B */
        s.ar[4] = 0x0300u;
        s.ar[5] = 0x0400u;
        s.data[0x0300] = 0xfffeu;       /* Xmem = -2 */
        s.data[0x0400] = 2u;             /* Ymem = +2 */
        s.a = 0x1111;
        s.b = 100;
        s.t = 7u;
        s.st1 = ST1_SXM;
        s.pc = 0x0100u;
        s.blob_loaded = true;
        s.running = true;
        if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.a != -131072 ||
            s.b != 114 || s.t != 7u || s.ar[4] != 0x0301u ||
            s.ar[5] != 0x0401u) {
            fprintf(stderr,
                    "LD||MAC postmodify mismatch PC=%04x A=%010llx B=%010llx "
                    "T=%04x AR4=%04x AR5=%04x\n",
                    (uint16_t)s.pc,
                    (unsigned long long)(s.a & 0xffffffffffLL),
                    (unsigned long long)(s.b & 0xffffffffffLL), s.t,
                    s.ar[4], s.ar[5]);
            return 1;
        }
    }

    /* SPRU172C p.4-144: ROLTC uses the old TC as bit 0, shifts body bit 31
     * into C, leaves TC unchanged, and clears accumulator guard bits 39:32.
     * Exercise both destinations with nonzero guards and both outgoing-bit
     * cases; seed C opposite to the expected outgoing value. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf492u; /* ROLTC A */
    s.pc = 0x0100u;
    s.a = 0xa580000001LL;     /* guards nonzero, body bit31=1 */
    s.st0 = ST0_TC;           /* TC=1 enters bit 0; C starts clear */
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.a != 0x0000000003LL ||
        (s.st0 & ST0_C) == 0 || (s.st0 & ST0_TC) == 0) {
        fprintf(stderr, "ROLTC A mismatch A=%010llx ST0=%04x\n",
                (unsigned long long)(s.a & 0xffffffffffLL), s.st0);
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf592u; /* ROLTC B */
    s.pc = 0x0100u;
    s.b = 0x5a40000001LL;      /* guards nonzero, body bit31=0 */
    s.st0 = ST0_C;             /* TC=0 enters bit 0; C starts set */
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.b != 0x0000000080000002LL ||
        (s.st0 & ST0_C) != 0 || (s.st0 & ST0_TC) != 0) {
        fprintf(stderr, "ROLTC B mismatch B=%010llx ST0=%04x\n",
                (unsigned long long)(s.b & 0xffffffffffULL), s.st0);
        return 1;
    }

    /* SPRU172C p.4-66/68: syntax-6 LD #K,dst takes an unsigned 8-bit K,
     * independent of SXM.  At ROM 0x602D-0x602E, E986 loads B=#86 and F2A0
     * is OR B,+0,A.  A=0x8000 must therefore become 0x8086, never 0xFF86. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xe986u; /* LD #86h, B */
    s.prog[0x0101] = 0xf2a0u; /* OR B, +0, A */
    s.pc = 0x0100u;
    s.a = 0x000000008000LL;
    s.b = 0x123456789LL;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.b != 0x0000000086LL) {
        fprintf(stderr, "LD #86 SXM mismatch PC=%04x B=%010llx\n",
                (uint16_t)s.pc, (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0102u || s.a != 0x000000008086LL ||
        s.b != 0x0000000086LL) {
        fprintf(stderr, "E986/F2A0 mismatch PC=%04x A=%010llx B=%010llx\n",
                (uint16_t)s.pc,
                (unsigned long long)(s.a & 0xffffffffffULL),
                (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }

    /* High-bit K values must also stay unsigned and clear stale accumulator
     * guards/body bits.  Exercise both accumulator destinations with SXM set. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xe8f8u; /* LD #F8h, A */
    s.pc = 0x0100u;
    s.a = 0x7abcdef01LL;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.a != 0x00000000f8LL) {
        fprintf(stderr, "E8F8 SXM mismatch PC=%04x A=%010llx\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffULL));
        return 1;
    }

    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xe9f8u; /* LD #F8h, B */
    s.pc = 0x0100u;
    s.b = 0x7abcdef01LL;
    s.st1 = ST1_SXM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.b != 0x00000000f8LL) {
        fprintf(stderr, "E9F8 SXM mismatch PC=%04x B=%010llx\n",
                (uint16_t)s.pc, (unsigned long long)(s.b & 0xffffffffffULL));
        return 1;
    }

    /* SPRU172C p.4-52: EXP stores (# leading sign bits - 8) in T, with
     * zero as the explicit special case.  Thus -1 has the maximum exponent
     * 31, +1 has 30, and guard/body boundaries expose the signed range -8..31.
     * Exercise both source selectors, preserve the source accumulator, and
     * use a sentinel T so the result cannot be mistaken for stale state. */
    {
        struct exp_case {
            uint16_t op;
            int64_t value;
            int16_t want_t;
            const char *name;
        } cases[] = {
            { 0xf48eu, -1,                    31, "EXP A -1" },
            { 0xf58eu, -1,                    31, "EXP B -1" },
            { 0xf48eu, 0,                      0, "EXP A zero" },
            { 0xf58eu, 0,                      0, "EXP B zero" },
            { 0xf48eu, 1,                     30, "EXP A +1" },
            { 0xf58eu, 1,                     30, "EXP B +1" },
            { 0xf48eu, -0x8000000000LL,       -8, "EXP A most-negative" },
            { 0xf58eu, -0x8000000000LL,       -8, "EXP B most-negative" },
            { 0xf48eu, 0x0000000080000000LL, -1, "EXP A body edge" },
            { 0xf58eu, 0x0000000080000000LL, -1, "EXP B body edge" },
            { 0xf48eu, 0x0000000100000000LL, -2, "EXP A guard edge" },
            { 0xf58eu, 0x0000000100000000LL, -2, "EXP B guard edge" },
            { 0xf48eu, -53,                    25, "EXP A manual example" },
            { 0xf58eu, -53,                    25, "EXP B negative" },
            { 0xf48eu, 0x0785432105LL,         -4, "EXP A guard example" },
            { 0xf58eu, 0x0785432105LL,         -4, "EXP B guard example" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            int src_b = (cases[i].op >> 8) & 1;
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.pc = 0x0100u;
            s.a = src_b ? 0x123456789LL : cases[i].value;
            s.b = src_b ? cases[i].value : 0x123456789LL;
            s.t = 0x1357u;                 /* sentinel */
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
                s.t != (uint16_t)cases[i].want_t ||
                (src_b ? s.b != cases[i].value : s.a != cases[i].value)) {
                fprintf(stderr,
                        "%s mismatch PC=%04x A=%010llx B=%010llx T=%04x\n",
                        cases[i].name, (uint16_t)s.pc,
                        (unsigned long long)(s.a & 0xffffffffffLL),
                        (unsigned long long)(s.b & 0xffffffffffLL), s.t);
                return 1;
            }
        }
    }

    /* SPRU172C p.4-155: SFTA uses src((-SHIFT)-1) for C on right shifts,
     * src(39-SHIFT) on nonnegative shifts (including shift zero), and SXM
     * selects sign versus zero fill on right shifts.  The five-bit field
     * encodes -16..+15.  Exercise both source/destination selectors, the
     * 40-bit sign/guard boundary, and preservation when A and B differ. */
    {
        struct sfta_case {
            uint16_t op;
            int64_t a;
            int64_t b;
            int64_t want_a;
            int64_t want_b;
            uint16_t st1;
            int want_c;
            const char *name;
        } cases[] = {
            { 0xf57fu, -3,                 0x123456789LL,
              -3,                 -2,                 ST1_SXM, 1, "SFTA A,-1,B SXM" },
            { 0xf67fu, 0x123456789LL,     -3,
              0x7ffffffffeLL,     -3,                 0,        1, "SFTA B,-1,A zero-fill" },
            { 0xf561u, 1,                  0x123456789LL,
              1,                  2,                  0,        0, "SFTA A,+1,B" },
            { 0xf66fu, 0x123456789LL,      0x01000000LL,
              -0x8000000000LL,    0x01000000LL,      0,        1, "SFTA B,+15,A" },
            { 0xf470u, -1,                 0x123456789LL,
              -1,                 0x123456789LL,     ST1_SXM, 1, "SFTA A,-16,A SXM" },
            { 0xf770u, 0x123456789LL,      -1,
              0x123456789LL,       0x0000000000ffffffLL, 0,    1, "SFTA B,-16,B zero-fill" },
            { 0xf560u, -0x8000000000LL,    0x123456789LL,
              -0x8000000000LL,    -0x8000000000LL,   0,        1, "SFTA A,0,B bit39 carry" },
            { 0xf660u, 0x123456789LL,      0,
              0,                  0,                  0,        0, "SFTA B,0,A bit39 clear" },
            { 0xf461u, -0x8000000000LL,    0x123456789LL,
              0,                  0x123456789LL,     0,        0, "SFTA A,+1,A guard clear" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.pc = 0x0100u;
            s.a = cases[i].a;
            s.b = cases[i].b;
            s.st0 = ST0_C;                 /* every case must update C */
            s.st1 = cases[i].st1;
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
                s.a != cases[i].want_a || s.b != cases[i].want_b ||
                (!!(s.st0 & ST0_C) != cases[i].want_c)) {
                fprintf(stderr,
                        "%s mismatch PC=%04x A=%010llx B=%010llx ST0=%04x\n",
                        cases[i].name, (uint16_t)s.pc,
                        (unsigned long long)(s.a & 0xffffffffffULL),
                        (unsigned long long)(s.b & 0xffffffffffULL), s.st0);
                return 1;
            }
        }
    }

    /* SPRU172C p.4-155 marks SFTA as affected by OVM and affecting the
     * destination overflow flag.  This is the exact positive-overflow shape
     * observed in the resident AA68 speech-gain loop: without saturation,
     * the following STH turns 0x9d6e into a negative Q15 coefficient. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xf461u; /* SFTA A,1 */
    s.pc = 0x0100u;
    s.a = 0x004eb73c0cLL;
    s.st1 = ST1_OVM;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
        s.a != 0x007fffffffLL || (s.st0 & ST0_OVA) == 0u) {
        fprintf(stderr,
                "SFTA OVM positive saturation mismatch PC=%04x A=%010llx ST0=%04x\n",
                (uint16_t)s.pc,
                (unsigned long long)(s.a & 0xffffffffffULL), s.st0);
        return 1;
    }

    /* SPRU172C p.4-158: SFTL shifts only accumulator body bits 31:0,
     * clears guards 39:32, and updates C from the outgoing body bit.  The
     * four encodings exercise the three live decoder copies: F0/F1, F2, and
     * F3, covering A/B source and destination routing. */
    {
        struct sftl_case {
            uint16_t op;
            int64_t a;
            int64_t b;
            int64_t want_a;
            int64_t want_b;
            int want_c;
            const char *name;
        } cases[] = {
            { 0xf0e1u, 0xa580000001LL, 0xcd12345678LL,
              0x0000000002LL, 0xcd12345678LL, 1, "SFTL A,+1,A bit31" },
            { 0xf1ffu, 0xa580000001LL, 0xcd12345678LL,
              0xa580000001LL, 0x0040000000LL, 1, "SFTL A,-1,B bit0" },
            { 0xf2f0u, 0xa512345678LL, 0xb5ffff8000LL,
              0x000000ffffLL, 0xb5ffff8000LL, 1, "SFTL B,-16,A" },
            { 0xf3efu, 0xcd12345678LL, 0xb500020001LL,
              0xcd12345678LL, 0x000000008000LL, 1, "SFTL B,+15,B" },
            { 0xf2e0u, 0xa512345678LL, 0xb5deadbeefLL,
              0x0000deadbeefLL, 0xb5deadbeefLL, 0, "SFTL B,0,A guards/C" },
        };
        for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
            memset(&s, 0, sizeof s);
            s.prog[0x0100] = cases[i].op;
            s.pc = 0x0100u;
            s.a = cases[i].a;
            s.b = cases[i].b;
            s.st0 = ST0_C;                 /* shift zero must clear C */
            s.blob_loaded = true;
            s.running = true;
            if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u ||
                s.a != cases[i].want_a || s.b != cases[i].want_b ||
                (!!(s.st0 & ST0_C) != cases[i].want_c)) {
                fprintf(stderr,
                        "%s mismatch PC=%04x A=%010llx B=%010llx ST0=%04x\n",
                        cases[i].name, (uint16_t)s.pc,
                        (unsigned long long)(s.a & 0xffffffffffULL),
                        (unsigned long long)(s.b & 0xffffffffffULL), s.st0);
                return 1;
            }
        }
    }

    /* With the opt-in two-cycle sample, XC 1,TC at 0x7324 uses hist[1]
     * (after 0x7322), so sampled TC=0 skips B=-B despite live TC=1. */
    memset(&s, 0, sizeof s);
    setenv("DSP54_XC_SAMPLE2_7324", "1", 1);
    s.prog[0x7324] = 0xfd30u; /* XC 1, TC */
    s.prog[0x7325] = 0xf784u; /* B = -B */
    s.pc = 0x7324u;
    s.b = 3;
    s.st0 = ST0_TC;            /* live condition differs from sampled state */
    s.xc_hist_valid = 2u;
    s.xc_hist[1].st0 = 0;
    s.xc_hist[1].a = s.a;
    s.xc_hist[1].b = s.b;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x7326u || s.b != 3 ||
        s.xc_guard != 0) {
        fprintf(stderr,
                "XC sample-two mismatch PC=%04x B=%010llx guard=%u\n",
                (uint16_t)s.pc, (unsigned long long)(s.b & 0xffffffffffLL),
                (unsigned)s.xc_guard);
        return 1;
    }
    unsetenv("DSP54_XC_SAMPLE2_7324");

    /* The retired-boundary history cannot represent the interrupt-return
     * hazard seen by the first corrected SCH replay: ST1=pop at 0x3595 is the
     * two-cycle sample while ST0=pop at 0x3596 changes TC immediately before
     * XC 0x7324.  Exercise the cycle-history discriminator separately. */
    memset(&s, 0, sizeof s);
    s.prog[0x7324] = 0xfd30u; /* XC 1, TC */
    s.prog[0x7325] = 0xf784u; /* B = -B */
    s.pc = 0x7324u;
    s.b = 3;
    s.st0 = ST0_TC;
    s.xc_cycle_cursor = 6u;
    s.xc_cycle_hist_valid = 3u;
    s.xc_cycle_hist[0].end_cycle = 1u;
    s.xc_cycle_hist[1].end_cycle = 2u;
    s.xc_cycle_hist[2].end_cycle = 4u;
    s.xc_cycle_hist[2].st0 = 0;
    s.xc_cycle_hist[2].a = s.a;
    s.xc_cycle_hist[2].b = s.b;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x7326u || s.b != 3 ||
        s.xc_guard != 0) {
        fprintf(stderr,
                "XC cycle-sample mismatch PC=%04x B=%010llx guard=%u\n",
                (uint16_t)s.pc, (unsigned long long)(s.b & 0xffffffffffLL),
                (unsigned)s.xc_guard);
        return 1;
    }
    /* An interrupt pending at the end of an XC-controlled two-word region is
     * deliverable before the following instruction, but never in the middle
     * of the two-word target.  Vec 18 is used so the test remains independent
     * of the RF bridge. */
    memset(&s, 0, sizeof s);
    s.prog[0x0100] = 0xff4cu; /* XC 2, BNEQ */
    s.prog[0x0101] = 0xf020u; /* two-word LD #lk,A */
    s.prog[0x0102] = 0x1234u;
    s.prog[0x0048] = 0xe807u; /* pending vec 18 handler: A=#7 */
    s.b = 1;
    s.pc = 0x0100u;
    s.imr = (uint16_t)(1u << 2);
    s.no_xpc = true;
    s.blob_loaded = true;
    s.running = true;
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0101u || s.xc_guard != 2u) {
        fprintf(stderr, "XC interrupt armed-state mismatch PC=%04x guard=%u\n",
                (uint16_t)s.pc, (unsigned)s.xc_guard);
        return 1;
    }
    s.ifr = (uint16_t)(1u << 2); /* arrive while the two target words are guarded */
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0103u || s.a != 0x1234 ||
        s.xc_guard != 0 || (s.ifr & (1u << 2)) == 0) {
        fprintf(stderr,
                "XC interrupt fired inside target PC=%04x A=%010llx guard=%u IFR=%04x\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL),
                (unsigned)s.xc_guard, s.ifr);
        return 1;
    }
    if (c54x_run(&s, 1) <= 0 || s.pc != 0x0049u || s.a != 7) {
        fprintf(stderr,
                "XC interrupt-after-words mismatch PC=%04x A=%010llx IFR=%04x\n",
                (uint16_t)s.pc, (unsigned long long)(s.a & 0xffffffffffLL),
                s.ifr);
        return 1;
    }

    /* FCCH timing becomes synchronized only from the resident detector event,
     * never merely because a scratch/history word happens to be non-zero. */
    CobbaRfOwner rf_owner = cobba_rf_owner_from_state(&g_test_rf_state);
    uint32_t before_clock = cobba_rf_time(&rf_owner);
    cobba_rf_clock_block(&rf_owner, 1u, 32u);
    cobba_rf_clock_block(&rf_owner, 1u, 32u); /* next edge may arrive while vec16 consumes the first */
    if (cobba_rf_time(&rf_owner) != before_clock + 64u) {
        fprintf(stderr,
                "RF block clock did not advance air time by 64 words: "
                "before=%u after=%u\n",
                before_clock, cobba_rf_time(&rf_owner));
        return 1;
    }
    uint32_t after_clock = cobba_rf_time(&rf_owner);
    for (unsigned n = 0; n < 64u; n++) {
        uint64_t src_qs;
        uint32_t src_block;
        uint16_t got = cobba_rf_sample(&rf_owner, 1u);
        if (got != pattern_word(n)) {
            fprintf(stderr, "RF FIFO mismatch n=%u got=%04x expected=%04x\n",
                    n, got, pattern_word(n));
            return 1;
        }
        if (!cobba_rf_last_sample_from_fifo(&rf_owner) || cobba_rf_last_sample_empty(&rf_owner)) {
            fprintf(stderr, "RF FIFO provenance mismatch n=%u from=%d empty=%d\n",
                    n, cobba_rf_last_sample_from_fifo(&rf_owner), cobba_rf_last_sample_empty(&rf_owner));
            return 1;
        }
        /* Live ADC source coordinates are transport state even with every
         * provenance observer disabled.  FACCH/SACCH delivery must therefore
         * not change when a diagnostic logging knob is toggled. */
        if (!cobba_rf_last_sample_source(&rf_owner, &src_qs, NULL, NULL, NULL, NULL,
                                         &src_block) ||
            src_block == 0u) {
            fprintf(stderr,
                    "RF FIFO missing intrinsic source n=%u qs=%llu block=%u\n",
                    n, (unsigned long long)src_qs, src_block);
            return 1;
        }
        if (cobba_rf_last_sample_capture_source(&rf_owner, NULL, NULL)) {
            fprintf(stderr,
                    "RF live FIFO word mislabelled as finite capture n=%u\n",
                    n);
            return 1;
        }
    }
    uint32_t under_before_disabled = cobba_rf_fifo_underruns(&rf_owner);
    cobba_rf_set_rx_enabled(&rf_owner, 0);
    if (cobba_rf_time(&rf_owner) != after_clock || cobba_rf_sample(&rf_owner, 1u) != 0u ||
        !cobba_rf_last_sample_empty(&rf_owner) ||
        cobba_rf_fifo_underruns(&rf_owner) != under_before_disabled ||
        cobba_rf_time(&rf_owner) != after_clock) {
        fprintf(stderr, "disabled RF FIFO read advanced air time or counted underrun\n");
        return 1;
    }
    cobba_rf_set_rx_enabled(&rf_owner, 1);
    if (cobba_rf_sample(&rf_owner, 1u) != 0u || !cobba_rf_last_sample_empty(&rf_owner) ||
        cobba_rf_fifo_underruns(&rf_owner) != under_before_disabled + 1u ||
        cobba_rf_time(&rf_owner) != after_clock) {
        fprintf(stderr, "enabled empty RF FIFO read was not counted as underrun\n");
        return 1;
    }
    if (cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF detector sync armed before detector event\n");
        return 1;
    }
    cobba_rf_detector_sync(&rf_owner, 1000u, 1100u);
    if (!cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF detector sync event was not latched\n");
        return 1;
    }
    cobba_rf_reset_acquisition(&rf_owner);
    if (cobba_rf_detector_synced(&rf_owner)) {
        fprintf(stderr, "RF acquisition reset did not clear detector lock\n");
        return 1;
    }
    if (c54x_intm_sequence_test() != 0 || c54x_irq_return_trace_test() != 0 || c54x_irq_filter_trace_test() != 0)
        return 1;
    if (c54x_idle_park_test() != 0)
        return 1;
    if (c54x_idle_wake_test() != 0)
        return 1;
    if (c54x_idle_nmi_wake_test() != 0)
        return 1;
    if (c54x_idle_reset_wake_test() != 0)
        return 1;
    if (c54x_tape_reset_test() != 0)
        return 1;
    if (c54x_timer_int_mark_test() != 0)
        return 1;
    if (timer_split_batch_test() != 0)
        return 1;
    if (timer_idle_budget_test() != 0)
        return 1;
    if (rptb_interrupt_boundary_test() != 0)
        return 1;
    if (rptb_over_two_word_call_test() != 0)
        return 1;
    if (rom6_ror_rol_carry_chain_test() != 0)
        return 1;
    if (rom6_mvdd_copy_chain_test() != 0)
        return 1;
    if (rom6_shifted_stl_pairs_test() != 0)
        return 1;
    if (long_immediate_unsigned_shft_test() != 0)
        return 1;
    if (c54x_speech_arithmetic_test() != 0)
        return 1;
    if (popd_self_alias_context_restore_test() != 0)
        return 1;
    if (reverse_carry_addressing_test() != 0)
        return 1;
    /* Creates a wrapped DSP and initializes process-wide bridge caches, so it
     * must run after every fork/env isolation contract above. */
    if (serial_control_contract_test() != 0)
        return 1;
    nokia_port_read_hook = NULL;
    puts("c54x RF transport + SACCD CC2 + shifted STH + C16 long arithmetic: PASS");
    return 0;
}
