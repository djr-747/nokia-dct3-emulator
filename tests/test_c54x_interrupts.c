/* SPRU131G 6.10.7 and 6.11: INTM bit operations protect the following
 * instruction; an enabled pending interrupt wakes IDLE without another edge. */
#include "calypso_c54x.h"
#include "calypso_c54x_irq_trace.h"
#include "dsp54_bridge_test_common.h"
#include "dct3_dsp54.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/resource.h>
#include <sys/wait.h>

/* C54x IDLE wake contract at the ROM's 0x4C95/0x4CAA waits: a masked source
 * latches IFR but cannot wake the CPU.  Once the source is enabled, a new
 * assertion must deliver the already-pending vec18 interrupt normally. */
static int idle_masked_interrupt_test(void)
{
    C54xState *s = c54x_init();
    if (!s)
        return 1;

    s->no_xpc = true;
    s->pc = 0x4C95u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->st1 = 0;
    s->imr = 0;
    s->ifr = 0;
    s->idle = true;

    c54x_interrupt_ex(s, 18, 2);
    if (!s->idle || s->pc != 0x4C95u || (s->ifr & (1u << 2)) == 0) {
        fprintf(stderr, "masked vec18 woke IDLE: idle=%d pc=%04x ifr=%04x\n",
                s->idle, (uint16_t)s->pc, s->ifr);
        free(s);
        return 1;
    }

    /* Enabling the source does not invent a second edge; the next hardware
     * assertion services the still-latched IFR and exits the wait at vec18. */
    s->imr = (uint16_t)(1u << 2);
    c54x_interrupt_ex(s, 18, 2);
    if (s->idle || s->pc != 0xFFC8u || (s->ifr & (1u << 2)) != 0) {
        fprintf(stderr, "unmasked vec18 was not delivered: idle=%d pc=%04x ifr=%04x\n",
                s->idle, (uint16_t)s->pc, s->ifr);
        free(s);
        return 1;
    }

    free(s);
    return 0;
}

/* A fault hook is diagnostic only.  Capture the record in the child, return
 * from the hook, and prove that the core still exits before its caller can
 * emit the post-read sentinel. */
struct irq_fault_capture {
    int fd;
    C54xState *state;
};

struct irq_fault_record {
    C54xIrqContractFault fault;
    uint32_t pc;
    uint16_t sp;
    uint8_t idle;
};

static void irq_fault_capture_hook(void *opaque,
                                   const C54xIrqContractFault *fault)
{
    struct irq_fault_capture *capture = opaque;
    struct irq_fault_record record;
    record.fault = *fault;
    record.pc = capture->state->pc;
    record.sp = capture->state->sp;
    record.idle = capture->state->idle;
    if (write(capture->fd, &record, sizeof record) != (ssize_t)sizeof record)
        _exit(92);
}

static void snapshot_edge_hook(void *opaque, int space, int access,
                               uint32_t addr, uint16_t value)
{
    (void)opaque; (void)space; (void)access; (void)addr; (void)value;
}

static void snapshot_edge_hook_live(void *opaque, int space, int access,
                                    uint32_t addr, uint16_t value)
{
    (void)opaque; (void)space; (void)access; (void)addr; (void)value;
}

static void snapshot_irq_hook(void *opaque, const C54xIrqContractFault *fault)
{
    (void)opaque; (void)fault;
}

static void snapshot_irq_hook_live(void *opaque,
                                   const C54xIrqContractFault *fault)
{
    (void)opaque; (void)fault;
}

static int expect_irq_contract_exit(int scenario,
                                    C54xIrqContractReason expected_reason,
                                    uint16_t expected_unknown)
{
    int record_pipe[2], sentinel_pipe[2];
    pid_t child;
    struct irq_fault_record record;
    char sentinel;
    int status = 0;
    ssize_t got;
    struct rlimit no_core = { 0, 0 };

    if (pipe(record_pipe) || pipe(sentinel_pipe))
        return 1;
    child = fork();
    if (child < 0)
        return 1;
    if (child == 0) {
        C54xState *s;
        struct irq_fault_capture capture;
        close(record_pipe[0]);
        close(sentinel_pipe[0]);
        (void)setrlimit(RLIMIT_CORE, &no_core);
        s = calloc(1, sizeof *s);
        if (!s)
            _exit(90);
        capture.fd = record_pipe[1];
        capture.state = s;
        s->running = true;
        s->no_xpc = true;
        s->pc = 0x1200u;
        s->sp = 0x2000u;
        s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
        s->ifr_unknown = (scenario == 3 || scenario == 4) ? 0 : expected_unknown;
        if (scenario == 3)
            s->ifr = expected_unknown;
        s->imr = scenario == 0 ? 0 : expected_unknown;
        if (scenario == 0)
            s->st1 |= ST1_INTM;
        c54x_set_irq_contract_fault_hook(s, irq_fault_capture_hook, &capture);
        if (scenario == 0) {
            /* PSHM MMR_IFR: architectural read through the decoder. */
            s->prog[0x1200u] = 0x4A01u;
            s->prog[0x1201u] = 0xF495u;
            c54x_run(s, 2);
        } else if (scenario == 1) {
            /* Pending replay must reject uncertainty before vector/stack. */
            s->st1 &= (uint16_t)~ST1_INTM;
            s->sp = 0x2000u;
            s->prog[0x1200u] = 0xF495u;
            c54x_run(s, 1);
        } else if (scenario == 2) {
            /* IDLE decision is guarded even when INTM masks service. */
            s->st1 |= ST1_INTM;
            s->idle = true;
            c54x_run(s, 1);
        } else if (scenario == 3) {
            /* Known IFR=1 still cannot prove whether a possible edge changes
             * IDLE wake timing. */
            s->st1 |= ST1_INTM;
            s->idle = true;
            c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_POSSIBLE);
        } else if (scenario == 4) {
            /* A possible edge at a service-ready boundary faults before
             * accepting the uncertain interrupt or changing its frame. */
            s->imr = expected_unknown;
            c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_POSSIBLE);
        }
        if (write(sentinel_pipe[1], "S", 1) != 1)
            _exit(92);
        _exit(91);
    }

    close(record_pipe[1]);
    close(sentinel_pipe[1]);
    got = read(record_pipe[0], &record, sizeof record);
    int sentinel_got = (int)read(sentinel_pipe[0], &sentinel, 1);
    (void)waitpid(child, &status, 0);
    close(record_pipe[0]);
    close(sentinel_pipe[0]);
    if (got != (ssize_t)sizeof record || sentinel_got != 0 ||
        !WIFEXITED(status) || WEXITSTATUS(status) != EXIT_FAILURE ||
        record.fault.reason != expected_reason ||
        record.fault.unknown_bits != expected_unknown ||
        record.fault.pc != 0x1200u ||
        record.fault.imr != (scenario == 0 ? 0 : expected_unknown) ||
        record.pc != 0x1200u || record.sp != 0x2000u ||
        record.idle != (scenario == 2 || scenario == 3)) {
        fprintf(stderr, "IRQ fault contract mismatch scenario=%d bytes=%ld sentinel=%d status=%d\n",
                scenario, (long)got, sentinel_got, status);
        return 1;
    }
    return 0;
}

static int expect_irq_contract_no_sink_exit(void)
{
    int sentinel_pipe[2];
    pid_t child;
    char sentinel;
    int status = 0;
    struct rlimit no_core = { 0, 0 };
    if (pipe(sentinel_pipe))
        return 1;
    child = fork();
    if (child < 0)
        return 1;
    if (child == 0) {
        C54xState *s;
        close(sentinel_pipe[0]);
        (void)setrlimit(RLIMIT_CORE, &no_core);
        s = calloc(1, sizeof *s);
        if (!s)
            _exit(90);
        s->ifr_unknown = 1u << 2;
        c54x_irq_require_known(s, UINT16_MAX, C54X_IRQ_CONTRACT_IFR_READ);
        if (write(sentinel_pipe[1], "S", 1) != 1)
            _exit(92);
        _exit(91);
    }
    close(sentinel_pipe[1]);
    int sentinel_got = (int)read(sentinel_pipe[0], &sentinel, 1);
    (void)waitpid(child, &status, 0);
    close(sentinel_pipe[0]);
    return sentinel_got != 0 || !WIFEXITED(status) ||
           WEXITSTATUS(status) != EXIT_FAILURE;
}

static int irq_validity_core_test(void)
{
    const uint16_t bit = 1u << 2;
    C54xState *s = calloc(1, sizeof *s);
    char path[1024];
    int edge_save_opaque, edge_live_opaque;
    int irq_save_opaque, irq_live_opaque;
    int fd;
    int bad = 0;
    if (!s)
        return 1;

    /* A possible edge records uncertainty without selecting a concrete IFR
     * value. A later definite edge resolves it and performs normal delivery. */
    s->no_xpc = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->imr = 0;
    c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_POSSIBLE);
    bad |= s->ifr != 0 || s->ifr_unknown != bit;
    c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_DEFINITE);
    bad |= s->ifr_unknown != 0 || (s->ifr & bit) == 0;

    /* A known-one latch absorbs possible-edge evidence when no immediate
     * wake decision depends on whether the source asserted. */
    memset(s, 0, sizeof *s);
    s->no_xpc = true;
    s->pc = 0x1200u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->imr = bit;
    s->st1 = ST1_INTM;
    c54x_ifr_set_known(s, bit);
    c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_POSSIBLE);
    bad |= s->ifr != bit || s->ifr_unknown != 0;

    /* Real guest writes exercise W1C and software INTR clearing the same
     * validity bit as the known-value helpers. */
    memset(s, 0, sizeof *s);
    s->running = true;
    s->no_xpc = true;
    s->pc = 0x1300u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->ifr_unknown = bit;
    s->prog[0x1300u] = 0x7701u; /* STM #4, IFR */
    s->prog[0x1301u] = bit;
    (void)c54x_run(s, 1);
    bad |= s->ifr != 0 || s->ifr_unknown != 0;
    s->pc = 0x1310u;
    s->sp = 0x2000u;
    s->ifr_unknown = bit;
    s->prog[0x1310u] = 0xF7D2u; /* INTR 18 */
    (void)c54x_run(s, 1);
    bad |= s->ifr != 0 || s->ifr_unknown != 0 || s->pc != 0xFFC8u;
    free(s);

    /* Core reset establishes known-zero IFR. Snapshot round-trip retains an
     * uncertain latch; schema 1 must be rejected explicitly. */
    s = c54x_init();
    if (!s)
        return 1;
    c54x_reset(s);
    bad |= s->ifr != 0 || s->ifr_unknown != 0;
    s->imr = 0;
    c54x_interrupt_evidence(s, 18, 2, C54X_IRQ_EDGE_POSSIBLE);
    c54x_set_edge_hook(s, snapshot_edge_hook, &edge_save_opaque);
    c54x_set_irq_contract_fault_hook(s, snapshot_irq_hook, &irq_save_opaque);
    fd = dsp54_test_tmp_path(path, sizeof path, "c54x-irq-snapshot");
    if (fd < 0) {
        free(s);
        return 1;
    }
    close(fd);
    bad |= c54x_snapshot_save(s, NULL, path) != 0;
    /* Loading replaces architectural state from the file. Runtime callbacks
     * belong to the currently live owner, so use distinct sentinels to catch
     * any restoration of the serialized save-time function/opaque pairs. */
    c54x_set_edge_hook(s, snapshot_edge_hook_live, &edge_live_opaque);
    c54x_set_irq_contract_fault_hook(s, snapshot_irq_hook_live, &irq_live_opaque);
    s->ifr_unknown = 0;
    bad |= c54x_snapshot_load(s, NULL, path) != 0;
    bad |= s->ifr_unknown != bit || s->ifr != 0;
    bad |= s->edge_hook != snapshot_edge_hook_live ||
           s->edge_opaque != &edge_live_opaque;
    bad |= s->irq_contract_fault_hook != snapshot_irq_hook_live ||
           s->irq_contract_fault_opaque != &irq_live_opaque;
    unlink(path);
    fd = dsp54_test_tmp_path(path, sizeof path, "c54x-irq-schema1");
    if (fd < 0) {
        free(s);
        return 1;
    }
    {
        uint32_t header[4] = { 0x35345053u, 1u, (uint32_t)sizeof *s, 0u };
        FILE *f = fdopen(fd, "wb");
        if (!f || fwrite(header, sizeof header, 1, f) != 1 || fclose(f) != 0)
            bad = 1;
    }
    bad |= c54x_snapshot_load(s, NULL, path) == 0;
    unlink(path);
    free(s);

    bad |= expect_irq_contract_exit(0, C54X_IRQ_CONTRACT_IFR_READ, bit);
    bad |= expect_irq_contract_exit(1, C54X_IRQ_CONTRACT_ACCEPT, bit);
    bad |= expect_irq_contract_exit(2, C54X_IRQ_CONTRACT_IDLE, bit);
    bad |= expect_irq_contract_exit(3, C54X_IRQ_CONTRACT_IDLE, bit);
    bad |= expect_irq_contract_exit(4, C54X_IRQ_CONTRACT_ACCEPT, bit);
    bad |= expect_irq_contract_no_sink_exit();
    if (bad)
        fprintf(stderr, "C54x IRQ validity core contract FAIL\n");
    return bad;
}

int c54x_intm_sequence_test(void)
{
    for (int variant = 0; variant < 3; ++variant) {
        C54xState *s = calloc(1, sizeof *s);
        if (!s) return 1;
        s->running = true;
        s->no_xpc = true;
        s->pc = 0x9000;
        s->sp = 0x2000;
        s->pmst = (uint16_t)(0x1ffu << PMST_IPTR_SHIFT);
        s->st1 = ST1_INTM;
        s->imr = 4;
        s->ifr = variant == 1 ? 0 : 4;
        s->prog[0x9000] = variant == 2 ? 0xf7bb : 0xf6bb;
        s->prog[0x9001] = 0xf4e1;
        s->prog[0x9002] = 0xf495;
        s->prog[0xffc8] = 0xf495;
        c54x_run(s, 1);
        if (variant == 1) c54x_interrupt_ex(s, 18, 2);
        int bad = s->pc != 0x9001 || s->sp != 0x2000;
        c54x_run(s, 1);
        bad |= s->pc != 0x9002 || s->idle || s->sp != 0x2000 || !(s->ifr & 4);
        c54x_run(s, 1);
        if (variant == 2)
            bad |= s->pc != 0x9003 || s->sp != 0x2000 || !(s->ifr & 4);
        else
            bad |= s->pc != 0xffc9 || s->sp != 0x1fff || s->data[0x1fff] != 0x9002 || (s->ifr & 4);
        if (bad) fprintf(stderr, "INTM sequence FAIL variant=%d pc=%04x sp=%04x ifr=%04x idle=%d return=%04x\n",
                         variant, (unsigned)s->pc, s->sp, s->ifr, s->idle, s->data[0x1fff]);
        free(s);
        if (bad) return 1;
    }
    fprintf(stderr, "INTM sequence PASS: pending, between-op assertion, masked wake\n");
    return idle_masked_interrupt_test() || irq_validity_core_test();
}

/* Exercise each concrete interrupt-return opcode so the opt-in IRQ observer
 * can be checked at the same stack-pop boundaries as the production decoder.
 * This test only checks architectural results; the observer itself remains
 * stderr-only and cannot affect the state being asserted. */
int c54x_irq_return_trace_test(void)
{
    C54xState *s;

    s = calloc(1, sizeof *s);
    if (!s)
        return 1;
    s->no_xpc = true;
    s->running = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->st1 = ST1_INTM;
    s->prog[0x1000u] = 0xF4EBu; /* RETE */
    s->data[0x2000u] = 0x1234u;
    if (c54x_run(s, 1) != 1 || s->sp != 0x2001u || s->pc != 0x1234u ||
        (s->st1 & ST1_INTM) != 0) {
        fprintf(stderr, "RETE trace seam FAIL pc=%04x sp=%04x st1=%04x\n",
                (uint16_t)s->pc, s->sp, s->st1);
        free(s);
        return 1;
    }
    free(s);

    s = calloc(1, sizeof *s);
    if (!s)
        return 1;
    s->no_xpc = true;
    s->running = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->st1 = ST1_INTM;
    s->prog[0x1000u] = 0xF6EBu; /* RETED */
    s->data[0x2000u] = 0x1234u;
    if (c54x_run(s, 1) != 1 || s->sp != 0x2001u ||
        s->delayed_pc != 0x1234u || s->delay_slots != 2u ||
        (s->st1 & ST1_INTM) != 0) {
        fprintf(stderr, "RETED trace seam FAIL pc=%04x delayed=%04x slots=%u sp=%04x st1=%04x\n",
                (uint16_t)s->pc, s->delayed_pc, (unsigned)s->delay_slots,
                s->sp, s->st1);
        free(s);
        return 1;
    }
    free(s);

    s = calloc(1, sizeof *s);
    if (!s)
        return 1;
    s->running = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->st1 = ST1_INTM;
    s->prog[0x1000u] = 0xF6E5u; /* FRETED */
    s->data[0x2000u] = 0x0001u;
    s->data[0x2001u] = 0x1234u;
    if (c54x_run(s, 1) != 1 || s->sp != 0x2002u || s->xpc != 1u ||
        s->delayed_pc != 0x1234u || s->delay_slots != 2u ||
        (s->st1 & ST1_INTM) != 0) {
        fprintf(stderr, "FRETED trace seam FAIL xpc=%u delayed=%04x slots=%u sp=%04x st1=%04x\n",
                s->xpc, s->delayed_pc, (unsigned)s->delay_slots,
                s->sp, s->st1);
        free(s);
        return 1;
    }
    free(s);
    fprintf(stderr, "IRQ return trace seams PASS: RETE/RETED/FRETED\n");
    return 0;
}

static int c54x_irq_filter_case(int vec, uint64_t insn)
{
    C54xState *s = calloc(1, sizeof *s);
    uint16_t target;

    if (!s)
        return 1;
    s->running = true;
    s->no_xpc = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->st1 = 0;
    s->imr = 1u;
    s->idle = true;
    s->insn_count = insn;
    c54x_interrupt_ex(s, vec, 0);
    target = (uint16_t)(vec * 4u);
    if (s->pc != target || s->idle || s->sp != 0x1FFFu) {
        free(s);
        return 1;
    }
    s->prog[target] = 0xF4EBu;
    if (c54x_run(s, 1) != 1 || s->pc != 0x1001u || s->sp != 0x2000u) {
        free(s);
        return 1;
    }
    free(s);
    return 0;
}

/* A far subroutine can return while an ISR token is live.  FRETD is passed to
 * the observer as kind == NULL; it must be suppressed without consuming the
 * nested vector tokens, so the subsequent RETE pair remains attributable. */
static int c54x_irq_filter_nested_far_case(void)
{
    C54xState s;

    memset(&s, 0, sizeof s);
    s.no_xpc = true;
    s.running = true;
    s.insn_count = 20u;
    s.sp = 0x2000u;
    s.data[s.sp] = 0x1111u;
    c54x_irq_trace_init();
    c54x_irq_trace_accept(&s, 20, "nested-outer");

    s.insn_count = 21u;
    s.sp = 0x1FFFu;
    s.data[s.sp] = 0x2222u;
    c54x_irq_trace_accept(&s, 18, "nested-inner");

    /* Suppressed FRETD: this must not pop the vec18 token. */
    c54x_irq_trace_return(&s, NULL, 0x2222u);
    c54x_irq_trace_return(&s, "RETE", 0x2222u);
    c54x_irq_trace_return(&s, "RETE", 0x1111u);
    return 0;
}

static int c54x_irq_filter_capture_test(void)
{
    C54xState s;
    FILE *capture = NULL;
    int saved_stderr = -1;
    char output[4096];
    size_t n;
    int ok = 0;

    /* cdbg_env() is intentionally process-cached; enable this assertion from
     * the shell before the first core init, rather than mutating env in-test. */
    if (!getenv("DSP54_IRQ_TRACE_CAPTURE"))
        return 0;
    if (!getenv("DSP54_IRQ_TRACE")) {
        fprintf(stderr, "IRQ captured filter/max fixture needs DSP54_IRQ_TRACE\n");
        return 1;
    }
    output[0] = '\0';
    capture = dsp54_test_tmpfile("c54x-irq-filter");
    if (!capture || (saved_stderr = dup(STDERR_FILENO)) < 0)
        goto done;
    fflush(stderr);
    if (dup2(fileno(capture), STDERR_FILENO) < 0)
        goto done;

    memset(&s, 0, sizeof s);
    s.no_xpc = true;
    s.running = true;
    s.insn_count = 20u;
    s.sp = 0x2000u;
    s.data[s.sp] = 0x1111u;
    c54x_irq_trace_init();
    c54x_irq_trace_accept(&s, 20, "capture-outer");
    s.sp = 0x1FFFu;
    s.data[s.sp] = 0x2222u;
    c54x_irq_trace_accept(&s, 18, "capture-inner");
    c54x_irq_trace_return(&s, NULL, 0x2222u);
    c54x_irq_trace_return(&s, "RETE", 0x2222u);
    c54x_irq_trace_return(&s, "RETE", 0x1111u);
    s.sp = 0x1FFEu;
    s.data[s.sp] = 0x3333u;
    c54x_irq_trace_accept(&s, 20, "capture-max");
    c54x_irq_trace_return(&s, "RETE", 0x3333u);

    fflush(stderr);
    if (dup2(saved_stderr, STDERR_FILENO) < 0)
        goto done;
    close(saved_stderr);
    saved_stderr = -1;
    rewind(capture);
    n = fread(output, 1, sizeof output - 1u, capture);
    output[n] = '\0';
    ok = strstr(output, "IRQ-ACCEPT #1") &&
         strstr(output, "IRQ-RETURN #2") &&
         strstr(output, "vec=20") &&
         strstr(output, "next=1111") &&
         !strstr(output, "vec=18") &&
         !strstr(output, "IRQ-ACCEPT #3") &&
         !strstr(output, "IRQ-RETURN #3") &&
         !strstr(output, "next=3333");

done:
    if (saved_stderr >= 0) {
        fflush(stderr);
        dup2(saved_stderr, STDERR_FILENO);
        close(saved_stderr);
    }
    if (capture) fclose(capture);
    if (!ok)
        fprintf(stderr, "IRQ captured filter/max fixture FAIL output=[%s]\n", output);
    else
        fprintf(stderr, "IRQ captured filter/max fixture PASS\n");
    return ok ? 0 : 1;
}

/* Exercise vector/range selection with one matching vec20 and two filtered
 * entries.  The stderr observer is checked by the bounded shell invocation;
 * this assertion keeps the filter fixture independent of trace enablement. */
int c54x_irq_filter_trace_test(void)
{
    C54xState s;

    if (c54x_irq_filter_case(18, 20u) != 0 ||
        c54x_irq_filter_case(20, 20u) != 0 ||
        c54x_irq_filter_case(20, 40u) != 0) {
        fprintf(stderr, "IRQ filter trace fixture FAIL\n");
        return 1;
    }
    if (c54x_irq_filter_nested_far_case() != 0) {
        fprintf(stderr, "IRQ nested far-return fixture FAIL\n");
        return 1;
    }
    if (c54x_irq_filter_capture_test() != 0)
        return 1;
    memset(&s, 0, sizeof s);
    s.running = true;
    s.blob_loaded = true;
    s.pc = 0xA15Fu;
    s.sp = 0x2000u;
    s.data[s.sp] = 0x4321u;
    s.data[0x195Cu] = 0x195Cu;
    s.data[0x195Du] = 0x195Du;
    s.data[0x216Au] = 0x216Au;
    s.data[0x06BEu] = 0x06BEu;
    if (c54x_run(&s, 1) != 1) {
        fprintf(stderr, "COREPCWHEN control-flow fixture FAIL\n");
        return 1;
    }
    fprintf(stderr, "COREPCWHEN control-flow fixture PASS: A15F sample\n");
    fprintf(stderr, "IRQ filter trace fixture PASS: vec20/range/nested FRETD pairing\n");
    return 0;
}

/* ---- IDLE park / wake contract (SPRU131 6.11) ----
 * Silicon parks on IDLE: no program fetches until a wake event. An
 * IMR-unmasked interrupt terminates IDLE; with INTM=1 execution continues
 * at PC+1 with IFR pending, with INTM=0 the core vectors. A masked source
 * latches IFR but never wakes. NMI (vec 1) is non-maskable: it wakes and
 * vectors regardless of IMR/INTM and latches no IFR bit. Reset wakes. */

static int g_probe_prog_fetches;
static int g_probe_off_idle_pc;

static void probe_edge_hook(void *opaque, int space, int access,
                            uint32_t addr, uint16_t value)
{
    uint16_t idle_pc;
    (void)access;
    (void)value;
    if (space != C54X_EDGE_SPACE_PROG || !opaque)
        return;
    idle_pc = *(const uint16_t *)opaque;
    g_probe_prog_fetches++;
    if ((uint16_t)addr != idle_pc)
        g_probe_off_idle_pc++;
}

/* F6A-style software IDLE loop: IDLE1; B <pc>. pc must avoid the
 * 0x8000..0x8020 IDLE carve-out and stay clear of page edges. */
static C54xState *idle_loop_state(uint16_t pc)
{
    C54xState *s = c54x_init();
    if (!s)
        return NULL;
    s->no_xpc = true;
    s->running = true;
    s->pc = pc;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->st1 = ST1_INTM;
    s->imr = 0;
    s->ifr = 0;
    s->idle = false;
    s->timer_enabled = false;
    s->prog[pc] = 0xF4E1u;
    s->prog[(uint16_t)(pc + 1u)] = 0xF073u;
    s->prog[(uint16_t)(pc + 2u)] = pc;
    return s;
}

int c54x_idle_park_test(void)
{
    C54xState *s = idle_loop_state(0x0F6Au);
    uint16_t idle_pc = 0x0F6Au;
    int bad = 0;

    if (!s)
        return 1;
    g_probe_prog_fetches = 0;
    g_probe_off_idle_pc = 0;
    c54x_set_edge_hook(s, probe_edge_hook, &idle_pc);
    c54x_run(s, 200);
    if (!s->idle) {
        fprintf(stderr, "IDLE park FAIL: left the idle state\n");
        bad = 1;
    }
    if (s->pc != 0x0F6Au) {
        fprintf(stderr, "IDLE park FAIL: pc=%04x moved off the IDLE\n",
                (uint16_t)s->pc);
        bad = 1;
    }
    if (g_probe_off_idle_pc != 0) {
        fprintf(stderr, "IDLE park FAIL: %d fetches outside the IDLE pc\n",
                g_probe_off_idle_pc);
        bad = 1;
    }
    if (!bad)
        fprintf(stderr, "IDLE park PASS: pc held, no loop fetches\n");
    free(s);
    return bad;
}

int c54x_idle_wake_test(void)
{
    int bad = 0;
    C54xState *s;

    /* Unmasked INT with INTM=1: wake at PC+1, IFR stays pending. */
    s = idle_loop_state(0x0F6Au);
    if (!s)
        return 1;
    s->idle = true;
    s->imr = (uint16_t)(1u << 3);
    c54x_interrupt_ex(s, 19, 3);
    if (s->idle || s->pc != 0x0F6Bu || !(s->ifr & (1u << 3))) {
        fprintf(stderr, "IDLE wake FAIL (INTM=1): idle=%d pc=%04x ifr=%04x\n",
                (int)s->idle, (uint16_t)s->pc, s->ifr);
        bad = 1;
    }
    free(s);

    /* INTM=0: vector through IPTR, return address pushed, IFR acked. */
    s = idle_loop_state(0x0F6Au);
    if (!s)
        return 1;
    s->idle = true;
    s->st1 = 0;
    s->imr = (uint16_t)(1u << 3);
    c54x_interrupt_ex(s, 19, 3);
    if (s->idle || s->pc != 0xFFCCu || (s->ifr & (1u << 3)) ||
        s->sp != 0x1FFFu || s->data[0x1FFFu] != 0x0F6Bu ||
        !(s->st1 & ST1_INTM)) {
        fprintf(stderr, "IDLE wake FAIL (INTM=0): idle=%d pc=%04x ifr=%04x sp=%04x ra=%04x\n",
                (int)s->idle, (uint16_t)s->pc, s->ifr, s->sp,
                s->data[0x1FFFu]);
        bad = 1;
    }
    free(s);

    /* Masked source: never wakes (INTM=1 and INTM=0), PC held, IFR latched. */
    for (int variant = 0; variant < 2; ++variant) {
        s = idle_loop_state(0x0F6Au);
        if (!s)
            return 1;
        s->idle = true;
        s->st1 = variant ? ST1_INTM : 0;
        s->imr = 0;
        c54x_interrupt_ex(s, 19, 3);
        if (!s->idle || s->pc != 0x0F6Au || !(s->ifr & (1u << 3))) {
            fprintf(stderr, "IDLE wake FAIL (masked,v=%d): idle=%d pc=%04x ifr=%04x\n",
                    variant, (int)s->idle, (uint16_t)s->pc, s->ifr);
            bad = 1;
        }
        free(s);
    }
    if (!bad)
        fprintf(stderr, "IDLE wake PASS: pc+1/pending, vector, masked hold\n");
    return bad;
}

int c54x_idle_nmi_wake_test(void)
{
    int bad = 0;
    C54xState *s;

    /* NMI terminates IDLE and vectors with IMR=0/INTM=1, latching no IFR. */
    s = idle_loop_state(0x0F6Au);
    if (!s)
        return 1;
    s->idle = true;
    c54x_interrupt_ex(s, C54X_INT_NMI, 0);
    if (s->idle || s->pc != 0xFF84u || s->sp != 0x1FFFu ||
        s->data[0x1FFFu] != 0x0F6Bu || s->ifr != 0 ||
        !(s->st1 & ST1_INTM)) {
        fprintf(stderr, "IDLE NMI FAIL: idle=%d pc=%04x ifr=%04x sp=%04x ra=%04x\n",
                (int)s->idle, (uint16_t)s->pc, s->ifr, s->sp,
                s->data[0x1FFFu]);
        bad = 1;
    }
    free(s);

    /* Non-idle NMI with INTM=1 vectors immediately instead of pending. */
    s = c54x_init();
    if (!s)
        return 1;
    s->no_xpc = true;
    s->running = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->st1 = ST1_INTM;
    s->imr = 0;
    s->ifr = 0;
    c54x_interrupt_ex(s, C54X_INT_NMI, 0);
    if (s->pc != 0xFF84u || s->sp != 0x1FFFu ||
        s->data[0x1FFFu] != 0x1000u || s->ifr != 0) {
        fprintf(stderr, "run NMI FAIL: pc=%04x ifr=%04x sp=%04x ra=%04x\n",
                (uint16_t)s->pc, s->ifr, s->sp, s->data[0x1FFFu]);
        bad = 1;
    }
    free(s);
    if (!bad)
        fprintf(stderr, "IDLE NMI PASS: wakes and vectors, no latch\n");
    return bad;
}

int c54x_idle_reset_wake_test(void)
{
    C54xState *s = idle_loop_state(0x0F6Au);
    int bad = 0;

    if (!s)
        return 1;
    s->idle = true;
    c54x_reset(s);
    if (s->idle || s->pc != 0xFF80u) {
        fprintf(stderr, "IDLE reset FAIL: idle=%d pc=%04x\n",
                (int)s->idle, (uint16_t)s->pc);
        bad = 1;
    } else {
        fprintf(stderr, "IDLE reset PASS: reset exits IDLE\n");
    }
    free(s);
    return bad;
}

/* ---- tape RESET-marker contract ----
 * The recorder TU is default-off and is not linked into this binary, so the
 * reboot call sites must tolerate its absence (weak refs in dct3_dsp54.c).
 * This test-owned stand-in observes NOTIFY calls: it records the call count
 * and the DSP PC at mark time, proving each reboot path notifies exactly
 * once and AFTER its own state changes (the AFTER-count placement). The
 * recorder body's AFTER stamping/silence mirrors dsp54_tape_mark_int. */
static int g_tape_reset_marks;
static uint16_t g_tape_reset_mark_pc;

void dsp54_tape_mark_reset(Dsp54 *d)
{
    Dsp54Status st;

    memset(&st, 0, sizeof st);
    g_tape_reset_marks++;
    dsp54_status(d, &st);
    g_tape_reset_mark_pc = st.pc;
}

/* Cold-release helper under test (defined in dct3_dsp54.c, wired into the
 * mad2 reset-release edge). Declared here: the header is not test-editable
 * and this binary links the definition. */
extern void dsp54_cold_release(Dsp54 *d, uint16_t pc);

int c54x_tape_reset_test(void)
{
    int bad = 0;
    Dsp54 *d;
    Dsp54Status st;

    /* Warm reset notifies once, lands on the entry, preserves DARAM. */
    g_tape_reset_marks = 0;
    d = dsp54_create(NULL, 0);
    if (!d) {
        fprintf(stderr, "tape RESET FAIL: create\n");
        return 1;
    }
    dsp54_data_poke(d, 0x1000u, 0x5A5Au);
    dsp54_warm_reset(d, 0xFF80u);
    memset(&st, 0, sizeof st);
    dsp54_status(d, &st);
    if (g_tape_reset_marks != 1) {
        fprintf(stderr, "tape RESET FAIL (warm): marks=%d, want 1\n",
                g_tape_reset_marks);
        bad = 1;
    }
    if (g_tape_reset_mark_pc != 0xFF80u) {
        fprintf(stderr, "tape RESET FAIL (warm): mark pc=%04x, want 0xFF80\n",
                g_tape_reset_mark_pc);
        bad = 1;
    }
    if (st.pc != 0xFF80u) {
        fprintf(stderr, "tape RESET FAIL (warm): pc=%04x, want 0xFF80\n", st.pc);
        bad = 1;
    }
    if (dsp54_data_peek(d, 0x1000u) != 0x5A5Au) {
        fprintf(stderr, "tape RESET FAIL (warm): DARAM not preserved\n");
        bad = 1;
    }
    dsp54_destroy(d);

    /* A parked core is woken by the warm reset. */
    g_tape_reset_marks = 0;
    d = dsp54_create(NULL, 0);
    if (!d) {
        fprintf(stderr, "tape RESET FAIL: create\n");
        return 1;
    }
    dsp54_data_poke(d, 0x0900u, 0xF4E1u);
    dsp54_set_pc(d, 0x0900u);
    dsp54_step(d, 1);
    memset(&st, 0, sizeof st);
    dsp54_status(d, &st);
    if (!st.idle) {
        fprintf(stderr, "tape RESET FAIL: IDLE did not park (idle=%d pc=%04x)\n",
                st.idle, st.pc);
        bad = 1;
    }
    dsp54_warm_reset(d, 0xFF80u);
    memset(&st, 0, sizeof st);
    dsp54_status(d, &st);
    if (st.idle || st.pc != 0xFF80u || g_tape_reset_marks != 1) {
        fprintf(stderr, "tape RESET FAIL (warm wake): idle=%d pc=%04x marks=%d\n",
                st.idle, st.pc, g_tape_reset_marks);
        bad = 1;
    }
    dsp54_destroy(d);

    /* Cold release (first MCU reset release) notifies once at 0xFF80.
     * The bare set_pc primitive never notifies: that was the old cold path. */
    g_tape_reset_marks = 0;
    d = dsp54_create(NULL, 0);
    if (!d) {
        fprintf(stderr, "tape RESET FAIL: create\n");
        return 1;
    }
    dsp54_set_pc(d, 0x1234u);
    dsp54_status(d, &st);
    if (st.pc != 0x1234u || g_tape_reset_marks != 0) {
        fprintf(stderr, "tape RESET FAIL (set_pc): pc=%04x marks=%d\n",
                st.pc, g_tape_reset_marks);
        bad = 1;
    }
    dsp54_data_poke(d, 0x1000u, 0x5A5Au);
    dsp54_cold_release(d, 0xFF80u);
    memset(&st, 0, sizeof st);
    dsp54_status(d, &st);
    if (g_tape_reset_marks != 1) {
        fprintf(stderr, "tape RESET FAIL (cold): marks=%d, want 1\n",
                g_tape_reset_marks);
        bad = 1;
    }
    if (g_tape_reset_mark_pc != 0xFF80u || st.pc != 0xFF80u) {
        fprintf(stderr, "tape RESET FAIL (cold): mark pc=%04x pc=%04x\n",
                g_tape_reset_mark_pc, st.pc);
        bad = 1;
    }
    if (dsp54_data_peek(d, 0x1000u) != 0x5A5Au) {
        fprintf(stderr, "tape RESET FAIL (cold): DARAM disturbed\n");
        bad = 1;
    }
    dsp54_destroy(d);

    if (!bad)
        fprintf(stderr, "tape RESET PASS: warm+cold notify once, post-state\n");
    return bad;
}

/* ---- timer-raised INT3 marker ----
 * The on-chip timer raises INT3 (vec 19) on TIM expiry. On silicon that is a
 * genuine CPU interrupt request (IFR latches) even with no host pulse, so
 * replay needs a marker to track IFR: the reboot RESET would otherwise stay
 * unreachable behind the unmarked F6A wake-pc++ spin. The recorder TU is not
 * linked here; this registered callback observes the vec plus an AFTER proxy
 * (bus edges so far on this core's own hook — the same position the recorder
 * stamps). Encoding (mask 0008/vec 0013) is mark_int's. */
static int g_core_int_marks;
static int g_core_int_mark_vec;
static unsigned g_core_int_mark_after;
static unsigned g_bus_edges;
static void timer_core_int_hook(void *opaque, int vec);

static void bus_edge_hook(void *opaque, int space, int access,
                          uint32_t addr, uint16_t value)
{
    (void)opaque;
    (void)access;
    (void)addr;
    (void)value;
    if (space == C54X_EDGE_SPACE_PROG || space == C54X_EDGE_SPACE_DATA)
        g_bus_edges++;
}

static void timer_core_int_hook(void *opaque, int vec)
{
    (void)opaque;
    g_core_int_marks++;
    g_core_int_mark_vec = vec;
    g_core_int_mark_after = g_bus_edges;
}

static C54xState *timer_state(int timer_on, uint16_t tcr)
{
    C54xState *s = c54x_init();
    if (!s)
        return NULL;
    s->no_xpc = true;
    s->running = true;
    s->pc = 0x1000u;
    s->sp = 0x2000u;
    s->pmst = (uint16_t)(0x1FFu << PMST_IPTR_SHIFT);
    s->st1 = ST1_INTM;
    s->imr = 0;
    s->ifr = 0;
    s->timer_enabled = timer_on;
    s->data[TCR_ADDR] = tcr;
    s->data[TIM_ADDR] = 1;
    s->data[PRD_ADDR] = 5;
    s->timer_psc = 0;
    c54x_set_core_int_hook(s, timer_core_int_hook, NULL);
    for (int i = 0; i < 16; i++)
        s->prog[0x1000u + i] = 0xF495u;
    return s;
}

int c54x_timer_int_mark_test(void)
{
    int bad = 0;
    unsigned after1;
    C54xState *s = timer_state(1, 0);

    if (!s)
        return 1;
    g_core_int_marks = 0;
    g_bus_edges = 0;
    c54x_set_edge_hook(s, bus_edge_hook, NULL);
    /* TIM 1->0, then expiry: exactly one raise in 4 ticks. */
    c54x_run(s, 4);
    if (g_core_int_marks != 1 || g_core_int_mark_vec != 19) {
        fprintf(stderr, "timer INT FAIL: marks=%d vec=%d, want 1x19\n",
                g_core_int_marks, g_core_int_mark_vec);
        bad = 1;
    }
    if (!(s->ifr & (1u << 3))) {
        fprintf(stderr, "timer INT FAIL: expiry did not latch IFR bit 3\n");
        bad = 1;
    }
    after1 = g_core_int_mark_after;
    if (after1 == 0) {
        fprintf(stderr, "timer INT FAIL: AFTER proxy is zero\n");
        bad = 1;
    }
    /* Countdown to the next expiry: the AFTER position must advance. */
    c54x_run(s, 4);
    if (g_core_int_marks != 2) {
        fprintf(stderr, "timer INT FAIL: marks=%d, want 2\n", g_core_int_marks);
        bad = 1;
    }
    if (g_core_int_mark_after <= after1) {
        fprintf(stderr, "timer INT FAIL: AFTER %u did not advance past %u\n",
                g_core_int_mark_after, after1);
        bad = 1;
    }
    free(s);

    /* Disabled timer never marks. */
    s = timer_state(0, 0);
    if (!s)
        return 1;
    g_core_int_marks = 0;
    g_bus_edges = 0;
    c54x_set_edge_hook(s, bus_edge_hook, NULL);
    c54x_run(s, 4);
    if (g_core_int_marks != 0) {
        fprintf(stderr, "timer INT FAIL (disabled): marks=%d\n",
                g_core_int_marks);
        bad = 1;
    }
    free(s);

    /* Stopped timer (TSS) never marks. */
    s = timer_state(1, TCR_TSS);
    if (!s)
        return 1;
    g_core_int_marks = 0;
    g_bus_edges = 0;
    c54x_set_edge_hook(s, bus_edge_hook, NULL);
    c54x_run(s, 4);
    if (g_core_int_marks != 0) {
        fprintf(stderr, "timer INT FAIL (stopped): marks=%d\n",
                g_core_int_marks);
        bad = 1;
    }
    free(s);

    if (!bad)
        fprintf(stderr, "timer INT PASS: one mark per expiry, AFTER advances\n");
    return bad;
}
