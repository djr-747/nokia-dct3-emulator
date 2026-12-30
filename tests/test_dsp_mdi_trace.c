/* Focused exact-output test for the typed MDI diagnostic formatter. */
#define _POSIX_C_SOURCE 200809L

#include "dsp/host/dsp_mdi_trace.h"
#include "dsp/mdi/mdi_trace.h"
#include "hw/mad2/mad2.h"

#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/* TMPDIR-aware tmpfile replacement: same repo idiom as dsp54_test_tmpfile
 * in tests/dsp54_bridge_test_common.h. Bare tmpfile() pins /tmp, where
 * quota (EDQUOT) makes the post-dup2 fflush fail and aborts the suite.
 * Try $TMPDIR, then worktree-local tmp/, then /tmp. */
static FILE *mdi_trace_tmpfile(void)
{
    static const char *const fixed_dirs[] = { "tmp", "/tmp" };
    const char *tmpdir = getenv("TMPDIR");
    char path[1024];
    unsigned i;
    int fd = -1;

    if (tmpdir && *tmpdir &&
        snprintf(path, sizeof path, "%s/mdi-trace-XXXXXX",
                 tmpdir) < (int)sizeof path)
        fd = mkstemp(path);
    for (i = 0u; fd < 0 && i < sizeof fixed_dirs / sizeof fixed_dirs[0]; ++i) {
        if (snprintf(path, sizeof path, "%s/mdi-trace-XXXXXX",
                     fixed_dirs[i]) < (int)sizeof path)
            fd = mkstemp(path);
    }
    if (fd < 0)
        return NULL;
    if (unlink(path) != 0) {
        close(fd);
        return NULL;
    }
    {
        FILE *f = fdopen(fd, "w+");
        if (!f)
            close(fd);
        return f;
    }
}

static void set_common(DspMdiTraceEvent *event, const char *tag,
                       uint64_t dsp_steps, uint64_t mcu_steps)
{
    memset(event, 0, sizeof *event);
    event->dsp_steps = dsp_steps;
    event->mcu_steps = mcu_steps;
    (void)snprintf(event->tag, sizeof event->tag, "%s", tag);
    (void)snprintf(event->origin, sizeof event->origin,
                   "backend=cosim model=3310 rom=05.79");
}

static void put_be16(uint8_t *mem, uint32_t mask, uint32_t addr, uint16_t value)
{
    mem[addr & mask] = (uint8_t)(value >> 8);
    mem[(addr + 1u) & mask] = (uint8_t)value;
}

static uint8_t count_peek(const struct Mad2 *m, void *ctx, uint32_t addr)
{
    if (ctx)
        ++*(unsigned *)ctx;
    return m->mem[addr & m->mem_mask];
}

static const MdiTraceView hle_view = { MDI_VIEW_HLE_RAM, 0 };
static const MdiTraceView ram_view = { MDI_VIEW_C54X_RAM, 412 };
static const MdiTraceView hpi_view = { MDI_VIEW_C54X_HPI, 789 };

/* Five words at the usual absolute MDIRCV base. Start on an untouched
 * word, then cross the wrap first on a gap and next inside a payload. */
static void test_wrapped_receive(struct Mad2 *m)
{
    m->fw.mdircv_q = 0x100;
    m->fw.mdircv_tail = 0x10A;
    MdiTrace last = { .rcv_tail = 0x84, .valid = 1 };
    MdiCursorSnapshot sample = last;
    unsigned reads = 0;

    put_be16(m->mem, m->mem_mask, 0x100, 0x02A1);
    put_be16(m->mem, m->mem_mask, 0x102, 0xAABB);
    sample.rcv_tail = 0x82;
    mdi_trace_poll_snapshot(m, &last, hle_view, count_peek, &reads, &sample);
    assert(reads == 6 && last.rcv_tail == 0x82);

    put_be16(m->mem, m->mem_mask, 0x108, 0x02A2);
    put_be16(m->mem, m->mem_mask, 0x100, 0xCCDD);
    sample.rcv_tail = 0x81;
    mdi_trace_poll_snapshot(m, &last, hle_view, count_peek, &reads, &sample);
    assert(reads == 14 && last.rcv_tail == 0x81);

    /* No payload reads outside the producer's published interval. */
    last.rcv_tail = 0x84;
    sample.rcv_tail = 0x80;
    mdi_trace_poll_snapshot(m, &last, hle_view, count_peek, &reads, &sample);
    assert(reads == 16 && last.rcv_tail == 0x80);
    sample.rcv_tail = 0x85;
    mdi_trace_poll_snapshot(m, &last, hle_view, count_peek, &reads, &sample);
    sample.rcv_tail = 0x80;
    mdi_trace_poll_snapshot(m, &last, hle_view, count_peek, &reads, &sample);
    assert(reads == 16 && last.rcv_tail == 0x80);

    /* A masked send still advances this view's cursor without ring I/O. */
    last.snd_tail = 0x10;
    sample.snd_tail = 0x12;
    mdi_trace_poll_snapshot(m, &last, ram_view, count_peek, &reads, &sample);
    assert(reads == 16 && last.snd_tail == 0x12);
}

static void test_mcu_sample(void)
{
    struct Mad2 m = {0};
    uint8_t mem[32] = {0};
    MdiTrace view = {0};
    m.mem = mem;
    m.mem_mask = sizeof mem - 1;
    assert(!mdi_trace_poll_mcu(&m, &view, hle_view));
    assert(!view.valid);
    m.fw.mdisnd_q = 2;
    m.fw.mdircv_q = 4;
    m.fw.mdisnd_tail = 0x3F;
    m.fw.mdircv_tail = 0x47;
    put_be16(mem, m.mem_mask, 0x3F, 0x1234);
    put_be16(mem, m.mem_mask, 0x41, 0x5678);
    put_be16(mem, m.mem_mask, 0x47, 0x9ABC);
    put_be16(mem, m.mem_mask, 0x49, 0xDEF0);
    for (int i = 0; i < 2; ++i) {
        const MdiCursorSnapshot *sample = mdi_trace_poll_mcu(&m, &view, hle_view);
        assert(sample && sample->valid);
        assert(sample->snd_tail == 0x1234 && sample->snd_head == 0x5678);
        assert(sample->rcv_tail == 0x9ABC && sample->rcv_head == 0xDEF0);
    }
}

static void test_cosim_producer_mask(void)
{
    static const char expected[] =
        "[mdi] cosim m2d snd op=55 len=2   word=16  step=0 mcu=789 data=AABB backend=cosim model=3310 rom=rom6\n"
        "[mdi] mcu   m2d snd CONSUMED 16->18 step=412 mcu=0 backend=cosim model=3310 rom=rom6\n"
        "[mdi] cosim m2d snd CONSUMED 16->18 step=0 mcu=789 backend=cosim model=3310 rom=rom6\n"
        "[mdi] cosim d2m rcv op=8B len=1   word=64  step=0 mcu=789 data=CC backend=cosim model=3310 rom=rom6\n"
        "[mdi] mcu   m2d snd op=66 len=2   word=18  step=0 mcu=0 data=DEAF backend=hle model=3310 rom=rom6\n"
        "[mdi] mcu   d2m rcv op=A1 len=2   word=128 step=0 mcu=0 data=AABB backend=hle model=3310 rom=rom6\n"
        "[mdi] mcu   d2m rcv op=A2 len=2   word=132 step=0 mcu=0 data=CCDD backend=hle model=3310 rom=rom6\n";
    struct Mad2 m;
    uint8_t mem[0x200] = {0};
    MdiTrace mcu = {0};
    MdiTrace cosim = {0};
    FILE *capture = mdi_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stdout;

    memset(&m, 0, sizeof m);
    m.mem = mem;
    m.mem_mask = (uint32_t)sizeof mem - 1u;
    m.fw.mdisnd_q = 0x20u;
    m.fw.mdisnd_tail = 0x180u;
    m.fw.mdircv_q = 0x80u;
    m.fw.mdircv_tail = 0x1A0u;
    put_be16(mem, m.mem_mask, m.fw.mdisnd_tail, 0x10u);
    put_be16(mem, m.mem_mask, m.fw.mdisnd_tail + 2u, 0x10u);
    put_be16(mem, m.mem_mask, m.fw.mdircv_tail, 0x40u);
    put_be16(mem, m.mem_mask, m.fw.mdircv_tail + 2u, 0x40u);

    assert(capture != NULL);
    saved_stdout = dup(STDOUT_FILENO);
    assert(saved_stdout >= 0);
    assert(fflush(stdout) == 0);
    assert(dup2(fileno(capture), STDOUT_FILENO) >= 0);

    (void)setenv("MDILOG", "2", 1);
    (void)unsetenv("DSPROMVER");
    const ModelProfile profile = { .name = "3310" };
    m.model = &profile;
    m.board_protocol = DSP54_RF_PROTOCOL_ROM6;
    assert(mdi_trace_poll_mcu(&m, &mcu, ram_view) == &mcu);
    mdi_trace_poll_snapshot(&m, &cosim, hpi_view, count_peek, NULL, NULL);

    mem[0x20u] = 0x02u;
    mem[0x21u] = 0x55u;
    mem[0x22u] = 0xAAu;
    mem[0x23u] = 0xBBu;
    put_be16(mem, m.mem_mask, m.fw.mdisnd_tail, 0x12u);
    /* The MCU copy advances its send cursor, but COSIM's
     * HPI view owns the canonical producer record and its DSP clock. */
    assert(mdi_trace_poll_mcu(&m, &mcu, ram_view) == &mcu);
    mdi_trace_poll_snapshot(&m, &cosim, hpi_view, count_peek, NULL, NULL);

    put_be16(mem, m.mem_mask, m.fw.mdisnd_tail + 2u, 0x12u);
    assert(mdi_trace_poll_mcu(&m, &mcu, ram_view) == &mcu);
    mdi_trace_poll_snapshot(&m, &cosim, hpi_view, count_peek, NULL, NULL);

    mem[0x80u] = 0x01u;
    mem[0x81u] = 0x8Bu;
    mem[0x82u] = 0xCCu;
    put_be16(mem, m.mem_mask, m.fw.mdircv_tail, 0x42u);
    mdi_trace_poll_snapshot(&m, &cosim, hpi_view, count_peek, NULL, NULL);

    /* A direct HLE observer keeps the MCU-side M2D producer ownership. */
    MdiTrace hle = {0};
    assert(mdi_trace_poll_mcu(&m, &hle, hle_view) == &hle);
    mem[0x24u] = 0x02u;
    mem[0x25u] = 0x66u;
    mem[0x26u] = 0xDEu;
    mem[0x27u] = 0xAFu;
    put_be16(mem, m.mem_mask, m.fw.mdisnd_tail, 0x14u);
    assert(mdi_trace_poll_mcu(&m, &hle, hle_view) == &hle);
    test_wrapped_receive(&m);

    assert(fflush(stdout) == 0);
    assert(dup2(saved_stdout, STDOUT_FILENO) >= 0);
    close(saved_stdout);

    assert(fseek(capture, 0, SEEK_SET) == 0);
    length = fread(actual, 1u, sizeof actual - 1u, capture);
    actual[length] = '\0';
    assert(ferror(capture) == 0);
    fclose(capture);
    assert(length == sizeof expected - 1u);
    assert(memcmp(actual, expected, sizeof expected - 1u) == 0);
    assert(cosim.snd_tail == 0x12u);
    assert(cosim.snd_head == 0x12u);
    assert(cosim.rcv_tail == 0x42u);
    assert(mcu.snd_tail == 0x12u);
}

static void test_device_origins(void)
{
    const ModelProfile a = { .name = "8210" }, b = { .name = "5110" };
    struct Mad2 first = { .model = &a, .board_protocol = DSP54_RF_PROTOCOL_ROM5 };
    struct Mad2 second = { .model = &b, .board_protocol = DSP54_RF_PROTOCOL_ROM4 };
    char text[DSP_MDI_TRACE_ORIGIN_MAX];
    mdi_trace_origin_fields(&first, true, text, sizeof text);
    assert(!strcmp(text, "backend=cosim model=8210 rom=rom5"));
    mdi_trace_origin_fields(&second, false, text, sizeof text);
    assert(!strcmp(text, "backend=hle model=5110 rom=rom4"));
    first.board_protocol = DSP54_RF_PROTOCOL_ROM6;
    mdi_trace_origin_fields(&first, true, text, sizeof text);
    assert(!strcmp(text, "backend=cosim model=8210 rom=rom6"));
    first.board_protocol = DSP54_RF_PROTOCOL_UNKNOWN;
    first.fw.dsp_boot_ready = 4;
    mdi_trace_origin_fields(&first, true, text, sizeof text);
    assert(!strcmp(text, "backend=cosim model=8210 rom=?"));
    mdi_trace_origin_fields(&first, false, text, sizeof text);
    assert(!strcmp(text, "backend=hle model=8210 rom=rom4"));
    (void)setenv("DSPROMVER", "5", 1);
    mdi_trace_origin_fields(&second, false, text, sizeof text);
    assert(!strcmp(text, "backend=hle model=5110 rom=rom5"));
    (void)unsetenv("DSPROMVER");
}

int main(void)
{
    static const char expected[] =
        "[mdi] mcu   m2d snd op=1A len=2   word=28  step=100000 mcu=42 data=0011 backend=cosim model=3310 rom=05.79\n"
        "[mdi] cosim d2m rcv op=8B len=1   word=169 step=200000 mcu=84 data=AA backend=cosim model=3310 rom=05.79\n"
        "[mdi] mcu   m2d snd CONSUMED 28->30 step=100000 mcu=42 backend=cosim model=3310 rom=05.79\n"
        "[mdi] cosim d2m rcv CONSUMED 169->170 step=200000 mcu=84 backend=cosim model=3310 rom=05.79\n";
    DspMdiTraceEvent event;
    FILE *capture = mdi_trace_tmpfile();
    char actual[sizeof expected];
    size_t length;
    int saved_stdout;

    assert(capture != NULL);
    saved_stdout = dup(STDOUT_FILENO);
    assert(saved_stdout >= 0);
    assert(fflush(stdout) == 0);
    assert(dup2(fileno(capture), STDOUT_FILENO) >= 0);

    set_common(&event, "mcu", 100000u, 42u);
    event.kind = DSP_MDI_TRACE_RECORD;
    event.direction = DSP_MDI_TRACE_M2D;
    event.ring = DSP_MDI_TRACE_SND;
    event.op = 0x1Au;
    event.length = 2u;
    event.word = 28u;
    event.data_len = 2u;
    event.data[0] = 0x00u;
    event.data[1] = 0x11u;
    dsp_mdi_trace_emit(&event);

    set_common(&event, "cosim", 200000u, 84u);
    event.kind = DSP_MDI_TRACE_RECORD;
    event.direction = DSP_MDI_TRACE_D2M;
    event.ring = DSP_MDI_TRACE_RCV;
    event.op = 0x8Bu;
    event.length = 1u;
    event.word = 169u;
    event.data_len = 1u;
    event.data[0] = 0xAAu;
    dsp_mdi_trace_emit(&event);

    set_common(&event, "mcu", 100000u, 42u);
    event.kind = DSP_MDI_TRACE_CONSUMED;
    event.direction = DSP_MDI_TRACE_M2D;
    event.ring = DSP_MDI_TRACE_SND;
    event.from = 28u;
    event.to = 30u;
    dsp_mdi_trace_emit(&event);

    set_common(&event, "cosim", 200000u, 84u);
    event.kind = DSP_MDI_TRACE_CONSUMED;
    event.direction = DSP_MDI_TRACE_D2M;
    event.ring = DSP_MDI_TRACE_RCV;
    event.from = 169u;
    event.to = 170u;
    dsp_mdi_trace_emit(&event);

    assert(fflush(stdout) == 0);
    assert(dup2(saved_stdout, STDOUT_FILENO) >= 0);
    close(saved_stdout);

    assert(fseek(capture, 0, SEEK_SET) == 0);
    length = fread(actual, 1u, sizeof actual - 1u, capture);
    actual[length] = '\0';
    assert(ferror(capture) == 0);
    fclose(capture);
    assert(length == sizeof expected - 1u);
    assert(memcmp(actual, expected, sizeof expected - 1u) == 0);

    test_cosim_producer_mask();
    test_device_origins();
    test_mcu_sample();
    puts("test_dsp_mdi_trace: OK");
    return 0;
}
