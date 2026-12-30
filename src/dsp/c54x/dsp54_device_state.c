/* Native snapshots share the enclosing machine's ABI. Save peripheral
 * state by value, excluding executable mappings, borrowed images, grant
 * deadlines, host endpoints and the current thread's scheduler view. */
#include "dsp54_device_internal.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t image_id[20];
    uint8_t clocked, stop;
    uint8_t cpu[offsetof(C54, limit)];
    /* Two zero-filled alignment bytes before history in D54SNAP v76.
     * A zero adjustment restores the live SP used by earlier builds. */
    uint16_t sp_adjust;
    C54Sample history[2];
    uint64_t io_read_at, io_write_at, hint_edges;
    uint16_t deferred, uncertain_lines;
    DspPll pll;
    DspTimerPort timer;
    Mad2Hpi hpi;
    Mad2Serial serial[2];
    uint16_t data[65536];
    uint16_t pram[MAD2_PRAM_WORDS];
} DeviceImage;

size_t dsp54_device_state_size(void)
{
    return sizeof(DeviceImage);
}

int dsp54_device_save(const Dsp54 *d, void *out, size_t length)
{
    if (!d || d->running || !out || length != sizeof(DeviceImage))
        return -1;
    const Mad2Dsp *m = &d->chip;
    DeviceImage *v = calloc(1, sizeof *v);
    if (!v)
        return -1;
    memcpy(v->image_id, d->image_id, sizeof v->image_id);
    v->clocked = d->clocked;
    v->stop = d->stop;
    memcpy(v->cpu, &m->cpu, sizeof v->cpu);
    v->sp_adjust = (uint16_t)(m->cpu.direct_sp - m->cpu.sp);
    memcpy(v->history, m->cpu.history, sizeof v->history);
    v->io_read_at = m->bus.io_read_at;
    v->io_write_at = m->bus.io_write_at;
    v->deferred = m->bus.deferred;
    v->hint_edges = m->hint_edges;
    v->uncertain_lines = m->uncertain_lines;
    v->pll = m->pll;
    v->timer = m->timer;
    v->hpi = m->hpi;
    memcpy(v->serial, m->serial, sizeof v->serial);
    memcpy(v->data, m->data, sizeof v->data);
    memcpy(v->pram, m->pram, sizeof v->pram);
    memcpy(out, v, sizeof *v);
    free(v);
    return 0;
}

static int valid(const Dsp54 *d, const DeviceImage *v, const C54 *cpu)
{
    if (memcmp(v->image_id, d->image_id, sizeof v->image_id) ||
        v->clocked != d->clocked || v->stop > C54_STOP_UNSUPPORTED ||
        cpu->xpc > 127 || cpu->idle > 3 || cpu->target_page > 127 ||
        v->timer.count > 3 || v->timer.counter.psc > 15 ||
        v->timer.clock > cpu->cycles)
        return 0;
    for (unsigned i = 0; i < v->timer.count; ++i) {
        const DspTimerWrite *w = &v->timer.writes[i];
        if (w->reg < DSP_TIM || w->reg > DSP_TCR ||
            (i && v->timer.writes[i-1].at > w->at))
            return 0;
    }
    return 1;
}

struct Dsp54DeviceRestore {
    DeviceImage image;
    C54 cpu;
};

Dsp54DeviceRestore *dsp54_device_prepare_restore(const Dsp54 *d, const void *input,
                                               size_t length)
{
    if (!d || d->running || !input || length != sizeof(DeviceImage))
        return NULL;
    Dsp54DeviceRestore *restore = calloc(1, sizeof *restore);
    if (!restore)
        return NULL;
    DeviceImage *v = &restore->image;
    C54 *cpu = &restore->cpu;
    memcpy(v, input, sizeof *v);
    memcpy(cpu, v->cpu, sizeof v->cpu);
    if (!valid(d, v, cpu)) {
        free(restore);
        return NULL;
    }
    cpu->direct_sp = (uint16_t)(cpu->sp + v->sp_adjust);
    memcpy(cpu->history, v->history, sizeof cpu->history);
    return restore;
}

void dsp54_device_install_restore(Dsp54 *d, const Dsp54DeviceRestore *restore)
{
    const DeviceImage *v = &restore->image;
    Mad2Dsp *m = &d->chip;
    m->cpu = restore->cpu;
    d->stop = (C54Stop)v->stop;
    m->bus.io_read_at = v->io_read_at;
    m->bus.io_write_at = v->io_write_at;
    m->bus.deferred = v->deferred;
    m->hint_edges = v->hint_edges;
    m->uncertain_lines = v->uncertain_lines;
    m->pll = v->pll;
    m->timer = v->timer;
    m->hpi = v->hpi;
    memcpy(m->serial, v->serial, sizeof m->serial);
    memcpy(m->data, v->data, sizeof m->data);
    memcpy(m->pram, v->pram, sizeof m->pram);
    mad2_dsp_rebind(m);
    dsp54_invalidate_ring(d);
    d->mdi_trace.valid = 0;
    d->mdi_pending = true;
}

int dsp54_device_restore(Dsp54 *d, const void *input, size_t length)
{
    Dsp54DeviceRestore *restore = dsp54_device_prepare_restore(d, input, length);
    if (!restore)
        return -1;
    dsp54_device_install_restore(d, restore);
    free(restore);
    return 0;
}
