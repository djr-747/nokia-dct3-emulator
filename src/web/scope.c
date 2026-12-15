/* Opt-in, single-threaded HLE oscilloscope. These are copies of the samples
 * already delivered to the handset and the BTS. Never clock an extra read. */
#include "web/cosim.h"
#ifdef DCT3_WEB_HLE
#include "gsm/radio/clocks.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "hw/cobba/cobba.h"
#include <emscripten.h>
#include <stddef.h>
#include <string.h>

enum { WINDOWS = 32, PAIRS = 512, MIN_PAIRS = 32 };
typedef struct {
    uint32_t serial, count, fn, tn, arfcn;
    int16_t iq[PAIRS][2];
} Window;
_Static_assert(offsetof(Window, iq) == 20, "web scope layout");
_Static_assert(GSM_RADIO_TX_WAVE_ACTIVE_SAMPLES <= PAIRS, "TX window too small");

typedef struct {
    Window ring[WINDOWS];
    unsigned head, size;
    uint32_t serial;
} History;

static struct {
    CobbaRfSampleObserverContext rx;
    History history[2];
    Window pending;
    uint64_t last_qs;
    int16_t i;
    bool have_i;
} scope;
static Dct3Machine *bound;
static bool requested;

static void publish(History *history, const Window *window)
{
    if (window->count < MIN_PAIRS)
        return;
    Window *out = &history->ring[history->head];
    memcpy(out, window, offsetof(Window, iq) + window->count * sizeof window->iq[0]);
    out->serial = ++history->serial;
    history->head = (history->head + 1u) % WINDOWS;
    if (history->size < WINDOWS)
        ++history->size;
}

static void finish_rx(void)
{
    publish(&scope.history[0], &scope.pending);
    scope.pending.count = 0;
    scope.have_i = false;
}

static void rx_word(void *opaque, const CobbaRfSampleEvent *event)
{
    (void)opaque;
    /* A scan has no air clock. Never join across a dropped word, a
     * retune, a repeated component, or a missing provenance stamp. */
    const unsigned invalid = COBBA_RF_SAMPLE_STATUS_UNDERRUN |
        COBBA_RF_SAMPLE_STATUS_RX_CLOSED | COBBA_RF_SAMPLE_STATUS_DISABLED |
        COBBA_RF_SAMPLE_STATUS_DIAGNOSTIC;
    if (!(event->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE) ||
        (event->status & invalid) || event->burst == 'P' ||
        (event->lane != 'I' && event->lane != 'Q')) {
        finish_rx();
        return;
    }
    Window *w = &scope.pending;
    const bool is_i = event->lane == 'I';
    if ((event->status & COBBA_RF_SAMPLE_STATUS_FIFO_DROP) ||
        event->source_qs != scope.last_qs + 1u ||
        event->source_arfcn != w->arfcn || is_i == scope.have_i)
        finish_rx();
    scope.last_qs = event->source_qs;
    if (is_i) {
        if (!w->count) {
            w->fn = event->source_fn;
            w->tn = (event->source_qs % GSM_QS_PER_FRAME) / GSM_QS_PER_SLOT;
            w->arfcn = event->source_arfcn;
        }
        scope.i = event->value;
        scope.have_i = true;
    } else if (scope.have_i) {
        w->iq[w->count][0] = scope.i;
        w->iq[w->count++][1] = event->value;
        scope.have_i = false;
        if (w->count == PAIRS)
            finish_rx();
    }
}

static void tx_burst(void *opaque, const GsmRadioTxWave *wave,
                     const GsmRadioTxIqBlock *block)
{
    (void)opaque;
    if (!wave || !block || !block->active_qs ||
        block->active_qs > GSM_RADIO_TX_WAVE_ACTIVE_QS)
        return;
    Window w;
    w.serial = 0;
    w.fn = block->frame_fn;
    w.tn = block->timeslot;
    w.arfcn = block->arfcn;
    w.count = block->active_qs / GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS;
    memcpy(w.iq, wave->iq, w.count * sizeof w.iq[0]);
    publish(&scope.history[1], &w);
}

void web_rf_scope_bind(Dct3Machine *machine)
{
    static const GsmRadioTxIqObserver tx = { .observe = tx_burst };
    bound = machine;
    memset(&scope, 0, sizeof scope);
    const DspOps *ops = machine_active_dsp(machine);
    if (!ops || !ops->observe_rf)
        return;
    DspRfObservers observers = {0};
    if (requested) {
        cobba_rf_sample_observer_context_init(&scope.rx, rx_word, NULL);
        scope.rx.rf = &machine->cobba_rf;
        observers.rx = &scope.rx;
        observers.tx_iq = &tx;
    }
    ops->observe_rf(machine_dsp_ctx(&machine->mad2, ops), observers);
}

EMSCRIPTEN_KEEPALIVE
void dct3_web_rf_monitor(int enable)
{
    if (requested == (enable != 0))
        return;
    requested = enable != 0;
    if (bound)
        web_rf_scope_bind(bound);
}

/* Consume only the display history. The pointer is borrowed until stepping
 * resumes. A serial jump marks overwritten windows, never synthetic zeros. */
EMSCRIPTEN_KEEPALIVE
const Window *dct3_web_rf_window(unsigned direction)
{
    if (direction > 1u)
        return NULL;
    History *h = &scope.history[direction];
    if (!h->size)
        return NULL;
    const unsigned at = (h->head + WINDOWS - h->size) % WINDOWS;
    --h->size;
    return &h->ring[at];
}
#endif
