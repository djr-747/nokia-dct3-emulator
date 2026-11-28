/* Bounded observer-only FFT service. No emulator or renderer access. */
#ifndef GUI_RF_WORKER_H
#define GUI_RF_WORKER_H
#include "gui.h"
#include "gui_rf_fft.h"
#include <stdint.h>
#define GUI_RF_WORKER_DEPTH 64u

typedef struct GuiRfFftStamp {
    uint64_t generation;
    uint64_t serial;
    uint64_t rx_segment;
    int gap_before;
    unsigned direction; /* 0 RX, 1 TX */
    int gap, untimed, time_mixed;
    GuiCosimRxSample rx_first, rx_last;
    GuiCosimTxIqSample tx_first, tx_last;
} GuiRfFftStamp;

typedef struct GuiRfFftJob {
    GuiRfFftStamp stamp;
    unsigned count;
    int16_t i[GUI_RF_FFT_N], q[GUI_RF_FFT_N];
} GuiRfFftJob;

typedef struct GuiRfFftResult {
    GuiRfFftStamp stamp;
    unsigned count;
    double db[GUI_RF_FFT_N];
} GuiRfFftResult;

typedef struct GuiRfWorker GuiRfWorker;
/* Allocation/thread creation occurs only here, after explicit opt-in. */
GuiRfWorker *gui_rf_worker_create(void);
void gui_rf_worker_destroy(GuiRfWorker *worker);
/* Main-thread calls never wait for the queue lock. Submit replaces oldest
 * queued input if full; take returns 0 if empty or temporarily busy.
 * Caller owns rejected-submit accounting. Output overflow is reported below. */
int gui_rf_worker_submit(GuiRfWorker *worker, const GuiRfFftJob *job);
int gui_rf_worker_take(GuiRfWorker *worker, GuiRfFftResult *result,
                       uint64_t *input_dropped, uint64_t *output_dropped);
/* Non-waiting idle query for lifecycle tests and diagnostics. */
int gui_rf_worker_idle(GuiRfWorker *worker);
#endif
