/* Main-thread handoff only: provider pointers never cross into the worker. */
#include "gui_rf_monitor.h"
#include <stdio.h>

void gui_rf_monitor_analysis_submit(GuiRfMonitor *rf, GuiRfFftJob *job)
{
    if (!rf || !rf->monitor_enabled || rf->monitor_paused) return;
    job->stamp.generation = rf->analysis_generation;
    job->stamp.serial = ++rf->analysis_serial;
    unsigned direction = job->stamp.direction ? 1u : 0u;
    unsigned bit = 1u << direction;
    if (rf->analysis_pending_mask & bit) ++rf->analysis_rejected;
    rf->analysis_pending_mask &= ~bit;
    if (!rf->worker) {
        ++rf->analysis_rejected;
    } else if (!gui_rf_worker_submit(rf->worker, job)) {
        /* Keep only the newest window per direction across brief contention.
         * No retry loop, allocation or wait occurs on the emulation thread. */
        rf->analysis_pending[direction] = *job;
        rf->analysis_pending_mask |= bit;
    }
}

void gui_rf_monitor_analysis_poll(GuiRfMonitor *rf)
{
    GuiRfFftResult result;
    if (!rf || !rf->monitor_enabled || rf->monitor_paused) return;
    for (unsigned direction = 0; direction < 2; ++direction) {
        unsigned bit = 1u << direction;
        if (!(rf->analysis_pending_mask & bit)) continue;
        GuiRfFftJob *job = &rf->analysis_pending[direction];
        if (job->stamp.generation != rf->analysis_generation ||
            gui_rf_worker_submit(rf->worker, job))
            rf->analysis_pending_mask &= ~bit;
    }
    for (unsigned n = 0; n < GUI_RF_WORKER_DEPTH; ++n) {
        if (!gui_rf_worker_take(rf->worker, &result,
                &rf->analysis_input_dropped, &rf->analysis_output_dropped)) break;
        if (result.stamp.generation != rf->analysis_generation) continue;
        if (result.stamp.direction) gui_rf_monitor_tx_result(rf, &result);
        else gui_rf_monitor_rx_result(rf, &result);
        rf->panel_dirty = 1;
    }
}

void gui_rf_monitor_analysis_status(GuiRfMonitor *rf, int x, int y)
{
    char line[140];
    if (!rf->draw_text) return;
    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    snprintf(line, sizeof line,
             "TX SAMPLE RATE %.3f kS/s / FFT LOSS %llu/%llu/%llu%s",
             (double)GUI_RF_TX_SAMPLE_RATE_HZ / 1000.0,
             (unsigned long long)rf->analysis_rejected,
             (unsigned long long)rf->analysis_input_dropped,
             (unsigned long long)rf->analysis_output_dropped,
             rf->worker ? "" : " UNAVAILABLE");
    rf->draw_text(rf->renderer, x, y, line, 1);
}
