/* Internal TX IQ processing shared by the monitor and its renderer. */
#ifndef DCT3_GUI_RF_MONITOR_TX_H
#define DCT3_GUI_RF_MONITOR_TX_H

#ifdef DCT3_SDL

#include <stddef.h>
#include <stdint.h>

#include "gui_rf_monitor.h"

void gui_rf_monitor_tx_history_reset(GuiRfMonitor *rf);
void gui_rf_monitor_tx_consume(GuiRfMonitor *rf,
                               const GuiCosimTxIqSample *samples,
                               size_t count, uint64_t dropped);
unsigned gui_rf_monitor_tx_iq_index(const GuiRfMonitor *rf,
                                    unsigned logical);
const GuiCosimTxIqSample *gui_rf_monitor_tx_iq_at(const GuiRfMonitor *rf,
                                                  unsigned logical);

#endif /* DCT3_SDL */

#endif /* DCT3_GUI_RF_MONITOR_TX_H */
