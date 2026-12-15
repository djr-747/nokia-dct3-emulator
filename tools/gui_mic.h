#ifndef DCT3_GUI_MIC_H
#define DCT3_GUI_MIC_H
#include "gui.h"
/* GUI thread owns device lifecycle; callback/source exchange is serialized
 * inside this module. Close only after the emulation source is quiescent. */
void gui_mic_open(int playback_opened, int meters, uint32_t target_rate);
void gui_mic_close(void);
void gui_mic_status(GuiHostStatus *host, int codec_open, uint32_t now_ms);
/* Shared SDL backend preference remains with the playback-device owner. */
int gui_audio_prefer_pipewire(void);
void gui_audio_clear_pipewire_hint(void);
#endif
