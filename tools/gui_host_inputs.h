#ifndef DCT3_GUI_HOST_INPUTS_H
#define DCT3_GUI_HOST_INPUTS_H

enum {
    GUI_HOST_LEVEL = 1u,
    GUI_HOST_POWER = 2u,
    GUI_HOST_WIFI = 4u
};

typedef struct {
    int percent;  // 0..100, -1 if unknown
    int external; // 0 or 1, -1 if unknown
    int wifi_dbm; // negative, 0 if unknown
} GuiHostInputs;

// Read only the requested local sensors. No network scan or helper processes.
GuiHostInputs gui_host_inputs_read(unsigned enabled, const char *supplies, const char *wireless);
GuiHostInputs gui_host_inputs_live(unsigned enabled);

#endif
