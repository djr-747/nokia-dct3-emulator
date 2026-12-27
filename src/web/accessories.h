/* Private WASM exports for the battery, charger and mono headset.
 * Included by main.c, which owns the active machine. */
#pragma once

/* Battery and charger use raw ten-bit CCONT readings on channels 2 and 5. */
EMSCRIPTEN_KEEPALIVE
void dct3_web_set_battery(int adc) { mad2_set_battery_adc(&g_mach.mad2, (uint16_t)adc); }
EMSCRIPTEN_KEEPALIVE
int  dct3_web_get_battery(void)    { return g_mach.mad2.ccont.adc[2]; }
EMSCRIPTEN_KEEPALIVE
void dct3_web_set_charger(int adc) { machine_set_charger_adc(&g_mach, (uint16_t)adc); }
EMSCRIPTEN_KEEPALIVE
int  dct3_web_get_charger(void)    { return g_mach.mad2.ccont.adc[5]; }

/* The firmware samples the CCONT divider to classify the accessory. */
EMSCRIPTEN_KEEPALIVE
void dct3_web_set_headset(int connected)
{
    if (!machine_attach_audio_accessory(&g_mach, connected ? DCT3_ACCESSORY_HEADSET : DCT3_ACCESSORY_NONE))
        mad2_set_headset(&g_mach.mad2, connected);
}
EMSCRIPTEN_KEEPALIVE
int dct3_web_get_headset(void)
{
    /* NPM-5 has a separate plug switch. A biased HDC-5 can measure
     * above the ADC threshold, even while it is firmly connected. */
    if (machine_audio_connector(&g_mach) == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET)
        return machine_audio_accessory(&g_mach) == DCT3_ACCESSORY_HEADSET;
    return g_mach.mad2.ccont.adc[0] < 0x0200u;
}
