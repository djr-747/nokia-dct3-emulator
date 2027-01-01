#ifndef DCT3_GUI_ACCESSORY_H
#define DCT3_GUI_ACCESSORY_H

#include <SDL.h>
#include "machine/machine.h"

typedef struct {
    bool present, stereo, line_in;
} GuiMu4Jacks;

static inline const char *gui_accessory_help(Dct3Machine *m, GuiMu4Jacks *jacks)
{
    *jacks = (GuiMu4Jacks){0};
#ifdef DCT3_NME3
    if (m->mad2.model && m->mad2.model->asic.ignition_mask) {
        if (rte2hj_lifted(&m->mad2.mbus.handset))
            return m->mad2.ignition_off ? "F11 Seat / Ctrl+F11 IGN on"
                                        : "F11 Seat / Ctrl+F11 IGN off";
        return m->mad2.ignition_off ? "F11 Lift / Ctrl+F11 IGN on"
                                    : "F11 Lift / Ctrl+F11 IGN off";
    }
#endif
    const Dct3AudioConnector connector = machine_audio_connector(m);
    if (connector == DCT3_AUDIO_CONNECTOR_UNMODELED)
        return NULL;
    if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET) {
        if (machine_mu4_stereo(m, &jacks->stereo) && machine_mu4_line_in(m, &jacks->line_in)) {
            jacks->present = true;
            return NULL; /* The monitor shows individual socket buttons. */
        }
        return machine_audio_accessory(m) == DCT3_ACCESSORY_HEADSET ? "F10 Unplug HDC-5" : "F10 Attach HDC-5";
    }
    if (connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM) {
        switch (machine_audio_accessory(m)) {
        case DCT3_ACCESSORY_HEADSET: return "F10 Unplug HDC-9P";
        case DCT3_ACCESSORY_HANDSFREE: return "F11 HSU-1 / Ctrl+F11 IGN";
        default: return "F10 HDC-9P / Ctrl+F10 HFU-2";
        }
    }
    if (dct3_audio_connector_is_janette(connector)) {
        switch (machine_audio_accessory(m)) {
        case DCT3_ACCESSORY_HEADSET: return "F10 Unplug HDC-5";
        case DCT3_ACCESSORY_HANDSFREE: return "Ctrl+F10 Unplug PPH-1";
        case DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC: return "Ctrl+F10 Unplug PPH-1 + HFM-8";
        default:
            return m->mad2.ccont.charger_present ? "Unplug charger for PPH-1"
                                                : "F10 HDC-5 / Ctrl+F10 PPH-1";
        }
    }
    switch (machine_audio_accessory(m)) {
    case DCT3_ACCESSORY_HEADSET: return "F10 Headset";
    case DCT3_ACCESSORY_HANDSFREE: return "F10 Handsfree";
    default: return "F10 No accessory";
    }
}

static inline bool gui_accessory_key(Dct3Machine *m, SDL_Keycode key, bool down,
                                     unsigned modifiers, void (*stereo_unplugged)(void))
{
#ifdef DCT3_NME3
    if (key == SDLK_F11 && m->mad2.model && m->mad2.model->asic.ignition_mask) {
        if (down && (modifiers & KMOD_CTRL))
            machine_set_ignition(m, m->mad2.ignition_off);
        else if (down)
            machine_rte2hj_hook(m, !rte2hj_lifted(&m->mad2.mbus.handset));
        return true;
    }
#endif
    const Dct3AudioConnector connector = machine_audio_connector(m);
    if (connector == DCT3_AUDIO_CONNECTOR_UNMODELED || connector == DCT3_AUDIO_CONNECTOR_GM8B)
        return false;
    if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET && key == SDLK_F10 &&
        (modifiers & KMOD_CTRL)) {
        bool inserted;
        if (down && machine_mu4_stereo(m, &inserted)) {
            const bool changed = machine_set_mu4_stereo(m, !inserted);
            if (changed && inserted)
                stereo_unplugged();
        }
        return true;
    }
    /* Always let F11 up release a held headset button, even if Ctrl
     * was pressed after the button went down. */
    if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET && key == SDLK_F11 &&
        down && (modifiers & KMOD_CTRL)) {
        bool inserted;
        if (machine_mu4_line_in(m, &inserted))
            machine_set_mu4_line_in(m, !inserted);
        return true;
    }
    if (key == SDLK_F11 && connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM &&
        machine_audio_accessory(m) == DCT3_ACCESSORY_HANDSFREE) {
        if (down)
            machine_toggle_hfu2_input(m, modifiers & KMOD_CTRL ? MBUS_HFU2_IGNITION
                                                              : MBUS_HFU2_HANDSET_LIFTED);
        return true;
    }
    const bool hfm8_key = key == SDLK_F11 && (modifiers & KMOD_CTRL) &&
                          machine_audio_accessory_supported(m, DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC);
    if (key == SDLK_F11 && (!hfm8_key || !down)) {
        machine_set_headset_hook(m, down);
        return true;
    }
    if ((key != SDLK_F10 && !hfm8_key) || !down)
        return false;
    const Dct3AudioAccessory current = machine_audio_accessory(m);
    if (dct3_audio_connector_is_janette(connector) || connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM) {
        if (modifiers & KMOD_CTRL) {
            // The powered kit connects audio and charging. Present both edges
            // before the guest runs so the connector IRQs can be serviced.
            if (dct3_audio_accessory_is_handsfree(current)) {
                machine_set_charger_connected(m, false);
                machine_attach_audio_accessory(m, DCT3_ACCESSORY_NONE);
            } else if (current == DCT3_ACCESSORY_NONE && !m->mad2.ccont.charger_present) {
                const Dct3AudioAccessory kit = hfm8_key
                    ? DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC : DCT3_ACCESSORY_HANDSFREE;
                if (machine_audio_accessory_supported(m, kit)) {
                    machine_set_charger_connected(m, true);
                    machine_attach_audio_accessory(m, kit);
                }
            }
        } else if (!dct3_audio_accessory_is_handsfree(current)) {
            machine_attach_audio_accessory(m, current == DCT3_ACCESSORY_HEADSET
                                           ? DCT3_ACCESSORY_NONE : DCT3_ACCESSORY_HEADSET);
        }
        return true;
    }
    static const Dct3AudioAccessory choices[] = {
        DCT3_ACCESSORY_NONE, DCT3_ACCESSORY_HEADSET, DCT3_ACCESSORY_HANDSFREE,
    };
    const unsigned count = sizeof(choices) / sizeof(choices[0]);
    unsigned index = 0;
    while (index + 1 < count && choices[index] != current)
        ++index;
    for (unsigned offset = 1; offset < count; ++offset) {
        Dct3AudioAccessory next = choices[(index + offset) % count];
        if (machine_attach_audio_accessory(m, next))
            return true;
    }
    return false;
}

#endif
