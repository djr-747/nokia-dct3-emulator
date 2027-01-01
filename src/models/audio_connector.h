#ifndef DCT3_MODELS_AUDIO_CONNECTOR_H
#define DCT3_MODELS_AUDIO_CONNECTOR_H

#include <stdbool.h>

/* Connector wiring implemented by the machine for this handset board. */
typedef enum {
    DCT3_AUDIO_CONNECTOR_UNMODELED,
    DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM,
    DCT3_AUDIO_CONNECTOR_NSE8_JANETTE,
    DCT3_AUDIO_CONNECTOR_NHM5_JANETTE,
    DCT3_AUDIO_CONNECTOR_NSE5_SYSTEM,
    DCT3_AUDIO_CONNECTOR_NSE6_HEADSET,
    DCT3_AUDIO_CONNECTOR_NPM5_HEADSET,
    DCT3_AUDIO_CONNECTOR_GENIO_JANETTE,
    DCT3_AUDIO_CONNECTOR_RM7L_JANETTE,
    DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM,
    DCT3_AUDIO_CONNECTOR_RB9_JANETTE,
    DCT3_AUDIO_CONNECTOR_GM8B,
} Dct3AudioConnector;

static inline bool dct3_audio_connector_has_button_ctrl_2(Dct3AudioConnector connector)
{
    return connector == DCT3_AUDIO_CONNECTOR_GENIO_JANETTE ||
           connector == DCT3_AUDIO_CONNECTOR_RB9_JANETTE;
}

static inline bool dct3_audio_connector_is_rm7_janette(Dct3AudioConnector connector)
{
    return connector == DCT3_AUDIO_CONNECTOR_RM7L_JANETTE ||
           dct3_audio_connector_has_button_ctrl_2(connector);
}

static inline bool dct3_audio_connector_is_janette(Dct3AudioConnector connector)
{
    return connector == DCT3_AUDIO_CONNECTOR_NSE8_JANETTE ||
           connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE ||
           dct3_audio_connector_is_rm7_janette(connector);
}

#endif
