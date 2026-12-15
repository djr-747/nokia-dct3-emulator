#ifndef DCT3_WEB_COSIM_H
#define DCT3_WEB_COSIM_H

#include "machine/machine.h"
#include "services/rom6_identity.h"

Dsp54ImageResolveError web_radio_machine_init(Dct3Machine *machine,
                                              const ModelProfile *profile);
int web_peer_init(Dct3Machine *machine);
void web_peer_step_event(Dct3Machine *machine);
int web_peer_incoming_call(const char *number);
int web_peer_incoming_text(Dct3Machine *machine, const char *originator, const char *text);
int web_peer_incoming_binary(Dct3Machine *machine, const char *originator,
                             const uint8_t *data, size_t length,
                             uint16_t destination, uint16_t source);
void web_cosim_set_serial(const uint8_t *serial);
int web_bind_mu4(Dct3Machine *machine);
void web_rf_scope_bind(Dct3Machine *machine);

#endif
