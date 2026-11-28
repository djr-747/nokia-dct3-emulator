#ifndef DCT3_WEB_COSIM_H
#define DCT3_WEB_COSIM_H

#include "machine/machine.h"
#include "services/rom6_identity.h"

void web_cosim_configure(void);
int web_peer_init(Dct3Machine *machine);
int web_peer_incoming_call(const char *number);
void web_cosim_set_serial(const uint8_t *serial);

#endif
