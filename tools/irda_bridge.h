#pragma once

#include <stdbool.h>
#include <stdint.h>

struct Dct3Machine;
typedef struct IrdaBridge IrdaBridge;

bool irda_bridge_attach(IrdaBridge **slot, struct Dct3Machine *machine,
                        const char *port, const char *pty);
bool irda_bridge_poll(IrdaBridge *bridge, uint64_t rtc);
void irda_bridge_close(IrdaBridge *bridge);
