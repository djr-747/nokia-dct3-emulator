#pragma once

#include <stdbool.h>
#include <stdint.h>

struct Dct3Machine;
typedef struct FbusBridge FbusBridge;

bool fbus_bridge_attach(FbusBridge **slot, struct Dct3Machine *machine,
                        const char *port, const char *pty, const char *automatic,
                        const char *modem_port, const char *modem_pty);
bool fbus_bridge_poll(FbusBridge *bridge, uint64_t rtc);
void fbus_bridge_close(FbusBridge *bridge);
