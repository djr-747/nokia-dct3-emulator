/* Local programmer cable at the PUP register boundary. No loader, firmware
 * or ROM bytes are supplied by this interface. Only the caller owns the NOR
 * array. The service CPU is discarded on each virtual power cycle. */
#ifndef DCT3_FLASHER_BUS_H
#define DCT3_FLASHER_BUS_H
#include "hw/flash/flash.h"
#include "hw/display/display.h"
#include <stddef.h>
#include <stdint.h>

struct ModelProfile;
typedef struct FlasherBus FlasherBus;
typedef struct FlasherReport {
    uint32_t ack, accepted, received, ready, sent, finished; /* CPU cycles */
    uint32_t program_words, erases;
    uint8_t id[146];
    size_t id_size;
    uint32_t pc;
    uint32_t stopped; /* Last cycle of an interrupted exchange. */
    int watchdog_reset;
} FlasherReport;

FlasherBus *flasher_bus_open(const FlashState *device, const uint8_t *image,
                             uint8_t asic, int external_vpp, DisplayState *display);
void flasher_bus_close(FlasherBus *bus);
int flasher_bus_boot(FlasherBus *bus, const struct ModelProfile *profile,
                     const uint8_t *wire, size_t bytes, FlasherReport *report);
/* Absolute guest cycles spent waiting for the next cable command after ID. */
int flasher_bus_wait(FlasherBus *bus, uint64_t elapsed);
const char *flasher_bus_error(const FlasherBus *bus);
int flasher_bus_load(FlasherBus *bus, const uint8_t *wire, size_t bytes,
                     uint8_t *reply, size_t count, FlasherReport *report);
const uint8_t *flasher_bus_array(const FlasherBus *bus);
#endif
