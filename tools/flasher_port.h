/* Development frontend only. Port is closed unless FLASHPORT is set. */
#ifndef DCT3_FLASHER_PORT_H
#define DCT3_FLASHER_PORT_H
#include "hw/flash/flash.h"
#include "hw/display/display.h"
#include <stdint.h>

typedef struct FlasherPort FlasherPort;
enum FlasherAction { FLASHER_FAILED = -1, FLASHER_CONTINUE, FLASHER_HOLD, FLASHER_REBOOT,
                     FLASHER_QUIT };

FlasherPort *flasher_port_open(const char *number, const char *model, uint8_t asic,
                              int external_vpp, int hold);
int flasher_port_held(const FlasherPort *port);
int flasher_port_take_watchdog(FlasherPort *port);
const char *flasher_port_status(const FlasherPort *port);
int flasher_port_release_idle(FlasherPort *port);
enum FlasherAction flasher_port_step(FlasherPort *port, FlashState *chip, uint8_t *ram,
                                     uint64_t cycle, DisplayState *display);
void flasher_port_close(FlasherPort *port);
#endif
