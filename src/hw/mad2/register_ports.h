#ifndef DCT3_MAD2_REGISTER_PORTS_H
#define DCT3_MAD2_REGISTER_PORTS_H

#include "hw/display/display.h"

#include <stdbool.h>
#include <stdint.h>

struct RegisterAudit;

/* RAM-backed offsets already have the read value or completed write from
 * the ARM memory bus. The LCD accepts only the low byte at either port. */
typedef struct {
    uint32_t (*read_ram)(struct RegisterAudit *, uint32_t pc, uint32_t addr, uint32_t value);
    void (*write_ram)(struct RegisterAudit *, uint32_t pc, uint32_t addr, uint32_t value);
    void (*display)(DisplayState *, bool data, int size, uint32_t value);
} RegisterPorts;

RegisterPorts mad2_register_ports(void);
void mad2_display_write(DisplayState *display, bool data, int size, uint32_t value);

#endif
