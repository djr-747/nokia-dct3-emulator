#ifndef DCT3_MAD2_GENSIO_H
#define DCT3_MAD2_GENSIO_H

#include "hw/ccont/ccont.h"

struct Dct3Machine;

/* MAD2 serial controller. Retain the reply independently of changes
 * at the selected CCONT register while the processor is busy. */
typedef struct {
    uint64_t deadline;
    uint32_t command_pc;     // preserve the issuing instruction for CCLOG
    uint8_t config, status, data, period;
} GensioState;

/* M7.read at CFG=25h. The last observed transmit sample was at
 * 85 clocks, the first receive sample at 112. The byte arrived after
 * 193 and by 219. Fit two equal intervals of nine 12-clock periods.
 * The early port released the select between clocks 9 and 18 after
 * reading. The fit uses the measured ARM bus and GENSIO together. */
enum { GENSIO_PERIODS_PER_PHASE = 9 };

enum { GENSIO_IDLE = 0x03, GENSIO_READY = 0x07, GENSIO_TX = 0x11,
       GENSIO_RX = 0x21, GENSIO_DRAIN = 0x31 };

/* Selected once at construction. The snapshot retains the serial controller,
 * while the current session supplies the register handlers. */
typedef struct {
    uint8_t (*read)(CcontState *cc, const RtcState *rtc, const GensioState *port);
    void (*write)(struct Dct3Machine *machine, uint32_t pc, uint8_t byte);
} CcontSerialOps;

uint8_t gensio_read_register(CcontState *cc, const RtcState *rtc, const GensioState *port);
void gensio_advance(GensioState *port, CcontState *cc, const RtcState *rtc,
                    uint8_t rx_ready, uint64_t now, const CcontSerialOps *ops);

#endif
