/* Control, data and compare inputs of the COBBA transmit port. */
#ifndef DSP54_TX_PORT_H
#define DSP54_TX_PORT_H

#include <stdint.h>

enum { DSP54_TX_WORDS = 15 };
enum { DSP54_TX_IDLE, DSP54_TX_FILLING, DSP54_TX_COMMITTED };

typedef struct {
    uint16_t words[DSP54_TX_WORDS];
    uint16_t count;
    uint16_t active;
    uint16_t overflow;
    uint64_t script_start_cycle;
    uint64_t request_cycle;
} Dsp54TxBuffer;

typedef struct {
    uint16_t script_stage;
    uint16_t request_valid;
} Dsp54TxControl;

/* Borrow both banks for one operation. Combining the saved fields in
 * one structure would insert tail padding before the measurement unit. */
typedef struct {
    Dsp54TxBuffer *buffer;
    Dsp54TxControl *control;
} Dsp54TxPort;

/* P0F starts a new transaction. Zero arm_word cancels an unbound sequence. */
void dsp54_tx_compare(Dsp54TxPort port, uint16_t value, uint64_t write_cycle,
                      uint16_t arm_word);
/* Return 1 for a complete commit, -1 for a rejected commit, otherwise 0. */
int dsp54_tx_write(Dsp54TxPort port, uint16_t address, uint16_t value);
/* Return 1 for a timed release, -1 for an untimed release, 0 if held.
 * The payload remains readable until the next transaction. */
int dsp54_tx_release(Dsp54TxPort port, uint16_t active_p0f, uint64_t *request_cycle);

#endif
