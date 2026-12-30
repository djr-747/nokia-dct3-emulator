#include "dsp54_tx_port.h"

enum { TX_RELEASE_COMPARE = 0x09C4u };

static void clear_sequence(Dsp54TxPort port)
{
    port.buffer->script_start_cycle = 0u;
    port.control->script_stage = 0u;
}

static void clear_request(Dsp54TxPort port)
{
    port.buffer->request_cycle = 0u;
    port.control->request_valid = 0u;
}

void dsp54_tx_compare(Dsp54TxPort port, uint16_t value, uint64_t write_cycle,
                      uint16_t arm_word)
{
    uint16_t *stage = &port.control->script_stage;

    if (!arm_word) {
        clear_sequence(port);
    } else if (value == 0x01F4u) {
        /* An open or committed buffer owns its request edge. Once
         * released, retry timing belongs to the firmware. */
        if (port.buffer->active != DSP54_TX_IDLE)
            return;
        port.buffer->script_start_cycle = write_cycle;
        *stage = 1u;
    } else if (value == 0x03E8u && *stage == 1u) {
        *stage = 2u;
    } else if (value == arm_word && *stage == 2u) {
        *stage = 3u;
    } else if (value == TX_RELEASE_COMPARE && *stage == 3u) {
        *stage = 4u;
    } else {
        clear_sequence(port);
    }
}

int dsp54_tx_write(Dsp54TxPort port, uint16_t address, uint16_t value)
{
    Dsp54TxBuffer *buffer = port.buffer;
    if (address == 0x27u) {
        if (buffer->active != DSP54_TX_FILLING)
            return 0;
        if (buffer->count < DSP54_TX_WORDS)
            buffer->words[buffer->count++] = value;
        else
            buffer->overflow = 1u;
        return 0;
    }
    if (address != 0x21u)
        return 0;

    unsigned control = value & 0x0E00u;
    if (control == 0x0A00u) {
        buffer->count = 0u;
        buffer->overflow = 0u;
        buffer->active = DSP54_TX_FILLING;
        port.control->request_valid = port.control->script_stage == 4u;
        buffer->request_cycle = port.control->request_valid ? buffer->script_start_cycle : 0u;
        clear_sequence(port);
        return 0;
    }

    /* Any other P21 control aborts a partial payload. Only a full
     * commit transfers ownership to the peripheral until P0F expires. */
    int commit = control == 0x0600u;
    if (!commit && buffer->active != DSP54_TX_FILLING)
        return 0;
    int complete = commit && buffer->active == DSP54_TX_FILLING &&
                   !buffer->overflow && buffer->count == DSP54_TX_WORDS;
    buffer->active = complete ? DSP54_TX_COMMITTED : DSP54_TX_IDLE;
    buffer->count = 0u;
    buffer->overflow = 0u;
    if (!complete)
        clear_request(port);
    return complete ? 1 : (commit ? -1 : 0);
}

int dsp54_tx_release(Dsp54TxPort port, uint16_t active_p0f, uint64_t *request_cycle)
{
    if (port.buffer->active != DSP54_TX_COMMITTED || active_p0f != TX_RELEASE_COMPARE)
        return 0;
    int valid = port.control->request_valid != 0u;
    if (request_cycle)
        *request_cycle = valid ? port.buffer->request_cycle : 0u;
    port.buffer->active = DSP54_TX_IDLE;
    clear_request(port);
    return valid ? 1 : -1;
}
