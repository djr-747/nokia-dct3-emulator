#ifndef DCT3_DSP_UPLOAD_VERIFY_H
#define DCT3_DSP_UPLOAD_VERIFY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct DspUploadVerify {
    uint32_t checksum;
    unsigned buffer;
    uint8_t drained;
} DspUploadVerify;

typedef struct DspUploadAck {
    uint32_t checksum;
    uint32_t remaining;
    uint32_t instructions;
} DspUploadAck;

/* Read Loader1's published B word from its uploaded prelude. */
uint16_t dsp_loader_status_b(const uint16_t *shared, uint16_t rom_version);

/* Start the cold-stream verifier at the loader's CRC initialization. */
void dsp_crc_stream_begin(DspUploadVerify *state);

/* A store to these descriptor or ownership cells can make a block ready. */
bool dsp_crc_stream_controls_overlap(unsigned first_word, unsigned word_count);

/* At a scheduled loader acknowledgement, consume the next DSP-owned
 * buffer in the shared aperture. Update the CRC and return ownership.
 * Incomplete or unsupported descriptors leave state and RAM untouched. */
bool dsp_crc_stream_ack(DspUploadVerify *state, uint16_t *shared);

/* The mailbox handoff gives the DSP ownership of these words until ack. */
bool dsp_crc_stream_prepare(const DspUploadVerify *state, const uint16_t *shared,
                            DspUploadAck *ack);
void dsp_crc_stream_publish(DspUploadVerify *state, uint16_t *shared,
                            const DspUploadAck *ack);

/* Find the ROM6 trailer in the selected uploaded Loader1 layout. */
const uint16_t *dsp_crc_rom6_trailer(const uint16_t *shared);

/* The profile supplies two trailer words from its own memory source. The
 * loader retains the running CRC and writes the result separately. */
bool dsp_crc_stream_result(const DspUploadVerify *state, const uint16_t trailer[2],
                           uint32_t *result);

#endif
