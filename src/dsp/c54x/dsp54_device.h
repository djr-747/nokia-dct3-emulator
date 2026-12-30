#ifndef DCT3_DSP54_DEVICE_H
#define DCT3_DSP54_DEVICE_H

#include "dct3_dsp54.h"
#include "models/dsp_image_catalog.h"

/* The loader has already verified these bytes and the selected DROM.
 * The device owns its converted image. The caller may release the inputs. */
Dsp54 *dsp54_open_image(const Dsp54ImageSpec *spec, const uint8_t *program,
                        size_t bytes, const Dsp54StagedDrom *drom);
/* Return the complete DSP debit for a quiet host grant, or zero if the
 * normal tick must run. The caller still advances the DSP by this debit. */
unsigned dsp54_quiet_clocks(const Dsp54 *dsp, uint64_t host_clocks);
void dsp54_hpi_resolve(Dsp54 *dsp);

/* Valid only during the port callback. The chip owns the wait field. */
bool dsp54_port_transfer_clock(const Dsp54 *dsp, bool write, uint64_t *clock);

/* Native save images carry no host pointers and require the same loaded ROMs. */
size_t dsp54_device_state_size(void);
int dsp54_device_save(const Dsp54 *d, void *out, size_t length);
/* The prepared image is one owned allocation. Free it after install or
 * cancellation. Install on the same quiescent device used to prepare it. */
typedef struct Dsp54DeviceRestore Dsp54DeviceRestore;
Dsp54DeviceRestore *dsp54_device_prepare_restore(const Dsp54 *d, const void *input,
                                               size_t length);
void dsp54_device_install_restore(Dsp54 *d, const Dsp54DeviceRestore *restore);
int dsp54_device_restore(Dsp54 *d, const void *input, size_t length);

#endif
