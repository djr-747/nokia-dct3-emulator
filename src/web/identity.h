#ifndef DCT3_WEB_IDENTITY_H
#define DCT3_WEB_IDENTITY_H

#include "machine/machine.h"

int web_identity_prepare(Dct3Machine *machine, DCT3Core *core,
                         const ModelProfile *model, size_t image_size, int opt_out);

#endif
