#ifndef DCT3_HARNESS_DSP_IMAGE_REQUEST_H
#define DCT3_HARNESS_DSP_IMAGE_REQUEST_H

#include "machine/machine.h"

/* Application-edge adapter: read DSP image settings and exact file digests
 * before machine composition. It never mutates the environment. */
void dsp54_image_request_from_env(const ModelProfile *profile,
                                  Dsp54ImageRequest *request);
/* HLE v2 may use a catalog profile only if both default files are absent
 * and the caller has selected no custom image, protocol or geometry. */
int dsp54_image_request_profile_only(const Dsp54ImageRequest *request);
int dsp54_image_hash_file(const char *path, char hex_digest[41]);

#endif
