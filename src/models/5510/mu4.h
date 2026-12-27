#ifndef DCT3_MODELS_5510_MU4_H
#define DCT3_MODELS_5510_MU4_H

#include "hw/mu4/profile.h"

/* NPM-5 board wiring and the two independently optional image identities.
 * The controller dump covers main flash. The DSP image uses BE16 words. */
extern const Mu4Profile mu4_npm5;
#define MU4_U301_SHA1 "48d881c0a99b80c1bf3d27fbc1e973f5c87dbfba"
#define MU4_MASKROM_SHA1 "5dfa294571d7c769319fd2095439b53f7b3d219f"

#endif
