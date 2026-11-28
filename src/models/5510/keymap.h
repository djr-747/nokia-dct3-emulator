// Nokia 5510 keymap decls (defined in keymap.c; consumed by profile.c).
#ifndef MODELS_5510_KEYMAP_H
#define MODELS_5510_KEYMAP_H

#include "models/model.h"  // KeyLine

extern const KeyLine keylines_5510[];
extern const int keylines_5510_n;
// Line count (a #define: the profile's static initializer cannot sizeof an
// extern array; keymap.c _Static_asserts this stays in sync with the table).
#define KEYLINES_5510_N 55

// Bottom-left */# seat raw selector (HW truth 2026-10-02): the narrow key
// between Chr and SPACE sends raw 37 (*) unshifted, raw 36 (+) while shift
// is held. Pure sender-side policy over the table below (no extui state);
// both shells call this instead of reading KK_STAR's row directly. Proven
// firmware OUTCOME on v3.50+v3.53 (nav, editor+dialer): the chord renders
// '#' (shift+(43,36)), NOT '+' — '+' comes only from bare (43,36); see the
// shifted-map note in keymap.c. nonzero shift_held = shift.
int keymap_5510_star_raw(int shift_held);

#endif /* MODELS_5510_KEYMAP_H */
