// Nokia 5510 keymap decls (defined in keymap.c; consumed by profile.c).
#ifndef MODELS_5510_KEYMAP_H
#define MODELS_5510_KEYMAP_H

#include "models/model.h"  // KeyLine

extern const KeyLine keylines_5510[];
extern const int keylines_5510_n;
// Line count (a #define: the profile's static initializer cannot sizeof an
// extern array; keymap.c _Static_asserts this stays in sync with the table).
#define KEYLINES_5510_N 54

#endif /* MODELS_5510_KEYMAP_H */
