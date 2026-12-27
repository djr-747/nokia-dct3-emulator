// identity_provision — in-emulator EEPROM re-provisioning ("reset") service.
//
// The built-in service uses the emulated MBUS UART and the handset's
// existing firmware handlers. The firmware selects and updates its
// own storage. The handset must be running its accessory service.
//
// Ordinary runs preserve UI settings. A readback is a service response.
// It can differ from the array on a board with a locked factory register.
// A timeout can leave earlier requests committed. Check the saved state
// before repeating a session.
#ifndef DCT3_IDENTITY_PROVISION_H
#define DCT3_IDENTITY_PROVISION_H

#include <stdint.h>

struct Mad2;

enum {
    IDPROV_IDLE    = 0,
    IDPROV_RUNNING = 1,
    IDPROV_DONE    = 2,
    IDPROV_FAILED  = 3,
};

// Read the identity back WITHOUT writing: runs the session prologue, then service command
// 0x66. Use it to ask an image "do you still carry a provisioned identity?" — e.g. after
// merging the EEPROM back into a .fls. Same status/state reporting as a write run.
int identity_provision_verify(struct Mad2* m);

// Shared implementation; verify_only != 0 skips every write.
int identity_provision_run(struct Mad2* m, int verify_only);

// Begin a re-provisioning run. Returns 1 if started, 0 if the model carries no pinned
// identity or a run is already in flight (see identity_provision_status for why).
int identity_provision_start(struct Mad2* m);

// Opt in to one UI settings reset after a successful write and readback.
// Completion reports the phone's reply separately from storage persistence.
int identity_provision_with_ui_reset(struct Mad2* m);

// Per-step pump. Called from the shared platform tick (mad2_timers_tick); a single flag
// test when idle, so it costs nothing on every boot that never asks for it.
void identity_provision_tick(struct Mad2* m);

// IDPROV_* above.
int identity_provision_state(void);

// Human-readable progress or result, including any optional UI response. Never NULL.
const char* identity_provision_status(void);

// Write responses seen this run (0..2). Check readback and storage separately.
int identity_provision_progress(void);

#endif // DCT3_IDENTITY_PROVISION_H
