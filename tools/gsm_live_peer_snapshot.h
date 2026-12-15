#ifndef DCT3_GSM_LIVE_PEER_SNAPSHOT_H
#define DCT3_GSM_LIVE_PEER_SNAPSHOT_H

#include "cosim_console.h"
#include "gsm_live_peer_gui_queue.h"
#include "gsm_live_peer_script.h"
#include "harness/provenance/provenance.h"
#include "harness/snapshot.h"
#include "harness/provenance/registration_run.h"

typedef struct GsmLivePeerSnapshotTarget {
    GsmLivePeer *peer;
    GsmLivePeerScript *script;
    GsmLivePeerGuiQueue *worker_actions;
    CosimConsole *console;
    RegistrationCompletion *registration;
} GsmLivePeerSnapshotTarget;

/* The stopped domain owns a fully bound offline peer. Transport-backed
 * peers have their own thread and require a transport checkpoint. */
int gsm_live_peer_snapshot_local(const GsmLivePeer *peer);

int gsm_live_peer_snapshot_write(const char *path, DCT3Core *core,
                                  Dct3Machine *machine, long steps,
                                  const ProvenanceTimeline *timeline,
                                  const GsmLivePeerSnapshotTarget *target);
long gsm_live_peer_snapshot_load(const char *path, DCT3Core *core,
                                 Dct3Machine *machine,
                                 ProvenanceTimeline *timeline,
                                 const GsmLivePeerSnapshotTarget *target,
                                 int *peer_restored);

#endif
