#ifndef GSM_LINK_STATUS_H
#define GSM_LINK_STATUS_H

/* Value-only transport phase and the worker's atomic readout. Consumers
 * need no sockets, TLS headers, agent internals or endpoint queue access. */
#ifdef __cplusplus
extern "C" {
#endif

typedef enum GsmLinkAgentPhase {
    GSM_LINK_AGENT_DOWN = 0,
    GSM_LINK_AGENT_HANDSHAKE,
    GSM_LINK_AGENT_AUTH,
    GSM_LINK_AGENT_REGISTER,
    GSM_LINK_AGENT_READY
} GsmLinkAgentPhase;

#define GSM_LINK_EXTENSION_CAPACITY 33u

struct GsmLinkWorker;
GsmLinkAgentPhase gsm_link_worker_phase(const struct GsmLinkWorker *worker);
/* Last authenticated relay assignment, retained while reconnecting. Returns
 * zero if a publication overlaps the bounded read; out is then unchanged.
 * A null worker returns an empty string. Never reads live agent state. */
int gsm_link_worker_extension(const struct GsmLinkWorker *worker,
                              char out[GSM_LINK_EXTENSION_CAPACITY]);

#ifdef __cplusplus
}
#endif
#endif
