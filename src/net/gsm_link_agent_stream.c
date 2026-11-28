/* Reliable transport lifecycle and staging; network-owned, never serialized. */
#include "net/gsm_link_agent_internal.h"
#include <string.h>

void gsm_link_agent_set_registration(GsmLinkAgent *agent, int ready,
                                     uint64_t machine_epoch)
{
    if (!agent)
        return;
    /* A coherent mailbox may coalesce not-ready -> ready around reboot.
     * The epoch itself must invalidate authentication/REGISTER, even then. */
    if (machine_epoch != agent->config.machine_epoch &&
        (agent->have_session || agent->phase != GSM_LINK_AGENT_DOWN)) {
        if (!agent->retiring_epoch)
            agent->retiring_epoch = agent->config.machine_epoch;
        if (agent->config.transport.close)
            agent->config.transport.close(agent->config.transport.ctx);
        gsm_link_agent_transport_changed(agent, 0);
    }
    agent->local_ready = ready ? 1 : 0;
    agent->config.machine_epoch = machine_epoch;
}

static unsigned transport_send(GsmLinkAgent *agent, unsigned stream,
                               const uint8_t *bytes, unsigned len)
{
    if (!agent->config.transport.send)
        return 0;
    return agent->config.transport.send(agent->config.transport.ctx,
                                       stream, bytes, len);
}

/* Stage one built record into out_buf.  Returns 1 staged, 0 when the
 * staging area is full (caller leaves the source queued). */
int gsm_link_agent_i_stage_record(GsmLinkAgent *agent, const GsmLinkWireMsg *msg)
{
    uint8_t tmp[GSM_LINK_WIRE_MAX_RECORD + 4u];
    unsigned n;

    n = gsm_link_wire_build(msg, tmp, sizeof tmp);
    if (!n)
        return 0;
    if (agent->out_len + n > sizeof agent->out_buf)
        return 0;
    memcpy(agent->out_buf + agent->out_len, tmp, n);
    agent->out_len += n;
    agent->counters.tx_records++;
    return 1;
}

/* Push staged bytes at the transport; retains the remainder. */
void gsm_link_agent_i_flush_out(GsmLinkAgent *agent)
{
    while (agent->out_len) {
        unsigned n = transport_send(agent, 0u, agent->out_buf,
                                    agent->out_len);
        if (!n)
            return;
        if (n > agent->out_len)
            n = agent->out_len;
        memmove(agent->out_buf, agent->out_buf + n, agent->out_len - n);
        agent->out_len -= n;
    }
}
