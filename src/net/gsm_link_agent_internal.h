/* Component-private network agent seams. */
#ifndef GSM_LINK_AGENT_INTERNAL_H
#define GSM_LINK_AGENT_INTERNAL_H
#include "net/gsm_link_agent.h"
int gsm_link_agent_i_stage_record(GsmLinkAgent *, const GsmLinkWireMsg *);
void gsm_link_agent_i_flush_out(GsmLinkAgent *);
#endif
