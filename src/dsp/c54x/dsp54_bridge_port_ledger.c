/* Bounded observations. These labels never feed device decisions. */
#include "dsp54_bridge_port_ledger.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_ports_trace.h"
#include "dct3_dsp54.h"

void dsp54_ledger_record(const Dsp54PortSample *sample, uint16_t pa, char dir,
                         uint16_t val, bool writer_pc_available, uint16_t writer_pc,
                         bool include_pc)
{
    Dsp54RfEdgePcStatus pc_status;
    uint16_t sampled_pc = 0u;
    char pc_value[48];
    const char *pc_source;

    pc_status = dsp54_rf_edge_private_pc_status(sample->core != NULL, &sampled_pc);
    if (writer_pc_available) {
        snprintf(pc_value, sizeof pc_value, "%04x", writer_pc);
        pc_source = "portw";
    } else if (pc_status == DSP54_RF_EDGE_PC_AVAILABLE) {
        snprintf(pc_value, sizeof pc_value, "%04x", sampled_pc);
        pc_source = "private";
    } else if (pc_status == DSP54_RF_EDGE_PC_CORE_UNAVAILABLE) {
        snprintf(pc_value, sizeof pc_value,
                 "unavailable(core-not-initialized)");
        pc_source = "private";
    } else {
        snprintf(pc_value, sizeof pc_value,
                 "unavailable(private-observation-disabled)");
        pc_source = "private";
    }

    dsp54_ports_trace_portledger(dir, pa, val, sample->host_cycle,
                                 sample->now.mono_cycles, sample->now.dsp_steps,
                                 sample->counter != NULL,
                                 sample->counter ? sample->counter->fine_deadline : 0,
                                 sample->frame_tick_next, sample->rx_frame_next,
                                 sample->sch_frame_origin, pc_value, pc_source);
    if (!include_pc || (!writer_pc_available && !sample->core))
        return;

    /* Do not turn an exact public writer PC into a private status read. */
    Dsp54PortStatus status;
    bool available = pc_status == DSP54_RF_EDGE_PC_AVAILABLE && sample->core;
    if (available) {
        Dsp54Status st;
        dsp54_diag_status(sample->core, &st);
        status = (Dsp54PortStatus) {
            .sp = st.sp, .st1 = st.st1, .ifr = st.ifr, .ifr_known = st.ifr_known,
            .imr = st.imr, .pmst = st.pmst, .idle = st.idle,
            .insn = dsp54_insn_count(sample->core)
        };
    }
    dsp54_port_ledger_pc(dir, pa, val, sample->host_cycle, sample->now.dsp_steps,
                         pc_value, pc_source, available ? &status : NULL);
}

/* Recurrent control writes and radio setup belong to the same ledger.
 * For P03, only receiver window transitions reach this point. */
static unsigned port040b_static_repeat_after(uint16_t pc)
{
    switch (pc) {
    case 0x44ADu: return 6u;   /* RX enable: repeat(#6); nop */
    case 0x44BEu: return 14u;  /* RX disable: repeat(#0e); nop */
    case 0x44FFu: return 10u;
    case 0x4508u:
    case 0x450Du:
    case 0x4512u:
    case 0x4517u:
    case 0x451Cu:
    case 0x4528u:
    case 0x452Du:
    case 0x4532u: return 14u;
    case 0x4521u:
    case 0x453Du: return 12u;
    case 0x4544u: return 11u;
    case 0x096Eu: return 8u;
    case 0x0A8Eu:
    case 0x0A9Eu: return 13u;
    case 0x3715u: return 3u;
    case 0x4486u: return 13u;
    case 0x448Eu: return 14u;
    case 0x4494u: return 11u;
    case 0x44CEu: return 12u;
    case 0x44D6u: return 9u;
    case 0x75E2u: return 14u;
    case 0x75E8u: return 13u;
    case 0x75EFu: return 4u;
    case 0xA242u: return 5u;
    default: return 0u;        /* p02 @44FA has no following RPT */
    }
}

/* The admission observer can be scoped to a late host-cycle frontier so
 * startup P03 churn does not consume the bounded output.  This is trace
 * filtering only; the value is never consulted by timer or FIFO behavior. */
bool dsp54_setup_control_port(uint16_t pa)
{
    switch (pa) {
    case 0x04u:
    case 0x05u:
    case 0x07u:
    case 0x08u:
    case 0x09u:
    case 0x0Au:
    case 0x0Bu:
    case 0x0Du:
    case 0x0Eu:
        return 1;
    default:
        return 0;
    }
}

static const char *port040b_trace_kind(uint16_t pc, uint16_t pa)
{
    if ((pc == 0x44ADu || pc == 0x44BEu) && pa == 0x03u)
        return "rx-window";
    if (pc >= 0x44FAu && pc <= 0x4544u)
        return "bootstrap";
    switch (pa) {
    case 0x04u:
    case 0x05u:
    case 0x07u:
    case 0x08u:
    case 0x09u:
    case 0x0Au:
    case 0x0Bu:
        return "recurrent";
    default:
        return NULL;
    }
}

void dsp54_setup_record(const Dsp54PortSample *sample, uint16_t pa, uint16_t val,
                        const Dsp54PortTrace *trace, unsigned *count)
{
    Dsp54Status st;
    CobbaRfContractState rf;
    uint16_t pc;
    uint16_t mode, desc, idx, limit, state;
    uint16_t local_fn, local_slot, local_phase;
    const char *kind;

    const Dsp54 *core = sample->core;
    const Dsp54MachineStamp now = sample->now;
    if (!core || (trace->setup_pa >= 0 && pa != (uint16_t)trace->setup_pa))
        return;
    pc = dsp54_diag_pc();
    kind = port040b_trace_kind(pc, pa);
    if (!kind)
        return;
    desc = dsp54_diag_data_peek(core, 0x194Cu);
    if (trace->post0050 && desc != 0x0050u)
        return;
    if (*count >= 768u)
        return;

    memset(&st, 0, sizeof(st));
    dsp54_diag_status(core, &st);
    dsp54_diag_rf_contract_state(&rf);
    mode = dsp54_diag_data_peek(core, 0x00ACu);
    idx = dsp54_diag_data_peek(core, 0x19FEu);
    limit = dsp54_diag_data_peek(core, 0x19FFu);
    state = dsp54_diag_data_peek(core, 0x195Bu);
    local_fn = dsp54_diag_data_peek(core, 0x0913u);
    local_slot = dsp54_diag_data_peek(core, 0x0915u);
    local_phase = dsp54_diag_data_peek(core, 0x193Du);

    dsp54_ports_trace_port040b(++(*count), kind,
                               now.mono_cycles, sample->host_cycle, now.dsp_steps,
                               pc, pa, val,
                               port040b_static_repeat_after(pc),
                               sample->rxstream_on, mode, desc, idx, limit, state,
                               local_fn, local_slot, local_phase,
                               sample->counter->counter.top,
                               sample->counter->compare,
                               sample->compare_generation,
                               sample->counter->fine_deadline,
                               ctsi_fine_sample(now), ctsi_port10_return_value(now),
                               &rf, st.ifr, st.ifr_known, st.imr);
}
