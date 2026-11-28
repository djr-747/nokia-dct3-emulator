// GSM RR Immediate Assignment / AGCH helpers (TS 04.08, 05.02, 05.03).

#include "gsm/l1/gsm_agch.h"

#include <string.h>

const uint8_t gsm_agch_ccch_block_starts[GSM_AGCH_CCCH_BLOCKS] = {
    6u, 12u, 16u, 22u, 26u, 32u, 36u, 42u, 46u,
};

int gsm_agch_assignment_is_canonical(const GsmAgchAssignment *assignment)
{
    return assignment && assignment->tn == GSM_AGCH_FIXED_TN &&
           assignment->subslot == GSM_AGCH_FIXED_SUBSLOT &&
           assignment->tsc == GSM_AGCH_FIXED_TSC &&
           assignment->arfcn == GSM_AGCH_FIXED_ARFCN;
}

uint16_t gsm_agch_request_reference(uint32_t fn)
{
    uint32_t reduced = fn % 42432u; /* 32 * 26 * 51 */
    uint32_t t1p = (reduced / 1326u) & 0x1fu;
    uint32_t t3 = reduced % 51u;
    uint32_t t2 = reduced % 26u;

    return (uint16_t)((((t1p << 3) | (t3 >> 3)) << 8) |
                      (((t3 & 7u) << 5) | t2));
}

/* Shared 23-byte IA encoder: the caller owns admission, this owns bits. */
static int gsm_agch_encode_immediate_assignment(uint8_t ra, uint32_t fn,
                                                const GsmAgchAssignment *assignment,
                                                uint8_t out[GSM_AGCH_L2_BYTES])
{
    uint16_t request_ref;

    memset(out, 0x2b, GSM_AGCH_L2_BYTES);
    out[0] = 0x2d; /* RR Immediate Assignment message type */
    out[1] = 0x06; /* L2 length */
    out[2] = 0x3f; /* page mode / dedicated-mode indication */
    out[3] = 0x00; /* spare / packet-channel placeholder */
    out[4] = (uint8_t)((0x08u << 3) | assignment->tn);
    out[5] = (uint8_t)((assignment->tsc << 5) |
                       ((assignment->arfcn >> 8) & 0x1fu));
    out[6] = (uint8_t)assignment->arfcn;
    out[7] = ra;

    request_ref = gsm_agch_request_reference(fn);
    out[8] = (uint8_t)(request_ref >> 8);
    out[9] = (uint8_t)request_ref;
    out[10] = 0x00; /* timing advance */
    out[11] = 0x00; /* timing advance extension / spare */
    return GSM_AGCH_OK;
}

int gsm_agch_build_immediate_assignment(uint8_t ra, uint32_t fn,
                                        const GsmAgchAssignment *assignment,
                                        uint8_t out[GSM_AGCH_L2_BYTES])
{
    if (!assignment || !out)
        return GSM_AGCH_BAD_ARGUMENT;
    if (assignment->tn > 7u || assignment->subslot > 7u ||
        assignment->tsc > 7u || assignment->arfcn == 0u ||
        assignment->arfcn > 1023u ||
        !gsm_agch_assignment_is_canonical(assignment))
        return GSM_AGCH_BAD_ASSIGNMENT;
    return gsm_agch_encode_immediate_assignment(ra, fn, assignment, out);
}

int gsm_agch_build_immediate_assignment_on_cell(uint8_t ra, uint32_t fn,
        const GsmAgchAssignment *assignment, uint16_t cell_arfcn,
        uint8_t out[GSM_AGCH_L2_BYTES])
{
    if (!assignment || !out)
        return GSM_AGCH_BAD_ARGUMENT;
    /* Frozen slot shape, carrier-following channel: the grant must name
     * the installed lab cell the handset hears (single-band labs camp on
     * their profile carrier, not ARFCN 1). The caller passes the blessed
     * install values; admission of the carrier itself stays with the
     * install gate. */
    if (assignment->tn != GSM_AGCH_FIXED_TN ||
        assignment->subslot != GSM_AGCH_FIXED_SUBSLOT ||
        assignment->tsc != GSM_AGCH_FIXED_TSC ||
        assignment->arfcn == 0u || assignment->arfcn > 1023u ||
        cell_arfcn == 0u || cell_arfcn > 1023u ||
        assignment->arfcn != cell_arfcn)
        return GSM_AGCH_BAD_ASSIGNMENT;
    return gsm_agch_encode_immediate_assignment(ra, fn, assignment, out);
}

int gsm_agch_next_ccch_block(uint32_t after_fn, uint32_t *block_fn,
                             unsigned *block_index)
{
    uint32_t mf_base;
    unsigned t3;

    if (!block_fn)
        return GSM_AGCH_BAD_ARGUMENT;

    mf_base = after_fn - (after_fn % 51u);
    t3 = (unsigned)(after_fn % 51u);
    for (unsigned i = 0; i < GSM_AGCH_CCCH_BLOCKS; i++) {
        if (gsm_agch_ccch_block_starts[i] > t3) {
            *block_fn = mf_base + gsm_agch_ccch_block_starts[i];
            if (block_index)
                *block_index = i;
            return GSM_AGCH_OK;
        }
    }

    /* Carry only the 51-frame calendar into the next absolute epoch. */
    mf_base += 51u;
    *block_fn = mf_base + gsm_agch_ccch_block_starts[0];
    if (block_index)
        *block_index = 0u;
    return GSM_AGCH_OK;
}
