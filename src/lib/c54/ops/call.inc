issue_CALL:
issue_CC:
issue_FCALL:
issue_CALA:
issue_FCALA: {
    bool delayed = (word & 0x200u) != 0;
    bool far = op == D_FCALL || op == D_FCALA;
    bool from_acc = op == D_CALA || op == D_FCALA;
    if (op == D_CC && !c54_condition(cpu, (uint8_t)word, &current)) {
        cost = 3;
        break;
    }
    uint32_t address = from_acc ? (uint32_t)cpu->acc[d]
                                : ((uint32_t)(word & 0x7fu) << 16) | literal;
    uint8_t page = far ? (address >> 16) & 0x7fu : cpu->xpc;
    cpu->rtn = (uint16_t)(next + (delayed ? 2 : 0));
    c54_push(cpu, cpu->rtn);
    if (far)
        c54_push(cpu, cpu->xpc);
    next = c54_branch(cpu, next, (uint16_t)address, page, delayed);
    cost = (from_acc ? 6 : op == D_CC ? 5 : 4) - (delayed ? 2 : 0);
    break;
}
issue_RC: /* RET is RC with the unconditional field. */
issue_RETE:
issue_RETF:
issue_FRET:
issue_FRETE: {
    bool delayed = (word & 0x200u) != 0;
    bool far = op == D_FRET || op == D_FRETE;
    if (op == D_RC && !c54_condition(cpu, (uint8_t)word, &current)) {
        cost = 3;
        break;
    }
    uint8_t page = far ? c54_pop(cpu) & 0x7fu : cpu->xpc;
    uint16_t address;
    if (op == D_RETF) {
        address = cpu->rtn;
        ++cpu->sp;
    } else {
        address = c54_pop(cpu);
    }
    if (op == D_RETE || op == D_RETF || op == D_FRETE)
        cpu->st1 &= ~C54_INTM;
    next = c54_branch(cpu, next, address, page, delayed);
    cost = (far ? 6 : op == D_RETF ? 3 : 5) - (delayed ? 2 : 0);
    break;
}
