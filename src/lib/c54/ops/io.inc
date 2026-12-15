issue_PORTR:
issue_PORTW: {
    const C54Bus *bus = cpu->bus;
    uint64_t ready = op == D_PORTR ? bus->io_read_at : bus->io_write_at;
    if (cpu->cycles < ready) {
        /* Hold before address modification or any operand access. Once
         * waiting, an IRQ must see the PC following this instruction. */
        cpu->cycles = ready < cpu->limit ? ready : cpu->limit;
        cpu->io_wait = 1;
        continue;
    }
    cpu->io_wait = 0;
    if (op == D_PORTR) {
        uint16_t addr = c54_address(cpu, word, extra, 1);
        uint16_t value = bus->read_io ? bus->read_io(bus->context, cpu, literal)
                                      : bus->open_io;
        dwrite(cpu, addr, value);
    } else {
        uint16_t value = smem(cpu, word, extra);
        cost = words;
        if (bus->write_io)
            bus->write_io(bus->context, cpu, literal, value);
    }
    break;
}
