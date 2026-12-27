#include "fixture.h"

enum { C = MSP430_C, Z = MSP430_Z, N = MSP430_N, GIE = MSP430_GIE, V = MSP430_V };

static void decoding(void)
{
    bool seen[MSP430_OP_COUNT] = {false};
    for (unsigned i = 0; i <= UINT16_MAX; ++i) {
        Msp430Instruction ins;
        if (msp430_decode((uint16_t)i, &ins)) {
            assert((unsigned)ins.op < MSP430_OP_COUNT);
            assert(ins.cycles >= 1 && ins.cycles <= 6 && ins.words >= 1 && ins.words <= 3);
            seen[ins.op] = true;
        } else {
            assert(i < 0x2000);
        }
    }
    for (unsigned i = 0; i < MSP430_OP_COUNT; ++i)
        assert(seen[i]);
    /* SLAU049F tables 3-15 and 3-16. Include PC refill and indexed SP. */
    static const unsigned timing[][3] = {
        {0x4405, 1, 1}, {0x4400, 2, 1}, {0x4420, 2, 1}, {0x4430, 3, 1},
        {0x4030, 3, 2}, {0x4410, 3, 2}, {0x4495, 6, 3}, {0x40b1, 5, 3},
        {0x4392, 4, 2}, {0x12a4, 4, 1}, {0x12b4, 5, 1}, {0x12b0, 5, 2},
        {0x1204, 3, 1}, {0x1224, 4, 1}, {0x1234, 5, 1}, {0x1230, 4, 2},
        {0x1214, 5, 2}, {0x1014, 4, 2}, {0x1034, 3, 1}, {0x1300, 5, 1},
    };
    for (unsigned i = 0; i < sizeof timing / sizeof *timing; ++i) {
        Msp430Instruction ins;
        assert(msp430_decode(timing[i][0], &ins));
        assert(ins.cycles == timing[i][1] && ins.words == timing[i][2]);
    }
}

static void addressing(TestMachine *m)
{
    uint16_t *r = m->cpu.r;
    put(m, DATA, 0x1278);
    put(m, CODE + 0x100, 0x1278);
    prepare(m, 0x4405, 0); /* MOV R4,R5 */
    r[4] = 0x1278;
    step(m, 1);
    assert(r[5] == 0x1278);
    prepare(m, 0x4415, 0); /* MOV -2(R4),R5 */
    r[4] = DATA + 2;
    put(m, CODE + 2, 0xfffe);
    step(m, 3);
    assert(r[5] == 0x1278 && r[4] == DATA + 2);
    prepare(m, 0x4090, 0); /* two PC-relative fields, with address wrap */
    put(m, CODE + 2, 0xfe);
    put(m, CODE + 4, 0x4200);
    step(m, 6);
    assert(word(m, 0x204) == 0x1278 && r[0] == CODE + 6);
    prepare(m, 0x4215, 0);
    put(m, CODE + 2, DATA + 1);
    step(m, 3);
    assert(r[5] == 0x1278); /* aligned word transaction */
    prepare(m, 0x4425, 0);
    r[4] = DATA;
    step(m, 2);
    assert(r[5] == 0x1278 && r[4] == DATA);
    prepare(m, 0x4435, 0);
    step(m, 2);
    assert(r[5] == 0x1278 && r[4] == DATA + 2);
    prepare(m, 0x4035, 0);
    put(m, CODE + 2, 0x2345);
    step(m, 2);
    assert(r[5] == 0x2345 && r[0] == CODE + 4);
    prepare(m, 0x44f4, 0); /* MOV.B @R4+,0(R4) resolves destination after increment */
    r[4] = DATA;
    put(m, CODE + 2, 0);
    step(m, 5);
    assert(word(m, DATA) == 0x7878 && r[4] == DATA + 1);
    static const unsigned cg[][2] = {
        {0x4305, 0}, {0x4315, 1}, {0x4325, 2}, {0x4335, 0xffff}, {0x4225, 4}, {0x4235, 8}
    };
    for (unsigned j = 0; j < 6; ++j) {
        prepare(m, cg[j][0], 0);
        step(m, 1);
        assert(r[5] == cg[j][1] && r[0] == CODE + 2 && !r[3]);
    }
    r[0] = 0xfffe;
    put(m, 0xfffe, 0x4035);
    put(m, 0, 0x4321);
    step(m, 2);
    assert(r[0] == 2 && r[5] == 0x4321);
    put(m, 0xfffe, CODE);
}

static void operations(TestMachine *m)
{
    /* Instruction, R4, R5, initial flags, expected R5, expected flags. */
    static const unsigned cases[][6] = {
        {0x5405, 1, 0x7fff, C, 0x8000, V | N},
        {0x6445, 0, 0xfeff, C, 0, C | Z},
        {0x7405, 1, 0, 0, 0xfffe, N},
        {0x8405, 1, 0x8000, 0, 0x7fff, C | V},
        {0x9405, 3, 3, V | N, 3, C | Z},
        {0xa405, 0x7999, 1, 0, 0x8000, N},
        {0xb405, 0x40, 0x80, C | V, 0x80, Z},
        {0xc405, 0xf0, 0xff, C | Z, 0xf, C | Z},
        {0xd405, 0xf0, 0xf, N, 0xff, N},
        {0xe405, 0xffff, 0x8000, 0, 0x7fff, V | C},
        {0xf405, 0x8000, 0xff00, V, 0x8000, N | C},
        {0x1045, 0, 0xab02, C | V, 0x81, N},
        {0x1085, 0, 0x12ab, C | N, 0xab12, C | N},
        {0x1105, 0, 0x8001, V, 0xc000, C | N},
        {0x1185, 0, 0x1280, V, 0xff80, C | N},
    };
    uint16_t *r = m->cpu.r;
    for (unsigned k = 0; k < sizeof cases / sizeof *cases; ++k) {
        const unsigned *v = cases[k];
        prepare(m, v[0], v[3] | GIE);
        r[4] = v[1];
        r[5] = v[2];
        step(m, 1);
        assert(r[4] == v[1] && r[5] == v[4] && r[2] == (GIE | v[5]));
    }
    prepare(m, 0xa4f2, 0); /* DADD.B @R4+,&0210 */
    r[4] = 0x200;
    put(m, CODE + 2, DATA);
    put(m, 0x200, 0x9901);
    put(m, DATA, 0xde99);
    step(m, 5);
    assert(r[4] == 0x201 && word(m, DATA) == 0xde00 && r[2] == (C | Z));
    put(m, CODE + 4, 0xa305); /* DADC R5 */
    r[5] = 0x7999;
    step(m, 1);
    assert(r[5] == 0x8000 && r[2] == N);
    prepare(m, 0x1134, V); /* RRA @R4+, update the original address */
    r[4] = DATA;
    put(m, DATA, 0x8001);
    step(m, 3);
    assert(r[4] == DATA + 2 && word(m, DATA) == 0xc000 && r[2] == (N | C));
}

static void jumps(TestMachine *m)
{
    for (unsigned f = 0; f < 16; ++f) {
        bool c = f & 1, z = f & 2, n = f & 4, v = f & 8;
        bool take[] = {!z, z, !c, c, n, n == v, n != v, true};
        const unsigned sr = (f & 7) | (v ? V : 0) | GIE;
        for (unsigned j = 0; j < 8; ++j) {
            for (unsigned neg = 0; neg < 2; ++neg) {
                prepare(m, 0x2000 + (j << 10) + (neg ? 512 : 511), sr);
                step(m, 2);
                assert(m->cpu.r[0] == CODE + 2 + (take[j] ? (neg ? -1024 : 1022) : 0));
                assert(m->cpu.r[2] == sr);
            }
        }
    }
}

static void stack(TestMachine *m)
{
    uint16_t *r = m->cpu.r;
    prepare(m, 0x1244, 0); /* PUSH.B R4 */
    put(m, 0x3fe, 0x8a01);
    r[4] = 0x1342;
    step(m, 3);
    assert(word(m, 0x3fe) == 0x8a42 && r[1] == 0x3fe);
    put(m, CODE + 2, 0x4175); /* POP.B R5 */
    step(m, 2);
    assert(r[5] == 0x42 && r[1] == 0x400);
    prepare(m, 0x12b0, 0); /* CALL #address */
    put(m, CODE + 2, CODE + 32);
    step(m, 5);
    assert(r[1] == 0x3fe && word(m, 0x3fe) == CODE + 4 && r[0] == CODE + 32);
    put(m, CODE + 32, 0x4130); /* RET */
    step(m, 3);
    assert(r[0] == CODE + 4 && r[1] == 0x400);
    prepare(m, 0x4303, MSP430_CPUOFF);
    const uint64_t before = m->cpu.cycles;
    assert(msp430_step(&m->cpu, &m->bus) == MSP430_SLEEP);
    assert(msp430_interrupt(&m->cpu, &m->bus, 0xffea) == MSP430_MASKED);
    assert(m->cpu.cycles == before);
    r[2] |= GIE | V | C;
    put(m, 0xffea, CODE + 64);
    put(m, CODE + 64, 0x1300);
    put(m, MSP430_NMI_VECTOR, CODE + 64);
    assert(msp430_interrupt(&m->cpu, &m->bus, 0xffea) == MSP430_OK);
    assert(r[1] == 0x3fc && !r[2] && r[0] == CODE + 64);
    assert(m->cpu.cycles == before + 6 && word(m, 0x3fe) == CODE);
    assert(word(m, 0x3fc) == (GIE | V | MSP430_CPUOFF | C));
    assert(msp430_interrupt(&m->cpu, &m->bus, MSP430_NMI_VECTOR) == MSP430_OK);
    step(m, 5);
    put(m, 0x3fc, word(m, 0x3fc) & ~MSP430_CPUOFF);
    step(m, 5);
    assert(r[1] == 0x400 && r[2] == (GIE | V | C) && r[0] == CODE);
}

static void bus_faults(TestMachine *m)
{
    memset(m->transfers, 0, sizeof m->transfers);
    prepare(m, 0x40b2, 0); /* MOV #1234,&DATA without reading DATA */
    put(m, CODE + 2, 0x1234);
    put(m, CODE + 4, DATA);
    step(m, 5);
    assert(!m->transfers[MSP430_READ16] && m->transfers[MSP430_WRITE16] == 1);
    prepare(m, 0x93c2, 0); /* CMP.B #0,&DATA */
    put(m, CODE + 2, DATA);
    step(m, 4);
    assert(m->transfers[MSP430_READ8] == 1 && !m->transfers[MSP430_WRITE8]);
    prepare(m, 0x44b2, C);
    put(m, CODE + 2, DATA);
    m->cpu.r[4] = 0x280;
    m->deny = true;
    m->denied = DATA;
    const uint64_t before = m->cpu.cycles;
    assert(msp430_step(&m->cpu, &m->bus) == MSP430_BUS_FAULT);
    assert(m->cpu.r[0] == CODE && m->cpu.r[4] == 0x280 && m->cpu.cycles == before);
    assert(m->cpu.access == MSP430_WRITE16 && m->cpu.address == DATA);
    m->deny = false;
    assert(msp430_step(&m->cpu, &m->bus) == MSP430_BUS_FAULT);
    assert(msp430_reset(&m->cpu, &m->bus) == MSP430_OK);
    prepare(m, 0x1800, 0); /* reserved in the classic core */
    assert(msp430_step(&m->cpu, &m->bus) == MSP430_ILLEGAL);
    assert(m->cpu.opcode == 0x1800 && m->cpu.address == CODE && m->cpu.cycles == 4);
    m->deny = true;
    m->denied = MSP430_RESET_VECTOR;
    assert(msp430_reset(&m->cpu, &m->bus) == MSP430_BUS_FAULT);
    assert(m->cpu.address == MSP430_RESET_VECTOR && !m->cpu.cycles);
}

/* Reuse both address and cache slots across the entire opcode space.
 * Mix register, RAM, ROM and callback operands, including an odd data
 * address. The second pass at each word exercises a warm decoder. */
static void mapped_execution(void)
{
    TestMachine plain, direct;
    Msp430Cache cache = {0};
    init(&plain);
    init(&direct);
    direct.bus.cache = &cache;
    direct.bus.ram = direct.bytes + 0x200;
    direct.bus.ram_base = 0x200;
    direct.bus.ram_size = 0x200;
    direct.bus.rom = direct.bytes + CODE;
    direct.bus.rom_base = CODE;
    direct.bus.rom_size = 0x4000;
    for (unsigned opcode = 0; opcode <= UINT16_MAX; ++opcode) {
        for (unsigned pass = 0; pass < 2; ++pass) {
            Msp430 cpu = {.r = {CODE, 0x400, pass ? C | N : Z | V}};
            for (unsigned r = 4; r < 16; ++r)
                cpu.r[r] = DATA + r * 2 + pass;
            direct.cpu = plain.cpu = cpu;
            for (unsigned i = 0; i < 2; ++i) {
                TestMachine *m = i ? &direct : &plain;
                put(m, CODE, opcode);
                put(m, CODE + 2, pass ? 2 : DATA);
                put(m, CODE + 4, pass ? DATA : 6);
            }
            Msp430Result result = msp430_step(&plain.cpu, &plain.bus);
            assert(msp430_step(&direct.cpu, &direct.bus) == result);
            assert(!memcmp(plain.cpu.r, direct.cpu.r, sizeof plain.cpu.r));
            assert(plain.cpu.cycles == direct.cpu.cycles && plain.cpu.opcode == direct.cpu.opcode);
            assert(!memcmp(plain.bytes + 0x200, direct.bytes + 0x200, 0x200));
        }
    }
    /* A fetched word of zero must never match an unpopulated slot. */
    cache = (Msp430Cache){0};
    direct.cpu = (Msp430){.r = {DATA}};
    put(&direct, DATA, 0);
    assert(msp430_step(&direct.cpu, &direct.bus) == MSP430_ILLEGAL);
    direct.cpu.fault = MSP430_OK;
    put(&direct, DATA, 0x4304);
    assert(msp430_step(&direct.cpu, &direct.bus) == MSP430_OK);
    direct.cpu.r[0] = DATA;
    put(&direct, DATA, 0x4314);
    assert(msp430_step(&direct.cpu, &direct.bus) == MSP430_OK && direct.cpu.r[4] == 1);
}

static void mapping_edges(void)
{
    /* A final unpaired byte is usable as a byte only. A word outside
     * the mapping must fault without partially updating memory. */
    uint8_t op[] = {0x82, 0x44, DATA & 255, DATA >> 8}; /* MOV R4,&DATA */
    uint8_t ram[] = {0x55};
    Msp430Bus bus = {
        .rom = op, .rom_base = CODE, .rom_size = sizeof op - 1,
        .ram = ram, .ram_base = DATA, .ram_size = sizeof ram
    };
    Msp430 cpu = {.r = {CODE, [4] = 0x9876}};
    assert(msp430_step(&cpu, &bus) == MSP430_BUS_FAULT);
    assert(cpu.access == MSP430_FETCH && cpu.address == CODE + 2 && ram[0] == 0x55);
    bus.rom_size = sizeof op;
    cpu.fault = MSP430_OK;
    assert(msp430_step(&cpu, &bus) == MSP430_BUS_FAULT);
    assert(cpu.access == MSP430_WRITE16 && cpu.address == DATA && ram[0] == 0x55);
    op[0] |= 0x40; /* MOV.B R4,&DATA */
    cpu.fault = MSP430_OK;
    assert(msp430_step(&cpu, &bus) == MSP430_OK && ram[0] == 0x76);
}

int main(void)
{
    TestMachine m;
    init(&m);
    decoding();
    mapped_execution();
    mapping_edges();
    addressing(&m);
    operations(&m);
    jumps(&m);
    stack(&m);
    bus_faults(&m);
    puts("MSP430 fetch, decode, timing, addressing, control flow and faults passed");
}
