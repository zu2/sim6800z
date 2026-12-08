#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { C = 1, V = 2, Z = 4, N = 8, I = 16, H = 32 };
enum { NOP = 0x01, INCA = 0x4c, LDAA_IMM = 0x86, ADDA_IMM = 0x8b,
       STAA_EXT = 0xb7 };
typedef enum { PHI1, PHI2_END } Phase;
typedef enum { TRACE_INSN, TRACE_EVENTS, TRACE_PHASES, TRACE_NONE } TraceMode;

typedef struct {
    uint16_t pc, ix, sp;
    uint8_t a, b, cc;             /* cc stores only bits 0–5 */
} Registers;

typedef struct {
    uint8_t value, flags;
} AluOut;

typedef struct {
    uint8_t opcode, cycle;       /* cycle == 0: empty */
    uint16_t address;
    uint8_t bytes[4], size;
    AluOut alu;
} Slot;

typedef struct {
    Slot slots[2];
    unsigned current;
    Registers r;
    uint16_t fetch_addr;
    bool fetch_next;
} Cpu;

typedef struct {
    TraceMode mode;
    char rw;
    uint16_t addr;
    uint8_t data;
    bool fetch;
    bool pc_valid;
    Registers before;
    Registers insn;
    uint16_t insn_addr;
    bool insn_pending;
} Trace;

typedef struct {
    Cpu cpu;
    Trace trace;
    uint8_t memory[65536];
    size_t rom_base;
    unsigned long cycle;
    Phase phase;
    bool stopped;
    uint8_t status;
} Machine;

static void format_ccr(char out[7], uint8_t cc)
{
    static const uint8_t bits[] = { H, I, Z, N, V, C };
    static const char letters[] = "HIZNVC";

    for (unsigned i = 0; i < 6; i++)
        out[i] = (cc & bits[i]) ? letters[i] : ' ';
    out[6] = '\0';
}

static bool changed(const Registers *a, const Registers *b)
{
    return a->pc != b->pc || a->ix != b->ix || a->sp != b->sp ||
           a->a != b->a || a->b != b->b || a->cc != b->cc;
}

static void trace_phase(const Machine *m)
{
    const Trace *t = &m->trace;
    const Registers *r = &m->cpu.r;

    if (t->mode != TRACE_PHASES &&
        (t->mode != TRACE_EVENTS || (!t->rw && !changed(r, &t->before))))
        return;

    printf("%06lu %-5s ", m->cycle, m->phase == PHI1 ? "phi1" : "phi2");
    if (t->rw) {
        printf("%04X %02X %c  1   %c     ", (unsigned)t->addr,
               (unsigned)t->data, t->rw, t->fetch ? 'F' : '-');
    } else {
        printf("---- -- -  -   -     ");
    }

    if (t->pc_valid)
        printf("%04X ", (unsigned)r->pc);
    else
        printf("---- ");

    char flags[7];
    format_ccr(flags, r->cc);
    printf("%02X   %02X   %04X %04X |%s|\n", (unsigned)r->a, (unsigned)r->b,
           (unsigned)r->ix, (unsigned)r->sp, flags);
}

static void begin_phase(Machine *m, Phase phase)
{
    m->phase = phase;
    m->trace.rw = 0;
    m->trace.fetch = false;
    m->trace.before = m->cpu.r;
}

static void trace_bus(Machine *m, char rw, uint16_t addr, uint8_t data)
{
    assert(!m->trace.rw);
    m->trace.rw = rw;
    m->trace.addr = addr;
    m->trace.data = data;
}

static uint8_t bus_read8(Machine *m, uint16_t addr)
{
    uint8_t value = m->memory[addr];
    trace_bus(m, 'R', addr, value);
    return value;
}

static void bus_write8(Machine *m, uint16_t addr, uint8_t value)
{
    trace_bus(m, 'W', addr, value);
    if (addr == 0xfeff) {
        m->status = value;
        m->stopped = true;
    } else if (addr < m->rom_base) {
        m->memory[addr] = value;
    }
}

static uint8_t fetch_operand(Machine *m, Slot *s, uint16_t addr)
{
    uint8_t value = bus_read8(m, addr);
    assert(s->size < sizeof s->bytes);
    s->bytes[s->size++] = value;
    return value;
}

static void request_fetch(Cpu *c, uint16_t addr)
{
    c->fetch_addr = addr;
    c->fetch_next = true;
}

static void write_ccr(Machine *m, uint8_t mask, uint8_t flags)
{
    m->cpu.r.cc = (m->cpu.r.cc & ~mask) | (flags & mask);
}

static uint8_t nz(uint8_t value)
{
    if (value == 0)
        return Z;
    if (value & 0x80)
        return N;
    return 0;
}

static AluOut add8(uint8_t a, uint8_t b)
{
    unsigned sum = (unsigned)a + b;
    uint8_t r = (uint8_t)sum;
    AluOut out = { r, nz(r) };

    if ((a ^ b ^ r) & 0x10)
        out.flags |= H;
    if (~(a ^ b) & (a ^ r) & 0x80)
        out.flags |= V;
    if (sum > 0xff)
        out.flags |= C;
    return out;
}

static void ldaa_imm(Machine *m, Slot *s, Phase phase)
{
    if (phase == PHI1) {
        if (s->cycle == 4) {
            write_ccr(m, N | Z | V, nz(s->alu.value));
            s->cycle = 0;
        }
    } else if (s->cycle == 2) {
        s->alu.value = fetch_operand(m, s, m->cpu.r.pc);
        request_fetch(&m->cpu, (uint16_t)(m->cpu.r.pc + 1));
    } else if (s->cycle == 3) {
        m->cpu.r.a = s->alu.value;
    }
}

static void adda_imm(Machine *m, Slot *s, Phase phase)
{
    if (phase == PHI1) {
        if (s->cycle == 4) {
            write_ccr(m, H | N | Z | V | C, s->alu.flags);
            s->cycle = 0;
        }
    } else if (s->cycle == 2) {
        s->alu = add8(m->cpu.r.a, fetch_operand(m, s, m->cpu.r.pc));
        request_fetch(&m->cpu, (uint16_t)(m->cpu.r.pc + 1));
    } else if (s->cycle == 3) {
        m->cpu.r.a = s->alu.value;
    }
}

static void inca(Machine *m, Slot *s, Phase phase)
{
    if (phase == PHI1) {
        if (s->cycle == 4) {
            write_ccr(m, N | Z | V, s->alu.flags);
            s->cycle = 0;
        }
    } else if (s->cycle == 2) {
        (void)bus_read8(m, m->cpu.r.pc);
        s->alu = add8(m->cpu.r.a, 1);
        request_fetch(&m->cpu, m->cpu.r.pc);
    } else if (s->cycle == 3) {
        m->cpu.r.a = s->alu.value;
    }
}

static void staa_ext(Machine *m, Slot *s, Phase phase)
{
    if (phase == PHI1) {
        if (s->cycle == 6) {
            write_ccr(m, N | Z | V, nz(m->cpu.r.a));
            s->cycle = 0;
        }
        return;
    }

    switch (s->cycle) {
    case 2:
        s->address = (uint16_t)fetch_operand(m, s, m->cpu.r.pc) << 8;
        break;
    case 3:
        s->address |= fetch_operand(m, s, (uint16_t)(m->cpu.r.pc + 1));
        m->cpu.r.pc += 2;
        break;
    case 4:
        break;
    case 5:
        bus_write8(m, s->address, m->cpu.r.a);
        request_fetch(&m->cpu, m->cpu.r.pc);
        break;
    }
}

static void nop(Machine *m, Slot *s, Phase phase)
{
    if (phase == PHI2_END) {
        (void)bus_read8(m, m->cpu.r.pc);
        request_fetch(&m->cpu, m->cpu.r.pc);
        s->cycle = 0;
    }
}

static void step(Machine *m, Slot *s)
{
    if (s->cycle == 0)
        return;

    switch (s->opcode) {
    case LDAA_IMM: ldaa_imm(m, s, m->phase); break;
    case ADDA_IMM: adda_imm(m, s, m->phase); break;
    case INCA:     inca(m, s, m->phase);     break;
    case STAA_EXT: staa_ext(m, s, m->phase); break;
    case NOP:      nop(m, s, m->phase);      break;
    default:       assert(0 && "invalid instruction slot");
    }

    if (m->phase == PHI2_END && s->cycle != 0)
        s->cycle++;
}

static void step_both(Machine *m)
{
    step(m, &m->cpu.slots[m->cpu.current ^ 1]);
    step(m, &m->cpu.slots[m->cpu.current]);
}

static const struct {
    const char *name;
    unsigned size;
} instructions[256] = {
    [LDAA_IMM] = { "LDAA", 2 },
    [ADDA_IMM] = { "ADDA", 2 },
    [INCA] = { "INCA", 1 },
    [STAA_EXT] = { "STAA", 3 },
    [NOP] = { "NOP", 1 },
};

static void trace_instruction(Machine *m, const Slot *s)
{
    Trace *t = &m->trace;
    if (!t->insn_pending || s->size != instructions[s->opcode].size)
        return;

    char text[16], flags[7];
    const char *name = instructions[s->opcode].name;
    if (s->size == 3)
        snprintf(text, sizeof text, "%s $%02X%02X", name,
                 (unsigned)s->bytes[1], (unsigned)s->bytes[2]);
    else if (s->size == 2)
        snprintf(text, sizeof text, "%s #$%02X", name, (unsigned)s->bytes[1]);
    else
        snprintf(text, sizeof text, "%s", name);

    const Registers *r = &t->insn;
    format_ccr(flags, r->cc);
    printf("%04X  ", (unsigned)t->insn_addr);
    for (unsigned i = 0; i < sizeof s->bytes; i++) {
        if (i < s->size)
            printf("%02X ", (unsigned)s->bytes[i]);
        else
            printf("   ");
    }
    printf(" %-12s %02X %02X %04X %04X |%s|\n", text, (unsigned)r->a,
           (unsigned)r->b, (unsigned)r->ix, (unsigned)r->sp, flags);
    t->insn_pending = false;
}

static bool run_cycle(Machine *m)
{
    Cpu *c = &m->cpu;
    Trace *t = &m->trace;
    bool fetching = c->fetch_next;
    c->fetch_next = false;
    m->cycle++;

    begin_phase(m, PHI1);
    step_both(m);
    trace_phase(m);

    Slot *current = &c->slots[c->current];
    if (t->mode == TRACE_INSN && current->cycle == 2) {
        t->insn = c->r;
        t->insn_pending = true;
        trace_instruction(m, current);
    }

    begin_phase(m, PHI2_END);
    if (fetching) {
        uint16_t addr = c->fetch_addr;
        uint8_t opcode = bus_read8(m, addr);
        t->fetch = true;
        c->r.pc = (uint16_t)(addr + 1);
        step_both(m);
        trace_phase(m);
        if (instructions[opcode].size == 0) {
            fprintf(stderr, "Unsupported opcode %02X at %04X\n",
                    (unsigned)opcode, (unsigned)addr);
            return false;
        }

        c->current ^= 1;
        Slot *s = &c->slots[c->current];
        assert(s->cycle == 0);
        *s = (Slot){ .opcode = opcode, .cycle = 2, .bytes = { opcode }, .size = 1 };
        t->insn_addr = addr;
    } else {
        step_both(m);
        trace_instruction(m, current);
        trace_phase(m);
    }
    return true;
}

static bool load_rom(Machine *m, const char *name)
{
    FILE *file = fopen(name, "rb");
    if (file == NULL) {
        perror(name);
        return false;
    }

    size_t size = fread(m->memory, 1, sizeof m->memory, file);
    int extra = fgetc(file);
    bool failed = ferror(file) || size < 2 || extra != EOF;
    fclose(file);
    if (failed) {
        fprintf(stderr, "%s: expected a readable BIN of 2–65536 bytes\n", name);
        return false;
    }

    m->rom_base = sizeof m->memory - size;
    memmove(m->memory + m->rom_base, m->memory, size);
    memset(m->memory, 0, m->rom_base);
    return true;
}

static bool trace_mode(const char *arg, TraceMode *mode)
{
    if (strcmp(arg, "--trace=insn") == 0)
        *mode = TRACE_INSN;
    else if (strcmp(arg, "--trace=events") == 0)
        *mode = TRACE_EVENTS;
    else if (strcmp(arg, "--trace=phases") == 0)
        *mode = TRACE_PHASES;
    else if (strcmp(arg, "--trace=none") == 0)
        *mode = TRACE_NONE;
    else
        return false;
    return true;
}

int main(int argc, char **argv)
{
    Machine m = {0};
    if (argc == 3 && trace_mode(argv[1], &m.trace.mode)) {
        argv++;
        argc--;
    }
    if (argc != 2 || argv[1][0] == '-') {
        fprintf(stderr, "usage: sim6800z [--trace=insn|events|phases|none] ROM.bin\n");
        return 1;
    }
    if (!load_rom(&m, argv[1]))
        return 1;

    if (m.trace.mode == TRACE_INSN)
        puts("PC    BYTES        INSTRUCTION  A  B  IX   SP   CCR");
    else if (m.trace.mode != TRACE_NONE)
        puts("CYCLE  PHASE AB   DB RW VMA FETCH PC   ACCA ACCB IX   SP   CCR");

    /* Deterministic power-on CCR matching the reference model's seed. */
    m.cpu.r.cc = I | Z;
    m.cycle = 1;
    begin_phase(&m, PHI1);
    trace_phase(&m);
    begin_phase(&m, PHI2_END);
    uint8_t hi = bus_read8(&m, 0xfffe);
    trace_phase(&m);

    m.cycle++;
    begin_phase(&m, PHI1);
    trace_phase(&m);
    begin_phase(&m, PHI2_END);
    uint8_t lo = bus_read8(&m, 0xffff);
    m.cpu.r.pc = ((uint16_t)hi << 8) | lo;
    m.trace.pc_valid = true;
    trace_phase(&m);

    request_fetch(&m.cpu, m.cpu.r.pc);
    while (!m.stopped) {
        if (!run_cycle(&m))
            return 1;
    }

    if (m.status != 0) {
        fprintf(stderr, "***FAIL %u\n", (unsigned)m.status);
        return 1;
    }
    return 0;
}
