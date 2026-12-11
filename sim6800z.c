#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <inttypes.h>
#include <limits.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>

#include "acia.h"
#include "pia.h"
#include "mikbug-tty.h"

enum {
    C = 1u << 0,
    V = 1u << 1,
    Z = 1u << 2,
    N = 1u << 3,
    I = 1u << 4,
    H = 1u << 5,
};
typedef enum { PHI1, PHI2_END } Phase;
typedef enum { TRACE_INSN, TRACE_EVENTS, TRACE_PHASES, TRACE_NONE } TraceMode;

typedef struct {
    uint16_t pc, ix, sp;
    uint8_t a, b, cc;             /* cc stores only bits 0–5 */
} Registers;

typedef struct {
    uint8_t value, flags;
} AluOut;

typedef struct Instruction Instruction;
typedef struct Machine Machine;
typedef struct Slot Slot;

struct Slot {
    void (*step)(Machine *, Slot *, unsigned);
    const Instruction *insn;
    bool active;
    uint16_t address;
    uint8_t bytes[4], size;
    AluOut alu;
    uint8_t cc_mask, operand_high;
};

enum { PHASE_PLAN_SIZE = 32 };

typedef struct {
    uint8_t jobs[2];
    bool fetch;
    bool trace_start;
} PhasePlan;

typedef struct {
    PhasePlan plan[PHASE_PLAN_SIZE];
    const Instruction *instructions;
    Slot slots[2];
    unsigned current;
    Registers r;
    uint16_t fetch_addr;
    bool waiting;
    bool irq_low, irq_sample;
    bool nmi_low, nmi_sample, nmi_pending;
} Cpu;

typedef struct {
    TraceMode mode;
    char rw;
    uint16_t addr;
    uint8_t data;
    bool fetch;
    Registers before;
    Registers insn;
    uint16_t insn_addr;
    bool insn_pending;
    unsigned unknown_bytes;
} Trace;

struct Machine {
    Cpu cpu;
    Trace trace;
    uint8_t memory[65536];
    unsigned rom_base;  /* Bottom of a top-aligned BIN image. */
    bool io_page[256];
    Acia acia;
    MikbugPia mikbug;
    unsigned pia_base;  /* 65536 when absent */
    uint64_t cycle, insn_cycle;
    bool memio;
    bool emu6800;
    uint8_t print_high;
    Phase phase;
    bool stopped;
    uint8_t status;
    unsigned level;
};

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

    fprintf(stderr, "%06" PRIu64 " %-5s ", m->cycle, m->phase == PHI1 ? "phi1" : "phi2");
    if (t->rw) {
        fprintf(stderr, "%04X %02X %c  1   %c     ", (unsigned)t->addr,
               (unsigned)t->data, t->rw, t->fetch ? 'F' : '-');
    } else {
        fprintf(stderr, "---- -- -  -   -     ");
    }

    fprintf(stderr, "%04X ", (unsigned)r->pc);

    char flags[7];
    format_ccr(flags, r->cc);
    fprintf(stderr, "%02X   %02X   %04X %04X |%s|\n", (unsigned)r->a, (unsigned)r->b,
           (unsigned)r->ix, (unsigned)r->sp, flags);
}

static void begin_phase(Machine *m, Phase phase, bool trace)
{
    m->phase = phase;
    m->trace.rw = 0;
    if (trace) {
        m->trace.fetch = false;
        m->trace.before = m->cpu.r;
    }
}

static void trace_bus(Machine *m, char rw, uint16_t addr, uint8_t data)
{
    if (m->trace.mode == TRACE_NONE || m->trace.mode == TRACE_INSN)
        return;
    assert(!m->trace.rw);
    m->trace.rw = rw;
    m->trace.addr = addr;
    m->trace.data = data;
}

static bool peek8(const Machine *m, uint16_t addr, uint8_t *value)
{
    if ((unsigned)addr - m->pia_base < 4 ||
        (m->memio && (addr >= 0xfefd && addr <= 0xfeff)) || acia_selected(&m->acia, addr))
        return false;
    *value = m->emu6800 && (addr >> 8) == 0xfe ? 0xff : m->memory[addr];
    return true;
}

static atomic_uint output_count;

static void *flush_periodically(void *arg)
{
    (void)arg;
    const struct timespec interval = { .tv_nsec = 10000000 };
    unsigned flushed = 0;

    for (;;) {
        nanosleep(&interval, NULL);
        unsigned count = atomic_load_explicit(&output_count, memory_order_relaxed);
        if (count != flushed) {
            fflush(stdout);
            flushed = count;
        }
    }
    return NULL;
}

static bool buffer_memio_output(void)
{
    static unsigned count;
    static bool started;

    if (!started) {
        pthread_t thread;
        sigset_t signals, previous;
        sigemptyset(&signals);
        sigaddset(&signals, SIGINT);
        sigaddset(&signals, SIGTERM);
        sigaddset(&signals, SIGHUP);
        if (pthread_sigmask(SIG_BLOCK, &signals, &previous) != 0)
            return false;
        started = pthread_create(&thread, NULL, flush_periodically, NULL) == 0;
        pthread_sigmask(SIG_SETMASK, &previous, NULL);
        if (!started)
            return false;
        pthread_detach(thread);
    }

    atomic_store_explicit(&output_count, ++count, memory_order_relaxed);
    return true;
}

static uint8_t read_io_page(Machine *m, uint16_t addr)
{
    uint8_t value = m->memory[addr];
    if (m->memio && addr == 0xfefd) {
        int bytes;
        value = ioctl(STDIN_FILENO, FIONREAD, &bytes) == 0 && bytes > 0;
    } else if (m->memio && addr == 0xfefe) {
        struct pollfd fd = { STDIN_FILENO, POLLIN, 0 };
        ssize_t n = -1;
        if (fflush(stdout) == EOF) {
            perror("stdout");
            m->status = 1;
            m->stopped = true;
            return 0xff;
        }
        if (!interrupted && poll(&fd, 1, -1) > 0)
            n = read(fd.fd, &value, 1);
        if (n <= 0) {
            value = 0xff;
            if (n < 0 && !interrupted) {
                perror("stdin");
                m->status = 1;
                m->stopped = true;
            }
        } else
            value &= console_mask;
    } else if (acia_selected(&m->acia, addr)) {
        value = acia_read(&m->acia, addr - m->acia.base, m->cycle);
        m->cpu.irq_low = (acia_status(&m->acia) & 0x80) != 0;
    } else if ((unsigned)addr - m->pia_base < 4) {
        value = mikbug_read(&m->mikbug, addr - m->pia_base, m->cycle);
        if (m->mikbug.tty.error) {
            m->status = 1;
            m->stopped = true;
        }
    } else if (m->emu6800 && (addr >> 8) == 0xfe) {
        value = 0xff;
    }
    trace_bus(m, 'R', addr, value);
    return value;
}

static inline uint8_t bus_read8(Machine *m, uint16_t addr)
{
    if (m->io_page[addr >> 8])
        return read_io_page(m, addr);
    uint8_t value = m->memory[addr];
    trace_bus(m, 'R', addr, value);
    return value;
}

static void bus_write8(Machine *m, uint16_t addr, uint8_t value)
{
    trace_bus(m, 'W', addr, value);
    if (m->memio && addr == 0xfefc) {
        m->print_high = value;
    } else if (m->memio && (addr == 0xfefb || addr == 0xfefd || addr == 0xfefe)) {
        int result;
        if (addr == 0xfefb)
            result = printf("CPU cycles = %" PRIu64 "\n", m->insn_cycle);
        else if (addr == 0xfefd) {
            int number = (m->print_high << 8) | value;
            if (number >= 0x8000)
                number -= 0x10000;
            result = printf("%d\n", number);
        } else
            result = putchar(value & console_mask);
        bool buffered = addr == 0xfefe && result >= 0 && buffer_memio_output();
        if (result < 0 || (!buffered && fflush(stdout) == EOF)) {
            perror("stdout");
            m->status = 1;
            m->stopped = true;
        }
    } else if (m->memio && addr == 0xfeff) {
        m->status = value;
        m->stopped = true;
    } else if (acia_selected(&m->acia, addr)) {
        acia_write(&m->acia, addr - m->acia.base, value, m->cycle);
        m->cpu.irq_low = (acia_status(&m->acia) & 0x80) != 0;
    } else if ((unsigned)addr - m->pia_base < 4) {
        mikbug_write(&m->mikbug, addr - m->pia_base, value, m->cycle);
        if (m->mikbug.tty.error) {
            m->status = 1;
            m->stopped = true;
        }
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

static AluOut add8(uint8_t a, uint8_t b, unsigned carry)
{
    unsigned sum = (unsigned)a + b + carry;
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

static uint16_t branch_target(uint16_t next_pc, uint8_t displacement)
{
    int offset = displacement;
    if (offset >= 0x80)
        offset -= 0x100;
    return (uint16_t)(next_pc + offset);
}

static bool branch_taken(uint8_t opcode, uint8_t cc)
{
    enum { INVERT = 0x80, SIGNED = 0x40 };
    static const uint8_t condition[16] = {
        [0x0] = INVERT,                     /* BRA */
        [0x1] = C,                          /* BCS* */
        [0x2] = INVERT | C | Z,             /* BHI */
        [0x3] = C | Z,                      /* BLS */
        [0x4] = INVERT | C,                 /* BCC */
        [0x5] = C,                          /* BCS */
        [0x6] = INVERT | Z,                 /* BNE */
        [0x7] = Z,                          /* BEQ */
        [0x8] = INVERT | V,                 /* BVC */
        [0x9] = V,                          /* BVS */
        [0xa] = INVERT | N,                 /* BPL */
        [0xb] = N,                          /* BMI */
        [0xc] = INVERT | SIGNED | N,        /* BGE */
        [0xd] = SIGNED | N,                 /* BLT */
        [0xe] = INVERT | SIGNED | N | Z,    /* BGT */
        [0xf] = SIGNED | N | Z,             /* BLE */
    };
    assert((opcode & 0xf0) == 0x20);
    uint8_t test = condition[opcode & 15];
    if (test & SIGNED)
        cc ^= (cc & V) << 2;
    return ((cc & test & 15) != 0) != ((test & INVERT) != 0);
}

static AluOut sub8(uint8_t a, uint8_t b, unsigned borrow)
{
    unsigned rhs = (unsigned)b + borrow;
    uint8_t r = (uint8_t)(a - rhs);
    AluOut out = { r, nz(r) };

    if ((a ^ b) & (a ^ r) & 0x80)
        out.flags |= V;
    if (a < rhs)
        out.flags |= C;
    return out;
}

enum {
    OP_SUB = 0, OP_CMP = 1, OP_SBC = 2, OP_AND = 4, OP_BIT = 5,
    OP_LD = 6, OP_EOR = 8, OP_ADC = 9, OP_OR = 10, OP_ADD = 11
};

static void accumulator_alu(const Registers *r, Slot *s, uint8_t operand)
{
    unsigned op = s->bytes[0] & 0x0f;
    uint8_t a = r->a;
    if (s->bytes[0] & 0x40)
        a = r->b;

    switch (op) {
    case OP_ADD:
    case OP_ADC:
        s->alu = add8(a, operand, op == OP_ADC && (r->cc & C));
        s->cc_mask = H | N | Z | V | C;
        return;
    case 3:                         /* SUB*: always subtract the borrow */
        s->alu = sub8(a, operand, 1);
        s->cc_mask = N | Z | V | C;
        return;
    case OP_SUB:
    case OP_CMP:
    case OP_SBC:
        s->alu = sub8(a, operand, op == OP_SBC && (r->cc & C));
        s->cc_mask = N | Z | V | C;
        return;
    case OP_AND:
    case OP_BIT: s->alu.value = a & operand; break;
    case OP_LD:  s->alu.value = operand;     break;
    case OP_EOR: s->alu.value = a ^ operand; break;
    case OP_OR:  s->alu.value = a | operand; break;
    default: assert(0); return;
    }
    s->alu.flags = nz(s->alu.value);
    s->cc_mask = N | Z | V;
}

static void write_accumulator(Registers *r, const Slot *s)
{
    unsigned op = s->bytes[0] & 0x0f;
    if (op == OP_CMP || op == OP_BIT)
        return;
    if (s->bytes[0] & 0x40)
        r->b = s->alu.value;
    else
        r->a = s->alu.value;
}

static void store_accumulator(Machine *m, Slot *s)
{
    if (s->bytes[0] & 0x40)
        s->alu.value = m->cpu.r.b;
    else
        s->alu.value = m->cpu.r.a;
    bus_write8(m, s->address, s->alu.value);
}

enum {
    U_NEG = 0, U_COM = 3, U_LSR = 4, U_ROR = 6, U_ASR = 7, U_ASL = 8,
    U_ROL = 9, U_DEC = 10, U_INC = 12, U_TST = 13, U_CLR = 15
};

static void unary_alu(Slot *s, uint8_t value, uint8_t cc)
{
    unsigned op = s->bytes[0] & 0x0f;
    uint8_t result = value;
    uint8_t flags = 0;
    s->cc_mask = N | Z | V | C;

    switch (op) {
    case 1:                        /* NEG* */
    case U_NEG:
        s->alu = sub8(0, value, 0);
        return;
    case 2:                        /* COM* */
    case U_COM:
        result = (uint8_t)~value;
        flags = C;
        break;
    case 5:                        /* LSR* */
    case U_LSR:
    case U_ROR:
    case U_ASR:
        result = value >> 1;
        if (op == U_ROR && (cc & C))
            result |= 0x80;
        if (op == U_ASR)
            result |= value & 0x80;
        if (value & 1)
            flags = C;
        if (((result & 0x80) != 0) != ((flags & C) != 0))
            flags |= V;
        break;
    case U_ASL:
    case U_ROL:
        s->alu = add8(value, value, op == U_ROL && (cc & C));
        return;
    case 11:                        /* DEC*: carry from value + $ff */
        s->alu = add8(value, 0xff, 0);
        return;
    case U_DEC:
    case U_INC:
        s->cc_mask = N | Z | V;
        if (op == U_INC)
            s->alu = add8(value, 1, 0);
        else
            s->alu = sub8(value, 1, 0);
        return;
    case U_TST:
        break;
    case U_CLR:
        result = 0;
        break;
    default:
        assert(0);
        return;
    }
    s->alu.value = result;
    s->alu.flags = nz(result) | flags;
}

static void trace_store_byte(Machine *m, Slot *s, uint16_t address)
{
    if (m->trace.mode != TRACE_INSN)
        return;
    if (!peek8(m, address, &s->bytes[s->size]))
        m->trace.unknown_bytes |= 1u << s->size;
    s->size++;
}

static uint16_t *word_register(Machine *m, Slot *s)
{
    return (s->bytes[0] & 0x40) ? &m->cpu.r.ix : &m->cpu.r.sp;
}

static void load_word_high(Machine *m, Slot *s)
{
    uint16_t *reg = word_register(m, s);
    uint8_t high = bus_read8(m, s->address);
    *reg = (*reg & 0x00ff) | ((uint16_t)high << 8);
    s->alu.flags = nz(high);
}

static void load_word_low(Machine *m, Slot *s)
{
    uint16_t *reg = word_register(m, s);
    s->alu.value = bus_read8(m, (uint16_t)(s->address + 1));
    *reg = (*reg & 0xff00) | s->alu.value;
}

static void store_word_high(Machine *m, Slot *s)
{
    uint16_t value = *word_register(m, s);
    bus_write8(m, s->address, (uint8_t)(value >> 8));
    s->alu.flags = nz((uint8_t)(value >> 8));
    s->alu.value = (uint8_t)value;
}

static void finish_word_flags(Machine *m, Slot *s)
{
    if (s->alu.value != 0)
        write_ccr(m, Z, 0);
    s->active = false;
}

/* Half-cycle offsets from the opcode fetch, at the end of cycle 1. */
#define PHI1_AT(cycle) (2 * (cycle) - 3)
#define PHI2_END_AT(cycle) (2 * (cycle) - 2)

/* Older instructions reserve first and must run first on overlap. */
static void reserve_job(Cpu *c, unsigned tick, unsigned phase)
{
    PhasePlan *plan = &c->plan[tick & (PHASE_PLAN_SIZE - 1)];
    uint8_t job = (uint8_t)((phase << 1) | c->current);
    if (plan->jobs[0]) {
        assert(!plan->jobs[1]);
        plan->jobs[1] = job;
    } else {
        plan->jobs[0] = job;
    }
}

static void hcf_read(Machine *m, Slot *s, unsigned phase)
{
    bus_read8(m, s->address++);
    reserve_job(&m->cpu, (unsigned)m->cycle * 2 + 3, phase);
}

static void reserve_vector(Machine *m, Slot *s);

#define BEGIN_INSTRUCTIONS
#define END_INSTRUCTIONS

BEGIN_INSTRUCTIONS

static void hcf_direct(Machine *m, Slot *s, unsigned phase)
{
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, m->cpu.r.pc++);
        break;
    case PHI2_END_AT(3):
        s->step = hcf_read;
        hcf_read(m, s, phase);
        break;
    default:
        assert(0);
    }
}

static void hcf_stack(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        s->address = r->sp;
        bus_write8(m, r->sp--, (uint8_t)r->pc);
        break;
    case PHI2_END_AT(4):
        bus_write8(m, r->sp, (uint8_t)(r->pc >> 8));
        break;
    case PHI2_END_AT(5):
    case PHI2_END_AT(7):
        bus_read8(m, (uint16_t)(r->sp - 1));
        break;
    case PHI2_END_AT(6):
    case PHI2_END_AT(8):
        bus_read8(m, r->sp);
        break;
    case PHI2_END_AT(9):
        s->step = hcf_read;
        hcf_read(m, s, phase);
        break;
    default:
        assert(0);
    }
}

static void alu_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        accumulator_alu(r, s, fetch_operand(m, s, r->pc));
        request_fetch(&m->cpu, (uint16_t)(r->pc + 1));
        break;
    case PHI2_END_AT(3):
        write_accumulator(r, s);
        break;
    case PHI1_AT(4):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void alu_dir(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        accumulator_alu(r, s, bus_read8(m, s->address));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(4):
        write_accumulator(r, s);
        break;
    case PHI1_AT(5):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void alu_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(5):
        accumulator_alu(r, s, bus_read8(m, s->address));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(6):
        write_accumulator(r, s);
        break;
    case PHI1_AT(7):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void alu_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        accumulator_alu(r, s, bus_read8(m, s->address));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(5):
        write_accumulator(r, s);
        break;
    case PHI1_AT(6):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void inca(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        s->alu = add8(r->a, 1, 0);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        r->a = s->alu.value;
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void unary_acc(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        unary_alu(s, (s->bytes[0] & 0x10) ? r->b : r->a, r->cc);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        if ((s->bytes[0] & 0x0f) != U_TST &&
            (s->bytes[0] & 0x0f) != 1 && (s->bytes[0] & 0x0f) != 5) {
            if (s->bytes[0] & 0x10)
                r->b = s->alu.value;
            else
                r->a = s->alu.value;
        }
        break;
    case PHI1_AT(4):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void unary_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(5):
        unary_alu(s, bus_read8(m, s->address), r->cc);
        break;
    case PHI1_AT(7):
        write_ccr(m, s->cc_mask, s->alu.flags);
        break;
    case PHI2_END_AT(7):
        if ((s->bytes[0] & 0x0f) != U_TST)
            bus_write8(m, s->address, s->alu.value);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void unary_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        unary_alu(s, bus_read8(m, s->address), r->cc);
        break;
    case PHI1_AT(6):
        write_ccr(m, s->cc_mask, s->alu.flags);
        break;
    case PHI2_END_AT(6):
        if ((s->bytes[0] & 0x0f) != U_TST)
            bus_write8(m, s->address, s->alu.value);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void st_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        s->address = (uint16_t)(r->pc + 1);
        break;
    case PHI2_END_AT(3):
        trace_store_byte(m, s, s->address);
        store_accumulator(m, s);
        request_fetch(&m->cpu, (uint16_t)(s->address + 1));
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, nz(s->alu.value));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void st_dir(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(4):
        store_accumulator(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(5):
        write_ccr(m, N | Z | V, nz(s->alu.value));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void st_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        store_accumulator(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(7):
        write_ccr(m, N | Z | V, nz(s->alu.value));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void st_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(5):
        store_accumulator(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(6):
        write_ccr(m, N | Z | V, nz(s->alu.value));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void ld16_dir(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        load_word_high(m, s);
        break;
    case PHI2_END_AT(4):
        load_word_low(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(5):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(6):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void ld16_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(5):
        load_word_high(m, s);
        break;
    case PHI2_END_AT(6):
        load_word_low(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(7):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(8):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void ld16_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        load_word_high(m, s);
        break;
    case PHI2_END_AT(5):
        load_word_low(m, s);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(6):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(7):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void st16_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        s->address = (uint16_t)(r->pc + 1);
        break;
    case PHI2_END_AT(3):
        trace_store_byte(m, s, s->address);
        store_word_high(m, s);
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(4):
        trace_store_byte(m, s, (uint16_t)(s->address + 1));
        bus_write8(m, (uint16_t)(s->address + 1), s->alu.value);
        request_fetch(&m->cpu, (uint16_t)(s->address + 2));
        break;
    case PHI1_AT(5):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void st16_dir(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(4):
        store_word_high(m, s);
        break;
    case PHI1_AT(5):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(5):
        bus_write8(m, (uint16_t)(s->address + 1), s->alu.value);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(6):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void st16_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        store_word_high(m, s);
        break;
    case PHI1_AT(7):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(7):
        bus_write8(m, (uint16_t)(s->address + 1), s->alu.value);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(8):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void st16_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(5):
        store_word_high(m, s);
        break;
    case PHI1_AT(6):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(6):
        bus_write8(m, (uint16_t)(s->address + 1), s->alu.value);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(7):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void lds_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        r->sp = (r->sp & 0x00ff) | ((uint16_t)fetch_operand(m, s, r->pc) << 8);
        break;
    case PHI2_END_AT(3):
        r->sp = (r->sp & 0xff00) |
                fetch_operand(m, s, (uint16_t)(r->pc + 1));
        request_fetch(&m->cpu, (uint16_t)(r->pc + 2));
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, nz((uint8_t)(r->sp >> 8)));
        break;
    case PHI1_AT(5):
        if ((uint8_t)r->sp != 0)
            write_ccr(m, Z, 0);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void ldx_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        r->ix = (r->ix & 0x00ff) | ((uint16_t)fetch_operand(m, s, r->pc) << 8);
        break;
    case PHI2_END_AT(3):
        r->ix = (r->ix & 0xff00) |
                fetch_operand(m, s, (uint16_t)(r->pc + 1));
        request_fetch(&m->cpu, (uint16_t)(r->pc + 2));
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, nz((uint8_t)(r->ix >> 8)));
        break;
    case PHI1_AT(5):
        if ((uint8_t)r->ix != 0)
            write_ccr(m, Z, 0);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void cpx_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->alu = sub8((uint8_t)(r->ix >> 8), fetch_operand(m, s, r->pc), 0);
        break;
    case PHI2_END_AT(3):
        s->alu.value = (uint8_t)r->ix ^ fetch_operand(m, s, (uint16_t)(r->pc + 1));
        request_fetch(&m->cpu, (uint16_t)(r->pc + 2));
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(5):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void cpx_dir(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->alu = sub8((uint8_t)(r->ix >> 8), bus_read8(m, s->address), 0);
        break;
    case PHI2_END_AT(4):
        s->alu.value = (uint8_t)r->ix ^ bus_read8(m, (uint16_t)(s->address + 1));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(5):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(6):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void cpx_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(5):
        s->alu = sub8((uint8_t)(r->ix >> 8), bus_read8(m, s->address), 0);
        break;
    case PHI2_END_AT(6):
        s->alu.value = (uint8_t)r->ix ^ bus_read8(m, (uint16_t)(s->address + 1));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(7):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(8):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void cpx_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        s->alu = sub8((uint8_t)(r->ix >> 8), bus_read8(m, s->address), 0);
        break;
    case PHI2_END_AT(5):
        s->alu.value = (uint8_t)r->ix ^ bus_read8(m, (uint16_t)(s->address + 1));
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(6):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI1_AT(7):
        finish_word_flags(m, s);
        break;
    default:
        assert(0);
    }
}

static void aba_sba_cba(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        if (s->bytes[0] >= 0x1a) {
            s->alu = add8(r->a, r->b, s->bytes[0] == 0x1c);
            s->cc_mask = N | Z | V;
            if (s->bytes[0] == 0x1a || s->bytes[0] == 0x1b)
                s->cc_mask |= H;
            if (s->bytes[0] == 0x1b || s->bytes[0] == 0x1d)
                s->cc_mask |= C;
        } else {
            s->alu = sub8(r->a, r->b, s->bytes[0] >= 0x12);
            s->cc_mask = N | Z | V | C;
        }
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] != 0x11)
            r->a = s->alu.value;
        break;
    case PHI1_AT(4):
        write_ccr(m, s->cc_mask, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void tap(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(3):
        r->cc = r->a & 0x3f;
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void tpa(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        s->alu.value = 0xc0 | r->cc;
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        r->a = s->alu.value;
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void daa(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2): {
        uint8_t correction = 0;
        (void)bus_read8(m, r->pc);
        if ((r->a & 0x0f) > 9 || (r->cc & H))
            correction |= 0x06;
        if (r->a > 0x99 || (r->cc & C))
            correction |= 0x60;
        s->alu = add8(r->a, correction, 0);
        s->alu.flags |= r->cc & C;
        request_fetch(&m->cpu, r->pc);
        break;
    }
    case PHI2_END_AT(3):
        r->a = s->alu.value;
        break;
    case PHI1_AT(4):
        write_ccr(m, s->bytes[0] == 0x18 ? N | Z | V : N | Z | V | C, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void nba(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        s->alu.value = r->a & r->b;
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] == 0x14)
            r->a = s->alu.value;
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, nz(s->alu.value));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void tab_tba(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        s->alu.value = s->bytes[0] == 0x16 ? r->a : r->b;
        s->alu.flags = nz(s->alu.value);
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] == 0x16)
            r->b = s->alu.value;
        else
            r->a = s->alu.value;
        break;
    case PHI1_AT(4):
        write_ccr(m, N | Z | V, s->alu.flags);
        if (s->bytes[0] == 0x1f)
            write_ccr(m, C, C);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void set_clear_flag(Machine *m, Slot *s, unsigned phase)
{
    static const uint8_t masks[] = { V, C, I };
    uint8_t mask;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, m->cpu.r.pc);
        request_fetch(&m->cpu, m->cpu.r.pc);
        break;
    case PHI1_AT(3):
        mask = masks[(s->bytes[0] - 0x0a) >> 1];
        write_ccr(m, mask, (s->bytes[0] & 1) ? mask : 0);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void inx_dex(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] == 0x08)
            r->ix++;
        else
            r->ix--;
        s->alu.flags = r->ix == 0 ? Z : 0;
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(6):
        write_ccr(m, Z, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

// Our best guess for ADX phase timing.
static void adx_imm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->alu.value = fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->alu = add8((uint8_t)r->ix, s->alu.value, 0);
        break;
    case PHI2_END_AT(4): {
        AluOut low = s->alu;
        r->ix = (r->ix & 0xff00) | low.value;
        s->alu = add8((uint8_t)(r->ix >> 8), 0, !!(low.flags & C));
        if (!(low.flags & Z))
            s->alu.flags &= ~Z;
        request_fetch(&m->cpu, r->pc);
        break;
    }
    case PHI2_END_AT(5):
        r->ix = ((uint16_t)s->alu.value << 8) | (r->ix & 0xff);
        break;
    case PHI1_AT(6):
        write_ccr(m, N | Z | V | C, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

// Our best guess for ADX phase timing.
static void adx_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        s->operand_high = bus_read8(m, s->address);
        break;
    case PHI2_END_AT(5):
        s->alu.value = bus_read8(m, (uint16_t)(s->address + 1));
        break;
    case PHI2_END_AT(6):
        s->alu = add8((uint8_t)r->ix, s->alu.value, 0);
        break;
    case PHI2_END_AT(7): {
        AluOut low = s->alu;
        r->ix = (r->ix & 0xff00) | low.value;
        s->alu = add8((uint8_t)(r->ix >> 8), s->operand_high, !!(low.flags & C));
        if (!(low.flags & Z))
            s->alu.flags &= ~Z;
        request_fetch(&m->cpu, r->pc);
        break;
    }
    case PHI2_END_AT(8):
        r->ix = ((uint16_t)s->alu.value << 8) | (r->ix & 0xff);
        break;
    case PHI1_AT(9):
        write_ccr(m, N | Z | V | C, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

// Guess: TB sends the mask to the ALU through the low address bus.
static void nim(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        s->alu.value = bus_read8(m, s->address) & s->bytes[1];
        s->alu.flags = s->alu.value == 0 ? Z : N;
        break;
    case PHI1_AT(8):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(8):
        bus_write8(m, s->address, s->alu.value);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void oim(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        s->alu.value = bus_read8(m, s->address) | s->bytes[1];
        s->alu.flags = s->alu.value == 0 ? Z : N;
        break;
    case PHI1_AT(8):
        write_ccr(m, N | Z | V, s->alu.flags);
        break;
    case PHI2_END_AT(8):
        bus_write8(m, s->address, s->alu.value);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void xim(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        s->alu.value = bus_read8(m, s->address) ^ s->bytes[1];
        s->alu.flags = s->alu.value == 0 ? Z : N;
        break;
    case PHI1_AT(8):
        write_ccr(m, N | Z, s->alu.flags);
        break;
    case PHI2_END_AT(8):
        bus_write8(m, s->address, s->alu.value);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void tmm(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(3):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(6):
        s->alu.value = bus_read8(m, s->address) & s->bytes[1];
        s->alu.flags = s->alu.value == 0 ? Z : 0;
        break;
    case PHI2_END_AT(7):
        s->alu.value ^= s->bytes[1];
        if (!(s->alu.flags & Z))
            s->alu.flags = s->alu.value == 0 ? V : N;
        request_fetch(&m->cpu, r->pc);
        break;
    case PHI1_AT(9):
        write_ccr(m, N | Z | V, s->alu.flags);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void ins_des(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] == 0x31)
            r->sp++;
        else
            r->sp--;
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void tsx_txs(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        if (s->bytes[0] == 0x30)
            r->ix = (uint16_t)(r->sp + 1);
        else
            r->sp = (uint16_t)(r->ix - 1);
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void push_acc(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        bus_write8(m, r->sp, (s->bytes[0] & 1) ? r->b : r->a);
        r->sp--;
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void pull_acc(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        r->sp++;
        break;
    case PHI2_END_AT(4):
        if (s->bytes[0] & 1)
            r->b = bus_read8(m, r->sp);
        else
            r->a = bus_read8(m, r->sp);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void branch(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        fetch_operand(m, s, r->pc);
        r->pc++;
        break;
    case PHI2_END_AT(4): {
        uint16_t target = r->pc;
        if (branch_taken(s->bytes[0], r->cc))
            target = branch_target(target, s->bytes[1]);
        request_fetch(&m->cpu, target);
        s->active = false;
        break;
    }
    default:
        assert(0);
    }
}

static void jmp_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)(r->ix + fetch_operand(m, s, r->pc));
        r->pc++;
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void jmp_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void bsr_jsr_idx(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2): {
        uint8_t offset = fetch_operand(m, s, r->pc);
        r->pc++;
        if (s->bytes[0] == 0x8d || s->bytes[0] == 0xcd)
            s->address = branch_target(r->pc, offset);
        else
            s->address = (uint16_t)(r->ix + offset);
        break;
    }
    case PHI2_END_AT(4):
        bus_write8(m, r->sp, (uint8_t)r->pc);
        r->sp--;
        break;
    case PHI2_END_AT(5):
        bus_write8(m, r->sp, (uint8_t)(r->pc >> 8));
        r->sp--;
        break;
    case PHI2_END_AT(8):
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void jsr_ext(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        s->address = (uint16_t)fetch_operand(m, s, r->pc) << 8;
        break;
    case PHI2_END_AT(3):
        s->address |= fetch_operand(m, s, (uint16_t)(r->pc + 1));
        r->pc += 2;
        break;
    case PHI2_END_AT(4):
        (void)bus_read8(m, s->address);
        break;
    case PHI2_END_AT(5):
        bus_write8(m, r->sp, (uint8_t)r->pc);
        r->sp--;
        break;
    case PHI2_END_AT(6):
        bus_write8(m, r->sp, (uint8_t)(r->pc >> 8));
        r->sp--;
        break;
    case PHI2_END_AT(9):
        /* JSR reads the low byte of the target again after stacking PC. */
        s->address &= 0xff00;
        s->address |= bus_read8(m, (uint16_t)(r->pc - 1));
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void rts(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        r->sp++;
        break;
    case PHI2_END_AT(4):
        s->address = (uint16_t)bus_read8(m, r->sp) << 8;
        r->sp++;
        break;
    case PHI2_END_AT(5):
        s->address |= bus_read8(m, r->sp);
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void rts_38(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        (void)bus_read8(m, r->sp);
        r->sp++;
        break;
    case PHI2_END_AT(4):
        s->address = (uint16_t)bus_read8(m, r->sp) << 8;
        break;
    case PHI2_END_AT(5):
        s->address |= bus_read8(m, (uint16_t)(r->sp + 1));
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void rti(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        r->sp++;
        break;
    case PHI2_END_AT(4):
        s->alu.value = bus_read8(m, r->sp);
        break;
    case PHI1_AT(5):
        r->cc = s->alu.value & 0x3f;
        break;
    case PHI2_END_AT(5):
        r->b = bus_read8(m, (uint16_t)(r->sp + 1));
        break;
    case PHI2_END_AT(6):
        r->a = bus_read8(m, (uint16_t)(r->sp + 2));
        break;
    case PHI2_END_AT(7):
        r->ix = (r->ix & 0x00ff) |
                ((uint16_t)bus_read8(m, (uint16_t)(r->sp + 3)) << 8);
        break;
    case PHI2_END_AT(8):
        r->ix = (r->ix & 0xff00) | bus_read8(m, (uint16_t)(r->sp + 4));
        break;
    case PHI2_END_AT(9):
        s->address = (uint16_t)bus_read8(m, (uint16_t)(r->sp + 5)) << 8;
        r->sp += 6;
        break;
    case PHI2_END_AT(10):
        s->address |= bus_read8(m, r->sp);
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void rti_3a(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        (void)bus_read8(m, r->sp);
        r->sp++;
        break;
    case PHI2_END_AT(4):
        (void)bus_read8(m, r->sp);
        break;
    case PHI2_END_AT(5):
        r->b = bus_read8(m, (uint16_t)(r->sp + 1));
        break;
    case PHI2_END_AT(6):
        r->a = bus_read8(m, (uint16_t)(r->sp + 2));
        break;
    case PHI2_END_AT(7):
        r->ix = (r->ix & 0x00ff) |
                ((uint16_t)bus_read8(m, (uint16_t)(r->sp + 3)) << 8);
        break;
    case PHI2_END_AT(8):
        r->ix = (r->ix & 0xff00) | bus_read8(m, (uint16_t)(r->sp + 4));
        break;
    case PHI2_END_AT(9):
        s->address = (uint16_t)bus_read8(m, (uint16_t)(r->sp + 5)) << 8;
        break;
    case PHI2_END_AT(10):
        s->address |= bus_read8(m, (uint16_t)(r->sp + 6));
        request_fetch(&m->cpu, s->address);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void interrupt_entry(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        break;
    case PHI2_END_AT(3):
        bus_write8(m, r->sp, (uint8_t)r->pc);
        r->sp--;
        break;
    case PHI2_END_AT(4):
        bus_write8(m, r->sp, (uint8_t)(r->pc >> 8));
        break;
    case PHI2_END_AT(5):
        bus_write8(m, (uint16_t)(r->sp - 1), (uint8_t)r->ix);
        break;
    case PHI2_END_AT(6):
        bus_write8(m, (uint16_t)(r->sp - 2), (uint8_t)(r->ix >> 8));
        break;
    case PHI2_END_AT(7):
        bus_write8(m, (uint16_t)(r->sp - 3), r->a);
        break;
    case PHI2_END_AT(8):
        bus_write8(m, (uint16_t)(r->sp - 4), r->b);
        break;
    case PHI2_END_AT(9):
        bus_write8(m, (uint16_t)(r->sp - 5), (uint8_t)(0xc0 | r->cc));
        r->sp -= 6;
        if (s->address == 0) {
            m->cpu.waiting = true;
            break;
        }
        if (s->address == 0xfff8 && m->cpu.nmi_pending) {
            s->address = 0xfffc;
            m->cpu.nmi_pending = false;
        }
        reserve_vector(m, s);
        break;
    default:
        assert(0);
    }
}

/* Relative to the end of stacking or the end of the wait. */
static void interrupt_vector(Machine *m, Slot *s, unsigned phase)
{
    switch (phase) {
    case PHI1_AT(3):
        write_ccr(m, I, I);
        break;
    case PHI2_END_AT(3):
        s->alu.value = bus_read8(m, s->address);
        break;
    case PHI2_END_AT(4):
        request_fetch(&m->cpu, (uint16_t)s->alu.value << 8 | bus_read8(m, s->address + 1));
        s->active = false;
        break;
    default:
        assert(0);
    }
}

static void nop(Machine *m, Slot *s, unsigned phase)
{
    Registers *r = &m->cpu.r;
    switch (phase) {
    case PHI2_END_AT(2):
        (void)bus_read8(m, r->pc);
        request_fetch(&m->cpu, r->pc);
        s->active = false;
        break;
    default:
        assert(0);
    }
}

END_INSTRUCTIONS
#include "instruction-timing.inc"

typedef enum { OPERAND_PLAIN, OPERAND_IMMEDIATE, OPERAND_RELATIVE, OPERAND_INDEXED, OPERAND_STORE_IMMEDIATE,
               OPERAND_MASK_INDEXED } Operand;

struct Instruction {
    const char *name;
    unsigned size;
    Operand operand;
    void (*step)(Machine *, Slot *, unsigned);
    const uint8_t *timing;
    unsigned next_fetch;
};

#define UNARY_ACC(name) \
    { #name, 1, OPERAND_PLAIN, unary_acc, unary_acc_timing, PHI2_END_AT(3) }
#define UNARY_IDX(name) \
    { #name, 2, OPERAND_INDEXED, unary_idx, unary_idx_timing, PHI2_END_AT(8) }
#define UNARY_EXT(name) \
    { #name, 3, OPERAND_PLAIN, unary_ext, unary_ext_timing, PHI2_END_AT(7) }

#define ALU_IMM(name) \
    { #name, 2, OPERAND_IMMEDIATE, alu_imm, alu_imm_timing, PHI2_END_AT(3) }
#define ALU_DIR(name) \
    { #name, 2, OPERAND_PLAIN, alu_dir, alu_dir_timing, PHI2_END_AT(4) }
#define ALU_IDX(name) \
    { #name, 2, OPERAND_INDEXED, alu_idx, alu_idx_timing, PHI2_END_AT(6) }
#define ALU_EXT(name) \
    { #name, 3, OPERAND_PLAIN, alu_ext, alu_ext_timing, PHI2_END_AT(5) }

#define NOP_ALIAS { "NOP*", 1, OPERAND_PLAIN, nop, nop_timing, PHI2_END_AT(3) }

static const Instruction hardware_interrupt[] = {
    { "IRQ", 0, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
    { "NMI", 0, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
};

static const Instruction mc6800_instructions[256] = {
    /* 00–0F */
    NOP_ALIAS,
    { "NOP",  1, OPERAND_PLAIN, nop, nop_timing, PHI2_END_AT(3) },
    NOP_ALIAS, NOP_ALIAS, NOP_ALIAS, NOP_ALIAS,
    { "TAP",  1, OPERAND_PLAIN, tap, tap_timing, PHI2_END_AT(3) },
    { "TPA",  1, OPERAND_PLAIN, tpa, tpa_timing, PHI2_END_AT(3) },
    { "INX",  1, OPERAND_PLAIN, inx_dex, inx_dex_timing, PHI2_END_AT(5) },
    { "DEX",  1, OPERAND_PLAIN, inx_dex, inx_dex_timing, PHI2_END_AT(5) },
    { "CLV",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEV",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "CLC",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEC",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "CLI",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEI",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    /* 10–1F */
    { "SBA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "CBA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "SBA*",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "SBA*",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "NBA*", 1, OPERAND_PLAIN, nba, nba_timing, PHI2_END_AT(3) },
    { "BITAB*", 1, OPERAND_PLAIN, nba, nba_timing, PHI2_END_AT(3) },
    { "TAB",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    { "TBA",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    { "DAA*",  1, OPERAND_PLAIN, daa, daa_timing, PHI2_END_AT(3) },
    { "DAA",  1, OPERAND_PLAIN, daa, daa_timing, PHI2_END_AT(3) },
    { "ABA*",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "ABA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "ABA*",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "ABA*",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "TBA*",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    { "TBA*",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    /* 20–2F */
    { "BRA",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BCS*",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BHI",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BCC",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BCS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BNE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BEQ",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BVC",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BVS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BPL",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BMI",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BGE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLT",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BGT",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    /* 30–3F */
    { "TSX",  1, OPERAND_PLAIN, tsx_txs, tsx_txs_timing, PHI2_END_AT(5) },
    { "INS",  1, OPERAND_PLAIN, ins_des, ins_des_timing, PHI2_END_AT(5) },
    { "PULA", 1, OPERAND_PLAIN, pull_acc, pull_acc_timing, PHI2_END_AT(5) },
    { "PULB", 1, OPERAND_PLAIN, pull_acc, pull_acc_timing, PHI2_END_AT(5) },
    { "DES",  1, OPERAND_PLAIN, ins_des, ins_des_timing, PHI2_END_AT(5) },
    { "TXS",  1, OPERAND_PLAIN, tsx_txs, tsx_txs_timing, PHI2_END_AT(5) },
    { "PSHA", 1, OPERAND_PLAIN, push_acc, push_acc_timing, PHI2_END_AT(5) },
    { "PSHB", 1, OPERAND_PLAIN, push_acc, push_acc_timing, PHI2_END_AT(5) },
    { "RTS*", 1, OPERAND_PLAIN, rts_38, rts_38_timing, PHI2_END_AT(6) },
    { "RTS",  1, OPERAND_PLAIN, rts, rts_timing, PHI2_END_AT(6) },
    { "RTI*", 1, OPERAND_PLAIN, rti_3a, rti_3a_timing, PHI2_END_AT(11) },
    { "RTI",  1, OPERAND_PLAIN, rti, rti_timing, PHI2_END_AT(11) },
    { "HCF*", 1, OPERAND_PLAIN, hcf_stack, hcf_stack_timing, 0 },
    { "HCF*", 1, OPERAND_PLAIN, hcf_stack, hcf_stack_timing, 0 },
    { "WAI",  1, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
    { "SWI",  1, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
    /* 40–4F */
    UNARY_ACC(NEGA), UNARY_ACC(NEGA*), UNARY_ACC(COMA*), UNARY_ACC(COMA),
    UNARY_ACC(LSRA), UNARY_ACC(LSRA*), UNARY_ACC(RORA), UNARY_ACC(ASRA),
    UNARY_ACC(ASLA), UNARY_ACC(ROLA), UNARY_ACC(DECA), UNARY_ACC(DECA*),
    { "INCA", 1, OPERAND_PLAIN, inca, inca_timing, PHI2_END_AT(3) },
    UNARY_ACC(TSTA), NOP_ALIAS, UNARY_ACC(CLRA),
    /* 50–5F */
    UNARY_ACC(NEGB), UNARY_ACC(NEGB*), UNARY_ACC(COMB*), UNARY_ACC(COMB),
    UNARY_ACC(LSRB), UNARY_ACC(LSRB*), UNARY_ACC(RORB), UNARY_ACC(ASRB),
    UNARY_ACC(ASLB), UNARY_ACC(ROLB), UNARY_ACC(DECB), UNARY_ACC(DECB*),
    UNARY_ACC(INCB), UNARY_ACC(TSTB), NOP_ALIAS, UNARY_ACC(CLRB),
    /* 60–6F */
    UNARY_IDX(NEG), UNARY_IDX(NEG*), UNARY_IDX(COM*), UNARY_IDX(COM),
    UNARY_IDX(LSR), UNARY_IDX(LSR*), UNARY_IDX(ROR), UNARY_IDX(ASR),
    UNARY_IDX(ASL), UNARY_IDX(ROL), UNARY_IDX(DEC), UNARY_IDX(DEC*),
    UNARY_IDX(INC), UNARY_IDX(TST),
    { "JMP",  2, OPERAND_INDEXED, jmp_idx, jmp_idx_timing, PHI2_END_AT(5) },
    UNARY_IDX(CLR),
    /* 70–7F */
    UNARY_EXT(NEG), UNARY_EXT(NEG*), UNARY_EXT(COM*), UNARY_EXT(COM),
    UNARY_EXT(LSR), UNARY_EXT(LSR*), UNARY_EXT(ROR), UNARY_EXT(ASR),
    UNARY_EXT(ASL), UNARY_EXT(ROL), UNARY_EXT(DEC), UNARY_EXT(DEC*),
    UNARY_EXT(INC), UNARY_EXT(TST),
    { "JMP",  3, OPERAND_PLAIN, jmp_ext, jmp_ext_timing, PHI2_END_AT(4) },
    UNARY_EXT(CLR),
    /* 80–8F */
    ALU_IMM(SUBA), ALU_IMM(CMPA), ALU_IMM(SBCA), ALU_IMM(SUBA*),
    ALU_IMM(ANDA), ALU_IMM(BITA), ALU_IMM(LDAA),
    { "STAA*", 3, OPERAND_STORE_IMMEDIATE, st_imm, st_imm_timing, PHI2_END_AT(4) },
    ALU_IMM(EORA), ALU_IMM(ADCA), ALU_IMM(ORAA), ALU_IMM(ADDA),
    { "CPX",  3, OPERAND_IMMEDIATE, cpx_imm, cpx_imm_timing, PHI2_END_AT(4) },
    { "BSR",  2, OPERAND_RELATIVE, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDS",  3, OPERAND_IMMEDIATE, lds_imm, lds_imm_timing, PHI2_END_AT(4) },
    { "STS*",  4, OPERAND_STORE_IMMEDIATE, st16_imm, st16_imm_timing, PHI2_END_AT(5) },
    /* 90–9F */
    ALU_DIR(SUBA), ALU_DIR(CMPA), ALU_DIR(SBCA), ALU_DIR(SUBA*),
    ALU_DIR(ANDA), ALU_DIR(BITA), ALU_DIR(LDAA),
    { "STAA", 2, OPERAND_PLAIN, st_dir, st_dir_timing, PHI2_END_AT(5) },
    ALU_DIR(EORA), ALU_DIR(ADCA), ALU_DIR(ORAA), ALU_DIR(ADDA),
    { "CPX",  2, OPERAND_PLAIN, cpx_dir, cpx_dir_timing, PHI2_END_AT(5) },
    { "HCF*", 2, OPERAND_PLAIN, hcf_direct, hcf_direct_timing, 0 },
    { "LDS",  2, OPERAND_PLAIN, ld16_dir, ld16_dir_timing, PHI2_END_AT(5) },
    { "STS",  2, OPERAND_PLAIN, st16_dir, st16_dir_timing, PHI2_END_AT(6) },
    /* A0–AF */
    ALU_IDX(SUBA), ALU_IDX(CMPA), ALU_IDX(SBCA), ALU_IDX(SUBA*),
    ALU_IDX(ANDA), ALU_IDX(BITA), ALU_IDX(LDAA),
    { "STAA", 2, OPERAND_INDEXED, st_idx, st_idx_timing, PHI2_END_AT(7) },
    ALU_IDX(EORA), ALU_IDX(ADCA), ALU_IDX(ORAA), ALU_IDX(ADDA),
    { "CPX",  2, OPERAND_INDEXED, cpx_idx, cpx_idx_timing, PHI2_END_AT(7) },
    { "JSR",  2, OPERAND_INDEXED, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDS",  2, OPERAND_INDEXED, ld16_idx, ld16_idx_timing, PHI2_END_AT(7) },
    { "STS",  2, OPERAND_INDEXED, st16_idx, st16_idx_timing, PHI2_END_AT(8) },
    /* B0–BF */
    ALU_EXT(SUBA), ALU_EXT(CMPA), ALU_EXT(SBCA), ALU_EXT(SUBA*),
    ALU_EXT(ANDA), ALU_EXT(BITA), ALU_EXT(LDAA),
    { "STAA", 3, OPERAND_PLAIN, st_ext, st_ext_timing, PHI2_END_AT(6) },
    ALU_EXT(EORA), ALU_EXT(ADCA), ALU_EXT(ORAA), ALU_EXT(ADDA),
    { "CPX",  3, OPERAND_PLAIN, cpx_ext, cpx_ext_timing, PHI2_END_AT(6) },
    { "JSR",  3, OPERAND_PLAIN, jsr_ext, jsr_ext_timing, PHI2_END_AT(10) },
    { "LDS",  3, OPERAND_PLAIN, ld16_ext, ld16_ext_timing, PHI2_END_AT(6) },
    { "STS",  3, OPERAND_PLAIN, st16_ext, st16_ext_timing, PHI2_END_AT(7) },
    /* C0–CF */
    ALU_IMM(SUBB), ALU_IMM(CMPB), ALU_IMM(SBCB), ALU_IMM(SUBB*),
    ALU_IMM(ANDB), ALU_IMM(BITB), ALU_IMM(LDAB),
    { "STAB*", 3, OPERAND_STORE_IMMEDIATE, st_imm, st_imm_timing, PHI2_END_AT(4) },
    ALU_IMM(EORB), ALU_IMM(ADCB), ALU_IMM(ORAB), ALU_IMM(ADDB),
    { "CPX*",  3, OPERAND_IMMEDIATE, cpx_imm, cpx_imm_timing, PHI2_END_AT(4) },
    { "BSR*",  2, OPERAND_RELATIVE, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDX",  3, OPERAND_IMMEDIATE, ldx_imm, ldx_imm_timing, PHI2_END_AT(4) },
    { "STX*",  4, OPERAND_STORE_IMMEDIATE, st16_imm, st16_imm_timing, PHI2_END_AT(5) },
    /* D0–DF */
    ALU_DIR(SUBB), ALU_DIR(CMPB), ALU_DIR(SBCB), ALU_DIR(SUBB*),
    ALU_DIR(ANDB), ALU_DIR(BITB), ALU_DIR(LDAB),
    { "STAB", 2, OPERAND_PLAIN, st_dir, st_dir_timing, PHI2_END_AT(5) },
    ALU_DIR(EORB), ALU_DIR(ADCB), ALU_DIR(ORAB), ALU_DIR(ADDB),
    { "CPX*",  2, OPERAND_PLAIN, cpx_dir, cpx_dir_timing, PHI2_END_AT(5) },
    { "HCF*", 2, OPERAND_PLAIN, hcf_direct, hcf_direct_timing, 0 },
    { "LDX",  2, OPERAND_PLAIN, ld16_dir, ld16_dir_timing, PHI2_END_AT(5) },
    { "STX",  2, OPERAND_PLAIN, st16_dir, st16_dir_timing, PHI2_END_AT(6) },
    /* E0–EF */
    ALU_IDX(SUBB), ALU_IDX(CMPB), ALU_IDX(SBCB), ALU_IDX(SUBB*),
    ALU_IDX(ANDB), ALU_IDX(BITB), ALU_IDX(LDAB),
    { "STAB", 2, OPERAND_INDEXED, st_idx, st_idx_timing, PHI2_END_AT(7) },
    ALU_IDX(EORB), ALU_IDX(ADCB), ALU_IDX(ORAB), ALU_IDX(ADDB),
    { "CPX*",  2, OPERAND_INDEXED, cpx_idx, cpx_idx_timing, PHI2_END_AT(7) },
    { "JSR*",  2, OPERAND_INDEXED, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDX",  2, OPERAND_INDEXED, ld16_idx, ld16_idx_timing, PHI2_END_AT(7) },
    { "STX",  2, OPERAND_INDEXED, st16_idx, st16_idx_timing, PHI2_END_AT(8) },
    /* F0–FF */
    ALU_EXT(SUBB), ALU_EXT(CMPB), ALU_EXT(SBCB), ALU_EXT(SUBB*),
    ALU_EXT(ANDB), ALU_EXT(BITB), ALU_EXT(LDAB),
    { "STAB", 3, OPERAND_PLAIN, st_ext, st_ext_timing, PHI2_END_AT(6) },
    ALU_EXT(EORB), ALU_EXT(ADCB), ALU_EXT(ORAB), ALU_EXT(ADDB),
    { "CPX*",  3, OPERAND_PLAIN, cpx_ext, cpx_ext_timing, PHI2_END_AT(6) },
    { "JSR*",  3, OPERAND_PLAIN, jsr_ext, jsr_ext_timing, PHI2_END_AT(10) },
    { "LDX",  3, OPERAND_PLAIN, ld16_ext, ld16_ext_timing, PHI2_END_AT(6) },
    { "STX",  3, OPERAND_PLAIN, st16_ext, st16_ext_timing, PHI2_END_AT(7) },
};

static const Instruction mb8861_instructions[256] = {
    /* 00–0F */
    { "NOP*", 1, OPERAND_PLAIN, nop, nop_timing, PHI2_END_AT(3) },
    { "NOP",  1, OPERAND_PLAIN, nop, nop_timing, PHI2_END_AT(3) },
    {0},
    {0},
    {0}, {0},
    { "TAP",  1, OPERAND_PLAIN, tap, tap_timing, PHI2_END_AT(3) },
    { "TPA",  1, OPERAND_PLAIN, tpa, tpa_timing, PHI2_END_AT(3) },
    { "INX",  1, OPERAND_PLAIN, inx_dex, inx_dex_timing, PHI2_END_AT(5) },
    { "DEX",  1, OPERAND_PLAIN, inx_dex, inx_dex_timing, PHI2_END_AT(5) },
    { "CLV",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEV",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "CLC",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEC",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "CLI",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    { "SEI",  1, OPERAND_PLAIN, set_clear_flag, set_clear_flag_timing, PHI2_END_AT(3) },
    /* 10–1F */
    { "SBA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    { "CBA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    {0}, {0},
    { "NBA*", 1, OPERAND_PLAIN, nba, nba_timing, PHI2_END_AT(3) },
    {0},
    { "TAB",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    { "TBA",  1, OPERAND_PLAIN, tab_tba, tab_tba_timing, PHI2_END_AT(3) },
    {0},
    { "DAA",  1, OPERAND_PLAIN, daa, daa_timing, PHI2_END_AT(3) },
    {0},
    { "ABA",  1, OPERAND_PLAIN, aba_sba_cba, aba_sba_cba_timing, PHI2_END_AT(3) },
    {0}, {0}, {0}, {0},
    /* 20–2F */
    { "BRA",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    {0},
    { "BHI",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BCC",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BCS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BNE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BEQ",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BVC",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BVS",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BPL",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BMI",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BGE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLT",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BGT",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    { "BLE",  2, OPERAND_RELATIVE, branch, branch_timing, PHI2_END_AT(5) },
    /* 30–3F */
    { "TSX",  1, OPERAND_PLAIN, tsx_txs, tsx_txs_timing, PHI2_END_AT(5) },
    { "INS",  1, OPERAND_PLAIN, ins_des, ins_des_timing, PHI2_END_AT(5) },
    { "PULA", 1, OPERAND_PLAIN, pull_acc, pull_acc_timing, PHI2_END_AT(5) },
    { "PULB", 1, OPERAND_PLAIN, pull_acc, pull_acc_timing, PHI2_END_AT(5) },
    { "DES",  1, OPERAND_PLAIN, ins_des, ins_des_timing, PHI2_END_AT(5) },
    { "TXS",  1, OPERAND_PLAIN, tsx_txs, tsx_txs_timing, PHI2_END_AT(5) },
    { "PSHA", 1, OPERAND_PLAIN, push_acc, push_acc_timing, PHI2_END_AT(5) },
    { "PSHB", 1, OPERAND_PLAIN, push_acc, push_acc_timing, PHI2_END_AT(5) },
    {0},
    { "RTS",  1, OPERAND_PLAIN, rts, rts_timing, PHI2_END_AT(6) },
    {0},
    { "RTI",  1, OPERAND_PLAIN, rti, rti_timing, PHI2_END_AT(11) },
    {0}, {0},
    { "WAI",  1, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
    { "SWI",  1, OPERAND_PLAIN, interrupt_entry, interrupt_entry_timing, 0 },
    /* 40–4F */
    UNARY_ACC(NEGA), {0}, {0}, UNARY_ACC(COMA),
    UNARY_ACC(LSRA), {0}, UNARY_ACC(RORA), UNARY_ACC(ASRA),
    UNARY_ACC(ASLA), UNARY_ACC(ROLA), UNARY_ACC(DECA), {0},
    { "INCA", 1, OPERAND_PLAIN, inca, inca_timing, PHI2_END_AT(3) },
    UNARY_ACC(TSTA), {0}, UNARY_ACC(CLRA),
    /* 50–5F */
    UNARY_ACC(NEGB), {0}, {0}, UNARY_ACC(COMB),
    UNARY_ACC(LSRB), {0}, UNARY_ACC(RORB), UNARY_ACC(ASRB),
    UNARY_ACC(ASLB), UNARY_ACC(ROLB), UNARY_ACC(DECB), {0},
    UNARY_ACC(INCB), UNARY_ACC(TSTB), {0}, UNARY_ACC(CLRB),
    /* 60–6F */
    UNARY_IDX(NEG), {0}, {0}, UNARY_IDX(COM),
    UNARY_IDX(LSR), {0}, UNARY_IDX(ROR), UNARY_IDX(ASR),
    UNARY_IDX(ASL), UNARY_IDX(ROL), UNARY_IDX(DEC), {0},
    UNARY_IDX(INC), UNARY_IDX(TST),
    { "JMP",  2, OPERAND_INDEXED, jmp_idx, jmp_idx_timing, PHI2_END_AT(5) },
    UNARY_IDX(CLR),
    /* 70–7F */
    UNARY_EXT(NEG),
    { "NIM",  3, OPERAND_MASK_INDEXED, nim, nim_timing, PHI2_END_AT(9) },
    { "OIM",  3, OPERAND_MASK_INDEXED, oim, oim_timing, PHI2_END_AT(9) },
    UNARY_EXT(COM), UNARY_EXT(LSR),
    { "XIM",  3, OPERAND_MASK_INDEXED, xim, xim_timing, PHI2_END_AT(9) },
    UNARY_EXT(ROR), UNARY_EXT(ASR),
    UNARY_EXT(ASL), UNARY_EXT(ROL), UNARY_EXT(DEC),
    { "TMM",  3, OPERAND_MASK_INDEXED, tmm, tmm_timing, PHI2_END_AT(8) },
    UNARY_EXT(INC), UNARY_EXT(TST),
    { "JMP",  3, OPERAND_PLAIN, jmp_ext, jmp_ext_timing, PHI2_END_AT(4) },
    UNARY_EXT(CLR),
    /* 80–8F */
    ALU_IMM(SUBA), ALU_IMM(CMPA), ALU_IMM(SBCA), {0},
    ALU_IMM(ANDA), ALU_IMM(BITA), ALU_IMM(LDAA),
    { "STAA*", 3, OPERAND_STORE_IMMEDIATE, st_imm, st_imm_timing, PHI2_END_AT(4) },
    ALU_IMM(EORA), ALU_IMM(ADCA), ALU_IMM(ORAA), ALU_IMM(ADDA),
    { "CPX",  3, OPERAND_IMMEDIATE, cpx_imm, cpx_imm_timing, PHI2_END_AT(4) },
    { "BSR",  2, OPERAND_RELATIVE, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDS",  3, OPERAND_IMMEDIATE, lds_imm, lds_imm_timing, PHI2_END_AT(4) },
    { "STS*",  4, OPERAND_STORE_IMMEDIATE, st16_imm, st16_imm_timing, PHI2_END_AT(5) },
    /* 90–9F */
    ALU_DIR(SUBA), ALU_DIR(CMPA), ALU_DIR(SBCA), {0},
    ALU_DIR(ANDA), ALU_DIR(BITA), ALU_DIR(LDAA),
    { "STAA", 2, OPERAND_PLAIN, st_dir, st_dir_timing, PHI2_END_AT(5) },
    ALU_DIR(EORA), ALU_DIR(ADCA), ALU_DIR(ORAA), ALU_DIR(ADDA),
    { "CPX",  2, OPERAND_PLAIN, cpx_dir, cpx_dir_timing, PHI2_END_AT(5) },
    {0},
    { "LDS",  2, OPERAND_PLAIN, ld16_dir, ld16_dir_timing, PHI2_END_AT(5) },
    { "STS",  2, OPERAND_PLAIN, st16_dir, st16_dir_timing, PHI2_END_AT(6) },
    /* A0–AF */
    ALU_IDX(SUBA), ALU_IDX(CMPA), ALU_IDX(SBCA), {0},
    ALU_IDX(ANDA), ALU_IDX(BITA), ALU_IDX(LDAA),
    { "STAA", 2, OPERAND_INDEXED, st_idx, st_idx_timing, PHI2_END_AT(7) },
    ALU_IDX(EORA), ALU_IDX(ADCA), ALU_IDX(ORAA), ALU_IDX(ADDA),
    { "CPX",  2, OPERAND_INDEXED, cpx_idx, cpx_idx_timing, PHI2_END_AT(7) },
    { "JSR",  2, OPERAND_INDEXED, bsr_jsr_idx, bsr_jsr_idx_timing, PHI2_END_AT(9) },
    { "LDS",  2, OPERAND_INDEXED, ld16_idx, ld16_idx_timing, PHI2_END_AT(7) },
    { "STS",  2, OPERAND_INDEXED, st16_idx, st16_idx_timing, PHI2_END_AT(8) },
    /* B0–BF */
    ALU_EXT(SUBA), ALU_EXT(CMPA), ALU_EXT(SBCA), {0},
    ALU_EXT(ANDA), ALU_EXT(BITA), ALU_EXT(LDAA),
    { "STAA", 3, OPERAND_PLAIN, st_ext, st_ext_timing, PHI2_END_AT(6) },
    ALU_EXT(EORA), ALU_EXT(ADCA), ALU_EXT(ORAA), ALU_EXT(ADDA),
    { "CPX",  3, OPERAND_PLAIN, cpx_ext, cpx_ext_timing, PHI2_END_AT(6) },
    { "JSR",  3, OPERAND_PLAIN, jsr_ext, jsr_ext_timing, PHI2_END_AT(10) },
    { "LDS",  3, OPERAND_PLAIN, ld16_ext, ld16_ext_timing, PHI2_END_AT(6) },
    { "STS",  3, OPERAND_PLAIN, st16_ext, st16_ext_timing, PHI2_END_AT(7) },
    /* C0–CF */
    ALU_IMM(SUBB), ALU_IMM(CMPB), ALU_IMM(SBCB), {0},
    ALU_IMM(ANDB), ALU_IMM(BITB), ALU_IMM(LDAB),
    { "STAB*", 3, OPERAND_STORE_IMMEDIATE, st_imm, st_imm_timing, PHI2_END_AT(4) },
    ALU_IMM(EORB), ALU_IMM(ADCB), ALU_IMM(ORAB), ALU_IMM(ADDB),
    {0}, {0}, { "LDX",  3, OPERAND_IMMEDIATE, ldx_imm, ldx_imm_timing, PHI2_END_AT(4) },
    { "STX*",  4, OPERAND_STORE_IMMEDIATE, st16_imm, st16_imm_timing, PHI2_END_AT(5) },
    /* D0–DF */
    ALU_DIR(SUBB), ALU_DIR(CMPB), ALU_DIR(SBCB), {0},
    ALU_DIR(ANDB), ALU_DIR(BITB), ALU_DIR(LDAB),
    { "STAB", 2, OPERAND_PLAIN, st_dir, st_dir_timing, PHI2_END_AT(5) },
    ALU_DIR(EORB), ALU_DIR(ADCB), ALU_DIR(ORAB), ALU_DIR(ADDB),
    {0}, {0},
    { "LDX",  2, OPERAND_PLAIN, ld16_dir, ld16_dir_timing, PHI2_END_AT(5) },
    { "STX",  2, OPERAND_PLAIN, st16_dir, st16_dir_timing, PHI2_END_AT(6) },
    /* E0–EF */
    ALU_IDX(SUBB), ALU_IDX(CMPB), ALU_IDX(SBCB), {0},
    ALU_IDX(ANDB), ALU_IDX(BITB), ALU_IDX(LDAB),
    { "STAB", 2, OPERAND_INDEXED, st_idx, st_idx_timing, PHI2_END_AT(7) },
    ALU_IDX(EORB), ALU_IDX(ADCB), ALU_IDX(ORAB), ALU_IDX(ADDB),
    { "ADX",  2, OPERAND_IMMEDIATE, adx_imm, adx_imm_timing, PHI2_END_AT(5) }, {0},
    { "LDX",  2, OPERAND_INDEXED, ld16_idx, ld16_idx_timing, PHI2_END_AT(7) },
    { "STX",  2, OPERAND_INDEXED, st16_idx, st16_idx_timing, PHI2_END_AT(8) },
    /* F0–FF */
    ALU_EXT(SUBB), ALU_EXT(CMPB), ALU_EXT(SBCB), {0},
    ALU_EXT(ANDB), ALU_EXT(BITB), ALU_EXT(LDAB),
    { "STAB", 3, OPERAND_PLAIN, st_ext, st_ext_timing, PHI2_END_AT(6) },
    ALU_EXT(EORB), ALU_EXT(ADCB), ALU_EXT(ORAB), ALU_EXT(ADDB),
    { "ADX",  3, OPERAND_PLAIN, adx_ext, adx_ext_timing, PHI2_END_AT(8) }, {0},
    { "LDX",  3, OPERAND_PLAIN, ld16_ext, ld16_ext_timing, PHI2_END_AT(6) },
    { "STX",  3, OPERAND_PLAIN, st16_ext, st16_ext_timing, PHI2_END_AT(7) },
};

static void reserve_instruction(Cpu *c, unsigned tick, const Instruction *insn)
{
    const uint8_t *timing = insn->timing;
    assert(insn->next_fetch < PHASE_PLAN_SIZE);
    if (insn->next_fetch)
        c->plan[(tick + insn->next_fetch) & (PHASE_PLAN_SIZE - 1)].fetch = true;

    for (unsigned i = 0; timing[i] != 0; i++) {
        unsigned delay = timing[i];
        assert(delay < PHASE_PLAN_SIZE);
        reserve_job(c, tick + delay, delay);
    }
}

static void reserve_vector(Machine *m, Slot *s)
{
    static const Instruction vector = {
        NULL, 0, OPERAND_PLAIN, interrupt_vector, interrupt_vector_timing, PHI2_END_AT(5)
    };
    s->step = interrupt_vector;
    reserve_instruction(&m->cpu, (unsigned)m->cycle * 2 + 1, &vector);
}

static inline void run_phase_jobs(Machine *m, PhasePlan *plan)
{
    unsigned first = plan->jobs[0];
    if (!first)
        return;

    unsigned second = plan->jobs[1];
    plan->jobs[0] = 0;
    plan->jobs[1] = 0;

    Slot *s = &m->cpu.slots[first & 1];
    s->step(m, s, first >> 1);
    if (second) {
        s = &m->cpu.slots[second & 1];
        s->step(m, s, second >> 1);
    }
}

static void trace_instruction(Machine *m, const Slot *s)
{
    Trace *t = &m->trace;
    if (!t->insn_pending || s->size != s->insn->size)
        return;

    char text[16], flags[7];
    const char *name = s->insn->name;
    if (s->insn->operand == OPERAND_RELATIVE)
        snprintf(text, sizeof text, "%s $%04X", name,
                 (unsigned)branch_target((uint16_t)(t->insn_addr + s->size),
                                         s->bytes[1]));
    else if (s->insn->operand == OPERAND_INDEXED)
        snprintf(text, sizeof text, "%s $%02X,X", name, (unsigned)s->bytes[1]);
    else if (s->insn->operand == OPERAND_MASK_INDEXED)
        snprintf(text, sizeof text, "%s #$%02X,$%02X,X", name,
                 (unsigned)s->bytes[1], (unsigned)s->bytes[2]);
    else if (s->insn->operand == OPERAND_STORE_IMMEDIATE)
        snprintf(text, sizeof text, "%s #$%02X", name, (unsigned)s->bytes[1]);
    else if (s->size == 3)
        snprintf(text, sizeof text, "%s %s$%02X%02X", name,
                 s->insn->operand == OPERAND_IMMEDIATE ? "#" : "",
                 (unsigned)s->bytes[1], (unsigned)s->bytes[2]);
    else if (s->size == 2)
        snprintf(text, sizeof text, "%s %s$%02X", name,
                 s->insn->operand == OPERAND_IMMEDIATE ? "#" : "", (unsigned)s->bytes[1]);
    else
        snprintf(text, sizeof text, "%s", name);

    const Registers *r = &t->insn;
    format_ccr(flags, r->cc);
    fprintf(stderr, "%04X  ", (unsigned)t->insn_addr);
    for (unsigned i = 0; i < sizeof s->bytes; i++) {
        if (t->unknown_bytes & (1u << i))
            fprintf(stderr, "?? ");
        else if (i < s->size)
            fprintf(stderr, "%02X ", (unsigned)s->bytes[i]);
        else
            fprintf(stderr, "   ");
    }
    fprintf(stderr, " %-12s %02X %02X %04X %04X |%s|\n", text, (unsigned)r->a,
           (unsigned)r->b, (unsigned)r->ix, (unsigned)r->sp, flags);
    t->insn_pending = false;
    t->unknown_bytes = 0;
}

/* Minimum execution level by opcode, one row per high nibble. */
static const char opcode_levels[] =
    "3133331111111111"
    "1133231131313333"
    "1311111111111111"
    "1111111131314411"
    "1331131111131131"
    "1331131111131131"
    "1331131111131111"
    "1331131111131111"
    "1113111211111112"
    "1113111111111411"
    "1113111111111111"
    "1113111111111111"
    "1113111211113312"
    "1113111111113411"
    "1113111111113311"
    "1113111111113311";

static bool invalid_opcode(Machine *m, uint16_t addr, uint8_t opcode, const Instruction *insn)
{
    char flags[7];
    format_ccr(flags, m->cpu.r.cc);
    fprintf(stderr, "%04X  %02X           %-12s %02X %02X %04X %04X |%s|  ",
            (unsigned)addr, (unsigned)opcode, insn->name ? insn->name : "?",
            (unsigned)m->cpu.r.a, (unsigned)m->cpu.r.b, (unsigned)m->cpu.r.ix,
            (unsigned)m->cpu.r.sp, flags);
    if ((unsigned)(opcode_levels[opcode] - '0') > m->level)
        fprintf(stderr, "disabled at level %u\n", m->level);
    else
        fputs("unsupported opcode\n", stderr);
    m->status = opcode ? opcode : 1;
    return false;
}

static inline bool run_cycle(Machine *m, bool trace)
{
    Cpu *c = &m->cpu;
    Trace *t = &m->trace;
    m->cycle++;
    unsigned tick = (unsigned)m->cycle * 2;
    PhasePlan *phi1 = &c->plan[tick & (PHASE_PLAN_SIZE - 1)];
    PhasePlan *phi2 = &c->plan[(tick + 1) & (PHASE_PLAN_SIZE - 1)];

    begin_phase(m, PHI1, trace);
    run_phase_jobs(m, phi1);
    if (trace)
        trace_phase(m);

    Slot *current = &c->slots[c->current];
    if (trace && phi1->trace_start) {
        phi1->trace_start = false;
        t->insn = c->r;
        t->insn_pending = true;
        trace_instruction(m, current);
    }

    begin_phase(m, PHI2_END, trace);
    bool nmi_before_phi2 = c->nmi_pending;
    bool nmi_edge = c->nmi_low && !c->nmi_sample;
    c->nmi_sample = c->nmi_low;
    if (!phi2->fetch)
        c->nmi_pending |= nmi_edge;
    if (phi2->fetch) {
        phi2->fetch = false;
        uint16_t addr = c->fetch_addr;
        uint8_t opcode = bus_read8(m, addr);
        if (trace)
            t->fetch = true;
        bool take_nmi = c->nmi_pending;
        bool interrupted_fetch = take_nmi || c->irq_sample;
        c->r.pc = interrupted_fetch ? addr : (uint16_t)(addr + 1);
        run_phase_jobs(m, phi2);
        if (trace)
            trace_phase(m);
        const Instruction *insn = &c->instructions[opcode];
        if (interrupted_fetch) {
            insn = &hardware_interrupt[take_nmi];
            c->nmi_pending = false;
        }
        c->nmi_pending |= nmi_edge;
        if (!insn->step)
            return invalid_opcode(m, addr, opcode, insn);

        /* Reset reads the vector in cycles 1 and 2. */
        m->insn_cycle = m->cycle - 3;
        c->current ^= 1;
        Slot *s = &c->slots[c->current];
        assert(!s->active);
        *s = (Slot){
            .step = insn->step, .insn = insn, .active = true,
            .bytes = { opcode }, .size = interrupted_fetch ? 0 : 1
        };
        if (interrupted_fetch)
            s->address = take_nmi ? 0xfffc : 0xfff8;
        else if (opcode == 0x3f)
            s->address = 0xfffa;
        reserve_instruction(c, tick + 1, insn);
        if (trace && t->mode == TRACE_INSN) {
            t->insn_addr = addr;
            c->plan[(tick + 2) & (PHASE_PLAN_SIZE - 1)].trace_start = true;
        }
    } else {
        run_phase_jobs(m, phi2);
        if (trace) {
            trace_instruction(m, current);
            trace_phase(m);
        }
    }
    if (c->waiting && (nmi_before_phi2 || c->irq_sample)) {
        current->address = nmi_before_phi2 ? 0xfffc : 0xfff8;
        c->nmi_pending = nmi_edge;
        c->waiting = false;
        reserve_vector(m, current);
    }
    c->irq_sample = c->irq_low && !(c->r.cc & I);
    return true;
}

static inline bool service_devices(Machine *m)
{
    if (m->cycle >= m->acia.due) {
        if (!acia_service(&m->acia, m->cycle)) {
            perror("ACIA");
            m->status = 1;
            return false;
        }
        m->cpu.irq_low = (acia_status(&m->acia) & 0x80) != 0;
    }
    if (m->cycle >= m->mikbug.tty.tx_sample && !mikbug_sample(&m->mikbug)) {
        perror("MIKBUG terminal");
        m->status = 1;
        return false;
    }
    if (interrupted) {
        m->status = 128 + interrupted;
        return false;
    }
    return true;
}

static inline bool run(Machine *m, bool trace)
{
    while (!m->stopped) {
        if (!service_devices(m))
            return false;
        if (!run_cycle(m, trace))
            return false;
    }
    return true;
}

/* These instructions already have a sequencer for stacking, waiting and
   reading the vector. Stop before the next opcode fetch. */
static bool run_special(Machine *m, Slot slot, bool trace)
{
    Cpu *c = &m->cpu;
    c->slots[c->current] = slot;
    reserve_instruction(c, (unsigned)m->cycle * 2 + 1, slot.insn);
    while (!m->stopped) {
        PhasePlan *next = &c->plan[((unsigned)m->cycle * 2 + 3) & (PHASE_PLAN_SIZE - 1)];
        if (next->fetch) {
            next->fetch = false;
            break;
        }
        if (!service_devices(m) || !run_cycle(m, trace))
            return false;
    }
    m->cycle++;
    return true;
}

static inline bool run_fast(Machine *m, bool trace, bool devices)
{
    Cpu *c = &m->cpu;
    void (*steps[256])(Machine *, Slot *) = {0};
    for (unsigned i = 0; i < 256; i++)
        for (unsigned j = 0; j < sizeof fast_handlers / sizeof fast_handlers[0]; j++)
            if (c->instructions[i].next_fetch &&
                c->instructions[i].step == fast_handlers[j].step) {
                steps[i] = fast_handlers[j].fast;
                break;
            }

    m->cycle++;
    while (!m->stopped) {
        if (devices) {
            if (!service_devices(m))
                return false;
        } else if (interrupted) {
            m->status = 128 + interrupted;
            return false;
        }
        uint16_t addr = c->fetch_addr;
        bool nmi = c->nmi_pending || (c->nmi_low && !c->nmi_sample);
        c->nmi_sample = c->nmi_low;
        bool irq = c->irq_low && !(c->r.cc & I);
        uint8_t op = bus_read8(m, addr);
        const Instruction *insn = &c->instructions[op];
        void (*step)(Machine *, Slot *) = steps[op];
        Slot slot = { .insn = insn, .active = true,
                      .size = 1, .bytes = { op } };
        if (irq || nmi) {
            insn = &hardware_interrupt[nmi];
            slot.insn = insn;
            step = NULL;
            slot.address = nmi ? 0xfffc : 0xfff8;
            slot.size = 0;
            c->nmi_pending = false;
            c->r.pc = addr;
        } else {
            c->r.pc = addr + 1;
            if (!step && !insn->step)
                return invalid_opcode(m, addr, op, insn);
            if (!step && op == 0x3f)
                slot.address = 0xfffa;
        }
        m->insn_cycle = m->cycle - 3;
        if (trace) {
            m->trace.insn_addr = addr;
            m->trace.insn = c->r;
            m->trace.insn_pending = true;
        }
        if (step) {
            step(m, &slot);
            m->cycle += insn->next_fetch / 2;
            if (trace)
                trace_instruction(m, &slot);
        } else {
            slot.step = insn->step;
            if (!run_special(m, slot, trace))
                return false;
        }
    }
    return true;
}

static bool load_bin(Machine *m, FILE *file, const char *name)
{
    size_t size = fread(m->memory, 1, sizeof m->memory, file);
    int extra = fgetc(file);
    if (ferror(file) || size < 2 || extra != EOF) {
        fprintf(stderr, "%s: expected a readable BIN of 2–65536 bytes\n", name);
        return false;
    }

    size_t base = sizeof m->memory - size;
    memmove(m->memory + base, m->memory, size);
    memset(m->memory, 0, base);
    m->rom_base = base;
    return true;
}

static bool load_emu6800_bin(Machine *m, FILE *file, const char *name)
{
    size_t size = fread(m->memory, 1, 0xfd00, file);
    if (ferror(file) || size < 4) {
        fprintf(stderr, "%s: expected a readable emu6800 BIN\n", name);
        return false;
    }

    /* Monitor entry points supplied by emu6800-mikbug. */
    static const uint8_t inch[] = { 0xf6, 0xfe, 0xfe, 0x39 };
    static const uint8_t polcat[] = { 0x0c, 0x7d, 0xfe, 0xfd, 0x27, 0x01, 0x0d, 0x39 };
    static const uint8_t outch[] = { 0x36, 0x84, 0x7f, 0xb7, 0xfe, 0xfe, 0x32, 0x39 };
    static const uint8_t ineee[] = { 0xb6, 0xfe, 0xfe, 0xb7, 0xfe, 0xfe, 0x39 };
    static const uint8_t outeee[] = { 0xb7, 0xfe, 0xfe, 0x39 };
    static const uint8_t exit_monitor[] = { 0xb7, 0xfe, 0xff, 0x3f };
    memcpy(m->memory + 0xff00, inch, sizeof inch);
    memcpy(m->memory + 0xff24, polcat, sizeof polcat);
    memcpy(m->memory + 0xff81, outch, sizeof outch);
    memcpy(m->memory + 0xe1ac, ineee, sizeof ineee);
    memcpy(m->memory + 0xe1d1, outeee, sizeof outeee);
    memcpy(m->memory + 0xe0d0, exit_monitor, sizeof exit_monitor);
    memcpy(m->memory + 0xe0e3, exit_monitor, sizeof exit_monitor);
    m->memory[0xfffe] = 0x01;
    m->memory[0xffff] = 0x00;
    return true;
}

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

static int hex_byte(const char *s)
{
    int hi = hex_digit(s[0]);
    int lo = hex_digit(s[1]);
    if (hi < 0 || lo < 0)
        return -1;
    return 16 * hi + lo;
}

static const char *parse_s19(const char *line, size_t length, uint8_t record[256])
{
    if (length < 10 || line[0] != 'S')
        return "invalid S-record";

    int count = hex_byte(line + 2);
    if (count < 3 || length != 4 + 2 * (size_t)count)
        return "invalid S-record byte count";

    unsigned sum = 0;
    for (int i = 0; i <= count; i++) {
        int value = hex_byte(line + 2 + 2 * i);
        if (value < 0)
            return "invalid hexadecimal byte";
        record[i] = (uint8_t)value;
        sum += (unsigned)value;
    }
    if ((sum & 0xff) != 0xff)
        return "bad S-record checksum";
    return NULL;
}

static bool load_s19(Machine *m, FILE *file, const char *name, bool vector[2])
{
    char line[4 + 2 * 255 + 3];  /* Record, CRLF and NUL */
    unsigned long line_number = 0, records = 0;
    bool ended = false;

    while (fgets(line, sizeof line, file) != NULL) {
        line_number++;
        size_t length = strlen(line);
        if (length && line[length - 1] == '\n')
            length--;
        if (length && line[length - 1] == '\r')
            length--;
        if (length == 0)
            continue;

        uint8_t record[256];
        const char *error;
        if (ended)
            error = "record after S9";
        else if (length == 2 && line[0] == 'S' && line[1] == '9') {
            ended = true;
            continue;
        } else
            error = parse_s19(line, length, record);
        if (error != NULL) {
            fprintf(stderr, "%s:%lu: %s\n", name, line_number, error);
            return false;
        }

        unsigned addr = ((unsigned)record[1] << 8) | record[2];
        size_t size = record[0] - 3;
        switch (line[1]) {
        case '0':
            break;
        case '1':
            if (size > sizeof m->memory - addr)
                error = "S1 data crosses $FFFF";
            else {
                memcpy(m->memory + addr, record + 3, size);
                for (unsigned i = 0; i < 2; i++)
                    if (addr <= 0xfffe + i && 0xfffe + i < addr + size)
                        vector[i] = true;
                records++;
            }
            break;
        case '5':
            if (size != 0 || addr != records)
                error = "invalid S5 record count";
            break;
        case '9':
            if (size != 0)
                error = "invalid S9 record";
            else
                ended = true;
            break;
        default:
            error = "unsupported S-record type";
            break;
        }
        if (error != NULL) {
            fprintf(stderr, "%s:%lu: %s\n", name, line_number, error);
            return false;
        }
    }

    if (ferror(file)) {
        perror(name);
        return false;
    }
    return true;
}

static bool load_images(Machine *m, int count, char **names)
{
    bool vector[2] = {false, false};
    m->rom_base = sizeof m->memory;
    for (int i = 0; i < count; i++) {
        const char *name = names[i];
        const char *ext = strrchr(name, '.');
        bool s19 = !m->emu6800 && ext && (strcmp(ext, ".s19") == 0 || strcmp(ext, ".S19") == 0);
        if (!s19 && count > 1) {
            fprintf(stderr, "%s: multiple inputs must all be S19 files\n", name);
            return false;
        }
        FILE *file = fopen(name, "rb");
        if (file == NULL) {
            perror(name);
            return false;
        }
        bool ok;
        if (m->emu6800)
            ok = load_emu6800_bin(m, file, name);
        else if (s19)
            ok = load_s19(m, file, name, vector);
        else
            ok = load_bin(m, file, name);
        fclose(file);
        if (!s19 || !ok)
            return ok;
    }
    if (!vector[0] || !vector[1]) {
        fprintf(stderr, "missing reset vector at $FFFE/$FFFF\n");
        return false;
    }
    return true;
}

static bool trace_mode(const char *arg, TraceMode *mode)
{
    if (strcmp(arg, "--trace") == 0 || strcmp(arg, "--trace=insn") == 0)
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
    Acia *a = &m.acia;
    m.pia_base = 65536;
    int memio = -1;
    bool phase = false;
    bool local_echo = false;
    enum { AUTO, ACIA, PIA } console = AUTO;
    a->cpu_hz = 1000000;
    a->clock_hz = 153600;
    a->control = 3;
    a->due = a->input_due = a->rx_due = a->tx_due = UINT64_MAX;
    Instruction instructions[256];
    const Instruction *model = mc6800_instructions;
    m.trace.mode = TRACE_NONE;
    m.level = 1;
    while (argc > 1 && argv[1][0] == '-') {
        if (strcmp(argv[1], "--cpu=mc6800") == 0)
            model = mc6800_instructions;
        else if (strcmp(argv[1], "--cpu=mb8861") == 0)
            model = mb8861_instructions;
        else if (strncmp(argv[1], "--level=", 8) == 0 &&
                 argv[1][8] >= '1' && argv[1][8] <= '4' && !argv[1][9])
            m.level = (unsigned)(argv[1][8] - '0');
        else if (!strncmp(argv[1], "--cpu-clock=", 12)) {
            if (!number(argv[1] + 12, UINT_MAX, &a->cpu_hz) || !a->cpu_hz)
                break;
        } else if (!strncmp(argv[1], "--acia-clock=", 13)) {
            if (!number(argv[1] + 13, UINT_MAX, &a->clock_hz) || !a->clock_hz)
                break;
        } else if (!strncmp(argv[1], "--acia-base=", 12)) {
            if (!number(argv[1] + 12, 0xfffe, &a->base))
                break;
            a->enabled = true;
        } else if (!strncmp(argv[1], "--pia-base=", 11)) {
            if (!number(argv[1] + 11, 0xfffc, &m.pia_base))
                break;
        } else if (!strcmp(argv[1], "--console=acia"))
            console = ACIA;
        else if (!strcmp(argv[1], "--console=pia"))
            console = PIA;
        else if (!strcmp(argv[1], "--phase"))
            phase = true;
        else if (!strcmp(argv[1], "--emu6800"))
            m.emu6800 = true;
        else if (!strcmp(argv[1], "--memio"))
            memio = 1;
        else if (!strcmp(argv[1], "--no-memio"))
            memio = 0;
        else if (!strcmp(argv[1], "--7bit"))
            console_mask = 0x7f;
        else if (!strcmp(argv[1], "--local-echo"))
            local_echo = true;
        else if (!trace_mode(argv[1], &m.trace.mode))
            break;
        argv++;
        argc--;
    }
    if (argc < 2 || argv[1][0] == '-') {
        fprintf(stderr, "usage: sim6800z [--emu6800] [--phase] [--cpu-clock=Hz] [--acia-base=addr] [--acia-clock=Hz] [--pia-base=addr] [--console=acia|pia] [--memio|--no-memio] [--local-echo] [--7bit] [--cpu=mc6800|mb8861] [--level=1|2|3|4] [--trace|--trace=insn|events|phases|none] ROM.bin|FILE.s19 [FILE.s19 ...]\n");
        return 1;
    }
    if (m.emu6800 && (argc != 2 || model != mc6800_instructions ||
                      a->enabled || m.pia_base < 65536 || memio == 0)) {
        fputs("--emu6800 requires one BIN and MC6800 memio\n", stderr);
        return 1;
    }
    memcpy(instructions, model, sizeof instructions);
    for (unsigned i = 0; i < 256; i++) {
        // These are documented MB8861 instructions.
        if (model == mb8861_instructions &&
            (i == 0x71 || i == 0x72 || i == 0x75 || i == 0x7b || i == 0xec || i == 0xfc))
            continue;
        if ((unsigned)(opcode_levels[i] - '0') > m.level)
            instructions[i].step = NULL;
    }
    m.cpu.instructions = instructions;
    if (!load_images(&m, argc - 1, argv + 1))
        return 1;

    bool have_pia = m.pia_base < 65536;
    m.memio = memio < 0 ? !a->enabled && !have_pia : memio != 0;
    if (m.memio && ((a->enabled && a->base <= 0xfeff && a->base + 1 >= 0xfefb) ||
                    (have_pia && m.pia_base <= 0xfeff && m.pia_base + 3 >= 0xfefb))) {
        fputs("device overlaps memio addresses\n", stderr);
        return 1;
    }
    if ((console == ACIA && !a->enabled) || (console == PIA && !have_pia)) {
        fputs("selected console device is absent\n", stderr);
        return 1;
    }
    if (have_pia && a->enabled && a->base < m.pia_base + 4 && m.pia_base < a->base + 2) {
        fputs("ACIA and PIA addresses overlap\n", stderr);
        return 1;
    }
    m.mikbug.tty.connected = have_pia && (console == PIA || !a->enabled);
    m.mikbug.tty.bit_cycles = a->cpu_hz / 300;
    if (!m.mikbug.tty.bit_cycles)
        m.mikbug.tty.bit_cycles = 1;
    m.mikbug.tty.tx_sample = UINT64_MAX;
    m.mikbug.tty.poll_at = 12ULL * m.mikbug.tty.bit_cycles;
    a->console = a->enabled && !m.mikbug.tty.connected;
    if (a->enabled)
        a->page[a->base >> 8] = a->page[(a->base + 1) >> 8] = true;
    memcpy(m.io_page, a->page, sizeof m.io_page);
    if (have_pia)
        m.io_page[m.pia_base >> 8] = m.io_page[(m.pia_base + 3) >> 8] = true;
    if (m.memio)
        m.io_page[0xfe] = true;
    if (a->enabled || have_pia || m.memio) {
        if (!open_tty(local_echo)) {
            perror("stdin");
            return 1;
        }
    }

    if (m.trace.mode == TRACE_INSN)
        fputs("PC    BYTES        INSTRUCTION  A  B  IX   SP   CCR\n", stderr);
    else if (m.trace.mode != TRACE_NONE)
        fputs("CYCLE  PHASE AB   DB RW VMA FETCH PC   ACCA ACCB IX   SP   CCR\n", stderr);

    /* Deterministic power-on register values from the reference model. */
    m.cpu.r.pc = 0xff00;
    m.cpu.r.cc = I;
    if (!m.emu6800)
        m.cpu.r.cc |= Z;
    const bool trace = m.trace.mode != TRACE_NONE;
    m.cycle = 1;
    begin_phase(&m, PHI1, trace);
    trace_phase(&m);
    begin_phase(&m, PHI2_END, trace);
    uint8_t hi = bus_read8(&m, 0xfffe);
    trace_phase(&m);

    m.cycle++;
    begin_phase(&m, PHI1, trace);
    trace_phase(&m);
    begin_phase(&m, PHI2_END, trace);
    uint8_t lo = bus_read8(&m, 0xffff);
    trace_phase(&m);

    request_fetch(&m.cpu, ((uint16_t)hi << 8) | lo);
    if (phase || m.trace.mode == TRACE_EVENTS || m.trace.mode == TRACE_PHASES) {
        m.cpu.plan[((unsigned)m.cycle * 2 + 3) & (PHASE_PLAN_SIZE - 1)].fetch = true;
        if (!run(&m, trace))
            return m.status;
    } else if (a->enabled || have_pia) {
        if (!run_fast(&m, trace, true))
            return m.status;
    } else if (!run_fast(&m, trace, false))
        return m.status;

    if (m.status != 0) {
        fprintf(stderr, "***FAIL %u\n", (unsigned)m.status);
        return 1;
    }
    return 0;
}
