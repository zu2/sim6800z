/* MIKBUG terminal wiring, 300 baud, one stop bit (PB6 low). */
typedef struct {
    unsigned bit_cycles;
    uint64_t timer, rx_start, poll_at, tx_sample;
    uint8_t rx, tx;
    unsigned samples;
    bool connected, eof, error;
} MikbugTty;

typedef struct {
    Pia pia;
    MikbugTty tty;
} MikbugPia;

/* Called at the center of each data bit and then at the stop bit. */
static bool mikbug_sample(MikbugPia *board)
{
    MikbugTty *t = &board->tty;
    PiaPort *pa = &board->pia.port[0];
    bool high = (pa->direction & pa->data & 1) != 0;
    if (t->samples == 9) {
        t->samples = 0;
        t->tx_sample = UINT64_MAX;
        if (high && (putchar(t->tx & console_mask) == EOF || fflush(stdout) == EOF))
            return false;
    } else {
        if (high)
            t->tx |= 1u << (t->samples - 1);
        t->samples++;
        t->tx_sample += t->bit_cycles;
    }
    return true;
}

/* Update the external circuit using the pin levels before this bus access. */
static void mikbug_pins(MikbugTty *t, Pia *p, uint64_t now)
{
    PiaPort *pa = &p->port[0];
    PiaPort *pb = &p->port[1];
    pb->input = now >= t->timer ? 0x80 : 0;
    pa->input = 0x80;
    if (t->rx_start) {
        uint64_t bit = (now - t->rx_start) / t->bit_cycles;
        if (!bit || (bit <= 8 && !(t->rx & (1u << (bit - 1)))))
            pa->input = 0;
        if (bit >= 10)
            t->rx_start = 0;
    }
}

/* Host input is sampled when software reads the receiver pin. */
static void mikbug_receive(MikbugTty *t, Pia *p, uint64_t now)
{
    if (!t->connected || t->eof || now < t->poll_at || t->rx_start || t->samples)
        return;
    t->poll_at = now + 10000;
    struct pollfd fd = { STDIN_FILENO, POLLIN, 0 };
    int ready = regular_input ? 1 : poll(&fd, 1, 0);
    if (ready < 0 && errno != EINTR)
        t->error = true;
    if (ready <= 0)
        return;
    ssize_t n = read(fd.fd, &t->rx, 1);
    if (n == 1) {
        t->rx &= console_mask;
        t->rx_start = now;
        p->port[0].input = 0;
        t->poll_at = now + 11ULL * t->bit_cycles;
    } else if (!n)
        t->eof = true;
    else if (errno != EINTR && errno != EAGAIN)
        t->error = true;
}

static void mikbug_output(MikbugTty *t, const PiaPort *port, unsigned side,
                          unsigned old, uint64_t now)
{
    unsigned pins = port->data & port->direction;
    if (side) {
        if ((old & 1) && !(pins & 1)) {
            unsigned interval = t->bit_cycles;
            if (!(pins & 4))
                interval /= 2;
            t->timer = now + interval;
        }
    } else if (t->connected && !(pins & 1) && (old & 1) && !t->samples) {
        t->tx = 0;
        t->samples = 1;
        t->tx_sample = now + t->bit_cycles + t->bit_cycles / 2;
        t->poll_at = now + 12ULL * t->bit_cycles;
    }
}

static uint8_t mikbug_read(MikbugPia *board, unsigned reg, uint64_t now)
{
    Pia *p = &board->pia;
    mikbug_pins(&board->tty, p, now);
    if (reg == 0 && (p->port[0].control & 4) && (p->port[0].data & 1))
        mikbug_receive(&board->tty, p, now);
    return pia_read(p, reg);
}

static void mikbug_write(MikbugPia *board, unsigned reg, uint8_t value, uint64_t now)
{
    Pia *p = &board->pia;
    PiaPort *port = &p->port[reg >> 1];
    unsigned old = port->direction & port->data;
    mikbug_pins(&board->tty, p, now);
    pia_write(p, reg, value);
    mikbug_output(&board->tty, port, reg >> 1, old, now);
}
