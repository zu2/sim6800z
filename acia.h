#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

typedef struct {
    unsigned cpu_hz, clock_hz, base;
    bool page[256], enabled, console, full, pending, sending, eof;
    uint8_t control, rx, tx, shift, input[256];
    size_t pos, end;
    uint64_t due, input_due, rx_due, tx_due, rx_rem, tx_rem;
} Acia;

static uint8_t console_mask = 0xff;
static bool regular_input;
static struct termios saved_tty;
static volatile sig_atomic_t interrupted;

static void stop_tty(int sig)
{
    interrupted = sig;
}

static void restore_tty(void)
{
    tcsetattr(STDIN_FILENO, TCSANOW, &saved_tty);
}

static bool open_tty(bool local_echo)
{
    struct stat st;
    regular_input = fstat(STDIN_FILENO, &st) == 0 && S_ISREG(st.st_mode);
    if (!isatty(STDIN_FILENO))
        return true;
    if (tcgetattr(STDIN_FILENO, &saved_tty) < 0)
        return false;
    struct termios tty = saved_tty;
    tty.c_lflag &= ~(ICANON | ECHO);
    if (local_echo)
        tty.c_lflag |= ECHO;
    tty.c_iflag &= ~(ICRNL | INLCR | IGNCR | IXON | IXOFF | ISTRIP);
    if (console_mask == 0x7f)
        tty.c_iflag |= ISTRIP;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    if (atexit(restore_tty) != 0)
        return false;
    signal(SIGINT, stop_tty);
    signal(SIGTERM, stop_tty);
    signal(SIGHUP, stop_tty);
    return tcsetattr(STDIN_FILENO, TCSANOW, &tty) == 0;
}

static bool acia_selected(const Acia *a, uint16_t addr)
{
    return a->page[addr >> 8] && (unsigned)addr - a->base < 2;
}

static void acia_deadline(Acia *a)
{
    a->due = a->input_due;
    if (a->rx_due < a->due) a->due = a->rx_due;
    if (a->tx_due < a->due) a->due = a->tx_due;
}

static uint64_t frame_cycles(const Acia *a, uint64_t *rem)
{
    static const unsigned bits[] = {11, 11, 10, 10, 11, 10, 11, 11};
    static const unsigned div[] = {1, 16, 64};
    uint64_t n = (uint64_t)a->cpu_hz * bits[(a->control >> 2) & 7]
                 * div[a->control & 3] + *rem;
    *rem = n % a->clock_hz;
    return n / a->clock_hz;
}

static uint8_t acia_status(const Acia *a)
{
    if ((a->control & 3) == 3)
        return 0;
    unsigned s = a->full | (!a->pending << 1);
    if ((a->full && (a->control & 0x80)) ||
        (!a->pending && (a->control & 0x60) == 0x20))
        s |= 0x80;
    return s;
}

static void acia_write(Acia *a, unsigned reg, uint8_t v, uint64_t now)
{
    if (!reg) {
        a->control = v;
        if ((v & 3) == 3) {
            a->full = a->sending = a->pending = false;
            a->rx_due = a->tx_due = a->input_due = UINT64_MAX;
            a->rx_rem = a->tx_rem = 0;
        } else {
            if (a->console && !a->eof && a->input_due == UINT64_MAX && a->pos == a->end)
                a->input_due = now + 1;
            if (a->pos < a->end && a->rx_due == UINT64_MAX && !a->full)
                a->rx_due = now + frame_cycles(a, &a->rx_rem);
            if (a->pending && !a->sending && (v & 0x60) != 0x60)
                a->tx_due = now + 1;
        }
    } else if ((a->control & 3) != 3 && !a->pending) {
        a->tx = v;
        a->pending = true;
        if (!a->sending && (a->control & 0x60) != 0x60)
            a->tx_due = now + 1;
    }
    acia_deadline(a);
}

static uint8_t acia_read(Acia *a, unsigned reg, uint64_t now)
{
    if (!reg)
        return acia_status(a);
    a->full = false;
    if ((a->control & 3) != 3 && a->pos < a->end && a->rx_due == UINT64_MAX) {
        a->rx_due = now + 1;
        acia_deadline(a);
    }
    return a->rx;
}

static bool acia_service(Acia *a, uint64_t now)
{
    if (a->input_due <= now) {
        struct pollfd fd = { STDIN_FILENO, POLLIN, 0 };
        int ready = regular_input ? 1 : poll(&fd, 1, 0);
        if (ready < 0 && errno != EINTR)
            return false;
        a->input_due = now + 10000;
        if (ready > 0) {
            ssize_t n = read(fd.fd, a->input, sizeof a->input);
            if (n < 0 && errno != EINTR && errno != EAGAIN)
                return false;
            if (n >= 0) {
                a->eof = n == 0;
                a->pos = 0;
                a->end = (size_t)n;
                a->input_due = UINT64_MAX;
                if (n && a->rx_due == UINT64_MAX)
                    a->rx_due = now + frame_cycles(a, &a->rx_rem);
            }
        }
    }
    if (a->rx_due <= now) {
        a->rx_due = UINT64_MAX;
        if (!a->full && a->pos < a->end) {
            a->rx = a->input[a->pos++] & console_mask;
            if (!(a->control & 0x10)) a->rx &= 0x7f;
            a->full = true;
            if (a->pos == a->end)
                a->input_due = now + 1;
            else
                a->rx_due = now + frame_cycles(a, &a->rx_rem);
        }
    }
    if (a->tx_due <= now) {
        a->tx_due = UINT64_MAX;
        if (a->sending && a->console && (putchar(a->shift & console_mask) == EOF || fflush(stdout) == EOF))
            return false;
        a->sending = false;
        if (a->pending && (a->control & 0x60) != 0x60) {
            a->shift = a->tx;
            if (!(a->control & 0x10)) a->shift &= 0x7f;
            a->pending = false;
            a->sending = true;
            a->tx_due = now + frame_cycles(a, &a->tx_rem);
        }
    }
    acia_deadline(a);
    return true;
}

static bool number(const char *str, unsigned max, unsigned *out)
{
    char *end;
    errno = 0;
    unsigned long n = strtoul(str, &end, 0);
    if (*str == '-' || end == str || *end || errno || n > max)
        return false;
    *out = (unsigned)n;
    return true;
}
