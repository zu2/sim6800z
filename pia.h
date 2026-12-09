/* Parallel ports. The attached circuit supplies the input pin levels. */
typedef struct {
    uint8_t data, direction, control, input;
} PiaPort;

typedef struct {
    PiaPort port[2];
} Pia;

static uint8_t pia_read(Pia *p, unsigned reg)
{
    PiaPort *port = &p->port[reg >> 1];
    if (reg & 1)
        return port->control;
    if (!(port->control & 4))
        return port->direction;
    return (port->data & port->direction) | (port->input & ~port->direction);
}

static void pia_write(Pia *p, unsigned reg, uint8_t value)
{
    PiaPort *port = &p->port[reg >> 1];
    if (reg & 1)
        port->control = value & 0x3f;
    else if (port->control & 4)
        port->data = value;
    else
        port->direction = value;
}
