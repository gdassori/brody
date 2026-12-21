/* The stub of the servo buses: see bus_port.h. */
#include "bus_port.h"

static uint32_t sent[2];

void bus_port_send(int bus, const uint8_t *data, size_t len)
{
    (void)data;
    if (bus == 0 || bus == 1) {
        sent[bus] += (uint32_t)len;
    }
}

size_t bus_port_recv(int bus, uint8_t *out, size_t max)
{
    (void)bus;
    (void)out;
    (void)max;
    return 0;
}

uint32_t bus_port_sent(int bus)
{
    return (bus == 0 || bus == 1) ? sent[bus] : 0;
}
