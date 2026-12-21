/* The two servo buses, as the control task sees them. Today a stub: nothing is sent anywhere and nothing ever
 * arrives, so the body gets no answer from any servo (it stays at rest and reports it). The serial driver (UART1 for
 * bus A, UART2 for bus B, half duplex) replaces bus_port.c; this header is the whole of what the rest of main uses. */
#ifndef BRODY_BUS_PORT_H
#define BRODY_BUS_PORT_H

#include <stddef.h>
#include <stdint.h>

/* Send bytes on bus 0 or 1; does not wait. */
void bus_port_send(int bus, const uint8_t *data, size_t len);
/* Take the bytes that have arrived on the bus, at most `max`; returns how many; does not wait. */
size_t bus_port_recv(int bus, uint8_t *out, size_t max);
/* Bytes that were given to bus_port_send since the start (for the log line). */
uint32_t bus_port_sent(int bus);

#endif
