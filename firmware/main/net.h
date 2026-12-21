#ifndef BRODY_NET_H
#define BRODY_NET_H
/* The network of the firmware. Two implementations, one chosen by the configuration:
 *   net_eth.c   the emulated Ethernet controller of QEMU (CONFIG_BRODY_NET_OPENETH): DHCP from QEMU's user network
 *   net_wifi.c  the Wi-Fi station of the board (the default)
 * brody_net_start returns once the interface is started; the address comes later, from DHCP, and is logged. */
void brody_net_start(void);
#endif
