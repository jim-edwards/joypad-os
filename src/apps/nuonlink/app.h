// app.h - Nuon Link Adapter App Manifest
//
// Plugs into Nuon controller port 1. To the BIOS it is a serial port
// (/dev/tty0); to programs that drive the port themselves it is a raw word
// link; and it logs the bus traffic. Three USB CDC ports:
//   0  tty   bytes of /dev/tty0
//   1  log   bus log and console (h for help)
//   2  link  raw link, big-endian 32-bit words to the player, bytes back

#ifndef APP_NUONLINK_H
#define APP_NUONLINK_H

#define APP_NAME "nuonlink"
#define APP_DESCRIPTION "Nuon serial port, debug link and bus logger"
#define APP_AUTHOR "jim-edwards"

#define REQUIRE_USB_HOST 0
#define REQUIRE_NATIVE_NUON_OUTPUT 1
#define REQUIRE_USB_DEVICE 1
#define REQUIRE_FLASH_SETTINGS 1

#define ROUTING_MODE ROUTING_MODE_SIMPLE

#define BOARD "rpi_pico"
#define UART_DEBUG 1

void app_init(void);
void app_task(void);

#endif // APP_NUONLINK_H
