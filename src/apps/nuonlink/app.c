// app.c - Nuon Link Adapter App
//
// Core 1 runs the Polyface device (nuon_link_device.c). Core 0 moves bytes
// between its rings and three USB CDC ports and prints the bus log.

#include "app.h"
#include "core/router/router.h"
#include "core/input_interface.h"
#include "core/output_interface.h"
#include "native/device/nuon/nuon_link_device.h"
#include "tusb.h"
#include "pico/bootrom.h"
#include <stdio.h>
#include <string.h>

#define CDC_TTY  0
#define CDC_LOG  1
#define CDC_LINK 2

const InputInterface** app_get_input_interfaces(uint8_t* count)
{
    *count = 0;
    return NULL;
}

static const OutputInterface* output_interfaces[] = {
    &nuon_link_output_interface,
};

const OutputInterface** app_get_output_interfaces(uint8_t* count)
{
    *count = sizeof(output_interfaces) / sizeof(output_interfaces[0]);
    return output_interfaces;
}

void app_init(void)
{
    printf("[app:nuonlink] Nuon Link Adapter v%s\n", JOYPAD_VERSION);
    router_config_t router_cfg = { .mode = ROUTING_MODE_SIMPLE };
    router_init(&router_cfg);
    tusb_rhport_init_t dev_init = { .role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_AUTO };
    tusb_init(0, &dev_init);
}

// ============================================================================
// Log console
// ============================================================================

static bool verbose;
static int identity = NUONLINK_ID_BOTH;

static void log_puts(const char *s)
{
    if (tud_cdc_n_connected(CDC_LOG))
        tud_cdc_n_write_str(CDC_LOG, s);
}

static const char *uart_reg_name(uint8_t reg, bool write)
{
    static const char *rd[8] = { "RBR", "IER", "IIR", "LCR", "MCR", "LSR", "MSR", "SPR" };
    static const char *wr[8] = { "THR", "IER", "FCR", "LCR", "MCR", "LSR", "MSR", "SPR" };
    return (write ? wr : rd)[reg & 7];
}

static void print_entry(const nuonlink_log_t *e)
{
    char line[128];
    uint32_t w = e->word;
    switch (e->kind) {
    case LOGK_RESET:
        snprintf(line, sizeof line, "%10lu RESET  the bus clock stopped (player off): device state cleared\r\n",
                 (unsigned long)e->time_us);
        break;
    case LOGK_ID:
        snprintf(line, sizeof line, "%10lu ID     0x%04lx (%s)\r\n", (unsigned long)e->time_us,
                 (unsigned long)w, w == 0x3041 ? "BIOS serial driver, /dev/tty0" : "not a serial driver");
        break;
    case LOGK_UART_W:
        snprintf(line, sizeof line, "%10lu UART   %s <- %02lx\r\n", (unsigned long)e->time_us,
                 uart_reg_name(e->arg, true), (unsigned long)((w >> 1) & 0xFF));
        break;
    case LOGK_UART_R:
        snprintf(line, sizeof line, "%10lu UART   %s -> %02lx\r\n", (unsigned long)e->time_us,
                 uart_reg_name(e->arg, false), (unsigned long)(e->answer >> 24));
        break;
    case LOGK_BURST_W:
        if (e->answered)
            snprintf(line, sizeof line, "%10lu BURST  data[%u] %08lx b32=%u, ack %08lx\r\n", (unsigned long)e->time_us,
                     e->arg, (unsigned long)w, e->bit32, (unsigned long)e->answer);
        else
            snprintf(line, sizeof line, "%10lu BURST  data[%u] %08lx b32=%u\r\n", (unsigned long)e->time_us,
                     e->arg, (unsigned long)w, e->bit32);
        break;
    case LOGK_DROP:
        if (e->arg)
            snprintf(line, sizeof line, "%10lu DROP   %u+ log entries lost\r\n", (unsigned long)e->time_us, e->arg);
        else
            snprintf(line, sizeof line, "%10lu BURST  no data words came; next frame %08lx b32=%u\r\n",
                     (unsigned long)e->time_us, (unsigned long)e->word, e->bit32);
        break;
    default:
        snprintf(line, sizeof line,
                 "%10lu %s %08lx b32=%u id=%lu imm=%lu rd=%lu A=%02lx S=%02lx C=%02lx%s%s\r\n",
                 (unsigned long)e->time_us, e->arg ? "FRAME " : "UNKNWN", (unsigned long)w, e->bit32,
                 (unsigned long)(w >> 27), (unsigned long)((w >> 26) & 1), (unsigned long)((w >> 25) & 1),
                 (unsigned long)((w >> 17) & 0xFF), (unsigned long)((w >> 9) & 0x7F),
                 (unsigned long)((w >> 1) & 0xFF), e->answered ? " ->" : "", "");
        if (e->answered) {
            size_t n = strlen(line) - 2;    // before \r\n
            snprintf(line + n, sizeof line - n, " %08lx\r\n", (unsigned long)e->answer);
        }
        break;
    }
    log_puts(line);
}

static void console_command(char c)
{
    char line[160];
    switch (c) {
    case 'v':
        verbose = !verbose;
        nuonlink_set_verbose(verbose);
        log_puts(verbose ? "verbose on: every frame\r\n" : "verbose off\r\n");
        break;
    case 'i':
        identity = identity == NUONLINK_ID_BOTH ? NUONLINK_ID_TTY0
                 : identity == NUONLINK_ID_TTY0 ? NUONLINK_ID_GAMEPAD
                 : identity == NUONLINK_ID_GAMEPAD ? NUONLINK_ID_NONE : NUONLINK_ID_BOTH;
        nuonlink_set_identity(identity);
        log_puts(identity == NUONLINK_ID_BOTH ? "identity: serial port and gamepad\r\n"
                 : identity == NUONLINK_ID_TTY0 ? "identity: serial port 0x3041\r\n"
                 : identity == NUONLINK_ID_GAMEPAD ? "identity: gamepad (A presses A for 0.3 s)\r\n"
                                                   : "identity: none\r\n");
        break;
    case '%':
        // become the serial port and gamepad the BIOS knows as devices 1
        // and 2 (after reflashing the adapter while the player runs)
        identity = NUONLINK_ID_BOTH;
        nuonlink_adopt_both(1, 2);
        log_puts("identity: serial port 1 and gamepad 2, adopted (no enumeration)\r\n");
        break;
    case 'A': case 'X': case 'Y':
        // gamepad identity: tap A (A), Start (X) or the NUON button (Y)
        nuonlink_set_buttons(c == 'A' ? 0x4000 : c == 'X' ? 0x2000 : 0x1000);
        sleep_ms(300);
        nuonlink_set_buttons(0);
        log_puts("button tapped\r\n");
        break;
    case 's': {
        uint32_t f, a, l;
        nuonlink_get_counters(&f, &a, &l);
        snprintf(line, sizeof line, "frames %lu, answered %lu, logged %lu\r\n",
                 (unsigned long)f, (unsigned long)a, (unsigned long)l);
        log_puts(line);
        break;
    }
    case 'p': {
        // Wire check: edges and time spent high on GP2 (DATA) and GP3
        // (CLOCK) over 200 ms. The clock pin should show thousands of edges
        // while the player polls; DATA idles high with a few dips.
        uint32_t edges2 = 0, edges3 = 0, high2 = 0, high3 = 0, n = 0;
        bool l2 = gpio_get(2), l3 = gpio_get(3);
        absolute_time_t end = make_timeout_time_ms(200);
        while (!time_reached(end)) {
            bool v2 = gpio_get(2), v3 = gpio_get(3);
            edges2 += v2 != l2; edges3 += v3 != l3;
            high2 += v2; high3 += v3;
            l2 = v2; l3 = v3; n++;
        }
        snprintf(line, sizeof line,
                 "pins over 200 ms: GP2 %lu edges, high %lu%%; GP3 %lu edges, high %lu%%\r\n",
                 (unsigned long)edges2, (unsigned long)(high2 * 100 / n),
                 (unsigned long)edges3, (unsigned long)(high3 * 100 / n));
        log_puts(line);
        log_puts(edges3 > 100 ? "GP3 has a clock: wiring looks right\r\n"
                 : edges2 > 100 ? "the clock is on GP2: swap the GP2 and GP3 wires\r\n"
                 : "no clock on GP2 or GP3: player off, not polling, or wrong wires\r\n");
        break;
    }
    case 'B':
        log_puts("rebooting to the UF2 bootloader\r\n");
        tud_cdc_n_write_flush(CDC_LOG);
        sleep_ms(50);
        reset_usb_boot(0, 0);
        break;
    case 'r':
        nuonlink_reset_state();
        log_puts("device state reset: the BIOS will enumerate it again\r\n");
        break;
    case 'h': case '?':
        log_puts("nuonlink (send ESC then the key): A/X/Y tap A/Start/NUON, p pin check, s counters,\r\n"
                 "  v verbose log, i identity (never while the player knows the adapter),\r\n"
                 "  r re-enumerate, % adopt IDs 1 and 2 after a reflash, B bootloader\r\n");
        break;
    default:
        break;
    }
}

// ============================================================================
// Task
// ============================================================================

void app_task(void)
{
    int c = getchar_timeout_us(0);
    if (c == 'B') reset_usb_boot(0, 0);

    tud_task();
    if (!tud_ready()) return;

    // tty: UART THR -> PC, PC -> UART RBR
    int b;
    while (tud_cdc_n_write_available(CDC_TTY) && (b = nuonlink_tty_out_read()) >= 0)
        tud_cdc_n_write_char(CDC_TTY, (char)b);
    tud_cdc_n_write_flush(CDC_TTY);
    while (tud_cdc_n_available(CDC_TTY) && nuonlink_tty_in_free())
        nuonlink_tty_in_write((uint8_t)tud_cdc_n_read_char(CDC_TTY));

    // link: the HAL link's bytes each way
    while (tud_cdc_n_write_available(CDC_LINK) && (b = nuonlink_hl_out_read()) >= 0)
        tud_cdc_n_write_char(CDC_LINK, (char)b);
    tud_cdc_n_write_flush(CDC_LINK);
    while (tud_cdc_n_available(CDC_LINK) && nuonlink_hl_in_free())
        nuonlink_hl_in_write((uint8_t)tud_cdc_n_read_char(CDC_LINK));

    // log
    // A command is ESC followed by one character: a terminal that echoes
    // the log back (as a tty does before it is put in raw mode) must not
    // be able to trigger commands with the log's own letters.
    static bool armed;
    while (tud_cdc_n_available(CDC_LOG)) {
        char ch = (char)tud_cdc_n_read_char(CDC_LOG);
        if (ch == 0x1b) armed = true;
        else if (armed) { console_command(ch); armed = false; }
    }
    nuonlink_log_t e;
    while (tud_cdc_n_write_available(CDC_LOG) >= 128 && nuonlink_log_read(&e))
        print_entry(&e);
    tud_cdc_n_write_flush(CDC_LOG);
}
