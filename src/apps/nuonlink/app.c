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
static int dump_pos = -1;               // capture dump in progress: next word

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
                                                   : "identity: none (raw link only)\r\n");
        break;
    case 'E': case 'F':
        // report an error for device 1 (E) or 2 (F) on the next 100 ERROR polls
        nuonlink_report_error(c == 'E' ? 0x2 : 0x4, 100);
        log_puts(c == 'E' ? "reporting an error for device 1\r\n" : "reporting an error for device 2\r\n");
        break;
    case '!': case '@': case '#': case '$':
        // become the serial port the BIOS knows as device 1..4
        identity = NUONLINK_ID_TTY0;
        nuonlink_adopt(NUONLINK_ID_TTY0, c == '!' ? 1 : c == '@' ? 2 : c == '#' ? 3 : 4);
        log_puts("identity: serial port, adopted a known device ID (no enumeration)\r\n");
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
    case 'a':
        nuonlink_capture_arm(0x90);
        log_puts("capture armed: next MAGIC (A=90)\r\n");
        break;
    case 'b':
        nuonlink_capture_arm(0xB0);
        log_puts("capture armed: next B0 write (the frame before MAGIC)\r\n");
        break;
    case 'n':
        nuonlink_capture_arm(0x80);
        log_puts("capture armed: next ALIVE (A=80)\r\n");
        break;
    case 'c':
        nuonlink_capture_now();
        log_puts("capturing now\r\n");
        break;
    case 'g':
        if (!nuonlink_capture_done()) { log_puts("no finished capture\r\n"); break; }
        dump_pos = 0;
        break;
    case 'k':
        snprintf(line, sizeof line, "answer control bit mode %d (0 all 0, 1 all 1, 2 MAGIC 1, 3 all but polls 1)\r\n", nuonlink_toggle_reply_ctrl());
        log_puts(line);
        break;
    case 'T': case 't':
        nuonlink_test_pulse(c == 'T' ? 0xFFFFFFFFu : 0xAAAAAAAAu);
        log_puts(c == 'T' ? "sent ffffffff unprompted (captured; g to dump)\r\n"
                          : "sent aaaaaaaa unprompted (captured; g to dump)\r\n");
        break;
    case 'S':
        snprintf(line, sizeof line, "DATA drive %d mA\r\n", nuonlink_toggle_drive());
        log_puts(line);
        break;
    case 'U': {
        static bool up;
        up = !up;
        gpio_set_pulls(2, up, !up);
        log_puts(up ? "DATA pull-up on (shows when the player lets go)\r\n" : "DATA pull-down (default)\r\n");
        break;
    }
    case 'u': {
        // Does anything hold DATA low between frames? Pull it up weakly
        // (about 50 kOhm) for 100 ms and see how much of the time it is high.
        uint32_t high = 0, n = 0;
        gpio_set_pulls(2, true, false);
        sleep_us(200);
        absolute_time_t end = make_timeout_time_ms(100);
        while (!time_reached(end)) { high += gpio_get(2); n++; }
        gpio_set_pulls(2, false, true);
        snprintf(line, sizeof line, "DATA with pull-up: high %lu.%lu%% of the time\r\n",
                 (unsigned long)(high * 100 / n), (unsigned long)(high * 1000 / n % 10));
        log_puts(line);
        break;
    }
    case 'w': case 'm': {
        uint32_t v;
        int k = c == 'w' ? nuonlink_cycle_alive(&v) : nuonlink_cycle_magic(&v);
        snprintf(line, sizeof line, "%s answer %d: %08lx\r\n", c == 'w' ? "first ALIVE" : "MAGIC",
                 k, (unsigned long)v);
        log_puts(line);
        break;
    }
    case '+': case '-': case ']': case '[':
        nuonlink_set_reply_delay(nuonlink_get_reply_delay() +
                                 (c == '+' ? 1 : c == '-' ? -1 : c == ']' ? 10 : -10));
        snprintf(line, sizeof line, "reply delay %d clock cycles\r\n", nuonlink_get_reply_delay());
        log_puts(line);
        break;
    case 'r':
        nuonlink_reset_state();
        log_puts("device state reset: the BIOS will enumerate it again\r\n");
        break;
    case 'h': case '?':
        log_puts("nuonlink (send ESC then the key): p pin check, v verbose, i identity, s counters, r re-enumerate,\r\n"
                 "  a/b/n arm capture on MAGIC/B0/ALIVE, c capture now, g dump capture,\r\n"
                 "  +/- reply delay, B bootloader\r\n");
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

    // link: bytes -> PC; PC bytes -> the HAL link, and as big-endian words
    // to the raw link (dropped when nothing polls it)
    while (tud_cdc_n_write_available(CDC_LINK) && (b = nuonlink_link_out_read()) >= 0)
        tud_cdc_n_write_char(CDC_LINK, (char)b);
    tud_cdc_n_write_flush(CDC_LINK);
    static uint32_t partial;
    static int partial_n;
    while (tud_cdc_n_available(CDC_LINK) && nuonlink_hl_in_free()) {
        uint8_t in = (uint8_t)tud_cdc_n_read_char(CDC_LINK);
        nuonlink_hl_in_write(in);
        partial = (partial << 8) | in;
        if (++partial_n == 4) {
            if (nuonlink_link_in_free())
                nuonlink_link_in_write(partial);
            partial_n = 0;
        }
    }

    // capture dump: header, 8 words per line, END
    if (dump_pos >= 0) {
        int words;
        uint32_t hz;
        const uint32_t *buf = nuonlink_capture_buf(&words, &hz);
        char line[100];
        if (dump_pos == 0 && tud_cdc_n_write_available(CDC_LOG) >= 64) {
            snprintf(line, sizeof line, "CAPTURE %lu Hz %d words\r\n", (unsigned long)hz, words);
            log_puts(line);
        }
        while (dump_pos < words && tud_cdc_n_write_available(CDC_LOG) >= 96) {
            snprintf(line, sizeof line, "%08lx %08lx %08lx %08lx %08lx %08lx %08lx %08lx\r\n",
                     (unsigned long)buf[dump_pos], (unsigned long)buf[dump_pos + 1],
                     (unsigned long)buf[dump_pos + 2], (unsigned long)buf[dump_pos + 3],
                     (unsigned long)buf[dump_pos + 4], (unsigned long)buf[dump_pos + 5],
                     (unsigned long)buf[dump_pos + 6], (unsigned long)buf[dump_pos + 7]);
            log_puts(line);
            dump_pos += 8;
        }
        if (dump_pos >= words && tud_cdc_n_write_available(CDC_LOG) >= 8) {
            log_puts("END\r\n");
            dump_pos = -1;
        }
        tud_cdc_n_write_flush(CDC_LOG);
        return;
    }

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
