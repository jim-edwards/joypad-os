// nuon_link_device.c - Nuon Polyface link adapter (serial port + raw link + bus log)
//
// Command words: bits 31:27 device ID, 26 immediate write, 25 read,
// 24:17 A (register), 15:9 S (byte count), 8:1 C (data byte), 0 parity.
// A write with bit 26 clear and bit 8 set carries S bytes in data words
// that follow it (the BIOS packs 4 bytes per word, then a CRC-16). How those
// words look on the wire is not known yet: this file assumes they arrive as
// the next frames and logs them, so the first hardware run can tell.
//
// What the BIOS serial driver does (Samsung N501 BIOS 1.3.52, read from the
// disassembly):
//   - UART register access: write A=0x20 (address, C = register), then
//     A=0x10 (data): immediate write, or read with S = 1. Afterwards it
//     writes A=0x20 C=0 again.
//   - Init: LCR=0x80, DLL, DLM, LCR, FCR, IER, MCR, LCR=0xBF, EFR, LCR, MCR,
//     plus writes to 0x22 (0x80), 0x27 and 0x24 (0x13).
//   - Interrupts: when the device asserts its REQUEST bit the HAL reads
//     0x27; bit 0 set makes the driver read IIR. 0xC2 -> send, 0xC4 -> read
//     a trigger level of bytes in one burst, 0xCC -> read one byte,
//     0xC1 -> nothing.
//   - Before sending it reads 0x26; bit 6 set means an interrupt is pending
//     and the interrupt will send, otherwise it sends one byte now.
// This device never raises 0xC4, so receive data always comes one byte per
// read and no multi-byte read is needed.

#include "nuon_link_device.h"
#include <stdio.h>
#include <string.h>
#include "hardware/dma.h"
#include "hardware/clocks.h"

static volatile bool reset_request;
extern uint32_t __rev(uint32_t);   // bit reverse (CMSIS name, as nuon_device.c)

static PIO pio;
static uint sm_read, sm_send;
static uint send_offset, read_offset;
// pflink_send.pio sends the control bit with its 9th instruction
#define SEND_CTRL_INSN 8

// ============================================================================
// CRC, parity, response (as in nuon_device.c)
// ============================================================================

static uint16_t crc_lut[256];

static void crc_build_lut(void)
{
    for (int i = 0; i < 256; i++) {
        uint16_t j = (uint16_t)(i << 8);
        for (int k = 0; k < 8; k++)
            j = (j & 0x8000) ? (uint16_t)((j << 1) ^ NUONLINK_CRC16) : (uint16_t)(j << 1);
        crc_lut[i] = j;
    }
}

static inline uint16_t crc_byte(uint8_t data, uint16_t crc)
{
    return (uint16_t)(crc_lut[((crc >> 8) ^ data) & 0xff] ^ (crc << 8));
}

// 1 or 2 bytes, then the CRC-16, packed from the top of the word
static uint32_t __no_inline_not_in_flash_func(crc_data_packet)(uint32_t value, int size)
{
    uint32_t packet = 0;
    uint16_t crc = 0;
    for (int i = 0; i < size; i++) {
        uint8_t b = (value >> ((size - i - 1) * 8)) & 0xff;
        crc = crc_byte(b, crc);
        packet |= (uint32_t)b << ((3 - i) * 8);
    }
    return packet | ((uint32_t)crc << ((2 - size) * 8));
}

static uint8_t eparity(uint32_t data)
{
    uint32_t p = (data >> 16) ^ data;
    p ^= p >> 8;
    p ^= p >> 4;
    p ^= p >> 2;
    p ^= p >> 1;
    return p & 1;
}


static volatile int reply_delay = 30;   // clock cycles before answering

// Experiments: what an unbranded device answers to its first ALIVE, and
// which form of the MAGIC answer is sent.
static const uint32_t alive_values[] = { 1, 2, 4, 0x80, 0x100, 0x10000, 0x40000000, 0x80000000, 0xAAAAAAAA, 0xFFFFFFFF };
static volatile int alive_index;
static volatile int magic_variant;
static uint32_t rev32(uint32_t v) { return __rev(v); }
static uint32_t magic_answer(void)
{
    switch (magic_variant) {
    case 1: return NUONLINK_MAGIC ^ 1;
    case 2: return NUONLINK_MAGIC >> 1;
    case 3: return NUONLINK_MAGIC << 1;
    case 4: return rev32(NUONLINK_MAGIC);
    case 5: return ~NUONLINK_MAGIC;
    case 6: return NUONLINK_MAGIC >> 2;
    case 7: return NUONLINK_MAGIC << 2;
    }
    return NUONLINK_MAGIC;
}
int nuonlink_cycle_alive(uint32_t *v)
{
    alive_index = (alive_index + 1) % (int)(sizeof alive_values / sizeof alive_values[0]);
    *v = alive_values[alive_index];
    return alive_index;
}
int nuonlink_cycle_magic(uint32_t *v)
{
    magic_variant = (magic_variant + 1) % 8;
    *v = magic_answer();
    return magic_variant;
}
void nuonlink_set_reply_delay(int cycles) { reply_delay = cycles < 1 ? 1 : cycles > 3000 ? 3000 : cycles; }
int nuonlink_get_reply_delay(void) { return reply_delay; }

// value is the word as the player reads it
//
// The reader also hears our own answer on DATA: it takes the answer's start
// bit for a command's and frames the answer as one command, and a 1 in the
// answer's last bits starts another that runs on into the player's next
// command. When the answer is out, the reader is restarted and its FIFO
// emptied, so nothing it heard while we drove DATA is taken for a command.
#define ANSWER_TIMEOUT_US 200   // an answer takes about 40 us
#define PLAYER_OFF_US 3000000   // no bus clock for this long: the player is off (the
                                // clock pauses for more than 200 ms while a CD-R starts)

static void __no_inline_not_in_flash_func(respond)(uint32_t value)
{
    int n = reply_delay;
    for (int d = 0; d < n; d++) {
        while (!gpio_get(CLKIN_PIN)) tight_loop_contents();
        while (gpio_get(CLKIN_PIN)) tight_loop_contents();
    }
    pio_sm_put_blocking(pio, sm_send, __rev(value));
    // Done when the word has been taken and the program is back at its pull
    // (checked in this order: the pull takes the word, then leaves)
    uint32_t start = time_us_32();
    while (time_us_32() - start < ANSWER_TIMEOUT_US) {
        if (pio_sm_is_tx_fifo_empty(pio, sm_send) && pio_sm_get_pc(pio, sm_send) == send_offset)
            break;
    }
    pio_sm_set_enabled(pio, sm_read, false);
    pio_sm_clear_fifos(pio, sm_read);
    pio_sm_restart(pio, sm_read);
    pio_sm_exec(pio, sm_read, pio_encode_jmp(read_offset));
    pio_sm_set_enabled(pio, sm_read, true);
}

// ============================================================================
// Single-producer single-consumer rings (core 1 <-> core 0)
// ============================================================================

#define RING(name, type, size)                                                   \
    static type name##_buf[size];                                                \
    static volatile uint16_t name##_head, name##_tail;                           \
    static inline uint16_t name##_count(void) {                                  \
        return (uint16_t)((name##_head - name##_tail + (size)) % (size)); }      \
    static inline uint16_t name##_free(void) { return (size) - 1 - name##_count(); } \
    static inline bool name##_push(type v) {                                     \
        uint16_t n = (uint16_t)((name##_head + 1) % (size));                     \
        if (n == name##_tail) return false;                                      \
        name##_buf[name##_head] = v; name##_head = n; return true; }             \
    static inline bool name##_pop(type *v) {                                     \
        if (name##_head == name##_tail) return false;                            \
        *v = name##_buf[name##_tail];                                            \
        name##_tail = (uint16_t)((name##_tail + 1) % (size)); return true; }

RING(tty_out, uint8_t, 1024)    // UART THR -> PC
RING(tty_in, uint8_t, 256)      // PC -> UART RBR
RING(link_out, uint8_t, 1024)   // LINK_PUT -> PC
RING(link_in, uint32_t, 256)    // PC -> LINK_POLL
RING(hl_in, uint8_t, 4096)      // PC -> HAL link reads (A=0x41)
RING(logq, nuonlink_log_t, 1024)

int nuonlink_tty_out_read(void) { uint8_t b; return tty_out_pop(&b) ? b : -1; }
bool nuonlink_tty_in_write(uint8_t b) { return tty_in_push(b); }
uint16_t nuonlink_tty_in_free(void) { return tty_in_free(); }
int nuonlink_link_out_read(void) { uint8_t b; return link_out_pop(&b) ? b : -1; }
bool nuonlink_link_in_write(uint32_t w) { return link_in_push(w); }
uint16_t nuonlink_link_in_free(void) { return link_in_free(); }
bool nuonlink_hl_in_write(uint8_t b) { return hl_in_push(b); }
// The byte off places after the next one to read (core 1, the consumer)
static inline uint8_t hl_in_peek(uint16_t off) { return hl_in_buf[(hl_in_tail + off) % 4096]; }
uint16_t nuonlink_hl_in_free(void) { return hl_in_free(); }
bool nuonlink_log_read(nuonlink_log_t *out) { return logq_pop(out); }

static volatile bool verbose;

// ============================================================================
// Logic capture: a PIO1 state machine samples GP2 (bit 0, DATA) and GP3
// (bit 1, CLOCK) every CAP_DIV system clocks into cap_buf by DMA. Armed, it
// starts when a frame with A == cap_trigger arrives (before the answer).
// ============================================================================

#define CAP_WORDS 8192
#define CAP_DIV   2
static uint32_t cap_buf[CAP_WORDS];
static PIO cap_pio;
static uint cap_sm;
static int cap_dma = -1;
static volatile int cap_state;          // 0 idle, 1 armed, 2 running or done
static volatile uint8_t cap_trigger = 0x90;
static uint16_t cap_insn[1];
static const struct pio_program cap_program = { .instructions = cap_insn, .length = 1, .origin = -1 };

static void cap_setup(void)
{
    cap_pio = pio1;
    cap_insn[0] = (uint16_t)pio_encode_in(pio_pins, 2);
    uint off = pio_add_program(cap_pio, &cap_program);
    cap_sm = pio_claim_unused_sm(cap_pio, true);
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, off, off);
    sm_config_set_in_pins(&c, DATAIO_PIN);
    sm_config_set_in_shift(&c, true, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac(&c, CAP_DIV, 0);
    pio_sm_init(cap_pio, cap_sm, off, &c);
    cap_dma = dma_claim_unused_channel(true);
    cap_state = 1;                      // catch the first MAGIC after boot
}

static void __no_inline_not_in_flash_func(cap_start)(void)
{
    pio_sm_set_enabled(cap_pio, cap_sm, false);
    pio_sm_clear_fifos(cap_pio, cap_sm);
    pio_sm_restart(cap_pio, cap_sm);
    dma_channel_config d = dma_channel_get_default_config(cap_dma);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, pio_get_dreq(cap_pio, cap_sm, false));
    dma_channel_configure(cap_dma, &d, cap_buf, &cap_pio->rxf[cap_sm], CAP_WORDS, true);
    pio_sm_set_enabled(cap_pio, cap_sm, true);
    cap_state = 2;
}

void nuonlink_capture_arm(uint8_t a) { cap_trigger = a; cap_state = 1; }
void nuonlink_capture_now(void) { cap_start(); }
// Test: send a frame of all ones now, unprompted, and capture it
void nuonlink_test_pulse(uint32_t value) { cap_start(); pio_sm_put(pio, sm_send, __rev(value)); }
bool nuonlink_capture_done(void) { return cap_state == 2 && !dma_channel_is_busy(cap_dma); }
const uint32_t *nuonlink_capture_buf(int *words, uint32_t *sample_hz)
{
    *words = CAP_WORDS;
    *sample_hz = clock_get_hz(clk_sys) / CAP_DIV;
    return cap_buf;
}
void nuonlink_reset_state(void) { reset_request = true; }
static volatile int adopt_id = -1;   // see nuonlink_adopt
static volatile int adopt_pad_id = -1;
// Experiment: answer ERROR with this mask for the next error_polls polls
static volatile uint32_t error_mask;
static volatile int error_polls;
void nuonlink_report_error(uint32_t mask, int polls) { error_mask = mask; error_polls = polls; }

int nuonlink_toggle_drive(void)
{
    static int strong = 0;
    strong ^= 1;
    gpio_set_drive_strength(DATAIO_PIN, strong ? GPIO_DRIVE_STRENGTH_12MA : GPIO_DRIVE_STRENGTH_4MA);
    return strong ? 12 : 4;
}

// Experiment: the control bit of answers (joypad-os always sends 0; the
// player's own commands carry 1)
// Modes: 0 all answers 0; 1 all answers 1; 2 MAGIC 1, others 0;
// 3 all but ALIVE/REQUEST/ERROR 1.
static volatile int reply_ctrl;
static int ctrl_now = -1;
static void __no_inline_not_in_flash_func(set_ctrl)(int v)
{
    if (v != ctrl_now) {
        while (!pio_sm_is_tx_fifo_empty(pio, sm_send)) tight_loop_contents();
        pio->instr_mem[send_offset + SEND_CTRL_INSN] = (uint16_t)(pio_encode_set(pio_pins, v) | pio_encode_delay(31));
        ctrl_now = v;
    }
}
int nuonlink_toggle_reply_ctrl(void)
{
    reply_ctrl = (reply_ctrl + 1) % 4;
    return reply_ctrl;
}
static volatile int identity = NUONLINK_ID_BOTH;
static volatile uint32_t n_frames, n_answers, n_logged;
static uint8_t log_dropped;

void nuonlink_set_verbose(bool on) { verbose = on; }
static volatile uint16_t pad_buttons;
void nuonlink_set_buttons(uint16_t buttons) { pad_buttons = buttons; }
void nuonlink_set_identity(int mode) { identity = mode; reset_request = true; }

// Take over an ID the BIOS already knows (no enumeration): identity and
// branded state are set by core 1 at the next frame.
void nuonlink_adopt(int identity_mode, int dev_id) { identity = identity_mode; adopt_id = dev_id; }
void nuonlink_adopt_both(int serial_id, int pad_id)
{
    identity = NUONLINK_ID_BOTH;
    adopt_pad_id = pad_id;
    adopt_id = serial_id;
}
void nuonlink_get_counters(uint32_t *frames, uint32_t *answers, uint32_t *logged)
{
    *frames = n_frames; *answers = n_answers; *logged = n_logged;
}

static void __no_inline_not_in_flash_func(log_frame)(uint8_t kind, uint8_t arg, uint32_t word,
                                                      uint8_t bit32, bool answered, uint32_t answer)
{
    nuonlink_log_t e = {
        .time_us = time_us_32(), .word = word, .bit32 = bit32, .kind = kind,
        .arg = arg, .answered = answered, .answer = answer,
    };
    if (log_dropped) {
        nuonlink_log_t d = { .time_us = e.time_us, .kind = LOGK_DROP, .arg = log_dropped };
        if (!logq_push(d)) { if (log_dropped < 255) log_dropped++; return; }
        log_dropped = 0;
    }
    if (logq_push(e)) n_logged++;
    else if (log_dropped < 255) log_dropped++;
}

// ============================================================================
// ST16C650 model
// ============================================================================

static uint8_t uart_ier, uart_lcr, uart_mcr, uart_spr, uart_fcr;
static uint8_t uart_dll = 1, uart_dlm, uart_efr;
static bool thre_pending;

static inline bool tx_room(void) { return tty_out_free() >= 32; }

static uint8_t uart_iir(void)
{
    uint8_t fifo = (uart_fcr & 1) ? 0xC0 : 0x00;
    if ((uart_ier & 0x01) && tty_in_count() > 0)
        return fifo | 0x0C;             // character timeout: driver reads one byte
    if ((uart_ier & 0x02) && thre_pending && tx_room())
        return fifo | 0x02;
    return fifo | 0x01;
}

static inline bool uart_int_pending(void) { return (uart_iir() & 1) == 0; }

static void uart_write(uint8_t reg, uint8_t v)
{
    if (uart_lcr == 0xBF && reg == 2) { uart_efr = v; return; }
    if ((uart_lcr & 0x80) && reg <= 1) {
        if (reg == 0) uart_dll = v; else uart_dlm = v;
        return;
    }
    switch (reg) {
    case 0:
        tty_out_push(v);
        thre_pending = true;            // the FIFO drains at once
        break;
    case 1:
        if (!(uart_ier & 0x02) && (v & 0x02)) thre_pending = true;
        uart_ier = v;
        break;
    case 2:
        uart_fcr = v;
        if (v & 0x02) { uint8_t b; while (tty_in_pop(&b)) {} }
        break;
    case 3: uart_lcr = v; break;
    case 4: uart_mcr = v; break;
    case 7: uart_spr = v; break;
    default: break;
    }
}

static uint8_t uart_read(uint8_t reg)
{
    if (uart_lcr == 0xBF && reg == 2) return uart_efr;
    if ((uart_lcr & 0x80) && reg <= 1) return reg == 0 ? uart_dll : uart_dlm;
    switch (reg) {
    case 0: { uint8_t b = 0; tty_in_pop(&b); return b; }
    case 1: return uart_ier;
    case 2: {
        uint8_t iir = uart_iir();
        if ((iir & 0x0F) == 0x02) thre_pending = false;
        return iir;
    }
    case 3: return uart_lcr;
    case 4: return uart_mcr;
    case 5: return (uint8_t)((tty_in_count() ? 0x01 : 0) | (tx_room() ? 0x60 : 0));
    case 6: return 0xB0;                // DCD, DSR, CTS
    case 7: return uart_spr;
    }
    return 0;
}

// ============================================================================
// Init
// ============================================================================

void nuonlink_init(void)
{
    crc_build_lut();
    pio = pio0;
    uint off_read = pio_add_program(pio, &polyface_read_program);
    read_offset = off_read;
    sm_read = pio_claim_unused_sm(pio, true);
    polyface_read_program_init(pio, sm_read, off_read, DATAIO_PIN);
    uint off_send = pio_add_program(pio, &pflink_send_program);
    send_offset = off_send;
    sm_send = pio_claim_unused_sm(pio, true);
    pflink_send_program_init(pio, sm_send, off_send, DATAIO_PIN);
    for (int i = 0; i < 4; i++)
        if (!pio_sm_is_claimed(pio, i)) pio_sm_claim(pio, i);
    // Gentle edges: on a twisted-pair cable DATA edges couple onto CLOCK
    gpio_set_drive_strength(DATAIO_PIN, GPIO_DRIVE_STRENGTH_4MA);
    gpio_set_slew_rate(DATAIO_PIN, GPIO_SLEW_RATE_SLOW);
    cap_setup();
    printf("[nuonlink] data=GPIO%d clk=GPIO%d, identity 0x3041 (tty0)\n", DATAIO_PIN, CLKIN_PIN);
}

// Frames that arrive many times a second and are not logged unless verbose
static bool routine(uint8_t a, bool read)
{
    // Only the status polls the BIOS sends every 5 ms once a device is up;
    // everything else is wanted while enumeration is being worked out.
    (void)read;
    return a == 0x84 || a == 0x88 || a == LINK_A_POLL || a == HL_A_STATUS ||
           a == HL_A_COMMIT || a == HL_A_WRITE || (a & 0xF0) == HL_A_PEEK;
}

// ============================================================================
// Core 1: the bus
// ============================================================================

#define BURST_GAP_US 3000   // data words of a burst must follow within this

// One Polyface device the adapter presents. The adapter can be two at once
// (serial port and gamepad): the BIOS enumerates them one after the other
// and addresses each by the ID it branded it with (bits 31:27 of a frame).
typedef struct {
    bool on;                // part of the current identity
    bool serial;            // the UART, else a gamepad
    bool branded;
    uint8_t id, channel, atod, mode_read, sw1_read;
    bool atod_done, have_mode, have_sw1;
    uint16_t state;
} pfdev_t;

static void pfdev_setup(pfdev_t dev[2], int ident)
{
    memset(dev, 0, 2 * sizeof dev[0]);
    dev[0].serial = true;
    dev[0].on = ident == NUONLINK_ID_TTY0 || ident == NUONLINK_ID_BOTH;
    dev[1].on = ident == NUONLINK_ID_GAMEPAD || ident == NUONLINK_ID_BOTH;
    dev[0].atod = dev[1].atod = 0x80;
}

void __not_in_flash_func(nuonlink_core1_task)(void)
{
    *(volatile uint32_t *)0x40030000 = (1u << 4);   // core 1 bus priority

    pfdev_t dev[2];
    pfdev_setup(dev, identity);
    uint8_t mem_addr = 0;               // UART register selected with A=0x20

    // multi-byte write in progress
    int bw_words = 0, bw_index = 0, bw_bytes = 0;
    uint8_t hl_block[128];          // a HAL link write, until its last word
    int hl_block_n = 0;
    int hl_write_seq = -1;          // sequence byte of the last write passed on
    uint8_t hl_commit_seq = 0xFF;   // sequence of the last commit carried out
    uint8_t bw_reg = 0;
    uint32_t bw_last = 0;
    uint16_t bw_crc = 0;

    // The player clocks the bus all the time it is on. When the clock has
    // stopped (the player was switched off), everything the BIOS knew about
    // our devices is gone: start again from scratch with the next frame, or
    // the stale state wedges the BIOS's next enumeration.
    bool clk_level = gpio_get(CLKIN_PIN);
    uint32_t clk_seen = time_us_32();
    bool player_off = false;

    while (1) {
        uint64_t packet = 0;
        for (int i = 0; i < 2; i++) {
            while (pio_sm_is_rx_fifo_empty(pio, sm_read)) {
                bool l = gpio_get(CLKIN_PIN);
                if (l != clk_level) {
                    clk_level = l;
                    clk_seen = time_us_32();
                } else if (!player_off && time_us_32() - clk_seen > PLAYER_OFF_US) {
                    player_off = true;
                }
            }
            packet = (packet << 32) | pio_sm_get(pio, sm_read);
        }
        uint32_t now = time_us_32();
        uint32_t word = (uint32_t)packet;
        if (cap_state == 1 && ((word >> 17) & 0xFF) == cap_trigger && (packet >> 32) & 1)
            cap_start();
        if (player_off) {
            uint8_t b;
            player_off = false;
            reset_request = true;
            adopt_id = -1;
            adopt_pad_id = -1;
            mem_addr = 0;
            hl_block_n = 0;
            hl_write_seq = -1;
            hl_commit_seq = 0xFF;
            while (hl_in_pop(&b))
                ;
            log_frame(LOGK_RESET, 0, 0, 0, false, 0);
        }
        if (reset_request) {
            pfdev_setup(dev, identity);
            bw_words = 0;
            reset_request = false;
        }
        if (adopt_id >= 0) {
            dev[0].on = true; dev[0].branded = true; dev[0].id = (uint8_t)adopt_id;
            dev[0].atod_done = false;
            dev[1].on = adopt_pad_id >= 0;
            dev[1].branded = adopt_pad_id >= 0;
            dev[1].id = adopt_pad_id >= 0 ? (uint8_t)adopt_pad_id : 0;
            dev[1].atod_done = false;
            adopt_pad_id = -1;
            bw_words = 0;
            // the UART as the BIOS left it (N501 init values), ready to send:
            // the pending THRE interrupt wakes a driver that is waiting
            uart_lcr = 0x03; uart_dll = 0x0C; uart_dlm = 0; uart_fcr = 0x57;
            uart_ier = 0x03; uart_mcr = 0xAB; uart_efr = 0xD0; thre_pending = true;
            adopt_id = -1;
        }
        uint8_t bit32 = (uint8_t)((packet >> 32) & 1);
        n_frames++;

        // Data words of a multi-byte write
        if (bw_words > 0) {
            // Data words go out with the 33rd bit clear, commands with it set
            if (now - bw_last <= BURST_GAP_US && !bit32) {
                // The HAL's CRC runs over every byte of every data word, the
                // zero padding after the last data byte included.
                for (int k = 0; k < 4; k++) {
                    uint8_t b = (uint8_t)(word >> (24 - 8 * k));
                    bw_crc = crc_byte(b, bw_crc);
                    if (bw_bytes > 0) {
                        if (bw_reg == 0x10) uart_write(mem_addr & 7, b);
                        else if (bw_reg == HL_A_WRITE && hl_block_n < sizeof hl_block)
                            hl_block[hl_block_n++] = b;
                        bw_bytes--;
                    }
                }
                bw_index++;
                bw_last = now;
                bw_words--;
                bool quiet = bw_reg == HL_A_WRITE && !verbose;
                if (bw_words == 0) {
                    // all words in: acknowledge with their CRC-16 (the HAL
                    // queues these writes expecting two CRC bytes back)
                    respond((uint32_t)bw_crc << 16);
                    bw_words = 0;
                    // HAL link: pass the bytes on once per sequence byte
                    if (bw_reg == HL_A_WRITE && hl_block_n > 0 && (hl_block[0] == 0 || hl_block[0] != hl_write_seq)) {
                        hl_write_seq = hl_block[0];
                        for (int k = 1; k < hl_block_n; k++)
                            link_out_push(hl_block[k]);
                    }
                    if (!quiet)
                        log_frame(LOGK_BURST_W, (uint8_t)(bw_index - 1), word, bit32, true, (uint32_t)bw_crc << 16);
                } else if (!quiet) {
                    log_frame(LOGK_BURST_W, (uint8_t)(bw_index - 1), word, bit32, false, 0);
                }
                continue;
            }
            bw_words = 0;               // no data words came: log and carry on
            log_frame(LOGK_DROP, 0, word, bit32, false, 0);
        }

        uint8_t A = (word >> 17) & 0xFF;
        uint8_t S = (word >> 9) & 0x7F;
        uint8_t C = (word >> 1) & 0x7F;
        uint8_t C8 = (word >> 1) & 0xFF;
        bool rd = (word >> 25) & 1;
        bool imm = (word >> 26) & 1;
        uint8_t to = word >> 27;
        bool answered = false;
        uint32_t ans = 0;
        bool handled = true;

        {
            bool poll = A == 0x80 || A == 0x84 || A == 0x88;
            set_ctrl(reply_ctrl == 1 ? 1 : reply_ctrl == 2 ? A == 0x90 : reply_ctrl == 3 ? !poll : 0);
        }
        #define ANSWER(v) do { ans = (v); respond(ans); answered = true; n_answers++; } while (0)

        // The HAL loads the port it is not talking to with this word
        if ((word & ~1u) == 0x01400000) {
            if (verbose) log_frame(LOGK_FRAME, 1, word, bit32, false, 0);
            continue;
        }

        // ---- raw link (any identity) ----
        if ((word & ~1u) == LINK_NPOL_WORD || (A == LINK_A_POLL && rd)) {
            uint32_t w;
            if (link_in_pop(&w)) ANSWER(w);
            if (answered || verbose) log_frame(LOGK_FRAME, 1, word, bit32, answered, ans);
            continue;
        }
        if (A == LINK_A_HELLO && rd) {
            ANSWER(LINK_HELLO_WORD);
            log_frame(LOGK_FRAME, 1, word, bit32, true, ans);
            continue;
        }
        if (A == LINK_A_PUT && !rd) {
            uint16_t p = (word >> 1) & 0xFFFF;
            link_out_push((uint8_t)(p >> 8));
            link_out_push((uint8_t)p);
            if (verbose) log_frame(LOGK_FRAME, 1, word, bit32, false, 0);
            continue;
        }

        if (identity == NUONLINK_ID_NONE) {
            if (verbose) log_frame(LOGK_FRAME, 0, word, bit32, false, 0);
            continue;
        }

        // Which of our devices the frame is for: a branded one by ID, or
        // (broadcast) the next one still to be enumerated.
        pfdev_t *d = NULL;
        if (to) {
            for (int k = 0; k < 2; k++)
                if (dev[k].on && dev[k].branded && dev[k].id == to) d = &dev[k];
            if (!d) {
                if (verbose) log_frame(LOGK_FRAME, 1, word, bit32, false, 0);
                continue;
            }
        } else {
            for (int k = 1; k >= 0; k--)
                if (dev[k].on && !dev[k].branded) d = &dev[k];
        }

        // ---- broadcast: enumeration and status polls ----
        if (A == 0xB1 && S == 0 && C == 0 && !to) {                 // RESET
            pfdev_setup(dev, identity);
        }
        else if (A == 0x80 && !to) {                                // ALIVE
            uint32_t m = d ? alive_values[alive_index] : 0;         // someone new
            for (int k = 0; k < 2; k++)
                if (dev[k].on && dev[k].branded) m |= 1u << dev[k].id;
            ANSWER(m);
        }
        else if (A == 0x88 && S == 0x04 && C == 0x40 && !to) {      // ERROR
            if (error_polls > 0) { error_polls--; ANSWER(error_mask); }
            else ANSWER(0);
        }
        else if (A == 0x90 && !to) {                                // MAGIC
            if (d) ANSWER(magic_answer());
        }
        else if (A == 0x94 && !to) {                                // PROBE
            if (d) {
                uint32_t w = ((uint32_t)(NUONLINK_DEFCFG & 1) << 31) |
                             ((uint32_t)(NUONLINK_VERSION & 0x7F) << 24) |
                             ((uint32_t)NUONLINK_TYPE << 16) | ((uint32_t)NUONLINK_MFG << 8);
                ANSWER(w | eparity(w));
            }
        }
        else if (A == 0xB4 && S == 0x00 && !to) {                   // BRAND
            if (d) { d->id = C; d->branded = true; }
        }
        else if (A == 0x84 && S == 0x04 && C == 0x40 && !to) {      // REQUEST (B)
            // A device's bit asks the BIOS to read its ADD_REQUEST (0x27):
            // for a finished A/D conversion (after a CHANNEL write the BIOS
            // waits for it) or a UART interrupt.
            uint32_t m = 0;
            for (int k = 0; k < 2; k++)
                if (dev[k].on && dev[k].branded &&
                    (dev[k].atod_done || (dev[k].serial && uart_int_pending())))
                    m |= 1u << dev[k].id;
            ANSWER(m);
        }
        else if (!d) {
            handled = false;
        }
        // ---- one device ----
        else if (A == 0x99 && S == 0x01) {                          // STATE
            if (rd) {
                uint32_t w = 0xC0028000;
                if (((d->state >> 8) & 0xff) == 0x41 && (d->state & 0xff) == 0x51) w = 0xD102E600;
                ANSWER(w);
            } else {
                d->state = (uint16_t)((d->state << 8) | C8);
            }
        }
        else if (A == 0x34 && S == 0x01) {                          // CHANNEL
            d->channel = C;
            if (C == 0x01) d->atod = NUONLINK_ANALOG_MODE;          // latched on write
            d->atod_done = true;                                    // converts at once
        }
        else if (A == 0x35 && S == 0x01 && C == 0) {                // ANALOG
            uint8_t v;
            if (d->serial) {
                v = d->atod;
                d->mode_read = v; d->have_mode = true;
            } else {
                // channel 0/1: device mode (joypad-os value, ID 0x63C0 ->
                // joystick driver); sticks centred
                v = d->channel <= 1 ? 0x9D : 0x80;
                if (d->channel <= 1) { d->mode_read = v; d->have_mode = true; }
            }
            ANSWER(crc_data_packet(v, 1));
        }
        else if (A == 0x25 && S == 0x01 && C == 0) {                // ADD_CONFIG
            uint8_t cfg = d->serial ? NUONLINK_CONFIG_TTY0 : 0xC0;
            ANSWER(crc_data_packet(cfg, 1));
            if (d->have_mode) {
                uint32_t mode = ((uint32_t)(d->mode_read - 12) * 11) / 255;
                uint32_t sw = d->have_sw1 ? (((d->sw1_read >> 7) & 1) | (((d->sw1_read >> 6) & 1) << 1)) : 0;
                log_frame(LOGK_ID, d->id, mode << 12 | sw << 8 | cfg, 0, false, 0);
            }
        }
        else if (A == 0x31 && S == 0x01 && C == 0) {                // SW1
            d->sw1_read = d->serial ? 0x00 : 0xC0; d->have_sw1 = true;
            ANSWER(crc_data_packet(d->sw1_read, 1));
        }
        else if (A == 0x30 && S == 0x02 && C == 0) {                // SW0: buttons
            ANSWER(crc_data_packet(d->serial ? 0x0000 : (0x0080 | pad_buttons), 2));
        }
        else if (A == 0x32 && S == 0x02 && C == 0) {                // QUADX
            ANSWER(crc_data_packet(0, 1));
        }
        else if (A == 0x27 && rd) {                                 // ADD_REQUEST
            uint8_t r = (d->channel == 0x01 ? 0xF4 : 0xF6) |
                        (d->serial && uart_int_pending() ? 0x01 : 0);
            ANSWER(crc_data_packet(r, 1));
            d->atod_done = false;
        }
        else if (A == 0x27 && !rd) {
            // request enables: accepted
        }
        else if (!d->serial) {
            handled = false;
        }
        // ---- serial: the HAL link, for programs that call the HAL's
        // read and write themselves (bytes to and from the debug link port)
        else if (A == HL_A_STATUS && rd) {
            uint16_t n = hl_in_count();
            ANSWER(crc_data_packet((uint32_t)(n > 255 ? 255 : n) << 8 | hl_commit_seq, 2));
        }
        else if ((A & 0xF0) == HL_A_PEEK && rd) {
            uint16_t off = (uint16_t)(2 * (A - HL_A_PEEK)), n = hl_in_count();
            uint8_t b0 = off < n ? hl_in_peek(off) : 0;
            uint8_t b1 = off + 1 < n ? hl_in_peek(off + 1) : 0;
            ANSWER(crc_data_packet((uint32_t)b0 << 8 | b1, 2));
        }
        else if (A == HL_A_COMMIT && !rd && imm) {
            uint8_t seq = C8 >> 5;
            if (seq != hl_commit_seq) {
                hl_commit_seq = seq;
                for (int k = 2 * (C8 & 31); k > 0; k--) {
                    uint8_t b;
                    if (!hl_in_pop(&b)) break;
                }
            }
        }
        else if (A == HL_A_WRITE && !rd && !imm && (word & 0x100)) {
            bw_bytes = S;
            bw_words = (S + 3) / 4;
            bw_index = 0;
            bw_crc = 0;
            bw_reg = A;
            bw_last = now;
            hl_block_n = 0;
        }
        // ---- serial: status and the parallel memory bus to the UART ----
        else if (A == 0x26 && rd) {
            ANSWER(crc_data_packet(uart_int_pending() ? 0x40 : 0x00, 1));
        }
        else if (A == 0x20 && !rd) {
            mem_addr = C8;
        }
        else if ((A == 0x21 || A == 0x22 || A == 0x23 || A == 0x24) && !rd) {
            // address high bytes, strobe, pinout: accepted
        }
        else if (A == 0x10 || A == 0x11) {
            uint8_t reg = mem_addr & 7;
            if (rd) {
                if (S <= 1) {
                    uint8_t v = uart_read(reg);
                    ANSWER(crc_data_packet(v, 1));
                    log_frame(LOGK_UART_R, reg, word, bit32, true, ans);
                } else {
                    // multi-byte read: never requested while no 0xC4 is raised
                    handled = false;
                }
            } else if (imm) {
                uart_write(reg, C8);
                log_frame(LOGK_UART_W, reg, word, bit32, false, 0);
            } else if (word & 0x100) {
                bw_bytes = S;
                bw_words = (S + 3) / 4;
                bw_index = 0;
                bw_crc = 0;
                bw_reg = A;
                bw_last = now;
                log_frame(LOGK_FRAME, 0, word, bit32, false, 0);
            } else {
                handled = false;
            }
            if (A == 0x11) mem_addr++;
            continue;
        }
        else {
            handled = false;
        }

        if (!handled || verbose || !routine(A, rd))
            log_frame(LOGK_FRAME, handled ? 1 : 0, word, bit32, answered, ans);
        #undef ANSWER
    }
}

const OutputInterface nuon_link_output_interface = {
    .name = "Nuon Link",
    .target = OUTPUT_TARGET_NUON,
    .init = nuonlink_init,
    .core1_task = nuonlink_core1_task,
    .task = NULL,
    .get_rumble = NULL,
    .get_player_led = NULL,
    .get_profile_count = NULL,
    .get_active_profile = NULL,
    .set_active_profile = NULL,
    .get_profile_name = NULL,
    .get_trigger_threshold = NULL,
};
