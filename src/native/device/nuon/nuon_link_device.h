// nuon_link_device.h - Nuon Polyface link adapter (serial port + raw link + bus log)
//
// One Polyface device on a Nuon controller port that offers three channels
// to a PC over USB:
//
//   tty   The BIOS serial port. The device answers enumeration with device
//         ID 0x3041, so the BIOS loads its ST16C650 UART driver and creates
//         /dev/tty0. Bytes written to the UART go to the PC and bytes from
//         the PC are received by the UART.
//   link  A raw word link for programs that drive the controller port
//         themselves (debug monitors): LINK_POLL returns the next 32-bit
//         word from the PC, LINK_PUT sends 16 bits to the PC.
//   log   Every frame the player sends that is not routine polling, as text,
//         to learn the parts of the protocol that are still unknown
//         (multi-byte transfers, the meaning of the 33rd bit).

#ifndef NUON_LINK_DEVICE_H
#define NUON_LINK_DEVICE_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "polyface_read.pio.h"
#include "pflink_send.pio.h"
#include "pico/stdlib.h"

#ifndef DATAIO_PIN
#define DATAIO_PIN        2
#endif
#define CLKIN_PIN         DATAIO_PIN + 1

// PROBE identity, the same as consumer Polyface controllers
#define NUONLINK_DEFCFG   1
#define NUONLINK_VERSION  11
#define NUONLINK_TYPE     3
#define NUONLINK_MFG      0
#define NUONLINK_MAGIC    0x4A554445  // "JUDE"
#define NUONLINK_CRC16    0x8005

// BIOS device ID = mode << 12 | (SW1 bits 7:6) << 8 | CONFIG
// mode = ((ANALOG - 12) * 11) / 255; 0x5A gives mode 3
#define NUONLINK_ANALOG_MODE   0x5A
#define NUONLINK_CONFIG_TTY0   0x41   // ST16C650 driver (0x3042 is the other one)

// Raw link commands (A byte of the command word; outside the Polyface set)
#define LINK_A_POLL   0xE8   // read: next word from the PC, no answer if none
#define LINK_A_PUT    0xE9   // write: bits 16:1 are 16 bits for the PC
#define LINK_A_HELLO  0xEA   // read: answers LINK_HELLO_WORD
#define LINK_HELLO_WORD 0x4E4C4B31  // "NLK1"
// The nuon-probe resident monitor polls with this whole word
#define LINK_NPOL_WORD  0x4E504F4C  // "NPOL"

// HAL link (A byte, serial device): for programs that call the BIOS HAL's
// read and write routines themselves, which are not tied to video fields.
// The HAL does not retry a transfer whose CRC fails, so every operation can
// be repeated safely:
#define HL_A_STATUS 0x40   // read, 2 bytes: bytes from the PC waiting (max 255), last commit sequence
#define HL_A_COMMIT 0x43   // immediate write: C = sequence << 5 | pairs; consumes 2 * pairs bytes, once per sequence
#define HL_A_WRITE  0x42   // multi-byte write: a sequence byte, then bytes for the PC; a repeated sequence is dropped (0 always passes: a new start)
#define HL_A_PEEK   0x50   // 0x50..0x5F: read, 2 bytes at offset 2 * (A - 0x50), not consumed

// Identity modes (set from the log console)// Identity modes (set from the log console)
enum {
    NUONLINK_ID_TTY0 = 0,   // answer as the BIOS serial port (default)
    NUONLINK_ID_NONE,       // stay silent to enumeration (raw link only)
    NUONLINK_ID_GAMEPAD,    // answer as a standard gamepad (buttons from the console)
    NUONLINK_ID_BOTH,       // serial port and gamepad at once (default)
};

// Gamepad identity: buttons (NUON bits, e.g. 0x4000 = A) to report
void nuonlink_set_buttons(uint16_t buttons);

// ---- Channels, called from core 0 ----

int      nuonlink_tty_out_read(void);          // UART THR bytes, -1 if none
bool     nuonlink_tty_in_write(uint8_t byte);  // bytes for the UART RBR
uint16_t nuonlink_tty_in_free(void);

int      nuonlink_link_out_read(void);         // LINK_PUT bytes, -1 if none
bool     nuonlink_link_in_write(uint32_t word);// words for LINK_POLL
uint16_t nuonlink_link_in_free(void);

bool     nuonlink_hl_in_write(uint8_t byte);   // bytes for HAL link reads
uint16_t nuonlink_hl_in_free(void);

// One logged frame
typedef struct {
    uint32_t time_us;
    uint32_t word;      // the 32-bit word (bits 31:0 of the frame)
    uint8_t  bit32;     // the 33rd bit
    uint8_t  kind;      // LOGK_*
    uint8_t  arg;       // kind-specific (UART register, burst index, ...)
    uint8_t  answered;  // 1 if the device answered
    uint32_t answer;    // the answer word, as the player reads it
} nuonlink_log_t;

enum {
    LOGK_FRAME = 0,     // a frame not handled elsewhere, or a handled one in verbose mode
    LOGK_UART_W,        // UART register write: arg = register
    LOGK_UART_R,        // UART register read: arg = register
    LOGK_BURST_W,       // data word of a multi-byte write: arg = index
    LOGK_BURST_R,       // continuation read during a multi-byte read: arg = index
    LOGK_ID,            // enumeration finished: word = BIOS device ID
    LOGK_DROP,          // arg > 0: log entries lost; arg 0: a burst got no data words
    LOGK_RESET,         // the bus clock stopped (player off): device state reset
};

bool nuonlink_log_read(nuonlink_log_t *out);

// Console settings
void nuonlink_set_verbose(bool on);
void nuonlink_set_identity(int mode);
void nuonlink_get_counters(uint32_t *frames, uint32_t *answers, uint32_t *logged);

// Logic capture of GP2/GP3 (bit 0 data, bit 1 clock, 2 bits per sample,
// first sample in the low bits of each word)
void nuonlink_capture_arm(uint8_t a);   // start on the next frame with this A
void nuonlink_capture_now(void);
void nuonlink_test_pulse(uint32_t value);  // send a frame unprompted, captured
bool nuonlink_capture_done(void);
const uint32_t *nuonlink_capture_buf(int *words, uint32_t *sample_hz);
void nuonlink_reset_state(void);
void nuonlink_report_error(uint32_t mask, int polls);  // experiment: answer ERROR with mask
void nuonlink_adopt(int identity_mode, int dev_id);  // become a device the BIOS already branded
void nuonlink_adopt_both(int serial_id, int pad_id); // both devices, already branded
int nuonlink_toggle_drive(void);            // DATA drive 12 mA <-> 4 mA, returns mA
int nuonlink_toggle_reply_ctrl(void);       // experiment: control bit of answers
void nuonlink_set_reply_delay(int cycles);    // clock cycles before an answer
int nuonlink_get_reply_delay(void);
int nuonlink_cycle_alive(uint32_t *value);  // experiment: next first-ALIVE answer
int nuonlink_cycle_magic(uint32_t *value);  // experiment: next MAGIC answer form        // forget ALIVE/BRAND state: re-enumerate

void nuonlink_init(void);
void __not_in_flash_func(nuonlink_core1_task)(void);

#include "core/output_interface.h"
extern const OutputInterface nuon_link_output_interface;

#endif // NUON_LINK_DEVICE_H
