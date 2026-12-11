# nuonlink

A link between a PC and a Nuon DVD player through controller port 1, for
loading and debugging programs on the player.

## Overview

The adapter sits in controller port 1 and is two Polyface devices at once:

- **The BIOS serial port.** It answers enumeration with device ID `0x3041`,
  so the BIOS loads its ST16C650 UART driver and creates `/dev/tty0`.
  Programs on the player can open it and talk to the PC.
- **A gamepad**, so the PC can press A (and Start, and the NUON button), for
  example to get past the player's "not certified" screen for a CD-R.

On the PC it shows up as three USB serial ports:

| Port | What |
|------|------|
| `Nuon tty0` | the bytes of `/dev/tty0`, both ways |
| `Nuon bus log` | the player's Polyface frames as text, and a console for the adapter |
| `Nuon debug link` | the HAL link: bytes for programs that use the BIOS HAL's controller port routines directly |

The HAL link is much faster than the tty (about 17 KB/s each way on a
Samsung DVD-N501) and keeps working while a program is stopped, which a
debug stub needs. It uses registers of the serial device, and every
transfer can be repeated after a CRC error:

| Register | Access | Meaning |
|----------|--------|---------|
| `0x40` | read 2 | bytes from the PC waiting (up to 255), last commit sequence |
| `0x41` | read 2 to 64 | the same 2 bytes, then the bytes waiting, not consumed |
| `0x42` | multi-byte write | a sequence byte, then bytes for the PC; a repeated sequence is dropped (0 always starts afresh) |
| `0x43` | immediate write | `sequence << 5 \| pairs`: consumes 2 × pairs bytes, once per sequence |
| `0x50`–`0x5F` | read 2 to 64 | the bytes from offset 2 × (register − 0x50), not consumed |

A read of more than 2 bytes is answered with several answer words: the
bytes, then their CRC-16, packed from the top of each word. The fast way
to take bytes from the PC is a commit of what the last read returned and
a read of `0x41` queued together; the read's commit sequence shows
whether the commit was carried out.

A write reaches the PC at the player's next HAL link transfer: only the
player knows whether the CRC the adapter answered matched, and when it did
not, it sends the same block again, which replaces the garbled one.

The [nuon-llvm wiki's Debugging page](https://github.com/jim-edwards/nuon-llvm/wiki/Debugging)
describes the debugger that uses it (LLDB on the player).

**Tested on the Samsung DVD-N501 only.**

## Wiring

| Nuon controller cable | Board |
|-----------------------|-------|
| DATA | GP2 |
| CLOCK | GP3 (the PIO program waits on GPIO 3) |
| GND | GND |
| VCC | not connected: the board runs from USB |

Cable wire colours are not standard. With the cable in the player and the
player off, the wire with continuity to a video or audio jack's shell is
GND; with the player on, the one at a steady 3.3 to 5 V is VCC. Connect the
other two either way round and send `ESC p` on the bus log port: it says
whether the clock is on GP3 or the two wires need swapping.

The player clocks the bus all the time it is on (about 964 kHz on the
N501). In a twisted cable each DATA edge puts a spike on CLOCK; the send
program ignores the clock for about 250 ns after each change of DATA, so
no extra parts are needed. When the clock stops (the player is switched
off) the adapter forgets what the BIOS set up, ready for the next boot.

## Console

Commands go to the `Nuon bus log` port as ESC followed by a key:

| Keys | Does |
|------|------|
| `ESC A`, `ESC X`, `ESC Y` | taps A, Start or the NUON button on the gamepad |
| `ESC s` | counters: frames seen, answered, logged |
| `ESC p` | pin check: which wire carries the clock |
| `ESC v` | log every frame, or only those that are not routine polling |
| `ESC i` | cycles the identity: both, serial port, gamepad, none. **Not while the player knows the adapter**: the BIOS stops part way through enumerating it and the player needs a power cycle |
| `ESC r` | forget enumeration (the BIOS enumerates the adapter again) |
| `ESC %` | after reflashing while the player runs: be the serial port and gamepad the BIOS knows as IDs 1 and 2 |
| `ESC B` | reboot into the UF2 bootloader |

## Supported Boards

| Board | Build Command |
|-------|---------------|
| Waveshare RP2040-Zero | `make nuonlink_rp2040zero` |
| Raspberry Pi Pico | `make nuonlink_pico` |
| KB2040 | `make nuonlink_kb2040` |

## Build and Flash

```bash
make nuonlink_rp2040zero
make flash-nuonlink_rp2040zero
```

## Compatible Hardware

- Samsung DVD-N501 (BIOS 1.3.52)
