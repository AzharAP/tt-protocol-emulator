# ProtoEmu architecture and ISA

ProtoEmu is a programmable protocol emulator. Four small engines run tiny
programs that toggle and sample pins with cycle-exact timing, so protocols like
UART, SPI and I2C are firmware rather than fixed hardware. A host (the RP2350 on
the Tiny Tapeout demo board) loads programs and moves data over an SPI port.

The design takes the RP2040 PIO as its starting point and changes a few things:

| Feature | RP2040 PIO | ProtoEmu |
|---|---|---|
| Open-drain pins | Emulated by toggling pin direction in software | Per-pin open-drain mode in hardware: writing 1 releases the line, writing 0 pulls low. I2C programs just write pins. |
| Debug | None from the host side | Host can halt, set and read each engine's PC and X register while it runs |
| Pin space | 32 GPIOs | 16 logical pins: 8 bidirectional, 7 output-only, 5 input-only, one unified numbering |
| Registers | 32-bit | 16-bit (saves area; all target protocols move 8 or 16 bits at a time) |
| Program memory | 32 words | 64 words, shared by all engines |

## Block diagram

```
            +-----------------------------------------------------------+
 ui[7:5] -->| Host SPI target --> register bus                          |--> uo[7] (MISO)
            |       |                                                   |
            |       v                                                   |
            |  Program memory (64 x 16)    Global regs (pins, IRQ, ctrl)|
            |       |                                                   |
            |  +---------+ +---------+ +---------+ +---------+          |
            |  | Engine0 | | Engine1 | | Engine2 | | Engine3 |          |
            |  | TX/RX   | | TX/RX   | | TX/RX   | | TX/RX   |          |
            |  | FIFOs   | | FIFOs   | | FIFOs   | | FIFOs   |          |
            |  +---------+ +---------+ +---------+ +---------+          |
            |       \_________ pin merge (engine 3 wins) ______/        |
 uio[7:0] <>|  logical pins 0-7 (bidirectional, optional open-drain)    |
 ui[4:0]  ->|  logical pins 8-12 read                                   |
 uo[6:0]  <-|  logical pins 8-14 write                                  |
            +-----------------------------------------------------------+
```

## Physical pinout

| Pin | Function |
|---|---|
| `ui[4:0]` | Logical pins 8-12 (input side) |
| `ui[5]` | Host SPI MOSI |
| `ui[6]` | Host SPI SCK |
| `ui[7]` | Host SPI CS_n |
| `uo[6:0]` | Logical pins 8-14 (output side) |
| `uo[7]` | Host SPI MISO |
| `uio[7:0]` | Logical pins 0-7 (bidirectional) |

Logical pin numbering (4 bits, wraps mod 16):

| Logical pin | Write goes to | Read comes from |
|---|---|---|
| 0-7 | `uio_out[n]` (with `uio_oe[n]`) | `uio_in[n]` |
| 8-12 | `uo_out[n-8]` | `ui_in[n-8]` |
| 13-14 | `uo_out[n-8]` | always 0 |
| 15 | nowhere | always 0 |

All pin inputs pass through a 2-flop synchronizer, so engines see them 2 cycles late.

Open-drain mode (`PIN_OD` register, pins 0-7 only): `uio_out = 0` and
`uio_oe = ~pin_out`. Output value 1 releases the line (an external pull-up makes it high),
0 pulls it low. Pin direction (`PINDIRS`) is ignored for open-drain pins.
After reset, all pin output values are 1, all directions are input, and open-drain is off.

## Engines

Each engine has:

- `PC` (6 bits), `X`, `Y` (16 bits)
- `OSR` output shift register and `ISR` input shift register (16 bits each), with
  shift counters (0-16)
- A clock divider: the engine advances one step every `CLKDIV` system clocks (0 and 1 both mean every clock)
- A 4-entry TX FIFO (host to engine) and a 4-entry RX FIFO (engine to host), 16 bits wide

A restart (`CTRL[7:4]`) clears X, Y, ISR, the delay, the divider and any IRQ
wait, and marks the OSR empty (shift count 16) so the first OUT or PULL fetches
fresh data. The PC is not changed: the host sets it through the `PC` register.
By convention programs start at their `.wrap_target`.

On each engine tick:

1. If a delay is pending, count it down and do nothing else.
2. Otherwise fetch `imem[PC]`. Apply side-set pins (every tick, even while stalled).
3. If the instruction's condition is not met (WAIT not satisfied, FIFO full or empty with blocking), stall: PC stays put.
4. Otherwise execute it, load the delay counter, and move PC:
   jump target if a jump was taken, else `wrap_bottom` if `PC == wrap_top`, else `PC + 1` (mod 64).

## Instruction format

```
 15  13 12     9 8                 0
+------+--------+-------------------+
|  op  | delay/ |      argument     |
|      |side-set|                   |
+------+--------+-------------------+
```

The 4-bit middle field is split per engine by `ss_count` (0-2) and `ss_opt`:

| ss_count | ss_opt | Field layout | Max delay |
|---|---|---|---|
| 0 | - | `dddd` | 15 |
| 1 | 0 | `sddd` | 7 |
| 2 | 0 | `ssdd` | 3 |
| 1 | 1 | `esdd` | 3 |
| 2 | 1 | `essd` | 1 |

`s` bits are side-set values (bit i drives pin `ss_base + i`), `d` bits are a
delay in ticks after the instruction, and `e` (optional side-set) enables the
side-set for that instruction. Without `ss_opt`, every instruction drives the
side-set pins.

| op | Name | Argument bits |
|---|---|---|
| 0 | `JMP` | `[8:6]` condition, `[5:0]` address |
| 1 | `WAIT` | `[8]` polarity, `[7:6]` source, `[3:0]` index |
| 2 | `IN` | `[8:6]` source, `[3:0]` bit count (0 means 16) |
| 3 | `OUT` | `[8:6]` destination, `[3:0]` bit count (0 means 16) |
| 4 | `PUSH`/`PULL` | `[7]` 0 = PUSH, 1 = PULL; `[6]` iffull/ifempty; `[5]` block |
| 5 | `MOV` | `[8:6]` destination, `[4:3]` operation, `[2:0]` source |
| 6 | `IRQ` | `[6]` clear, `[5]` wait, `[1:0]` index |
| 7 | `SET` | `[8:6]` destination, `[4:0]` value |

### JMP conditions

| Code | Syntax | Jumps when |
|---|---|---|
| 0 | (none) | always |
| 1 | `!x` | X == 0 |
| 2 | `x--` | X != 0 (X is decremented either way) |
| 3 | `!y` | Y == 0 |
| 4 | `y--` | Y != 0 (Y is decremented either way) |
| 5 | `x!=y` | X != Y |
| 6 | `pin` | logical pin `jmp_pin` is 1 |
| 7 | `!osre` | OSR not empty (shift count < pull threshold) |

### WAIT

Stalls until the selected bit equals the polarity.

| Source | Syntax | Bit |
|---|---|---|
| 0 | `gpio n` | logical pin n |
| 1 | `pin n` | logical pin `(in_base + n) mod 16` |
| 2 | `irq n` | IRQ flag n (0-3). Waiting for 1 clears the flag when the wait completes. |
| 3 | (reserved) | never stalls |

### IN / OUT / MOV sources and destinations

| Code | IN source | OUT destination | MOV destination | MOV source |
|---|---|---|---|---|
| 0 | `pins` | `pins` | `pins` | `pins` |
| 1 | `x` | `x` | `x` | `x` |
| 2 | `y` | `y` | `y` | `y` |
| 3 | `null` (zeros) | `null` | (no effect) | `null` (zero) |
| 4 | (zeros) | `pindirs` | `pindirs` | (zero) |
| 5 | (zeros) | `pc` | `pc` | `status` |
| 6 | `isr` | `isr` | `isr` | `isr` |
| 7 | `osr` | (no effect) | `osr` | `osr` |

- `pins` as a source reads 16 bits starting at `in_base` (bit i = pin `in_base + i`).
- `pins`/`pindirs` as a destination write `out_count` pins starting at `out_base`.
- `status` is 0xFFFF when the TX FIFO is empty, otherwise 0.
- MOV operations: 0 = copy, 1 = invert, 2 = bit-reverse, 3 = copy.
- MOV to `isr`/`osr` resets that register's shift count to 0. OUT to `isr` sets the ISR shift count to n.

### Shifting (n = 1-16)

- OUT, shift right (LSB first): data = low n bits of OSR, OSR >>= n.
- OUT, shift left (MSB first): data = top n bits of OSR, OSR <<= n.
- IN, shift right: new bits enter at the top (ISR = (ISR >> n) | (data << (16-n))).
- IN, shift left: new bits enter at the bottom (ISR = (ISR << n) | data).
- Shift counts saturate at 16.

**Autopull** (lazy): when an OUT executes with the OSR count at or above the pull
threshold, the OSR is first refilled from the TX FIFO in the same tick. If the
FIFO is empty, the OUT stalls.

**Autopush**: when an IN brings the ISR count to or above the push threshold, the
new ISR value is pushed to the RX FIFO and the ISR is cleared in the same tick. If
the RX FIFO is full, the IN stalls.

Thresholds are 5-bit fields where 0 means 16; values above 16 act as 16.

### PUSH / PULL

- `push`: RX FIFO <- ISR, ISR and count cleared. With `iffull`, does nothing
  unless the ISR count has reached the threshold. If the FIFO is full: `block`
  stalls; `noblock` drops the data (ISR is still cleared).
- `pull`: OSR <- TX FIFO, count cleared. With `ifempty`, does nothing unless the
  OSR count has reached the threshold. If the FIFO is empty: `block` stalls;
  `noblock` copies X into the OSR.

### IRQ

Four flags shared by all engines and readable/clearable by the host.
`irq set n` sets flag n. `irq clear n` clears it. `irq wait n` sets it and stalls
until something (another engine or the host) clears it.
If an engine sets and another clears the same flag in the same cycle, set wins.

### SET

Writes the 5-bit value to `pins` (`set_count` pins from `set_base`), `x`, `y`
(zero-extended) or `pindirs` (code 4). Other codes have no effect.

### Pin write priority

Within an engine, side-set overrides an OUT/SET/MOV write to the same pin in the same tick.
Across engines, the higher-numbered engine wins. Host writes to `PIN_OUT`/`PIN_OE` have the lowest priority.

## Host SPI interface

SPI mode 0, MSB first, SCK up to `clk / 12` (2.5 MHz at the 30 MHz design clock).
All SPI inputs are oversampled through synchronizers, so MISO changes about 3
system clocks after each SCK falling edge.

```
CS_n low | cmd byte: [7] 1=read 0=write, [6:0] address | 16-bit word | 16-bit word | ... | CS_n high
```

Each 16-bit word repeats the access to the same address, so you can stream a
whole program into `IMEM_DATA` or drain a FIFO in one transaction. Read side
effects (FIFO pop, address increment) happen only once a word has been fully
clocked out.

### Register map

| Addr | Name | Access | Bits |
|---|---|---|---|
| 0x00 | `CTRL` | RW | `[3:0]` engine enable. Write-only pulses: `[7:4]` restart engine (clears shift regs, counts, delay, divider), `[11:8]` clear engine FIFOs |
| 0x01 | `STATUS` | R | `[3:0]` TX full, `[7:4]` TX empty, `[11:8]` RX full, `[15:12]` RX empty |
| 0x02 | `IRQ` | RW | Read `[3:0]` flags. Write `[3:0]` = 1 clears, `[7:4]` = 1 sets |
| 0x03 | `IMEM_ADDR` | RW | `[5:0]` |
| 0x04 | `IMEM_DATA` | RW | Access `imem[IMEM_ADDR]`, then `IMEM_ADDR++`. Reads return 0 while engine 3 is enabled (readback shares engine 3's fetch port) |
| 0x05 | `PIN_OUT` | RW | `[15:0]` pin output values (engines also write this) |
| 0x06 | `PIN_OE` | RW | `[7:0]` pin directions for pins 0-7, 1 = output |
| 0x07 | `PIN_OD` | RW | `[7:0]` open-drain enable for pins 0-7 |
| 0x08 | `PIN_IN` | R | `[15:0]` synchronized logical pin inputs |
| 0x09 | `ID` | R | `0x5045` ("PE") |
| 0x0A | `PIN_SET` | W | Set `PIN_OUT` bits that are 1 (does not disturb other pins) |
| 0x0B | `PIN_CLR` | W | Clear `PIN_OUT` bits that are 1 |
| 0x10 + 8n | `CLKDIV` | RW | Engine n divider |
| 0x11 + 8n | `EXECCTRL` | RW | `[5:0]` wrap_top (reset 63), `[11:6]` wrap_bottom, `[15:12]` jmp_pin |
| 0x12 + 8n | `SHIFTCTRL` | RW | `[0]` autopush, `[1]` autopull, `[2]` IN shifts right (reset 1), `[3]` OUT shifts right (reset 1), `[8:4]` push threshold, `[13:9]` pull threshold |
| 0x13 + 8n | `PINCTRL` | RW | `[3:0]` out_base, `[7:4]` set_base, `[11:8]` ss_base, `[15:12]` in_base |
| 0x14 + 8n | `PINCOUNT` | RW | `[4:0]` out_count (0-16), `[7:5]` set_count (0-5), `[9:8]` ss_count (0-2), `[10]` ss_opt |
| 0x15 + 8n | `FIFO` | RW | Write pushes TX (dropped if full). Read pops RX (0 if empty) |
| 0x16 + 8n | `PC` | RW | Read current PC. Write jumps there (also clears delay and IRQ wait) |
| 0x17 + 8n | `X` | RW | Read/write X (debug, or to pass parameters to a program) |
