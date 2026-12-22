## How it works

ProtoEmu is a programmable protocol emulator. Instead of fixed UART, SPI or I2C
blocks, it has four small engines that run tiny programs with cycle-exact pin
timing, so protocols are written in firmware and new ones can be added after
fabrication.

- 4 engines, each with a PC, X/Y scratch registers, 16-bit input and output
  shift registers, a clock divider and 4-entry TX/RX FIFOs
- 64-word program memory shared by all engines
- 8 instructions (JMP, WAIT, IN, OUT, PUSH/PULL, MOV, IRQ, SET) with per-instruction
  delays and side-set pins, similar to the RP2040 PIO
- Hardware open-drain mode per pin, so I2C needs no direction tricks
- 16 logical pins: 8 bidirectional (uio), 7 output-only (uo), 5 input-only (ui)
- Host SPI port to load programs, configure engines, move data and debug
  (read/write each engine's PC and X register while it runs)

Example programs (in `sw/programs`): UART TX and RX, SPI controller in all four
modes, and an I2C controller. All four can run at once on the 8 uio pins.

Full details: `docs/architecture.md`.

## How to test

1. Connect a host (the RP2350 on the demo board) to the host SPI pins:
   ui[7] CS_n, ui[6] SCK, ui[5] MOSI, uo[7] MISO. SPI mode 0, SCK up to clk/12.
2. Read register 0x09: it returns 0x5045.
3. Assemble a program with `python -m protoemu.asm sw/programs/uart.pemu`,
   write it to `IMEM_DATA` (0x04), configure an engine and enable it in `CTRL` (0x00).
4. Clock the design at 30 MHz (its timing target). For UART TX at 115200 baud: load `uart_tx`, set CLKDIV = 33,
   out/set base = pin 0, make pin 0 an output, enable the engine and write bytes to
   the engine's FIFO register. They come out on uio[0].

`sw/protoemu/driver.py` turns a protocol and pin choice into the list of register
writes, so a host only needs a `write(addr, value)` function.

## External hardware

- I2C needs pull-up resistors (for example 4.7 kOhm to 3.3 V) on SDA and SCL.
- Other protocols connect directly at 3.3 V logic levels.
