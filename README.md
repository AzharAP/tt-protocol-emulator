![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# ProtoEmu: a programmable protocol emulator ASIC

An open-source chip for Tiny Tapeout (IHP 130nm, 8x4 tiles), built for the
[Jane Street protocol emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/).

Four small programmable engines toggle and sample pins with cycle-exact
timing, so UART, SPI, I2C and other protocols are firmware instead of fixed
hardware. Inspired by the RP2040 PIO, with hardware open-drain pins and host
debug access added.

| | |
|---|---|
| Engines | 4, each with PC, X, Y, 16-bit shift registers, clock divider, 4-deep TX/RX FIFOs |
| Program memory | 64 x 16-bit words, shared |
| Pins | 8 bidirectional (with per-pin open-drain), 7 output-only, 5 input-only |
| Host interface | SPI target: load programs, configure, move data, read/write PC and X |
| Protocols shown | UART TX/RX, SPI controller (modes 0-3), I2C controller, all four at once |

## Repository layout

| Path | What's there |
|---|---|
| `docs/architecture.md` | Full spec: ISA, register map, pinout, timing |
| `docs/info.md` | Tiny Tapeout datasheet page |
| `src/` | Verilog RTL (`project.v` top, `pe_engine.v`, `pe_fifo.v`, `pe_host_spi.v`) |
| `sw/protoemu/model.py` | Cycle-accurate Python golden model |
| `sw/protoemu/asm.py` | Assembler (pioasm-style syntax) |
| `sw/protoemu/driver.py` | Turns protocol + pin choices into register writes |
| `sw/programs/` | Example programs: `uart.pemu`, `spi.pemu`, `i2c.pemu` |
| `test/` | cocotb tests (RTL and gate-level) |

## Verification

- **Random differential testing:** random programs and configurations run on
  the RTL and the Python model side by side. Every cycle, all pins, every
  engine's PC, X, Y, ISR, OSR, FIFO levels and the IRQ flags must match.
- **Protocol tests** against behavioral device models: UART in both directions at
  115200 baud, SPI in all four modes against an SPI target, I2C writes, reads
  with repeated START and address NACK against an EEPROM-like target, and all of
  them running on four engines at once.
- The same tests run on the gate-level netlist in CI.

Run them with:

```sh
pip install -r test/requirements.txt
cd test && make            # RTL
```

## Assembling a program

```sh
cd sw
python -m protoemu.asm programs/uart.pemu
```

## Status

Work in progress for the January 18, 2027 deadline.
