# Walkthrough: how ProtoEmu works

This is the guided tour. Read it top to bottom with the source files open.
`docs/architecture.md` is the reference spec; this file explains the "why".

## 1. The big idea

Protocols like UART, SPI and I2C are just pins changing at the right times.
A CPU can do that in software ("bit-banging"), but a normal CPU has jittery
timing because of interrupts, caches and branches. ProtoEmu's engines are tiny
CPUs where **every instruction takes exactly one tick**, plus an optional delay.
So if you write a program, you know exactly when each pin changes.

## 2. One engine, one tick

Open `src/pe_engine.v`. Every system clock:

1. **Divider.** `div_cnt` counts up to `CLKDIV`. Only when it wraps does a
   *tick* happen. This is how a 30 MHz chip runs a 115200 baud UART.
2. **Delay.** If the last instruction had `[n]`, the engine waits n ticks.
3. **Fetch.** `instr = imem[pc]`. Program memory is a 64-entry register array
   in `project.v`, so the read is combinational: no pipeline, no hazards.
4. **Decode and execute.** The big `case (op)` block computes the *next*
   values of every register (`x_n`, `osr_n`, ...) and whether the instruction
   **stalls** (a WAIT that isn't satisfied, a PULL from an empty FIFO, ...).
5. **Commit.** If not stalled, the next values are written on the clock edge
   and the PC moves on. If stalled, nothing changes and the same instruction
   is tried again on the next tick.

Pins are not written directly. Each engine outputs a *value* and a *mask* for
this cycle (`out_val`, `out_msk`), and `project.v` merges the four engines'
requests into `pin_out`. That's how four engines share 16 pins safely.

## 3. Walking through a UART byte

`sw/programs/uart.pemu`, `uart_tx`, with CLKDIV = 33 at 30 MHz (8 ticks per bit):

```
pull                ; 1. stall until the host writes a byte into the TX FIFO
set x, 7            ; 2. loop counter: 8 bits
set pins, 0  [7]    ; 3. start bit: pin low for 1 + 7 = 8 ticks
bitloop:
out pins, 1  [6]    ; 4. shift 1 bit out of the OSR onto the pin, 7 ticks
jmp x-- bitloop     ; 5. 1 more tick (8 total per bit), loop 8 times
set pins, 1  [7]    ; 6. stop bit, 8 ticks
```

Things to notice:
- Timing comes from counting ticks, and delays fill out each bit to exactly 8.
- `out pins, 1` takes the lowest bit of the OSR because OUT shifts right
  (LSB first), which is what UART needs.
- Nothing in the hardware knows what UART is. Change the program and it's a
  different protocol.

## 4. Side-set: two pins in one instruction

SPI needs the clock and data to move together. Side-set puts pin values in
spare bits of every instruction:

```
out pins, 1  side 0 [1]   ; MOSI <- next bit AND SCK <- 0
in pins, 1   side 1 [1]   ; sample MISO AND SCK <- 1
```

That's a complete SPI mode 0 controller in 2 instructions.

## 5. Open-drain: why I2C is easy here

I2C lines are shared: anyone may pull them low, nobody drives them high
(resistors pull them up). On the RP2040 you fake this by switching the pin
between input and output. ProtoEmu has an open-drain bit per pin
(`PIN_OD`): writing 0 pulls low, writing 1 lets go. So the I2C program just
writes 0s and 1s like any other pin. Look at `uio_oe` in `project.v`: it's one
line of logic.

## 6. Verification: how we know it works

There are three layers:

1. **A golden model** (`sw/protoemu/model.py`). It's the spec written as
   Python, simple enough to read and trust.
2. **Random differential testing** (`test_random_vs_model` in `test/test.py`).
   Random programs and random settings run on the Verilog and the model at the
   same time. Every clock cycle, the test compares all pins and every engine's
   PC, X, Y, ISR, OSR, FIFO levels and IRQ flags. One mismatch fails the test,
   and it says exactly which cycle and register. A functional coverage check
   then makes sure every instruction, condition and operand actually ran.
3. **Protocol tests** against device models (`test/pe_tb.py`): a UART
   receiver and sender, an SPI target that works in all four modes, and an I2C
   EEPROM. These prove the example programs work, not just the instructions.

Why both? The random test finds bugs nobody thought of in the hardware. The
protocol tests show the whole system does something useful.

## 7. Things to try yourself

- Change `uart_tx` to send 2 stop bits. Rerun `make COCOTB_TEST_FILTER=test_uart` in `test/`.
- Write a program that blinks a pin with `set pins` and delays, and assemble
  it with `python -m protoemu.asm`.
- Break the RTL on purpose (for example, change `x - 16'd1` to `x - 16'd2` in
  the JMP code) and watch the random test catch it.
