# How AI tools were used

The competition asks entrants to describe their use of AI tools. This file is
kept up to date as the project goes.

## Tools

- Claude (Anthropic), working in a chat session with access to this repository.

## What Claude did

- Proposed the architecture (PIO-style engines with hardware open-drain pins,
  optional side-set and host debug access) and wrote `docs/architecture.md`.
- Wrote the cycle-accurate Python model, the assembler, the RTL, the example
  programs and the cocotb testbench, including the device models (UART, SPI
  target, I2C target).
- Ran the simulations and fixed the failures they found.

## What the tests caught

- A testbench bug where the model's engines were never enabled (caught on the
  first differential run, cycle 1).
- A harness bug where the model stopped one write too early when the host
  disabled the engines, so late FIFO pushes were missing.
- A real program bug: the I2C program started at address 0, which is the START
  handler, so enabling the engine emitted a spurious START. Fixed by starting
  engines at `.wrap_target`.
- A UART test artifact: the simulated sender started mid-frame before the
  receiver was enabled.

## Physical design iterations

1. First hardening run: fit easily (39% utilization) and met 60 MHz before
   routing, but detailed routing failed: global routing overflowed Metal3 by
   about 22K, because 5 read ports (4 engines + host) fanned out of the
   1024-flop program memory. Fix: the host now borrows engine 3's read port, and
   placement density dropped from 60% to 45%.
2. Second run routed with 0 DRC violations, but post-route timing at the slow
   corner (1.08 V, 125 C) only reached 36.8 MHz. The clock target moved to 30 MHz.
3. Third run: worst corner 38.5 MHz, typical 60.7 MHz, about 44% utilization,
   precheck passed. Gate-level tests: all protocol tests and the random
   comparison passed on gates. The register test hit X values that came from
   storage with no reset (program memory and FIFO storage) propagating
   pessimistically through the disabled engines' logic in simulation. The
   testbench now initializes that storage at startup, as a real host would.
4. Tracing it took two more gate-level runs. Logging every X net showed 1,220 X
   nets, which pointed at the RX FIFO storage. Initializing that left 16 X nets,
   and the only named one was `pin_out[5]`. Because `pin_out` feeds back into its
   own next value, an X that leaked in during startup stays trapped there in
   simulation (in silicon the flop simply holds 0 or 1). The testbench now
   rewrites `PIN_OUT` after initialization, which a real host does anyway.

## How the human was involved

Azhar set up the Tiny Tapeout flow, chose the competition and goals, and
reviews the design. The plan is for him to understand every part of it well
enough to explain and modify it.
