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

## How the human was involved

Azhar set up the Tiny Tapeout flow, chose the competition and goals, and
reviews the design. The plan is for him to understand every part of it well
enough to explain and modify it.
