"""Host-side helpers: turn programs and pin choices into register writes.

Everything here returns plain lists of (address, value) writes, so the same
code drives the cocotb testbench and real hardware (any SPI host that can do
`write(addr, value)`).
"""

import os

from .asm import assemble

# global registers
CTRL, STATUS, IRQ, IMEM_ADDR, IMEM_DATA = 0x00, 0x01, 0x02, 0x03, 0x04
PIN_OUT, PIN_OE, PIN_OD, PIN_IN, ID = 0x05, 0x06, 0x07, 0x08, 0x09
PIN_SET, PIN_CLR = 0x0A, 0x0B

# per-engine register offsets (base 0x10 + 8 * n)
CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, PINCOUNT, FIFO, PC, X = range(8)

PROGRAM_DIR = os.path.join(os.path.dirname(__file__), "..", "programs")


def ereg(n, off):
    return 0x10 + 8 * n + off


def load_programs(name):
    """Assemble sw/programs/<name>.pemu, returning {program: Program}."""
    with open(os.path.join(PROGRAM_DIR, name + ".pemu")) as f:
        return assemble(f.read())


def program_writes(prog, origin=None):
    """Writes that copy a program into instruction memory."""
    info = prog.info(origin)
    w = [(IMEM_ADDR, info["origin"])]
    w += [(IMEM_DATA, word) for word in info["words"]]
    return w


def engine_writes(n, prog, origin=None, clkdiv=1, out_base=0, out_count=0,
                  set_base=0, set_count=0, ss_base=0, in_base=0, jmp_pin=0,
                  autopush=0, autopull=0, in_shr=1, out_shr=1,
                  push_thresh=0, pull_thresh=0):
    """Configure engine n to run `prog` (already loaded at `origin`)."""
    info = prog.info(origin)
    return [
        (ereg(n, CLKDIV), clkdiv),
        (ereg(n, EXECCTRL), info["wrap_top"] | (info["wrap_bottom"] << 6)
         | (jmp_pin << 12)),
        (ereg(n, SHIFTCTRL), autopush | (autopull << 1) | (in_shr << 2)
         | (out_shr << 3) | (push_thresh << 4) | (pull_thresh << 9)),
        (ereg(n, PINCTRL), out_base | (set_base << 4) | (ss_base << 8)
         | (in_base << 12)),
        (ereg(n, PINCOUNT), out_count | (set_count << 5)
         | (info["ss_count"] << 8) | (info["ss_opt"] << 10)),
        (ereg(n, PC), info["wrap_bottom"]),   # execution starts at .wrap_target
    ]


class Setup:
    """Collects writes plus pin direction/open-drain masks for one engine."""

    def __init__(self, writes, oe=0, od=0, pin_high=0):
        self.writes = writes
        self.oe = oe          # pins 0-7 to make outputs
        self.od = od          # pins 0-7 to make open-drain
        self.pin_high = pin_high


# ---------------------------------------------------------------- protocols
def uart_tx(n, tx, clkdiv, origin=None):
    p = load_programs("uart")["uart_tx"]
    w = engine_writes(n, p, origin, clkdiv=clkdiv, out_base=tx, out_count=1,
                      set_base=tx, set_count=1, out_shr=1)
    return p, Setup(w, oe=(1 << tx) & 0xFF)


def uart_rx(n, rx, clkdiv, origin=None):
    p = load_programs("uart")["uart_rx"]
    w = engine_writes(n, p, origin, clkdiv=clkdiv, in_base=rx, jmp_pin=rx,
                      in_shr=1)
    return p, Setup(w)


def spi(n, mode, sck, mosi, miso, clkdiv, bits=8, origin=None):
    p = load_programs("spi")[f"spi_mode{mode}"]
    auto_pull = mode in (0, 2)
    w = engine_writes(n, p, origin, clkdiv=clkdiv, out_base=mosi, out_count=1,
                      ss_base=sck, in_base=miso, autopush=1,
                      autopull=int(auto_pull), in_shr=0, out_shr=0,
                      push_thresh=bits, pull_thresh=bits)
    return p, Setup(w, oe=((1 << sck) | (1 << mosi)) & 0xFF)


def i2c(n, sda, scl, clkdiv):
    p = load_programs("i2c")["i2c"]
    w = engine_writes(n, p, 0, clkdiv=clkdiv, out_base=sda, out_count=1,
                      set_base=sda, set_count=1, in_base=sda, ss_base=scl,
                      in_shr=0, out_shr=0)
    return p, Setup(w, od=((1 << sda) | (1 << scl)) & 0xFF)


def i2c_start():
    return 0x0000


def i2c_stop():
    return 0x4000


def i2c_write(byte):
    return 0x8000 | ((byte & 0xFF) << 6)


def i2c_read(nack=False):
    return 0xC000 | (int(nack) << 13)
