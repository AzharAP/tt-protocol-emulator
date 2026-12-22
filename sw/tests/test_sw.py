"""Unit tests for the assembler and the golden model (run with pytest from sw/)."""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from protoemu.asm import AsmError, assemble  # noqa: E402
from protoemu.model import Chip  # noqa: E402
from protoemu import driver as drv  # noqa: E402


def one(src):
    return list(assemble(src).values())[0]


def test_encodings():
    p = one("""
    .program t
        jmp x-- 5
        wait 1 pin 3
        in pins, 8
        out pindirs, 16
        pull ifempty noblock
        push iffull block
        mov osr, ::x
        irq wait 2
        set pindirs, 31 [15]
    """)
    assert p.words == [
        0x0085,                       # jmp x--, 5
        0x2000 | (1 << 8) | (1 << 6) | 3,
        0x4000 | 8,
        0x6000 | (4 << 6) | 0,        # 16 encodes as 0
        0x8000 | 0x80 | 0x40,
        0x8000 | 0x40 | 0x20,
        0xA000 | (7 << 6) | (2 << 3) | 1,
        0xC000 | 0x20 | 2,
        0xE000 | (15 << 9) | (4 << 6) | 31,
    ]


def test_sideset_fields():
    p = one(".program t\n.side_set 2\n nop side 3 [3]\n")
    assert (p.words[0] >> 9) & 15 == 0b1111
    p = one(".program t\n.side_set 1 opt\n nop side 1 [3]\n nop\n")
    assert (p.words[0] >> 9) & 15 == 0b1111
    assert (p.words[1] >> 9) & 15 == 0
    with pytest.raises(AsmError):
        one(".program t\n.side_set 1\n nop\n")          # side-set required
    with pytest.raises(AsmError):
        one(".program t\n.side_set 2 opt\n nop [2]\n")  # only 1 delay bit left


def test_relocation():
    p = one(".program t\nloop:\n jmp loop\n")
    assert p.info(10)["words"] == [10]


def test_example_programs_assemble():
    for name in ("uart", "spi", "i2c"):
        progs = drv.load_programs(name)
        assert progs
        for p in progs.values():
            assert 0 < len(p.words) <= 64


def run(chip, cycles, ui=0, uio=0xFF):
    for _ in range(cycles):
        chip.step(ui, uio)


def test_model_uart_tx_waveform():
    """The model sends 'A' (0x41) as start, LSB-first data, stop."""
    chip = Chip()
    p, s = drv.uart_tx(0, tx=0, clkdiv=1, origin=0)
    chip.imem[:len(p.words)] = p.info(0)["words"]
    for addr, v in s.writes:
        off = addr - 0x10
        if off == drv.PC:
            chip.eng[0].pc = v
        else:
            chip.eng[0].cfg.write(off, v)
    chip.eng[0].tx.q = [0x41]
    chip.en = 1
    trace = []
    for _ in range(120):
        chip.step(0, 0xFF)
        trace.append(chip.pin_out & 1)
    start = trace.index(0)
    bits = [trace[start + 4 + 8 * i] for i in range(10)]
    assert bits == [0, 1, 0, 0, 0, 0, 0, 1, 0, 1]
