"""Testbench helpers: host SPI driver, pin environment and device models."""

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sw"))

from protoemu import driver as drv  # noqa: E402

GL = os.environ.get("GATES") == "yes" or os.environ.get("PE_GL") == "1"
CLK_NS = 33          # ~30 MHz, the design clock target
HALF = 6             # host SCK half period in system clocks (SCK = clk / 12)

CS_BIT, SCK_BIT, MOSI_BIT = 0x80, 0x40, 0x20


def val(sig):
    v = sig.value
    if not v.is_resolvable:
        raise ValueError(f"{sig._name} has X/Z bits: {v}")
    return int(v)


class Tb:
    def __init__(self, dut):
        self.dut = dut
        self.ui = CS_BIT
        self.cycle = 0
        self.hooks = []
        self.rises = 0
        self.last_rise = 0
        self.top = None if GL else dut.user_project

    async def start(self):
        d = self.dut
        cocotb.start_soon(Clock(d.clk, CLK_NS, unit="ns").start())
        d.ena.value = 1
        d.ui_in.value = self.ui
        d.uio_in.value = 0
        d.rst_n.value = 0
        await ClockCycles(d.clk, 5)
        d.rst_n.value = 1
        await self.wait(4)
        # Program memory has no reset. Clear it so gate-level simulation doesn't
        # spread X values through the (disabled) engines' logic.
        await self.write(drv.IMEM_ADDR, 0)
        await self.write(drv.IMEM_DATA, *([0] * 64))
        await self.write(drv.IMEM_ADDR, 0)
        # Same for the FIFO storage: fill it once, then empty the FIFOs.
        # TX from the host; RX by letting every engine run `push` (ISR = 0).
        for n in range(4):
            await self.write(drv.ereg(n, drv.FIFO), 0, 0, 0, 0)
        await self.write(drv.IMEM_DATA, 0x8020)          # imem[0] = push block
        await self.write(drv.CTRL, 0x000F)
        await self.wait(16)
        await self.write(drv.CTRL, 0x0FF0)               # stop, restart, clear FIFOs
        await self.write(drv.IMEM_ADDR, 0)
        await self.write(drv.IMEM_DATA, 0)
        await self.write(drv.IMEM_ADDR, 0)
        for n in range(4):
            await self.write(drv.ereg(n, drv.PC), 0)
        # pin_out feeds back into itself, so an X that leaked in while storage was
        # still uninitialized would stay trapped there in simulation. Rewrite it.
        await self.write(drv.PIN_OUT, 0xFFFF)

    # ----- time --------------------------------------------------------
    async def tick(self):
        """Wait for one falling edge (all driving and sampling happens there)."""
        await FallingEdge(self.dut.clk)
        self.cycle += 1
        for h in list(self.hooks):
            h(self.cycle)

    async def wait(self, n):
        for _ in range(n):
            await self.tick()

    def set_ui(self, v):
        self.ui = v & 0xFF
        self.dut.ui_in.value = self.ui

    def set_ui_pins(self, v):
        """Drive ui_in[4:0] (logical pins 8-12) without touching the host SPI pins."""
        self.set_ui((self.ui & 0xE0) | (v & 0x1F))

    # ----- host SPI ----------------------------------------------------
    async def _byte(self, out):
        got = 0
        for i in range(7, -1, -1):
            bit = (out >> i) & 1
            self.set_ui((self.ui & ~MOSI_BIT) | (MOSI_BIT if bit else 0))
            await self.wait(HALF)
            got = (got << 1) | int(self.dut.uo_out.value[7])   # MISO only
            self.set_ui(self.ui | SCK_BIT)
            self.last_rise = self.cycle
            self.rises += 1
            await self.wait(HALF)
            self.set_ui(self.ui & ~SCK_BIT)
        return got

    async def write(self, addr, *words):
        self.set_ui(self.ui & ~CS_BIT)
        await self.wait(HALF)
        await self._byte(addr & 0x7F)
        for w in words:
            await self._byte((w >> 8) & 0xFF)
            await self._byte(w & 0xFF)
        await self.wait(HALF)
        self.set_ui(self.ui | CS_BIT)
        await self.wait(HALF)

    async def read(self, addr, n=1):
        self.set_ui(self.ui & ~CS_BIT)
        await self.wait(HALF)
        await self._byte(0x80 | (addr & 0x7F))
        out = []
        for _ in range(n):
            hi = await self._byte(0)
            lo = await self._byte(0)
            out.append((hi << 8) | lo)
        await self.wait(HALF)
        self.set_ui(self.ui | CS_BIT)
        await self.wait(HALF)
        return out if n > 1 else out[0]

    async def apply(self, writes):
        """Apply a list of (addr, value) writes, merging runs to the same address."""
        i = 0
        while i < len(writes):
            a = writes[i][0]
            words = []
            while i < len(writes) and writes[i][0] == a:
                words.append(writes[i][1])
                i += 1
            await self.write(a, *words)

    async def load(self, prog, origin=None):
        await self.apply(drv.program_writes(prog, origin))

    async def setup_pins(self, setups, extra_high=0):
        oe = od = 0
        for s in setups:
            oe |= s.oe
            od |= s.od
        await self.write(drv.PIN_OD, od)
        await self.write(drv.PIN_OE, oe)

    async def fifo_read_all(self, n):
        """Drain engine n's RX FIFO."""
        out = []
        while True:
            st = await self.read(drv.STATUS)
            if (st >> (12 + n)) & 1:
                return out
            out.append(await self.read(drv.ereg(n, drv.FIFO)))


# -------------------------------------------------------------------- pin env
class PinEnv:
    """Resolves the 8 uio lines each cycle: chip drivers, external devices and pull-ups.

    Lines are wired-AND: any driver pulling low wins; undriven lines float high.
    """

    def __init__(self, tb):
        self.tb = tb
        self.devices = []
        self.lines = 0xFF
        tb.hooks.append(self._step)

    def _step(self, cycle):
        d = self.tb.dut
        out = val(d.uio_out)
        oe = val(d.uio_oe)
        line = 0xFF
        for i in range(8):
            if (oe >> i) & 1 and not (out >> i) & 1:
                line &= ~(1 << i)
        for dev in self.devices:
            line &= dev.drive | ~dev.drive_mask
        self.lines = line & 0xFF
        d.uio_in.value = self.lines
        for dev in self.devices:
            dev.step(self.lines, cycle)


class Device:
    drive = 0xFF
    drive_mask = 0

    def set_pin(self, pin, v):
        self.drive_mask |= 1 << pin
        if v:
            self.drive |= 1 << pin
        else:
            self.drive &= ~(1 << pin)

    def release(self, pin):
        self.drive_mask &= ~(1 << pin)
        self.drive |= 1 << pin


class UartMonitor(Device):
    """Decodes 8N1 frames on a line."""

    def __init__(self, pin, cycles_per_bit):
        self.pin, self.cpb = pin, cycles_per_bit
        self.bytes, self.errors = [], 0
        self.state, self.t, self.prev = None, 0, 1

    def step(self, lines, cycle):
        b = (lines >> self.pin) & 1
        if self.state is None:
            if self.prev == 1 and b == 0:
                self.state, self.t, self.bits = 0, cycle + self.cpb * 3 // 2, []
        elif cycle == self.t:
            if len(self.bits) < 8:
                self.bits.append(b)
                self.t += self.cpb
            else:
                if b != 1:
                    self.errors += 1
                self.bytes.append(sum(v << i for i, v in enumerate(self.bits)))
                self.state = None
        self.prev = b


class UartDriver(Device):
    """Sends bytes as 8N1 frames."""

    def __init__(self, pin, cycles_per_bit, data, gap=0):
        self.pin, self.cpb = pin, cycles_per_bit
        self.bits = []
        for byte in data:
            frame = [0] + [(byte >> i) & 1 for i in range(8)] + [1] * (1 + gap)
            for v in frame:
                self.bits += [v] * self.cpb
        self.set_pin(pin, 1)
        self.started = False

    def step(self, lines, cycle):
        if self.bits:
            self.set_pin(self.pin, self.bits.pop(0))

    @property
    def done(self):
        return not self.bits


class SpiTarget(Device):
    """SPI target for any mode. CS is active low."""

    def __init__(self, mode, sck, mosi, miso, cs, reply):
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.stream = [(b >> (7 - i)) & 1 for b in reply for i in range(8)]
        self.k = 0
        self.rx_bits = []
        self.prev_sck = self.cpol
        self.prev_cs = 1
        self.set_pin(miso, 1)
        self.clock_errors = 0

    def _out(self):
        self.set_pin(self.miso, self.stream[self.k] if self.k < len(self.stream) else 1)

    def step(self, lines, cycle):
        cs = (lines >> self.cs) & 1
        sck = (lines >> self.sck) & 1
        if self.prev_cs == 1 and cs == 0:
            if sck != self.cpol:
                self.clock_errors += 1
            if self.cpha == 0:
                self._out()
        if cs == 0 and sck != self.prev_sck:
            leading = self.prev_sck == self.cpol
            if leading == (self.cpha == 0):   # sample edge
                self.rx_bits.append((lines >> self.mosi) & 1)
                self.k += 1
            else:                             # shift edge
                self._out()
        self.prev_cs, self.prev_sck = cs, sck

    @property
    def rx_bytes(self):
        bits = self.rx_bits
        return [sum(bits[i * 8 + j] << (7 - j) for j in range(8)) for i in range(len(bits) // 8)]


class I2cTarget(Device):
    """I2C target with a register pointer, like a small EEPROM."""

    def __init__(self, sda, scl, address, mem=None):
        self.sda, self.scl, self.addr = sda, scl, address
        self.mem = dict(mem or {})
        self.ptr = 0
        self.prev = (1, 1)
        self.state = "idle"
        self.log = []
        self.bits = []
        self.ack_next = False
        self.first = True
        self.reading = False
        self.tx_byte = 0
        self.bit_i = 0

    def step(self, lines, cycle):
        sda = (lines >> self.sda) & 1
        scl = (lines >> self.scl) & 1
        psda, pscl = self.prev
        self.prev = (sda, scl)
        if pscl and scl and psda and not sda and self.drive_mask == 0:
            self.state, self.bits, self.first = "rx", [], True
            self.log.append("S")
            return
        if pscl and scl and not psda and sda and self.drive_mask == 0:
            self.state = "idle"
            self.log.append("P")
            return
        if self.state == "idle":
            return
        if not pscl and scl:  # rising SCL: sample
            if self.state == "rx":
                self.bits.append(sda)
            elif self.state == "tx_ack":
                self.master_ack = sda
        if pscl and not scl:  # falling SCL: change SDA
            if self.state == "rx" and len(self.bits) == 8:
                byte = sum(b << (7 - i) for i, b in enumerate(self.bits))
                self.bits = []
                if self.first:
                    self.first = False
                    if byte >> 1 == self.addr:
                        self.log.append(("addr", byte))
                        self.set_pin(self.sda, 0)
                        self.state = "ack_rd" if byte & 1 else "ack_wr"
                        self.got_ptr = False
                    else:
                        self.log.append(("nack_addr", byte))
                        self.state = "idle"
                else:
                    self.log.append(("w", byte))
                    if not self.got_ptr:
                        self.ptr, self.got_ptr = byte, True
                    else:
                        self.mem[self.ptr] = byte
                        self.ptr = (self.ptr + 1) & 0xFF
                    self.set_pin(self.sda, 0)
                    self.state = "ack_wr"
            elif self.state == "ack_wr":
                self.release(self.sda)
                self.state = "rx"
            elif self.state in ("ack_rd", "tx_next"):
                self.tx_byte = self.mem.get(self.ptr, 0)
                self.ptr = (self.ptr + 1) & 0xFF
                self.bit_i = 0
                self.set_pin(self.sda, (self.tx_byte >> 7) & 1)
                self.state = "tx"
            elif self.state == "tx":
                self.bit_i += 1
                if self.bit_i < 8:
                    self.set_pin(self.sda, (self.tx_byte >> (7 - self.bit_i)) & 1)
                else:
                    self.release(self.sda)
                    self.state = "tx_ack"
                    self.log.append(("r", self.tx_byte))
            elif self.state == "tx_ack":
                if self.master_ack == 0:
                    self.state = "tx_next"
                    # present the next byte's first bit right away
                    self.step_tx_next()
                else:
                    self.state = "idle_wait"

    def step_tx_next(self):
        self.tx_byte = self.mem.get(self.ptr, 0)
        self.ptr = (self.ptr + 1) & 0xFF
        self.bit_i = 0
        self.set_pin(self.sda, (self.tx_byte >> 7) & 1)
        self.state = "tx"
