"""ProtoEmu host driver for the Tiny Tapeout demo board (MicroPython, RP2350).

Bit-bangs the host SPI port through the demo board's project I/O:
ui[7] CS_n, ui[6] SCK, ui[5] MOSI, uo[7] MISO.

    from protoemu_tt import ProtoEmu
    pe = ProtoEmu()          # selects the project, clocks it at 60 MHz, resets it
    print(hex(pe.read(0x09)))   # 0x5045

Demo (put a jumper between uio[0] and uio[1]):

    import demo_writes
    pe.uart_loopback(b"hello")
"""

from ttboard.demoboard import DemoBoard
from ttboard.mode import RPMode

CS, SCK, MOSI = 0x80, 0x40, 0x20
CTRL, STATUS, ID = 0x00, 0x01, 0x09


def ereg(n, off):
    return 0x10 + 8 * n + off


class ProtoEmu:
    def __init__(self, clock_hz=60_000_000):
        tt = DemoBoard.get()
        tt.shuttle.tt_um_azharap_protoemu.enable()
        tt.mode = RPMode.ASIC_RP_CONTROL
        tt.clock_project_PWM(clock_hz)
        self.tt = tt
        self.ui = CS
        tt.input_byte = self.ui
        tt.reset_project(True)
        tt.reset_project(False)

    def _set(self, v):
        self.ui = v
        self.tt.input_byte = v

    def _byte(self, out):
        got = 0
        for i in range(7, -1, -1):
            self._set((self.ui & ~MOSI) | (MOSI if (out >> i) & 1 else 0))
            got = (got << 1) | ((self.tt.output_byte >> 7) & 1)
            self._set(self.ui | SCK)
            self._set(self.ui & ~SCK)
        return got

    def write(self, addr, *words):
        self._set(self.ui & ~CS)
        self._byte(addr & 0x7F)
        for w in words:
            self._byte(w >> 8)
            self._byte(w & 0xFF)
        self._set(self.ui | CS)

    def read(self, addr):
        self._set(self.ui & ~CS)
        self._byte(0x80 | addr)
        v = (self._byte(0) << 8) | self._byte(0)
        self._set(self.ui | CS)
        return v

    def apply(self, writes):
        for a, v in writes:
            self.write(a, v)

    def uart_loopback(self, data):
        import demo_writes
        self.write(CTRL, 0x0FF0)
        self.apply(demo_writes.UART_LOOPBACK)
        self.write(CTRL, 0x3)
        got = []
        for b in data:
            self.write(ereg(0, 5), b)
            while (self.read(STATUS) >> 13) & 1:   # wait for engine 1 RX
                pass
            got.append(self.read(ereg(1, 5)) & 0xFF)
        print("sent", data, "received", bytes(got))
        return bytes(got) == data
