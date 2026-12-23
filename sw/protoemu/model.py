"""Cycle-accurate golden model of the ProtoEmu chip core.

This models everything after the host SPI port: program memory, engines,
FIFOs, IRQ flags, pin merge and input synchronizers. One call to step()
is one rising edge of the system clock. The RTL is checked against this
model cycle by cycle (see test/test_diff.py).

The spec lives in docs/architecture.md. If this file and the RTL disagree,
one of them has a bug.
"""

from collections import Counter

M16 = 0xFFFF
OP_NAMES = ["jmp", "wait", "in", "out", "pushpull", "mov", "irq", "set"]
FIFO_DEPTH = 4


def mask(n):
    return (1 << n) - 1


def rotl16(v, s):
    s &= 15
    return ((v << s) | (v >> (16 - s))) & M16


def rotr16(v, s):
    s &= 15
    return ((v >> s) | (v << (16 - s))) & M16


def bitrev16(v):
    r = 0
    for i in range(16):
        if v & (1 << i):
            r |= 1 << (15 - i)
    return r


def thresh(t):
    return 16 if t == 0 or t > 16 else t


class Fifo:
    def __init__(self):
        self.q = []

    @property
    def full(self):
        return len(self.q) >= FIFO_DEPTH

    @property
    def empty(self):
        return len(self.q) == 0

    @property
    def head(self):
        return self.q[0] if self.q else 0


class EngineCfg:
    def __init__(self):
        self.clkdiv = 0
        self.wrap_top = 63
        self.wrap_bottom = 0
        self.jmp_pin = 0
        self.autopush = 0
        self.autopull = 0
        self.in_shr = 1
        self.out_shr = 1
        self.push_thresh = 0
        self.pull_thresh = 0
        self.out_base = 0
        self.set_base = 0
        self.ss_base = 0
        self.in_base = 0
        self.out_count = 0
        self.set_count = 0
        self.ss_count = 0
        self.ss_opt = 0

    # Register views, matching docs/architecture.md
    def write(self, off, v):
        if off == 0:
            self.clkdiv = v
        elif off == 1:
            self.wrap_top = v & 63
            self.wrap_bottom = (v >> 6) & 63
            self.jmp_pin = (v >> 12) & 15
        elif off == 2:
            self.autopush = v & 1
            self.autopull = (v >> 1) & 1
            self.in_shr = (v >> 2) & 1
            self.out_shr = (v >> 3) & 1
            self.push_thresh = (v >> 4) & 31
            self.pull_thresh = (v >> 9) & 31
        elif off == 3:
            self.out_base = v & 15
            self.set_base = (v >> 4) & 15
            self.ss_base = (v >> 8) & 15
            self.in_base = (v >> 12) & 15
        elif off == 4:
            self.out_count = min(v & 31, 16)
            self.set_count = min((v >> 5) & 7, 5)
            self.ss_count = min((v >> 8) & 3, 2)
            self.ss_opt = (v >> 10) & 1

    def read(self, off):
        if off == 0:
            return self.clkdiv
        if off == 1:
            return self.wrap_top | (self.wrap_bottom << 6) | (self.jmp_pin << 12)
        if off == 2:
            return (self.autopush | (self.autopull << 1) | (self.in_shr << 2)
                    | (self.out_shr << 3) | (self.push_thresh << 4)
                    | (self.pull_thresh << 9))
        if off == 3:
            return (self.out_base | (self.set_base << 4) | (self.ss_base << 8)
                    | (self.in_base << 12))
        if off == 4:
            return (self.out_count | (self.set_count << 5) | (self.ss_count << 8)
                    | (self.ss_opt << 10))
        return 0


class Engine:
    def __init__(self):
        self.cfg = EngineCfg()
        self.tx = Fifo()
        self.rx = Fifo()
        self.pc = 0
        self.restart()

    def restart(self):
        self.x = 0
        self.y = 0
        self.osr = 0
        self.isr = 0
        self.osr_cnt = 16  # OSR starts empty so the first OUT/PULL fetches data
        self.isr_cnt = 0
        self.delay = 0
        self.div = 0
        self.irq_wait = 0


class Chip:
    def __init__(self):
        self.imem = [0] * 64
        self.eng = [Engine() for _ in range(4)]
        self.en = 0
        self.pin_out = M16
        self.pin_oe = 0
        self.pin_od = 0
        self.irq = 0
        self.sync1 = 0
        self.sync2 = 0
        self.cov = Counter()   # functional coverage, filled as engines execute

    # ----- physical pins -------------------------------------------------
    def outputs(self):
        """(uo_out[6:0], uio_out, uio_oe) from current registered state."""
        lo = self.pin_out & 0xFF
        uio_out = lo & ~self.pin_od & 0xFF
        uio_oe = ((self.pin_od & ~lo) | (~self.pin_od & self.pin_oe)) & 0xFF
        uo = (self.pin_out >> 8) & 0x7F
        return uo, uio_out, uio_oe

    @staticmethod
    def logical_inputs(ui_in, uio_in):
        return (uio_in & 0xFF) | ((ui_in & 0x1F) << 8)

    # ----- one clock edge ------------------------------------------------
    def step(self, ui_in, uio_in):
        pins = self.sync2  # what engines see this cycle
        out_val, out_msk = 0, 0
        oe_val, oe_msk = 0, 0
        irq_set, irq_clr = 0, 0
        tx_pops = [0] * 4
        rx_pushes = [None] * 4

        for n, e in enumerate(self.eng):
            if not (self.en >> n) & 1:
                continue
            r = self._engine_cycle(e, pins)
            if r is None:
                continue
            ov, om, dv, dm, iset, iclr, pop, push = r
            out_val = (out_val & ~om) | (ov & om)
            out_msk |= om
            oe_val = (oe_val & ~dm) | (dv & dm)
            oe_msk |= dm
            irq_set |= iset
            irq_clr |= iclr
            tx_pops[n] = pop
            rx_pushes[n] = push

        self.pin_out = (self.pin_out & ~out_msk) | (out_val & out_msk)
        self.pin_oe = ((self.pin_oe & ~oe_msk) | (oe_val & oe_msk)) & 0xFF
        self.irq = ((self.irq & ~irq_clr) | irq_set) & 0xF
        for n, e in enumerate(self.eng):
            if tx_pops[n]:
                e.tx.q.pop(0)
            if rx_pushes[n] is not None:
                e.rx.q.append(rx_pushes[n])

        self.sync2 = self.sync1
        self.sync1 = self.logical_inputs(ui_in, uio_in)

    def _engine_cycle(self, e, pins):
        """Advance one engine by one system clock.

        Returns None if nothing visible happens outside the engine,
        else (out_val, out_mask, oe_val, oe_mask, irq_set, irq_clr,
        tx_pop, rx_push_value_or_None).
        """
        c = e.cfg
        div = c.clkdiv if c.clkdiv > 1 else 1
        if e.div + 1 < div:
            e.div += 1
            return None
        e.div = 0

        if e.delay:
            e.delay -= 1
            return None

        instr = self.imem[e.pc]
        op = instr >> 13
        dfield = (instr >> 9) & 15
        arg = instr & 0x1FF
        ss = c.ss_count
        if ss and c.ss_opt:
            ss_en = (dfield >> 3) & 1
            ss_val = (dfield >> (3 - ss)) & mask(ss)
            delay = dfield & mask(3 - ss)
        elif ss:
            ss_en, ss_val = 1, dfield >> (4 - ss)
            delay = dfield & mask(4 - ss)
        else:
            ss_en, ss_val, delay = 0, 0, dfield

        ov = om = dv = dm = 0
        iset = iclr = 0
        pop = 0
        push = None

        def pin_write(value, count, base):
            m = mask(count)
            return rotl16(value & m, base), rotl16(m, base)

        in_pins = rotr16(pins, c.in_base)

        stall = False
        jump = None
        n4 = arg & 15
        nbits = 16 if n4 == 0 else n4

        # new register values (default: unchanged)
        x, y = e.x, e.y
        osr, osr_cnt = e.osr, e.osr_cnt
        isr, isr_cnt = e.isr, e.isr_cnt
        irq_wait = e.irq_wait

        if op == 0:  # JMP
            cond = (arg >> 6) & 7
            addr = arg & 63
            if cond == 0:
                take = True
            elif cond == 1:
                take = e.x == 0
            elif cond == 2:
                take = e.x != 0
                x = (e.x - 1) & M16
            elif cond == 3:
                take = e.y == 0
            elif cond == 4:
                take = e.y != 0
                y = (e.y - 1) & M16
            elif cond == 5:
                take = e.x != e.y
            elif cond == 6:
                take = bool((pins >> c.jmp_pin) & 1)
            else:
                take = e.osr_cnt < thresh(c.pull_thresh)
            if take:
                jump = addr

        elif op == 1:  # WAIT
            pol = (arg >> 8) & 1
            src = (arg >> 6) & 3
            idx = arg & 15
            if src == 0:
                bit = (pins >> idx) & 1
            elif src == 1:
                bit = (in_pins >> idx) & 1
            elif src == 2:
                bit = (self.irq >> (idx & 3)) & 1
            else:
                bit = pol
            if bit != pol:
                stall = True
            elif src == 2 and pol == 1:
                iclr |= 1 << (idx & 3)

        elif op == 2:  # IN
            src = (arg >> 6) & 7
            data = {0: in_pins, 1: e.x, 2: e.y, 6: e.isr, 7: e.osr}.get(src, 0)
            data &= mask(nbits)
            if c.in_shr:
                isr = ((e.isr >> nbits) | (data << (16 - nbits))) & M16
            else:
                isr = ((e.isr << nbits) | data) & M16
            isr_cnt = min(16, e.isr_cnt + nbits)
            if c.autopush and isr_cnt >= thresh(c.push_thresh):
                if e.rx.full:
                    stall = True
                else:
                    push = isr
                    isr, isr_cnt = 0, 0

        elif op == 3:  # OUT
            dst = (arg >> 6) & 7
            src_osr, src_cnt = e.osr, e.osr_cnt
            if c.autopull and e.osr_cnt >= thresh(c.pull_thresh):
                if e.tx.empty:
                    stall = True
                else:
                    src_osr, src_cnt = e.tx.head, 0
                    pop = 1
            if not stall:
                if c.out_shr:
                    data = src_osr & mask(nbits)
                    osr = (src_osr >> nbits) & M16
                else:
                    data = (src_osr >> (16 - nbits)) & mask(nbits)
                    osr = (src_osr << nbits) & M16
                osr_cnt = min(16, src_cnt + nbits)
                if dst == 0:
                    ov, om = pin_write(data, c.out_count, c.out_base)
                elif dst == 1:
                    x = data
                elif dst == 2:
                    y = data
                elif dst == 4:
                    dv, dm = pin_write(data, c.out_count, c.out_base)
                elif dst == 5:
                    jump = data & 63
                elif dst == 6:
                    isr, isr_cnt = data, nbits

        elif op == 4:  # PUSH / PULL
            is_pull = (arg >> 7) & 1
            cond = (arg >> 6) & 1
            block = (arg >> 5) & 1
            if not is_pull:
                if cond and e.isr_cnt < thresh(c.push_thresh):
                    pass
                elif e.rx.full:
                    if block:
                        stall = True
                    else:
                        isr, isr_cnt = 0, 0
                else:
                    push = e.isr
                    isr, isr_cnt = 0, 0
            else:
                if cond and e.osr_cnt < thresh(c.pull_thresh):
                    pass
                elif e.tx.empty:
                    if block:
                        stall = True
                    else:
                        osr, osr_cnt = e.x, 0
                else:
                    osr, osr_cnt = e.tx.head, 0
                    pop = 1

        elif op == 5:  # MOV
            dst = (arg >> 6) & 7
            mop = (arg >> 3) & 3
            src = arg & 7
            data = {0: in_pins, 1: e.x, 2: e.y,
                    5: M16 if e.tx.empty else 0,
                    6: e.isr, 7: e.osr}.get(src, 0)
            if mop == 1:
                data = ~data & M16
            elif mop == 2:
                data = bitrev16(data)
            if dst == 0:
                ov, om = pin_write(data, c.out_count, c.out_base)
            elif dst == 1:
                x = data
            elif dst == 2:
                y = data
            elif dst == 4:
                dv, dm = pin_write(data, c.out_count, c.out_base)
            elif dst == 5:
                jump = data & 63
            elif dst == 6:
                isr, isr_cnt = data, 0
            elif dst == 7:
                osr, osr_cnt = data, 0

        elif op == 6:  # IRQ
            clr = (arg >> 6) & 1
            wait = (arg >> 5) & 1
            bit = 1 << (arg & 3)
            if clr:
                iclr |= bit
            elif wait:
                if not e.irq_wait:
                    iset |= bit
                    irq_wait = 1
                    stall = True
                elif self.irq & bit:
                    stall = True
                else:
                    irq_wait = 0
            else:
                iset |= bit

        else:  # SET
            dst = (arg >> 6) & 7
            data = arg & 31
            if dst == 0:
                ov, om = pin_write(data, c.set_count, c.set_base)
            elif dst == 1:
                x = data
            elif dst == 2:
                y = data
            elif dst == 4:
                dv, dm = pin_write(data, c.set_count, c.set_base)

        # side-set is applied whether or not the instruction stalls
        if ss_en:
            sv, sm = pin_write(ss_val, ss, c.ss_base)
            if stall:
                ov, om = sv, sm
            else:
                ov = (ov & ~sm) | sv
                om |= sm

        cov = self.cov
        name = OP_NAMES[op]
        cov[(name, "stall" if stall else "exec")] += 1
        if op == 0 and not stall:
            cov[("jmp_cond", (arg >> 6) & 7, "taken" if jump is not None else "not")] += 1
        if op in (2, 3) and not stall:
            cov[(name, "src_dst", (arg >> 6) & 7)] += 1
        if op == 5 and not stall:
            cov[("mov", "dst", (arg >> 6) & 7)] += 1
            cov[("mov", "src", arg & 7)] += 1
            cov[("mov", "op", (arg >> 3) & 3)] += 1
        if op == 1:
            cov[("wait", "src", (arg >> 6) & 3)] += 1
        if pop and op == 3:
            cov[("autopull",)] += 1
        if push is not None and op == 2:
            cov[("autopush",)] += 1
        if ss_en:
            cov[("sideset", "opt" if c.ss_opt else "always", ss)] += 1
        if delay and not stall:
            cov[("delay",)] += 1
        if c.clkdiv > 1:
            cov[("clkdiv>1",)] += 1
        if stall:
            if not ss_en:
                ov = om = 0
            # Only the side-set, the IRQ-wait "set" phase and its state survive a stall.
            e.irq_wait = irq_wait
            return ov, om, 0, 0, iset, 0, 0, None

        e.x, e.y = x, y
        e.osr, e.osr_cnt = osr, osr_cnt
        e.isr, e.isr_cnt = isr, isr_cnt
        e.irq_wait = irq_wait
        e.delay = delay
        if jump is not None:
            e.pc = jump
        elif e.pc == c.wrap_top:
            e.pc = c.wrap_bottom
        else:
            e.pc = (e.pc + 1) & 63
        return ov, om, dv, dm, iset, iclr, pop, push
