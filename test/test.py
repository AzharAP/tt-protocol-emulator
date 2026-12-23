"""ProtoEmu cocotb tests.

Runs on RTL (`make`) and on the gate-level netlist (`make GATES=yes`).
The random differential test compares every cycle against the Python golden
model in sw/protoemu/model.py.
"""

import os
import random

import cocotb

from pe_tb import GL, Tb, PinEnv, UartMonitor, UartDriver, SpiTarget, I2cTarget, val, drv
from protoemu.model import Chip

SEED = int(os.environ.get("SEED", "1"))


# ===================================================================== basics
@cocotb.test()
async def test_registers(dut):
    """ID, program memory streaming, engine registers, PIN_SET/PIN_CLR."""
    tb = Tb(dut)
    await tb.start()
    assert await tb.read(drv.ID) == 0x5045

    words = [random.Random(SEED).getrandbits(16) for _ in range(8)]
    await tb.write(drv.IMEM_ADDR, 10)
    await tb.write(drv.IMEM_DATA, *words)
    assert await tb.read(drv.IMEM_ADDR) == 18
    await tb.write(drv.IMEM_ADDR, 10)
    assert await tb.read(drv.IMEM_DATA, len(words)) == words

    for n in range(4):
        await tb.write(drv.ereg(n, drv.CLKDIV), 0x1230 + n)
        await tb.write(drv.ereg(n, drv.X), 0xBEE0 + n)
    for n in range(4):
        assert await tb.read(drv.ereg(n, drv.CLKDIV)) == 0x1230 + n
        assert await tb.read(drv.ereg(n, drv.X)) == 0xBEE0 + n
    # counts are clamped
    await tb.write(drv.ereg(2, drv.PINCOUNT), 0x07FF)
    assert await tb.read(drv.ereg(2, drv.PINCOUNT)) == 16 | (5 << 5) | (2 << 8) | (1 << 10)

    # host pin control
    dut._log.info(f"after config: uo_out={dut.uo_out.value} uio_out={dut.uio_out.value} uio_oe={dut.uio_oe.value}")
    if GL and not dut.uio_out.value.is_resolvable:
        # Debug aid: list every net in the gate-level netlist that holds X/Z.
        xs = []
        for h in dut.user_project:
            try:
                s = str(h.value)
            except Exception:
                continue
            if "x" in s.lower() or "z" in s.lower():
                xs.append(f"{h._name}={s}")
        named = [x for x in xs if not x.startswith("_") and not x.startswith("net")]
        dut._log.info(f"{len(xs)} nets hold X/Z; named ones: " + " ".join(sorted(named)[:400]))
    assert await tb.read(drv.PIN_OUT) == 0xFFFF
    await tb.write(drv.PIN_OE, 0xFF)
    await tb.write(drv.PIN_CLR, 0x00F0)
    assert val(dut.uio_out) == 0x0F and val(dut.uio_oe) == 0xFF
    await tb.write(drv.PIN_SET, 0x0030)
    assert val(dut.uio_out) == 0x3F
    await tb.write(drv.PIN_OD, 0x01)      # open drain: out=1 -> released
    assert val(dut.uio_oe) & 1 == 0 and val(dut.uio_out) & 1 == 0
    await tb.write(drv.PIN_CLR, 0x0001)   # out=0 -> pulled low
    assert val(dut.uio_oe) & 1 == 1
    assert (val(dut.uo_out) & 0x7F) == 0x7F

    # logical input pins 0-12
    dut.uio_in.value = 0xA5
    tb.set_ui_pins(0x13)
    await tb.wait(4)
    assert await tb.read(drv.PIN_IN) == 0xA5 | (0x13 << 8)


# ======================================================== random differential
def rand_config(rng):
    """Random register values for one engine, biased toward useful settings."""
    return {
        drv.CLKDIV: rng.choice([0, 1, 2, 3, 5]),
        drv.EXECCTRL: rng.getrandbits(16) if rng.random() < 0.5 else 63 | (rng.getrandbits(4) << 12),
        drv.SHIFTCTRL: rng.getrandbits(14),
        drv.PINCTRL: rng.getrandbits(16),
        drv.PINCOUNT: rng.getrandbits(11),
    }


def rand_instr(rng):
    op = rng.choices(range(8), weights=[3, 1, 3, 3, 2, 3, 1, 3])[0]
    arg = rng.getrandbits(9)
    if op == 1 and rng.random() < 0.7:      # waits: mostly on pins, which toggle
        arg &= ~0xC0
    if op == 6 and rng.random() < 0.7:      # irq: mostly set/clear, not wait
        arg &= ~0x20
    return (op << 13) | (rng.getrandbits(4) << 9) | arg


@cocotb.test()
async def test_random_vs_model(dut):
    """Random programs and configs, compared against the golden model every cycle."""
    rng = random.Random(SEED)
    n_progs = 3 if GL else 40
    n_cycles = 300 if GL else 600
    tb = Tb(dut)
    await tb.start()
    ENABLE_LATENCY = 4   # falling edges from the last SCK rise until en is visible
    from collections import Counter
    coverage = Counter()

    for p in range(n_progs):
        model = Chip()
        await tb.write(drv.CTRL, 0x0FF0)         # stop, restart and clear everything
        await tb.write(drv.IRQ, 0x000F)

        prog = [rand_instr(rng) for _ in range(64)]
        await tb.write(drv.IMEM_ADDR, 0)
        await tb.write(drv.IMEM_DATA, *prog)
        model.imem = list(prog)

        for n in range(4):
            for off, v in rand_config(rng).items():
                await tb.write(drv.ereg(n, off), v)
                model.eng[n].cfg.write(off, v)
            pc, x = rng.getrandbits(6), rng.getrandbits(16)
            await tb.write(drv.ereg(n, drv.PC), pc)
            await tb.write(drv.ereg(n, drv.X), x)
            model.eng[n].pc, model.eng[n].x = pc, x
            fill = [rng.getrandbits(16) for _ in range(rng.randint(0, 4))]
            if fill:
                await tb.write(drv.ereg(n, drv.FIFO), *fill)
            model.eng[n].tx.q = list(fill)

        po, oe, od = rng.getrandbits(16), rng.getrandbits(8), rng.getrandbits(8)
        await tb.write(drv.PIN_OUT, po)
        await tb.write(drv.PIN_OE, oe)
        await tb.write(drv.PIN_OD, od)
        model.pin_out, model.pin_oe, model.pin_od = po, oe, od
        model.en = 0xF

        # hold inputs steady so the synchronizers match the model's start state
        uio0, ui0 = rng.getrandbits(8), rng.getrandbits(5)
        dut.uio_in.value = uio0
        tb.set_ui_pins(ui0)
        model.sync1 = model.sync2 = Chip.logical_inputs(ui0, uio0)
        await tb.wait(4)

        st = {"arm": None, "n": 0, "uio": uio0, "ui": ui0, "target": tb.rises + 24,
              "stop_target": None, "stop_arm": None}

        def hook(cycle):
            if st["arm"] is None:
                if tb.rises == st["target"]:
                    st["arm"] = tb.last_rise
                return
            if cycle - st["arm"] < ENABLE_LATENCY:
                if not GL:
                    assert val(tb.top.en) == 0, "engines enabled earlier than expected"
                return
            if st["stop_target"] is not None:
                if st["stop_arm"] is None and tb.rises == st["stop_target"]:
                    st["stop_arm"] = tb.last_rise
                if st["stop_arm"] is not None and cycle - st["stop_arm"] == ENABLE_LATENCY:
                    if not GL:
                        assert val(tb.top.en) == 0
                    model.en = 0
            where = f"prog {p} cycle {st['n']}"
            if st["n"] == 0 and not GL:
                assert val(tb.top.en) == 0xF, "enable latency changed"
            uo, uio_out, uio_oe = model.outputs()
            got = (val(dut.uo_out) & 0x7F, val(dut.uio_out), val(dut.uio_oe))
            assert got == (uo, uio_out, uio_oe), f"{where}: pins dut={got} model={(uo, uio_out, uio_oe)}"
            if not GL:
                for n in range(4):
                    e, me = tb.top.eng[n], model.eng[n]
                    dstate = (val(e.e.pc), val(e.e.x), val(e.e.y), val(e.e.isr), val(e.e.osr),
                              val(e.rxf.count), val(e.txf.count))
                    mstate = (me.pc, me.x, me.y, me.isr, me.osr, len(me.rx.q), len(me.tx.q))
                    assert dstate == mstate, f"{where} eng {n}: (pc,x,y,isr,osr,rx,tx) dut={dstate} model={mstate}"
                assert val(tb.top.irq) == model.irq, f"{where}: irq"
            # new random inputs; each bit toggles with 20% probability
            for b in range(8):
                if rng.random() < 0.2:
                    st["uio"] ^= 1 << b
            for b in range(5):
                if rng.random() < 0.2:
                    st["ui"] ^= 1 << b
            dut.uio_in.value = st["uio"]
            tb.set_ui_pins(st["ui"])
            model.step(st["ui"], st["uio"])
            st["n"] += 1

        tb.hooks.append(hook)
        await tb.write(drv.CTRL, 0x000F)
        while st["n"] < n_cycles:
            await tb.tick()
        # stop the engines; the model keeps running in lockstep until they stop
        st["stop_target"] = tb.rises + 24
        await tb.write(drv.CTRL, 0x0000)
        await tb.wait(2)
        assert model.en == 0
        tb.hooks.remove(hook)

        coverage.update(model.cov)

        # check what the engines pushed, through the host port
        for n in range(4):
            got = await tb.fifo_read_all(n)
            assert got == model.eng[n].rx.q, f"prog {p} eng {n}: RX FIFO {got} vs {model.eng[n].rx.q}"

    # functional coverage: every opcode executed and stalled where it can stall,
    # every jump condition both taken and not taken, every operand used
    holes = []
    def need(key):
        if coverage[key] == 0:
            holes.append(key)
    for name in ("jmp", "wait", "in", "out", "pushpull", "mov", "irq", "set"):
        need((name, "exec"))
    for name in ("wait", "in", "out", "pushpull", "irq"):
        need((name, "stall"))
    if not GL:
        for c in range(8):
            need(("jmp_cond", c, "taken"))
            if c:                       # "always" can't be not-taken
                need(("jmp_cond", c, "not"))
        for v in range(8):
            need(("in", "src_dst", v))
            need(("out", "src_dst", v))
            need(("mov", "dst", v))
            need(("mov", "src", v))
        for v in range(4):
            need(("mov", "op", v))
            need(("wait", "src", v))
        for k in (("autopull",), ("autopush",), ("delay",), ("clkdiv>1",),
                  ("sideset", "opt", 1), ("sideset", "opt", 2),
                  ("sideset", "always", 1), ("sideset", "always", 2)):
            need(k)
    if GL:
        holes = []   # 3 short programs on gates check equivalence, not coverage
    report = ", ".join(f"{k[0]} {k[1]}={v}" for k, v in sorted(coverage.items(), key=str) if len(k) == 2 and k[1] in ("exec", "stall"))
    dut._log.info(f"coverage: {len(coverage)} bins hit; {report}")
    assert not holes, f"coverage holes: {holes}"


# ============================================================ protocol tests
async def run_fifos(tb, tx, rx_count, max_cycles=400000):
    """Feed engine TX FIFOs from queues and collect RX words until done.

    tx: {engine: [words]}, rx_count: {engine: number of words expected}.
    Returns {engine: [received words]}.
    """
    tx = {n: list(q) for n, q in tx.items()}
    got = {n: [] for n in rx_count}
    start = tb.cycle
    while any(tx.values()) or any(len(got[n]) < c for n, c in rx_count.items()):
        assert tb.cycle - start < max_cycles, f"timeout: tx left {tx}, rx {got}"
        st = await tb.read(drv.STATUS)
        for n, q in tx.items():
            if q and not (st >> n) & 1:
                await tb.write(drv.ereg(n, drv.FIFO), q.pop(0))
        for n in got:
            if not (st >> (12 + n)) & 1:
                got[n].append(await tb.read(drv.ereg(n, drv.FIFO)))
    return got


async def wait_for(tb, cond, max_cycles=200000):
    start = tb.cycle
    while not cond():
        assert tb.cycle - start < max_cycles, "timeout"
        await tb.wait(64)


@cocotb.test()
async def test_uart(dut):
    """UART TX and RX at 115200 baud (CLKDIV 33 at 30 MHz), both directions at once."""
    tb = Tb(dut)
    await tb.start()
    env = PinEnv(tb)
    clkdiv = 33
    cpb = clkdiv * 8
    msg_out = b"Hi Jane Street"
    msg_in = b"\x00\xffUART ok\x55"

    p_tx, s_tx = drv.uart_tx(0, tx=0, clkdiv=clkdiv, origin=0)
    p_rx, s_rx = drv.uart_rx(1, rx=1, clkdiv=clkdiv, origin=len(p_tx.words))
    await tb.load(p_tx, 0)
    await tb.load(p_rx, len(p_tx.words))
    await tb.apply(s_tx.writes + s_rx.writes)
    await tb.setup_pins([s_tx, s_rx])

    mon = UartMonitor(0, cpb)
    sender = UartDriver(1, cpb, msg_in, gap=1)
    env.devices += [mon]
    await tb.write(drv.CTRL, 0x3)
    env.devices.append(sender)   # start sending only once the receiver is running

    got = await run_fifos(tb, {0: list(msg_out)}, {1: len(msg_in)})
    await wait_for(tb, lambda: len(mon.bytes) == len(msg_out))
    assert bytes(mon.bytes) == msg_out and mon.errors == 0
    assert bytes(w & 0xFF for w in got[1]) == msg_in
    dut._log.info(f"UART TX sent {bytes(mon.bytes)!r}, RX got {bytes(w & 0xFF for w in got[1])!r}")


@cocotb.test()
async def test_spi_modes(dut):
    """Full-duplex SPI controller in modes 0-3 against an SPI target model."""
    tb = Tb(dut)
    await tb.start()
    env = PinEnv(tb)
    SCK, MOSI, MISO, CS = 4, 5, 6, 7
    sent = [0xA5, 0x3C, 0x0F, 0xF0, 0x81]
    reply = [0x5A, 0xC3, 0xF0, 0x0F, 0x7E]

    for mode in range(4):
        await tb.write(drv.CTRL, 0x0FF0)
        await tb.write(drv.PIN_SET, 1 << CS)
        p, s = drv.spi(0, mode, sck=SCK, mosi=MOSI, miso=MISO, clkdiv=3)
        await tb.load(p, 0)
        await tb.apply(s.writes)
        await tb.write(drv.PIN_OD, 0)
        await tb.write(drv.PIN_OE, s.oe | (1 << CS))
        target = SpiTarget(mode, SCK, MOSI, MISO, CS, reply)
        env.devices[:] = [target]
        await tb.write(drv.CTRL, 0x1)
        await tb.wait(20)                       # let SCK settle to its idle level
        await tb.write(drv.PIN_CLR, 1 << CS)
        got = await run_fifos(tb, {0: [b << 8 for b in sent]}, {0: len(sent)})
        await tb.wait(40)
        await tb.write(drv.PIN_SET, 1 << CS)
        assert target.clock_errors == 0, f"mode {mode}: SCK not idle at CS fall"
        assert target.rx_bytes == sent, f"mode {mode}: target got {target.rx_bytes}"
        assert [w & 0xFF for w in got[0]] == reply, f"mode {mode}: host got {got[0]}"
        dut._log.info(f"SPI mode {mode}: ok")


I2C_ADDR = 0x50


async def i2c_session(tb, env, clkdiv=4):
    SDA, SCL = 0, 1
    p, s = drv.i2c(0, sda=SDA, scl=SCL, clkdiv=clkdiv)
    await tb.write(drv.CTRL, 0x0FF0)
    await tb.load(p, 0)
    await tb.apply(s.writes)
    await tb.setup_pins([s])
    target = I2cTarget(SDA, SCL, I2C_ADDR, mem={0x13: 0x5A})
    env.devices[:] = [target]
    await tb.write(drv.CTRL, 0x1)
    return target


@cocotb.test()
async def test_i2c(dut):
    """I2C controller: register write, write-then-read with repeated START, bad address."""
    tb = Tb(dut)
    await tb.start()
    env = PinEnv(tb)
    target = await i2c_session(tb, env)
    S, P, W, R = drv.i2c_start(), drv.i2c_stop(), drv.i2c_write, drv.i2c_read
    a = I2C_ADDR << 1

    # write 0xAB to register 0x12
    got = await run_fifos(tb, {0: [S, W(a), W(0x12), W(0xAB), P]}, {0: 3})
    assert got[0] == [0, 0, 0], f"expected 3 ACKs, got {got[0]}"
    assert target.mem[0x12] == 0xAB

    # read registers 0x12 and 0x13 (repeated START, ACK then NACK)
    got = await run_fifos(tb, {0: [S, W(a), W(0x12), S, W(a | 1), R(False), R(True), P]}, {0: 5})
    assert got[0] == [0, 0, 0, 0xAB, 0x5A], f"read got {got[0]}"

    # wrong address is NACKed
    got = await run_fifos(tb, {0: [S, W(0x77 << 1), P]}, {0: 1})
    assert got[0] == [1]
    await tb.wait(200)
    dut._log.info(f"I2C bus log: {target.log}")
    assert target.log.count("S") == 4 and target.log.count("P") == 3


@cocotb.test()
async def test_all_at_once(dut):
    """I2C, UART TX, UART RX and SPI on four engines at the same time, sharing the 8 uio pins."""
    tb = Tb(dut)
    await tb.start()
    env = PinEnv(tb)
    SDA, SCL, TX, RX, SCK, MOSI, MISO, CS = range(8)
    uart_div, cpb = 8, 64

    p_i2c, s_i2c = drv.i2c(0, sda=SDA, scl=SCL, clkdiv=6)
    org = len(p_i2c.words)
    p_tx, s_tx = drv.uart_tx(1, tx=TX, clkdiv=uart_div, origin=org)
    org_rx = org + len(p_tx.words)
    p_rx, s_rx = drv.uart_rx(2, rx=RX, clkdiv=uart_div, origin=org_rx)
    org_spi = org_rx + len(p_rx.words)
    p_spi, s_spi = drv.spi(3, 0, sck=SCK, mosi=MOSI, miso=MISO, clkdiv=4, origin=org_spi)
    total = org_spi + len(p_spi.words)
    dut._log.info(f"program memory used: {total}/64 words")
    assert total <= 64

    for prog, o in ((p_i2c, 0), (p_tx, org), (p_rx, org_rx), (p_spi, org_spi)):
        await tb.load(prog, o)
    setups = [s_i2c, s_tx, s_rx, s_spi]
    for s in setups:
        await tb.apply(s.writes)
    await tb.write(drv.PIN_OD, s_i2c.od)
    await tb.write(drv.PIN_OE, s_tx.oe | s_spi.oe | (1 << CS))

    i2c = I2cTarget(SDA, SCL, I2C_ADDR, mem={0x00: 0x42})
    mon = UartMonitor(TX, cpb)
    sender = UartDriver(RX, cpb, b"rx!")
    spi_t = SpiTarget(0, SCK, MOSI, MISO, CS, [0x11, 0x22, 0x33])
    env.devices += [i2c, mon, spi_t]

    await tb.write(drv.CTRL, 0xF)
    env.devices.append(sender)
    await tb.wait(20)
    await tb.write(drv.PIN_CLR, 1 << CS)
    S, P, W, R = drv.i2c_start(), drv.i2c_stop(), drv.i2c_write, drv.i2c_read
    a = I2C_ADDR << 1
    got = await run_fifos(
        tb,
        {0: [S, W(a), W(0x00), S, W(a | 1), R(True), P],
         1: list(b"tx!"),
         3: [0xC0 << 8, 0xDE << 8, 0x55 << 8]},
        {0: 4, 2: 3, 3: 3})
    await wait_for(tb, lambda: len(mon.bytes) == 3)
    await tb.write(drv.PIN_SET, 1 << CS)

    assert got[0] == [0, 0, 0, 0x42]
    assert bytes(mon.bytes) == b"tx!"
    assert bytes(w & 0xFF for w in got[2]) == b"rx!"
    assert spi_t.rx_bytes == [0xC0, 0xDE, 0x55]
    assert [w & 0xFF for w in got[3]] == [0x11, 0x22, 0x33]
