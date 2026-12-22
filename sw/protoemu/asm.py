"""ProtoEmu assembler.

Syntax is close to the RP2040's pioasm:

    .program uart_tx
    .side_set 1            ; top bits of the delay field drive pins
    .wrap_target
        pull       side 1 [7]
        set x, 7   side 0 [7]
    bitloop:
        out pins, 1
        jmp x-- bitloop   [6]
    .wrap

Usage:
    python -m protoemu.asm prog.pemu            # print hex words
    python -m protoemu.asm prog.pemu --origin 8 --json
"""

import json
import re
import sys

OPS = {"jmp": 0, "wait": 1, "in": 2, "out": 3, "push": 4, "pull": 4,
       "mov": 5, "irq": 6, "set": 7, "nop": 5}

JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5,
            "pin": 6, "!osre": 7}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5,
           "isr": 6}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4, "pc": 5, "isr": 6,
           "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "status": 5, "isr": 6,
           "osr": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4}
WAIT_SRC = {"gpio": 0, "pin": 1, "irq": 2}


class AsmError(Exception):
    pass


class Program:
    def __init__(self, name):
        self.name = name
        self.words = []
        self.ss_count = 0
        self.ss_opt = 0
        self.wrap_target = 0
        self.wrap = None
        self.origin = 0
        self.labels = {}

    def relocated(self, origin):
        """Words with jump targets moved to start at `origin`."""
        out = []
        for w in self.words:
            if w >> 13 == 0:
                w = (w & ~63) | ((w + origin) & 63)
            out.append(w)
        return out

    def info(self, origin=None):
        o = self.origin if origin is None else origin
        wrap = (len(self.words) - 1) if self.wrap is None else self.wrap
        return {
            "name": self.name,
            "origin": o,
            "words": self.relocated(o),
            "ss_count": self.ss_count,
            "ss_opt": self.ss_opt,
            "wrap_bottom": o + self.wrap_target,
            "wrap_top": o + wrap,
            "labels": {k: o + v for k, v in self.labels.items()},
        }


def parse_int(tok, defines):
    tok = tok.strip()
    if tok in defines:
        return defines[tok]
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError(f"bad number '{tok}'")


def assemble(text):
    """Assemble source text. Returns a dict of name -> Program."""
    programs = {}
    prog = None
    defines = {}
    pending = []  # (prog, index, label, line_no)

    for line_no, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"[;#]|//", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        try:
            if line.startswith("."):
                parts = line.split()
                d = parts[0].lower()
                if d == ".program":
                    prog = Program(parts[1])
                    programs[prog.name] = prog
                elif d == ".define":
                    defines[parts[1]] = parse_int(parts[2], defines)
                elif prog is None:
                    raise AsmError("directive before .program")
                elif d == ".side_set":
                    n = parse_int(parts[1], defines)
                    if not 0 <= n <= 2:
                        raise AsmError(".side_set must be 0-2")
                    prog.ss_count = n
                    prog.ss_opt = int(len(parts) > 2 and parts[2].lower() == "opt")
                elif d == ".wrap_target":
                    prog.wrap_target = len(prog.words)
                elif d == ".wrap":
                    prog.wrap = len(prog.words) - 1
                elif d == ".origin":
                    prog.origin = parse_int(parts[1], defines)
                else:
                    raise AsmError(f"unknown directive {d}")
                continue
            if prog is None:
                raise AsmError("instruction before .program")

            m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
            if m:
                prog.labels[m.group(1)] = len(prog.words)
                line = m.group(2).strip()
                if not line:
                    continue

            word, label = encode(line, prog.ss_count, prog.ss_opt, defines)
            if label is not None:
                pending.append((prog, len(prog.words), label, line_no))
            prog.words.append(word)
        except AsmError as err:
            raise AsmError(f"line {line_no}: {err}") from None

    for p, idx, label, line_no in pending:
        if label not in p.labels:
            raise AsmError(f"line {line_no}: unknown label '{label}'")
        p.words[idx] |= p.labels[label] & 63
    for p in programs.values():
        if len(p.words) > 64:
            raise AsmError(f"program {p.name} is longer than 64 words")
    return programs


def encode(line, ss_count, ss_opt, defines):
    """Encode one instruction. Returns (word, label_or_None)."""
    delay = 0
    side = None
    m = re.search(r"\[\s*([^\]]+)\]\s*$", line)
    if m:
        delay = parse_int(m.group(1), defines)
        line = line[:m.start()].strip()
    m = re.search(r"\bside\s+(\S+)\s*$", line)
    if m:
        side = parse_int(m.group(1), defines)
        line = line[:m.start()].strip()

    dbits = 4 - ss_count - (1 if ss_count and ss_opt else 0)
    max_delay = (1 << dbits) - 1
    if not 0 <= delay <= max_delay:
        raise AsmError(f"delay {delay} out of range 0-{max_delay}")
    if ss_count and not ss_opt and side is None:
        raise AsmError("side-set value required (.side_set without opt)")
    if not ss_count and side is not None:
        raise AsmError("side used without .side_set")
    dfield = delay
    if side is not None:
        if not 0 <= side < (1 << ss_count):
            raise AsmError("side-set value too large")
        dfield |= side << dbits
        if ss_opt:
            dfield |= 8

    tokens = line.replace(",", " ").split()
    mnem = tokens[0].lower()
    args = [t.lower() for t in tokens[1:]]
    if mnem not in OPS:
        raise AsmError(f"unknown instruction '{mnem}'")
    label = None

    def count(tok):
        n = parse_int(tok, defines)
        if not 1 <= n <= 16:
            raise AsmError("bit count must be 1-16")
        return n & 15

    if mnem == "jmp":
        cond = 0
        if len(args) == 2:
            if args[0] not in JMP_COND:
                raise AsmError(f"bad jmp condition '{args[0]}'")
            cond = JMP_COND[args[0]]
        target = tokens[-1]
        try:
            addr = parse_int(target, defines)
        except AsmError:
            addr, label = 0, target
        arg = (cond << 6) | (addr & 63)
    elif mnem == "wait":
        if len(args) != 3:
            raise AsmError("wait <0|1> <gpio|pin|irq> <n>")
        pol = parse_int(args[0], defines)
        if args[1] not in WAIT_SRC:
            raise AsmError(f"bad wait source '{args[1]}'")
        arg = (pol << 8) | (WAIT_SRC[args[1]] << 6) | (parse_int(args[2], defines) & 15)
    elif mnem == "in":
        if args[0] not in IN_SRC:
            raise AsmError(f"bad in source '{args[0]}'")
        arg = (IN_SRC[args[0]] << 6) | count(args[1])
    elif mnem == "out":
        if args[0] not in OUT_DST:
            raise AsmError(f"bad out destination '{args[0]}'")
        arg = (OUT_DST[args[0]] << 6) | count(args[1])
    elif mnem in ("push", "pull"):
        cond = 1 if ("iffull" in args or "ifempty" in args) else 0
        block = 0 if "noblock" in args else 1
        arg = ((mnem == "pull") << 7) | (cond << 6) | (block << 5)
    elif mnem == "nop":
        arg = (MOV_DST["y"] << 6) | MOV_SRC["y"]
    elif mnem == "mov":
        if len(args) != 2:
            raise AsmError("mov <dst>, <src>")
        dst, src = args
        op = 0
        if src.startswith("!") or src.startswith("~"):
            op, src = 1, src[1:]
        elif src.startswith("::"):
            op, src = 2, src[2:]
        if dst not in MOV_DST or src not in MOV_SRC:
            raise AsmError("bad mov operand")
        arg = (MOV_DST[dst] << 6) | (op << 3) | MOV_SRC[src]
    elif mnem == "irq":
        mode = "set"
        if args[0] in ("set", "nowait", "wait", "clear"):
            mode = args.pop(0)
        idx = parse_int(args[0], defines) & 3
        arg = ((mode == "clear") << 6) | ((mode == "wait") << 5) | idx
    else:  # set
        if args[0] not in SET_DST:
            raise AsmError(f"bad set destination '{args[0]}'")
        v = parse_int(args[1], defines)
        if not 0 <= v <= 31:
            raise AsmError("set value must be 0-31")
        arg = (SET_DST[args[0]] << 6) | v

    return (OPS[mnem] << 13) | (dfield << 9) | arg, label


def main(argv):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source")
    ap.add_argument("--origin", type=int, default=None)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    with open(a.source) as f:
        progs = assemble(f.read())
    out = {n: p.info(a.origin) for n, p in progs.items()}
    if a.json:
        print(json.dumps(out, indent=2))
    else:
        for n, info in out.items():
            print(f"; {n}: origin {info['origin']}, wrap {info['wrap_bottom']}..{info['wrap_top']}, side_set {info['ss_count']}")
            for i, w in enumerate(info["words"]):
                print(f"{info['origin'] + i:2d}: {w:04x}")


if __name__ == "__main__":
    main(sys.argv[1:])
