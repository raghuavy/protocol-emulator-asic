#!/usr/bin/env python3
# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
pgasm: assembler for Polyglot state machine programs.

The syntax follows the RP2040 pioasm language, plus the Polyglot
extensions: the CRC source and destination, and the v2 instructions
`in rnd, n`, `set wa, v`, `set trap, v` and `mov prog, src`
(docs/extensions.md). Example

    .program uart_tx
    .side_set 1 opt
        pull       side 1 [7]
        set x, 7   side 0 [7]
    bitloop:
        out pins, 1
        jmp x-- bitloop [6]

Usage
    python3 pgasm.py file.pg            prints every program as hex words
    from pgasm import assemble          returns {name: Program}
"""

import re
import sys

__all__ = ["assemble", "assemble_one", "Program", "AsmError"]


class AsmError(Exception):
    pass


class Program:
    def __init__(self, name):
        self.name = name
        self.words = []           # 16 bit instruction words
        self.labels = {}          # label -> address (relative to program start)
        self.public = {}          # public labels and defines
        self.defines = {}
        self.wrap_target = 0
        self.wrap = None
        self.side_count = 0       # side-set value bits
        self.side_opt = False
        self.side_pindirs = False

    @property
    def sideset_total(self):
        """SIDESET_COUNT value for PINCTRL (includes the enable bit)."""
        return self.side_count + (1 if self.side_opt else 0)

    @property
    def wrap_top(self):
        return len(self.words) - 1 if self.wrap is None else self.wrap

    def __len__(self):
        return len(self.words)

    def __repr__(self):
        return "Program(%s, %d words)" % (self.name, len(self.words))


_JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
_IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "rnd": 5, "isr": 6, "osr": 7}
_OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "exec": 7}
_MOV_DST = {"pins": 0, "x": 1, "y": 2, "crc": 3, "exec": 4, "pc": 5, "isr": 6, "osr": 7}
_MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "status": 5, "isr": 6, "osr": 7}
_SET_DST = {"pins": 0, "x": 1, "y": 2, "buf": 3, "pindirs": 4, "wa": 5, "trap": 6, "crc": 7}
# v3: set buf (frame buffer stream: 1 rewind, 2 stop), set crc (bank and preset)


def _strip_comment(line):
    for marker in (";", "//"):
        idx = line.find(marker)
        if idx >= 0:
            line = line[:idx]
    return line.strip()


class _Parser:
    def __init__(self, text):
        self.text = text
        self.programs = {}
        self.global_defines = {}

    # ---------------------------------------------------------------- values
    def value(self, tok, prog, labels_ok=True):
        tok = tok.strip()
        env = dict(self.global_defines)
        if prog is not None:
            env.update(prog.defines)
            if labels_ok:
                env.update(prog.labels)
        try:
            return int(tok, 0)
        except ValueError:
            pass
        if tok in env:
            return env[tok]
        # small expressions such as (8 - 1) or NAME + 2
        expr = re.sub(r"[A-Za-z_][A-Za-z0-9_]*",
                      lambda m: str(env[m.group(0)]) if m.group(0) in env else m.group(0),
                      tok)
        if re.fullmatch(r"[0-9xXa-fA-F+\-*/() <>|&~]+", expr):
            return int(eval(expr, {"__builtins__": {}}, {}))
        raise AsmError("unknown value '%s'" % tok)

    # ----------------------------------------------------------------- parse
    def run(self):
        # two passes: first collects labels, second encodes
        for pass_no in (1, 2):
            prog = None
            self.programs_pass = {}
            for lineno, raw in enumerate(self.text.splitlines(), 1):
                line = _strip_comment(raw)
                if not line:
                    continue
                try:
                    prog = self.line(line, prog, pass_no)
                except AsmError as e:
                    raise AsmError("line %d: %s (%s)" % (lineno, e, raw.strip()))
            if pass_no == 1:
                first = self.programs_pass
                self.labels_by_prog = {n: p.labels for n, p in first.items()}
        return self.programs_pass

    def line(self, line, prog, pass_no):
        if line.startswith("."):
            parts = line.split()
            d = parts[0].lower()
            if d == ".program":
                prog = Program(parts[1])
                if pass_no == 2:
                    prog.labels = dict(self.labels_by_prog.get(parts[1], {}))
                self.programs_pass[parts[1]] = prog
            elif d == ".define":
                public = len(parts) > 1 and parts[1] == "public"
                rest = parts[2:] if public else parts[1:]
                name, val = rest[0], " ".join(rest[1:])
                v = self.value(val, prog)
                if prog is None:
                    self.global_defines[name] = v
                else:
                    prog.defines[name] = v
                    if public:
                        prog.public[name] = v
            elif d == ".side_set":
                prog.side_count = int(parts[1], 0)
                opts = [p.lower() for p in parts[2:]]
                prog.side_opt = "opt" in opts
                prog.side_pindirs = "pindirs" in opts
                if prog.sideset_total > 5:
                    raise AsmError("side-set uses more than 5 bits")
            elif d == ".wrap_target":
                prog.wrap_target = len(prog.words)
            elif d == ".wrap":
                prog.wrap = len(prog.words) - 1
            elif d in (".origin", ".lang_opt", ".word"):
                if d == ".word":
                    prog.words.append(self.value(parts[1], prog) & 0xFFFF)
            else:
                raise AsmError("unknown directive %s" % d)
            return prog

        if prog is None:
            raise AsmError("instruction outside .program")

        m = re.match(r"^(public\s+)?([A-Za-z_][A-Za-z0-9_]*):\s*(.*)$", line)
        if m:
            label = m.group(2)
            if pass_no == 1:
                if label in prog.labels:
                    raise AsmError("duplicate label %s" % label)
                prog.labels[label] = len(prog.words)
            if m.group(1):
                prog.public[label] = len(prog.words)
            line = m.group(3).strip()
            if not line:
                return prog

        word = self.instr(line, prog, pass_no)
        prog.words.append(word)
        if len(prog.words) > 32:
            raise AsmError("program longer than 32 instructions")
        return prog

    # ------------------------------------------------------------ encoding
    def instr(self, line, prog, pass_no):
        delay = 0
        side = None
        m = re.search(r"\[([^\]]+)\]\s*$", line)
        if m:
            delay = self.value(m.group(1), prog)
            line = line[:m.start()].strip()
        m = re.search(r"\bside\s+(\S+)\s*$", line)
        if m:
            side = self.value(m.group(1), prog)
            line = line[:m.start()].strip()
        m = re.search(r"\[([^\]]+)\]\s*$", line)   # delay may also come before side
        if m:
            delay = self.value(m.group(1), prog)
            line = line[:m.start()].strip()

        toks = line.replace(",", " ").split()
        op = toks[0].lower()
        args = [t.lower() if t.lower() in _ALL_KEYWORDS else t for t in toks[1:]]
        lab = (lambda t: self.value(t, prog)) if pass_no == 2 else (lambda t: 0)

        if op == "nop":
            word = 0xA000 | (2 << 5) | 2                       # mov y, y
        elif op == "jmp":
            cond = ""
            if args and args[0] in _JMP_COND:
                cond = args[0]
                args = args[1:]
            if len(args) != 1:
                raise AsmError("jmp needs a target")
            addr = lab(args[0])
            if not 0 <= addr < 32:
                raise AsmError("jmp target out of range")
            word = 0x0000 | (_JMP_COND[cond] << 5) | addr
        elif op == "wait":
            pol = self.value(args[0], prog)
            src = args[1]
            rel = len(args) > 3 and args[3] == "rel"
            # v3: `wait 1 cdr` waits for the clock recovery strobe (source 3)
            idx = self.value(args[2], prog) if len(args) > 2 else 0
            srcs = {"gpio": 0, "pin": 1, "irq": 2, "cdr": 3}
            if src not in srcs:
                raise AsmError("bad wait source")
            if src == "irq":
                idx = (idx & 7) | (0x10 if rel else 0)
            word = 0x2000 | ((pol & 1) << 7) | (srcs[src] << 5) | (idx & 0x1F)
        elif op == "in":
            n = self.value(args[1], prog)
            if args[0] not in _IN_SRC or not 1 <= n <= 32:
                raise AsmError("bad in")
            word = 0x4000 | (_IN_SRC[args[0]] << 5) | (n & 0x1F)
        elif op == "out":
            n = self.value(args[1], prog)
            if args[0] not in _OUT_DST or not 1 <= n <= 32:
                raise AsmError("bad out")
            word = 0x6000 | (_OUT_DST[args[0]] << 5) | (n & 0x1F)
        elif op in ("push", "pull"):
            flag = 0
            block = 1
            for a in args:
                if a in ("iffull", "ifempty"):
                    flag = 1
                elif a == "block":
                    block = 1
                elif a == "noblock":
                    block = 0
                else:
                    raise AsmError("bad %s option %s" % (op, a))
            word = 0x8000 | ((1 if op == "pull" else 0) << 7) | (flag << 6) | (block << 5)
        elif op == "mov":
            dst = args[0]
            src = "".join(args[1:])
            mop = 0
            if src.startswith("!") or src.startswith("~"):
                mop, src = 1, src[1:]
            elif src.startswith("::"):
                mop, src = 2, src[2:]
            if dst == "prog":                                   # v2: program write
                if mop or src not in _MOV_SRC:
                    raise AsmError("bad mov prog")
                word = 0xA000 | (3 << 3) | _MOV_SRC[src]
            elif dst not in _MOV_DST or src not in _MOV_SRC:
                raise AsmError("bad mov")
            else:
                word = 0xA000 | (_MOV_DST[dst] << 5) | (mop << 3) | _MOV_SRC[src]
        elif op == "irq":
            clr = wait = 0
            rel = False
            rest = []
            for a in args:
                if a in ("set", "nowait"):
                    pass
                elif a == "wait":
                    wait = 1
                elif a == "clear":
                    clr = 1
                elif a == "rel":
                    rel = True
                else:
                    rest.append(a)
            idx = self.value(rest[0], prog) & 7
            word = 0xC000 | (clr << 6) | (wait << 5) | idx | (0x10 if rel else 0)
        elif op == "set":
            v = self.value(args[1], prog)
            if args[0] not in _SET_DST or not 0 <= v <= 31:
                raise AsmError("bad set")
            word = 0xE000 | (_SET_DST[args[0]] << 5) | v
        else:
            raise AsmError("unknown instruction %s" % op)

        total = prog.sideset_total
        delay_bits = 5 - total
        if not 0 <= delay < (1 << delay_bits):
            raise AsmError("delay %d does not fit in %d bits" % (delay, delay_bits))
        field = delay
        if side is not None:
            if prog.side_count == 0:
                raise AsmError("side used without .side_set")
            if not 0 <= side < (1 << prog.side_count):
                raise AsmError("side value too large")
            field |= side << delay_bits
            if prog.side_opt:
                field |= 1 << 4
        elif prog.side_count and not prog.side_opt:
            raise AsmError("side-set is mandatory in this program")
        return word | (field << 8)


_ALL_KEYWORDS = set(_JMP_COND) | set(_IN_SRC) | set(_OUT_DST) | set(_MOV_DST) | \
    set(_MOV_SRC) | set(_SET_DST) | {"prog", "gpio", "pin", "irq", "cdr", "rel", "set", "wait", "clear", "nowait",
                     "iffull", "ifempty", "block", "noblock"}


def assemble(text):
    """Assemble source text. Returns {program name: Program}."""
    return _Parser(text).run()


def assemble_one(text):
    progs = assemble(text)
    if len(progs) != 1:
        raise AsmError("expected exactly one program")
    return next(iter(progs.values()))


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 1
    with open(argv[1]) as f:
        progs = assemble(f.read())
    for p in progs.values():
        print("; %s: %d words, wrap %d..%d, side-set %d%s%s" % (
            p.name, len(p), p.wrap_target, p.wrap_top, p.side_count,
            " opt" if p.side_opt else "", " pindirs" if p.side_pindirs else ""))
        for i, w in enumerate(p.words):
            print("%2d: 0x%04x" % (i, w))
        for k, v in sorted(p.public.items()):
            print("; public %s = %d" % (k, v))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
