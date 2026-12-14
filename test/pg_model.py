# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Cycle accurate Python reference model of the Polyglot state machines,
program memory, FIFOs (no join), IRQ flags and pin registers.

It is written from the specification in docs/architecture.md, not from the
RTL, and is used for lockstep co-simulation: every clock the RTL state is
compared with the model state.
"""

M32 = 0xFFFFFFFF


def rotl(v, s):
    s &= 31
    return ((v << s) | (v >> (32 - s))) & M32 if s else v & M32


def rotr(v, s):
    s &= 31
    return ((v >> s) | (v << (32 - s))) & M32 if s else v & M32


def lowmask(n):
    return M32 if n >= 32 else (1 << n) - 1


def bitrev(v):
    return int("{:032b}".format(v & M32)[::-1], 2)


class SmState:
    FIELDS = ("pc", "x", "y", "isr", "isr_cnt", "osr", "osr_cnt", "delay_cnt",
              "exec_valid", "exec_from_host", "exec_instr", "irq_armed", "stalled",
              "div_cnt", "frac_acc", "crc_val")

    def __init__(self):
        for f in self.FIELDS:
            setattr(self, f, 0)
        self.osr_cnt = 32
        self.div_cnt = 1
        self.cfg = {}

    def snapshot(self):
        return {f: getattr(self, f) for f in self.FIELDS}


OP_NAMES = ["jmp", "wait", "in", "out", "pushpull", "mov", "irq", "set"]


def coverage_key(instr):
    """Coverage bin for an instruction: opcode plus the field that selects its behaviour."""
    op, arg = instr >> 13, instr & 255
    if op == 0:
        return "jmp cond=%d" % (arg >> 5)
    if op == 1:
        return "wait src=%d pol=%d" % ((arg >> 5) & 3, arg >> 7)
    if op == 2:
        return "in src=%d" % (arg >> 5)
    if op == 3:
        return "out dst=%d" % (arg >> 5)
    if op == 4:
        return "%s flag=%d block=%d" % ("pull" if arg & 0x80 else "push", (arg >> 6) & 1, (arg >> 5) & 1)
    if op == 5:
        return "mov dst=%d src=%d" % (arg >> 5, arg & 7)
    if op == 6:
        return "irq %s" % ("clear" if arg & 0x40 else "wait" if arg & 0x20 else "set")
    return "set dst=%d" % (arg >> 5)


class Chip:
    def __init__(self, num_sm=4):
        self.num_sm = num_sm
        self.cov = {}
        self.imem = [0] * 64
        self.sm = [SmState() for _ in range(num_sm)]
        self.en = 0
        self.irq = 0
        self.gout = 0
        self.goe = 0
        self.txf = [[] for _ in range(num_sm)]
        self.rxf = [[] for _ in range(num_sm)]
        self.chain = {}         # dst SM -> src SM (dst TX FIFO fed from src RX FIFO)

    # ------------------------------------------------------------------ step
    def step(self, pins_in):
        effects = [self._eval_sm(i, pins_in) for i in range(self.num_sm)]
        # FIFO chaining uses the FIFO levels from before this clock edge
        xfer = {dst: src for dst, src in self.chain.items()
                if dst < self.num_sm and src < self.num_sm
                and len(self.rxf[src]) > 0 and len(self.txf[dst]) < 4}
        moved = {dst: self.rxf[src][0] for dst, src in xfer.items()}
        popped = set(xfer.values())
        # commit shared resources
        gout, goe = self.gout, self.goe
        irq_set = irq_clr = 0
        for i, e in enumerate(effects):
            gout = (gout & ~e["om"]) | (e["ov"] & e["om"])
            goe = (goe & ~e["dm"]) | (e["dv"] & e["dm"])
            irq_set |= e["iset"]
            irq_clr |= e["iclr"]
            if e["tx_pop"]:
                self.txf[i].pop(0)
            if i in moved:
                self.txf[i].append(moved[i])
            if i in popped:
                self.rxf[i].pop(0)
            if e["rx_push"]:
                self.rxf[i].append(e["rx_data"])
        self.gout, self.goe = gout & M32, goe & M32
        self.irq = ((self.irq & ~irq_clr) | irq_set) & 0xFF
        for i, e in enumerate(effects):
            for k, v in e["next"].items():
                setattr(self.sm[i], k, v)

    def _eval_sm(self, i, pins_in):
        s = self.sm[i]
        c = s.cfg
        enable = (self.en >> i) & 1
        nxt = {}
        eff = {"om": 0, "ov": 0, "dm": 0, "dv": 0, "iset": 0, "iclr": 0,
               "tx_pop": False, "rx_push": False, "rx_data": 0, "next": nxt}

        # clock divider
        tick = enable and s.div_cnt <= 1
        reload = 0x10000 if c["div_int"] == 0 else c["div_int"]
        if not enable:
            nxt["div_cnt"], nxt["frac_acc"] = 1, 0
        elif tick:
            fs = s.frac_acc + c["div_frac"]
            nxt["div_cnt"], nxt["frac_acc"] = reload + (fs >> 8), fs & 255
        else:
            nxt["div_cnt"] = s.div_cnt - 1

        host_step = s.exec_valid and s.exec_from_host
        step = host_step or tick
        in_delay = s.delay_cnt != 0 and not host_step
        run = step and not in_delay
        if not run:
            if tick and in_delay:
                nxt["delay_cnt"] = s.delay_cnt - 1
            return eff

        instr = s.exec_instr if s.exec_valid else self.imem[(c["prog_base"] + s.pc) & 63]
        op, dsf, arg = instr >> 13, (instr >> 8) & 31, instr & 255
        n = arg & 31 or 32
        pull_thr = c["pull_thresh"] or 32
        push_thr = c["push_thresh"] or 32
        tx, rx = self.txf[i], self.rxf[i]
        tx_empty, rx_full = len(tx) == 0, len(rx) >= 4

        # side-set / delay field
        ssc = min(c["sideset_count"], 5)
        sfield = dsf >> (5 - ssc)
        delay_val = dsf & (31 >> ssc)
        has_en = c["side_en"] and ssc
        ss_bits = ssc - 1 if has_en else ssc
        ss_enable = ((sfield >> (ssc - 1)) & 1) if has_en else (ssc != 0)

        pins_rot = rotr(pins_in, c["in_base"])
        lvl = len(rx) if c["status_sel"] else len(tx)
        status = M32 if lvl < c["status_n"] else 0
        irq_idx = (((arg & 4) | (((arg & 3) + i) & 3)) if arg & 0x10 else arg & 7)

        x, y, isr, osr = s.x, s.y, s.isr, s.osr
        isr_cnt, osr_cnt = s.isr_cnt, s.osr_cnt
        stall = False
        jump = None
        pw = None           # (to_dir, base, count, data)
        new_exec = None
        armed = s.irq_armed
        crc_bit = None      # (is_in, bit)
        crc_write = None
        tx_pop = rx_push = False
        rx_data = 0
        iset = iclr = 0

        def src_sel(code, mov):
            if code == 0:
                return pins_rot
            return {1: x, 2: y, 3: 0, 4: s.crc_val, 5: status if mov else 0,
                    6: isr, 7: osr}[code]

        if op == 0:                                              # JMP
            cond = arg >> 5
            if cond == 0:
                t = True
            elif cond == 1:
                t = x == 0
            elif cond == 2:
                t = x != 0
                x = (x - 1) & M32
            elif cond == 3:
                t = y == 0
            elif cond == 4:
                t = y != 0
                y = (y - 1) & M32
            elif cond == 5:
                t = x != y
            elif cond == 6:
                t = bool((pins_in >> c["jmp_pin"]) & 1)
            else:
                t = osr_cnt < pull_thr
            if t:
                jump = arg & 31
        elif op == 1:                                            # WAIT
            src, pol = (arg >> 5) & 3, arg >> 7
            if src == 0:
                cond = (pins_in >> (arg & 31)) & 1
            elif src == 1:
                cond = (pins_in >> ((c["in_base"] + arg) & 31)) & 1
            elif src == 2:
                cond = (self.irq >> irq_idx) & 1
            else:
                cond = pol
            stall = cond != pol
            if src == 2 and pol and not stall:
                iclr = 1 << irq_idx
        elif op == 2:                                            # IN
            v = src_sel(arg >> 5, False)
            if n == 32:
                sh = v
            elif c["in_right"]:
                sh = ((isr >> n) | (v << (32 - n))) & M32
            else:
                sh = ((isr << n) | (v & lowmask(n))) & M32
            cnt = min(isr_cnt + n, 32)
            if c["autopush"] and cnt >= push_thr:
                if rx_full:
                    stall = True
                else:
                    rx_push, rx_data = True, sh
                    isr, isr_cnt = 0, 0
            else:
                isr, isr_cnt = sh, cnt
            if n == 1:
                crc_bit = (True, v & 1)
        elif op == 3:                                            # OUT
            so, sc = osr, osr_cnt
            if c["autopull"] and osr_cnt >= pull_thr:
                if tx_empty:
                    stall = True
                else:
                    so, sc, tx_pop = tx[0], 0, True
            if n == 32:
                dout, osr = so, 0
            elif c["out_right"]:
                dout, osr = so & lowmask(n), so >> n
            else:
                dout, osr = so >> (32 - n), (so << n) & M32
            osr_cnt = min(sc + n, 32)
            dst = arg >> 5
            if dst == 0:
                pw = (False, c["out_base"], c["out_count"], dout)
            elif dst == 1:
                x = dout
            elif dst == 2:
                y = dout
            elif dst == 4:
                pw = (True, c["out_base"], c["out_count"], dout)
            elif dst == 5:
                jump = dout & 31
            elif dst == 6:
                isr, isr_cnt = dout, n
            elif dst == 7:
                new_exec = dout & 0xFFFF
            if n == 1:
                crc_bit = (False, dout & 1)
        elif op == 4:                                            # PUSH / PULL
            flag, block = (arg >> 6) & 1, (arg >> 5) & 1
            if not arg & 0x80:
                if flag and isr_cnt < push_thr:
                    pass
                elif rx_full:
                    if block:
                        stall = True
                    else:
                        isr, isr_cnt = 0, 0
                else:
                    rx_push, rx_data = True, isr
                    isr, isr_cnt = 0, 0
            else:
                if flag and osr_cnt < pull_thr:
                    pass
                elif tx_empty:
                    if block:
                        stall = True
                    else:
                        osr, osr_cnt = x, 0
                else:
                    tx_pop = True
                    osr, osr_cnt = tx[0], 0
        elif op == 5:                                            # MOV
            v = src_sel(arg & 7, True)
            mop = (arg >> 3) & 3
            if mop == 1:
                v = ~v & M32
            elif mop == 2:
                v = bitrev(v)
            dst = arg >> 5
            if dst == 0:
                pw = (False, c["out_base"], c["out_count"], v)
            elif dst == 1:
                x = v
            elif dst == 2:
                y = v
            elif dst == 3:
                crc_write = v
            elif dst == 4:
                new_exec = v & 0xFFFF
            elif dst == 5:
                jump = v & 31
            elif dst == 6:
                isr, isr_cnt = v, 0
            else:
                osr, osr_cnt = v, 0
        elif op == 6:                                            # IRQ
            if arg & 0x40:
                iclr = 1 << irq_idx
            elif arg & 0x20:
                if not armed:
                    iset = 1 << irq_idx
                    armed = True
                    stall = True
                elif (self.irq >> irq_idx) & 1:
                    stall = True
                else:
                    armed = False
            else:
                iset = 1 << irq_idx
        else:                                                    # SET
            dst, d = arg >> 5, arg & 31
            if dst == 0:
                pw = (False, c["set_base"], c["set_count"], d)
            elif dst == 1:
                x = d
            elif dst == 2:
                y = d
            elif dst == 4:
                pw = (True, c["set_base"], c["set_count"], d)

        commit = not stall
        key = coverage_key(instr) + (" (stall)" if stall else "")
        self.cov[key] = self.cov.get(key, 0) + 1
        if op == 5 and commit:
            for k in ("mov dst=%d" % (arg >> 5), "mov src=%d" % (arg & 7), "mov op=%d" % ((arg >> 3) & 3)):
                self.cov[k] = self.cov.get(k, 0) + 1
        for ev, hit in (("event autopull", tx_pop and op == 3), ("event autopush", rx_push and op == 2),
                        ("event side-set", ss_enable), ("event exec", new_exec is not None),
                        ("event crc update", crc_bit is not None and c["crc_en"] and crc_bit[0] == c["crc_src"]),
                        ("event wrap", jump is None and not s.exec_valid and s.pc == c["wrap_top"]),
                        ("event delay", delay_val != 0)):
            if hit and commit:
                self.cov[ev] = self.cov.get(ev, 0) + 1
        om = ov = dm = dv = 0
        if commit and pw is not None:
            to_dir, base, cnt, data = pw
            lm = lowmask(cnt)
            m, v = rotl(lm, base), rotl(data & lm, base)
            if to_dir:
                dm, dv = m, v
            else:
                om, ov = m, v
        if ss_enable:
            lm = lowmask(ss_bits)
            m, v = rotl(lm, c["sideset_base"]), rotl(sfield & lm, c["sideset_base"])
            if c["side_pindir"]:
                dm, dv = dm | m, (dv & ~m) | v
            else:
                om, ov = om | m, (ov & ~m) | v
        eff.update(om=om, ov=ov, dm=dm, dv=dv, iset=iset,
                   iclr=iclr if commit else 0,
                   tx_pop=tx_pop and commit, rx_push=rx_push and commit, rx_data=rx_data)

        # CRC unit
        if commit and crc_write is not None:
            nxt["crc_val"] = crc_write
        elif commit and crc_bit is not None and c["crc_en"] and crc_bit[0] == c["crc_src"]:
            b = crc_bit[1]
            cv = s.crc_val
            if c["crc_dir"]:
                fb = (cv & 1) ^ b
                cv = (cv >> 1) ^ (c["crc_poly"] if fb else 0)
            else:
                w = c["crc_width_m1"]
                fb = ((cv >> w) & 1) ^ b
                cv = ((cv << 1) ^ (c["crc_poly"] if fb else 0)) & (M32 >> (31 - w))
            nxt["crc_val"] = cv & M32

        nxt["irq_armed"] = int(armed)
        nxt["stalled"] = int(stall)
        if commit:
            if jump is not None:
                pc = jump
            elif s.exec_valid:
                pc = s.pc
            elif s.pc == c["wrap_top"]:
                pc = c["wrap_bottom"]
            else:
                pc = (s.pc + 1) & 31
            nxt.update(x=x, y=y, isr=isr, isr_cnt=isr_cnt, osr=osr, osr_cnt=osr_cnt, pc=pc,
                       delay_cnt=0 if host_step else delay_val)
            if new_exec is not None:
                nxt.update(exec_valid=1, exec_from_host=0, exec_instr=new_exec)
            else:
                nxt.update(exec_valid=0, exec_from_host=0)
        return eff
