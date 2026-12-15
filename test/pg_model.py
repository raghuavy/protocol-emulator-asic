# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Cycle accurate Python reference model of the Polyglot state machines,
program memory, FIFOs (no join), IRQ flags and pin registers, including the
v2 extensions (wire automaton, traps, program writes, seeded chaos).

It is written from the specifications in docs/architecture.md and
docs/extensions.md, not from the RTL, and is used for lockstep
co-simulation: every clock the RTL state is compared with the model state.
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


def xorshift32(r):
    r ^= (r << 13) & M32
    r ^= r >> 17
    r ^= (r << 5) & M32
    return r & M32


class SmState:
    FIELDS = ("pc", "x", "y", "isr", "isr_cnt", "osr", "osr_cnt", "delay_cnt",
              "exec_valid", "exec_from_host", "exec_instr", "irq_armed", "stalled",
              "div_cnt", "frac_acc", "crc_val",
              # v2 extensions
              "wa_state", "wa_flag", "armed", "alarm_pend", "stall_cnt", "epc", "cause",
              "pwv", "pwa", "pwd", "rng")

    def __init__(self):
        for f in self.FIELDS:
            setattr(self, f, 0)
        self.osr_cnt = 32
        self.div_cnt = 1
        self.rng = 1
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
        # one buffered program write drains per cycle, lowest SM first
        for i in range(self.num_sm):
            if self.sm[i].pwv:
                self.imem[self.sm[i].pwa & 63] = self.sm[i].pwd & 0xFFFF
                effects[i]["next"]["pwv"] = 0
                self.cov["event prog drain"] = self.cov.get("event prog drain", 0) + 1
                break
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

        g = c.get
        # clock divider (with chaos jitter)
        tick = bool(enable and s.div_cnt <= 1)
        jit = g("jit_mask", 0)
        reload = 0x10000 if c["div_int"] == 0 else c["div_int"]
        if not enable:
            nxt["div_cnt"], nxt["frac_acc"] = 1, 0
        elif tick:
            fs = s.frac_acc + c["div_frac"]
            nxt["div_cnt"], nxt["frac_acc"] = reload + (fs >> 8) + (s.rng & jit & 255), fs & 255
        else:
            nxt["div_cnt"] = s.div_cnt - 1

        host_step = bool(s.exec_valid and s.exec_from_host)
        step = host_step or tick
        in_delay = s.delay_cnt != 0 and not host_step

        # traps
        trap_to = g("trap_to", 0)
        timeout_hit = bool(g("trap_ten", 0) and trap_to and s.stall_cnt >= trap_to)
        alarm_due = bool(g("trap_aen", 0) and s.alarm_pend)
        trap_take = bool(tick and not host_step and s.armed and (alarm_due or timeout_hit))
        run = step and not in_delay and not trap_take

        # wire automaton lookups
        mode = g("wa_mode", 0)
        table = g("wa_table") or [0] * 64
        b = (pins_in >> g("wa_pin_b", 0)) & 1
        e0 = table[(s.wa_state << 2) | b]
        e1 = table[(s.wa_state << 2) | 2 | b]
        wa_pending = not (e0 & 0x20) and not (e1 & 0x20)
        watch_step = mode == 3 and tick
        ew = e1 if (pins_in >> g("wa_pin_a", 0)) & 1 else e0
        flip_bit = (s.rng & 255) < g("flip_p", 0)

        st = {"commit": False, "stall": False, "wa": None, "set_wa": None, "set_trap": None,
              "pw": None, "rng": False}
        if run:
            self._exec(i, s, c, pins_in, nxt, eff, host_step, e0, e1, wa_pending, flip_bit, st)
        elif trap_take:
            nxt.update(pc=g("trap_avec", 0) if alarm_due else g("trap_tvec", 0), delay_cnt=0,
                       exec_valid=0, exec_from_host=0, irq_armed=0, stalled=0)
        elif tick and in_delay:
            nxt["delay_cnt"] = s.delay_cnt - 1
        commit = st["commit"]

        # wire automaton state
        go = None
        if commit and st["set_wa"] is not None:
            nxt["wa_state"], nxt["wa_flag"] = st["set_wa"] & 15, (st["set_wa"] >> 4) & 1
        elif commit and st["wa"] is not None:
            go = st["wa"]
        elif watch_step:
            go = ew
            self._cov("event wa watch")
        alarm_set = False
        if go is not None:
            nxt["wa_state"] = go & 15
            ev = go >> 6
            if ev:
                nxt["wa_flag"] = 0 if ev == 2 else 1
                self._cov("event wa ev=%d" % ev)
            alarm_set = ev == 3
            if alarm_set and g("wa_irq_en", 0):
                eff["iset"] |= 1 << g("wa_irq", 0)

        # trap state
        tr = st["set_trap"] if commit else None
        if trap_take:
            nxt.update(armed=0, epc=s.pc, cause=1 if alarm_due else 2)
            self._cov("event trap %s" % ("alarm" if alarm_due else "timeout"))
        elif tr is not None:
            nxt["armed"] = tr & 1
        pend_clr = (trap_take and alarm_due) or (tr is not None and tr & 2)
        nxt["alarm_pend"] = int((bool(s.alarm_pend) and not pend_clr) or alarm_set)
        if trap_take:
            nxt["stall_cnt"] = 0
        elif run:
            nxt["stall_cnt"] = 0 if commit else min(s.stall_cnt + 1, 0xFFFF)

        # program write buffer
        if commit and st["pw"] is not None:
            nxt.update(pwv=1, pwa=s.x & 63, pwd=st["pw"])
            self._cov("event prog write")

        # random number generator
        if (commit and st["rng"]) or (tick and jit):
            nxt["rng"] = xorshift32(s.rng)
            self._cov("event rng")
        return eff

    def _cov(self, k):
        self.cov[k] = self.cov.get(k, 0) + 1

    def _exec(self, i, s, c, pins_in, nxt, eff, host_step, e0, e1, wa_pending, flip_bit, st):
        """One instruction issue (run). Fills nxt/eff and the st dict for the extensions."""
        g = c.get
        mode = g("wa_mode", 0)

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
                t = osr_cnt < pull_thr or (mode == 1 and wa_pending)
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
            src = arg >> 5
            v = s.rng if src == 5 else src_sel(src, False)
            in_bit = (v & 1) ^ int(bool(g("flip_rx", 0) and src == 0 and n == 1 and flip_bit))
            st["rng"] = src == 5 or bool(g("flip_rx", 0) and src == 0 and n == 1)
            wa_step = mode == 2 and n == 1
            e = e1 if in_bit else e0
            bit_eff = (e >> 4) & 1 if wa_step else in_bit
            v = (v & ~1) | bit_eff
            if wa_step:
                st["wa"] = e
            if g("flip_rx", 0) and src == 0 and n == 1 and flip_bit:
                self._cov("event flip rx")
            if n == 32:
                sh = v
            elif c["in_right"]:
                sh = ((isr >> n) | (v << (32 - n))) & M32
            else:
                sh = ((isr << n) | (v & lowmask(n))) & M32
            cnt = min(isr_cnt + n, 32)
            if wa_step and not e & 0x20:
                pass                                             # bit dropped by the automaton
            elif c["autopush"] and cnt >= push_thr:
                if rx_full:
                    stall = True
                else:
                    rx_push, rx_data = True, sh
                    isr, isr_cnt = 0, 0
            else:
                isr, isr_cnt = sh, cnt
            if n == 1 and (not wa_step or e & 0x20):
                crc_bit = (True, bit_eff)
            if wa_step:
                self._cov("event wa rx %s" % ("emit" if e & 0x20 else "drop"))
        elif op == 3:                                            # OUT
            refill = bool(c["autopull"] and osr_cnt >= pull_thr)
            if refill:
                txa = 0 if tx_empty else (tx[0] & 1 if c["out_right"] else tx[0] >> 31)
            else:
                txa = osr & 1 if c["out_right"] else osr >> 31
            wa_step = mode == 1 and n == 1
            if wa_step:
                e = e1 if txa else e0
                st["wa"] = e
                if refill and tx_empty and (e0 != e1 or e0 & 0x20):
                    stall = True
                elif e & 0x20:
                    if refill:
                        so, sc, tx_pop = tx[0], 0, True
                    else:
                        so, sc = osr, osr_cnt
                    osr = so >> 1 if c["out_right"] else (so << 1) & M32
                    osr_cnt = min(sc + 1, 32)
                dout = (e >> 4) & 1
                if e & 0x20:
                    crc_bit = (False, txa)
                self._cov("event wa tx %s" % ("adv" if e & 0x20 else "hold"))
            else:
                so, sc = osr, osr_cnt
                if refill:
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
                if n == 1:
                    crc_bit = (False, dout & 1)
            dst = arg >> 5
            if g("flip_tx", 0) and n == 1 and dst in (0, 4):
                dout ^= int(flip_bit)
                st["rng"] = True
                if flip_bit:
                    self._cov("event flip tx")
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
            if dst == 0 and mop == 3:                            # mov prog, src
                if s.pwv:
                    stall = True
                else:
                    st["pw"] = v & 0xFFFF
                    x = (x + 1) & M32
            elif dst == 0:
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
            elif dst == 5:
                st["set_wa"] = d
            elif dst == 6:
                st["set_trap"] = d

        commit = not stall
        st["commit"], st["stall"] = commit, stall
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
