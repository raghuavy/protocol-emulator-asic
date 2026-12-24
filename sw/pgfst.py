#!/usr/bin/env python3
# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
pgfst: build tables for the Polyglot wire automaton (docs/extensions.md).

A machine is an initial state plus a step function

    step(state, a, b) -> (next_state, out, adv, ev)

with the same meaning as a table entry:
  TX     a is the data bit, out is the line bit, adv = 1 consumes the data bit
  RX     a is the line bit, out is the data bit, adv = 1 emits the data bit
  WATCH  a is pin A; only next_state and ev matter
b is pin B in every mode. ev is NONE, SET (FLAG = 1), CLR (FLAG = 0) or ALARM.

Machines compose with |, in the direction the bits flow:

    stuff(5) | nrzi()              TX: data -> bit stuffing -> NRZI -> line
    nrzi_decode() | destuff(5)     RX: line -> NRZI decode -> destuffing -> data

compile() explores the reachable states, merges equivalent ones and returns
a Table with at most 16 states, the initial state numbered 0. Table.words()
gives the 16 words to write to WA_TABLE.

invert(tx) derives the receiver from a TX machine (see its docstring), so a
new line code needs only its encoder:

    invert(stuff(6) | nrzi())      the USB receiver, alarms included

    python3 pgfst.py               prints the tables of the built-in codes
    python3 pgfst.py invert        derives every decoder from its encoder
"""

NONE, SET, CLR, ALARM = 0, 1, 2, 3

__all__ = ["Machine", "Table", "NONE", "SET", "CLR", "ALARM", "identity", "nrzi", "nrzi_decode",
           "stuff", "destuff", "can_stuff", "can_destuff", "manchester", "manchester_decode",
           "diff_manchester", "diff_manchester_decode", "pattern", "i2c_watch", "edge_watch",
           "hdlc_deframe", "biphase_mark", "biphase_mark_decode",
           "from_table", "invert", "reachable", "miller", "fm0", "pulse_distance"]


class FstError(Exception):
    pass


def _merge_ev(e1, e2):
    """Event of a composed step: an alarm from either side wins, then the later stage."""
    if ALARM in (e1, e2):
        return ALARM
    return e2 or e1


class Machine:
    def __init__(self, kind, init, step, name="machine"):
        if kind not in ("tx", "rx", "watch"):
            raise FstError("kind must be tx, rx or watch")
        self.kind, self.init, self.step, self.name = kind, init, step, name

    def __or__(self, other):
        if self.kind != other.kind or self.kind == "watch":
            raise FstError("can only compose two TX or two RX machines")
        first, second = self, other
        if self.kind == "tx":
            def step(st, a, b):
                s1, s2 = st
                n1, o1, adv1, ev1 = first.step(s1, a, b)          # peek at the first stage
                n2, o2, adv2, ev2 = second.step(s2, o1, b)        # the second consumes it?
                if adv2:
                    return (n1, n2), o2, adv1, _merge_ev(ev1, ev2)
                return (s1, n2), o2, 0, ev2
        else:
            def step(st, a, b):
                s1, s2 = st
                n1, o1, adv1, ev1 = first.step(s1, a, b)
                if not adv1:
                    return (n1, s2), 0, 0, ev1
                n2, o2, adv2, ev2 = second.step(s2, o1, b)
                return (n1, n2), o2, adv2, _merge_ev(ev1, ev2)
        return Machine(self.kind, (self.init, other.init), step, "%s | %s" % (self.name, other.name))

    # ------------------------------------------------------------- compile
    def compile(self, max_states=16):
        states, index, edges = [self.init], {self.init: 0}, {}
        k = 0
        while k < len(states):
            s = states[k]
            for a in (0, 1):
                for b in (0, 1):
                    n, o, adv, ev = self.step(s, a, b)
                    if n not in index:
                        index[n] = len(states)
                        states.append(n)
                    edges[(k, a, b)] = (index[n], int(o) & 1, int(adv) & 1, int(ev) & 3)
            k += 1
            if len(states) > 4096:
                raise FstError("%s: state space does not close" % self.name)
        # Moore style partition refinement on the Mealy outputs
        n = len(states)
        def sig(s, block):
            return tuple((edges[(s, a, b)][1:], block[edges[(s, a, b)][0]])
                         for a in (0, 1) for b in (0, 1))
        block = [0] * n
        while True:
            sigs = {}
            new = [sigs.setdefault((block[s], sig(s, block)), len(sigs)) for s in range(n)]
            if len(sigs) == len(set(block)):
                break
            block = new
        # renumber blocks in BFS order so the initial state is 0
        order, seen = [], {}
        for s in range(n):
            if block[s] not in seen:
                seen[block[s]] = len(order)
                order.append(s)
        if len(order) > max_states:
            raise FstError("%s needs %d states, the hardware has %d" % (self.name, len(order), max_states))
        entries = [0] * 64
        for num, s in enumerate(order):
            for a in (0, 1):
                for b in (0, 1):
                    nxt, o, adv, ev = edges[(s, a, b)]
                    entries[4 * num + 2 * a + b] = (ev << 6) | (adv << 5) | (o << 4) | seen[block[nxt]]
        names = {s: seen[block[index[s]]] for s in states}
        return Table(self.kind, entries, len(order), self.name, names)


class Table:
    """A compiled 64 entry table. names maps machine states to table states."""

    def __init__(self, kind, entries, nstates, name="table", names=None):
        self.kind, self.entries, self.nstates, self.name = kind, list(entries), nstates, name
        self.names = names or {}

    def entry(self, s, a, b=0):
        e = self.entries[4 * s + 2 * a + b]
        return e & 15, (e >> 4) & 1, (e >> 5) & 1, e >> 6

    def words(self):
        return [sum(self.entries[4 * w + j] << (8 * j) for j in range(4)) for w in range(16)]

    def state(self, machine_state):
        return self.names[machine_state]

    # ------------------------------------------------------- software model
    def encode(self, bits, b=0, state=0, flush=True):
        """Run as a TX table on a data bit list. Returns the line bits."""
        out, i = [], 0
        guard = 0
        while i < len(bits) or (flush and not any(self.entry(state, a, b)[2] for a in (0, 1))):
            a = bits[i] if i < len(bits) else 0
            state, o, adv, _ev = self.entry(state, a, b)
            out.append(o)
            i += adv
            guard += 1
            if guard > 64 * (len(bits) + 4):
                raise FstError("encoder does not consume its input")
        return out

    def decode(self, bits, b=0, state=0):
        """Run as an RX table on a line bit list. Returns (data bits, events)."""
        out, evs = [], []
        for a in bits:
            state, o, adv, ev = self.entry(state, a, b)
            if adv:
                out.append(o)
            evs.append(ev)
        return out, evs

    def __repr__(self):
        return "Table(%s, %s, %d states)" % (self.kind, self.name, self.nstates)


def from_table(kind, entries, name="table"):
    entries = list(entries)
    return Machine(kind, 0, lambda s, a, b: ((entries[4 * s + 2 * a + b] & 15),
                                             (entries[4 * s + 2 * a + b] >> 4) & 1,
                                             (entries[4 * s + 2 * a + b] >> 5) & 1,
                                             entries[4 * s + 2 * a + b] >> 6), name)


# ------------------------------------------------------------------ codes
def identity(kind="tx", ev=NONE):
    return Machine(kind, 0, lambda s, a, b: (0, a, 1, ev), "identity")


def nrzi(zero_toggles=True, idle=1):
    """NRZI encoder. USB and HDLC: a 0 toggles the line, a 1 keeps it."""
    def step(level, a, b):
        level ^= int(a == 0) if zero_toggles else int(a == 1)
        return level, level, 1, NONE
    return Machine("tx", idle, step, "nrzi")


def nrzi_decode(zero_toggles=True, idle=1, ev=NONE):
    def step(level, a, b):
        same = int(a == level)
        return a, same if zero_toggles else 1 - same, 1, ev
    return Machine("rx", idle, step, "nrzi_decode")


def stuff(run=5, bit=1, raw_on_b=False, data_ev=NONE, stuff_ev=NONE, stuff_first=False):
    """Insert the complement of `bit` after `run` equal bits (HDLC, USB).
    raw_on_b: while pin B is 1, pass bits through unstuffed (flags, sync).
    stuff_first: a stuff bit that is owed goes out even if pin B is 1.
    data_ev and stuff_ev: FLAG events for a data bit and for a stuff bit."""
    def step(cnt, a, b):
        if cnt == run and (stuff_first or not (raw_on_b and b)):
            return 0, 1 - bit, 0, stuff_ev                   # stuff bit, nothing consumed
        if raw_on_b and b:
            return 0, a, 1, data_ev
        return (cnt + 1 if a == bit else 0), a, 1, data_ev
    return Machine("tx", 0, step, "stuff(%d)" % run)


def destuff(run=5, bit=1, emit_ev=NONE, drop_ev=NONE, error_ev=ALARM, raw_on_b=False):
    """Remove the bit after `run` equal bits. If that bit is not the
    complement (6 ones in HDLC: a flag or an abort), raise error_ev."""
    def step(cnt, a, b):
        if raw_on_b and b:
            return 0, a, 1, emit_ev
        if cnt == run:
            if a != bit:
                return 0, 0, 0, drop_ev                     # stuffed bit, dropped
            return 0, 0, 0, error_ev
        return (cnt + 1 if a == bit else 0), a, 1, emit_ev
    return Machine("rx", 0, step, "destuff(%d)" % run)


def can_stuff(run=5, data_ev=SET, stuff_ev=CLR):
    """CAN: after `run` equal bits of either value, insert the complement.
    By default FLAG = 1 after a step that sent a data bit and 0 after a
    stuff bit, so a program can count data bits with `jmp pin`."""
    def step(st, a, b):
        last, cnt = st
        if cnt == run:
            return (1 - last, 1), 1 - last, 0, stuff_ev
        return ((a, cnt + 1) if (a == last and cnt) else (a, 1)), a, 1, data_ev
    return Machine("tx", (0, 0), step, "can_stuff(%d)" % run)


def can_destuff(run=5, emit_ev=SET, drop_ev=CLR, error_ev=ALARM):
    """CAN destuffing. By default FLAG = 1 after a step that emitted a bit and
    0 after a dropped stuff bit, so a program can count data bits with
    `jmp pin`. Six equal bits are a stuff error (error_ev)."""
    def step(st, a, b):
        last, cnt = st
        if cnt == run:
            if a != last:
                return (a, 1), 0, 0, drop_ev
            return (a, 1), 0, 0, error_ev
        return ((a, cnt + 1) if (a == last and cnt) else (a, 1)), a, 1, emit_ev
    return Machine("rx", (0, 0), step, "can_destuff(%d)" % run)


def manchester(ieee=True):
    """Two line bits per data bit. IEEE 802.3: 0 = high then low, 1 = low then high."""
    def step(phase, a, b):
        first = 1 - a if ieee else a
        if phase == 0:
            return 1, first, 0, NONE
        return 0, 1 - first, 1, NONE
    return Machine("tx", 0, step, "manchester")


def manchester_decode(ieee=True, error_ev=ALARM):
    """Two line samples per data bit. Equal halves are a code violation:
    error_ev, and the second half is taken as a new first half (realign)."""
    def step(st, a, b):
        phase, first = st
        if phase == 0:
            return (1, a), 0, 0, NONE
        if a == first:
            return (1, a), 0, 0, error_ev
        return (0, 0), (a if ieee else 1 - a), 1, NONE
    return Machine("rx", (0, 0), step, "manchester_decode")


def diff_manchester(idle=1):
    """Differential Manchester: always a mid bit transition; a 0 also
    transitions at the start of the bit."""
    def step(st, a, b):
        level, phase = st
        if phase == 0:
            lv = level ^ int(a == 0)
            return (lv, 1), lv, 0, NONE
        return (1 - level, 0), 1 - level, 1, NONE
    return Machine("tx", (idle, 0), step, "diff_manchester")


def diff_manchester_decode(idle=1, error_ev=ALARM):
    def step(st, a, b):
        prev, phase, first = st
        if phase == 0:
            return (prev, 1, a), 0, 0, NONE
        if a == first:
            return (a, 1, a), 0, 0, error_ev                 # no mid bit transition
        return (a, 0, 0), int(first == prev), 1, NONE
    return Machine("rx", (idle, 0, 0), step, "diff_manchester_decode")


def hdlc_deframe(emit_ev=NONE, flag_ev=ALARM):
    """HDLC receive side after NRZI decoding: remove stuffed zeros, raise
    flag_ev on six 1s (a flag, or the start of an abort) and drop the rest
    of the flag, so only frame bits are emitted."""
    def step(st, a, b):
        if st == "F":                                        # inside a flag or an abort
            return (0 if a == 0 else "F"), 0, 0, NONE
        if st == 5:
            if a == 0:
                return 0, 0, 0, NONE                          # stuffed zero
            return "F", 0, 0, flag_ev
        return (st + 1 if a else 0), a, 1, emit_ev
    return Machine("rx", 0, step, "hdlc_deframe")


def biphase_mark(idle=0, raw_on_b=False):
    """Biphase mark code (S/PDIF, AES3): two line bits per data bit, a
    transition at the start of every bit and one in the middle for a 1.
    raw_on_b: while pin B is 1, each data bit is one raw half cell (preambles)."""
    def step(st, a, b):
        level, phase = st
        if raw_on_b and b:
            return (a, 0), a, 1, NONE
        if phase == 0:
            return (1 - level, 1), 1 - level, 0, NONE
        lv = level ^ a
        return (lv, 0), lv, 1, NONE
    return Machine("tx", (idle, 0), step, "biphase_mark")


def biphase_mark_decode(idle=0, error_ev=ALARM):
    """Biphase mark decoder. A half cell pair with no transition at the start
    of the bit is a code violation (error_ev); S/PDIF preambles are made of them."""
    def step(st, a, b):
        prev, phase, first = st
        if phase == 0:
            if a == prev:
                return (a, 0, 0), 0, 0, error_ev
            return (prev, 1, a), 0, 0, NONE
        return (a, 0, 0), int(a != first), 1, NONE
    return Machine("rx", (idle, 0, 0), step, "biphase_mark_decode")


def pattern(bits, ev=SET, kind="rx", on_b=False):
    """Pass bits through unchanged and raise ev when the last len(bits) bits
    equal `bits` (KMP automaton, up to 15 bits). kind="watch" matches pin A
    (or pin B if on_b) on every tick instead."""
    bits = list(bits)
    if not 1 <= len(bits) <= 15:
        raise FstError("pattern length 1 to 15")
    m = len(bits)

    def delta(q, a):
        while True:
            if q < m and bits[q] == a:
                return q + 1
            if q == 0:
                return 0
            q = fail[q - 1] if q <= m else 0
    fail = [0] * m
    k = 0
    for i in range(1, m):
        while k and bits[i] != bits[k]:
            k = fail[k - 1]
        if bits[i] == bits[k]:
            k += 1
        fail[i] = k

    def step(q, a, b):
        x = b if on_b else a
        nq = delta(fail[q - 1] if q == m else q, x)
        return nq, x, 1, ev if nq == m else NONE
    return Machine(kind, 0, step, "pattern(%s)" % "".join(map(str, bits)))


def i2c_watch(start_ev=ALARM, stop_ev=ALARM):
    """WATCH mode, pin A = SDA, pin B = SCL. START (SDA falls while SCL is
    high) raises start_ev, STOP (SDA rises while SCL is high) raises stop_ev."""
    def step(prev, sda, scl):
        psda, pscl = prev
        ev = NONE
        if pscl and scl and psda and not sda:
            ev = start_ev
        elif pscl and scl and not psda and sda:
            ev = stop_ev
        return (sda, scl), 0, 0, ev
    return Machine("watch", (1, 1), step, "i2c_watch")


def edge_watch(rise_ev=SET, fall_ev=CLR, on_b=False):
    def step(prev, a, b):
        x = b if on_b else a
        ev = rise_ev if (x and not prev) else fall_ev if (prev and not x) else NONE
        return x, 0, 0, ev
    return Machine("watch", 0, step, "edge_watch")


# ----------------------------------------------------------------- invert
def reachable(m, bs=(0,)):
    """Every state of machine m reachable from its initial state."""
    seen, todo = {m.init}, [m.init]
    while todo:
        s = todo.pop()
        for a in (0, 1):
            for b in bs:
                n = m.step(s, a, b)[0]
                if n not in seen:
                    seen.add(n)
                    todo.append(n)
    return seen


def invert(tx, error_ev=ALARM, emit_ev=NONE, drop_ev=NONE, max_lag=4, resync="init", name=None):
    """Derive the RX machine that undoes TX machine tx.

    The decoder tracks every way the encoder could have produced the line
    bits seen so far: a set of hypotheses (encoder state, data bits consumed
    but not yet emitted, the data bit a non consuming step peeked at). Each
    line bit keeps the hypotheses whose encoder step outputs that bit. When
    all of them agree on the oldest pending data bit, the decoder emits it.

      emit     the step emitted a data bit (emit_ev)
      drop     no data bit this step: a stuff bit, the first half of a cell,
               or a bit that is still ambiguous (drop_ev)
      alarm    no hypothesis is left: the encoder can never produce these
               line bits (error_ev). The decoder restarts from the encoder's
               initial state and drops the bad bit. resync="retry" takes it
               as the first bit after the restart instead (as the hand
               written Manchester decoder does); it fits 16 states for the
               two cell codes but not for CAN, HDLC or USB.

    The result alarms on exactly the line sequences the encoder cannot
    produce (pgproof.exact proves it per table). Pin B goes to the encoder
    step unchanged, so raw_on_b encoders invert to raw_on_b decoders.
    Raises FstError if a data bit cannot be decided within max_lag line bits
    (the code is not uniquely decodable with bounded delay)."""
    if tx.kind != "tx":
        raise FstError("invert needs a TX machine")
    if resync not in ("retry", "init"):
        raise FstError("resync is retry or init")
    init = frozenset([(tx.init, (), None)])

    def advance(hyps, line, b):
        out = set()
        for s, buf, pk in hyps:
            for a in ((0, 1) if pk is None else (pk,)):
                n, o, adv, _ev = tx.step(s, a, b)
                if (int(o) & 1) != line:
                    continue
                if adv:
                    out.add((n, buf + (a,), None))
                else:
                    other = tx.step(s, 1 - a, b)
                    free = pk is None and other[0] == n and (int(other[1]) & 1) == line and not other[2]
                    out.add((n, buf, None if free else a))
        return out

    def step(hyps, line, b):
        new = advance(hyps, line, b)
        if not new:
            if resync == "retry":
                new = advance(init, line, b)
            return (frozenset(new) if new else init), 0, 0, error_ev
        heads = {buf[0] if buf else None for _s, buf, _pk in new}
        if len(heads) == 1 and None not in heads:
            bit = heads.pop()
            return frozenset((s, buf[1:], pk) for s, buf, pk in new), bit, 1, emit_ev
        if max(len(buf) for _s, buf, _pk in new) > max_lag:
            raise FstError("%s: a data bit is still undecided after %d line bits" % (tx.name, max_lag))
        return frozenset(new), 0, 0, drop_ev
    return Machine("rx", init, step, name or "invert(%s)" % tx.name)


# ------------------------------------------------- codes with no hand decoder
def miller(idle=0):
    """Miller code (delay modulation; RFID tags, magnetic recording): two half
    cells per data bit. A 1 has a transition in the middle of the cell, and a
    0 that follows a 0 has one at the start. Only the encoder is written; the
    decoder is invert(miller())."""
    def step(st, a, b):
        level, phase, prev = st
        if phase == 0:
            lv = level ^ int(a == 0 and prev == 0)
            return (lv, 1, prev), lv, 0, NONE
        lv = level ^ int(a == 1)
        return (lv, 0, a), lv, 1, NONE
    return Machine("tx", (idle, 0, 1), step, "miller")


def fm0(idle=1):
    """FM0, or biphase space (EPC Gen2 tag to reader): a transition at the
    start of every cell and another in the middle of a 0."""
    def step(st, a, b):
        level, phase = st
        if phase == 0:
            return (1 - level, 1), 1 - level, 0, NONE
        lv = level ^ int(a == 0)
        return (lv, 0), lv, 1, NONE
    return Machine("tx", (idle, 0), step, "fm0")


def pulse_distance(one_gap=3, zero_gap=1, mark=1):
    """Pulse distance coding (NEC and most consumer IR remotes): every bit is
    one slot of mark followed by zero_gap (0) or one_gap (1) slots of space.
    With 562.5 us slots and the defaults this is the NEC bit format. Variable
    length, so the decoder decides each bit one slot late."""
    def step(st, a, b):
        if st == 0:
            return 1, mark, 0, NONE                          # the mark, peeking at the bit
        gap = one_gap if a else zero_gap
        if st >= gap:
            return 0, 1 - mark, 1, NONE                      # last space slot: consume
        return st + 1, 1 - mark, 0, NONE
    return Machine("tx", 0, step, "pulse_distance")


# ---------------------------------------------------------------- built-ins
def builtin_tables():
    return {
        "can_tx": can_stuff().compile(),
        "can_rx": can_destuff().compile(),
        "hdlc_tx": (stuff(5, raw_on_b=True) | nrzi()).compile(),
        "hdlc_rx": (nrzi_decode() | destuff(5, raw_on_b=True)).compile(),
        "usb_tx": (stuff(6) | nrzi()).compile(),
        "usb_rx": (nrzi_decode() | destuff(6)).compile(),
        "manchester_tx": manchester().compile(),
        "manchester_rx": manchester_decode().compile(),
        "diff_manchester_tx": diff_manchester().compile(),
        "diff_manchester_rx": diff_manchester_decode().compile(),
        "i2c_watch": i2c_watch().compile(),
        "bmc_tx": biphase_mark().compile(),
        "bmc_rx": biphase_mark_decode().compile(),
    }


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["invert"]:
        codes = {"can": can_stuff(), "hdlc": stuff(5, raw_on_b=True) | nrzi(), "usb": stuff(6) | nrzi(),
                 "manchester": manchester(), "diff_manchester": diff_manchester(), "bmc": biphase_mark(),
                 "miller": miller(), "fm0": fm0(), "nec": pulse_distance()}
        for name, m in codes.items():
            t = (invert(m, emit_ev=SET, drop_ev=CLR) if name == "can" else invert(m)).compile()
            print("%-20s %2d states  %s" % (name + "_rx", t.nstates, " ".join("%08x" % w for w in t.words())))
        sys.exit(0)
    for name, t in builtin_tables().items():
        print("%-20s %2d states  %s" % (name, t.nstates, " ".join("%08x" % w for w in t.words())))
