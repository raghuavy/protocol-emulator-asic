#!/usr/bin/env python3
# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
pgproof: exhaustive proofs about wire automaton tables.

A table is a finite state machine, so properties over all infinite bit
sequences can be decided by exploring every reachable state of a small
product machine. These checks run on the 64 entry tables exactly as they
are loaded into the chip (Table.entries), not on the Python generators.

roundtrip(enc, dec)
    For every data sequence, feeding the encoder's line bits into the
    decoder gives back exactly the data, in order, with bounded lag and no
    alarm. Also checks that the encoder never stalls forever without
    consuming data. The state is (encoder state, decoder state, current
    data bit, bits in flight), which stays finite because the lag is bounded.

max_run(enc, value=None)
    The longest run of equal line bits (or of `value`) the encoder can
    produce, over all data sequences.

detects_run(dec, n, value=None)
    The decoder raises ALARM on every line sequence that contains n equal
    bits (or n copies of `value`), at the latest on the nth bit. Checked
    from every reachable decoder state, for every line sequence.

flag_counts(dec)
    In every reachable state, a step that emits a data bit sets FLAG and a
    step that drops a bit clears it (an ALARM may replace either). RX
    programs rely on this to count data bits with `jmp pin`.

exact(enc, dec)
    The decoder raises ALARM on exactly the line sequences the encoder can
    never produce: on the first bit where no data sequence explains the line,
    and never before. So it catches every line error the code itself can
    reveal. Checked by tracking, next to the decoder state, the set of
    encoder states (and peeked data bits) consistent with the line so far.

agree_until_alarm(t1, t2)
    The two tables give the same outputs on every line sequence up to and
    including the first ALARM (they may resynchronise differently after it).

equivalent(t1, t2)
    The two tables behave identically from state 0 (used to discard
    mutants that cannot be told apart, when measuring how strong the
    proofs are).

    python3 pgproof.py        proves the properties of the built-in codes
    python3 pgproof.py invert proves the decoders pgfst.invert derives
"""

from collections import deque

import pgfst
from pgfst import ALARM, CLR, SET, Table, builtin_tables


class ProofError(Exception):
    pass


def _e(t, s, a, b):
    e = t.entries[4 * s + 2 * a + b]
    return e & 15, (e >> 4) & 1, (e >> 5) & 1, e >> 6


def roundtrip(enc, dec, b=0, max_lag=8, start=(0, 0)):
    """Prove decode(encode(x)) == x for every data sequence x. Returns stats."""
    init = [(start[0], start[1], d, ()) for d in (0, 1)]
    seen = set(init)
    todo = deque(init)
    max_q = 0
    while todo:
        se, sd, d, q = todo.popleft()
        ne, line, adv, _ = _e(enc, se, d, b)
        q2 = q + (d,) if adv else q
        nd, o, emit, ev = _e(dec, sd, line, b)
        if ev == ALARM:
            raise ProofError("false alarm: enc %d dec %d data %d queue %s" % (se, sd, d, q))
        if emit:
            if not q2:
                raise ProofError("decoder emitted a bit that was never sent (enc %d dec %d)" % (se, sd))
            if o != q2[0]:
                raise ProofError("decoder emitted %d, expected %d (enc %d dec %d)" % (o, q2[0], se, sd))
            q2 = q2[1:]
        if len(q2) > max_lag:
            raise ProofError("lag over %d bits: the decoder falls behind (enc %d dec %d)" % (max_lag, se, sd))
        max_q = max(max_q, len(q2))
        for d2 in ((0, 1) if adv else (d,)):
            st = (ne, nd, d2, q2)
            if st not in seen:
                seen.add(st)
                todo.append(st)
    # progress: from every encoder state, each data bit is consumed within 16 steps
    for s in range(enc.nstates):
        for d in (0, 1):
            cur = s
            for _ in range(17):
                cur, _o, adv, _ev = _e(enc, cur, d, b)
                if adv:
                    break
            else:
                raise ProofError("encoder state %d never consumes data bit %d" % (s, d))
    return {"states": len(seen), "max_lag": max_q}


def max_run(enc, b=0, value=None, start=0):
    """Longest run of equal (or `value`) line bits over all data sequences."""
    init = [(start, d, None, 0) for d in (0, 1)]
    seen, todo, best = set(init), deque(init), 0
    while todo:
        s, d, last, run = todo.popleft()
        n, line, adv, _ = _e(enc, s, d, b)
        if value is None:
            run = run + 1 if line == last else 1
        else:
            run = run + 1 if line == value else 0
        best = max(best, run)
        if best > 64:
            return float("inf")
        for d2 in ((0, 1) if adv else (d,)):
            st = (n, d2, line, run)
            if st not in seen:
                seen.add(st)
                todo.append(st)
    return best


def detects_run(dec, n, b=0, value=None):
    """Every line sequence with n equal bits raises ALARM by its nth bit."""
    # reachable decoder states from 0 under any line input
    reach, todo = {0}, deque([0])
    while todo:
        s = todo.popleft()
        for a in (0, 1):
            ns = _e(dec, s, a, b)[0]
            if ns not in reach:
                reach.add(ns)
                todo.append(ns)
    # from any reachable state with any history, look for n equal bits without an alarm
    init = [(s, None, 0) for s in reach]
    seen, todo = set(init), deque(init)
    while todo:
        s, last, run = todo.popleft()
        for a in (0, 1):
            ns, _o, _adv, ev = _e(dec, s, a, b)
            if value is None:
                r = run + 1 if a == last else 1
            else:
                r = run + 1 if a == value else 0
            if ev == ALARM:
                continue                    # this path is detected
            if r >= n:
                raise ProofError("%d equal bits without an alarm (state %d)" % (n, s))
            st = (ns, a, r)
            if st not in seen:
                seen.add(st)
                todo.append(st)
    return True


def _reach(t, b=0):
    reach, todo = {0}, deque([0])
    while todo:
        s = todo.popleft()
        for a in (0, 1):
            ns = _e(t, s, a, b)[0]
            if ns not in reach:
                reach.add(ns)
                todo.append(ns)
    return reach


def flag_counts(dec, b=0):
    for s in _reach(dec, b):
        for a in (0, 1):
            _n, _o, adv, ev = _e(dec, s, a, b)
            if ev != ALARM and ev != (SET if adv else CLR):
                raise ProofError("state %d input %d: emit=%d but event %d" % (s, a, adv, ev))
    return True


def _obs(t, s, a, b):
    n, o, adv, ev = _e(t, s, a, b)
    if t.kind == "rx" and not adv:
        o = 0                                   # a dropped bit's value is not observable
    if t.kind == "watch":
        o = adv = 0
    return n, (o, adv, ev)


def equivalent(t1, t2, bs=(0,)):
    seen, todo = {(0, 0)}, deque([(0, 0)])
    while todo:
        s1, s2 = todo.popleft()
        for b in bs:
            for a in (0, 1):
                n1, o1 = _obs(t1, s1, a, b)
                n2, o2 = _obs(t2, s2, a, b)
                if o1 != o2:
                    return False
                if (n1, n2) not in seen:
                    seen.add((n1, n2))
                    todo.append((n1, n2))
    return True


def _enc_moves(enc, hyps, line, b):
    """Encoder hypotheses (state, peeked bit) after one line bit."""
    out = set()
    for s, pk in hyps:
        for a in ((0, 1) if pk is None else (pk,)):
            n, o, adv, _ = _e(enc, s, a, b)
            if o != line:
                continue
            if adv:
                out.add((n, None))
            else:
                n2, o2, adv2, _ = _e(enc, s, 1 - a, b)
                free = pk is None and (n2, o2, adv2) == (n, o, 0)
                out.add((n, None if free else a))
    return frozenset(out)


def exact(enc, dec, bs=(0,)):
    """Prove: dec alarms on a line sequence exactly when enc cannot produce it."""
    init = (0, frozenset([(0, None)]))
    seen, todo = {init}, deque([init])
    while todo:
        sd, hyps = todo.popleft()
        for b in bs:
            for line in (0, 1):
                nd, _o, _adv, ev = _e(dec, sd, line, b)
                nh = _enc_moves(enc, hyps, line, b)
                if not nh:
                    if ev != ALARM:
                        raise ProofError("missed: line bit %d in decoder state %d cannot come from the encoder "
                                         "(states %s) but raises no alarm" % (line, sd, sorted(h[0] for h in hyps)))
                    continue
                if ev == ALARM:
                    raise ProofError("false alarm: decoder state %d, line bit %d, the encoder can be in %s"
                                     % (sd, line, sorted(h[0] for h in nh)))
                st = (nd, nh)
                if st not in seen:
                    seen.add(st)
                    todo.append(st)
    return {"states": len(seen)}


def agree_until_alarm(t1, t2, bs=(0,)):
    seen, todo = {(0, 0)}, deque([(0, 0)])
    while todo:
        s1, s2 = todo.popleft()
        for b in bs:
            for a in (0, 1):
                n1, o1 = _obs(t1, s1, a, b)
                n2, o2 = _obs(t2, s2, a, b)
                if o1 != o2:
                    return False
                if o1[2] == ALARM:
                    continue
                if (n1, n2) not in seen:
                    seen.add((n1, n2))
                    todo.append((n1, n2))
    return True


# (name, encoder machine, hand written decoder in builtin_tables or None, invert options, pin B values)
INVERT_CODES = [
    ("can", lambda: pgfst.can_stuff(), "can_rx", dict(emit_ev=SET, drop_ev=CLR), (0,)),
    ("hdlc", lambda: pgfst.stuff(5, raw_on_b=True) | pgfst.nrzi(), "hdlc_rx", {}, (0, 1)),
    ("usb", lambda: pgfst.stuff(6) | pgfst.nrzi(), "usb_rx", {}, (0,)),
    ("manchester", lambda: pgfst.manchester(), "manchester_rx", {}, (0,)),
    ("diff manchester", lambda: pgfst.diff_manchester(), "diff_manchester_rx", {}, (0,)),
    ("biphase mark", lambda: pgfst.biphase_mark(), "bmc_rx", {}, (0,)),
    ("miller", lambda: pgfst.miller(), None, {}, (0,)),
    ("fm0", lambda: pgfst.fm0(), None, {}, (0,)),
    ("nec pulse distance", lambda: pgfst.pulse_distance(), None, {}, (0,)),
]


def prove_inverted(verbose=True):
    """For every code: derive the decoder from the encoder, prove the round
    trip and exact error detection, and compare it with the hand written one."""
    bt = builtin_tables()
    rows = []
    for name, mk, hand, kw, bs in INVERT_CODES:
        m = mk()
        enc, dec = m.compile(), pgfst.invert(m, **kw).compile()
        r = {"decoder states": dec.nstates}
        for b in bs:
            r["roundtrip b=%d" % b] = roundtrip(enc, dec, b=b)["max_lag"]
        r["exact"] = exact(enc, dec, bs)["states"]
        if hand:
            h = bt[hand]
            r["hand states"] = h.nstates
            r["hand exact"] = exact(enc, h, bs)["states"]
            if not agree_until_alarm(dec, h, bs):
                raise ProofError("%s: derived and hand written decoders differ before an alarm" % name)
            r["same as hand until alarm"] = True
            r["same after alarm"] = equivalent(dec, h, bs)
        rows.append((name, r))
        if verbose:
            print("PROVED  %-20s %s" % (name, r))
    return rows


def prove_builtins(verbose=True):
    t = builtin_tables()
    results = []

    def check(name, fn):
        r = fn()
        results.append((name, r))
        if verbose:
            print("PROVED  %-58s %s" % (name, r))

    check("can: roundtrip can_rx(can_tx(x)) == x", lambda: roundtrip(t["can_tx"], t["can_rx"]))
    check("can: encoder never sends 6 equal bits", lambda: max_run(t["can_tx"]) <= 5 or _fail())
    check("can: decoder alarms on every 6 equal bits", lambda: detects_run(t["can_rx"], 6))
    check("can: decoder FLAG marks every emitted data bit", lambda: flag_counts(t["can_rx"]))
    check("can: encoder FLAG marks every consumed data bit", lambda: flag_counts(t["can_tx"]))
    check("hdlc: roundtrip (NRZI + stuffing)", lambda: roundtrip(t["hdlc_tx"], t["hdlc_rx"]))
    check("hdlc: line never holds a level 7 bits (data mode)", lambda: max_run(t["hdlc_tx"]) <= 6 or _fail())
    check("hdlc: decoder alarms (flag or abort) when the line holds 7 bits",
          lambda: detects_run(t["hdlc_rx"], 7))
    check("usb: roundtrip (NRZI + stuffing after 6 ones)", lambda: roundtrip(t["usb_tx"], t["usb_rx"]))
    check("usb: line never holds a level 8 bits", lambda: max_run(t["usb_tx"]) <= 7 or _fail())
    check("usb: decoder alarms when the line holds 8 bits", lambda: detects_run(t["usb_rx"], 8))
    check("manchester: roundtrip", lambda: roundtrip(t["manchester_tx"], t["manchester_rx"]))
    check("manchester: line never holds a level 3 half bits", lambda: max_run(t["manchester_tx"]) <= 2 or _fail())
    check("manchester: decoder alarms on 3 equal half bits", lambda: detects_run(t["manchester_rx"], 3))
    check("diff manchester: roundtrip", lambda: roundtrip(t["diff_manchester_tx"], t["diff_manchester_rx"]))
    check("diff manchester: line never holds a level 3 half bits",
          lambda: max_run(t["diff_manchester_tx"]) <= 2 or _fail())
    check("biphase mark: roundtrip", lambda: roundtrip(t["bmc_tx"], t["bmc_rx"]))
    check("biphase mark: line never holds a level 3 half bits", lambda: max_run(t["bmc_tx"]) <= 2 or _fail())
    return results


def _fail():
    raise ProofError("bound exceeded")


def mutation_score(enc_name, dec_name, extra=None):
    """Flip every bit of every entry of the decoder, one at a time. Among the
    mutants that behave differently from the original (under pin B = 0),
    count how many the proofs reject. A proof that passes vacuously would
    reject none."""
    t = builtin_tables()
    enc, dec = t[enc_name], t[dec_name]
    killed = distinct = 0
    for k in range(4 * dec.nstates):
        for bit in range(8):
            m = list(dec.entries)
            m[k] ^= 1 << bit
            mt = Table(dec.kind, m, 16, dec.name)
            if equivalent(dec, mt):
                continue
            distinct += 1
            try:
                roundtrip(enc, mt)
                for f in extra or ():
                    f(mt)
            except ProofError:
                killed += 1
    return killed, distinct


def _obs_data(t, s, a, b):
    """What a receiver acts on: the emitted data bit and the alarm. FLAG SET
    and CLR events (checked by flag_counts) and outputs on the alarm step
    itself are left out."""
    n, o, adv, ev = _e(t, s, a, b)
    al = ev == ALARM
    return n, (0 if (al or not adv) else o, 0 if al else adv, al)


def agree_data(t1, t2, b=0):
    """Same data bits and alarms on every line sequence up to the first alarm."""
    seen, todo = {(0, 0)}, deque([(0, 0)])
    while todo:
        s1, s2 = todo.popleft()
        for a in (0, 1):
            n1, o1 = _obs_data(t1, s1, a, b)
            n2, o2 = _obs_data(t2, s2, a, b)
            if o1 != o2:
                return False
            if not o1[2] and (n1, n2) not in seen:
                seen.add((n1, n2))
                todo.append((n1, n2))
    return True


def mutation_score_data(enc_name, dec_name):
    """Flip every bit of every decoder entry. Among the mutants whose data or
    alarms differ before the first alarm, count those roundtrip + exact
    reject. All of them means the two proofs pin the decoder down fully."""
    t = builtin_tables()
    enc, dec = t[enc_name], t[dec_name]
    killed = distinct = 0
    for k in range(4 * dec.nstates):
        for bit in range(8):
            m = list(dec.entries)
            m[k] ^= 1 << bit
            mt = Table(dec.kind, m, 16, dec.name)
            if agree_data(dec, mt):
                continue
            distinct += 1
            try:
                roundtrip(enc, mt)
                exact(enc, mt)
            except ProofError:
                killed += 1
    return killed, distinct


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["invert"]:
        prove_inverted()
        for enc_name, dec_name in (("can_tx", "can_rx"), ("hdlc_tx", "hdlc_rx"), ("usb_tx", "usb_rx"),
                                   ("manchester_tx", "manchester_rx"), ("diff_manchester_tx", "diff_manchester_rx"),
                                   ("bmc_tx", "bmc_rx")):
            k, d = mutation_score_data(enc_name, dec_name)
            print("MUTANTS %-20s %3d of %3d mutants that change data or alarms before the first alarm rejected"
                  % (dec_name, k, d))
        sys.exit(0)
    prove_builtins()
    for enc, dec, extra in (("can_tx", "can_rx", (lambda m: detects_run(m, 6), flag_counts)),
                            ("hdlc_tx", "hdlc_rx", (lambda m: detects_run(m, 7),)),
                            ("usb_tx", "usb_rx", (lambda m: detects_run(m, 8),)),
                            ("manchester_tx", "manchester_rx", (lambda m: detects_run(m, 3),)),
                            ("diff_manchester_tx", "diff_manchester_rx", ())):
        k, d = mutation_score(enc, dec, extra)
        print("MUTANTS %-20s %3d of %3d behaviourally distinct decoder mutants rejected" % (dec, k, d))
