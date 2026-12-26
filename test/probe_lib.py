# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
The probe study's protocol models (low-speed USB, 10BASE-T, JTAG, CAN with
arbitration), copied from test/test_probe.py on the probe branch so the v3
option tests (test_v3_proto.py) can reuse them. Not in the default test list.
"""

import os
import sys

import cocotb
from cocotb.triggers import FallingEdge, Timer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pg_tb import bit, load_programs, start  # noqa: E402
import polyglot as pgl                              # noqa: E402

CLK_NS = int(os.environ.get("PG_CLK_NS", "40"))   # the signed-off 25 MHz (docs/probe.md rule 5); PG_CLK_NS=50 for 20 MHz
F_SYS = 1e9 / CLK_NS
PR = load_programs("probe.pg")


def require_freeze():
    """The probe ran on the frozen v2 RTL; in v3 these helpers are a library."""


async def drain(h, sm):
    n = await h.rx_level(sm)
    if not n:
        return []
    got = await h.get(sm, n)
    return [got] if n == 1 else list(got)


# ======================================================================= JTAG
TLR, RTI, SELDR, CAPDR, SHDR, EX1DR, PADR, EX2DR, UPDR, SELIR, CAPIR, SHIR, EX1IR, PAIR, EX2IR, UPIR = range(16)
NEXT = {  # IEEE 1149.1 TAP controller: state -> (next on TMS=0, next on TMS=1)
    TLR: (RTI, TLR), RTI: (RTI, SELDR), SELDR: (CAPDR, SELIR), CAPDR: (SHDR, EX1DR),
    SHDR: (SHDR, EX1DR), EX1DR: (PADR, UPDR), PADR: (PADR, EX2DR), EX2DR: (SHDR, UPDR),
    UPDR: (RTI, SELDR), SELIR: (CAPIR, TLR), CAPIR: (SHIR, EX1IR), SHIR: (SHIR, EX1IR),
    EX1IR: (PAIR, UPIR), PAIR: (PAIR, EX2IR), EX2IR: (SHIR, UPIR), UPIR: (RTI, SELDR)}


class Tap:
    """One TAP: instruction register of irlen bits, IDCODE and BYPASS."""

    def __init__(self, irlen, idcode, idcode_ir):
        self.irlen, self.idcode, self.idcode_ir = irlen, idcode, idcode_ir
        self.bypass_ir = (1 << irlen) - 1
        self.state, self.ir, self.sr, self.srlen, self.tdo = TLR, idcode_ir, 0, 1, 1

    def rise(self, tms, tdi):
        s = self.state
        if s == TLR:
            self.ir = self.idcode_ir
        elif s == CAPIR:
            self.sr, self.srlen = 0b01, self.irlen          # captured IR ends in ...01
        elif s == CAPDR:
            if self.ir == self.idcode_ir:
                self.sr, self.srlen = self.idcode, 32
            else:
                self.sr, self.srlen = 0, 1                  # BYPASS (and anything else)
        elif s in (SHDR, SHIR):
            self.sr = (self.sr >> 1) | (tdi << (self.srlen - 1))
        elif s == UPIR:
            self.ir = self.sr & ((1 << self.irlen) - 1)
        self.state = NEXT[s][tms]

    def fall(self):
        self.tdo = self.sr & 1 if self.state in (SHDR, SHIR) else 1


class JtagChain:
    """TDI -> tap0 -> tap1 -> TDO, on TCK/TMS/TDI = uo_out[2]/[1]/[0], TDO = ui_in[3]."""

    def __init__(self, dut, pins):
        self.dut, self.pins = dut, pins
        self.taps = [Tap(4, 0x4BA00477, 0b1110), Tap(5, 0x12345679, 0b00001)]
        self.violations, self.edges, self.last = [], [], None
        cocotb.start_soon(self._run())

    async def _run(self):
        tck = 0
        t = 0
        prev_io = None
        while True:
            await FallingEdge(self.dut.clk)
            t += 1
            u = int(self.dut.uo_out.value)
            tdi, tms, c = u & 1, (u >> 1) & 1, (u >> 2) & 1
            if prev_io is not None and (tdi, tms) != prev_io and c == 1:
                self.violations.append(t)               # TDI/TMS changed while TCK high
            prev_io = (tdi, tms)
            if c and not tck:
                self.edges.append(t)
                t0, t1 = self.taps
                tdi1 = t0.tdo
                t0.rise(tms, tdi)
                t1.rise(tms, tdi1)
            elif tck and not c:
                for tap in self.taps:
                    tap.fall()
            tck = c
            self.pins.set_ui(3, self.taps[1].tdo)


def jtag_words(seq):
    """(tms, tdi) list -> TX words, padded with TMS=0 to whole words (16 clocks each)."""
    seq = list(seq) + [(0, 0)] * (-len(seq) % 16)
    words = []
    for k in range(0, len(seq), 16):
        w = 0
        for i, (tms, tdi) in enumerate(seq[k:k + 16]):
            w |= (tdi | (tms << 1)) << (2 * i)
        words.append(w)
    return words, len(seq)


def scan(tms_tdi_in_shift, ir):
    """From Run-Test/Idle: an IR or DR scan, back to Run-Test/Idle. Returns (seq, shift slice)."""
    head = [(1, 0), (1, 0), (0, 0), (0, 0)] if ir else [(1, 0), (0, 0), (0, 0)]
    bits = list(tms_tdi_in_shift)
    shift = [(0, b) for b in bits[:-1]] + [(1, bits[-1])]
    tail = [(1, 0), (0, 0)]
    return head + shift + tail, slice(len(head), len(head) + len(bits))


@cocotb.test()
async def test_jtag_two_tap_chain(dut):
    """P3: TLR, IDCODE read of a 2 TAP chain, BYPASS via IR scan, DR scan through both bypass bits."""
    require_freeze()
    h, pins = await start(dut, CLK_NS)
    p = PR["jtag"]
    chain = JtagChain(dut, pins)
    await h.load(p, 0)
    await h.configure(0, p, 0, shift=pgl.shiftctrl(autopull=True, autopush=True, push_thresh=16),
                      out_base=pgl.out(0), out_count=2, sideset_base=pgl.out(2), in_base=pgl.inp(3))
    reset = [(1, 0)] * 5 + [(0, 0)]
    idscan, id_sl = scan([0] * 64, ir=False)
    irscan, ir_sl = scan([1] * 9, ir=True)                  # BYPASS = all ones, 4 + 5 bits
    pattern = [1, 0, 1, 1, 0, 0, 1, 0, 1, 1]
    bpscan, bp_sl = scan(pattern + [0, 0], ir=False)
    seq = reset + idscan + irscan + bpscan
    words, nclk = jtag_words(seq)
    await h.enable(1)
    tdo = []
    for k in range(0, len(words), 4):
        await h.put(0, *words[k:k + 4])
        while len(tdo) < 16 * min(k + 4, len(words)):
            for w in await drain(h, 0):
                tdo += [(w >> (16 + i)) & 1 for i in range(16)]
            await Timer(2, unit="us")
    base = [len(reset), len(reset) + len(idscan), len(reset) + len(idscan) + len(irscan)]
    ids = tdo[base[0] + id_sl.start: base[0] + id_sl.stop]
    id0 = sum(b << i for i, b in enumerate(ids[:32]))
    id1 = sum(b << i for i, b in enumerate(ids[32:]))
    # TDO shows the TAP nearest TDO first: tap1 then tap0
    assert (id1, id0) == (0x4BA00477, 0x12345679), "IDCODEs %08x %08x" % (id0, id1)
    cap = tdo[base[1] + ir_sl.start: base[1] + ir_sl.stop]
    assert cap[:5] == [1, 0, 0, 0, 0] and cap[5:] == [1, 0, 0, 0], "IR capture %s" % cap
    out = tdo[base[2] + bp_sl.start: base[2] + bp_sl.stop]
    assert out[2:] == pattern, "bypass shift %s" % out
    assert chain.taps[0].ir == 0b1111 and chain.taps[1].ir == 0b11111
    assert not chain.violations, "TDI/TMS changed while TCK high at %s" % chain.violations[:4]
    gaps = sorted(b - a for a, b in zip(chain.edges, chain.edges[1:]))
    period = gaps[len(gaps) // 2] * CLK_NS                 # TCK period while it runs
    avg = (chain.edges[-1] - chain.edges[0]) / (len(chain.edges) - 1) * CLK_NS
    assert len(chain.edges) == nclk and period <= 1000, "TCK period %.0f ns" % period
    dut._log.info("JTAG: %d TCK cycles, TCK %.2f MHz while running, %.2f MHz average with host refill "
                  "pauses, IDCODEs %08x %08x", nclk, 1e3 / period, 1e3 / avg, id1, id0)


# ================================================================ USB (LS)
LS_NS = 1e9 / 1.5e6
_q = LS_NS / CLK_NS / 10                                # 10 ticks a bit (1 + 171/256 clocks a tick at 25 MHz)
USB_DIV = (int(_q) << 16) | (round((_q - int(_q)) * 256) << 8)


def crc5_usb(bits):
    c = 0x1F
    for b in bits:
        fb = (c ^ b) & 1
        c = (c >> 1) ^ (0x14 if fb else 0)
    return c ^ 0x1F


def crc16_usb(bits):
    c = 0xFFFF
    for b in bits:
        fb = (c ^ b) & 1
        c = (c >> 1) ^ (0xA001 if fb else 0)
    return c ^ 0xFFFF


def lsb_bits(v, n):
    return [(v >> i) & 1 for i in range(n)]


def bytes_bits(data):
    return [b for byte in data for b in lsb_bits(byte, 8)]


SYNC = lsb_bits(0x80, 8)


def crc16_preset(prefix):
    """The register value that becomes 0xFFFF after the prefix bits (CRC run backwards)."""
    c = 0xFFFF
    for b in reversed(prefix):
        fb = (c >> 15) & 1                             # poly 0xA001 has bit 15, (c >> 1) does not
        c = ((c ^ (0xA001 if fb else 0)) << 1) & 0xFFFF | (fb ^ b)
    return c


def usb_tx_words(bits, crc16):
    """TX FIFO words for usb_tx: header, CRC preset, then the bits 16 a word."""
    assert len(bits) % 16 == 0
    pre = crc16_preset(bits[:16]) if crc16 else 0
    words = [(len(bits) - 2) | (int(crc16) << 16), pre]
    words += [sum(b << i for i, b in enumerate(bits[k:k + 16])) for k in range(0, len(bits), 16)]
    return words


def usb_decode(trace, period):
    """
    Independent low-speed USB receiver on a per clock (D+, D-) trace. Clock
    recovery re-anchors on every D- edge; samples at the middle of each bit.
    Returns a list of packets: dict(bytes, se0_ns, edges, cells, error).
    """
    n, pkts, i = len(trace), [], 1
    while True:
        while i < n and not (trace[i - 1] == (0, 1) and trace[i][1] == 0):
            i += 1
        if i >= n:
            return pkts
        t0, anchor, k, last = i, i, 0, i
        prev, ones, bits, cells, err, edges = "J", 0, [], 0, None, [i]
        while True:
            ts = int(anchor + period / 2 + k * period)
            if ts >= n:
                err = "trace ends inside a packet"
                break
            e = None
            for c in range(last + 1, ts + 1):
                if trace[c][1] != trace[c - 1][1]:
                    e = c
            if e is not None and e > anchor:
                anchor, k = e, 0
                edges.append(e)
                continue
            last, k = ts, k + 1
            dp, dm = trace[ts]
            if (dp, dm) == (0, 0):
                break
            if (dp, dm) == (1, 1):
                err = err or "SE1 at clock %d" % ts
            sym = "K" if dp else "J"
            if dm == dp:
                err = err or "D- not the complement of D+ at clock %d" % ts
            cells += 1
            b = int(sym == prev)
            prev = sym
            if ones == 6:
                if b:
                    err = err or "stuff error"
                ones = 0
                continue
            ones = ones + 1 if b else 0
            bits.append(b)
        # SE0 length on the raw trace
        s = last
        while s > t0 and trace[s - 1] == (0, 0):
            s -= 1
        e = last
        while e < n and trace[e] == (0, 0):
            e += 1
        j_after = 0
        while e + j_after < n and trace[e + j_after] == (0, 1):
            j_after += 1
        data = [sum(bits[q + r] << r for r in range(8)) for q in range(0, len(bits) - 7, 8)]
        pkts.append(dict(bits=bits, bytes=data, se0_ns=(e - s) * CLK_NS, j_ns=j_after * CLK_NS,
                         edges=edges, t0=t0, cells=cells, error=err, extra=len(bits) % 8))
        i = e + 1


def bit_period_ns(pkt, period):
    """Bit time from a least squares line through the packet's D- edges (edge j at cell m_j)."""
    t0 = pkt["edges"][0]
    ts = [e - t0 for e in pkt["edges"]]
    ms = [round(t / period) for t in ts]
    n, sm, st = len(ms), sum(ms), sum(ts)
    smm, smt = sum(m * m for m in ms), sum(m * t for m, t in zip(ms, ts))
    return (n * smt - sm * st) / (n * smm - sm * sm) * CLK_NS


def check_usb_packet(pkt, pid, body_bits=None):
    assert pkt["error"] is None, pkt["error"]
    assert pkt["extra"] == 0, "packet is not whole bytes"
    assert pkt["bytes"][0] == 0x80, "SYNC %02x" % pkt["bytes"][0]
    assert pkt["bytes"][1] == pid, "PID %02x" % pkt["bytes"][1]
    rest = pkt["bits"][16:]
    if pid == 0x2D:                                    # token: 11 bits and CRC5
        assert crc5_usb(rest[:11]) == sum(b << i for i, b in enumerate(rest[11:16])), "CRC5"
    else:                                              # data: payload and CRC16
        assert crc16_usb(rest[:-16]) == sum(b << i for i, b in enumerate(rest[-16:])), "CRC16"
    if body_bits is not None:
        assert rest[:len(body_bits)] == body_bits


async def setup_usb_tx(h, dut, pins):
    """SM0 usb_tx on D- (G9), SM1 usb_mirror on D+ (G8), SE0 control on link G24."""
    from pgfst import Table, stuff, nrzi, SET, CLR
    tx, mir = PR["usb_tx"], PR["usb_mirror"]
    await h.load(tx, 0)
    await h.load(mir, 32)
    await h.configure(0, tx, 0, clk_div=USB_DIV,
                      shift=pgl.shiftctrl(autopull=True, out_right=True, pull_thresh=16, fjoin_tx=True),
                      out_base=pgl.out(1), out_count=1, set_base=pgl.out(1), set_count=1,
                      sideset_base=pgl.link(0), jmp_pin=pgl.flag_pin(0))
    await h.configure(1, mir, 32, out_base=pgl.out(0), out_count=1, in_base=pgl.flag_pin(1))
    await h.wr(pgl.sm_reg(0, pgl.CRC_POLY), 0xA001)
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL), pgl.crcctrl(16, True, src_in=False))
    await h.exec(0, pgl.i_set("pins", 1))              # D- high: J
    table = (stuff(6, data_ev=SET, stuff_ev=CLR) | nrzi()).compile()
    await h.wa_load(0, table, pgl.WA_TX)
    gate = Table("watch", [0x40, 0x80, 0x80, 0x80] + [0] * 60, 1, "not_dm_not_se0")
    await h.wa_load(1, gate, pgl.WA_WATCH, pin_a=pgl.out(1), pin_b=pgl.link(0))
    return table


def usb_trace(dut):
    trace = []

    async def run():
        while True:
            await FallingEdge(dut.clk)
            u = int(dut.uo_out.value)
            trace.append((u & 1, (u >> 1) & 1))
    cocotb.start_soon(run())
    return trace


@cocotb.test()
async def test_usb_ls_host_tx(dut):
    """P1a: SETUP token and DATA0 (chip CRC16) at 1.5 Mbit/s, decoded by an independent receiver."""
    require_freeze()
    h, pins = await start(dut, CLK_NS)
    trace = usb_trace(dut)
    await setup_usb_tx(h, dut, pins)
    period = LS_NS / CLK_NS
    addr, endp = 5, 0
    tok = lsb_bits(addr, 7) + lsb_bits(endp, 4)
    tok_bits = SYNC + lsb_bits(0x2D, 8) + tok + lsb_bits(crc5_usb(tok), 5)
    setup = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]      # GET_DESCRIPTOR
    data_bits = SYNC + lsb_bits(0xC3, 8) + bytes_bits(setup)
    # The host link carries 16 packet bits per 32 bit word, slower than the line
    # (1.25 vs 1.5 Mbit/s at clk/10), so each packet is queued whole (joined
    # TX FIFO, 8 words) before SM0 is let go. SM1 keeps mirroring throughout.
    await h.put(0, *usb_tx_words(tok_bits, False))
    await h.enable(0b11)
    await Timer(int(60 * LS_NS), unit="ns")
    await h.wr(pgl.CTRL, 0b10)
    await h.put(0, *usb_tx_words(data_bits, True))
    await h.wr(pgl.CTRL, 0b11)
    await Timer(int(130 * LS_NS), unit="ns")
    pkts = usb_decode(trace, period)
    if os.environ.get("PG_DEBUG"):
        for p in pkts:
            dut._log.info("pkt cells %d bits %d err %s bits %s", p["cells"], len(p["bits"]), p["error"],
                          "".join(map(str, p["bits"])))
        t0 = pkts[0]["t0"]
        dut._log.info("trace dm %s", "".join(str(d) for _, d in trace[t0 - 5:t0 + 900]))
        dut._log.info("trace dp %s", "".join(str(d) for d, _ in trace[t0 - 5:t0 + 900]))
    assert len(pkts) == 2, "%d packets: %s" % (len(pkts), [p["error"] for p in pkts])
    check_usb_packet(pkts[0], 0x2D, tok)
    check_usb_packet(pkts[1], 0xC3, bytes_bits(setup))
    crc = pkts[1]["bytes"][-2] | (pkts[1]["bytes"][-1] << 8)
    assert crc == 0x94DD, "CRC16 %04x (expected DD 94 for this SETUP packet)" % crc
    for p in pkts:
        assert 1250 <= p["se0_ns"] <= 1500, "SE0 %d ns" % p["se0_ns"]
        assert p["j_ns"] >= LS_NS, "J after SE0 %d ns" % p["j_ns"]
        bp = bit_period_ns(p, period)
        assert abs(bp / LS_NS - 1) < 0.001, "bit time %.2f ns" % bp
    dut._log.info("USB LS host TX: token %s, DATA0 %s, SE0 %d and %d ns, bit time %.2f ns (%+.3f%%)",
                  " ".join("%02x" % b for b in pkts[0]["bytes"]),
                  " ".join("%02x" % b for b in pkts[1]["bytes"]),
                  pkts[0]["se0_ns"], pkts[1]["se0_ns"], bit_period_ns(pkts[1], period),
                  100 * (bit_period_ns(pkts[1], period) / LS_NS - 1))


def nrzi_line(bits):
    """Data bits (SYNC included) -> line symbols: stuff a 0 after six 1s, NRZI from J, then EOP."""
    out, level, ones = [], "J", 0
    for b in bits:
        if not b:
            level = "K" if level == "J" else "J"
        out.append(level)
        ones = ones + 1 if b else 0
        if ones == 6:
            level = "K" if level == "J" else "J"
            out.append(level)
            ones = 0
    return out + ["0", "0", "J"]


STATE = {"J": (0, 1), "K": (1, 0), "0": (0, 0)}


class UsbBus:
    """D+ on uio0, D- on uio1. The chip drives when its OE bits are set, else the
    testbench host when sending, else the idle J of the device pull-up."""

    def __init__(self, dut, pins):
        self.dut, self.pins = dut, pins
        self.queue, self.cur, self.trace, self.clk = [], None, [], 0
        cocotb.start_soon(self._run())

    def send(self, symbols, bit_ns, gap_bits=0.0):
        self.queue.append((symbols, bit_ns, gap_bits))

    async def _run(self):
        t_next = 0.0
        while True:
            await FallingEdge(self.dut.clk)
            self.clk += 1
            now = self.clk * CLK_NS
            tb = None
            if self.cur is None and self.queue and now >= t_next:
                sym, bit_ns, gap = self.queue.pop(0)
                self.cur = (sym, bit_ns, now + gap * bit_ns)
            if self.cur is not None:
                sym, bit_ns, t0 = self.cur
                k = int((now - t0) // bit_ns)
                if 0 <= k < len(sym):
                    tb = STATE[sym[k]]
                elif k >= len(sym):
                    self.cur, t_next = None, now
            oe = int(self.dut.uio_oe.value) & 3
            if oe:
                o = int(self.dut.uio_out.value)
                line = (o & 1, (o >> 1) & 1) if oe == 3 else (0, 1)
            else:
                line = tb if tb is not None else (0, 1)
            self.pins.set_uio(0, line[0])
            self.pins.set_uio(1, line[1])
            self.trace.append(line + (int(oe != 0),))

    def chip_packets(self, since=0):
        """Decode what the chip drove (samples where its OE was on)."""
        tr = [(dp, dm) if drv else (0, 1) for dp, dm, drv in self.trace[since:]]
        return usb_decode(tr, LS_NS / CLK_NS)


def setup_packet_bits(payload, pid=0xC3):
    return SYNC + lsb_bits(pid, 8) + bytes_bits(payload) + lsb_bits(crc16_usb(bytes_bits(payload)), 16)


def token_bits(pid, addr, endp):
    f = lsb_bits(addr, 7) + lsb_bits(endp, 4)
    return SYNC + lsb_bits(pid, 8) + f + lsb_bits(crc5_usb(f), 5)


ACK_BITS = SYNC + lsb_bits(0xD2, 8)


def ack_word():
    """ACK as 16 (D+, D-) pairs for `out pins, 2`, bit 0 = D+."""
    syms = nrzi_line(ACK_BITS)[:16]
    return sum((STATE[s][0] | (STATE[s][1] << 1)) << (2 * i) for i, s in enumerate(syms))


async def setup_usb_dev(h):
    from pgfst import Table
    dev, park = PR["usb_dev"], PR["usb_park"]
    tables = __import__("pgfst").builtin_tables()
    await h.load(dev, 0)
    await h.load(park, 32)
    await h.configure(0, dev, 0, clk_div=USB_DIV,
                      shift=pgl.shiftctrl(autopush=True, in_right=True, out_right=True),
                      in_base=pgl.uio(1), jmp_pin=pgl.flag_pin(1), set_base=pgl.uio(0), set_count=2,
                      out_base=pgl.uio(0), out_count=2)
    await h.configure(1, park, 32)
    await h.wr(pgl.sm_reg(0, pgl.CRC_POLY), 0xA001)
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL), pgl.crcctrl(16, True, src_in=True))
    await h.put(0, 0xB001)                             # Y = CRC-16 residue, once
    await h.exec(0, 0x80A0)                            # pull block
    await h.exec(0, 0xA047)                            # mov y, osr
    await h.wa_load(0, tables["usb_rx"], pgl.WA_RX)
    gate = Table("watch", [0x40, 0x80, 0x80, 0x80] + [0] * 60, 1, "se0")
    await h.wa_load(1, gate, pgl.WA_WATCH, pin_a=pgl.uio(0), pin_b=pgl.uio(1))


def words_to_bits(words):
    return [(w >> i) & 1 for w in words for i in range(32)]


@cocotb.test()
async def test_usb_ls_device_rx_and_ack(dut):
    """P1b, P1c: SETUP + DATA0 received and CRC16 checked on chip; ACK only after a good DATA0."""
    require_freeze()
    h, pins = await start(dut, CLK_NS)
    bus = UsbBus(dut, pins)
    await setup_usb_dev(h)
    await h.put(0, ack_word(), ack_word())
    await h.enable(0b11)
    payload = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]
    tok, data = token_bits(0x2D, 5, 0), setup_packet_bits(payload)
    mark = len(bus.trace)
    bus.send(nrzi_line(tok), LS_NS, gap_bits=3)
    bus.send(nrzi_line(data), LS_NS, gap_bits=3)
    await Timer(int(160 * LS_NS), unit="ns")
    words = await drain(h, 0)
    assert words_to_bits(words) == tok + data, "received %s" % [hex(w) for w in words]
    # the handshake: decode what the chip drove, and time it from the end of the host's EOP
    acks = bus.chip_packets(mark)
    assert len(acks) == 1 and acks[0]["error"] is None, [a["error"] for a in acks]
    assert acks[0]["bits"] == ACK_BITS, "handshake bits %s" % acks[0]["bits"]
    tr = bus.trace[mark:]
    first_drive = next(i for i, x in enumerate(tr) if x[2])
    eop_end = max(i for i in range(first_drive) if tr[i - 1][:2] == (0, 0) and tr[i][:2] == (0, 1))
    sync = acks[0]["t0"]
    turn = (sync - eop_end) * CLK_NS / LS_NS
    assert 2 <= turn <= 6.5, "turnaround %.2f bit times" % turn
    assert 1250 <= acks[0]["se0_ns"] <= 1500, "ACK SE0 %d ns" % acks[0]["se0_ns"]
    # a corrupted DATA0: no answer
    bad = list(data)
    bad[40] ^= 1
    mark = len(bus.trace)
    bus.send(nrzi_line(tok), LS_NS, gap_bits=3)
    bus.send(nrzi_line(bad), LS_NS, gap_bits=3)
    await Timer(int(160 * LS_NS), unit="ns")
    words = await drain(h, 0)
    assert words_to_bits(words) == tok + bad
    assert not any(x[2] for x in bus.trace[mark:]), "the chip answered a corrupted packet"
    dut._log.info("USB LS device: SETUP and DATA0 received, ACK after %.2f bit times, none after a bad CRC16",
                  turn)


@cocotb.test()
async def test_usb_ls_rx_clock_tolerance(dut):
    """P1d (measurement): DATA0 receive errors versus host bit rate offset, -3% to +3%."""
    import random
    require_freeze()
    h, pins = await start(dut, CLK_NS)
    bus = UsbBus(dut, pins)
    await setup_usb_dev(h)
    await h.put(0, ack_word(), ack_word(), ack_word(), ack_word())
    await h.enable(0b11)
    rng = random.Random(1)
    per_step = int(os.environ.get("PG_USB_PACKETS", "20"))
    results = {}
    ks = [int(v) for v in os.environ.get("PG_USB_STEPS", ",".join(str(k) for k in range(-12, 13))).split(",")]
    for k in ks:
        off = k * 0.25
        bit_ns = LS_NS / (1 + off / 100)               # the host's clock is off by `off` percent
        errors = 0
        for _ in range(per_step):
            payload = [rng.getrandbits(8) for _ in range(8)]
            bits = setup_packet_bits(payload)
            mark = len(bus.trace)
            bus.send(nrzi_line(bits), bit_ns, gap_bits=2)
            await Timer(int(130 * bit_ns), unit="ns")
            words = await drain(h, 0)
            acked = any(x[2] for x in bus.trace[mark:])
            if words_to_bits(words) != bits or not acked:
                errors += 1
                if os.environ.get("PG_DEBUG"):
                    dut._log.info("acked %s words %s want %s", acked, [hex(w) for w in words],
                                  [hex(sum(b << i for i, b in enumerate(bits[q:q + 32]))) for q in range(0, len(bits), 32)])
            # restore the receiver: whatever happened, put it back at `start`
            if not acked or words_to_bits(words) != bits:
                await h.wr(pgl.CTRL, 0b10)
                await h.exec(0, pgl.i_jmp(0))
                await drain(h, 0)                      # junk pushed after a missed EOP
                await h.wr(pgl.CTRL, 0b11)
            while await h.tx_level(0) < 4:
                await h.put(0, ack_word())
        results[off] = errors
        dut._log.info("offset %+5.2f%%: %2d of %d packets wrong", off, errors, per_step)
    ok = [o for o, e in results.items() if e == 0]
    lo = hi = 0.0
    while lo - 0.25 in ok:
        lo -= 0.25
    while hi + 0.25 in ok:
        hi += 0.25
    assert 0.0 in ok, "errors at the nominal rate"
    dut._log.info("USB LS receive tolerance: error free from %+.2f%% to %+.2f%%", lo, hi)


# ================================================================ 10BASE-T
ETH_CLK_NS = 50                                         # exactly 20 MHz: one half bit per clock


def manchester_frame(trace):
    """IEEE 802.3 Manchester decode of a per clock TD+ trace (2 clocks a bit).
    Returns (bits, index of the clock after the last valid cell)."""
    r = next(i for i in range(1, len(trace)) if trace[i - 1] == 0 and trace[i] == 1)
    bits, c = [], r - 1
    while c + 1 < len(trace) and trace[c] != trace[c + 1]:
        bits.append(trace[c + 1])                      # second half is the bit value
        c += 2
    return bits, c


@cocotb.test()
async def test_10base_t_tx(dut):
    """P2: a minimum size frame at 10 Mbit/s with the FCS from the chip, TP_IDL, then link pulses."""
    import zlib
    require_freeze()
    h, pins = await start(dut, ETH_CLK_NS)
    tx, fcs = PR["eth_tx"], PR["eth_fcs"]
    tables = __import__("pgfst").builtin_tables()
    td = []

    async def capture():
        while True:
            await FallingEdge(dut.clk)
            td.append(int(dut.uo_out.value) & 1)
    cocotb.start_soon(capture())
    await h.load(tx, 0)
    await h.load(fcs, 32)
    await h.configure(0, tx, 0, shift=pgl.shiftctrl(autopull=True, out_right=True, fjoin_tx=True),
                      out_base=pgl.out(0), out_count=1, set_base=pgl.out(0), set_count=1)
    await h.configure(1, fcs, 32, shift=pgl.shiftctrl(out_right=True, in_right=True))
    await h.wr(pgl.sm_reg(1, pgl.CRC_POLY), 0xEDB88320)
    await h.wr(pgl.sm_reg(1, pgl.CRC_CTRL), pgl.crcctrl(32, True, src_in=False))
    await h.wa_load(0, tables["manchester_tx"], pgl.WA_TX)
    await h.traps(0, arm=False, timeout_vec=tx.public["end"], timeout=1)
    nlp_count = 10000                                   # 10000 * 32 clocks = 16 ms
    await h.put(0, nlp_count)
    await h.exec(0, 0x80A0)                             # pull block
    await h.exec(0, 0xA047)                             # mov y, osr
    flen = int(os.environ.get("PG_ETH_LEN", "60"))      # header and payload, multiple of 4
    frame = bytes([0xFF] * 6 + [0x02, 0x00, 0x00, 0x12, 0x34, 0x56, 0x08, 0x00] + list(range(flen - 14)))
    words = [int.from_bytes(frame[k:k + 4], "little") for k in range(0, flen, 4)]
    await h.enable(0b11)                                # (a restart empties the FIFOs)
    await h.put(0, 0x55555555, 0xD5555555)              # preamble and SFD straight to SM0
    await h.wr(pgl.CHAIN, pgl.chain({0: 1}))            # then SM0 takes SM1's output (host writes now ignored)
    await h.put(1, len(words) - 1, *words)              # the frame through SM1
    await Timer(5, unit="us")
    await h.wr(pgl.IRQ_FORCE, 1)                        # go
    await Timer(int(float(os.environ.get("PG_ETH_MS", "34")) * 1e6), unit="ns")
    bits, end = manchester_frame(td)
    data = bytes(sum(bits[q + i] << i for i in range(8)) for q in range(0, len(bits) - 7, 8))
    assert len(bits) % 8 == 0, "%d bits on the wire (not whole bytes)" % len(bits)
    assert data[:8] == bytes([0x55] * 7 + [0xD5]), "preamble/SFD %s" % data[:8].hex()
    body, got_fcs = data[8:-4], data[-4:]
    assert body == frame, "frame differs"
    assert got_fcs == (zlib.crc32(frame) & 0xFFFFFFFF).to_bytes(4, "little"), "FCS %s" % got_fcs.hex()
    # TP_IDL: what the line does after the last valid bit cell
    runs, c = [], end
    while c < len(td) and len(runs) < 3:
        k = c
        while k < len(td) and td[k] == td[c]:
            k += 1
        runs.append((td[c], (k - c) * ETH_CLK_NS))
        c = k
    # link pulses: high runs after TP_IDL
    starts = [i for i in range(c, len(td)) if td[i] == 1 and td[i - 1] == 0]
    widths = []
    for s in starts:
        w = s
        while w < len(td) and td[w]:
            w += 1
        widths.append((w - s) * ETH_CLK_NS)
    gaps_ms = [(b - a) * ETH_CLK_NS / 1e6 for a, b in zip(starts, starts[1:])]
    dut._log.info("10BASE-T: %d byte frame, FCS %s (from the chip), line after the last bit %s, "
                  "link pulses %s ns wide, %s ms apart", len(frame), got_fcs.hex(), runs[:2],
                  widths[:3], ["%.2f" % g for g in gaps_ms[:3]])
    hi = [d for v, d in runs[:2] if v == 1]
    assert hi and hi[0] >= 250, "TP_IDL high %s" % runs[:2]
    if float(os.environ.get("PG_ETH_MS", "34")) > 33:
        assert widths and all(w == 100 for w in widths), widths
        assert gaps_ms and all(8 <= g <= 24 for g in gaps_ms), gaps_ms


# ======================================================================== CAN
import pgfst                                                # noqa: E402

CAN_BIT = round(50 * 40 / CLK_NS)              # clocks a bit: 500 kbit/s (50 at 25 MHz)
CAN_DIV = ((CAN_BIT // 16) << 16) | (round((CAN_BIT / 16 - CAN_BIT // 16) * 256) << 8)   # 16 ticks a bit
TXD_G, TXING_G, BUS_G = 8, 9, 16


def can_frame_bits(ident, data):
    bits = [0] + [(ident >> (10 - i)) & 1 for i in range(11)] + [0, 0, 0]
    bits += [(len(data) >> (3 - i)) & 1 for i in range(4)]
    for byte in data:
        bits += [(byte >> (7 - i)) & 1 for i in range(8)]
    return bits


def can_crc15(bits):
    crc = 0
    for b in bits:
        fb = ((crc >> 14) & 1) ^ b
        crc = (crc << 1) & 0x7FFF
        if fb:
            crc ^= 0x4599
    return crc


def can_with_crc(fb, crc_xor=0):
    crc = can_crc15(fb) ^ crc_xor
    return fb + [(crc >> (14 - i)) & 1 for i in range(15)]


def can_stuff_ref(bits):
    """After 5 equal bits insert the complement (through the last CRC bit)."""
    out, last, run = [], None, 0
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out


def can_arb():
    """TX table: CAN stuffing plus an arbitration monitor on PIN_B = bus.
    A step checks the bit that just ended: sent recessive, bus dominant ->
    recessive from now on and ALARM (the program traps to `lost`)."""
    lost = ("lost",)

    def step(st, a, b):
        if st == lost:
            return lost, 1, 0, pgfst.ALARM
        last, cnt = st
        if cnt and last == 1 and b == 0:
            return lost, 1, 0, pgfst.ALARM
        if cnt == 5:
            return (1 - last, 1), 1 - last, 0, pgfst.CLR
        return ((a, cnt + 1) if (a == last and cnt) else (a, 1)), a, 1, pgfst.SET
    return pgfst.Machine("tx", (0, 0), step, "can_arb")


def can_tx_word(fb):
    """TX FIFO word of can_node_tx: [31:27] bits - 1, then the bits MSB first."""
    assert len(fb) <= 27, "can_node_tx holds frames of up to 1 data byte"
    w = (len(fb) - 1) << 27
    for i, b in enumerate(fb):
        w |= b << (26 - i)
    return w


class CanDecoder:
    """Receives sampled bus bits: destuffing through the CRC, then the fixed
    form fields. post = position after the CRC (0 delimiter, 1 ACK slot,
    2 ACK delimiter, 3..9 EOF)."""

    def __init__(self):
        self.bits, self.last, self.run = [], None, 0
        self.need, self.post, self.error, self.done = None, None, None, False
        self.ack = None

    def next_is_stuff(self):
        return self.post is None and self.run == 5

    def data_index(self):
        """Index in the destuffed frame of the bit about to be fed (None for a stuff bit)."""
        return None if (self.next_is_stuff() or self.post is not None) else len(self.bits)

    def feed(self, b):
        if self.post is None or self.post == -1:
            if self.run == 5:
                if b == self.last:
                    self.error = "stuff"
                self.last, self.run = b, 1
                if self.post == -1:
                    self.post = 0
                return
            self.bits.append(b)
            self.run = self.run + 1 if b == self.last else 1
            self.last = b
            if len(self.bits) == 19:
                self.need = 19 + 8 * min(int("".join(map(str, self.bits[15:19])), 2), 8) + 15
            if self.need and len(self.bits) == self.need:
                self.post = -1 if self.run == 5 else 0
            return
        if self.post == 1:
            self.ack = b == 0
        elif b == 0:
            self.error = self.error or "form %d" % self.post
        self.post += 1
        if self.post == 10:
            self.done = True

    def crc_ok(self):
        n = self.need
        return n is not None and len(self.bits) >= n and can_with_crc(self.bits[:n - 15]) == self.bits[:n]


class CanNode:
    """Testbench CAN controller written from ISO 11898-1 at the logic level:
    hard sync on SOF, sample point at 75%, arbitration, ACK. One step per
    system clock. period is the bit time in clocks (50 = nominal)."""

    def __init__(self, period=CAN_BIT):
        self.period = period
        self.pending = None            # (frame bits, crc_xor)
        self.join = True               # transmit from a SOF someone else started
        self.start_idle = True         # start our own SOF after 11 idle bits
        self.ack_enable = True
        self.txd, self.rec = 1, 10 ** 9
        self.frame = None              # current frame state
        self.log = []                  # finished frames

    def _bound(self, k):
        return int(k * self.period + 0.5)

    def _start(self, t, tx):
        f = {"t0": t, "k": 0, "dec": CanDecoder(), "tx": None, "lost_at": None,
             "bit_error": None, "next_b": 0, "next_s": int(0.75 * self.period + 0.5)}
        if tx:
            fb, x = self.pending
            f["tx"] = can_stuff_ref(can_with_crc(fb, x)) + [1] * 10
            f["sent"] = fb
            self.pending = None
        self.frame = f

    def step(self, t, bus_prev):
        """Called once a clock before the bus is resolved: returns our TXD."""
        f = self.frame
        if f is None:
            if bus_prev == 0:                                   # someone's SOF (hard sync)
                self._start(t - 1, self.pending is not None and self.join)
                f = self.frame
                f["k"], f["next_b"] = 0, self._bound(1)
                self.txd = 0 if f["tx"] else 1
                return self.txd
            if self.pending is not None and self.start_idle and self.rec >= 11 * self.period:
                self._start(t, True)
                f = self.frame
                f["next_b"] = self._bound(1)
                self.txd = 0
                return self.txd
            self.txd = 1
            return 1
        rel = t - f["t0"]
        if rel == f["next_b"]:                                  # bit boundary
            f["k"] += 1
            f["next_b"] = self._bound(f["k"] + 1)
            f["next_s"] = self._bound(f["k"]) + int(0.75 * self.period + 0.5)
            dec = f["dec"]
            if f["tx"] is not None:
                self.txd = f["tx"][f["k"]] if f["k"] < len(f["tx"]) else 1
            else:
                self.txd = 0 if (dec.post == 1 and self.ack_enable and dec.crc_ok()) else 1
        return self.txd

    def sample(self, t, bus):
        """Called once a clock after the bus is resolved."""
        self.rec = self.rec + 1 if bus else 0
        f = self.frame
        if f is None:
            return
        if t - f["t0"] != f["next_s"]:
            return
        dec = f["dec"]
        idx = dec.data_index()
        if f["tx"] is not None:
            sent = f["tx"][f["k"]] if f["k"] < len(f["tx"]) else 1
            if sent == 1 and bus == 0:
                if idx is not None and idx <= 12:                 # SOF .. RTR: arbitration
                    f["lost_at"] = f["k"]
                    f["tx"] = None
                elif dec.post != 1:                               # not the ACK slot
                    f["bit_error"] = f["k"]
                    f["tx"] = None
            elif sent == 0 and bus == 1:
                f["bit_error"] = f["k"]
                f["tx"] = None
        dec.feed(bus)
        if dec.done or dec.error or f["k"] > 200:
            f["end"] = t
            self.log.append(f)
            self.frame = None


class CanBus:
    """Wired AND of the chip's TXD (G8) and the testbench node; the chip reads
    the bus on G16. Keeps a per clock trace of (chip TXD, node TXD, bus)."""

    def __init__(self, dut, pins, node):
        self.dut, self.pins, self.node = dut, pins, node
        self.t, self.bus = 0, 1
        self.chip, self.ntx, self.trace_bus = bytearray(), bytearray(), bytearray()
        cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            chip = int(self.dut.uo_out.value) & 1                 # G8 = uo_out[0]
            ntx = self.node.step(self.t, self.bus)
            self.bus = chip & ntx
            self.node.sample(self.t, self.bus)
            self.pins.set_ui(3, self.bus)                         # G16 = ui_in[3]
            self.chip.append(chip)
            self.ntx.append(ntx)
            self.trace_bus.append(self.bus)
            self.t += 1

    async def wait_frames(self, n, timeout_bits=2000):
        for _ in range(timeout_bits * CAN_BIT // 100):
            if len(self.node.log) >= n:
                return
            await Timer(100 * CLK_NS, unit="ns")
        raise AssertionError("timed out waiting for CAN frame %d" % n)


async def setup_can_node(h):
    tx, rx = PR["can_node_tx"], PR["can_node_rx"]
    await h.load(tx, 0)
    await h.load(rx, 32)
    await h.configure(0, tx, 0, clk_div=CAN_DIV,
                      shift=pgl.shiftctrl(out_right=False, pull_thresh=32, in_right=False),
                      out_base=TXD_G, out_count=1, set_base=TXD_G, set_count=2, in_base=BUS_G,
                      jmp_pin=pgl.flag_pin(0))
    await h.configure(1, rx, 32, clk_div=CAN_DIV,
                      shift=pgl.shiftctrl(autopush=True, in_right=False, push_thresh=32, out_right=True),
                      in_base=BUS_G, set_base=TXD_G, set_count=1, jmp_pin=pgl.flag_pin(1))
    await h.exec(0, pgl.i_set("pins", 1))                       # recessive, TXING = 0
    # PG_CAN_NOARB=1 is the negative control: plain stuffing, no arbitration monitor
    arb = pgfst.can_stuff() if os.environ.get("PG_CAN_NOARB") else can_arb()
    await h.wa_load(0, arb.compile(), pgl.WA_TX, pin_b=BUS_G)
    await h.wa_load(1, pgfst.builtin_tables()["can_rx"], pgl.WA_RX)
    await h.setup_crc(0, "can15", src_in=False)
    await h.setup_crc(1, "can15", src_in=True)
    await h.traps(0, arm=False, alarm_vec=tx.public["lost"], alarm=True,
                  timeout_vec=tx.public["sof"], timeout=11 * 16)
    await h.traps(1, arm=False, alarm_vec=rx.public["stuff_error"], alarm=True)


def can_rx_words(fb):
    """Words can_node_rx pushes for a frame: its bits plus the CRC delimiter, then CRC."""
    m = len(fb) + 15
    return (m + 1) // 32 + 2


def can_rx_unpack(words, fb):
    m = len(fb) + 15 + 1
    bits = []
    for w in words[:m // 32]:
        bits += [(w >> (31 - i)) & 1 for i in range(32)]
    rest = m % 32
    bits += [(words[m // 32] >> (rest - 1 - i)) & 1 for i in range(rest)]
    return bits[:-1], bits[-1], words[m // 32 + 1]


async def can_start(dut):
    require_freeze()
    h, pins = await start(dut, CLK_NS)
    node = CanNode()
    bus = CanBus(dut, pins, node)
    await setup_can_node(h)
    return h, pins, node, bus


def chip_ack_in_slot(bus, f, k_slot):
    """(first clock, number of clocks) the chip held TXD dominant in bit k_slot of frame f."""
    t0 = f["t0"]
    a, b = t0 + int(k_slot * CAN_BIT), t0 + int((k_slot + 1) * CAN_BIT)
    seg = bus.chip[a:b]
    if 0 not in seg:
        return None, 0
    return seg.index(0), seg.count(0)


def ack_slot_index(f):
    """Bit index (from SOF) of a frame's ACK slot, from its decoder."""
    dec = f["dec"]
    stuffed = can_stuff_ref(dec.bits[:dec.need])
    return len(stuffed) + 1


@cocotb.test()
async def test_can_node_receive_and_ack(dut):
    """P4a: the chip receives frames from the testbench node, checks CRC-15 and ACKs only good ones."""
    h, pins, node, bus = await can_start(dut)
    await h.enable(0b11)
    frames = [(0x123, [0xA5, 0x0F], 0), (0x7FF, [0xFF, 0x00, 0xFF], 0),
              (0x000, [0x00] * 4, 0), (0x2AA, [0x55, 0xAA], 0x0040)]   # the last one has a bad CRC
    report = []
    for ident, data, crc_xor in frames:
        fb = can_frame_bits(ident, data)
        await h.put(1, len(fb) + 15 - 1)
        n = len(node.log)
        node.pending = (fb, crc_xor)
        await bus.wait_frames(n + 1)
        f = node.log[-1]
        nw = can_rx_words(fb)
        await h.wait_rx(1, nw, timeout_us=2000)
        words = await h.get(1, nw)
        bits, delim, crc_reg = can_rx_unpack(list(words), fb)
        assert f["bit_error"] is None and f["lost_at"] is None, "testbench frame disturbed: %s" % f
        assert bits == can_with_crc(fb, crc_xor), "chip received different bits for id %03x" % ident
        assert delim == 1, "CRC delimiter not recessive"
        k = ack_slot_index(f)
        first, held = chip_ack_in_slot(bus, f, k)
        if crc_xor:
            assert crc_reg != 0 and not f["dec"].ack, "bad CRC acknowledged (CRC reg %04x)" % crc_reg
            assert first is None, "chip drove the ACK slot for a bad frame"
        else:
            assert crc_reg == 0, "CRC register %04x for a good frame" % crc_reg
            assert f["dec"].ack, "testbench node did not see the ACK for id %03x" % ident
        report.append("id %03x %s: CRC reg %04x, ACK %s (from clock %s of the slot, %d of %d clocks)"
                      % (ident, "bad CRC" if crc_xor else "good", crc_reg, f["dec"].ack, first, held, CAN_BIT))
        await Timer(20 * CAN_BIT * CLK_NS, unit="ns")
    for r in report:
        dut._log.info("P4a " + r)


@cocotb.test()
async def test_can_node_transmit_ack_seen(dut):
    """P4b: the chip sends frames, and reports whether the testbench node acknowledged them."""
    h, pins, node, bus = await can_start(dut)
    await h.enable(0b11)
    report = []
    for ident, data, ack in ((0x456, [0x5A], True), (0x001, [], True), (0x456, [0x5A], False)):
        node.ack_enable = ack
        fb = can_frame_bits(ident, data)
        await h.put(1, len(fb) + 15 - 1)              # our receiver sees our own frame too
        n = len(node.log)
        await h.put(0, can_tx_word(fb))
        await bus.wait_frames(n + 1)
        f = node.log[-1]
        await h.wait_rx(0, 1, timeout_us=2000)
        seen = await h.get(0)
        nw = can_rx_words(fb)
        await h.wait_rx(1, nw, timeout_us=2000)
        bits, delim, crc_reg = can_rx_unpack(list(await h.get(1, nw)), fb)
        dec = f["dec"]
        assert dec.error is None and dec.bits[:dec.need] == can_with_crc(fb), "testbench decoded a different frame"
        assert seen == (0 if ack else 1), "chip reported ACK slot %d, expected %d" % (seen, 0 if ack else 1)
        assert dec.ack == ack, "ACK slot on the bus %s, expected %s (did the chip ACK itself?)" % (dec.ack, ack)
        assert bits == can_with_crc(fb) and crc_reg == 0, "own frame not received"
        report.append("id %03x, %d data bytes, node ACK %s: chip reports %d" % (ident, len(data), ack, seen))
        await Timer(20 * CAN_BIT * CLK_NS, unit="ns")
    for r in report:
        dut._log.info("P4b " + r)


@cocotb.test()
async def test_can_node_arbitration_and_retry(dut):
    """P4c, P4d: both nodes start on one SOF, the testbench node wins; the chip backs off,
    receives and ACKs the winner, then retransmits after 11 recessive bits."""
    h, pins, node, bus = await can_start(dut)
    await h.enable(0b11)
    report = []
    for chip_id, node_id in ((0x123, 0x120), (0x400, 0x100), (0x7F0, 0x7EF)):
        cfb = can_frame_bits(chip_id, [0xC3])
        nfb = can_frame_bits(node_id, [0x3C, 0x99])
        node.join, node.start_idle = True, False      # the node only starts on the chip's SOF
        node.pending = (nfb, 0)
        await h.put(1, len(nfb) + 15 - 1)             # receive the winner
        n = len(node.log)
        await h.put(0, can_tx_word(cfb))
        await bus.wait_frames(n + 1)
        win = node.log[-1]
        assert win["tx"] is not None or win["lost_at"] is None, "testbench node lost: %s" % win
        assert win["bit_error"] is None, "chip disturbed the winning frame at bit %s" % win["bit_error"]
        # the bit where the chip sent recessive and the node dominant
        cst, nst = can_stuff_ref(can_with_crc(cfb)), can_stuff_ref(can_with_crc(nfb))
        k_lose = next(k for k in range(len(nst)) if cst[k] == 1 and nst[k] == 0)
        assert cst[:k_lose] == nst[:k_lose]
        k_ack = ack_slot_index(win)
        t0 = win["t0"]
        seg = bus.chip[t0 + k_lose * CAN_BIT: t0 + k_ack * CAN_BIT]
        assert 0 not in seg, "chip drove dominant %d clocks after the start of the bit it lost" % seg.index(0)
        # the chip received the winner and acknowledged it
        nw = can_rx_words(nfb)
        await h.wait_rx(1, nw, timeout_us=2000)
        bits, delim, crc_reg = can_rx_unpack(list(await h.get(1, nw)), nfb)
        assert bits == can_with_crc(nfb) and crc_reg == 0, "chip did not receive the winning frame"
        assert win["dec"].ack, "chip did not ACK the winning frame"
        # P4d: the retransmission
        node.join = False
        await bus.wait_frames(n + 2)
        re = node.log[-1]
        dec = re["dec"]
        assert dec.error is None and dec.bits[:dec.need] == can_with_crc(cfb), "retransmission corrupted"
        await h.wait_rx(0, 1, timeout_us=2000)
        assert await h.get(0) == 0, "chip did not see the ACK of its retransmission"
        gap = re["t0"] - (t0 + (k_ack + 1) * CAN_BIT)
        assert gap >= 11 * CAN_BIT, "retransmitted after only %.2f recessive bits" % (gap / CAN_BIT)
        report.append("chip %03x vs node %03x: lost at bit %d, recessive from then on; winner received, "
                      "CRC 0, ACKed; retry %.2f bits after the ACK slot, received and ACKed"
                      % (chip_id, node_id, k_lose, gap / CAN_BIT))
        await Timer(20 * CAN_BIT * CLK_NS, unit="ns")
    for r in report:
        dut._log.info("P4c/P4d " + r)


@cocotb.test()
async def test_can_rx_clock_tolerance(dut):
    """M2: CAN receive tolerance of the fixed phase receiver, 8 byte frames, -2%..+2% by 0.1%."""
    h, pins, node, bus = await can_start(dut)
    await h.enable(0b10)                                # receiver only
    steps = [s / 10 for s in range(-20, 21)]
    if os.environ.get("PG_CAN_STEPS"):
        steps = [float(s) for s in os.environ["PG_CAN_STEPS"].split(",")]
    per = int(os.environ.get("PG_CAN_FRAMES", "5"))
    rng = __import__("random").Random(7)
    good = {}
    for pct in steps:
        node.period = CAN_BIT / (1 + pct / 100)
        ok = 0
        for _ in range(per):
            data = [rng.getrandbits(8) for _ in range(8)]
            fb = can_frame_bits(rng.getrandbits(11), data)
            nw = can_rx_words(fb)
            await h.put(1, len(fb) + 15 - 1)
            n = len(node.log)
            node.pending = (fb, 0)
            node.start_idle = True
            # 8 byte frames are 5 words and the RX FIFO holds 4: read while receiving
            got, quiet = [], 0
            while len(node.log) < n + 1 or quiet < 3:
                w = await drain(h, 1)
                got += w
                quiet = 0 if (w or len(node.log) < n + 1) else quiet + 1
                await Timer(5 * CAN_BIT * CLK_NS, unit="ns")
            if len(got) == nw:
                bits, delim, crc_reg = can_rx_unpack(got, fb)
                ok += bits == can_with_crc(fb) and crc_reg == 0
            if len(got) != nw:
                # resynchronize: stop, back to the start, empty the FIFOs
                await h.wr(pgl.CTRL, 0b00)
                await h.exec(1, pgl.i_jmp(0))
                await drain(h, 1)
                await h.wr(pgl.CTRL, 0b10 | (0b10 << 4))
        good[pct] = ok
        dut._log.info("M2 %+.1f%%: %d of %d frames received" % (pct, ok, per))
    clean = [p for p in steps if good[p] == per]
    dut._log.info("M2 error-free from %+.1f%% to %+.1f%%" % (min(clean), max(clean)) if clean else "M2: none")
