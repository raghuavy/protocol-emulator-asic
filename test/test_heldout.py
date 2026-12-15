# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Held-out protocol study (docs/heldout.md). Six protocols drawn at random
after the RTL freeze, each implemented only with programs, automaton tables
and host code, and checked here against independent Python models.
"""

import os
import sys

import cocotb
import pytest
from cocotb.triggers import FallingEdge, Timer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pg_tb import CLK_NS, bit, gpio_level, load_programs, start  # noqa: E402
import polyglot as pgl                                          # noqa: E402
import pgfst                                                     # noqa: E402

F_SYS = 1e9 / CLK_NS
HO = load_programs("heldout.pg")
LINK_B = pgl.link(1)                 # G25, an internal line used as automaton pin B
I_MOV_PINS_ONES = 0xA00B             # mov pins, ~null


async def start2(dut):
    h, pins = await start(dut)
    if (await h.rd(0x0C)) & 0xFF < 2:
        pytest.skip("needs two state machines")
    return h, pins


async def crc_setup(h, sm, width, poly, lsb_first, src_in, value=0):
    await h.wr(pgl.sm_reg(sm, pgl.CRC_POLY), poly)
    await h.wr(pgl.sm_reg(sm, pgl.CRC_CTRL), pgl.crcctrl(width, lsb_first, src_in=src_in))
    await h.wr(pgl.sm_reg(sm, pgl.CRC_VAL), value)


class Wire:
    """uo_out[out_bit] copied to ui_in[ui_bit] every clock, unless overridden; records the line."""

    def __init__(self, dut, pins, out_bit=0, ui_bit=3, extra=None):
        self.dut, self.pins, self.out_bit, self.ui_bit = dut, pins, out_bit, ui_bit
        self.override = None
        self.trace, self.extra = [], []
        self.extra_bit = extra
        cocotb.start_soon(self._run())

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            v = bit(self.dut.uo_out.value, self.out_bit)
            self.pins.set_ui(self.ui_bit, v if self.override is None else self.override)
            self.trace.append(v)
            if self.extra_bit is not None:
                self.extra.append(bit(self.dut.uo_out.value, self.extra_bit))


def _runs(t):
    out, i = [], 0
    while i < len(t):
        j = i
        while j < len(t) and t[j] == t[i]:
            j += 1
        out.append((t[i], j - i))
        i = j
    return out


async def drain(h, sm):
    n = await h.rx_level(sm)
    if not n:
        return []
    got = await h.get(sm, n)
    return [got] if n == 1 else list(got)


async def collect(h, sm, n, timeout_us=4000):
    got = []
    for _ in range(timeout_us // 10):
        got += await drain(h, sm)
        if len(got) >= n:
            return got
        await Timer(10, unit="us")
    raise AssertionError("got %d of %d words: %s" % (len(got), n, [hex(w) for w in got]))


# ------------------------------------------------------------- 1. SPI target
async def spi_xfer(dut, pins, data, nbits=None, half_ns=500):
    """Mode 0 controller on ui_in[3..5] (MOSI, SCK, CS_N); MISO on uo_out[0]."""
    bits = [(b >> (7 - i)) & 1 for b in data for i in range(8)]
    if nbits is not None:
        bits = bits[:nbits]
    pins.set_ui(5, 0)
    await Timer(half_ns, unit="ns")
    miso = []
    for b in bits:
        pins.set_ui(3, b)
        await Timer(half_ns, unit="ns")
        pins.set_ui(4, 1)
        miso.append(gpio_level(dut, 8))
        await Timer(half_ns, unit="ns")
        pins.set_ui(4, 0)
    await Timer(half_ns, unit="ns")
    pins.set_ui(5, 1)
    await Timer(2 * half_ns, unit="ns")
    return [sum(miso[k + i] << (7 - i) for i in range(8)) for k in range(0, len(miso) - 7, 8)], miso


@cocotb.test()
async def test_spi_target(dut):
    """SPI target, mode 0: CS rising caught by WATCH mode and a trap, so transfers can stop on any bit."""
    h, pins = await start2(dut)
    p = HO["spi_target"]
    pins.set_ui(5, 1)
    edge = pgfst.edge_watch(rise_ev=pgfst.ALARM, fall_ev=pgfst.NONE).compile()
    await h.load(p, 0)
    await h.configure(0, p, 0, entry=p.public["present"],
                      shift=pgl.shiftctrl(autopush=True, autopull=True, in_right=False, out_right=False,
                                          push_thresh=8, pull_thresh=8),
                      in_base=pgl.inp(3), out_base=pgl.out(0), out_count=1)
    await h.wa_load(0, edge, pgl.WA_WATCH, pin_a=pgl.inp(5), state=edge.state(1))
    await h.traps(0, arm=False, alarm_vec=p.public["cs_high"], alarm=True)
    rep = [0xA1, 0xA2, 0xA3, 0xA4, 0xC5, 0xC6, 0xC7]
    await h.put(0, *[r << 24 for r in rep[:4]])
    await h.enable(1)
    await Timer(2, unit="us")

    got, _ = await spi_xfer(dut, pins, [0x9F, 0x01, 0x02])
    assert got == rep[:3], [hex(b) for b in got]
    assert [w & 0xFF for w in await drain(h, 0)] == [0x9F, 0x01, 0x02]

    await h.put(0, *[r << 24 for r in rep[4:]])
    _, miso = await spi_xfer(dut, pins, [0xFF], nbits=3)          # cut after 3 bits
    assert miso == [(0xA4 >> (7 - i)) & 1 for i in range(3)]
    assert await h.rx_level(0) == 0, "partial byte was pushed"

    got, _ = await spi_xfer(dut, pins, [0x12, 0x34])
    assert got == [0xC5, 0xC6], [hex(b) for b in got]
    assert [w & 0xFF for w in await drain(h, 0)] == [0x12, 0x34]
    st = await h.rd(pgl.ext_reg(0, pgl.TRAP_STAT))
    assert (st >> 5) & 3 == 1, "last trap was not the CS alarm"


# ------------------------------------------------------------------ 2. PS/2
def ps2_word(byte, parity_ok=True):
    p = 1 ^ (bin(byte).count("1") & 1)
    if not parity_ok:
        p ^= 1
    return byte | (p << 8) | (int(parity_ok) << 9), p


async def ps2_send(pins, byte, parity_ok=True, stop_at=None, half_ns=5000):
    """Device side: DATA on ui_in[6] (G19), CLK on ui_in[7] (G20). Data changes while CLK is high."""
    _, p = ps2_word(byte, parity_ok)
    bits = [0] + [(byte >> i) & 1 for i in range(8)] + [p, 1]
    for i, b in enumerate(bits):
        if stop_at is not None and i == stop_at:
            pins.set_ui(6, 1)
            return
        pins.set_ui(6, b)
        await Timer(half_ns // 2, unit="ns")
        pins.set_ui(7, 0)
        await Timer(half_ns, unit="ns")
        pins.set_ui(7, 1)
        await Timer(half_ns // 2, unit="ns")
    await Timer(4 * half_ns, unit="ns")


@cocotb.test()
async def test_ps2_receiver(dut):
    """PS/2 keyboard to host: parity checked by the CRC unit, a dead device recovered by a timeout trap."""
    h, pins = await start2(dut)
    p = HO["ps2_rx"]
    pins.set_ui(6, 1)
    pins.set_ui(7, 1)
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 1_000_000), shift=pgl.shiftctrl(in_right=True),
                      in_base=pgl.inp(6))
    await crc_setup(h, 0, 1, 1, False, True)
    await h.traps(0, arm=False, timeout_vec=p.public["lost"], timeout=100)       # 100 us
    await h.enable(1)
    await ps2_send(pins, 0x1C)
    await ps2_send(pins, 0xF0)
    await ps2_send(pins, 0x5A, parity_ok=False)
    await ps2_send(pins, 0x33, stop_at=5)                                        # device gives up
    await Timer(300, unit="us")
    await ps2_send(pins, 0x29)
    got = await collect(h, 0, 5)
    want = [ps2_word(0x1C)[0], ps2_word(0xF0)[0], ps2_word(0x5A, False)[0], 0xFFFFFFFF, ps2_word(0x29)[0]]
    assert got == want, [hex(w) for w in got]


# ---------------------------------------------------------------- 3. RS-485
def even9(d):
    return bin(d & 0x1FF).count("1") & 1


@cocotb.test()
async def test_rs485_9e1_with_driver_enable(dut):
    """RS-485 9E1: parity from the CRC unit, DE timing on side-set, receiver flags parity errors."""
    h, pins = await start2(dut)
    tx, rx = HO["rs485_tx"], HO["rs485_rx"]
    wire = Wire(dut, pins, out_bit=0, ui_bit=3, extra=1)                         # TX G8 -> G16; DE is G9
    div = pgl.clkdiv(F_SYS, 8 * 1_000_000)                                      # 1 Mbit/s, 50 clocks per bit
    await h.load(tx, 0)
    await h.load(rx, 20)
    await h.configure(0, tx, 0, clk_div=div, shift=pgl.shiftctrl(out_right=True), status_n=1,
                      out_base=pgl.out(0), out_count=1, set_base=pgl.out(0), set_count=1,
                      sideset_base=pgl.out(1))
    await h.configure(1, rx, 20, clk_div=div, shift=pgl.shiftctrl(in_right=True), in_base=pgl.inp(3))
    await crc_setup(h, 0, 1, 1, False, False)
    await crc_setup(h, 1, 1, 1, False, True)
    await h.exec(0, pgl.i_set("pins", 1))
    chars = [0x1A5, 0x0FF, 0x100]
    await h.put(0, *chars)
    mark = len(wire.trace)
    await h.enable(0b11)
    await Timer(50, unit="us")
    got = await drain(h, 1)
    await h.put(0, 0x055)
    await Timer(20, unit="us")
    got += await drain(h, 1)

    # waveform: decode the TX line independently and check DE around it
    t, de = wire.trace[mark:], wire.extra[mark:]
    frames, i = [], 0
    while True:
        try:
            s = next(k for k in range(i, len(t) - 1) if t[k] == 1 and t[k + 1] == 0) + 1
        except StopIteration:
            break
        if s + 12 * 50 >= len(t):
            break
        bits = [t[s + 25 + 50 * k] for k in range(12)]
        assert bits[0] == 0 and bits[11] == 1, "framing at %d: %s, runs %s" % (s, bits, _runs(t[s - 60:s + 700]))
        d = sum(bits[1 + k] << k for k in range(9))
        assert bits[10] == even9(d), "parity bit on the wire"
        assert all(de[s - 45:s + 12 * 50 - 5]), "DE low during a character"
        frames.append((s, d))
        i = s + 11 * 50 + 25
    assert [d for _, d in frames] == chars + [0x055], frames
    want = [c | (even9(c) << 9) for c in chars + [0x055]]
    assert got == want, [hex(w) for w in got]
    rise = [k for k in range(1, len(de)) if de[k] and not de[k - 1]]
    fall = [k for k in range(1, len(de)) if de[k - 1] and not de[k]]
    assert len(rise) == 2 and len(fall) == 2, "DE should toggle once per burst"
    for r, (s, _) in zip(rise, [frames[0], frames[3]]):
        assert 48 <= s - r <= 52, "DE lead %d clocks" % (s - r)
    for f, (s, _) in zip(fall, [frames[2], frames[3]]):
        assert 48 <= f - (s + 12 * 50) <= 52, "DE hold %d clocks after the stop bit" % (f - (s + 12 * 50))

    # a character with the wrong parity, driven by the testbench
    wire.override = 1
    await Timer(5, unit="us")
    d = 0x0F0
    bits = [0] + [(d >> k) & 1 for k in range(9)] + [even9(d) ^ 1, 1]
    for b in bits:
        wire.override = b
        await Timer(1000, unit="ns")
    wire.override = None
    w = (await collect(h, 1, 1))[0]
    assert w == d | ((even9(d) ^ 1) << 9) | (1 << 10), hex(w)


# ------------------------------------------------------------------ 4. HDLC
def crc16_x25(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def hdlc_line_decode(bits):
    """Independent decoder: NRZI (0 = toggle), then frames between 0x7E flags, destuffed."""
    data, level = [], 1
    for b in bits:
        data.append(int(b == level))
        level = b
    s = "".join(map(str, data))
    frames, pos = [], s.find("01111110")
    while pos >= 0:
        nxt = s.find("01111110", pos + 8)
        if nxt < 0:
            break
        body, out, ones = s[pos + 8:nxt], [], 0
        for c in body:
            if ones == 5:
                assert c == "0", "missing stuff bit"
                ones = 0
                continue
            out.append(int(c))
            ones = ones + 1 if c == "1" else 0
        if out:
            frames.append(bytes(sum(out[k + i] << i for i in range(8)) for k in range(0, len(out) - 7, 8)))
        pos = nxt
    return frames


@cocotb.test()
async def test_hdlc_framing(dut):
    """HDLC (NRZI, as in AX.25): flags raw through pin B, stuffing, FCS from the CRC unit, flags trap the receiver."""
    h, pins = await start2(dut)
    tx, rx = HO["hdlc_tx"], HO["hdlc_rx"]
    wire = Wire(dut, pins)
    t_tx = (pgfst.stuff(5, raw_on_b=True, data_ev=pgfst.SET, stuff_ev=pgfst.CLR, stuff_first=True)
            | pgfst.nrzi()).compile()
    t_rx = (pgfst.nrzi_decode() | pgfst.hdlc_deframe()).compile()
    await h.load(tx, 0)
    await h.load(rx, 32)
    await h.configure(0, tx, 0, clk_div=8 << 16, entry=tx.public["init"], status_n=1,
                      shift=pgl.shiftctrl(autopull=True, out_right=True),
                      out_base=pgl.out(0), out_count=1, set_base=LINK_B, set_count=1,
                      jmp_pin=pgl.flag_pin(0))
    await h.configure(1, rx, 32, clk_div=8 << 16, entry=rx.public["start"],
                      shift=pgl.shiftctrl(autopush=True, in_right=True, push_thresh=8, fjoin_rx=True),
                      in_base=pgl.inp(3))
    await h.exec(0, I_MOV_PINS_ONES)                       # line idles high
    await h.wa_load(0, t_tx, pgl.WA_TX, pin_b=LINK_B)
    await h.wa_load(1, t_rx, pgl.WA_RX)
    await h.traps(1, arm=False, alarm_vec=rx.public["flag"], alarm=True)
    await crc_setup(h, 0, 16, 0x8408, True, False)
    frames = [bytes([0x7E, 0xFF, 0x01]), bytes([0x3E, 0x3E, 0xF8, 0x55]), bytes([0x00, 0xFF, 0x7D])]
    await h.put(0, 0x7E)
    mark = len(wire.trace)
    await h.enable(0b11)
    got, running = [], [True]

    async def reader():
        while running[0]:
            got.extend(await drain(h, 1))
            await Timer(10, unit="us")
    cocotb.start_soon(reader())

    def queue(f):
        words = [sum(f[k + i] << (8 * i) for i in range(min(4, len(f) - k))) for k in range(0, len(f), 4)]
        return [(8 * len(f) - 1) | 0xFFFF0000] + words

    await h.put(0, *queue(frames[0]), *queue(frames[1]))      # back to back, sharing one flag
    await Timer(500, unit="us")                                # then idle flags
    await h.put(0, *queue(frames[2]))
    await Timer(300, unit="us")
    running[0] = False
    await Timer(20, unit="us")
    got.extend(await drain(h, 1))
    # split the receive stream at the flag markers
    rx_frames, cur = [], []
    for w in got:
        if w == 0xFFFFFFFF:
            if cur:
                rx_frames.append(bytes(cur))
            cur = []
        else:
            cur.append(w >> 24)
    for f, r in zip(frames, rx_frames):
        fcs = crc16_x25(f)
        assert r == f + bytes([fcs & 0xFF, fcs >> 8]), (r.hex(), f.hex())
    assert len(rx_frames) == len(frames), [r.hex() for r in rx_frames]
    # the line, decoded independently from the waveform
    t = wire.trace[mark:]
    first = next(k for k in range(len(t)) if t[k] == 0)
    line = [t[first + 64 + 128 * k] for k in range((len(t) - first - 64) // 128)]
    dec = hdlc_line_decode(line)
    assert dec == [f + bytes([crc16_x25(f) & 0xFF, crc16_x25(f) >> 8]) for f in frames], \
        [d.hex() for d in dec]
    runs, n = [], 1
    for k in range(1, len(line)):
        if line[k] == line[k - 1]:
            n += 1
        else:
            runs.append(n)
            n = 1
    dut._log.info("HDLC: %d line bits, longest run %d", len(line), max(runs))


# --------------------------------------------------------------- 5. S/PDIF
PRE = {"Z": 0x17, "X": 0x47, "Y": 0x27}       # 11101000, 11100010, 11100100 in time order


@cocotb.test()
async def test_spdif_subframes(dut):
    """S/PDIF subframes: biphase mark in the automaton, preambles raw through pin B, parity from the CRC unit."""
    h, pins = await start2(dut)
    p = HO["spdif_tx"]
    wire = Wire(dut, pins)
    t_tx = pgfst.biphase_mark(raw_on_b=True).compile()
    await h.load(p, 0)
    await h.configure(0, p, 0, shift=pgl.shiftctrl(out_right=True, fjoin_tx=True),
                      out_base=pgl.out(0), out_count=1, sideset_base=LINK_B)
    await h.wa_load(0, t_tx, pgl.WA_TX, pin_b=LINK_B)
    await crc_setup(h, 0, 1, 1, False, False)
    subs = [("Z", 0x123456, 0, 0, 1), ("Y", 0xFEDCBA, 0, 1, 0), ("X", 0x000001, 1, 0, 0), ("Y", 0x7FFFFF, 0, 0, 0)]
    words = []
    for pre, s, v, u, c in subs:
        words += [PRE[pre], s | (v << 24) | (u << 25) | (c << 26)]
    await h.put(0, *words)
    mark = len(wire.trace)
    await h.enable(1)
    await Timer(4 * 64 * 4 * CLK_NS + 2000, unit="ns")
    t = wire.trace[mark:]
    first = next(k for k in range(len(t)) if t[k] == 1)
    half = [t[first + 2 + 4 * k] for k in range(64 * len(subs))]
    for n, (pre, s, v, u, c) in enumerate(subs):
        hc = half[64 * n:64 * (n + 1)]
        assert hc[:8] == [(PRE[pre] >> k) & 1 for k in range(8)], "preamble %s" % pre
        prev, bits = hc[7], []
        for k in range(28):
            a, b = hc[8 + 2 * k], hc[9 + 2 * k]
            assert a != prev, "no transition at the start of bit %d" % k
            bits.append(int(a != b))
            prev = b
        word = sum(bits[k] << k for k in range(27))
        assert word == s | (v << 24) | (u << 25) | (c << 26), hex(word)
        assert sum(bits) % 2 == 0, "parity"
    runs = max(len(r) for r in "".join(map(str, half)).replace("01", "0 1").replace("10", "1 0").split())
    assert runs <= 3
    dut._log.info("S/PDIF: %d subframes, preambles %s", len(subs), "".join(x[0] for x in subs))


# ------------------------------------------------------------------- 6. SWD
class SwdTarget:
    """SW-DP model: SWCLK on uo_out[0], SWDIO on uio0 with a pull-up. Answers DPIDR reads."""

    def __init__(self, dut, pins, idcode):
        self.dut, self.pins, self.idcode = dut, pins, idcode
        self.drive, self.log = None, []
        cocotb.start_soon(self._run())

    async def _run(self):
        prev_clk, ones, seen_zero, state, req, queue = 0, 0, False, "reset", [], []
        while True:
            await FallingEdge(self.dut.clk)
            host = bit(self.dut.uio_oe.value, 0)
            line = bit(self.dut.uio_out.value, 0) if host else (1 if self.drive is None else self.drive)
            clk = bit(self.dut.uo_out.value, 0)
            if clk and not prev_clk:
                if state == "send":
                    if queue:
                        self.drive = queue.pop(0)
                    else:
                        self.drive, state = None, "idle"
                elif state == "trn":
                    state = "send"                   # turnaround cycle: nobody drives
                else:
                    ones = ones + 1 if line else 0
                    if ones >= 50 and state != "idle":
                        self.log.append("line reset")
                        state, seen_zero = "idle", False
                    elif state == "idle":
                        if not line:
                            seen_zero = True
                        elif seen_zero:
                            state, req = "req", [1]
                    elif state == "req":
                        req.append(line)
                        if len(req) == 8:
                            st, apndp, rnw, a2, a3, par, stop, park = req
                            ok = par == (apndp ^ rnw ^ a2 ^ a3) and stop == 0 and park == 1
                            self.log.append(("request", apndp, rnw, a2, a3, ok))
                            if ok and rnw and not apndp and not a2 and not a3:
                                d = [(self.idcode >> k) & 1 for k in range(32)]
                                queue = [1, 0, 0] + d + [sum(d) & 1]
                                state = "trn"
                            else:
                                state, seen_zero = "idle", False
            prev_clk = clk
            self.pins.set_uio(0, line if host else (1 if self.drive is None else self.drive))


@cocotb.test()
async def test_swd_read_dpidr(dut):
    """SWD: line reset, DPIDR read request, turnaround, ACK, data with parity checked by the CRC unit."""
    h, pins = await start2(dut)
    p = HO["swd"]
    idcode = 0x2BA01477
    tgt = SwdTarget(dut, pins, idcode)
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 4_000_000),
                      shift=pgl.shiftctrl(in_right=True, out_right=True),
                      out_base=pgl.uio(0), out_count=1, set_base=pgl.uio(0), set_count=1,
                      in_base=pgl.uio(0), sideset_base=pgl.out(0))
    await crc_setup(h, 0, 1, 1, False, True)
    await h.enable(1)

    def cmd(n, write=False, clear=False):
        return (n - 1) | (int(clear) << 5) | (int(write) << 6)

    async def put(*words):
        for w in words:
            while await h.tx_level(0) >= 4:
                await Timer(2, unit="us")
            await h.put(0, w)

    reads = []
    await put(cmd(32, True), 0xFFFFFFFF, cmd(24, True), 0xFFFFFF)        # line reset: 56 ones
    await put(cmd(8, True), 0, cmd(8, True), 0xA5)                       # idle, then the DPIDR read request
    for n, clear in ((1, False), (3, False), (32, True), (1, False)):     # turnaround, ACK, data, parity
        await put(cmd(n, clear=clear))
        reads.append(n)
    words = await collect(h, 0, len(reads))
    crc = await h.rd(pgl.sm_reg(0, pgl.CRC_VAL))          # parity of data and parity bit, before the next read
    await put(cmd(1), cmd(8, True), 0)                     # turnaround back to the host, then idle
    vals = [w >> (32 - n) for w, n in zip(words, reads)]
    _trn, ack, data, par = vals
    assert ack == 0b001, "ACK %s" % bin(ack)
    assert data == idcode, hex(data)
    assert par == bin(idcode).count("1") & 1
    assert crc & 1 == 0, "parity check failed"
    assert tgt.log[:2] == ["line reset", ("request", 0, 1, 0, 0, True)], tgt.log
