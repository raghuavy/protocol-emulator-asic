# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Directed tests of the v3 options (docs/v3.md). Each test reads CAPS (and
BUF_ADDR for the frame buffer) and checks that an option the build does not
have is absent: its registers read 0 and its instructions do nothing.
"""

import random

import cocotb
import cocotb.utils
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from pg_tb import bit, start
import polyglot as pgl
import pgasm

V3 = pgasm.assemble("""
.program cdr_rx            ; one bit per clock recovery strobe
.wrap_target
    wait 1 cdr
    in pins, 1
.wrap

.program out_bits          ; one bit per tick, autopull
.wrap_target
    out pins, 1
.wrap

.program crc_two           ; an 11 bit field through bank 0, 16 bits through bank 1
    pull block
    set crc, 4             ; bank 0, all ones
    set x, 10
b0:
    out null, 1
    jmp x-- b0
    mov isr, crc
    push
    pull block
    set crc, 5             ; bank 1, all ones
    set x, 15
b1:
    out null, 1
    jmp x-- b1
    mov isr, crc
    push
    set crc, 2             ; bank 0, cleared
    mov isr, crc
    push

.program echo              ; TX FIFO words back to the RX FIFO
.wrap_target
    pull block
    mov isr, osr
    push
.wrap
""")


async def features(h):
    caps = await h.rd(0x0C)                    # CAPS
    f = (caps >> 12) & 0xF
    if (await h.rd(pgl.BUF_ADDR)) >> 24:
        f |= pgl.F_FBUF
    return f


def lsb_crc(bits, width, poly, init):
    crc = init
    for b in bits:
        fb = (crc ^ b) & 1
        crc >>= 1
        if fb:
            crc ^= poly
    return crc & ((1 << width) - 1)


# ----------------------------------------------------------------------- CDR
async def nrz_send(dut, pins, ui_bit, bits, bit_ns, done):
    for b in bits:
        pins.set_ui(ui_bit, b)
        await Timer(round(bit_ns * 1000), unit="ps")
    done.append(True)


@cocotb.test()
async def test_cdr_tracks_rate(dut):
    """CDR: a receiver that samples on the strobe recovers NRZ data from -5% to +5%."""
    h, pins = await start(dut, 40)
    if not (await features(h)) & pgl.F_CDR:
        await h.wr(pgl.sm_reg(0, pgl.CDR), pgl.cdr_ctrl(16, 16))
        assert await h.rd(pgl.sm_reg(0, pgl.CDR)) == 0, "CDR register present in a build without CDR"
        dut._log.info("no CDR in this build")
        return
    p = V3["cdr_rx"]
    await h.load(p, 0)
    rng = random.Random(3)
    nominal = 16.6667                         # USB low speed at 25 MHz: 16.67 clocks a bit
    sc = pgl.shiftctrl(autopush=True, push_thresh=32, in_right=False) | (1 << 31)   # RX 8 deep
    report = []
    for pct in (-5.0, -2.0, 0.0, 2.0, 5.0):
        # data with an edge at least every 7 bits, as stuffing codes give
        bits, run = [0], 1
        while len(bits) < 230:
            b = rng.getrandbits(1)
            if run >= 6 and b == bits[-1]:
                b ^= 1
            run = run + 1 if b == bits[-1] else 1
            bits.append(b)
        pins.set_ui(3, 1)
        await h.wr(pgl.CTRL, 0)
        await h.configure(0, p, 0, shift=sc, in_base=16)
        await h.wr(pgl.sm_reg(0, pgl.CDR), pgl.cdr_ctrl(nominal, 16))
        bit_ns = nominal * 40 / (1 + pct / 100)
        done = []
        await h.enable(0b1)
        cocotb.start_soon(nrz_send(dut, pins, 3, bits, bit_ns, done))
        while not done:
            await Timer(10_000, unit="ns")
        pins.set_ui(3, 1)
        n = await h.rx_level(0)
        words = list(await h.get(0, n)) if n > 1 else [await h.get(0)]
        got = []
        for w in words:
            got += [(w >> (31 - k)) & 1 for k in range(32)]
        off = next((o for o in range(8) if got[o:o + 200] == bits[:200]), None)
        assert off is not None, "%+.1f%%: data not recovered (%d words)" % (pct, n)
        report.append("%+.1f%%: %d bits recovered with no error" % (pct, len(got) - off))
    for r in report:
        dut._log.info("CDR " + r)


# ---------------------------------------------------------------------- CPIN
@cocotb.test()
async def test_cpin_pairs(dut):
    """CPIN: a pin with its COMP bit set carries pin AND NOT the pin below it."""
    h, pins = await start(dut)
    have = (await features(h)) & pgl.F_CPIN
    await h.wr(pgl.COMP, pgl.comp_pairs([9, 1]))
    if not have:
        assert await h.rd(pgl.COMP) == 0
    p = pgasm.assemble(".program s\n.wrap_target\n nop\n.wrap\n")["s"]
    await h.load(p, 0)
    for base, outs in ((8, lambda: (bit(dut.uo_out.value, 0), bit(dut.uo_out.value, 1))),
                       (0, lambda: (bit(dut.uio_out.value, 0), bit(dut.uio_out.value, 1)))):
        await h.configure(0, p, 0, set_base=base, set_count=2)
        if base == 0:
            await h.exec(0, 0xE083)               # set pindirs, 3
        for v in range(4):
            await h.exec(0, pgl.i_set("pins", v))
            await ClockCycles(dut.clk, 4)
            a, b = outs()
            lo, hi = v & 1, v >> 1
            want = (lo, (hi & (1 - lo)) if have else hi)
            assert (a, b) == want, "G%d/G%d set %d: pads %d%d, want %d%d" % (base, base + 1, v, a, b, *want)
            pad = await h.rd(pgl.PAD_OUT)
            assert ((pad >> base) & 3) == (a | (b << 1)), "PAD_OUT does not show the pads"
    dut._log.info("CPIN %s" % ("pairs work" if have else "absent: pins unchanged"))


# --------------------------------------------------------------------- CRCSW
@cocotb.test()
async def test_crcsw_two_banks(dut):
    """CRCSW: a program runs CRC5 and CRC16 (USB) in one pass, switching with set crc."""
    h, pins = await start(dut)
    have = (await features(h)) & pgl.F_CRCSW
    p = V3["crc_two"]
    await h.load(p, 0)
    await h.configure(0, p, 0, shift=pgl.shiftctrl(out_right=True))
    await h.wr(pgl.sm_reg(0, pgl.CRC_POLY), 0x14)
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL), pgl.crcctrl(5, True))
    await h.wr(pgl.sm_reg(0, pgl.CRC_POLY1), 0xA001)
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL1), pgl.crcctrl(16, True))
    if not have:
        assert await h.rd(pgl.sm_reg(0, pgl.CRC_CTRL1)) == 0
        dut._log.info("no CRCSW in this build")
        return
    tok, data = 0x015, 0x8006                   # 11 bit token field, 16 data bits
    await h.put(0, tok, data)
    await h.enable(0b1)
    await h.wait_rx(0, 3)
    c5, c16, cleared = await h.get(0, 3)
    want5 = lsb_crc([(tok >> k) & 1 for k in range(11)], 5, 0x14, 0x1F)
    want16 = lsb_crc([(data >> k) & 1 for k in range(16)], 16, 0xA001, 0xFFFF)
    assert c5 == want5, "CRC5 %02x, want %02x" % (c5, want5)
    assert c16 == want16, "CRC16 %04x, want %04x" % (c16, want16)
    assert cleared == 0
    assert (await h.rd(pgl.sm_reg(0, pgl.CRC_CTRL1))) >> 31 == 0, "bank is not 0 after set crc, 2"
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL1), pgl.crcctrl(16, True) | (1 << 31))
    assert (await h.rd(pgl.sm_reg(0, pgl.CRC_CTRL1))) >> 31 == 1, "host bank write"
    dut._log.info("CRCSW CRC5 %02x and CRC16 %04x in one pass" % (c5, c16))


# ---------------------------------------------------------------------- IDLE
@cocotb.test()
async def test_idle_level(dut):
    """IDLE: when OUT runs out of data the pin goes to the idle level on that tick."""
    h, pins = await start(dut)
    have = (await features(h)) & pgl.F_IDLE
    p = V3["out_bits"]
    await h.load(p, 0)
    div = 8
    for idle in (None, 1, 0):
        sc = pgl.shiftctrl(autopull=True, pull_thresh=8, out_right=True)
        if idle is not None:
            sc |= pgl.idle_bits(idle)
        await h.wr(pgl.CTRL, 0)
        await h.configure(0, p, 0, clk_div=div << 16, shift=sc, out_base=8, out_count=1,
                          set_base=8, set_count=1)
        await h.exec(0, pgl.i_set("pins", 0))     # start low; the first bit is a 1
        word = 0b10110101                         # sent LSB first, the last bit is a 1
        trace = []
        await h.put(0, word)
        await h.enable(0b1)
        for _ in range(div * 12):
            await FallingEdge(dut.clk)
            trace.append(bit(dut.uo_out.value, 0))
        # find the end of the 8 bits: the pin is the last bit (1) for exactly div clocks
        # without idle, or holds it; with idle the level after the last bit is the idle level
        start_i = next(i for i, v in enumerate(trace) if v == 1)
        after = trace[start_i + 8 * div + 2: start_i + 8 * div + div]
        if idle is None or not have:
            assert all(v == 1 for v in after), "without idle the pin holds the last bit"
        else:
            assert all(v == idle for v in after), "idle %d: pin %s after the last bit" % (idle, after)
    sc = await h.rd(pgl.sm_reg(0, pgl.SHIFTCTRL))
    assert (sc & 3) == (2 if have else 0)
    dut._log.info("IDLE %s" % ("drives the idle level on the first starved tick" if have else "absent"))


# ---------------------------------------------------------------------- FBUF
@cocotb.test()
async def test_fbuf_stream_rewind(dut):
    """FBUF: the buffer streams words into a TX FIFO, `set buf, 1` replays them, the host reads it back."""
    h, pins = await start(dut)
    have = (await features(h)) & pgl.F_FBUF
    if not have:
        assert await h.rd(pgl.BUF_ADDR) == 0 and await h.rd(pgl.buf_tx(0)) == 0
        dut._log.info("no frame buffer in this build")
        return
    assert (await h.rd(pgl.BUF_ADDR)) >> 24 == 32
    words = [0xA0000000 + 17 * k for k in range(32)]
    await h.wr(pgl.BUF_ADDR, 0)
    await h.wr(pgl.BUF_DATA, *words)
    await h.wr(pgl.BUF_ADDR, 5)
    back = list(await h.rd(pgl.BUF_DATA, 4))
    assert back == words[5:9], "host read back %s" % [hex(w) for w in back]
    assert (await h.rd(pgl.BUF_ADDR)) & 31 == 9
    p = V3["echo"]
    await h.load(p, 0)
    await h.configure(0, p, 0)
    await h.enable(0b1)
    # stream 6 words from 28 (wraps at 32), host writes in between are dropped
    await h.wr(pgl.buf_tx(0), pgl.buf_tx_ctrl(28, 6))
    await h.put(0, 0xDEAD)
    got = []
    for _ in range(6):
        await h.wait_rx(0, 1)
        got.append(await h.get(0))
    want = [words[(28 + k) % 32] for k in range(6)]
    assert got == want, "stream %s" % [hex(w) for w in got]
    st = await h.rd(pgl.buf_tx(0))
    assert (st >> 16) & 1 == 0 and (st & 31) == 28 and ((st >> 8) & 63) == 6
    await ClockCycles(dut.clk, 50)
    assert await h.rx_level(0) == 0 or (await h.get(0)) == 0xDEAD
    # rewind from the SM
    await h.exec(0, pgl.i_set("buf", 1))
    got = []
    for _ in range(6):
        await h.wait_rx(0, 1)
        got.append(await h.get(0))
    assert got == want, "rewind %s" % [hex(w) for w in got]
    # stop from the SM in the middle of a long stream
    await h.wr(pgl.CTRL, 0)
    await h.wr(pgl.buf_tx(0), pgl.buf_tx_ctrl(0, 32))
    await ClockCycles(dut.clk, 20)
    await h.exec(0, pgl.i_set("buf", 2))
    assert (await h.rd(pgl.buf_tx(0)) >> 16) & 1 == 0, "set buf, 2 did not stop the stream"
    dut._log.info("FBUF stream, wrap, rewind and stop work")
