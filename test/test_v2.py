# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Tests of the Polyglot v2 extensions (docs/extensions.md): the wire
automaton, traps, program writes and seeded chaos. Like test.py, every test
drives the chip through its host SPI port and pins only, so they also run
on the gate level netlist.
"""

import os
import random
import sys

import cocotb
import pytest
from cocotb.triggers import FallingEdge, Timer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pg_tb import CLK_NS, bit, load_programs, start, uart_capture, uart_send  # noqa: E402
import polyglot as pgl                                                              # noqa: E402
import pgfst                                                                         # noqa: E402

F_SYS = 1e9 / CLK_NS
V2 = load_programs("v2.pg")
V1 = load_programs("protocols.pg")
TX_G, RX_G = pgl.out(0), pgl.inp(3)        # G8 on uo_out[0], G16 on ui_in[3]


CAPS = 0x0C


async def num_sm(h):
    return (await h.rd(CAPS)) & 0xFF


async def start2(dut):
    """start(), skipping the test on a one state machine build."""
    h, pins = await start(dut)
    if await num_sm(h) < 2:
        pytest.skip("needs two state machines")
    return h, pins


def loopback(dut, pins, out_bit=0, ui_bit=3):
    """Testbench wire from uo_out[out_bit] to ui_in[ui_bit]; also records the line."""
    trace = []

    async def run():
        while True:
            await FallingEdge(dut.clk)
            v = bit(dut.uo_out.value, out_bit)
            pins.set_ui(ui_bit, v)
            trace.append(v)
    cocotb.start_soon(run())
    return trace


def runs_to_bits(trace, cycles_per_bit, start):
    """Line bits from a per cycle trace, by run lengths (tolerates +-3 cycle bits)."""
    out, i = [], start
    while i < len(trace):
        j = i
        while j < len(trace) and trace[j] == trace[i]:
            j += 1
        n = max(1, round((j - i) / cycles_per_bit))
        out += [trace[i]] * n
        i = j
    return out


def _runs(trace, start):
    out, i = [], start
    while i < len(trace):
        j = i
        while j < len(trace) and trace[j] == trace[i]:
            j += 1
        out.append((trace[i], j - i))
        i = j
    return out


def pack_msb(bits):
    words = []
    for k in range(0, len(bits), 32):
        chunk = bits[k:k + 32]
        w = 0
        for b in chunk:
            w = (w << 1) | b
        words.append(w << (32 - len(chunk)))
    return words


# ----------------------------------------------------------------------- CAN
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


def can_stuff_ref(bits):
    """Independent reference: after 5 equal bits insert the complement."""
    out, last, run = [], None, 0
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out


async def setup_can(h, tx_sm=0, rx_sm=1):
    tx, rx = V2["can_tx"], V2["can_rx"]
    tbl = pgfst.builtin_tables()
    await h.load(tx, 0)
    await h.load(rx, 32)
    await h.configure(tx_sm, tx, 0, clk_div=1 << 16,
                      shift=pgl.shiftctrl(autopull=True, out_right=False, pull_thresh=32),
                      out_base=TX_G, out_count=1, set_base=TX_G, set_count=1,
                      jmp_pin=pgl.flag_pin(tx_sm))
    await h.configure(rx_sm, rx, 32, clk_div=1 << 16,
                      shift=pgl.shiftctrl(autopush=True, in_right=False, push_thresh=32),
                      in_base=RX_G, jmp_pin=pgl.flag_pin(rx_sm))
    await h.exec(tx_sm, pgl.i_set("pins", 1))                 # bus idle (recessive)
    await h.wa_load(tx_sm, tbl["can_tx"], pgl.WA_TX)
    await h.wa_load(rx_sm, tbl["can_rx"], pgl.WA_RX)
    for sm, src_in in ((tx_sm, False), (rx_sm, True)):
        await h.setup_crc(sm, "can15", src_in=src_in)
    await h.traps(rx_sm, arm=False, alarm_vec=rx.public["stuff_error"], alarm=True)


async def send_can(h, ident, data, tx_sm=0, rx_sm=1):
    """Queue one frame on both SMs. Returns (frame bits, number of RX words)."""
    fb = can_frame_bits(ident, data)
    m = len(fb) + 15
    await h.put(rx_sm, m - 1)
    await h.put(tx_sm, len(fb) - 1, *pack_msb(fb))
    return fb, m // 32 + 2


def unpack_rx(words, m):
    bits = []
    for w in words[:m // 32]:
        bits += [(w >> (31 - i)) & 1 for i in range(32)]
    rest = m % 32
    bits += [(words[m // 32] >> (rest - 1 - i)) & 1 for i in range(rest)]
    return bits, words[m // 32 + 1]


@cocotb.test()
async def test_can_stuffing_and_crc_on_chip(dut):
    """CAN frames: SM0 stuffs and appends CRC-15, SM1 destuffs and checks it, no host help."""
    h, pins = await start2(dut)
    trace = loopback(dut, pins)
    await setup_can(h)
    frames = [(0x123, [0xA5, 0x0F]),
              (0x7FF, [0xFF, 0xFF, 0x00, 0x00]),          # long runs: lots of stuffing
              (0x000, [0x00] * 6)]                          # dominant runs
    await h.enable(0b11)
    for ident, data in frames:
        start_cyc = len(trace)
        fb, nwords = await send_can(h, ident, data)
        await h.wait_rx(1, nwords, timeout_us=4000)
        words = await h.get(1, nwords)
        m = len(fb) + 15
        bits, crc_reg = unpack_rx(words, m)
        crc = can_crc15(fb)
        crc_bits = [(crc >> (14 - i)) & 1 for i in range(15)]
        assert bits == fb + crc_bits, "receiver data mismatch for id %03x" % ident
        assert crc_reg == 0, "receiver CRC register %04x" % crc_reg
        # the line carries exactly the reference stuffed stream, then recessive bits
        sof = trace.index(0, start_cyc)
        line = runs_to_bits(trace, 16, sof)
        ref = can_stuff_ref(fb + crc_bits)
        if line[:len(ref)] != ref:
            k = next(i for i in range(len(ref)) if i >= len(line) or line[i] != ref[i])
            raise AssertionError("line differs from the reference stuffing at bit %d of %d:\n"
                                 "line %s\nref  %s\nruns %s" % (k, len(ref), line[:len(ref) + 4], ref,
                                 _runs(trace, sof)[:40]))
        assert all(line[len(ref):len(ref) + 10]), "frame tail not recessive"
        dut._log.info("id %03x: %d frame bits, %d on the wire (%d stuff bits)",
                      ident, len(fb) + 15, len(ref), len(ref) - len(fb) - 15)
        await Timer(8, unit="us")
    assert (await h.rd(pgl.ext_reg(1, pgl.TRAP_STAT)) >> 5) & 3 == 0, "unexpected trap"


@cocotb.test()
async def test_can_fault_injection_replays(dut):
    """Seeded bit flips on the CAN line: every corrupted frame is caught, and a seed replays exactly."""
    h, pins = await start2(dut)
    loopback(dut, pins)
    await setup_can(h)
    await h.enable(0b11)
    ident, data = 0x2A5, [0x12, 0x34, 0x56]

    async def run(seed):
        await h.chaos(0, seed, flip_p=3, flip_tx=True)     # about 1 line bit in 85 flipped
        fb, nwords = await send_can(h, ident, data)
        await h.wait_rx(1, 2, timeout_us=4000)
        await Timer(60, unit="us")
        words = await h.get(1, await h.rx_level(1))
        await Timer(10, unit="us")
        return fb, words

    outcomes = []
    for seed in range(1, 9):
        fb, words = await run(seed)
        fb2, again = await run(seed)
        assert words == again, "seed %d did not replay: %s vs %s" % (seed, words, again)
        m = len(fb) + 15
        if words[-1] == 0xFFFFFFFF:
            outcomes.append("stuff error")
        elif len(words) == m // 32 + 2 and words[-1] == 0 and unpack_rx(words, m)[0][:len(fb)] == fb:
            outcomes.append("clean")
        else:
            assert words[-1] != 0, "seed %d: corrupted frame passed the CRC check" % seed
            outcomes.append("crc error")
    dut._log.info("outcomes by seed: %s", outcomes)
    assert "clean" in outcomes or len(set(outcomes)) > 1
    assert any(o != "clean" for o in outcomes), "no seed corrupted a frame"


# ------------------------------------------------------------------ line codes
@cocotb.test()
async def test_line_code_loopback(dut):
    """USB style NRZI with stuffing, Manchester and differential Manchester: chip TX to chip RX."""
    from pgasm import assemble_one
    h, pins = await start2(dut)
    trace = loopback(dut, pins)
    tbl = pgfst.builtin_tables()
    tx = assemble_one(".program lc_tx\n    out pins, 1 [7]")
    rx = assemble_one(".program lc_rx\n    nop [5]\n.wrap_target\n    in pins, 1 [7]")
    rng = random.Random(7)
    for code in ("usb", "manchester", "diff_manchester"):
        data = [rng.getrandbits(32) for _ in range(6)] + [0xFFFFFFFF, 0]
        await h.wr(pgl.CTRL, 0)
        n = await h.rx_level(1)
        if n:
            await h.get(1, n)
        await h.load(tx, 0)
        await h.load(rx, 8)
        await h.configure(0, tx, 0, shift=pgl.shiftctrl(autopull=True, fjoin_tx=True),
                          out_base=TX_G, out_count=1, set_base=TX_G, set_count=1)
        await h.configure(1, rx, 8, shift=pgl.shiftctrl(autopush=True, fjoin_rx=True),
                          in_base=RX_G)
        await h.exec(0, pgl.i_set("pins", 1))
        await h.wa_load(0, tbl[code + "_tx"], pgl.WA_TX)
        await h.wa_load(1, tbl[code + "_rx"], pgl.WA_RX)
        await h.put(0, *data)
        mark = len(trace)
        await h.wr(pgl.CTRL, 0x033)          # enable and restart both on the same edge
        await h.wait_rx(1, len(data), timeout_us=3000)
        got = await h.get(1, len(data))
        assert got == data, "%s: %s" % (code, [hex(w) for w in got])
        # the wire carries exactly what the table gives when run in software
        bits = [(w >> i) & 1 for w in data for i in range(32)]
        ref = tbl[code + "_tx"].encode(bits, flush=False)
        hits = [t0 for t0 in range(mark, mark + 2000)
                if [trace[t0 + 4 + 8 * k] for k in range(len(ref))] == ref]
        assert hits, "%s: line differs from the software encoder" % code
        dut._log.info("%s: %d data bits, %d line bits, round trip through the chip",
                      code, len(bits), len(ref))


# ------------------------------------------------------------------------ I2C
class I2cBus:
    """Two chip open drain ports wired together: (sda, scl) on uio pins a and b."""

    def __init__(self, dut, pins, ports, hold_scl_low=False):
        self.dut, self.pins, self.ports = dut, pins, ports
        self.hold_scl_low = hold_scl_low
        cocotb.start_soon(self._run())

    def _low(self, n):
        return bit(self.dut.uio_oe.value, n) and not bit(self.dut.uio_out.value, n)

    async def _run(self):
        while True:
            await FallingEdge(self.dut.clk)
            sda = 0 if any(self._low(p[0]) for p in self.ports) else 1
            scl = 0 if (self.hold_scl_low or any(self._low(p[1]) for p in self.ports)) else 1
            for s, c in self.ports:
                self.pins.set_uio(s, sda)
                self.pins.set_uio(c, scl)


def i2c_cmd(p, name, arg=0):
    return (p.public[name] << 27) | ((arg & 0xFF) << 19)


async def put_flow(h, sm, words, depth=4):
    for w in words:
        while await h.tx_level(sm) >= depth:
            await Timer(2, unit="us")
        await h.put(sm, w)


@cocotb.test()
async def test_i2c_target_with_watch_and_traps(dut):
    """The chip's I2C controller (SM0) talks to the chip's I2C target (SM1) over a shared bus."""
    h, pins = await start2(dut)
    m, t = V1["i2c_master"], V2["i2c_target"]
    tbl = pgfst.builtin_tables()
    I2cBus(dut, pins, [(0, 1), (2, 3)])
    await h.load(m, 0)
    await h.load(t, 32)
    await h.configure(0, m, 0, clk_div=pgl.clkdiv(F_SYS, 8 * 1_000_000),
                      shift=pgl.shiftctrl(in_right=False, out_right=False),
                      entry=m.public["dispatch"], out_base=0, out_count=1, set_base=0, set_count=1,
                      in_base=0, jmp_pin=0, sideset_base=1)
    await h.configure(1, t, 32, shift=pgl.shiftctrl(in_right=False),
                      entry=t.public["init"], in_base=2, set_base=2, set_count=1, jmp_pin=2)
    await h.wa_load(1, tbl["i2c_watch"], pgl.WA_WATCH, pin_a=2, pin_b=3)
    await h.traps(1, arm=False, alarm_vec=t.public["bus_event"], alarm=True,
                  timeout_vec=t.public["timeout"], timeout=20000)
    await h.put(1, 0x42 << 1)
    await h.enable(0b11)
    wr = lambda b: i2c_cmd(m, "do_write", b)

    # 1. a write to us: every byte ACKed and delivered
    await put_flow(h, 0, [i2c_cmd(m, "do_start"), wr(0x42 << 1), wr(0x11), wr(0x22), wr(0x33),
                          i2c_cmd(m, "do_stop")])
    await h.wait_rx(1, 3)
    assert [w & 0xFF for w in await h.get(1, 3)] == [0x11, 0x22, 0x33]
    assert await h.rd(pgl.IRQ) == 0, "controller saw a NACK"

    # 2. another address: no ACK, nothing delivered, controller flags the NACK
    await put_flow(h, 0, [i2c_cmd(m, "do_start"), wr(0x43 << 1), i2c_cmd(m, "do_stop")])
    await Timer(60, unit="us")
    assert await h.rx_level(1) == 0
    assert await h.rd(pgl.IRQ) == 1
    await h.wr(pgl.IRQ, 0xFF)

    # 3. repeated START in the middle of a transfer: the target restarts cleanly
    await put_flow(h, 0, [i2c_cmd(m, "do_start"), wr(0x42 << 1), wr(0x5A),
                          i2c_cmd(m, "do_start"), wr(0x42 << 1), wr(0x6B), i2c_cmd(m, "do_stop")])
    await h.wait_rx(1, 2)
    assert [w & 0xFF for w in await h.get(1, 2)] == [0x5A, 0x6B]

    # 4. the controller dies in the middle of a byte: the target times out and lets go
    await put_flow(h, 0, [i2c_cmd(m, "do_start"), wr(0x42 << 1), wr(0xF0)])
    await Timer(12, unit="us")                       # partway through the data byte
    await h.wr(pgl.CTRL, 0b10)                       # controller stopped, target running
    for _ in range(300):
        if await h.rx_level(1) and (await h.rd(pgl.ext_reg(1, pgl.TRAP_STAT)) >> 5) & 3 == 2:
            break
        await Timer(10, unit="us")
    words = await h.get(1, await h.rx_level(1))
    assert words and words[-1] == 0xFFFFFFFF, "no timeout marker: %s" % words
    assert all(w & 0xFF == 0xF0 for w in words[:-1])
    assert bit(dut.uio_oe.value, 2) == 0, "target still holds SDA"
    cause = (await h.rd(pgl.ext_reg(1, pgl.TRAP_STAT)) >> 5) & 3
    assert cause == 2, "last trap cause %d" % cause

    # 5. controller back: STOP, then a normal write works again
    await h.exec(0, pgl.i_jmp(m.public["dispatch"]))
    await h.wr(pgl.CTRL, 0x013)                      # both on, SM0 restarted
    await put_flow(h, 0, [i2c_cmd(m, "do_stop"), i2c_cmd(m, "do_start"), wr(0x42 << 1), wr(0x77),
                          i2c_cmd(m, "do_stop")])
    await h.wait_rx(1, 1)
    assert await h.get(1) & 0xFF == 0x77


# --------------------------------------------------------------- self loading
@cocotb.test()
async def test_program_arrives_over_uart(dut):
    """SM0 receives a program over UART and writes it into memory; SM1 then runs it."""
    h, pins = await start2(dut)
    loader, payload = V2["uart_loader"], V2["uart_tx_plain"]
    baud = 1_000_000
    bit_ns = int(1e9 / baud)
    await h.load(loader, 0)
    await h.wr(pgl.INSTR_ADDR, 63)
    await h.wr(pgl.INSTR_DATA, 0x20C0)               # SM1 stub at window end: wait 1 irq 0
    await h.configure(0, loader, 0, clk_div=pgl.clkdiv(F_SYS, 8 * baud),
                      shift=pgl.shiftctrl(in_right=True, pull_thresh=8), in_base=RX_G)
    await h.wr(pgl.sm_reg(1, pgl.PROG_BASE), 32)
    await h.wr(pgl.sm_reg(1, pgl.SHIFTCTRL), pgl.shiftctrl())
    await h.wr(pgl.sm_reg(1, pgl.CLKDIV), pgl.clkdiv(F_SYS, 8 * baud))
    await h.wr(pgl.sm_reg(1, pgl.PINCTRL), pgl.pinctrl(out_base=pgl.out(1), out_count=1,
                                                        set_base=pgl.out(1), set_count=1))
    await h.exec(1, pgl.i_set("pins", 1))
    await h.exec(1, pgl.i_jmp(31))
    await h.put(0, 32, len(payload.words) - 1)       # where, and how many words
    await h.put(1, *b"OK!\n")
    pins.set_ui(3, 1)
    await h.wr(pgl.CTRL, 0b11)                       # no restart: SM1 keeps its jmp 31
    assert await h.rx_level(1) == 0
    stream = []
    for w in payload.words:
        stream += [w & 0xFF, w >> 8]
    cap = cocotb.start_soon(uart_capture(dut, pgl.out(1), 4, bit_ns, timeout_ns=2_000_000))
    await uart_send(pins, 3, stream, bit_ns)
    got = await cap
    assert bytes(got) == b"OK!\n", got


# ------------------------------------------------------------------ registers
@cocotb.test()
async def test_v2_registers(dut):
    """CAPS reports the extensions; extension registers read back; rng seeds."""
    h, pins = await start(dut)
    caps = await h.rd(CAPS)
    assert (caps >> 8) & 0x0F == 0x0F          # [15:12] are the v3 options
    nsm = caps & 0xFF
    for sm in range(nsm):
        await h.wr(pgl.ext_reg(sm, pgl.WA_CTRL), pgl.wa_ctrl(pgl.WA_WATCH, 5, 9, alarm_irq=3))
        assert await h.rd(pgl.ext_reg(sm, pgl.WA_CTRL)) == pgl.wa_ctrl(pgl.WA_WATCH, 5, 9, alarm_irq=3)
        tc = pgl.trap_ctrl(alarm_vec=7, timeout_vec=9, alarm=True, timeout=1234)
        await h.wr(pgl.ext_reg(sm, pgl.TRAP_CTRL), tc)
        assert await h.rd(pgl.ext_reg(sm, pgl.TRAP_CTRL)) == tc
        await h.wr(pgl.ext_reg(sm, pgl.WA_STATE), 0x1B)
        assert await h.rd(pgl.ext_reg(sm, pgl.WA_STATE)) == 0x1B
        await h.wr(pgl.ext_reg(sm, pgl.CHAOS), pgl.chaos(9, 3, True, True))
        assert await h.rd(pgl.ext_reg(sm, pgl.CHAOS)) == pgl.chaos(9, 3, True, True)
        await h.wr(pgl.ext_reg(sm, pgl.RNG), 0)
        assert await h.rd(pgl.ext_reg(sm, pgl.RNG)) == 1, "seed 0 must be stored as 1"
        await h.wr(pgl.ext_reg(sm, pgl.RNG), 0xDEADBEEF)
        assert await h.rd(pgl.ext_reg(sm, pgl.RNG)) == 0xDEADBEEF
        # the FLAG shows up on its virtual pin
        flag = 1 << pgl.flag_pin(sm)
        assert await h.rd(pgl.PAD_IN) & flag
        await h.wr(pgl.ext_reg(sm, pgl.WA_STATE), 0)
        assert not await h.rd(pgl.PAD_IN) & flag
    # absent SMs read as zero
    if nsm < 4:
        assert await h.rd(pgl.ext_reg(3, pgl.WA_CTRL)) == 0
