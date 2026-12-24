# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Polyglot cocotb tests. Every test goes through the host SPI port only, the
same way the RP2040/RP2350 on the Tiny Tapeout demo board talks to the chip.
"""

import os
import sys
import zlib

import cocotb
from cocotb.triggers import ClockCycles, Timer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pg_tb import (CLK_NS, I2cTarget, SpiTarget, bit, gpio_level,  # noqa: E402
                   load_programs, start, uart_capture, uart_send)
import polyglot as pgl                                              # noqa: E402

F_SYS = 1e9 / CLK_NS
PROGS = load_programs("protocols.pg")


async def num_sm(h):
    """Number of state machines in this build, from the CAPS register."""
    return (await h.rd(0x0C)) & 0xFF


async def put_flow(h, sm, words, depth=4):
    """Push words, waiting for FIFO space so nothing is dropped."""
    for w in words:
        while await h.tx_level(sm) >= depth:
            await Timer(2, unit="us")
        await h.put(sm, w)


# ----------------------------------------------------------------------------
@cocotb.test()
async def test_host_registers(dut):
    """Host SPI reads the ID, round trips registers, and writes program memory."""
    h, _ = await start(dut)
    assert await h.rd(pgl.ID) == pgl.CHIP_ID
    n = await num_sm(h)
    assert 1 <= n <= 4
    assert (await h.rd(0x0C)) >> 24 == 64      # CAPS: program memory depth
    last = n - 1
    await h.wr(pgl.sm_reg(last, pgl.CLKDIV), 0x1234_5600)
    assert await h.rd(pgl.sm_reg(last, pgl.CLKDIV)) == 0x1234_5600
    await h.wr(pgl.sm_reg(0, pgl.PINCTRL), 0xDEAD_BEEF)
    assert await h.rd(pgl.sm_reg(0, pgl.PINCTRL)) == 0xDEAD_BEEF
    # SM slots that are not built read as zero and ignore writes and enables
    for absent in range(n, 4):
        await h.wr(pgl.sm_reg(absent, pgl.CLKDIV), 0x5555_5500)
        assert await h.rd(pgl.sm_reg(absent, pgl.CLKDIV)) == 0
    await h.wr(pgl.CTRL, 0xF)
    assert await h.rd(pgl.CTRL) == (1 << n) - 1
    await h.wr(pgl.CTRL, 0)
    await h.wr(pgl.INSTR_ADDR, 60)
    await h.wr(pgl.INSTR_DATA, 0xE001, 0xE002, 0xE003)
    assert await h.rd(pgl.INSTR_ADDR) == 63
    # burst read of one register returns the same value repeatedly
    assert await h.rd(pgl.ID, 3) == [pgl.CHIP_ID] * 3


@cocotb.test()
async def test_forced_exec_pins(dut):
    """Instructions written to INSTR run immediately, even with the SM disabled."""
    h, _ = await start(dut)
    await h.wr(pgl.sm_reg(0, pgl.PINCTRL), pgl.pinctrl(set_base=0, set_count=5))
    await h.exec(0, pgl.i_set("pindirs", 0b10101))
    await h.exec(0, pgl.i_set("pins", 0b00111))
    await ClockCycles(dut.clk, 4)
    assert int(dut.uio_oe.value) & 0x1F == 0b10101
    assert int(dut.uio_out.value) & 0x1F == 0b00111
    # SET on the uo_out pins (G8..G12) through another SM
    await h.wr(pgl.sm_reg(1, pgl.PINCTRL), pgl.pinctrl(set_base=8, set_count=5))
    await h.exec(1, pgl.i_set("pins", 0b11001))
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) & 0x1F == 0b11001
    assert await h.rd(pgl.PAD_OUT) & 0x1F1F == 0x1907


@cocotb.test()
async def test_uart_tx_fractional(dut):
    """UART TX at 1 Mbaud from a 50 MHz clock (divider 6.25, fractional)."""
    h, _ = await start(dut)
    p = PROGS["uart_tx"]
    tx = pgl.out(3)                          # G11 = uo_out[3]
    baud = 1_000_000
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 8 * baud),
                      out_base=tx, out_count=1, sideset_base=tx)
    await h.exec(0, pgl.i_set("pins", 1))    # idle high before start
    await h.enable(0b0001)
    data = [0x55, 0xA3, 0x00, 0xFF]
    cap = cocotb.start_soon(uart_capture(dut, tx, len(data), 1000))
    await h.put(0, *data)
    got = await cap
    assert got == data, got


@cocotb.test()
async def test_uart_rx(dut):
    """UART RX on an input pin, bytes read back through the RX FIFO."""
    h, pins = await start(dut)
    pins.set_ui(3, 1)                        # idle high on G16
    p = PROGS["uart_rx"]
    baud = 625_000
    await h.load(p, 10)
    await h.configure(1, p, 10, clk_div=pgl.clkdiv(F_SYS, 8 * baud),
                      in_base=pgl.inp(3), jmp_pin=pgl.inp(3))
    await h.enable(0b0010)
    data = [0x12, 0xC4, 0x7E]
    await uart_send(pins, 3, data, 1600)
    await h.wait_rx(1, 3)
    words = await h.get(1, 3)
    assert [w >> 24 for w in words] == data, [hex(w) for w in words]


@cocotb.test()
async def test_spi_controller(dut):
    """SPI mode 0, 4 bytes full duplex against a target model."""
    h, pins = await start(dut)
    p = PROGS["spi_mode0"]
    sck, mosi, cs = pgl.out(0), pgl.out(1), pgl.out(2)
    miso = pgl.uio(0)
    tgt = SpiTarget(dut, pins, sck, mosi, 0, cs_g=cs, reply=[0x81, 0x42, 0x24, 0x18])
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 4 * 2_000_000),
                      shift=pgl.shiftctrl(autopush=True, autopull=True, in_right=False,
                                          out_right=False, push_thresh=8, pull_thresh=8),
                      out_base=mosi, out_count=1, in_base=miso, sideset_base=sck,
                      set_base=cs, set_count=1)
    await h.exec(0, pgl.i_set("pins", 1))    # CS high
    await h.enable(0b0001)
    await h.exec(0, pgl.i_set("pins", 0))    # CS low
    data = [0xDE, 0xAD, 0xBE, 0xEF]
    await h.put(0, *[b << 24 for b in data])
    await h.wait_rx(0, 4)
    await h.exec(0, pgl.i_set("pins", 1))    # CS high
    got = [w & 0xFF for w in await h.get(0, 4)]
    assert tgt.received == data, tgt.received
    assert got == [0x81, 0x42, 0x24, 0x18], got
    assert tgt.cs_frames == 1


def i2c_cmd(p, name, arg=0):
    """Command word: handler address in [31:27], byte (or NACK flag in bit 7) in [26:19]."""
    return (p.public[name] << 27) | ((arg & 0xFF) << 19)


@cocotb.test()
async def test_i2c_controller(dut):
    """I2C write then read back (with repeated START) against an EEPROM style target."""
    h, pins = await start(dut)
    p = PROGS["i2c_master"]
    sda, scl = pgl.uio(0), pgl.uio(1)
    tgt = I2cTarget(dut, pins, 0, 1, addr=0x50)
    sm = await num_sm(h) - 1                  # the highest numbered SM
    await h.load(p, 20)
    await h.configure(sm, p, 20, clk_div=pgl.clkdiv(F_SYS, 8 * 1_000_000),
                      shift=pgl.shiftctrl(in_right=False, out_right=False),
                      entry=p.public["dispatch"],
                      out_base=sda, out_count=1, set_base=sda, set_count=1,
                      in_base=sda, jmp_pin=sda, sideset_base=scl)
    await h.enable(1 << sm)
    wr = lambda b: i2c_cmd(p, "do_write", b)
    await put_flow(h, sm, [i2c_cmd(p, "do_start"), wr(0x50 << 1), wr(0x10), wr(0xA5),
                           wr(0x3C), i2c_cmd(p, "do_stop")])
    await put_flow(h, sm, [i2c_cmd(p, "do_start"), wr(0x50 << 1), wr(0x10),
                           i2c_cmd(p, "do_start"), wr((0x50 << 1) | 1),
                           i2c_cmd(p, "do_read", 0), i2c_cmd(p, "do_read", 0x80),
                           i2c_cmd(p, "do_stop")])
    await h.wait_rx(sm, 2)
    got = [w & 0xFF for w in await h.get(sm, 2)]
    assert tgt.mem[0x10:0x12] == [0xA5, 0x3C], tgt.mem[0x10:0x12]
    assert got == [0xA5, 0x3C], got
    assert ("rd", 0x3C, False) in tgt.log      # last byte NACKed by the controller
    assert await h.rd(pgl.IRQ) == 0            # every byte was ACKed
    assert tgt.log[-1] == ("stop",)

    # Address that nobody answers: NACK raises IRQ flag (0 + SM number)
    await put_flow(h, sm, [i2c_cmd(p, "do_start"), wr(0x33 << 1), i2c_cmd(p, "do_stop")])
    await Timer(60, unit="us")
    assert await h.rd(pgl.IRQ) == 1 << sm
    await h.wr(pgl.IRQ, 0xFF)
    assert await h.rd(pgl.IRQ) == 0


def crc8_smbus(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc16_usb(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


@cocotb.test()
async def test_crc_unit(dut):
    """CRC-32 (LSB first) and CRC-8/SMBus (MSB first) computed by the CRC unit."""
    h, _ = await start(dut)
    p = PROGS["crc_words"]
    sm = await num_sm(h) - 1
    words = [0x04030201, 0xDEADBEEF, 0x00000000, 0x89ABCDEF]
    await h.load(p, 40)

    # CRC-32: shift right, so each word goes out LSB first = little endian bytes
    await h.configure(sm, p, 40, shift=pgl.shiftctrl(out_right=True))
    await h.setup_crc(sm, "crc32")
    await h.enable(1 << sm)
    await h.put(sm, *words)
    await h.wait_rx(sm, 4)
    got = await h.get(sm, 4)
    for i, g in enumerate(got):
        ref = zlib.crc32(b"".join(w.to_bytes(4, "little") for w in words[:i + 1]))
        assert g ^ 0xFFFFFFFF == ref, (i, hex(g), hex(ref))
    assert await h.crc(sm, "crc32") == zlib.crc32(b"".join(w.to_bytes(4, "little") for w in words))

    # CRC-8/SMBus: shift left, MSB first = big endian bytes
    await h.enable(0)
    await h.configure(sm, p, 40, shift=pgl.shiftctrl(out_right=False))
    await h.setup_crc(sm, "crc8_smbus")
    await h.enable(1 << sm)
    await h.put(sm, *words)
    await h.wait_rx(sm, 4)
    got = await h.get(sm, 4)
    ref = crc8_smbus(b"".join(w.to_bytes(4, "big") for w in words))
    assert got[-1] == ref, (hex(got[-1]), hex(ref))


@cocotb.test()
async def test_crc_on_uart_tx(dut):
    """The CRC unit snoops the UART TX bit stream: USB CRC16 of the sent bytes."""
    h, _ = await start(dut)
    p = PROGS["uart_tx"]
    tx = pgl.out(3)
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 8 * 2_000_000),
                      out_base=tx, out_count=1, sideset_base=tx)
    await h.setup_crc(0, "usb16")
    await h.exec(0, pgl.i_set("pins", 1))
    await h.enable(0b0001)
    data = [0x01, 0x02, 0x03, 0x04]
    cap = cocotb.start_soon(uart_capture(dut, tx, len(data), 500))
    await h.put(0, *data)
    assert await cap == data
    assert await h.crc(0, "usb16") == crc16_usb(bytes(data))


@cocotb.test()
async def test_bridge_uart_to_spi(dut):
    """FIFO chaining: bytes received on UART leave on SPI with no host traffic."""
    h, pins = await start(dut)
    pins.set_ui(3, 1)
    rx, spi = PROGS["uart_rx"], PROGS["spi_mode0"]
    sck, mosi = pgl.out(0), pgl.out(1)
    tgt = SpiTarget(dut, pins, sck, mosi, 0)
    await h.load(rx, 0)
    await h.load(spi, 16)
    await h.configure(0, rx, 0, clk_div=pgl.clkdiv(F_SYS, 8 * 625_000),
                      in_base=pgl.inp(3), jmp_pin=pgl.inp(3))
    await h.configure(1, spi, 16, clk_div=pgl.clkdiv(F_SYS, 4 * 2_000_000),
                      shift=pgl.shiftctrl(autopull=True, in_right=False, out_right=False,
                                          pull_thresh=8),
                      out_base=mosi, out_count=1, in_base=pgl.uio(0), sideset_base=sck)
    await h.wr(pgl.CHAIN, pgl.chain({1: 0}))
    await h.enable(0b0011)
    data = [0x3A, 0x5C, 0x96, 0x01, 0xFE, 0x77]
    await uart_send(pins, 3, data, 1600)
    await Timer(20, unit="us")
    assert tgt.received == data, tgt.received


@cocotb.test()
async def test_link_loopback_relocated(dut):
    """UART TX to UART RX over internal link G24, programs loaded at other addresses."""
    h, _ = await start(dut)
    tx, rx = PROGS["uart_tx"], PROGS["uart_rx"]
    n = await num_sm(h)
    stx, srx = n - 2, n - 1
    await h.load(tx, 50)
    await h.load(rx, 30)
    l0 = pgl.link(0)
    div = pgl.clkdiv(F_SYS, 8 * 2_500_000)
    await h.configure(stx, tx, 50, clk_div=div, out_base=l0, out_count=1, sideset_base=l0,
                      set_base=l0, set_count=1)
    await h.configure(srx, rx, 30, clk_div=div, in_base=l0, jmp_pin=l0)
    await h.exec(stx, pgl.i_set("pins", 1))   # link line idles high before RX starts
    await h.enable((1 << stx) | (1 << srx))
    data = [0xC0, 0xFF, 0xEE, 0x42]
    await h.put(stx, *data)
    await h.wait_rx(srx, 4)
    got = [w >> 24 for w in await h.get(srx, 4)]
    assert got == data, got
    assert await h.rd(pgl.IRQ) == 0


@cocotb.test()
async def test_fifo_join(dut):
    """FJOIN_TX makes an 8 deep TX FIFO; status and levels follow."""
    h, _ = await start(dut)
    sm = 1
    await h.wr(pgl.sm_reg(sm, pgl.SHIFTCTRL), pgl.shiftctrl(fjoin_tx=True))
    await h.put(sm, *range(100, 109))         # 9 words, the 9th is dropped
    assert await h.tx_level(sm) == 8
    assert (await h.rd(pgl.FSTAT) >> (16 + sm)) & 1 == 1
    # pull them all out through forced PULL + MOV ISR, PUSH is unavailable, so use X
    vals = []
    for _ in range(8):
        await h.exec(sm, 0x80A0)              # pull block
        await h.exec(sm, 0xA027)              # mov x, osr
        vals.append(await h.rd(pgl.sm_reg(sm, pgl.X)))
    assert vals == list(range(100, 108)), vals
    assert (await h.rd(pgl.FSTAT) >> (24 + sm)) & 1 == 1


async def capture_edges(dut, g, duration_ns):
    """Sample output pin g every clock, return [(time_ns, level)] at each change."""
    edges = []
    prev = None
    t = 0
    while t < duration_ns:
        v = gpio_level(dut, g)
        if v != prev:
            edges.append((t, v))
            prev = v
        await Timer(CLK_NS, unit="ns")
        t += CLK_NS
    return edges


@cocotb.test()
async def test_ws2812(dut):
    """WS2812 LED data: pulse widths encode two 24 bit GRB pixels."""
    h, _ = await start(dut)
    p = PROGS["ws2812"]
    pin = pgl.out(4)                           # G12
    await h.load(p, 0)
    await h.configure(0, p, 0, clk_div=pgl.clkdiv(F_SYS, 10 * 800_000),
                      shift=pgl.shiftctrl(autopull=True, out_right=False, pull_thresh=24),
                      sideset_base=pin)
    pixels = [0xFF0080, 0x12AB34]
    await h.put(0, *[px << 8 for px in pixels])   # queue both before starting
    cap = cocotb.start_soon(capture_edges(dut, pin, 70_000))
    await h.enable(0b0001)
    edges = await cap
    highs = [edges[i + 1][0] - edges[i][0] for i in range(len(edges) - 1) if edges[i][1] == 1]
    bits = [1 if w > 560 else 0 for w in highs]
    assert len(bits) == 48, (len(bits), highs[:5])
    got = [int("".join(map(str, bits[i:i + 24])), 2) for i in (0, 24)]
    assert got == pixels, [hex(g) for g in got]
    assert all(200 <= w <= 300 or 825 <= w <= 925 for w in highs), sorted(set(highs))


@cocotb.test()
async def test_manchester(dut):
    """Manchester line code, IEEE 802.3 convention, decoded at 1/4 and 3/4 of each bit."""
    h, _ = await start(dut)
    p = PROGS["manchester_tx"]
    pin = pgl.out(5)                           # G13
    await h.load(p, 32)
    await h.configure(1, p, 32, clk_div=4 << 16, entry=p.public["start"],
                      shift=pgl.shiftctrl(autopull=True, out_right=True, pull_thresh=32),
                      sideset_base=pin)
    word = 0xC3A5F00E                          # bit 0 is 0, so the first bit starts with a rising edge
    T = 12 * 4 * CLK_NS                        # 960 ns per bit

    async def decode():
        while gpio_level(dut, pin) == 0:
            await Timer(CLK_NS, unit="ns")
        bits = 0
        await Timer(T // 4, unit="ns")
        for i in range(32):
            first = gpio_level(dut, pin)
            await Timer(T // 2, unit="ns")
            second = gpio_level(dut, pin)
            await Timer(T // 2, unit="ns")
            assert first != second, "missing mid bit transition at bit %d" % i
            bits |= second << i                # low then high means 1
        return bits

    await h.enable(0b0010)
    dec = cocotb.start_soon(decode())
    await h.put(1, word)
    assert await dec == word


@cocotb.test()
async def test_irq_handshake(dut):
    """IRQ WAIT on one SM is released by WAIT IRQ on another, then both mark a pin."""
    h, _ = await start(dut)
    from pgasm import assemble_one
    a = assemble_one(""".program a
        irq wait 1
        set pins, 1
    hang:
        jmp hang""")
    b = assemble_one(""".program b
        wait 1 irq 1
        set pins, 1
    hang:
        jmp hang""")
    await h.load(a, 0)
    await h.load(b, 8)
    await h.configure(0, a, 0, clk_div=3 << 16, set_base=pgl.out(0), set_count=1)
    await h.configure(1, b, 8, clk_div=5 << 16, set_base=pgl.out(1), set_count=1)
    await h.enable(0b0001)                     # only A runs: it raises flag 1 and stalls
    await Timer(2, unit="us")
    assert await h.rd(pgl.IRQ) == 0b10
    assert gpio_level(dut, pgl.out(0)) == 0
    assert (await h.rd(pgl.sm_reg(0, pgl.EXECCTRL))) >> 31 == 1     # A is stalled
    await h.wr(pgl.CTRL, 0b0011 | (0b0010 << 4))   # start B without restarting A
    await Timer(2, unit="us")
    assert await h.rd(pgl.IRQ) == 0
    assert gpio_level(dut, pgl.out(0)) == 1
    assert gpio_level(dut, pgl.out(1)) == 1


# ----------------------------------------------------------------------------
# Lockstep co-simulation against the Python reference model (RTL only)
# ----------------------------------------------------------------------------
import random                                                          # noqa: E402
from cocotb.triggers import FallingEdge                                # noqa: E402
from pg_model import Chip                                              # noqa: E402

GATES = os.environ.get("GATES") == "yes"


def _int(h):
    v = h.value
    try:
        return int(v)
    except ValueError:                      # unwritten FIFO storage is X
        return int(str(v).lower().replace("x", "0").replace("z", "0"), 2)


def _snapshot_rtl(top, nsm):
    """Copy RTL state (program memory, config, SM state, FIFOs) into a model Chip."""
    chip = Chip(nsm)
    imem = _int(top.imem)
    chip.imem = [(imem >> (16 * k)) & 0xFFFF for k in range(64)]
    chip.en = _int(top.sm_en)
    chip.irq = _int(top.irq_flags)
    chip.gout, chip.goe = _int(top.gpio_out), _int(top.gpio_oe)
    cc = _int(top.chain_cfg)
    chip.chain = {i: (cc >> (4 * i)) & 3 for i in range(nsm) if (cc >> (4 * i + 2)) & 1}
    for i in range(nsm):
        g = top.g_sm[i]
        u = g.u_sm
        st = chip.sm[i]
        for f in st.FIELDS:
            setattr(st, f, _int(getattr(u, f)))
        pinc = _int(g.pinctrl)
        st.cfg = dict(
            div_int=_int(g.div_int), div_frac=_int(g.div_frac),
            side_en=_int(g.side_en), side_pindir=_int(g.side_pindir), jmp_pin=_int(g.jmp_pin),
            wrap_top=_int(g.wrap_top), wrap_bottom=_int(g.wrap_bottom),
            status_sel=_int(g.status_sel), status_n=_int(g.status_n),
            pull_thresh=_int(g.pull_thresh), push_thresh=_int(g.push_thresh),
            out_right=_int(g.out_shiftdir), in_right=_int(g.in_shiftdir),
            autopull=_int(g.autopull), autopush=_int(g.autopush),
            sideset_count=pinc >> 29, set_count=(pinc >> 26) & 7, out_count=(pinc >> 20) & 63,
            in_base=(pinc >> 15) & 31, sideset_base=(pinc >> 10) & 31, set_base=(pinc >> 5) & 31,
            out_base=pinc & 31, crc_en=_int(g.crc_en), crc_src=_int(g.crc_src),
            crc_dir=_int(g.crc_dir), crc_width_m1=_int(g.crc_width_m1), crc_poly=_int(g.crc_poly),
            prog_base=_int(g.prog_base),
            wa_mode=_int(g.wa_mode), wa_pin_a=_int(g.wa_pin_a), wa_pin_b=_int(g.wa_pin_b),
            wa_irq=_int(g.wa_irq), wa_irq_en=_int(g.wa_irq_en),
            wa_table=[(_int(g.wa_table) >> (8 * k)) & 255 for k in range(64)],
            trap_avec=_int(g.trap_avec), trap_tvec=_int(g.trap_tvec), trap_aen=_int(g.trap_aen),
            trap_ten=_int(g.trap_ten), trap_to=_int(g.trap_to),
            flip_p=_int(g.flip_p), jit_mask=_int(g.jit_mask), flip_tx=_int(g.flip_tx),
            flip_rx=_int(g.flip_rx))
        for fifo, dst in ((g.u_f0, chip.txf[i]), (g.u_f1, chip.rxf[i])):
            mems = [_int(getattr(fifo, "mem%d" % k)) for k in range(4)]
            rp, cnt = _int(fifo.rptr), _int(fifo.count)
            dst.extend(mems[(rp + k) & 3] for k in range(cnt))
    return chip


def _compare(top, chip, cycle, imem=True):
    errs = []
    for name, rtl, mod in (("gpio_out", _int(top.gpio_out), chip.gout),
                           ("gpio_oe", _int(top.gpio_oe), chip.goe),
                           ("irq", _int(top.irq_flags), chip.irq)):
        if rtl != mod:
            errs.append("%s rtl=%08x model=%08x" % (name, rtl, mod))
    if imem:
        words = _int(top.imem)
        for k in range(64):
            if (words >> (16 * k)) & 0xFFFF != chip.imem[k]:
                errs.append("imem[%d] rtl=%04x model=%04x" % (k, (words >> (16 * k)) & 0xFFFF, chip.imem[k]))
                break
    for i in range(chip.num_sm):
        g = top.g_sm[i]
        u = g.u_sm
        st = chip.sm[i]
        for f in st.FIELDS:
            rv, mv = _int(getattr(u, f)), int(getattr(st, f))
            if rv != mv:
                errs.append("SM%d.%s rtl=%x model=%x" % (i, f, rv, mv))
        if _int(g.u_f0.count) != len(chip.txf[i]) or _int(g.u_f1.count) != len(chip.rxf[i]):
            errs.append("SM%d fifo levels rtl=%d/%d model=%d/%d" % (
                i, _int(g.u_f0.count), _int(g.u_f1.count), len(chip.txf[i]), len(chip.rxf[i])))
    if errs:
        raise AssertionError("cycle %d: %s" % (cycle, "; ".join(errs[:6])))


# SET destinations that v3 options give a meaning (set buf = 3, set crc = 7).
# The lockstep model has none of the v3 options, so random programs leave them
# out when the build has them (filled in from CAPS by test_random_lockstep).
_SET_DST_V3 = set()


def _rand_instr(rng, linear=False):
    """Random instruction, weighted so programs keep running instead of stalling.
    linear=True avoids every kind of jump, so each instruction in the window runs."""
    delay = rng.choice([0, 0, 0, 1, 2, rng.getrandbits(5)])
    op = rng.choices(range(8), weights=[0 if linear else 22, 7, 14, 16, 8, 18, 4, 14])[0]
    arg = rng.getrandbits(8)
    if op in (2, 3) and rng.random() < 0.35:            # 1 bit IN/OUT drive the automaton
        arg = (arg & 0xE0) | 1
    if op == 7 and rng.random() < 0.15:                 # set wa / set trap
        arg = (arg & 0x1F) | (rng.choice([5, 6]) << 5)
    if op == 7 and (arg >> 5) in _SET_DST_V3:           # v3 set crc / set buf: not in the model
        arg &= 0x1F
    if op == 5 and rng.random() < 0.06:                 # mov prog, src
        arg = 0x18 | (arg & 7)
    if op == 1 and rng.random() < 0.7:                 # WAIT mostly on toggling pins
        arg = (arg & 0x9F) | (rng.choice([0, 1]) << 5)
    if op == 4:                                        # PUSH/PULL mostly non blocking
        arg &= 0xDF if rng.random() < 0.8 else 0xFF
    if op == 6:                                        # IRQ mostly set or clear, rarely wait
        arg &= 0xDF if rng.random() < 0.85 else 0xFF
    if linear and ((op == 3 and arg >> 5 in (5, 7)) or (op == 5 and arg >> 5 in (4, 5))):
        arg &= 0x1F                                    # no OUT PC/EXEC, MOV EXEC/PC
    return (op << 13) | (delay << 8) | arg


@cocotb.test(skip=GATES)
async def test_random_lockstep(dut):
    """Random programs and configs on all 4 SMs, compared every cycle with the Python model."""
    top = dut.user_project
    seeds = [int(s) for s in os.environ.get("PG_SEEDS", ",".join(str(k) for k in range(1, 25))).split(",")]
    cycles = int(os.environ.get("PG_CYCLES", "0"))
    total_busy = 0
    cov = {}
    for seed in seeds:
        rng = random.Random(seed)
        h, pins = await start(dut)
        nsm = await num_sm(h)
        feat = ((await h.rd(0x0C)) >> 12) & 0xF          # v3 options in CAPS [15:12]
        _SET_DST_V3.clear()
        if feat & 0x4:
            _SET_DST_V3.add(7)
        if (await h.rd(0x0E)) >> 24:                      # a frame buffer
            _SET_DST_V3.add(3)
        if not cycles:
            cycles = 3200 // nsm                 # same SM-cycle budget for every build
        linear = seed % 2 == 0
        bases = [rng.getrandbits(6) for _ in range(4)]
        imem = [_rand_instr(rng, linear) if (linear or rng.random() < 0.9) else rng.getrandbits(16)
                for _ in range(64)]
        if linear:
            # plant an IRQ handshake (SM0 irq wait k, SM1 wait 1 irq k) and a blocking push
            k = rng.getrandbits(3)
            b = [bases[j % nsm] for j in range(4)]
            imem[(b[0] + rng.getrandbits(5)) & 63] = 0xC020 | k
            imem[(b[1] + rng.getrandbits(5)) & 63] = 0x20C0 | k
            imem[(b[2] + rng.getrandbits(5)) & 63] = 0x8020
            imem[(b[3] + rng.getrandbits(5)) & 63] = 0x2040 | rng.getrandbits(3)   # wait 0 irq
            imem[(b[3] + rng.getrandbits(5)) & 63] = 0x2000 | rng.getrandbits(5)   # wait 0 gpio
            # blocking pulls at the window start, while the TX FIFOs still hold data
            imem[b[2]] = 0x80A0                                                       # pull block
            imem[b[3]] = 0x80E0                                                       # pull ifempty block
            # 1 bit IN and OUT so the CRC units see traffic in both directions
            imem[(b[0] + 1) & 63] = 0x4001                                            # in pins, 1
            imem[(b[1] + 1) & 63] = 0x6061                                            # out null, 1
            imem[(b[2] + 2) & 63] = 0x4044                                            # in y, 4
            imem[(b[3] + 2) & 63] = 0x8000                                            # push noblock
            imem[(b[1] + 3) & 63] = 0x8060                                            # push iffull block
        # trap vectors: handlers re-arm, so stuck random programs trap out and continue
        vecs = [(rng.getrandbits(5), rng.getrandbits(5)) for _ in range(4)]
        for j in range(nsm):
            for v in vecs[j]:
                if rng.random() < 0.8:
                    imem[(bases[j] + v) & 63] = 0xE0C3 if rng.random() < 0.7 else 0xE0C1   # set trap, 3 / 1
        await h.wr(pgl.INSTR_ADDR, 0)
        await h.wr(pgl.INSTR_DATA, *imem)
        for i in range(nsm):
            await h.wr(pgl.sm_reg(i, pgl.CLKDIV),
                       (rng.choice([1, 1, 1, 2, 3]) << 16) | (rng.choice([0, 0, 0x40, 0x80, rng.getrandbits(8)]) << 8))
            ex = rng.getrandbits(32) & 0x7F01F79F
            if linear:
                ex = (ex & ~0x1FF80) | (31 << 12)          # wrap 0..31
            await h.wr(pgl.sm_reg(i, pgl.EXECCTRL), ex)
            sc = rng.getrandbits(30) & 0x3FFC0000
            sc |= (rng.random() < 0.3) << 17 | (rng.random() < 0.15) << 16   # autopull, autopush
            await h.wr(pgl.sm_reg(i, pgl.SHIFTCTRL), sc)
            await h.wr(pgl.sm_reg(i, pgl.PINCTRL), rng.getrandbits(32))
            await h.wr(pgl.sm_reg(i, pgl.CRC_POLY), rng.getrandbits(32))
            await h.wr(pgl.sm_reg(i, pgl.CRC_CTRL), (rng.getrandbits(13) & 0x1F06) | (rng.random() < 0.8))
            await h.wr(pgl.sm_reg(i, pgl.CRC_VAL), rng.getrandbits(32))
            await h.wr(pgl.sm_reg(i, pgl.PROG_BASE), bases[i])
            # v2 extensions
            mode = rng.choice([0, 1, 1, 2, 2, 3, 3])
            await h.wr(pgl.ext_reg(i, pgl.WA_CTRL), mode | (rng.getrandbits(14) << 2))
            await h.wr(pgl.ext_reg(i, pgl.WA_PTR), 0)
            table = []
            for _k in range(64):
                ev = rng.choices([0, 1, 2, 3], weights=[10, 3, 3, 1])[0]
                table.append((ev << 6) | (int(rng.random() < 0.6) << 5) | rng.getrandbits(5))
            await h.wr(pgl.ext_reg(i, pgl.WA_TABLE),
                       *[sum(table[4 * w + j] << (8 * j) for j in range(4)) for w in range(16)])
            await h.wr(pgl.ext_reg(i, pgl.WA_STATE), rng.getrandbits(5))
            ten = rng.random() < 0.85
            await h.wr(pgl.ext_reg(i, pgl.TRAP_CTRL),
                       vecs[i][0] | (vecs[i][1] << 5) | (int(rng.random() < 0.6) << 10) | (int(ten) << 11) |
                       (rng.choice([0, 3, 8, 30, rng.getrandbits(7) + 1]) << 16))
            await h.wr(pgl.ext_reg(i, pgl.TRAP_STAT), (int(rng.random() < 0.8) << 7) | (rng.getrandbits(1) << 8))
            await h.wr(pgl.ext_reg(i, pgl.CHAOS), rng.choice([0, 0x40, 0x80, rng.getrandbits(8)]) |
                       (rng.choice([0, 0, 0, 1, 3]) << 8) | (rng.getrandbits(2) << 16))
            await h.wr(pgl.ext_reg(i, pgl.RNG), rng.getrandbits(32))
            await h.put(i, *[rng.getrandbits(32) for _ in range(4)])
        perm = list(range(nsm))
        rng.shuffle(perm)
        await h.wr(pgl.CHAIN, pgl.chain({d: perm[d] for d in range(nsm) if rng.random() < 0.6}))
        await h.wr(pgl.CTRL, 0xFFF)            # enable + restart all
        await ClockCycles(dut.clk, 8)
        await FallingEdge(dut.clk)
        chip = _snapshot_rtl(top, nsm)
        busy = 0
        for cyc in range(cycles):
            # RTL state here is the state after the last rising edge, same as the model
            if rng.random() < 0.15:
                pins.uio = rng.getrandbits(8)
                pins.ui = (rng.getrandbits(5) << 3) | 0b010
                pins.apply()
            drains = chip.cov.get("event prog drain", 0)
            chip.step(_int(top.pins_in))        # model: one rising edge
            await FallingEdge(dut.clk)          # RTL: one rising edge
            _compare(top, chip, cyc, imem=chip.cov.get("event prog drain", 0) != drains or cyc % 64 == 0)
            busy += sum(1 for j, st in enumerate(chip.sm) if not st.stalled and (chip.en >> j) & 1)
        dut._log.info("seed %d: %d cycles in lockstep, %d SM-cycles not stalled", seed, cycles, busy)
        if os.environ.get("PG_DEBUG"):
            top_stalls = sorted(((v, k) for k, v in chip.cov.items() if "stall" in k), reverse=True)[:6]
            dut._log.info("  stalls: %s", top_stalls)
            for j, stt in enumerate(chip.sm):
                dut._log.info("  SM%d pc=%d mode=%d armed=%d stall_cnt=%d", j, stt.pc,
                              stt.cfg.get("wa_mode", 0), stt.armed, stt.stall_cnt)
        total_busy += busy
        for k, v in chip.cov.items():
            cov[k] = cov.get(k, 0) + v
    assert total_busy > len(seeds) * cycles * nsm // 8, "random programs stalled too much to be useful"
    # functional coverage: every instruction variant that is not reserved
    want = set()
    for c in range(8):
        want.add("jmp cond=%d" % c)
        want.add("in src=%d" % c)
        want.add("out dst=%d" % c)
        want.add("mov dst=%d" % c)
        want.add("mov src=%d" % c)
    want |= {"wait src=%d pol=%d" % (a, b) for a in range(3) for b in range(2)}
    want |= {"%s flag=%d block=%d" % (o, f, b) for o in ("push", "pull") for f in range(2) for b in range(2)}
    want |= {"mov op=0", "mov op=1", "mov op=2"}
    want |= {"irq set", "irq clear", "irq wait", "set dst=0", "set dst=1", "set dst=2", "set dst=4"}
    want |= {"event autopull", "event autopush", "event side-set", "event exec",
             "event crc update", "event wrap", "event delay"}
    # v2 extensions
    want |= {"in src=5", "set dst=5", "set dst=6", "mov op=3",
             "event wa tx adv", "event wa tx hold", "event wa rx emit", "event wa rx drop",
             "event wa watch", "event wa ev=1", "event wa ev=2", "event wa ev=3",
             "event trap alarm", "event trap timeout", "event prog write", "event prog drain",
             "event rng", "event flip tx", "event flip rx"}
    missing = sorted(k for k in want if cov.get(k, 0) == 0)
    os.makedirs("output", exist_ok=True)
    with open(os.path.join("output", "lockstep_coverage.txt"), "w") as f:
        for k in sorted(cov):
            f.write("%-32s %d\n" % (k, cov[k]))
    dut._log.info("coverage bins hit: %d, required bins missing: %s", len(cov), missing)
    assert not missing, missing
