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
    await h.wr(pgl.sm_reg(2, pgl.CLKDIV), 0x1234_5600)
    assert await h.rd(pgl.sm_reg(2, pgl.CLKDIV)) == 0x1234_5600
    await h.wr(pgl.sm_reg(3, pgl.PINCTRL), 0xDEAD_BEEF)
    assert await h.rd(pgl.sm_reg(3, pgl.PINCTRL)) == 0xDEAD_BEEF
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
    sm = 2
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
    sm = 3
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
    await h.load(tx, 50)
    await h.load(rx, 30)
    l0 = pgl.link(0)
    div = pgl.clkdiv(F_SYS, 8 * 2_500_000)
    await h.configure(2, tx, 50, clk_div=div, out_base=l0, out_count=1, sideset_base=l0,
                      set_base=l0, set_count=1)
    await h.configure(3, rx, 30, clk_div=div, in_base=l0, jmp_pin=l0)
    await h.exec(2, pgl.i_set("pins", 1))     # link line idles high before RX starts
    await h.enable(0b1100)
    data = [0xC0, 0xFF, 0xEE, 0x42]
    await h.put(2, *data)
    await h.wait_rx(3, 4)
    got = [w >> 24 for w in await h.get(3, 4)]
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
