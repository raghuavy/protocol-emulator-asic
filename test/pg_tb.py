# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
cocotb helpers for Polyglot: an async SPI host driver that mirrors the
sw/polyglot.py API, plus UART, SPI and I2C bus models.
"""

import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Lock, RisingEdge, Timer

HERE = os.path.dirname(os.path.abspath(__file__))
SW = os.path.join(HERE, "..", "sw")
if SW not in sys.path:
    sys.path.insert(0, SW)

import polyglot as pgl            # noqa: E402
from pgasm import assemble        # noqa: E402

CLK_NS = 20                        # 50 MHz system clock
SCK_HALF_NS = 5 * CLK_NS           # host SPI at clk/10


def load_programs(name):
    with open(os.path.join(SW, "programs", name)) as f:
        return assemble(f.read())


def bit(v, n):
    return (int(v) >> n) & 1


class Pins:
    """Owns ui_in (host SPI bits 0..2 plus test inputs on bits 3..7) and uio_in."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 0b010        # CS_N high
        self.uio = 0
        self.uio_ext = {}      # extra drivers on uio: name -> (mask, value)
        self.apply()

    def apply(self):
        self.dut.ui_in.value = self.ui & 0xFF
        self.dut.uio_in.value = self.uio & 0xFF

    def set_ui(self, n, v):
        self.ui = (self.ui & ~(1 << n)) | ((v & 1) << n)
        self.dut.ui_in.value = self.ui & 0xFF

    def set_uio(self, n, v):
        self.uio = (self.uio & ~(1 << n)) | ((v & 1) << n)
        self.dut.uio_in.value = self.uio & 0xFF


class Host:
    """Async version of polyglot.Polyglot, bit banging the host SPI port."""

    def __init__(self, dut, pins, sck_half_ns=SCK_HALF_NS):
        self.dut = dut
        self.pins = pins
        self.sck_half = sck_half_ns
        self.lock = Lock()      # coroutines that share the port take turns

    async def _byte_or_word(self, value, nbits):
        rx = 0
        for i in range(nbits - 1, -1, -1):
            self.pins.set_ui(2, (value >> i) & 1)       # MOSI
            self.pins.set_ui(0, 0)
            await Timer(self.sck_half, unit="ns")
            rx = (rx << 1) | bit(self.dut.uo_out.value, 7)  # sample MISO before rising edge
            self.pins.set_ui(0, 1)
            await Timer(self.sck_half, unit="ns")
        self.pins.set_ui(0, 0)
        return rx

    async def _txn(self, cmd, words_out=None, n_in=0):
        async with self.lock:
            return await self._txn_locked(cmd, words_out, n_in)

    async def _txn_locked(self, cmd, words_out, n_in):
        self.pins.set_ui(1, 0)
        await Timer(self.sck_half, unit="ns")
        await self._byte_or_word(cmd, 8)
        result = []
        if words_out is not None:
            for w in words_out:
                await self._byte_or_word(w, 32)
        for _ in range(n_in):
            result.append(await self._byte_or_word(0, 32))
        await Timer(self.sck_half, unit="ns")
        self.pins.set_ui(1, 1)
        await Timer(4 * self.sck_half, unit="ns")
        return result

    async def wr(self, addr, *words):
        await self._txn(addr & 0x7F, list(words))

    async def rd(self, addr, n=1):
        r = await self._txn(0x80 | (addr & 0x7F), None, n)
        return r[0] if n == 1 else r

    # ---- mirrors of polyglot.Polyglot
    async def load(self, prog, base):
        await self.wr(pgl.INSTR_ADDR, base)
        await self.wr(pgl.INSTR_DATA, *prog.words)

    async def configure(self, sm, prog, base, clk_div=1 << 16, shift=None, entry=0, **pins):
        ex, pc, b = pgl.program_config(prog, base, **pins)
        await self.wr(pgl.sm_reg(sm, pgl.PROG_BASE), b)
        await self.wr(pgl.sm_reg(sm, pgl.CLKDIV), clk_div)
        await self.wr(pgl.sm_reg(sm, pgl.EXECCTRL), ex)
        await self.wr(pgl.sm_reg(sm, pgl.SHIFTCTRL), pgl.shiftctrl() if shift is None else shift)
        await self.wr(pgl.sm_reg(sm, pgl.PINCTRL), pc)
        await self.exec(sm, pgl.i_jmp(entry))

    async def exec(self, sm, instr):
        await self.wr(pgl.sm_reg(sm, pgl.INSTR), instr)

    async def enable(self, mask):
        await self.wr(pgl.CTRL, (mask & 15) | ((mask & 15) << 4) | ((mask & 15) << 8))

    async def put(self, sm, *words):
        await self.wr(pgl.sm_reg(sm, pgl.TXF), *words)

    async def get(self, sm, n=1):
        return await self.rd(pgl.sm_reg(sm, pgl.RXF), n)

    async def rx_level(self, sm):
        return (await self.rd(pgl.FLEVEL) >> (8 * sm + 4)) & 15

    async def tx_level(self, sm):
        return (await self.rd(pgl.FLEVEL) >> (8 * sm)) & 15

    async def wait_rx(self, sm, n, timeout_us=2000):
        for _ in range(timeout_us // 5):
            if await self.rx_level(sm) >= n:
                return
            await Timer(5, unit="us")
        raise AssertionError("timed out waiting for %d RX words on SM%d" % (n, sm))

    async def wait_tx_empty(self, sm, timeout_us=2000):
        for _ in range(timeout_us // 5):
            if (await self.rd(pgl.FSTAT) >> (24 + sm)) & 1:
                return
            await Timer(5, unit="us")
        raise AssertionError("timed out waiting for SM%d TX FIFO to drain" % sm)

    async def setup_crc(self, sm, preset, src_in=False):
        width, poly, lsb, init, _ = pgl.CRC_PRESETS[preset]
        await self.wr(pgl.sm_reg(sm, pgl.CRC_POLY), poly)
        await self.wr(pgl.sm_reg(sm, pgl.CRC_CTRL), pgl.crcctrl(width, lsb, src_in))
        await self.wr(pgl.sm_reg(sm, pgl.CRC_VAL), init)

    async def wa_load(self, sm, table, mode, pin_a=0, pin_b=0, alarm_irq=None, state=0):
        await self.wr(pgl.ext_reg(sm, pgl.WA_CTRL), 0)
        await self.wr(pgl.ext_reg(sm, pgl.WA_PTR), 0)
        await self.wr(pgl.ext_reg(sm, pgl.WA_TABLE), *table.words())
        await self.wr(pgl.ext_reg(sm, pgl.WA_STATE), state)
        await self.wr(pgl.ext_reg(sm, pgl.WA_CTRL), pgl.wa_ctrl(mode, pin_a, pin_b, alarm_irq))

    async def traps(self, sm, arm=True, **kw):
        await self.wr(pgl.ext_reg(sm, pgl.TRAP_CTRL), pgl.trap_ctrl(**kw))
        await self.wr(pgl.ext_reg(sm, pgl.TRAP_STAT), (int(arm) << 7) | (1 << 8))

    async def chaos(self, sm, seed, **kw):
        await self.wr(pgl.ext_reg(sm, pgl.RNG), seed)
        await self.wr(pgl.ext_reg(sm, pgl.CHAOS), pgl.chaos(**kw))

    async def crc(self, sm, preset):
        width, _, _, _, xorout = pgl.CRC_PRESETS[preset]
        return ((await self.rd(pgl.sm_reg(sm, pgl.CRC_VAL))) ^ xorout) & ((1 << width) - 1)


async def start(dut, clk_ns=CLK_NS):
    """Clock, reset and a host. The host SPI runs at clk/10 for any clk_ns."""
    cocotb.start_soon(Clock(dut.clk, clk_ns, unit="ns").start())
    pins = Pins(dut)
    dut.ena.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return Host(dut, pins, 5 * clk_ns), pins


# ------------------------------------------------------------------ pin access
def gpio_level(dut, g):
    """Value seen on an output G pin (G0..G7 uio_out, G8..G14 uo_out)."""
    if g < 8:
        return bit(dut.uio_out.value, g)
    return bit(dut.uo_out.value, g - 8)


# ------------------------------------------------------------------ UART model
async def uart_capture(dut, g, nbytes, bit_ns, timeout_ns=10_000_000):
    """Decode 8N1 bytes from output pin g. Returns the list of bytes."""
    out = []
    step = CLK_NS
    waited = 0
    while len(out) < nbytes:
        # wait for the start bit
        while gpio_level(dut, g) == 1:
            await Timer(step, unit="ns")
            waited += step
            if waited > timeout_ns:
                raise AssertionError("UART capture timeout after %s" % out)
        await Timer(bit_ns // 2, unit="ns")
        assert gpio_level(dut, g) == 0, "start bit glitch"
        v = 0
        for i in range(8):
            await Timer(bit_ns, unit="ns")
            v |= gpio_level(dut, g) << i
        await Timer(bit_ns, unit="ns")
        assert gpio_level(dut, g) == 1, "missing stop bit"
        out.append(v)
    return out


async def uart_send(pins, ui_bit, data, bit_ns):
    """Drive 8N1 bytes into ui_in[ui_bit]."""
    for b in data:
        pins.set_ui(ui_bit, 0)
        await Timer(bit_ns, unit="ns")
        for i in range(8):
            pins.set_ui(ui_bit, (b >> i) & 1)
            await Timer(bit_ns, unit="ns")
        pins.set_ui(ui_bit, 1)
        await Timer(bit_ns * 2, unit="ns")


# ------------------------------------------------------------------- SPI model
class SpiTarget:
    """Mode 0 SPI target: samples MOSI on SCK rise, shifts MISO on SCK fall."""

    def __init__(self, dut, pins, sck_g, mosi_g, miso_uio, cs_g=None, reply=None):
        self.dut, self.pins = dut, pins
        self.sck_g, self.mosi_g, self.miso_uio, self.cs_g = sck_g, mosi_g, miso_uio, cs_g
        self.reply = list(reply or [])
        self.received = []
        self.cs_frames = 0
        cocotb.start_soon(self._run())

    async def _run(self):
        prev_sck = 0
        prev_cs = None
        shift_in = 0
        nbits = 0
        out_byte = self.reply.pop(0) if self.reply else 0
        self.pins.set_uio(self.miso_uio, (out_byte >> 7) & 1)
        while True:
            await RisingEdge(self.dut.clk)
            sck = gpio_level(self.dut, self.sck_g)
            cs = gpio_level(self.dut, self.cs_g) if self.cs_g is not None else 0
            if self.cs_g is not None and prev_cs == 1 and cs == 0:
                self.cs_frames += 1
            prev_cs = cs
            if cs == 0 and prev_sck == 0 and sck == 1:
                shift_in = ((shift_in << 1) | gpio_level(self.dut, self.mosi_g)) & 0xFF
                nbits += 1
                if nbits == 8:
                    self.received.append(shift_in)
                    nbits = 0
            if cs == 0 and prev_sck == 1 and sck == 0:
                if nbits == 0:
                    out_byte = self.reply.pop(0) if self.reply else 0
                    self.pins.set_uio(self.miso_uio, (out_byte >> 7) & 1)
                else:
                    self.pins.set_uio(self.miso_uio, (out_byte >> (7 - nbits)) & 1)
            prev_sck = sck


# ------------------------------------------------------------------- I2C model
class I2cTarget:
    """
    Open drain I2C bus on uio[sda_n] / uio[scl_n] with pull-ups, plus a
    target at address addr with a small register memory (EEPROM style: the
    first written byte sets the pointer).
    """

    def __init__(self, dut, pins, sda_n, scl_n, addr):
        self.dut, self.pins = dut, pins
        self.sda_n, self.scl_n, self.addr = sda_n, scl_n, addr
        self.mem = [0] * 256
        self.ptr = 0
        self.drive_low = False
        self.log = []          # events: ("start"|"stop"|"wr", byte)|("rd", byte, acked)
        cocotb.start_soon(self._run())

    def _line(self, n, extra_low=False):
        oe = bit(self.dut.uio_oe.value, n)
        out = bit(self.dut.uio_out.value, n)
        low = (oe and not out) or extra_low
        return 0 if low else 1

    def _update_pins(self):
        sda = self._line(self.sda_n, self.drive_low)
        scl = self._line(self.scl_n)
        self.pins.set_uio(self.sda_n, sda)
        self.pins.set_uio(self.scl_n, scl)
        return sda, scl

    async def _run(self):
        prev_sda, prev_scl = 1, 1
        state = "idle"
        bitn = 0
        shreg = 0
        rw = 0
        tx_byte = 0
        first_data = True
        while True:
            await FallingEdge(self.dut.clk)
            sda, scl = self._update_pins()
            if scl and prev_scl and prev_sda and not sda:          # START
                self.log.append(("start",))
                state, bitn, shreg, first_data = "addr", 0, 0, True
                self.drive_low = False
            elif scl and prev_scl and not prev_sda and sda:        # STOP
                self.log.append(("stop",))
                state = "idle"
                self.drive_low = False
            elif scl and not prev_scl:                             # SCL rising: sample
                if state in ("addr", "wdata"):
                    shreg = ((shreg << 1) | sda) & 0xFF
                    bitn += 1
                elif state == "rack":
                    self.log.append(("rd", tx_byte, sda == 0))
                    state = "rdata" if sda == 0 else "idle_nack"
                    bitn = 0
            elif not scl and prev_scl:                             # SCL falling: drive
                if state in ("addr", "wdata") and bitn == 8:
                    if state == "addr":
                        rw = shreg & 1
                        if (shreg >> 1) == self.addr:
                            self.drive_low = True
                            state = "ack_addr"
                        else:
                            state = "idle"
                    else:
                        self.log.append(("wr", shreg))
                        if first_data:
                            self.ptr = shreg
                            first_data = False
                        else:
                            self.mem[self.ptr] = shreg
                            self.ptr = (self.ptr + 1) & 0xFF
                        self.drive_low = True
                        state = "ack_data"
                elif state == "ack_addr":
                    if rw:
                        state, bitn = "rdata", 0
                    else:
                        self.drive_low = False
                        state, bitn, shreg = "wdata", 0, 0
                elif state == "ack_data":
                    self.drive_low = False
                    state, bitn, shreg = "wdata", 0, 0
                if state == "rdata":
                    if bitn == 0:
                        tx_byte = self.mem[self.ptr]
                        self.ptr = (self.ptr + 1) & 0xFF
                    if bitn < 8:
                        self.drive_low = ((tx_byte >> (7 - bitn)) & 1) == 0
                        bitn += 1
                    else:
                        self.drive_low = False
                        state = "rack"
                elif state == "idle_nack":
                    self.drive_low = False
            # recompute after drive changes so the DUT sees the new level
            sda, scl = self._update_pins()
            prev_sda, prev_scl = sda, scl
