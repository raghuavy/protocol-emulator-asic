# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Host library for the Polyglot protocol emulator.

The register helpers here are plain functions so they work the same in the
cocotb testbench (async) and on the Tiny Tapeout demo board (MicroPython).

    from polyglot import Polyglot, MicroPythonSPI
    pg = Polyglot(MicroPythonSPI(spi, cs_pin))
    pg.load(program, base=0)
    pg.configure(0, program, base=0, out_base=8, ...)
    pg.enable(0b0001)
"""

# ------------------------------------------------------------------ registers
ID, CTRL, FSTAT, FLEVEL, IRQ, IRQ_FORCE, INSTR_ADDR, INSTR_DATA = range(8)
PAD_OUT, PAD_OE, PAD_IN, CHAIN = 0x08, 0x09, 0x0A, 0x0B

TXF, RXF, CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL, INSTR, CRC_POLY, CRC_CTRL, \
    CRC_VAL, X, Y, PROG_BASE = range(13)
SM_INSTR_ADDR = INSTR   # reading INSTR gives the current PC

# v2 extension registers, block of SM n at 0x50 + 8n (docs/extensions.md)
WA_CTRL, WA_TABLE, WA_PTR, WA_STATE, TRAP_CTRL, TRAP_STAT, CHAOS, RNG = range(8)

# v3 option registers (docs/v3.md)
CDR, CRC_POLY1, CRC_CTRL1 = 0xD, 0xE, 0xF      # per SM
COMP, BUF_ADDR, BUF_DATA = 0x0D, 0x0E, 0x0F     # global
def buf_tx(sm): return 0x70 + sm               # frame buffer stream of SM n
F_CDR, F_CPIN, F_CRCSW, F_IDLE, F_FBUF = 1, 2, 4, 8, 16

CHIP_ID = 0x50474C54

# Virtual GPIO numbering
def uio(n):  return n          # G0..G7   bidirectional
def out(n):  return 8 + n      # G8..G14  uo_out[0..6]
def inp(n):  return 13 + n     # G16..G20 ui_in[3..7]  (inp(3) == 16)
def link(n): return 24 + n     # G24..G31 internal link lines


def sm_reg(sm, off):
    return 0x10 + 0x10 * sm + off


def ext_reg(sm, off):
    return 0x50 + 8 * sm + off


# ------------------------------------------------------------- field packing
def clkdiv(f_sys, f_sm):
    """CLKDIV value that runs the SM at f_sm (16.8 fixed point divider)."""
    div = f_sys / f_sm
    if div < 1 or div > 65536:
        raise ValueError("divider out of range")
    i = int(div)
    frac = int(round((div - i) * 256))
    if frac == 256:
        i, frac = i + 1, 0
    return ((i & 0xFFFF) << 16) | (frac << 8)


def execctrl(wrap_bottom=0, wrap_top=31, side_en=False, side_pindir=False,
             jmp_pin=0, status_sel=0, status_n=0):
    return ((int(side_en) << 30) | (int(side_pindir) << 29) | ((jmp_pin & 31) << 24) |
            ((wrap_top & 31) << 12) | ((wrap_bottom & 31) << 7) |
            ((status_sel & 1) << 4) | (status_n & 15))


def shiftctrl(autopush=False, autopull=False, in_right=True, out_right=True,
              push_thresh=32, pull_thresh=32, fjoin_tx=False, fjoin_rx=False):
    return ((int(fjoin_rx) << 31) | (int(fjoin_tx) << 30) | ((pull_thresh & 31) << 25) |
            ((push_thresh & 31) << 20) | (int(out_right) << 19) | (int(in_right) << 18) |
            (int(autopull) << 17) | (int(autopush) << 16))


def pinctrl(out_base=0, out_count=0, set_base=0, set_count=0, in_base=0,
            sideset_base=0, sideset_count=0):
    return (((sideset_count & 7) << 29) | ((set_count & 7) << 26) | ((out_count & 63) << 20) |
            ((in_base & 31) << 15) | ((sideset_base & 31) << 10) | ((set_base & 31) << 5) |
            (out_base & 31))


def crcctrl(width, lsb_first, src_in=False, enable=True):
    return (((width - 1) & 31) << 8) | (int(lsb_first) << 2) | (int(src_in) << 1) | int(enable)


def chain(pairs):
    """CHAIN value from {dst_sm: src_sm}: dst's TX FIFO is fed by src's RX FIFO."""
    v = 0
    for dst, src in pairs.items():
        v |= (4 | (src & 3)) << (4 * dst)
    return v


# v2 extension field packing (docs/extensions.md)
WA_OFF, WA_TX, WA_RX, WA_WATCH = range(4)


def wa_ctrl(mode, pin_a=0, pin_b=0, alarm_irq=None):
    v = (mode & 3) | ((pin_a & 31) << 2) | ((pin_b & 31) << 7)
    if alarm_irq is not None:
        v |= ((alarm_irq & 7) << 12) | (1 << 15)
    return v


def trap_ctrl(alarm_vec=0, timeout_vec=0, alarm=False, timeout=0):
    """timeout: stall limit in SM ticks (0 disables timeout traps)."""
    return ((alarm_vec & 31) | ((timeout_vec & 31) << 5) | (int(alarm) << 10) |
            (int(timeout != 0) << 11) | ((timeout & 0xFFFF) << 16))


def chaos(flip_p=0, jitter_mask=0, flip_tx=False, flip_rx=False):
    return (flip_p & 255) | ((jitter_mask & 255) << 8) | (int(flip_tx) << 16) | (int(flip_rx) << 17)


def cdr_ctrl(clocks_per_bit, pin, enable=True):
    """CDR register: bit period in system clocks (16.8 fixed point), the pin."""
    period = int(round(clocks_per_bit * 256))
    return (period & 0xFFFFFF) | ((pin & 31) << 24) | (int(enable) << 31)


def comp_pairs(pins):
    """COMP register: each listed pin k carries pin k AND NOT pin k-1."""
    v = 0
    for k in pins:
        if not 1 <= k <= 14:
            raise ValueError("complemented pins are G1..G14")
        v |= 1 << k
    return v


def buf_tx_ctrl(start, words, go=True, stop=False):
    """BUF_TX register: stream `words` words from `start` into the TX FIFO."""
    return (start & 31) | ((words & 63) << 8) | (int(go) << 16) | (int(stop) << 17)


def idle_bits(level):
    """SHIFTCTRL [1:0]: drive `level` on the OUT pins while OUT waits for data."""
    return 2 | (level & 1)


def flag_pin(sm):
    """Virtual pin carrying an SM's automaton FLAG."""
    return (21, 22, 23, 15)[sm]


# Instructions that the host can run through the INSTR register
def i_jmp(addr):            return 0x0000 | (addr & 31)
def i_set(dst, val):        return 0xE000 | ({"pins": 0, "x": 1, "y": 2, "buf": 3, "pindirs": 4, "crc": 7}[dst] << 5) | (val & 31)
def i_mov_crc_from(src):    return 0xA000 | (3 << 5) | {"null": 3, "x": 1, "y": 2}[src]


# Common CRC presets: (width, polynomial as the hardware wants it, lsb_first, init, xorout)
CRC_PRESETS = {
    "usb5":     (5,  0x14,       True,  0x1F,       0x1F),
    "usb16":    (16, 0xA001,     True,  0xFFFF,     0xFFFF),
    "crc32":    (32, 0xEDB88320, True,  0xFFFFFFFF, 0xFFFFFFFF),
    "can15":    (15, 0x4599,     False, 0x0000,     0x0000),
    "crc8_smbus": (8, 0x07,      False, 0x00,       0x00),
    "crc7_sd":  (7,  0x09,       False, 0x00,       0x00),
    "ccitt16":  (16, 0x1021,     False, 0xFFFF,     0x0000),
}


def program_config(prog, base, **pins):
    """Register values (EXECCTRL, PINCTRL, PROG_BASE) for a Program at base."""
    ex = execctrl(wrap_bottom=prog.wrap_target, wrap_top=prog.wrap_top,
                  side_en=prog.side_opt, side_pindir=prog.side_pindirs,
                  jmp_pin=pins.pop("jmp_pin", 0),
                  status_sel=pins.pop("status_sel", 0), status_n=pins.pop("status_n", 0))
    pc = pinctrl(sideset_count=prog.sideset_total, **pins)
    return ex, pc, base


# ------------------------------------------------------------------ transport
class MicroPythonSPI:
    """Transport for machine.SPI (mode 0, <= clk/8) plus a CS Pin."""

    def __init__(self, spi, cs):
        self.spi, self.cs = spi, cs
        self.cs.value(1)

    def write(self, addr, words):
        buf = bytearray([addr & 0x7F])
        for w in words:
            buf += bytes([(w >> 24) & 255, (w >> 16) & 255, (w >> 8) & 255, w & 255])
        self.cs.value(0)
        self.spi.write(buf)
        self.cs.value(1)

    def read(self, addr, n=1):
        self.cs.value(0)
        self.spi.write(bytes([0x80 | (addr & 0x7F)]))
        data = self.spi.read(4 * n)
        self.cs.value(1)
        return [int.from_bytes(data[4 * i:4 * i + 4], "big") for i in range(n)]


class Polyglot:
    def __init__(self, transport):
        self.t = transport

    def wr(self, addr, *words):
        self.t.write(addr, list(words))

    def rd(self, addr, n=1):
        r = self.t.read(addr, n)
        return r[0] if n == 1 else r

    def check_id(self):
        return self.rd(ID) == CHIP_ID

    def load(self, prog, base):
        self.wr(INSTR_ADDR, base)
        self.wr(INSTR_DATA, *prog.words)

    def configure(self, sm, prog, base, clk_div=1 << 16, shift=None, entry=0, **pins):
        ex, pc, b = program_config(prog, base, **pins)
        self.wr(sm_reg(sm, PROG_BASE), b)
        self.wr(sm_reg(sm, CLKDIV), clk_div)
        self.wr(sm_reg(sm, EXECCTRL), ex)
        self.wr(sm_reg(sm, SHIFTCTRL), shiftctrl() if shift is None else shift)
        self.wr(sm_reg(sm, PINCTRL), pc)
        self.exec(sm, i_jmp(entry))

    def exec(self, sm, instr):
        self.wr(sm_reg(sm, INSTR), instr)

    def enable(self, mask):
        self.wr(CTRL, (mask & 15) | ((mask & 15) << 4) | ((mask & 15) << 8))

    def put(self, sm, *words):
        self.wr(sm_reg(sm, TXF), *words)

    def get(self, sm, n=1):
        return self.rd(sm_reg(sm, RXF), n)

    def rx_level(self, sm):
        return (self.rd(FLEVEL) >> (8 * sm + 4)) & 15

    def setup_crc(self, sm, preset, src_in=False):
        width, poly, lsb, init, _ = CRC_PRESETS[preset]
        self.wr(sm_reg(sm, CRC_POLY), poly)
        self.wr(sm_reg(sm, CRC_CTRL), crcctrl(width, lsb, src_in))
        self.wr(sm_reg(sm, CRC_VAL), init)

    def wa_load(self, sm, table, mode, pin_a=0, pin_b=0, alarm_irq=None, state=0):
        """Load a pgfst Table into an SM's wire automaton and select the mode."""
        self.wr(ext_reg(sm, WA_CTRL), 0)
        self.wr(ext_reg(sm, WA_PTR), 0)
        self.wr(ext_reg(sm, WA_TABLE), *table.words())
        self.wr(ext_reg(sm, WA_STATE), state)
        self.wr(ext_reg(sm, WA_CTRL), wa_ctrl(mode, pin_a, pin_b, alarm_irq))

    def traps(self, sm, arm=True, **kw):
        self.wr(ext_reg(sm, TRAP_CTRL), trap_ctrl(**kw))
        self.wr(ext_reg(sm, TRAP_STAT), (int(arm) << 7) | (1 << 8))

    def chaos(self, sm, seed, **kw):
        self.wr(ext_reg(sm, RNG), seed)
        self.wr(ext_reg(sm, CHAOS), chaos(**kw))

    def crc(self, sm, preset):
        width, _, _, _, xorout = CRC_PRESETS[preset]
        return (self.rd(sm_reg(sm, CRC_VAL)) ^ xorout) & ((1 << width) - 1)
