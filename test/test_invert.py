# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Decoders derived by pgfst.invert, run on the chip (docs/invert.md). For each
code only the encoder is written. SM0 sends random data through the encoder
table, the line loops back to SM1, whose table is invert(encoder).
No RTL change: these run on any build.
"""

import os
import random
import sys

import cocotb
from cocotb.triggers import Timer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pg_tb import load_programs, start           # noqa: E402
from test_heldout import Wire, collect           # noqa: E402
import polyglot as pgl                           # noqa: E402
import pgfst                                     # noqa: E402

INV = load_programs("invert.pg")

CODES = {
    "miller": pgfst.miller,
    "fm0": pgfst.fm0,
    "nec_pulse_distance": pgfst.pulse_distance,
    "usb_nrzi_stuffing": lambda: pgfst.stuff(6) | pgfst.nrzi(),
}


async def loop_code(dut, name, words, tail=2):
    h, pins = await start(dut)
    if (await h.rd(0x0C)) & 0xFF < 2:
        return None
    Wire(dut, pins)
    enc = CODES[name]()
    t_tx, t_rx = enc.compile(), pgfst.invert(enc).compile()
    tx, rx = INV["line_tx"], INV["line_rx"]
    await h.load(tx, 0)
    await h.load(rx, 8)
    await h.configure(0, tx, 0, shift=pgl.shiftctrl(autopull=True, out_right=True, fjoin_tx=True),
                      out_base=pgl.out(0), out_count=1)
    await h.configure(1, rx, 8, entry=rx.public["start"], in_base=pgl.inp(3),
                      shift=pgl.shiftctrl(autopush=True, in_right=True, fjoin_rx=True))
    await h.wa_load(0, t_tx, pgl.WA_TX)
    await h.wa_load(1, t_rx, pgl.WA_RX)
    pad = [random.getrandbits(32) for _ in range(tail)]  # keeps the line busy past the data
    await h.put(0, *words, *pad)
    await h.enable(0b11)
    got = await collect(h, 1, len(words), timeout_us=20000)
    await Timer(1, unit="us")
    return got[:len(words)], t_tx, t_rx


async def run_code(dut, name, seed):
    rng = random.Random(seed)
    words = [rng.getrandbits(32) for _ in range(3)]
    if name.startswith("usb"):
        words[1] = 0xFFFFFFFF                           # 32 ones: five stuff bits
    r = await loop_code(dut, name, words)
    if r is None:
        dut._log.info("needs two state machines")
        return
    got, t_tx, t_rx = r
    assert got == words, "%s: sent %s got %s" % (name, [hex(w) for w in words], [hex(w) for w in got])
    dut._log.info("%-20s encoder %2d states, derived decoder %2d states: %d bits back intact"
                  % (name, t_tx.nstates, t_rx.nstates, 32 * len(words)))


@cocotb.test()
async def test_invert_miller(dut):
    """Miller code, decoder = invert(miller())."""
    await run_code(dut, "miller", 1)


@cocotb.test()
async def test_invert_fm0(dut):
    """FM0 (EPC Gen2 tag to reader), decoder = invert(fm0())."""
    await run_code(dut, "fm0", 2)


@cocotb.test()
async def test_invert_nec(dut):
    """NEC IR pulse distance bits, decoder = invert(pulse_distance())."""
    await run_code(dut, "nec_pulse_distance", 3)


@cocotb.test()
async def test_invert_usb(dut):
    """USB NRZI + stuffing, decoder = invert(stuff(6) | nrzi()) instead of the hand written one."""
    await run_code(dut, "usb_nrzi_stuffing", 4)
