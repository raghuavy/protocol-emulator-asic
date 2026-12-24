# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
The v3 options against the probe study's misses (docs/v3.md), with the
probe's protocol models (probe_lib.py). Each test needs one option and is
skipped on a build without it. Not in the default test list: run with
    make FEATURES=31 COCOTB_TEST_MODULES=test_v3_proto
"""

import os
import random

import cocotb
from cocotb.triggers import Timer

import probe_lib as P
import polyglot as pgl
import pgfst
from pg_tb import load_programs, start

V3 = load_programs("v3.pg")
CLK_NS = P.CLK_NS                       # 25 MHz, as in the probe


async def features(h):
    f = ((await h.rd(0x0C)) >> 12) & 0xF
    if (await h.rd(pgl.BUF_ADDR)) >> 24:
        f |= pgl.F_FBUF
    return f


# ---------------------------------------------------------------- USB + CDR
async def setup_usb_dev_cdr(h):
    dev, park = V3["usb_dev_cdr"], P.PR["usb_park"]
    await h.load(dev, 0)
    await h.load(park, 32)
    await h.configure(0, dev, 0, clk_div=P.USB_DIV,
                      shift=pgl.shiftctrl(autopush=True, in_right=True, out_right=True),
                      in_base=pgl.uio(1), jmp_pin=pgl.flag_pin(1), set_base=pgl.uio(0), set_count=2,
                      out_base=pgl.uio(0), out_count=2)
    await h.configure(1, park, 32)
    await h.wr(pgl.sm_reg(0, pgl.CRC_POLY), 0xA001)
    await h.wr(pgl.sm_reg(0, pgl.CRC_CTRL), pgl.crcctrl(16, True, src_in=True))
    await h.put(0, 0xB001)                             # Y = CRC-16 residue, once
    await h.exec(0, 0x80A0)                            # pull block
    await h.exec(0, 0xA047)                            # mov y, osr
    await h.wa_load(0, pgfst.builtin_tables()["usb_rx"], pgl.WA_RX)
    gate = pgfst.Table("watch", [0x40, 0x80, 0x80, 0x80] + [0] * 60, 1, "se0")
    await h.wa_load(1, gate, pgl.WA_WATCH, pin_a=pgl.uio(0), pin_b=pgl.uio(1))
    await h.wr(pgl.sm_reg(0, pgl.CDR), pgl.cdr_ctrl(1e9 / CLK_NS / 1.5e6, pgl.uio(1)))


@cocotb.test()
async def test_usb_cdr_device(dut):
    """CDR: USB low speed device, SETUP + DATA0 received and acknowledged (probe P1b, P1c on CDR)."""
    h, pins = await start(dut, CLK_NS)
    if not (await features(h)) & pgl.F_CDR:
        dut._log.info("no CDR in this build")
        return
    bus = P.UsbBus(dut, pins)
    await setup_usb_dev_cdr(h)
    await h.put(0, P.ack_word(), P.ack_word())
    await h.enable(0b11)
    payload = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]
    tok, data = P.token_bits(0x2D, 5, 0), P.setup_packet_bits(payload)
    mark = len(bus.trace)
    bus.send(P.nrzi_line(tok), P.LS_NS, gap_bits=3)
    bus.send(P.nrzi_line(data), P.LS_NS, gap_bits=3)
    await Timer(int(160 * P.LS_NS), unit="ns")
    words = await P.drain(h, 0)
    assert P.words_to_bits(words) == tok + data, "received %s" % [hex(w) for w in words]
    acks = bus.chip_packets(mark)
    assert len(acks) == 1 and acks[0]["error"] is None, [a["error"] for a in acks]
    assert acks[0]["bits"] == P.ACK_BITS, "handshake bits %s" % acks[0]["bits"]
    tr = bus.trace[mark:]
    first_drive = next(i for i, x in enumerate(tr) if x[2])
    eop_end = max(i for i in range(first_drive) if tr[i - 1][:2] == (0, 0) and tr[i][:2] == (0, 1))
    turn = (acks[0]["t0"] - eop_end) * CLK_NS / P.LS_NS
    assert 2 <= turn <= 6.5, "turnaround %.2f bit times" % turn
    assert 1250 <= acks[0]["se0_ns"] <= 1500, "ACK SE0 %d ns" % acks[0]["se0_ns"]
    bp = P.bit_period_ns(acks[0], P.LS_NS / CLK_NS)
    dut._log.info("USB on CDR: SETUP and DATA0 received, ACK after %.2f bit times, SE0 %d ns, bit %.1f ns"
                  % (turn, acks[0]["se0_ns"], bp))


@cocotb.test()
async def test_usb_cdr_tolerance(dut):
    """CDR: DATA0 receive errors versus host bit rate offset (probe P1d was error free at +-0.25% only)."""
    h, pins = await start(dut, CLK_NS)
    if not (await features(h)) & pgl.F_CDR:
        dut._log.info("no CDR in this build")
        return
    bus = P.UsbBus(dut, pins)
    await setup_usb_dev_cdr(h)
    await h.put(0, *[P.ack_word()] * 4)
    await h.enable(0b11)
    rng = random.Random(1)
    per = int(os.environ.get("PG_USB_PACKETS", "10"))
    steps = [float(v) for v in os.environ.get("PG_USB_STEPS", "-6,-5,-4,-3,-2,-1,0,1,2,3,4,5,6").split(",")]
    results = {}
    for off in steps:
        bit_ns = P.LS_NS / (1 + off / 100)
        errors = 0
        for _ in range(per):
            payload = [rng.getrandbits(8) for _ in range(8)]
            bits = P.setup_packet_bits(payload)
            mark = len(bus.trace)
            bus.send(P.nrzi_line(bits), bit_ns, gap_bits=2)
            await Timer(int(130 * bit_ns), unit="ns")
            words = await P.drain(h, 0)
            acked = any(x[2] for x in bus.trace[mark:])
            if P.words_to_bits(words) != bits or not acked:
                errors += 1
                await h.wr(pgl.CTRL, 0b10)
                await h.exec(0, pgl.i_jmp(0))
                await P.drain(h, 0)
                await h.wr(pgl.CTRL, 0b11)
            while await h.tx_level(0) < 4:
                await h.put(0, P.ack_word())
        results[off] = errors
        dut._log.info("USB on CDR, offset %+5.2f%%: %2d of %d packets wrong" % (off, errors, per))
    ok = sorted(o for o, e in results.items() if e == 0)
    lo = hi = 0.0
    while lo - 1 in ok:
        lo -= 1
    while hi + 1 in ok:
        hi += 1
    assert 0.0 in ok and lo <= -1.5 + 0.5 and hi >= 1.5 - 0.5, "USB low speed needs +-1.5%"
    dut._log.info("USB on CDR: error free from %+.2f%% to %+.2f%% (USB allows 1.5%%)" % (lo, hi))


# ---------------------------------------------------------------- CAN + CDR
def can_rx_cdr_words(fb):
    m = len(fb) + 15
    return m // 32 + 2


def can_rx_cdr_unpack(words, fb):
    m = len(fb) + 15
    bits = []
    for w in words[:m // 32]:
        bits += [(w >> (31 - i)) & 1 for i in range(32)]
    rest = m % 32
    bits += [(words[m // 32] >> (rest - 1 - i)) & 1 for i in range(rest)]
    return bits, words[m // 32 + 1]


@cocotb.test()
async def test_can_cdr_tolerance(dut):
    """CDR: CAN 8 byte frames versus transmitter bit rate offset (probe M2 was +-0.4%)."""
    h, pins = await start(dut, CLK_NS)
    if not (await features(h)) & pgl.F_CDR:
        dut._log.info("no CDR in this build")
        return
    node = P.CanNode()
    bus = P.CanBus(dut, pins, node)
    rx = V3["can_rx_cdr"]
    await h.load(rx, 0)
    await h.configure(0, rx, 0, clk_div=1 << 16,
                      shift=pgl.shiftctrl(autopush=True, in_right=False, push_thresh=32, out_right=True),
                      in_base=P.BUS_G, set_base=P.TXD_G, set_count=1, jmp_pin=pgl.flag_pin(0))
    await h.exec(0, pgl.i_set("pins", 1))              # TXD recessive
    await h.wa_load(0, pgfst.builtin_tables()["can_rx"], pgl.WA_RX)
    await h.setup_crc(0, "can15", src_in=True)
    await h.traps(0, arm=False, alarm_vec=rx.public["stuff_error"], alarm=True)
    await h.wr(pgl.sm_reg(0, pgl.CDR), pgl.cdr_ctrl(P.CAN_BIT, P.BUS_G))
    await h.enable(0b1)
    steps = [float(v) for v in os.environ.get("PG_CAN_STEPS", "-5,-4,-3,-2,-1,0,1,2,3,4,5").split(",")]
    per = int(os.environ.get("PG_CAN_FRAMES", "5"))
    rng = random.Random(7)
    good = {}
    for pct in steps:
        node.period = P.CAN_BIT / (1 + pct / 100)
        ok = 0
        for _ in range(per):
            fb = P.can_frame_bits(rng.getrandbits(11), [rng.getrandbits(8) for _ in range(8)])
            nw = can_rx_cdr_words(fb)
            await h.put(0, len(fb) + 15 - 1)
            n = len(node.log)
            node.pending = (fb, 0)
            node.start_idle = True
            got, quiet = [], 0
            while len(node.log) < n + 1 or quiet < 3:
                w = await P.drain(h, 0)
                got += w
                quiet = 0 if (w or len(node.log) < n + 1) else quiet + 1
                await Timer(5 * P.CAN_BIT * CLK_NS, unit="ns")
            if len(got) == nw:
                bits, crc_reg = can_rx_cdr_unpack(got, fb)
                ok += bits == P.can_with_crc(fb) and crc_reg == 0
            else:
                await h.wr(pgl.CTRL, 0)
                await h.exec(0, pgl.i_jmp(0))
                await P.drain(h, 0)
                await h.wr(pgl.CTRL, 0b1 | (0b1 << 4))
        good[pct] = ok
        dut._log.info("CAN on CDR %+.1f%%: %d of %d frames received" % (pct, ok, per))
    clean = sorted(p for p in steps if good[p] == per)
    lo = hi = 0.0
    while lo - 1 in clean:
        lo -= 1
    while hi + 1 in clean:
        hi += 1
    assert 0.0 in clean and lo <= -1 and hi >= 1
    dut._log.info("CAN on CDR: error free from %+.1f%% to %+.1f%%" % (lo, hi))


# ------------------------------------------------------------- CAN + FBUF
def can_buf_words(fb):
    """Frame buffer stream for can_tx_buf: bits - 1, then the bits MSB first."""
    words = [len(fb) - 1]
    for q in range(0, len(fb), 32):
        chunk = fb[q:q + 32]
        words.append(sum(b << (31 - i) for i, b in enumerate(chunk)))
    return words


@cocotb.test()
async def test_can_fbuf_retry(dut):
    """FBUF: an 8 byte CAN frame loses arbitration and is sent again from the frame buffer
    (the probe's node could only resend 1 data byte)."""
    h, pins = await start(dut, CLK_NS)
    if not (await features(h)) & pgl.F_FBUF:
        dut._log.info("no frame buffer in this build")
        return
    node = P.CanNode()
    bus = P.CanBus(dut, pins, node)
    tx, rx = V3["can_tx_buf"], P.PR["can_node_rx"]
    await h.load(tx, 0)
    await h.load(rx, 32)
    await h.configure(0, tx, 0, clk_div=P.CAN_DIV,
                      shift=pgl.shiftctrl(out_right=False, autopull=True, pull_thresh=32, in_right=False),
                      out_base=P.TXD_G, out_count=1, set_base=P.TXD_G, set_count=2, in_base=P.BUS_G,
                      jmp_pin=pgl.flag_pin(0))
    await h.configure(1, rx, 32, clk_div=P.CAN_DIV,
                      shift=pgl.shiftctrl(autopush=True, in_right=False, push_thresh=32, out_right=True),
                      in_base=P.BUS_G, set_base=P.TXD_G, set_count=1, jmp_pin=pgl.flag_pin(1))
    await h.exec(0, pgl.i_set("pins", 1))
    await h.wa_load(0, P.can_arb().compile(), pgl.WA_TX, pin_b=P.BUS_G)
    await h.wa_load(1, pgfst.builtin_tables()["can_rx"], pgl.WA_RX)
    await h.setup_crc(0, "can15", src_in=False)
    await h.setup_crc(1, "can15", src_in=True)
    await h.traps(0, arm=False, alarm_vec=tx.public["lost"], alarm=True,
                  timeout_vec=tx.public["sof"], timeout=11 * 16)
    await h.traps(1, arm=False, alarm_vec=rx.public["stuff_error"], alarm=True)
    await h.enable(0b11)
    report = []
    for chip_id, node_id, contend in ((0x123, 0x120, True), (0x2AA, 0x000, False), (0x7F0, 0x7EF, True)):
        data = [0x11 * (k + 1) & 0xFF for k in range(8)]
        cfb = P.can_frame_bits(chip_id, data)
        words = can_buf_words(cfb)
        await h.wr(pgl.BUF_ADDR, 0)
        await h.wr(pgl.BUF_DATA, *words)
        n = len(node.log)
        if contend:
            nfb = P.can_frame_bits(node_id, [0x3C, 0x99])
            node.join, node.start_idle = True, False
            node.pending = (nfb, 0)
            await h.put(1, len(nfb) + 15 - 1)
        await h.wr(pgl.buf_tx(0), pgl.buf_tx_ctrl(0, len(words)))
        if contend:
            await bus.wait_frames(n + 1)
            win = node.log[-1]
            assert win["bit_error"] is None and win["lost_at"] is None, "winner disturbed: %s" % win
            nw = P.can_rx_words(nfb)
            await h.wait_rx(1, nw, timeout_us=3000)
            bits, delim, crc_reg = P.can_rx_unpack(list(await h.get(1, nw)), nfb)
            assert bits == P.can_with_crc(nfb) and crc_reg == 0 and win["dec"].ack, "winner not received and ACKed"
            node.join = False
        await bus.wait_frames(n + (2 if contend else 1))
        re = node.log[-1]
        dec = re["dec"]
        assert dec.error is None and dec.bits[:dec.need] == P.can_with_crc(cfb), \
            "8 byte frame %s" % ("retransmission corrupted" if contend else "corrupted")
        await h.wait_rx(0, 1, timeout_us=3000)
        assert await h.get(0) == 0, "chip did not see the ACK"
        report.append("%03x, 8 data bytes%s: received with CRC 0 and ACKed"
                      % (chip_id, ", lost to %03x and sent again from the buffer" % node_id if contend else ""))
        await Timer(20 * P.CAN_BIT * CLK_NS, unit="ns")
    for r in report:
        dut._log.info("CAN from the frame buffer: " + r)
