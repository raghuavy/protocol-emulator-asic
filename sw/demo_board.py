# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Polyglot on the Tiny Tapeout demo board (MicroPython).

Copy pgasm.py, polyglot.py, programs/protocols.pg and this file to the
board, then run it. It prints "hello from polyglot" as UART on uo_out[3]
at 115200 baud, readable with any USB serial adapter.

NOTE: written against the tt-micropython-firmware DemoBoard API
(tt.ui_in[n] writes, tt.uo_out[n] reads). Not yet run on hardware, so
check the pin access calls against the SDK version on your board.
"""

from ttboard.demoboard import DemoBoard

from pgasm import assemble
from polyglot import Polyglot, clkdiv, out, i_set

F_SYS = 25_000_000            # project clock to request from the board


class DemoBoardSPI:
    """Bit banged host SPI: ui_in[0] SCK, ui_in[1] CS_N, ui_in[2] MOSI, uo_out[7] MISO."""

    def __init__(self, tt):
        self.tt = tt
        tt.ui_in[0] = 0
        tt.ui_in[1] = 1
        tt.ui_in[2] = 0

    def _xfer(self, value, nbits):
        tt = self.tt
        rx = 0
        for i in range(nbits - 1, -1, -1):
            tt.ui_in[2] = (value >> i) & 1
            rx = (rx << 1) | (1 if tt.uo_out[7] else 0)
            tt.ui_in[0] = 1
            tt.ui_in[0] = 0
        return rx

    def write(self, addr, words):
        self.tt.ui_in[1] = 0
        self._xfer(addr & 0x7F, 8)
        for w in words:
            self._xfer(w, 32)
        self.tt.ui_in[1] = 1

    def read(self, addr, n=1):
        self.tt.ui_in[1] = 0
        self._xfer(0x80 | (addr & 0x7F), 8)
        r = [self._xfer(0, 32) for _ in range(n)]
        self.tt.ui_in[1] = 1
        return r


def main():
    tt = DemoBoard.get()
    tt.shuttle.tt_um_raghuavy_polyglot.enable()
    tt.clock_project_PWM(F_SYS)
    tt.reset_project(True)
    tt.reset_project(False)

    pg = Polyglot(DemoBoardSPI(tt))
    assert pg.check_id(), "no Polyglot on the host SPI port"

    with open("protocols.pg") as f:
        progs = assemble(f.read())
    tx = progs["uart_tx"]
    pin = out(3)
    pg.load(tx, 0)
    pg.configure(0, tx, 0, clk_div=clkdiv(F_SYS, 8 * 115200),
                 out_base=pin, out_count=1, sideset_base=pin, set_base=pin, set_count=1)
    pg.exec(0, i_set("pins", 1))
    pg.enable(0b0001)
    for ch in b"hello from polyglot\r\n":
        pg.put(0, ch)
        while (pg.rd(0x03) & 15) >= 4:       # FLEVEL: wait for TX FIFO space
            pass


main()
