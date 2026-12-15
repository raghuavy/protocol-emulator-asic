![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# Polyglot, a reprogrammable protocol emulator ASIC

Polyglot is an entry for the Jane Street Protocol Emulator ASIC Competition, built on Tiny Tapeout (IHP 130nm CMOS5L, 8x4 tiles).

Programmable state machines bit bang serial protocols with cycle exact timing. The RTL supports one to four state machines; the taped out build has two, so it routes comfortably in 8x4 tiles. Nothing about any protocol is hard wired. UART, SPI, I2C, WS2812 LEDs and Manchester line coding are all short programs, and protocols that do not exist yet are just new programs.

The instruction set follows the RP2040 PIO, so its ecosystem of programs and the pioasm syntax carry over. Polyglot adds hardware that serial protocols keep needing.

1. A programmable CRC unit in every state machine (any width up to 32, any polynomial, either bit order) that computes the CRC of the bits being sent or received with no extra instructions. USB CRC5 and CRC16, CAN CRC15, Ethernet CRC32, SD CRC7 and SMBus PEC all use the same hardware.
2. FIFO chaining, so one state machine's received data feeds another's transmitter. A UART to SPI bridge runs with no host traffic at all.
3. Internal link lines between state machines, for self test and for layering protocols.
4. A 64 instruction program memory with a per state machine program base, so programs are relocatable and four can be resident at once.

Version 2 adds four extensions ([spec](docs/extensions.md)).

5. A wire automaton in every state machine: a 16 state table between the shift registers and the pin. CAN, HDLC and USB bit stuffing, NRZI and Manchester run in hardware, and in watch mode it detects pin events such as I2C START and STOP. Tables are compiled from a description (`sw/pgfst.py`) and proved correct by exhaustive search (`sw/pgproof.py`).
6. Traps. An automaton alarm or a stall timeout sends the program to a handler, so it recovers from stuff errors, bus glitches and hung peers without the host.
7. Program writes. `mov prog` writes program memory from a program, so the chip loads new protocols over UART or any other interface it speaks.
8. Seeded chaos. Reproducible bit flips and timing jitter for fault injection testing.

## Documentation

1. [Architecture, instruction set and register map](docs/architecture.md)
2. [Verification](docs/verification.md)
3. [Held-out protocol study](docs/heldout.md): six protocols drawn at random after the RTL freeze, all six working with no RTL change
4. [Datasheet page](docs/info.md)
5. [AI use](docs/ai_use.md)

## Repository layout

| Path | Contents |
|---|---|
| `src/` | RTL. `project.v` (top, register file, FIFOs, pins), `pg_sm.v` (state machine), `pg_fifo.v`, `pg_host_spi.v` |
| `sw/pgasm.py` | Assembler (pioasm syntax plus the CRC extensions) |
| `sw/polyglot.py` | Host library, shared by the testbench and the demo board |
| `sw/programs/protocols.pg` | UART TX and RX, SPI, I2C, WS2812, Manchester, CRC programs |
| `sw/programs/v2.pg` | CAN TX and RX, I2C target, UART program loader (v2 extensions) |
| `sw/programs/heldout.pg` | SPI target, PS/2, RS-485, HDLC, S/PDIF, SWD, written after the RTL freeze |
| `sw/pgfst.py`, `sw/pgproof.py` | Automaton table compiler and table proofs |
| `sw/demo_board.py` | MicroPython example for the Tiny Tapeout demo board |
| `test/` | cocotb tests (`test.py`, `test_v2.py`, `test_heldout.py`), bus models and the Python reference model |

## Running the tests

```
pip install -r test/requirements.txt     # cocotb, pytest
sudo apt install iverilog
cd test && make
```

All 27 tests run in about three minutes. `python3 sw/pgproof.py` runs the table proofs. `make NUM_SM=4` runs them on the four state machine build, and `PG_SEEDS=1,2,3 PG_CYCLES=3000 make` changes the random lockstep campaign.

## Writing a program

```
.program uart_tx
.side_set 1 opt
    pull            side 1 [7]  ; stop bit / idle high, wait for a byte
    set x, 7        side 0 [7]  ; start bit
bitloop:
    out pins, 1                 ; data bit
    jmp x-- bitloop        [6]  ; 8 cycles per bit
```

```python
from pgasm import assemble
from polyglot import Polyglot, clkdiv, out

prog = assemble(open("protocols.pg").read())["uart_tx"]
pg = Polyglot(transport)                       # any SPI transport
pg.load(prog, base=0)
pg.configure(0, prog, base=0, clk_div=clkdiv(25e6, 8 * 115200),
             out_base=out(3), out_count=1, sideset_base=out(3))
pg.enable(0b0001)
pg.put(0, *b"hello")
```
