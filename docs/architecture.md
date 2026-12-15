# Polyglot architecture

Polyglot is a reprogrammable protocol emulator for the Jane Street Protocol Emulator ASIC Competition. It is built on Tiny Tapeout, IHP 130nm CMOS5L, in an 8x4 tile slot.

## Design goals

1. Speak protocols that did not exist when the chip was designed. Nothing about UART, SPI or I2C is hard wired. Every protocol is a short program.
2. Hit cycle exact timing. Every instruction takes one cycle plus an optional delay, so bit timing is set by the program and a fractional clock divider, not by software jitter.
3. Keep the hard parts of serial protocols in hardware that any protocol can reuse. That means CRC generation and checking, FIFO buffering, and moving data between protocols without a host in the loop.
4. Be easy to verify. The same Python host library drives the cocotb testbench and the real chip on the Tiny Tapeout demo board.

## Block diagram

![Polyglot block diagram](polyglot_block.svg)

The diagram shows the full four state machine configuration. The number of state machines is the `NUM_SM` parameter of the top module (1 to 4). The taped out build uses `NUM_SM = 2`; see "Why two state machines on silicon" below.

## Programmable state machines

Up to four identical state machines (SMs) run programs from a shared 64 entry program memory. The instruction set follows the RP2040 PIO instruction set, which is a proven fit for bit banging protocols, plus extensions in encodings that PIO leaves reserved.

Each SM has
1. A 5 bit program counter that runs inside a 32 instruction window. A per SM PROG_BASE register places that window anywhere in the 64 entry memory, so programs are position independent and four programs can be resident at once.
2. Two scratch registers, X and Y (32 bit).
3. An input shift register (ISR) and output shift register (OSR), each 32 bit, with shift counters, configurable shift direction, and automatic push and pull at a programmable threshold.
4. A 16.8 fixed point clock divider, so one SM cycle can be any rational fraction of the system clock.
5. Side-set, which changes up to 5 pins in the same cycle as any instruction, so a clock line can toggle while data moves.
6. A delay field on every instruction (up to 31 extra cycles).

Instruction summary (16 bit, bits [15:13] opcode, [12:8] delay and side-set)

| Opcode | Instruction | Notes |
|---|---|---|
| 000 | JMP cond, addr | always, !X, X--, !Y, Y--, X!=Y, PIN, !OSRE |
| 001 | WAIT pol, src, idx | src is GPIO, PIN or IRQ |
| 010 | IN src, n | src PINS, X, Y, NULL, CRC (extension), ISR, OSR |
| 011 | OUT dst, n | dst PINS, X, Y, NULL, PINDIRS, PC, ISR, EXEC |
| 100 | PUSH / PULL | IfFull / IfEmpty, Block |
| 101 | MOV dst, op src | dst adds CRC (extension), src adds CRC (extension) |
| 110 | IRQ set/wait/clear | 8 shared flags, relative indexing |
| 111 | SET dst, 5 bit value | PINS, X, Y, PINDIRS |

OUT PC turns a FIFO word into a jump target. The I2C program uses this as a command dispatcher, so the host sends START, WRITE, READ and STOP commands as FIFO words and the SM runs the matching routine.

## Extensions beyond PIO

### Programmable CRC unit (one per SM)
A bit serial CRC engine with programmable width (1 to 32 bits), polynomial and bit order. It watches the bits that the SM shifts out through OUT (or in through IN) one bit at a time, so the CRC is computed as a side effect of sending or receiving with no extra instructions. The program reads it with `mov x, crc` or `in crc, n`, and clears or seeds it with `mov crc, null` or `mov crc, ~null`. In LSB first mode the register is not masked to WIDTH, so a preset narrower than 32 bits (0xFFFF for CRC-16/X.25, say) has to come from the host or from a register that holds the masked value; `mov crc, ~null` gives 32 ones.

This covers USB CRC5 and CRC16, CAN CRC15, Ethernet CRC32, SD card CRC7, 1-Wire CRC8 and SMBus PEC with the same hardware.

### FIFO chaining (on chip protocol bridges)
Any SM's TX FIFO can be fed directly from another SM's RX FIFO. A UART receiver can feed an SPI transmitter, for example, and bytes cross from one protocol to the other with no host traffic at all.

### Internal link lines
Pins G24 to G31 are not bonded out. They are wires between SMs. One SM can drive a protocol into another SM on chip, which is used for self test (UART TX looped into UART RX) and for building layered protocols, like a line coder SM feeding a framing SM.

### Relocatable programs
PROG_BASE gives each SM its own 32 instruction window into the 64 entry memory, so programs are assembled once and can be loaded at any address.

### v2 extensions
Each SM also has a wire automaton (a 16 state table between the shift registers and the pin, for stuffing, line codes and pin watching), traps (alarm and stall timeout handlers), program writes (`mov prog`) and a seeded fault injector. They are specified in [extensions.md](extensions.md).

## Pin map

| Pad | Function |
|---|---|
| ui_in[0] | HOST_SCK (host SPI clock, mode 0) |
| ui_in[1] | HOST_CS_N |
| ui_in[2] | HOST_MOSI |
| uo_out[7] | HOST_MISO |
| uio[7:0] | G0 to G7, bidirectional, direction from PINDIRS |
| uo_out[6:0] | G8 to G14, outputs |
| ui_in[7:3] | G16 to G20, inputs |
| none | G24 to G31, internal link lines |

G21, G22, G23 and G15 are the automaton FLAG bits of SM0 to SM3, so `jmp pin`, `wait pin` and `in pins` can read them. Pad inputs go through a 2 flop synchronizer, so SMs see them 2 system clocks late. Open drain buses like I2C use PINDIRS with the output value held at 0 (drive low by enabling the output, release by disabling it) plus pull-up resistors on the board.

## Host interface

SPI mode 0, MSB first, up to clk/8. A transaction is
1. CS_N low.
2. One command byte, bit 7 = read (1) or write (0), bits [6:0] = register address.
3. Any number of 32 bit data words to or from that same address. For INSTR_DATA the program memory write pointer increments after each word. For RXF each word pops the FIFO.
4. CS_N high.

## Register map

Global registers

| Addr | Name | Access | Fields |
|---|---|---|---|
| 0x00 | ID | R | 0x50474C54 ("PGLT") |
| 0x01 | CTRL | RW | [3:0] SM_EN, [7:4] SM_RESTART (self clearing), [11:8] CLKDIV_RESTART (self clearing) |
| 0x02 | FSTAT | R | [3:0] RXFULL, [11:8] RXEMPTY, [19:16] TXFULL, [27:24] TXEMPTY |
| 0x03 | FLEVEL | R | SM n: [8n+3:8n] TX level, [8n+7:8n+4] RX level |
| 0x04 | IRQ | RW | [7:0] flags, write 1 to clear |
| 0x05 | IRQ_FORCE | W | [7:0] write 1 to set |
| 0x06 | INSTR_ADDR | RW | [5:0] program memory write pointer |
| 0x07 | INSTR_DATA | W | [15:0] instruction, then pointer increments |
| 0x08 | PAD_OUT | R | output value of G0 to G31 |
| 0x09 | PAD_OE | R | output enable of G0 to G31 |
| 0x0A | PAD_IN | R | input value of G0 to G31 as the SMs see it |
| 0x0B | CHAIN | RW | SM n: [4n+2] enable, [4n+1:4n] source SM whose RX FIFO feeds SM n's TX FIFO |
| 0x0C | CAPS | R | [31:24] program memory depth (64), [23:16] FIFO depth (4), [15:8] extensions (0x0F), [7:0] number of SMs |
| 0x50 + 8n | extensions | RW | SM n's automaton, trap and chaos registers, see [extensions.md](extensions.md) |

Register blocks of SMs that are not built read as 0 and ignore writes, and their CTRL bits read as 0, so software can find the SM count from CAPS or by writing 0xF to CTRL and reading it back.

Per SM registers, base 0x10 + 0x10 x n

| Offset | Name | Access | Fields |
|---|---|---|---|
| 0x0 | TXF | W | push a word to the TX FIFO |
| 0x1 | RXF | R | pop a word from the RX FIFO (0 if empty) |
| 0x2 | CLKDIV | RW | [31:16] INT, [15:8] FRAC (INT 0 means 65536) |
| 0x3 | EXECCTRL | RW | [31] EXEC_STALLED (R), [30] SIDE_EN, [29] SIDE_PINDIR, [28:24] JMP_PIN, [16:12] WRAP_TOP, [11:7] WRAP_BOTTOM, [4] STATUS_SEL, [3:0] STATUS_N |
| 0x4 | SHIFTCTRL | RW | [31] FJOIN_RX, [30] FJOIN_TX, [29:25] PULL_THRESH, [24:20] PUSH_THRESH, [19] OUT_SHIFTDIR (1 = right), [18] IN_SHIFTDIR (1 = right), [17] AUTOPULL, [16] AUTOPUSH |
| 0x5 | PINCTRL | RW | [31:29] SIDESET_COUNT, [28:26] SET_COUNT, [25:20] OUT_COUNT, [19:15] IN_BASE, [14:10] SIDESET_BASE, [9:5] SET_BASE, [4:0] OUT_BASE |
| 0x6 | ADDR / INSTR | R / W | read the current PC, write an instruction to execute immediately |
| 0x7 | CRC_POLY | RW | polynomial without the top bit (reflected form when DIR = 1) |
| 0x8 | CRC_CTRL | RW | [0] EN, [1] SRC (0 = OUT bits, 1 = IN bits), [2] DIR (1 = LSB first), [12:8] WIDTH - 1 |
| 0x9 | CRC_VAL | RW | current CRC register |
| 0xA | X | R | X register (debug) |
| 0xB | Y | R | Y register (debug) |
| 0xC | PROG_BASE | RW | [5:0] program window base |

## Execution rules

1. An instruction runs on each clock divider tick while the SM is enabled. If it cannot finish (WAIT not met, blocking PUSH or PULL, OUT with autopull and an empty FIFO, IN with autopush and a full FIFO, IRQ wait), it stalls and retries on the next tick.
2. Side-set takes effect when the instruction issues, even if it then stalls. The delay starts after the instruction finishes.
3. After the instruction at WRAP_TOP the PC goes to WRAP_BOTTOM unless the instruction jumped.
4. Instructions run through OUT EXEC, MOV EXEC or the INSTR register do not advance the PC.
5. If two SMs write the same pin in the same cycle, the higher numbered SM wins. Inside one SM, side-set wins over OUT, SET and MOV.
6. The CRC unit updates only on 1 bit IN or OUT operations, which is how serial protocols send bits.

## Why two state machines on silicon

The first complete build had four state machines. Synthesis with Tiny Tapeout's default delay oriented script came out at 1.12 mm2 of cells, mostly buffers, so global placement failed at 102% utilization. With an area oriented script (`SYNTH_STRATEGY` = `AREA 0` in `src/config.json`) the cells fit at 53% utilization, but global routing overflowed. Metal3 demand reached 104% of capacity and detailed routing failed. IHP CMOS5L gives Tiny Tapeout designs three signal routing layers (Metal2 to Metal4), and a design built from barrel shifters, rotators and wide multiplexers needs far more wiring per cell than typical logic.

Rather than weaken every state machine, the RTL takes the SM count as a parameter and the silicon build uses two. That halves the area to about 320,000 um2 of cells (about 27% utilization) and leaves routing headroom, while keeping every feature: the full instruction set, CRC units, FIFO joining and chaining, link lines and relocatable programs. Two SMs still cover a full duplex UART, a protocol bridge with no host traffic, and a transmitter plus receiver self test over the link lines. The same test suite passes for `NUM_SM = 2` and `NUM_SM = 4` (`make NUM_SM=4` in `test/`).

The v2 extensions add about 125,000 um2 (two 64 entry automaton tables are most of it), for about 442,000 um2 of cells after synthesis, roughly 37% of the 8x4 core.
