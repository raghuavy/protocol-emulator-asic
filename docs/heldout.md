# Held-out protocol study

A protocol emulator should handle protocols its designer did not plan for. To test that, the RTL was frozen first, and only then were protocols drawn at random and implemented on it, using only programs, automaton tables and host code.

## Method

1. RTL freeze at commit `8dc5efa` on branch `novel`. SHA-256 of the sources at the freeze:
   - `src/project.v` 6e19c23f9ade365b6b5f312fd061be592634d921955918484f33e49581499534
   - `src/pg_sm.v` 7250358a97e825afff39bcb409e6ddd88091ce4fe54345b86de763a07eb194c7
   - `src/pg_fifo.v` f3822a664db31c40a1ab046efef4a7280288afb108c08606c89e06593a8217e0
   - `src/pg_host_spi.v` c500f7586e6edf829e2da46c8ce325304a17c7556a546fe7b420c8e39e73e28b
2. A fixed list of 16 protocols that none of the shipped examples covers.
3. Six drawn with `random.Random(0x8dc5efa2).sample(range(16), 6)`, the seed being the first 8 hex digits of the freeze commit, so anyone can repeat the draw.
4. Each one implemented and tested against an independent Python model of the other end. A protocol is a hit if it works with no RTL change, a partial if only part of it works, and a miss if it needs new hardware.

The candidate list, in order: 1-Wire controller, DShot600, NEC infrared receiver, PS/2 device to host receiver, SWD read of DPIDR, JTAG IDCODE scan, DMX512 transmitter, LIN header, Wiegand 26 receiver, SENT (SAE J2716) transmitter, I2S transmitter, quadrature encoder counter, HDLC framing, SPI target (mode 0), biphase mark code (S/PDIF) transmitter, RS-485 UART 9E1 with driver enable.

Drawn: 14, 4, 16, 13, 15, 5.

## Results

Six hits, no RTL change. Programs are in `sw/programs/heldout.pg`, tests in `test/test_heldout.py`.

| Protocol | Instructions | v2 features used | What the test checks |
|---|---|---|---|
| SPI target, mode 0 | 20 | watch mode and an alarm trap on CS rising | Bytes both ways over three transfers, a transfer cut after 3 bits, recovery after it |
| PS/2 receiver | 18 | timeout trap, CRC unit as a 1 bit parity checker | Three frames, a parity error flagged, a device that stops after 5 bits, the next frame |
| RS-485 9E1 with DE | 17 TX, 10 RX | CRC unit for parity on both sides | Waveform decoded independently, DE rises 1 bit before the start bit, stays on between back to back characters and falls 1 bit after the last stop bit, a parity error flagged |
| HDLC (NRZI, as in AX.25) | 32 TX, 8 RX | automaton stuffing with raw flags through pin B, FLAG counting, flag traps, CRC unit for the FCS | Three frames with stuffing and data that looks like flags, back to back and after idle flags, FCS, the line decoded independently |
| S/PDIF subframes | 14 | biphase mark in the automaton, raw preambles through pin B, CRC unit for parity | Four subframes: preambles Z, Y, X, Y, a transition at the start of every bit, the 27 bits and even parity |
| SWD DPIDR read | 17 | CRC unit for read parity | Line reset, request, turnaround, ACK OK, DPIDR value and parity against a target model |

## What it showed

1. The program window is the tightest limit. The HDLC transmitter uses all 32 instructions because each phase change has to fit inside a single bit time.
2. In LSB first mode the CRC register is not masked to its width, so `mov crc, ~null` presets 32 ones, not 0xFFFF. The HDLC program takes the preset from its frame header instead. This is now in the architecture document.
3. The CRC unit watches either IN or OUT bits, not both, so SWD write parity is left to the host.
4. On receive, the HDLC deframer passes the first six bits of the closing flag before it can tell they are a flag, so the FCS is checked by the host rather than by the CRC unit.
5. G8 to G14 are output only, so an SPI target on a shared bus would need MISO on a uio pin to tri-state it. The test uses G8.
6. New software was needed: table options in `sw/pgfst.py` (stuff bits sent before raw bits, FLAG events for data and stuff bits, an HDLC deframer, a biphase mark coder with raw mode) and a lock in the testbench so two coroutines can share the host port. None of it touches the RTL.
