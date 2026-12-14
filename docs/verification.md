# Polyglot verification

This document describes how Polyglot was verified before tapeout. Every test drives the chip only through its host SPI port, the same way the RP2040/RP2350 on the Tiny Tapeout demo board will, so the tests also exercise the real register interface and the host software.

## Overview

| Layer | What it checks | Where |
|---|---|---|
| Lint | Verilator `-Wall` with no waivers except unused bits | `verilator --lint-only -Wall` |
| Directed protocol tests | UART TX and RX, SPI, I2C, WS2812, Manchester, CRC, bridging, loopback, FIFO join, IRQ handshakes, all against bus models | `test/test.py` |
| Lockstep co-simulation | Every register of all four SMs, the pins, IRQ flags and FIFO levels, compared every cycle with an independent Python model on random programs | `test/pg_model.py`, `test_random_lockstep` |
| Functional coverage | Every non-reserved instruction variant and key event must be hit by the random runs, or the test fails | `test/output/lockstep_coverage.txt` |
| Gate level simulation | The directed tests rerun on the synthesized netlist in CI | `gl_test` job |
| Assembler checks | pgasm output matches the reference pioasm encodings for the UART programs | `sw/pgasm.py` |

All of this runs on every push in GitHub Actions (`test`, `gds` and `gl_test` workflows) on the taped out two state machine build. The whole suite also passes on the four state machine build (`make NUM_SM=4`), and the tests that need specific SMs pick them from the CAPS register so the same file covers both.

## Directed protocol tests

Each protocol program in `sw/programs/protocols.pg` has a test that checks the waveform on the pins with an independent bus model, not by peeking at chip state.

1. `test_uart_tx_fractional`. 1 Mbaud from a 50 MHz clock needs a divider of 6.25, so this also checks the fractional clock divider. A UART receiver model samples each bit at its center.
2. `test_uart_rx`. A UART transmitter model drives an input pad and the host reads the bytes back from the RX FIFO.
3. `test_spi_controller`. Mode 0, full duplex, against a target model that samples MOSI on SCK rising edges and shifts MISO on falling edges. Chip select is driven by host forced SET instructions.
4. `test_i2c_controller`. An open drain bus model with pull-ups and an EEPROM style target at address 0x50. The test writes two bytes, then reads them back using a repeated START, ACKing the first byte and NACKing the last. A second transaction to an absent address checks that the NACK raises the SM's IRQ flag.
5. `test_crc_unit`. CRC-32 (LSB first) checked against Python's zlib, and CRC-8/SMBus (MSB first) checked against a reference implementation, using a program that runs every bit through the CRC unit with `out null, 1` and reads the result with `mov isr, crc`.
6. `test_crc_on_uart_tx`. The CRC unit snoops the UART transmitter's bit stream and produces the USB CRC16 of the bytes on the wire with no extra instructions.
7. `test_bridge_uart_to_spi`. FIFO chaining. Bytes received on UART leave on SPI with no host traffic after setup.
8. `test_link_loopback_relocated`. A UART transmitter on internal link line G24 feeds a UART receiver on another SM, with both programs loaded at non zero addresses through PROG_BASE.
9. `test_fifo_join`. FJOIN_TX gives an 8 deep TX FIFO. Levels, full flags, the dropped 9th word and the order of the data are checked.
10. `test_ws2812`. Pulse widths on the pin are measured and decoded into two 24 bit GRB pixels. Every high time must be within 50 ns of the WS2812 targets.
11. `test_manchester`. The line is sampled at one quarter and three quarters of each bit, and every bit must have its mid bit transition.
12. `test_irq_handshake`. One SM blocks in `irq wait` until another SM's `wait 1 irq` consumes the flag.

Bugs these tests found during development, all in the host library or test code, not the RTL
1. The host library packed the AUTOPUSH bit into bit 0 instead of bit 16 (found by the SPI test).
2. The I2C command helper put the NACK flag in the wrong bit, so the controller ACKed the last read byte and the target held SDA low through the STOP. This is the real bus hang that happens on hardware when a controller forgets to NACK.
3. A test enabled a second SM using the helper that also restarts all SMs in the mask, which re-armed a stalled `irq wait` in the same cycle another SM cleared the flag.

## Lockstep co-simulation

`test/pg_model.py` is a cycle accurate model of the four state machines, the program memory, the FIFOs (including FIFO chaining), the IRQ flags and the pin registers. It was written from `docs/architecture.md` as a separate implementation in Python, not translated from the Verilog.

`test_random_lockstep` does the following for each seed.
1. Load 64 random instructions and random values for every SM register (clock divider, wrap, side-set, shift directions and thresholds, autopush and autopull, all pin fields, CRC polynomial, width, direction and seed, program base), fill the TX FIFOs, and set up random FIFO chains.
2. Enable all four SMs, wait for the host transaction to finish, and copy the complete RTL state into the model.
3. For every clock cycle, randomize the input pads now and then, step the model once and the RTL once, and compare PC, X, Y, ISR, OSR, both shift counters, the delay counter, the exec register, IRQ wait state, stall flag, clock divider state and CRC value of every SM, plus the pin outputs, pin directions, IRQ flags and all FIFO levels. Any difference fails the test with the cycle and field.

Half of the seeds use fully random programs. The other half use jump free programs that wrap through the whole 32 instruction window, so every instruction in the window executes, with a few planted instruction pairs (an `irq wait` on one SM matched by a `wait 1 irq` on another, blocking pulls while the TX FIFO has data, 1 bit IN and OUT for the CRC units).

CI runs 24 seeds with the same budget of SM cycles for every build (3200 / NUM_SM clock cycles per seed, so 76,800 SM cycles compared field by field). The four state machine build was also run locally with longer campaigns (8 seeds of 3000 cycles, about 51,000 SM cycles executing instructions) with no mismatches.

## Functional coverage

The lockstep model counts every executed instruction by its behavior selecting field (JMP condition, WAIT source and polarity, IN source, OUT destination, PUSH and PULL flag and block bits, MOV source, destination and operation, IRQ mode, SET destination) and these events: autopull, autopush, side-set, EXEC, CRC update, wrap, delay. The test fails if any required bin is not hit. The counts are written to `test/output/lockstep_coverage.txt`, which CI keeps as an artifact.

## Gate level simulation

The Tiny Tapeout `gl_test` job reruns `test/test.py` against the gate level netlist produced by the GDS flow, with the IHP cell models. The lockstep test is skipped there because it reads internal registers by name, which do not survive synthesis. Every directed protocol test runs at gate level.

## What is not verified

1. Real silicon timing across process corners. The design is signed off at 25 MHz (40 ns) in every corner, including the slow one (1.08 V, 125 C). In the typical corner (1.2 V, 25 C) earlier builds reached 49 to 57 MHz, so a board at room temperature should run well above 25 MHz, but nothing replaces a measurement.
2. The host SPI port at speeds above clk/8. The port oversamples SCK, so this is a documented limit rather than a bug.
3. Metastability. Pad inputs pass through 2 flop synchronizers, which is standard practice, but no formal metastability analysis was done.
4. The MicroPython host driver in `sw/` has not been run on a demo board yet.
