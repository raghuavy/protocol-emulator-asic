# invert: decoders derived from encoders

Branch `invert`. Software only: no RTL change, no chip build. Everything here runs on the v2 silicon as it is, and on every combination build.

## What it does

A wire automaton table is a small state machine, so until now every line code needed two hand written machines in `sw/pgfst.py`, an encoder for TX and a decoder for RX, and the decoder carried the subtle parts (when to drop a stuff bit, which line sequences are errors, how far behind the data it runs).

`pgfst.invert(tx)` builds the decoder from the encoder alone. The decoder state is the set of ways the encoder could have produced the line bits seen so far: each hypothesis is an encoder state, the data bits it has consumed but the decoder has not emitted yet, and the data bit a non consuming step peeked at. A line bit keeps the hypotheses whose encoder step outputs that bit. When every hypothesis agrees on the oldest pending data bit, the decoder emits it. When no hypothesis is left, the line could not have come from the encoder, and the decoder raises ALARM. The usual table compiler then merges equivalent states.

```python
import pgfst
rx = pgfst.invert(pgfst.stuff(6) | pgfst.nrzi()).compile()    # the USB receiver, 14 states
```

Pin B is passed to the encoder step unchanged, so an encoder with a raw mode on pin B (HDLC flags) inverts to a decoder with the same raw mode. `invert` refuses codes whose data bits cannot be decided within a bounded number of line bits.

## Proofs

`python3 sw/pgproof.py invert` runs these on the 64 entry tables exactly as they are loaded into the chip. It takes about a second.

1. Round trip, for every data sequence (`roundtrip`, existing).
2. Exact error detection, new: `exact(enc, dec)` proves the decoder raises ALARM on exactly the line sequences the encoder can never produce, on the first bit where no data sequence explains the line, and never on a line the encoder can produce. It tracks the decoder state next to the set of encoder states consistent with the line.
3. For the six codes that already had hand written decoders, the derived decoder gives the same data and alarms on every line sequence up to the first alarm (`agree_until_alarm`), with the same number of states. The two differ only in how they restart after an alarm.

| Code | Derived decoder states | Hand written | Lag (line bits) |
|---|---|---|---|
| CAN (stuffing) | 11 | 11 | 0 |
| HDLC (NRZI, stuffing, raw flags on pin B) | 12 | 12 | 0 |
| USB (NRZI, stuffing after 6 ones) | 14 | 14 | 0 |
| Manchester | 3 | 3 | 0 |
| Differential Manchester | 6 | 6 | 0 |
| Biphase mark (S/PDIF) | 4 | 4 | 0 |
| Miller (delay modulation) | 10 | none | 0 |
| FM0 (EPC Gen2 tag to reader) | 4 | none | 0 |
| NEC IR pulse distance | 4 | none | 1 |

Since `exact` holds for both, it also shows something new about the hand written decoders: each one already catches every line error its code can reveal. The earlier proofs only showed that long runs are caught.

## How strong the two proofs are

Every bit of every entry of each hand written decoder was flipped, one at a time. Of the mutants whose data bits or alarms differ from the original on some line sequence before the first alarm, round trip plus exact reject all of them:

| Decoder | Mutants that change data or alarms | Round trip alone rejects | Round trip + exact rejects |
|---|---|---|---|
| can_rx | 142 | 138 | 142 |
| hdlc_rx | 134 | 129 | 134 |
| usb_rx | 158 | 153 | 158 |
| manchester_rx | 26 | 22 | 26 |
| diff_manchester_rx | 52 | 44 | 52 |
| bmc_rx | 38 | 34 | 38 |

The mutants round trip alone lets through are decoders that still decode every valid line correctly but miss a line error or raise the alarm late. The mutants left out of the count change only FLAG SET and CLR events (proved separately by `flag_counts` where a program relies on them), the output on the alarm step itself, or what happens after an alarm.

## On the chip

`test/test_invert.py` (cocotb, any build with two SMs) sends 96 random bits through each encoder table on SM0, loops the line back to SM1, and decodes them with the derived table. Miller, FM0, NEC pulse distance and USB (32 ones in a row, so 5 stuff bits) all come back intact. The programs are two instructions each (`sw/programs/invert.pg`).

## New codes

`pgfst.miller()`, `pgfst.fm0()` and `pgfst.pulse_distance()` are encoders only. Their decoders exist only as `invert(...)`. NEC frames end with a final mark for exactly the reason the derived decoder runs one slot behind: a 0 bit is only known to be a 0 when the next mark arrives.

`python3 sw/pgfst.py invert` prints every derived table.
