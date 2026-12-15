# AI tool use

The competition asks entrants to describe how they used AI tools. This project was built with heavy use of Claude (Anthropic), working under Avyukt Raghuvanshi's direction.

## What the AI did

1. Proposed the architecture (PIO compatible state machines plus CRC units, FIFO chaining, link lines and relocatable programs) after reading the competition rules.
2. Wrote the RTL in `src/`, the assembler and host library in `sw/`, the example protocol programs, the cocotb tests, bus models and the Python reference model in `test/`, and these documents.
3. Ran lint, simulation and synthesis, read the Tiny Tapeout GDS flow logs, and fixed the problems found. The delay oriented synthesis script doubled the design size, so it switched to an area script. The four state machine build then failed detailed routing on Metal3 congestion, so it made the SM count a parameter and taped out two. The git history shows each step.
4. For version 2, one Claude session surveyed related work and proposed the extensions (wire automaton, traps, program writes, seeded chaos, table proofs). Avi reviewed the proposal and chose what to build, and a second session implemented it.

## How the work was checked

AI written RTL needs independent checks, so the verification plan does not rely on the same code agreeing with itself.

1. Protocol tests check waveforms on the pins with separate bus models (UART, SPI, I2C, WS2812, Manchester decoders) and check CRCs against Python's zlib and reference implementations.
2. The lockstep reference model is a separate implementation written from the specification in `docs/architecture.md`. The RTL and the model are compared every cycle on random programs.
3. The assembler output was compared with published pioasm encodings.
4. The automaton tables are checked by exhaustive proofs (`sw/pgproof.py`), and the proofs are themselves checked by mutation: they must reject altered tables.

## What Avi did

Avi entered the competition, set the goal of building the strongest entry possible, and directed and reviewed the work as it progressed. He is responsible for the entry and will handle bring-up on the demo board if the design is selected.
