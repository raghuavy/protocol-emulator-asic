# Polyglot v2 extensions: specification

PIO-style engines make timing programmable but leave the rest to a CPU: bit stuffing, line coding, error recovery and loading new programs. Polyglot v2 moves those jobs onto the chip with four small additions to each state machine (SM). This file is the reference that the RTL (`src/`) and the Python model (`test/pg_model.py`) are both written against.

1. The wire automaton: a programmable 16 state transducer in the bit path.
2. Traps: a forced jump to a handler on an automaton alarm or a stall timeout.
3. Program writes: `mov prog, src` lets a program write program memory.
4. Seeded chaos: a per SM random number generator, bit flip injection and clock jitter, all replayable from the seed.

With every new register at its reset value, Polyglot v2 behaves exactly like v1.

## 1. Wire automaton

Each SM has a table of 64 entries, 8 bits each, indexed by `{state[3:0], a, b}` (entry number `4 * state + 2 * a + b`).

| Bits | Field | Meaning |
|---|---|---|
| [3:0] | NEXT | next state |
| [4] | OUT | output bit |
| [5] | ADV | TX: consume the data bit. RX: emit the output bit |
| [7:6] | EV | 0 none, 1 set FLAG, 2 clear FLAG, 3 ALARM |

ALARM sets FLAG, sets the SM's alarm pending bit (used by traps) and, if `ALARM_IRQ_EN`, sets IRQ flag `ALARM_IRQ`.

Input `b` is always the pin `PIN_B`. The mode decides `a`, when the automaton steps, and what it does.

**TX (MODE 1), on every 1 bit OUT.** `a` is the next data bit: bit 0 (right shift) or bit 31 (left shift) of the OSR, or of the TX FIFO head when autopull would refill the OSR. The OUT writes `OUT` instead of the data bit. If `ADV` is 1 the data bit is consumed exactly as a v1 1 bit OUT would consume it (including the autopull). If `ADV` is 0 nothing is consumed: no pop, no shift, no change to the shift count.
- When autopull would refill the OSR and the TX FIFO is empty, there is no data bit. The OUT stalls if the step depends on the data bit (the entries for a = 0 and a = 1 differ) or consumes it. Otherwise it completes using the a = 0 entry. A stuff bit at the end of a frame is therefore sent without waiting for more data.
- `jmp !osre` is also true while a TX step is pending, meaning both entries for the current state have `ADV` = 0. A loop on `!osre` therefore flushes trailing stuff bits.
- The CRC unit (source OUT) sees the data bit `a`, and only when `ADV` is 1. A CRC over a stuffed or line coded stream is therefore the CRC of the data.

**RX (MODE 2), on every 1 bit IN.** `a` is the input bit. If `ADV` is 1 the IN shifts in `OUT` (instead of `a`) and autopush works as in v1. If `ADV` is 0 the ISR, its count and the FIFO are untouched and the IN never stalls. The CRC unit (source IN) sees `OUT`, only when `ADV` is 1.

**WATCH (MODE 3), on every tick of the SM's clock divider.** `a` is pin `PIN_A`. The step runs whether the SM program is running, stalled or in a delay, so the automaton watches two pins in parallel with the program. `OUT` and `ADV` are ignored.

In TX and RX modes the automaton only steps when an instruction commits. 1 bit IN and OUT in other modes, and wider IN and OUT, bypass it.

**FLAG** is visible to every SM as a virtual pin: SM0 G21, SM1 G22, SM2 G23, SM3 G15. Programs use it with `wait`, `jmp pin` and `in pins`, so one SM can wait for another SM's automaton.

**`set wa, v`** (SET destination 5) sets `state = v[3:0]` and `FLAG = v[4]`. It has priority over a watch step in the same cycle. A host write to WA_STATE has priority over both.

## 2. Traps

Per SM state: ARMED, ALARM_PEND, a 16 bit stall counter, EPC and CAUSE.

- The stall counter counts SM ticks on which the current instruction tried to run and stalled. It resets to 0 when an instruction completes, on restart, on a host EXEC and when a trap is taken. It saturates at 0xFFFF.
- A trap is due when ARMED and either (`ALARM_EN` and ALARM_PEND) or (`TIMEOUT_EN`, TIMEOUT != 0 and stall count >= TIMEOUT).
- A due trap is taken on the next divider tick, unless a host EXEC is pending. Taking it means no instruction runs that cycle: there are no side effects and no side-set. Then PC = ALARM_VEC (alarm, which has priority) or TIMEOUT_VEC, EPC = the old PC, CAUSE = 1 (alarm) or 2 (timeout) and ARMED = 0. ALARM_PEND is cleared if the cause was the alarm. A delay in progress, a pending EXEC instruction and an armed `irq wait` are cancelled. IRQ flags are not changed.
- **`set trap, v`** (SET destination 6) sets ARMED = v[0], and clears ALARM_PEND if v[1] is set. Handlers usually end with `set trap, 3`, which re-arms and discards stale alarms.
- An alarm that arrives while disarmed stays pending, and traps as soon as the SM is re-armed with v[1] = 0.

## 3. Program writes

**`mov prog, src`** (MOV with op 3 and destination 0; the other op 3 encodings behave like op 0) queues a write of `src[15:0]` to program memory address `X[5:0]`, then increments X. Each SM has a one entry write buffer, and the instruction stalls while the buffer is full. Each cycle one buffered write drains into program memory: a host INSTR_DATA write has priority, then the lowest numbered SM. A write is visible to instruction fetch two cycles after the `mov` at the earliest.

## 4. Seeded chaos

Each SM has a 32 bit xorshift generator (`r ^= r << 13; r ^= r >> 17; r ^= r << 5`). It advances once in any cycle in which it is used, and every use in that cycle sees the same value. Draws are therefore numbered by use, not by time, so a run replays exactly from its seed. A host write sets the seed, and a seed of 0 is stored as 1. The uses are:

1. **`in rnd, n`** (IN source 5) reads the generator. It counts as a use when the IN completes.
2. **Flip TX** (`FLIP_TX`): every completed 1 bit OUT to PINS or PINDIRS inverts the bit it drives when `r[7:0] < FLIP_P`, after the automaton. The CRC still sees the data.
3. **Flip RX** (`FLIP_RX`): every completed 1 bit `in pins` inverts the sampled bit when `r[7:0] < FLIP_P`, before the automaton and the CRC.
4. **Jitter** (`JITTER_MASK` != 0): every divider reload adds `r[7:0] & JITTER_MASK` system clocks to the next tick.

## Registers

Extension block of SM n at `0x50 + 8n`.

| Off | Name | Access | Fields |
|---|---|---|---|
| 0 | WA_CTRL | RW | [1:0] MODE (0 off, 1 TX, 2 RX, 3 WATCH), [6:2] PIN_A, [11:7] PIN_B, [14:12] ALARM_IRQ, [15] ALARM_IRQ_EN |
| 1 | WA_TABLE | W | entries 4p to 4p+3 in bytes 0 to 3, where p is WA_PTR; then WA_PTR increments |
| 2 | WA_PTR | RW | [3:0] |
| 3 | WA_STATE | RW | [3:0] state, [4] FLAG |
| 4 | TRAP_CTRL | RW | [4:0] ALARM_VEC, [9:5] TIMEOUT_VEC, [10] ALARM_EN, [11] TIMEOUT_EN, [31:16] TIMEOUT (SM ticks) |
| 5 | TRAP_STAT | RW | R: [4:0] EPC, [6:5] CAUSE, [7] ARMED, [8] ALARM_PEND, [31:16] stall count. W: ARMED = [7], [8] = 1 clears ALARM_PEND |
| 6 | CHAOS | RW | [7:0] FLIP_P, [15:8] JITTER_MASK, [16] FLIP_TX, [17] FLIP_RX |
| 7 | RNG | RW | generator state; a write seeds it |

CAPS[15:8] = 0x0F reports the four extensions.

## Instruction encodings

All four use encodings that are reserved in the RP2040 PIO instruction set.

| Syntax | Encoding |
|---|---|
| `in rnd, n` | IN source 5 |
| `set wa, v` | SET destination 5 |
| `set trap, v` | SET destination 6 |
| `mov prog, src` | MOV op 3, destination 0 |
