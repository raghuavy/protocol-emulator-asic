<!---
This file is used to generate your project datasheet.
-->

## How it works

Polyglot is a reprogrammable protocol emulator. Two programmable state machines (SMs) share a 64 instruction program memory and a 32 pin virtual GPIO space. The RTL scales to four SMs with a parameter; this chip is built with two so it routes comfortably. Each SM runs a tiny program that toggles and samples pins with cycle exact timing, so UART, SPI, I2C and protocols that did not exist when the chip was made are all just programs.

The instruction set follows the RP2040 PIO (JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET, with side-set and delays). Polyglot adds three things on top.

1. A programmable CRC unit per SM (1 to 32 bits, any polynomial, either bit order) that computes the CRC of the bits the SM sends or receives, with no extra instructions.
2. FIFO chaining, so one SM's received data feeds another SM's transmitter directly. A UART to SPI bridge runs with no host traffic.
3. Internal link lines G24 to G31, so SMs can talk to each other on chip, and relocatable programs through a per SM program base.

Version 2 adds four extensions, all in encodings the RP2040 leaves reserved.

1. A wire automaton per SM. A 16 state table sits between the shift registers and the pin and does bit stuffing, NRZI, Manchester and similar line codes in hardware, or watches two pins for events such as I2C START and STOP. sw/pgfst.py compiles tables from a description and sw/pgproof.py proves each built in table decodes what it encodes.
2. Traps. An automaton alarm or a stall timeout sends the SM to a handler, so a program recovers from bus errors and hung peers on its own.
3. Program writes. `mov prog` lets an SM write program memory, so the chip can load new protocols over any interface it already speaks.
4. Seeded chaos. A per SM random generator flips line bits or jitters timing, reproducibly from a seed, for fault injection.

To check that the design handles protocols it was not built for, the RTL was frozen and six protocols were then drawn at random from a list of sixteen: SPI target, PS/2, RS-485 with driver enable, HDLC, S/PDIF and SWD. All six run as programs with no hardware change.

A host (the RP2040/RP2350 on the demo board) loads programs and moves data over a simple SPI port. The full architecture and register map are in docs/architecture.md in the project repository.

## How to test

1. Connect the host SPI port. ui_in[0] is SCK, ui_in[1] is CS_N, ui_in[2] is MOSI and uo_out[7] is MISO. Use SPI mode 0 at no more than one eighth of the chip clock.
2. Read register 0x00. It returns 0x50474C54 ("PGLT").
3. Use sw/polyglot.py and sw/pgasm.py from the repository to assemble a program (for example uart_tx in sw/programs/protocols.pg), load it, configure the SM pins and enable it.
4. For a UART test, put the TX line on uo_out[3] (G11), push bytes to the SM's TX FIFO, and watch them on a USB serial adapter.
5. For the v2 features, wire uo_out[0] to ui_in[3] and run the CAN example in sw/programs/v2.pg. SM0 sends stuffed CAN frames with CRC-15 and SM1 receives and checks them, the same setup as test/test_v2.py.

## External hardware

None required. Optional: a USB serial adapter for UART, any SPI or I2C device (with pull-up resistors on SDA and SCL for I2C), or a logic analyzer on the PMOD headers.
