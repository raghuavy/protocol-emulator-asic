<!---
This file is used to generate your project datasheet.
-->

## How it works

Polyglot is a reprogrammable protocol emulator. Two programmable state machines (SMs) share a 64 instruction program memory and a 32 pin virtual GPIO space. The RTL scales to four SMs with a parameter; this chip is built with two so it routes comfortably. Each SM runs a tiny program that toggles and samples pins with cycle exact timing, so UART, SPI, I2C and protocols that did not exist when the chip was made are all just programs.

The instruction set follows the RP2040 PIO (JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET, with side-set and delays). Polyglot adds three things on top.

1. A programmable CRC unit per SM (1 to 32 bits, any polynomial, either bit order) that computes the CRC of the bits the SM sends or receives, with no extra instructions.
2. FIFO chaining, so one SM's received data feeds another SM's transmitter directly. A UART to SPI bridge runs with no host traffic.
3. Internal link lines G24 to G31, so SMs can talk to each other on chip, and relocatable programs through a per SM program base.

A host (the RP2040/RP2350 on the demo board) loads programs and moves data over a simple SPI port. The full architecture and register map are in docs/architecture.md in the project repository.

## How to test

1. Connect the host SPI port. ui_in[0] is SCK, ui_in[1] is CS_N, ui_in[2] is MOSI and uo_out[7] is MISO. Use SPI mode 0 at no more than one eighth of the chip clock.
2. Read register 0x00. It returns 0x50474C54 ("PGLT").
3. Use sw/polyglot.py and sw/pgasm.py from the repository to assemble a program (for example uart_tx in sw/programs/protocols.pg), load it, configure the SM pins and enable it.
4. For a UART test, put the TX line on uo_out[3] (G11), push bytes to the SM's TX FIFO, and watch them on a USB serial adapter.

## External hardware

None required. Optional: a USB serial adapter for UART, any SPI or I2C device (with pull-up resistors on SDA and SCL for I2C), or a logic analyzer on the PMOD headers.
