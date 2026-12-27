# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
The tests that the gate level simulation of the build runs: the short ones. The
long ones run on the RTL.
"""

from test import (test_host_registers, test_forced_exec_pins, test_uart_tx_fractional, test_uart_rx,  # noqa: F401
                  test_spi_controller, test_i2c_controller, test_crc_unit, test_crc_on_uart_tx,
                  test_bridge_uart_to_spi, test_ws2812, test_manchester, test_fifo_join, test_irq_handshake,
                  test_link_loopback_relocated)
from test_v2 import test_v2_registers, test_can_stuffing_and_crc_on_chip  # noqa: F401
