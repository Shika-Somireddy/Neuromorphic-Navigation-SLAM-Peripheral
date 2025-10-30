# SPDX-FileCopyrightText: © 2025 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from tqv import TinyQV

PERIPHERAL_NUM = 13

@cocotb.test()
async def test_neuro_nav_slam(dut):
    dut._log.info("Starting neuromorphic SLAM test")

    # 10 MHz clock
    clock = Clock(dut.clk, 100, units="ns")
    cocotb.start_soon(clock.start())

    tqv = TinyQV(dut, PERIPHERAL_NUM)

    # Reset
    await tqv.reset()

    # === Test 1: Move East ===
    spike_east = 0x00000020  # dir=00, weight=0x20
    await tqv.write_word_reg(0, spike_east)

    # Enable movement
    await tqv.write_word_reg(4, 0x00000001)

    await ClockCycles(dut.clk, 3)

    pos = await tqv.read_word_reg(8)
    # Expected: pos_x=0x20, pos_y=0x0
    assert pos == 0x00000020, f"Expected 0x20, got {hex(pos)}"

    # Check uo_out (low nibbles): {0, 0}
    assert dut.uo_out.value == 0x00, f"Expected uo_out=0x00, got {hex(dut.uo_out.value)}"

    # === Test 2: Move North ===
    spike_north = (1 << 16) | 0x0030  # dir=01, weight=0x30
    await tqv.write_word_reg(0, spike_north)
    await ClockCycles(dut.clk, 3)

    pos = await tqv.read_word_reg(8)
    # Expected: pos_x=0x20, pos_y=0x30 → {0x30, 0x20}
    assert pos == 0x00300020, f"Expected pos_y=0x30, pos_x=0x20, got {hex(pos)}"

    # Check uo_out: {pos_y[3:0]=0, pos_x[3:0]=0}
    assert dut.uo_out.value == 0x00, f"Expected uo_out=0x00, got {hex(dut.uo_out.value)}"

    # === Test 3: Trigger interrupt ===
    spike_big = (0 << 16) | 0xFFFF  # move east by 0xFFFF
    await tqv.write_word_reg(0, spike_big)
    await ClockCycles(dut.clk, 3)

    assert await tqv.is_interrupt_asserted(), "Interrupt should be asserted"

    # === Test 4: Clear interrupt ===
    await tqv.write_word_reg(0x10, 0x00000001)  # must be word write
    await ClockCycles(dut.clk, 2)

    assert not await tqv.is_interrupt_asserted(), "Interrupt should be cleared"

    dut._log.info("Neuromorphic SLAM test completed successfully")
