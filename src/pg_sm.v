/*
 * Copyright (c) 2026 Avyukt Raghuvanshi
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polyglot: one programmable I/O state machine.
 *
 * Runs a PIO style instruction set (see docs/architecture.md), with a
 * fractional clock divider, side-set, delays, autopush/autopull and a
 * bit serial CRC unit that snoops 1 bit IN or OUT operations.
 *
 * All outputs that cause side effects elsewhere (pin writes, FIFO push/pop,
 * IRQ set/clear) are combinational and only asserted in a cycle where an
 * instruction executes. The top level commits them on the next clock edge.
 */

`default_nettype none

module pg_sm #(
    parameter [1:0] SM_ID = 2'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        enable,
    input  wire        restart,
    input  wire        clkdiv_restart,

    // CLKDIV
    input  wire [15:0] div_int,
    input  wire [7:0]  div_frac,
    // EXECCTRL
    input  wire        side_en,
    input  wire        side_pindir,
    input  wire [4:0]  jmp_pin,
    input  wire [4:0]  wrap_top,
    input  wire [4:0]  wrap_bottom,
    input  wire        status_sel,
    input  wire [3:0]  status_n,
    // SHIFTCTRL
    input  wire [4:0]  pull_thresh,
    input  wire [4:0]  push_thresh,
    input  wire        out_shiftdir,
    input  wire        in_shiftdir,
    input  wire        autopull,
    input  wire        autopush,
    // PINCTRL
    input  wire [2:0]  sideset_count,
    input  wire [2:0]  set_count,
    input  wire [5:0]  out_count,
    input  wire [4:0]  in_base,
    input  wire [4:0]  sideset_base,
    input  wire [4:0]  set_base,
    input  wire [4:0]  out_base,
    // CRC unit
    input  wire        crc_en,
    input  wire        crc_src,      // 0 = OUT bits, 1 = IN bits
    input  wire        crc_dir,      // 0 = MSB first (left shift), 1 = LSB first (right shift)
    input  wire [4:0]  crc_width_m1,
    input  wire [31:0] crc_poly,
    input  wire        host_crc_wr,
    input  wire [31:0] host_crc_wdata,
    output reg  [31:0] crc_val,

    // Program memory
    output reg  [4:0]  pc,
    input  wire [15:0] fetched_instr,
    input  wire        host_exec,
    input  wire [15:0] host_exec_instr,

    // Pins (absolute G0..G31)
    input  wire [31:0] pins_in,
    output wire [31:0] out_mask,
    output wire [31:0] out_val,
    output wire [31:0] dir_mask,
    output wire [31:0] dir_val,

    // TX FIFO (towards the SM)
    input  wire        tx_empty,
    input  wire [31:0] tx_data,
    input  wire [3:0]  tx_level,
    output wire        tx_pop,
    // RX FIFO (from the SM)
    input  wire        rx_full,
    input  wire [3:0]  rx_level,
    output wire        rx_push,
    output wire [31:0] rx_data,

    // Shared IRQ flags
    input  wire [7:0]  irq_flags,
    output wire [7:0]  irq_set,
    output wire [7:0]  irq_clr,

    output reg         stalled,
    output wire [31:0] x_out,
    output wire [31:0] y_out
);

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  function [31:0] rotl32;
    input [31:0] v;
    input [4:0]  s;
    begin
      rotl32 = (v << s) | (v >> (6'd32 - {1'b0, s}));
    end
  endfunction

  function [31:0] rotr32;
    input [31:0] v;
    input [4:0]  s;
    begin
      rotr32 = (v >> s) | (v << (6'd32 - {1'b0, s}));
    end
  endfunction

  // Mask with the low n bits set, n in 0..32
  function [31:0] lowmask;
    input [5:0] n;
    begin
      lowmask = (n >= 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << n) - 32'd1);
    end
  endfunction

  function [31:0] bitrev32;
    input [31:0] v;
    integer i;
    begin
      for (i = 0; i < 32; i = i + 1) bitrev32[i] = v[31-i];
    end
  endfunction

  function [5:0] sat32;
    input [6:0] v;
    begin
      sat32 = (v > 7'd32) ? 6'd32 : v[5:0];
    end
  endfunction

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  reg [31:0] x, y, isr, osr;
  reg [5:0]  isr_cnt, osr_cnt;
  reg [4:0]  delay_cnt;
  reg        exec_valid;
  reg        exec_from_host;
  reg [15:0] exec_instr;
  reg        irq_armed;
  reg [16:0] div_cnt;
  reg [7:0]  frac_acc;

  assign x_out = x;
  assign y_out = y;

  // ---------------------------------------------------------------------------
  // Clock divider: one tick every (INT + FRAC/256) system clocks on average
  // ---------------------------------------------------------------------------
  wire [16:0] div_reload = (div_int == 16'd0) ? 17'h10000 : {1'b0, div_int};
  wire [8:0]  frac_sum   = {1'b0, frac_acc} + {1'b0, div_frac};
  wire        tick       = enable && (div_cnt <= 17'd1);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      div_cnt  <= 17'd1;
      frac_acc <= 8'd0;
    end else if (clkdiv_restart || !enable) begin
      div_cnt  <= 17'd1;
      frac_acc <= 8'd0;
    end else if (tick) begin
      div_cnt  <= div_reload + {16'd0, frac_sum[8]};
      frac_acc <= frac_sum[7:0];
    end else begin
      div_cnt  <= div_cnt - 17'd1;
    end
  end

  // ---------------------------------------------------------------------------
  // Step control
  // ---------------------------------------------------------------------------
  wire host_step = exec_valid && exec_from_host;
  wire step      = host_step || tick;
  wire in_delay  = (delay_cnt != 5'd0) && !host_step;
  // Host exec and restart take over the cycle, so nothing executes then.
  wire run       = step && !in_delay && !host_exec && !restart;

  wire [15:0] cur = exec_valid ? exec_instr : fetched_instr;
  wire [2:0]  op  = cur[15:13];
  wire [4:0]  dsf = cur[12:8];
  wire [7:0]  arg = cur[7:0];

  // Bit count field of IN/OUT: 0 means 32
  wire [5:0] nbits = (arg[4:0] == 5'd0) ? 6'd32 : {1'b0, arg[4:0]};

  wire [5:0] pull_thr = (pull_thresh == 5'd0) ? 6'd32 : {1'b0, pull_thresh};
  wire [5:0] push_thr = (push_thresh == 5'd0) ? 6'd32 : {1'b0, push_thresh};

  // ---------------------------------------------------------------------------
  // Side-set / delay field decode
  // ---------------------------------------------------------------------------
  wire [2:0] ssc        = (sideset_count > 3'd5) ? 3'd5 : sideset_count;
  wire [4:0] sfield     = dsf >> (3'd5 - ssc);
  wire [4:0] delay_mask = 5'h1F >> ssc;
  wire [4:0] delay_val  = dsf & delay_mask;
  wire       ss_has_en  = side_en && (ssc != 3'd0);
  wire [2:0] ss_nbits   = ss_has_en ? (ssc - 3'd1) : ssc;
  wire [4:0] ss_en_shift = sfield >> (ssc - 3'd1);
  wire       ss_enable  = ss_has_en ? ss_en_shift[0] : (ssc != 3'd0);
  wire [31:0] ss_lmask  = lowmask({3'd0, ss_nbits});
  wire [31:0] ss_mask   = rotl32(ss_lmask, sideset_base);
  wire [31:0] ss_val    = rotl32({27'd0, sfield} & ss_lmask, sideset_base);

  // ---------------------------------------------------------------------------
  // Common operand sources
  // ---------------------------------------------------------------------------
  wire [31:0] pins_rot = rotr32(pins_in, in_base);
  wire [3:0]  stat_lvl = status_sel ? rx_level : tx_level;
  wire [31:0] status_v = (stat_lvl < status_n) ? 32'hFFFF_FFFF : 32'd0;

  wire [2:0]  irq_idx  = arg[4] ? {arg[2], arg[1:0] + SM_ID} : arg[2:0];

  wire [31:0] out_lmask = lowmask(out_count);
  wire [31:0] set_lmask = lowmask({3'd0, set_count});

  // ---------------------------------------------------------------------------
  // Execute (combinational)
  // ---------------------------------------------------------------------------
  reg [31:0] n_x, n_y, n_isr, n_osr;
  reg [5:0]  n_isr_cnt, n_osr_cnt;
  reg        jump;
  reg [4:0]  jump_target;
  reg        stall;
  reg [31:0] c_out_mask, c_out_val, c_dir_mask, c_dir_val;
  reg        c_tx_pop, c_rx_push;
  reg [31:0] c_rx_data;
  reg [7:0]  c_irq_set, c_irq_clr;
  reg        new_exec;
  reg [15:0] new_exec_instr;
  reg        n_irq_armed;
  reg        crc_bit_valid, crc_bit_is_in, crc_bit;
  reg        crc_wr_sm;
  reg [31:0] crc_wdata_sm;

  // temporaries
  reg [31:0] src_v, shifted, dout, src_osr;
  reg [5:0]  src_cnt;
  reg [6:0]  cnt_sum;
  reg        cond;

  always @* begin
    n_x = x; n_y = y; n_isr = isr; n_osr = osr;
    n_isr_cnt = isr_cnt; n_osr_cnt = osr_cnt;
    jump = 1'b0; jump_target = 5'd0;
    stall = 1'b0;
    c_out_mask = 32'd0; c_out_val = 32'd0;
    c_dir_mask = 32'd0; c_dir_val = 32'd0;
    c_tx_pop = 1'b0; c_rx_push = 1'b0; c_rx_data = isr;
    c_irq_set = 8'd0; c_irq_clr = 8'd0;
    new_exec = 1'b0; new_exec_instr = 16'd0;
    n_irq_armed = irq_armed;
    crc_bit_valid = 1'b0; crc_bit_is_in = 1'b0; crc_bit = 1'b0;
    crc_wr_sm = 1'b0; crc_wdata_sm = 32'd0;
    src_v = 32'd0; shifted = 32'd0; dout = 32'd0; src_osr = osr;
    src_cnt = osr_cnt; cnt_sum = 7'd0; cond = 1'b0;

    case (op)
      // ---------------------------------------------------------------- JMP
      3'b000: begin
        case (arg[7:5])
          3'd0: cond = 1'b1;
          3'd1: cond = (x == 32'd0);
          3'd2: begin cond = (x != 32'd0); n_x = x - 32'd1; end
          3'd3: cond = (y == 32'd0);
          3'd4: begin cond = (y != 32'd0); n_y = y - 32'd1; end
          3'd5: cond = (x != y);
          3'd6: cond = pins_in[jmp_pin];
          default: cond = (osr_cnt < pull_thr);
        endcase
        jump = cond;
        jump_target = arg[4:0];
      end

      // --------------------------------------------------------------- WAIT
      3'b001: begin
        case (arg[6:5])
          2'd0: cond = pins_in[arg[4:0]];
          2'd1: cond = pins_in[in_base + arg[4:0]];
          2'd2: cond = irq_flags[irq_idx];
          default: cond = arg[7];
        endcase
        stall = (cond != arg[7]);
        if (arg[6:5] == 2'd2 && arg[7] && !stall)
          c_irq_clr[irq_idx] = 1'b1;
      end

      // ----------------------------------------------------------------- IN
      3'b010: begin
        case (arg[7:5])
          3'd0: src_v = pins_rot;
          3'd1: src_v = x;
          3'd2: src_v = y;
          3'd4: src_v = crc_val;
          3'd6: src_v = isr;
          3'd7: src_v = osr;
          default: src_v = 32'd0;
        endcase
        if (nbits == 6'd32)
          shifted = src_v;
        else if (in_shiftdir)
          shifted = (isr >> nbits) | (src_v << (6'd32 - nbits));
        else
          shifted = (isr << nbits) | (src_v & lowmask(nbits));
        cnt_sum = {1'b0, isr_cnt} + {1'b0, nbits};
        if (autopush && (sat32(cnt_sum) >= push_thr)) begin
          if (rx_full) begin
            stall = 1'b1;
          end else begin
            c_rx_push = 1'b1;
            c_rx_data = shifted;
            n_isr     = 32'd0;
            n_isr_cnt = 6'd0;
          end
        end else begin
          n_isr     = shifted;
          n_isr_cnt = sat32(cnt_sum);
        end
        crc_bit_valid = (nbits == 6'd1);
        crc_bit_is_in = 1'b1;
        crc_bit       = src_v[0];
      end

      // ---------------------------------------------------------------- OUT
      3'b011: begin
        if (autopull && (osr_cnt >= pull_thr)) begin
          if (tx_empty) begin
            stall = 1'b1;
          end else begin
            src_osr  = tx_data;
            src_cnt  = 6'd0;
            c_tx_pop = 1'b1;
          end
        end
        if (nbits == 6'd32) begin
          dout  = src_osr;
          n_osr = 32'd0;
        end else if (out_shiftdir) begin
          dout  = src_osr & lowmask(nbits);
          n_osr = src_osr >> nbits;
        end else begin
          dout  = src_osr >> (6'd32 - nbits);
          n_osr = src_osr << nbits;
        end
        cnt_sum   = {1'b0, src_cnt} + {1'b0, nbits};
        n_osr_cnt = sat32(cnt_sum);
        case (arg[7:5])
          3'd0: begin
            c_out_mask = rotl32(out_lmask, out_base);
            c_out_val  = rotl32(dout & out_lmask, out_base);
          end
          3'd1: n_x = dout;
          3'd2: n_y = dout;
          3'd4: begin
            c_dir_mask = rotl32(out_lmask, out_base);
            c_dir_val  = rotl32(dout & out_lmask, out_base);
          end
          3'd5: begin jump = 1'b1; jump_target = dout[4:0]; end
          3'd6: begin n_isr = dout; n_isr_cnt = nbits; end
          3'd7: begin new_exec = 1'b1; new_exec_instr = dout[15:0]; end
          default: ;
        endcase
        crc_bit_valid = (nbits == 6'd1);
        crc_bit_is_in = 1'b0;
        crc_bit       = dout[0];
      end

      // ---------------------------------------------------------- PUSH/PULL
      3'b100: begin
        if (!arg[7]) begin
          // PUSH
          if (arg[6] && (isr_cnt < push_thr)) begin
            // IfFull and not full yet: no-op
          end else if (rx_full) begin
            if (arg[5]) stall = 1'b1;
            else begin n_isr = 32'd0; n_isr_cnt = 6'd0; end
          end else begin
            c_rx_push = 1'b1;
            c_rx_data = isr;
            n_isr     = 32'd0;
            n_isr_cnt = 6'd0;
          end
        end else begin
          // PULL
          if (arg[6] && (osr_cnt < pull_thr)) begin
            // IfEmpty and not empty yet: no-op
          end else if (tx_empty) begin
            if (arg[5]) stall = 1'b1;
            else begin n_osr = x; n_osr_cnt = 6'd0; end
          end else begin
            c_tx_pop  = 1'b1;
            n_osr     = tx_data;
            n_osr_cnt = 6'd0;
          end
        end
      end

      // ---------------------------------------------------------------- MOV
      3'b101: begin
        case (arg[2:0])
          3'd0: src_v = pins_rot;
          3'd1: src_v = x;
          3'd2: src_v = y;
          3'd4: src_v = crc_val;
          3'd5: src_v = status_v;
          3'd6: src_v = isr;
          3'd7: src_v = osr;
          default: src_v = 32'd0;
        endcase
        case (arg[4:3])
          2'd1:    dout = ~src_v;
          2'd2:    dout = bitrev32(src_v);
          default: dout = src_v;
        endcase
        case (arg[7:5])
          3'd0: begin
            c_out_mask = rotl32(out_lmask, out_base);
            c_out_val  = rotl32(dout & out_lmask, out_base);
          end
          3'd1: n_x = dout;
          3'd2: n_y = dout;
          3'd3: begin crc_wr_sm = 1'b1; crc_wdata_sm = dout; end
          3'd4: begin new_exec = 1'b1; new_exec_instr = dout[15:0]; end
          3'd5: begin jump = 1'b1; jump_target = dout[4:0]; end
          3'd6: begin n_isr = dout; n_isr_cnt = 6'd0; end
          default: begin n_osr = dout; n_osr_cnt = 6'd0; end
        endcase
      end

      // ---------------------------------------------------------------- IRQ
      3'b110: begin
        if (arg[6]) begin
          c_irq_clr[irq_idx] = 1'b1;
        end else if (arg[5]) begin
          if (!irq_armed) begin
            c_irq_set[irq_idx] = 1'b1;
            n_irq_armed = 1'b1;
            stall = 1'b1;
          end else if (irq_flags[irq_idx]) begin
            stall = 1'b1;
          end else begin
            n_irq_armed = 1'b0;
          end
        end else begin
          c_irq_set[irq_idx] = 1'b1;
        end
      end

      // ---------------------------------------------------------------- SET
      default: begin
        case (arg[7:5])
          3'd0: begin
            c_out_mask = rotl32(set_lmask, set_base);
            c_out_val  = rotl32({27'd0, arg[4:0]} & set_lmask, set_base);
          end
          3'd1: n_x = {27'd0, arg[4:0]};
          3'd2: n_y = {27'd0, arg[4:0]};
          3'd4: begin
            c_dir_mask = rotl32(set_lmask, set_base);
            c_dir_val  = rotl32({27'd0, arg[4:0]} & set_lmask, set_base);
          end
          default: ;
        endcase
      end
    endcase
  end

  // ---------------------------------------------------------------------------
  // Side effects visible to the top level
  // ---------------------------------------------------------------------------
  wire commit   = run && !stall;
  wire apply_ss = run && ss_enable;

  // Side-set has priority over OUT/SET/MOV for the same pins.
  wire [31:0] ex_out_mask = commit ? c_out_mask : 32'd0;
  wire [31:0] ex_dir_mask = commit ? c_dir_mask : 32'd0;
  wire        ss_to_out   = apply_ss && !side_pindir;
  wire        ss_to_dir   = apply_ss && side_pindir;

  assign out_mask = ex_out_mask | (ss_to_out ? ss_mask : 32'd0);
  assign out_val  = ss_to_out ? ((c_out_val & ~ss_mask) | ss_val) : c_out_val;
  assign dir_mask = ex_dir_mask | (ss_to_dir ? ss_mask : 32'd0);
  assign dir_val  = ss_to_dir ? ((c_dir_val & ~ss_mask) | ss_val) : c_dir_val;

  assign tx_pop  = commit && c_tx_pop;
  assign rx_push = commit && c_rx_push;
  assign rx_data = c_rx_data;
  assign irq_set = run ? c_irq_set : 8'd0;   // IRQ wait sets the flag while stalling
  assign irq_clr = commit ? c_irq_clr : 8'd0;

  // ---------------------------------------------------------------------------
  // CRC unit
  // ---------------------------------------------------------------------------
  wire [31:0] crc_wmask = 32'hFFFF_FFFF >> (5'd31 - crc_width_m1);
  wire [31:0] crc_top_v = crc_val >> crc_width_m1;
  wire        crc_fb_r  = crc_val[0] ^ crc_bit;
  wire        crc_fb_l  = crc_top_v[0] ^ crc_bit;
  wire [31:0] crc_next_r = (crc_val >> 1) ^ (crc_fb_r ? crc_poly : 32'd0);
  wire [31:0] crc_next_l = ((crc_val << 1) ^ (crc_fb_l ? crc_poly : 32'd0)) & crc_wmask;
  wire        crc_update = commit && crc_en && crc_bit_valid && (crc_bit_is_in == crc_src);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      crc_val <= 32'd0;
    else if (commit && crc_wr_sm)
      crc_val <= crc_wdata_sm;
    else if (host_crc_wr)
      crc_val <= host_crc_wdata;
    else if (crc_update)
      crc_val <= crc_dir ? crc_next_r : crc_next_l;
  end

  // ---------------------------------------------------------------------------
  // Sequential state update
  // ---------------------------------------------------------------------------
  wire [4:0] pc_next = jump ? jump_target :
                       exec_valid ? pc :
                       (pc == wrap_top) ? wrap_bottom : (pc + 5'd1);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc             <= 5'd0;
      x              <= 32'd0;
      y              <= 32'd0;
      isr            <= 32'd0;
      osr            <= 32'd0;
      isr_cnt        <= 6'd0;
      osr_cnt        <= 6'd32;
      delay_cnt      <= 5'd0;
      exec_valid     <= 1'b0;
      exec_from_host <= 1'b0;
      exec_instr     <= 16'd0;
      irq_armed      <= 1'b0;
      stalled        <= 1'b0;
    end else if (host_exec) begin
      exec_valid     <= 1'b1;
      exec_from_host <= 1'b1;
      exec_instr     <= host_exec_instr;
      irq_armed      <= 1'b0;
    end else if (restart) begin
      isr        <= 32'd0;
      osr        <= 32'd0;
      isr_cnt    <= 6'd0;
      osr_cnt    <= 6'd32;
      delay_cnt  <= 5'd0;
      exec_valid <= 1'b0;
      irq_armed  <= 1'b0;
      stalled    <= 1'b0;
    end else if (run) begin
      irq_armed <= n_irq_armed;
      stalled   <= stall;
      if (!stall) begin
        x         <= n_x;
        y         <= n_y;
        isr       <= n_isr;
        isr_cnt   <= n_isr_cnt;
        osr       <= n_osr;
        osr_cnt   <= n_osr_cnt;
        pc        <= pc_next;
        delay_cnt <= host_step ? 5'd0 : delay_val;
        if (new_exec) begin
          exec_valid     <= 1'b1;
          exec_from_host <= 1'b0;
          exec_instr     <= new_exec_instr;
        end else begin
          exec_valid     <= 1'b0;
          exec_from_host <= 1'b0;
        end
      end
    end else if (tick && in_delay) begin
      delay_cnt <= delay_cnt - 5'd1;
    end
  end

  wire _unused_sm = &{1'b0, ss_en_shift[4:1], crc_top_v[31:1]};

endmodule
