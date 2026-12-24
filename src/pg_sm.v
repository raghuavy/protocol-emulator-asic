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
 * Version 2 adds the wire automaton, traps, program writes and seeded
 * chaos, specified in docs/extensions.md.
 *
 * Version 3 options (docs/v3.md), each off unless its parameter is 1, and
 * then gone from the netlist:
 *   F_CDR    clock recovery: a phase tracker that strobes at mid bit and
 *            restarts on every edge of one pin; `wait 1 cdr` waits for it
 *   F_CRCSW  a second CRC configuration; `set crc, v` switches between them
 *   F_IDLE   an OUT PINS that stalls for data drives the idle level at once
 *   (the frame buffer option only adds `set buf, v`, decoded here and acted
 *   on at the top level)
 *
 * All outputs that cause side effects elsewhere (pin writes, FIFO push/pop,
 * IRQ set/clear) are combinational and only asserted in a cycle where an
 * instruction executes. The top level commits them on the next clock edge.
 */

`default_nettype none

module pg_sm #(
    parameter [1:0] SM_ID = 2'd0,
    parameter integer F_CDR   = 0,
    parameter integer F_CRCSW = 0,
    parameter integer F_IDLE  = 0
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
    output wire [31:0] y_out,

    // Wire automaton (docs/extensions.md section 1)
    input  wire [1:0]  wa_mode,      // 0 off, 1 TX, 2 RX, 3 WATCH
    input  wire [4:0]  wa_pin_a,
    input  wire [4:0]  wa_pin_b,
    input  wire [2:0]  wa_irq,
    input  wire        wa_irq_en,
    input  wire [511:0] wa_table,    // entry k at [8k+7:8k], k = {state, a, b}
    input  wire        host_wa_wr,
    input  wire [4:0]  host_wa_wdata,
    output reg  [3:0]  wa_state,
    output reg         wa_flag,

    // Traps (section 2)
    input  wire [4:0]  trap_avec,
    input  wire [4:0]  trap_tvec,
    input  wire        trap_aen,
    input  wire        trap_ten,
    input  wire [15:0] trap_to,
    input  wire        host_trap_wr,
    input  wire        host_trap_arm,
    input  wire        host_trap_clrpend,
    output reg         armed,
    output reg         alarm_pend,
    output reg  [15:0] stall_cnt,
    output reg  [4:0]  epc,
    output reg  [1:0]  cause,

    // Program writes (section 3)
    output reg         pwv,
    output reg  [5:0]  pwa,
    output reg  [15:0] pwd,
    input  wire        pw_ack,

    // Seeded chaos (section 4)
    input  wire [7:0]  flip_p,
    input  wire [7:0]  jit_mask,
    input  wire        flip_tx,
    input  wire        flip_rx,
    input  wire        host_rng_wr,
    input  wire [31:0] host_rng_wdata,
    output reg  [31:0] rng,

    // v3: clock recovery
    input  wire        cdr_en,
    input  wire [4:0]  cdr_pin,
    input  wire [23:0] cdr_period,   // system clocks per bit, 16.8 fixed point
    output wire        cdr_rdy,
    // v3: second CRC configuration
    input  wire [31:0] crc1_poly,
    input  wire        crc1_en,
    input  wire        crc1_src,
    input  wire        crc1_dir,
    input  wire [4:0]  crc1_width_m1,
    input  wire        host_bank_wr,
    input  wire        host_bank,
    output wire        crc_bank,
    // v3: idle level
    input  wire        idle_en,
    input  wire        idle_val,
    // v3: frame buffer command (`set buf, v`), acted on by the top level
    output wire        buf_cmd,
    output wire [1:0]  buf_arg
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
  // CRC configuration in use (v3: one of two banks)
  // ---------------------------------------------------------------------------
  reg         crc_bank_r;
  assign crc_bank = crc_bank_r;
  wire        bank1      = (F_CRCSW != 0) && crc_bank_r;
  wire        e_crc_en   = bank1 ? crc1_en       : crc_en;
  wire        e_crc_src  = bank1 ? crc1_src      : crc_src;
  wire        e_crc_dir  = bank1 ? crc1_dir      : crc_dir;
  wire [4:0]  e_crc_wm1  = bank1 ? crc1_width_m1 : crc_width_m1;
  wire [31:0] e_crc_poly = bank1 ? crc1_poly     : crc_poly;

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
      div_cnt  <= div_reload + {16'd0, frac_sum[8]} + {9'd0, rng[7:0] & jit_mask};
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

  // Traps (all inputs are registers, so this stays off the fetch path)
  wire timeout_hit = trap_ten && (trap_to != 16'd0) && (stall_cnt >= trap_to);
  wire alarm_due   = trap_aen && alarm_pend;
  wire trap_take   = tick && !host_step && !host_exec && !restart && armed &&
                     (alarm_due || timeout_hit);

  // Host exec, restart and a trap take over the cycle, so nothing executes then.
  wire run       = step && !in_delay && !host_exec && !restart && !trap_take;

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

  // ---------------------------------------------------------------------------
  // Wire automaton lookups. Both entries for the current state and pin B are
  // read from registers in parallel with instruction fetch; the data bit only
  // picks one of them late.
  // ---------------------------------------------------------------------------
  wire       wa_b       = pins_in[wa_pin_b];
  wire [7:0] wa_e0      = wa_table[8*{wa_state, 1'b0, wa_b} +: 8];
  wire [7:0] wa_e1      = wa_table[8*{wa_state, 1'b1, wa_b} +: 8];
  wire       wa_dep     = (wa_e0 != wa_e1);
  wire       wa_pending = !wa_e0[5] && !wa_e1[5];
  wire       wa_tx_mode = (wa_mode == 2'd1);
  wire       wa_rx_mode = (wa_mode == 2'd2);
  wire       watch_step = (wa_mode == 2'd3) && tick;
  wire [7:0] wa_ew      = pins_in[wa_pin_a] ? wa_e1 : wa_e0;
  wire       flip_bit   = (rng[7:0] < flip_p);
  wire       refill     = autopull && (osr_cnt >= pull_thr);


  // ---------------------------------------------------------------------------
  // Execute (combinational)
  // ---------------------------------------------------------------------------
  reg [31:0] n_x, n_y, n_isr, n_osr;
  reg [5:0]  n_isr_cnt, n_osr_cnt;
  reg        jump;
  reg [4:0]  jump_target;
  reg        stall;
  reg        pw_en, pw_dir;        // pin write from OUT/SET/MOV, to PINDIRS if pw_dir
  reg [4:0]  pw_base;
  reg [5:0]  pw_cnt;
  reg [31:0] pw_data;
  reg        c_tx_pop, c_rx_push;
  reg [31:0] c_rx_data;
  reg [7:0]  c_irq_set, c_irq_clr;
  reg        new_exec;
  reg [15:0] new_exec_instr;
  reg        n_irq_armed;
  reg        crc_bit_valid, crc_bit_is_in, crc_bit;
  reg        crc_wr_sm;
  reg [31:0] crc_wdata_sm;
  reg        wa_step;              // a TX or RX automaton step in this instruction
  reg [7:0]  wa_e;                 // the entry it uses
  reg        set_wa, set_trap;
  reg        c_pw;
  reg [15:0] c_pw_data;
  reg        rng_use_c;            // the instruction uses the generator if it commits
  reg        txa, in_bit, bit_eff;
  reg        c_cdr_take, c_idle, set_crc, set_buf;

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
    pw_en = 1'b0; pw_dir = 1'b0; pw_base = out_base; pw_cnt = out_count; pw_data = 32'd0;
    c_tx_pop = 1'b0; c_rx_push = 1'b0; c_rx_data = isr;
    c_irq_set = 8'd0; c_irq_clr = 8'd0;
    new_exec = 1'b0; new_exec_instr = 16'd0;
    n_irq_armed = irq_armed;
    crc_bit_valid = 1'b0; crc_bit_is_in = 1'b0; crc_bit = 1'b0;
    crc_wr_sm = 1'b0; crc_wdata_sm = 32'd0;
    wa_step = 1'b0; wa_e = 8'd0; set_wa = 1'b0; set_trap = 1'b0;
    c_pw = 1'b0; c_pw_data = 16'd0; rng_use_c = 1'b0;
    txa = 1'b0; in_bit = 1'b0; bit_eff = 1'b0;
    c_cdr_take = 1'b0; c_idle = 1'b0; set_crc = 1'b0; set_buf = 1'b0;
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
          default: cond = (osr_cnt < pull_thr) || (wa_tx_mode && wa_pending);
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
          // source 3: `wait 1 cdr` waits for the clock recovery strobe and
          // takes it; `wait 0 cdr` completes at once and drops a pending one
          // (v3). Without clock recovery both complete at once, as in v2.
          default: cond = arg[7] ? (((F_CDR != 0) && cdr_en) ? cdr_rdy : 1'b1) : 1'b0;
        endcase
        stall = (cond != arg[7]);
        c_cdr_take = (arg[6:5] == 2'd3);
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
          3'd5: src_v = rng;
          3'd6: src_v = isr;
          3'd7: src_v = osr;
          default: src_v = 32'd0;
        endcase
        // chaos: flip a sampled pin bit (before the automaton and the CRC)
        in_bit    = src_v[0] ^ (flip_rx && (arg[7:5] == 3'd0) && (nbits == 6'd1) && flip_bit);
        rng_use_c = (arg[7:5] == 3'd5) || (flip_rx && (arg[7:5] == 3'd0) && (nbits == 6'd1));
        // RX automaton: decode one line bit, maybe emit one data bit
        wa_step = wa_rx_mode && (nbits == 6'd1);
        wa_e    = in_bit ? wa_e1 : wa_e0;
        bit_eff = wa_step ? wa_e[4] : in_bit;
        src_v   = {src_v[31:1], bit_eff};
        if (nbits == 6'd32)
          shifted = src_v;
        else if (in_shiftdir)
          shifted = (isr >> nbits) | (src_v << (6'd32 - nbits));
        else
          shifted = (isr << nbits) | (src_v & lowmask(nbits));
        cnt_sum = {1'b0, isr_cnt} + {1'b0, nbits};
        if (wa_step && !wa_e[5]) begin
          // the automaton dropped the bit: the ISR and FIFO are untouched
        end else if (autopush && (sat32(cnt_sum) >= push_thr)) begin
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
        crc_bit_valid = (nbits == 6'd1) && (!wa_step || wa_e[5]);
        crc_bit_is_in = 1'b1;
        crc_bit       = bit_eff;
      end

      // ---------------------------------------------------------------- OUT
      3'b011: begin
        // next data bit, for the TX automaton
        txa = refill ? (!tx_empty && (out_shiftdir ? tx_data[0] : tx_data[31]))
                     : (out_shiftdir ? osr[0] : osr[31]);
        wa_step = wa_tx_mode && (nbits == 6'd1);
        wa_e    = txa ? wa_e1 : wa_e0;
        if (wa_step) begin
          // TX automaton: emit one line bit, maybe consume one data bit
          if (refill && tx_empty && (wa_dep || wa_e0[5])) begin
            stall = 1'b1;
          end else if (wa_e[5]) begin
            if (refill) begin
              src_osr  = tx_data;
              src_cnt  = 6'd0;
              c_tx_pop = 1'b1;
            end
            n_osr     = out_shiftdir ? (src_osr >> 1) : (src_osr << 1);
            n_osr_cnt = sat32({1'b0, src_cnt} + 7'd1);
          end
          dout          = {31'd0, wa_e[4]};
          crc_bit_valid = wa_e[5];
          crc_bit       = txa;
        end else begin
          if (refill) begin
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
          cnt_sum       = {1'b0, src_cnt} + {1'b0, nbits};
          n_osr_cnt     = sat32(cnt_sum);
          crc_bit_valid = (nbits == 6'd1);
          crc_bit       = dout[0];
        end
        crc_bit_is_in = 1'b0;
        // v3 idle level: OUT PINS stalled for data drives the idle level
        if ((F_IDLE != 0) && idle_en && stall && (arg[7:5] == 3'd0))
          c_idle = 1'b1;
        // chaos: flip a driven bit (after the automaton, the CRC sees the data)
        if (flip_tx && (nbits == 6'd1) && (arg[7:5] == 3'd0 || arg[7:5] == 3'd4)) begin
          dout[0]   = dout[0] ^ flip_bit;
          rng_use_c = 1'b1;
        end
        pw_data = dout;
        case (arg[7:5])
          3'd0: pw_en = 1'b1;
          3'd1: n_x = dout;
          3'd2: n_y = dout;
          3'd4: begin pw_en = 1'b1; pw_dir = 1'b1; end
          3'd5: begin jump = 1'b1; jump_target = dout[4:0]; end
          3'd6: begin n_isr = dout; n_isr_cnt = nbits; end
          3'd7: begin new_exec = 1'b1; new_exec_instr = dout[15:0]; end
          default: ;
        endcase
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
        pw_data = dout;
        case (arg[7:5])
          3'd0: begin
            if (arg[4:3] == 2'd3) begin
              // mov prog, src: queue a program memory write at X, then X++
              if (pwv) begin
                stall = 1'b1;
              end else begin
                c_pw      = 1'b1;
                c_pw_data = src_v[15:0];
                n_x       = x + 32'd1;
              end
            end else begin
              pw_en = 1'b1;
            end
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
        pw_base = set_base;
        pw_cnt  = {3'd0, set_count};
        pw_data = {27'd0, arg[4:0]};
        case (arg[7:5])
          3'd0: pw_en = 1'b1;
          3'd1: n_x = {27'd0, arg[4:0]};
          3'd2: n_y = {27'd0, arg[4:0]};
          3'd4: begin pw_en = 1'b1; pw_dir = 1'b1; end
          3'd3: set_buf = 1'b1;     // v3 frame buffer command
          3'd5: set_wa = 1'b1;
          3'd6: set_trap = 1'b1;
          3'd7: set_crc = (F_CRCSW != 0);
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

  // Wire automaton step: an instruction step (TX/RX) or a watch tick
  wire       wa_cmd    = commit && set_wa;
  wire       wa_ins    = commit && wa_step;
  wire       wa_go     = !host_wa_wr && !wa_cmd && (wa_ins || watch_step);
  wire [7:0] wa_eg     = wa_ins ? wa_e : wa_ew;
  wire       alarm_set = wa_go && (wa_eg[7:6] == 2'd3);

  // Side-set has priority over OUT/SET/MOV for the same pins.
  wire [31:0] pw_lmask    = lowmask(pw_cnt);
  wire [31:0] pw_mask     = rotl32(pw_lmask, pw_base);
  wire [31:0] pw_val      = rotl32(pw_data & pw_lmask, pw_base);
  wire        pw_go       = commit && pw_en;
  wire        idle_go     = run && stall && c_idle;
  wire [31:0] c_out_val   = idle_go ? (idle_val ? pw_mask : 32'd0) : pw_val;
  wire [31:0] c_dir_val   = pw_val;
  wire [31:0] ex_out_mask = ((pw_go && !pw_dir) || idle_go) ? pw_mask : 32'd0;
  wire [31:0] ex_dir_mask = (pw_go &&  pw_dir) ? pw_mask : 32'd0;
  wire        ss_to_out   = apply_ss && !side_pindir;
  wire        ss_to_dir   = apply_ss && side_pindir;

  assign out_mask = ex_out_mask | (ss_to_out ? ss_mask : 32'd0);
  assign out_val  = ss_to_out ? ((c_out_val & ~ss_mask) | ss_val) : c_out_val;
  assign dir_mask = ex_dir_mask | (ss_to_dir ? ss_mask : 32'd0);
  assign dir_val  = ss_to_dir ? ((c_dir_val & ~ss_mask) | ss_val) : c_dir_val;

  assign tx_pop  = commit && c_tx_pop;
  assign rx_push = commit && c_rx_push;
  assign rx_data = c_rx_data;
  assign irq_set = (run ? c_irq_set : 8'd0)      // IRQ wait sets the flag while stalling
                 | ((alarm_set && wa_irq_en) ? (8'd1 << wa_irq) : 8'd0);
  assign irq_clr = commit ? c_irq_clr : 8'd0;

  // ---------------------------------------------------------------------------
  // CRC unit
  // ---------------------------------------------------------------------------
  wire [31:0] crc_wmask = 32'hFFFF_FFFF >> (5'd31 - e_crc_wm1);
  wire [31:0] crc_top_v = crc_val >> e_crc_wm1;
  wire        crc_fb_r  = crc_val[0] ^ crc_bit;
  wire        crc_fb_l  = crc_top_v[0] ^ crc_bit;
  wire [31:0] crc_next_r = (crc_val >> 1) ^ (crc_fb_r ? e_crc_poly : 32'd0);
  wire [31:0] crc_next_l = ((crc_val << 1) ^ (crc_fb_l ? e_crc_poly : 32'd0)) & crc_wmask;
  wire        crc_update = commit && e_crc_en && crc_bit_valid && (crc_bit_is_in == e_crc_src);

  // v3: `set crc, v` selects bank v[0]; v[2:1] = 1 clears the CRC register,
  // 2 sets it to all ones over the new bank's width
  wire        crc_set   = commit && set_crc;
  wire [4:0]  crc_nw    = arg[0] ? crc1_width_m1 : crc_width_m1;
  wire        crc_pre   = crc_set && (arg[2:1] == 2'd1 || arg[2:1] == 2'd2);
  wire [31:0] crc_pre_v = (arg[2:1] == 2'd2) ? (32'hFFFF_FFFF >> (5'd31 - crc_nw)) : 32'd0;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      crc_val <= 32'd0;
    else if (commit && crc_wr_sm)
      crc_val <= crc_wdata_sm;
    else if (crc_pre)
      crc_val <= crc_pre_v;
    else if (host_crc_wr)
      crc_val <= host_crc_wdata;
    else if (crc_update)
      crc_val <= e_crc_dir ? crc_next_r : crc_next_l;
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      crc_bank_r <= 1'b0;
    else if (F_CRCSW == 0)
      crc_bank_r <= 1'b0;
    else if (host_bank_wr)
      crc_bank_r <= host_bank;
    else if (crc_set)
      crc_bank_r <= arg[0];
  end

  // ---------------------------------------------------------------------------
  // v3 clock recovery: the phase counts system clocks (8 fraction bits) and
  // wraps every CDR_PERIOD; every edge of the CDR pin restarts it at 2.5
  // clocks (the pad synchronizer delay). The strobe at half a period marks
  // mid bit; `wait 1 cdr` waits for it and takes it.
  // ---------------------------------------------------------------------------
  wire cdr_take = commit && c_cdr_take;
  generate
    if (F_CDR != 0) begin : g_cdr
      reg [23:0] phase;
      reg        last, rdy;
      wire        pin_v  = pins_in[cdr_pin];
      wire        edge_v = (pin_v != last);
      wire [24:0] ph_n   = {1'b0, phase} + 25'd256;
      wire [23:0] half   = {1'b0, cdr_period[23:1]};
      wire        strobe = !edge_v && (phase < half) && (ph_n >= {1'b0, half});
      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          phase <= 24'd0;
          last  <= 1'b0;
          rdy   <= 1'b0;
        end else if (!cdr_en) begin
          phase <= 24'd0;
          last  <= pin_v;
          rdy   <= 1'b0;
        end else begin
          last <= pin_v;
          if (edge_v)
            phase <= 24'h000280;
          else if (ph_n >= {1'b0, cdr_period})
            phase <= ph_n[23:0] - cdr_period;
          else
            phase <= ph_n[23:0];
          if (strobe)
            rdy <= 1'b1;
          else if (cdr_take)
            rdy <= 1'b0;
        end
      end
      assign cdr_rdy = rdy;
    end else begin : g_no_cdr
      assign cdr_rdy = 1'b0;
    end
  endgenerate

  assign buf_cmd = commit && set_buf;
  assign buf_arg = arg[1:0];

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
    end else if (trap_take) begin
      pc             <= alarm_due ? trap_avec : trap_tvec;
      delay_cnt      <= 5'd0;
      exec_valid     <= 1'b0;
      exec_from_host <= 1'b0;
      irq_armed      <= 1'b0;
      stalled        <= 1'b0;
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

  // ---------------------------------------------------------------------------
  // Wire automaton state
  // ---------------------------------------------------------------------------

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wa_state <= 4'd0;
      wa_flag  <= 1'b0;
    end else if (host_wa_wr) begin
      wa_state <= host_wa_wdata[3:0];
      wa_flag  <= host_wa_wdata[4];
    end else if (wa_cmd) begin
      wa_state <= arg[3:0];
      wa_flag  <= arg[4];
    end else if (wa_go) begin
      wa_state <= wa_eg[3:0];
      if (wa_eg[7:6] != 2'd0)
        wa_flag <= (wa_eg[7:6] != 2'd2);
    end
  end

  // ---------------------------------------------------------------------------
  // Trap state
  // ---------------------------------------------------------------------------
  wire tr_cmd  = commit && set_trap;
  wire pend_clr = (trap_take && alarm_due) || (host_trap_wr && host_trap_clrpend) ||
                  (tr_cmd && arg[1]);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      armed      <= 1'b0;
      alarm_pend <= 1'b0;
      epc        <= 5'd0;
      cause      <= 2'd0;
      stall_cnt  <= 16'd0;
    end else begin
      if (trap_take) begin
        armed <= 1'b0;
        epc   <= pc;
        cause <= alarm_due ? 2'd1 : 2'd2;
      end else if (host_trap_wr) begin
        armed <= host_trap_arm;
      end else if (tr_cmd) begin
        armed <= arg[0];
      end
      alarm_pend <= (alarm_pend && !pend_clr) || alarm_set;
      if (restart || host_exec || trap_take)
        stall_cnt <= 16'd0;
      else if (run)
        stall_cnt <= !stall ? 16'd0 : ((&stall_cnt) ? stall_cnt : stall_cnt + 16'd1);
    end
  end

  // ---------------------------------------------------------------------------
  // Program write buffer
  // ---------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pwv <= 1'b0;
      pwa <= 6'd0;
      pwd <= 16'd0;
    end else if (pw_ack) begin
      pwv <= 1'b0;
    end else if (commit && c_pw) begin
      pwv <= 1'b1;
      pwa <= x[5:0];
      pwd <= c_pw_data;
    end
  end

  // ---------------------------------------------------------------------------
  // Random number generator (xorshift32, advances once per cycle of use)
  // ---------------------------------------------------------------------------
  wire [31:0] xs1     = rng ^ (rng << 13);
  wire [31:0] xs2     = xs1 ^ (xs1 >> 17);
  wire [31:0] xs3     = xs2 ^ (xs2 << 5);
  wire        rng_use = (commit && rng_use_c) || (tick && (jit_mask != 8'd0));

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      rng <= 32'd1;
    else if (host_rng_wr)
      rng <= (host_rng_wdata == 32'd0) ? 32'd1 : host_rng_wdata;
    else if (rng_use)
      rng <= xs3;
  end

  wire _unused_sm = &{1'b0, ss_en_shift[4:1], crc_top_v[31:1], wa_eg[5:4], cdr_take,
                      cdr_pin, cdr_period, crc1_poly, crc1_en, crc1_src, crc1_dir,
                      crc1_width_m1, host_bank_wr, host_bank, idle_en, idle_val};

endmodule
