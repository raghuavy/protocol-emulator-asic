/*
 * Copyright (c) 2026 Avyukt Raghuvanshi
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polyglot: a reprogrammable protocol emulator.
 *
 * Four PIO style state machines share a 64 x 16 bit program memory, eight
 * IRQ flags and a 32 bit virtual GPIO space. Each SM has a 4+4 entry FIFO
 * pair (joinable into one 8 entry FIFO), a programmable CRC unit, and its
 * TX FIFO can be fed straight from another SM's RX FIFO (FIFO chaining).
 * A host configures everything over SPI. See docs/architecture.md.
 *
 * Version 2 adds a wire automaton, traps, program writes from state
 * machines and seeded chaos to every SM (docs/extensions.md).
 *
 * Version 3 options (docs/v3.md), chosen by the FEATURES bits; with all of
 * them 0 the design is version 2:
 *   [0] CDR    clock recovery per SM
 *   [1] CPIN   complemented output pins (pin k = pin k AND NOT pin k-1)
 *   [2] CRCSW  a second CRC configuration per SM, switched by `set crc`
 *   [3] IDLE   idle level on the OUT pins while OUT waits for data
 *   [4] FBUF   a 32 x 32 bit frame buffer that streams into TX FIFOs, built
 *              as a rotating ring (no wide read multiplexer)
 *
 * Pins
 *   ui_in[0]    host SCK          ui_in[7:3]  G16..G20 (inputs)
 *   ui_in[1]    host CS_N         uo_out[6:0] G8..G14  (outputs)
 *   ui_in[2]    host MOSI         uo_out[7]   host MISO
 *   uio[7:0]    G0..G7 (bidirectional)
 *   G24..G31    internal link lines between SMs (not bonded out)
 *   G21..G23    automaton FLAG of SM0..SM2 (virtual), G15 FLAG of SM3
 */

`default_nettype none

module tt_um_raghuavy_polyglot #(
    // Number of state machines (1 to 4). The register map, ISA and software
    // are the same for every value. The taped out configuration uses 2, which
    // routes comfortably in 8x4 tiles on the three signal metal layers; all
    // 4 SM builds pass the same simulation suite.
    parameter integer NUM_SM = 2,
    // v3 options, see above. Each build of the design space sets this.
    parameter [4:0] FEATURES = 5'b00000
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  localparam [31:0] CHIP_ID = 32'h5047_4C54;  // "PGLT"
  localparam [3:0]  SM_MASK = (NUM_SM >= 4) ? 4'hF : ((4'd1 << NUM_SM) - 4'd1);
  localparam integer F_CDR   = FEATURES[0] ? 1 : 0;
  localparam integer F_CPIN  = FEATURES[1] ? 1 : 0;
  localparam integer F_CRCSW = FEATURES[2] ? 1 : 0;
  localparam integer F_IDLE  = FEATURES[3] ? 1 : 0;
  localparam integer F_FBUF  = FEATURES[4] ? 1 : 0;
  localparam integer FB_WORDS = 32;

  // ---------------------------------------------------------------------------
  // Pad input synchronizers
  // ---------------------------------------------------------------------------
  reg [7:0] uio_s1, uio_s2;
  reg [4:0] ui_s1, ui_s2;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      uio_s1 <= 8'd0; uio_s2 <= 8'd0;
      ui_s1  <= 5'd0; ui_s2  <= 5'd0;
    end else begin
      uio_s1 <= uio_in;      uio_s2 <= uio_s1;
      ui_s1  <= ui_in[7:3];  ui_s2  <= ui_s1;
    end
  end

  reg  [31:0] gpio_out;
  reg  [31:0] gpio_oe;

  // v3 complemented pins: with COMP bit k set, pad k carries
  // gpio_out[k] AND NOT gpio_out[k-1] (k = 1..14), so one SM drives a
  // differential pair, and clearing pin k idles both lines low.
  reg  [14:1] comp;
  wire [31:0] pad_out;
  genvar k;
  generate
    for (k = 0; k < 32; k = k + 1) begin : g_pad
      if (F_CPIN != 0 && k >= 1 && k <= 14) begin : g_c
        assign pad_out[k] = comp[k] ? (gpio_out[k] & ~gpio_out[k-1]) : gpio_out[k];
      end else begin : g_n
        assign pad_out[k] = gpio_out[k];
      end
    end
  endgenerate

  wire [3:0]  wa_flags;                      // automaton FLAG of each SM
  wire [31:0] pins_in = {gpio_out[31:24],   // G24..G31 internal links
                         wa_flags[2:0],     // G21..G23 automaton flags SM0..SM2
                         ui_s2,             // G16..G20
                         wa_flags[3],       // G15 automaton flag SM3
                         pad_out[14:8],     // G8..G14 read back outputs
                         uio_s2};           // G0..G7

  // ---------------------------------------------------------------------------
  // Host SPI port and register bus
  // ---------------------------------------------------------------------------
  wire [6:0]  bus_addr;
  wire [31:0] bus_wdata;
  wire        bus_wr, bus_rd, bus_rd_ack;
  reg  [31:0] bus_rdata;
  wire        host_miso;

  pg_host_spi u_host (
      .clk    (clk),
      .rst_n  (rst_n),
      .sck_in (ui_in[0]),
      .csn_in (ui_in[1]),
      .mosi_in(ui_in[2]),
      .miso   (host_miso),
      .addr   (bus_addr),
      .wdata  (bus_wdata),
      .wr_stb (bus_wr),
      .rd_stb (bus_rd),
      .rd_ack (bus_rd_ack),
      .rdata  (bus_rdata)
  );

  wire        is_glob  = (bus_addr[6:4] == 3'd0);
  wire        is_sm    = (bus_addr[6:4] != 3'd0) && ({1'b0, bus_addr[6:4]} <= NUM_SM[3:0]);
  wire [1:0]  sm_sel   = bus_addr[5:4] - 2'd1;   // 0x1n..0x4n -> SM0..SM3
  wire [3:0]  reg_off  = bus_addr[3:0];
  // Extension block: SM n at 0x50 + 8n
  wire [3:0]  ext_idx  = bus_addr[6:3] - 4'hA;
  wire        is_ext   = (bus_addr[6:3] >= 4'hA) && (ext_idx < NUM_SM[3:0]);
  wire [1:0]  ext_sel  = ext_idx[1:0];
  wire [2:0]  ext_off  = bus_addr[2:0];
  // v3 frame buffer stream control: SM n at 0x70 + n
  wire        is_bst   = (F_FBUF != 0) && (bus_addr[6:2] == 5'b11100) && ({2'b0, bus_addr[1:0]} < NUM_SM[3:0]);
  wire [1:0]  bst_sel  = bus_addr[1:0];

  // ---------------------------------------------------------------------------
  // Global registers
  // ---------------------------------------------------------------------------
  reg  [3:0]  sm_en;
  reg  [3:0]  sm_restart;
  reg  [3:0]  clkdiv_restart;
  reg  [7:0]  irq_flags;
  reg  [5:0]  instr_ptr;
  reg  [15:0] chain_cfg;
  reg  [1023:0] imem;   // 64 x 16 bit program memory, entry n at [16n+15:16n]

  // v3 frame buffer, built as a ring that rotates one word every clock, so
  // there is no 32 way read multiplexer and almost every wire joins
  // neighbours. fb_head is the address of the word in slot 0. Everything
  // reads slot 0 when its address comes round (at most 31 clocks later): the
  // streams pop their next word then, and the host port keeps the words at
  // its pointer and the one after in hw0 and hw1, so a BUF_DATA read always
  // answers at once. A host write waits in fb_pw until its address is in
  // slot 0 and goes into slot 31 as the ring turns.
  reg  [32*FB_WORDS-1:0] fbuf;
  reg  [4:0]  fb_hptr, fb_head, fb_pw_addr;
  reg  [31:0] fb_pw_data, fb_hw0, fb_hw1;
  reg         fb_pw_valid;
  wire        fb_host  = (F_FBUF != 0) && is_glob && (bus_addr[3:0] == 4'hF);
  wire        fb_land  = fb_pw_valid && (fb_pw_addr == fb_head);
  wire [31:0] fb_hword = (F_FBUF == 0) ? 32'd0 :              // the word now at slot 0
                         fb_land ? fb_pw_data : fbuf[31:0];

  wire [7:0]  sm_irq_set [0:3];
  wire [7:0]  sm_irq_clr [0:3];

  // Program writes from SMs: one write per cycle, host first, then SM0..SM3
  wire [3:0]  sm_pwv;
  wire [23:0] sm_pwa;
  wire [63:0] sm_pwd;
  wire [3:0]  sm_pw_ack;

  wire g_wr = bus_wr && is_glob;
  wire [7:0] host_irq_clr   = (g_wr && reg_off == 4'h4) ? bus_wdata[7:0] : 8'd0;
  wire [7:0] host_irq_force = (g_wr && reg_off == 4'h5) ? bus_wdata[7:0] : 8'd0;
  wire       imem_wr        = g_wr && (reg_off == 4'h7);

  assign sm_pw_ack[0] = !imem_wr && sm_pwv[0];
  assign sm_pw_ack[1] = !imem_wr && sm_pwv[1] && !sm_pwv[0];
  assign sm_pw_ack[2] = !imem_wr && sm_pwv[2] && !(|sm_pwv[1:0]);
  assign sm_pw_ack[3] = !imem_wr && sm_pwv[3] && !(|sm_pwv[2:0]);
  wire        imem_we = imem_wr || (|sm_pwv);
  wire [5:0]  imem_wa = imem_wr      ? instr_ptr :
                        sm_pw_ack[0] ? sm_pwa[5:0]   :
                        sm_pw_ack[1] ? sm_pwa[11:6]  :
                        sm_pw_ack[2] ? sm_pwa[17:12] : sm_pwa[23:18];
  wire [15:0] imem_wd = imem_wr      ? bus_wdata[15:0] :
                        sm_pw_ack[0] ? sm_pwd[15:0]  :
                        sm_pw_ack[1] ? sm_pwd[31:16] :
                        sm_pw_ack[2] ? sm_pwd[47:32] : sm_pwd[63:48];

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sm_en          <= 4'd0;
      sm_restart     <= 4'd0;
      clkdiv_restart <= 4'd0;
      instr_ptr      <= 6'd0;
      chain_cfg      <= 16'd0;
      irq_flags      <= 8'd0;
      imem           <= 1024'd0;
      comp           <= 14'd0;
      fb_hptr        <= 5'd0;
      fb_head        <= 5'd0;
      fb_pw_valid    <= 1'b0;
      fb_pw_addr     <= 5'd0;
      fb_pw_data     <= 32'd0;
      fb_hw0         <= 32'd0;
      fb_hw1         <= 32'd0;
    end else begin
      sm_restart     <= 4'd0;
      clkdiv_restart <= 4'd0;
      if (g_wr && reg_off == 4'h1) begin
        sm_en          <= bus_wdata[3:0] & SM_MASK;
        sm_restart     <= bus_wdata[7:4] & SM_MASK;
        clkdiv_restart <= bus_wdata[11:8] & SM_MASK;
      end
      if (g_wr && reg_off == 4'h6) instr_ptr <= bus_wdata[5:0];
      if (imem_wr)
        instr_ptr <= instr_ptr + 6'd1;
      if (imem_we)
        imem[16*imem_wa +: 16] <= imem_wd;
      if (g_wr && reg_off == 4'hB) chain_cfg <= bus_wdata[15:0] & 16'h7777;
      if (F_CPIN != 0 && g_wr && reg_off == 4'hD) comp <= bus_wdata[14:1];
      if (F_FBUF != 0) begin
        fb_head <= fb_head + 5'd1;
        if (g_wr && reg_off == 4'hE)
          fb_hptr <= bus_wdata[4:0];
        if (g_wr && reg_off == 4'hF) begin
          fb_hptr     <= fb_hptr + 5'd1;
          fb_pw_valid <= 1'b1;
          fb_pw_addr  <= fb_hptr;
          fb_pw_data  <= bus_wdata;
        end else if (fb_land) begin
          fb_pw_valid <= 1'b0;
        end
        // SCK is at most clk/8, so successive words are 256 clocks or more apart
        if (bus_rd_ack && fb_host) begin
          fb_hptr <= fb_hptr + 5'd1;
          fb_hw0  <= fb_hw1;
        end else if (fb_head == fb_hptr) begin
          fb_hw0  <= fb_hword;
        end
        if (fb_head == fb_hptr + 5'd1)
          fb_hw1 <= fb_hword;
      end
      irq_flags <= (irq_flags & ~(host_irq_clr | sm_irq_clr[0] | sm_irq_clr[1] |
                                  sm_irq_clr[2] | sm_irq_clr[3]))
                 | host_irq_force | sm_irq_set[0] | sm_irq_set[1]
                 | sm_irq_set[2] | sm_irq_set[3];
    end
  end

  // the buffer words have no reset; slot 0 goes round to slot 31
  always @(posedge clk) begin
    if (F_FBUF != 0)
      fbuf <= {fb_hword, fbuf[32*FB_WORDS-1:32]};
  end

  // ---------------------------------------------------------------------------
  // Per SM blocks
  // ---------------------------------------------------------------------------
  // Cross SM wiring for FIFO chaining
  wire [3:0]   hrx_empty;           // host side RX empty (what a host read would see)
  wire [127:0] hrx_data;            // host side RX head data
  wire [3:0]   htx_full;            // host side TX full
  wire [3:0]   chain_xfer;          // SM n TX FIFO takes a word from its chain source
  wire [3:0]   chain_pop;           // SM m RX FIFO gives a word to a chained SM

  wire [127:0] sm_out_mask, sm_out_val, sm_dir_mask, sm_dir_val;
  wire [127:0] sm_rdata;            // per SM register read data
  wire [127:0] ext_rdata;           // per SM extension register read data
  wire [127:0] bst_rdata;           // per SM frame buffer stream register
  wire [3:0]   sm_rx_full_f, sm_rx_empty_f, sm_tx_full_f, sm_tx_empty_f;
  wire [15:0]  sm_tx_lvl, sm_rx_lvl;

  genvar i;
  generate
    for (i = NUM_SM; i < 4; i = i + 1) begin : g_absent
      // Tie-offs for SM slots that are not built
      assign sm_irq_set[i]       = 8'd0;
      assign sm_irq_clr[i]       = 8'd0;
      assign hrx_empty[i]        = 1'b1;
      assign hrx_data[32*i+:32]  = 32'd0;
      assign htx_full[i]         = 1'b1;
      assign chain_xfer[i]       = 1'b0;
      assign chain_pop[i]        = 1'b0;
      assign sm_out_mask[32*i+:32] = 32'd0;
      assign sm_out_val[32*i+:32]  = 32'd0;
      assign sm_dir_mask[32*i+:32] = 32'd0;
      assign sm_dir_val[32*i+:32]  = 32'd0;
      assign sm_rdata[32*i+:32]  = 32'd0;
      assign sm_rx_full_f[i]     = 1'b0;
      assign sm_rx_empty_f[i]    = 1'b1;
      assign sm_tx_full_f[i]     = 1'b1;
      assign sm_tx_empty_f[i]    = 1'b1;
      assign sm_tx_lvl[4*i+:4]   = 4'd0;
      assign sm_rx_lvl[4*i+:4]   = 4'd0;
      assign wa_flags[i]         = 1'b0;
      assign sm_pwv[i]           = 1'b0;
      assign sm_pwa[6*i+:6]      = 6'd0;
      assign sm_pwd[16*i+:16]    = 16'd0;
      assign ext_rdata[32*i+:32] = 32'd0;
      assign bst_rdata[32*i+:32] = 32'd0;
    end
    for (i = 0; i < NUM_SM; i = i + 1) begin : g_sm
      // ------------------------------------------------ config registers
      reg [15:0] div_int;
      reg [7:0]  div_frac;
      reg        side_en, side_pindir, status_sel;
      reg [4:0]  jmp_pin, wrap_top, wrap_bottom;
      reg [3:0]  status_n;
      reg        fjoin_rx, fjoin_tx, out_shiftdir, in_shiftdir, autopull, autopush;
      reg [4:0]  pull_thresh, push_thresh;
      reg [31:0] pinctrl;
      reg [31:0] crc_poly;
      reg        crc_en, crc_src, crc_dir;
      reg [4:0]  crc_width_m1;
      reg [5:0]  prog_base;
      reg        fifo_clear;
      // extension config
      reg [1:0]  wa_mode;
      reg [4:0]  wa_pin_a, wa_pin_b;
      reg [2:0]  wa_irq;
      reg        wa_irq_en;
      reg [3:0]  wa_ptr;
      reg [511:0] wa_table;
      reg [4:0]  trap_avec, trap_tvec;
      reg        trap_aen, trap_ten;
      reg [15:0] trap_to;
      reg [7:0]  flip_p, jit_mask;
      reg        flip_tx, flip_rx;
      // v3 config
      reg [23:0] cdr_period;
      reg [4:0]  cdr_pin;
      reg        cdr_en;
      reg [31:0] crc1_poly;
      reg        crc1_en, crc1_src, crc1_dir;
      reg [4:0]  crc1_width_m1;
      reg        idle_en, idle_val;

      wire sel   = is_sm && (sm_sel == i);
      wire wr    = bus_wr && sel;
      wire xsel  = is_ext && (ext_sel == i);
      wire xwr   = bus_wr && xsel;

      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          wa_mode   <= 2'd0;
          wa_pin_a  <= 5'd0;
          wa_pin_b  <= 5'd0;
          wa_irq    <= 3'd0;
          wa_irq_en <= 1'b0;
          wa_ptr    <= 4'd0;
          wa_table  <= 512'd0;
          trap_avec <= 5'd0;
          trap_tvec <= 5'd0;
          trap_aen  <= 1'b0;
          trap_ten  <= 1'b0;
          trap_to   <= 16'd0;
          flip_p    <= 8'd0;
          jit_mask  <= 8'd0;
          flip_tx   <= 1'b0;
          flip_rx   <= 1'b0;
        end else if (xwr) begin
          case (ext_off)
            3'd0: begin
              wa_mode   <= bus_wdata[1:0];
              wa_pin_a  <= bus_wdata[6:2];
              wa_pin_b  <= bus_wdata[11:7];
              wa_irq    <= bus_wdata[14:12];
              wa_irq_en <= bus_wdata[15];
            end
            3'd1: begin
              wa_table[32*wa_ptr +: 32] <= bus_wdata;
              wa_ptr <= wa_ptr + 4'd1;
            end
            3'd2: wa_ptr <= bus_wdata[3:0];
            3'd4: begin
              trap_avec <= bus_wdata[4:0];
              trap_tvec <= bus_wdata[9:5];
              trap_aen  <= bus_wdata[10];
              trap_ten  <= bus_wdata[11];
              trap_to   <= bus_wdata[31:16];
            end
            3'd6: begin
              flip_p   <= bus_wdata[7:0];
              jit_mask <= bus_wdata[15:8];
              flip_tx  <= bus_wdata[16];
              flip_rx  <= bus_wdata[17];
            end
            default: ;
          endcase
        end
      end
      wire chain_en  = chain_cfg[4*i+2];
      wire [1:0] chain_src = chain_cfg[4*i+1:4*i];

      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          div_int      <= 16'd1;
          div_frac     <= 8'd0;
          side_en      <= 1'b0;
          side_pindir  <= 1'b0;
          jmp_pin      <= 5'd0;
          wrap_top     <= 5'd31;
          wrap_bottom  <= 5'd0;
          status_sel   <= 1'b0;
          status_n     <= 4'd0;
          fjoin_rx     <= 1'b0;
          fjoin_tx     <= 1'b0;
          pull_thresh  <= 5'd0;
          push_thresh  <= 5'd0;
          out_shiftdir <= 1'b1;
          in_shiftdir  <= 1'b1;
          autopull     <= 1'b0;
          autopush     <= 1'b0;
          pinctrl      <= 32'h1400_0000;   // SET_COUNT = 5
          crc_poly     <= 32'd0;
          crc_en       <= 1'b0;
          crc_src      <= 1'b0;
          crc_dir      <= 1'b0;
          crc_width_m1 <= 5'd31;
          prog_base    <= 6'd0;
          fifo_clear   <= 1'b0;
          cdr_period   <= 24'd0;
          cdr_pin      <= 5'd0;
          cdr_en       <= 1'b0;
          crc1_poly    <= 32'd0;
          crc1_en      <= 1'b0;
          crc1_src     <= 1'b0;
          crc1_dir     <= 1'b0;
          crc1_width_m1 <= 5'd31;
          idle_en      <= 1'b0;
          idle_val     <= 1'b0;
        end else begin
          fifo_clear <= 1'b0;
          if (wr) begin
            case (reg_off)
              4'h2: begin div_int <= bus_wdata[31:16]; div_frac <= bus_wdata[15:8]; end
              4'h3: begin
                side_en     <= bus_wdata[30];
                side_pindir <= bus_wdata[29];
                jmp_pin     <= bus_wdata[28:24];
                wrap_top    <= bus_wdata[16:12];
                wrap_bottom <= bus_wdata[11:7];
                status_sel  <= bus_wdata[4];
                status_n    <= bus_wdata[3:0];
              end
              4'h4: begin
                fjoin_rx     <= bus_wdata[31];
                fjoin_tx     <= bus_wdata[30];
                pull_thresh  <= bus_wdata[29:25];
                push_thresh  <= bus_wdata[24:20];
                out_shiftdir <= bus_wdata[19];
                in_shiftdir  <= bus_wdata[18];
                autopull     <= bus_wdata[17];
                autopush     <= bus_wdata[16];
                fifo_clear   <= 1'b1;            // changing the FIFO setup empties them
                if (F_IDLE != 0) begin
                  idle_en  <= bus_wdata[1];
                  idle_val <= bus_wdata[0];
                end
              end
              4'h5: pinctrl <= bus_wdata;
              4'h7: crc_poly <= bus_wdata;
              4'h8: begin
                crc_en       <= bus_wdata[0];
                crc_src      <= bus_wdata[1];
                crc_dir      <= bus_wdata[2];
                crc_width_m1 <= bus_wdata[12:8];
              end
              4'hC: prog_base <= bus_wdata[5:0];
              4'hD: if (F_CDR != 0) begin
                cdr_period <= bus_wdata[23:0];
                cdr_pin    <= bus_wdata[28:24];
                cdr_en     <= bus_wdata[31];
              end
              4'hE: if (F_CRCSW != 0) crc1_poly <= bus_wdata;
              4'hF: if (F_CRCSW != 0) begin
                crc1_en       <= bus_wdata[0];
                crc1_src      <= bus_wdata[1];
                crc1_dir      <= bus_wdata[2];
                crc1_width_m1 <= bus_wdata[12:8];
              end
              default: ;
            endcase
          end
        end
      end

      // ------------------------------------------------ FIFOs (join + chain)
      wire        f0_push, f0_pop, f0_full, f0_empty;
      wire        f1_push, f1_pop, f1_full, f1_empty;
      wire [31:0] f0_wdata, f1_wdata, f0_rdata, f1_rdata;
      wire [2:0]  f0_level, f1_level;

      wire        sm_tx_pop, sm_rx_push;
      wire [31:0] sm_rx_wdata;

      // v3 frame buffer stream into this SM's TX FIFO: BUF_TX at 0x70 + i
      reg  [4:0]  bs_start, bs_ptr_r;
      reg  [5:0]  bs_len, bs_left;
      reg         bs_busy;
      wire        sm_buf_cmd;
      wire [1:0]  sm_buf_arg;
      wire        bst_wr    = bus_wr && is_bst && (bst_sel == i);
      wire        bs_rewind = (F_FBUF != 0) && sm_buf_cmd && sm_buf_arg[0] && (bs_len != 6'd0);
      // pop when this stream's next word is in slot 0 and the TX FIFO has room
      wire        bs_push   = (F_FBUF != 0) && bs_busy && !htx_full[i] && (fb_head == bs_ptr_r);
      assign bst_rdata[32*i+:32] = (F_FBUF != 0) ?
          {bs_left, 1'b0, bs_ptr_r, 3'd0, bs_busy, 2'd0, bs_len, 3'd0, bs_start} : 32'd0;

      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          bs_start <= 5'd0;
          bs_len   <= 6'd0;
          bs_busy  <= 1'b0;
          bs_ptr_r <= 5'd0;
          bs_left  <= 6'd0;
        end else if (F_FBUF != 0) begin
          if (bst_wr) begin
            bs_start <= bus_wdata[4:0];
            bs_len   <= (bus_wdata[13:8] > 6'd32) ? 6'd32 : bus_wdata[13:8];
          end
          if (bst_wr && bus_wdata[17]) begin
            bs_busy <= 1'b0;
          end else if (bst_wr && bus_wdata[16] && bus_wdata[13:8] != 6'd0) begin
            bs_busy  <= 1'b1;
            bs_ptr_r <= bus_wdata[4:0];
            bs_left  <= (bus_wdata[13:8] > 6'd32) ? 6'd32 : bus_wdata[13:8];
          end else if (bs_rewind) begin
            bs_busy  <= 1'b1;
            bs_ptr_r <= bs_start;
            bs_left  <= bs_len;
          end else if (sm_buf_cmd && sm_buf_arg[1]) begin
            bs_busy <= 1'b0;
          end else if (bs_push) begin
            bs_ptr_r <= bs_ptr_r + 5'd1;
            bs_left  <= bs_left - 6'd1;
            bs_busy  <= (bs_left != 6'd1);
          end
        end
      end

      // Host side TX input: the frame buffer stream, host writes, or the chain
      // source's RX head. While a stream runs, host writes and the chain wait.
      wire        host_tx_wr   = wr && (reg_off == 4'h0) && !chain_en && !bs_busy;
      wire        tx_in_push   = bs_busy ? bs_push : (chain_en ? chain_xfer[i] : host_tx_wr);
      wire [31:0] tx_in_data   = bs_busy ? fb_hword :
                                 (chain_en ? hrx_data[32*chain_src +: 32] : bus_wdata);
      wire        host_rx_rd   = bus_rd_ack && sel && (reg_off == 4'h1);
      wire        rx_out_pop   = host_rx_rd || chain_pop[i];

      wire        jr = fjoin_rx && !fjoin_tx;
      // join_tx: host -> F1 -> F0 -> SM     join_rx: SM -> F0 -> F1 -> host
      wire xfer_jt = fjoin_tx && !f1_empty && !f0_full;
      wire xfer_jr = fjoin_rx && !fjoin_tx && !f0_empty && !f1_full;

      assign f0_push  = fjoin_rx && !fjoin_tx ? sm_rx_push : (fjoin_tx ? xfer_jt : tx_in_push);
      assign f0_wdata = fjoin_rx && !fjoin_tx ? sm_rx_wdata : (fjoin_tx ? f1_rdata : tx_in_data);
      assign f0_pop   = fjoin_rx && !fjoin_tx ? xfer_jr : sm_tx_pop;

      assign f1_push  = fjoin_tx ? tx_in_push : (fjoin_rx ? xfer_jr : sm_rx_push);
      assign f1_wdata = fjoin_tx ? tx_in_data : (fjoin_rx ? f0_rdata : sm_rx_wdata);
      assign f1_pop   = fjoin_tx ? xfer_jt : rx_out_pop;

      // a rewind empties the TX FIFO (F0, and F1 too when TX is joined)
      wire f0_clear = fifo_clear || (bs_rewind && !jr);
      wire f1_clear = fifo_clear || (bs_rewind && fjoin_tx);

      pg_fifo u_f0 (.clk(clk), .rst_n(rst_n), .clear(f0_clear),
                    .push(f0_push), .wdata(f0_wdata), .pop(f0_pop),
                    .rdata(f0_rdata), .full(f0_full), .empty(f0_empty), .level(f0_level));
      pg_fifo u_f1 (.clk(clk), .rst_n(rst_n), .clear(f1_clear),
                    .push(f1_push), .wdata(f1_wdata), .pop(f1_pop),
                    .rdata(f1_rdata), .full(f1_full), .empty(f1_empty), .level(f1_level));

      wire        sm_tx_empty = jr ? 1'b1 : f0_empty;
      wire [31:0] sm_tx_data  = f0_rdata;
      wire        sm_rx_full  = fjoin_tx ? 1'b1 : (jr ? f0_full : f1_full);
      wire [3:0]  tx_level    = fjoin_tx ? ({1'b0, f0_level} + {1'b0, f1_level}) :
                                (jr ? 4'd0 : {1'b0, f0_level});
      wire [3:0]  rx_level    = jr ? ({1'b0, f0_level} + {1'b0, f1_level}) :
                                (fjoin_tx ? 4'd0 : {1'b0, f1_level});

      assign hrx_empty[i]       = fjoin_tx ? 1'b1 : f1_empty;
      assign hrx_data[32*i+:32] = f1_rdata;
      assign htx_full[i]        = jr ? 1'b1 : (fjoin_tx ? f1_full : f0_full);
      assign chain_xfer[i]      = chain_en && !bs_busy && !hrx_empty[chain_src] && !htx_full[i];
      assign chain_pop[i]       = (chain_xfer[0] && chain_cfg[1:0]   == i) ||
                                  (chain_xfer[1] && chain_cfg[5:4]   == i) ||
                                  (chain_xfer[2] && chain_cfg[9:8]   == i) ||
                                  (chain_xfer[3] && chain_cfg[13:12] == i);

      // Host visible FIFO status
      assign sm_rx_full_f[i]  = fjoin_tx ? 1'b0 : (jr ? (f0_full && f1_full) : f1_full);
      assign sm_rx_empty_f[i] = hrx_empty[i];
      assign sm_tx_full_f[i]  = htx_full[i];
      assign sm_tx_empty_f[i] = fjoin_tx ? (f0_empty && f1_empty) : (jr ? 1'b1 : f0_empty);
      assign sm_tx_lvl[4*i+:4] = tx_level;
      assign sm_rx_lvl[4*i+:4] = rx_level;

      // ------------------------------------------------ state machine
      wire [4:0]  pc;
      wire [5:0]  fetch_addr = prog_base + {1'b0, pc};
      wire [31:0] crc_val, x_out, y_out;
      wire        stalled;
      wire        host_exec = wr && (reg_off == 4'h6);
      wire        host_crc_wr = wr && (reg_off == 4'h9);
      wire [3:0]  wa_state;
      wire        wa_flag, armed, alarm_pend;
      wire [15:0] stall_cnt;
      wire [4:0]  epc;
      wire [1:0]  cause;
      wire [31:0] rng;
      wire        pwv;
      wire [5:0]  pwa;
      wire [15:0] pwd;
      wire        cdr_rdy, crc_bank;
      assign wa_flags[i]      = wa_flag;
      assign sm_pwv[i]        = pwv;
      assign sm_pwa[6*i+:6]   = pwa;
      assign sm_pwd[16*i+:16] = pwd;

      pg_sm #(.SM_ID(i), .F_CDR(F_CDR), .F_CRCSW(F_CRCSW), .F_IDLE(F_IDLE)) u_sm (
          .clk            (clk),
          .rst_n          (rst_n),
          .enable         (sm_en[i]),
          .restart        (sm_restart[i]),
          .clkdiv_restart (clkdiv_restart[i]),
          .div_int        (div_int),
          .div_frac       (div_frac),
          .side_en        (side_en),
          .side_pindir    (side_pindir),
          .jmp_pin        (jmp_pin),
          .wrap_top       (wrap_top),
          .wrap_bottom    (wrap_bottom),
          .status_sel     (status_sel),
          .status_n       (status_n),
          .pull_thresh    (pull_thresh),
          .push_thresh    (push_thresh),
          .out_shiftdir   (out_shiftdir),
          .in_shiftdir    (in_shiftdir),
          .autopull       (autopull),
          .autopush       (autopush),
          .sideset_count  (pinctrl[31:29]),
          .set_count      (pinctrl[28:26]),
          .out_count      (pinctrl[25:20]),
          .in_base        (pinctrl[19:15]),
          .sideset_base   (pinctrl[14:10]),
          .set_base       (pinctrl[9:5]),
          .out_base       (pinctrl[4:0]),
          .crc_en         (crc_en),
          .crc_src        (crc_src),
          .crc_dir        (crc_dir),
          .crc_width_m1   (crc_width_m1),
          .crc_poly       (crc_poly),
          .host_crc_wr    (host_crc_wr),
          .host_crc_wdata (bus_wdata),
          .crc_val        (crc_val),
          .pc             (pc),
          .fetched_instr  (imem[16*fetch_addr +: 16]),
          .host_exec      (host_exec),
          .host_exec_instr(bus_wdata[15:0]),
          .pins_in        (pins_in),
          .out_mask       (sm_out_mask[32*i+:32]),
          .out_val        (sm_out_val[32*i+:32]),
          .dir_mask       (sm_dir_mask[32*i+:32]),
          .dir_val        (sm_dir_val[32*i+:32]),
          .tx_empty       (sm_tx_empty),
          .tx_data        (sm_tx_data),
          .tx_level       (tx_level),
          .tx_pop         (sm_tx_pop),
          .rx_full        (sm_rx_full),
          .rx_level       (rx_level),
          .rx_push        (sm_rx_push),
          .rx_data        (sm_rx_wdata),
          .irq_flags      (irq_flags),
          .irq_set        (sm_irq_set[i]),
          .irq_clr        (sm_irq_clr[i]),
          .stalled        (stalled),
          .x_out          (x_out),
          .y_out          (y_out),
          .wa_mode        (wa_mode),
          .wa_pin_a       (wa_pin_a),
          .wa_pin_b       (wa_pin_b),
          .wa_irq         (wa_irq),
          .wa_irq_en      (wa_irq_en),
          .wa_table       (wa_table),
          .host_wa_wr     (xwr && (ext_off == 3'd3)),
          .host_wa_wdata  (bus_wdata[4:0]),
          .wa_state       (wa_state),
          .wa_flag        (wa_flag),
          .trap_avec      (trap_avec),
          .trap_tvec      (trap_tvec),
          .trap_aen       (trap_aen),
          .trap_ten       (trap_ten),
          .trap_to        (trap_to),
          .host_trap_wr   (xwr && (ext_off == 3'd5)),
          .host_trap_arm  (bus_wdata[7]),
          .host_trap_clrpend(bus_wdata[8]),
          .armed          (armed),
          .alarm_pend     (alarm_pend),
          .stall_cnt      (stall_cnt),
          .epc            (epc),
          .cause          (cause),
          .pwv            (pwv),
          .pwa            (pwa),
          .pwd            (pwd),
          .pw_ack         (sm_pw_ack[i]),
          .flip_p         (flip_p),
          .jit_mask       (jit_mask),
          .flip_tx        (flip_tx),
          .flip_rx        (flip_rx),
          .host_rng_wr    (xwr && (ext_off == 3'd7)),
          .host_rng_wdata (bus_wdata),
          .rng            (rng),
          .cdr_en         (cdr_en),
          .cdr_pin        (cdr_pin),
          .cdr_period     (cdr_period),
          .cdr_rdy        (cdr_rdy),
          .crc1_poly      (crc1_poly),
          .crc1_en        (crc1_en),
          .crc1_src       (crc1_src),
          .crc1_dir       (crc1_dir),
          .crc1_width_m1  (crc1_width_m1),
          .host_bank_wr   ((F_CRCSW != 0) && wr && (reg_off == 4'hF)),
          .host_bank      (bus_wdata[31]),
          .crc_bank       (crc_bank),
          .idle_en        (idle_en),
          .idle_val       (idle_val),
          .buf_cmd        (sm_buf_cmd),
          .buf_arg        (sm_buf_arg)
      );

      // ------------------------------------------------ extension read mux
      reg [31:0] xrd;
      always @* begin
        case (ext_off)
          3'd0: xrd = {16'd0, wa_irq_en, wa_irq, wa_pin_b, wa_pin_a, wa_mode};
          3'd2: xrd = {28'd0, wa_ptr};
          3'd3: xrd = {27'd0, wa_flag, wa_state};
          3'd4: xrd = {trap_to, 4'd0, trap_ten, trap_aen, trap_tvec, trap_avec};
          3'd5: xrd = {stall_cnt, 7'd0, alarm_pend, armed, cause, epc};
          3'd6: xrd = {14'd0, flip_rx, flip_tx, jit_mask, flip_p};
          3'd7: xrd = rng;
          default: xrd = 32'd0;
        endcase
      end
      assign ext_rdata[32*i+:32] = xrd;

      // ------------------------------------------------ register read mux
      reg [31:0] rd;
      always @* begin
        case (reg_off)
          4'h1: rd = hrx_empty[i] ? 32'd0 : f1_rdata;
          4'h2: rd = {div_int, div_frac, 8'd0};
          4'h3: rd = {stalled, side_en, side_pindir, jmp_pin, 7'd0, wrap_top,
                      wrap_bottom, 2'd0, status_sel, status_n};
          4'h4: rd = {fjoin_rx, fjoin_tx, pull_thresh, push_thresh, out_shiftdir,
                      in_shiftdir, autopull, autopush, 14'd0, idle_en, idle_val};
          4'h5: rd = pinctrl;
          4'h6: rd = {27'd0, pc};
          4'h7: rd = crc_poly;
          4'h8: rd = {19'd0, crc_width_m1, 5'd0, crc_dir, crc_src, crc_en};
          4'h9: rd = crc_val;
          4'hA: rd = x_out;
          4'hB: rd = y_out;
          4'hC: rd = {26'd0, prog_base};
          4'hD: rd = (F_CDR != 0) ? {cdr_en, cdr_rdy, 1'b0, cdr_pin, cdr_period} : 32'd0;
          4'hE: rd = crc1_poly;
          4'hF: rd = (F_CRCSW != 0) ? {crc_bank, 18'd0, crc1_width_m1, 5'd0, crc1_dir, crc1_src, crc1_en} : 32'd0;
          default: rd = 32'd0;
        endcase
      end
      assign sm_rdata[32*i+:32] = rd;
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Pin output registers (higher numbered SM wins on conflicts)
  // ---------------------------------------------------------------------------
  reg [31:0] gout_n, goe_n;
  integer s;
  always @* begin
    gout_n = gpio_out;
    goe_n  = gpio_oe;
    for (s = 0; s < 4; s = s + 1) begin
      gout_n = (gout_n & ~sm_out_mask[32*s+:32]) | (sm_out_val[32*s+:32] & sm_out_mask[32*s+:32]);
      goe_n  = (goe_n  & ~sm_dir_mask[32*s+:32]) | (sm_dir_val[32*s+:32] & sm_dir_mask[32*s+:32]);
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      gpio_out <= 32'd0;
      gpio_oe  <= 32'd0;
    end else begin
      gpio_out <= gout_n;
      gpio_oe  <= goe_n;
    end
  end

  // ---------------------------------------------------------------------------
  // Register read mux
  // ---------------------------------------------------------------------------
  wire [31:0] fstat  = {4'd0, sm_tx_empty_f, 4'd0, sm_tx_full_f,
                        4'd0, sm_rx_empty_f, 4'd0, sm_rx_full_f};
  wire [31:0] flevel = {sm_rx_lvl[15:12], sm_tx_lvl[15:12], sm_rx_lvl[11:8], sm_tx_lvl[11:8],
                        sm_rx_lvl[7:4],   sm_tx_lvl[7:4],   sm_rx_lvl[3:0],  sm_tx_lvl[3:0]};

  always @* begin
    if (is_glob) begin
      case (reg_off)
        4'h0: bus_rdata = CHIP_ID;
        4'h1: bus_rdata = {28'd0, sm_en};
        4'h2: bus_rdata = fstat;
        4'h3: bus_rdata = flevel;
        4'h4: bus_rdata = {24'd0, irq_flags};
        4'h6: bus_rdata = {26'd0, instr_ptr};
        4'h8: bus_rdata = pad_out;
        4'h9: bus_rdata = gpio_oe;
        4'hA: bus_rdata = pins_in;
        4'hB: bus_rdata = {16'd0, chain_cfg};
        // CAPS: imem depth, FIFO depth, extensions (v2 0x0F, v3 options in [7:4]), SM count
        4'hC: bus_rdata = {8'd64, 8'd4, FEATURES[3:0], 4'hF, NUM_SM[7:0]};
        4'hD: bus_rdata = (F_CPIN != 0) ? {17'd0, comp, 1'b0} : 32'd0;
        // BUF_ADDR: [31:24] buffer words (0 when there is no buffer), [4:0] pointer
        4'hE: bus_rdata = (F_FBUF != 0) ? {FB_WORDS[7:0], 19'd0, fb_hptr} : 32'd0;
        4'hF: bus_rdata = (F_FBUF != 0) ? fb_hw0 : 32'd0;
        default: bus_rdata = 32'd0;
      endcase
    end else if (is_sm) begin
      bus_rdata = sm_rdata[32*sm_sel+:32];
    end else if (is_ext) begin
      bus_rdata = ext_rdata[32*ext_sel+:32];
    end else if (is_bst) begin
      bus_rdata = bst_rdata[32*bst_sel+:32];
    end else begin
      bus_rdata = 32'd0;
    end
  end

  // ---------------------------------------------------------------------------
  // Outputs
  // ---------------------------------------------------------------------------
  assign uo_out  = {host_miso, pad_out[14:8]};
  assign uio_out = pad_out[7:0];
  assign uio_oe  = gpio_oe[7:0];

  wire _unused = &{ena, bus_rd, sm_restart, clkdiv_restart, htx_full, chain_pop, sm_pw_ack,
                   FEATURES, 1'b0};

endmodule
