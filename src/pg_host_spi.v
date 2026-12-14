/*
 * Copyright (c) 2026 Avyukt Raghuvanshi
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polyglot: host SPI target (mode 0, MSB first), oversampled by clk.
 *
 * Transaction: CS_N low, one command byte {read, addr[6:0]}, then any
 * number of 32 bit words to or from that address, CS_N high.
 *
 * Register bus strobes (one clk wide):
 *   wr_stb : a 32 bit write word arrived (addr, wdata valid)
 *   rd_stb : capture rdata for the next word to send (no side effects)
 *   rd_ack : the word that was just sent has been fully clocked out
 *            (the register file pops a FIFO here, so a word is only
 *            consumed when the host actually received it)
 *
 * SCK must be at most clk/8 so the next MISO bit is ready in time.
 */

`default_nettype none

module pg_host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sck_in,
    input  wire        csn_in,
    input  wire        mosi_in,
    output reg         miso,

    output reg  [6:0]  addr,
    output reg  [31:0] wdata,
    output reg         wr_stb,
    output reg         rd_stb,
    output reg         rd_ack,
    input  wire [31:0] rdata
);

  // 2 flop synchronizers plus one extra stage on SCK for edge detection
  reg [2:0] sck_s;
  reg [1:0] csn_s;
  reg [1:0] mosi_s;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_s  <= 3'b000;
      csn_s  <= 2'b11;
      mosi_s <= 2'b00;
    end else begin
      sck_s  <= {sck_s[1:0], sck_in};
      csn_s  <= {csn_s[0], csn_in};
      mosi_s <= {mosi_s[0], mosi_in};
    end
  end

  wire active = !csn_s[1];
  wire rise   = sck_s[1] && !sck_s[2];
  wire mosi   = mosi_s[1];

  reg        in_cmd;
  reg        is_read;
  reg [4:0]  bitcnt;
  reg [6:0]  cmd_sr;
  reg [30:0] data_sr;
  reg [31:0] out_sr;
  reg        rd_req;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      in_cmd  <= 1'b1;
      is_read <= 1'b0;
      bitcnt  <= 5'd0;
      cmd_sr  <= 7'd0;
      data_sr <= 31'd0;
      out_sr  <= 32'd0;
      miso    <= 1'b0;
      addr    <= 7'd0;
      wdata   <= 32'd0;
      wr_stb  <= 1'b0;
      rd_stb  <= 1'b0;
      rd_ack  <= 1'b0;
      rd_req  <= 1'b0;
    end else begin
      wr_stb <= 1'b0;
      rd_stb <= 1'b0;
      rd_ack <= 1'b0;

      if (rd_req) begin
        rd_req <= 1'b0;
        rd_stb <= 1'b1;
      end

      if (rd_stb) begin
        out_sr <= rdata;
        miso   <= rdata[31];
      end

      if (!active) begin
        in_cmd  <= 1'b1;
        is_read <= 1'b0;
        bitcnt  <= 5'd0;
        miso    <= 1'b0;
        rd_req  <= 1'b0;
      end else if (rise) begin
        if (in_cmd) begin
          cmd_sr <= {cmd_sr[5:0], mosi};
          if (bitcnt == 5'd7) begin
            in_cmd  <= 1'b0;
            bitcnt  <= 5'd0;
            addr    <= {cmd_sr[5:0], mosi};
            is_read <= cmd_sr[6];
            if (cmd_sr[6]) rd_stb <= 1'b1;
          end else begin
            bitcnt <= bitcnt + 5'd1;
          end
        end else begin
          data_sr <= {data_sr[29:0], mosi};
          out_sr  <= {out_sr[30:0], 1'b0};
          miso    <= out_sr[30];
          if (bitcnt == 5'd31) begin
            bitcnt <= 5'd0;
            if (is_read) begin
              rd_ack <= 1'b1;
              rd_req <= 1'b1;
            end else begin
              wr_stb <= 1'b1;
              wdata  <= {data_sr, mosi};
            end
          end else begin
            bitcnt <= bitcnt + 5'd1;
          end
        end
      end
    end
  end

  wire _unused_spi = &{1'b0, out_sr[31]};

endmodule
