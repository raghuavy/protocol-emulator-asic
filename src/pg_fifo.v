/*
 * Copyright (c) 2026 Avyukt Raghuvanshi
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polyglot: 4 entry x 32 bit synchronous FIFO.
 * Read data is the head entry (show-ahead), valid whenever !empty.
 * A push and a pop in the same cycle are both allowed.
 */

`default_nettype none

module pg_fifo (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        push,
    input  wire [31:0] wdata,
    input  wire        pop,
    output wire [31:0] rdata,
    output wire        full,
    output wire        empty,
    output wire [2:0]  level
);

  reg [31:0] mem0, mem1, mem2, mem3;
  reg [1:0]  rptr, wptr;
  reg [2:0]  count;

  wire do_push = push && !full;
  wire do_pop  = pop && !empty;

  assign full  = (count == 3'd4);
  assign empty = (count == 3'd0);
  assign level = count;
  assign rdata = (rptr == 2'd0) ? mem0 :
                 (rptr == 2'd1) ? mem1 :
                 (rptr == 2'd2) ? mem2 : mem3;

  always @(posedge clk) begin
    if (do_push) begin
      case (wptr)
        2'd0: mem0 <= wdata;
        2'd1: mem1 <= wdata;
        2'd2: mem2 <= wdata;
        default: mem3 <= wdata;
      endcase
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rptr  <= 2'd0;
      wptr  <= 2'd0;
      count <= 3'd0;
    end else if (clear) begin
      rptr  <= 2'd0;
      wptr  <= 2'd0;
      count <= 3'd0;
    end else begin
      if (do_push) wptr <= wptr + 2'd1;
      if (do_pop)  rptr <= rptr + 2'd1;
      case ({do_push, do_pop})
        2'b10:   count <= count + 3'd1;
        2'b01:   count <= count - 3'd1;
        default: count <= count;
      endcase
    end
  end

endmodule
