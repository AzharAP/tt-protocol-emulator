/*
 * 4-entry, 16-bit FIFO. Push and pop can happen in the same cycle.
 * Full/empty are from the start of the cycle: a push while full is dropped,
 * even if a pop happens in the same cycle.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module pe_fifo (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,
    input  wire        push,
    input  wire [15:0] din,
    input  wire        pop,
    output wire [15:0] head,
    output wire        full,
    output wire        empty
);

  reg [15:0] mem [0:3];
  reg [1:0]  rd;
  reg [2:0]  count;

  wire       do_push = push & ~full;
  wire       do_pop  = pop & ~empty;
  wire [1:0] wr      = rd + count[1:0];

  assign full  = count[2];
  assign empty = (count == 3'd0);
  assign head  = mem[rd];

  always @(posedge clk) begin
    if (rst || clear) begin
      rd    <= 2'd0;
      count <= 3'd0;
    end else begin
      if (do_pop) rd <= rd + 2'd1;
      count <= count + {2'b0, do_push} - {2'b0, do_pop};
    end
  end

  // storage has no reset (saves area); head is only used when not empty
  always @(posedge clk) begin
    if (do_push) mem[wr] <= din;
  end

endmodule
