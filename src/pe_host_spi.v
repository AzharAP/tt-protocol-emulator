/*
 * Host SPI target (mode 0, MSB first) to register bus bridge.
 *
 *   CS_n low | cmd [7]=read [6:0]=addr | 16-bit word | 16-bit word ... | CS_n high
 *
 * All SPI inputs are oversampled by the system clock, so SCK must be at
 * most clk/8. Each extra 16-bit word repeats the access to the same address.
 * Reads: rdata is sampled when a word starts and its side effect (rd_done)
 * fires only after the whole word has been clocked out.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module pe_host_spi (
    input  wire        clk,
    input  wire        rst,
    input  wire        cs_n_in,
    input  wire        sck_in,
    input  wire        mosi_in,
    output wire        miso,

    output wire [6:0]  addr,
    output reg         wr,       // one-cycle pulse, write wdata to addr
    output reg  [15:0] wdata,
    output reg         rd_done,  // one-cycle pulse, read of addr completed
    input  wire [15:0] rdata     // combinational read of addr
);

  // 2-flop synchronizers plus one more stage for edge detection
  reg [1:0] cs_s, mosi_s;
  reg [2:0] sck_s;
  always @(posedge clk) begin
    if (rst) begin
      cs_s   <= 2'b11;
      sck_s  <= 3'b000;
      mosi_s <= 2'b00;
    end else begin
      cs_s   <= {cs_s[0], cs_n_in};
      sck_s  <= {sck_s[1:0], sck_in};
      mosi_s <= {mosi_s[0], mosi_in};
    end
  end

  wire cs_n  = cs_s[1];
  wire sck_r = sck_s[1] & ~sck_s[2];
  wire sck_f = ~sck_s[1] & sck_s[2];
  wire mosi  = mosi_s[1];

  reg        in_cmd;
  reg [3:0]  bitcnt;
  reg [7:0]  cmd;
  reg [14:0] sh_in;
  reg [15:0] sh_out;
  reg [1:0]  load;  // counts down; loads sh_out when it reaches 1

  assign addr = cmd[6:0];
  assign miso = ~cs_n & sh_out[15];

  always @(posedge clk) begin
    wr      <= 1'b0;
    rd_done <= 1'b0;
    if (rst || cs_n) begin
      in_cmd <= 1'b1;
      bitcnt <= 4'd0;
      load   <= 2'd0;
      sh_out <= 16'd0;
      if (rst) begin
        cmd   <= 8'd0;
        sh_in <= 15'd0;
        wdata <= 16'd0;
      end
    end else begin
      // wait 2 cycles so cmd and any read side effect have settled
      if (load != 2'd0) load <= load - 2'd1;
      if (load == 2'd1 && cmd[7]) sh_out <= rdata;
      if (sck_r) begin
        sh_in  <= {sh_in[13:0], mosi};
        bitcnt <= bitcnt + 4'd1;
        if (in_cmd) begin
          if (bitcnt == 4'd7) begin
            cmd    <= {sh_in[6:0], mosi};
            in_cmd <= 1'b0;
            bitcnt <= 4'd0;
            load   <= 2'd2;
          end
        end else if (bitcnt == 4'd15) begin
          wdata   <= {sh_in[14:0], mosi};
          wr      <= ~cmd[7];
          rd_done <= cmd[7];
          bitcnt  <= 4'd0;
          load    <= 2'd2;
        end
      end else if (sck_f && !in_cmd && bitcnt != 4'd0) begin
        sh_out <= {sh_out[14:0], 1'b0};
      end
    end
  end

endmodule
