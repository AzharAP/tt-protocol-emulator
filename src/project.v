/*
 * ProtoEmu: programmable protocol emulator for Tiny Tapeout (IHP 130nm).
 * Four PIO-style engines, 64-word shared program memory, host SPI port.
 * See docs/architecture.md.
 *
 * Copyright (c) 2026 Azhar Pathan
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_azharap_protoemu (
    input  wire [7:0] ui_in,    // [4:0] logical pins 8-12, [5] MOSI, [6] SCK, [7] CS_n
    output wire [7:0] uo_out,   // [6:0] logical pins 8-14, [7] MISO
    input  wire [7:0] uio_in,   // logical pins 0-7
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  reg rst;
  always @(posedge clk) rst <= ~rst_n;

  // ---------------------------------------------------------------- pins in
  reg [15:0] pin_s1, pin_s2;
  wire [15:0] pin_raw = {3'b000, ui_in[4:0], uio_in};
  always @(posedge clk) begin
    pin_s1 <= pin_raw;
    pin_s2 <= pin_s1;
  end

  // ---------------------------------------------------------------- host bus
  wire [6:0]  addr;
  wire        wr, rd_done;
  wire [15:0] wdata;
  reg  [15:0] rdata;
  wire        miso;

  pe_host_spi host (
      .clk(clk), .rst(rst),
      .cs_n_in(ui_in[7]), .sck_in(ui_in[6]), .mosi_in(ui_in[5]),
      .miso(miso),
      .addr(addr), .wr(wr), .wdata(wdata), .rd_done(rd_done), .rdata(rdata)
  );

  // engine registers: 0x10 + 8n
  wire       is_eng  = addr >= 7'h10 && addr < 7'h30;
  wire [1:0] eng_n   = addr[4:3] - 2'd2;  // 0x10->0, 0x18->1, 0x20->2, 0x28->3
  wire [2:0] eng_off = addr[2:0];

  // ---------------------------------------------------------------- global regs
  reg [3:0]  en;
  reg [15:0] pin_out;
  reg [7:0]  pin_oe;
  reg [7:0]  pin_od;
  reg [3:0]  irq;
  reg [5:0]  imem_addr;
  reg [15:0] imem [0:63];

  // engine config
  reg [15:0] clkdiv      [0:3];
  reg [5:0]  wrap_top    [0:3];
  reg [5:0]  wrap_bottom [0:3];
  reg [3:0]  jmp_pin     [0:3];
  reg [3:0]  autopush, autopull, in_shr, out_shr, ss_opt;
  reg [4:0]  push_thresh [0:3];
  reg [4:0]  pull_thresh [0:3];
  reg [3:0]  out_base    [0:3];
  reg [3:0]  set_base    [0:3];
  reg [3:0]  ss_base     [0:3];
  reg [3:0]  in_base     [0:3];
  reg [4:0]  out_count   [0:3];
  reg [2:0]  set_count   [0:3];
  reg [1:0]  ss_count    [0:3];

  // per-engine wires
  wire [5:0]  pc       [0:3];
  wire [15:0] x        [0:3];
  wire [15:0] ov       [0:3];
  wire [15:0] om       [0:3];
  wire [15:0] dv       [0:3];
  wire [15:0] dm       [0:3];
  wire [3:0]  iset     [0:3];
  wire [3:0]  iclr     [0:3];
  wire [15:0] tx_head  [0:3];
  wire [15:0] rx_head  [0:3];
  wire [15:0] rx_data  [0:3];
  wire [3:0]  tx_full, tx_empty, rx_full, rx_empty, tx_pop, rx_push;

  // host strobes
  wire       wr_ctrl    = wr && addr == 7'h00;
  wire [3:0] restart    = wr_ctrl ? wdata[7:4] : 4'd0;
  wire [3:0] fifo_clear = wr_ctrl ? wdata[11:8] : 4'd0;
  wire [3:0] tx_push_h, rx_pop_h, pc_wr_h, x_wr_h;

  // Program memory read ports: one per engine. To save routing, the host has no
  // port of its own: when engine 3 is disabled, its port reads imem[IMEM_ADDR].
  wire [15:0] instr [0:3];
  wire [5:0]  fetch3 = en[3] ? pc[3] : imem_addr;
  assign instr[0] = imem[pc[0]];
  assign instr[1] = imem[pc[1]];
  assign instr[2] = imem[pc[2]];
  assign instr[3] = imem[fetch3];

  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : eng
      wire sel = is_eng && eng_n == g;
      assign tx_push_h[g] = wr && sel && eng_off == 3'd5;
      assign rx_pop_h[g]  = rd_done && sel && eng_off == 3'd5;
      assign pc_wr_h[g]   = wr && sel && eng_off == 3'd6;
      assign x_wr_h[g]    = wr && sel && eng_off == 3'd7;

      pe_fifo txf (
          .clk(clk), .rst(rst), .clear(fifo_clear[g]),
          .push(tx_push_h[g]), .din(wdata), .pop(tx_pop[g]),
          .head(tx_head[g]), .full(tx_full[g]), .empty(tx_empty[g])
      );

      pe_fifo rxf (
          .clk(clk), .rst(rst), .clear(fifo_clear[g]),
          .push(rx_push[g]), .din(rx_data[g]), .pop(rx_pop_h[g]),
          .head(rx_head[g]), .full(rx_full[g]), .empty(rx_empty[g])
      );

      pe_engine e (
          .clk(clk), .rst(rst), .en(en[g]), .restart(restart[g]),
          .pc(pc[g]), .instr(instr[g]),
          .clkdiv(clkdiv[g]), .wrap_top(wrap_top[g]), .wrap_bottom(wrap_bottom[g]),
          .jmp_pin(jmp_pin[g]), .autopush(autopush[g]), .autopull(autopull[g]),
          .in_shr(in_shr[g]), .out_shr(out_shr[g]),
          .push_thresh(push_thresh[g]), .pull_thresh(pull_thresh[g]),
          .out_base(out_base[g]), .set_base(set_base[g]), .ss_base(ss_base[g]),
          .in_base(in_base[g]), .out_count(out_count[g]), .set_count(set_count[g]),
          .ss_count(ss_count[g]), .ss_opt(ss_opt[g]),
          .pins(pin_s2), .irq(irq),
          .tx_empty(tx_empty[g]), .tx_head(tx_head[g]), .tx_pop(tx_pop[g]),
          .rx_full(rx_full[g]), .rx_push(rx_push[g]), .rx_data(rx_data[g]),
          .host_pc_wr(pc_wr_h[g]), .host_pc(wdata[5:0]),
          .host_x_wr(x_wr_h[g]), .host_x(wdata), .x(x[g]),
          .out_val(ov[g]), .out_msk(om[g]), .oe_val(dv[g]), .oe_msk(dm[g]),
          .irq_set(iset[g]), .irq_clr(iclr[g])
      );
    end
  endgenerate

  // ---------------------------------------------------------------- pin merge
  // Host writes first (lowest priority), then engines 0..3 (3 wins).
  reg [15:0] pout_n;
  reg [7:0]  poe_n;
  integer k;
  always @* begin
    pout_n = pin_out;
    if (wr && addr == 7'h05) pout_n = wdata;
    if (wr && addr == 7'h0A) pout_n = pin_out | wdata;   // PIN_SET
    if (wr && addr == 7'h0B) pout_n = pin_out & ~wdata;  // PIN_CLR
    poe_n  = (wr && addr == 7'h06) ? wdata[7:0] : pin_oe;
    for (k = 0; k < 4; k = k + 1) begin
      pout_n = (pout_n & ~om[k]) | (ov[k] & om[k]);
      poe_n  = (poe_n & ~dm[k][7:0]) | (dv[k][7:0] & dm[k][7:0]);
    end
  end

  wire [3:0] eng_iset = iset[0] | iset[1] | iset[2] | iset[3];
  wire [3:0] eng_iclr = iclr[0] | iclr[1] | iclr[2] | iclr[3];
  wire       wr_irq   = wr && addr == 7'h02;
  wire [3:0] h_iclr   = wr_irq ? wdata[3:0] : 4'd0;
  wire [3:0] h_iset   = wr_irq ? wdata[7:4] : 4'd0;

  integer i;
  always @(posedge clk) begin
    if (rst) begin
      en        <= 4'd0;
      pin_out   <= 16'hFFFF;
      pin_oe    <= 8'd0;
      pin_od    <= 8'd0;
      irq       <= 4'd0;
      imem_addr <= 6'd0;
      autopush  <= 4'd0;
      autopull  <= 4'd0;
      in_shr    <= 4'hF;
      out_shr   <= 4'hF;
      ss_opt    <= 4'd0;
      for (i = 0; i < 4; i = i + 1) begin
        clkdiv[i]      <= 16'd0;
        wrap_top[i]    <= 6'd63;
        wrap_bottom[i] <= 6'd0;
        jmp_pin[i]     <= 4'd0;
        push_thresh[i] <= 5'd0;
        pull_thresh[i] <= 5'd0;
        out_base[i]    <= 4'd0;
        set_base[i]    <= 4'd0;
        ss_base[i]     <= 4'd0;
        in_base[i]     <= 4'd0;
        out_count[i]   <= 5'd0;
        set_count[i]   <= 3'd0;
        ss_count[i]    <= 2'd0;
      end
    end else begin
      pin_out <= pout_n;
      pin_oe  <= poe_n;
      irq     <= (irq & ~(eng_iclr | h_iclr)) | eng_iset | h_iset;

      if (wr_ctrl) en <= wdata[3:0];
      if (wr && addr == 7'h03) imem_addr <= wdata[5:0];
      if (wr && addr == 7'h07) pin_od <= wdata[7:0];
      if ((wr || rd_done) && addr == 7'h04) imem_addr <= imem_addr + 6'd1;

      if (wr && is_eng) begin
        case (eng_off)
          3'd0: clkdiv[eng_n] <= wdata;
          3'd1: begin
            wrap_top[eng_n]    <= wdata[5:0];
            wrap_bottom[eng_n] <= wdata[11:6];
            jmp_pin[eng_n]     <= wdata[15:12];
          end
          3'd2: begin
            autopush[eng_n]    <= wdata[0];
            autopull[eng_n]    <= wdata[1];
            in_shr[eng_n]      <= wdata[2];
            out_shr[eng_n]     <= wdata[3];
            push_thresh[eng_n] <= wdata[8:4];
            pull_thresh[eng_n] <= wdata[13:9];
          end
          3'd3: begin
            out_base[eng_n] <= wdata[3:0];
            set_base[eng_n] <= wdata[7:4];
            ss_base[eng_n]  <= wdata[11:8];
            in_base[eng_n]  <= wdata[15:12];
          end
          3'd4: begin
            out_count[eng_n] <= (wdata[4:0] > 5'd16) ? 5'd16 : wdata[4:0];
            set_count[eng_n] <= (wdata[7:5] > 3'd5) ? 3'd5 : wdata[7:5];
            ss_count[eng_n]  <= (wdata[9:8] == 2'd3) ? 2'd2 : wdata[9:8];
            ss_opt[eng_n]    <= wdata[10];
          end
          default: ;
        endcase
      end
    end
  end

  // program memory: no reset, written only by the host
  always @(posedge clk) begin
    if (wr && addr == 7'h04) imem[imem_addr] <= wdata;
  end

  // ---------------------------------------------------------------- host reads
  always @* begin
    rdata = 16'd0;
    if (is_eng) begin
      case (eng_off)
        3'd0: rdata = clkdiv[eng_n];
        3'd1: rdata = {jmp_pin[eng_n], wrap_bottom[eng_n], wrap_top[eng_n]};
        3'd2: rdata = {2'b0, pull_thresh[eng_n], push_thresh[eng_n], out_shr[eng_n],
                       in_shr[eng_n], autopull[eng_n], autopush[eng_n]};
        3'd3: rdata = {in_base[eng_n], ss_base[eng_n], set_base[eng_n], out_base[eng_n]};
        3'd4: rdata = {5'b0, ss_opt[eng_n], ss_count[eng_n], set_count[eng_n], out_count[eng_n]};
        3'd5: rdata = rx_empty[eng_n] ? 16'd0 : rx_head[eng_n];
        3'd6: rdata = {10'd0, pc[eng_n]};
        default: rdata = x[eng_n];
      endcase
    end else begin
      case (addr)
        7'h00: rdata = {12'd0, en};
        7'h01: rdata = {rx_empty, rx_full, tx_empty, tx_full};
        7'h02: rdata = {12'd0, irq};
        7'h03: rdata = {10'd0, imem_addr};
        7'h04: rdata = en[3] ? 16'd0 : instr[3];  // readback needs engine 3 off
        7'h05: rdata = pin_out;
        7'h06: rdata = {8'd0, pin_oe};
        7'h07: rdata = {8'd0, pin_od};
        7'h08: rdata = pin_s2;
        7'h09: rdata = 16'h5045;
        default: rdata = 16'd0;
      endcase
    end
  end

  // ---------------------------------------------------------------- pins out
  assign uio_out = pin_out[7:0] & ~pin_od;
  assign uio_oe  = (pin_od & ~pin_out[7:0]) | (~pin_od & pin_oe);
  assign uo_out  = {miso, pin_out[14:8]};

  wire _unused = &{ena, pin_out[15], 1'b0};

endmodule
