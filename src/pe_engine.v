/*
 * ProtoEmu engine: one programmable state machine.
 * Behavior is specified in docs/architecture.md and mirrored line for line
 * by sw/protoemu/model.py (Engine / Chip._engine_cycle).
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module pe_engine (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire        restart,

    // program memory read port
    output reg  [5:0]  pc,
    input  wire [15:0] instr,

    // configuration
    input  wire [15:0] clkdiv,
    input  wire [5:0]  wrap_top,
    input  wire [5:0]  wrap_bottom,
    input  wire [3:0]  jmp_pin,
    input  wire        autopush,
    input  wire        autopull,
    input  wire        in_shr,
    input  wire        out_shr,
    input  wire [4:0]  push_thresh,
    input  wire [4:0]  pull_thresh,
    input  wire [3:0]  out_base,
    input  wire [3:0]  set_base,
    input  wire [3:0]  ss_base,
    input  wire [3:0]  in_base,
    input  wire [4:0]  out_count,
    input  wire [2:0]  set_count,
    input  wire [1:0]  ss_count,
    input  wire        ss_opt,

    // shared state
    input  wire [15:0] pins,
    input  wire [3:0]  irq,

    // FIFOs
    input  wire        tx_empty,
    input  wire [15:0] tx_head,
    output reg         tx_pop,
    input  wire        rx_full,
    output reg         rx_push,
    output reg  [15:0] rx_data,

    // host debug access (wins over the engine)
    input  wire        host_pc_wr,
    input  wire [5:0]  host_pc,
    input  wire        host_x_wr,
    input  wire [15:0] host_x,
    output reg  [15:0] x,

    // pin and IRQ requests for this cycle
    output reg  [15:0] out_val,
    output reg  [15:0] out_msk,
    output reg  [15:0] oe_val,
    output reg  [15:0] oe_msk,
    output reg  [3:0]  irq_set,
    output reg  [3:0]  irq_clr
);

  // ---------------------------------------------------------------- helpers
  /* verilator lint_off UNUSEDSIGNAL */
  function [15:0] lowmask;
    input [4:0] n;
    lowmask = (n >= 5'd16) ? 16'hFFFF : ((16'h1 << n) - 16'h1);
  endfunction

  function [15:0] rotl16;
    input [15:0] v;
    input [3:0] s;
    reg [31:0] t;
    begin
      t = {v, v} << s;
      rotl16 = t[31:16];
    end
  endfunction

  function [15:0] rotr16;
    input [15:0] v;
    input [3:0] s;
    reg [31:0] t;
    begin
      t = {v, v} >> s;
      rotr16 = t[15:0];
    end
  endfunction

  /* verilator lint_on UNUSEDSIGNAL */

  function [15:0] bitrev16;
    input [15:0] v;
    integer i;
    for (i = 0; i < 16; i = i + 1) bitrev16[i] = v[15-i];
  endfunction

  function [4:0] thr;
    input [4:0] t;
    thr = (t == 5'd0 || t > 5'd16) ? 5'd16 : t;
  endfunction

  function [4:0] sat16;
    input [5:0] v;
    sat16 = (v > 6'd16) ? 5'd16 : v[4:0];
  endfunction

  // ---------------------------------------------------------------- state
  reg [15:0] y, osr, isr;
  reg [4:0]  osr_cnt, isr_cnt;
  reg [3:0]  delay;
  reg [15:0] div_cnt;
  reg        irq_wait;

  // ---------------------------------------------------------------- timing
  wire [15:0] div_eff = (clkdiv > 16'd1) ? clkdiv : 16'd1;
  wire        tick    = ({1'b0, div_cnt} + 17'd1) >= {1'b0, div_eff};
  wire        active  = en & tick & (delay == 4'd0);

  // ---------------------------------------------------------------- decode
  wire [2:0] op     = instr[15:13];
  wire [3:0] dfield = instr[12:9];
  wire [8:0] arg    = instr[8:0];

  reg        ss_en;
  reg [1:0]  ss_val;
  reg [3:0]  delay_v;
  always @* begin
    if (ss_count != 2'd0 && ss_opt) begin
      ss_en   = dfield[3];
      ss_val  = (ss_count == 2'd1) ? {1'b0, dfield[2]} : dfield[2:1];
      delay_v = (ss_count == 2'd1) ? {2'b0, dfield[1:0]} : {3'b0, dfield[0]};
    end else if (ss_count != 2'd0) begin
      ss_en   = 1'b1;
      ss_val  = (ss_count == 2'd1) ? {1'b0, dfield[3]} : dfield[3:2];
      delay_v = (ss_count == 2'd1) ? {1'b0, dfield[2:0]} : {2'b0, dfield[1:0]};
    end else begin
      ss_en   = 1'b0;
      ss_val  = 2'b0;
      delay_v = dfield;
    end
  end

  wire [15:0] in_pins = rotr16(pins, in_base);
  wire [4:0]  nbits   = (arg[3:0] == 4'd0) ? 5'd16 : {1'b0, arg[3:0]};
  wire [15:0] nmask   = lowmask(nbits);
  wire [15:0] sv      = rotl16({14'b0, ss_val} & lowmask({3'b0, ss_count}), ss_base);
  wire [15:0] sm      = rotl16(lowmask({3'b0, ss_count}), ss_base);
  wire [4:0]  pull_t  = thr(pull_thresh);
  wire [4:0]  push_t  = thr(push_thresh);
  wire        osr_empty = osr_cnt >= pull_t;

  // ---------------------------------------------------------------- execute
  reg        stall;
  reg        jump_en;
  reg [5:0]  jump_addr;
  reg [15:0] x_n, y_n, osr_n, isr_n;
  reg [4:0]  osr_cnt_n, isr_cnt_n;
  reg        irq_wait_n;
  reg [15:0] ov, om, dv, dm;
  reg [3:0]  iset, iclr;
  reg        pop, push;
  reg [15:0] push_data;

  // scratch
  reg        take, bit_v;
  reg [15:0] data, src_osr, isr_sh;
  reg [4:0]  src_cnt, isr_cnt_sh;
  reg [3:0]  ibit;

  always @* begin
    stall      = 1'b0;
    jump_en    = 1'b0;
    jump_addr  = 6'd0;
    x_n        = x;
    y_n        = y;
    osr_n      = osr;
    isr_n      = isr;
    osr_cnt_n  = osr_cnt;
    isr_cnt_n  = isr_cnt;
    irq_wait_n = irq_wait;
    ov = 16'd0; om = 16'd0; dv = 16'd0; dm = 16'd0;
    iset = 4'd0; iclr = 4'd0;
    pop = 1'b0; push = 1'b0; push_data = 16'd0;
    take = 1'b0; bit_v = 1'b0; data = 16'd0;
    src_osr = osr; src_cnt = osr_cnt; isr_sh = isr; isr_cnt_sh = isr_cnt;
    ibit = 4'd1 << arg[1:0];

    case (op)
      3'd0: begin // JMP
        case (arg[8:6])
          3'd0: take = 1'b1;
          3'd1: take = (x == 16'd0);
          3'd2: begin take = (x != 16'd0); x_n = x - 16'd1; end
          3'd3: take = (y == 16'd0);
          3'd4: begin take = (y != 16'd0); y_n = y - 16'd1; end
          3'd5: take = (x != y);
          3'd6: take = pins[jmp_pin];
          default: take = ~osr_empty;
        endcase
        jump_en   = take;
        jump_addr = arg[5:0];
      end

      3'd1: begin // WAIT
        case (arg[7:6])
          2'd0: bit_v = pins[arg[3:0]];
          2'd1: bit_v = in_pins[arg[3:0]];
          2'd2: bit_v = irq[arg[1:0]];
          default: bit_v = arg[8];
        endcase
        if (bit_v != arg[8]) stall = 1'b1;
        else if (arg[7:6] == 2'd2 && arg[8]) iclr = ibit;
      end

      3'd2: begin // IN
        case (arg[8:6])
          3'd0: data = in_pins;
          3'd1: data = x;
          3'd2: data = y;
          3'd6: data = isr;
          3'd7: data = osr;
          default: data = 16'd0;
        endcase
        data = data & nmask;
        if (in_shr) isr_sh = (isr >> nbits) | (data << (5'd16 - nbits));
        else        isr_sh = (isr << nbits) | data;
        isr_cnt_sh = sat16({1'b0, isr_cnt} + {1'b0, nbits});
        isr_n      = isr_sh;
        isr_cnt_n  = isr_cnt_sh;
        if (autopush && isr_cnt_sh >= push_t) begin
          if (rx_full) stall = 1'b1;
          else begin
            push      = 1'b1;
            push_data = isr_sh;
            isr_n     = 16'd0;
            isr_cnt_n = 5'd0;
          end
        end
      end

      3'd3: begin // OUT
        if (autopull && osr_empty) begin
          if (tx_empty) stall = 1'b1;
          else begin
            src_osr = tx_head;
            src_cnt = 5'd0;
            pop     = 1'b1;
          end
        end
        if (out_shr) begin
          data  = src_osr & nmask;
          osr_n = src_osr >> nbits;
        end else begin
          data  = src_osr >> (5'd16 - nbits);
          osr_n = src_osr << nbits;
        end
        osr_cnt_n = sat16({1'b0, src_cnt} + {1'b0, nbits});
        case (arg[8:6])
          3'd0: begin ov = rotl16(data & lowmask(out_count), out_base); om = rotl16(lowmask(out_count), out_base); end
          3'd1: x_n = data;
          3'd2: y_n = data;
          3'd4: begin dv = rotl16(data & lowmask(out_count), out_base); dm = rotl16(lowmask(out_count), out_base); end
          3'd5: begin jump_en = 1'b1; jump_addr = data[5:0]; end
          3'd6: begin isr_n = data; isr_cnt_n = nbits; end
          default: ;
        endcase
      end

      3'd4: begin // PUSH / PULL
        if (!arg[7]) begin
          if (arg[6] && isr_cnt < push_t) begin
            // iffull and not full: no-op
          end else if (rx_full) begin
            if (arg[5]) stall = 1'b1;
            else begin isr_n = 16'd0; isr_cnt_n = 5'd0; end
          end else begin
            push      = 1'b1;
            push_data = isr;
            isr_n     = 16'd0;
            isr_cnt_n = 5'd0;
          end
        end else begin
          if (arg[6] && !osr_empty) begin
            // ifempty and not empty: no-op
          end else if (tx_empty) begin
            if (arg[5]) stall = 1'b1;
            else begin osr_n = x; osr_cnt_n = 5'd0; end
          end else begin
            osr_n     = tx_head;
            osr_cnt_n = 5'd0;
            pop       = 1'b1;
          end
        end
      end

      3'd5: begin // MOV
        case (arg[2:0])
          3'd0: data = in_pins;
          3'd1: data = x;
          3'd2: data = y;
          3'd5: data = tx_empty ? 16'hFFFF : 16'h0000;
          3'd6: data = isr;
          3'd7: data = osr;
          default: data = 16'd0;
        endcase
        case (arg[4:3])
          2'd1: data = ~data;
          2'd2: data = bitrev16(data);
          default: ;
        endcase
        case (arg[8:6])
          3'd0: begin ov = rotl16(data & lowmask(out_count), out_base); om = rotl16(lowmask(out_count), out_base); end
          3'd1: x_n = data;
          3'd2: y_n = data;
          3'd4: begin dv = rotl16(data & lowmask(out_count), out_base); dm = rotl16(lowmask(out_count), out_base); end
          3'd5: begin jump_en = 1'b1; jump_addr = data[5:0]; end
          3'd6: begin isr_n = data; isr_cnt_n = 5'd0; end
          3'd7: begin osr_n = data; osr_cnt_n = 5'd0; end
          default: ;
        endcase
      end

      3'd6: begin // IRQ
        if (arg[6]) iclr = ibit;
        else if (arg[5]) begin
          if (!irq_wait) begin
            iset       = ibit;
            irq_wait_n = 1'b1;
            stall      = 1'b1;
          end else if (|(irq & ibit)) stall = 1'b1;
          else irq_wait_n = 1'b0;
        end else iset = ibit;
      end

      default: begin // SET
        data = {11'd0, arg[4:0]};
        case (arg[8:6])
          3'd0: begin ov = rotl16(data & lowmask({2'b0, set_count}), set_base); om = rotl16(lowmask({2'b0, set_count}), set_base); end
          3'd1: x_n = data;
          3'd2: y_n = data;
          3'd4: begin dv = rotl16(data & lowmask({2'b0, set_count}), set_base); dm = rotl16(lowmask({2'b0, set_count}), set_base); end
          default: ;
        endcase
      end
    endcase

    // side-set always applies; it overrides the instruction's own pin write
    if (stall) begin
      ov = ss_en ? sv : 16'd0;
      om = ss_en ? sm : 16'd0;
      dv = 16'd0; dm = 16'd0;
      iclr = 4'd0;
      pop = 1'b0; push = 1'b0;
    end else if (ss_en) begin
      ov = (ov & ~sm) | sv;
      om = om | sm;
    end
  end

  // outputs are only valid on an executing tick
  always @* begin
    out_val = active ? ov : 16'd0;
    out_msk = active ? om : 16'd0;
    oe_val  = active ? dv : 16'd0;
    oe_msk  = active ? dm : 16'd0;
    irq_set = active ? iset : 4'd0;
    irq_clr = active ? iclr : 4'd0;
    tx_pop  = active & pop;
    rx_push = active & push;
    rx_data = push_data;
  end

  wire [5:0] pc_next = jump_en ? jump_addr :
                       (pc == wrap_top) ? wrap_bottom : pc + 6'd1;

  // ---------------------------------------------------------------- registers
  always @(posedge clk) begin
    if (rst) begin
      pc       <= 6'd0;
      x        <= 16'd0;
      y        <= 16'd0;
      osr      <= 16'd0;
      isr      <= 16'd0;
      osr_cnt  <= 5'd16;
      isr_cnt  <= 5'd0;
      delay    <= 4'd0;
      div_cnt  <= 16'd0;
      irq_wait <= 1'b0;
    end else begin
      if (en) begin
        if (!tick) div_cnt <= div_cnt + 16'd1;
        else begin
          div_cnt <= 16'd0;
          if (delay != 4'd0) delay <= delay - 4'd1;
          else if (stall) irq_wait <= irq_wait_n;
          else begin
            pc       <= pc_next;
            x        <= x_n;
            y        <= y_n;
            osr      <= osr_n;
            isr      <= isr_n;
            osr_cnt  <= osr_cnt_n;
            isr_cnt  <= isr_cnt_n;
            irq_wait <= irq_wait_n;
            delay    <= delay_v;
          end
        end
      end

      if (restart) begin
        x        <= 16'd0;
        y        <= 16'd0;
        osr      <= 16'd0;
        isr      <= 16'd0;
        osr_cnt  <= 5'd16;
        isr_cnt  <= 5'd0;
        delay    <= 4'd0;
        div_cnt  <= 16'd0;
        irq_wait <= 1'b0;
      end
      if (host_pc_wr) begin
        pc       <= host_pc;
        delay    <= 4'd0;
        irq_wait <= 1'b0;
      end
      if (host_x_wr) x <= host_x;
    end
  end

endmodule
