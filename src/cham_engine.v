/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_engine: one Chameleon pin engine (docs/spec.md). Cycle-exact implementation of
 * model/sim.py class Engine.
 *
 * Instruction fetch (timing fix 2): the engine executes from an instruction register IR
 * (with predecoded count fields), never straight from the SRAM output. The SRAM reads one
 * instruction ahead, so its output holds the predicted next instruction:
 *   pt = target of IR if IR is an unconditional JMP, else the next PC (with wrap).
 * Fetch state fst:
 *   FULL : IR = imem[pc] and the SRAM output = imem[fa]; the instruction can issue.
 *          Completing with next PC == pt and fa == pt: IR <= SRAM output, no lost cycle.
 *          Any other PC change (taken conditional JMP, OUT/MOV PC, error vector, EXEC
 *          jump, stale prediction): redirect -> read n_pc, fst = LOAD.
 *   LOAD : the SRAM output = imem[pc]; IR <= it, read its pt, fst = FULL (one clock).
 *   EMPTY: after a host IMEM write; read pc, fst = LOAD.
 * An issue that falls due while fst != FULL (divider tick with delay 0, or STEP) is kept
 * pending (`late`) and issues on the first FULL cycle. So a redirect costs one clock only
 * if the next instruction was due on the very next clock (divider 1 and delay 0).
 *
 * Host-side timing (matches Chip.cycle in the model):
 *   - read data (rxf_rdata, dbg) is the pre-edge state;
 *   - rxf_pop frees its slot from the NEXT cycle (no same-cycle credit: keeps the host
 *     command decode out of the engine's stall logic);
 *   - txf_push may use the slot freed by an engine PULL in the same cycle;
 *   - restart has priority over everything the engine does in that cycle;
 *   - exec_valid / step are only legal while the engine is disabled;
 *   - imem_we is ignored while the engine is enabled.
 */
`default_nettype none

module cham_engine (
    input  wire         clk,
    input  wire         rst_n,
    // ---- host side ----
    input  wire         en,
    input  wire         restart,
    input  wire         cfg_we,
    input  wire [2:0]   cfg_addr,
    input  wire [31:0]  cfg_wdata,
    input  wire         imem_we,
    input  wire [8:0]   imem_addr,
    input  wire [31:0]  imem_wdata,
    input  wire         txf_push,
    input  wire [31:0]  txf_wdata,
    output wire         txf_full,
    input  wire         rxf_pop,
    output wire [31:0]  rxf_rdata,
    output wire         rxf_nempty,
    input  wire         exec_req,    // host EXEC this cycle (word on imem_wdata); runs next cycle
    input  wire         step,
    // ---- chip side ----
    input  wire [19:0]  pins_in,     // synchronized pin values
    input  wire [7:0]   flags_in,    // FLAGS (pre-edge)
    output reg  [19:0]  out_val,
    output reg  [19:0]  out_own,
    output reg  [19:0]  oe_val,
    output reg  [19:0]  oe_own,
    output reg          flag_we,     // combinational flag write request
    output reg  [2:0]   flag_idx,
    output reg          flag_val,
    output reg          irq,
    // host read ports (local select, so only 32 wires per engine reach the core):
    //   *_dbg = 1: debug register *_addr (0 PC, 1 X, 2 Y, 3 OSR, 4 ISR, 5 CRC, 6 FLAGS,
    //              7 {enabled, irq, 0, rx_cnt, 0, tx_cnt}); *_dbg = 0: RX FIFO head
    input  wire [2:0]   rda_addr,
    input  wire         rda_dbg,
    output wire [31:0]  rda_data,
    input  wire [2:0]   rdb_addr,
    input  wire         rdb_dbg,
    output wire [31:0]  rdb_data,
    output wire [255:0] dbg
);

  // ------------------------------------------------------------------
  // helpers
  // ------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */
  function [4:0] mod20;
    input [5:0] v;
    reg   [5:0] r;
    begin
      if (v >= 6'd60)      r = v - 6'd60;
      else if (v >= 6'd40) r = v - 6'd40;
      else if (v >= 6'd20) r = v - 6'd20;
      else                 r = v;
      mod20 = r[4:0];
    end
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  function [19:0] rotl20;             // b = 0..19
    input [19:0] v;
    input [4:0]  b;
    begin
      rotl20 = (v << b) | (v >> (5'd20 - b));
    end
  endfunction

  function [19:0] rotr20;             // b = 0..19
    input [19:0] v;
    input [4:0]  b;
    begin
      rotr20 = (v >> b) | (v << (5'd20 - b));
    end
  endfunction

  function [31:0] nmask;              // n = 1..32 -> low n bits set
    input [5:0] n;
    begin
      nmask = (n >= 6'd32) ? 32'hFFFF_FFFF : ((32'h1 << n) - 32'h1);
    end
  endfunction

  // {mask20, val20} for writing `cnt` pins (clamped to 20) starting at `base`
  function [39:0] drv;
    input [4:0]  base;
    input [4:0]  cnt;
    input [19:0] value;
    reg   [19:0] m;
    reg   [4:0]  b;
    begin
      m   = (cnt >= 5'd20) ? 20'hFFFFF : ((20'h1 << cnt) - 20'h1);
      b   = mod20({1'b0, base});
      drv = {rotl20(m, b), rotl20(value & m, b)};
    end
  endfunction

  function [31:0] bitrev32;
    input [31:0] v;
    integer k;
    begin
      for (k = 0; k < 32; k = k + 1) bitrev32[k] = v[31-k];
    end
  endfunction

  function [5:0] sat32;               // min(v, 32)
    input [6:0] v;
    begin
      sat32 = (v > 7'd32) ? 6'd32 : v[5:0];
    end
  endfunction

  function [5:0] nbits;               // count field: 1..32, 0 and 33..63 mean 32
    input [5:0] v;
    begin
      nbits = (v == 6'd0 || v > 6'd32) ? 6'd32 : v;
    end
  endfunction

  // CRC stored LEFT-aligned (MSB at bit 31). Absorbs up to 8 bits per instruction
  // (`nb` = min(n, 8)): the first 8 wire bits of an IN / OUT of more than 8 bits.
  function [31:0] crc_run;
    input [31:0] c_in;
    input [7:0]  strm;
    input [3:0]  nb;            // 0..8
    input [31:0] poly_al;
    integer k;
    reg [31:0] c;
    reg top;
    begin
      c = c_in;
      for (k = 0; k < 8; k = k + 1) begin
        top = c[31] ^ strm[k];
        if (k < nb) c = {c[30:0], 1'b0} ^ ({32{top}} & poly_al);
      end
      crc_run = c;
    end
  endfunction

  // ------------------------------------------------------------------
  // config registers (written by host; not affected by restart)
  // ------------------------------------------------------------------
  reg [31:0] cfg [0:7];
  integer ci;
  always @(posedge clk) begin
    if (!rst_n) begin
      for (ci = 0; ci < 8; ci = ci + 1) cfg[ci] <= 32'h0;
      cfg[0] <= 32'h1;
    end else if (cfg_we) begin
      cfg[cfg_addr] <= cfg_wdata;
    end
  end

  wire [31:0] r0 = cfg[0], r1 = cfg[1], r2 = cfg[2], r3 = cfg[3];
  wire [31:0] r4 = cfg[4], r5 = cfg[5], r6 = cfg[6], r7 = cfg[7];

  wire [4:0] out_base    = r1[4:0];
  wire [4:0] out_count   = r1[9:5];
  wire [4:0] in_base     = r1[14:10];
  wire [4:0] set_base    = r1[19:15];
  wire [4:0] set_count   = r1[24:20];
  wire [4:0] side_base   = r1[29:25];
  wire [1:0] side_count  = r2[1:0];
  wire       side_pindir = r2[2];
  wire [4:0] jmp_pin     = r2[7:3];
  wire       out_shr     = r2[8];
  wire       in_shr      = r2[9];
  wire       autopull    = r2[10];
  wire       autopush    = r2[11];
  wire [5:0] pull_t      = (r2[16:12] == 5'd0) ? 6'd32 : {1'b0, r2[16:12]};
  wire [5:0] push_t      = (r2[21:17] == 5'd0) ? 6'd32 : {1'b0, r2[21:17]};
  wire [7:0] wrap_bottom = r3[7:0];     // 9-bit fields, 8 bits used (256 words)
  wire [7:0] wrap_top    = r3[16:9];
  wire [31:0] crc_poly   = r4;
  wire [31:0] crc_init   = r5;
  wire [5:0] crc_w       = nbits(r6[5:0]);
  wire       crc_snoop_in = r6[6];
  wire [31:0] crc_mask   = nmask(crc_w);
  wire [5:0]  crc_sh     = 6'd32 - crc_w;                   // 0..31
  wire [31:0] crc_poly_al = (crc_poly & crc_mask) << crc_sh;
  wire [31:0] crc_init_al = (crc_init & crc_mask) << crc_sh;
  wire [1:0] lc_mode     = r7[1:0];
  wire [3:0] stuff_n     = r7[5:2];
  wire       stuff_any   = r7[6];
  wire       lc_diff     = r7[7];

  // ------------------------------------------------------------------
  // FIFOs (4 x 32)
  // ------------------------------------------------------------------
  reg [31:0] tx_mem [0:3];
  reg [1:0]  tx_rd;
  reg [2:0]  tx_cnt;
  reg [31:0] rx_mem [0:3];
  reg [1:0]  rx_rd;
  reg [2:0]  rx_cnt;

  wire        tx_nempty = (tx_cnt != 3'd0);
  wire [31:0] tx_head   = tx_mem[tx_rd];
  assign txf_full   = (tx_cnt == 3'd4);
  assign rxf_nempty = (rx_cnt != 3'd0);
  assign rxf_rdata  = rxf_nempty ? rx_mem[rx_rd] : 32'h0;
  wire   rx_can_push = (rx_cnt != 3'd4);

  // ------------------------------------------------------------------
  // engine state
  // ------------------------------------------------------------------
  reg [7:0]  pc;
  reg [31:0] x, y, osr, isr, crc;
  reg        x_zero, y_zero, xy_ne;   // JMP conditions, kept in step with X / Y (timing)
  reg [5:0]  osr_cnt, isr_cnt;
  reg [4:0]  delay;
  reg        crc_on;
  reg        pend_v;
  reg [7:0]  pend_strm;
  reg [3:0]  pend_nb;
  reg [24:0] acc;
  reg        lc_lvl, lc_last, lc_stuff, lc_half, lc_h1;
  reg [3:0]  lc_run;
  wire [31:0] crc_val  = crc >> crc_sh;
  wire [31:0] crc_base = pend_v ? crc_run(crc, pend_strm, pend_nb, crc_poly_al) : crc;
  wire [19:0] pins_rot = rotr20(pins_in, mod20({1'b0, in_base}));
  wire [31:0] pins32   = {pins_rot[11:0], pins_rot};          // pins wrap modulo 20

  // fractional clock divider: tick when acc + 256 >= div
  wire [16:0] div_int  = (r0[15:0] == 16'h0) ? 17'h10000 : {1'b0, r0[15:0]};
  wire [24:0] div      = {div_int, r0[23:16]};
  wire [24:0] acc_add  = acc + 25'd256;
  wire        tick_now = en && (acc_add >= div);

  // ------------------------------------------------------------------
  // instruction memory: SRAM macro, read address = next PC
  // ------------------------------------------------------------------
  wire [31:0] imem_dout;
  reg  [7:0]  n_pc;
  wire        host_wr  = imem_we && !en;
  wire        sram_ren = !host_wr;
  wire [7:0]  fetch_a;
  wire [7:0]  sram_addr = (!rst_n || restart) ? 8'd0 : (host_wr ? imem_addr[7:0] : fetch_a);

  cham_imem u_imem (
    .clk   (clk),
    .we    (host_wr),
    .re    (sram_ren),
    .addr  (sram_addr),
    .wdata (imem_wdata),
    .rdata (imem_dout)
  );

  // ---- instruction register + host EXEC register, both with predecoded counts ----
  localparam [1:0] F_EMPTY = 2'd0, F_LOAD = 2'd1, F_FULL = 2'd2;
  reg  [1:0]  fst;
  reg  [7:0]  fa;                     // address read at the last edge (SRAM output = imem[fa])
  reg         late;                   // an issue fell due while fst != FULL
  reg  [31:0] ir, sv_ir;              // IR; program instruction saved while a host EXEC runs
  reg  [5:0]  ir_n, sv_n;             // predecoded count field n = nbits(args[5:0])
  reg         exec_valid;

  wire [5:0]  dout_n = nbits(imem_dout[5:0]);
  wire [5:0]  wd_n   = nbits(imem_wdata[5:0]);

  wire        ready     = (fst == F_FULL);
  wire        due       = step || (tick_now && delay == 5'd0);
  wire        prog_go   = !exec_valid && ready && (due || late);
  wire        issue     = exec_valid || prog_go;
  wire        dec_delay = tick_now && delay != 5'd0 && !exec_valid && !step;
  // a host EXEC word is loaded into IR itself (program instruction saved in sv_ir and
  // restored after), so the execute logic has no EXEC mux at its input
  wire [31:0] instr     = ir;
  wire [5:0]  cur_n     = ir_n;
  wire [31:0] prog_ir   = exec_valid ? sv_ir : ir;
  wire [5:0]  cur_nc    = 6'd32 - cur_n;
  wire [31:0] cur_m     = nmask(cur_n);

  wire [7:0]  seq_pc    = (pc == wrap_top) ? wrap_bottom : pc + 8'd1;
  wire        ir_jmpa   = (prog_ir[31:29] == 3'd0) && (prog_ir[19:16] == 4'd0);  // JMP always
  wire        dout_jmpa = (imem_dout[31:29] == 3'd0) && (imem_dout[19:16] == 4'd0);
  wire [7:0]  pt        = ir_jmpa ? prog_ir[7:0] : seq_pc;                          // predicted next PC
  wire [7:0]  seq_pt    = (pt == wrap_top) ? wrap_bottom : pt + 8'd1;
  wire        pt_hit    = (fa == pt);
  wire [4:0]  jmp_idx   = mod20({1'b0, jmp_pin});
  wire [4:0]  wpin_idx  = mod20({1'b0, in_base} + {1'b0, instr[4:0]});
  wire [4:0]  wgpio_idx = mod20({1'b0, instr[4:0]});

  // ------------------------------------------------------------------
  // execute (combinational next state)
  // ------------------------------------------------------------------
  reg [5:0]  n_osr_cnt, n_isr_cnt;
  reg [4:0]  n_delay;
  reg [31:0] n_x, n_y, n_osr, n_isr, n_crc;
  reg        n_crc_on, n_irq;
  reg        n_pend_v;
  reg [7:0]  n_pend_strm;
  reg [3:0]  n_pend_nb;
  reg [19:0] n_out_val, n_out_own, n_oe_val, n_oe_own;
  reg        tx_pop, rx_push;
  reg [31:0] rx_push_data;
  reg        n_lc_lvl, n_lc_last, n_lc_stuff, n_lc_half, n_lc_h1;
  reg [3:0]  n_lc_run;
  reg        lc_act, lc_hold, lc_b, lc_s, lc_raw, lc_l, lc_emit_v;

  reg [2:0]  op;
  reg [4:0]  dly;
  reg [19:0] args;
  reg [3:0]  sel;                    // args[19:16]: condition / source / destination / sub-op
  reg [5:0]  n, nb;
  reg [2:0]  sv;
  reg        side_en, stall, take, will_push, feed;
  reg [7:0]  jaddr;
  reg [31:0] v, data, osr_src, strm, m;
  reg [5:0]  cnt_src;
  reg [39:0] dr;
  reg        ed_valid, ed_dirs;
  reg [4:0]  ed_base, ed_cnt;
  reg [19:0] ed_val;

  always @* begin
    n_pc = pc; n_x = x; n_y = y; n_osr = osr; n_isr = isr; n_crc = crc_base;
    n_pend_v = 1'b0; n_pend_strm = 8'h0; n_pend_nb = 4'd0;
    n_osr_cnt = osr_cnt; n_isr_cnt = isr_cnt; n_delay = delay;
    n_crc_on = crc_on; n_irq = irq;
    n_out_val = out_val; n_out_own = out_own; n_oe_val = oe_val; n_oe_own = oe_own;
    tx_pop = 1'b0; rx_push = 1'b0; rx_push_data = 32'h0;
    flag_we = 1'b0; flag_idx = 3'd0; flag_val = 1'b0;
    stall = 1'b0; take = 1'b0; jaddr = 8'd0; feed = 1'b0; strm = 32'h0; nb = 6'd0;
    ed_valid = 1'b0; ed_dirs = 1'b0; ed_base = 5'd0; ed_cnt = 5'd0; ed_val = 20'h0;
    v = 32'h0; data = 32'h0; osr_src = osr; cnt_src = osr_cnt; m = 32'h0;
    will_push = 1'b0; dr = 40'h0;
    n_lc_lvl = lc_lvl; n_lc_last = lc_last; n_lc_stuff = lc_stuff;
    n_lc_half = lc_half; n_lc_h1 = lc_h1; n_lc_run = lc_run;
    lc_act = 1'b0; lc_hold = 1'b0; lc_b = 1'b0; lc_s = 1'b0; lc_raw = 1'b0;
    lc_l = 1'b0; lc_emit_v = 1'b0;

    op      = instr[31:29];
    dly     = instr[28:24];
    side_en = (side_count != 2'd0) && instr[23];
    sv      = instr[22:20] & ((3'h1 << side_count) - 3'h1);
    args    = instr[19:0];
    sel     = args[19:16];
    n       = cur_n;

    if (dec_delay) n_delay = delay - 5'd1;
    if (step)      n_delay = 5'd0;

    if (issue) begin
      // ---- side-set: applied at issue, even if the instruction stalls ----
      if (side_en) begin
        dr = drv(side_base, {3'b0, side_count}, {17'b0, sv});
        if (side_pindir) begin
          n_oe_val = (n_oe_val & ~dr[39:20]) | dr[19:0];
          n_oe_own = n_oe_own | dr[39:20];
        end else begin
          n_out_val = (n_out_val & ~dr[39:20]) | dr[19:0];
          n_out_own = n_out_own | dr[39:20];
        end
      end

      case (op)
        // ---------------- JMP ----------------
        3'd0: begin
          case (sel[2:0])
            3'd0: take = 1'b1;
            3'd1: take = x_zero;
            3'd2: take = !x_zero;
            3'd3: take = y_zero;
            3'd4: take = !y_zero;
            3'd5: take = xy_ne;
            3'd6: take = (lc_mode != 2'd0) ? (pins_in[jmp_idx] == lc_lvl) : pins_in[jmp_idx];
            3'd7: take = (osr_cnt < pull_t) || (lc_stuff && (lc_mode == 2'd1 || lc_mode == 2'd2));
          endcase
          if (sel[3]) take = 1'b0;                          // reserved conditions
          if (sel == 4'd2) n_x = x - 32'h1;
          if (sel == 4'd4) n_y = y - 32'h1;
          jaddr = args[7:0];
        end

        // ---------------- WAIT ----------------
        3'd1: begin
          case (args[18:17])
            2'd0: v[0] = pins_in[wpin_idx];
            2'd1: v[0] = pins_in[wgpio_idx];
            2'd2: v[0] = flags_in[args[2:0]];
            default: v[0] = args[19];
          endcase
          if (v[0] != args[19]) begin
            stall = 1'b1;
          end else if (args[18:17] == 2'd2 && args[19]) begin
            flag_we = 1'b1; flag_idx = args[2:0]; flag_val = 1'b0;
          end
        end

        // ---------------- IN ----------------
        3'd2: begin
          lc_act  = (lc_mode != 2'd0) && (sel == 4'd0) && (n == 6'd1);
          lc_s    = pins_rot[0];
          lc_b    = (lc_mode == 2'd2) ? (lc_s == lc_lvl) : lc_s;
          lc_hold = lc_act && ((lc_mode == 2'd3) ? !lc_half : lc_stuff);
          will_push = autopush && (sat32({1'b0, isr_cnt} + {1'b0, n}) >= push_t);
          if (lc_hold) begin
            if (lc_mode == 2'd3) begin
              n_lc_h1 = lc_s; n_lc_half = 1'b1; n_lc_lvl = lc_s;
            end else begin
              if (lc_b != (stuff_any ? ~lc_last : 1'b0)) begin          // stuff error
                n_irq = 1'b1; n_isr = 32'h0; n_isr_cnt = 6'd0;
                take = 1'b1; jaddr = wrap_bottom;
              end
              n_lc_lvl = lc_s; n_lc_stuff = 1'b0; n_lc_last = lc_b;
              n_lc_run = stuff_any ? 4'd1 : 4'd0;
            end
          end else if (will_push && !rx_can_push) begin
            stall = 1'b1;
          end else begin
            case (sel)
              4'd0: v = pins32;
              4'd1: v = x;
              4'd2: v = y;
              4'd4: v = isr;
              4'd5: v = osr;
              4'd6: v = crc_val;
              default: v = 32'h0;
            endcase
            if (lc_act) begin
              v = {31'b0, lc_b};
              if (lc_mode == 2'd3) begin
                n_lc_half = 1'b0; n_lc_lvl = lc_s;
              end else begin
                n_lc_lvl = lc_s;
                if (stuff_any) n_lc_run = (lc_b == lc_last) ? ((lc_run == 4'd15) ? 4'd15 : lc_run + 4'd1) : 4'd1;
                else           n_lc_run = lc_b ? ((lc_run == 4'd15) ? 4'd15 : lc_run + 4'd1) : 4'd0;
                n_lc_last = lc_b;
                if (stuff_n != 4'd0 && n_lc_run >= stuff_n) n_lc_stuff = 1'b1;
              end
            end
            v = v & cur_m;
            if (in_shr) n_isr = (n == 6'd32) ? v : ((isr >> n) | (v << cur_nc));
            else        n_isr = (n == 6'd32) ? v : ((isr << n) | v);
            n_isr_cnt = sat32({1'b0, isr_cnt} + {1'b0, n});
            if (crc_on && crc_snoop_in) begin
              feed = 1'b1; strm = v; nb = n;
            end
            if (will_push) begin
              rx_push = 1'b1; rx_push_data = n_isr;
              n_isr = 32'h0; n_isr_cnt = 6'd0;
            end
            if (lc_act && lc_mode == 2'd3 && lc_h1 == lc_s) begin
              n_irq = 1'b1; n_isr = 32'h0; n_isr_cnt = 6'd0;
              feed = 1'b0; rx_push = 1'b0;
              take = 1'b1; jaddr = wrap_bottom;
            end
          end
        end

        // ---------------- OUT ----------------
        3'd3: begin
          lc_act = (lc_mode != 2'd0) && (sel == 4'd0) && (n == 6'd1);
          if (lc_act && lc_mode != 2'd3 && lc_stuff) begin
            lc_hold = 1'b1; lc_emit_v = 1'b1;
            lc_raw = stuff_any ? ~lc_last : 1'b0;
            n_lc_stuff = 1'b0; n_lc_last = lc_raw; n_lc_run = stuff_any ? 4'd1 : 4'd0;
          end else if (autopull && osr_cnt >= pull_t) begin
            if (!tx_nempty) begin
              stall = 1'b1;
            end else begin
              tx_pop = 1'b1; osr_src = tx_head; cnt_src = 6'd0;
            end
          end
          if (!stall && !lc_hold) begin
            m = cur_m;
            if (out_shr) begin
              data  = osr_src & m;
              n_osr = (n == 6'd32) ? 32'h0 : (osr_src >> n);
              strm  = osr_src;
            end else begin
              data  = (n == 6'd32) ? osr_src : ((osr_src >> cur_nc) & m);
              n_osr = (n == 6'd32) ? 32'h0 : (osr_src << n);
              strm  = bitrev32(osr_src);
            end
            n_osr_cnt = sat32({1'b0, cnt_src} + {1'b0, n});
            if (crc_on && !crc_snoop_in) begin
              feed = 1'b1; nb = n;
            end
            if (lc_act) begin
              lc_b = data[0]; lc_emit_v = 1'b1;
              if (lc_mode == 2'd3 && !lc_half) begin
                lc_hold = 1'b1;
                n_osr = osr_src; n_osr_cnt = cnt_src; feed = 1'b0;
                lc_l = ~lc_b; n_lc_half = 1'b1;
              end else if (lc_mode == 2'd3) begin
                lc_l = lc_b; n_lc_half = 1'b0;
              end else begin
                lc_raw = lc_b;
                if (stuff_any) n_lc_run = (lc_b == lc_last) ? ((lc_run == 4'd15) ? 4'd15 : lc_run + 4'd1) : 4'd1;
                else           n_lc_run = lc_b ? ((lc_run == 4'd15) ? 4'd15 : lc_run + 4'd1) : 4'd0;
                n_lc_last = lc_b;
                if (stuff_n != 4'd0 && n_lc_run >= stuff_n) n_lc_stuff = 1'b1;
              end
            end else case (sel)
              4'd0: begin ed_valid = 1'b1; ed_base = out_base; ed_cnt = out_count; ed_val = data[19:0]; end
              4'd1: n_x = data;
              4'd2: n_y = data;
              4'd4: begin ed_valid = 1'b1; ed_dirs = 1'b1; ed_base = out_base; ed_cnt = out_count; ed_val = data[19:0]; end
              4'd5: begin take = 1'b1; jaddr = data[7:0]; end
              4'd6: begin n_isr = data; n_isr_cnt = n; end
              default: ;
            endcase
          end
          if (lc_emit_v) begin
            if (lc_mode == 2'd1)      n_lc_lvl = lc_raw;
            else if (lc_mode == 2'd2) n_lc_lvl = lc_raw ? lc_lvl : ~lc_lvl;
            else                      n_lc_lvl = lc_l;
            ed_valid = 1'b1; ed_base = out_base; ed_cnt = lc_diff ? 5'd2 : 5'd1;
            ed_val = {18'b0, ~n_lc_lvl, n_lc_lvl};
          end
        end

        // ---------------- PUSH / PULL ----------------
        3'd4: begin
          if (args[19]) begin                                 // PULL
            if (args[18] && osr_cnt < pull_t) begin
              // ifempty not satisfied: no-op
            end else if (tx_nempty) begin
              tx_pop = 1'b1; n_osr = tx_head; n_osr_cnt = 6'd0;
            end else if (args[17]) begin
              stall = 1'b1;
            end else begin
              n_osr = x; n_osr_cnt = 6'd0;
            end
          end else begin                                      // PUSH
            if (args[18] && isr_cnt < push_t) begin
              // iffull not satisfied: no-op
            end else if (rx_can_push) begin
              rx_push = 1'b1; rx_push_data = isr; n_isr = 32'h0; n_isr_cnt = 6'd0;
            end else if (args[17]) begin
              stall = 1'b1;
            end else begin
              n_isr = 32'h0; n_isr_cnt = 6'd0;
            end
          end
        end

        // ---------------- MOV ----------------
        3'd5: begin
          case (args[13:10])
            4'd0: v = pins32;
            4'd1: v = x;
            4'd2: v = y;
            4'd4: v = tx_nempty ? 32'h0 : 32'hFFFF_FFFF;
            4'd5: v = isr;
            4'd6: v = osr;
            4'd7: v = crc_val;
            default: v = 32'h0;
          endcase
          if (args[15:14] == 2'd1)      v = ~v;
          else if (args[15:14] == 2'd2) v = bitrev32(v);
          case (sel)
            4'd0: begin ed_valid = 1'b1; ed_base = out_base; ed_cnt = out_count; ed_val = v[19:0]; end
            4'd1: n_x = v;
            4'd2: n_y = v;
            4'd3: begin ed_valid = 1'b1; ed_dirs = 1'b1; ed_base = out_base; ed_cnt = out_count; ed_val = v[19:0]; end
            4'd4: n_crc = (v & crc_mask) << crc_sh;
            4'd5: begin take = 1'b1; jaddr = v[7:0]; end
            4'd6: begin n_isr = v; n_isr_cnt = 6'd0; end
            4'd7: begin n_osr = v; n_osr_cnt = 6'd0; end
            default: ;
          endcase
        end

        // ---------------- SET ----------------
        3'd6: begin
          case (sel)
            4'd0: begin ed_valid = 1'b1; ed_base = set_base; ed_cnt = set_count; ed_val = {4'b0, args[15:0]}; end
            4'd1: n_x = {16'b0, args[15:0]};
            4'd2: n_y = {16'b0, args[15:0]};
            4'd4: begin ed_valid = 1'b1; ed_dirs = 1'b1; ed_base = set_base; ed_cnt = set_count; ed_val = {4'b0, args[15:0]}; end
            default: ;
          endcase
        end

        // ---------------- SYS ----------------
        default: begin
          case (sel)
            4'd0: begin flag_we = 1'b1; flag_idx = args[2:0]; flag_val = 1'b1; end
            4'd1: begin flag_we = 1'b1; flag_idx = args[2:0]; flag_val = 1'b0; end
            4'd2: n_crc = crc_init_al;
            4'd3: n_crc_on = 1'b1;
            4'd4: n_crc_on = 1'b0;
            4'd5: n_irq = 1'b1;
            4'd6: begin
              n_lc_lvl = args[0]; n_lc_run = 4'd0; n_lc_last = 1'b0;
              n_lc_stuff = 1'b0; n_lc_half = 1'b0; n_lc_h1 = 1'b0;
            end
            default: ;
          endcase
        end
      endcase

      // ---- commit / discard ----
      if (stall) begin
        n_pc = pc; n_x = x; n_y = y; n_osr = osr; n_isr = isr; n_crc = crc_base;
        n_osr_cnt = osr_cnt; n_isr_cnt = isr_cnt;
        n_crc_on = crc_on; n_irq = irq;
        n_lc_lvl = lc_lvl; n_lc_last = lc_last; n_lc_stuff = lc_stuff;
        n_lc_half = lc_half; n_lc_h1 = lc_h1; n_lc_run = lc_run;
        tx_pop = 1'b0; rx_push = 1'b0;
        flag_we = 1'b0;
      end else begin
        if (ed_valid) begin
          dr = drv(ed_base, ed_cnt, ed_val);
          if (ed_dirs) begin
            n_oe_val = (n_oe_val & ~dr[39:20]) | dr[19:0];
            n_oe_own = n_oe_own | dr[39:20];
          end else begin
            n_out_val = (n_out_val & ~dr[39:20]) | dr[19:0];
            n_out_own = n_out_own | dr[39:20];
          end
        end
        if (feed) begin
          n_pend_v = 1'b1; n_pend_strm = strm[7:0]; n_pend_nb = (nb > 6'd8) ? 4'd8 : nb[3:0];
        end
        if (!exec_valid) n_delay = dly;
        if (take)               n_pc = jaddr;
        else if (exec_valid)    n_pc = pc;
        else                    n_pc = seq_pc;
      end
    end
  end

  // ------------------------------------------------------------------
  // fetch control
  // ------------------------------------------------------------------
  wire adv      = prog_go && !stall;                                  // program instr completes
  wire fast     = adv && pt_hit && (ir_jmpa || !take);                // next PC == pt, prefetched
  wire redirect = (adv && !fast) || (exec_valid && !stall && take);
  wire load_prog = fast || (fst == F_LOAD && !redirect);
  assign fetch_a = redirect          ? n_pc :
                   fast              ? (dout_jmpa ? imem_dout[7:0] : seq_pt) :
                   (fst == F_FULL)   ? pt :
                   (fst == F_LOAD)   ? (dout_jmpa ? imem_dout[7:0] : seq_pc) :
                                       pc;

  always @(posedge clk) begin
    if (!rst_n || restart) begin
      fst <= F_LOAD; fa <= 8'd0; late <= 1'b0;
    end else begin
      if (!exec_valid) late <= (due || late) && !ready;
      if (host_wr)                       fst <= F_EMPTY;
      else if (redirect)                 fst <= F_LOAD;
      else if (fst == F_EMPTY)           fst <= F_LOAD;
      else                               fst <= F_FULL;
      fa <= fetch_a;
    end
    if (exec_req) begin                                   // EXEC word into IR, save program
      ir <= imem_wdata; ir_n <= wd_n;
      if (load_prog)       begin sv_ir <= imem_dout; sv_n <= dout_n; end
      else if (!exec_valid) begin sv_ir <= ir;       sv_n <= ir_n;   end
    end else if (load_prog) begin
      ir <= imem_dout; ir_n <= dout_n;
    end else if (exec_valid) begin                        // restore after the EXEC
      ir <= sv_ir; ir_n <= sv_n;
    end
    if (!rst_n) exec_valid <= 1'b0;
    else        exec_valid <= exec_req;
  end

  // ------------------------------------------------------------------
  // sequential
  // ------------------------------------------------------------------
  wire tx_push_ok = txf_push && (!txf_full || tx_pop);
  wire rx_pop_ok  = rxf_pop && rxf_nempty;

  always @(posedge clk) begin
    if (!rst_n) begin
      out_val <= 20'h0; out_own <= 20'h0; oe_val <= 20'h0; oe_own <= 20'h0;
    end else begin
      out_val <= n_out_val; out_own <= n_out_own; oe_val <= n_oe_val; oe_own <= n_oe_own;
    end
  end

  always @(posedge clk) begin
    if (!rst_n || restart) begin
      pc <= 8'd0; x <= 32'h0; y <= 32'h0;
      x_zero <= 1'b1; y_zero <= 1'b1; xy_ne <= 1'b0;
      osr <= 32'h0; osr_cnt <= 6'd32; isr <= 32'h0; isr_cnt <= 6'd0;
      delay <= 5'd0; acc <= 25'd0; crc <= 32'h0; crc_on <= 1'b0; irq <= 1'b0;
      pend_v <= 1'b0; pend_strm <= 8'h0; pend_nb <= 4'd0;
      lc_lvl <= 1'b0; lc_last <= 1'b0; lc_stuff <= 1'b0; lc_half <= 1'b0;
      lc_h1 <= 1'b0; lc_run <= 4'd0;
      tx_rd <= 2'd0; tx_cnt <= 3'd0; rx_rd <= 2'd0; rx_cnt <= 3'd0;
    end else begin
      pc <= n_pc; x <= n_x; y <= n_y;
      x_zero <= (n_x == 32'h0); y_zero <= (n_y == 32'h0); xy_ne <= (n_x != n_y);
      osr <= n_osr; osr_cnt <= n_osr_cnt; isr <= n_isr; isr_cnt <= n_isr_cnt;
      delay <= n_delay; crc <= n_crc; crc_on <= n_crc_on; irq <= n_irq;
      pend_v <= n_pend_v; pend_strm <= n_pend_strm; pend_nb <= n_pend_nb;
      lc_lvl <= n_lc_lvl; lc_last <= n_lc_last; lc_stuff <= n_lc_stuff;
      lc_half <= n_lc_half; lc_h1 <= n_lc_h1; lc_run <= n_lc_run;
      if (en) acc <= tick_now ? acc_add - div : acc_add;

      if (tx_push_ok) tx_mem[tx_rd + tx_cnt[1:0]] <= txf_wdata;
      if (tx_pop) tx_rd <= tx_rd + 2'd1;
      tx_cnt <= tx_cnt + {2'b0, tx_push_ok} - {2'b0, tx_pop};

      if (rx_push) rx_mem[rx_rd + rx_cnt[1:0]] <= rx_push_data;
      if (rx_pop_ok) rx_rd <= rx_rd + 2'd1;
      rx_cnt <= rx_cnt + {2'b0, rx_push} - {2'b0, rx_pop_ok};
    end
  end

  // unused config bits (spare for future features)
  wire _unused = &{1'b0, r0[31:24], r1[31:30], r2[31:22], r3[31:17], r3[8], r6[31:7], r7[31:8], strm[31:8],
                   imem_addr[8], prog_ir[28:20], prog_ir[15:8]};

  // host read ports (explicit muxes: simulators re-evaluate a function call only when its
  // arguments change, not when the registers it reads do)
  wire [31:0] dbg_r [0:7];
  assign dbg_r[0] = {24'h0, pc};
  assign dbg_r[1] = x;
  assign dbg_r[2] = y;
  assign dbg_r[3] = osr;
  assign dbg_r[4] = isr;
  assign dbg_r[5] = crc_val;
  assign dbg_r[6] = {24'h0, flags_in};
  assign dbg_r[7] = {22'h0, en, irq, 1'b0, rx_cnt, 1'b0, tx_cnt};
  assign rda_data = rda_dbg ? dbg_r[rda_addr] : rxf_rdata;
  assign rdb_data = rdb_dbg ? dbg_r[rdb_addr] : rxf_rdata;

  // debug / lockstep observation port
  assign dbg = {31'h0, crc_val, rx_cnt, tx_cnt, crc_on, crc, delay, isr_cnt, osr_cnt,
                isr, osr, y, x, 1'b0, pc};

`ifdef FORMAL
  // ------------------------------------------------------------------
  // formal properties (formal/run.sh). Not synthesized: FORMAL is only defined there.
  // ------------------------------------------------------------------
  reg f_past = 1'b0;
  always @(posedge clk) f_past <= 1'b1;
  always @(*) if (!f_past) assume (!rst_n);

  // the core gives each engine at most one host action per clock (one SPI transaction);
  // EN changes only with a CTRL transaction
  reg f_en_q;
  always @(posedge clk) f_en_q <= en;
  wire f_en_chg = f_past && (en != f_en_q);
  always @(*) assume ($onehot0({cfg_we, imem_we, txf_push, rxf_pop, exec_req, step,
                                restart || f_en_chg}));
  // no host transactions while the chip is in reset (the SPI port is reset too)
  always @(*) if (!rst_n) assume (!(cfg_we || imem_we || txf_push || rxf_pop || exec_req ||
                                     step || restart));

  // shadow of the instruction memory: the formal SRAM model also starts all zero
  reg [31:0] f_mem [0:255];
  integer f_i;
  initial for (f_i = 0; f_i < 256; f_i = f_i + 1) f_mem[f_i] = 32'h0;
  always @(posedge clk) if (host_wr) f_mem[imem_addr[7:0]] <= imem_wdata;

  always @(posedge clk) if (f_past && rst_n) begin
    // FIFO bounds and legal fetch state
    assert (tx_cnt <= 3'd4);
    assert (rx_cnt <= 3'd4);
    assert (fst != 2'd3);
    assert (osr_cnt <= 6'd32 && isr_cnt <= 6'd32);
    // fetch pipeline: the program instruction register holds imem[pc] whenever an
    // instruction can issue; in LOAD the SRAM output is imem[pc]; in FULL it is imem[fa]
    if (ready)            assert (prog_ir == f_mem[pc]);
    if (fst == F_LOAD)    assert (imem_dout == f_mem[pc]);
    if (fst == F_FULL)    assert (imem_dout == f_mem[fa]);
    // a host EXEC runs for exactly one clock, and the program instruction comes back
    if (f_past && $past(exec_valid) && !exec_valid && $past(rst_n) && ready)
      assert (ir == f_mem[pc]);
  end
`endif

endmodule
