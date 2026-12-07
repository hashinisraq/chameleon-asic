/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_core: N engines + pin mux + input synchronizers + shared flags +
 * parallel host bus (one transaction per cycle). Cycle-exact implementation
 * of model/sim.py class Chip (Chip.cycle). The SPI host front end wraps this.
 *
 * Host bus: h_valid with h_cmd/h_eng/h_addr/h_data for one cycle.
 *   Reads (RD_RXF=4, RD_STATUS=5, RD_DBG=9): h_rdata is valid combinationally
 *   in the same cycle (pre-edge state); RD_RXF pops at the edge.
 *   Writes (WR_IMEM=1, WR_CFG=2, WR_TXF=3, CTRL=6, EXEC=7, STEP=8) act at the edge.
 */
`default_nettype none

module cham_core #(
    parameter N = 3
) (
    input  wire          clk,
    input  wire          rst_n,
    // pins
    input  wire [4:0]    pin_in_lo,   // engine pins 0..4   (ui[3..7])
    input  wire [7:0]    uio_in,      // engine pins 12..19
    output wire [6:0]    uo_pins,     // engine pins 5..11  (uo[0..6])
    output wire [7:0]    uio_out,
    output wire [7:0]    uio_oe,
    // host bus
    input  wire          h_valid,
    input  wire [3:0]    h_cmd,
    input  wire [3:0]    h_eng,
    input  wire [8:0]    h_addr,
    input  wire [31:0]   h_data,
    output reg  [31:0]   h_rdata,
    output wire [15:0]   h_status,    // same layout as RD_STATUS
    // lockstep observation
    output wire [256*N-1:0] dbg_flat,
    output wire [7:0]    flags
);

  localparam WR_IMEM = 4'd1, WR_CFG = 4'd2, WR_TXF = 4'd3, RD_RXF = 4'd4,
             RD_STATUS = 4'd5, CTRL = 4'd6, EXEC = 4'd7, STEP = 4'd8, RD_DBG = 4'd9;

  // ---------------- per-engine wiring ----------------
  wire [20*N-1:0] e_out_val, e_out_own, e_oe_val, e_oe_own;
  wire [N-1:0]    e_flag_we, e_flag_val, e_irq, e_txf_full, e_rxf_nempty;
  wire [3*N-1:0]  e_flag_idx;
  wire [32*N-1:0] e_rxf_rdata;

  reg  [N-1:0]    en;
  reg  [7:0]      flags_q;
  reg  [19:0]     sync1, sync2;

  wire            sel_valid = h_valid && (h_eng < N);

  genvar g;
  generate
    for (g = 0; g < N; g = g + 1) begin : g_eng
      wire sel = sel_valid && (h_eng == g);
      cham_engine u_eng (
        .clk        (clk),
        .rst_n      (rst_n),
        .en         (en[g]),
        .restart    (h_valid && h_cmd == CTRL && h_data[4+g]),
        .cfg_we     (sel && h_cmd == WR_CFG && h_addr < 9'd8),
        .cfg_addr   (h_addr[2:0]),
        .cfg_wdata  (h_data),
        .imem_we    (sel && h_cmd == WR_IMEM),
        .imem_addr  (h_addr[8:0]),
        .imem_wdata (h_data),
        .txf_push   (sel && h_cmd == WR_TXF),
        .txf_wdata  (h_data),
        .txf_full   (e_txf_full[g]),
        .rxf_pop    (sel && h_cmd == RD_RXF),
        .rxf_rdata  (e_rxf_rdata[32*g +: 32]),
        .rxf_nempty (e_rxf_nempty[g]),
        .exec_valid (sel && h_cmd == EXEC),
        .exec_instr (h_data),
        .step       (sel && h_cmd == STEP),
        .pins_in    (sync2),
        .flags_in   (flags_q),
        .out_val    (e_out_val[20*g +: 20]),
        .out_own    (e_out_own[20*g +: 20]),
        .oe_val     (e_oe_val[20*g +: 20]),
        .oe_own     (e_oe_own[20*g +: 20]),
        .flag_we    (e_flag_we[g]),
        .flag_idx   (e_flag_idx[3*g +: 3]),
        .flag_val   (e_flag_val[g]),
        .irq        (e_irq[g]),
        .dbg        (dbg_flat[256*g +: 256])
      );
    end
  endgenerate

  // ---------------- pin resolution: highest engine that owns the pin wins ----------------
  reg [19:0] pin_val, pin_oe;
  integer p, e;
  always @* begin
    pin_val = 20'h0;
    pin_oe  = 20'h0;
    for (p = 0; p < 20; p = p + 1)
      for (e = 0; e < N; e = e + 1) begin
        if (e_out_own[20*e + p]) pin_val[p] = e_out_val[20*e + p];
        if (e_oe_own[20*e + p])  pin_oe[p]  = e_oe_val[20*e + p];
      end
  end

  assign uo_pins = pin_val[11:5];
  assign uio_out = pin_val[19:12];
  assign uio_oe  = pin_oe[19:12];

  // ---------------- 2-flop input synchronizer ----------------
  wire [19:0] raw = {uio_in, pin_val[11:5], pin_in_lo};

  // ---------------- flags: engines apply in index order (higher wins) ----------------
  reg [7:0] flags_d;
  integer f;
  always @* begin
    flags_d = flags_q;
    for (f = 0; f < N; f = f + 1)
      if (e_flag_we[f]) flags_d[e_flag_idx[3*f +: 3]] = e_flag_val[f];
  end
  assign flags = flags_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      sync1 <= 20'h0; sync2 <= 20'h0; flags_q <= 8'h0; en <= {N{1'b0}};
    end else begin
      sync1   <= raw;
      sync2   <= sync1;
      flags_q <= flags_d;
      if (h_valid && h_cmd == CTRL) en <= h_data[N-1:0];
    end
  end

  // ---------------- status (RD_STATUS layout) ----------------
  reg [15:0] status_w;
  always @* begin
    status_w = 16'h0;
    status_w[N-1:0]   = e_txf_full;
    status_w[4+N-1:4] = e_rxf_nempty;
    status_w[8+N-1:8] = e_irq;
  end
  assign h_status = status_w;

  // ---------------- host read data (pre-edge) ----------------
  reg [255:0] dsel;
  integer s;
  always @* begin
    h_rdata = 32'h0;
    dsel    = 256'h0;
    for (s = 0; s < N; s = s + 1)
      if (h_eng == s[3:0]) dsel = dbg_flat[256*s +: 256];
    if (h_valid) begin
      case (h_cmd)
        RD_RXF: if (sel_valid) h_rdata = e_rxf_rdata[32*h_eng[1:0] +: 32];
        RD_STATUS: h_rdata = {16'h0, status_w};
        RD_DBG: if (sel_valid) begin
          case (h_addr[2:0])
            3'd0: h_rdata = {23'h0, dsel[8:0]};       // PC
            3'd1: h_rdata = dsel[40:9];               // X
            3'd2: h_rdata = dsel[72:41];              // Y
            3'd3: h_rdata = dsel[104:73];             // OSR
            3'd4: h_rdata = dsel[136:105];            // ISR
            3'd5: h_rdata = dsel[224:193];            // CRC (right-aligned value)
            3'd6: h_rdata = {24'h0, flags_q};         // FLAGS
            default: h_rdata = 32'h0;
          endcase
        end
        default: ;
      endcase
    end
  end

  wire _unused = &{1'b0, pin_oe[11:0], pin_val[4:0], h_addr[8:3],
                   dsel[255:225], dsel[192:137]};

endmodule
