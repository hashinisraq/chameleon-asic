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
 *   Writes (WR_IMEM=1, WR_CFG=2, WR_TXF=3, CTRL=6) act at the edge.
 *   EXEC=7 / STEP=8 are registered: the instruction runs in the NEXT cycle (keeps the
 *   host data bus out of the engines' execute path).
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
    // peek port (SPI read prefetch, no side effects)
    input  wire [3:0]    pk_cmd,
    input  wire [3:0]    pk_eng,
    input  wire [8:0]    pk_addr,
    output wire [31:0]   pk_rdata,
    output wire          pk_rx_nempty,
    output wire [15:0]   h_status,    // same layout as RD_STATUS
    // lockstep observation
    output wire [256*N-1:0] dbg_flat,
    output wire [7:0]    flags
);

  localparam WR_IMEM = 4'd1, WR_CFG = 4'd2, WR_TXF = 4'd3, RD_RXF = 4'd4,
             CTRL = 4'd6, EXEC = 4'd7, STEP = 4'd8;

  // ---------------- per-engine wiring ----------------
  wire [20*N-1:0] e_out_val, e_out_own, e_oe_val, e_oe_own;
  wire [N-1:0]    e_flag_we, e_flag_val, e_irq, e_txf_full, e_rxf_nempty;
  wire [3*N-1:0]  e_flag_idx;
  wire [32*N-1:0] e_rxf_rdata, e_rda, e_rdb;

  reg  [N-1:0]    en;
  reg  [7:0]      flags_q;
  reg  [19:0]     sync1, sync2;

  wire            sel_valid = h_valid && (h_eng < N);

  // EXEC instruction word, registered (one per chip: one host transaction per cycle)
  reg [31:0] exec_instr_q;
  always @(posedge clk)
    if (h_valid && h_cmd == EXEC) exec_instr_q <= h_data;

  genvar g;
  generate
    for (g = 0; g < N; g = g + 1) begin : g_eng
      wire sel = sel_valid && (h_eng == g);
      reg exec_q, step_q;
      always @(posedge clk) begin
        if (!rst_n) begin
          exec_q <= 1'b0; step_q <= 1'b0;
        end else begin
          exec_q <= sel && h_cmd == EXEC;
          step_q <= sel && h_cmd == STEP;
        end
      end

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
        .exec_valid (exec_q),
        .exec_instr (exec_instr_q),
        .step       (step_q),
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
        .rda_addr   (h_addr[2:0]),
        .rda_dbg    (h_cmd == 4'd9),
        .rda_data   (e_rda[32*g +: 32]),
        .rdb_addr   (pk_addr[2:0]),
        .rdb_dbg    (pk_cmd == 4'd9),
        .rdb_data   (e_rdb[32*g +: 32]),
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
  wire [31:0] rd_tx;
  cham_rdmux #(.N(N)) u_rd_tx (
    .valid (h_valid), .cmd (h_cmd), .eng (h_eng), .eng_data (e_rda),
    .status (status_w), .rdata (rd_tx)
  );
  always @* h_rdata = rd_tx;

  // side-effect-free peek for the SPI port (no FIFO pop)
  cham_rdmux #(.N(N)) u_rd_pk (
    .valid (1'b1), .cmd (pk_cmd), .eng (pk_eng), .eng_data (e_rdb),
    .status (status_w), .rdata (pk_rdata)
  );
  reg pk_ne;
  integer q;
  always @* begin
    pk_ne = 1'b0;
    for (q = 0; q < N; q = q + 1)
      if (pk_eng == q[3:0]) pk_ne = e_rxf_nempty[q];
  end
  assign pk_rx_nempty = pk_ne;

  wire _unused = &{1'b0, pin_oe[11:0], pin_val[4:0], h_addr[8:3], pk_addr[8:3], e_rxf_rdata};

endmodule
