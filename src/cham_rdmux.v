/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_rdmux: host read data for one (cmd, eng, addr). Used twice in cham_core: for the
 * host transaction (h_rdata) and for the side-effect-free peek of the SPI port.
 *   RD_RXF   head of the engine's RX FIFO (0 when empty)
 *   RD_STATUS {16'h0, status}
 *   RD_DBG   0 PC, 1 X, 2 Y, 3 OSR, 4 ISR, 5 CRC, 6 FLAGS,
 *            7 {22'h0, enabled, irq, 1'b0, rx_cnt, 1'b0, tx_cnt}
 */
`default_nettype none

module cham_rdmux #(
    parameter N = 3
) (
    input  wire               valid,
    input  wire [3:0]         cmd,
    input  wire [3:0]         eng,
    input  wire [2:0]         addr,
    input  wire [256*N-1:0]   dbg_flat,
    input  wire [32*N-1:0]    rxf_flat,
    input  wire [N-1:0]       en,
    input  wire [N-1:0]       irq,
    input  wire [15:0]        status,
    input  wire [7:0]         flags,
    output reg  [31:0]        rdata
);
  localparam RD_RXF = 4'd4, RD_STATUS = 4'd5, RD_DBG = 4'd9;

  reg [255:0] d;
  reg [31:0]  rx;
  reg         e_en, e_irq, ok;
  integer s;
  always @* begin
    d = 256'h0; rx = 32'h0; e_en = 1'b0; e_irq = 1'b0; ok = 1'b0;
    for (s = 0; s < N; s = s + 1)
      if (eng == s[3:0]) begin
        d = dbg_flat[256*s +: 256]; rx = rxf_flat[32*s +: 32];
        e_en = en[s]; e_irq = irq[s]; ok = 1'b1;
      end
    rdata = 32'h0;
    if (valid) begin
      case (cmd)
        RD_RXF:    if (ok) rdata = rx;
        RD_STATUS: rdata = {16'h0, status};
        RD_DBG: if (ok) begin
          case (addr)
            3'd0: rdata = {23'h0, d[8:0]};       // PC
            3'd1: rdata = d[40:9];               // X
            3'd2: rdata = d[72:41];              // Y
            3'd3: rdata = d[104:73];             // OSR
            3'd4: rdata = d[136:105];            // ISR
            3'd5: rdata = d[224:193];            // CRC (right-aligned value)
            3'd6: rdata = {24'h0, flags};
            default: rdata = {22'h0, e_en, e_irq, 1'b0, d[192:190], 1'b0, d[189:187]};
          endcase
        end
        default: ;
      endcase
    end
  end

  wire _unused = &{1'b0, d[255:225], d[186:137]};
endmodule
