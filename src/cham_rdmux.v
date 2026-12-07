/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_rdmux: host read data for one (cmd, eng). The engines select their own register
 * (debug register or RX FIFO head) locally, so only 32 bits per engine reach this mux.
 *   RD_RXF / RD_DBG  the selected engine's read port (0 for a missing engine)
 *   RD_STATUS        {16'h0, status}
 */
`default_nettype none

module cham_rdmux #(
    parameter N = 3
) (
    input  wire               valid,
    input  wire [3:0]         cmd,
    input  wire [3:0]         eng,
    input  wire [32*N-1:0]    eng_data,
    input  wire [15:0]        status,
    output reg  [31:0]        rdata
);
  localparam RD_RXF = 4'd4, RD_STATUS = 4'd5, RD_DBG = 4'd9;

  reg [31:0] d;
  integer s;
  always @* begin
    d = 32'h0;
    for (s = 0; s < N; s = s + 1)
      if (eng == s[3:0]) d = eng_data[32*s +: 32];
    rdata = 32'h0;
    if (valid) begin
      case (cmd)
        RD_RXF, RD_DBG: rdata = d;
        RD_STATUS:      rdata = {16'h0, status};
        default: ;
      endcase
    end
  end
endmodule
