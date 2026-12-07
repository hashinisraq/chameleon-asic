/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_imem: one engine's instruction memory, IHP SRAM macro RM_IHPSG13_1P_256x32_c2_bm_bist
 * (256 x 32, single port, registered read). BIST port unused, bit mask all ones.
 * rdata = word read at the previous clock edge (held while re = 0).
 */
`default_nettype none

module cham_imem (
    input  wire        clk,
    input  wire        we,
    input  wire        re,
    input  wire [7:0]  addr,
    input  wire [31:0] wdata,
    output wire [31:0] rdata
);

  RM_IHPSG13_1P_256x32_c2_bm_bist u_sram (
    .A_CLK       (clk),
    .A_MEN       (1'b1),
    .A_WEN       (we),
    .A_REN       (re),
    .A_ADDR      (addr),
    .A_DIN       (wdata),
    .A_DLY       (1'b1),
    .A_DOUT      (rdata),
    .A_BM        ({32{1'b1}}),
    .A_BIST_CLK  (1'b0),
    .A_BIST_EN   (1'b0),
    .A_BIST_MEN  (1'b0),
    .A_BIST_WEN  (1'b0),
    .A_BIST_REN  (1'b0),
    .A_BIST_ADDR (8'd0),
    .A_BIST_DIN  (32'd0),
    .A_BIST_BM   (32'd0)
  );

endmodule
