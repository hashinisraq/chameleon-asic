/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * Chameleon: programmable protocol engine. 3 pin engines, each with a 512 x 32 IHP SRAM
 * program memory, and a host SPI target with bursts.
 * Pinout:
 *   ui[0]  HOST_SCK    ui[1] HOST_CS_N   ui[2] HOST_MOSI   uo[7] HOST_MISO
 *   ui[7:3]  engine pins 0..4   (input)
 *   uo[6:0]  engine pins 5..11  (output)
 *   uio[7:0] engine pins 12..19 (bidirectional)
 */
`default_nettype none
/* verilator lint_off DECLFILENAME */

module tt_um_hashinisraq_chameleon (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  wire        h_valid;
  wire [3:0]  h_cmd, h_eng, pk_cmd, pk_eng;
  wire [8:0]  h_addr, pk_addr;
  wire [31:0] h_data, pk_rdata;
  wire [15:0] h_status;
  wire        pk_rx_nempty;
  wire        miso;

  cham_host_spi u_spi (
    .clk          (clk),
    .rst_n        (rst_n),
    .spi_sck      (ui_in[0]),
    .spi_cs_n     (ui_in[1]),
    .spi_mosi     (ui_in[2]),
    .spi_miso     (miso),
    .h_valid      (h_valid),
    .h_cmd        (h_cmd),
    .h_eng        (h_eng),
    .h_addr       (h_addr),
    .h_data       (h_data),
    .status       (h_status),
    .pk_cmd       (pk_cmd),
    .pk_eng       (pk_eng),
    .pk_addr      (pk_addr),
    .pk_rdata     (pk_rdata),
    .pk_rx_nempty (pk_rx_nempty)
  );

  /* verilator lint_off PINCONNECTEMPTY */
  cham_core #(.N(3)) u_core (
    .clk          (clk),
    .rst_n        (rst_n),
    .pin_in_lo    (ui_in[7:3]),
    .uio_in       (uio_in),
    .uo_pins      (uo_out[6:0]),
    .uio_out      (uio_out),
    .uio_oe       (uio_oe),
    .h_valid      (h_valid),
    .h_cmd        (h_cmd),
    .h_eng        (h_eng),
    .h_addr       (h_addr),
    .h_data       (h_data),
    .h_rdata      (),
    .pk_cmd       (pk_cmd),
    .pk_eng       (pk_eng),
    .pk_addr      (pk_addr),
    .pk_rdata     (pk_rdata),
    .pk_rx_nempty (pk_rx_nempty),
    .h_status     (h_status),
    .dbg_flat     (),
    .flags        ()
  );
  /* verilator lint_on PINCONNECTEMPTY */

  assign uo_out[7] = miso;

  wire _unused = &{ena, 1'b0};

endmodule
