/*
 * Copyright (c) 2026 Hashin Israq
 * SPDX-License-Identifier: Apache-2.0
 *
 * cham_host_spi: SPI target (mode 0, MSB first) -> cham_core host bus, with bursts.
 *
 * A frame is one 16-bit header followed by any number of 32-bit data words while CS_N
 * stays low (a burst):
 *   header  [15:12] CMD  [11:9] ENG  [8:0] ADDR
 *   word    [31:0]  DATA
 * Every complete data word is one transaction with the header's CMD and ENG. ADDR
 * auto-increments after each word for WR_IMEM, WR_CFG and RD_DBG, so a whole program,
 * all config registers or all debug registers move in one burst.
 *
 * MISO:
 *   during the header: 16-bit status, snapshot when CS_N falls
 *                      ([2:0] TX FIFO full, [6:4] RX FIFO not empty, [10:8] IRQ)
 *   during each word:  read data of that word (RD_RXF, RD_STATUS, RD_DBG), else 0.
 * Reads are prefetched through the core's side-effect-free peek port when the word
 * starts. RD_RXF pops the FIFO only when the word completes, and only if it was not
 * empty at the start of the word: a word cut short by CS_N rising pops nothing, and an
 * empty FIFO reads as 0 without losing a word pushed meanwhile.
 *
 * SCK, CS_N and MOSI are sampled by clk through 2-flop synchronizers; MISO changes
 * 3-4 clk cycles after a rising SCK edge (5-6 at a word boundary); the host samples it
 * on the next rising edge.
 * Requirements: SCK period >= 8 clk cycles (high and low >= 3 each), CS_N low >= 4 clk
 * before the first rising SCK edge, CS_N high >= 4 clk between frames.
 * A word cut short by CS_N rising is discarded.
 */
`default_nettype none

module cham_host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        spi_sck,
    input  wire        spi_cs_n,
    input  wire        spi_mosi,
    output reg         spi_miso,
    // transaction to the core
    output reg         h_valid,
    output reg  [3:0]  h_cmd,
    output reg  [3:0]  h_eng,
    output reg  [8:0]  h_addr,
    output reg  [31:0] h_data,
    input  wire [15:0] status,
    // read prefetch (peek) from the core
    output wire [3:0]  pk_cmd,
    output wire [3:0]  pk_eng,
    output wire [8:0]  pk_addr,
    input  wire [31:0] pk_rdata,
    input  wire        pk_rx_nempty
);
  localparam WR_IMEM = 4'd1, WR_CFG = 4'd2, RD_RXF = 4'd4, RD_DBG = 4'd9;

  reg [2:0]  sck_s, cs_s;
  reg [1:0]  mosi_s;
  reg [30:0] sr;            // received bits
  reg [4:0]  bitcnt;        // bits of the current header / word received so far
  reg        hdr_done;
  reg [3:0]  cmd;
  reg [2:0]  eng;
  reg [8:0]  addr;
  reg [30:0] tx;            // MISO bits still to send after the current one
  reg        load0, load;   // load the prefetched word 2 cycles after a word ends
                            // (after an RD_RXF pop has taken effect)
  reg        rx_ok;         // RD_RXF: FIFO was not empty when the word started

  wire sck_rise  = sck_s[1] & ~sck_s[2];
  wire cs_active = ~cs_s[1];
  wire cs_fall   = ~cs_s[1] & cs_s[2];
  wire [31:0] in_word = {sr, mosi_s[1]};

  assign pk_cmd  = cmd;
  assign pk_eng  = {1'b0, eng};
  assign pk_addr = addr;

  always @(posedge clk) begin
    if (!rst_n) begin
      sck_s <= 3'b000; cs_s <= 3'b111; mosi_s <= 2'b00;
      sr <= 31'h0; bitcnt <= 5'd0; hdr_done <= 1'b0;
      cmd <= 4'h0; eng <= 3'h0; addr <= 9'h0;
      tx <= 31'h0; load0 <= 1'b0; load <= 1'b0; rx_ok <= 1'b0; spi_miso <= 1'b0;
      h_valid <= 1'b0; h_cmd <= 4'h0; h_eng <= 4'h0; h_addr <= 9'h0; h_data <= 32'h0;
    end else begin
      sck_s  <= {sck_s[1:0], spi_sck};
      cs_s   <= {cs_s[1:0], spi_cs_n};
      mosi_s <= {mosi_s[0], spi_mosi};
      h_valid <= 1'b0;
      load0   <= 1'b0;
      load    <= load0;

      if (load) begin                       // first bit of a new word: prefetched read
        spi_miso <= pk_rdata[31];
        tx       <= pk_rdata[30:0];
        rx_ok    <= pk_rx_nempty;
      end

      if (cs_fall) begin
        bitcnt <= 5'd0; hdr_done <= 1'b0;
        spi_miso <= status[15];
        tx <= {status[14:0], 16'h0};
      end else if (cs_active && sck_rise) begin
        sr       <= in_word[30:0];
        spi_miso <= tx[30];
        tx       <= {tx[29:0], 1'b0};
        bitcnt   <= bitcnt + 5'd1;
        if (!hdr_done) begin
          if (bitcnt == 5'd15) begin        // header complete
            {cmd, eng, addr} <= in_word[15:0];
            hdr_done <= 1'b1;
            bitcnt   <= 5'd0;
            load0    <= 1'b1;
          end
        end else if (bitcnt == 5'd31) begin // data word complete
          bitcnt <= 5'd0;
          load0  <= 1'b1;
          h_valid <= (cmd == RD_RXF) ? rx_ok : 1'b1;
          h_cmd   <= cmd;
          h_eng   <= {1'b0, eng};
          h_addr  <= addr;
          h_data  <= in_word;
          if (cmd == WR_IMEM || cmd == WR_CFG || cmd == RD_DBG) addr <= addr + 9'd1;
        end
      end
    end
  end

`ifdef FORMAL
  // formal properties (formal/run.sh): proved for all depths with k-induction
  reg f_past = 1'b0;
  always @(posedge clk) f_past <= 1'b1;
  always @(*) if (!f_past) assume (!rst_n);
  always @(posedge clk) if (f_past && rst_n) begin
    // at most one host transaction per clock, never two in a row
    if ($past(rst_n)) assert (!(h_valid && $past(h_valid)));
    // a transaction only completes a data word after a full header in this frame
    if (h_valid) assert ($past(hdr_done) && $past(cs_active));
    // bit counters stay in range: 16 header bits, then 32-bit words
    assert (hdr_done || bitcnt <= 5'd15);
    // the prefetch load comes exactly 2 clocks after a header or word completes
    if ($past(rst_n)) assert (load == $past(load0));
    // ADDR changes only when a header is taken, or after a word of a burst command
    if ($past(rst_n) && addr != $past(addr))
      assert ($past(f_hdr_cap) ||
              ($past(f_word_end) && (cmd == WR_IMEM || cmd == WR_CFG || cmd == RD_DBG)));
  end
  wire f_step     = !cs_fall && cs_active && sck_rise;

  // independent model of the frame: bits since CS_N fell (0-15 header, then 16-47 repeat
  // for every 32-bit word) and the last 32 MOSI bits sampled
  reg [5:0]  f_n;
  reg [31:0] f_sr;
  always @(posedge clk) begin
    if (!rst_n) begin
      f_n <= 6'd0; f_sr <= 32'h0;
    end else begin
      if (cs_fall) f_n <= 6'd0;
      else if (f_step) begin
        f_n  <= (f_n == 6'd47) ? 6'd16 : f_n + 6'd1;
        f_sr <= {f_sr[30:0], mosi_s[1]};
      end
    end
  end
  always @(posedge clk) if (f_past && rst_n) begin
    assert (f_n <= 6'd47);
    assert (hdr_done == (f_n >= 6'd16));
    assert (bitcnt == (hdr_done ? f_n - 6'd16 : f_n));
    assert (sr == f_sr[30:0]);
    if ($past(rst_n)) begin
      // a header is decoded from exactly the 16 bits after CS_N fell
      if ($past(f_hdr_cap)) assert ({cmd, eng, addr} == f_sr[15:0]);
      // a transaction is exactly the 32 bits of one data word
      if (h_valid) assert ($past(f_n) == 6'd47 && $past(f_step) && h_data == f_sr);
      // a word completes as a transaction, except an RD_RXF whose prefetch saw an empty
      // FIFO: that read returned 0, so it must not pop
      if ($past(f_word_end)) assert (h_valid == ($past(cmd) != RD_RXF || $past(rx_ok)));
      if (h_valid && h_cmd == RD_RXF) assert ($past(rx_ok));
      if ($past(load)) assert (rx_ok == $past(pk_rx_nempty));
    end
  end
  wire f_hdr_cap  = f_step && !hdr_done && bitcnt == 5'd15;
  wire f_word_end = f_step && hdr_done && bitcnt == 5'd31;
`endif

endmodule
