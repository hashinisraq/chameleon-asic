# Mutation testing report

15 of 15 mutants killed (SEEDS=4).

| # | Deliberate bug | File | Result | Caught by |
|---|---|---|---|---|
| 1 | fetch: prefetched word used without checking its address | src/cham_engine.v | killed | verif: test_fetch_pipeline |
| 2 | fetch: an issue due during a refill is dropped | src/cham_engine.v | killed | verif: test_fetch_pipeline, test_random_lockstep |
| 3 | fetch: an IMEM write does not empty the pipeline | src/cham_engine.v | killed | verif: test_fetch_pipeline, test_imem_host_write_rules |
| 4 | EXEC: program instruction not restored | src/cham_engine.v | killed | verif: test_fetch_pipeline, test_random_lockstep |
| 5 | JMP !x / x--: zero flag from the old X | src/cham_engine.v | killed | verif: test_fetch_pipeline, test_jump_conditions |
| 6 | JMP x--: no decrement | src/cham_engine.v | killed | verif: test_fetch_pipeline, test_jump_conditions, test_long_program_high_addresses, test_new_protocols_lockstep, test_random_lockstep, test_rx_pop_timing, test_three_protocols_lockstep, test_uart_tx_v1_program |
| 7 | RX FIFO: only 3 entries usable | src/cham_engine.v | killed | verif: test_rx_pop_timing |
| 8 | TX FIFO: write into a full FIFO accepted | src/cham_engine.v | killed | verif: test_random_lockstep |
| 9 | autopull one bit late | src/cham_engine.v | killed | verif: test_crc32_ethernet, test_new_protocols_lockstep, test_random_lockstep, test_three_protocols_lockstep |
| 10 | wrap ignored | src/cham_engine.v | killed | verif: test_crc32_ethernet, test_fetch_pipeline, test_new_protocols_lockstep, test_random_lockstep, test_rx_pop_timing, test_three_protocols_lockstep, test_uart_tx_v1_program |
| 11 | CRC: wrong polynomial bit | src/cham_engine.v | killed | verif: test_crc32_ethernet, test_new_protocols_lockstep, test_random_lockstep |
| 12 | pins: a lower engine's 1 wins over a higher engine | src/cham_core.v | killed | verif: test_random_lockstep |
| 13 | inputs: one synchronizer stage missing | src/cham_core.v | killed | verif: test_random_lockstep |
| 14 | SPI: RD_RXF pops a word that arrived during the read | src/cham_host_spi.v | killed | test: test_rx_read_while_words_arrive |
| 15 | SPI: no auto-increment in WR_CFG bursts | src/cham_host_spi.v | killed | test: test_debug_burst, test_fifo_bursts, test_host_driver_frames, test_rx_read_while_words_arrive, test_spi_fast_sck, test_uart_tx |
