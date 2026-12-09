# Functional coverage of the random lockstep test

12 seeds x 3000 cycles (as the RTL test with SEEDS=12; its default is 6).
**145 of 157 coverage points hit (92.4 %).**

| Group | Hit | Points not hit |
|---|---|---|
| JMP taken | 8 of 8 |  |
| JMP not taken | 7 of 7 |  |
| WAIT | 6 of 7 | flag 0 |
| IN | 9 of 10 | stall (RX full) |
| OUT | 10 of 10 |  |
| PUSH/PULL | 8 of 10 | push stall, pull stall |
| MOV | 56 of 64 | x <- x, x <- crc, crc <- y, crc <- null, crc <- isr, pc <- osr, osr <- pins, osr <- status |
| MOV op | 3 of 3 |  |
| SET | 4 of 4 |  |
| SYS | 7 of 7 |  |
| count | 3 of 3 |  |
| side-set | 1 of 1 |  |
| delay | 2 of 2 |  |
| line code | 6 of 6 |  |
| fetch | 6 of 6 |  |
| host | 5 of 5 |  |
| clock | 3 of 3 |  |
| pins | 1 of 1 |  |

Points not hit by the random test are covered by directed tests where noted in docs/verification.md.
