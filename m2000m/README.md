# Quadro M2000M (GM107, 10de:13b0, subsystem 1028:06d9): evidence behind the `m2000m-perf` boost profile

Every register value here came from **read-only** BAR0 reads: `mmap` of `resource0` with `PROT_READ` (`clkcap.py`, `clkregs.py`, included). No register was written, and nothing was traced. No mmiotrace, kprobe or replay of the stock driver was used. Category [O].

| file | what | used for |
|---|---|---|
| `stock-580.196.07-idle-P8.json` | stock 580.196.07 at idle (P8) | reference |
| `stock-580.196.07-load-P0.json` | stock 580.196.07 under a CUDA load (P0) | HUBK07/HUBK06 coefficients and sources, P0 duty `0x4c` |
| `nvidia_rs-entry-before-boost.txt` | `nvidia_rs` after the stock-prepared handoff, before any boost | `M2000M_BASELINE` entry state: GPC PLL `0x10010`, coefficients `0x21408`, routes and dividers |
| `nvidia_rs-r10-refused-entry-duty-0x32.txt` | a boot whose entry duty was `0x32` (the exact-match profile refused it) | entry duty range `0x32..0x34` (`0x34` was seen on another boot) |
| `nvidia_rs-after-boost-r11.txt` | `nvidia_rs` after a verified boost | check against stock P0 |
| `stock-580.196.07-nvidia-smi-temperature.txt` | `nvidia-smi -q -d TEMPERATURE` under stock | the 92 °C hold threshold ("GPU Target Temperature") |

Other sources:
- The GPC target (N = 40, SDM −8, 1137 MHz) is VBIOS Virtual P-state Table row 0.
- The 85 °C exit threshold is my own hysteresis, not from stock.
- The transition sequence itself is from #798/#1201/#1303 (static REA, h4rm0n1c).

Kernel: 7.0.0-48-generic, stock 580.196.07.
