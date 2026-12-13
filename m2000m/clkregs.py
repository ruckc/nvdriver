#!/usr/bin/env python3
"""Read-only dump of GM107 clock-related BAR0 ranges (GPC PLL 0x137000.., clock source 0x137100.., MPLL 0x132000..)."""
import mmap, os, struct, sys
fd = os.open("/sys/bus/pci/devices/0000:01:00.0/resource0", os.O_RDONLY | os.O_SYNC)
m = mmap.mmap(fd, 16 << 20, mmap.MAP_SHARED, mmap.PROT_READ)
r = lambda a: struct.unpack_from("<I", m, a)[0]
for base, n in ((0x137000, 0x30), (0x137100, 0x80), (0x137250, 0x30), (0x132000, 0x40), (0x10f000, 0x10)):
    print(" ".join(f"{base+i:06x}={r(base+i):08x}" for i in range(0, n, 4)))
c = r(0x137004); M, N, PL = c & 0xff, (c >> 8) & 0xff, (c >> 16) & 0x3f
print(f"gpcpll cfg={r(0x137000):08x} coef={c:08x} M={M} N={N} PL={PL}")
