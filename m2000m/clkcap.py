#!/usr/bin/env python3
"""Read-only snapshot of GM107 clock/voltage registers: PWM, all of 0x137000-0x1372ff, 0x1328a0, MPLL 0x132000-0x13207f."""
import mmap, os, struct, sys, json
fd = os.open("/sys/bus/pci/devices/0000:01:00.0/resource0", os.O_RDONLY | os.O_SYNC)
m = mmap.mmap(fd, 16 << 20, mmap.MAP_SHARED, mmap.PROT_READ)
r = lambda a: struct.unpack_from("<I", m, a)[0]
regs = {}
for a in [0x20340, 0x20344, 0x1328a0] + list(range(0x137000, 0x137300, 4)) + list(range(0x132000, 0x132080, 4)):
    regs[f"{a:06x}"] = f"{r(a):08x}"
json.dump(regs, open(sys.argv[1], "w"), indent=0)
