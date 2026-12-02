#!/usr/bin/env python3
"""Convert a raw binary into the byte-per-token hex file read by $readmemh."""
import sys

data = open(sys.argv[1], "rb").read()
data += b"\x00" * (-len(data) % 4)
with open(sys.argv[2], "w") as f:
    for i in range(0, len(data), 4):
        f.write(" ".join(f"{b:02x}" for b in data[i:i + 4]) + "\n")
print(f"{sys.argv[2]}: {len(data)} bytes")
