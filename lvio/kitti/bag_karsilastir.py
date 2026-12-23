#!/usr/bin/env python3
"""İki ROS1 bag'in ilk N mesajını (bag zamanı ve ham bayt) karşılaştırır (lvio_claude'te). bag_karsilastir.py a.bag b.bag N"""
import sys
import rosbag
def oku(y, n):
    out = []
    for _, m, t in rosbag.Bag(y).read_messages(raw=True):
        out.append((t.to_nsec(), bytes(m[1])))
        if len(out) >= n:
            break
    return out
a, b, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
A, B = oku(a, n), oku(b, n)
print(len(A), len(B), len(A) == len(B) and all(x == y for x, y in zip(A, B)))
