#!/usr/bin/env python3
"""Decode a v4 GADEN result snapshot and print the values the player should return."""
import struct, sys, zlib
import numpy as np

NX, NY, NZ = 120, 80, 30
NCELL = NX * NY * NZ
X0, Y0, Z0 = -50.0, -40.0, 0.0
BASE = ("/home/cdb/uav_dog_plume/gaden_projects/plant_v4/"
        "environment_configurations/config1/simulations/sim_v4_nh3/result/iteration_%d")


def decode(path):
    raw = open(path, "rb").read()
    assert raw[:12] == b"GADEN_RESULT"
    usize = struct.unpack("<Q", raw[14:22])[0]
    buf = zlib.decompress(raw[22:])
    assert len(buf) == usize, (len(buf), usize)
    off = len(buf) - NCELL * 4 - 8
    n = struct.unpack("<Q", buf[off:off + 8])[0]
    assert n == NCELL, n
    return np.frombuffer(buf[off + 8:], dtype="<f4").reshape(NZ, NY, NX)


def at(a, x, y, z):
    i = int(x - X0); j = int(y - Y0); k = int(z - Z0)
    return float(a[k, j, i])


for it in (20, 40, 87):
    a = decode(BASE % it)
    print("iteration=%d  t=%ds" % (it, it * 2))
    for p in [(22.0, -19.5, 0.6), (24.0, -19.5, 0.6), (28.0, -19.5, 0.6),
              (35.0, -19.5, 0.6), (40.0, -19.5, 0.6)]:
        print("   %-22s %.3f ppm" % (str(p), at(a, *p)))
    print("   peak %.1f ppm at %s" % (a.max(), np.unravel_index(a.argmax(), a.shape)))
    print("   cells>0.1 = %d   sum=%.0f" % ((a > 0.1).sum(), a.sum()))
