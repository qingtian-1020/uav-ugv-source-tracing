#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Re-write the 0/ fields of cfd/site_v4 without touching the mesh.

The mesh stage used to clean with `rm -rf ... [0-9]*`, which also deleted the
`0` time directory.  This restores it from scripts/v4/make_case_v4.py.
"""
import os
import sys

sys.path.insert(0, os.path.expanduser("~/uav_dog_plume/scripts/v4"))
import make_case_v4 as m

d = os.path.join(m.CASE, "0")
os.makedirs(d, exist_ok=True)
for name, txt in (("U", m.f_u()), ("p", m.f_p()), ("k", m.f_k()),
                  ("epsilon", m.f_eps()), ("nut", m.f_nut())):
    open(os.path.join(d, name), "w", newline="\n").write(txt)
    print("wrote 0/%s (%d bytes)" % (name, len(txt)))
