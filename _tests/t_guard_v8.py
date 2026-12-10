import json
import time

import numpy as np

from click_nav_v8 import map_guard as mg

ROOT = "/home/cdb/uav_dog_plume/ros2_ws/src/click_nav_v8"
meta = json.load(open(ROOT + "/config/static_navigation_map_v8.json"))
nx, ny, nz = meta["shape"]
cell = meta["cell_m"]
origin = meta["origin"]
states = np.frombuffer(open(ROOT + "/" + meta["known_grid"]["file"], "rb").read(), np.uint8).reshape(nx, ny, nz)
ground = np.frombuffer(open(ROOT + "/" + meta["ground_grid"]["file"], "rb").read(), np.uint8).reshape(nx, ny)

prims, info = mg.load_prims("/home/cdb/uav_dog_plume/worlds/v8_geometry.json")
t0 = time.time()
built = mg.build_guard(states, ground, prims, cell, origin, (nx, ny, nz),
                       tuple(meta["ground_band_m"]),
                       dog_radius=0.35, uav_radius=0.65, uav_layers=(4, 32), depth=3)
print("build %.2f s" % (time.time() - t0))
dg = built["dog"]["guard"]
print("dog guard cells", int(dg.sum()), "of free", int((ground == 1).sum()))
print("dog guard outside free:", int((dg & (ground != 1)).sum()))
dr = built["drone"]["guard"]
print("drone guard cells", int(dr.sum()), "of free", int((states == 1).sum()))
print("drone guard outside free:", int((dr & (states != 1)).sum()))
print(json.dumps(built["dog"]["stats"]["witnesses"][:3], indent=1))
