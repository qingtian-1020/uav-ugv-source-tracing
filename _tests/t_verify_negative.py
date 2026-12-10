import json
import shutil
from pathlib import Path

from click_nav_v8 import map_verify

R = Path("/home/cdb/uav_dog_plume/ros2_ws/install/click_nav_v8/share/click_nav_v8")
base = json.loads((R / "config/static_navigation_map_v8.json").read_text())


def run(name, mutate):
    m = json.loads(json.dumps(base))
    mutate(m)
    rep = map_verify.verify(R, m, require_guard=True)
    fatal = [i for i in rep["issues"] if i["level"] == "fatal"]
    warn = [i for i in rep["issues"] if i["level"] == "warn"]
    print(f"{name:34} ok={str(rep['ok']):5} fatal={len(fatal)} warn={len(warn)}"
          + ("" if not fatal else f"  -> {fatal[0]['field']}"))
    return rep


run("baseline", lambda m: None)
run("known sha 改错", lambda m: m["known_grid"].__setitem__("sha256", "0" * 64))
run("guard sha 改错", lambda m: m["safety_guard"].__setitem__("sha256", "1" * 64))
run("guard 缺失(不给证明)", lambda m: m.pop("safety_guard"))
run("prims_digest 改错(几何变了)", lambda m: m.__setitem__("prims_digest", "2" * 64))
run("world sha 改错(只降级)", lambda m: m["world_file"].__setitem__("sha256", "3" * 64))
run("shape 改错", lambda m: m.__setitem__("shape", [340, 340, 40]))
run("ground sha 改错", lambda m: m["ground_grid"].__setitem__("sha256", "4" * 64))
