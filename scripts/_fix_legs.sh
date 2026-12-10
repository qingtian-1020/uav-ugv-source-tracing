#!/bin/bash
# Two fixes, both found by actually running the stack.
#
# 1. gz topics and leg friction
#    The placeholder B2 is a rigid box with four rigid legs.  With default
#    friction the legs grip the ground and VelocityControl cannot drive it: the
#    model wedges in place and /b2/odom stops changing (observed: frozen at
#    13.19, 9.60 for 140 s).  Setting mu near zero on the leg collisions only -
#    the trunk keeps normal friction so it still cannot tunnel through walls -
#    makes the model slide like a kinematic base, which is what VelocityControl
#    expects.
#
# 2. ROS topic names
#    create_publisher("gas_ppm") resolves against the node NAMESPACE, not the
#    node name.  With no namespace that is "/gas_ppm", not "/plume_sensor/gas_ppm",
#    so every consumer subscribing to the documented name gets silence.
set +u
F=$HOME/uav_dog_plume/models/b2_simple/model.sdf
cp "$F" "$F.bak"

python3 - "$F" <<'PY'
import re
import sys

path = sys.argv[1]
text = open(path).read()

# add a low-friction surface to each leg collision, leaving the trunk alone
fric = """<surface><friction><ode><mu>0.02</mu><mu2>0.02</mu2></ode></friction></surface>"""
for leg in ("leg_fl", "leg_fr", "leg_rl", "leg_rr"):
    pat = re.compile(
        r'(<collision name="%s">.*?)(</collision>)' % leg, re.S)

    def repl(m):
        if "<surface>" in m.group(1):
            return m.group(0)
        return m.group(1) + "        " + fric + "\n      " + m.group(2)

    text, n = pat.subn(repl, text)
    print(f"  {leg}: patched={n}")

open(path, "w").write(text)
PY

echo
echo "=== leg collisions now ==="
grep -A4 'collision name="leg_fl"' "$F" | head -8

echo
echo "=== well-formed? ==="
python3 -c "import xml.dom.minidom as m; m.parse('$F'); print('  OK')"
rm -f "$F.bak"
