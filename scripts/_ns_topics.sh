#!/bin/bash
# Namespace the B2's gz topics and verify the edit landed.
#
# Why this is a patch and not a rewrite: models/b2_simple/model.sdf is 120 lines
# of hand-tuned geometry, and rewriting it to change two strings is how the
# <collision> blocks get lost.  (That is the exact failure the brief warned
# about: a model without <collision> makes the dog fall through the ground.)
set +u
F=$HOME/uav_dog_plume/models/b2_simple/model.sdf
cp "$F" "$F.bak"

sed -i 's|<topic>cmd_vel</topic>|<topic>/b2/cmd_vel</topic>|'        "$F"
sed -i 's|<odom_topic>odom</odom_topic>|<odom_topic>/b2/odom</odom_topic>|' "$F"

echo "=== diff ==="
diff "$F.bak" "$F"
echo
echo "=== collision / inertial sanity ==="
printf 'collision blocks : %s\n' "$(grep -c '<collision' "$F")"
printf 'visual blocks    : %s\n' "$(grep -c '<visual' "$F")"
printf 'inertial blocks  : %s\n' "$(grep -c '<inertial' "$F")"
printf 'imu sensors      : %s\n' "$(grep -c 'type="imu"' "$F")"
echo
echo "=== xmllint ==="
if command -v xmllint >/dev/null 2>&1; then
    xmllint --noout "$F" && echo "  well-formed"
else
    python3 -c "import xml.dom.minidom,sys; xml.dom.minidom.parse('$F'); print('  well-formed (python)')"
fi
rm -f "$F.bak"
