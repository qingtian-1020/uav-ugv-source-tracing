#!/bin/bash
echo "=== compiler / build processes ==="
ps -eo pid,ppid,etime,pcpu,comm --sort=-pcpu | grep -E 'cc1plus|g\+\+|make|ninja|cmake|colcon|ld' | head -20

echo
echo "=== children of colcon ==="
CPID=$(pgrep -x colcon | head -1)
echo "colcon pid = $CPID"
if [ -n "$CPID" ]; then
    ps --ppid "$CPID" -o pid,etime,pcpu,args --no-headers 2>/dev/null | cut -c1-200
fi

echo
echo "=== full process count ==="
ps -e --no-headers | wc -l

echo
echo "=== what cmake dirs exist under gaden_common ==="
ls "$HOME/uav_dog_plume/gaden_ws/build/gaden_common" 2>/dev/null | head

echo
echo "=== last lines of the colcon log ==="
tail -20 "$HOME/uav_dog_plume/gaden_ws/log/latest_build/gaden_common/stdout_stderr.log" 2>/dev/null
