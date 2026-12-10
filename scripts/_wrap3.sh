#!/usr/bin/env bash
exec >/tmp/plot.log 2>&1
cd /home/cdb/uav_dog_plume || exit 1
/usr/bin/python3 scripts/plot_plume.py plume_export
echo "exit=$?"
