#!/usr/bin/env bash
exec >/tmp/probe2.log 2>&1
/usr/bin/python3 /home/cdb/uav_dog_plume/scripts/_probe2.py
echo "exit=$?"
