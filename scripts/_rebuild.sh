#!/bin/bash
cd ~/uav_dog_plume || exit 1
.venv-stl/bin/python scripts/site_layout.py || exit 1
bash scripts/_mesh.sh
