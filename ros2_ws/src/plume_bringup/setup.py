import os
from glob import glob

from setuptools import setup

package_name = "plume_bringup"

setup(
    name=package_name,
    version="0.3.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="uav_dog_plume",
    maintainer_email="none@example.com",
    description="Bring-up for the chemical plant plume simulation",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "plume_sensor = plume_bringup.plume_sensor:main",
            "patrol = plume_bringup.patrol:main",
            "uav_trail = plume_bringup.uav_trail:main",
            "plume_volume = plume_bringup.plume_volume:main",
            "plume_dashboard = plume_bringup.plume_dashboard:main",
            "ste_estimator = plume_bringup.ste_estimator:main",
            "fly_to = plume_bringup.fly_to:main",
            "gas_display = plume_bringup.gas_display:main",
            "gas_track_recorder = plume_bringup.gas_track_recorder:main",
        ],
    },
)
