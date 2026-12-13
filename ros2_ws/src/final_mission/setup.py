from glob import glob

from setuptools import setup

package_name = "final_mission"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "line_follower = final_mission.line_follower:main",
            "so101_waypoints = final_mission.so101_waypoints:main",
            "mission_manager = final_mission.mission_manager:main",
            "trial_logger = final_mission.trial_logger:main",
            "r1_check = final_mission.r1_check:main",
            "so101_teleop = final_mission.so101_teleop:main",
        ],
    },
)
