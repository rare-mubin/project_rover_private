from glob import glob
from setuptools import setup

package_name = "rover_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/web", glob("web/*.html")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="The rover: board bridge, web control panel, camera, LCD face",
    license="MIT",
    entry_points={"console_scripts": ["bridge = rover_bridge.bridge_node:main",
                                    "web_monitor = rover_bridge.web_monitor:main",
                                    "face = rover_bridge.face_node:main",
                                    "teleop = rover_bridge.teleop:main",
                                    "twist_keyboard = rover_bridge.teleop:main_twist"]},
)
