from glob import glob

from setuptools import setup

package_name = "godot_bridge_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.xml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="godot-sensor-bridge",
    maintainer_email="noreply@example.com",
    description="Republishes the Godot sensor bridge frame stream as sensor_msgs/Image and CameraInfo.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge_node = godot_bridge_ros.bridge_node:main",
        ],
    },
)
