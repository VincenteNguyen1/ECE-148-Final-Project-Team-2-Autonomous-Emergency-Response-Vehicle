from setuptools import setup

package_name = "ece148_vast_ping"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ECE-148 project team",
    maintainer_email="student@example.com",
    description="VAST ping MQTT subscriber ROS 2 node.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "vast_ping_node = ece148_vast_ping.vast_ping_node:main",
        ],
    },
)
