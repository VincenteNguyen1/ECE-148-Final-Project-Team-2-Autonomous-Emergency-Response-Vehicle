from setuptools import setup

package_name = "ece148_control"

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
    description="Prioritize ROS 2 drive commands and forward them to Donkeycar.",
    license="MIT",
    entry_points={"console_scripts": ["drive_arbiter_node = ece148_control.drive_arbiter_node:main"]},
)
