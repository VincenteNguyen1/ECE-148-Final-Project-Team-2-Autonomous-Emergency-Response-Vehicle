from setuptools import setup

package_name = "ece148_gps_bridge"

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
    description="Publish NMEA GGA fixes from the Point One NTRIP TCP stream.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "ntrip_gps_node = ece148_gps_bridge.ntrip_gps_node:main",
        ],
    },
)
