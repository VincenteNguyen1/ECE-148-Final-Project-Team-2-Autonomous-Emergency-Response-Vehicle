from setuptools import setup

package_name = "ece148_navigation"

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
    description="GPS ping goal validation and ENU projection.",
    license="MIT",
    entry_points={"console_scripts": [
        "ping_navigation_node = ece148_navigation.ping_navigation_node:main",
        "gps_course_node = ece148_navigation.gps_course_node:main",
    ]},
)
