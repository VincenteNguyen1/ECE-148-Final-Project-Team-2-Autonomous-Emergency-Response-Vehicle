from setuptools import setup

package_name = "ece148_approach"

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
    description="OAK person observation and supervised approach controller.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "person_detection_node = ece148_approach.person_detection_node:main",
            "approach_controller_node = ece148_approach.approach_controller_node:main",
        ],
    },
)
