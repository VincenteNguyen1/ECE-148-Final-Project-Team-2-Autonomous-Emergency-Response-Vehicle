from setuptools import setup

package_name = "ece148_compartment"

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
    description="Gesture filtering and Arduino Mega servo bridge.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "gesture_processor_node = ece148_compartment.gesture_processor_node:main",
            "mega_servo_node = ece148_compartment.mega_servo_node:main",
        ],
    },
)
