from setuptools import setup

package_name = "ece148_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/models", ["models/gesture_recognizer.task"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ECE-148 project team",
    maintainer_email="student@example.com",
    description="OAK-D Lite ROS 2 camera and MediaPipe gesture inference nodes.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "oak_image_node = ece148_vision.oak_image_node:main",
            "gesture_inference_node = ece148_vision.gesture_inference_node:main",
        ],
    },
)
