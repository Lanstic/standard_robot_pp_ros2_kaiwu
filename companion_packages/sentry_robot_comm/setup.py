from glob import glob

from setuptools import find_packages, setup

package_name = "sentry_robot_comm"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="paimiomio",
    maintainer_email="paimiomio@local",
    description="Jetson side driver for the sentry_ctrl STM32 USB CDC protocol",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "serial_bridge = sentry_robot_comm.serial_bridge:main",
            "imu_frame_rotator = sentry_robot_comm.imu_frame_rotator:main",
        ],
    },
)
