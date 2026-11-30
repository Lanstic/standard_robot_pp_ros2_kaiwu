from setuptools import find_packages, setup

package_name = "sentry_keyboard_teleop"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="paimiomio",
    maintainer_email="paimiomio@example.com",
    description="Keyboard teleop for the sentry chassis",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "keyboard_teleop = sentry_keyboard_teleop.keyboard_teleop:main",
            "gimbal_yaw_jog = sentry_keyboard_teleop.gimbal_yaw_jog:main",
            "gimbal_jog = sentry_keyboard_teleop.gimbal_yaw_jog:main",
        ],
    },
)
