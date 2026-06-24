from setuptools import setup

package_name = "sar_cmd_bridge"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
        (
            "share/" + package_name + "/launch",
            ["launch/cmd_vel_udp_bridge.launch.py"],
        ),
        (
            "share/" + package_name + "/config",
            ["config/cmd_vel_bridge.yaml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robin",
    maintainer_email="robin@example.com",
    description="Bridge ROS 2 /cmd_vel to ESP32 over UDP.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "cmd_vel_udp_bridge = sar_cmd_bridge.cmd_vel_udp_bridge:main",
        ],
    },
)
