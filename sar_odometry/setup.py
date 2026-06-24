from setuptools import find_packages, setup

package_name = "sar_odometry"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/udp_odometry.launch.py"]),
        ("share/" + package_name + "/config", ["config/odometry.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robin",
    maintainer_email="robin@localhost",
    description="Receive SAR robot ESP32 encoder and IMU odometry over UDP.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "udp_odometry_node = sar_odometry.udp_odometry_node:main",
        ],
    },
)
