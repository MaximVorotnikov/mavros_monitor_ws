from setuptools import setup

package_name = "mavros_monitor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/mavros_udp.launch.py"]),
        ("share/" + package_name, ["config/mavros_udp.env.example"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="max",
    maintainer_email="max@example.com",
    description="MAVROS UDP helpers and local position monitor",
    license="MIT",
    entry_points={
        "console_scripts": [
            "local_position_echo = mavros_monitor.local_position_echo:main",
            "local_position_ned_echo = mavros_monitor.local_position_ned_echo:main",
            "orb_scale_body_local = mavros_monitor.orb_scale_body_local:main",
        ],
    },
)
