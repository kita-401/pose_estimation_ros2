from glob import glob

from setuptools import setup

package_name = "pose_estimation_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*.pcd")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="kita-401",
    description="6-DoF pose estimation of segmented bin-picked parts for ROS 2",
    license="TODO",
    entry_points={"console_scripts": ["pose_node = pose_estimation_ros2.pose_node:main"]},
)
