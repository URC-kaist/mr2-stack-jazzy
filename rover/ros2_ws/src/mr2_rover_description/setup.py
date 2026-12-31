import os
from glob import glob
from setuptools import find_packages, setup

package_name = "mr2_rover_description"

config_data_files = []
for root, _, files in os.walk("config"):
    if files:
        dest = os.path.join("share", package_name, root)
        config_data_files.append(
            (dest, [os.path.join(root, f) for f in files])
        )

mesh_data_files = []
for root, _, files in os.walk("meshes"):
    if files:
        dest = os.path.join("share", package_name, root)
        mesh_data_files.append(
            (dest, [os.path.join(root, f) for f in files])
        )

assets = []
for directory in ("2026", "2027", "common"):
    for root, _, files in os.walk(directory):
        # A symlink-install build tree can still contain dangling links after a move.
        paths = [os.path.join(root, f) for f in sorted(files)]
        paths = [path for path in paths if os.path.isfile(path)]
        if paths:
            assets.append((os.path.join("share", package_name, root), paths))

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/urdf", glob("urdf/*.xacro")),
        (f"share/{package_name}/ros2_control", glob("ros2_control/*.xacro")),
        (f"share/{package_name}/worlds", glob("worlds/*")),
        (f"share/{package_name}", ["package.xml", "model.config"]),
        *config_data_files,
        *mesh_data_files,
        *assets,
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="mr2",
    maintainer_email="mr2@todo.todo",
    description="Robot description and ros2_control assets for the MR2 rover.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "static_joint_state_publisher = mr2_rover_description.static_joint_state_publisher:main",
        ],
    },
)
