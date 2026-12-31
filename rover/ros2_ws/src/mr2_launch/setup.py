from setuptools import find_packages, setup
from glob import glob

package_name = "mr2_launch"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.json") + glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/bench", glob("bench/*.yaml") + glob("bench/*.xacro")),
        (f"share/{package_name}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="mr2",
    maintainer_email="gmmyung@kaist.ac.kr",
    description="MR2 vehicle bringup and bench tests",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "static_joint_state_publisher = mr2_launch.static_joint_state_publisher:main",
        ],
    },
)
