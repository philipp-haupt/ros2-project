from setuptools import find_packages, setup

package_name = "task_planning"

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
    maintainer="Philipp Haupt",
    maintainer_email="haph1030@h-ka.de",
    description="ROS 2 pick-and-place task planner for the MuJoCo workcell.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planning_node = task_planning.node:main",
        ],
    },
)
