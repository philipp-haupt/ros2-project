from setuptools import find_packages, setup

package_name = "object_detection"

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
    maintainer="Project team",
    maintainer_email="student@example.com",
    description="RGB-D color object detection for the MuJoCo workcell.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "object_detection_node = object_detection.node:main",
        ],
    },
)
