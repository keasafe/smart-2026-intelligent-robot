from glob import glob
from setuptools import find_packages, setup


package_name = "smart_perception"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ros-industrial",
    maintainer_email="olmer@gmail.com",
    description="Square-object point-cloud filter for MoveIt OctoMap",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "table_cloud_filter = smart_perception.table_cloud_filter:main",
            "table_octomap = smart_perception.table_octomap:main",
        ],
    },
)
