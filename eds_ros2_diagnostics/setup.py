# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
from glob import glob

from setuptools import find_packages, setup

package_name = "eds_ros2_diagnostics"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["schema/*.json", "schema/*.md"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Xaloqi",
    maintainer_email="contact@xaloqi.com",
    description="EDS fault memory on /diagnostics, configured from eds_description.json (read-only).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "eds_diagnostics = eds_ros2_diagnostics.node:main",
        ],
    },
)
