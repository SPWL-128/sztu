from glob import glob
from setuptools import setup

package_name = "exp6_locomotion"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="exp6",
    maintainer_email="exp6@example.com",
    description="A1 native non-RL locomotion supervisor for exp6",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "unitree_supervisor = exp6_locomotion.unitree_supervisor:main",
        ],
    },
)
