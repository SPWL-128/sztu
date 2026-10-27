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
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="exp6",
    maintainer_email="exp6@example.com",
    description="CHAMP locomotion integration for exp6 Go2+Piper",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "champ_supervisor = exp6_locomotion.champ_supervisor:main",
            "heading_hold = exp6_locomotion.heading_hold:main",
            "champ_policy_bridge = exp6_locomotion.champ_policy_bridge:main",
        ],
    },
)
