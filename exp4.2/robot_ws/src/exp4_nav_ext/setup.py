from setuptools import setup

package_name = "exp4_nav_ext"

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
    maintainer="exp4",
    maintainer_email="student@example.com",
    description="Experiment 4 extensions",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "global_relocalize = exp4_nav_ext.global_relocalize:main",
            "scan_planner_node = exp4_nav_ext.scan_planner_node:main",
        ],
    },
)
