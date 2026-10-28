from setuptools import setup

package_name = "exp6_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name, package_name + ".detectors"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="exp6",
    maintainer_email="exp6@example.com",
    description="M3 D435i cube detection and 6D pose interface",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "perception_node = exp6_perception.perception_node:main",
    ]},
)
