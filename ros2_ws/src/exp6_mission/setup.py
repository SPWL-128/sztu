from setuptools import setup

package_name = "exp6_mission"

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
    description="M5 single-robot pick-and-place mission",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "mission_server = exp6_mission.mission_server:main",
    ]},
)
